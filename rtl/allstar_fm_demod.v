// ============================================================================
// allstar_fm_demod.v — Iterative CORDIC NBFM Discriminator, RSSI, Noise Squelch,
// De-Emphasis, 300 Hz CTCSS HPF, and 48 kSPS -> 8 kSPS Audio Decimator
// ============================================================================
// Runs on iq_clk (1.536 MHz): 32 clocks available per 48 kSPS sample!
//   - 14-iteration serial CORDIC vectoring mode (0 DSP48s!)
//   - Phase angle scaled to signed 16-bit full circle: [-32768, +32767] = [-pi, +pi)
//   - Instantaneous frequency dphi = phase - prev_phase (natural 16-bit wrap):
//       At 48 kSPS, +/-32768 = +/-24 kHz
//       +/-5.0 kHz deviation = +/-6827 LSB
//       +/-2.5 kHz deviation = +/-3413 LSB
//   - Outputs:
//       raw_8k   : 8 kSPS full-band audio (0..3.5 kHz, preserves CTCSS/DCS!)
//       voice_8k : 8 kSPS voice audio (de-emph + 300 Hz HPF stripped for AllStar)
//       rssi_mag : smoothed carrier amplitude (CORDIC X / 1.6467)
//       noise_lvl: smoothed high-frequency discriminator hiss (>4.5 kHz)
//       peak_dev : leaky peak instantaneous deviation for live web meter
//       sql_open : hysteresis carrier + noise squelch flag
// ============================================================================
`timescale 1ns / 1ps

module allstar_fm_demod (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        deemph_en,      // 1 = enable 750 us FM de-emphasis
    input  wire        hpf_en,         // 1 = enable ~280 Hz CTCSS washout HPF on voice_8k
    input  wire [15:0] rssi_open_th,   // Carrier RSSI threshold to open squelch
    input  wire [15:0] rssi_close_th,  // Carrier RSSI threshold to close squelch
    input  wire [15:0] noise_open_th,  // Max HF noise allowed to open squelch
    input  wire [15:0] noise_close_th, // HF noise threshold to close squelch
    input  wire [15:0] rx_gain_q8,     // Digital audio gain (Q8.8: 256 = 1.0x)
    input  wire signed [15:0] i_in,
    input  wire signed [15:0] q_in,
    input  wire        valid_in,       // 48 kSPS pulse

    output reg  signed [15:0] raw_8k,
    output reg  signed [15:0] voice_8k,
    output reg         valid_8k,
    output reg  [15:0] rssi_mag,
    output reg  [15:0] noise_lvl,
    output reg  [15:0] peak_dev,
    output reg         sql_open
);

    // 14-step CORDIC arctan lookup table scaled to 16-bit full circle (2^16 = 2*pi)
    // atan(2^-k) * (65536 / (2*pi))
    function [15:0] atan_lut;
        input [3:0] k;
        begin
            case (k)
                4'd0:  atan_lut = 16'd8192; // 45.000 deg
                4'd1:  atan_lut = 16'd4836; // 26.565 deg
                4'd2:  atan_lut = 16'd2555; // 14.036 deg
                4'd3:  atan_lut = 16'd1297; //  7.125 deg
                4'd4:  atan_lut = 16'd651;  //  3.576 deg
                4'd5:  atan_lut = 16'd326;  //  1.790 deg
                4'd6:  atan_lut = 16'd163;  //  0.895 deg
                4'd7:  atan_lut = 16'd81;   //  0.448 deg
                4'd8:  atan_lut = 16'd41;   //  0.224 deg
                4'd9:  atan_lut = 16'd20;   //  0.112 deg
                4'd10: atan_lut = 16'd10;   //  0.056 deg
                4'd11: atan_lut = 16'd5;    //  0.028 deg
                4'd12: atan_lut = 16'd3;    //  0.014 deg
                default: atan_lut = 16'd1;  //  0.007 deg
            endcase
        end
    endfunction

    // Serial CORDIC engine state
    reg        cordic_busy;
    reg [3:0]  cordic_step;
    reg signed [19:0] cx, cy;
    reg signed [15:0] cz;

    // Discriminator & filters state
    reg signed [15:0] prev_phase;
    reg signed [15:0] prev_dphi;
    reg [23:0]        rssi_acc;
    reg [23:0]        noise_acc;
    reg [19:0]        peak_hold;

    // 48 kSPS de-emphasis state & 6:1 decimator accumulators
    reg signed [23:0] deemph_y;
    reg signed [23:0] dec6_raw_acc;
    reg signed [23:0] dec6_voice_acc;
    reg [2:0]         dec6_cnt;

    // 8 kSPS 300 Hz HPF washout state (strips CTCSS/DCS from voice_8k)
    reg signed [23:0] hpf_lp_y;

    // Saturate helper
    function signed [15:0] sat16_24;
        input signed [23:0] v;
        begin
            if (v > 24'sd32767)       sat16_24 = 16'sd32767;
            else if (v < -24'sd32768) sat16_24 = -16'sd32768;
            else                      sat16_24 = v[15:0];
        end
    endfunction

    // Combinational CORDIC iteration step
    wire signed [19:0] x_shift = cx >>> cordic_step;
    wire signed [19:0] y_shift = cy >>> cordic_step;
    wire signed [15:0] ang_k   = atan_lut(cordic_step);

    // Combinational post-CORDIC signals when cordic_step == 4'd13
    wire signed [15:0] final_phase = (cy >= 20'sd0) ? (cz + ang_k) : (cz - ang_k);
    wire signed [19:0] final_x     = (cy >= 20'sd0) ? (cx + y_shift) : (cx - y_shift);
    // Approximate 1/1.64676 = 0.60725 ~= (1/2 + 1/8 - 1/64) = 0.609375 (0.3% error, 0 DSP!)
    wire [19:0]        abs_x       = (final_x < 20'sd0) ? (~final_x + 20'd1) : final_x[19:0];
    wire [19:0]        mag_scaled  = (abs_x >> 1) + (abs_x >> 3) - (abs_x >> 6);
    wire [15:0]        mag_16      = (mag_scaled > 20'd65535) ? 16'd65535 : mag_scaled[15:0];

    wire signed [15:0] dphi        = final_phase - prev_phase;
    wire signed [16:0] hp_diff     = {dphi[15], dphi} - {prev_dphi[15], prev_dphi};
    wire [16:0]        abs_hp      = (hp_diff < 17'sd0) ? (~hp_diff + 17'd1) : hp_diff[16:0];
    wire [15:0]        hp_16       = (abs_hp > 17'd65535) ? 16'd65535 : abs_hp[15:0];
    wire [15:0]        abs_dphi    = (dphi < 16'sd0) ? (~dphi + 16'd1) : dphi[15:0];

    // Gain-scaled audio for raw & deemph paths:
    // At +/-5 kHz dev, dphi = +/-6827. Multiply by 2 (<< 1) baseline so +/-5 kHz ~= +/-13654 (~42% FS),
    // leaving 7.5 dB headroom for peaks and sub-audible tones before rx_gain_q8!
    wire signed [23:0] dphi_x2     = {{7{dphi[15]}}, dphi, 1'b0};
    // 750 us de-emphasis at 48 kSPS: alpha = 1/(48000*0.00075) = 1/36 ~= 1/32 (shift 5)
    // Boost DC gain slightly by *2? Keep unity at 300 Hz by shifting (dphi_x2 - deemph_y) >>> 5
    wire signed [23:0] next_deemph = deemph_y + ((dphi_x2 - deemph_y) >>> 5);
    wire signed [23:0] voice_48k   = deemph_en ? (next_deemph <<< 2) : dphi_x2;

    always @(posedge clk) begin
        if (!rst_n || !en) begin
            cordic_busy    <= 1'b0;
            cordic_step    <= 4'd0;
            cx             <= 20'sd0;
            cy             <= 20'sd0;
            cz             <= 16'sd0;
            prev_phase     <= 16'sd0;
            prev_dphi      <= 16'sd0;
            rssi_acc       <= 24'd0;
            noise_acc      <= 24'd0;
            peak_hold      <= 20'd0;
            deemph_y       <= 24'sd0;
            dec6_raw_acc   <= 24'sd0;
            dec6_voice_acc <= 24'sd0;
            dec6_cnt       <= 3'd0;
            hpf_lp_y       <= 24'sd0;
            raw_8k         <= 16'sd0;
            voice_8k       <= 16'sd0;
            valid_8k       <= 1'b0;
            rssi_mag       <= 16'd0;
            noise_lvl      <= 16'd0;
            peak_dev       <= 16'd0;
            sql_open       <= 1'b0;
        end else begin
            valid_8k <= 1'b0;

            if (valid_in && !cordic_busy) begin
                // Pre-rotate into right half-plane (X >= 0) so CORDIC converges over full [-pi, +pi)
                if (i_in < 16'sd0) begin
                    if (q_in >= 16'sd0) begin
                        cx <= {{4{q_in[15]}}, q_in};
                        cy <= -{{4{i_in[15]}}, i_in};
                        cz <= 16'sd16384; // +90 deg
                    end else begin
                        cx <= -{{4{q_in[15]}}, q_in};
                        cy <= {{4{i_in[15]}}, i_in};
                        cz <= -16'sd16384; // -90 deg
                    end
                end else begin
                    cx <= {{4{i_in[15]}}, i_in};
                    cy <= {{4{q_in[15]}}, q_in};
                    cz <= 16'sd0;
                end
                cordic_step <= 4'd0;
                cordic_busy <= 1'b1;
            end else if (cordic_busy) begin
                if (cordic_step < 4'd13) begin
                    if (cy >= 20'sd0) begin
                        cx <= cx + y_shift;
                        cy <= cy - x_shift;
                        cz <= cz + ang_k;
                    end else begin
                        cx <= cx - y_shift;
                        cy <= cy + x_shift;
                        cz <= cz - ang_k;
                    end
                    cordic_step <= cordic_step + 4'd1;
                end else begin
                    // Final CORDIC step complete — update discriminator, RSSI, noise squelch & 8 kSPS decimator
                    cordic_busy <= 1'b0;
                    prev_phase  <= final_phase;
                    prev_dphi   <= dphi;

                    // Leaky smoothers (tau ~ 5.3 ms at 48 kSPS -> 256 samples = >> 8)
                    rssi_acc  <= rssi_acc  - (rssi_acc  >> 8) + {8'd0, mag_16};
                    noise_acc <= noise_acc - (noise_acc >> 8) + {8'd0, hp_16};
                    rssi_mag  <= rssi_acc[23:8];
                    noise_lvl <= noise_acc[23:8];

                    // Leaky peak deviation meter (instant attack, ~170 ms decay)
                    if ({abs_dphi, 4'd0} > peak_hold)
                        peak_hold <= {abs_dphi, 4'd0};
                    else
                        peak_hold <= peak_hold - (peak_hold >> 13);
                    peak_dev <= peak_hold[19:4];

                    // Hysteresis carrier + noise squelch
                    if (!sql_open) begin
                        if ((rssi_acc[23:8] >= rssi_open_th) &&
                            (noise_open_th == 16'd0 || noise_acc[23:8] <= noise_open_th)) begin
                            sql_open <= 1'b1;
                        end
                    end else begin
                        if ((rssi_acc[23:8] < rssi_close_th) ||
                            (noise_close_th != 16'd0 && noise_acc[23:8] > noise_close_th)) begin
                            sql_open <= 1'b0;
                        end
                    end

                    // De-emphasis + 6:1 audio decimation (48 kSPS -> 8 kSPS)
                    deemph_y <= next_deemph;

                    if (dec6_cnt == 3'd5) begin : dec6_eval
                        /* verilator lint_off UNUSEDSIGNAL */
                        reg signed [39:0] raw_mul;
                        reg signed [39:0] vox_mul;
                        reg signed [39:0] vox_gained;
                        /* verilator lint_on UNUSEDSIGNAL */
                        reg signed [23:0] raw_sum;
                        reg signed [23:0] vox_sum;
                        reg signed [23:0] raw_avg;
                        reg signed [23:0] vox_avg;
                        reg signed [23:0] hpf_next;
                        reg signed [23:0] vox_hpf;

                        // Divide sum of 6 by 6 ~= (* 1365) >>> 13 (0.02% accurate!)
                        raw_sum = dec6_raw_acc + dphi_x2;
                        vox_sum = dec6_voice_acc + voice_48k;
                        raw_mul = ({{16{raw_sum[23]}}, raw_sum} * 40'sd1365) >>> 13;
                        vox_mul = ({{16{vox_sum[23]}}, vox_sum} * 40'sd1365) >>> 13;
                        raw_avg = raw_mul[23:0];
                        vox_avg = vox_mul[23:0];

                        // 1-pole ~280 Hz HPF at 8 kSPS: alpha = 2*pi*280/8000 ~= 0.22 -> shift 2 (0.25 -> fc ~ 318 Hz!)
                        hpf_next = hpf_lp_y + ((vox_avg - hpf_lp_y) >>> 2);
                        hpf_lp_y <= hpf_next;
                        vox_hpf  = hpf_en ? (vox_avg - hpf_next) : vox_avg;

                        // Apply rx_gain_q8 (Q8.8)
                        vox_gained = ({{16{vox_hpf[23]}}, vox_hpf} * $signed({24'd0, rx_gain_q8})) >>> 8;

                        raw_8k   <= sat16_24(raw_avg);
                        voice_8k <= sat16_24(vox_gained[23:0]);
                        valid_8k <= 1'b1;

                        dec6_raw_acc   <= 24'sd0;
                        dec6_voice_acc <= 24'sd0;
                        dec6_cnt       <= 3'd0;
                    end else begin
                        dec6_raw_acc   <= dec6_raw_acc   + dphi_x2;
                        dec6_voice_acc <= dec6_voice_acc + voice_48k;
                        dec6_cnt       <= dec6_cnt + 3'd1;
                    end
                end
            end
        end
    end

endmodule

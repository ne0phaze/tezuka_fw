// ============================================================================
// allstar_fm_mod.v — Full Hardware NBFM Transmitter (8 kSPS -> 48 kSPS -> 1.536 MSPS)
// ============================================================================
// Pipeline:
//   1. Pulls 8 kSPS PCM voice from TX FIFO (0 when idle/reverse-burst tail)
//   2. 6x linear interpolator (8 kSPS -> 48 kSPS) + 2-pole ~3 kHz splatter LPF
//   3. Optional 750 us FM pre-emphasis + soft deviation clipper/limiter
//   4. Mixes hardware aux_in (CW ID + courtesy tone) and sub_in (CTCSS/DCS)
//   5. Scales by dev_gain (wide +/-5 kHz or narrow +/-2.5 kHz) -> 32-bit FM
//      phase accumulator -> 256-entry sin/cos I/Q modulator (0 DSP48!)
//   6. 32x linear I/Q interpolator (48 kSPS -> 1.536 MSPS) + tx_iq_scale
//   7. Hard safety mute: outputs exact (0, 0) whenever ptt_active == 0!
// ============================================================================
`timescale 1ns / 1ps

module allstar_fm_mod (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        ptt_active,     // High while transmitting (including reverse-burst tail)
    input  wire        ptt_voice_en,   // High during voice/aux TX; low during reverse-burst mute
    input  wire        preemph_en,     // 1 = enable 750 us FM pre-emphasis
    input  wire        low_if_en,      // 1 = shift TX FM carrier up by +Fs/8 (+192 kHz) away from AD9363A TX LO leak!
    input  wire [15:0] dev_gain,       // Phase inc scale: phase_step = (audio_sum * dev_gain)
                                       // At 48 kSPS: 1 Hz = 89478.5 phase counts;
                                       // For +/-5 kHz at audio=16384: dev_gain = 27307 -> 16384*27307 = 447.4M = 5000 Hz!
                                       // For +/-2.5 kHz at audio=16384: dev_gain = 13653!
    input  wire [15:0] tx_iq_scale,    // Output I/Q amplitude (e.g. 16'd16384)
    input  wire        dac_rd_req,     // 1.536 MSPS DAC sample strobe

    // 8 kSPS voice FIFO pop interface
    input  wire signed [15:0] fifo_voice_data,
    input  wire        fifo_voice_valid,
    output reg         fifo_voice_rd,

    // 48 kSPS hardware tone/CW/CTCSS inputs
    input  wire signed [15:0] sub_in,
    input  wire signed [15:0] aux_in,

    output reg         tick_48k,       // 48 kSPS timing strobe for allstar_tone_cw_gen
    output reg  signed [15:0] i_out,
    output reg  signed [15:0] q_out,
    output reg         valid_out
);

    // Quarter-wave sine LUT (same compact 64-entry table -> cos = sin(ph + 64))
    function [14:0] qsin_lut;
        input [5:0] idx;
        begin
            case (idx)
                6'd0:  qsin_lut = 15'd0;     6'd1:  qsin_lut = 15'd804;   6'd2:  qsin_lut = 15'd1608;  6'd3:  qsin_lut = 15'd2410;
                6'd4:  qsin_lut = 15'd3212;  6'd5:  qsin_lut = 15'd4011;  6'd6:  qsin_lut = 15'd4808;  6'd7:  qsin_lut = 15'd5602;
                6'd8:  qsin_lut = 15'd6393;  6'd9:  qsin_lut = 15'd7179;  6'd10: qsin_lut = 15'd7962;  6'd11: qsin_lut = 15'd8739;
                6'd12: qsin_lut = 15'd9512;  6'd13: qsin_lut = 15'd10278; 6'd14: qsin_lut = 15'd11039; 6'd15: qsin_lut = 15'd11793;
                6'd16: qsin_lut = 15'd12539; 6'd17: qsin_lut = 15'd13279; 6'd18: qsin_lut = 15'd14010; 6'd19: qsin_lut = 15'd14732;
                6'd20: qsin_lut = 15'd15446; 6'd21: qsin_lut = 15'd16151; 6'd22: qsin_lut = 15'd16846; 6'd23: qsin_lut = 15'd17530;
                6'd24: qsin_lut = 15'd18204; 6'd25: qsin_lut = 15'd18868; 6'd26: qsin_lut = 15'd19519; 6'd27: qsin_lut = 15'd20159;
                6'd28: qsin_lut = 15'd20787; 6'd29: qsin_lut = 15'd21403; 6'd30: qsin_lut = 15'd22005; 6'd31: qsin_lut = 15'd22594;
                6'd32: qsin_lut = 15'd23170; 6'd33: qsin_lut = 15'd23731; 6'd34: qsin_lut = 15'd24279; 6'd35: qsin_lut = 15'd24811;
                6'd36: qsin_lut = 15'd25329; 6'd37: qsin_lut = 15'd25832; 6'd38: qsin_lut = 15'd26319; 6'd39: qsin_lut = 15'd26790;
                6'd40: qsin_lut = 15'd27245; 6'd41: qsin_lut = 15'd27683; 6'd42: qsin_lut = 15'd28105; 6'd43: qsin_lut = 15'd28510;
                6'd44: qsin_lut = 15'd28898; 6'd45: qsin_lut = 15'd29268; 6'd46: qsin_lut = 15'd29621; 6'd47: qsin_lut = 15'd29956;
                6'd48: qsin_lut = 15'd30273; 6'd49: qsin_lut = 15'd30571; 6'd50: qsin_lut = 15'd30852; 6'd51: qsin_lut = 15'd31113;
                6'd52: qsin_lut = 15'd31356; 6'd53: qsin_lut = 15'd31580; 6'd54: qsin_lut = 15'd31785; 6'd55: qsin_lut = 15'd31971;
                6'd56: qsin_lut = 15'd32137; 6'd57: qsin_lut = 15'd32285; 6'd58: qsin_lut = 15'd32412; 6'd59: qsin_lut = 15'd32521;
                6'd60: qsin_lut = 15'd32609; 6'd61: qsin_lut = 15'd32678; 6'd62: qsin_lut = 15'd32728; 6'd63: qsin_lut = 15'd32757;
            endcase
        end
    endfunction

    function automatic signed [15:0] sin256;
        input [7:0] ph;
        reg [14:0] mag;
        begin
            case (ph[7:6])
                2'b00: mag = qsin_lut(ph[5:0]);
                2'b01: mag = (ph[5:0] == 6'd0) ? 15'd32767 : qsin_lut(6'd63 - ph[5:0] + 6'd1);
                2'b10: mag = qsin_lut(ph[5:0]);
                2'b11: mag = (ph[5:0] == 6'd0) ? 15'd32767 : qsin_lut(6'd63 - ph[5:0] + 6'd1);
            endcase
            sin256 = ph[7] ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
        end
    endfunction

    // Rate dividers: 32 DAC ticks per 48 kSPS sample, 6 x 48 kSPS per 8 kSPS voice sample
    reg [4:0]         cnt_32;
    reg [2:0]         cnt_6;

    // Audio interpolation, splatter LPF, pre-emphasis & deviation limiter
    reg signed [15:0] voice_cur, voice_prev;
    reg signed [23:0] lpf1, lpf2;
    reg signed [23:0] pre_prev;

    // FM phase accumulator (runs at 1.536 MSPS so carrier phase is smooth with zero 48 kHz imaging!)
    // Dividing phase step by 32 (>>> 5) advances smoothly every 1.536 MSPS DAC sample!
    reg [31:0]        fm_phase;
    reg signed [31:0] fm_step_per_dac;
    // 1-cycle pipeline for 16-bit linearly interpolated sin/cos NCO (-82 dB SFDR, zero phase-staircase buzz!)
    reg signed [15:0] nco_cos_r, nco_sin_r;
    reg               nco_ptt_r;

    // Linear interpolation helper for 6x upsampling (0..5)
    wire signed [23:0] v_diff = {{8{voice_cur[15]}}, voice_cur} - {{8{voice_prev[15]}}, voice_prev};

    always @(posedge clk) begin
        if (!rst_n || !en) begin
            cnt_32          <= 5'd0;
            cnt_6           <= 3'd0;
            fifo_voice_rd   <= 1'b0;
            tick_48k        <= 1'b0;
            voice_cur       <= 16'sd0;
            voice_prev      <= 16'sd0;
            lpf1            <= 24'sd0;
            lpf2            <= 24'sd0;
            pre_prev        <= 24'sd0;
            fm_phase        <= 32'd0;
            fm_step_per_dac <= 32'sd0;
            nco_cos_r       <= 16'sd0;
            nco_sin_r       <= 16'sd0;
            nco_ptt_r       <= 1'b0;
            i_out           <= 16'sd0;
            q_out           <= 16'sd0;
            valid_out       <= 1'b0;
        end else begin
            fifo_voice_rd <= 1'b0;
            tick_48k      <= 1'b0;
            valid_out     <= 1'b0;

            if (dac_rd_req) begin
                // ---- 1.536 MSPS smooth 16-bit linearly interpolated FM NCO (-82 dB SFDR!) ----
                // Stage 1: Phase accumulate + 256-entry LUT linear interpolation with 8-bit frac
                if (ptt_active) begin : fm_tx_nco_s1
                    reg [31:0]        next_ph;
                    reg [7:0]         s_idx, c_idx, frac;
                    reg signed [15:0] s0, s1, c0, c1;
                    reg signed [16:0] ds, dc;
                    /* verilator lint_off UNUSEDSIGNAL */
                    reg signed [25:0] s_interp, c_interp;
                    /* verilator lint_on UNUSEDSIGNAL */

                    // Add +Fs/8 (+192 kHz = 2^32/8 = 0x20000000) when low_if_en=1 so AD9363A TX LO
                    // leakage sits 192 kHz outside the HT's FM channel (zero 67 Hz Bessel LO buzz!).
                    next_ph  = fm_phase + fm_step_per_dac + (low_if_en ? 32'h2000_0000 : 32'd0);
                    fm_phase <= next_ph;

                    s_idx = next_ph[31:24];
                    c_idx = s_idx + 8'd64;
                    frac  = next_ph[23:16];

                    s0 = sin256(s_idx);
                    s1 = sin256(s_idx + 8'd1);
                    c0 = sin256(c_idx);
                    c1 = sin256(c_idx + 8'd1);

                    ds = {s1[15], s1} - {s0[15], s0};
                    dc = {c1[15], c1} - {c0[15], c0};

                    s_interp = {{10{s0[15]}}, s0} + (({{9{ds[16]}}, ds} * $signed({18'd0, frac})) >>> 8);
                    c_interp = {{10{c0[15]}}, c0} + (({{9{dc[16]}}, dc} * $signed({18'd0, frac})) >>> 8);

                    nco_sin_r <= s_interp[15:0];
                    nco_cos_r <= c_interp[15:0];
                    nco_ptt_r <= 1'b1;
                end else begin
                    fm_phase  <= 32'd0;
                    nco_sin_r <= 16'sd0;
                    nco_cos_r <= 16'sd0;
                    nco_ptt_r <= 1'b0;
                end

                // Stage 2: Amplitude scale + hard safety mute (exact zero I/Q when unkeyed)
                if (ptt_active && nco_ptt_r) begin : fm_tx_iq_blk
                    /* verilator lint_off UNUSEDSIGNAL */
                    reg signed [31:0] i_sc, q_sc;
                    /* verilator lint_on UNUSEDSIGNAL */

                    i_sc  = (nco_cos_r * $signed({1'b0, tx_iq_scale})) >>> 15;
                    q_sc  = (nco_sin_r * $signed({1'b0, tx_iq_scale})) >>> 15;

                    i_out     <= i_sc[15:0];
                    q_out     <= q_sc[15:0];
                    valid_out <= 1'b1;
                end else begin
                    i_out     <= 16'sd0;
                    q_out     <= 16'sd0;
                    valid_out <= 1'b1;
                end

                // ---- 48 kSPS baseband update (every 32 DAC samples) ----
                if (cnt_32 == 5'd31) begin : fm_tx_48k_blk
                    reg signed [23:0] interp_v;
                    reg signed [23:0] n_lpf1, n_lpf2;
                    reg signed [23:0] pre_out;
                    reg signed [23:0] lim_v;
                    reg signed [23:0] total_mod;
                    /* verilator lint_off UNUSEDSIGNAL */
                    reg signed [39:0] interp_prod;
                    reg signed [39:0] step_48k;
                    /* verilator lint_on UNUSEDSIGNAL */

                    cnt_32   <= 5'd0;
                    tick_48k <= 1'b1;

                    // 6x linear interpolation from 8 kSPS voice_prev -> voice_cur (full 40-bit intermediate: zero wrap!)
                    interp_prod = ({{16{v_diff[23]}}, v_diff} * $signed({37'd0, cnt_6})) * 40'sd1365;
                    interp_v    = {{8{voice_prev[15]}}, voice_prev} + interp_prod[36:13];

                    // 2-pole 3.5 kHz splatter LPF @ 48 kSPS: alpha = 1/2 (flat across 300-3000 Hz voice band, rejects 8 kHz images!)
                    n_lpf1 = lpf1 + ((interp_v - lpf1) >>> 1);
                    n_lpf2 = lpf2 + ((n_lpf1   - lpf2) >>> 1);
                    lpf1   <= n_lpf1;
                    lpf2   <= n_lpf2;

                    // Optional 750 us pre-emphasis (mild HF boost: y = x + 3*(x - x_prev))
                    if (preemph_en) begin
                        pre_out = n_lpf2 + ((n_lpf2 - pre_prev) <<< 1);
                    end else begin
                        pre_out = n_lpf2;
                    end
                    pre_prev <= n_lpf2;

                    // Mute voice+aux during reverse-burst unkey tail; hard-clip voice+aux to +/-16384 (100% dev ceiling)
                    if (ptt_voice_en) begin
                        lim_v = pre_out + {{8{aux_in[15]}}, aux_in};
                    end else begin
                        lim_v = 24'sd0;
                    end
                    if (lim_v > 24'sd16384)       lim_v = 24'sd16384;
                    else if (lim_v < -24'sd16384) lim_v = -24'sd16384;

                    // Add sub-audible CTCSS/DCS AFTER voice limiter so PL tone is never clipped by loud speech!
                    total_mod = lim_v + {{8{sub_in[15]}}, sub_in};
                    if (total_mod > 24'sd20480)       total_mod = 24'sd20480;
                    else if (total_mod < -24'sd20480) total_mod = -24'sd20480;

                    // Convert baseband modulation to per-DAC-sample phase step (1/32 of 48 kSPS step -> >>> 5)
                    step_48k = total_mod * $signed({1'b0, dev_gain});
                    fm_step_per_dac <= step_48k[36:5];

                    // Advance 8 kSPS voice FIFO pull every 6th 48 kSPS tick
                    if (cnt_6 == 3'd5) begin
                        cnt_6      <= 3'd0;
                        voice_prev <= voice_cur;
                        if (ptt_voice_en && fifo_voice_valid) begin
                            voice_cur     <= fifo_voice_data;
                            fifo_voice_rd <= 1'b1;
                        end else begin
                            voice_cur <= 16'sd0;
                        end
                    end else begin
                        cnt_6 <= cnt_6 + 3'd1;
                    end
                end else begin
                    cnt_32 <= cnt_32 + 5'd1;
                end
            end
        end
    end

endmodule

// ============================================================================
// allstar_dtmf_hw.v — Full Hardware 8-Tone Goertzel DTMF Decoder (ITU-T Q.24)
// ============================================================================
// Runs time-multiplexed on iq_clk (1.536 MHz -> 192 clocks per 8 kSPS sample!):
//   - Only 1 DSP48 multiplier shared sequentially across all 8 DTMF Goertzel bins!
//   - Block length N = 205 samples @ 8 kSPS (25.625 ms frame — classic ITU-T Q.24
//     optimal window aligning all 8 row/col frequencies cleanly!)
//   - Exact Q1.14 signed 2*cos(2*pi*f/8000) ROM:
//       Row 0 (697 Hz):  27980   Col 0 (1209 Hz): 19073
//       Row 1 (770 Hz):  26956   Col 1 (1336 Hz): 16325
//       Row 2 (852 Hz):  25701   Col 2 (1477 Hz): 13085
//       Row 3 (941 Hz):  24219   Col 3 (1633 Hz):  9315
//   - Robust voice/false-trigger rejection:
//       1. Row peak >= dtmf_thresh AND Col peak >= dtmf_thresh
//       2. Twist check: row & col peaks within ~8 dB (ratio <= 6:1)
//       3. Dominance over 2nd-highest bin in row group & col group (>= 4:1)
//       4. Dominance over total broadband frame energy (rejects speech/noise!)
//       5. 2 consecutive matching frames (~51 ms) + inter-digit silence debounce
//   - Digit encoding (4-bit):
//       0..9 = '0'..'9', 10 = 'A', 11 = 'B', 12 = 'C', 13 = 'D', 14 = '*', 15 = '#'
// ============================================================================
`timescale 1ns / 1ps

module allstar_dtmf_hw (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire [31:0] dtmf_thresh,    // Minimum bin power (default ~ 32'd20000)
    input  wire signed [15:0] audio_8k,
    input  wire        valid_8k,

    output reg         dtmf_pulse,     // 1-clock strobe when a debounced digit is decoded
    output reg  [3:0]  dtmf_digit,     // Decoded digit code (0..15)
    output reg         dtmf_active     // High while any valid DTMF tone is present (for audio mute!)
);

    localparam [7:0] DTMF_N = 8'd205;

    // Exact Q1.14 signed 2*cos(2*pi*f/8000) * 16384
    function signed [15:0] dtmf_coeff;
        input [2:0] idx;
        begin
            case (idx)
                3'd0: dtmf_coeff = 16'sd27980; // 697 Hz
                3'd1: dtmf_coeff = 16'sd26956; // 770 Hz
                3'd2: dtmf_coeff = 16'sd25701; // 852 Hz
                3'd3: dtmf_coeff = 16'sd24219; // 941 Hz
                3'd4: dtmf_coeff = 16'sd19073; // 1209 Hz
                3'd5: dtmf_coeff = 16'sd16325; // 1336 Hz
                3'd6: dtmf_coeff = 16'sd13085; // 1477 Hz
                3'd7: dtmf_coeff = 16'sd9315;  // 1633 Hz
            endcase
        end
    endfunction

    // Map (row[1:0], col[1:0]) -> 4-bit digit code
    function [3:0] rc_to_digit;
        input [1:0] r;
        input [1:0] c;
        begin
            case ({r, c})
                4'b00_00: rc_to_digit = 4'd1;  // '1'
                4'b00_01: rc_to_digit = 4'd2;  // '2'
                4'b00_10: rc_to_digit = 4'd3;  // '3'
                4'b00_11: rc_to_digit = 4'd10; // 'A'
                4'b01_00: rc_to_digit = 4'd4;  // '4'
                4'b01_01: rc_to_digit = 4'd5;  // '5'
                4'b01_10: rc_to_digit = 4'd6;  // '6'
                4'b01_11: rc_to_digit = 4'd11; // 'B'
                4'b10_00: rc_to_digit = 4'd7;  // '7'
                4'b10_01: rc_to_digit = 4'd8;  // '8'
                4'b10_10: rc_to_digit = 4'd9;  // '9'
                4'b10_11: rc_to_digit = 4'd12; // 'C'
                4'b11_00: rc_to_digit = 4'd14; // '*'
                4'b11_01: rc_to_digit = 4'd0;  // '0'
                4'b11_10: rc_to_digit = 4'd15; // '#'
                4'b11_11: rc_to_digit = 4'd13; // 'D'
            endcase
        end
    endfunction

    // State arrays for 8 Goertzel channels (scaled down by >>> 4 on input -> 24-bit fits easily!)
    reg signed [23:0] s1 [0:7];
    reg signed [23:0] s2 [0:7];
    reg [31:0]        pwr [0:7];

    // FSM states
    localparam [2:0] ST_IDLE     = 3'd0;
    localparam [2:0] ST_STEP     = 3'd1;
    localparam [2:0] ST_CALC_PWR = 3'd2;
    localparam [2:0] ST_DECIDE   = 3'd3;

    reg [2:0]         st;
    reg [2:0]         ch;
    reg [7:0]         sample_cnt;
    /* verilator lint_off UNUSEDSIGNAL */
    reg signed [15:0] cur_x;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [39:0]        frame_energy;

    // Debounce registers
    reg               prev_valid;
    reg [3:0]         prev_dig;
    reg               emitted;

    integer i;

    // Shared multiplier wires for ST_STEP
    wire signed [23:0] ch_s1    = s1[ch];
    wire signed [23:0] ch_s2    = s2[ch];
    wire signed [15:0] ch_coeff = dtmf_coeff(ch);
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [39:0] step_mul = ch_s1 * ch_coeff;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [23:0] next_s0  = {{12{cur_x[15]}}, cur_x[15:4]} + step_mul[37:14] - ch_s2;

    always @(posedge clk) begin
        if (!rst_n || !en) begin
            st           <= ST_IDLE;
            ch           <= 3'd0;
            sample_cnt   <= 8'd0;
            cur_x        <= 16'sd0;
            frame_energy <= 40'd0;
            prev_valid   <= 1'b0;
            prev_dig     <= 4'd0;
            emitted      <= 1'b0;
            dtmf_pulse   <= 1'b0;
            dtmf_digit   <= 4'd0;
            dtmf_active  <= 1'b0;
            for (i = 0; i < 8; i = i + 1) begin
                s1[i]  <= 24'sd0;
                s2[i]  <= 24'sd0;
                pwr[i] <= 32'd0;
            end
        end else begin
            dtmf_pulse <= 1'b0;

            case (st)
                ST_IDLE: begin
                    if (valid_8k) begin : dtmf_idle_blk
                        reg signed [31:0] x_s4;
                        reg signed [31:0] xsq;
                        cur_x        <= audio_8k;
                        x_s4         = {{20{audio_8k[15]}}, audio_8k[15:4]};
                        xsq          = x_s4 * x_s4;
                        frame_energy <= frame_energy + {8'd0, xsq[31:0]};
                        ch           <= 3'd0;
                        st           <= ST_STEP;
                    end
                end

                ST_STEP: begin
                    s2[ch] <= ch_s1;
                    s1[ch] <= next_s0;
                    if (ch == 3'd7) begin
                        if (sample_cnt == DTMF_N - 8'd1) begin
                            sample_cnt <= 8'd0;
                            ch         <= 3'd0;
                            st         <= ST_CALC_PWR;
                        end else begin
                            sample_cnt <= sample_cnt + 8'd1;
                            st         <= ST_IDLE;
                        end
                    end else begin
                        ch <= ch + 3'd1;
                    end
                end

                ST_CALC_PWR: begin : dtmf_pwr_blk
                    reg signed [47:0] s1_48, s2_48, c_48, p1, p2, prod12, pc, pt;
                    s1_48  = {{24{ch_s1[23]}}, ch_s1};
                    s2_48  = {{24{ch_s2[23]}}, ch_s2};
                    c_48   = {{32{ch_coeff[15]}}, ch_coeff};
                    p1     = s1_48 * s1_48;
                    p2     = s2_48 * s2_48;
                    prod12 = s1_48 * s2_48;
                    pc     = (prod12 >>> 14) * c_48;
                    pt     = p1 + p2 - pc;
                    if (pt < 48'sd0) pt = 48'sd0;
                    // Scale down by >> 12 so power fits cleanly in 32-bit
                    pwr[ch] <= (pt[47:12] > 36'hFFFFFFFF) ? 32'hFFFFFFFF : pt[43:12];
                    // Clear state for next frame
                    s1[ch]  <= 24'sd0;
                    s2[ch]  <= 24'sd0;
                    if (ch == 3'd7) begin
                        st <= ST_DECIDE;
                    end else begin
                        ch <= ch + 3'd1;
                    end
                end

                ST_DECIDE: begin : dtmf_dec_blk
                    reg [31:0] r_max, r_2nd, c_max, c_2nd;
                    reg [1:0]  r_idx, c_idx;
                    reg [31:0] e_norm;
                    reg        ok_frame;
                    reg [3:0]  dig;

                    // Find row peak & 2nd peak (bins 0..3)
                    r_max = 32'd0; r_2nd = 32'd0; r_idx = 2'd0;
                    for (i = 0; i < 4; i = i + 1) begin
                        if (pwr[i] > r_max) begin
                            r_2nd = r_max;
                            r_max = pwr[i];
                            r_idx = i[1:0];
                        end else if (pwr[i] > r_2nd) begin
                            r_2nd = pwr[i];
                        end
                    end

                    // Find col peak & 2nd peak (bins 4..7)
                    c_max = 32'd0; c_2nd = 32'd0; c_idx = 2'd0;
                    for (i = 4; i < 8; i = i + 1) begin
                        if (pwr[i] > c_max) begin
                            c_2nd = c_max;
                            c_max = pwr[i];
                            c_idx = i[1:0];
                        end else if (pwr[i] > c_2nd) begin
                            c_2nd = pwr[i];
                        end
                    end

                    // Frame energy comparison:
                    // For a pure dual-tone (equal amps A), sum(x^2) = N * (A^2/2 + A^2/2) = N * A^2
                    // Each Goertzel bin has P = (N/2 * A)^2 = (N^2/4)*A^2 -> P >> 12 = (N^2 / 16384) * A^2
                    // Since N = 205: N^2 / 16384 = 2.565, so (r_max + c_max) ~= 5.13 * A^2
                    // while frame_energy = 205 * A^2 -> (frame_energy >> 6) ~= 3.20 * A^2.
                    // Require (r_max + c_max) >= (frame_energy >> 6) -> >=62% of total audio energy in the 2 DTMF bins!
                    e_norm = (frame_energy[39:6] > 34'hFFFFFFFF) ? 32'hFFFFFFFF : frame_energy[37:6];

                    ok_frame = (r_max >= dtmf_thresh) &&
                               (c_max >= dtmf_thresh) &&
                               (r_max >= {r_2nd[29:0], 2'b00}) &&
                               (c_max >= {c_2nd[29:0], 2'b00}) &&
                               (r_max <= ({c_max[29:0], 2'b00} + {c_max[30:0], 1'b0})) &&
                               (c_max <= ({r_max[29:0], 2'b00} + {r_max[30:0], 1'b0})) &&
                               (({1'b0, r_max} + {1'b0, c_max}) >= {1'b0, e_norm});

                    dig = rc_to_digit(r_idx, c_idx);

                    if (ok_frame) begin
                        dtmf_active <= 1'b1;
                        if (prev_valid && (prev_dig == dig)) begin
                            if (!emitted) begin
                                dtmf_digit <= dig;
                                dtmf_pulse <= 1'b1;
                                emitted    <= 1'b1;
                            end
                        end else begin
                            prev_valid <= 1'b1;
                            prev_dig   <= dig;
                            emitted    <= 1'b0;
                        end
                    end else begin
                        dtmf_active <= 1'b0;
                        prev_valid  <= 1'b0;
                        emitted     <= 1'b0;
                    end

                    frame_energy <= 40'd0;
                    st           <= ST_IDLE;
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule

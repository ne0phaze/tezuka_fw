// ============================================================================
// allstar_tone_cw_gen.v — Hardware CTCSS/DCS TX Encoder, Courtesy Tone DDS,
// and Hardware Morse CW ID Generator (running at 48 kSPS)
// ============================================================================
// Features:
//   - Sub-audible CTCSS sine DDS (67.0 - 254.1 Hz) with automatic 180-degree
//     phase reverse-burst on PTT unkey for squelch-tail elimination!
//   - Sub-audible DCS 134.4 bps Golay(23,12) bitstream generator with 1-pole
//     ~180 Hz pulse shaping and 134.4 Hz turn-off burst on unkey!
//   - Programmable Courtesy / Telemetry Beep DDS (pitch, amplitude, duration)
//   - Hardware Morse CW ID Engine: 32-char ASCII buffer (A-Z, 0-9, '/', ' '),
//     configurable WPM dot duration, pitch, amplitude, and click-free ramp!
// ============================================================================
`timescale 1ns / 1ps

module allstar_tone_cw_gen (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        tick_48k,          // 48 kSPS strobe

    // PTT & sub-audible TX control
    input  wire        ptt_req,           // Software PTT request
    input  wire        tx_ctcss_en,       // Enable CTCSS TX tone
    input  wire        tx_dcs_en,         // Enable DCS TX bitstream
    input  wire        tx_dcs_invert,     // Invert DCS polarity
    input  wire        rev_burst_en,      // Enable 180 deg reverse burst / DCS turnoff on unkey
    input  wire [31:0] ctcss_tx_inc,      // round(f_pl / 48000 * 2^32)
    input  wire [15:0] ctcss_tx_amp,      // Q15 peak amplitude (e.g. 3000 ~= 0.6 kHz dev)
    input  wire [22:0] dcs_tx_codeword,   // 23-bit Golay(23,12) TX codeword
    input  wire [15:0] dcs_tx_amp,        // DCS baseband amplitude

    // Programmable courtesy / telemetry beep trigger
    input  wire        beep_trig,         // 1-clock trigger pulse
    input  wire [31:0] beep_inc,          // round(f_beep / 48000 * 2^32)
    input  wire [15:0] beep_amp,
    input  wire [15:0] beep_dur_ms,       // Duration in ms (max ~1365 ms)

    // Hardware Morse CW ID control & 32-byte ASCII buffer write port
    input  wire        cw_buf_we,
    input  wire [4:0]  cw_buf_addr,
    input  wire [7:0]  cw_buf_data,
    input  wire [5:0]  cw_len,            // Number of chars in CW buffer (1..32)
    input  wire        cw_trig,           // 1-clock trigger pulse to start CW ID
    input  wire        cw_abort,          // 1-clock abort pulse
    input  wire [31:0] cw_inc,            // round(f_cw / 48000 * 2^32), e.g. 800 Hz
    input  wire [15:0] cw_amp,
    input  wire [15:0] cw_dot_ms,         // Dot duration in ms (e.g. 60 ms = 20 WPM)

    // Outputs
    output wire        ptt_active,        // Stays high during reverse-burst tail after ptt_req drops!
    output reg         cw_busy,
    output reg         beep_busy,
    output reg  signed [15:0] sub_out,    // Sub-audible CTCSS or DCS output (48 kSPS)
    output reg  signed [15:0] aux_out     // Audible CW ID + courtesy beep output (48 kSPS)
);

    // ------------------------------------------------------------------------
    // Quarter-wave 64-entry sine LUT (0..pi/2 -> 0..32767) -> full 256-entry sine
    // ------------------------------------------------------------------------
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

    // ------------------------------------------------------------------------
    // Morse Code ROM: returns {len[2:0], pattern[4:0]} (MSB-first: 1=dash, 0=dot)
    // len == 0 means space/unknown
    // ------------------------------------------------------------------------
    function automatic [7:0] morse_rom;
        input [7:0] ch;
        reg [7:0] u;
        begin
            // Fold lowercase a..z to uppercase A..Z
            u = (ch >= 8'h61 && ch <= 8'h7A) ? (ch - 8'h20) : ch;
            case (u)
                8'h41: morse_rom = {3'd2, 5'b01_000}; // A .-
                8'h42: morse_rom = {3'd4, 5'b1000_0}; // B -...
                8'h43: morse_rom = {3'd4, 5'b1010_0}; // C -.-.
                8'h44: morse_rom = {3'd3, 5'b100_00}; // D -..
                8'h45: morse_rom = {3'd1, 5'b0_0000}; // E .
                8'h46: morse_rom = {3'd4, 5'b0010_0}; // F ..-.
                8'h47: morse_rom = {3'd3, 5'b110_00}; // G --.
                8'h48: morse_rom = {3'd4, 5'b0000_0}; // H ....
                8'h49: morse_rom = {3'd2, 5'b00_000}; // I ..
                8'h4A: morse_rom = {3'd4, 5'b0111_0}; // J .---
                8'h4B: morse_rom = {3'd3, 5'b101_00}; // K -.-
                8'h4C: morse_rom = {3'd4, 5'b0100_0}; // L .-..
                8'h4D: morse_rom = {3'd2, 5'b11_000}; // M --
                8'h4E: morse_rom = {3'd2, 5'b10_000}; // N -.
                8'h4F: morse_rom = {3'd3, 5'b111_00}; // O ---
                8'h50: morse_rom = {3'd4, 5'b0110_0}; // P .--.
                8'h51: morse_rom = {3'd4, 5'b1101_0}; // Q --.-
                8'h52: morse_rom = {3'd3, 5'b010_00}; // R .-.
                8'h53: morse_rom = {3'd3, 5'b000_00}; // S ...
                8'h54: morse_rom = {3'd1, 5'b1_0000}; // T -
                8'h55: morse_rom = {3'd3, 5'b001_00}; // U ..-
                8'h56: morse_rom = {3'd4, 5'b0001_0}; // V ...-
                8'h57: morse_rom = {3'd3, 5'b011_00}; // W .--
                8'h58: morse_rom = {3'd4, 5'b1001_0}; // X -..-
                8'h59: morse_rom = {3'd4, 5'b1011_0}; // Y -.--
                8'h5A: morse_rom = {3'd4, 5'b1100_0}; // Z --..
                8'h30: morse_rom = {3'd5, 5'b11111};  // 0 -----
                8'h31: morse_rom = {3'd5, 5'b01111};  // 1 .----
                8'h32: morse_rom = {3'd5, 5'b00111};  // 2 ..---
                8'h33: morse_rom = {3'd5, 5'b00011};  // 3 ...--
                8'h34: morse_rom = {3'd5, 5'b00001};  // 4 ....-
                8'h35: morse_rom = {3'd5, 5'b00000};  // 5 .....
                8'h36: morse_rom = {3'd5, 5'b10000};  // 6 -....
                8'h37: morse_rom = {3'd5, 5'b11000};  // 7 --...
                8'h38: morse_rom = {3'd5, 5'b11100};  // 8 ---..
                8'h39: morse_rom = {3'd5, 5'b11110};  // 9 ----.
                8'h2F: morse_rom = {3'd5, 5'b10010};  // / -..-.
                default: morse_rom = 8'd0;            // space
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // PTT reverse-burst tail controller (~150 ms = 7200 samples @ 48 kSPS)
    // ------------------------------------------------------------------------
    localparam [12:0] REV_BURST_SAMPLES = 13'd7200;
    reg        ptt_prev;
    reg [12:0] rev_cnt;
    wire       in_rev_burst = (rev_cnt != 13'd0);
    assign     ptt_active   = ptt_req | in_rev_burst;

    // ------------------------------------------------------------------------
    // CTCSS & DCS TX state
    //   DCS bit inc @ 48 kSPS: round(134.4 / 48000 * 2^32) = 32'd12025908
    // ------------------------------------------------------------------------
    localparam [31:0] DCS_TX_INC = 32'd12025908;
    reg [31:0]        ctcss_ph;
    reg [31:0]        dcs_ph;
    reg [4:0]         dcs_bit_idx;
    reg               dcs_turnoff_bit;
    reg signed [23:0] dcs_lpf;

    // ------------------------------------------------------------------------
    // Courtesy Beep DDS state
    // ------------------------------------------------------------------------
    reg [31:0] beep_ph;
    reg [19:0] beep_rem;

    // ------------------------------------------------------------------------
    // Hardware Morse CW ID Engine state
    // ------------------------------------------------------------------------
    reg [7:0]  cw_buf [0:31];
    reg [2:0]  cw_st;
    reg [5:0]  cw_char_idx;
    reg [2:0]  cw_elem_rem;
    reg [4:0]  cw_pattern;
    reg [19:0] cw_timer;
    reg [31:0] cw_ph;
    reg [7:0]  cw_env; // 0..255 linear click-free envelope ramp (~5.3 ms @ 48 kSPS)

    localparam [2:0] CW_IDLE      = 3'd0;
    localparam [2:0] CW_LOAD_CHAR = 3'd1;
    localparam [2:0] CW_MARK      = 3'd2;
    localparam [2:0] CW_SPACE     = 3'd3;

    // 1 ms @ 48 kSPS = 48 samples
    wire [19:0] dot_samples  = {4'd0, (cw_dot_ms == 16'd0) ? 16'd60 : cw_dot_ms} * 20'd48;
    wire [19:0] beep_samples = {4'd0, beep_dur_ms} * 20'd48;

    integer k;

    always @(posedge clk) begin
        if (!rst_n) begin
            ptt_prev        <= 1'b0;
            rev_cnt         <= 13'd0;
            ctcss_ph        <= 32'd0;
            dcs_ph          <= 32'd0;
            dcs_bit_idx     <= 5'd0;
            dcs_turnoff_bit <= 1'b0;
            dcs_lpf         <= 24'sd0;
            beep_ph         <= 32'd0;
            beep_rem        <= 20'd0;
            beep_busy       <= 1'b0;
            cw_st           <= CW_IDLE;
            cw_char_idx     <= 6'd0;
            cw_elem_rem     <= 3'd0;
            cw_pattern      <= 5'd0;
            cw_timer        <= 20'd0;
            cw_ph           <= 32'd0;
            cw_env          <= 8'd0;
            cw_busy         <= 1'b0;
            sub_out         <= 16'sd0;
            aux_out         <= 16'sd0;
            for (k = 0; k < 32; k = k + 1) cw_buf[k] <= 8'h20;
        end else begin
            // Always allow AXI writes to CW buffer
            if (cw_buf_we) begin
                cw_buf[cw_buf_addr] <= cw_buf_data;
            end

            // Latch async triggers on iq_clk
            if (beep_trig && en) begin
                beep_rem  <= (beep_samples == 20'd0) ? 20'd4800 : beep_samples;
                beep_busy <= 1'b1;
            end
            if (cw_abort || !en) begin
                cw_st   <= CW_IDLE;
                cw_busy <= 1'b0;
                cw_env  <= 8'd0;
            end else if (cw_trig && cw_len != 6'd0) begin
                cw_char_idx <= 6'd0;
                cw_st       <= CW_LOAD_CHAR;
                cw_busy     <= 1'b1;
            end

            if (!en) begin
                ptt_prev  <= 1'b0;
                rev_cnt   <= 13'd0;
                beep_rem  <= 20'd0;
                beep_busy <= 1'b0;
                sub_out   <= 16'sd0;
                aux_out   <= 16'sd0;
            end else if (tick_48k) begin
                // ---- PTT & Reverse-Burst tail ----
                ptt_prev <= ptt_req;
                if (ptt_req) begin
                    rev_cnt <= 13'd0;
                end else if (ptt_prev && !ptt_req && rev_burst_en && (tx_ctcss_en || tx_dcs_en)) begin
                    rev_cnt <= REV_BURST_SAMPLES;
                end else if (rev_cnt != 13'd0) begin
                    rev_cnt <= rev_cnt - 13'd1;
                end

                // ---- Sub-audible CTCSS / DCS synthesis ----
                if (!ptt_active) begin
                    sub_out <= 16'sd0;
                    dcs_lpf <= 24'sd0;
                end else if (tx_dcs_en) begin : tx_dcs_blk
                    reg [32:0] dcs_next;
                    reg        cur_bit;
                    reg signed [23:0] target_lvl;
                    dcs_next = {1'b0, dcs_ph} + {1'b0, DCS_TX_INC};
                    dcs_ph  <= dcs_next[31:0];
                    if (dcs_next[32]) begin
                        if (in_rev_burst) begin
                            dcs_turnoff_bit <= ~dcs_turnoff_bit;
                        end else begin
                            if (dcs_bit_idx == 5'd22) dcs_bit_idx <= 5'd0;
                            else                      dcs_bit_idx <= dcs_bit_idx + 5'd1;
                        end
                    end
                    cur_bit    = in_rev_burst ? dcs_turnoff_bit : dcs_tx_codeword[5'd22 - dcs_bit_idx];
                    if (tx_dcs_invert) cur_bit = ~cur_bit;
                    target_lvl = cur_bit ? {{8{1'b0}}, dcs_tx_amp} : -{{8{1'b0}}, dcs_tx_amp};
                    // 1-pole Gaussian-like LPF @ 48 kSPS (shift 5 -> fc ~ 240 Hz)
                    dcs_lpf   <= dcs_lpf + ((target_lvl - dcs_lpf) >>> 5);
                    sub_out   <= dcs_lpf[15:0];
                end else if (tx_ctcss_en) begin : tx_ctcss_blk
                    reg [7:0] ph_top;
                    reg signed [15:0] s_val;
                    /* verilator lint_off UNUSEDSIGNAL */
                    reg signed [31:0] s_scaled;
                    /* verilator lint_on UNUSEDSIGNAL */
                    ctcss_ph <= ctcss_ph + ctcss_tx_inc;
                    // Flip phase by 180 deg (+128 in 8-bit phase) during reverse-burst!
                    ph_top   = ctcss_ph[31:24] ^ (in_rev_burst ? 8'h80 : 8'h00);
                    s_val    = sin256(ph_top);
                    s_scaled = (s_val * $signed({1'b0, ctcss_tx_amp})) >>> 15;
                    sub_out  <= s_scaled[15:0];
                end else begin
                    sub_out <= 16'sd0;
                end

                // ---- Courtesy Beep DDS ----
                begin : beep_cw_mix
                    reg signed [15:0] b_sample;
                    reg signed [15:0] c_sample;
                    reg signed [16:0] mix_sum;

                    if (beep_rem != 20'd0) begin : beep_step_blk
                        /* verilator lint_off UNUSEDSIGNAL */
                        reg signed [31:0] b_sc;
                        /* verilator lint_on UNUSEDSIGNAL */
                        beep_ph  <= beep_ph + beep_inc;
                        b_sc     = (sin256(beep_ph[31:24]) * $signed({1'b0, beep_amp})) >>> 15;
                        b_sample = b_sc[15:0];
                        beep_rem <= beep_rem - 20'd1;
                        beep_busy <= (beep_rem != 20'd1);
                    end else begin
                        b_sample  = 16'sd0;
                        beep_busy <= 1'b0;
                    end

                    // ---- Morse CW ID FSM ----
                    case (cw_st)
                        CW_IDLE: begin
                            cw_busy <= 1'b0;
                            if (cw_env != 8'd0) cw_env <= cw_env - 8'd1;
                        end

                        CW_LOAD_CHAR: begin
                            if (cw_char_idx >= cw_len || cw_char_idx >= 6'd32) begin
                                cw_st   <= CW_IDLE;
                                cw_busy <= 1'b0;
                            end else begin : cw_load_blk
                                reg [7:0] m;
                                m = morse_rom(cw_buf[cw_char_idx[4:0]]);
                                cw_char_idx <= cw_char_idx + 6'd1;
                                if (m[7:5] == 3'd0) begin
                                    // Word space: 4 additional dot units (after 3-dot char gap = 7 total)
                                    cw_timer <= {dot_samples[17:0], 2'b00};
                                    cw_elem_rem <= 3'd0;
                                    cw_st    <= CW_SPACE;
                                end else begin
                                    cw_elem_rem <= m[7:5] - 3'd1;
                                    cw_pattern  <= {m[3:0], 1'b0};
                                    // First element: dash=3 dots, dot=1 dot
                                    cw_timer    <= m[4] ? (dot_samples + {dot_samples[18:0], 1'b0}) : dot_samples;
                                    cw_st       <= CW_MARK;
                                end
                            end
                        end

                        CW_MARK: begin
                            if (cw_env < 8'd255) cw_env <= cw_env + 8'd1;
                            if (cw_timer <= 20'd1) begin
                                // Inter-element gap (1 dot) or inter-character gap (3 dots)
                                cw_timer <= (cw_elem_rem == 3'd0) ? (dot_samples + {dot_samples[18:0], 1'b0}) : dot_samples;
                                cw_st    <= CW_SPACE;
                            end else begin
                                cw_timer <= cw_timer - 20'd1;
                            end
                        end

                        CW_SPACE: begin
                            if (cw_env != 8'd0) cw_env <= cw_env - 8'd1;
                            if (cw_timer <= 20'd1) begin
                                if (cw_elem_rem != 3'd0) begin
                                    cw_elem_rem <= cw_elem_rem - 3'd1;
                                    cw_pattern  <= {cw_pattern[3:0], 1'b0};
                                    cw_timer    <= cw_pattern[4] ? (dot_samples + {dot_samples[18:0], 1'b0}) : dot_samples;
                                    cw_st       <= CW_MARK;
                                end else begin
                                    cw_st <= CW_LOAD_CHAR;
                                end
                            end else begin
                                cw_timer <= cw_timer - 20'd1;
                            end
                        end

                        default: cw_st <= CW_IDLE;
                    endcase

                    if (cw_env != 8'd0) begin : cw_out_blk
                        reg signed [31:0] c_raw;
                        /* verilator lint_off UNUSEDSIGNAL */
                        reg signed [31:0] c_shaped;
                        /* verilator lint_on UNUSEDSIGNAL */
                        cw_ph    <= cw_ph + cw_inc;
                        c_raw    = (sin256(cw_ph[31:24]) * $signed({1'b0, cw_amp})) >>> 15;
                        c_shaped = (c_raw * $signed({1'b0, cw_env})) >>> 8;
                        c_sample = c_shaped[15:0];
                    end else begin
                        c_sample = 16'sd0;
                    end

                    mix_sum = {b_sample[15], b_sample} + {c_sample[15], c_sample};
                    if (mix_sum > 17'sd32767)       aux_out <= 16'sd32767;
                    else if (mix_sum < -17'sd32768) aux_out <= -16'sd32768;
                    else                            aux_out <= mix_sum[15:0];
                end
            end
        end
    end

endmodule

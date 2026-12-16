// ============================================================================
// allstar_ctcss_dcs.v — Hardware CTCSS (PL) Goertzel Decoder & DCS Golay(23,12)
// Sub-Audible Squelch Decoder (running at 8 kSPS on raw_8k baseband)
// ============================================================================
// Supports:
//   - All 50 EIA/TIA CTCSS tones (67.0 Hz - 254.1 Hz) via runtime-programmed
//     Q2.15 Goertzel coefficient: coeff = round(2*cos(2*pi*f/8000) * 32768).
//     Block N = 800 samples (100 ms -> 10 Hz bin width) with sub-audible band
//     dominance ratio check so voice/noise cannot false-trigger PL lock!
//   - All 104 DCS codes (normal & inverted) via 23-bit Golay(23,12) shift
//     register matcher at 134.4 bps (8000 / 134.4 Hz fractional NCO) with
//     turn-off code (134.4 Hz 101010...) instant unkey detection.
// ============================================================================
`timescale 1ns / 1ps

module allstar_ctcss_dcs (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        ctcss_en,        // Enable hardware CTCSS Goertzel detector
    input  wire        dcs_en,          // Enable hardware DCS Golay(23,12) detector
    input  wire        dcs_invert,      // 1 = match inverted DCS polarity
    input  wire signed [17:0] ctcss_coeff_q15, // 2*cos(2*pi*f/8000) * 32768 (e.g. 65334 for 100 Hz)
    input  wire [31:0] ctcss_thresh,    // Minimum Goertzel power for PL lock
    input  wire [22:0] dcs_codeword,    // 23-bit Golay(23,12) codeword to match
    input  wire signed [15:0] raw_8k,
    input  wire        valid_8k,

    output reg         ctcss_lock,
    output reg         dcs_lock,
    output reg  [31:0] ctcss_power
);

    // ------------------------------------------------------------------------
    // 1. Sub-audible Low-Pass Filter (~260 Hz) at 8 kSPS:
    //    2-pole shift IIR: alpha = 1/8 (shift 3 -> fc ~ 170 Hz per pole, passes 67..254 Hz cleanly
    //    while rejecting 300..3000 Hz voice by >20 dB!)
    //    DC blocker (slow HPF ~ 1.2 Hz, shift 10) removes discriminator frequency offset
    //    without causing baseline droop across long DCS bit runs!
    // ------------------------------------------------------------------------
    reg signed [23:0] sub_lp1, sub_lp2, sub_dc;
    wire signed [23:0] raw_ext = {{8{raw_8k[15]}}, raw_8k};
    wire signed [23:0] next_lp1 = sub_lp1 + ((raw_ext - sub_lp1) >>> 3);
    wire signed [23:0] next_lp2 = sub_lp2 + ((next_lp1 - sub_lp2) >>> 3);
    wire signed [23:0] next_dc  = sub_dc  + ((next_lp2 - sub_dc) >>> 10);
    wire signed [23:0] sub_ac   = next_lp2 - next_dc;
    wire signed [15:0] sub_s16  = (sub_ac > 24'sd32767) ? 16'sd32767 :
                                  (sub_ac < -24'sd32768) ? -16'sd32768 : sub_ac[15:0];

    // ------------------------------------------------------------------------
    // 2. Hardware CTCSS Goertzel Resonator (N = 800 samples = 100 ms)
    //    s0 = (sub_s16 >>> 4) + ((coeff * s1) >>> 15) - s2
    //    Power ~= s1^2 + s2^2 - ((coeff * s1 * s2) >>> 15)
    //    Keep s1, s2 scaled down by >>> 4 on input so 32-bit signed never overflows!
    // ------------------------------------------------------------------------
    localparam [9:0] GOERTZEL_N = 10'd800;

    reg [9:0]         g_cnt;
    reg signed [31:0] g_s1, g_s2;
    reg [47:0]        band_energy;
    reg [1:0]         ctcss_miss_cnt;

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [49:0] g_mul = g_s1 * ctcss_coeff_q15;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [31:0] g_s0  = {{20{sub_s16[15]}}, sub_s16[15:4]} + g_mul[46:15] - g_s2;
    wire signed [31:0] sub_sq = {{16{sub_s16[15]}}, sub_s16} * {{16{sub_s16[15]}}, sub_s16};

    // Power evaluation registers (pipelined 1 cycle after block end to keep timing relaxed)
    reg               g_eval_pend;
    reg signed [31:0] g_eval_s1, g_eval_s2;
    /* verilator lint_off UNUSEDSIGNAL */
    reg [47:0]        g_eval_band;
    /* verilator lint_on UNUSEDSIGNAL */

    // ------------------------------------------------------------------------
    // 3. Hardware DCS 134.4 bps Golay(23,12) Decoder
    //    Phase increment = round(134.4 / 8000 * 2^32) = 32'd72155451
    // ------------------------------------------------------------------------
    localparam [31:0] DCS_BIT_INC = 32'd72155451;

    reg [31:0] dcs_nco;
    reg signed [23:0] dcs_bit_acc;
    reg        dcs_prev_sign;
    /* verilator lint_off UNUSEDSIGNAL */
    reg [22:0] dcs_sr;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [2:0]  dcs_hit_cnt;
    reg [5:0]  dcs_miss_bits;
    reg [7:0]  dcs_turnoff_sr;

    // Check if 23-bit shift register matches target codeword (or inverted)
    wire [22:0] dcs_target = dcs_invert ? ~dcs_codeword : dcs_codeword;
    // 134.4 Hz turn-off code is alternating 10101010 or 01010101
    wire        dcs_turnoff = (dcs_turnoff_sr == 8'b10101010) || (dcs_turnoff_sr == 8'b01010101);

    always @(posedge clk) begin
        if (!rst_n || !en) begin
            sub_lp1        <= 24'sd0;
            sub_lp2        <= 24'sd0;
            sub_dc         <= 24'sd0;
            g_cnt          <= 10'd0;
            g_s1           <= 32'sd0;
            g_s2           <= 32'sd0;
            band_energy    <= 48'd0;
            g_eval_pend    <= 1'b0;
            g_eval_s1      <= 32'sd0;
            g_eval_s2      <= 32'sd0;
            g_eval_band    <= 48'd0;
            ctcss_miss_cnt <= 2'd0;
            ctcss_lock     <= 1'b0;
            ctcss_power    <= 32'd0;

            dcs_nco        <= 32'd0;
            dcs_bit_acc    <= 24'sd0;
            dcs_prev_sign  <= 1'b0;
            dcs_sr         <= 23'd0;
            dcs_hit_cnt    <= 3'd0;
            dcs_miss_bits  <= 6'd0;
            dcs_turnoff_sr <= 8'd0;
            dcs_lock       <= 1'b0;
        end else begin
            // Evaluate completed CTCSS Goertzel block on next iq_clk cycle
            if (g_eval_pend) begin : g_eval_blk
                reg signed [63:0] s1_64, s2_64, c_64, p_s1, p_s2, prod12, p_cross, p_tot;
                reg [31:0] p_scaled;
                reg [31:0] band_scaled;

                g_eval_pend <= 1'b0;
                // Compute scaled power (explicit 64-bit operands so >>> 15 never truncates!)
                s1_64   = {{32{g_eval_s1[31]}}, g_eval_s1};
                s2_64   = {{32{g_eval_s2[31]}}, g_eval_s2};
                c_64    = {{46{ctcss_coeff_q15[17]}}, ctcss_coeff_q15};
                p_s1    = s1_64 * s1_64;
                p_s2    = s2_64 * s2_64;
                prod12  = s1_64 * s2_64;
                p_cross = (prod12 >>> 15) * c_64;
                p_tot   = p_s1 + p_s2 - p_cross;
                if (p_tot < 64'sd0) p_tot = 64'sd0;

                p_scaled    = (p_tot[63:16] > 48'hFFFFFFFF) ? 32'hFFFFFFFF : p_tot[47:16];
                // Total band energy normalization:
                // For a pure sine wave of amplitude A (after >>> 4 -> A/16):
                //   Goertzel P = (N/2 * A/16)^2 = (400 * A / 16)^2 = 625 * A^2 -> p_scaled = 625 * A^2 / 65536
                //   Band sum_sq = N * A^2 / 2 = 400 * A^2
                //   So for pure target tone: p_scaled / (band_sum >> 16) ~= 625 / 400 = 1.56
                //   Require p_scaled >= band_scaled / 2 (~32% of sub-audible energy in target bin!)
                band_scaled = g_eval_band[47:16];
                ctcss_power <= p_scaled;

                if (!ctcss_en) begin
                    ctcss_lock     <= 1'b0;
                    ctcss_miss_cnt <= 2'd0;
                end else if ((p_scaled >= ctcss_thresh) && (p_scaled >= (band_scaled >> 1))) begin
                    ctcss_lock     <= 1'b1;
                    ctcss_miss_cnt <= 2'd0;
                end else begin
                    if (ctcss_miss_cnt >= 2'd1) begin
                        ctcss_lock <= 1'b0;
                    end else begin
                        ctcss_miss_cnt <= ctcss_miss_cnt + 2'd1;
                    end
                end
            end

            if (valid_8k) begin
                sub_lp1 <= next_lp1;
                sub_lp2 <= next_lp2;
                sub_dc  <= next_dc;

                // ---- CTCSS Goertzel update ----
                if (ctcss_en) begin
                    if (g_cnt == GOERTZEL_N - 10'd1) begin
                        g_eval_s1   <= g_s0;
                        g_eval_s2   <= g_s1;
                        g_eval_band <= band_energy + {16'd0, sub_sq};
                        g_eval_pend <= 1'b1;
                        g_s1        <= 32'sd0;
                        g_s2        <= 32'sd0;
                        band_energy <= 48'd0;
                        g_cnt       <= 10'd0;
                    end else begin
                        g_s2        <= g_s1;
                        g_s1        <= g_s0;
                        band_energy <= band_energy + {16'd0, sub_sq};
                        g_cnt       <= g_cnt + 10'd1;
                    end
                end else begin
                    g_cnt       <= 10'd0;
                    g_s1        <= 32'sd0;
                    g_s2        <= 32'sd0;
                    band_energy <= 48'd0;
                    ctcss_lock  <= 1'b0;
                end

                // ---- DCS 134.4 bps slicer & Golay(23,12) matcher with zero-crossing CDR ----
                if (dcs_en) begin : dcs_rx_blk
                    reg [32:0] nco_next;
                    reg        cur_sign;
                    cur_sign = (sub_s16 >= 16'sd0) ? 1'b1 : 1'b0;
                    dcs_prev_sign <= cur_sign;

                    // Early/late nudge toward bit boundary on every clean zero-crossing
                    if (cur_sign != dcs_prev_sign) begin
                        if (dcs_nco < 32'h80000000)
                            nco_next = {1'b0, dcs_nco - (dcs_nco >> 2)} + {1'b0, DCS_BIT_INC};
                        else
                            nco_next = {1'b0, dcs_nco + ((32'hFFFFFFFF - dcs_nco) >> 2)} + {1'b0, DCS_BIT_INC};
                    end else begin
                        nco_next = {1'b0, dcs_nco} + {1'b0, DCS_BIT_INC};
                    end
                    dcs_nco <= nco_next[31:0];

                    if (nco_next[32]) begin : dcs_slice_blk
                        // Bit boundary reached! Slice integrated bit energy
                        reg bit_val;
                        bit_val = (dcs_bit_acc >= 24'sd0) ? 1'b1 : 1'b0;
                        dcs_bit_acc    <= {{8{sub_s16[15]}}, sub_s16};
                        dcs_sr         <= {dcs_sr[21:0], bit_val};
                        dcs_turnoff_sr <= {dcs_turnoff_sr[6:0], bit_val};

                        if (dcs_turnoff) begin
                            dcs_lock      <= 1'b0;
                            dcs_hit_cnt   <= 3'd0;
                            dcs_miss_bits <= 6'd0;
                        end else if ({dcs_sr[21:0], bit_val} == dcs_target) begin
                            dcs_miss_bits <= 6'd0;
                            if (dcs_hit_cnt >= 3'd1) begin
                                dcs_lock <= 1'b1;
                            end else begin
                                dcs_hit_cnt <= dcs_hit_cnt + 3'd1;
                            end
                        end else begin
                            if (dcs_miss_bits >= 6'd46) begin
                                // 2 full 23-bit codewords with no match -> drop lock
                                dcs_lock      <= 1'b0;
                                dcs_hit_cnt   <= 3'd0;
                                dcs_miss_bits <= 6'd0;
                            end else begin
                                dcs_miss_bits <= dcs_miss_bits + 6'd1;
                            end
                        end
                    end else begin
                        dcs_bit_acc <= dcs_bit_acc + {{8{sub_s16[15]}}, sub_s16};
                    end
                end else begin
                    dcs_nco        <= 32'd0;
                    dcs_bit_acc    <= 24'sd0;
                    dcs_sr         <= 23'd0;
                    dcs_hit_cnt    <= 3'd0;
                    dcs_miss_bits  <= 6'd0;
                    dcs_turnoff_sr <= 8'd0;
                    dcs_lock       <= 1'b0;
                end
            end
        end
    end

endmodule

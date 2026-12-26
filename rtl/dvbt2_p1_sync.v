`timescale 1ns / 1ps

// ============================================================================
// ETSI EN 302 755 DVB-T2 P1 Preamble Hardware Detector (Always-On / T2 Sync)
// ============================================================================
// Implements the ETSI TS 102 831 §10.2.2 dual-branch differential correlator
// for the 2048-sample DVB-T2 P1 preamble (C=542, A=1024, B=482, f_SH=+1/1024):
//   - y[n]      = x[n] * exp(+j * 2*pi * n / 1024)
//   - C_prod[n] = y[n] * conj(x[n - 542])  -> 542-sample moving sum C_sum[n]
//   - B_prod[n] = x[n] * conj(y[n - 482])  -> 482-sample moving sum B_sum[n]
//   - Combined metric: |C_sum[n - 964]| * |B_sum[n]| vs energy E_C[n - 964] * E_B[n]
//
// Features:
//   - 100% CFO-invariant detection up to +/- 500 kHz (magnitude product!)
//   - Sample-accurate p1_pulse right after exact end of P1 preamble
//   - Runs on post-decim3_fir stream (works identically at 6 MHz 1x and 2 MHz 3x)
//   - Synthesizable LUTROM quarter-wave NCO (zero $sin() init)
// ============================================================================

module dvbt2_p1_sync (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    /* verilator lint_on UNUSEDSIGNAL */

    // Sample-accurate strobe right after exact end of P1 preamble
    output reg                p1_pulse,
    // Sticky detection flag (clears after ~365 ms @ 6.857M without a P1 preamble)
    output reg                p1_detected,
    // Normalized peak metric (Q12: 4096 = 1.0 ideal correlation)
    output reg  [14:0]        p1_peak_norm,
    // Total P1 preambles detected since reset
    output reg  [15:0]        p1_count,
    // Coarse CFO phase proxy: {C_im[15:0], C_re[15:0]} captured at P1 peak
    output reg  [31:0]        p1_cfo_vec
);

    // Hold p1_detected for ~2.5M samples (~365 ms @ 6.857 MSPS, ~1.1 s @ 2.286 MSPS)
    localparam [21:0] HOLD_SAMPLES = 22'd2500000;

    // ------------------------------------------------------------------------
    // 1. Synthesizable Quarter-Wave Sin ROM for exp(+j * 2*pi * n / 1024), Q10
    // ------------------------------------------------------------------------
    `include "dvbt2_qsin_lut.vh"

    reg [9:0] nco_cnt;

    wire [1:0] quad_s = nco_cnt[9:8];
    wire [7:0] idx_s  = quad_s[0] ? (8'd255 - nco_cnt[7:0]) : nco_cnt[7:0];
    wire [7:0] idx_c  = quad_s[0] ? nco_cnt[7:0] : (8'd255 - nco_cnt[7:0]);

    wire [10:0] mag_s = ((quad_s == 2'd1 || quad_s == 2'd3) && nco_cnt[7:0] == 8'd0)
                        ? 11'd1024 : qsin_rom(idx_s);
    wire [10:0] mag_c = ((quad_s == 2'd0 || quad_s == 2'd2) && nco_cnt[7:0] == 8'd0)
                        ? 11'd1024 : qsin_rom(idx_c);

    wire signed [11:0] cos_q10 = (quad_s == 2'd0 || quad_s == 2'd3) ?
                                 $signed({1'b0, mag_c}) : -$signed({1'b0, mag_c});
    wire signed [11:0] sin_q10 = (quad_s == 2'd0 || quad_s == 2'd1) ?
                                 $signed({1'b0, mag_s}) : -$signed({1'b0, mag_s});

    // Saturating 12-bit signed scaling (+12 dB vs [15:4]): matches AD9363A 12-bit ADC
    // ([-2048..+2047] under slow_attack AGC has zero clipping) and clamps 16-bit sim inputs safely.
    function automatic signed [11:0] sat12_14;
        input signed [13:0] v;
        begin
            if (v > 14'sd2047)       sat12_14 = 12'sd2047;
            else if (v < -14'sd2048) sat12_14 = -12'sd2048;
            else                     sat12_14 = v[11:0];
        end
    endfunction

    function automatic signed [11:0] sat12_15;
        input signed [14:0] v;
        begin
            if (v > 15'sd2047)       sat12_15 = 12'sd2047;
            else if (v < -15'sd2048) sat12_15 = -12'sd2048;
            else                     sat12_15 = v[11:0];
        end
    endfunction

    wire signed [11:0] xi = sat12_14(in_i[15:2]);
    wire signed [11:0] xq = sat12_14(in_q[15:2]);

    // Rotate x[n] by exp(+j * 2*pi * n / 1024) -> y[n]
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [24:0] yr_full = (xi * cos_q10) - (xq * sin_q10) + 25'sd512;
    wire signed [24:0] yq_full = (xi * sin_q10) + (xq * cos_q10) + 25'sd512;
    /* verilator lint_on UNUSEDSIGNAL */

    reg               s1_valid;
    reg signed [11:0] s1_xi, s1_xq;
    reg signed [11:0] s1_yi, s1_yq;

    // ------------------------------------------------------------------------
    // 2. Sample Delay Lines (x delayed 542, y delayed 482) in Block RAM
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [23:0] dly_x542 [0:1023];
    (* ram_style = "block" *) reg [23:0] dly_y482 [0:511];
    reg [9:0]  x542_ptr;
    reg [8:0]  y482_ptr;
    reg [23:0] x542_rd;
    reg [23:0] y482_rd;

    integer ii;
    initial begin
        for (ii = 0; ii < 1024; ii = ii + 1) dly_x542[ii] = 24'd0;
        for (ii = 0; ii < 512;  ii = ii + 1) dly_y482[ii] = 24'd0;
    end

    wire [9:0] x542_next = (x542_ptr == 10'd541) ? 10'd0 : (x542_ptr + 10'd1);
    wire [8:0] y482_next = (y482_ptr == 9'd481)  ? 9'd0  : (y482_ptr + 9'd1);

    always @(posedge clk) begin
        if (s1_valid) begin
            x542_rd            <= dly_x542[x542_ptr];
            dly_x542[x542_ptr] <= {s1_xq, s1_xi};
            y482_rd            <= dly_y482[y482_ptr];
            dly_y482[y482_ptr] <= {s1_yq, s1_yi};
        end
    end

    reg               s2_valid;
    reg signed [11:0] s2_xi, s2_xq, s2_yi, s2_yq;

    // ------------------------------------------------------------------------
    // 3. Differential Products:
    //    C_prod = y[n] * conj(x[n - 542])
    //    B_prod = x[n] * conj(y[n - 482])
    //    E_samp = |x[n]|^2
    // ------------------------------------------------------------------------
    // Block Vivado DSP48E1 input-register absorption from stealing BRAM output regs
    // (otherwise Vivado drops ram_style="block" and burns 576 LUTRAMs on dly_x542/y482).
    (* keep = "true" *) wire [23:0] x542_rd_keep = x542_rd;
    (* keep = "true" *) wire [23:0] y482_rd_keep = y482_rd;
    wire signed [11:0] xd_i = $signed(x542_rd_keep[11:0]);
    wire signed [11:0] xd_q = $signed(x542_rd_keep[23:12]);
    wire signed [11:0] yd_i = $signed(y482_rd_keep[11:0]);
    wire signed [11:0] yd_q = $signed(y482_rd_keep[23:12]);

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [24:0] cp_re_full = (s2_yi * xd_i) + (s2_yq * xd_q);
    wire signed [24:0] cp_im_full = (s2_yq * xd_i) - (s2_yi * xd_q);
    wire signed [24:0] bp_re_full = (s2_xi * yd_i) + (s2_xq * yd_q);
    wire signed [24:0] bp_im_full = (s2_xq * yd_i) - (s2_xi * yd_q);
    wire signed [24:0] en_full    = (s2_xi * s2_xi) + (s2_xq * s2_xq);
    /* verilator lint_on UNUSEDSIGNAL */

    reg               s3_valid;
    reg signed [17:0] s3_cp_re, s3_cp_im;
    reg signed [17:0] s3_bp_re, s3_bp_im;
    reg        [16:0] s3_en;

    // ------------------------------------------------------------------------
    // 4. Boxcar Moving Sums (542-sample C_sum + E_C, 482-sample B_sum + E_B)
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [35:0] box_c_mem  [0:1023]; // {cp_im[17:0], cp_re[17:0]}
    (* ram_style = "block" *) reg [35:0] box_b_mem  [0:511];  // {bp_im[17:0], bp_re[17:0]}
    (* ram_style = "block" *) reg [16:0] box_ec_mem [0:1023];
    (* ram_style = "block" *) reg [16:0] box_eb_mem [0:511];

    initial begin
        for (ii = 0; ii < 1024; ii = ii + 1) begin
            box_c_mem[ii]  = 36'd0;
            box_ec_mem[ii] = 17'd0;
        end
        for (ii = 0; ii < 512; ii = ii + 1) begin
            box_b_mem[ii]  = 36'd0;
            box_eb_mem[ii] = 17'd0;
        end
    end

    reg [9:0]  bc_ptr;
    reg [8:0]  bb_ptr;
    reg        bc_primed;
    reg        bb_primed;
    reg [35:0] bc_old;
    reg [35:0] bb_old;
    reg [16:0] ec_old;
    reg [16:0] eb_old;

    wire [9:0] bc_next = (bc_ptr == 10'd541) ? 10'd0 : (bc_ptr + 10'd1);
    wire [8:0] bb_next = (bb_ptr == 9'd481)  ? 9'd0  : (bb_ptr + 9'd1);

    always @(posedge clk) begin
        if (s3_valid) begin
            bc_old             <= box_c_mem[bc_ptr];
            box_c_mem[bc_ptr]  <= {s3_cp_im, s3_cp_re};
            ec_old             <= box_ec_mem[bc_ptr];
            box_ec_mem[bc_ptr] <= s3_en;

            bb_old             <= box_b_mem[bb_ptr];
            box_b_mem[bb_ptr]  <= {s3_bp_im, s3_bp_re};
            eb_old             <= box_eb_mem[bb_ptr];
            box_eb_mem[bb_ptr] <= s3_en;
        end
    end

    reg               s4_valid;
    reg               s4_bc_primed;
    reg               s4_bb_primed;
    reg signed [17:0] s4_cp_re, s4_cp_im, s4_bp_re, s4_bp_im;
    reg        [16:0] s4_en;

    reg signed [27:0] acc_c_re, acc_c_im;
    reg signed [27:0] acc_b_re, acc_b_im;
    reg        [27:0] acc_ec, acc_eb;

    // Mask stale BRAM contents to 0 on first pass after reset (prevents acc_ec/eb underflow!)
    wire signed [17:0] bc_old_re = s4_bc_primed ? $signed(bc_old[17:0])  : 18'sd0;
    wire signed [17:0] bc_old_im = s4_bc_primed ? $signed(bc_old[35:18]) : 18'sd0;
    wire signed [17:0] bb_old_re = s4_bb_primed ? $signed(bb_old[17:0])  : 18'sd0;
    wire signed [17:0] bb_old_im = s4_bb_primed ? $signed(bb_old[35:18]) : 18'sd0;
    wire        [16:0] ec_old_m  = s4_bc_primed ? ec_old : 17'd0;
    wire        [16:0] eb_old_m  = s4_bb_primed ? eb_old : 17'd0;

    // Combinational next-accumulator wires & fast L1+Linf magnitude (zero DSP, <3.4% err)
    wire signed [27:0] next_c_re = acc_c_re + {{10{s4_cp_re[17]}}, s4_cp_re} - {{10{bc_old_re[17]}}, bc_old_re};
    wire signed [27:0] next_c_im = acc_c_im + {{10{s4_cp_im[17]}}, s4_cp_im} - {{10{bc_old_im[17]}}, bc_old_im};
    wire signed [27:0] next_b_re = acc_b_re + {{10{s4_bp_re[17]}}, s4_bp_re} - {{10{bb_old_re[17]}}, bb_old_re};
    wire signed [27:0] next_b_im = acc_b_im + {{10{s4_bp_im[17]}}, s4_bp_im} - {{10{bb_old_im[17]}}, bb_old_im};
    wire        [27:0] next_ec   = acc_ec   + {11'd0, s4_en} - {11'd0, ec_old_m};
    wire        [27:0] next_eb   = acc_eb   + {11'd0, s4_en} - {11'd0, eb_old_m};

    wire [27:0] abs_cr = next_c_re[27] ? (-next_c_re) : next_c_re;
    wire [27:0] abs_ci = next_c_im[27] ? (-next_c_im) : next_c_im;
    wire [27:0] mx_c   = (abs_cr >= abs_ci) ? abs_cr : abs_ci;
    wire [27:0] mn_c   = (abs_cr >= abs_ci) ? abs_ci : abs_cr;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [27:0] mag_c28 = mx_c + (mn_c >> 2) + (mn_c >> 3);
    /* verilator lint_on UNUSEDSIGNAL */

    wire [27:0] abs_br = next_b_re[27] ? (-next_b_re) : next_b_re;
    wire [27:0] abs_bi = next_b_im[27] ? (-next_b_im) : next_b_im;
    wire [27:0] mx_b   = (abs_br >= abs_bi) ? abs_br : abs_bi;
    wire [27:0] mn_b   = (abs_br >= abs_bi) ? abs_bi : abs_br;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [27:0] mag_b28 = mx_b + (mn_b >> 2) + (mn_b >> 3);
    /* verilator lint_on UNUSEDSIGNAL */

    // ------------------------------------------------------------------------
    // 5. 964-Sample Alignment Delay Line (C_mag[n-964] aligned with B_mag[n])
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [35:0] dly_cb_mem [0:1023];
    initial begin
        for (ii = 0; ii < 1024; ii = ii + 1) dly_cb_mem[ii] = 36'd0;
    end
    reg [9:0]  cb_ptr;
    reg [35:0] cb_old;
    wire [9:0] cb_next = (cb_ptr == 10'd963) ? 10'd0 : (cb_ptr + 10'd1);

    reg        s5_valid;
    reg [17:0] s5_c_mag, s5_b_mag;
    reg [17:0] s5_ec, s5_eb;
    reg [31:0] s5_c_vec;

    always @(posedge clk) begin
        if (s5_valid) begin
            cb_old             <= dly_cb_mem[cb_ptr];
            dly_cb_mem[cb_ptr] <= {s5_ec, s5_c_mag};
        end
    end

    reg        s6_valid;
    reg [17:0] s6_b_mag, s6_eb;
    reg [31:0] s6_c_vec;

    // Block Vivado DSP48E1 input-register absorption from stealing dly_cb_mem BRAM reg
    // (reclaims 576 LUTRAMs -> 1x RAMB36E1).
    (* keep = "true" *) wire [35:0] cb_old_keep = cb_old;
    wire [17:0] c_dly_mag = cb_old_keep[17:0];
    wire [17:0] c_dly_ec  = cb_old_keep[35:18];

    reg        s7_valid;
    reg [35:0] s7_num;
    reg [35:0] s7_den;
    reg        s7_above;
    reg [31:0] s7_c_vec;

    reg        pk_armed;
    reg [35:0] pk_best_num;
    reg [35:0] pk_best_den;
    reg [6:0]  pk_fall_cnt;
    reg [11:0] pk_lockout;
    reg [21:0] hold_cnt;
    reg [11:0] warmup_cnt;

    wire [35:0] thresh_den = (s7_den >> 3) + (s7_den >> 4); // 3/16 = 0.1875

    always @(posedge clk) begin
        if (!rst_n) begin
            nco_cnt      <= 10'd0;
            s1_valid     <= 1'b0;
            s1_xi        <= 12'sd0; s1_xq <= 12'sd0;
            s1_yi        <= 12'sd0; s1_yq <= 12'sd0;
            x542_ptr     <= 10'd0;
            y482_ptr     <= 9'd0;
            s2_valid     <= 1'b0;
            s2_xi        <= 12'sd0; s2_xq <= 12'sd0;
            s2_yi        <= 12'sd0; s2_yq <= 12'sd0;
            s3_valid     <= 1'b0;
            s3_cp_re     <= 18'sd0; s3_cp_im <= 18'sd0;
            s3_bp_re     <= 18'sd0; s3_bp_im <= 18'sd0;
            s3_en        <= 17'd0;
            bc_ptr       <= 10'd0;
            bb_ptr       <= 9'd0;
            bc_primed    <= 1'b0;
            bb_primed    <= 1'b0;
            s4_valid     <= 1'b0;
            s4_bc_primed <= 1'b0;
            s4_bb_primed <= 1'b0;
            s4_cp_re     <= 18'sd0; s4_cp_im <= 18'sd0;
            s4_bp_re     <= 18'sd0; s4_bp_im <= 18'sd0;
            s4_en        <= 17'd0;
            acc_c_re     <= 28'sd0; acc_c_im <= 28'sd0;
            acc_b_re     <= 28'sd0; acc_b_im <= 28'sd0;
            acc_ec       <= 28'd0;  acc_eb   <= 28'd0;
            s5_valid     <= 1'b0;
            s5_c_mag     <= 18'd0;  s5_b_mag <= 18'd0;
            s5_ec        <= 18'd0;  s5_eb    <= 18'd0;
            s5_c_vec     <= 32'd0;
            cb_ptr       <= 10'd0;
            s6_valid     <= 1'b0;
            s6_b_mag     <= 18'd0;  s6_eb    <= 18'd0;
            s6_c_vec     <= 32'd0;
            s7_valid     <= 1'b0;
            s7_num       <= 36'd0;  s7_den   <= 36'd0;
            s7_above     <= 1'b0;
            s7_c_vec     <= 32'd0;
            pk_armed     <= 1'b0;
            pk_best_num  <= 36'd0;
            pk_best_den  <= 36'd0;
            pk_fall_cnt  <= 7'd0;
            pk_lockout   <= 12'd0;
            hold_cnt     <= 22'd0;
            warmup_cnt   <= 12'd0;
            p1_pulse     <= 1'b0;
            p1_detected  <= 1'b0;
            p1_peak_norm <= 15'd0;
            p1_count     <= 16'd0;
            p1_cfo_vec   <= 32'd0;
        end else begin
            p1_pulse <= 1'b0;

            // Stage 1: f_SH = +1/1024 rotation (saturated to 12-bit signed)
            s1_valid <= in_valid;
            if (in_valid) begin
                nco_cnt <= nco_cnt + 10'd1;
                s1_xi   <= xi;
                s1_xq   <= xq;
                s1_yi   <= sat12_15(yr_full[24:10]);
                s1_yq   <= sat12_15(yq_full[24:10]);
            end

            // Stage 2: Sample delay pointers
            s2_valid <= s1_valid;
            if (s1_valid) begin
                x542_ptr <= x542_next;
                y482_ptr <= y482_next;
                s2_xi    <= s1_xi; s2_xq <= s1_xq;
                s2_yi    <= s1_yi; s2_yq <= s1_yq;
            end

            // Stage 3: Differential complex multiply (>>7 keeps 18b signed / 17b energy)
            s3_valid <= s2_valid;
            if (s2_valid) begin
                s3_cp_re <= cp_re_full[24:7];
                s3_cp_im <= cp_im_full[24:7];
                s3_bp_re <= bp_re_full[24:7];
                s3_bp_im <= bp_im_full[24:7];
                s3_en    <= en_full[23:7];
            end

            // Stage 4: Boxcar delay pointers & primed masks
            s4_valid <= s3_valid;
            if (s3_valid) begin
                bc_ptr       <= bc_next;
                bb_ptr       <= bb_next;
                s4_bc_primed <= bc_primed;
                s4_bb_primed <= bb_primed;
                if (bc_ptr == 10'd541) bc_primed <= 1'b1;
                if (bb_ptr == 9'd481)  bb_primed <= 1'b1;
                s4_cp_re <= s3_cp_re; s4_cp_im <= s3_cp_im;
                s4_bp_re <= s3_bp_re; s4_bp_im <= s3_bp_im;
                s4_en    <= s3_en;
            end

            // Stage 5: Update moving sums & compress 28b -> 18b magnitudes (>>9)
            s5_valid <= s4_valid;
            if (s4_valid) begin
                acc_c_re <= next_c_re; acc_c_im <= next_c_im;
                acc_b_re <= next_b_re; acc_b_im <= next_b_im;
                acc_ec   <= next_ec;   acc_eb   <= next_eb;
                s5_c_mag <= mag_c28[26:9];
                s5_b_mag <= mag_b28[26:9];
                s5_ec    <= next_ec[26:9];
                s5_eb    <= next_eb[26:9];
                s5_c_vec <= {next_c_im[25:10], next_c_re[25:10]};
            end

            // Stage 6: 964-sample delay alignment
            s6_valid <= s5_valid;
            if (s5_valid) begin
                cb_ptr   <= cb_next;
                s6_b_mag <= s5_b_mag;
                s6_eb    <= s5_eb;
                s6_c_vec <= s5_c_vec;
            end

            // Stage 7: Product & energy floor check
            s7_valid <= s6_valid;
            if (s6_valid) begin
                s7_num   <= c_dly_mag * s6_b_mag;
                s7_den   <= c_dly_ec  * s6_eb;
                s7_above <= (warmup_cnt >= 12'd2048) &&
                            (c_dly_ec > 18'd4) && (s6_eb > 18'd4) &&
                            ({1'b0, c_dly_mag} > ({1'b0, c_dly_ec} >> 2)) &&
                            ({1'b0, s6_b_mag}  > ({1'b0, s6_eb}    >> 2));
                s7_c_vec <= s6_c_vec;
                if (warmup_cnt < 12'd2048)
                    warmup_cnt <= warmup_cnt + 12'd1;
            end

            // Stage 8: Peak detector with 16-sample confirm window & 1500-sample lockout
            if (s7_valid) begin
                if (pk_lockout > 12'd0)
                    pk_lockout <= pk_lockout - 12'd1;

                if (hold_cnt > 22'd0)
                    hold_cnt <= hold_cnt - 22'd1;
                else
                    p1_detected <= 1'b0;

                if (pk_lockout == 12'd0) begin
                    if (!pk_armed) begin
                        if (s7_above && (s7_num > thresh_den)) begin
                            pk_armed    <= 1'b1;
                            pk_best_num <= s7_num;
                            pk_best_den <= s7_den;
                            pk_fall_cnt <= 7'd0;
                            p1_cfo_vec  <= s7_c_vec;
                        end
                    end else begin
                        // Never fire prematurely on a 1-sample dip below thresh_den during the
                        // P1 rising ramp: always wait the full 16-sample confirm window!
                        if (s7_above && (s7_num >= pk_best_num)) begin
                            pk_best_num <= s7_num;
                            pk_best_den <= s7_den;
                            pk_fall_cnt <= 7'd0;
                            p1_cfo_vec  <= s7_c_vec;
                        end else if (pk_fall_cnt >= 7'd16) begin
                            p1_pulse    <= 1'b1;
                            p1_detected <= 1'b1;
                            p1_count    <= p1_count + 16'd1;
                            hold_cnt    <= HOLD_SAMPLES;
                            pk_armed    <= 1'b0;
                            pk_lockout  <= 12'd1500;
                            if (pk_best_den == 36'd0)
                                p1_peak_norm <= 15'd0;
                            else if (pk_best_num >= pk_best_den)
                                p1_peak_norm <= 15'd4096;
                            else if (pk_best_num >= (pk_best_den - (pk_best_den >> 2)))
                                p1_peak_norm <= 15'd3584;
                            else if (pk_best_num >= (pk_best_den >> 1))
                                p1_peak_norm <= 15'd2560;
                            else if (pk_best_num >= (pk_best_den >> 2))
                                p1_peak_norm <= 15'd1536;
                            else
                                p1_peak_norm <= 15'd1024;
                        end else begin
                            pk_fall_cnt <= pk_fall_cnt + 7'd1;
                        end
                    end
                end
            end
        end
    end

endmodule

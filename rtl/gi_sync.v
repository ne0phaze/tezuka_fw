`timescale 1ns / 1ps

// ============================================================================
// Block 1: DVB-T 2K Guard Interval Synchronizer & Fractional CFO Corrector
// ============================================================================
// - Performs 2048-sample delay-and-correlate over the configured Guard Interval
//   (gi_sel: 2'b00=1/32 [64], 2'b01=1/16 [128], 2'b10=1/8 [256], 2'b11=1/4 [512]).
// - Acquires symbol timing via an 8-symbol folded IIR profile (van de Beek ML
//   metric |P| - 0.5*E) and tracks SFO drift via a 9-tap centered tracker with
//   glitch-free +/-1 sample adjustment inside the dropped guard interval.
// - Estimates fractional CFO from complex-IIR-filtered peak correlation using a
//   16-cycle iterative CORDIC vectoring engine (exact phase_inc = phi >>> 11).
// - Derotates fractional CFO using a 32-bit NCO + 16-stage pipelined CORDIC
//   rotator and emits exact 2048-sample AXI4-Stream OFDM symbols (GI stripped,
//   with safe CP backoff) directly compatible with Xilinx xfft v9.1.
// ============================================================================

module gi_sync #(
    parameter integer N_FFT = 2048
) (
    input  wire        clk,
    input  wire        rst_n,

    // Runtime Guard Interval select:
    //   2'b00 = 1/32 (64), 2'b01 = 1/16 (128), 2'b10 = 1/8 (256), 2'b11 = 1/4 (512)
    input  wire [1:0]  gi_sel,

    // Closed-loop circular CP wrap step from pilot_eq (+1 / -1 / 0 samples)
    input  wire signed [1:0] cp_wrap_step,

    // Raw baseband IQ input (signed 16-bit)
    input  wire        in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,

    // Synchronized, fractional-CFO-corrected 2048-sample OFDM symbols (AXI4-Stream)
    // tdata = {Q[15:0], I[15:0]} (Xilinx xfft convention)
    output reg         m_axis_tvalid,
    output reg  [31:0] m_axis_tdata,
    output reg         m_axis_tlast,
    output reg         sym_start,

    // Status / telemetry
    output reg         locked,
    output reg  signed [31:0] cfo_phase_inc,
    output reg  [31:0] corr_peak_mag,
    output reg  [31:0] sym_count
);

    // ------------------------------------------------------------------------
    // GI configuration decode
    // ------------------------------------------------------------------------
    reg [9:0]  gi_len;
    reg [11:0] n_sym;
    reg [6:0]  cp_backoff;

    always @(*) begin
        case (gi_sel)
            2'b00: begin gi_len = 10'd64;  n_sym = 12'd2112; cp_backoff = 7'd16; end
            2'b01: begin gi_len = 10'd128; n_sym = 12'd2176; cp_backoff = 7'd16; end
            2'b10: begin gi_len = 10'd256; n_sym = 12'd2304; cp_backoff = 7'd32; end
            default: begin gi_len = 10'd512; n_sym = 12'd2560; cp_backoff = 7'd48; end
        endcase
    end

    wire [11:0] n_sym_m1   = n_sym - 12'd1;
    wire [11:0] win_begin  = {2'b0, gi_len} - {5'b0, cp_backoff};
    wire [11:0] win_end    = win_begin + 12'd2047;

    // ------------------------------------------------------------------------
    // Stage 1: 2048-sample delay line (inferred Block RAM: 2x RAMB36E1)
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] delay_iq_mem [0:N_FFT-1];
    reg [10:0] delay_ptr;
    reg        delay_primed;

    reg        s1_valid;
    reg signed [15:0] s1_xi, s1_xq;
    reg [31:0]        s1_d_iq;
    // Keep boundary prevents Vivado DSP48 AREG/BREG packing from stealing delay_iq_mem's BRAM output reg
    (* keep = "true" *) wire [31:0] s1_d_iq_keep = s1_d_iq;
    wire signed [15:0] s1_di = s1_d_iq_keep[15:0];
    wire signed [15:0] s1_dq = s1_d_iq_keep[31:16];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < N_FFT; init_i = init_i + 1)
            delay_iq_mem[init_i] = 32'd0;
    end

    // Dedicated reset-free BRAM read/write block so Vivado infers RAMB36E1 (not LUTRAM)
    always @(posedge clk) begin
        if (rst_n && in_valid) begin
            s1_d_iq                 <= delay_iq_mem[delay_ptr];
            delay_iq_mem[delay_ptr] <= {in_q, in_i};
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            delay_ptr    <= 11'd0;
            delay_primed <= 1'b0;
            s1_valid     <= 1'b0;
            s1_xi        <= 16'sd0;
            s1_xq        <= 16'sd0;
        end else begin
            s1_valid <= in_valid;
            if (in_valid) begin
                s1_xi <= in_i;
                s1_xq <= in_q;
                if (delay_ptr == 11'd2047) begin
                    delay_ptr    <= 11'd0;
                    delay_primed <= 1'b1;
                end else begin
                    delay_ptr <= delay_ptr + 11'd1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Stage 2: Complex conjugate product x[n]*conj(x[n-2048]) & energy
    // ------------------------------------------------------------------------
    // Signed 16x16 -> 32-bit products; sum is 33-bit; arithmetic >> 8 -> signed 25-bit
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] prod_re_full = (s1_xi * s1_di) + (s1_xq * s1_dq);
    wire signed [32:0] prod_im_full = (s1_xq * s1_di) - (s1_xi * s1_dq);
    wire signed [32:0] pwr_x_full   = (s1_xi * s1_xi) + (s1_xq * s1_xq);
    wire signed [32:0] pwr_d_full   = (s1_di * s1_di) + (s1_dq * s1_dq);
    wire signed [33:0] pwr_avg_full = (pwr_x_full + pwr_d_full) >>> 1;
    /* verilator lint_on UNUSEDSIGNAL */

    reg        s2_valid;
    reg signed [15:0] s2_xi, s2_xq;
    reg signed [24:0] s2_pre, s2_pim;
    reg [24:0]        s2_pwr;

    always @(posedge clk) begin
        if (!rst_n) begin
            s2_valid <= 1'b0;
            s2_xi    <= 16'sd0;
            s2_xq    <= 16'sd0;
            s2_pre   <= 25'sd0;
            s2_pim   <= 25'sd0;
            s2_pwr   <= 25'd0;
        end else begin
            s2_valid <= s1_valid;
            if (s1_valid) begin
                s2_xi  <= s1_xi;
                s2_xq  <= s1_xq;
                if (delay_primed) begin
                    s2_pre <= prod_re_full[32:8];
                    s2_pim <= prod_im_full[32:8];
                    s2_pwr <= pwr_avg_full[32:8];
                end else begin
                    s2_pre <= 25'sd0;
                    s2_pim <= 25'sd0;
                    s2_pwr <= 25'd0;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Stage 3: Moving-sum window of length gi_len (64 / 128 / 256 / 512)
    // ------------------------------------------------------------------------
    // Exact integer CIC moving sum using a 512-entry circular BRAM.
    // Write at wr_ptr, read at (wr_ptr - gi_len) mod 512.
    // gi_fill_cnt gates out stale pre-reset BRAM entries for the first gi_len
    // valid samples after rst_n so soft_reset NEVER corrupts the CIC sums!
    (* ram_style = "block" *) reg [74:0] gi_win_mem [0:511];
    reg [8:0]  gi_wr_ptr;
    reg [9:0]  gi_fill_cnt;
    wire [8:0] gi_rd_ptr = gi_wr_ptr - gi_len[8:0];

    reg        s3a_valid;
    reg        s3a_old_valid;
    reg signed [15:0] s3a_xi, s3a_xq;
    reg signed [24:0] s3a_new_pre, s3a_new_pim;
    reg [24:0]        s3a_new_pwr;
    reg signed [24:0] s3a_old_pre, s3a_old_pim;
    reg [24:0]        s3a_old_pwr;

    wire signed [24:0] s3a_sub_pre = s3a_old_valid ? s3a_old_pre : 25'sd0;
    wire signed [24:0] s3a_sub_pim = s3a_old_valid ? s3a_old_pim : 25'sd0;
    wire [24:0]        s3a_sub_pwr = s3a_old_valid ? s3a_old_pwr : 25'd0;

    reg        s3_valid;
    reg signed [15:0] s3_xi, s3_xq;
    reg signed [35:0] sum_pre, sum_pim;
    reg [35:0]        sum_pwr;

    initial begin
        for (init_i = 0; init_i < 512; init_i = init_i + 1)
            gi_win_mem[init_i] = 75'd0;
    end

    // Dedicated reset-free BRAM read/write block so Vivado infers RAMB36E1
    always @(posedge clk) begin
        if (rst_n && s2_valid) begin
            {s3a_old_pwr, s3a_old_pim, s3a_old_pre} <= gi_win_mem[gi_rd_ptr];
            gi_win_mem[gi_wr_ptr]                   <= {s2_pwr, s2_pim, s2_pre};
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            gi_wr_ptr     <= 9'd0;
            gi_fill_cnt   <= 10'd0;
            s3a_valid     <= 1'b0;
            s3a_old_valid <= 1'b0;
            s3a_xi        <= 16'sd0;
            s3a_xq        <= 16'sd0;
            s3a_new_pre   <= 25'sd0;
            s3a_new_pim   <= 25'sd0;
            s3a_new_pwr   <= 25'd0;
            s3_valid      <= 1'b0;
            s3_xi         <= 16'sd0;
            s3_xq         <= 16'sd0;
            sum_pre       <= 36'sd0;
            sum_pim       <= 36'sd0;
            sum_pwr       <= 36'd0;
        end else begin
            // Cycle 3a: BRAM read old + write new
            s3a_valid <= s2_valid;
            if (s2_valid) begin
                gi_wr_ptr   <= gi_wr_ptr + 9'd1;
                if (gi_fill_cnt < gi_len) begin
                    gi_fill_cnt   <= gi_fill_cnt + 10'd1;
                    s3a_old_valid <= 1'b0;
                end else begin
                    s3a_old_valid <= 1'b1;
                end
                s3a_new_pre <= s2_pre;
                s3a_new_pim <= s2_pim;
                s3a_new_pwr <= s2_pwr;
                s3a_xi      <= s2_xi;
                s3a_xq      <= s2_xq;
            end

            // Cycle 3b: Accumulate exact moving sum
            s3_valid <= s3a_valid;
            if (s3a_valid) begin
                sum_pre <= sum_pre + $signed({{11{s3a_new_pre[24]}}, s3a_new_pre})
                                   - $signed({{11{s3a_sub_pre[24]}}, s3a_sub_pre});
                sum_pim <= sum_pim + $signed({{11{s3a_new_pim[24]}}, s3a_new_pim})
                                   - $signed({{11{s3a_sub_pim[24]}}, s3a_sub_pim});
                sum_pwr <= sum_pwr + {11'd0, s3a_new_pwr}
                                   - {11'd0, s3a_sub_pwr};
                s3_xi   <= s3a_xi;
                s3_xq   <= s3a_xq;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Stage 4: Magnitude approximation (alpha-max + beta-min) & ML metric
    // ------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    wire [35:0] abs_pre = sum_pre[35] ? (~sum_pre + 36'd1) : sum_pre;
    wire [35:0] abs_pim = sum_pim[35] ? (~sum_pim + 36'd1) : sum_pim;
    wire [35:0] mag_max = (abs_pre >= abs_pim) ? abs_pre : abs_pim;
    wire [35:0] mag_min = (abs_pre >= abs_pim) ? abs_pim : abs_pre;
    // |P| ~= max + 3/8 * min
    wire [36:0] p_mag_w = {1'b0, mag_max} + {3'b0, mag_min[35:2]} + {4'b0, mag_min[35:3]};
    // van de Beek ML metric: |P| - 0.5 * E
    wire signed [37:0] ml_metric_w = $signed({1'b0, p_mag_w}) - $signed({3'b0, sum_pwr[35:1]});
    /* verilator lint_on UNUSEDSIGNAL */

    reg        s4_valid;
    reg signed [15:0] s4_xi, s4_xq;
    reg signed [35:0] s4_pre, s4_pim;
    reg [35:0]        s4_pmag, s4_epwr;
    reg signed [31:0] s4_metric;

    always @(posedge clk) begin
        if (!rst_n) begin
            s4_valid  <= 1'b0;
            s4_xi     <= 16'sd0;
            s4_xq     <= 16'sd0;
            s4_pre    <= 36'sd0;
            s4_pim    <= 36'sd0;
            s4_pmag   <= 36'd0;
            s4_epwr   <= 36'd0;
            s4_metric <= 32'sd0;
        end else begin
            s4_valid <= s3_valid;
            if (s3_valid) begin
                s4_xi     <= s3_xi;
                s4_xq     <= s3_xq;
                s4_pre    <= sum_pre;
                s4_pim    <= sum_pim;
                s4_pmag   <= p_mag_w[35:0];
                s4_epwr   <= sum_pwr;
                s4_metric <= ml_metric_w[37:6]; // keep sign bit, scale by 1/64 for 32-bit IIR headroom
            end
        end
    end

    // ------------------------------------------------------------------------
    // Stage 5: Symbol Timing Acquisition (folded IIR BRAM) & Tracking (9-tap)
    // ------------------------------------------------------------------------
    // Folded profile BRAM: split 2048 + 512 x 32-bit signed = 2.5 RAMB36E1 (vs 4.0 unsplit, -1.5 RAMB36E1!)
    (* ram_style = "block" *) reg signed [31:0] prof_ram_lo [0:2047];
    (* ram_style = "block" *) reg signed [31:0] prof_ram_hi [0:511];
    initial begin
        for (init_i = 0; init_i < 2048; init_i = init_i + 1)
            prof_ram_lo[init_i] = 32'sd0;
        for (init_i = 0; init_i < 512; init_i = init_i + 1)
            prof_ram_hi[init_i] = 32'sd0;
    end

    reg [11:0] sym_cnt;
    reg [11:0] prev_max_idx;
    reg [11:0] cur_max_idx;
    reg signed [31:0] cur_max_val;
    reg [35:0] cur_max_pmag;
    reg [35:0] cur_max_epwr;
    reg [3:0]  confirm_cnt;
    reg [4:0]  miss_cnt;
    reg        prof_first_pass; // ignores stale prof_ram entries on 1st sweep after reset/unlock

    // 9-tap tracking profile centered at sym_cnt == n_sym_m1 (tap 4)
    // tap 0..3 -> n_sym-5 .. n_sym-2 (early -4..-1)
    // tap 4    -> n_sym-1            (on-time 0)
    // tap 5..8 -> 0 .. 3             (late +1..+4)
    reg signed [31:0] trk_prof [0:8];
    reg [35:0]        trk_center_pmag;
    reg [35:0]        trk_center_epwr;

    // Complex IIR filter of peak correlation (for clean wrap-free CFO atan2)
    reg signed [37:0] peak_iir_re, peak_iir_im;
    reg               peak_iir_init;
    reg               cfo_trig;
    reg signed [37:0] cfo_in_re, cfo_in_im;

    // Pipeline alignment for folded BRAM read (1 cycle behind s4)
    reg               s5_valid;
    reg               s5_locked;
    reg signed [15:0] s5_xi, s5_xq;
    reg signed [35:0] s5_pre, s5_pim;
    reg [35:0]        s5_pmag, s5_epwr;
    reg signed [31:0] s5_metric;
    reg [11:0]        s5_idx;
    reg signed [31:0] s5_prof_old_lo;
    reg signed [31:0] s5_prof_old_hi;
    reg               s5_prof_old_sel;
    wire signed [31:0] s5_prof_old = s5_prof_old_sel ? s5_prof_old_hi : s5_prof_old_lo;

    // Explicitly signed extensions so Verilog NEVER degrades >>> to logical shift!
    wire signed [37:0] s5_pre_ext = $signed({{2{s5_pre[35]}}, s5_pre});
    wire signed [37:0] s5_pim_ext = $signed({{2{s5_pim[35]}}, s5_pim});
    wire signed [37:0] peak_iir_re_next = peak_iir_re - (peak_iir_re >>> 3) + s5_pre_ext;
    wire signed [37:0] peak_iir_im_next = peak_iir_im - (peak_iir_im >>> 3) + s5_pim_ext;

    // Output gating signals into NCO/CORDIC rotator
    reg               rot_in_valid;
    reg signed [15:0] rot_in_i, rot_in_q;
    reg               rot_win_en;
    reg               rot_win_start;
    reg               rot_win_last;

    // Helper: check if two symbol indices are within +/-2 mod n_sym
    wire [11:0] idx_diff_fwd = (cur_max_idx >= prev_max_idx) ?
                               (cur_max_idx - prev_max_idx) :
                               (cur_max_idx + n_sym - prev_max_idx);
    wire [11:0] idx_diff_rev = (prev_max_idx >= cur_max_idx) ?
                               (prev_max_idx - cur_max_idx) :
                               (prev_max_idx + n_sym - cur_max_idx);
    wire        idx_consistent = (idx_diff_fwd <= 12'd2) || (idx_diff_rev <= 12'd2);

    // Correlation quality gate: |P| > 0.375 * E and E > minimum noise floor
    wire [35:0] thresh_search = {2'b0, cur_max_epwr[35:2]} + {3'b0, cur_max_epwr[35:3]};
    wire        peak_strong   = (cur_max_val > 32'sd0) && (cur_max_epwr > 36'd256) && (cur_max_pmag > thresh_search);

    wire [35:0] thresh_track  = {2'b0, trk_center_epwr[35:2]} + {3'b0, trk_center_epwr[35:3]};
    wire        track_strong  = (trk_center_epwr > 36'd256) && (trk_center_pmag > thresh_track);

    // Combinational argmax over the 9-tap tracking window
    reg [3:0]         trk_best_tap;
    reg signed [31:0] trk_best_val;
    integer t_i;
    always @(*) begin
        trk_best_tap = 4'd4;
        trk_best_val = trk_prof[4];
        for (t_i = 0; t_i < 9; t_i = t_i + 1) begin
            if (trk_prof[t_i] > trk_best_val) begin
                trk_best_val = trk_prof[t_i];
                trk_best_tap = t_i[3:0];
            end
        end
    end

    // Folded IIR update value (zeros stale prof_ram entries on first pass)
    wire signed [31:0] s5_prof_old_eff = prof_first_pass ? 32'sd0 : s5_prof_old;
    wire signed [31:0] s5_prof_new     = s5_prof_old_eff - (s5_prof_old_eff >>> 3) + s5_metric;

    // Dedicated reset-free Simple Dual-Port BRAM blocks for prof_ram_lo (2x RAMB36) + prof_ram_hi (1x RAMB18)
    always @(posedge clk) begin
        if (rst_n && s4_valid) begin
            s5_prof_old_sel <= sym_cnt[11];
            if (!sym_cnt[11])
                s5_prof_old_lo <= prof_ram_lo[sym_cnt[10:0]];
            else
                s5_prof_old_hi <= prof_ram_hi[sym_cnt[8:0]];
        end
        if (rst_n && s5_valid && !s5_locked) begin
            if (!s5_idx[11])
                prof_ram_lo[s5_idx[10:0]] <= s5_prof_new;
            else
                prof_ram_hi[s5_idx[8:0]] <= s5_prof_new;
        end
    end

    // Pending +/-1 timing adjustment during tracking (executed at sym_cnt == 5)
    reg signed [1:0]  pending_slip; // -1 = shrink symbol (skip 1), +1 = stretch symbol (hold 1)
    reg               hold_active;
    reg               emit_en;      // armed only at a clean win_begin boundary after lock

    integer k_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            sym_cnt         <= 12'd0;
            prev_max_idx    <= 12'd0;
            cur_max_idx     <= 12'd0;
            cur_max_val     <= -32'sd2147483647;
            cur_max_pmag    <= 36'd0;
            cur_max_epwr    <= 36'd0;
            confirm_cnt     <= 4'd0;
            miss_cnt        <= 5'd0;
            prof_first_pass <= 1'b1;
            locked          <= 1'b0;
            corr_peak_mag   <= 32'd0;
            sym_count       <= 32'd0;
            peak_iir_re     <= 38'sd0;
            peak_iir_im     <= 38'sd0;
            peak_iir_init   <= 1'b0;
            cfo_trig        <= 1'b0;
            cfo_in_re       <= 38'sd0;
            cfo_in_im       <= 38'sd0;
            s5_valid        <= 1'b0;
            s5_locked       <= 1'b0;
            s5_xi           <= 16'sd0;
            s5_xq           <= 16'sd0;
            s5_pre          <= 36'sd0;
            s5_pim          <= 36'sd0;
            s5_pmag         <= 36'd0;
            s5_epwr         <= 36'd0;
            s5_metric       <= 32'sd0;
            s5_idx          <= 12'd0;
            rot_in_valid    <= 1'b0;
            rot_in_i        <= 16'sd0;
            rot_in_q        <= 16'sd0;
            rot_win_en      <= 1'b0;
            rot_win_start   <= 1'b0;
            rot_win_last    <= 1'b0;
            pending_slip    <= 2'sd0;
            hold_active     <= 1'b0;
            emit_en         <= 1'b0;
            trk_center_pmag <= 36'd0;
            trk_center_epwr <= 36'd0;
            for (k_i = 0; k_i < 9; k_i = k_i + 1)
                trk_prof[k_i] <= 32'sd0;
        end else begin
            cfo_trig     <= 1'b0;
            rot_in_valid <= 1'b0;

            // Cycle 4 -> 5: Advance sym_cnt & latch metadata aligned with prof_ram BRAM read
            s5_valid <= s4_valid;
            if (s4_valid) begin
                s5_locked   <= locked;
                s5_xi       <= s4_xi;
                s5_xq       <= s4_xq;
                s5_pre      <= s4_pre;
                s5_pim      <= s4_pim;
                s5_pmag     <= s4_pmag;
                s5_epwr     <= s4_epwr;
                s5_metric   <= s4_metric;
                s5_idx      <= sym_cnt;

                // Advance sym_cnt (handling lock snap & +/-1 SFO slip cleanly)
                if (!locked) begin
                    if (sym_cnt == n_sym_m1) begin
                        if (peak_strong && idx_consistent && (confirm_cnt >= 4'd5)) begin
                            // Lock! Align next peak directly to n_sym_m1
                            locked        <= 1'b1;
                            emit_en       <= 1'b0;
                            sym_cnt       <= n_sym_m1 - cur_max_idx;
                            confirm_cnt   <= 4'd0;
                            miss_cnt      <= 5'd0;
                            peak_iir_init <= 1'b0;
                            pending_slip  <= 2'sd0;
                            hold_active   <= 1'b0;
                            for (k_i = 0; k_i < 9; k_i = k_i + 1)
                                trk_prof[k_i] <= 32'sd0;
                        end else begin
                            sym_cnt <= 12'd0;
                        end
                    end else begin
                        sym_cnt <= sym_cnt + 12'd1;
                    end
                end else begin
                    // Locked mode
                    if (sym_cnt == 12'd5 && pending_slip != 2'sd0) begin
                        if (pending_slip == 2'sd1) begin
                            // Stretch symbol by +1 sample (hold sym_cnt at 5 once)
                            if (!hold_active) begin
                                hold_active <= 1'b1;
                                sym_cnt     <= 12'd5;
                            end else begin
                                hold_active  <= 1'b0;
                                pending_slip <= 2'sd0;
                                sym_cnt      <= 12'd6;
                            end
                        end else begin
                            // Shrink symbol by -1 sample (skip 6 -> jump to 7)
                            pending_slip <= 2'sd0;
                            sym_cnt      <= 12'd7;
                        end
                    end else if (sym_cnt == n_sym_m1) begin
                        sym_cnt <= 12'd0;
                    end else begin
                        sym_cnt <= sym_cnt + 12'd1;
                    end
                end
            end

            // Cycle 5: Process profile, tracking, CFO latch, and emit to rotator
            if (s5_valid) begin
                // Arm emission only at a clean win_begin boundary once locked
                if (!s5_locked) begin
                    emit_en <= 1'b0;
                end else if (s5_idx == win_begin) begin
                    emit_en <= 1'b1;
                end

                // Forward sample + window gating to NCO/CORDIC rotator
                rot_in_valid  <= 1'b1;
                rot_in_i      <= s5_xi;
                rot_in_q      <= s5_xq;
                rot_win_en    <= s5_locked && (emit_en || (s5_idx == win_begin)) &&
                                 (s5_idx >= win_begin) && (s5_idx <= win_end);
                rot_win_start <= s5_locked && (s5_idx == win_begin);
                rot_win_last  <= s5_locked && emit_en && (s5_idx == win_end);

                if (s5_locked && emit_en && (s5_idx == win_end))
                    sym_count <= sym_count + 32'd1;

                if (!s5_locked) begin
                    // Track maximum across the symbol sweep
                    if (s5_idx == 12'd0) begin
                        cur_max_val  <= s5_prof_new;
                        cur_max_idx  <= 12'd0;
                        cur_max_pmag <= s5_pmag;
                        cur_max_epwr <= s5_epwr;
                    end else if (s5_prof_new > cur_max_val) begin
                        cur_max_val  <= s5_prof_new;
                        cur_max_idx  <= s5_idx;
                        cur_max_pmag <= s5_pmag;
                        cur_max_epwr <= s5_epwr;
                    end

                    // End-of-sweep evaluation
                    if (s5_idx == n_sym_m1) begin
                        prof_first_pass <= 1'b0;
                        corr_peak_mag   <= (|cur_max_pmag[35:32]) ? 32'hFFFF_FFFF : cur_max_pmag[31:0];
                        if (peak_strong) begin
                            if (idx_consistent) begin
                                if (confirm_cnt < 4'd15)
                                    confirm_cnt <= confirm_cnt + 4'd1;
                            end else begin
                                confirm_cnt <= 4'd1;
                            end
                            prev_max_idx <= cur_max_idx;
                        end else begin
                            confirm_cnt <= 4'd0;
                        end
                    end
                end else begin
                    // Locked mode: update 9-tap centered tracker
                    if (s5_idx >= (n_sym - 12'd5)) begin
                        // taps 0..4
                        case (s5_idx - (n_sym - 12'd5))
                            12'd0: trk_prof[0] <= trk_prof[0] - (trk_prof[0] >>> 4) + s5_metric;
                            12'd1: trk_prof[1] <= trk_prof[1] - (trk_prof[1] >>> 4) + s5_metric;
                            12'd2: trk_prof[2] <= trk_prof[2] - (trk_prof[2] >>> 4) + s5_metric;
                            12'd3: trk_prof[3] <= trk_prof[3] - (trk_prof[3] >>> 4) + s5_metric;
                            12'd4: begin
                                trk_prof[4]     <= trk_prof[4] - (trk_prof[4] >>> 4) + s5_metric;
                                trk_center_pmag <= s5_pmag;
                                trk_center_epwr <= s5_epwr;
                                corr_peak_mag   <= (|s5_pmag[35:32]) ? 32'hFFFF_FFFF : s5_pmag[31:0];

                                // Update complex peak IIR & trigger CORDIC atan2
                                if (!peak_iir_init) begin
                                    peak_iir_re   <= s5_pre_ext;
                                    peak_iir_im   <= s5_pim_ext;
                                    cfo_in_re     <= s5_pre_ext;
                                    cfo_in_im     <= s5_pim_ext;
                                    peak_iir_init <= 1'b1;
                                end else begin
                                    peak_iir_re <= peak_iir_re_next;
                                    peak_iir_im <= peak_iir_im_next;
                                    cfo_in_re   <= peak_iir_re_next;
                                    cfo_in_im   <= peak_iir_im_next;
                                end
                                cfo_trig <= 1'b1;
                            end
                            default: ;
                        endcase
                    end else if (s5_idx <= 12'd3) begin
                        // taps 5..8
                        case (s5_idx)
                            12'd0: trk_prof[5] <= trk_prof[5] - (trk_prof[5] >>> 4) + s5_metric;
                            12'd1: trk_prof[6] <= trk_prof[6] - (trk_prof[6] >>> 4) + s5_metric;
                            12'd2: trk_prof[7] <= trk_prof[7] - (trk_prof[7] >>> 4) + s5_metric;
                            12'd3: trk_prof[8] <= trk_prof[8] - (trk_prof[8] >>> 4) + s5_metric;
                            default: ;
                        endcase
                    end else if (s5_idx == 12'd4) begin
                        // Evaluate 9-tap tracker & lock health
                        if (!track_strong) begin
                            if (miss_cnt >= 5'd16) begin
                                locked          <= 1'b0;
                                prof_first_pass <= 1'b1;
                                confirm_cnt     <= 4'd0;
                                miss_cnt        <= 5'd0;
                            end else begin
                                miss_cnt <= miss_cnt + 5'd1;
                            end
                        end else begin
                            miss_cnt <= 5'd0;
                            // Schedule +/-1 sample slip if peak moved off center tap 4
                            if (trk_best_tap > 4'd4) begin
                                pending_slip <= 2'sd1; // peak is late -> stretch symbol
                                for (k_i = 0; k_i < 8; k_i = k_i + 1)
                                    trk_prof[k_i] <= trk_prof[k_i + 1];
                                trk_prof[8] <= 32'sd0;
                            end else if (trk_best_tap < 4'd4) begin
                                pending_slip <= -2'sd1; // peak is early -> shrink symbol
                                for (k_i = 8; k_i > 0; k_i = k_i - 1)
                                    trk_prof[k_i] <= trk_prof[k_i - 1];
                                trk_prof[0] <= 32'sd0;
                            end
                        end
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Stage 6: Iterative 16-cycle CORDIC Vectoring (atan2 for Fractional CFO)
    // ------------------------------------------------------------------------
    // Angle units: signed 32-bit full turn (2^32 = 2*pi rad).
    // atan(2^-i) * 2^32 / (2*pi)
    function [31:0] cordic_atan;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  cordic_atan = 32'h2000_0000;
                4'd1:  cordic_atan = 32'h12E4_051E;
                4'd2:  cordic_atan = 32'h09FB_385B;
                4'd3:  cordic_atan = 32'h0511_11D4;
                4'd4:  cordic_atan = 32'h028B_0D43;
                4'd5:  cordic_atan = 32'h0145_D7E1;
                4'd6:  cordic_atan = 32'h00A2_F61E;
                4'd7:  cordic_atan = 32'h0051_7CC5;
                4'd8:  cordic_atan = 32'h0028_BE53;
                4'd9:  cordic_atan = 32'h0014_5F2F;
                4'd10: cordic_atan = 32'h000A_2F98;
                4'd11: cordic_atan = 32'h0005_17CC;
                4'd12: cordic_atan = 32'h0002_8BE6;
                4'd13: cordic_atan = 32'h0001_45F3;
                4'd14: cordic_atan = 32'h0000_A2FA;
                default: cordic_atan = 32'h0000_517D;
            endcase
        end
    endfunction

    reg               vec_busy;
    reg [3:0]         vec_step;
    reg signed [39:0] vec_x, vec_y;
    reg signed [31:0] vec_z;

    wire signed [39:0] cfo_in_re_ext = $signed({{2{cfo_in_re[37]}}, cfo_in_re});
    wire signed [39:0] cfo_in_im_ext = $signed({{2{cfo_in_im[37]}}, cfo_in_im});

    always @(posedge clk) begin
        if (!rst_n) begin
            vec_busy      <= 1'b0;
            vec_step      <= 4'd0;
            vec_x         <= 40'sd0;
            vec_y         <= 40'sd0;
            vec_z         <= 32'sd0;
            cfo_phase_inc <= 32'sd0;
        end else if (cfo_trig) begin
            vec_busy <= 1'b1;
            vec_step <= 4'd0;
            // Quadrant pre-rotation into right half-plane (vec_x >= 0)
            if (cfo_in_re < 38'sd0) begin
                if (cfo_in_im >= 38'sd0) begin
                    vec_x <= cfo_in_im_ext;
                    vec_y <= -cfo_in_re_ext;
                    vec_z <= 32'sh4000_0000; // +pi/2
                end else begin
                    vec_x <= -cfo_in_im_ext;
                    vec_y <= cfo_in_re_ext;
                    vec_z <= -32'sh4000_0000; // -pi/2
                end
            end else begin
                vec_x <= cfo_in_re_ext;
                vec_y <= cfo_in_im_ext;
                vec_z <= 32'sd0;
            end
        end else if (vec_busy) begin
            if (vec_y >= 40'sd0) begin
                vec_x <= vec_x + (vec_y >>> vec_step);
                vec_y <= vec_y - (vec_x >>> vec_step);
                vec_z <= vec_z + $signed(cordic_atan(vec_step));
            end else begin
                vec_x <= vec_x - (vec_y >>> vec_step);
                vec_y <= vec_y + (vec_x >>> vec_step);
                vec_z <= vec_z - $signed(cordic_atan(vec_step));
            end

            if (vec_step == 4'd15) begin
                vec_busy <= 1'b0;
                // Final step angle (combinational lookahead for exact last iteration)
                if (vec_y >= 40'sd0)
                    cfo_phase_inc <= (vec_z + $signed(cordic_atan(4'd15))) >>> 11;
                else
                    cfo_phase_inc <= (vec_z - $signed(cordic_atan(4'd15))) >>> 11;
            end else begin
                vec_step <= vec_step + 4'd1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Stage 7: 32-bit NCO + 16-Stage Pipelined CORDIC Rotator (CFO Derotator)
    // ------------------------------------------------------------------------
    // Multiply input x[n] by exp(-j * theta[n]), where theta[n+1] = theta[n] + cfo_phase_inc
    // Equivalently accumulate nco_phase <= nco_phase - cfo_phase_inc and rotate by +nco_phase.
    reg signed [31:0] nco_phase;

    reg signed [19:0] rot_x [0:16];
    reg signed [19:0] rot_y [0:16];
    reg signed [31:0] rot_z [0:16];
    reg               rot_v [0:16];
    reg               rot_s [0:16];
    reg               rot_l [0:16];

    wire signed [19:0] in_x_ext = {{2{rot_in_i[15]}}, rot_in_i, 2'b00};
    wire signed [19:0] in_y_ext = {{2{rot_in_q[15]}}, rot_in_q, 2'b00};

    integer st;
    always @(posedge clk) begin
        if (!rst_n) begin
            nco_phase <= 32'sd0;
            for (st = 0; st <= 16; st = st + 1) begin
                rot_x[st] <= 20'sd0;
                rot_y[st] <= 20'sd0;
                rot_z[st] <= 32'sd0;
                rot_v[st] <= 1'b0;
                rot_s[st] <= 1'b0;
                rot_l[st] <= 1'b0;
            end
        end else begin
            // Stage 0: Quadrant pre-rotation
            rot_v[0] <= rot_in_valid && rot_win_en;
            rot_s[0] <= rot_in_valid && rot_win_start;
            rot_l[0] <= rot_in_valid && rot_win_last;
            if (rot_in_valid) begin
                nco_phase <= nco_phase - cfo_phase_inc;
                case (nco_phase[31:30])
                    2'b01: begin // [+90, +180) -> pre-rotate +90 deg
                        rot_x[0] <= -in_y_ext;
                        rot_y[0] <=  in_x_ext;
                        rot_z[0] <=  nco_phase - 32'sh4000_0000;
                    end
                    2'b10: begin // [-180, -90) -> pre-rotate -90 deg
                        rot_x[0] <=  in_y_ext;
                        rot_y[0] <= -in_x_ext;
                        rot_z[0] <=  nco_phase + 32'sh4000_0000;
                    end
                    default: begin // [-90, +90)
                        rot_x[0] <= in_x_ext;
                        rot_y[0] <= in_y_ext;
                        rot_z[0] <= nco_phase;
                    end
                endcase
            end

            // Stages 1..16: Pipelined CORDIC rotation iterations 0..15
            for (st = 0; st < 16; st = st + 1) begin
                rot_v[st + 1] <= rot_v[st];
                rot_s[st + 1] <= rot_s[st];
                rot_l[st + 1] <= rot_l[st];
                if (!rot_z[st][31]) begin
                    rot_x[st + 1] <= rot_x[st] - (rot_y[st] >>> st);
                    rot_y[st + 1] <= rot_y[st] + (rot_x[st] >>> st);
                    rot_z[st + 1] <= rot_z[st] - $signed(cordic_atan(st[3:0]));
                end else begin
                    rot_x[st + 1] <= rot_x[st] + (rot_y[st] >>> st);
                    rot_y[st + 1] <= rot_y[st] - (rot_x[st] >>> st);
                    rot_z[st + 1] <= rot_z[st] + $signed(cordic_atan(st[3:0]));
                end
            end
        end
    end

    // Stage 8: CORDIC inverse gain scaling (K = 0.607252935 ~= 19898 / 32768) & saturate
    localparam signed [15:0] CORDIC_K = 16'sd19898;

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [35:0] gain_x_rnd = (rot_x[16] * CORDIC_K) + 36'sd65536;
    wire signed [35:0] gain_y_rnd = (rot_y[16] * CORDIC_K) + 36'sd65536;
    /* verilator lint_on UNUSEDSIGNAL */
    // Shift right by 17 (15 for CORDIC_K + 2 fractional bits) with rounding
    wire signed [18:0] rnd_x  = gain_x_rnd[35:17];
    wire signed [18:0] rnd_y  = gain_y_rnd[35:17];

    function signed [15:0] sat16;
        input signed [18:0] val;
        begin
            if (val > 19'sd32767)
                sat16 = 16'sd32767;
            else if (val < -19'sd32768)
                sat16 = -16'sd32768;
            else
                sat16 = val[15:0];
        end
    endfunction

    // Stage 9: Adaptive circular shift by cp_wrap (0..60 samples) before RX FFT.
    // Preserves full post-cursor ISI backoff protection while tracking any TX
    // edge-window shift (win_sel=0/1/2) or multipath centroid to 0.0 deg slope!
    (* ram_style = "distributed" *) reg [31:0] cp_buf [0:63];
    reg [1:0]  cp_prev_gi;
    reg [5:0]  cp_wrap;
    reg [10:0] cp_in_cnt;
    reg [6:0]  cp_sym_bo;
    reg        cp_drain;
    reg [6:0]  cp_drain_cnt;

    wire [31:0] rot_out_iq = {sat16(rnd_y), sat16(rnd_x)};
    wire [6:0]  cur_bo     = rot_s[16] ? {1'b0, cp_wrap} : cp_sym_bo;
    wire [10:0] cur_in_pos = rot_s[16] ? 11'd0           : cp_in_cnt;

    always @(posedge clk) begin
        if (!rst_n) begin
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= 32'd0;
            m_axis_tlast  <= 1'b0;
            sym_start     <= 1'b0;
            cp_prev_gi    <= 2'd0;
            cp_wrap       <= 6'd16;
            cp_in_cnt     <= 11'd0;
            cp_sym_bo     <= 7'd16;
            cp_drain      <= 1'b0;
            cp_drain_cnt  <= 7'd0;
        end else begin
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
            sym_start     <= 1'b0;

            cp_prev_gi <= gi_sel;
            if (!locked || (gi_sel != cp_prev_gi)) begin
                cp_wrap <= cp_backoff[5:0];
            end else if (cp_wrap_step == 2'sd1) begin
                if (cp_wrap < 6'd60)
                    cp_wrap <= cp_wrap + 6'd1;
            end else if (cp_wrap_step == -2'sd1) begin
                if (cp_wrap > 6'd0)
                    cp_wrap <= cp_wrap - 6'd1;
            end

            if (rot_v[16]) begin
                if (rot_s[16]) begin
                    cp_sym_bo <= {1'b0, cp_wrap};
                    cp_in_cnt <= 11'd1;
                    cp_drain  <= 1'b0;
                end else begin
                    cp_in_cnt <= cp_in_cnt + 11'd1;
                end

                if (cur_bo == 7'd0) begin
                    m_axis_tvalid <= 1'b1;
                    m_axis_tdata  <= rot_out_iq;
                    sym_start     <= rot_s[16];
                    m_axis_tlast  <= rot_l[16];
                end else begin
                    if (cur_in_pos < {4'd0, cur_bo}) begin
                        cp_buf[cur_in_pos[5:0]] <= rot_out_iq;
                    end else begin
                        m_axis_tvalid <= 1'b1;
                        m_axis_tdata  <= rot_out_iq;
                        sym_start     <= (cur_in_pos == {4'd0, cur_bo});
                    end

                    if (rot_l[16]) begin
                        cp_drain     <= 1'b1;
                        cp_drain_cnt <= 7'd0;
                    end
                end
            end else if (cp_drain) begin
                m_axis_tvalid <= 1'b1;
                m_axis_tdata  <= cp_buf[cp_drain_cnt[5:0]];
                if ((cp_drain_cnt + 7'd1) >= cp_sym_bo) begin
                    m_axis_tlast <= 1'b1;
                    cp_drain     <= 1'b0;
                end else begin
                    cp_drain_cnt <= cp_drain_cnt + 7'd1;
                end
            end
        end
    end

endmodule

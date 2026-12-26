`timescale 1ns / 1ps

// ============================================================================
// Block 3: DVB-T 2K Integer CFO Finder + Scattered/Continual Pilot Equalizer
// ============================================================================
// Accepts natural-order 2048-pt FFT frames from Xilinx xfft (tdata={Im,Re}),
// performs:
//   1. Free fftshift on write via (wr_cnt ^ 11'd1024) into ping-pong BRAMs
//   2. Integer CFO search across [-32, +31] carriers (+/-107 kHz) using
//      temporal correlation of the 45 continual pilots over 15 symbol diffs
//   3. Scattered-pilot l mod 4 sync (4 symbols) via +2.5 dB boosted pilot power
//   4. Single-symbol scattered-pilot channel estimate, optionally smoothed across
//      frequency in-line while the pilots are extracted (sp_smooth: off / 3 / 5 / 7
//      taps, power-of-2 FIR, no extra cycles), then linear interpolation + divider-free
//      CSI-weighted matched-filter QPSK equalization: Z = Y[k] * conj(H[k])
//   5. Automatic power-of-2 barrel-shift AGC to signed 8-bit soft bits [-127..127]
// Emits exactly 1512 data-carrier soft pairs (out_re, out_im) per OFDM symbol.
// ============================================================================

module pilot_eq #(
    parameter integer FFT_IN_BITREV   = 0,
    parameter integer USE_EXT_FFT_MEM = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Upstream lock from gi_sync (dropping gi_locked resets acquisition)
    input  wire        gi_locked,

    // Pilot channel-estimate smoothing across frequency, latched per symbol:
    //   0 = off (original estimator), 1 = [1 2 1]/4, 2 = [1 2 2 2 1]/8, 3 = [1 2 3 4 3 2 1]/16
    input  wire [1:0]  sp_smooth,

    // Data-carrier constellation for the soft demapper (dvbt_qam_demap.v):
    //   0 = QPSK, 1 = 16-QAM, 2 = 64-QAM (3 = QPSK)
    input  wire [1:0]  constel,
    // 1 = code rate 3/4 or higher: 16/64-QAM LLRs get a further gain of 2
    input  wire        llr_hi_rate,

    // Natural-order 2K FFT stream (tdata = {Im[15:0], Re[15:0]})
    input  wire        s_axis_tvalid,
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tlast,

    // Equalized CSI-weighted soft bits (1512 carriers/symbol)
    output reg         out_valid,
    output reg  signed [7:0] out_re,
    output reg  signed [7:0] out_im,
    // Per-carrier LLRs {y5, y4, y3, y2, y1, y0}, 8-bit signed each, positive = bit 0
    output reg  [47:0] out_llr,
    output reg  [10:0] out_q,
    output reg         out_sym_odd,
    output reg         out_last,

    // Status / telemetry
    output reg         eq_locked,
    output reg  signed [6:0] icfo_shift,
    output reg  [1:0]  l_mod4_out,
    output reg  [4:0]  agc_shift_out,

    // MER telemetry: three sums over MER_SYMS data symbols, updated together
    output reg  [31:0] mer_sum_zz,
    output reg  [31:0] mer_sum_zh,
    output reg  [31:0] mer_sum_hh,
    output reg  [15:0] mer_count,

    // TPS telemetry: last 68 differentially decoded TPS bits (newest in bit 0)
    output reg  [67:0] tps_bits,
    output reg  [6:0]  tps_weak,
    output reg  [15:0] tps_count,

    // Closed-loop circular CP wrap step to gi_sync (+1 / -1 / 0 samples per symbol)
    output reg  signed [1:0] cp_wrap_step,

    // Live 54-bin in-band channel tilt & per-bin MER tap (writes 4 words/bin to TDP BRAM)
    output reg         ch_tap_we,
    output reg  [7:0]  ch_tap_addr,
    output reg  [31:0] ch_tap_wdata,
    output reg  [15:0] ch_tap_seq,

    // Optional external shared 4096x32 FFT BRAM (USE_EXT_FFT_MEM=1 shares with DVB-T2 RX)
    output wire        ext_fft_wr_en,
    output wire [11:0] ext_fft_wr_addr,
    output wire [31:0] ext_fft_wr_data,
    output wire [11:0] ext_fft_rd_addr,
    input  wire [31:0] ext_fft_rd_data
);

    localparam integer K_MAX = 1704;

    // ------------------------------------------------------------------------
    // ETSI EN 300 744 2K Tables: Continual Pilots (45), CP|TPS mask (62), PRBS
    // ------------------------------------------------------------------------
    function [10:0] cp_index;
        input [5:0] idx;
        begin
            case (idx)
                6'd0:  cp_index = 11'd0;    6'd1:  cp_index = 11'd48;   6'd2:  cp_index = 11'd54;
                6'd3:  cp_index = 11'd87;   6'd4:  cp_index = 11'd141;  6'd5:  cp_index = 11'd156;
                6'd6:  cp_index = 11'd192;  6'd7:  cp_index = 11'd201;  6'd8:  cp_index = 11'd255;
                6'd9:  cp_index = 11'd279;  6'd10: cp_index = 11'd282;  6'd11: cp_index = 11'd333;
                6'd12: cp_index = 11'd432;  6'd13: cp_index = 11'd450;  6'd14: cp_index = 11'd483;
                6'd15: cp_index = 11'd525;  6'd16: cp_index = 11'd531;  6'd17: cp_index = 11'd618;
                6'd18: cp_index = 11'd636;  6'd19: cp_index = 11'd714;  6'd20: cp_index = 11'd759;
                6'd21: cp_index = 11'd765;  6'd22: cp_index = 11'd780;  6'd23: cp_index = 11'd804;
                6'd24: cp_index = 11'd873;  6'd25: cp_index = 11'd888;  6'd26: cp_index = 11'd918;
                6'd27: cp_index = 11'd939;  6'd28: cp_index = 11'd942;  6'd29: cp_index = 11'd969;
                6'd30: cp_index = 11'd984;  6'd31: cp_index = 11'd1050; 6'd32: cp_index = 11'd1101;
                6'd33: cp_index = 11'd1107; 6'd34: cp_index = 11'd1110; 6'd35: cp_index = 11'd1137;
                6'd36: cp_index = 11'd1140; 6'd37: cp_index = 11'd1146; 6'd38: cp_index = 11'd1206;
                6'd39: cp_index = 11'd1269; 6'd40: cp_index = 11'd1323; 6'd41: cp_index = 11'd1377;
                6'd42: cp_index = 11'd1491; 6'd43: cp_index = 11'd1683; default: cp_index = 11'd1704;
            endcase
        end
    endfunction

    function is_cp_or_tps;
        input [10:0] k;
        begin
            case (k)
                // 45 Continual Pilots
                11'd0,    11'd48,   11'd54,   11'd87,   11'd141,  11'd156,  11'd192,  11'd201,  11'd255,
                11'd279,  11'd282,  11'd333,  11'd432,  11'd450,  11'd483,  11'd525,  11'd531,  11'd618,
                11'd636,  11'd714,  11'd759,  11'd765,  11'd780,  11'd804,  11'd873,  11'd888,  11'd918,
                11'd939,  11'd942,  11'd969,  11'd984,  11'd1050, 11'd1101, 11'd1107, 11'd1110, 11'd1137,
                11'd1140, 11'd1146, 11'd1206, 11'd1269, 11'd1323, 11'd1377, 11'd1491, 11'd1683, 11'd1704,
                // 17 TPS Carriers
                11'd34,   11'd50,   11'd209,  11'd346,  11'd413,  11'd569,  11'd595,  11'd688,  11'd790,
                11'd901,  11'd1073, 11'd1219, 11'd1262, 11'd1286, 11'd1469, 11'd1594, 11'd1687:
                    is_cp_or_tps = 1'b1;
                default:
                    is_cp_or_tps = 1'b0;
            endcase
        end
    endfunction

    // Index 0..16 of a TPS carrier, 31 for any other carrier
    function [4:0] tps_idx;
        input [10:0] k;
        begin
            case (k)
                11'd34:   tps_idx = 5'd0;   11'd50:   tps_idx = 5'd1;   11'd209:  tps_idx = 5'd2;
                11'd346:  tps_idx = 5'd3;   11'd413:  tps_idx = 5'd4;   11'd569:  tps_idx = 5'd5;
                11'd595:  tps_idx = 5'd6;   11'd688:  tps_idx = 5'd7;   11'd790:  tps_idx = 5'd8;
                11'd901:  tps_idx = 5'd9;   11'd1073: tps_idx = 5'd10;  11'd1219: tps_idx = 5'd11;
                11'd1262: tps_idx = 5'd12;  11'd1286: tps_idx = 5'd13;  11'd1469: tps_idx = 5'd14;
                11'd1594: tps_idx = 5'd15;  11'd1687: tps_idx = 5'd16;
                default:  tps_idx = 5'd31;
            endcase
        end
    endfunction

    // Linear interpolation weight round(d * 256 / 12) for d = 0..11
    function [8:0] interp_w;
        input [3:0] d;
        begin
            case (d)
                4'd0:  interp_w = 9'd0;
                4'd1:  interp_w = 9'd21;
                4'd2:  interp_w = 9'd43;
                4'd3:  interp_w = 9'd64;
                4'd4:  interp_w = 9'd85;
                4'd5:  interp_w = 9'd107;
                4'd6:  interp_w = 9'd128;
                4'd7:  interp_w = 9'd149;
                4'd8:  interp_w = 9'd171;
                4'd9:  interp_w = 9'd192;
                4'd10: interp_w = 9'd213;
                default: interp_w = 9'd235;
            endcase
        end
    endfunction

    // PRBS table prbs_neg[0:2047]
    reg prbs_neg [0:2047];
    `include "dvbt_2k_prbs_init.vh"

    // ------------------------------------------------------------------------
    // Ping-pong FFT symbol buffer (internal or shared external 4K x 32 BRAM) + prev_mem + icfo_acc
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] prev_mem [0:2047];
    (* ram_style = "block" *) reg [47:0] icfo_acc [0:2047]; // {acc_im[23:0], acc_re[23:0]}

    integer init_i;
    initial begin
        for (init_i = 0; init_i < 2048; init_i = init_i + 1) begin
            prev_mem[init_i] = 32'd0;
            icfo_acc[init_i] = 48'd0;
        end
    end

    // Scattered pilot buffer per symbol (up to 143 pilots: p = 0..142):
    // Single 256x32 reset-free SDP Block RAM (1x RAMB18E1 = 0.5 BRAM36) replaces
    // dual async LUT/FF arrays, reclaiming ~5,000-7,000 LUTs & ~5,000+ FFs!
    (* ram_style = "block" *) reg [31:0] sp_mem [0:255];
    initial begin
        for (init_i = 0; init_i < 256; init_i = init_i + 1)
            sp_mem[init_i] = 32'd0;
    end

    // One smoothing tap: centre-weighted power-of-2 FIR over 3/5/7 consecutive pilots
    // (a0 = newest). Rounded arithmetic shift; the weights sum to 4/8/16 so the result
    // always fits back in 16 bits.
    function signed [15:0] sp_smooth_comp;
        input [1:0]         sel;
        input signed [15:0] a0, a1, a2, a3, a4, a5, a6;
        reg signed [20:0] e0, e1, e2, e3, e4, e5, e6;
        /* verilator lint_off UNUSEDSIGNAL */
        reg signed [20:0] acc;   // only [15:0] is used: the weights sum to 4/8/16
        /* verilator lint_on UNUSEDSIGNAL */
        begin
            e0 = {{5{a0[15]}}, a0}; e1 = {{5{a1[15]}}, a1}; e2 = {{5{a2[15]}}, a2};
            e3 = {{5{a3[15]}}, a3}; e4 = {{5{a4[15]}}, a4}; e5 = {{5{a5[15]}}, a5};
            e6 = {{5{a6[15]}}, a6};
            case (sel)
                2'd1:    acc = (e0 + (e1 <<< 1) + e2 + 21'sd2) >>> 2;
                2'd2:    acc = (e0 + ((e1 + e2 + e3) <<< 1) + e4 + 21'sd4) >>> 3;
                default: acc = (e0 + (e1 <<< 1) + (e2 + (e2 <<< 1)) + (e3 <<< 2)
                                + (e4 + (e4 <<< 1)) + (e5 <<< 1) + e6 + 21'sd8) >>> 4;
            endcase
            sp_smooth_comp = acc[15:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // FSM States
    // ------------------------------------------------------------------------
    localparam [2:0] ST_ICFO_ACC    = 3'd0;
    localparam [2:0] ST_ICFO_SRCH   = 3'd1;
    localparam [2:0] ST_SP_SYNC     = 3'd2;
    localparam [2:0] ST_RUN_SP      = 3'd3;
    localparam [2:0] ST_RUN_SP_TAIL = 3'd4;
    localparam [2:0] ST_RUN_EQ      = 3'd5;
    localparam [2:0] ST_RUN_IDLE    = 3'd6;

    reg [2:0]  state;
    reg [10:0] wr_cnt;
    reg        wr_bank;
    reg        rd_bank;
    reg        sym_ready;
    reg [4:0]  acc_sym_cnt;

    // ------------------------------------------------------------------------
    // Incoming FFT Write + Inline Temporal Correlation Accumulator (ST_ICFO_ACC)
    // ------------------------------------------------------------------------
    wire [10:0] wr_cnt_nat = (FFT_IN_BITREV != 0) ?
        {wr_cnt[0], wr_cnt[1], wr_cnt[2], wr_cnt[3], wr_cnt[4], wr_cnt[5],
         wr_cnt[6], wr_cnt[7], wr_cnt[8], wr_cnt[9], wr_cnt[10]} : wr_cnt;
    wire [10:0] wr_addr = wr_cnt_nat ^ 11'd1024; // natural order -> fftshift!

    // 1-cycle pipelined read of prev_mem & icfo_acc for ST_ICFO_ACC
    reg        acc_p1_en;
    reg        acc_p1_clr;
    reg [10:0] acc_p1_addr;
    reg [31:0] acc_p1_cur;
    reg [31:0] acc_p1_prev;

    wire signed [15:0] p1_cr = acc_p1_cur[15:0];
    wire signed [15:0] p1_ci = acc_p1_cur[31:16];
    // Keep boundary prevents Vivado DSP48 packing from stealing prev_mem's BRAM output reg
    (* keep = "true" *) wire [31:0] acc_p1_prev_keep = acc_p1_prev;
    wire signed [15:0] p1_pr = acc_p1_prev_keep[15:0];
    wire signed [15:0] p1_pi = acc_p1_prev_keep[31:16];

    // Search/EQ BRAM registered read data (addresses driven combinationally for 1-cycle BRAM latency)
    reg  [47:0] icfo_rd_data;
    wire [31:0] fft_rd_data;

    // Shared 4-DSP complex multiplier (ST_ICFO_ACC, ST_RUN_SP slope, and ST_RUN_EQ are mutually exclusive: 0 extra DSPs!)
    reg        eq2_v, eq2_is_data, eq2_sym_last;
    reg        eq2_is_tps;
    reg [4:0]  eq2_tps_idx;
    reg signed [15:0] eq2_yr, eq2_yi;
    reg signed [15:0] eq2_hr, eq2_hi;

    // Scattered-pilot frequency-domain phase-slope estimator (H[p] * conj(H[p-1]))
    // Drives gi_sync Stage 9 circular CP wrap to zero phase slope for any TX taper/multipath.
    reg signed [29:0] sp_slope_re, sp_slope_im;
    reg signed [2:0]  sp_slope_vote;
    wire              sp_slope_en = ((state == ST_RUN_SP) && sp_ext_p1_v && (sp_ext_p1_idx >= 8'd2)) ||
                                    ((state == ST_RUN_SP_TAIL) && (tail_step == 3'd0));

    wire signed [15:0] cmul_ar = eq2_v ? eq2_yr : (sp_slope_en ? spw1[15:0]  : p1_cr);
    wire signed [15:0] cmul_ai = eq2_v ? eq2_yi : (sp_slope_en ? spw1[31:16] : p1_ci);
    wire signed [15:0] cmul_br = eq2_v ? eq2_hr : (sp_slope_en ? spw2[15:0]  : p1_pr);
    wire signed [15:0] cmul_bi = eq2_v ? eq2_hi : (sp_slope_en ? spw2[31:16] : p1_pi);
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] cmul_re_full = (cmul_ar * cmul_br) + (cmul_ai * cmul_bi);
    wire signed [32:0] cmul_im_full = (cmul_ai * cmul_br) - (cmul_ar * cmul_bi);
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [29:0] sp_slope_thr  = (sp_slope_re >>> 6) + (sp_slope_re >>> 7); // ~3/128 rad (+/-0.64 samp deadband)
    wire signed [29:0] sp_slope_fast = (sp_slope_re >>> 3);                       // 1/8 rad (+/-3.4 samp fast pull-in)

    wire signed [23:0] old_re = icfo_rd_data[23:0];
    wire signed [23:0] old_im = icfo_rd_data[47:24];
    wire signed [23:0] new_re = acc_p1_clr ? 24'sd0 : (old_re + {{1{cmul_re_full[32]}}, cmul_re_full[32:10]});
    wire signed [23:0] new_im = acc_p1_clr ? 24'sd0 : (old_im + {{1{cmul_im_full[32]}}, cmul_im_full[32:10]});

    // ICFO search registers
    reg signed [6:0] srch_dk;      // -32 .. +31
    reg [5:0]        srch_cp_idx;  // 0 .. 44
    reg              srch_pipe_v;
    reg              srch_pipe_last;
    reg signed [6:0] srch_pipe_dk;
    reg [31:0]       srch_cur_sum;
    reg [31:0]       srch_best_sum;
    reg [37:0]       srch_tot_sum;
    reg signed [6:0] srch_best_dk;

    wire signed [23:0] srch_re = icfo_rd_data[23:0];
    wire signed [23:0] srch_im = icfo_rd_data[47:24];
    wire [23:0] srch_abs_re = srch_re[23] ? (~srch_re + 24'd1) : srch_re;
    wire [23:0] srch_abs_im = srch_im[23] ? (~srch_im + 24'd1) : srch_im;
    wire [23:0] srch_max    = (srch_abs_re >= srch_abs_im) ? srch_abs_re : srch_abs_im;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [23:0] srch_min    = (srch_abs_re >= srch_abs_im) ? srch_abs_im : srch_abs_re;
    wire [24:0] srch_mag    = {1'b0, srch_max} + {3'b0, srch_min[23:2]} + {4'b0, srch_min[23:3]};
    /* verilator lint_on UNUSEDSIGNAL */

    // Scattered-pilot l mod 4 sync registers
    reg [1:0]  sp_sym_cnt;
    reg        sp_scan_active;
    reg [10:0] sp_scan_k;
    reg [3:0]  sp_mod12;
    reg        sp_p1_v;
    reg [3:0]  sp_p1_mod12;
    reg        sp_p1_last;
    reg [39:0] sp_pwr_acc [0:3];

    // Keep boundary prevents Vivado DSP48 packing from stealing fft_mem's BRAM output reg
    (* keep = "true" *) wire [31:0] fft_rd_keep = fft_rd_data;
    wire signed [15:0] fft_rd_re = fft_rd_keep[15:0];
    wire signed [15:0] fft_rd_im = fft_rd_keep[31:16];
    /* verilator lint_off UNUSEDSIGNAL */
    wire [32:0] fft_rd_pwr_full  = (fft_rd_re * fft_rd_re) + (fft_rd_im * fft_rd_im);
    /* verilator lint_on UNUSEDSIGNAL */

    // Steady-state equalizer registers
    reg [1:0]  cur_l_mod4;
    reg [7:0]  sp_ext_p;
    reg [10:0] sp_ext_k;
    reg        sp_ext_p1_v;
    reg [7:0]  sp_ext_p1_idx;
    reg [10:0] sp_ext_p1_k;
    reg        sp_ext_p1_last;
    reg [7:0]  sp_last_p;
    reg [10:0] sp_last_k;

    // Pilot smoothing: per-symbol selection, half-width h (0..3) and the last 6 pilots
    reg [1:0]  sm_sel;
    reg [31:0] spw1, spw2, spw3, spw4, spw5, spw6;
    wire [7:0] sm_h = {6'd0, sm_sel};

    // Single-BRAM sp_mem prefetch + continual-pilot k=0/1704 edge anchor registers
    reg [2:0]  tail_step;
    reg [31:0] sp_mem_q;
    reg [31:0] cur_h0, cur_h1;
    reg [31:0] sp_hlast_reg;
    reg [31:0] cp0_h, cp1704_h;
    reg [7:0]  sp_rd_next;

    reg [10:0] eq_k;
    reg [3:0]  eq_mod12;
    reg [3:0]  eq_d_off;
    reg [10:0] eq_next_sp_k;

    // Continuous scattered-pilot l mod 4 slip detector (auto-recovers in 4 symbols!)
    reg [3:0]  eq1_mod12;
    reg [35:0] run_sp_pwr [0:3];
    reg [2:0]  sp_slip_cnt;

    // Equalizer 3-stage pipeline:
    //   Stage 1: BRAM read Y[k], H0, H1
    //   Stage 2: Linear interpolate H_est
    //   Stage 3: Complex multiply Z = Y * conj(H_est) + fine AGC + round + saturate
    reg        eq1_v, eq1_is_data, eq1_sym_last;
    reg [5:0]  eq1_bin;
    reg [5:0]  eq2_bin;
    reg        eq1_is_tps;
    reg [4:0]  eq1_tps_idx;
    reg [3:0]  eq1_d;
    reg        eq1_edge;
    reg [31:0] eq1_h0, eq1_h1;

    reg [10:0] eq_q_cnt;
    reg [4:0]  agc_shift;
    reg [2:0]  agc_fine_idx; // 3-bit fine mantissa index (regulates mean|out| within +/-0.15 dB!)
    reg [43:0] agc_abs_sum;

    // Raw pilot estimate being extracted this cycle: H[p] = Y[k] * w_k (w_k = +/-1)
    wire [31:0] sp_raw_new = prbs_neg[sp_ext_p1_k] ? {-fft_rd_im, -fft_rd_re} : {fft_rd_im, fft_rd_re};
    wire signed [15:0] sp_sm_re = sp_smooth_comp(sm_sel, sp_raw_new[15:0], spw1[15:0], spw2[15:0],
                                                  spw3[15:0], spw4[15:0], spw5[15:0], spw6[15:0]);
    wire signed [15:0] sp_sm_im = sp_smooth_comp(sm_sel, sp_raw_new[31:16], spw1[31:16], spw2[31:16],
                                                  spw3[31:16], spw4[31:16], spw5[31:16], spw6[31:16]);

    // Single-BRAM sp_mem write & read control
    reg        sp_wr_en;
    reg [7:0]  sp_wr_addr;
    reg [31:0] sp_wr_data;
    reg        sp_rd_en;
    reg [7:0]  sp_rd_addr;

    always @(*) begin
        sp_wr_en   = 1'b0;
        sp_wr_addr = 8'd0;
        sp_wr_data = 32'd0;
        sp_rd_en   = 1'b0;
        sp_rd_addr = 8'd0;

        if (state == ST_RUN_SP && sp_ext_p1_v) begin
            if (sm_h == 8'd0 || sp_ext_p1_idx < sm_h) begin
                sp_wr_en   = 1'b1;
                sp_wr_addr = sp_ext_p1_idx;
                sp_wr_data = sp_raw_new;
            end else if (sp_ext_p1_idx >= (sm_h << 1)) begin
                sp_wr_en   = 1'b1;
                sp_wr_addr = sp_ext_p1_idx - sm_h;
                sp_wr_data = {sp_sm_im, sp_sm_re};
            end
        end else if (state == ST_RUN_SP_TAIL) begin
            case (tail_step)
                3'd0: if (sm_h >= 8'd1) begin
                    sp_wr_en   = 1'b1;
                    sp_wr_addr = sp_last_p;
                    sp_wr_data = spw1;
                end
                3'd1: if (sm_h >= 8'd2) begin
                    sp_wr_en   = 1'b1;
                    sp_wr_addr = sp_last_p - 8'd1;
                    sp_wr_data = spw2;
                end
                3'd2: begin
                    if (sm_h >= 8'd3) begin
                        sp_wr_en   = 1'b1;
                        sp_wr_addr = sp_last_p - 8'd2;
                        sp_wr_data = spw3;
                    end
                    sp_rd_en   = 1'b1;
                    sp_rd_addr = 8'd0;
                end
                3'd3: begin
                    sp_rd_en   = 1'b1;
                    sp_rd_addr = 8'd1;
                end
                3'd4: begin
                    sp_rd_en   = 1'b1;
                    sp_rd_addr = 8'd2;
                end
                default: ;
            endcase
        end else if (state == ST_RUN_EQ) begin
            if (eq_k <= K_MAX[10:0] && eq_k == eq_next_sp_k && eq_k > sp_first_k && eq_k < sp_last_k) begin
                sp_rd_en   = 1'b1;
                sp_rd_addr = sp_rd_next;
            end
        end
    end

    always @(posedge clk) begin
        if (rst_n && gi_locked && sp_wr_en) begin
            sp_mem[sp_wr_addr] <= sp_wr_data;
        end
        if (sp_rd_en) begin
            sp_mem_q <= sp_mem[sp_rd_addr];
        end
    end

    // Edge linear interpolation helper: map distance off in 0..span-1 (span in {3,6,9}) to d in 0..11
    function [3:0] edge_d_map;
        input [3:0] off;
        input [3:0] span;
        begin
            case (span)
                4'd3:    edge_d_map = {off[1:0], 2'b00}; // 0, 4, 8 -> exact 0/3, 1/3, 2/3
                4'd6:    edge_d_map = {off[2:0], 1'b0};  // 0, 2, 4, 6, 8, 10 -> exact k/6
                default: begin                           // span == 9: round(off * 12 / 9)
                    case (off)
                        4'd0: edge_d_map = 4'd0;
                        4'd1: edge_d_map = 4'd1;
                        4'd2: edge_d_map = 4'd3;
                        4'd3: edge_d_map = 4'd4;
                        4'd4: edge_d_map = 4'd5;
                        4'd5: edge_d_map = 4'd7;
                        4'd6: edge_d_map = 4'd8;
                        4'd7: edge_d_map = 4'd9;
                        default: edge_d_map = 4'd11;
                    endcase
                end
            endcase
        end
    endfunction

    wire signed [15:0] eq1_h0r = eq1_h0[15:0];
    wire signed [15:0] eq1_h0i = eq1_h0[31:16];
    wire signed [15:0] eq1_h1r = eq1_h1[15:0];
    wire signed [15:0] eq1_h1i = eq1_h1[31:16];

    // Single-multiplier linear interpolation: (h0 << 8) + w1*(h1 - h0) + 128 (-2 DSP48E1s!)
    wire signed [9:0]  w1_s = $signed({1'b0, interp_w(eq1_d)});
    wire signed [16:0] dh_r = $signed({eq1_h1r[15], eq1_h1r}) - $signed({eq1_h0r[15], eq1_h0r});
    wire signed [16:0] dh_i = $signed({eq1_h1i[15], eq1_h1i}) - $signed({eq1_h0i[15], eq1_h0i});
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [26:0] interp_r_full = $signed({{3{eq1_h0r[15]}}, eq1_h0r, 8'd0}) + (w1_s * dh_r) + 27'sd128;
    wire signed [26:0] interp_i_full = $signed({{3{eq1_h0i[15]}}, eq1_h0i, 8'd0}) + (w1_s * dh_i) + 27'sd128;
    /* verilator lint_on UNUSEDSIGNAL */

    wire signed [32:0] z_re_full = cmul_re_full;
    wire signed [32:0] z_im_full = cmul_im_full;

    wire [32:0] z_abs_re = z_re_full[32] ? (~z_re_full + 33'd1) : z_re_full;
    wire [32:0] z_abs_im = z_im_full[32] ? (~z_im_full + 33'd1) : z_im_full;

    // Fine 0-DSP AGC scaling: keep 4 fractional bits after coarse shift, scale by
    // k_m / 16 (k_m in {22,20,18,16,15,14,13,12}) via shift-add, then round & >>> 8.
    // Regulates mean|out| tightly to 62.3..64.4 (+/-0.15 dB) with zero DC truncation bias!
    wire signed [36:0] z_re_f4 = $signed({z_re_full, 4'd0}) >>> agc_shift;
    wire signed [36:0] z_im_f4 = $signed({z_im_full, 4'd0}) >>> agc_shift;

    function signed [32:0] fine_agc_round;
        input signed [36:0] vf4;
        input [2:0]         idx;
        reg signed [41:0] x;
        reg signed [41:0] scaled;
        /* verilator lint_off UNUSEDSIGNAL */
        reg signed [41:0] rounded;
        /* verilator lint_on UNUSEDSIGNAL */
        begin
            x = {{5{vf4[36]}}, vf4};
            case (idx)
                3'd0: scaled = (x <<< 4) + (x <<< 2) + (x <<< 1); // *22 / 16 = 1.3750x
                3'd1: scaled = (x <<< 4) + (x <<< 2);             // *20 / 16 = 1.2500x
                3'd2: scaled = (x <<< 4) + (x <<< 1);             // *18 / 16 = 1.1250x
                3'd3: scaled = (x <<< 4);                         // *16 / 16 = 1.0000x
                3'd4: scaled = (x <<< 4) - x;                     // *15 / 16 = 0.9375x
                3'd5: scaled = (x <<< 4) - (x <<< 1);             // *14 / 16 = 0.8750x
                3'd6: scaled = (x <<< 3) + (x <<< 2) + x;         // *13 / 16 = 0.8125x
                default: scaled = (x <<< 3) + (x <<< 2);          // *12 / 16 = 0.7500x
            endcase
            rounded = (scaled + 42'sd128) >>> 8;
            fine_agc_round = rounded[32:0];
        end
    endfunction

    wire signed [32:0] z_re_sh = fine_agc_round(z_re_f4, agc_fine_idx);
    wire signed [32:0] z_im_sh = fine_agc_round(z_im_f4, agc_fine_idx);

    function signed [7:0] sat8;
        input signed [32:0] val;
        begin
            if (val > 33'sd127)
                sat8 = 8'sd127;
            else if (val < -33'sd127)
                sat8 = -8'sd127;
            else
                sat8 = val[7:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // QAM soft demapper (dvbt_qam_demap.v) on the same carrier as out_re / out_im
    // ------------------------------------------------------------------------
    wire [1:0] qam_k = (constel == 2'd1) ? 2'd1 : ((constel == 2'd2) ? 2'd2 : 2'd0);
    wire [2:0] qam_dn = 3'd3 - {1'b0, qam_k} - {2'b00, (qam_k != 2'd0) && llr_hi_rate};
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] qam_h_pwr = (eq2_hr * eq2_hr) + (eq2_hi * eq2_hi);
    wire signed [34:0] qam_zr_x4 = $signed({z_re_full, 2'b00}) >>> agc_shift;
    wire signed [34:0] qam_zi_x4 = $signed({z_im_full, 2'b00}) >>> agc_shift;
    wire        [34:0] qam_h_x4  = {qam_h_pwr[32:0], 2'b00} >> agc_shift;
    wire signed [35:0] qam_zr_s  = $signed({qam_zr_x4, 1'b0}) >>> qam_dn;
    wire signed [35:0] qam_zi_s  = $signed({qam_zi_x4, 1'b0}) >>> qam_dn;
    wire        [35:0] qam_h_s   = {qam_h_x4, 1'b0} >> qam_dn;
    /* verilator lint_on UNUSEDSIGNAL */

    function signed [13:0] clamp14s;
        input signed [35:0] val;
        begin
            if (val > 36'sd8191)       clamp14s = 14'sd8191;
            else if (val < -36'sd8191) clamp14s = -14'sd8191;
            else                       clamp14s = val[13:0];
        end
    endfunction

    wire signed [13:0] qam_zr = clamp14s(qam_zr_s);
    wire signed [13:0] qam_zi = clamp14s(qam_zi_s);
    wire        [13:0] qam_hh = (qam_h_s > 36'd16383) ? 14'd16383 : qam_h_s[13:0];
    wire signed [15:0] qam_y0, qam_y1, qam_y2, qam_y3, qam_y4, qam_y5;

    dvbt_qam_demap #(.W(14)) u_qam_demap (
        .constel (constel),
        .zr      (qam_zr),
        .zi      (qam_zi),
        .hh      (qam_hh),
        .y0      (qam_y0),
        .y1      (qam_y1),
        .y2      (qam_y2),
        .y3      (qam_y3),
        .y4      (qam_y4),
        .y5      (qam_y5)
    );

    function signed [7:0] sat8w;
        input signed [15:0] val;
        begin
            if (val > 16'sd127)       sat8w = 8'sd127;
            else if (val < -16'sd127) sat8w = -8'sd127;
            else                      sat8w = val[7:0];
        end
    endfunction

    // QPSK keeps v8 fine-AGC soft bits; 16/64-QAM take the demapper's LLRs
    wire        qam_on      = (qam_k != 2'd0);
    wire [47:0] qam_llr_out = qam_on ? {sat8w(qam_y5), sat8w(qam_y4), sat8w(qam_y3), sat8w(qam_y2),
                                        sat8w(qam_y1), sat8w(qam_y0)}
                                     : {32'd0, sat8(z_im_sh), sat8(z_re_sh)};

    // Priority encoder for 44-bit AGC sum -> optimal power-of-2 shift + 3-bit fine index
    reg [5:0] agc_msb;
    integer   agc_b;
    always @(*) begin
        agc_msb = 6'd0;
        for (agc_b = 0; agc_b < 44; agc_b = agc_b + 1) begin
            if (agc_abs_sum[agc_b]) agc_msb = agc_b[5:0];
        end
    end
    /* verilator lint_off UNUSEDSIGNAL */
    wire [5:0]  agc_sub        = agc_msb - 6'd17;
    wire [43:0] agc_norm_sum   = (agc_msb > 6'd3) ? (agc_abs_sum >> (agc_msb - 6'd3)) : agc_abs_sum;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [4:0]  next_agc_shift = (agc_msb > 6'd17) ? agc_sub[4:0] : 5'd0;
    wire [2:0]  next_agc_fine  = (agc_msb > 6'd17) ? agc_norm_sum[2:0] : 3'd3;

    // Helper: base bin address (172 + icfo_shift)
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [11:0] act_base_s  = 12'sd172 + {{5{icfo_shift[6]}}, icfo_shift};
    wire signed [11:0] srch_addr_s = 12'sd172 + {{5{srch_dk[6]}}, srch_dk} + {1'b0, cp_index(srch_cp_idx)};
    /* verilator lint_on UNUSEDSIGNAL */
    wire [10:0] act_base = act_base_s[10:0];

    // Combinational best scattered-pilot phase
    reg [1:0]  best_sp_l0;
    reg [39:0] best_sp_val;
    integer sp_i;
    always @(*) begin
        best_sp_l0  = 2'd0;
        best_sp_val = sp_pwr_acc[0];
        for (sp_i = 1; sp_i < 4; sp_i = sp_i + 1) begin
            if (sp_pwr_acc[sp_i] > best_sp_val) begin
                best_sp_val = sp_pwr_acc[sp_i];
                best_sp_l0  = sp_i[1:0];
            end
        end
    end

    // Combinational best scattered-pilot phase (steady-state slip monitor)
    reg [1:0]  best_run_l;
    reg [35:0] best_run_val;
    wire [37:0] sum_run_val = {2'b0, run_sp_pwr[0]} + {2'b0, run_sp_pwr[1]} +
                              {2'b0, run_sp_pwr[2]} + {2'b0, run_sp_pwr[3]};
    always @(*) begin
        best_run_l   = 2'd0;
        best_run_val = run_sp_pwr[0];
        for (sp_i = 1; sp_i < 4; sp_i = sp_i + 1) begin
            if (run_sp_pwr[sp_i] > best_run_val) begin
                best_run_val = run_sp_pwr[sp_i];
                best_run_l   = sp_i[1:0];
            end
        end
    end
    // True boosted scattered pilots (+2.5 dB = 1.78x) exceed 1.125x mean across the 4 phases
    wire run_sp_strong = ({best_run_val, 2'b00} > (sum_run_val + {3'b0, sum_run_val[37:3]}));

    // Combinational BRAM read address mux (exact 1-cycle synchronous BRAM latency)
    reg [10:0] fft_rd_addr_comb;
    always @(*) begin
        case (state)
            ST_SP_SYNC:     fft_rd_addr_comb = act_base + sp_scan_k;
            ST_RUN_SP:      fft_rd_addr_comb = act_base + sp_ext_k;
            ST_RUN_SP_TAIL: fft_rd_addr_comb = act_base + ((tail_step == 3'd0) ? 11'd0 : 11'd1704);
            ST_RUN_EQ:      fft_rd_addr_comb = act_base + eq_k;
            default:        fft_rd_addr_comb = 11'd0;
        endcase
    end

    assign ext_fft_wr_en   = rst_n && gi_locked && s_axis_tvalid;
    assign ext_fft_wr_addr = {wr_bank, wr_addr};
    assign ext_fft_wr_data = s_axis_tdata;
    assign ext_fft_rd_addr = {rd_bank, fft_rd_addr_comb};

    // Dedicated reset-free synchronous Block RAM read/write blocks (exact 1-cycle latency)
    generate
        if (USE_EXT_FFT_MEM == 0) begin : gen_int_fft_mem
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_ext_fft_rd = ^ext_fft_rd_data;
            /* verilator lint_on UNUSEDSIGNAL */
            (* ram_style = "block" *) reg [31:0] fft_mem [0:4095];
            integer fft_init_i;
            initial begin
                for (fft_init_i = 0; fft_init_i < 4096; fft_init_i = fft_init_i + 1)
                    fft_mem[fft_init_i] = 32'd0;
            end
            reg [31:0] fft_rd_data_int;
            always @(posedge clk) begin
                if (ext_fft_wr_en) begin
                    fft_mem[ext_fft_wr_addr] <= ext_fft_wr_data;
                end
                fft_rd_data_int <= fft_mem[ext_fft_rd_addr];
            end
            assign fft_rd_data = fft_rd_data_int;
        end else begin : gen_ext_fft_mem
            assign fft_rd_data = ext_fft_rd_data;
        end
    endgenerate

    always @(posedge clk) begin
        if (rst_n && gi_locked && s_axis_tvalid && (state == ST_ICFO_ACC)) begin
            acc_p1_prev       <= prev_mem[wr_addr];
            prev_mem[wr_addr] <= s_axis_tdata;
        end
    end

    // Single-read / single-write SDP BRAM for icfo_acc (2048x48 -> 3x RAMB36E1 instead of 3,840 LUTRAMs!)
    wire [10:0] icfo_rd_addr = (state == ST_ICFO_ACC) ? wr_addr : srch_addr_s[10:0];
    always @(posedge clk) begin
        if (rst_n && gi_locked && acc_p1_en) begin
            icfo_acc[acc_p1_addr] <= {new_im, new_re};
        end
        icfo_rd_data <= icfo_acc[icfo_rd_addr];
    end

    // Main sequential logic
    wire [10:0] sp_first_k = {7'd0, cur_l_mod4, 2'b00} - {9'd0, cur_l_mod4}; // 3 * cur_l_mod4

    always @(posedge clk) begin
        if (!rst_n || !gi_locked) begin
            state          <= ST_ICFO_ACC;
            sm_sel         <= 2'd0;
            wr_cnt         <= 11'd0;
            wr_bank        <= 1'b0;
            rd_bank        <= 1'b0;
            sym_ready      <= 1'b0;
            acc_sym_cnt    <= 5'd0;
            acc_p1_en      <= 1'b0;
            acc_p1_clr     <= 1'b0;
            acc_p1_addr    <= 11'd0;
            acc_p1_cur     <= 32'd0;
            srch_dk        <= -7'sd32;
            srch_cp_idx    <= 6'd0;
            srch_pipe_v    <= 1'b0;
            srch_pipe_last <= 1'b0;
            srch_pipe_dk   <= 7'sd0;
            srch_cur_sum   <= 32'd0;
            srch_best_sum  <= 32'd0;
            srch_tot_sum   <= 38'd0;
            srch_best_dk   <= 7'sd0;
            sp_sym_cnt     <= 2'd0;
            sp_scan_active <= 1'b0;
            sp_scan_k      <= 11'd0;
            sp_mod12       <= 4'd0;
            sp_p1_v        <= 1'b0;
            sp_p1_mod12    <= 4'd0;
            sp_p1_last     <= 1'b0;
            sp_pwr_acc[0]  <= 40'd0;
            sp_pwr_acc[1]  <= 40'd0;
            sp_pwr_acc[2]  <= 40'd0;
            sp_pwr_acc[3]  <= 40'd0;
            cur_l_mod4     <= 2'd0;
            sp_ext_p       <= 8'd0;
            sp_ext_k       <= 11'd0;
            sp_ext_p1_v    <= 1'b0;
            sp_ext_p1_idx  <= 8'd0;
            sp_ext_p1_k    <= 11'd0;
            sp_ext_p1_last <= 1'b0;
            sp_last_p      <= 8'd0;
            sp_last_k      <= 11'd0;
            tail_step      <= 3'd0;
            cur_h0         <= 32'd0;
            cur_h1         <= 32'd0;
            sp_hlast_reg   <= 32'd0;
            cp0_h          <= 32'd0;
            cp1704_h       <= 32'd0;
            sp_rd_next     <= 8'd0;
            eq_k           <= 11'd0;
            eq_mod12       <= 4'd0;
            eq1_mod12      <= 4'd0;
            run_sp_pwr[0]  <= 36'd0;
            run_sp_pwr[1]  <= 36'd0;
            run_sp_pwr[2]  <= 36'd0;
            run_sp_pwr[3]  <= 36'd0;
            sp_slip_cnt    <= 3'd0;
            eq_d_off       <= 4'd0;
            eq_next_sp_k   <= 11'd0;
            eq1_v          <= 1'b0;
            eq1_bin        <= 6'd0;
            eq1_is_data    <= 1'b0;
            eq1_is_tps     <= 1'b0;
            eq1_tps_idx    <= 5'd0;
            eq1_sym_last   <= 1'b0;
            eq1_d          <= 4'd0;
            eq1_edge       <= 1'b0;
            eq1_h0         <= 32'd0;
            eq1_h1         <= 32'd0;
            eq2_v          <= 1'b0;
            eq2_bin        <= 6'd0;
            eq2_is_data    <= 1'b0;
            eq2_is_tps     <= 1'b0;
            eq2_tps_idx    <= 5'd0;
            eq2_sym_last   <= 1'b0;
            eq2_yr         <= 16'sd0;
            eq2_yi         <= 16'sd0;
            eq2_hr         <= 16'sd0;
            eq2_hi         <= 16'sd0;
            eq_q_cnt       <= 11'd0;
            agc_shift      <= 5'd14;
            agc_fine_idx   <= 3'd3;
            agc_abs_sum    <= 44'd0;
            out_valid      <= 1'b0;
            out_re         <= 8'sd0;
            out_im         <= 8'sd0;
            out_llr        <= 48'd0;
            out_q          <= 11'd0;
            out_sym_odd    <= 1'b0;
            out_last       <= 1'b0;
            eq_locked      <= 1'b0;
            icfo_shift     <= 7'sd0;
            l_mod4_out     <= 2'd0;
            agc_shift_out  <= 5'd14;
            sp_slope_re    <= 30'sd0;
            sp_slope_im    <= 30'sd0;
            sp_slope_vote  <= 3'sd0;
            cp_wrap_step   <= 2'sd0;
        end else begin
            sym_ready    <= 1'b0;
            acc_p1_en    <= 1'b0;
            srch_pipe_v  <= 1'b0;
            sp_p1_v      <= 1'b0;
            sp_ext_p1_v  <= 1'b0;
            eq1_v        <= 1'b0;
            eq2_v        <= 1'b0;
            out_valid    <= 1'b0;
            out_last     <= 1'b0;
            cp_wrap_step <= 2'sd0;

            // ----------------------------------------------------------------
            // Incoming FFT Write Port (always active)
            // ----------------------------------------------------------------
            if (s_axis_tvalid) begin
                // Inline temporal-correlation accumulation during ST_ICFO_ACC
                if (state == ST_ICFO_ACC) begin
                    acc_p1_en   <= 1'b1;
                    acc_p1_clr  <= (acc_sym_cnt == 5'd0);
                    acc_p1_addr <= wr_addr;
                    acc_p1_cur  <= s_axis_tdata;
                end

                if (s_axis_tlast || (wr_cnt == 11'd2047)) begin
                    wr_cnt    <= 11'd0;
                    wr_bank   <= ~wr_bank;
                    rd_bank   <= wr_bank;
                    sym_ready <= 1'b1;
                end else begin
                    wr_cnt <= wr_cnt + 11'd1;
                end
            end

            // ----------------------------------------------------------------
            // Main Acquisition & Equalization FSM
            // ----------------------------------------------------------------
            case (state)
                // ------------------------------------------------------------
                // 1. Accumulate 15 symbol diffs (after skipping 2 initial settle syms)
                // ------------------------------------------------------------
                ST_ICFO_ACC: begin
                    if (sym_ready) begin
                        if (acc_sym_cnt == 5'd16) begin
                            // Start searching dk = -32 .. +31
                            state         <= ST_ICFO_SRCH;
                            srch_dk       <= -7'sd32;
                            srch_cp_idx   <= 6'd0;
                            srch_cur_sum  <= 32'd0;
                            srch_best_sum <= 32'd0;
                            srch_tot_sum  <= 38'd0;
                            srch_best_dk  <= 7'sd0;
                        end else begin
                            acc_sym_cnt <= acc_sym_cnt + 5'd1;
                        end
                    end
                end

                // ------------------------------------------------------------
                // 2. Search 64 candidate integer CFO shifts x 45 continual pilots
                // ------------------------------------------------------------
                ST_ICFO_SRCH: begin
                    srch_pipe_v    <= 1'b1;
                    srch_pipe_dk   <= srch_dk;
                    srch_pipe_last <= (srch_cp_idx == 6'd44);

                    if (srch_cp_idx == 6'd44) begin
                        srch_cp_idx <= 6'd0;
                        srch_dk     <= srch_dk + 7'sd1;
                    end else begin
                        srch_cp_idx <= srch_cp_idx + 6'd1;
                    end

                    if (srch_pipe_v) begin
                        if (srch_pipe_last) begin
                            if (srch_pipe_dk == 7'sd31) begin
                                // Include dk=+31 candidate cleanly before final peak check!
                                if ((((srch_cur_sum + {7'd0, srch_mag}) > srch_best_sum) ?
                                     {6'd0, srch_cur_sum + {7'd0, srch_mag}} : {6'd0, srch_best_sum}) << 4 >
                                    (srch_tot_sum + {6'd0, srch_cur_sum + {7'd0, srch_mag}}) &&
                                    ((((srch_cur_sum + {7'd0, srch_mag}) > srch_best_sum) ?
                                     (srch_cur_sum + {7'd0, srch_mag}) : srch_best_sum) > 32'd1024)) begin
                                    icfo_shift     <= ((srch_cur_sum + {7'd0, srch_mag}) > srch_best_sum) ?
                                                      srch_pipe_dk : srch_best_dk;
                                    state          <= ST_SP_SYNC;
                                    sp_sym_cnt     <= 2'd0;
                                    sp_scan_active <= 1'b0;
                                    sp_pwr_acc[0]  <= 40'd0;
                                    sp_pwr_acc[1]  <= 40'd0;
                                    sp_pwr_acc[2]  <= 40'd0;
                                    sp_pwr_acc[3]  <= 40'd0;
                                end else begin
                                    // Retry accumulation
                                    state       <= ST_ICFO_ACC;
                                    acc_sym_cnt <= 5'd0;
                                end
                            end else begin
                                if ((srch_cur_sum + {7'd0, srch_mag}) > srch_best_sum) begin
                                    srch_best_sum <= srch_cur_sum + {7'd0, srch_mag};
                                    srch_best_dk  <= srch_pipe_dk;
                                end
                                srch_tot_sum <= srch_tot_sum + {6'd0, srch_cur_sum + {7'd0, srch_mag}};
                            end
                            srch_cur_sum <= 32'd0;
                        end else begin
                            srch_cur_sum <= srch_cur_sum + {7'd0, srch_mag};
                        end
                    end
                end

                // ------------------------------------------------------------
                // 3. Synchronize scattered pilot l mod 4 over 4 symbols
                // ------------------------------------------------------------
                ST_SP_SYNC: begin
                    if (sym_ready) begin
                        sp_scan_active <= 1'b1;
                        sp_scan_k      <= 11'd0;
                        sp_mod12       <= 4'd0;
                    end else if (sp_scan_active) begin
                        sp_p1_v     <= 1'b1;
                        sp_p1_mod12 <= sp_mod12;
                        sp_p1_last  <= (sp_scan_k == K_MAX[10:0]);

                        if (sp_scan_k == K_MAX[10:0]) begin
                            sp_scan_active <= 1'b0;
                        end else begin
                            sp_scan_k <= sp_scan_k + 11'd1;
                            sp_mod12  <= (sp_mod12 == 4'd11) ? 4'd0 : (sp_mod12 + 4'd1);
                        end
                    end

                    if (sp_p1_v) begin
                        case (sp_p1_mod12)
                            4'd0: sp_pwr_acc[(2'd0 - sp_sym_cnt) & 2'd3] <=
                                  sp_pwr_acc[(2'd0 - sp_sym_cnt) & 2'd3] + {15'd0, fft_rd_pwr_full[32:8]};
                            4'd3: sp_pwr_acc[(2'd1 - sp_sym_cnt) & 2'd3] <=
                                  sp_pwr_acc[(2'd1 - sp_sym_cnt) & 2'd3] + {15'd0, fft_rd_pwr_full[32:8]};
                            4'd6: sp_pwr_acc[(2'd2 - sp_sym_cnt) & 2'd3] <=
                                  sp_pwr_acc[(2'd2 - sp_sym_cnt) & 2'd3] + {15'd0, fft_rd_pwr_full[32:8]};
                            4'd9: sp_pwr_acc[(2'd3 - sp_sym_cnt) & 2'd3] <=
                                  sp_pwr_acc[(2'd3 - sp_sym_cnt) & 2'd3] + {15'd0, fft_rd_pwr_full[32:8]};
                            default: ;
                        endcase

                        if (sp_p1_last) begin
                            if (sp_sym_cnt == 2'd3) begin
                                cur_l_mod4 <= best_sp_l0;
                                l_mod4_out <= best_sp_l0;
                                eq_locked  <= 1'b1;
                                state      <= ST_RUN_IDLE;
                            end else begin
                                sp_sym_cnt <= sp_sym_cnt + 2'd1;
                            end
                        end
                    end
                end

                // ------------------------------------------------------------
                // 4. Steady-State Idle: Wait for next completed FFT symbol
                // ------------------------------------------------------------
                ST_RUN_IDLE: begin
                    if (sym_ready) begin
                        l_mod4_out  <= cur_l_mod4;
                        sm_sel      <= sp_smooth;
                        sp_ext_p    <= 8'd0;
                        sp_ext_k    <= sp_first_k;
                        sp_slope_re <= 30'sd0;
                        sp_slope_im <= 30'sd0;
                        state       <= ST_RUN_SP;
                    end
                end

                // ------------------------------------------------------------
                // 5. Sub-pass A: Extract ~142 scattered pilots H[p] = Y[k]*w[k]
                // ------------------------------------------------------------
                ST_RUN_SP: begin
                    if (sp_ext_k <= K_MAX[10:0]) begin
                        sp_ext_p1_v    <= 1'b1;
                        sp_ext_p1_idx  <= sp_ext_p;
                        sp_ext_p1_k    <= sp_ext_k;
                        sp_ext_p1_last <= ((sp_ext_k + 11'd12) > K_MAX[10:0]);
                        sp_ext_p       <= sp_ext_p + 8'd1;
                        sp_ext_k       <= sp_ext_k + 11'd12;
                    end

                    if (sp_ext_p1_v) begin
                        if (sp_ext_p1_idx >= 8'd2) begin
                            sp_slope_re <= sp_slope_re + {{9{cmul_re_full[32]}}, cmul_re_full[32:12]};
                            sp_slope_im <= sp_slope_im + {{9{cmul_im_full[32]}}, cmul_im_full[32:12]};
                        end
                        // w_k = +1 (prbs_neg=0) or -1 (prbs_neg=1); sp_mem write driven above
                        spw1 <= sp_raw_new;
                        spw2 <= spw1;
                        spw3 <= spw2;
                        spw4 <= spw3;
                        spw5 <= spw4;
                        spw6 <= spw5;

                        if (sp_ext_p1_last) begin
                            sp_last_p    <= sp_ext_p1_idx;
                            sp_last_k    <= sp_ext_p1_k;
                            sp_hlast_reg <= sp_raw_new;
                            tail_step    <= 3'd0;
                            state        <= ST_RUN_SP_TAIL;
                        end
                    end
                end

                // ------------------------------------------------------------
                // 5b. Flush last h pilots into sp_mem, read CP0/CP1704, prefetch H[0..2]
                // ------------------------------------------------------------
                ST_RUN_SP_TAIL: begin
                    case (tail_step)
                        3'd0: begin
                            // Accumulate final adjacent pilot pair H[last]*conj(H[last-1])
                            sp_slope_re <= sp_slope_re + {{9{cmul_re_full[32]}}, cmul_re_full[32:12]};
                            sp_slope_im <= sp_slope_im + {{9{cmul_im_full[32]}}, cmul_im_full[32:12]};
                            // fft_rd_addr_comb = k=0 (CP0); sp_mem[sp_last_p] written if sm_h>=1
                            tail_step <= 3'd1;
                        end
                        3'd1: begin
                            // Closed-loop zero-slope circular CP wrap update (0 extra DSPs)
                            if (sp_slope_re > 30'sd256) begin
                                if (sp_slope_im > sp_slope_fast) begin
                                    cp_wrap_step  <= -2'sd1;
                                    sp_slope_vote <= 3'sd0;
                                end else if (sp_slope_im < -sp_slope_fast) begin
                                    cp_wrap_step  <= 2'sd1;
                                    sp_slope_vote <= 3'sd0;
                                end else if (sp_slope_im > sp_slope_thr) begin
                                    if (sp_slope_vote >= 3'sd2) begin
                                        cp_wrap_step  <= -2'sd1;
                                        sp_slope_vote <= 3'sd0;
                                    end else begin
                                        sp_slope_vote <= sp_slope_vote + 3'sd1;
                                    end
                                end else if (sp_slope_im < -sp_slope_thr) begin
                                    if (sp_slope_vote <= -3'sd2) begin
                                        cp_wrap_step  <= 2'sd1;
                                        sp_slope_vote <= 3'sd0;
                                    end else begin
                                        sp_slope_vote <= sp_slope_vote - 3'sd1;
                                    end
                                end else if (sp_slope_vote > 3'sd0) begin
                                    sp_slope_vote <= sp_slope_vote - 3'sd1;
                                end else if (sp_slope_vote < 3'sd0) begin
                                    sp_slope_vote <= sp_slope_vote + 3'sd1;
                                end
                            end
                            // Capture CP0; fft_rd_addr_comb = k=1704 (CP1704)
                            cp0_h     <= prbs_neg[0] ? {-fft_rd_im, -fft_rd_re} : {fft_rd_im, fft_rd_re};
                            tail_step <= 3'd2;
                        end
                        3'd2: begin
                            // Capture CP1704; sp_mem[0] read issued
                            cp1704_h  <= prbs_neg[1704] ? {-fft_rd_im, -fft_rd_re} : {fft_rd_im, fft_rd_re};
                            tail_step <= 3'd3;
                        end
                        3'd3: begin
                            // Latch H[0]; sp_mem[1] read issued
                            cur_h0    <= sp_mem_q;
                            tail_step <= 3'd4;
                        end
                        default: begin
                            // Latch H[1]; sp_mem[2] read issued; start ST_RUN_EQ!
                            cur_h1        <= sp_mem_q;
                            sp_rd_next    <= 8'd3;
                            eq_k          <= 11'd0;
                            eq_mod12      <= 4'd0;
                            run_sp_pwr[0] <= 36'd0;
                            run_sp_pwr[1] <= 36'd0;
                            run_sp_pwr[2] <= 36'd0;
                            run_sp_pwr[3] <= 36'd0;
                            eq_d_off      <= 4'd0;
                            eq_next_sp_k  <= sp_first_k;
                            eq_q_cnt      <= 11'd0;
                            agc_abs_sum   <= 44'd0;
                            state         <= ST_RUN_EQ;
                        end
                    endcase
                end

                // ------------------------------------------------------------
                // 6. Sub-pass B: Linear interp + CSI EQ (1705 cycles)
                // ------------------------------------------------------------
                ST_RUN_EQ: begin
                    if (eq_k <= K_MAX[10:0]) begin
                        eq1_v        <= 1'b1;
                        eq1_bin      <= eq_k[10:5];
                        eq1_mod12    <= eq_mod12;
                        eq1_sym_last <= (eq_k == K_MAX[10:0]);
                        eq1_is_data  <= (!is_cp_or_tps(eq_k)) && (eq_k != eq_next_sp_k);
                        eq1_is_tps   <= (tps_idx(eq_k) != 5'd31);
                        eq1_tps_idx  <= tps_idx(eq_k);

                        if (eq_k < sp_first_k) begin
                            // Anchor left edge using continual pilot at k=0 -> first SP
                            eq1_edge <= 1'b0;
                            eq1_d    <= edge_d_map(eq_k[3:0], sp_first_k[3:0]);
                            eq1_h0   <= cp0_h;
                            eq1_h1   <= cur_h0;
                        end else if (eq_k > sp_last_k) begin
                            // Anchor right edge using last SP -> continual pilot at k=1704
                            eq1_edge <= 1'b0;
                            eq1_d    <= edge_d_map(eq_k[3:0] - sp_last_k[3:0], 4'd8 - sp_last_k[3:0]);
                            eq1_h0   <= sp_hlast_reg;
                            eq1_h1   <= cp1704_h;
                        end else if (eq_k == sp_last_k) begin
                            eq1_edge <= 1'b1;
                            eq1_d    <= 4'd0;
                            eq1_h0   <= sp_hlast_reg;
                            eq1_h1   <= sp_hlast_reg;
                        end else begin
                            eq1_edge <= 1'b0;
                            eq1_d    <= eq_d_off;
                            eq1_h0   <= cur_h0;
                            eq1_h1   <= cur_h1;
                        end

                        // Advance scattered-pilot segment trackers + single-BRAM prefetch
                        if (eq_k == eq_next_sp_k) begin
                            eq_next_sp_k <= eq_next_sp_k + 11'd12;
                            if (eq_k > sp_first_k && eq_k < sp_last_k) begin
                                cur_h0     <= cur_h1;
                                cur_h1     <= sp_mem_q;
                                sp_rd_next <= sp_rd_next + 8'd1;
                            end
                            eq_d_off <= 4'd1;
                        end else if (eq_k > sp_first_k && eq_k < sp_last_k) begin
                            eq_d_off <= eq_d_off + 4'd1;
                        end

                        eq_k     <= eq_k + 11'd1;
                        eq_mod12 <= (eq_mod12 == 4'd11) ? 4'd0 : (eq_mod12 + 4'd1);
                    end
                end

                default: state <= ST_ICFO_ACC;
            endcase

            // ----------------------------------------------------------------
            // Equalizer Pipeline Stages 1 -> 2 -> 3 (runs during ST_RUN_EQ)
            // ----------------------------------------------------------------
            if (eq1_v) begin
                case (eq1_mod12)
                    4'd0: run_sp_pwr[0] <= run_sp_pwr[0] + {11'd0, fft_rd_pwr_full[32:8]};
                    4'd3: run_sp_pwr[1] <= run_sp_pwr[1] + {11'd0, fft_rd_pwr_full[32:8]};
                    4'd6: run_sp_pwr[2] <= run_sp_pwr[2] + {11'd0, fft_rd_pwr_full[32:8]};
                    4'd9: run_sp_pwr[3] <= run_sp_pwr[3] + {11'd0, fft_rd_pwr_full[32:8]};
                    default: ;
                endcase
                eq2_v        <= 1'b1;
                eq2_bin      <= eq1_bin;
                eq2_is_data  <= eq1_is_data;
                eq2_is_tps   <= eq1_is_tps;
                eq2_tps_idx  <= eq1_tps_idx;
                eq2_sym_last <= eq1_sym_last;
                eq2_yr       <= fft_rd_re;
                eq2_yi       <= fft_rd_im;
                if (eq1_edge || eq1_d == 4'd0) begin
                    eq2_hr <= eq1_h0r;
                    eq2_hi <= eq1_h0i;
                end else begin
                    eq2_hr <= interp_r_full[23:8];
                    eq2_hi <= interp_i_full[23:8];
                end
            end

            if (eq2_v) begin
                if (eq2_is_data) begin
                    out_valid   <= 1'b1;
                    out_re      <= sat8(z_re_sh);
                    out_im      <= sat8(z_im_sh);
                    out_llr     <= qam_llr_out;
                    out_q       <= eq_q_cnt;
                    out_sym_odd <= cur_l_mod4[0];
                    out_last    <= (eq_q_cnt == 11'd1511);
                    eq_q_cnt    <= eq_q_cnt + 11'd1;
                    agc_abs_sum <= agc_abs_sum + {11'd0, z_abs_re} + {11'd0, z_abs_im};
                end

                if (eq2_sym_last) begin
                    // Update coarse + fine AGC for next symbol & advance l_mod4 (auto-correct on 4-sym SP slip)
                    agc_shift     <= next_agc_shift;
                    agc_fine_idx  <= next_agc_fine;
                    agc_shift_out <= next_agc_shift;
                    if (run_sp_strong && (best_run_l != cur_l_mod4)) begin
                        if (sp_slip_cnt == 3'd3) begin
                            cur_l_mod4  <= best_run_l + 2'd1;
                            sp_slip_cnt <= 3'd0;
                        end else begin
                            cur_l_mod4  <= cur_l_mod4 + 2'd1;
                            sp_slip_cnt <= sp_slip_cnt + 3'd1;
                        end
                    end else begin
                        cur_l_mod4  <= cur_l_mod4 + 2'd1;
                        sp_slip_cnt <= 3'd0;
                    end
                    state <= ST_RUN_IDLE;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // MER telemetry (decision-directed, divider-free, QPSK / 16-QAM / 64-QAM)
    // ------------------------------------------------------------------------
    localparam integer MER_SYMS_LOG2 = 6;   // 64 symbols per reading

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] mer_h_pwr_s = qam_h_pwr;
    /* verilator lint_on UNUSEDSIGNAL */
    wire        [34:0] mer_h_x4    = qam_h_x4;
    wire signed [34:0] mer_zr_x4   = qam_zr_x4;
    wire signed [34:0] mer_zi_x4   = qam_zi_x4;

    wire [34:0] mer_azr_full = mer_zr_x4[34] ? (~mer_zr_x4 + 35'd1) : mer_zr_x4;
    wire [34:0] mer_azi_full = mer_zi_x4[34] ? (~mer_zi_x4 + 35'd1) : mer_zi_x4;
    wire [11:0] mer_azr_c    = (mer_azr_full > 35'd4095)  ? 12'd4095  : mer_azr_full[11:0];
    wire [11:0] mer_azi_c    = (mer_azi_full > 35'd4095)  ? 12'd4095  : mer_azi_full[11:0];
    wire [13:0] mer_hs_c     = (mer_h_x4     > 35'd16383) ? 14'd16383 : mer_h_x4[13:0];

    reg        mer_m1_v, mer_m1_last, mer_m2_v, mer_m2_last;
    reg [5:0]  mer_m1_bin, mer_m2_bin;
    reg [11:0] mer_m1_azr, mer_m1_azi;
    reg [13:0] mer_m1_hs, mer_m2_hs;
    reg [2:0]  mer_m1_dr, mer_m1_di;
    reg [24:0] mer_m2_zz;
    reg [29:0] mer_m2_zh;
    reg [33:0] mer_m2_hh;

    // Live 54-bin in-band channel tilt & per-bin MER tap accumulators (0 DSPs, writes 4 words/bin)
    reg        tap_has_data;
    reg [5:0]  tap_cur_bin;
    reg [25:0] tap_hpwr;
    reg [31:0] tap_zz;
    reg [35:0] tap_zh;
    reg [39:0] tap_hh;
    reg [2:0]  tap_wr_cnt;
    reg [5:0]  tap_snap_bin;
    reg [31:0] tap_snap_hpwr;
    reg [31:0] tap_snap_zz;
    reg [31:0] tap_snap_zh;
    reg [31:0] tap_snap_hh;

    wire [15:0] mer_hs_x = {2'b00, mer_hs_c};
    wire [15:0] mer_t16  = (mer_hs_x >> 1) - (mer_hs_x >> 5) + (mer_hs_x >> 8);
    wire [15:0] mer_t64  = (mer_hs_x >> 2) - (mer_hs_x >> 6) - (mer_hs_x >> 8);
    function [2:0] mer_slice;
        input [1:0]  mode;
        input [11:0] az;
        input [15:0] t16;
        input [15:0] t64;
        reg   [15:0] a;
        begin
            a = {4'd0, az};
            if (mode == 2'd1)      mer_slice = (a > t16) ? 3'd3 : 3'd1;
            else if (mode == 2'd2) mer_slice = (a < t64) ? 3'd1 : (a < (t64 << 1)) ? 3'd3 :
                                               (a < (t64 + (t64 << 1))) ? 3'd5 : 3'd7;
            else                   mer_slice = 3'd1;
        end
    endfunction
    function [14:0] mul_d;
        input [11:0] az;
        input [2:0]  d;
        begin
            case (d)
                3'd3:    mul_d = {3'd0, az} + {2'd0, az, 1'b0};
                3'd5:    mul_d = {3'd0, az} + {1'd0, az, 2'b0};
                3'd7:    mul_d = {az, 3'b0} - {3'd0, az};
                default: mul_d = {3'd0, az};
            endcase
        end
    endfunction
    function [33:0] mul_w;
        input [27:0] h2;
        input [2:0]  dr;
        input [2:0]  di;
        reg   [6:0]  w;
        integer      b;
        begin
            w = ({4'd0, dr} * {4'd0, dr} + {4'd0, di} * {4'd0, di}) >> 1;
            mul_w = 34'd0;
            for (b = 0; b < 6; b = b + 1)
                if (w[b]) mul_w = mul_w + ({6'd0, h2} << b);
        end
    endfunction
    wire [15:0] mer_m1_dsum = {1'b0, mul_d(mer_m1_azr, mer_m1_dr)} + {1'b0, mul_d(mer_m1_azi, mer_m1_di)};
    wire [27:0] mer_m1_h2   = mer_m1_hs * mer_m1_hs;
    wire [33:0] mer_m1_h2w  = mul_w(mer_m1_h2, mer_m1_dr, mer_m1_di);
    wire [2:0]  mer_dr_new  = mer_slice(constel, mer_azr_c, mer_t16, mer_t64);
    wire [2:0]  mer_di_new  = mer_slice(constel, mer_azi_c, mer_t16, mer_t64);
    reg [47:0] mer_acc_zz, mer_acc_zh, mer_acc_hh;
    reg [MER_SYMS_LOG2-1:0] mer_sym_cnt;

    always @(posedge clk) begin
        if (!rst_n) begin
            mer_m1_v    <= 1'b0;
            mer_m1_last <= 1'b0;
            mer_m2_v    <= 1'b0;
            mer_m2_last <= 1'b0;
            mer_m1_bin  <= 6'd0;
            mer_m2_bin  <= 6'd0;
            mer_m1_azr  <= 12'd0;
            mer_m1_azi  <= 12'd0;
            mer_m1_hs   <= 14'd0;
            mer_m2_hs   <= 14'd0;
            mer_m1_dr   <= 3'd1;
            mer_m1_di   <= 3'd1;
            mer_m2_zz   <= 25'd0;
            mer_m2_zh   <= 30'd0;
            mer_m2_hh   <= 34'd0;
            mer_acc_zz  <= 48'd0;
            mer_acc_zh  <= 48'd0;
            mer_acc_hh  <= 48'd0;
            mer_sym_cnt <= {MER_SYMS_LOG2{1'b0}};
            mer_sum_zz  <= 32'd0;
            mer_sum_zh  <= 32'd0;
            mer_sum_hh  <= 32'd0;
            mer_count   <= 16'd0;
            tap_has_data  <= 1'b0;
            tap_cur_bin   <= 6'd0;
            tap_hpwr      <= 26'd0;
            tap_zz        <= 32'd0;
            tap_zh        <= 36'd0;
            tap_hh        <= 40'd0;
            tap_wr_cnt    <= 3'd0;
            tap_snap_bin  <= 6'd0;
            tap_snap_hpwr <= 32'd0;
            tap_snap_zz   <= 32'd0;
            tap_snap_zh   <= 32'd0;
            tap_snap_hh   <= 32'd0;
            ch_tap_we     <= 1'b0;
            ch_tap_addr   <= 8'd0;
            ch_tap_wdata  <= 32'd0;
            ch_tap_seq    <= 16'd0;
        end else begin
            ch_tap_we   <= 1'b0;
            mer_m1_v    <= eq2_v && eq2_is_data;
            mer_m1_last <= eq2_v && eq2_sym_last;
            mer_m1_bin  <= eq2_bin;
            if (eq2_v && eq2_is_data) begin
                mer_m1_azr <= mer_azr_c;
                mer_m1_azi <= mer_azi_c;
                mer_m1_hs  <= mer_hs_c;
                mer_m1_dr  <= mer_dr_new;
                mer_m1_di  <= mer_di_new;
            end
            mer_m2_v    <= mer_m1_v;
            mer_m2_last <= mer_m1_last;
            mer_m2_bin  <= mer_m1_bin;
            mer_m2_hs   <= mer_m1_hs;
            if (mer_m1_v) begin
                mer_m2_zz <= ({13'd0, mer_m1_azr} * {13'd0, mer_m1_azr}) + ({13'd0, mer_m1_azi} * {13'd0, mer_m1_azi});
                mer_m2_zh <= {14'd0, mer_m1_dsum} * {16'd0, mer_m1_hs};
                mer_m2_hh <= mer_m1_h2w;
            end
            // 4-cycle burst writer for completed 32-carrier bin -> external 256x32 TDP BRAM
            if (tap_wr_cnt != 3'd0) begin
                ch_tap_we <= 1'b1;
                case (tap_wr_cnt)
                    3'd4: begin ch_tap_addr <= {tap_snap_bin, 2'd0}; ch_tap_wdata <= tap_snap_hpwr; end
                    3'd3: begin ch_tap_addr <= {tap_snap_bin, 2'd1}; ch_tap_wdata <= tap_snap_zz;   end
                    3'd2: begin ch_tap_addr <= {tap_snap_bin, 2'd2}; ch_tap_wdata <= tap_snap_zh;   end
                    default: begin ch_tap_addr <= {tap_snap_bin, 2'd3}; ch_tap_wdata <= tap_snap_hh; end
                endcase
                tap_wr_cnt <= tap_wr_cnt - 3'd1;
            end
            if (!eq_locked) begin
                mer_acc_zz  <= 48'd0;
                mer_acc_zh  <= 48'd0;
                mer_acc_hh  <= 48'd0;
                mer_sym_cnt <= {MER_SYMS_LOG2{1'b0}};
                tap_has_data <= 1'b0;
                tap_cur_bin  <= 6'd0;
                tap_hpwr     <= 26'd0;
                tap_zz       <= 32'd0;
                tap_zh       <= 36'd0;
                tap_hh       <= 40'd0;
                tap_wr_cnt   <= 3'd0;
            end else if (mer_m2_last) begin
                if (tap_has_data) begin
                    tap_snap_bin  <= tap_cur_bin;
                    tap_snap_hpwr <= {6'd0, tap_hpwr};
                    tap_snap_zz   <= tap_zz;
                    tap_snap_zh   <= tap_zh[35:4];
                    tap_snap_hh   <= tap_hh[39:8];
                    tap_wr_cnt    <= 3'd4;
                    ch_tap_seq    <= ch_tap_seq + 16'd1;
                end
                tap_has_data <= 1'b0;
                tap_cur_bin  <= 6'd0;
                tap_hpwr     <= 26'd0;
                tap_zz       <= 32'd0;
                tap_zh       <= 36'd0;
                tap_hh       <= 40'd0;
                mer_sym_cnt <= mer_sym_cnt + 1'b1;
                if (&mer_sym_cnt) begin
                    mer_sum_zz <= mer_acc_zz[47:16];
                    mer_sum_zh <= mer_acc_zh[47:16];
                    mer_sum_hh <= mer_acc_hh[47:16];
                    mer_count  <= mer_count + 16'd1;
                    mer_acc_zz <= 48'd0;
                    mer_acc_zh <= 48'd0;
                    mer_acc_hh <= 48'd0;
                end
            end else if (mer_m2_v) begin
                mer_acc_zz <= mer_acc_zz + {23'd0, mer_m2_zz};
                mer_acc_zh <= mer_acc_zh + {18'd0, mer_m2_zh};
                mer_acc_hh <= mer_acc_hh + {14'd0, mer_m2_hh};
                if (tap_has_data && (mer_m2_bin != tap_cur_bin)) begin
                    tap_snap_bin  <= tap_cur_bin;
                    tap_snap_hpwr <= {6'd0, tap_hpwr};
                    tap_snap_zz   <= tap_zz;
                    tap_snap_zh   <= tap_zh[35:4];
                    tap_snap_hh   <= tap_hh[39:8];
                    tap_wr_cnt    <= 3'd4;
                    tap_cur_bin   <= mer_m2_bin;
                    tap_hpwr      <= {12'd0, mer_m2_hs};
                    tap_zz        <= {7'd0, mer_m2_zz};
                    tap_zh        <= {6'd0, mer_m2_zh};
                    tap_hh        <= {6'd0, mer_m2_hh};
                end else if (!tap_has_data) begin
                    tap_has_data  <= 1'b1;
                    tap_cur_bin   <= mer_m2_bin;
                    tap_hpwr      <= {12'd0, mer_m2_hs};
                    tap_zz        <= {7'd0, mer_m2_zz};
                    tap_zh        <= {6'd0, mer_m2_zh};
                    tap_hh        <= {6'd0, mer_m2_hh};
                end else begin
                    tap_hpwr      <= tap_hpwr + {12'd0, mer_m2_hs};
                    tap_zz        <= tap_zz   + {7'd0, mer_m2_zz};
                    tap_zh        <= tap_zh   + {6'd0, mer_m2_zh};
                    tap_hh        <= tap_hh   + {6'd0, mer_m2_hh};
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // TPS telemetry (ETSI EN 300 744 4.6)
    // ------------------------------------------------------------------------
    reg [16:0] tps_prev_sign;
    reg [4:0]  tps_votes;
    reg        tps_have_prev;
    reg        tps_aligned;
    reg [66:0] tps_shift;
    reg [6:0]  tps_pos;
    reg [6:0]  tps_weak_acc;
    wire        tps_bit_now  = (tps_votes >= 5'd9);
    wire        tps_weak_now = (tps_votes >= 5'd5) && (tps_votes <= 5'd12);
    wire [15:0] tps_last16   = {tps_shift[14:0], tps_bit_now};
    wire        tps_sync_now = (tps_last16 == 16'h35EE) || (tps_last16 == 16'hCA11);
    wire [6:0]  tps_pos_now  = tps_sync_now ? 7'd16 : tps_pos;

    always @(posedge clk) begin
        if (!rst_n) begin
            tps_prev_sign <= 17'd0;
            tps_votes     <= 5'd0;
            tps_have_prev <= 1'b0;
            tps_aligned   <= 1'b0;
            tps_shift     <= 67'd0;
            tps_pos       <= 7'd0;
            tps_weak_acc  <= 7'd0;
            tps_bits      <= 68'd0;
            tps_weak      <= 7'd0;
            tps_count     <= 16'd0;
        end else if (!eq_locked) begin
            tps_votes     <= 5'd0;
            tps_have_prev <= 1'b0;
            tps_aligned   <= 1'b0;
            tps_pos       <= 7'd0;
            tps_weak_acc  <= 7'd0;
        end else if (eq2_v) begin
            if (eq2_is_tps) begin
                if (z_re_full[32] ^ tps_prev_sign[eq2_tps_idx]) tps_votes <= tps_votes + 5'd1;
                tps_prev_sign[eq2_tps_idx] <= z_re_full[32];
            end
            if (eq2_sym_last) begin
                tps_votes     <= 5'd0;
                tps_have_prev <= 1'b1;
                if (tps_have_prev) begin
                    tps_shift <= {tps_shift[65:0], tps_bit_now};
                    if (tps_sync_now) tps_aligned <= 1'b1;
                    if ((tps_aligned || tps_sync_now) && tps_pos_now == 7'd67) begin
                        tps_bits     <= {tps_shift[66:0], tps_bit_now};
                        tps_weak     <= tps_weak_acc + {6'd0, tps_weak_now};
                        tps_count    <= tps_count + 16'd1;
                        tps_pos      <= 7'd0;
                        tps_weak_acc <= 7'd0;
                    end else begin
                        tps_pos      <= tps_pos_now + 7'd1;
                        if (tps_pos_now != 7'd0)
                            tps_weak_acc <= tps_weak_acc + {6'd0, tps_weak_now};
                    end
                end
            end
        end
    end

endmodule

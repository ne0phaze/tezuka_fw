`timescale 1ns/1ps
// ============================================================================
// ETSI EN 302 755 Hardware DVB-T2 2K Demodulator, Equalizer & LLR De-Interleaver
// ============================================================================
// Consumes 0xD2F2-framed 1705-carrier natural-order 2K FFT symbols from
// dvbt_rx_core (via async FIFO, running at 100-125 MHz):
//   1. P2[0] dense-pilot timing slope estimator (CORDIC atan2 / 3)
//   2. Quarter-wave LUT linear phase de-rotator (1 carrier/clk)
//   3. P2/SP/CP pilot extraction + 3-tap smoothing + division-free linear interp
//   4. 3-stage Newton-Raphson fast-reciprocal equalizer (Q7 9-bit I/Q, 55 dB SQNR)
//   5. 2K H0/H1 Frequency De-Interleaver ->
//        - AXI-readable P2 L1 snapshot RAM (2,592 x 16-bit Q6 IQ + l1_seq)
//        - Ping-pong 2 x 32,768 x 18-bit Time De-Interleaver BRAM (32 BRAM36)
//   6. Hardware O(1) Square-QAM MER estimator + auto LLR scaling
//   7. On-the-fly Cell + Time + Bit + Parity De-Interleaver + 6-bit soft LLR
//      demapper (QPSK / 16-QAM / 64-QAM / 256-QAM) -> dvbt2_rx_ldpc.v
// ============================================================================
module dvbt2_rx_demod (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    // Active PLP config (written by ARM after reading L1 snapshot RAM; or static in sim)
    input  wire        cfg_plp_en,     // 1 = enable PLP TI capture & LLR emission
    input  wire [2:0]  cfg_rate,       // 1=1/2, 2=3/5, 3=2/3, 4=3/4, 5=4/5, 6=5/6
    input  wire [1:0]  cfg_mod,        // 0=QPSK, 1=16QAM, 2=64QAM, 3=256QAM
    input  wire [2:0]  cfg_pp,         // 1..7 (PP1..PP7)
    input  wire [7:0]  cfg_l_data,     // Data symbols per T2 frame (including FC if has_fc)
    input  wire [7:0]  cfg_n_fec,      // Short FECFRAME blocks per T2 frame (n_fec * n_cells <= 32768)

    // Input 0xD2F2-framed 32-bit FFT carrier stream (from async FIFO)
    input  wire [31:0] in_word,
    input  wire        in_valid,
    output wire        in_ready,

    // AXI-readable P2 L1 snapshot RAM (2,592 entries: sym*324 + c, {im_q6[7:0], re_q6[7:0]})
    input  wire [11:0] l1_rd_addr,
    output reg  [15:0] l1_rd_data,
    output reg  [15:0] l1_seq,         // increments every completed P2[0..7] frame

    // Output 6-bit signed soft LLR stream -> dvbt2_rx_ldpc (16,200 LLRs per FECFRAME)
    output reg  [13:0] out_llr_idx,
    output reg  signed [5:0] out_llr,
    output reg         out_llr_valid,
    output reg         out_llr_first,
    output reg         out_llr_last,
    input  wire        out_llr_ready,

    // Hardware telemetry
    output reg  [31:0] mer_err_acc,    // Sum of squared Q7 errors over mer_cnt cells (unit=128^2=16384)
    output reg  [15:0] mer_cnt,
    output reg  [31:0] frames_rx,
    output reg  [31:0] plp_drops,

    // Live 54-bin in-band channel response tap (writes {bin, 2'd0} = |H|^2 per 32 carriers)
    output reg         ch_tap_we,
    output reg  [7:0]  ch_tap_addr,
    output reg  [31:0] ch_tap_wdata,
    output reg  [15:0] ch_tap_seq
);

`include "dvbt2_frame_tables.vh"
`include "dvbt2_rx_tables.vh"

// ============================================================================
// Parameter Decode Functions (identical to dvbt2_tx_fec / dvbt2_tx_frame)
// ============================================================================
function [13:0] rate_k_ldpc(input [2:0] r);
    case (r)
        3'd1: rate_k_ldpc = 14'd7200;
        3'd2: rate_k_ldpc = 14'd9720;
        3'd3: rate_k_ldpc = 14'd10800;
        3'd4: rate_k_ldpc = 14'd11880;
        3'd5: rate_k_ldpc = 14'd12600;
        default: rate_k_ldpc = 14'd13320;
    endcase
endfunction

function [5:0] rate_q_val(input [2:0] r);
    case (r)
        3'd1: rate_q_val = 6'd25;
        3'd2: rate_q_val = 6'd18;
        3'd3: rate_q_val = 6'd15;
        3'd4: rate_q_val = 6'd12;
        3'd5: rate_q_val = 6'd10;
        default: rate_q_val = 6'd8;
    endcase
endfunction

function [4:0] col_twist(input [1:0] m, input [3:0] c);
    begin
        if (m == 2'd2) begin
            case (c)
                4'd0, 4'd1, 4'd2: col_twist = 5'd0;
                4'd3, 4'd4, 4'd5: col_twist = 5'd2;
                4'd6, 4'd7, 4'd8: col_twist = 5'd3;
                4'd9:             col_twist = 5'd6;
                default:          col_twist = 5'd7;
            endcase
        end else begin
            case (c)
                4'd0, 4'd1, 4'd2: col_twist = 5'd0;
                4'd3:             col_twist = 5'd1;
                4'd4:             col_twist = 5'd7;
                4'd5, 4'd6:       col_twist = 5'd20;
                default:          col_twist = 5'd21;
            endcase
        end
    end
endfunction

function [3:0] demux_dst(input [1:0] m, input [3:0] j);
    begin
        if (m == 2'd1) begin
            case (j[2:0])
                3'd0: demux_dst = 4'd7; 3'd1: demux_dst = 4'd1;
                3'd2: demux_dst = 4'd4; 3'd3: demux_dst = 4'd2;
                3'd4: demux_dst = 4'd5; 3'd5: demux_dst = 4'd3;
                3'd6: demux_dst = 4'd6; default: demux_dst = 4'd0;
            endcase
        end else if (m == 2'd2) begin
            case (j)
                4'd0: demux_dst = 4'd11; 4'd1: demux_dst = 4'd7;
                4'd2: demux_dst = 4'd3;  4'd3: demux_dst = 4'd10;
                4'd4: demux_dst = 4'd6;  4'd5: demux_dst = 4'd2;
                4'd6: demux_dst = 4'd9;  4'd7: demux_dst = 4'd5;
                4'd8: demux_dst = 4'd1;  4'd9: demux_dst = 4'd8;
                4'd10: demux_dst = 4'd4; default: demux_dst = 4'd0;
            endcase
        end else begin
            case (j[2:0])
                3'd0: demux_dst = 4'd7; 3'd1: demux_dst = 4'd3;
                3'd2: demux_dst = 4'd1; 3'd3: demux_dst = 4'd5;
                3'd4: demux_dst = 4'd2; 3'd5: demux_dst = 4'd6;
                3'd6: demux_dst = 4'd4; default: demux_dst = 4'd0;
            endcase
        end
    end
endfunction

function [12:0] calc_shift_p(input [1:0] m, input [7:0] fidx);
    reg [12:0] rev;
    reg [12:0] nc;
    begin
        case (m)
            2'd0: begin
                rev = {fidx[0], fidx[1], fidx[2], fidx[3], fidx[4], fidx[5], fidx[6], fidx[7], 5'd0};
                nc  = 13'd8100;
            end
            2'd1: begin
                rev = {1'd0, fidx[0], fidx[1], fidx[2], fidx[3], fidx[4], fidx[5], fidx[6], fidx[7], 4'd0};
                nc  = 13'd4050;
            end
            2'd2: begin
                rev = {1'd0, fidx[0], fidx[1], fidx[2], fidx[3], fidx[4], fidx[5], fidx[6], fidx[7], 4'd0};
                nc  = 13'd2700;
            end
            default: begin
                rev = {2'd0, fidx[0], fidx[1], fidx[2], fidx[3], fidx[4], fidx[5], fidx[6], fidx[7], 3'd0};
                nc  = 13'd2025;
            end
        endcase
        if (rev >= nc) rev = rev - nc;
        calc_shift_p = rev;
    end
endfunction

// Pilot pattern decode
reg [4:0]  pp_dx;
reg [2:0]  pp_dy;
reg [10:0] pp_c_data;
reg [10:0] pp_c_fc;
reg        pp_has_fc;
reg [14:0] inv_a_sp_q14; // round((1 / a_sp) * 16384)
always @(*) begin
    case (cfg_pp)
        3'd1:    begin pp_dx = 5'd3;  pp_dy = 3'd4; pp_c_data = 11'd1522; pp_c_fc = 11'd1136; pp_has_fc = 1'b1; inv_a_sp_q14 = 15'd12288; end // 3/4
        3'd2:    begin pp_dx = 5'd6;  pp_dy = 3'd2; pp_c_data = 11'd1532; pp_c_fc = 11'd1420; pp_has_fc = 1'b1; inv_a_sp_q14 = 15'd12288; end // 3/4
        3'd3:    begin pp_dx = 5'd6;  pp_dy = 3'd4; pp_c_data = 11'd1596; pp_c_fc = 11'd1420; pp_has_fc = 1'b1; inv_a_sp_q14 = 15'd9362;  end // 4/7
        3'd4:    begin pp_dx = 5'd12; pp_dy = 3'd2; pp_c_data = 11'd1602; pp_c_fc = 11'd1562; pp_has_fc = 1'b1; inv_a_sp_q14 = 15'd9362;  end // 4/7
        3'd5:    begin pp_dx = 5'd12; pp_dy = 3'd4; pp_c_data = 11'd1632; pp_c_fc = 11'd1562; pp_has_fc = 1'b1; inv_a_sp_q14 = 15'd9362;  end // 4/7
        3'd6:    begin pp_dx = 5'd24; pp_dy = 3'd2; pp_c_data = 11'd1668; pp_c_fc = 11'd1668; pp_has_fc = 1'b0; inv_a_sp_q14 = 15'd7022;  end // 3/7
        default: begin pp_dx = 5'd24; pp_dy = 3'd4; pp_c_data = 11'd1646; pp_c_fc = 11'd1632; pp_has_fc = 1'b1; inv_a_sp_q14 = 15'd7022;  end // 3/7
    endcase
end
localparam [14:0] INV_A_P2_Q14 = 15'd14713; // round((1 / 1.11355287) * 16384)
localparam [14:0] INV_A_CP_Q14 = 15'd12288; // round(0.75 * 16384)

// ============================================================================
// On-Chip BRAMs:
//   sym_raw_ram : 2048  x 32-bit FFT / in-place de-rotated carriers (2 BRAM36)
//   pil_k_ram   : 1024  x 11-bit pilot indices        (0.5 BRAM36)
//   pil_h_ram   : 1024  x 32-bit pilot H estimates    (1 BRAM36)
//   h_est_ram   : 2048  x 32-bit interpolated H[k]    (2 BRAM36)
//   sym_eq_ram  : 2048  x 18-bit equalized Q7 IQ      (1 BRAM36)
//   l1_snap_ram : 4096  x 16-bit P2 L1 snapshot       (2 BRAM36)
//   rx_ti_ram   : 65536 x 14-bit ping-pong TI buffer  (28 BRAM36, Q5 7b+7b, -8 BRAM36)
//   NOTE: sym_raw_ram, h_est_ram, and rx_ti_ram are wrapped in
//   keep_hierarchy dvbt2_sdp_bram modules so Vivado Cross-Boundary Optimization
//   cannot pull their synchronous read registers into downstream DSP48E1 AREGs
//   (which would otherwise break BRAM inference and fall back to LUTRAM).
// ============================================================================
(* ram_style = "block" *) reg [10:0] pil_k_ram   [0:1023];
(* ram_style = "block" *) reg [31:0] pil_h_ram   [0:1023];
(* ram_style = "block" *) reg [17:0] sym_eq_ram  [0:2047];
(* ram_style = "block" *) reg [15:0] l1_snap_ram [0:4095];

// BRAM access wires/regs
reg         raw_we;   reg [10:0] raw_waddr, raw_raddr; reg [31:0] raw_wdata; wire [31:0] raw_rdata;
reg         pil_we;   reg [9:0]  pil_waddr, pil_raddr; reg [10:0] pil_kw; reg [31:0] pil_hw;
                      reg [10:0] pil_kr;    reg [31:0] pil_hr;
reg         hest_we;  reg [10:0] hest_waddr, hest_raddr; reg [31:0] hest_wdata; wire [31:0] hest_rdata;
reg         eq_we;    reg [10:0] eq_waddr, eq_raddr;   reg [17:0] eq_wdata, eq_rdata;
reg         l1_we;    reg [11:0] l1_waddr;             reg [15:0] l1_wdata;
reg         ti_we;    reg [15:0] ti_waddr, ti_raddr;   reg [13:0] ti_wdata; wire [13:0] ti_rdata;

(* keep_hierarchy = "yes" *) dvbt2_sdp_bram #(.AW(11), .DW(32)) u_sym_raw_ram (
    .clk(clk), .we(raw_we), .waddr(raw_waddr), .wdata(raw_wdata), .raddr(raw_raddr), .rdata(raw_rdata)
);
(* keep_hierarchy = "yes" *) dvbt2_sdp_bram #(.AW(11), .DW(32)) u_h_est_ram (
    .clk(clk), .we(hest_we), .waddr(hest_waddr), .wdata(hest_wdata), .raddr(hest_raddr), .rdata(hest_rdata)
);
(* keep_hierarchy = "yes" *) dvbt2_sdp_bram #(.AW(16), .DW(14)) u_rx_ti_ram (
    .clk(clk), .we(ti_we), .waddr(ti_waddr), .wdata(ti_wdata), .raddr(ti_raddr), .rdata(ti_rdata)
);

always @(posedge clk) begin
    if (pil_we) begin
        pil_k_ram[pil_waddr] <= pil_kw;
        pil_h_ram[pil_waddr] <= pil_hw;
    end
    pil_kr <= pil_k_ram[pil_raddr];
    pil_hr <= pil_h_ram[pil_raddr];
end
always @(posedge clk) begin
    if (eq_we) sym_eq_ram[eq_waddr] <= eq_wdata;
    eq_rdata <= sym_eq_ram[eq_raddr];
end
always @(posedge clk) begin
    if (l1_we) l1_snap_ram[l1_waddr] <= l1_wdata;
    l1_rd_data <= l1_snap_ram[l1_rd_addr];
end

// ============================================================================
// Quarter-Wave Cos/Sin Evaluator from 18-bit signed angle (2^17 = pi)
//   angle[17:16] = quadrant (00: [0,pi/2), 01: [pi/2,pi), 10: [-pi,-pi/2), 11: [-pi/2,0))
//   angle[15:8]  = 8-bit index within quadrant
// ============================================================================
reg [17:0] rot_ang;
wire [1:0]  ang_q  = rot_ang[17:16];
wire [7:0]  ang_lo = rot_ang[15:8];
wire [7:0]  sin_idx = ang_q[0] ? ~ang_lo : ang_lo;
wire [7:0]  cos_idx = ang_q[0] ?  ang_lo : ~ang_lo;
wire [14:0] sin_mag = dvbt2_qsin_q14(sin_idx);
wire [14:0] cos_mag = dvbt2_qsin_q14(cos_idx);
wire signed [15:0] rot_sin_q14 = ang_q[1] ? -$signed({1'b0, sin_mag}) : $signed({1'b0, sin_mag});
wire signed [15:0] rot_cos_q14 = (ang_q == 2'b01 || ang_q == 2'b10) ? -$signed({1'b0, cos_mag}) : $signed({1'b0, cos_mag});

// ============================================================================
// Frontend Symbol Equalizer & Frequency De-Interleaver FSM
// ============================================================================
localparam [3:0]
    FE_HUNT_HDR   = 4'd0,
    FE_RECV_SYM   = 4'd1,
    FE_P2_SLOPE   = 4'd2,
    FE_CORDIC     = 4'd3,
    FE_DEROT      = 4'd4,
    FE_PIL_EXT    = 4'd5,
    FE_PIL_INTERP = 4'd6,
    FE_EQ_RUN     = 4'd7,
    FE_DEFI       = 4'd8;

reg [3:0]  fe_state;
reg        in_frame;
reg [8:0]  cur_sym;
reg [10:0] fe_k;
reg        fe_pipe_v;
reg [10:0] fe_pipe_k;

assign in_ready = enable && (fe_state == FE_HUNT_HDR || fe_state == FE_RECV_SYM);

// P2 timing slope & CORDIC state
reg signed [15:0] prev_pr, prev_pi;
reg               has_prev_p;
reg signed [47:0] slope_re, slope_im;
reg signed [31:0] cx, cy;
reg signed [17:0] cz;
reg [4:0]         c_step;
reg signed [17:0] dphi_per_k; // 18-bit signed angle/carrier (2^17 = pi)

// Pilot extraction + interpolation state
reg [9:0]  n_pil;
reg [9:0]  pil_j;
reg [10:0] sp_next_k;
reg [6:0]  sp_stride;
reg [1:0]  p2_mod3;
reg [2:0]  fe_pipe_role;
// 3-tap binomial smoother + additive linear interp registers
reg [1:0]  ip_phase;      // 0=prime0, 1=prime1, 2=prime2, 3=run
reg [1:0]  ip_seg_st;     // 0=latch br/bi/dr/di/idk, 1=mul step, 2=emit H[ip_k]
reg signed [16:0] ip_dr17_r, ip_di17_r;
reg [15:0] ip_idk_r;
reg [10:0] ip_ka, ip_kb, ip_k, sm_next_k;
reg signed [15:0] sm_prev_r, sm_prev_i;
reg signed [15:0] sm_cur_r,  sm_cur_i;
reg signed [15:0] sm_next_r, sm_next_i;
reg signed [15:0] h_a_r, h_a_i, h_b_r, h_b_i;
reg signed [31:0] hr_acc_q15, hi_acc_q15;
reg signed [31:0] hr_step_q15, hi_step_q15;
reg [47:0] pwr_sum;       // sum((hr*hr + hi*hi) >> 8)
reg [31:0] reg_eps;       // mean_pwr / 256 regularization

// Equalizer 6-stage pipeline (1 mul/stage -> 100 MHz+)
reg        eq_p1_v, eq_p2_v, eq_p3_v, eq_p3b_v, eq_p4_v, eq_p5_v;
reg [10:0] eq_dp_cnt;
reg signed [15:0] eq_p1_yr, eq_p1_yi, eq_p1_hr, eq_p1_hi;
reg signed [31:0] eq_p2_nr, eq_p2_ni; // Y*conj(H)
reg [31:0]        eq_p2_den;          // |H|^2 + reg_eps
reg signed [31:0] eq_p3_nr, eq_p3_ni;
reg [15:0]        eq_p3_m;            // normalized mantissa Q15 [16384..32767]
reg [15:0]        eq_p3_x0;           // LUT seed Q14 [16384..32768]
reg [4:0]         eq_p3_sh;           // shift amount so den = m << sh
reg signed [31:0] eq_p3b_nr, eq_p3b_ni;
reg [15:0]        eq_p3b_x0;
reg [15:0]        eq_p3b_term;        // (2 - m*x0) in Q14
reg [4:0]         eq_p3b_sh;
reg signed [31:0] eq_p4_nr, eq_p4_ni;
reg [15:0]        eq_p4_inv;          // Newton-refined 1/m in Q14
reg [4:0]         eq_p4_sh;
reg signed [47:0] eq_p5_re_mul, eq_p5_im_mul;
reg [4:0]         eq_p5_sh;

// Pipelined FE_P2_SLOPE & FE_DEROT registers (breaks PRBS/LUT + mul + acc chains)
reg               sl1_v, sl2_v;
reg signed [15:0] sl1_hr, sl1_hi;
reg signed [31:0] sl2_re, sl2_im;
reg               dr1_v;
reg [10:0]        dr1_k;
reg signed [15:0] dr1_rr, dr1_ri;
reg signed [15:0] dr1_cos, dr1_sin;
// 1-stage pipeline in FE_PIL_EXT (breaks u_sym_raw_ram BRAM -> DSP48 -> pil_hw timing path!)
reg               pe1_v;
reg [10:0]        pe1_k;
reg signed [15:0] pe1_yr, pe1_yi;
reg [14:0]        pe1_ia;
reg               pe1_pneg;

// Pipelined FE_PIL_INTERP 54-bin channel response tap registers
reg        t2_tap_v;
reg [10:0] t2_tap_k;
reg [23:0] t2_tap_p;
reg [28:0] t2_tap_acc;

// Frequency De-Interleaver & TI bank write state
reg [11:0] fi_i;
reg [9:0]  fi_r;
reg [10:0] fi_dp;
reg [10:0] cur_c_act;
reg        fi_pipe_v;
reg [10:0] fi_pipe_dst;
reg        ti_wr_bank;
reg        ti_wr_active;
reg [8:0]  ti_exp_sym;
reg        ti_rd_bank;
reg [1:0]  ti_bank_full;
reg [15:0] plp_wr_base;
reg [15:0] plp_cells_need;
reg [8:0]  cur_total_syms;
reg [1:0]  lat_mod   [0:1];
reg [2:0]  lat_rate  [0:1];
reg [7:0]  lat_n_fec [0:1];

// Leading-1 position for 32-bit unsigned den -> normalize into [16384..32767] (bit 14 = 1)
function [4:0] find_msb32(input [31:0] v);
    integer b;
    begin
        find_msb32 = 5'd0;
        for (b = 0; b < 32; b = b + 1)
            if (v[b]) find_msb32 = b[4:0];
    end
endfunction

wire [4:0]  den_msb = find_msb32(eq_p2_den);
wire [4:0]  den_sh  = (den_msb > 5'd14) ? (den_msb - 5'd14) : 5'd0;
/* verilator lint_off UNUSEDSIGNAL */
wire [31:0] den_norm_w = eq_p2_den >> den_sh;
wire [15:0] den_m_q15  = den_norm_w[15:0];
wire [15:0] den_seed   = dvbt2_recip_seed_q14(den_m_q15[13:8]);
// Newton-Raphson: x1 = x0 * (2 - m*x0) split across eq_p3 -> eq_p3b -> eq_p4 (1 mul/stage)
wire [31:0] nr_prod    = {16'd0, eq_p3_m} * {16'd0, eq_p3_x0}; // Q29
wire [31:0] nr_term    = (32'h4000_0000 > nr_prod) ? (32'h4000_0000 - nr_prod) : 32'd1; // Q29 (~1.0 = 2^29)
wire [47:0] nr_x1_full = {32'd0, eq_p3b_x0} * {32'd0, eq_p3b_term}; // Q14 * Q14 = Q28
wire [15:0] nr_x1_q14  = nr_x1_full[29:14];

// Final Q7 equalized I & Q: eq_p5 holds registered (nr * inv_q14), then shift & clamp
wire [5:0]         eq_rsh    = {1'b0, eq_p5_sh} + 6'd22;
wire signed [47:0] eq_re_sh  = eq_p5_re_mul >>> eq_rsh;
wire signed [47:0] eq_im_sh  = eq_p5_im_mul >>> eq_rsh;
wire signed [8:0]  eq_re_q7  = (eq_re_sh > 48'sd255) ? 9'sd255 : ((eq_re_sh < -48'sd256) ? -9'sd256 : eq_re_sh[8:0]);
wire signed [8:0]  eq_im_q7  = (eq_im_sh > 48'sd255) ? 9'sd255 : ((eq_im_sh < -48'sd256) ? -9'sd256 : eq_im_sh[8:0]);
/* verilator lint_on UNUSEDSIGNAL */

// Carrier role combinational helper for fe_k
wire fe_is_p2 = (cur_sym < 9'd8);
wire fe_is_fc = (!fe_is_p2 && pp_has_fc && (cur_sym + 9'd1 == cur_total_syms));
reg [2:0] fe_cur_role;
always @(*) begin
    if (fe_is_p2) begin
        if (p2_mod3 == 2'd0)             fe_cur_role = 3'd1;
        else if (dvbt2_is_p2_tr(fe_k))   fe_cur_role = 3'd4;
        else                             fe_cur_role = 3'd0;
    end else if (fe_is_fc) begin
        if (fe_k == sp_next_k || (cfg_pp == 3'd7 && fe_k == 11'd1703))
            fe_cur_role = 3'd2;
        else
            fe_cur_role = 3'd0;
    end else begin
        if (fe_k == 11'd0 || fe_k == 11'd1704 || fe_k == sp_next_k)
            fe_cur_role = 3'd2;
        else if (dvbt2_is_cp(cfg_pp, fe_k))
            fe_cur_role = 3'd3;
        else
            fe_cur_role = 3'd0;
    end
end

// 2K H0/H1 FI wires
wire [10:0] fi_h0 = {fi_i[0], fi_r[7], fi_r[4], fi_r[1], fi_r[6], fi_r[2], fi_r[9], fi_r[8], fi_r[5], fi_r[3], fi_r[0]};
wire [10:0] fi_h1 = {fi_i[0], fi_r[8], fi_r[6], fi_r[2], fi_r[9], fi_r[5], fi_r[7], fi_r[0], fi_r[1], fi_r[4], fi_r[3]};
wire [10:0] fi_h  = cur_sym[0] ? fi_h1 : fi_h0;
wire        fi_nb = fi_r[9] ^ fi_r[6];

// Initial scattered pilot offset for cur_sym
wire [1:0]  fe_s_mod_dy = (pp_dy == 3'd4) ? cur_sym[1:0] : {1'b0, cur_sym[0]};
wire [10:0] fe_init_sp  = fe_is_fc ? 11'd0 : ({6'd0, pp_dx} * {9'd0, fe_s_mod_dy});
wire [6:0]  fe_init_str = fe_is_fc ? {2'd0, pp_dx} : ({2'd0, pp_dx} * {4'd0, pp_dy});

// Read address muxes for frontend BRAMs
always @(*) begin
    raw_raddr  = fe_k;
    pil_raddr  = pil_j;
    hest_raddr = fe_k;
    eq_raddr   = fi_dp;
end

// ============================================================================
// Backend De-Interleaver + MER Estimator + 6-bit Soft LLR Streamer FSM
// ============================================================================
localparam [2:0]
    BE_IDLE      = 3'd0,
    BE_MER       = 3'd1,
    BE_FEC_INIT  = 3'd2,
    BE_CELL_RD   = 3'd3,
    BE_CELL_GET  = 3'd4,
    BE_EMIT_LLR  = 3'd5,
    BE_CELL_ADDR = 3'd6,
    BE_CELL_RD2  = 3'd7;

reg [2:0]  be_state;
reg [1:0]  be_mod;
reg [7:0]  be_n_fec;
reg [12:0] be_n_cells;
reg [10:0] be_nrows_ti;
reg [12:0] be_nr_rows;    // 8100 (QPSK), 2025 (16QAM), 1350 (64QAM), 2025 (256QAM)
reg [3:0]  be_nc_cols;    // 2, 8, 12, 8
reg [3:0]  be_ci_nr;      // 13, 12, 12, 11
reg [13:0] be_k_ldpc;
reg [5:0]  be_q_val;
reg [10:0] be_ti_ncols;   // 5 * be_n_fec
reg [7:0]  be_f;          // 0 .. be_n_fec - 1
reg [12:0] be_shift_p;

// MER measurement & auto LLR scale (pipelined to break 36-BRAM Tco + sqr + acc)
reg [8:0]         mer_idx;
reg               mer_pipe_v, mer_pipe_v2, mer_pipe_v3, mer_pipe_v4, mer_pipe_v5;
reg signed [9:0]  mer_ei_r, mer_eq_r;
reg [19:0]        mer_d2_r;
reg [31:0]        mer_sum_tmp;
reg [12:0]        bci_pos_r;
reg [2:0]         b_c5_r;
reg [10:0]        b_ti_r_r;
reg               ti_addr_phase;
reg [1:0]         ti_rd_phase;
reg [13:0]        ti_rdata_r;
// Registered QAM distance stage (breaks ti_rdata_r -> abs -> sub -> scale -> row_llrs critical path!)
reg signed [9:0]  be_d_re_r, be_d_im_r;
reg signed [9:0]  be_d16_i_r, be_d16_q_r;
reg signed [9:0]  be_d64_i1_r, be_d64_q1_r, be_d64_i2_r, be_d64_q2_r;
reg signed [9:0]  be_d256_i2_r, be_d256_q2_r, be_d256_i3_r, be_d256_q3_r;    // Extra output pipeline register after 36-BRAM u_rx_ti_ram

// Row/col + on-the-fly Cell Interleaver LFSR
reg [12:0] be_row;
reg [3:0]  be_col;
reg        be_sub;        // 0 or 1 (for 16QAM/64QAM: 2 cells per row!)
reg [13:0] bci_i;
reg [11:0] bci_r;
reg [12:0] bci_l0;
reg        bci_valid;
reg signed [5:0] row_llrs [0:11];
reg [13:0] be_emitted;

wire [12:0] bci_next_val = (be_ci_nr == 4'd11) ? {2'd0, bci_i[0], bci_r[9:0]} :
                           (be_ci_nr == 4'd12) ? {1'd0, bci_i[0], bci_r[10:0]} :
                                                 {bci_i[0], bci_r[11:0]};
wire        bci_nb = (be_ci_nr == 4'd11) ? (bci_r[0] ^ bci_r[3]) :
                     (be_ci_nr == 4'd12) ? (bci_r[0] ^ bci_r[2]) :
                                           (bci_r[0] ^ bci_r[1] ^ bci_r[4] ^ bci_r[6]);

/* verilator lint_off UNUSEDSIGNAL */
wire [13:0] bci_pos_sum  = {1'b0, bci_l0} + {1'b0, be_shift_p};
wire [13:0] bci_pos_diff = bci_pos_sum - {1'b0, be_n_cells};
wire [12:0] bci_pos      = (bci_pos_sum >= {1'b0, be_n_cells}) ? bci_pos_diff[12:0] : bci_pos_sum[12:0];
/* verilator lint_on UNUSEDSIGNAL */

// Division-free 5-column Time De-Interleaver address from registered bci_pos_r
wire [12:0] nr1 = {2'd0, be_nrows_ti};
wire [12:0] nr2 = {1'b0, be_nrows_ti, 1'b0};
wire [12:0] nr3 = nr2 + nr1;
wire [12:0] nr4 = {be_nrows_ti, 2'd0};
reg [2:0]  b_c5;
reg [10:0] b_ti_r;
always @(*) begin
    if (bci_pos_r < nr1)      begin b_c5 = 3'd0; b_ti_r = bci_pos_r[10:0]; end
    else if (bci_pos_r < nr2) begin b_c5 = 3'd1; b_ti_r = bci_pos_r[10:0] - be_nrows_ti; end
    else if (bci_pos_r < nr3) begin b_c5 = 3'd2; b_ti_r = bci_pos_r[10:0] - nr2[10:0]; end
    else if (bci_pos_r < nr4) begin b_c5 = 3'd3; b_ti_r = bci_pos_r[10:0] - nr3[10:0]; end
    else                      begin b_c5 = 3'd4; b_ti_r = bci_pos_r[10:0] - nr4[10:0]; end
end

/* verilator lint_off UNUSEDSIGNAL */
wire [15:0] be_ti_off = ({5'd0, b_ti_r_r} * {5'd0, be_ti_ncols}) + ({5'd0, be_f, 2'd0} + {8'd0, be_f}) + {13'd0, b_c5_r};
/* verilator lint_on UNUSEDSIGNAL */

// Combinational soft 6-bit LLR demapper from registered Q5->Q7 ti_rdata_r = {im_q5[6:0], re_q5[6:0]}
wire signed [8:0] d_re = {ti_rdata_r[6:0], 2'b00};
wire signed [8:0] d_im = {ti_rdata_r[13:7], 2'b00};
wire [8:0]        d_aI = d_re[8] ? -d_re : d_re;
wire [8:0]        d_aQ = d_im[8] ? -d_im : d_im;

// Exact Q7 decision boundaries (1.0 = 128):
//   16QAM : d = 2/sqrt(10)*128  = 81
//   64QAM : d1 = 4/sqrt(42)*128 = 79, d2 = 2/sqrt(42)*128 = 40
//   256QAM: d1 = 8/sqrt(170)*128= 79, d2 = 4/sqrt(170)*128= 39, d3 = 2/sqrt(170)*128 = 20
// Zero-multiplier shift-add exact LLR scaling matching Q4 gains {16, 24, 36, 56} / 64:
//   QPSK (16/64=1/4), 16QAM (24/64=3/8), 64QAM (36/64=9/16), 256QAM (56/64=7/8)
/* verilator lint_off UNUSEDSIGNAL */
function signed [5:0] scale_llr6_mod(input signed [9:0] dist_q7, input [1:0] mod_sel);
    reg signed [14:0] d15;
    reg signed [14:0] sh;
    begin
        d15 = {{5{dist_q7[9]}}, dist_q7};
        case (mod_sel)
            2'd0:    sh = d15 >>> 2;                       // * 16 / 64
            2'd1:    sh = ((d15 <<< 1) + d15) >>> 3;       // * 24 / 64
            2'd2:    sh = ((d15 <<< 3) + d15) >>> 4;       // * 36 / 64
            default: sh = ((d15 <<< 3) - d15) >>> 3;       // * 56 / 64
        endcase
        if (sh > 15'sd31)       scale_llr6_mod = 6'sd31;
        else if (sh < -15'sd31) scale_llr6_mod = -6'sd31;
        else                    scale_llr6_mod = sh[5:0];
    end
endfunction
/* verilator lint_on UNUSEDSIGNAL */

wire signed [9:0] q64_dI1  = $signed({1'b0, d_aI}) - 10'sd79;
wire signed [9:0] q64_dQ1  = $signed({1'b0, d_aQ}) - 10'sd79;
wire [9:0]        q64_rI1  = q64_dI1[9] ? -q64_dI1 : q64_dI1;
wire [9:0]        q64_rQ1  = q64_dQ1[9] ? -q64_dQ1 : q64_dQ1;

wire signed [9:0] q256_dI2 = $signed(q64_rI1) - 10'sd39;
wire signed [9:0] q256_dQ2 = $signed(q64_rQ1) - 10'sd39;
wire [9:0]        q256_rI2 = q256_dI2[9] ? -q256_dI2 : q256_dI2;
wire [9:0]        q256_rQ2 = q256_dQ2[9] ? -q256_dQ2 : q256_dQ2;

// Registered-distance zero-multiplier 6-bit soft LLRs (max 3 LUT levels -> >200 MHz!)
wire signed [5:0] llr_b0     = scale_llr6_mod(be_d_re_r,    be_mod);
wire signed [5:0] llr_b1     = scale_llr6_mod(be_d_im_r,    be_mod);
wire signed [5:0] llr_16_b2  = scale_llr6_mod(be_d16_i_r,   2'd1);
wire signed [5:0] llr_16_b3  = scale_llr6_mod(be_d16_q_r,   2'd1);
wire signed [5:0] llr_64_b2  = scale_llr6_mod(be_d64_i1_r,  2'd2);
wire signed [5:0] llr_64_b3  = scale_llr6_mod(be_d64_q1_r,  2'd2);
wire signed [5:0] llr_64_b4  = scale_llr6_mod(be_d64_i2_r,  2'd2);
wire signed [5:0] llr_64_b5  = scale_llr6_mod(be_d64_q2_r,  2'd2);
wire signed [5:0] llr_256_b4 = scale_llr6_mod(be_d256_i2_r, 2'd3);
wire signed [5:0] llr_256_b5 = scale_llr6_mod(be_d256_q2_r, 2'd3);
wire signed [5:0] llr_256_b6 = scale_llr6_mod(be_d256_i3_r, 2'd3);
wire signed [5:0] llr_256_b7 = scale_llr6_mod(be_d256_q3_r, 2'd3);

// O(1) Square-QAM MER error for Q7 (d_re, d_im)
reg signed [8:0] mer_ref_i, mer_ref_q;
always @(*) begin
    case (be_mod)
        2'd0: begin
            mer_ref_i = d_re[8] ? -9'sd91 : 9'sd91;
            mer_ref_q = d_im[8] ? -9'sd91 : 9'sd91;
        end
        2'd1: begin
            mer_ref_i = d_re[8] ? ((d_aI > 9'd81) ? -9'sd121 : -9'sd40) : ((d_aI > 9'd81) ? 9'sd121 : 9'sd40);
            mer_ref_q = d_im[8] ? ((d_aQ > 9'd81) ? -9'sd121 : -9'sd40) : ((d_aQ > 9'd81) ? 9'sd121 : 9'sd40);
        end
        2'd2: begin
            if      (d_aI > 9'd119) mer_ref_i = d_re[8] ? -9'sd138 : 9'sd138;
            else if (d_aI > 9'd79)  mer_ref_i = d_re[8] ? -9'sd99  : 9'sd99;
            else if (d_aI > 9'd40)  mer_ref_i = d_re[8] ? -9'sd59  : 9'sd59;
            else                    mer_ref_i = d_re[8] ? -9'sd20  : 9'sd20;
            if      (d_aQ > 9'd119) mer_ref_q = d_im[8] ? -9'sd138 : 9'sd138;
            else if (d_aQ > 9'd79)  mer_ref_q = d_im[8] ? -9'sd99  : 9'sd99;
            else if (d_aQ > 9'd40)  mer_ref_q = d_im[8] ? -9'sd59  : 9'sd59;
            else                    mer_ref_q = d_im[8] ? -9'sd20  : 9'sd20;
        end
        default: begin
            if      (d_aI > 9'd138) mer_ref_i = d_re[8] ? -9'sd147 : 9'sd147;
            else if (d_aI > 9'd118) mer_ref_i = d_re[8] ? -9'sd128 : 9'sd128;
            else if (d_aI > 9'd98)  mer_ref_i = d_re[8] ? -9'sd108 : 9'sd108;
            else if (d_aI > 9'd79)  mer_ref_i = d_re[8] ? -9'sd88  : 9'sd88;
            else if (d_aI > 9'd59)  mer_ref_i = d_re[8] ? -9'sd69  : 9'sd69;
            else if (d_aI > 9'd39)  mer_ref_i = d_re[8] ? -9'sd49  : 9'sd49;
            else if (d_aI > 9'd20)  mer_ref_i = d_re[8] ? -9'sd29  : 9'sd29;
            else                    mer_ref_i = d_re[8] ? -9'sd10  : 9'sd10;
            if      (d_aQ > 9'd138) mer_ref_q = d_im[8] ? -9'sd147 : 9'sd147;
            else if (d_aQ > 9'd118) mer_ref_q = d_im[8] ? -9'sd128 : 9'sd128;
            else if (d_aQ > 9'd98)  mer_ref_q = d_im[8] ? -9'sd108 : 9'sd108;
            else if (d_aQ > 9'd79)  mer_ref_q = d_im[8] ? -9'sd88  : 9'sd88;
            else if (d_aQ > 9'd59)  mer_ref_q = d_im[8] ? -9'sd69  : 9'sd69;
            else if (d_aQ > 9'd39)  mer_ref_q = d_im[8] ? -9'sd49  : 9'sd49;
            else if (d_aQ > 9'd20)  mer_ref_q = d_im[8] ? -9'sd29  : 9'sd29;
            else                    mer_ref_q = d_im[8] ? -9'sd10  : 9'sd10;
        end
    endcase
end
wire signed [9:0]  mer_ei  = d_re - mer_ref_i;
wire signed [9:0]  mer_eq  = d_im - mer_ref_q;
wire signed [19:0] mer_ei2 = mer_ei_r * mer_ei_r;
wire signed [19:0] mer_eq2 = mer_eq_r * mer_eq_r;
wire [19:0]        mer_d2  = $unsigned(mer_ei2 + mer_eq2);

// Exact Bit+Parity De-Interleaver LDPC address (identical to dvbt2_tx_fec.v!)
// Pipelined Bit+Parity De-Interleaver address calculation (1 mul/stage -> 100 MHz+)
reg [11:0] be_rr;
always @(*) begin
    if (be_row[11:0] >= {7'd0, col_twist(be_mod, be_col)})
        be_rr = be_row[11:0] - {7'd0, col_twist(be_mod, be_col)};
    else
        be_rr = be_row[11:0] + be_nr_rows[11:0] - {7'd0, col_twist(be_mod, be_col)};
end

reg               em1_v, em2_v, em3_v;
reg               em1_first, em2_first, em3_first;
reg               em1_last, em2_last, em3_last;
reg               em1_row_end, em2_row_end, em3_row_end;
reg signed [5:0]  em1_llr, em2_llr, em3_llr;
reg [13:0]        em1_u_idx, em2_u_idx, em3_u_idx;
reg               em2_is_par, em3_is_par;
reg [8:0]         em2_u_off;
reg [7:0]         em2_t, em3_t;
reg [8:0]         em3_s;

wire [13:0] em1_u_off_w = em1_u_idx - be_k_ldpc;
/* verilator lint_off UNUSEDSIGNAL */
wire [35:0] em1_t_mul_w = {22'd0, em1_u_off_w} * 36'd11651;
/* verilator lint_on UNUSEDSIGNAL */

wire [12:0] be_shift_calc = calc_shift_p(be_mod, be_f);

// ============================================================================
// Sequential Logic: Frontend & Backend FSMs
// ============================================================================
wire [12:0] cfg_n_cells = (cfg_mod == 2'd0) ? 13'd8100 :
                          (cfg_mod == 2'd1) ? 13'd4050 :
                          (cfg_mod == 2'd2) ? 13'd2700 : 13'd2025;

always @(posedge clk) begin
    if (!rst_n || !enable) begin
        fe_state       <= FE_HUNT_HDR;
        in_frame       <= 1'b0;
        cur_sym        <= 9'd0;
        fe_k           <= 11'd0;
        fe_pipe_v      <= 1'b0;
        fe_pipe_k      <= 11'd0;
        prev_pr        <= 16'sd0;
        prev_pi        <= 16'sd0;
        has_prev_p     <= 1'b0;
        slope_re       <= 48'sd0;
        slope_im       <= 48'sd0;
        dphi_per_k     <= 18'sd0;
        rot_ang        <= 18'd0;
        n_pil          <= 10'd0;
        pil_j          <= 10'd0;
        sp_next_k      <= 11'd0;
        sp_stride      <= 7'd24;
        p2_mod3        <= 2'd0;
        fe_pipe_role   <= 3'd0;
        ip_phase       <= 2'd0;
        pwr_sum        <= 48'd0;
        reg_eps        <= 32'd16;
        eq_p1_v        <= 1'b0; eq_p2_v <= 1'b0; eq_p3_v <= 1'b0; eq_p3b_v <= 1'b0; eq_p4_v <= 1'b0; eq_p5_v <= 1'b0;
        sl1_v          <= 1'b0; sl2_v <= 1'b0; dr1_v <= 1'b0; pe1_v <= 1'b0;
        eq_dp_cnt      <= 11'd0;
        fi_i           <= 12'd0; fi_r <= 10'd0; fi_dp <= 11'd0; fi_pipe_v <= 1'b0;
        cur_c_act      <= 11'd1118;
        cur_total_syms <= 9'd24;
        ti_wr_bank     <= 1'b0;
        ti_wr_active   <= 1'b0;
        ti_exp_sym     <= 9'd0;
        ti_rd_bank     <= 1'b0;
        ti_bank_full   <= 2'b00;
        plp_wr_base    <= 16'd0;
        plp_cells_need <= 16'd0;
        raw_we         <= 1'b0;
        pil_we         <= 1'b0;
        hest_we        <= 1'b0;
        eq_we          <= 1'b0;
        l1_we          <= 1'b0;
        ti_we          <= 1'b0;
        ti_raddr       <= 16'd0;
        l1_seq         <= 16'd0;
        be_state       <= BE_IDLE;
        mer_pipe_v     <= 1'b0; mer_pipe_v2 <= 1'b0; mer_pipe_v3 <= 1'b0; mer_pipe_v4 <= 1'b0; mer_pipe_v5 <= 1'b0;
        mer_ei_r       <= 10'sd0; mer_eq_r <= 10'sd0; mer_d2_r <= 20'd0;
        mer_err_acc    <= 32'd0;
        mer_cnt        <= 16'd0;
        bci_i          <= 14'd0; bci_r <= 12'd0; bci_l0 <= 13'd0; bci_valid <= 1'b0;
        bci_pos_r      <= 13'd0; b_c5_r <= 3'd0; b_ti_r_r <= 11'd0;
        ti_addr_phase  <= 1'b0; ti_rd_phase <= 2'd0; ti_rdata_r <= 14'd0;
        ip_seg_st      <= 2'd0; ip_dr17_r <= 17'sd0; ip_di17_r <= 17'sd0; ip_idk_r <= 16'd0;
        be_d_re_r      <= 10'sd0; be_d_im_r <= 10'sd0;
        be_d16_i_r     <= 10'sd0; be_d16_q_r <= 10'sd0;
        be_d64_i1_r    <= 10'sd0; be_d64_q1_r <= 10'sd0; be_d64_i2_r <= 10'sd0; be_d64_q2_r <= 10'sd0;
        be_d256_i2_r   <= 10'sd0; be_d256_q2_r <= 10'sd0; be_d256_i3_r <= 10'sd0; be_d256_q3_r <= 10'sd0;
        em1_v          <= 1'b0; em2_v <= 1'b0; em3_v <= 1'b0;
        out_llr_idx    <= 14'd0;
        out_llr        <= 6'sd0;
        out_llr_valid  <= 1'b0;
        out_llr_first  <= 1'b0;
        out_llr_last   <= 1'b0;
        frames_rx      <= 32'd0;
        plp_drops      <= 32'd0;
        ch_tap_we      <= 1'b0;
        ch_tap_addr    <= 8'd0;
        ch_tap_wdata   <= 32'd0;
        ch_tap_seq     <= 16'd0;
        t2_tap_v       <= 1'b0;
        t2_tap_k       <= 11'd0;
        t2_tap_p       <= 24'd0;
        t2_tap_acc     <= 29'd0;
    end else begin
        raw_we  <= 1'b0;
        pil_we  <= 1'b0;
        hest_we <= 1'b0;
        eq_we   <= 1'b0;
        l1_we   <= 1'b0;
        ti_we   <= 1'b0;
        ch_tap_we <= 1'b0;
        t2_tap_v  <= 1'b0;
        ti_rdata_r <= ti_rdata;

        // Pipelined 54-bin |H(k)|^2 channel tap accumulator (zero critical-path impact)
        if (t2_tap_v) begin
            if ((t2_tap_k[4:0] == 5'd31) || (t2_tap_k == 11'd1704)) begin
                ch_tap_we    <= 1'b1;
                ch_tap_addr  <= {t2_tap_k[10:5], 2'd0};
                ch_tap_wdata <= {3'd0, t2_tap_acc + {5'd0, t2_tap_p}};
                t2_tap_acc   <= 29'd0;
                if (t2_tap_k == 11'd1704)
                    ch_tap_seq <= ch_tap_seq + 16'd1;
            end else begin
                t2_tap_acc <= (t2_tap_k[4:0] == 5'd0) ? {5'd0, t2_tap_p} : (t2_tap_acc + {5'd0, t2_tap_p});
            end
        end

        // ====================================================================
        // Frontend Symbol Processing Pipeline
        // ====================================================================
        case (fe_state)
            FE_HUNT_HDR: begin
                if (in_valid && in_word[31:16] == 16'hD2F2) begin
                    if (in_word[15]) begin
                        in_frame       <= 1'b1;
                        cur_sym        <= 9'd0;
                        cur_total_syms <= 9'd8 + {1'b0, cfg_l_data};
                        plp_wr_base    <= 16'd0;
                        plp_cells_need <= ({8'd0, cfg_n_fec} * {3'd0, cfg_n_cells});
                        // Latch bank availability once at symbol 0: never half-write a bank mid-frame!
                        ti_wr_active   <= cfg_plp_en && !ti_bank_full[ti_wr_bank];
                        ti_exp_sym     <= 9'd1;
                    end else begin
                        cur_sym <= in_word[8:0];
                        if (in_word[8:0] != ti_exp_sym)
                            ti_wr_active <= 1'b0;
                        else
                            ti_exp_sym <= ti_exp_sym + 9'd1;
                    end
                    fe_k     <= 11'd0;
                    fe_state <= FE_RECV_SYM;
                end
            end

            FE_RECV_SYM: begin
                if (in_valid) begin
                    raw_we    <= 1'b1;
                    raw_waddr <= fe_k;
                    raw_wdata <= in_word;
                    if (fe_k == 11'd1704) begin
                        if (in_frame && (cur_sym < cur_total_syms)) begin
                            if (cur_sym == 9'd0) begin
                                fe_k       <= 11'd0;
                                fe_pipe_v  <= 1'b0;
                                sl1_v      <= 1'b0;
                                sl2_v      <= 1'b0;
                                has_prev_p <= 1'b0;
                                slope_re   <= 48'sd0;
                                slope_im   <= 48'sd0;
                                fe_state   <= FE_P2_SLOPE;
                            end else begin
                                fe_k      <= 11'd0;
                                fe_pipe_v <= 1'b0;
                                dr1_v     <= 1'b0;
                                // Start angle = -dphi * (-852) = +dphi * 852
                                rot_ang   <= $unsigned(dphi_per_k * 18'sd852);
                                fe_state  <= FE_DEROT;
                            end
                        end else begin
                            fe_state <= FE_HUNT_HDR;
                        end
                    end else begin
                        fe_k <= fe_k + 11'd1;
                    end
                end
            end

            // 3-stage pipelined P2[0] dense pilot timing slope: sum H[k] * conj(H[k-3])
            FE_P2_SLOPE: begin
                // Stage 3: accumulate 32-bit products into 48-bit slope_re / slope_im
                if (sl2_v) begin
                    slope_re <= slope_re + {{16{sl2_re[31]}}, sl2_re};
                    slope_im <= slope_im + {{16{sl2_im[31]}}, sl2_im};
                end

                // Stage 2: complex conjugate multiply with previous pilot
                if (sl1_v) begin
                    sl2_v      <= has_prev_p;
                    sl2_re     <= ($signed(sl1_hr) * $signed(prev_pr)) + ($signed(sl1_hi) * $signed(prev_pi));
                    sl2_im     <= ($signed(sl1_hi) * $signed(prev_pr)) - ($signed(sl1_hr) * $signed(prev_pi));
                    prev_pr    <= sl1_hr;
                    prev_pi    <= sl1_hi;
                    has_prev_p <= 1'b1;
                end else begin
                    sl2_v <= 1'b0;
                end

                // Stage 1: pilot PRBS sign removal on raw_rdata
                if (fe_pipe_v) begin
                    begin : blk_slp
                        reg signed [15:0] rr, ri;
                        reg pneg;
                        rr   = raw_rdata[15:0];
                        ri   = raw_rdata[31:16];
                        pneg = DVBT2_PILOT_WK_VEC[fe_pipe_k] ^ DVBT2_FRAME_RL_VEC[0];
                        sl1_v  <= 1'b1;
                        sl1_hr <= pneg ? -rr : rr;
                        sl1_hi <= pneg ? -ri : ri;
                    end
                end else begin
                    sl1_v <= 1'b0;
                end

                if (fe_k <= 11'd1704) begin
                    fe_pipe_v <= 1'b1;
                    fe_pipe_k <= fe_k;
                    if (fe_k + 11'd3 <= 11'd1704)
                        fe_k <= fe_k + 11'd3;
                    else
                        fe_k <= 11'd1705; // sentinel
                end else begin
                    fe_pipe_v <= 1'b0;
                    if (!fe_pipe_v && !sl1_v && !sl2_v) begin
                        // Normalize slope_re/slope_im into 32-bit signed CORDIC inputs
                        if (slope_re[47]) begin
                            cx <= -slope_re[47:16];
                            cy <= -slope_im[47:16];
                            cz <= slope_im[47] ? -18'sd131072 : 18'sd131071;
                        end else begin
                            cx <= slope_re[47:16];
                            cy <= slope_im[47:16];
                            cz <= 18'sd0;
                        end
                        c_step   <= 5'd0;
                        fe_state <= FE_CORDIC;
                    end
                end
            end

            // 16-step CORDIC vectoring -> dphi_per_k = atan2(slope_im, slope_re) / 3
            FE_CORDIC: begin
                if (c_step < 5'd16) begin
                    if (cy >= 32'sd0) begin
                        cx <= cx + (cy >>> c_step[3:0]);
                        cy <= cy - (cx >>> c_step[3:0]);
                        cz <= cz + $signed(dvbt2_cordic_atan(c_step[3:0]));
                    end else begin
                        cx <= cx - (cy >>> c_step[3:0]);
                        cy <= cy + (cx >>> c_step[3:0]);
                        cz <= cz - $signed(dvbt2_cordic_atan(c_step[3:0]));
                    end
                    c_step <= c_step + 5'd1;
                end else begin
                    begin : blk_div3
                        /* verilator lint_off UNUSEDSIGNAL */
                        reg signed [35:0] prod3;
                        /* verilator lint_on UNUSEDSIGNAL */
                        prod3      = $signed(cz) * 18'sd21845;
                        dphi_per_k <= prod3[33:16];
                        rot_ang    <= $unsigned(prod3[33:16] * 18'sd852);
                    end
                    fe_k      <= 11'd0;
                    fe_pipe_v <= 1'b0;
                    dr1_v     <= 1'b0;
                    fe_state  <= FE_DEROT;
                end
            end

            // 2-stage pipelined quarter-wave LUT linear phase de-rotation
            FE_DEROT: begin
                // Stage 2: complex multiply from registered cos/sin & raw IQ
                if (dr1_v) begin
                    begin : blk_dr
                        reg signed [31:0] yr, yi;
                        reg signed [15:0] yr16, yi16;
                        yr   = ($signed(dr1_rr) * $signed(dr1_cos) - $signed(dr1_ri) * $signed(dr1_sin)) >>> 14;
                        yi   = ($signed(dr1_rr) * $signed(dr1_sin) + $signed(dr1_ri) * $signed(dr1_cos)) >>> 14;
                        yr16 = (yr > 32'sd32767) ? 16'sd32767 : ((yr < -32'sd32768) ? -16'sd32768 : yr[15:0]);
                        yi16 = (yi > 32'sd32767) ? 16'sd32767 : ((yi < -32'sd32768) ? -16'sd32768 : yi[15:0]);
                        raw_we    <= 1'b1;
                        raw_waddr <= dr1_k;
                        raw_wdata <= {yi16, yr16};
                    end
                end

                // Stage 1: latch raw_rdata & quarter-wave LUT cos/sin
                if (fe_pipe_v) begin
                    dr1_v   <= 1'b1;
                    dr1_k   <= fe_pipe_k;
                    dr1_rr  <= raw_rdata[15:0];
                    dr1_ri  <= raw_rdata[31:16];
                    dr1_cos <= rot_cos_q14;
                    dr1_sin <= rot_sin_q14;
                    rot_ang <= rot_ang - $unsigned(dphi_per_k);
                end else begin
                    dr1_v <= 1'b0;
                end

                if (fe_k <= 11'd1704) begin
                    fe_pipe_v <= 1'b1;
                    fe_pipe_k <= fe_k;
                    fe_k      <= fe_k + 11'd1;
                end else begin
                    fe_pipe_v <= 1'b0;
                    if (!fe_pipe_v && !dr1_v) begin
                        fe_k      <= 11'd0;
                        pe1_v     <= 1'b0;
                        n_pil     <= 10'd0;
                        p2_mod3   <= 2'd0;
                        sp_next_k <= fe_init_sp;
                        sp_stride <= fe_init_str;
                        fe_state  <= FE_PIL_EXT;
                    end
                end
            end

            // 2-stage pipelined pilot extraction H_pil[j] = Y'[k] * (+/-inv_amp)
            FE_PIL_EXT: begin
                // Stage 2: DSP multiply & sign negate from registered pe1_* -> pil_ram
                if (pe1_v) begin
                    begin : blk_pe
                        reg signed [31:0] hr, hi;
                        hr = ($signed(pe1_yr) * $signed({1'b0, pe1_ia})) >>> 14;
                        hi = ($signed(pe1_yi) * $signed({1'b0, pe1_ia})) >>> 14;
                        if (pe1_pneg) begin hr = -hr; hi = -hi; end
                        pil_we    <= 1'b1;
                        pil_waddr <= n_pil;
                        pil_kw    <= pe1_k;
                        pil_hw    <= {hi[15:0], hr[15:0]};
                        n_pil     <= n_pil + 10'd1;
                    end
                end

                // Stage 1: latch raw_rdata & pilot metadata (breaks BRAM -> DSP48 critical path)
                if (fe_pipe_v && (fe_pipe_role == 3'd1 || fe_pipe_role == 3'd2 || fe_pipe_role == 3'd3)) begin
                    pe1_v    <= 1'b1;
                    pe1_k    <= fe_pipe_k;
                    pe1_yr   <= raw_rdata[15:0];
                    pe1_yi   <= raw_rdata[31:16];
                    pe1_ia   <= (fe_pipe_role == 3'd1) ? INV_A_P2_Q14 :
                                (fe_pipe_role == 3'd2) ? inv_a_sp_q14 : INV_A_CP_Q14;
                    pe1_pneg <= DVBT2_PILOT_WK_VEC[fe_pipe_k] ^ DVBT2_FRAME_RL_VEC[cur_sym[7:0]];
                end else begin
                    pe1_v <= 1'b0;
                end

                if (fe_k <= 11'd1704) begin
                    fe_pipe_v    <= 1'b1;
                    fe_pipe_k    <= fe_k;
                    fe_pipe_role <= fe_cur_role;
                    p2_mod3      <= (p2_mod3 == 2'd2) ? 2'd0 : (p2_mod3 + 2'd1);
                    if (fe_k == sp_next_k) sp_next_k <= sp_next_k + {4'd0, sp_stride};
                    fe_k         <= fe_k + 11'd1;
                end else begin
                    fe_pipe_v <= 1'b0;
                    if (!fe_pipe_v && !pe1_v) begin
                        pil_j     <= 10'd0;
                        ip_phase  <= 2'd0;
                        ip_k      <= 11'd0;
                        pwr_sum   <= 48'd0;
                        fe_state  <= FE_PIL_INTERP;
                    end
                end
            end

            // 3-tap binomial smoothing + division-free additive linear interpolation across k = 0..1704
            FE_PIL_INTERP: begin
                case (ip_phase)
                    2'd0: begin
                        // pil_j=0 read issued; request pil_j=1
                        pil_j    <= 10'd1;
                        ip_phase <= 2'd1;
                    end
                    2'd1: begin
                        // pil_kr/pil_hr = pilot 0! Save as h_a and sm_prev/sm_cur
                        ip_ka     <= pil_kr;
                        sm_prev_r <= pil_hr[15:0];
                        sm_prev_i <= pil_hr[31:16];
                        h_a_r     <= pil_hr[15:0];
                        h_a_i     <= pil_hr[31:16];
                        pil_j     <= 10'd2;
                        ip_phase  <= 2'd2;
                    end
                    2'd2: begin
                        // pil_kr/pil_hr = pilot 1! Save as sm_cur & ip_kb
                        ip_kb     <= pil_kr;
                        sm_cur_r  <= pil_hr[15:0];
                        sm_cur_i  <= pil_hr[31:16];
                        pil_j     <= 10'd3;
                        ip_seg_st <= 2'd0;
                        ip_phase  <= 2'd3;
                    end
                    default: begin
                        if (ip_seg_st == 2'd0) begin
                            // Stage 0: Latch smoothed endpoint h_b & difference dr17/di17 + inv_dk (breaks BRAM -> add -> DSP!)
                            begin : blk_seg
                                /* verilator lint_off UNUSEDSIGNAL */
                                reg signed [17:0] sr18, si18;
                                /* verilator lint_on UNUSEDSIGNAL */
                                reg signed [15:0] br, bi;
                                reg [10:0] dk;
                                if (pil_j <= n_pil) begin
                                    sr18 = {{2{sm_prev_r[15]}}, sm_prev_r} + {{1{sm_cur_r[15]}}, sm_cur_r, 1'b0} + {{2{pil_hr[15]}}, pil_hr[15:0]};
                                    si18 = {{2{sm_prev_i[15]}}, sm_prev_i} + {{1{sm_cur_i[15]}}, sm_cur_i, 1'b0} + {{2{pil_hr[31]}}, pil_hr[31:16]};
                                    br   = sr18[17:2];
                                    bi   = si18[17:2];
                                end else begin
                                    br   = sm_cur_r;
                                    bi   = sm_cur_i;
                                end
                                h_b_r      <= br;
                                h_b_i      <= bi;
                                sm_next_k  <= pil_kr;
                                sm_next_r  <= pil_hr[15:0];
                                sm_next_i  <= pil_hr[31:16];
                                dk         = (ip_kb > ip_ka) ? (ip_kb - ip_ka) : 11'd1;
                                ip_idk_r   <= (dk < 11'd64) ? dvbt2_inv_dk_q15(dk[5:0]) : 16'd512;
                                ip_dr17_r  <= {br[15], br} - {h_a_r[15], h_a_r};
                                ip_di17_r  <= {bi[15], bi} - {h_a_i[15], h_a_i};
                                hr_acc_q15 <= $signed({h_a_r[15], h_a_r, 15'd0});
                                hi_acc_q15 <= $signed({h_a_i[15], h_a_i, 15'd0});
                                ip_seg_st  <= 2'd1;
                            end
                        end else if (ip_seg_st == 2'd1) begin
                            // Stage 1: Pure registered DSP multiply dr17_r * idk_r
                            hr_step_q15 <= $signed({{15{ip_dr17_r[16]}}, ip_dr17_r}) * $signed({16'd0, ip_idk_r});
                            hi_step_q15 <= $signed({{15{ip_di17_r[16]}}, ip_di17_r}) * $signed({16'd0, ip_idk_r});
                            ip_seg_st   <= 2'd2;
                        end else begin
                            // Emit interpolated H[ip_k]
                            begin : blk_emit_h
                                reg signed [15:0] cur_hr, cur_hi;
                                /* verilator lint_off UNUSEDSIGNAL */
                                reg signed [31:0] cur_hr2, cur_hi2, cur_p_s;
                                /* verilator lint_on UNUSEDSIGNAL */
                                cur_hr  = hr_acc_q15[30:15];
                                cur_hi  = hi_acc_q15[30:15];
                                hest_we    <= 1'b1;
                                hest_waddr <= ip_k;
                                hest_wdata <= {cur_hi, cur_hr};
                                cur_hr2 = cur_hr * cur_hr;
                                cur_hi2 = cur_hi * cur_hi;
                                cur_p_s = cur_hr2 + cur_hi2;
                                pwr_sum <= pwr_sum + {24'd0, cur_p_s[31:8]};
                                t2_tap_v <= 1'b1;
                                t2_tap_k <= ip_k;
                                t2_tap_p <= cur_p_s[31:8];
                            end
                            if (ip_k == 11'd1704) begin
                                // Done all 1705 carriers! Compute mean_pwr regularization & start Equalizer
                                reg_eps   <= (pwr_sum[47:19] > 29'd16) ? {3'd0, pwr_sum[47:19]} : 32'd16;
                                fe_k      <= 11'd0;
                                p2_mod3   <= 2'd0;
                                sp_next_k <= fe_init_sp;
                                sp_stride <= fe_init_str;
                                eq_dp_cnt <= 11'd0;
                                eq_p1_v   <= 1'b0; eq_p2_v <= 1'b0; eq_p3_v <= 1'b0; eq_p3b_v <= 1'b0; eq_p4_v <= 1'b0; eq_p5_v <= 1'b0;
                                fe_pipe_v <= 1'b0;
                                fe_state  <= FE_EQ_RUN;
                            end else begin
                                ip_k <= ip_k + 11'd1;
                                if (ip_k + 11'd1 < ip_kb || pil_j > n_pil) begin
                                    if (ip_k >= ip_ka && ip_k < ip_kb) begin
                                        hr_acc_q15 <= hr_acc_q15 + hr_step_q15;
                                        hi_acc_q15 <= hi_acc_q15 + hi_step_q15;
                                    end
                                end else begin
                                    // Advance to next pilot segment [ip_kb .. sm_next_k]
                                    ip_ka      <= ip_kb;
                                    ip_kb      <= sm_next_k;
                                    h_a_r      <= h_b_r;
                                    h_a_i      <= h_b_i;
                                    sm_prev_r  <= sm_cur_r;
                                    sm_prev_i  <= sm_cur_i;
                                    sm_cur_r   <= sm_next_r;
                                    sm_cur_i   <= sm_next_i;
                                    pil_j      <= pil_j + 10'd1;
                                    ip_seg_st  <= 2'd0;
                                end
                            end
                        end
                    end
                endcase
            end

            // 4-stage Newton-Raphson Fast-Reciprocal Equalizer (1 active data carrier/clock!)
            FE_EQ_RUN: begin
                // Stage 0 -> Stage 1 (capture BRAM reads for data carriers only)
                eq_p1_v  <= fe_pipe_v && (fe_pipe_role == 3'd0);
                eq_p1_yr <= raw_rdata[15:0];
                eq_p1_yi <= raw_rdata[31:16];
                eq_p1_hr <= hest_rdata[15:0];
                eq_p1_hi <= hest_rdata[31:16];

                // Stage 1 -> Stage 2: Y*conj(H) and |H|^2 + reg_eps (pure signed products!)
                eq_p2_v   <= eq_p1_v;
                eq_p2_nr  <= (eq_p1_yr * eq_p1_hr) + (eq_p1_yi * eq_p1_hi);
                eq_p2_ni  <= (eq_p1_yi * eq_p1_hr) - (eq_p1_yr * eq_p1_hi);
                begin : blk_eq_den
                    reg signed [31:0] hr2_s, hi2_s;
                    hr2_s     = eq_p1_hr * eq_p1_hr;
                    hi2_s     = eq_p1_hi * eq_p1_hi;
                    eq_p2_den <= $unsigned(hr2_s + hi2_s) + reg_eps;
                end

                // Stage 2 -> Stage 3: normalize den -> m_q15 + seed LUT
                eq_p3_v  <= eq_p2_v;
                eq_p3_nr <= eq_p2_nr;
                eq_p3_ni <= eq_p2_ni;
                eq_p3_m  <= den_m_q15;
                eq_p3_x0 <= den_seed;
                eq_p3_sh <= den_sh;

                // Stage 3 -> Stage 3b: compute (2 - m*x0)
                eq_p3b_v    <= eq_p3_v;
                eq_p3b_nr   <= eq_p3_nr;
                eq_p3b_ni   <= eq_p3_ni;
                eq_p3b_x0   <= eq_p3_x0;
                eq_p3b_term <= nr_term[30:15];
                eq_p3b_sh   <= eq_p3_sh;

                // Stage 3b -> Stage 4: finish Newton-Raphson x1 = x0 * (2 - m*x0)
                eq_p4_v   <= eq_p3b_v;
                eq_p4_nr  <= eq_p3b_nr;
                eq_p4_ni  <= eq_p3b_ni;
                eq_p4_inv <= nr_x1_q14;
                eq_p4_sh  <= eq_p3b_sh;

                // Stage 4 -> Stage 5: multiply (nr, ni) * inv_q14
                eq_p5_v      <= eq_p4_v;
                eq_p5_re_mul <= $signed(eq_p4_nr) * $signed({1'b0, eq_p4_inv});
                eq_p5_im_mul <= $signed(eq_p4_ni) * $signed({1'b0, eq_p4_inv});
                eq_p5_sh     <= eq_p4_sh;

                // Stage 5 -> Barrel shift + clamp & write equalized Q7 IQ into sym_eq_ram
                if (eq_p5_v) begin
                    eq_we     <= 1'b1;
                    eq_waddr  <= eq_dp_cnt;
                    eq_wdata  <= {eq_im_q7, eq_re_q7};
                    eq_dp_cnt <= eq_dp_cnt + 11'd1;
                end

                // Feed carriers k = 0..1704
                if (fe_k <= 11'd1704) begin
                    fe_pipe_v    <= 1'b1;
                    fe_pipe_role <= fe_cur_role;
                    p2_mod3      <= (p2_mod3 == 2'd2) ? 2'd0 : (p2_mod3 + 2'd1);
                    if (fe_k == sp_next_k) sp_next_k <= sp_next_k + {4'd0, sp_stride};
                    fe_k         <= fe_k + 11'd1;
                end else begin
                    fe_pipe_v <= 1'b0;
                    if (!eq_p1_v && !eq_p2_v && !eq_p3_v && !eq_p3b_v && !eq_p4_v && !eq_p5_v) begin
                        cur_c_act <= fe_is_p2 ? 11'd1118 : (fe_is_fc ? pp_c_fc : pp_c_data);
                        fi_i      <= 12'd0;
                        fi_r      <= 10'd0;
                        fi_dp     <= 11'd0;
                        fi_pipe_v <= 1'b0;
                        fe_state  <= FE_DEFI;
                    end
                end
            end

            // 2K H0/H1 Frequency De-Interleaver -> l1_snap_ram (P2[0..323]) & rx_ti_ram[ti_wr_bank]
            FE_DEFI: begin
                if (fi_pipe_v) begin
                    if (fe_is_p2 && fi_pipe_dst < 11'd324) begin
                        // Write P2 L1 cell as Q6 signed 8-bit I/Q ({im_q6, re_q6})
                        l1_we    <= 1'b1;
                        l1_waddr <= ({9'd0, cur_sym[2:0]} * 12'd324) + {1'b0, fi_pipe_dst};
                        l1_wdata <= {eq_rdata[17:10], eq_rdata[8:1]};
                    end else if (ti_wr_active && cfg_plp_en) begin
                        begin : blk_ti_wr
                            reg [15:0] dst_cell;
                            if (fe_is_p2)
                                dst_cell = ({13'd0, cur_sym[2:0]} * 16'd794) + {5'd0, (fi_pipe_dst - 11'd324)};
                            else
                                dst_cell = plp_wr_base + {5'd0, fi_pipe_dst};
                            if (dst_cell < plp_cells_need) begin : blk_ti_round
                                reg signed [9:0] tr_r, ti_r;
                                reg signed [6:0] tr7, ti7;
                                tr_r = $signed({eq_rdata[8],  eq_rdata[8:0]})  + 10'sd2;
                                ti_r = $signed({eq_rdata[17], eq_rdata[17:9]}) + 10'sd2;
                                tr7  = (tr_r > 10'sd252) ? 7'sd63 : ((tr_r < -10'sd256) ? -7'sd64 : tr_r[8:2]);
                                ti7  = (ti_r > 10'sd252) ? 7'sd63 : ((ti_r < -10'sd256) ? -7'sd64 : ti_r[8:2]);
                                ti_we    <= 1'b1;
                                ti_waddr <= {ti_wr_bank, dst_cell[14:0]};
                                ti_wdata <= {ti7, tr7};
                            end
                        end
                    end
                end

                if (fi_i < 12'd2048) begin
                    if (fi_h < cur_c_act) begin
                        fi_pipe_v   <= 1'b1;
                        fi_pipe_dst <= fi_h;
                        fi_dp       <= fi_dp + 11'd1;
                    end else begin
                        fi_pipe_v   <= 1'b0;
                    end
                    if (fi_i == 12'd0)      fi_r <= 10'd0;
                    else if (fi_i == 12'd1) fi_r <= 10'h200;
                    else                    fi_r <= {fi_r[8:0], fi_nb};
                    fi_i <= fi_i + 12'd1;
                end else begin
                    fi_pipe_v <= 1'b0;
                    if (cur_sym == 9'd7) begin
                        l1_seq      <= l1_seq + 16'd1;
                        plp_wr_base <= 16'd6352; // 8 * 794 PLP cells in P2
                    end else if (!fe_is_p2) begin
                        plp_wr_base <= plp_wr_base + {5'd0, cur_c_act};
                    end
                    // End of T2 frame -> hand off ti_wr_bank ONLY if all symbols 0..total_syms-1 were written intact!
                    if (cur_sym + 9'd1 == cur_total_syms) begin
                        in_frame     <= 1'b0;
                        ti_wr_active <= 1'b0;
                        if (cfg_plp_en) begin
                            if (ti_wr_active && !ti_bank_full[ti_wr_bank]) begin
                                lat_mod[ti_wr_bank]   <= cfg_mod;
                                lat_rate[ti_wr_bank]  <= cfg_rate;
                                lat_n_fec[ti_wr_bank] <= cfg_n_fec;
                                ti_bank_full[ti_wr_bank] <= 1'b1;
                                ti_wr_bank <= ~ti_wr_bank;
                            end else begin
                                plp_drops <= plp_drops + 32'd1;
                            end
                        end
                    end
                    fe_state <= FE_HUNT_HDR;
                end
            end

            default: fe_state <= FE_HUNT_HDR;
        endcase

        // ====================================================================
        // Backend MER + Time/Cell/Bit/Parity De-Interleaver + 6-bit LLR FSM
        // ====================================================================
        if (out_llr_valid && out_llr_ready) begin
            out_llr_valid <= 1'b0;
            out_llr_first <= 1'b0;
            out_llr_last  <= 1'b0;
        end

        // Advance backend Cell Interleaver LFSR in parallel
        if ((be_state == BE_CELL_RD || be_state == BE_CELL_ADDR || be_state == BE_CELL_RD2 ||
             be_state == BE_CELL_GET || be_state == BE_EMIT_LLR) && !bci_valid) begin
            if (bci_next_val < be_n_cells) begin
                bci_l0    <= bci_next_val;
                bci_valid <= 1'b1;
            end
            if (bci_i == 14'd0)      bci_r <= 12'd0;
            else if (bci_i == 14'd1) bci_r <= 12'd1;
            else if (be_ci_nr == 4'd11) bci_r <= {2'd0, bci_nb, bci_r[9:1]};
            else if (be_ci_nr == 4'd12) bci_r <= {1'd0, bci_nb, bci_r[10:1]};
            else                        bci_r <= {bci_nb, bci_r[11:1]};
            bci_i <= bci_i + 14'd1;
        end

        case (be_state)
            BE_IDLE: begin
                if (ti_bank_full[ti_rd_bank]) begin
                    be_mod      <= lat_mod[ti_rd_bank];
                    be_n_fec    <= lat_n_fec[ti_rd_bank];
                    be_k_ldpc   <= rate_k_ldpc(lat_rate[ti_rd_bank]);
                    be_q_val    <= rate_q_val(lat_rate[ti_rd_bank]);
                    be_ti_ncols <= ({3'd0, lat_n_fec[ti_rd_bank]} * 11'd5);
                    case (lat_mod[ti_rd_bank])
                        2'd0: begin be_n_cells <= 13'd8100; be_nrows_ti <= 11'd1620; be_nr_rows <= 13'd8100; be_nc_cols <= 4'd2;  be_ci_nr <= 4'd13; end
                        2'd1: begin be_n_cells <= 13'd4050; be_nrows_ti <= 11'd810;  be_nr_rows <= 13'd2025; be_nc_cols <= 4'd8;  be_ci_nr <= 4'd12; end
                        2'd2: begin be_n_cells <= 13'd2700; be_nrows_ti <= 11'd540;  be_nr_rows <= 13'd1350; be_nc_cols <= 4'd12; be_ci_nr <= 4'd12; end
                        default: begin be_n_cells <= 13'd2025; be_nrows_ti <= 11'd405; be_nr_rows <= 13'd2025; be_nc_cols <= 4'd8; be_ci_nr <= 4'd11; end
                    endcase
                    mer_idx     <= 9'd0;
                    mer_pipe_v  <= 1'b0;
                    mer_pipe_v2 <= 1'b0;
                    mer_pipe_v3 <= 1'b0;
                    mer_pipe_v4 <= 1'b0;
                    mer_pipe_v5 <= 1'b0;
                    mer_sum_tmp <= 32'd0;
                    be_state    <= BE_MER;
                end
            end

            // Measure live MER over 256 cells (pipelined: BRAM -> ti_rdata_r -> mer_ei_r -> mer_d2_r -> acc)
            BE_MER: begin
                mer_pipe_v2 <= mer_pipe_v;  // ti_rdata valid -> ti_rdata_r latches at end of v2
                mer_pipe_v3 <= mer_pipe_v2; // ti_rdata_r valid -> compute mer_ei_r / mer_eq_r
                mer_pipe_v4 <= mer_pipe_v3; // compute mer_d2_r = ei^2 + eq^2
                mer_pipe_v5 <= mer_pipe_v4; // accumulate mer_sum_tmp
                if (mer_pipe_v3) begin
                    mer_ei_r <= mer_ei;
                    mer_eq_r <= mer_eq;
                end
                if (mer_pipe_v4) begin
                    mer_d2_r <= mer_d2;
                end
                if (mer_pipe_v5) begin
                    mer_sum_tmp <= mer_sum_tmp + {12'd0, mer_d2_r};
                end
                if (mer_idx < 9'd256) begin
                    ti_raddr   <= {ti_rd_bank, {2'd0, mer_idx, 4'd0}};
                    mer_pipe_v <= 1'b1;
                    mer_idx    <= mer_idx + 9'd1;
                end else if (mer_pipe_v || mer_pipe_v2 || mer_pipe_v3 || mer_pipe_v4 || mer_pipe_v5) begin
                    mer_pipe_v <= 1'b0;
                end else begin
                    mer_pipe_v  <= 1'b0;
                    mer_pipe_v2 <= 1'b0;
                    mer_pipe_v3 <= 1'b0;
                    mer_pipe_v4 <= 1'b0;
                    mer_pipe_v5 <= 1'b0;
                    mer_err_acc <= mer_sum_tmp;
                    mer_cnt     <= 16'd256;
                    be_f     <= 8'd0;
                    be_state <= BE_FEC_INIT;
                end
            end

            BE_FEC_INIT: begin
                be_shift_p    <= be_shift_calc;
                be_row        <= 13'd0;
                be_col        <= 4'd0;
                be_sub        <= 1'b0;
                be_emitted    <= 14'd0;
                bci_i         <= 14'd0;
                bci_r         <= 12'd0;
                bci_l0        <= 13'd0;
                bci_valid     <= 1'b0;
                em1_v         <= 1'b0;
                em2_v         <= 1'b0;
                em3_v         <= 1'b0;
                ti_addr_phase <= 1'b0;
                ti_rd_phase   <= 2'd0;
                be_state      <= BE_CELL_RD;
            end

            // Wait for next L0[c] valid -> register shifted position
            BE_CELL_RD: begin
                if (bci_valid) begin
                    bci_valid     <= 1'b0;
                    bci_pos_r     <= bci_pos;
                    ti_addr_phase <= 1'b0;
                    be_state      <= BE_CELL_ADDR;
                end
            end

            // 2-cycle TI address: phase 0 registers (b_c5_r, b_ti_r_r); phase 1 multiplies & registers ti_raddr
            BE_CELL_ADDR: begin
                if (!ti_addr_phase) begin
                    b_c5_r        <= b_c5;
                    b_ti_r_r      <= b_ti_r;
                    ti_addr_phase <= 1'b1;
                end else begin
                    ti_raddr      <= {ti_rd_bank, be_ti_off[14:0]};
                    ti_addr_phase <= 1'b0;
                    ti_rd_phase   <= 2'd0;
                    be_state      <= BE_CELL_RD2;
                end
            end

            // 3-cycle pipelined cell fetch & QAM distance pre-registration:
            //   0: u_rx_ti_ram latches ti_rdata
            //   1: ti_rdata_r latches ti_rdata
            //   2: register all QAM bit distances (be_d*_r) before shift-add LLR scaling!
            BE_CELL_RD2: begin
                if (ti_rd_phase == 2'd0) begin
                    ti_rd_phase <= 2'd1;
                end else if (ti_rd_phase == 2'd1) begin
                    ti_rd_phase <= 2'd2;
                end else begin
                    be_d_re_r    <= {d_re[8], d_re};
                    be_d_im_r    <= {d_im[8], d_im};
                    be_d16_i_r   <= $signed({1'b0, d_aI}) - 10'sd81;
                    be_d16_q_r   <= $signed({1'b0, d_aQ}) - 10'sd81;
                    be_d64_i1_r  <= q64_dI1;
                    be_d64_q1_r  <= q64_dQ1;
                    be_d64_i2_r  <= $signed(q64_rI1) - 10'sd40;
                    be_d64_q2_r  <= $signed(q64_rQ1) - 10'sd40;
                    be_d256_i2_r <= q256_dI2;
                    be_d256_q2_r <= q256_dQ2;
                    be_d256_i3_r <= $signed(q256_rI2) - 10'sd20;
                    be_d256_q3_r <= $signed(q256_rQ2) - 10'sd20;
                    ti_rd_phase  <= 2'd0;
                    be_state     <= BE_CELL_GET;
                end
            end

            // Capture ti_rdata and demap into row_llrs[]
            BE_CELL_GET: begin
                case (be_mod)
                    2'd0: begin
                        row_llrs[0] <= llr_b0;
                        row_llrs[1] <= llr_b1;
                        be_col      <= 4'd0;
                        be_state    <= BE_EMIT_LLR;
                    end
                    2'd1: begin
                        if (!be_sub) begin
                            row_llrs[0] <= llr_b0;
                            row_llrs[1] <= llr_b1;
                            row_llrs[2] <= llr_16_b2;
                            row_llrs[3] <= llr_16_b3;
                            be_sub      <= 1'b1;
                            be_state    <= BE_CELL_RD;
                        end else begin
                            row_llrs[4] <= llr_b0;
                            row_llrs[5] <= llr_b1;
                            row_llrs[6] <= llr_16_b2;
                            row_llrs[7] <= llr_16_b3;
                            be_sub      <= 1'b0;
                            be_col      <= 4'd0;
                            be_state    <= BE_EMIT_LLR;
                        end
                    end
                    2'd2: begin
                        if (!be_sub) begin
                            row_llrs[0] <= llr_b0;
                            row_llrs[1] <= llr_b1;
                            row_llrs[2] <= llr_64_b2;
                            row_llrs[3] <= llr_64_b3;
                            row_llrs[4] <= llr_64_b4;
                            row_llrs[5] <= llr_64_b5;
                            be_sub      <= 1'b1;
                            be_state    <= BE_CELL_RD;
                        end else begin
                            row_llrs[6]  <= llr_b0;
                            row_llrs[7]  <= llr_b1;
                            row_llrs[8]  <= llr_64_b2;
                            row_llrs[9]  <= llr_64_b3;
                            row_llrs[10] <= llr_64_b4;
                            row_llrs[11] <= llr_64_b5;
                            be_sub       <= 1'b0;
                            be_col       <= 4'd0;
                            be_state     <= BE_EMIT_LLR;
                        end
                    end
                    default: begin
                        row_llrs[0] <= llr_b0;
                        row_llrs[1] <= llr_b1;
                        row_llrs[2] <= llr_64_b2;
                        row_llrs[3] <= llr_64_b3;
                        row_llrs[4] <= llr_256_b4;
                        row_llrs[5] <= llr_256_b5;
                        row_llrs[6] <= llr_256_b6;
                        row_llrs[7] <= llr_256_b7;
                        be_col      <= 4'd0;
                        be_state    <= BE_EMIT_LLR;
                    end
                endcase
            end

            // 4-stage pipelined LLR address + emission (1 LLR/clock @ 100 MHz+)
            BE_EMIT_LLR: begin
                if (!out_llr_valid || out_llr_ready) begin
                    // Stage 3: final LDPC index & drive output port
                    if (em3_v) begin
                        out_llr_idx   <= em3_is_par ? (be_k_ldpc + ({8'd0, be_q_val} * {5'd0, em3_s}) + {6'd0, em3_t}) : em3_u_idx;
                        out_llr       <= em3_llr;
                        out_llr_valid <= 1'b1;
                        out_llr_first <= em3_first;
                        out_llr_last  <= em3_last;
                    end

                    // Stage 2: s = u_off - t * 360
                    em3_v       <= em2_v;
                    em3_u_idx   <= em2_u_idx;
                    em3_is_par  <= em2_is_par;
                    em3_t       <= em2_t;
                    em3_s       <= em2_u_off - ({1'd0, em2_t} * 9'd360);
                    em3_llr     <= em2_llr;
                    em3_first   <= em2_first;
                    em3_last    <= em2_last;
                    em3_row_end <= em2_row_end;

                    // Stage 1: parity check & t = (u_idx - k_ldpc) * 11651 >> 22
                    em2_v       <= em1_v;
                    em2_u_idx   <= em1_u_idx;
                    em2_is_par  <= (be_mod != 2'd0) && (em1_u_idx >= be_k_ldpc);
                    em2_u_off   <= em1_u_off_w[8:0];
                    em2_t       <= em1_t_mul_w[29:22];
                    em2_llr     <= em1_llr;
                    em2_first   <= em1_first;
                    em2_last    <= em1_last;
                    em2_row_end <= em1_row_end;

                    // Stage 0: u_idx = be_col * be_nr_rows + be_rr
                    if (be_col < be_nc_cols) begin
                        em1_v       <= 1'b1;
                        em1_u_idx   <= (be_mod == 2'd0) ? {be_row, be_col[0]} :
                                       (({10'd0, be_col} * {2'd0, be_nr_rows[11:0]}) + {2'd0, be_rr});
                        em1_llr     <= (be_mod == 2'd0) ? row_llrs[be_col] : row_llrs[demux_dst(be_mod, be_col)];
                        em1_first   <= (be_emitted == 14'd0);
                        em1_last    <= (be_emitted == 14'd16199);
                        em1_row_end <= (be_col + 4'd1 == be_nc_cols);
                        be_emitted  <= be_emitted + 14'd1;
                        be_col      <= be_col + 4'd1;
                    end else begin
                        em1_v       <= 1'b0;
                    end

                    // Row/FEC/Frame completion on Stage 3 drain
                    if (em3_v && em3_row_end) begin
                        em1_v <= 1'b0;
                        em2_v <= 1'b0;
                        em3_v <= 1'b0;
                        if (be_row + 13'd1 == be_nr_rows) begin
                            if (be_f + 8'd1 >= be_n_fec) begin
                                ti_bank_full[ti_rd_bank] <= 1'b0;
                                ti_rd_bank <= ~ti_rd_bank;
                                frames_rx  <= frames_rx + 32'd1;
                                be_state   <= BE_IDLE;
                            end else begin
                                be_f     <= be_f + 8'd1;
                                be_state <= BE_FEC_INIT;
                            end
                        end else begin
                            be_row   <= be_row + 13'd1;
                            be_col   <= 4'd0;
                            be_state <= BE_CELL_RD;
                        end
                    end
                end
            end

            default: be_state <= BE_IDLE;
        endcase
    end
end

endmodule

// Isolated simple-dual-port synchronous BRAM primitive wrapper (prevents Vivado
// cross-boundary optimization from pulling rdata into downstream DSP48E1 AREGs).
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy = "yes" *)
module dvbt2_sdp_bram #(
    parameter AW = 11,
    parameter DW = 32
) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [DW-1:0] wdata,
    input  wire [AW-1:0] raddr,
    output reg  [DW-1:0] rdata
);
    (* ram_style = "block" *) reg [DW-1:0] mem [0:(1<<AW)-1];
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule
/* verilator lint_on DECLFILENAME */

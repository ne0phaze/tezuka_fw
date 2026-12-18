`timescale 1ns/1ps
// ============================================================================
// ETSI EN 302 755 Hardware 16K Short QC-LDPC Decoder (P=30 Parallel Lanes)
// ============================================================================
// Layered Normalized Min-Sum (alpha = 0.75) operating on all 6 Short-FECFRAME
// PLP rates (1/2, 3/5, 2/3, 3/4, 4/5, 5/6; Z=360, 45 macro-columns, 12 sub-words).
//
// Resources (XC7Z020):
//   - L_ram     : 7.5 BRAM36 (8 byte-enabled 32b/16b SDP banks, 540 x 240-bit Q8)
//   - edge_ram  : 10  BRAM36 (2048 x 180-bit SDP, 30 lanes x 6-bit signed)
//   - vsign_ram : 0.5 BRAM36 (256 x 30-bit SDP, current macro-row extrinsic signs)
//   - ROM       : 0.5 BRAM36 (841 x 17-bit QC-LDPC macro-row schedule)
//   - DSP48     : 0
//   - Throughput: ~29 Mbps worst-case (10 iters) / >75 Mbps typical @ 125 MHz
// ============================================================================
module dvbt2_rx_ldpc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    input  wire [2:0]  cfg_rate,      // 1=1/2, 2=3/5, 3=2/3, 4=3/4, 5=4/5, 6=5/6
    input  wire [4:0]  cfg_max_iter,  // default 14..15 (0 -> 15)

    // Input 6-bit signed channel LLRs from dvbt2_rx_demod (16,200 per FECFRAME)
    input  wire [13:0] in_llr_idx,
    input  wire signed [5:0] in_llr,
    input  wire        in_llr_valid,
    input  wire        in_llr_first,
    input  wire        in_llr_last,
    output wire        in_llr_ready,

    // Output decoded hard bits (K_ldpc bits, 1 bit/cycle) -> dvbt2_rx_bch
    output reg         out_bit,
    output reg         out_valid,
    output reg         out_first,
    output reg         out_last,
    input  wire        out_ready,

    // Telemetry
    output reg  [31:0] blocks_ok,
    output reg  [31:0] blocks_fail,
    output reg  [7:0]  last_iters
);

`include "dvbt2_ldpc_rx_tables.vh"

localparam [3:0]
    ST_LOAD     = 4'd0,
    ST_SYND     = 4'd1,
    ST_P1       = 4'd2,
    ST_P2       = 4'd3,
    ST_SYND_END = 4'd4,
    ST_OUT      = 4'd5;

reg [3:0]  state;
reg [2:0]  cur_rate;
reg [4:0]  cur_max_iter;
reg [13:0] cur_k_ldpc;
reg [9:0]  rate_e0;
reg [7:0]  rate_elen;

function [13:0] get_k_ldpc(input [2:0] r);
    case (r)
        3'd1: get_k_ldpc = 14'd7200;
        3'd2: get_k_ldpc = 14'd9720;
        3'd3: get_k_ldpc = 14'd10800;
        3'd4: get_k_ldpc = 14'd11880;
        3'd5: get_k_ldpc = 14'd12600;
        default: get_k_ldpc = 14'd13320;
    endcase
endfunction

function [5:0] get_G(input [2:0] r);
    case (r)
        3'd1: get_G = 6'd20;
        3'd2: get_G = 6'd27;
        3'd3: get_G = 6'd30;
        3'd4: get_G = 6'd33;
        3'd5: get_G = 6'd35;
        default: get_G = 6'd37;
    endcase
endfunction

function [5:0] get_q(input [2:0] r);
    case (r)
        3'd1: get_q = 6'd25;
        3'd2: get_q = 6'd18;
        3'd3: get_q = 6'd15;
        3'd4: get_q = 6'd12;
        3'd5: get_q = 6'd10;
        default: get_q = 6'd8;
    endcase
endfunction

function [16:0] get_inv_q(input [2:0] r);
    case (r)
        3'd1: get_inv_q = 17'd20972; // ceil(2^19 / 25)
        3'd2: get_inv_q = 17'd29128; // ceil(2^19 / 18)
        3'd3: get_inv_q = 17'd34953; // ceil(2^19 / 15)
        3'd4: get_inv_q = 17'd43691; // ceil(2^19 / 12)
        3'd5: get_inv_q = 17'd52429; // ceil(2^19 / 10)
        default: get_inv_q = 17'd65536; // 2^19 / 8
    endcase
endfunction

// ============================================================================
// 3-Stage Pipelined Input LLR Address Mapper: linear [0..16199] -> (l_waddr, lane)
// ============================================================================
wire [2:0]  ld_rate   = in_llr_first ? cfg_rate : cur_rate;
wire [13:0] ld_k_ldpc = get_k_ldpc(ld_rate);
wire [5:0]  ld_G      = get_G(ld_rate);
wire [5:0]  ld_q      = get_q(ld_rate);
wire [16:0] ld_inv_q  = get_inv_q(ld_rate);

/* verilator lint_off UNUSEDSIGNAL */
wire        ld0_is_par = (in_llr_idx >= ld_k_ldpc);
wire [13:0] ld0_u_par  = in_llr_idx - ld_k_ldpc;
wire [31:0] ld0_s_mul  = {18'd0, ld0_u_par} * {15'd0, ld_inv_q};
wire [31:0] ld0_i_d30  = {18'd0, in_llr_idx} * 32'd34953;

reg         ld_draining;
reg         ld1_v, ld1_last, ld1_is_par;
reg  [7:0]  ld1_llr8;
reg  [4:0]  ld1_idx_lo;
reg  [5:0]  ld1_u_par_lo;
reg  [5:0]  ld1_G, ld1_q;
reg  [8:0]  ld1_par_s;
reg  [9:0]  ld1_inf_aw;

wire [31:0] ld1_s_d30  = {23'd0, ld1_par_s} * 32'd34953;

reg         ld2_v, ld2_last, ld2_is_par;
reg  [7:0]  ld2_llr8;
reg  [5:0]  ld2_G, ld2_par_t;
reg  [4:0]  ld2_par_s_lo;
reg  [3:0]  ld2_par_sub;
reg  [9:0]  ld2_inf_aw;
reg  [4:0]  ld2_inf_ln;

reg         ld3_v, ld3_last;
reg  [7:0]  ld3_llr8;
reg  [9:0]  ld3_waddr;
reg  [4:0]  ld3_lane;
/* verilator lint_on UNUSEDSIGNAL */

// ============================================================================
// On-Chip BRAMs (18.5 BRAM36 total)
// ============================================================================
// 1. Posterior LLR RAM: 540 x 240-bit (30 lanes x 8-bit signed) as 8 UG901 byte-enabled banks
reg  [29:0]  l_we_lanes;
reg  [9:0]   l_waddr;
reg  [239:0] l_wdata;
reg  [9:0]   l_raddr;
wire [239:0] l_rdata;

genvar bk;
generate
    for (bk = 0; bk < 7; bk = bk + 1) begin : gen_l_bank32
        (* ram_style = "block" *) reg [31:0] mem [0:1023];
        reg [31:0] rdat;
        always @(posedge clk) begin
            if (l_we_lanes[bk*4 + 0]) mem[l_waddr][ 7: 0] <= l_wdata[(bk*4+0)*8 +: 8];
            if (l_we_lanes[bk*4 + 1]) mem[l_waddr][15: 8] <= l_wdata[(bk*4+1)*8 +: 8];
            if (l_we_lanes[bk*4 + 2]) mem[l_waddr][23:16] <= l_wdata[(bk*4+2)*8 +: 8];
            if (l_we_lanes[bk*4 + 3]) mem[l_waddr][31:24] <= l_wdata[(bk*4+3)*8 +: 8];
            rdat <= mem[l_raddr];
        end
        assign l_rdata[bk*32 +: 32] = rdat;
    end
endgenerate

(* ram_style = "block" *) reg [15:0] l_bank7_mem [0:1023];
reg [15:0] l_bank7_rdat;
always @(posedge clk) begin
    if (l_we_lanes[28]) l_bank7_mem[l_waddr][ 7: 0] <= l_wdata[28*8 +: 8];
    if (l_we_lanes[29]) l_bank7_mem[l_waddr][15: 8] <= l_wdata[29*8 +: 8];
    l_bank7_rdat <= l_bank7_mem[l_raddr];
end
assign l_rdata[239:224] = l_bank7_rdat;

// 2. Edge Message RAM: 2048 x 180-bit (30 lanes x 6-bit signed) -> 10 BRAM36
(* ram_style = "block" *) reg [179:0] edge_ram [0:2047];
reg         edge_we;
reg  [10:0] edge_waddr, edge_raddr;
reg  [179:0] edge_wdata, edge_rdata;
always @(posedge clk) begin
    if (edge_we) edge_ram[edge_waddr] <= edge_wdata;
    edge_rdata <= edge_ram[edge_raddr];
end

// 3. Current macro-row extrinsic signs: 256 x 30-bit -> 0.5 BRAM36
(* ram_style = "block" *) reg [29:0] vsign_ram [0:255];
reg        vs_we;
reg  [7:0] vs_waddr, vs_raddr;
reg  [29:0] vs_wdata, vs_rdata;
always @(posedge clk) begin
    if (vs_we) vsign_ram[vs_waddr] <= vs_wdata;
    vs_rdata <= vsign_ram[vs_raddr];
end

// 4. Registered ROM output for macro-row schedule
reg [9:0]  rom_addr;
reg [16:0] rom_q;
always @(posedge clk) begin
    rom_q <= dvbt2_ldpc_rx_rom(rom_addr);
end

// 5. Check-node scratchpad (12 sub-words x 30 lanes -> distributed LUTRAM, never BRAM byte-write!)
(* ram_style = "distributed" *) reg [179:0] cn_min1 [0:11]; // 30 x 6-bit unsigned
(* ram_style = "distributed" *) reg [179:0] cn_min2 [0:11]; // 30 x 6-bit unsigned
(* ram_style = "distributed" *) reg [149:0] cn_idx1 [0:11]; // 30 x 5-bit unsigned (0..18)
(* ram_style = "distributed" *) reg [29:0]  cn_sign [0:11]; // 30 x 1-bit XOR of extrinsic signs
(* ram_style = "distributed" *) reg [29:0]  cn_hsyn [0:11]; // 30 x 1-bit XOR of hard posterior signs

// ============================================================================
// FSM & Pipeline Registers
// ============================================================================
assign in_llr_ready = enable && (state == ST_LOAD) && !ld_draining;

reg [4:0]  iter_cnt;
(* max_fanout = 16 *) reg iter_is_first;
reg [7:0]  row_e0;        // relative edge index [0..rate_elen-1] of start of current macro-row
reg [7:0]  row_elast;     // relative edge index of last edge in current macro-row
reg [7:0]  cur_e;         // relative edge index within rate
reg [4:0]  e_in_row;      // 0..18 index within macro-row
reg [4:0]  step_cnt;      // 0..17 per-edge pipeline step
reg        edge_latched;

// Active edge descriptor (latched from rom_q)
reg        e_is_last;
reg        e_mask_s0;
reg [5:0]  e_mc;
reg [3:0]  e_sh_w;
reg [4:0]  e_sh_r;

// Pipeline registers for Pass 1 / Synd
reg [239:0] p1_prev_l;
reg [239:0] p1_l_rot;
reg [179:0] p1_old_e;
reg [3:0]   p1_sub_d1;
reg         p1_v_d1;

// Pipeline registers for Pass 2
reg [209:0] p2_delta_cur;  // 30 x 7-bit signed delta (new_msg - old_msg)
reg [209:0] p2_delta_prev;
reg [209:0] p2_vdelta;     // 30 x 7-bit signed aligned variable delta
reg [3:0]   p2_sub_d1;
reg [9:0]   p2_waddr_d2, p2_waddr_d3;
reg         p2_v_d1, p2_v_d2, p2_v_d3;
reg         p2_prime_d1, p2_prime_d2;

reg         iter_bad;
reg         iter_flip;
reg         synd_bad;

// Output hard-bit streamer state
reg [9:0]   out_word_idx;
reg [4:0]   out_lane_idx;
reg [13:0]  out_bit_cnt;
reg [1:0]   out_phase;     // 0=issue read, 1=wait BRAM, 2=emit 30 lanes
reg [239:0] out_word_lat;

// Helper mod-12 adder
function [3:0] add_mod12(input [3:0] a, input [3:0] b);
    reg [4:0] s;
    begin
        s = {1'b0, a} + {1'b0, b};
        add_mod12 = (s >= 5'd12) ? (s[3:0] - 4'd12) : s[3:0];
    end
endfunction

// Helper: clamp 9-bit signed to 8-bit signed [-127..+127]
function signed [7:0] clamp8_s(input signed [8:0] x);
    begin
        if (x > 9'sd127)       clamp8_s = 8'sd127;
        else if (x < -9'sd127) clamp8_s = -8'sd127;
        else                   clamp8_s = x[7:0];
    end
endfunction

// Combinational 30-lane right barrel shifter for Pass 1 / Synd:
//   L_cat = {l_rdata, p1_prev_l}, extract lanes [e_sh_r .. e_sh_r + 29]
wire [479:0] p1_l_cat = {l_rdata, p1_prev_l};
reg  [239:0] p1_l_shifted;
integer li;
always @(*) begin
    for (li = 0; li < 30; li = li + 1) begin
        p1_l_shifted[li*8 +: 8] = p1_l_cat[({27'd0, e_sh_r} + li) * 8 +: 8];
    end
end

// Combinational 30-lane Pass-2 delta computation from cn_*[p2_sub_d1], vs_rdata, edge_rdata
wire [179:0] p2_cn_m1 = cn_min1[p2_sub_d1];
wire [179:0] p2_cn_m2 = cn_min2[p2_sub_d1];
wire [149:0] p2_cn_i1 = cn_idx1[p2_sub_d1];
wire [29:0]  p2_cn_sg = cn_sign[p2_sub_d1];

reg [179:0] p2_new_e_comb;
reg [209:0] p2_delta_comb;
always @(*) begin : blk_p2_msg
    integer k;
    reg [5:0]  m1, m2, mag1, mag2, mag;
    reg [4:0]  i1;
    reg        sg_out;
    reg signed [5:0] nmsg, omsg;
    reg signed [6:0] dlt;
    for (k = 0; k < 30; k = k + 1) begin
        m1   = p2_cn_m1[k*6 +: 6];
        m2   = p2_cn_m2[k*6 +: 6];
        i1   = p2_cn_i1[k*5 +: 5];
        // Alpha = 0.75: mag = m - (m >> 2), clamped to 31
        mag1 = m1 - {2'd0, m1[5:2]};
        mag2 = m2 - {2'd0, m2[5:2]};
        if (mag1 > 6'd31) mag1 = 6'd31;
        if (mag2 > 6'd31) mag2 = 6'd31;
        mag    = (e_in_row == i1) ? mag2 : mag1;
        sg_out = p2_cn_sg[k] ^ vs_rdata[k];
        if (e_mask_s0 && p2_sub_d1 == 4'd0 && k == 0) begin
            nmsg = 6'sd0;
            dlt  = 7'sd0;
        end else begin
            nmsg = sg_out ? -$signed(mag) : $signed(mag);
            omsg = iter_is_first ? 6'sd0 : $signed(edge_rdata[k*6 +: 6]);
            dlt  = {nmsg[5], nmsg} - {omsg[5], omsg};
        end
        p2_new_e_comb[k*6 +: 6] = nmsg;
        p2_delta_comb[k*7 +: 7] = dlt;
    end
end

// Combinational 30-lane inverse barrel shifter for Pass 2 variable delta:
//   D_cat = {p2_delta_cur, p2_delta_prev}, extract lanes [vl + 30 - e_sh_r]
wire [419:0] p2_d_cat = {p2_delta_cur, p2_delta_prev};
wire [4:0]   p2_inv_sh = 5'd30 - e_sh_r;
reg  [209:0] p2_vd_shifted;
always @(*) begin : blk_p2_rot
    integer k;
    for (k = 0; k < 30; k = k + 1) begin
        p2_vd_shifted[k*7 +: 7] = p2_d_cat[({27'd0, p2_inv_sh} + k) * 7 +: 7];
    end
end

// Combinational Pass-2 posterior LLR update & flip check
reg [239:0] p2_l_new_comb;
reg         p2_any_flip_comb;
always @(*) begin : blk_p2_upd
    integer k;
    reg signed [7:0] lold, lnew;
    reg signed [6:0] d7;
    reg signed [8:0] lsum;
    p2_any_flip_comb = 1'b0;
    for (k = 0; k < 30; k = k + 1) begin
        lold = $signed(l_rdata[k*8 +: 8]);
        d7   = $signed(p2_vdelta[k*7 +: 7]);
        lsum = {lold[7], lold} + {{2{d7[6]}}, d7};
        lnew = clamp8_s(lsum);
        p2_l_new_comb[k*8 +: 8] = lnew;
        if (lnew[7] ^ lold[7]) p2_any_flip_comb = 1'b1;
    end
end

// Combinational L_ram / edge_ram / vsign_ram read/write muxes
wire [3:0] p1_req_w = add_mod12(e_sh_w, (step_cnt == 5'd12) ? 4'd0 : step_cnt[3:0]);
wire [3:0] p2_req_sub = (step_cnt == 5'd0) ? 4'd11 : (step_cnt[3:0] - 4'd1);
wire [3:0] p2_req_w   = add_mod12(e_sh_w, p2_sub_d1);

always @(*) begin
    // Defaults
    l_we_lanes = 30'd0;
    l_waddr    = 10'd0;
    l_wdata    = 240'd0;
    l_raddr    = 10'd0;
    edge_we    = 1'b0;
    edge_waddr = 11'd0;
    edge_wdata = 180'd0;
    edge_raddr = 11'd0;
    vs_we      = 1'b0;
    vs_waddr   = 8'd0;
    vs_wdata   = 30'd0;
    vs_raddr   = 8'd0;

    case (state)
        ST_LOAD: begin
            if (ld3_v) begin
                l_waddr    = ld3_waddr;
                l_we_lanes = (30'd1 << ld3_lane);
                l_wdata    = {30{ld3_llr8}};
            end
        end

        ST_SYND, ST_SYND_END: begin
            l_raddr = ({4'd0, e_mc} * 10'd12) + {6'd0, p1_req_w};
        end

        ST_P1: begin
            l_raddr    = ({4'd0, e_mc} * 10'd12) + {6'd0, p1_req_w};
            edge_raddr = ({3'd0, cur_e} * 11'd12) + {7'd0, (step_cnt > 5'd0 ? step_cnt[3:0] - 4'd1 : 4'd0)};
            if (p1_v_d1) begin
                vs_we    = 1'b1;
                vs_waddr = ({3'd0, e_in_row} * 8'd12) + {4'd0, p1_sub_d1};
                vs_wdata = p1_vsign_comb;
            end
        end

        ST_P2: begin
            edge_raddr = ({3'd0, cur_e} * 11'd12) + {7'd0, p2_req_sub};
            vs_raddr   = ({3'd0, e_in_row} * 8'd12) + {4'd0, p2_req_sub};
            // Write updated edge message for sub=0..11 (when p2_v_d1 && !p2_prime_d1)
            if (p2_v_d1 && !p2_prime_d1) begin
                edge_we    = 1'b1;
                edge_waddr = ({3'd0, cur_e} * 11'd12) + {7'd0, p2_sub_d1};
                edge_wdata = p2_new_e_comb;
            end
            // Read L_ram on p2_v_d2 (aligns with registered p2_vdelta on p2_v_d3!)
            l_raddr = p2_waddr_d2;
            // Write updated L_ram on p2_v_d3
            if (p2_v_d3) begin
                l_we_lanes = 30'h3FFF_FFFF;
                l_waddr    = p2_waddr_d3;
                l_wdata    = p2_l_new_comb;
            end
        end

        ST_OUT: begin
            l_raddr = out_word_idx;
        end

        default: ;
    endcase
end

// Combinational Pass-1 / Synd check-node update for sub = p1_sub_d1
reg [179:0] p1_m1_next, p1_m2_next;
reg [149:0] p1_i1_next;
reg [29:0]  p1_sg_next, p1_hsyn_next, p1_vsign_comb;
wire        p1_is_first_e = (e_in_row == 5'd0);
wire [179:0] cur_cn_m1 = cn_min1[p1_sub_d1];
wire [179:0] cur_cn_m2 = cn_min2[p1_sub_d1];
wire [149:0] cur_cn_i1 = cn_idx1[p1_sub_d1];
wire [29:0]  cur_cn_sg = cn_sign[p1_sub_d1];
wire [29:0]  cur_cn_hs = cn_hsyn[p1_sub_d1];

always @(*) begin : blk_p1_cn
    integer k;
    reg signed [7:0] l8;
    reg signed [5:0] e6;
    reg signed [8:0] v9;
    reg [8:0]        vabs;
    reg [5:0]        v6, om1, om2;
    reg [4:0]        oi1;
    reg              vsg, osg, ohs, masked;
    for (k = 0; k < 30; k = k + 1) begin
        l8     = $signed(p1_l_rot[k*8 +: 8]);
        e6     = iter_is_first ? 6'sd0 : $signed(p1_old_e[k*6 +: 6]);
        v9     = {l8[7], l8} - {{3{e6[5]}}, e6};
        vsg    = v9[8];
        vabs   = vsg ? (-v9) : v9;
        v6     = (vabs > 9'd63) ? 6'd63 : vabs[5:0];
        masked = e_mask_s0 && (p1_sub_d1 == 4'd0) && (k == 0);

        om1 = p1_is_first_e ? 6'd63 : cur_cn_m1[k*6 +: 6];
        om2 = p1_is_first_e ? 6'd63 : cur_cn_m2[k*6 +: 6];
        oi1 = p1_is_first_e ? 5'd31 : cur_cn_i1[k*5 +: 5];
        osg = p1_is_first_e ? 1'b0  : cur_cn_sg[k];
        ohs = p1_is_first_e ? 1'b0  : cur_cn_hs[k];

        if (masked) begin
            p1_m1_next[k*6 +: 6] = om1;
            p1_m2_next[k*6 +: 6] = om2;
            p1_i1_next[k*5 +: 5] = oi1;
            p1_sg_next[k]        = osg;
            p1_hsyn_next[k]      = ohs;
            p1_vsign_comb[k]     = 1'b0;
        end else begin
            if (v6 < om1) begin
                p1_m2_next[k*6 +: 6] = om1;
                p1_m1_next[k*6 +: 6] = v6;
                p1_i1_next[k*5 +: 5] = e_in_row;
            end else if (v6 < om2) begin
                p1_m1_next[k*6 +: 6] = om1;
                p1_m2_next[k*6 +: 6] = v6;
                p1_i1_next[k*5 +: 5] = oi1;
            end else begin
                p1_m1_next[k*6 +: 6] = om1;
                p1_m2_next[k*6 +: 6] = om2;
                p1_i1_next[k*5 +: 5] = oi1;
            end
            p1_sg_next[k]    = osg ^ vsg;
            p1_hsyn_next[k]  = ohs ^ l8[7];
            p1_vsign_comb[k] = vsg;
        end
    end
end

// ============================================================================
// Sequential Controller
// ============================================================================
always @(posedge clk) begin
    if (!rst_n || !enable) begin
        state          <= ST_LOAD;
        cur_rate       <= 3'd3;
        cur_max_iter   <= 5'd15;
        cur_k_ldpc     <= 14'd10800;
        rate_e0        <= 10'd0;
        rate_elen      <= 8'd150;
        rom_addr       <= 10'd0;
        iter_cnt       <= 5'd0;
        iter_is_first  <= 1'b0;
        row_e0         <= 8'd0;
        row_elast      <= 8'd0;
        cur_e          <= 8'd0;
        e_in_row       <= 5'd0;
        step_cnt       <= 5'd0;
        edge_latched   <= 1'b0;
        e_is_last      <= 1'b0;
        e_mask_s0      <= 1'b0;
        e_mc           <= 6'd0;
        e_sh_w         <= 4'd0;
        e_sh_r         <= 5'd0;
        p1_v_d1        <= 1'b0;
        ld_draining    <= 1'b0;
        ld1_v          <= 1'b0; ld1_last <= 1'b0;
        ld2_v          <= 1'b0; ld2_last <= 1'b0;
        ld3_v          <= 1'b0; ld3_last <= 1'b0;
        p2_v_d1        <= 1'b0;
        p2_v_d2        <= 1'b0;
        p2_v_d3        <= 1'b0;
        p2_prime_d1    <= 1'b0;
        p2_prime_d2    <= 1'b0;
        iter_bad       <= 1'b0;
        iter_flip      <= 1'b0;
        synd_bad       <= 1'b0;
        out_bit        <= 1'b0;
        out_valid      <= 1'b0;
        out_first      <= 1'b0;
        out_last       <= 1'b0;
        out_word_idx   <= 10'd0;
        out_lane_idx   <= 5'd0;
        out_bit_cnt    <= 14'd0;
        out_phase      <= 2'd0;
        blocks_ok      <= 32'd0;
        blocks_fail    <= 32'd0;
        last_iters     <= 8'd0;
    end else begin
        if (out_valid && out_ready) begin
            out_valid <= 1'b0;
            out_first <= 1'b0;
            out_last  <= 1'b0;
        end

        case (state)
            ST_LOAD: begin
                // Stage 2 -> Stage 3 (registered l_waddr & l_lane -> L_ram write)
                ld3_v     <= ld2_v;
                ld3_last  <= ld2_last;
                ld3_llr8  <= ld2_llr8;
                ld3_waddr <= ld2_is_par ? (({4'd0, (ld2_G + ld2_par_t)} * 10'd12) + {6'd0, ld2_par_sub}) : ld2_inf_aw;
                ld3_lane  <= ld2_is_par ? (ld2_par_s_lo - ({1'b0, ld2_par_sub} * 5'd30)) : ld2_inf_ln;

                // Stage 1 -> Stage 2 (1 multiply per path)
                ld2_v        <= ld1_v;
                ld2_last     <= ld1_last;
                ld2_is_par   <= ld1_is_par;
                ld2_llr8     <= ld1_llr8;
                ld2_G        <= ld1_G;
                ld2_par_s_lo <= ld1_par_s[4:0];
                ld2_par_t    <= ld1_u_par_lo - (ld1_par_s[5:0] * ld1_q);
                ld2_par_sub  <= ld1_s_d30[23:20];
                ld2_inf_aw   <= ld1_inf_aw;
                ld2_inf_ln   <= ld1_idx_lo - (ld1_inf_aw[4:0] * 5'd30);

                // Stage 0 -> Stage 1 (accept input LLR)
                if (in_llr_valid && !ld_draining) begin
                    if (in_llr_first) begin
                        cur_rate     <= cfg_rate;
                        cur_max_iter <= (cfg_max_iter == 5'd0) ? 5'd15 : cfg_max_iter;
                        cur_k_ldpc   <= get_k_ldpc(cfg_rate);
                        rate_e0      <= dvbt2_ldpc_rx_start(cfg_rate);
                        rate_elen    <= dvbt2_ldpc_rx_len(cfg_rate);
                    end
                    ld1_v        <= 1'b1;
                    ld1_last     <= in_llr_last;
                    ld1_is_par   <= ld0_is_par;
                    ld1_llr8     <= {{2{in_llr[5]}}, in_llr};
                    ld1_idx_lo   <= in_llr_idx[4:0];
                    ld1_u_par_lo <= ld0_u_par[5:0];
                    ld1_G        <= ld_G;
                    ld1_q        <= ld_q;
                    ld1_par_s    <= ld0_s_mul[27:19];
                    ld1_inf_aw   <= ld0_i_d30[29:20];
                    if (in_llr_last) ld_draining <= 1'b1;
                end else begin
                    ld1_v    <= 1'b0;
                    ld1_last <= 1'b0;
                end

                // Final LLR write completes on this posedge -> enter ST_SYND
                if (ld3_v && ld3_last) begin
                    ld_draining  <= 1'b0;
                    ld1_v        <= 1'b0; ld1_last <= 1'b0;
                    ld2_v        <= 1'b0; ld2_last <= 1'b0;
                    ld3_v        <= 1'b0; ld3_last <= 1'b0;
                    iter_cnt     <= 5'd0;
                    iter_is_first <= 1'b0;
                    row_e0       <= 8'd0;
                    cur_e        <= 8'd0;
                    e_in_row     <= 5'd0;
                    step_cnt     <= 5'd0;
                    edge_latched <= 1'b0;
                    synd_bad     <= 1'b0;
                    p1_v_d1      <= 1'b0;
                    rom_addr     <= rate_e0;
                    state        <= ST_SYND;
                end
            end

            // ================================================================
            // Fast 1-pass syndrome check (iter=0 entry & post-max_iter check)
            // ================================================================
            ST_SYND, ST_SYND_END: begin
                if (!edge_latched) begin
                    // Wait 1 cycle for rom_q to settle
                    if (step_cnt == 5'd0) begin
                        step_cnt <= 5'd1;
                    end else begin
                        e_is_last    <= rom_q[16];
                        e_mask_s0    <= rom_q[15];
                        e_mc         <= rom_q[14:9];
                        e_sh_w       <= rom_q[8:5];
                        e_sh_r       <= rom_q[4:0];
                        edge_latched <= 1'b1;
                        step_cnt     <= 5'd0;
                        p1_v_d1      <= 1'b0;
                    end
                end else begin
                    // Stream step_cnt = 0..14:
                    //   step 0: issue L_ram[w0]
                    //   step 1: l_rdata = L[w0] -> p1_prev_l <= l_rdata; issue L_ram[w1]
                    //   step 2..13: l_rdata = L[w1..w0], shift {l_rdata, p1_prev_l} -> p1_l_rot (sub=step-2)
                    //   step 3..14: p1_v_d1 active -> accumulate cn_hsyn[p1_sub_d1]
                    if (step_cnt == 5'd1) begin
                        p1_prev_l <= l_rdata;
                        p1_v_d1   <= 1'b0;
                    end else if (step_cnt >= 5'd2 && step_cnt <= 5'd13) begin
                        p1_l_rot  <= p1_l_shifted;
                        p1_prev_l <= l_rdata;
                        p1_sub_d1 <= step_cnt[3:0] - 4'd2;
                        p1_v_d1   <= 1'b1;
                    end else begin
                        p1_v_d1   <= 1'b0;
                    end

                    if (p1_v_d1) begin
                        cn_hsyn[p1_sub_d1] <= p1_hsyn_next;
                        if (e_is_last && (|p1_hsyn_next)) synd_bad <= 1'b1;
                    end

                    if (step_cnt < 5'd14) begin
                        step_cnt <= step_cnt + 5'd1;
                    end else begin
                        edge_latched <= 1'b0;
                        step_cnt     <= 5'd0;
                        if (cur_e + 8'd1 < rate_elen) begin
                            cur_e    <= cur_e + 8'd1;
                            e_in_row <= e_is_last ? 5'd0 : (e_in_row + 5'd1);
                            rom_addr <= rate_e0 + {2'd0, cur_e} + 10'd1;
                        end else begin
                            // Finished full syndrome pass!
                            if (!synd_bad) begin
                                last_iters     <= {3'd0, iter_cnt};
                                blocks_ok      <= blocks_ok + 32'd1;
                                out_word_idx   <= 10'd0;
                                out_lane_idx   <= 5'd0;
                                out_bit_cnt    <= 14'd0;
                                out_phase      <= 2'd0;
                                state          <= ST_OUT;
                            end else if (state == ST_SYND_END) begin
                                last_iters     <= {3'd0, iter_cnt};
                                blocks_fail    <= blocks_fail + 32'd1;
                                out_word_idx   <= 10'd0;
                                out_lane_idx   <= 5'd0;
                                out_bit_cnt    <= 14'd0;
                                out_phase      <= 2'd0;
                                state          <= ST_OUT;
                            end else begin
                                // Start Layered NMS Iteration 1!
                                iter_cnt  <= 5'd1;
                                iter_is_first <= 1'b1;
                                iter_bad  <= 1'b0;
                                iter_flip <= 1'b0;
                                row_e0    <= 8'd0;
                                cur_e     <= 8'd0;
                                e_in_row  <= 5'd0;
                                rom_addr  <= rate_e0;
                                state     <= ST_P1;
                            end
                        end
                    end
                end
            end

            // ================================================================
            // Layered NMS Pass 1: Read macro-row edges -> min1, min2, idx1, sign
            // ================================================================
            ST_P1: begin
                if (!edge_latched) begin
                    if (step_cnt == 5'd0) begin
                        step_cnt <= 5'd1;
                    end else begin
                        e_is_last    <= rom_q[16];
                        e_mask_s0    <= rom_q[15];
                        e_mc         <= rom_q[14:9];
                        e_sh_w       <= rom_q[8:5];
                        e_sh_r       <= rom_q[4:0];
                        edge_latched <= 1'b1;
                        step_cnt     <= 5'd0;
                        p1_v_d1      <= 1'b0;
                    end
                end else begin
                    if (step_cnt == 5'd1) begin
                        p1_prev_l <= l_rdata;
                        p1_v_d1   <= 1'b0;
                    end else if (step_cnt >= 5'd2 && step_cnt <= 5'd13) begin
                        p1_l_rot  <= p1_l_shifted;
                        p1_old_e  <= edge_rdata;
                        p1_prev_l <= l_rdata;
                        p1_sub_d1 <= step_cnt[3:0] - 4'd2;
                        p1_v_d1   <= 1'b1;
                    end else begin
                        p1_v_d1   <= 1'b0;
                    end

                    if (p1_v_d1) begin
                        cn_min1[p1_sub_d1] <= p1_m1_next;
                        cn_min2[p1_sub_d1] <= p1_m2_next;
                        cn_idx1[p1_sub_d1] <= p1_i1_next;
                        cn_sign[p1_sub_d1] <= p1_sg_next;
                        cn_hsyn[p1_sub_d1] <= p1_hsyn_next;
                        if (e_is_last && (|p1_hsyn_next)) iter_bad <= 1'b1;
                    end

                    if (step_cnt < 5'd14) begin
                        step_cnt <= step_cnt + 5'd1;
                    end else begin
                        edge_latched <= 1'b0;
                        step_cnt     <= 5'd0;
                        if (!e_is_last) begin
                            cur_e    <= cur_e + 8'd1;
                            e_in_row <= e_in_row + 5'd1;
                            rom_addr <= rate_e0 + {2'd0, cur_e} + 10'd1;
                        end else begin
                            // End of macro-row Pass 1 -> start Pass 2 on same macro-row!
                            row_elast <= cur_e;
                            cur_e     <= row_e0;
                            e_in_row  <= 5'd0;
                            rom_addr  <= rate_e0 + {2'd0, row_e0};
                            p2_v_d1   <= 1'b0;
                            p2_v_d2   <= 1'b0;
                            p2_v_d3   <= 1'b0;
                            state     <= ST_P2;
                        end
                    end
                end
            end

            // ================================================================
            // Layered NMS Pass 2: Compute new_msg, write edge_ram, update L_ram
            // ================================================================
            ST_P2: begin
                if (!edge_latched) begin
                    if (step_cnt == 5'd0) begin
                        step_cnt <= 5'd1;
                    end else begin
                        e_is_last    <= rom_q[16];
                        e_mask_s0    <= rom_q[15];
                        e_mc         <= rom_q[14:9];
                        e_sh_w       <= rom_q[8:5];
                        e_sh_r       <= rom_q[4:0];
                        edge_latched <= 1'b1;
                        step_cnt     <= 5'd0;
                        p2_v_d1      <= 1'b0;
                        p2_v_d2      <= 1'b0;
                        p2_v_d3      <= 1'b0;
                        p2_prime_d1  <= 1'b0;
                        p2_prime_d2  <= 1'b0;
                    end
                end else begin
                    // Stage 0 -> Stage 1: edge_raddr & vs_raddr issued for sub = (step==0)?11:(step-1)
                    if (step_cnt <= 5'd12) begin
                        p2_v_d1     <= 1'b1;
                        p2_prime_d1 <= (step_cnt == 5'd0);
                        p2_sub_d1   <= p2_req_sub;
                    end else begin
                        p2_v_d1     <= 1'b0;
                        p2_prime_d1 <= 1'b0;
                    end

                    // Stage 1 -> Stage 2: edge_rdata & vs_rdata valid -> p2_delta_comb valid!
                    // Also issue L_ram read at p2_waddr_d2 on Stage 2!
                    if (p2_v_d1) begin
                        if (p2_prime_d1) begin
                            p2_delta_prev <= p2_delta_comb;
                            p2_v_d2       <= 1'b0;
                            p2_prime_d2   <= 1'b1;
                        end else begin
                            if (!p2_prime_d2) p2_delta_prev <= p2_delta_cur;
                            p2_delta_cur <= p2_delta_comb;
                            p2_waddr_d2  <= ({4'd0, e_mc} * 10'd12) + {6'd0, p2_req_w};
                            p2_v_d2      <= 1'b1;
                            p2_prime_d2  <= 1'b0;
                        end
                    end else begin
                        p2_v_d2     <= 1'b0;
                        p2_prime_d2 <= 1'b0;
                    end

                    // Stage 2 -> Stage 3: barrel-shift {p2_delta_cur, p2_delta_prev} -> p2_vdelta
                    // Simultaneously L_ram[p2_waddr_d2] was read -> l_rdata valid on Stage 3!
                    p2_v_d3     <= p2_v_d2;
                    p2_waddr_d3 <= p2_waddr_d2;
                    if (p2_v_d2) p2_vdelta <= p2_vd_shifted;

                    // Stage 3: L_ram written combinationally via p2_l_new_comb; record sign flip!
                    if (p2_v_d3 && p2_any_flip_comb) iter_flip <= 1'b1;

                    if (step_cnt < 5'd16) begin
                        step_cnt <= step_cnt + 5'd1;
                    end else begin
                        edge_latched <= 1'b0;
                        step_cnt     <= 5'd0;
                        if (cur_e < row_elast) begin
                            cur_e    <= cur_e + 8'd1;
                            e_in_row <= e_in_row + 5'd1;
                            rom_addr <= rate_e0 + {2'd0, cur_e} + 10'd1;
                        end else if (row_elast + 8'd1 < rate_elen) begin
                            // Advance to next macro-row in this iteration!
                            row_e0   <= row_elast + 8'd1;
                            cur_e    <= row_elast + 8'd1;
                            e_in_row <= 5'd0;
                            rom_addr <= rate_e0 + {2'd0, row_elast} + 10'd1;
                            state    <= ST_P1;
                        end else begin
                            // Completed all q macro-rows of iter_cnt!
                            if (!iter_bad && !iter_flip) begin
                                last_iters     <= {3'd0, iter_cnt};
                                blocks_ok      <= blocks_ok + 32'd1;
                                out_word_idx   <= 10'd0;
                                out_lane_idx   <= 5'd0;
                                out_bit_cnt    <= 14'd0;
                                out_phase      <= 2'd0;
                                state          <= ST_OUT;
                            end else if (iter_cnt >= cur_max_iter) begin
                                // Run 1 final syndrome check to record accurate ok/fail
                                row_e0   <= 8'd0;
                                cur_e    <= 8'd0;
                                e_in_row <= 5'd0;
                                synd_bad <= 1'b0;
                                rom_addr <= rate_e0;
                                state    <= ST_SYND_END;
                            end else begin
                                // Next iteration!
                                iter_cnt  <= iter_cnt + 5'd1;
                                iter_is_first <= 1'b0;
                                iter_bad  <= 1'b0;
                                iter_flip <= 1'b0;
                                row_e0    <= 8'd0;
                                cur_e     <= 8'd0;
                                e_in_row  <= 5'd0;
                                rom_addr  <= rate_e0;
                                state     <= ST_P1;
                            end
                        end
                    end
                end
            end

            // ================================================================
            // Stream decoded K_ldpc hard bits (1 bit/cycle) -> dvbt2_rx_bch
            // ================================================================
            ST_OUT: begin
                case (out_phase)
                    2'd0: begin
                        out_phase <= 2'd1;
                    end
                    2'd1: begin
                        out_word_lat <= l_rdata;
                        out_lane_idx <= 5'd0;
                        out_phase    <= 2'd2;
                    end
                    default: begin
                        if (!out_valid || out_ready) begin
                            out_bit   <= out_word_lat[out_lane_idx * 8 + 7]; // sign bit = hard bit!
                            out_valid <= 1'b1;
                            out_first <= (out_bit_cnt == 14'd0);
                            out_last  <= (out_bit_cnt + 14'd1 == cur_k_ldpc);
                            if (out_bit_cnt + 14'd1 == cur_k_ldpc) begin
                                state <= ST_LOAD;
                            end else begin
                                out_bit_cnt <= out_bit_cnt + 14'd1;
                                if (out_lane_idx == 5'd29) begin
                                    out_word_idx <= out_word_idx + 10'd1;
                                    out_phase    <= 2'd0;
                                end else begin
                                    out_lane_idx <= out_lane_idx + 5'd1;
                                end
                            end
                        end
                    end
                endcase
            end

            default: state <= ST_LOAD;
        endcase
    end
end

endmodule

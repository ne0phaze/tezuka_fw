`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX FEC Stage 2: Compact K=7 64-State 4-bit Soft-Decision Viterbi
// ============================================================================
// Polynomials (ETSI EN 300 744 Section 4.3.3):
//   G1 = 171_oct (7'h79, X)
//   G2 = 133_oct (7'h5B, Y)
//
// Features:
//   - 1 mother rate-1/2 pair per clock sustained (0%..100% duty cycle)
//   - 4-bit soft decisions [0..15] (+0.25-0.6 dB gain over 3-bit, esp. multipath)
//   - Unbiased erasure support (in_ex == 1 -> X contributes 0 to both 0 and 1)
//   - Overflow/underflow-free 9-bit path metric normalization: subtracts 128
//     from all 64 states whenever all pm[s] >= 128 (max spread <= 6*30 = 180,
//     so pm[s] stays strictly in [0..337] < 512, zero global min-tree needed!)
//   - argmax_s(pm[s]) traceback start evaluated on blk_done_r (adds ~12-15
//     effective steps of convergence depth on Rate 2/3 deep fades)
//   - Zero-stall 2-BRAM pipelined traceback (TB=64 warmup + BLK=64 decode)
//     using 2 x RAMB36E1 (512 x 64 SDP) + 2 x 64-bit ping-pong output LIFOs
// ============================================================================

module dvbt_rx_viterbi (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       flush,

    input  wire       in_valid,
    input  wire [3:0] in_ux,
    input  wire [3:0] in_uy,
    input  wire       in_ex,
    input  wire       in_ey,

    output reg        out_valid,
    output reg        out_bit
);

    // ------------------------------------------------------------------------
    // 1. Shared 4-Entry Branch Metric Unit (maximizing metric, range 0..30)
    // ------------------------------------------------------------------------
    wire [4:0] mx0 = in_ex ? 5'd0 : {1'b0, in_ux};
    wire [4:0] mx1 = in_ex ? 5'd0 : {1'b0, (in_ux ^ 4'd15)};
    wire [4:0] my0 = in_ey ? 5'd0 : {1'b0, in_uy};
    wire [4:0] my1 = in_ey ? 5'd0 : {1'b0, (in_uy ^ 4'd15)};

    wire [4:0] bm0 = mx0 + my0; // ox=0, oy=0
    wire [4:0] bm1 = mx1 + my0; // ox=1, oy=0
    wire [4:0] bm2 = mx0 + my1; // ox=0, oy=1
    wire [4:0] bm3 = mx1 + my1; // ox=1, oy=1

    // Precomputed (oy<<1)|ox for even transition reg = 2*j (j = 0..31)
    // Matches sw/dvbt_rx_daemon.c viterbi_init_tables() identically:
    // [0,2,0,2, 3,1,3,1, 3,1,3,1, 0,2,0,2, 1,3,1,3, 2,0,2,0, 2,0,2,0, 1,3,1,3]
    function [1:0] bm_idx_fn;
        input [4:0] j;
        reg [6:0] r;
        reg ox, oy;
        begin
            r  = {1'b0, j, 1'b0};
            ox = ^(r & 7'h79);
            oy = ^(r & 7'h5B);
            bm_idx_fn = {oy, ox};
        end
    endfunction

    // ------------------------------------------------------------------------
    // 2. 64-State Path Metrics & 32 Radix-2 Butterflies (9-bit, range 0..337)
    // ------------------------------------------------------------------------
    reg  [8:0] pm [0:63];
    wire [8:0] next_pm [0:63];
    wire [63:0] surv_word;

    // Overflow-free normalization: subtract 128 whenever ALL 64 states >= 128
    wire [63:0] ge128_vec;
    genvar gs;
    generate
        for (gs = 0; gs < 64; gs = gs + 1) begin : gen_ge128
            assign ge128_vec[gs] = pm[gs][8] | pm[gs][7];
        end
    endgenerate
    wire norm_sub128 = &ge128_vec;

    genvar gj;
    generate
        for (gj = 0; gj < 32; gj = gj + 1) begin : gen_bfly
            localparam [1:0] IDX = bm_idx_fn(gj[4:0]);
            wire [4:0] bp = (IDX == 2'd0) ? bm0 :
                            (IDX == 2'd1) ? bm1 :
                            (IDX == 2'd2) ? bm2 : bm3;
            wire [4:0] bn = (IDX == 2'd0) ? bm3 :
                            (IDX == 2'd1) ? bm2 :
                            (IDX == 2'd2) ? bm1 : bm0;

            wire [8:0] pe_raw = pm[2 * gj];
            wire [8:0] po_raw = pm[2 * gj + 1];
            wire [8:0] pe = norm_sub128 ? {pe_raw[8:7] - 2'b01, pe_raw[6:0]} : pe_raw;
            wire [8:0] po = norm_sub128 ? {po_raw[8:7] - 2'b01, po_raw[6:0]} : po_raw;

            wire [8:0] m0 = pe + {4'd0, bp};
            wire [8:0] m1 = po + {4'd0, bn};
            wire       s0 = (m1 > m0);
            assign next_pm[gj]      = s0 ? m1 : m0;
            assign surv_word[gj]    = s0;

            wire [8:0] m2 = pe + {4'd0, bn};
            wire [8:0] m3 = po + {4'd0, bp};
            wire       s1 = (m3 > m2);
            assign next_pm[gj + 32]   = s1 ? m3 : m2;
            assign surv_word[gj + 32] = s1;
        end
    endgenerate

    // Explicit 6-level balanced binary tree for argmax_s(pm[s]) (~7 ns, NOT a 63-stage chain!)
    wire [8:0] am_v1 [0:31]; wire [5:0] am_i1 [0:31];
    wire [8:0] am_v2 [0:15]; wire [5:0] am_i2 [0:15];
    wire [8:0] am_v3 [0:7];  wire [5:0] am_i3 [0:7];
    wire [8:0] am_v4 [0:3];  wire [5:0] am_i4 [0:3];
    wire [8:0] am_v5 [0:1];  wire [5:0] am_i5 [0:1];
    genvar ga;
    generate
        for (ga = 0; ga < 32; ga = ga + 1) begin : gen_am1
            localparam [5:0] IA = 2 * ga;
            localparam [5:0] IB = 2 * ga + 1;
            wire gt = (pm[2 * ga + 1] > pm[2 * ga]);
            assign am_v1[ga] = gt ? pm[2 * ga + 1] : pm[2 * ga];
            assign am_i1[ga] = gt ? IB : IA;
        end
        for (ga = 0; ga < 16; ga = ga + 1) begin : gen_am2
            wire gt = (am_v1[2 * ga + 1] > am_v1[2 * ga]);
            assign am_v2[ga] = gt ? am_v1[2 * ga + 1] : am_v1[2 * ga];
            assign am_i2[ga] = gt ? am_i1[2 * ga + 1] : am_i1[2 * ga];
        end
        for (ga = 0; ga < 8; ga = ga + 1) begin : gen_am3
            wire gt = (am_v2[2 * ga + 1] > am_v2[2 * ga]);
            assign am_v3[ga] = gt ? am_v2[2 * ga + 1] : am_v2[2 * ga];
            assign am_i3[ga] = gt ? am_i2[2 * ga + 1] : am_i2[2 * ga];
        end
        for (ga = 0; ga < 4; ga = ga + 1) begin : gen_am4
            wire gt = (am_v3[2 * ga + 1] > am_v3[2 * ga]);
            assign am_v4[ga] = gt ? am_v3[2 * ga + 1] : am_v3[2 * ga];
            assign am_i4[ga] = gt ? am_i3[2 * ga + 1] : am_i3[2 * ga];
        end
        for (ga = 0; ga < 2; ga = ga + 1) begin : gen_am5
            wire gt = (am_v4[2 * ga + 1] > am_v4[2 * ga]);
            assign am_v5[ga] = gt ? am_v4[2 * ga + 1] : am_v4[2 * ga];
            assign am_i5[ga] = gt ? am_i4[2 * ga + 1] : am_i4[2 * ga];
        end
    endgenerate
    wire [5:0] best_pm_state = (am_v5[1] > am_v5[0]) ? am_i5[1] : am_i5[0];

    // ------------------------------------------------------------------------
    // 3. Dual 512x64 Survivor BRAMs (2 x RAMB36E1) for Concurrent TB & Decode
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [63:0] surv_ram_tb  [0:511];
    (* ram_style = "block" *) reg [63:0] surv_ram_dec [0:511];

    reg [8:0]  wr_ptr;
    reg        blk_done_r;
    reg [8:0]  blk_end_addr_r;
    reg [1:0]  blk_cnt; // 0 -> 1 -> 2 (DEC enabled once >= 2 blocks written)

    // TB (64-step convergence warmup) control
    reg        tb_active;
    reg [5:0]  tb_issue_cnt;
    reg [8:0]  tb_issue_addr;
    reg        tb_data_v;
    reg [5:0]  tb_data_cnt;
    reg        tb_data_can_dec;
    reg [8:0]  tb_data_end_addr;
    reg [5:0]  tb_start_state;
    reg [5:0]  tb_state;
    reg [63:0] tb_q;

    // DEC (64-step decode & LIFO fill) control
    reg        dec_active;
    reg [5:0]  dec_issue_cnt;
    reg [8:0]  dec_issue_addr;
    reg        dec_data_v;
    reg [5:0]  dec_data_cnt;
    reg [5:0]  dec_state;
    reg [63:0] dec_q;

    // Ping-pong 64-bit LIFO (reverses backward traceback into forward bit order)
    reg [63:0] lifo [0:1];
    reg        lifo_wr_bank;
    reg        lifo_rd_bank;
    reg        lifo_out_active;
    reg [5:0]  lifo_out_idx;

    // TB BRAM read address: start immediately on blk_done_r (handles 100% duty!)
    wire       tb_start_now = blk_done_r;
    wire       tb_cont_now  = tb_active && (tb_issue_cnt < 6'd63);
    wire       tb_rd_en     = tb_start_now || tb_cont_now;
    wire [8:0] tb_rd_addr   = tb_start_now ? blk_end_addr_r : tb_issue_addr;

    // TB combinational step from current BRAM output word (starts at argmax pm[s])
    wire [5:0] tb_cur_s     = (tb_data_cnt == 6'd0) ? tb_start_state : tb_state;
    wire [5:0] tb_next_s    = {tb_cur_s[4:0], tb_q[tb_cur_s]};
    wire       tb_finishing = tb_data_v && (tb_data_cnt == 6'd63);

    // DEC BRAM read address: start immediately on exact cycle TB finishes!
    wire       dec_start_now = tb_finishing && tb_data_can_dec;
    wire       dec_cont_now  = dec_active && (dec_issue_cnt < 6'd63);
    wire       dec_rd_en     = dec_start_now || dec_cont_now;
    wire [8:0] dec_rd_addr   = dec_start_now ? (tb_data_end_addr - 9'd64) : dec_issue_addr;

    // DEC combinational step from current BRAM output word
    wire [5:0] dec_next_s    = {dec_state[4:0], dec_q[dec_state]};
    wire       dec_finishing = dec_data_v && (dec_data_cnt == 6'd63);
    wire [5:0] lifo_wr_pos   = 6'd63 - dec_data_cnt;

    // Reset-free BRAM write/read blocks (clean RAMB36E1 inference in Vivado)
    always @(posedge clk) begin
        if (rst_n && !flush && in_valid) begin
            surv_ram_tb[wr_ptr]  <= surv_word;
            surv_ram_dec[wr_ptr] <= surv_word;
        end
        if (tb_rd_en) begin
            tb_q <= surv_ram_tb[tb_rd_addr];
        end
        if (dec_rd_en) begin
            dec_q <= surv_ram_dec[dec_rd_addr];
        end
    end

    integer si;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            for (si = 0; si < 64; si = si + 1) begin
                pm[si] <= 9'd0;
            end
            wr_ptr           <= 9'd0;
            blk_done_r       <= 1'b0;
            blk_end_addr_r   <= 9'd0;
            blk_cnt          <= 2'd0;

            tb_active        <= 1'b0;
            tb_issue_cnt     <= 6'd0;
            tb_issue_addr    <= 9'd0;
            tb_data_v        <= 1'b0;
            tb_data_cnt      <= 6'd0;
            tb_data_can_dec  <= 1'b0;
            tb_data_end_addr <= 9'd0;
            tb_start_state   <= 6'd0;
            tb_state         <= 6'd0;

            dec_active       <= 1'b0;
            dec_issue_cnt    <= 6'd0;
            dec_issue_addr   <= 9'd0;
            dec_data_v       <= 1'b0;
            dec_data_cnt     <= 6'd0;
            dec_state        <= 6'd0;

            lifo[0]          <= 64'd0;
            lifo[1]          <= 64'd0;
            lifo_wr_bank     <= 1'b0;
            lifo_rd_bank     <= 1'b0;
            lifo_out_active  <= 1'b0;
            lifo_out_idx     <= 6'd0;
            out_valid        <= 1'b0;
            out_bit          <= 1'b0;
        end else begin
            // 1. ACS + Survivor write pointer
            blk_done_r <= 1'b0;
            if (in_valid) begin
                for (si = 0; si < 64; si = si + 1) begin
                    pm[si] <= next_pm[si];
                end
                wr_ptr <= wr_ptr + 9'd1;
                if (wr_ptr[5:0] == 6'd63) begin
                    blk_done_r     <= 1'b1;
                    blk_end_addr_r <= wr_ptr;
                    if (blk_cnt < 2'd2) blk_cnt <= blk_cnt + 2'd1;
                end
            end

            // 2. TB Issue & Data Stages (64 clocks, back-to-back capable)
            if (tb_start_now) begin
                tb_active        <= 1'b1;
                tb_issue_cnt     <= 6'd0;
                tb_issue_addr    <= blk_end_addr_r - 9'd1;
                tb_data_v        <= 1'b1;
                tb_data_cnt      <= 6'd0;
                tb_data_can_dec  <= (blk_cnt >= 2'd2);
                tb_data_end_addr <= blk_end_addr_r;
                tb_start_state   <= best_pm_state;
            end else if (tb_cont_now) begin
                tb_issue_cnt  <= tb_issue_cnt + 6'd1;
                tb_issue_addr <= tb_issue_addr - 9'd1;
                tb_data_v     <= 1'b1;
                tb_data_cnt   <= tb_issue_cnt + 6'd1;
            end else begin
                tb_active <= 1'b0;
                tb_data_v <= 1'b0;
            end

            if (tb_data_v) begin
                tb_state <= tb_next_s;
            end

            // 3. DEC Issue & Data Stages (64 clocks, back-to-back capable)
            if (dec_start_now) begin
                dec_active     <= 1'b1;
                dec_issue_cnt  <= 6'd0;
                dec_issue_addr <= (tb_data_end_addr - 9'd64) - 9'd1;
                dec_data_v     <= 1'b1;
                dec_data_cnt   <= 6'd0;
                dec_state      <= tb_next_s;
            end else if (dec_cont_now) begin
                dec_issue_cnt  <= dec_issue_cnt + 6'd1;
                dec_issue_addr <= dec_issue_addr - 9'd1;
                dec_data_v     <= 1'b1;
                dec_data_cnt   <= dec_issue_cnt + 6'd1;
            end else begin
                dec_active <= 1'b0;
                dec_data_v <= 1'b0;
            end

            if (dec_data_v) begin
                lifo[lifo_wr_bank][lifo_wr_pos] <= dec_state[5];
                if (!dec_start_now) begin
                    dec_state <= dec_next_s;
                end
            end

            // 4. Ping-pong LIFO forward bit readout
            out_valid <= 1'b0;
            if (lifo_out_active) begin
                out_valid <= 1'b1;
                out_bit   <= lifo[lifo_rd_bank][lifo_out_idx];
                if (lifo_out_idx == 6'd63) begin
                    lifo_out_active <= 1'b0;
                end else begin
                    lifo_out_idx <= lifo_out_idx + 6'd1;
                end
            end

            // Swap LIFO bank on exact cycle DEC writes bit 0 (lifo_wr_pos == 0)
            if (dec_finishing) begin
                lifo_rd_bank    <= lifo_wr_bank;
                lifo_wr_bank    <= ~lifo_wr_bank;
                lifo_out_active <= 1'b1;
                lifo_out_idx    <= 6'd0;
            end
        end
    end

endmodule

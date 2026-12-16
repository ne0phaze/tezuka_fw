`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX FEC Stage 2: Compact K=7 64-State Soft-Decision Viterbi (SW-bit input)
// ============================================================================
// Polynomials (ETSI EN 300 744 Section 4.3.3):
//   G1 = 171_oct (7'h79, X)
//   G2 = 133_oct (7'h5B, Y)
//
// Features:
//   - 1 mother rate-1/2 pair per clock sustained (0%..100% duty cycle)
//   - Unbiased erasure support (in_ex / in_ey == 1 -> X / Y contributes 0 to both 0 and 1)
//   - SW-bit unsigned soft inputs (SW = 4 by default; 3 was the first version).
//     Branch metrics 0..2*(2^SW-1) (30 at SW = 4).
//   - Overflow/underflow-free (SW+5)-bit path metric normalization: subtracts
//     NORM = 2^(SW+3) from all 64 states whenever all pm[s] >= NORM. The spread
//     is at most 6 * BM_MAX (180 at SW = 4), so pm[s] < NORM + 7 * BM_MAX < 4 *
//     NORM: no wrap and no global min-tree. (SW = 3: 8 bits, NORM 64, as before.)
//   - Zero-stall pipelined traceback, blocks of BLK = 2^TBL steps (128): a
//     BLK-step warmup from state 0 over the newest block, then BLK decoded
//     steps over the block before it, so every bit is decided 128..255 steps
//     back. Two survivor RAMs (warmup and decode read in parallel), 512 x 64
//     each (1 x RAMB36E1 each in SDP mode), + 2 x BLK-bit ping-pong output LIFOs.
//     (The first version used 64-step blocks: at code rate 7/8 a 64-step
//     traceback from state 0 cost more than 1 dB, see qam_rx_dev_notes.md.)
//   - Zero DSP48 slices, ~1,600 LUTs total
// ============================================================================

module dvbt_rx_viterbi #(
    parameter SW  = 4,
    parameter TBL = 7
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       flush,

    input  wire       in_valid,
    input  wire [SW-1:0] in_ux,
    input  wire [SW-1:0] in_uy,
    input  wire       in_ex,
    input  wire       in_ey,

    output reg        out_valid,
    output reg        out_bit
);

    // ------------------------------------------------------------------------
    // 1. Shared 4-Entry Branch Metric Unit (maximizing metric, range 0..2*(2^SW-1))
    // ------------------------------------------------------------------------
    localparam BW  = SW + 1;          // branch metric width
    localparam PMW = SW + 5;          // path metric width
    wire [SW-1:0] ones = {SW{1'b1}};
    wire [BW-1:0] mx0 = in_ex ? {BW{1'b0}} : {1'b0, in_ux};
    wire [BW-1:0] mx1 = in_ex ? {BW{1'b0}} : {1'b0, (in_ux ^ ones)};
    wire [BW-1:0] my0 = in_ey ? {BW{1'b0}} : {1'b0, in_uy};
    wire [BW-1:0] my1 = in_ey ? {BW{1'b0}} : {1'b0, (in_uy ^ ones)};

    wire [BW-1:0] bm0 = mx0 + my0; // ox=0, oy=0
    wire [BW-1:0] bm1 = mx1 + my0; // ox=1, oy=0
    wire [BW-1:0] bm2 = mx0 + my1; // ox=0, oy=1
    wire [BW-1:0] bm3 = mx1 + my1; // ox=1, oy=1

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
    // 2. 64-State Path Metrics & 32 Radix-2 Butterflies
    // ------------------------------------------------------------------------
    reg  [PMW-1:0] pm [0:63];
    wire [PMW-1:0] next_pm [0:63];
    wire [63:0] surv_word;

    // Overflow-free normalization: subtract NORM = 2^(PMW-2) whenever ALL 64 states >= NORM
    wire [63:0] ge64_vec;
    genvar gs;
    generate
        for (gs = 0; gs < 64; gs = gs + 1) begin : gen_ge64
            assign ge64_vec[gs] = pm[gs][PMW-1] | pm[gs][PMW-2];
        end
    endgenerate
    wire norm_sub64 = &ge64_vec;

    genvar gj;
    generate
        for (gj = 0; gj < 32; gj = gj + 1) begin : gen_bfly
            localparam [1:0] IDX = bm_idx_fn(gj[4:0]);
            wire [BW-1:0] bp = (IDX == 2'd0) ? bm0 :
                            (IDX == 2'd1) ? bm1 :
                            (IDX == 2'd2) ? bm2 : bm3;
            wire [BW-1:0] bn = (IDX == 2'd0) ? bm3 :
                            (IDX == 2'd1) ? bm2 :
                            (IDX == 2'd2) ? bm1 : bm0;

            wire [PMW-1:0] pe_raw = pm[2 * gj];
            wire [PMW-1:0] po_raw = pm[2 * gj + 1];
            wire [PMW-1:0] pe = norm_sub64 ? {pe_raw[PMW-1:PMW-2] - 2'b01, pe_raw[PMW-3:0]} : pe_raw;
            wire [PMW-1:0] po = norm_sub64 ? {po_raw[PMW-1:PMW-2] - 2'b01, po_raw[PMW-3:0]} : po_raw;

            wire [PMW-1:0] m0 = pe + {{(PMW-BW){1'b0}}, bp};
            wire [PMW-1:0] m1 = po + {{(PMW-BW){1'b0}}, bn};
            wire       s0 = (m1 > m0);
            assign next_pm[gj]      = s0 ? m1 : m0;
            assign surv_word[gj]    = s0;

            wire [PMW-1:0] m2 = pe + {{(PMW-BW){1'b0}}, bn};
            wire [PMW-1:0] m3 = po + {{(PMW-BW){1'b0}}, bp};
            wire       s1 = (m3 > m2);
            assign next_pm[gj + 32]   = s1 ? m3 : m2;
            assign surv_word[gj + 32] = s1;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // 3. Dual Survivor BRAMs (512 x 64 each, 2x RAMB36E1 total) for TB & Decode
    // ------------------------------------------------------------------------
    // Live blocks at 100% duty: 4 slots of BLK (512 x 64 for TBL=7, exact fit
    // in 1x RAMB36E1 SDP per RAM). Tracing worst-case 100% continuous in_valid:
    // Block 0 (0..127) finishes decode on cycle 511 (dec_rd_addr=0 while
    // wr_ptr=511), strictly before wr_ptr wraps to 0 on cycle 512.
    localparam BLK = 1 << TBL;
    localparam AW  = TBL + 2;
    localparam [TBL-1:0] CNT_LAST = {TBL{1'b1}};
    localparam [AW-1:0]  BLK_A    = BLK;

    (* ram_style = "block" *) reg [63:0] surv_ram_tb  [0:(1<<AW)-1];
    (* ram_style = "block" *) reg [63:0] surv_ram_dec [0:(1<<AW)-1];

    reg [AW-1:0] wr_ptr;
    reg          blk_done_r;
    reg [AW-1:0] blk_end_addr_r;
    reg [1:0]    blk_cnt; // 0 -> 1 -> 2 (DEC enabled once >= 2 blocks written)

    // TB (BLK-step convergence warmup) control
    reg           tb_active;
    reg [TBL-1:0] tb_issue_cnt;
    reg [AW-1:0]  tb_issue_addr;
    reg           tb_data_v;
    reg [TBL-1:0] tb_data_cnt;
    reg           tb_data_can_dec;
    reg [AW-1:0]  tb_data_end_addr;
    reg [5:0]     tb_state;
    reg [63:0]    tb_q;

    // DEC (BLK-step decode & LIFO fill) control
    reg           dec_active;
    reg [TBL-1:0] dec_issue_cnt;
    reg [AW-1:0]  dec_issue_addr;
    reg           dec_data_v;
    reg [TBL-1:0] dec_data_cnt;
    reg [5:0]     dec_state;
    reg [63:0]    dec_q;

    // Ping-pong BLK-bit LIFO (reverses backward traceback into forward bit order)
    reg [BLK-1:0] lifo [0:1];
    reg           lifo_wr_bank;
    reg           lifo_rd_bank;
    reg           lifo_out_active;
    reg [TBL-1:0] lifo_out_idx;

    // TB BRAM read address: start immediately on blk_done_r (handles 100% duty!)
    wire          tb_start_now = blk_done_r;
    wire          tb_cont_now  = tb_active && (tb_issue_cnt < CNT_LAST);
    wire          tb_rd_en     = tb_start_now || tb_cont_now;
    wire [AW-1:0] tb_rd_addr   = tb_start_now ? blk_end_addr_r : tb_issue_addr;

    // TB combinational step from current BRAM output word
    wire [5:0] tb_cur_s     = (tb_data_cnt == {TBL{1'b0}}) ? 6'd0 : tb_state;
    wire [5:0] tb_next_s    = {tb_cur_s[4:0], tb_q[tb_cur_s]};
    wire       tb_finishing = tb_data_v && (tb_data_cnt == CNT_LAST);

    // DEC BRAM read address: start immediately on exact cycle TB finishes!
    wire          dec_start_now = tb_finishing && tb_data_can_dec;
    wire          dec_cont_now  = dec_active && (dec_issue_cnt < CNT_LAST);
    wire          dec_rd_en     = dec_start_now || dec_cont_now;
    wire [AW-1:0] dec_rd_addr   = dec_start_now ? (tb_data_end_addr - BLK_A) : dec_issue_addr;

    // DEC combinational step from current BRAM output word
    wire [5:0]     dec_next_s    = {dec_state[4:0], dec_q[dec_state]};
    wire           dec_finishing = dec_data_v && (dec_data_cnt == CNT_LAST);
    wire [TBL-1:0] lifo_wr_pos   = CNT_LAST - dec_data_cnt;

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
                pm[si] <= {PMW{1'b0}};
            end
            wr_ptr           <= {AW{1'b0}};
            blk_done_r       <= 1'b0;
            blk_end_addr_r   <= {AW{1'b0}};
            blk_cnt          <= 2'd0;

            tb_active        <= 1'b0;
            tb_issue_cnt     <= {TBL{1'b0}};
            tb_issue_addr    <= {AW{1'b0}};
            tb_data_v        <= 1'b0;
            tb_data_cnt      <= {TBL{1'b0}};
            tb_data_can_dec  <= 1'b0;
            tb_data_end_addr <= {AW{1'b0}};
            tb_state         <= 6'd0;

            dec_active       <= 1'b0;
            dec_issue_cnt    <= {TBL{1'b0}};
            dec_issue_addr   <= {AW{1'b0}};
            dec_data_v       <= 1'b0;
            dec_data_cnt     <= {TBL{1'b0}};
            dec_state        <= 6'd0;

            lifo[0]          <= {BLK{1'b0}};
            lifo[1]          <= {BLK{1'b0}};
            lifo_wr_bank     <= 1'b0;
            lifo_rd_bank     <= 1'b0;
            lifo_out_active  <= 1'b0;
            lifo_out_idx     <= {TBL{1'b0}};
            out_valid        <= 1'b0;
            out_bit          <= 1'b0;
        end else begin
            // 1. ACS + Survivor write pointer
            blk_done_r <= 1'b0;
            if (in_valid) begin
                for (si = 0; si < 64; si = si + 1) begin
                    pm[si] <= next_pm[si];
                end
                wr_ptr <= wr_ptr + {{(AW-1){1'b0}}, 1'b1};
                if (wr_ptr[TBL-1:0] == CNT_LAST) begin
                    blk_done_r     <= 1'b1;
                    blk_end_addr_r <= wr_ptr;
                    if (blk_cnt < 2'd2) blk_cnt <= blk_cnt + 2'd1;
                end
            end

            // 2. TB Issue & Data Stages (BLK clocks, back-to-back capable)
            if (tb_start_now) begin
                tb_active        <= 1'b1;
                tb_issue_cnt     <= {TBL{1'b0}};
                tb_issue_addr    <= blk_end_addr_r - {{(AW-1){1'b0}}, 1'b1};
                tb_data_v        <= 1'b1;
                tb_data_cnt      <= {TBL{1'b0}};
                tb_data_can_dec  <= (blk_cnt >= 2'd2);
                tb_data_end_addr <= blk_end_addr_r;
            end else if (tb_cont_now) begin
                tb_issue_cnt  <= tb_issue_cnt + {{(TBL-1){1'b0}}, 1'b1};
                tb_issue_addr <= tb_issue_addr - {{(AW-1){1'b0}}, 1'b1};
                tb_data_v     <= 1'b1;
                tb_data_cnt   <= tb_issue_cnt + {{(TBL-1){1'b0}}, 1'b1};
            end else begin
                tb_active <= 1'b0;
                tb_data_v <= 1'b0;
            end

            if (tb_data_v) begin
                tb_state <= tb_next_s;
            end

            // 3. DEC Issue & Data Stages (BLK clocks, back-to-back capable)
            if (dec_start_now) begin
                dec_active     <= 1'b1;
                dec_issue_cnt  <= {TBL{1'b0}};
                dec_issue_addr <= (tb_data_end_addr - BLK_A) - {{(AW-1){1'b0}}, 1'b1};
                dec_data_v     <= 1'b1;
                dec_data_cnt   <= {TBL{1'b0}};
                dec_state      <= tb_next_s;
            end else if (dec_cont_now) begin
                dec_issue_cnt  <= dec_issue_cnt + {{(TBL-1){1'b0}}, 1'b1};
                dec_issue_addr <= dec_issue_addr - {{(AW-1){1'b0}}, 1'b1};
                dec_data_v     <= 1'b1;
                dec_data_cnt   <= dec_issue_cnt + {{(TBL-1){1'b0}}, 1'b1};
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
                if (lifo_out_idx == CNT_LAST) begin
                    lifo_out_active <= 1'b0;
                end else begin
                    lifo_out_idx <= lifo_out_idx + {{(TBL-1){1'b0}}, 1'b1};
                end
            end

            // Swap LIFO bank on exact cycle DEC writes bit 0 (lifo_wr_pos == 0)
            if (dec_finishing) begin
                lifo_rd_bank    <= lifo_wr_bank;
                lifo_wr_bank    <= ~lifo_wr_bank;
                lifo_out_active <= 1'b1;
                lifo_out_idx    <= {TBL{1'b0}};
            end
        end
    end

endmodule

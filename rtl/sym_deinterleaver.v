`timescale 1ns / 1ps

// ============================================================================
// Block 4: DVB-T 2K Symbol + Bit De-interleaver and Demux (QPSK / 16-QAM / 64-QAM)
// ============================================================================
// Accepts 1512 carriers per OFDM symbol from pilot_eq.v, each with its v LLRs
// y0..y(v-1) (v = 2, 4, 6; 8-bit signed, positive = bit 0), and undoes, in one
// ping-pong BRAM pass, everything between the transmitter's inner coder and its
// mapper (ETSI EN 300 744 4.3.4, non-hierarchical):
//   1. Symbol de-interleaver: carrier q of an even symbol came from interleaver
//      input slot w = H_inv(q), of an odd symbol from w = H(q).
//   2. Bit de-interleaver, per block of 126 slots: the transmitter sent
//      y_e[w] = b_e[H_e(w)], H_e(w) = (w + OFF_e) mod 126,
//      OFF = {0, 63, 105, 42, 21, 84} for e = 0..5.
//   3. Demux: the coded bits x come back in the order
//        QPSK b0 b1, 16-QAM b0 b2 b1 b3, 64-QAM b0 b2 b4 b1 b3 b5.
// Both permutations are applied on the WRITE side: y_e of the carrier goes to
// bank e at {blk, (r + OFF_e) mod 126}, where {blk, r} = {w / 126, w % 126} comes
// straight from a ROM (dvbt_2k_slot_init.vh, no divider). The read side then
// walks address {blk, j} = 0 .. 1511 once, reading all banks at the same
// address: one position j gives the v coded bits x0..x(v-1) in transmitted order.
// Golden model: fpga/dvbt/sim/dvbt_qam_softbits_ref.py (deinterleave_perm).
//
// Outputs (read side, one group per clock, 1512 per symbol):
//   grp_valid / grp_llr = {x5, x4, x3, x2, x1, x0} (8-bit each; unused = 0) -> dvbt_rx_fec
//   out_valid / out_i / out_q: legacy 32-bit DMA packing of two QPSK pairs
//     {Y1, X1, Y0, X0} (756 words per symbol), QPSK only: the soft-bit DMA mode
//     has no QAM format (QAM decodes with the hardware FEC only).
// The constellation is latched per symbol at the bank switch.
// ============================================================================

module sym_deinterleaver #(
    parameter integer LLR_BITS = 8   // 8 for full precision / SW DMA; 4 matches 4-bit HW Viterbi (-3 BRAM36)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [1:0]  constel,      // 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM (3 = QPSK)

    // From pilot_eq.v (1512 data carriers per symbol)
    input  wire        in_valid,
    input  wire [47:0] in_llr,       // {y5, y4, y3, y2, y1, y0}
    input  wire [10:0] in_q,
    input  wire        in_sym_odd,
    input  wire        in_last,

    // Packed 32-bit soft-bit words -> Tezuka util_ad9361_adc_pack (I0, Q0), QPSK only
    // Little-endian byte order in DDR3: X0, Y0, X1, Y1
    output reg         out_valid,
    output reg  [15:0] out_i,  // {Y0[7:0], X0[7:0]}
    output reg  [15:0] out_q,  // {Y1[7:0], X1[7:0]}

    // Coded-bit groups for the on-chip HW FEC (dvbt_rx_fec): v/2 soft pairs per group
    output reg         grp_valid,
    output reg  [47:0] grp_llr,     // {x5, x4, x3, x2, x1, x0}
    output reg  [1:0]  grp_constel  // constellation of this group
);

    localparam integer N_DATA = 1512;

    // ------------------------------------------------------------------------
    // Write-slot ROM: {odd, q} -> {w / 126, w % 126}
    // ------------------------------------------------------------------------
    (* rom_style = "block" *) reg [10:0] slot_rom [0:4095];
    `include "dvbt_2k_slot_init.vh"

    // ------------------------------------------------------------------------
    // Six ping-pong banks of 2 x 2048 x LLR_BITS LLRs (4K x 8 = 1 BRAM36, 4K x 4 = 0.5 BRAM36 each);
    // address {bank, blk[3:0], pos[6:0]} (12 x 128 of the 16 x 128 used)
    // ------------------------------------------------------------------------
    localparam integer LLR_LSB = 8 - LLR_BITS;
    (* ram_style = "block" *) reg [LLR_BITS-1:0] bank0 [0:4095];
    (* ram_style = "block" *) reg [LLR_BITS-1:0] bank1 [0:4095];
    (* ram_style = "block" *) reg [LLR_BITS-1:0] bank2 [0:4095];
    (* ram_style = "block" *) reg [LLR_BITS-1:0] bank3 [0:4095];
    (* ram_style = "block" *) reg [LLR_BITS-1:0] bank4 [0:4095];
    (* ram_style = "block" *) reg [LLR_BITS-1:0] bank5 [0:4095];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < 4096; init_i = init_i + 1) begin
            bank0[init_i] = {LLR_BITS{1'b0}}; bank1[init_i] = {LLR_BITS{1'b0}}; bank2[init_i] = {LLR_BITS{1'b0}};
            bank3[init_i] = {LLR_BITS{1'b0}}; bank4[init_i] = {LLR_BITS{1'b0}}; bank5[init_i] = {LLR_BITS{1'b0}};
        end
    end

    // (r + off) mod 126, r < 126, off < 126
    function [6:0] mod126_add;
        input [6:0] r;
        input [6:0] off;
        reg   [7:0] s;
        begin
            s = {1'b0, r} + {1'b0, off};
            mod126_add = (s >= 8'd126) ? (s[6:0] - 7'd126) : s[6:0];   // s - 126 < 128
        end
    endfunction

    // ------------------------------------------------------------------------
    // Write side: stage 0 = ROM lookup, stage 1 = bank writes
    // ------------------------------------------------------------------------
    reg        wr_bank;
    reg [10:0] w1_slot;            // ROM output {blk, r}
    reg        w1_valid;
    reg        w1_last;
    /* verilator lint_off UNUSEDSIGNAL */
    reg [47:0] w1_llr;
    /* verilator lint_on UNUSEDSIGNAL */

    always @(posedge clk) begin
        if (in_valid) w1_slot <= slot_rom[{in_sym_odd, in_q}];
    end

    wire [3:0] w1_blk = w1_slot[10:7];
    wire [6:0] w1_r   = w1_slot[6:0];
    wire [11:0] wa0 = {wr_bank, w1_blk, w1_r};
    wire [11:0] wa1 = {wr_bank, w1_blk, mod126_add(w1_r, 7'd63)};
    wire [11:0] wa2 = {wr_bank, w1_blk, mod126_add(w1_r, 7'd105)};
    wire [11:0] wa3 = {wr_bank, w1_blk, mod126_add(w1_r, 7'd42)};
    wire [11:0] wa4 = {wr_bank, w1_blk, mod126_add(w1_r, 7'd21)};
    wire [11:0] wa5 = {wr_bank, w1_blk, mod126_add(w1_r, 7'd84)};

    always @(posedge clk) begin
        if (rst_n && w1_valid) begin
            bank0[wa0] <= w1_llr[ 0 + LLR_LSB +: LLR_BITS];
            bank1[wa1] <= w1_llr[ 8 + LLR_LSB +: LLR_BITS];
            bank2[wa2] <= w1_llr[16 + LLR_LSB +: LLR_BITS];
            bank3[wa3] <= w1_llr[24 + LLR_LSB +: LLR_BITS];
            bank4[wa4] <= w1_llr[32 + LLR_LSB +: LLR_BITS];
            bank5[wa5] <= w1_llr[40 + LLR_LSB +: LLR_BITS];
        end
    end

    // ------------------------------------------------------------------------
    // Read side: stage 1 = address, stage 2 = BRAM data, stage 3 = demux/outputs
    // ------------------------------------------------------------------------
    reg        rd_bank;
    reg        rd_active;
    reg [1:0]  rd_constel;
    reg [3:0]  rd_blk;
    reg [6:0]  rd_j;
    reg [10:0] rd_cnt;

    reg        r1_valid;
    reg [1:0]  r1_constel;
    reg [LLR_BITS-1:0] rb0_raw, rb1_raw, rb2_raw, rb3_raw, rb4_raw, rb5_raw;

    always @(posedge clk) begin
        if (rd_active) begin
            rb0_raw <= bank0[{rd_bank, rd_blk, rd_j}];
            rb1_raw <= bank1[{rd_bank, rd_blk, rd_j}];
            rb2_raw <= bank2[{rd_bank, rd_blk, rd_j}];
            rb3_raw <= bank3[{rd_bank, rd_blk, rd_j}];
            rb4_raw <= bank4[{rd_bank, rd_blk, rd_j}];
            rb5_raw <= bank5[{rd_bank, rd_blk, rd_j}];
        end
    end

    wire [7:0] rb0, rb1, rb2, rb3, rb4, rb5;
    generate
        if (LLR_BITS == 8) begin : gen_rb8
            assign rb0 = rb0_raw; assign rb1 = rb1_raw; assign rb2 = rb2_raw;
            assign rb3 = rb3_raw; assign rb4 = rb4_raw; assign rb5 = rb5_raw;
        end else begin : gen_rb_pad
            assign rb0 = {rb0_raw, {(8-LLR_BITS){1'b0}}};
            assign rb1 = {rb1_raw, {(8-LLR_BITS){1'b0}}};
            assign rb2 = {rb2_raw, {(8-LLR_BITS){1'b0}}};
            assign rb3 = {rb3_raw, {(8-LLR_BITS){1'b0}}};
            assign rb4 = {rb4_raw, {(8-LLR_BITS){1'b0}}};
            assign rb5 = {rb5_raw, {(8-LLR_BITS){1'b0}}};
        end
    endgenerate

    // Demux order of the coded bits: x0 x1 x2 x3 x4 x5
    reg [47:0] r1_grp;
    always @(*) begin
        case (r1_constel)
            2'd1:    r1_grp = {16'd0, rb3, rb1, rb2, rb0};            // b0 b2 b1 b3
            2'd2:    r1_grp = {rb5, rb3, rb1, rb4, rb2, rb0};         // b0 b2 b4 b1 b3 b5
            default: r1_grp = {32'd0, rb1, rb0};                      // b0 b1
        endcase
    end

    // Legacy QPSK DMA packing
    reg        pack_half;
    reg [15:0] pack_lo;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_bank     <= 1'b0;
            w1_valid    <= 1'b0;
            w1_last     <= 1'b0;
            w1_llr      <= 48'd0;
            rd_bank     <= 1'b0;
            rd_active   <= 1'b0;
            rd_constel  <= 2'd0;
            rd_blk      <= 4'd0;
            rd_j        <= 7'd0;
            rd_cnt      <= 11'd0;
            r1_valid    <= 1'b0;
            r1_constel  <= 2'd0;
            grp_valid   <= 1'b0;
            grp_llr     <= 48'd0;
            grp_constel <= 2'd0;
            pack_half   <= 1'b0;
            pack_lo     <= 16'd0;
            out_valid   <= 1'b0;
            out_i       <= 16'd0;
            out_q       <= 16'd0;
        end else begin
            // Write stage 1 registers (the ROM read runs alongside)
            w1_valid <= in_valid;
            w1_last  <= in_valid && (in_last || (in_q == N_DATA[10:0] - 11'd1));
            if (in_valid) w1_llr <= in_llr;

            // Bank switch once the symbol's last carrier is written
            if (w1_valid && w1_last) begin
                wr_bank    <= ~wr_bank;
                rd_bank    <= wr_bank;
                rd_constel <= (constel == 2'd3) ? 2'd0 : constel;
                rd_active  <= 1'b1;
                rd_blk     <= 4'd0;
                rd_j       <= 7'd0;
                rd_cnt     <= 11'd0;
            end else if (rd_active) begin
                if (rd_cnt == N_DATA[10:0] - 11'd1) begin
                    rd_active <= 1'b0;
                end else begin
                    rd_cnt <= rd_cnt + 11'd1;
                    if (rd_j == 7'd125) begin
                        rd_j   <= 7'd0;
                        rd_blk <= rd_blk + 4'd1;
                    end else begin
                        rd_j <= rd_j + 7'd1;
                    end
                end
            end

            r1_valid   <= rd_active;
            r1_constel <= rd_constel;

            grp_valid   <= r1_valid;
            grp_constel <= r1_constel;
            if (r1_valid) grp_llr <= r1_grp;

            // Legacy QPSK DMA packing: two (X, Y) pairs -> {out_q, out_i}
            out_valid <= 1'b0;
            if (r1_valid && r1_constel == 2'd0) begin
                if (!pack_half) begin
                    pack_lo   <= {rb1, rb0};
                    pack_half <= 1'b1;
                end else begin
                    out_i     <= pack_lo;
                    out_q     <= {rb1, rb0};
                    out_valid <= 1'b1;
                    pack_half <= 1'b0;
                end
            end
        end
    end

endmodule

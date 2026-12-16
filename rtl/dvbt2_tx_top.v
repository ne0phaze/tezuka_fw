`timescale 1ns/1ps
// ============================================================================
// Top-Level Hardware DVB-T2 2K Short-FECFRAME TX Pipeline
// ============================================================================
// Raw 188-byte MPEG-TS (32-bit LE words) -> BBFrame -> BBScram -> BCH ->
// Short 16K QC-LDPC -> Bit/Cell/Time Interleaver -> L1 P2 -> 2K FI -> Pilots
// -> 0x5432-framed 32-bit packed Q12 IQ words (ready for dvbt_tx_core 2K IFFT).
// ============================================================================
module dvbt2_tx_top #(
    parameter integer EMIT_P1_DATA = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    input  wire [2:0]  cfg_rate,      // 1=1/2, 2=3/5, 3=2/3, 4=3/4, 5=4/5, 6=5/6
    input  wire [1:0]  cfg_mod,       // 0=QPSK, 1=16QAM, 2=64QAM, 3=256QAM
    input  wire [2:0]  cfg_gi_code,   // 0..6
    input  wire [2:0]  cfg_pp,        // 1..7
    input  wire [7:0]  cfg_l_data,    // Data symbols per T2 frame
    input  wire [7:0]  cfg_n_fec,     // Short FEC blocks per T2 frame (n_fec * n_cells <= 32768)

    input  wire        l1_wr_en,
    input  wire [12:0] l1_wr_addr,
    input  wire [1:0]  l1_wr_data,

    input  wire [31:0] in_word,
    input  wire        in_valid,
    output wire        in_ready,

    output wire [31:0] out_word,
    output wire        out_valid,
    input  wire        out_ready,

    output wire [31:0] frames_emitted
);

wire        ti_bank_ready;
wire        fec_start;
wire [7:0]  fec_idx;
wire [7:0]  fec_byte;
wire        fec_byte_valid;
wire        fec_byte_ready;
wire        fec_busy;

/* verilator lint_off UNUSEDSIGNAL */
wire [31:0] fec_iq_unused;
/* verilator lint_on UNUSEDSIGNAL */
wire [7:0]  fec_sym_bits;
wire [12:0] fec_cell_idx;
wire        fec_out_valid;
wire        fec_out_last;
wire        fec_out_ready;

dvbt2_tx_bbframer u_bb (
    .clk            (clk),
    .rst_n          (rst_n),
    .enable         (enable),
    .cfg_rate       (cfg_rate),
    .cfg_n_fec      (cfg_n_fec),
    .in_word        (in_word),
    .in_valid       (in_valid),
    .in_ready       (in_ready),
    .ti_bank_ready  (ti_bank_ready),
    .fec_start      (fec_start),
    .fec_idx        (fec_idx),
    .fec_byte       (fec_byte),
    .fec_byte_valid (fec_byte_valid),
    .fec_byte_ready (fec_byte_ready),
    .fec_busy       (fec_busy)
);

dvbt2_tx_fec u_fec (
    .clk          (clk),
    .rst_n        (rst_n & enable),
    .start_frame  (fec_start),
    .cfg_rate     (cfg_rate),
    .cfg_mod      (cfg_mod),
    .cfg_fec_idx  (fec_idx),
    .busy         (fec_busy),
    .in_byte      (fec_byte),
    .in_valid     (fec_byte_valid),
    .in_ready     (fec_byte_ready),
    .out_iq       (fec_iq_unused),
    .out_sym_bits (fec_sym_bits),
    .out_cell_idx (fec_cell_idx),
    .out_valid    (fec_out_valid),
    .out_last     (fec_out_last),
    .out_ready    (fec_out_ready)
);

dvbt2_tx_frame #(
    .EMIT_P1_DATA   (EMIT_P1_DATA)
) u_frame (
    .clk            (clk),
    .rst_n          (rst_n),
    .enable         (enable),
    .cfg_mod        (cfg_mod),
    .cfg_gi_code    (cfg_gi_code),
    .cfg_pp         (cfg_pp),
    .cfg_l_data     (cfg_l_data),
    .cfg_n_fec      (cfg_n_fec),
    .l1_wr_en       (l1_wr_en),
    .l1_wr_addr     (l1_wr_addr),
    .l1_wr_data     (l1_wr_data),
    .fec_sym_bits   (fec_sym_bits),
    .fec_cell_idx   (fec_cell_idx),
    .fec_idx        (fec_idx),
    .fec_valid      (fec_out_valid),
    .fec_last       (fec_out_last),
    .fec_ready      (fec_out_ready),
    .ti_bank_ready  (ti_bank_ready),
    .out_word       (out_word),
    .out_valid      (out_valid),
    .out_ready      (out_ready),
    .frames_emitted (frames_emitted)
);

endmodule

`timescale 1ns/1ps
// ============================================================================
// ETSI EN 302 755 Full Hardware DVB-T2 2K Receiver Pipeline (100% HW FEC)
// ============================================================================
// Connects:
//   0xD2F2 1705-carrier FFT stream
//     -> dvbt2_rx_demod (STO + Equalizer + 2K DeFI + L1 Snapshot + Ping-Pong TI + 6b LLR)
//     -> dvbt2_rx_ldpc  (P=30 Layered NMS 16K Short QC-LDPC, all 6 rates)
//     -> dvbt2_rx_bch   (GF(2^14) t=12 BCH + BBDescram + BBHeader + 188B MPEG-TS)
//     -> 32-bit LE packed raw MPEG-TS stream -> axi_ad9361_adc_dma
// ============================================================================
module dvbt2_rx_top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    // Active PLP config (written by ARM after decoding L1 from l1_snap_ram)
    input  wire        cfg_plp_en,
    input  wire [2:0]  cfg_rate,       // 1=1/2, 2=3/5, 3=2/3, 4=3/4, 5=4/5, 6=5/6
    input  wire [1:0]  cfg_mod,        // 0=QPSK, 1=16QAM, 2=64QAM, 3=256QAM
    input  wire [2:0]  cfg_pp,         // 1..7
    input  wire [7:0]  cfg_l_data,     // Data symbols per T2 frame
    input  wire [7:0]  cfg_n_fec,      // Short FECFRAME blocks per T2 frame
    input  wire [4:0]  cfg_max_iter,   // LDPC max iterations (0 -> 15)

    // Input 0xD2F2-framed 32-bit FFT carrier stream (from iq_clk async FIFO)
    input  wire [31:0] in_word,
    input  wire        in_valid,
    output wire        in_ready,

    // AXI-readable P2 L1 snapshot RAM (2,592 x 16-bit Q6 IQ + l1_seq)
    input  wire [11:0] l1_rd_addr,
    output wire [15:0] l1_rd_data,
    output wire [15:0] l1_seq,

    // Output 32-bit LE packed 188-byte MPEG-TS stream (47 words/packet)
    output wire [31:0] out_ts_word,
    output wire        out_ts_valid,
    input  wire        out_ts_ready,

    // Hardware telemetry
    output wire [31:0] mer_err_acc,
    output wire [15:0] mer_cnt,
    output wire [31:0] frames_rx,
    output wire [31:0] plp_drops,
    output wire [31:0] ldpc_ok,
    output wire [31:0] ldpc_fail,
    output wire [7:0]  ldpc_last_iters,
    output wire [31:0] bch_ok,
    output wire [31:0] bch_fail,
    output wire [31:0] bch_fixed_bits,
    output wire [31:0] bb_hdr_err,
    output wire [31:0] ts_pkts_out,

    // Live 54-bin in-band channel response tap
    output wire        ch_tap_we,
    output wire [7:0]  ch_tap_addr,
    output wire [31:0] ch_tap_wdata,
    output wire [15:0] ch_tap_seq
);

wire [13:0]       llr_idx;
wire signed [5:0] llr_val;
wire              llr_valid, llr_first, llr_last, llr_ready;

wire              ldpc_bit, ldpc_valid, ldpc_first, ldpc_last, ldpc_ready;

dvbt2_rx_demod u_demod (
    .clk           (clk),
    .rst_n         (rst_n),
    .enable        (enable),
    .cfg_plp_en    (cfg_plp_en),
    .cfg_rate      (cfg_rate),
    .cfg_mod       (cfg_mod),
    .cfg_pp        (cfg_pp),
    .cfg_l_data    (cfg_l_data),
    .cfg_n_fec     (cfg_n_fec),
    .in_word       (in_word),
    .in_valid      (in_valid),
    .in_ready      (in_ready),
    .l1_rd_addr    (l1_rd_addr),
    .l1_rd_data    (l1_rd_data),
    .l1_seq        (l1_seq),
    .out_llr_idx   (llr_idx),
    .out_llr       (llr_val),
    .out_llr_valid (llr_valid),
    .out_llr_first (llr_first),
    .out_llr_last  (llr_last),
    .out_llr_ready (llr_ready),
    .mer_err_acc   (mer_err_acc),
    .mer_cnt       (mer_cnt),
    .frames_rx     (frames_rx),
    .plp_drops     (plp_drops),
    .ch_tap_we     (ch_tap_we),
    .ch_tap_addr   (ch_tap_addr),
    .ch_tap_wdata  (ch_tap_wdata),
    .ch_tap_seq    (ch_tap_seq)
);

dvbt2_rx_ldpc u_ldpc (
    .clk           (clk),
    .rst_n         (rst_n),
    .enable        (enable && cfg_plp_en),
    .cfg_rate      (cfg_rate),
    .cfg_max_iter  (cfg_max_iter),
    .in_llr_idx    (llr_idx),
    .in_llr        (llr_val),
    .in_llr_valid  (llr_valid),
    .in_llr_first  (llr_first),
    .in_llr_last   (llr_last),
    .in_llr_ready  (llr_ready),
    .out_bit       (ldpc_bit),
    .out_valid     (ldpc_valid),
    .out_first     (ldpc_first),
    .out_last      (ldpc_last),
    .out_ready     (ldpc_ready),
    .blocks_ok     (ldpc_ok),
    .blocks_fail   (ldpc_fail),
    .last_iters    (ldpc_last_iters)
);

dvbt2_rx_bch u_bch (
    .clk           (clk),
    .rst_n         (rst_n),
    .enable        (enable && cfg_plp_en),
    .cfg_rate      (cfg_rate),
    .in_bit        (ldpc_bit),
    .in_valid      (ldpc_valid),
    .in_first      (ldpc_first),
    .in_last       (ldpc_last),
    .in_ready      (ldpc_ready),
    .out_ts_word   (out_ts_word),
    .out_ts_valid  (out_ts_valid),
    .out_ts_ready  (out_ts_ready),
    .bch_ok        (bch_ok),
    .bch_fail      (bch_fail),
    .bch_fixed_bits(bch_fixed_bits),
    .bb_hdr_err    (bb_hdr_err),
    .ts_pkts_out   (ts_pkts_out)
);

endmodule

`timescale 1ns / 1ps

module dvbt2_top_sim (
    input  wire        clk,
    input  wire        fec_clk,
    input  wire        rst_n,

    // TX AXI-Lite
    input  wire [6:0]  tx_awaddr,
    input  wire        tx_awvalid,
    output wire        tx_awready,
    input  wire [31:0] tx_wdata,
    input  wire [3:0]  tx_wstrb,
    input  wire        tx_wvalid,
    output wire        tx_wready,
    output wire [1:0]  tx_bresp,
    output wire        tx_bvalid,
    input  wire        tx_bready,
    input  wire [6:0]  tx_araddr,
    input  wire        tx_arvalid,
    output wire        tx_arready,
    output wire [31:0] tx_rdata,
    output wire [1:0]  tx_rresp,
    output wire        tx_rvalid,
    input  wire        tx_rready,

    // TX DMA input
    output wire        tx_upack_rd_en,
    input  wire        tx_upack_rd_valid,
    input  wire [15:0] tx_upack_i,
    input  wire [15:0] tx_upack_q,

    // TX IFFT external model ports
    output wire        tx_fft_in_tvalid,
    output wire [31:0] tx_fft_in_tdata,
    output wire        tx_fft_in_tlast,
    input  wire        tx_fft_out_tvalid,
    input  wire [31:0] tx_fft_out_tdata,
    input  wire        tx_fft_out_tlast,

    // TX DAC output (exposed for inspection + looped into RX)
    output wire        dac_valid,
    output wire [15:0] dac_i,
    output wire [15:0] dac_q,

    // RX AXI-Lite
    input  wire [6:0]  rx_awaddr,
    input  wire        rx_awvalid,
    output wire        rx_awready,
    input  wire [31:0] rx_wdata,
    input  wire [3:0]  rx_wstrb,
    input  wire        rx_wvalid,
    output wire        rx_wready,
    output wire [1:0]  rx_bresp,
    output wire        rx_bvalid,
    input  wire        rx_bready,
    input  wire [6:0]  rx_araddr,
    input  wire        rx_arvalid,
    output wire        rx_arready,
    output wire [31:0] rx_rdata,
    output wire [1:0]  rx_rresp,
    output wire        rx_rvalid,
    input  wire        rx_rready,

    // RX attenuation shift (0=full 16-bit, 3=AD9363A 12-bit RMS~450 scale)
    input  wire [2:0]  rx_atten_shift,

    // RX FFT external model ports
    output wire        rx_fft_aresetn_out,
    output wire        rx_fft_in_tvalid,
    output wire [31:0] rx_fft_in_tdata,
    output wire        rx_fft_in_tlast,
    input  wire        rx_fft_out_tvalid,
    input  wire [31:0] rx_fft_out_tdata,
    input  wire        rx_fft_out_tlast,

    // RX DMA output
    output wire        rx_strobe_out,
    output wire [15:0] rx_re_out,
    output wire [15:0] rx_im_out
);

    /* verilator lint_off UNUSEDSIGNAL */
    wire tx_fft_aresetn, tx_cfg_tv, tx_s_fft_tr;
    wire [15:0] tx_cfg_td, tx_dac_i2, tx_dac_q2;
    wire rx_fft_aresetn, rx_cfg_tv, rx_s_fft_tr;
    wire [15:0] rx_cfg_td;
    /* verilator lint_on UNUSEDSIGNAL */

    dvbt_tx_axi #(.FFT_OUT_BITREV(1), .ENABLE_HW_FEC(1)) u_tx (
        .s_axi_aclk            (clk),
        .s_axi_aresetn         (rst_n),
        .s_axi_awaddr          (tx_awaddr),
        .s_axi_awvalid         (tx_awvalid),
        .s_axi_awready         (tx_awready),
        .s_axi_wdata           (tx_wdata),
        .s_axi_wstrb           (tx_wstrb),
        .s_axi_wvalid          (tx_wvalid),
        .s_axi_wready          (tx_wready),
        .s_axi_bresp           (tx_bresp),
        .s_axi_bvalid          (tx_bvalid),
        .s_axi_bready          (tx_bready),
        .s_axi_araddr          (tx_araddr),
        .s_axi_arvalid         (tx_arvalid),
        .s_axi_arready         (tx_arready),
        .s_axi_rdata           (tx_rdata),
        .s_axi_rresp           (tx_rresp),
        .s_axi_rvalid          (tx_rvalid),
        .s_axi_rready          (tx_rready),
        .iq_clk                (clk),
        .iq_rst_n              (rst_n),
        .upack_rd_en           (tx_upack_rd_en),
        .upack_rd_valid        (tx_upack_rd_valid),
        .upack_i_in            (tx_upack_i),
        .upack_q_in            (tx_upack_q),
        .upack_i2_in           (16'd0),
        .upack_q2_in           (16'd0),
        .dac_rd_req            (1'b1),
        .dac_valid_out         (dac_valid),
        .dac_i_out             (dac_i),
        .dac_q_out             (dac_q),
        .dac_i2_out            (tx_dac_i2),
        .dac_q2_out            (tx_dac_q2),
        .fft_aresetn           (tx_fft_aresetn),
        .m_axis_fft_cfg_tvalid (tx_cfg_tv),
        .m_axis_fft_cfg_tdata  (tx_cfg_td),
        .m_axis_fft_cfg_tready (1'b1),
        .m_axis_fft_tvalid     (tx_fft_in_tvalid),
        .m_axis_fft_tdata      (tx_fft_in_tdata),
        .m_axis_fft_tlast      (tx_fft_in_tlast),
        .m_axis_fft_tready     (1'b1),
        .s_axis_fft_tvalid     (tx_fft_out_tvalid),
        .s_axis_fft_tdata      (tx_fft_out_tdata),
        .s_axis_fft_tlast      (tx_fft_out_tlast),
        .s_axis_fft_tready     (tx_s_fft_tr)
    );

    assign rx_fft_aresetn_out = rx_fft_aresetn;
    wire signed [15:0] rx_in_i = $signed(dac_i) >>> rx_atten_shift;
    wire signed [15:0] rx_in_q = $signed(dac_q) >>> rx_atten_shift;

    dvbt_rx_axi #(.ENABLE_HW_FEC(1), .FFT_IN_BITREV(1)) u_rx (
        .s_axi_aclk            (clk),
        .s_axi_aresetn         (rst_n),
        .s_axi_awaddr          (rx_awaddr),
        .s_axi_awvalid         (rx_awvalid),
        .s_axi_awready         (rx_awready),
        .s_axi_wdata           (rx_wdata),
        .s_axi_wstrb           (rx_wstrb),
        .s_axi_wvalid          (rx_wvalid),
        .s_axi_wready          (rx_wready),
        .s_axi_bresp           (rx_bresp),
        .s_axi_bvalid          (rx_bvalid),
        .s_axi_bready          (rx_bready),
        .s_axi_araddr          (rx_araddr),
        .s_axi_arvalid         (rx_arvalid),
        .s_axi_arready         (rx_arready),
        .s_axi_rdata           (rx_rdata),
        .s_axi_rresp           (rx_rresp),
        .s_axi_rvalid          (rx_rvalid),
        .s_axi_rready          (rx_rready),
        .fec_clk_sim           (fec_clk),
        .iq_clk                (clk),
        .iq_rst_n              (rst_n),
        .strobe_in             (dac_valid),
        .re_in                 (rx_in_i),
        .im_in                 (rx_in_q),
        .re2_in                (16'd0),
        .im2_in                (16'd0),
        .strobe_out            (rx_strobe_out),
        .re_out                (rx_re_out),
        .im_out                (rx_im_out),
        .fft_aresetn           (rx_fft_aresetn),
        .m_axis_fft_cfg_tvalid (rx_cfg_tv),
        .m_axis_fft_cfg_tdata  (rx_cfg_td),
        .m_axis_fft_cfg_tready (1'b1),
        .m_axis_fft_tvalid     (rx_fft_in_tvalid),
        .m_axis_fft_tdata      (rx_fft_in_tdata),
        .m_axis_fft_tlast      (rx_fft_in_tlast),
        .m_axis_fft_tready     (1'b1),
        .s_axis_fft_tvalid     (rx_fft_out_tvalid),
        .s_axis_fft_tdata      (rx_fft_out_tdata),
        .s_axis_fft_tlast      (rx_fft_out_tlast),
        .s_axis_fft_tready     (rx_s_fft_tr)
    );

endmodule

`timescale 1ns / 1ps

// ============================================================================
// AXI4-Lite Wrapper for DVB-T 2K QPSK RX Core (Tezuka LibreSDR Integration)
// ============================================================================
// Matches Tezuka's inline RX accelerator slot (between mux_decim_{i,q} and
// cs12_8mux_chan0 / util_ad9361_adc_pack), with safe CDC between:
//   - s_axi_aclk (100 MHz Zynq FCLK_CLK0)
//   - iq_clk     (AD9361 divclk baseband sample clock, 6.857143 MHz)
//
// Clock-Domain Crossing (CDC):
//   - Control (s_axi_aclk -> iq_clk): Coalescing req/ack toggle handshake with
//     stable shadow registers (zero torn buses, zero dropped writes, zero stall).
//   - Status  (iq_clk -> s_axi_aclk): Free-running coherent snapshot handshake
//     (atomic multi-register telemetry capture with zero torn 32-bit reads).
//
// Register Map (4 KB window, e.g. 0x43C30000):
//   0x00 CTRL        (R/W): [0] enable (0=raw IQ bypass, 1=DVB-T RX)
//                           [2:1] gi_sel (00=1/32, 01=1/16, 10=1/8, 11=1/4)
//                           [3] soft_reset (1=hold DVB-T core in reset)
//                           [4] decim3_en (0=1x 6MHz, 1=3x Remez FIR 2MHz)
//                           [5] rx_chan2 (0=RX1: I0/Q0, 1=RX2: I1/Q1)
//                           [6] hw_fec_en (0=packed soft bits, 1=HW FEC 188B TS)
//                           [7] fec_rate_23 (0=Rate 1/2, 1=Rate 2/3)
//                           [8] fec_auto (1=auto-search Rate 1/2 <-> 2/3)
//                           [10:9] pilot_smooth: smoothing of the scattered-pilot channel
//                             estimate across frequency (00=off, 01=3, 10=5, 11=7 taps).
//                             Reset value 00 = the original single-symbol estimator.
//                             Software detects support by reading the bits back.
//   0x04 MAGIC       (RO) : 32'h44564254 ("DVBT")
//   0x08 STATUS      (RO) : [0] gi_locked, [1] eq_locked, [3:2] l_mod4,
//                           [8:4] agc_shift, [15:9] icfo_shift (signed 7-bit),
//                           [16] ts_locked, [17] active_fec_23,
//                           [19:18] active_punc_phase
//   0x0C CFO_INC     (RO) : signed 32-bit fractional CFO NCO phase increment
//   0x10 CORR_PEAK   (RO) : 32-bit GI correlation peak magnitude
//   0x14 SYM_COUNT   (RO) : 32-bit OFDM symbols emitted by gi_sync
//   0x18 DMA_WORDS   (RO) : 32-bit DMA words emitted (soft bits or 188B TS)
//   0x1C FFT_CFG     (R/W): [15:0] xfft s_axis_config_tdata (def 16'h0AAB)
//   0x20 CAP_VER     (RO) : 32'h00060007 (v6 RX: bit0=CDC, bit1=SP slip, bit2=HW FEC)
//   0x24 TS_OK_PKTS  (RO) : 32-bit HW RS-clean MPEG-TS packets emitted
//   0x28 TS_BAD_PKTS (RO) : 32-bit HW RS-uncorrectable packets dropped
//   0x2C TS_RS_FIXES (RO) : 32-bit HW RS byte errors corrected
// ============================================================================

module dvbt_rx_axi #(
    parameter integer C_S_AXI_ADDR_WIDTH = 8,
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer ENABLE_HW_FEC      = 1,
    parameter integer FFT_IN_BITREV      = 0,
    parameter integer ENABLE_T2_HWFEC    = 0,
    parameter integer ENABLE_DVBT_DEMOD  = 1
) (
    // AXI4-Lite Slave Interface (100 MHz FCLK_CLK0 domain)
    input  wire                          s_axi_aclk,
    input  wire                          s_axi_aresetn,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_awaddr,
    input  wire                          s_axi_awvalid,
    output reg                           s_axi_awready,
    input  wire [C_S_AXI_DATA_WIDTH-1:0] s_axi_wdata,
    input  wire [3:0]                    s_axi_wstrb,
    input  wire                          s_axi_wvalid,
    output reg                           s_axi_wready,
    output reg  [1:0]                    s_axi_bresp,
    output reg                           s_axi_bvalid,
    input  wire                          s_axi_bready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_araddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                          s_axi_arvalid,
    output reg                           s_axi_arready,
    output reg  [C_S_AXI_DATA_WIDTH-1:0] s_axi_rdata,
    output reg  [1:0]                    s_axi_rresp,
    output reg                           s_axi_rvalid,
    input  wire                          s_axi_rready,

`ifdef VERILATOR
    // HW FEC clock, driven by the bench (in hardware an MMCM makes it from s_axi_aclk)
    input  wire                          fec_clk_sim,
`endif

    // Baseband IQ Stream Interface (iq_clk = util_ad9361_divclk_clk_out)
    input  wire                          iq_clk,
    input  wire                          iq_rst_n,
    input  wire                          strobe_in,
    input  wire signed [15:0]            re_in,
    input  wire signed [15:0]            im_in,
    // Channel 2 (RX2) samples: util_ad9361_adc_fifo dout_data_2/3 (same strobe)
    input  wire signed [15:0]            re2_in,
    input  wire signed [15:0]            im2_in,
    output wire                          strobe_out,
    output wire [15:0]                   re_out,
    output wire [15:0]                   im_out,

    // Synchronized reset output for external Xilinx xfft_dvbt_2k IP
    output wire                          fft_aresetn,

    // External Xilinx xfft v9.1 2K IP Interface (iq_clk domain)
    output reg                           m_axis_fft_cfg_tvalid,
    output reg  [15:0]                   m_axis_fft_cfg_tdata,
    input  wire                          m_axis_fft_cfg_tready,

    output wire                          m_axis_fft_tvalid,
    output wire [31:0]                   m_axis_fft_tdata,
    output wire                          m_axis_fft_tlast,
    input  wire                          m_axis_fft_tready,

    input  wire                          s_axis_fft_tvalid,
    input  wire [31:0]                   s_axis_fft_tdata,
    input  wire                          s_axis_fft_tlast,
    output wire                          s_axis_fft_tready
);

    localparam [31:0] CORE_MAGIC = 32'h4456_4254; // "DVBT"
    localparam integer DVBT_DEMOD_EFF = (ENABLE_T2_HWFEC != 0 && ENABLE_HW_FEC == 0) ? 0 : ENABLE_DVBT_DEMOD;
    // bit7=Always-on DVB-T2 P1 detector (0x4C..0x50) + T2 2K RX FFT streamer (CTRL[19:16])
    // bit8 (0x100)=Dedicated 100% Hardware-FEC DVB-T2 RX pipeline (CTRL[20], 0x54..0x7C)
    // bit9 (0x200)=Hybrid Core v2 Combined 100% HW-FEC DVB-T + 100% HW-FEC DVB-T2 RX
    localparam [31:0] CAP_VER    = (ENABLE_T2_HWFEC != 0 && ENABLE_HW_FEC != 0) ? 32'h000B_03FF :
                                   ((ENABLE_T2_HWFEC != 0) ? 32'h000A_01FF :
                                   ((ENABLE_HW_FEC != 0)   ? 32'h0009_00FF : 32'h0009_009B));

    // ------------------------------------------------------------------------
    // HW FEC clock: 50 MHz from the 100 MHz AXI clock (instantiated whenever DVB-T HW FEC is enabled)
    // ------------------------------------------------------------------------
    wire fec_clk;
    wire fec_clk_ok;
`ifdef VERILATOR
    assign fec_clk    = fec_clk_sim;
    assign fec_clk_ok = 1'b1;
`else
    generate
        if (ENABLE_HW_FEC != 0) begin : gen_fec_mmcm
            wire fec_mmcm_fb;
            wire fec_mmcm_out;
            MMCME2_BASE #(
                .BANDWIDTH        ("OPTIMIZED"),
                .CLKIN1_PERIOD    (10.0),
                .DIVCLK_DIVIDE    (1),
                .CLKFBOUT_MULT_F  (10.0),
                .CLKOUT0_DIVIDE_F (20.0)
            ) u_fec_mmcm (
                .CLKIN1   (s_axi_aclk),
                .RST      (~s_axi_aresetn),
                .PWRDWN   (1'b0),
                .CLKFBIN  (fec_mmcm_fb),
                .CLKFBOUT (fec_mmcm_fb),
                .CLKOUT0  (fec_mmcm_out),
                .LOCKED   (fec_clk_ok)
            );
            BUFG u_fec_bufg (.I(fec_mmcm_out), .O(fec_clk));
        end else begin : gen_no_fec_mmcm
            assign fec_clk    = 1'b0;
            assign fec_clk_ok = 1'b0;
        end
    endgenerate
`endif

    // ------------------------------------------------------------------------
    // AXI4-Lite Control Registers (s_axi_aclk domain)
    // ------------------------------------------------------------------------
    reg        reg_enable;
    reg [1:0]  reg_gi_sel;
    reg        reg_soft_rst;
    reg        reg_decim3;
    reg        reg_chan2;
    reg [1:0]  reg_sp_smooth;
    reg        reg_hw_fec_en;
    reg        reg_fec_rate_23;
    reg        reg_fec_auto;
    reg [2:0]  reg_fec_code;
    reg [1:0]  reg_constel;
    reg        reg_t2_rx_en;
    reg [2:0]  reg_t2_gi_sel;
    reg        reg_t2_hw_fec_en;
    reg [1:0]  reg_nb_div;
    reg [1:0]  reg_ntsc_mode;
    reg [15:0] reg_fft_cfg;
    // Live 54-bin channel tilt & per-bin MER tap interface (s_axi_aclk domain)
    reg [7:0]  reg_ch_tap_addr;
    reg [31:0] w_ch_tap_rdata;
    // FPGA Analog NTSC RX DSP configuration registers (s_axi_aclk -> iq_clk CDC)
    reg [31:0] reg_ntsc_cfg;
    reg [31:0] reg_ntsc_vc_w0;
    reg [31:0] reg_ntsc_aud_w0;
    reg [31:0] reg_ntsc_trap1;
    reg [31:0] reg_ntsc_trap2;
    // Dedicated HW-FEC DVB-T2 RX configuration & telemetry (s_axi_aclk domain)
    reg [29:0] reg_t2_rx_cfg;
    reg [11:0] reg_t2_l1_addr;
    wire [15:0] w_t2_l1_data;
    wire [15:0] w_t2_l1_seq;
    wire [31:0] w_t2_mer_err;
    wire [15:0] w_t2_mer_cnt;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] w_t2_plp_drops;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [31:0] w_t2_ldpc_ok;
    wire [31:0] w_t2_ldpc_fail;
    wire [7:0]  w_t2_ldpc_iters;
    wire [31:0] w_t2_bch_ok;
    wire [31:0] w_t2_bch_fail;
    wire [31:0] w_t2_bch_fix;
    wire [31:0] w_t2_ts_pkts;
    wire        w_t2_ch_tap_we;
    wire [7:0]  w_t2_ch_tap_addr;
    wire [31:0] w_t2_ch_tap_wdata;
    wire [15:0] w_t2_ch_tap_seq;

    // CDC Control Shadow Registers (s_axi_aclk -> iq_clk req/ack handshake)
    reg [24:0] cdc_ctrl_shadow;
    reg [15:0] cdc_fft_shadow;
    reg [31:0] cdc_ntsc_cfg_shadow;
    reg [31:0] cdc_ntsc_vc_shadow;
    reg [31:0] cdc_ntsc_aud_shadow;
    reg [31:0] cdc_ntsc_t1_shadow;
    reg [31:0] cdc_ntsc_t2_shadow;
    reg        cdc_fft_pulse_shadow;
    reg        cdc_ctrl_req_tog;
    reg        cdc_ctrl_dirty;
    reg        cdc_fft_dirty;
    (* ASYNC_REG = "TRUE" *) reg cdc_ctrl_ack_s1;
    (* ASYNC_REG = "TRUE" *) reg cdc_ctrl_ack_s2;

    // CDC Telemetry Snapshot Registers (iq_clk -> s_axi_aclk coherent handshake)
    reg        cdc_snap_req_axi;
    (* ASYNC_REG = "TRUE" *) reg cdc_snap_ack_s1;
    (* ASYNC_REG = "TRUE" *) reg cdc_snap_ack_s2;
    reg [26:0] axi_stat_snap;
    reg [31:0] axi_cfo_snap;
    reg [31:0] axi_peak_snap;
    reg [31:0] axi_sym_snap;
    reg [31:0] axi_dma_snap;
    reg [31:0] axi_ts_ok_snap;
    reg [31:0] axi_ts_bad_snap;
    reg [31:0] axi_ts_fix_snap;
    reg [31:0] axi_mer_zz_snap;
    reg [31:0] axi_mer_zh_snap;
    reg [31:0] axi_mer_hh_snap;
    reg [15:0] axi_mer_cnt_snap;
    reg [67:0] axi_tps_bits_snap;
    reg [6:0]  axi_tps_weak_snap;
    reg [15:0] axi_tps_cnt_snap;
    reg [31:0] axi_t2_p1_stat_snap;
    reg [31:0] axi_t2_p1_cfo_snap;
    reg [15:0] axi_ch_tap_seq_snap;
    reg [12:0] axi_ntsc_stat_snap; // {iq_peak[11:0], vc_locked}

    // Signals driven from iq_clk domain (declared here for forward visibility)
    reg        cdc_ctrl_ack_iq;
    reg        cdc_snap_ack_iq;
    reg [26:0] cdc_snap_stat_iq;
    reg [31:0] cdc_snap_cfo_iq;
    reg [31:0] cdc_snap_peak_iq;
    reg [31:0] cdc_snap_sym_iq;
    reg [31:0] cdc_snap_dma_iq;
    reg [31:0] cdc_snap_ts_ok_iq;
    reg [31:0] cdc_snap_ts_bad_iq;
    reg [31:0] cdc_snap_ts_fix_iq;
    reg [31:0] cdc_snap_mer_zz_iq;
    reg [31:0] cdc_snap_mer_zh_iq;
    reg [31:0] cdc_snap_mer_hh_iq;
    reg [15:0] cdc_snap_mer_cnt_iq;
    reg [67:0] cdc_snap_tps_bits_iq;
    reg [6:0]  cdc_snap_tps_weak_iq;
    reg [15:0] cdc_snap_tps_cnt_iq;
    reg [31:0] cdc_snap_t2_p1_stat_iq;
    reg [31:0] cdc_snap_t2_p1_cfo_iq;
    reg [15:0] cdc_snap_ch_tap_seq_iq;
    reg [12:0] cdc_snap_ntsc_stat_iq;

    // 1-word FWFT prefetch from NTSC 16 kHz hardware audio async FIFO (s_axi_aclk domain)
    reg        ntsc_aud_v;
    reg        ntsc_aud_pend;
    reg [31:0] ntsc_aud_word_axi;
    wire       ntsc_aud_fifo_empty;
    wire [31:0] ntsc_aud_fifo_rdata;

    reg        aw_hold;
    reg [C_S_AXI_ADDR_WIDTH-1:0] aw_addr_hold;
    reg        w_hold;
    reg [31:0] w_data_hold;
    reg [3:0]  w_strb_hold;

    wire do_write = (aw_hold || (s_axi_awvalid && s_axi_awready)) &&
                    (w_hold  || (s_axi_wvalid  && s_axi_wready));
    /* verilator lint_off UNUSEDSIGNAL */
    wire [C_S_AXI_ADDR_WIDTH-1:0] wr_addr_eff = aw_hold ? aw_addr_hold : s_axi_awaddr;
    wire [31:0]                   wr_data_eff = w_hold  ? w_data_hold  : s_axi_wdata;
    wire [3:0]                    wr_strb_eff = w_hold  ? w_strb_hold  : s_axi_wstrb;
    /* verilator lint_on UNUSEDSIGNAL */

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready        <= 1'b1;
            s_axi_wready         <= 1'b1;
            s_axi_bvalid         <= 1'b0;
            s_axi_bresp          <= 2'b00;
            s_axi_arready        <= 1'b1;
            s_axi_rvalid         <= 1'b0;
            s_axi_rresp          <= 2'b00;
            s_axi_rdata          <= 32'd0;
            aw_hold              <= 1'b0;
            aw_addr_hold         <= {C_S_AXI_ADDR_WIDTH{1'b0}};
            w_hold               <= 1'b0;
            w_data_hold          <= 32'd0;
            w_strb_hold          <= 4'd0;
            reg_enable           <= 1'b0;       // Boot in raw IQ bypass!
            reg_gi_sel           <= 2'b00;      // Default GI = 1/32
            reg_soft_rst         <= 1'b0;
            reg_decim3           <= 1'b0;       // Default 1x (6 MHz)
            reg_chan2            <= 1'b0;       // Default RX1
            reg_sp_smooth        <= 2'b00;      // Default: no pilot smoothing
            reg_hw_fec_en        <= 1'b0;       // Default legacy soft-bit mode
            reg_fec_rate_23      <= 1'b0;       // Default Rate 1/2
            reg_fec_auto         <= 1'b0;       // Default manual rate
            reg_fec_code         <= 3'd0;       // Default: rate from [7]
            reg_constel          <= 2'd0;       // Default QPSK
            reg_t2_rx_en         <= 1'b0;       // Default DVB-T RX (1 = DVB-T2 2K FFT streamer)
            reg_t2_gi_sel        <= 3'd0;       // Default T2 GI 1/32
            reg_t2_hw_fec_en     <= 1'b0;
            reg_nb_div           <= 2'd0;       // Default 1x (narrowband HB bypassed)
            reg_ntsc_mode        <= 2'd0;       // Default DVB-T/T2 (1=AM-VSB HW, 2=FM-ATV HW)
            reg_fft_cfg          <= 16'h0AAB;   // FWD=1, SCALE_SCH=12'h555 (/64)
            reg_ch_tap_addr      <= 8'd0;
            reg_ntsc_cfg         <= 32'h3B68_3C06; // Default: fm_a0=15208 (6.0M@14.4M), decim=60, fm_notch=1, aud_en=1
            reg_ntsc_vc_w0       <= 32'hD800_0000; // -1.50 MHz @ 9.6 MSPS
            reg_ntsc_aud_w0      <= 32'h5000_0000; // +3.00 MHz @ 9.6 MSPS (4.5 MHz AM-VSB sound)
            reg_ntsc_trap1       <= 32'h3B58_E6E4; // e^(j*2*pi*2.98M/9.6M) Q14
            reg_ntsc_trap2       <= 32'h3AE4_E57C; // e^(j*2*pi*3.02M/9.6M) Q14
            reg_t2_rx_cfg        <= 30'd0;
            reg_t2_l1_addr       <= 12'd0;

            cdc_ctrl_shadow      <= 25'd0;
            cdc_fft_shadow       <= 16'h0AAB;
            cdc_ntsc_cfg_shadow  <= 32'h3B68_3C06;
            cdc_ntsc_vc_shadow   <= 32'hD800_0000;
            cdc_ntsc_aud_shadow  <= 32'h5000_0000;
            cdc_ntsc_t1_shadow   <= 32'h3B58_E6E4;
            cdc_ntsc_t2_shadow   <= 32'h3AE4_E57C;
            cdc_fft_pulse_shadow <= 1'b0;
            cdc_ctrl_req_tog     <= 1'b0;
            cdc_ctrl_dirty       <= 1'b0;
            cdc_fft_dirty        <= 1'b0;
            cdc_ctrl_ack_s1      <= 1'b0;
            cdc_ctrl_ack_s2      <= 1'b0;

            cdc_snap_req_axi     <= 1'b1;       // Start free-running telemetry snapshots
            cdc_snap_ack_s1      <= 1'b0;
            cdc_snap_ack_s2      <= 1'b0;
            axi_stat_snap        <= 27'd0;
            axi_cfo_snap         <= 32'd0;
            axi_peak_snap        <= 32'd0;
            axi_sym_snap         <= 32'd0;
            axi_dma_snap         <= 32'd0;
            axi_ts_ok_snap       <= 32'd0;
            axi_ts_bad_snap      <= 32'd0;
            axi_ts_fix_snap      <= 32'd0;
            axi_mer_zz_snap      <= 32'd0;
            axi_mer_zh_snap      <= 32'd0;
            axi_mer_hh_snap      <= 32'd0;
            axi_mer_cnt_snap     <= 16'd0;
            axi_tps_bits_snap    <= 68'd0;
            axi_tps_weak_snap    <= 7'd0;
            axi_tps_cnt_snap     <= 16'd0;
            axi_t2_p1_stat_snap  <= 32'd0;
            axi_t2_p1_cfo_snap   <= 32'd0;
            axi_ch_tap_seq_snap  <= 16'd0;
            axi_ntsc_stat_snap   <= 13'd0;
        end else begin
            // 2-FF sync handshake acks from iq_clk
            cdc_ctrl_ack_s1 <= cdc_ctrl_ack_iq;
            cdc_ctrl_ack_s2 <= cdc_ctrl_ack_s1;
            cdc_snap_ack_s1 <= cdc_snap_ack_iq;
            cdc_snap_ack_s2 <= cdc_snap_ack_s1;

            // Launch coalesced control shadow transfer when previous req has been acked
            if ((cdc_ctrl_req_tog == cdc_ctrl_ack_s2) && cdc_ctrl_dirty) begin
                cdc_ctrl_shadow      <= {reg_ntsc_mode, reg_nb_div, reg_t2_hw_fec_en, reg_t2_gi_sel, reg_t2_rx_en, reg_constel, reg_fec_code, reg_sp_smooth, reg_fec_auto, reg_fec_rate_23, reg_hw_fec_en,
                                         reg_chan2, reg_decim3, reg_soft_rst, reg_gi_sel, reg_enable};
                cdc_fft_shadow       <= reg_fft_cfg;
                cdc_ntsc_cfg_shadow  <= reg_ntsc_cfg;
                cdc_ntsc_vc_shadow   <= reg_ntsc_vc_w0;
                cdc_ntsc_aud_shadow  <= reg_ntsc_aud_w0;
                cdc_ntsc_t1_shadow   <= reg_ntsc_trap1;
                cdc_ntsc_t2_shadow   <= reg_ntsc_trap2;
                cdc_fft_pulse_shadow <= cdc_fft_dirty;
                cdc_ctrl_req_tog     <= ~cdc_ctrl_req_tog;
                cdc_ctrl_dirty       <= 1'b0;
                cdc_fft_dirty        <= 1'b0;
            end

            // Atomically copy completed coherent telemetry snapshot from iq_clk and trigger next
            if (cdc_snap_ack_s2 == cdc_snap_req_axi) begin
                axi_stat_snap    <= cdc_snap_stat_iq;
                axi_cfo_snap     <= cdc_snap_cfo_iq;
                axi_peak_snap    <= cdc_snap_peak_iq;
                axi_sym_snap     <= cdc_snap_sym_iq;
                axi_dma_snap     <= cdc_snap_dma_iq;
                axi_ts_ok_snap   <= cdc_snap_ts_ok_iq;
                axi_ts_bad_snap  <= cdc_snap_ts_bad_iq;
                axi_ts_fix_snap  <= cdc_snap_ts_fix_iq;
                axi_mer_zz_snap  <= cdc_snap_mer_zz_iq;
                axi_mer_zh_snap  <= cdc_snap_mer_zh_iq;
                axi_mer_hh_snap  <= cdc_snap_mer_hh_iq;
                axi_mer_cnt_snap <= cdc_snap_mer_cnt_iq;
                axi_tps_bits_snap   <= cdc_snap_tps_bits_iq;
                axi_tps_weak_snap   <= cdc_snap_tps_weak_iq;
                axi_tps_cnt_snap    <= cdc_snap_tps_cnt_iq;
                axi_t2_p1_stat_snap <= cdc_snap_t2_p1_stat_iq;
                axi_t2_p1_cfo_snap  <= cdc_snap_t2_p1_cfo_iq;
                axi_ch_tap_seq_snap <= cdc_snap_ch_tap_seq_iq;
                axi_ntsc_stat_snap  <= cdc_snap_ntsc_stat_iq;
                cdc_snap_req_axi    <= ~cdc_snap_req_axi;
            end

            // Capture AW/W channels independently
            if (s_axi_awvalid && s_axi_awready) begin
                aw_addr_hold  <= s_axi_awaddr;
                aw_hold       <= 1'b1;
                s_axi_awready <= 1'b0;
            end
            if (s_axi_wvalid && s_axi_wready) begin
                w_data_hold  <= s_axi_wdata;
                w_strb_hold  <= s_axi_wstrb;
                w_hold       <= 1'b1;
                s_axi_wready <= 1'b0;
            end

            // Execute write once both AW and W are received and B channel is clear
            if (do_write && !s_axi_bvalid) begin
                aw_hold       <= 1'b0;
                w_hold        <= 1'b0;
                s_axi_bvalid  <= 1'b1;
                s_axi_bresp   <= 2'b00;
                case (wr_addr_eff[7:2])
                    6'h00: begin
                        if (wr_strb_eff[0]) begin
                            reg_enable      <= wr_data_eff[0];
                            reg_gi_sel      <= wr_data_eff[2:1];
                            reg_soft_rst    <= wr_data_eff[3];
                            reg_decim3      <= wr_data_eff[4];
                            reg_chan2       <= wr_data_eff[5];
                            reg_hw_fec_en   <= (ENABLE_HW_FEC != 0) ? wr_data_eff[6] : 1'b0;
                            reg_fec_rate_23 <= (ENABLE_HW_FEC != 0) ? wr_data_eff[7] : 1'b0;
                            cdc_ctrl_dirty  <= 1'b1;
                            cdc_fft_dirty   <= 1'b1;
                        end
                        if (wr_strb_eff[1]) begin
                            reg_fec_auto    <= (ENABLE_HW_FEC != 0) ? wr_data_eff[8] : 1'b0;
                            reg_sp_smooth   <= wr_data_eff[10:9];
                            reg_fec_code    <= (ENABLE_HW_FEC != 0) ? wr_data_eff[13:11] : 3'd0;
                            reg_constel     <= (ENABLE_HW_FEC != 0) ? wr_data_eff[15:14] : 2'd0;
                            cdc_ctrl_dirty  <= 1'b1;
                        end
                        if (wr_strb_eff[2]) begin
                            reg_t2_rx_en     <= wr_data_eff[16];
                            reg_t2_gi_sel    <= wr_data_eff[19:17];
                            reg_t2_hw_fec_en <= (ENABLE_T2_HWFEC != 0) ? wr_data_eff[20] : 1'b0;
                            reg_nb_div       <= wr_data_eff[22:21];
                            reg_ntsc_mode[0] <= wr_data_eff[23];
                            cdc_ctrl_dirty   <= 1'b1;
                        end
                        if (wr_strb_eff[3]) begin
                            reg_ntsc_mode[1] <= wr_data_eff[24];
                            cdc_ctrl_dirty   <= 1'b1;
                        end
                    end
                    6'h07: begin
                        if (wr_strb_eff[0]) reg_fft_cfg[7:0]  <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_fft_cfg[15:8] <= wr_data_eff[15:8];
                        if (wr_strb_eff[0] || wr_strb_eff[1]) begin
                            cdc_ctrl_dirty <= 1'b1;
                            cdc_fft_dirty  <= 1'b1;
                        end
                    end
                    6'h15: begin // 0x54 T2_RX_CFG
                        if (wr_strb_eff[0]) reg_t2_rx_cfg[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_t2_rx_cfg[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_t2_rx_cfg[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_t2_rx_cfg[29:24] <= wr_data_eff[29:24];
                    end
                    6'h16: begin // 0x58 T2_RX_L1_ADDR
                        if (wr_strb_eff[0]) reg_t2_l1_addr[7:0]  <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_t2_l1_addr[11:8] <= wr_data_eff[11:8];
                    end
                    6'h20: begin // 0x80 RX_CH_TAP_ADDR: [7:0] = {bin[5:0], word_sel[1:0]}
                        if (wr_strb_eff[0]) reg_ch_tap_addr <= wr_data_eff[7:0];
                    end
                    6'h23: begin // 0x8C RX_NTSC_CFG
                        if (wr_strb_eff[0]) reg_ntsc_cfg[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_ntsc_cfg[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_ntsc_cfg[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_ntsc_cfg[31:24] <= wr_data_eff[31:24];
                        if (|wr_strb_eff)   cdc_ctrl_dirty      <= 1'b1;
                    end
                    6'h24: begin // 0x90 RX_NTSC_VC_W0
                        if (wr_strb_eff[0]) reg_ntsc_vc_w0[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_ntsc_vc_w0[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_ntsc_vc_w0[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_ntsc_vc_w0[31:24] <= wr_data_eff[31:24];
                        if (|wr_strb_eff)   cdc_ctrl_dirty        <= 1'b1;
                    end
                    6'h25: begin // 0x94 RX_NTSC_AUD_W0
                        if (wr_strb_eff[0]) reg_ntsc_aud_w0[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_ntsc_aud_w0[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_ntsc_aud_w0[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_ntsc_aud_w0[31:24] <= wr_data_eff[31:24];
                        if (|wr_strb_eff)   cdc_ctrl_dirty         <= 1'b1;
                    end
                    6'h26: begin // 0x98 RX_NTSC_TRAP1
                        if (wr_strb_eff[0]) reg_ntsc_trap1[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_ntsc_trap1[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_ntsc_trap1[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_ntsc_trap1[31:24] <= wr_data_eff[31:24];
                        if (|wr_strb_eff)   cdc_ctrl_dirty        <= 1'b1;
                    end
                    6'h27: begin // 0x9C RX_NTSC_TRAP2
                        if (wr_strb_eff[0]) reg_ntsc_trap2[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_ntsc_trap2[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_ntsc_trap2[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_ntsc_trap2[31:24] <= wr_data_eff[31:24];
                        if (|wr_strb_eff)   cdc_ctrl_dirty        <= 1'b1;
                    end
                    default: ;
                endcase
            end

            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid  <= 1'b0;
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
            end

            // Read channel
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rvalid  <= 1'b1;
                s_axi_rresp   <= 2'b00;
                case (s_axi_araddr[7:2])
                    6'h00: s_axi_rdata <= {7'd0, reg_ntsc_mode, reg_nb_div, reg_t2_hw_fec_en, reg_t2_gi_sel, reg_t2_rx_en, reg_constel, reg_fec_code, reg_sp_smooth, reg_fec_auto, reg_fec_rate_23,
                                          reg_hw_fec_en, reg_chan2, reg_decim3, reg_soft_rst, reg_gi_sel, reg_enable};
                    6'h01: s_axi_rdata <= CORE_MAGIC;
                    6'h02: s_axi_rdata <= {5'd0, axi_stat_snap};
                    6'h03: s_axi_rdata <= axi_cfo_snap;
                    6'h04: s_axi_rdata <= axi_peak_snap;
                    6'h05: s_axi_rdata <= axi_sym_snap;
                    6'h06: s_axi_rdata <= axi_dma_snap;
                    6'h07: s_axi_rdata <= {16'd0, reg_fft_cfg};
                    6'h08: s_axi_rdata <= CAP_VER;
                    6'h09: s_axi_rdata <= axi_ts_ok_snap;
                    6'h0A: s_axi_rdata <= axi_ts_bad_snap;
                    6'h0B: s_axi_rdata <= axi_ts_fix_snap;
                    6'h0C: s_axi_rdata <= axi_mer_zz_snap;
                    6'h0D: s_axi_rdata <= axi_mer_zh_snap;
                    6'h0E: s_axi_rdata <= axi_mer_hh_snap;
                    6'h0F: s_axi_rdata <= {16'd0, axi_mer_cnt_snap};
                    6'h10: s_axi_rdata <= axi_tps_bits_snap[31:0];
                    6'h11: s_axi_rdata <= axi_tps_bits_snap[63:32];
                    6'h12: s_axi_rdata <= {axi_tps_cnt_snap, 5'd0, axi_tps_weak_snap, axi_tps_bits_snap[67:64]};
                    6'h13: s_axi_rdata <= axi_t2_p1_stat_snap; // 0x4C T2_P1_STATUS
                    6'h14: s_axi_rdata <= axi_t2_p1_cfo_snap;  // 0x50 T2_P1_CFO
                    6'h15: s_axi_rdata <= {2'd0, reg_t2_rx_cfg}; // 0x54 T2_RX_CFG
                    6'h16: s_axi_rdata <= {20'd0, reg_t2_l1_addr}; // 0x58 T2_RX_L1_ADDR
                    6'h17: s_axi_rdata <= {w_t2_l1_seq, w_t2_l1_data}; // 0x5C T2_RX_L1_DATA
                    6'h18: s_axi_rdata <= w_t2_mer_err;        // 0x60 T2_RX_MER_ERR
                    6'h19: s_axi_rdata <= {w_t2_plp_drops[7:0], w_t2_ldpc_iters, w_t2_mer_cnt}; // 0x64 T2_RX_STATUS
                    6'h1A: s_axi_rdata <= w_t2_ldpc_ok;        // 0x68 T2_RX_LDPC_OK
                    6'h1B: s_axi_rdata <= w_t2_ldpc_fail;      // 0x6C T2_RX_LDPC_FAIL
                    6'h1C: s_axi_rdata <= w_t2_bch_ok;         // 0x70 T2_RX_BCH_OK
                    6'h1D: s_axi_rdata <= w_t2_bch_fail;       // 0x74 T2_RX_BCH_FAIL
                    6'h1E: s_axi_rdata <= w_t2_bch_fix;        // 0x78 T2_RX_BCH_FIX
                    6'h1F: s_axi_rdata <= w_t2_ts_pkts;        // 0x7C T2_RX_TS_PKTS
                    6'h20: s_axi_rdata <= {24'd0, reg_ch_tap_addr}; // 0x80 RX_CH_TAP_ADDR
                    6'h21: s_axi_rdata <= w_ch_tap_rdata;      // 0x84 RX_CH_TAP_DATA
                    6'h22: s_axi_rdata <= {8'd0, 7'd54, (reg_t2_rx_en && reg_t2_hw_fec_en), (reg_t2_rx_en && reg_t2_hw_fec_en) ? w_t2_ch_tap_seq : axi_ch_tap_seq_snap}; // 0x88 RX_CH_TAP_META
                    6'h23: s_axi_rdata <= reg_ntsc_cfg;        // 0x8C RX_NTSC_CFG
                    6'h24: s_axi_rdata <= reg_ntsc_vc_w0;      // 0x90 RX_NTSC_VC_W0
                    6'h25: s_axi_rdata <= reg_ntsc_aud_w0;     // 0x94 RX_NTSC_AUD_W0
                    6'h26: s_axi_rdata <= reg_ntsc_trap1;      // 0x98 RX_NTSC_TRAP1
                    6'h27: s_axi_rdata <= reg_ntsc_trap2;      // 0x9C RX_NTSC_TRAP2
                    6'h28: s_axi_rdata <= {axi_ntsc_stat_snap[12:1], 3'd0, axi_ntsc_stat_snap[0], 15'd0, ntsc_aud_v}; // 0xA0 RX_NTSC_AUD_STAT
                    6'h29: s_axi_rdata <= ntsc_aud_v ? ntsc_aud_word_axi : 32'd0; // 0xA4 RX_NTSC_AUD_DATA (auto-pops via ntsc_aud_pop_now)
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid  <= 1'b0;
                s_axi_arready <= 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // CDC: Control Receive (iq_clk domain) & Coherent Snapshot Capture
    // ------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg cdc_ctrl_req_iq1;
    (* ASYNC_REG = "TRUE" *) reg cdc_ctrl_req_iq2;
    (* ASYNC_REG = "TRUE" *) reg cdc_snap_req_iq1;
    (* ASYNC_REG = "TRUE" *) reg cdc_snap_req_iq2;

    reg [24:0] iq_ctrl;
    reg [15:0] iq_fft_cfg;
    reg [31:0] iq_ntsc_cfg;
    reg [31:0] iq_ntsc_vc_w0;
    reg [31:0] iq_ntsc_aud_w0;
    reg [31:0] iq_ntsc_trap1;
    reg [31:0] iq_ntsc_trap2;

    wire       iq_enable        = iq_ctrl[0];
    wire [1:0] iq_gi_sel        = iq_ctrl[2:1];
    wire       iq_soft_rst      = iq_ctrl[3];
    wire       iq_decim3        = iq_ctrl[4];
    wire       iq_chan2         = iq_ctrl[5];
    wire       iq_hw_fec_en     = iq_ctrl[6];
    wire       iq_fec_rate_23   = iq_ctrl[7];
    wire       iq_fec_auto      = iq_ctrl[8];
    wire [1:0] iq_sp_smooth     = iq_ctrl[10:9];
    wire [1:0] iq_constel       = iq_ctrl[15:14];
    wire [2:0] iq_fec_code      = (iq_ctrl[13:11] != 3'd0) ? iq_ctrl[13:11] : {2'b00, iq_fec_rate_23};
    wire       iq_t2_rx_en      = iq_ctrl[16];
    wire [2:0] iq_t2_gi_sel     = iq_ctrl[19:17];
    wire       iq_t2_hw_fec_en  = iq_ctrl[20];
    wire [1:0] iq_nb_div        = iq_ctrl[22:21];
    wire [1:0] iq_ntsc_mode     = iq_ctrl[24:23];

    // Cleanly pulse xfft aresetn for 4 iq_clk cycles whenever switching between DVB-T and DVB-T2
    // so partial symbols from gi_sync or t2f never shift xfft's 2048-sample frame boundary.
    reg       iq_t2_rx_en_d;
    reg [2:0] fft_mode_rst_cnt;
    always @(posedge iq_clk) begin
        if (!iq_rst_n) begin
            iq_t2_rx_en_d    <= 1'b0;
            fft_mode_rst_cnt <= 3'd0;
        end else begin
            iq_t2_rx_en_d <= iq_t2_rx_en;
            if (iq_t2_rx_en != iq_t2_rx_en_d)
                fft_mode_rst_cnt <= 3'd4;
            else if (fft_mode_rst_cnt != 3'd0)
                fft_mode_rst_cnt <= fft_mode_rst_cnt - 3'd1;
        end
    end

    assign fft_aresetn = iq_rst_n && iq_enable && !iq_soft_rst && (iq_ntsc_mode == 2'd0) && (fft_mode_rst_cnt == 3'd0);

    // ------------------------------------------------------------------------
    // DVB-T 2K QPSK RX Core Instantiation (iq_clk domain)
    // ------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_fft_tready = m_axis_fft_tready;
    /* verilator lint_on UNUSEDSIGNAL */
    assign s_axis_fft_tready = 1'b1; // pilot_eq accepts FFT bins at 100% line rate

    wire        w_gi_locked;
    wire        w_eq_locked;
    wire signed [31:0] w_cfo_inc;
    wire signed [6:0]  w_icfo_shift;
    wire [1:0]  w_l_mod4;
    wire [4:0]  w_agc_shift;
    wire [31:0] w_corr_peak;
    wire [31:0] w_sym_count;
    wire        w_ts_locked;
    wire [2:0]  w_active_fec_code;
    wire [2:0]  w_active_punc_phase;
    wire        w_fec_overflow;
    wire [31:0] w_ts_ok_pkts;
    wire [31:0] w_ts_bad_pkts;
    wire [31:0] w_ts_rs_fixes;
    wire [31:0] w_mer_zz;
    wire [31:0] w_mer_zh;
    wire [31:0] w_mer_hh;
    wire [15:0] w_mer_cnt;
    wire [67:0] w_tps_bits;
    wire [6:0]  w_tps_weak;
    wire [15:0] w_tps_cnt;
    wire        w_t2_p1_det;
    wire [14:0] w_t2_p1_norm;
    wire [15:0] w_t2_p1_cnt;
    wire [31:0] w_t2_p1_cfo;
    wire        w_dvbt_ch_tap_we;
    wire [7:0]  w_dvbt_ch_tap_addr;
    wire [31:0] w_dvbt_ch_tap_wdata;
    wire [15:0] w_dvbt_ch_tap_seq;
    wire        w_ntsc_aud_valid;
    wire [31:0] w_ntsc_aud_word;
    wire        w_ntsc_vc_locked;
    wire [11:0] w_ntsc_iq_peak;

    // ------------------------------------------------------------------------
    // Shared 256 x 32-bit True Dual-Port Channel Tilt / Per-Bin MER Tap BRAM
    //   Port A (iq_clk):      DVB-T pilot_eq writes 4 words/bin ({hpwr,zz,zh,hh})
    //   Port B (s_axi_aclk):  DVB-T2 demod writes |H|^2 OR AXI-Lite reads bin word
    //   Uses exactly 1x RAMB18E1 (0.5 RAMB36), 0 LUTs!
    // ------------------------------------------------------------------------
    /* verilator lint_off MULTIDRIVEN */
    (* ram_style = "block" *) reg [31:0] ch_tap_ram [0:255];
    /* verilator lint_on MULTIDRIVEN */
    integer cti;
    initial begin
        for (cti = 0; cti < 256; cti = cti + 1) ch_tap_ram[cti] = 32'd0;
    end
    wire [7:0] ch_tap_b_addr = w_t2_ch_tap_we ? w_t2_ch_tap_addr : reg_ch_tap_addr;
    always @(posedge iq_clk) begin
        if (w_dvbt_ch_tap_we)
            ch_tap_ram[w_dvbt_ch_tap_addr] <= w_dvbt_ch_tap_wdata;
    end
    always @(posedge s_axi_aclk) begin
        if (w_t2_ch_tap_we)
            ch_tap_ram[ch_tap_b_addr] <= w_t2_ch_tap_wdata;
        else
            w_ch_tap_rdata <= ch_tap_ram[ch_tap_b_addr];
    end

    // ------------------------------------------------------------------------
    // FPGA Analog NTSC 16 kHz Hardware Audio Async FIFO (512 x 32 = 1024 PCM = 64 ms)
    //   Uses 1x RAMB18E1 (0.5 RAMB36)
    // ------------------------------------------------------------------------
    wire iq_ntsc_en  = iq_rst_n && iq_enable && !iq_soft_rst && (iq_ntsc_mode != 2'd0);
    wire axi_ntsc_en = s_axi_aresetn && reg_enable && !reg_soft_rst && (reg_ntsc_mode != 2'd0);
    /* verilator lint_off UNUSEDSIGNAL */
    wire ntsc_aud_fifo_full;
    /* verilator lint_on UNUSEDSIGNAL */
    wire ntsc_aud_pop_now = s_axi_arvalid && s_axi_arready && (s_axi_araddr[7:2] == 6'h29) && ntsc_aud_v;
    wire ntsc_aud_r_en    = axi_ntsc_en && !ntsc_aud_fifo_empty && (!ntsc_aud_v || ntsc_aud_pop_now) && !ntsc_aud_pend;

    always @(posedge s_axi_aclk) begin
        if (!axi_ntsc_en) begin
            ntsc_aud_pend     <= 1'b0;
            ntsc_aud_v        <= 1'b0;
            ntsc_aud_word_axi <= 32'd0;
        end else begin
            ntsc_aud_pend <= ntsc_aud_r_en;
            if (ntsc_aud_pend) begin
                ntsc_aud_word_axi <= ntsc_aud_fifo_rdata;
                ntsc_aud_v        <= 1'b1;
            end else if (ntsc_aud_pop_now) begin
                ntsc_aud_v <= 1'b0;
            end
        end
    end

    dvbt_async_fifo #(
        .W         (32),
        .AW        (9),
        .BLOCK_RAM (1)
    ) u_ntsc_aud_fifo (
        .wclk    (iq_clk),
        .wrst_n  (iq_ntsc_en),
        .w_en    (iq_ntsc_en && w_ntsc_aud_valid && !ntsc_aud_fifo_full),
        .w_data  (w_ntsc_aud_word),
        .w_full  (ntsc_aud_fifo_full),
        .rclk    (s_axi_aclk),
        .rrst_n  (axi_ntsc_en),
        .r_en    (ntsc_aud_r_en),
        .r_data  (ntsc_aud_fifo_rdata),
        .r_empty (ntsc_aud_fifo_empty)
    );

    // RF channel select (RX1 / RX2): only the demodulator input switches; the
    // disabled bypass always forwards RX1 exactly as stock.
    wire               sel2       = iq_enable && iq_chan2;
    wire signed [15:0] core_re_in = sel2 ? re2_in : re_in;
    wire signed [15:0] core_im_in = sel2 ? im2_in : im_in;

    wire        core_out_valid;
    wire [15:0] core_out_i;
    wire [15:0] core_out_q;

    dvbt_rx_core #(
        .ENABLE_HW_FEC     (ENABLE_HW_FEC),
        .FFT_IN_BITREV     (FFT_IN_BITREV),
        .ENABLE_DVBT_DEMOD (DVBT_DEMOD_EFF),
        .SYMD_LLR_BITS     ((ENABLE_HW_FEC != 0 && ENABLE_T2_HWFEC != 0) ? 4 : 8)
    ) u_dvbt_rx_core (
        .clk               (iq_clk),
        .rst_n             (iq_rst_n && !iq_soft_rst),
        .fec_clk           (fec_clk),
        .fec_clk_ok        (fec_clk_ok),
        .enable            (iq_enable),
        .gi_sel            (iq_gi_sel),
        .decim3_en         (iq_decim3),
        .nb_div            (iq_nb_div),
        .sp_smooth         (iq_sp_smooth),
        .hw_fec_en         (iq_hw_fec_en),
        .fec_code          (iq_fec_code),
        .fec_auto          (iq_fec_auto),
        .constel           (iq_constel),
        .t2_rx_en          (iq_t2_rx_en && (iq_ntsc_mode == 2'd0) && (fft_mode_rst_cnt == 3'd0)),
        .t2_gi_sel         (iq_t2_gi_sel),
        .ntsc_mode         (iq_ntsc_mode),
        .ntsc_cfg          (iq_ntsc_cfg),
        .ntsc_vc_w0        (iq_ntsc_vc_w0),
        .ntsc_aud_w0       (iq_ntsc_aud_w0),
        .ntsc_trap1        (iq_ntsc_trap1),
        .ntsc_trap2        (iq_ntsc_trap2),
        .in_valid          (strobe_in),
        .in_i              (core_re_in),
        .in_q              (core_im_in),
        .out_valid         (core_out_valid),
        .out_i             (core_out_i),
        .out_q             (core_out_q),
        .m_axis_fft_tvalid (m_axis_fft_tvalid),
        .m_axis_fft_tdata  (m_axis_fft_tdata),
        .m_axis_fft_tlast  (m_axis_fft_tlast),
        .s_axis_fft_tvalid (s_axis_fft_tvalid),
        .s_axis_fft_tdata  (s_axis_fft_tdata),
        .s_axis_fft_tlast  (s_axis_fft_tlast),
        .gi_locked         (w_gi_locked),
        .eq_locked         (w_eq_locked),
        .cfo_phase_inc     (w_cfo_inc),
        .icfo_shift        (w_icfo_shift),
        .l_mod4            (w_l_mod4),
        .agc_shift         (w_agc_shift),
        .corr_peak_mag     (w_corr_peak),
        .sym_count         (w_sym_count),
        .mer_sum_zz        (w_mer_zz),
        .mer_sum_zh        (w_mer_zh),
        .mer_sum_hh        (w_mer_hh),
        .mer_count         (w_mer_cnt),
        .tps_bits          (w_tps_bits),
        .tps_weak          (w_tps_weak),
        .tps_count         (w_tps_cnt),
        .ts_locked         (w_ts_locked),
        .active_fec_code   (w_active_fec_code),
        .active_punc_phase (w_active_punc_phase),
        .fec_fifo_overflow (w_fec_overflow),
        .ts_ok_pkts        (w_ts_ok_pkts),
        .ts_bad_pkts       (w_ts_bad_pkts),
        .ts_rs_fixes       (w_ts_rs_fixes),
        .t2_p1_detected    (w_t2_p1_det),
        .t2_p1_peak_norm   (w_t2_p1_norm),
        .t2_p1_count       (w_t2_p1_cnt),
        .t2_p1_cfo_vec     (w_t2_p1_cfo),
        .ch_tap_we         (w_dvbt_ch_tap_we),
        .ch_tap_addr       (w_dvbt_ch_tap_addr),
        .ch_tap_wdata      (w_dvbt_ch_tap_wdata),
        .ch_tap_seq        (w_dvbt_ch_tap_seq),
        .ntsc_aud_valid    (w_ntsc_aud_valid),
        .ntsc_aud_word     (w_ntsc_aud_word),
        .ntsc_vc_locked    (w_ntsc_vc_locked),
        .ntsc_iq_peak      (w_ntsc_iq_peak)
    );

    // ------------------------------------------------------------------------
    // Optional Dedicated 100% Hardware-FEC DVB-T2 RX Pipeline (100 MHz s_axi_aclk)
    //   dvbt_rx_core (iq_clk, 0xD2F2 stream) -> async FIFO -> dvbt2_rx_top (100 MHz)
    //   -> async FIFO -> adc_pack (iq_clk, raw 188B MPEG-TS 32-bit LE words)
    // ------------------------------------------------------------------------
    generate
        if (ENABLE_T2_HWFEC != 0) begin : gen_t2_hwfec_rx
            wire iq_t2_active  = iq_rst_n && iq_enable && !iq_soft_rst && (iq_ntsc_mode == 2'd0) && iq_t2_rx_en && iq_t2_hw_fec_en;
            wire axi_t2_active = s_axi_aresetn && reg_enable && !reg_soft_rst && (reg_ntsc_mode == 2'd0) && reg_t2_rx_en && reg_t2_hw_fec_en;

            /* verilator lint_off UNUSEDSIGNAL */
            wire        t2_in_full;
            wire [31:0] w_t2_frames_rx;
            wire [31:0] w_t2_bb_hdr_err;
            /* verilator lint_on UNUSEDSIGNAL */
            wire        t2_in_empty;
            wire [31:0] t2_in_rdata;

            reg         t2_in_pend;
            reg         t2_in_v;
            reg  [31:0] t2_in_word;
            wire        t2_rx_in_ready;
            wire        t2_in_r_en = !t2_in_empty && !t2_in_v && !t2_in_pend;
            always @(posedge s_axi_aclk) begin
                if (!axi_t2_active) begin
                    t2_in_pend <= 1'b0;
                    t2_in_v    <= 1'b0;
                    t2_in_word <= 32'd0;
                end else begin
                    t2_in_pend <= t2_in_r_en;
                    if (t2_in_pend) begin
                        t2_in_word <= t2_in_rdata;
                        t2_in_v    <= 1'b1;
                    end else if (t2_in_v && t2_rx_in_ready) begin
                        t2_in_v    <= 1'b0;
                    end
                end
            end

            dvbt_async_fifo #(
                .W         (32),
                .AW        (10), // 1,024 words (1.0 RAMB36): absorbs ~115 us P2 eq stall at 8 MHz GI 1/32 & 1/128
                .BLOCK_RAM (1)
            ) u_t2_rx_in_fifo (
                .wclk    (iq_clk),
                .wrst_n  (iq_t2_active),
                .w_en    (iq_t2_active && core_out_valid),
                .w_data  ({core_out_q, core_out_i}),
                .w_full  (t2_in_full),
                .rclk    (s_axi_aclk),
                .rrst_n  (axi_t2_active),
                .r_en    (t2_in_r_en),
                .r_data  (t2_in_rdata),
                .r_empty (t2_in_empty)
            );

            wire [31:0] t2_ts_word;
            wire        t2_ts_valid;
            wire        t2_out_full;
            wire        t2_out_empty;
            wire [31:0] t2_out_rdata;

            dvbt2_rx_top u_dvbt2_rx_top (
                .clk             (s_axi_aclk),
                .rst_n           (s_axi_aresetn),
                .enable          (axi_t2_active),
                .cfg_plp_en      (reg_t2_rx_cfg[0]),
                .cfg_rate        (reg_t2_rx_cfg[3:1]),
                .cfg_mod         (reg_t2_rx_cfg[5:4]),
                .cfg_pp          (reg_t2_rx_cfg[8:6]),
                .cfg_l_data      (reg_t2_rx_cfg[16:9]),
                .cfg_n_fec       (reg_t2_rx_cfg[24:17]),
                .cfg_max_iter    (reg_t2_rx_cfg[29:25]),
                .in_word         (t2_in_word),
                .in_valid        (t2_in_v),
                .in_ready        (t2_rx_in_ready),
                .l1_rd_addr      (reg_t2_l1_addr),
                .l1_rd_data      (w_t2_l1_data),
                .l1_seq          (w_t2_l1_seq),
                .out_ts_word     (t2_ts_word),
                .out_ts_valid    (t2_ts_valid),
                .out_ts_ready    (!t2_out_full),
                .mer_err_acc     (w_t2_mer_err),
                .mer_cnt         (w_t2_mer_cnt),
                .frames_rx       (w_t2_frames_rx),
                .plp_drops       (w_t2_plp_drops),
                .ldpc_ok         (w_t2_ldpc_ok),
                .ldpc_fail       (w_t2_ldpc_fail),
                .ldpc_last_iters (w_t2_ldpc_iters),
                .bch_ok          (w_t2_bch_ok),
                .bch_fail        (w_t2_bch_fail),
                .bch_fixed_bits  (w_t2_bch_fix),
                .bb_hdr_err      (w_t2_bb_hdr_err),
                .ts_pkts_out     (w_t2_ts_pkts),
                .ch_tap_we       (w_t2_ch_tap_we),
                .ch_tap_addr     (w_t2_ch_tap_addr),
                .ch_tap_wdata    (w_t2_ch_tap_wdata),
                .ch_tap_seq      (w_t2_ch_tap_seq)
            );

            // Drain raw 188B MPEG-TS words to adc_pack on iq_clk
            wire t2_out_r_en = iq_t2_active && !t2_out_empty;
            reg  t2_out_rvalid;
            always @(posedge iq_clk) begin
                if (!iq_t2_active) t2_out_rvalid <= 1'b0;
                else               t2_out_rvalid <= t2_out_r_en;
            end

            dvbt_async_fifo #(
                .W         (32),
                .AW        (8),
                .BLOCK_RAM (1)
            ) u_t2_rx_out_fifo (
                .wclk    (s_axi_aclk),
                .wrst_n  (axi_t2_active),
                .w_en    (t2_ts_valid),
                .w_data  (t2_ts_word),
                .w_full  (t2_out_full),
                .rclk    (iq_clk),
                .rrst_n  (iq_t2_active),
                .r_en    (t2_out_r_en),
                .r_data  (t2_out_rdata),
                .r_empty (t2_out_empty)
            );

            assign strobe_out = iq_t2_active ? t2_out_rvalid       : core_out_valid;
            assign re_out     = iq_t2_active ? t2_out_rdata[15:0]  : core_out_i;
            assign im_out     = iq_t2_active ? t2_out_rdata[31:16] : core_out_q;
        end else begin : gen_no_t2_hwfec_rx
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_t2_rx = iq_t2_hw_fec_en;
            /* verilator lint_on UNUSEDSIGNAL */
            assign w_t2_l1_data    = 16'd0;
            assign w_t2_l1_seq     = 16'd0;
            assign w_t2_mer_err    = 32'd0;
            assign w_t2_mer_cnt    = 16'd0;
            assign w_t2_plp_drops  = 32'd0;
            assign w_t2_ldpc_ok    = 32'd0;
            assign w_t2_ldpc_fail  = 32'd0;
            assign w_t2_ldpc_iters = 8'd0;
            assign w_t2_bch_ok     = 32'd0;
            assign w_t2_bch_fail   = 32'd0;
            assign w_t2_bch_fix    = 32'd0;
            assign w_t2_ts_pkts    = 32'd0;
            assign w_t2_ch_tap_we    = 1'b0;
            assign w_t2_ch_tap_addr  = 8'd0;
            assign w_t2_ch_tap_wdata = 32'd0;
            assign w_t2_ch_tap_seq   = 16'd0;
            assign strobe_out      = core_out_valid;
            assign re_out          = core_out_i;
            assign im_out          = core_out_q;
        end
    endgenerate

    // Count emitted DMA words (iq_clk domain)
    reg [31:0] dma_word_cnt;
    always @(posedge iq_clk) begin
        if (!iq_rst_n || !iq_enable || iq_soft_rst)
            dma_word_cnt <= 32'd0;
        else if (strobe_out)
            dma_word_cnt <= dma_word_cnt + 32'd1;
    end

    wire [26:0] status_word_iq = {w_fec_overflow, w_active_punc_phase, w_active_fec_code,
                                  w_active_punc_phase[1:0], (w_active_fec_code == 3'd1), w_ts_locked,
                                  w_icfo_shift, w_agc_shift, w_l_mod4, w_eq_locked, w_gi_locked};

    always @(posedge iq_clk) begin
        if (!iq_rst_n) begin
            cdc_ctrl_req_iq1      <= 1'b0;
            cdc_ctrl_req_iq2      <= 1'b0;
            cdc_ctrl_ack_iq       <= 1'b0;
            iq_ctrl               <= 25'd0;
            iq_fft_cfg            <= 16'h0AAB;
            iq_ntsc_cfg           <= 32'h3B68_3C06;
            iq_ntsc_vc_w0         <= 32'hD800_0000;
            iq_ntsc_aud_w0        <= 32'h5000_0000;
            iq_ntsc_trap1         <= 32'h3B58_E6E4;
            iq_ntsc_trap2         <= 32'h3AE4_E57C;
            m_axis_fft_cfg_tvalid <= 1'b1; // send initial config on reset release
            m_axis_fft_cfg_tdata  <= 16'h0AAB;

            cdc_snap_req_iq1      <= 1'b0;
            cdc_snap_req_iq2      <= 1'b0;
            cdc_snap_ack_iq       <= 1'b0;
            cdc_snap_stat_iq      <= 27'd0;
            cdc_snap_cfo_iq       <= 32'd0;
            cdc_snap_peak_iq      <= 32'd0;
            cdc_snap_sym_iq       <= 32'd0;
            cdc_snap_dma_iq       <= 32'd0;
            cdc_snap_ts_ok_iq     <= 32'd0;
            cdc_snap_ts_bad_iq    <= 32'd0;
            cdc_snap_ts_fix_iq    <= 32'd0;
            cdc_snap_mer_zz_iq    <= 32'd0;
            cdc_snap_mer_zh_iq    <= 32'd0;
            cdc_snap_mer_hh_iq    <= 32'd0;
            cdc_snap_mer_cnt_iq   <= 16'd0;
            cdc_snap_tps_bits_iq  <= 68'd0;
            cdc_snap_tps_weak_iq  <= 7'd0;
            cdc_snap_tps_cnt_iq   <= 16'd0;
            cdc_snap_t2_p1_stat_iq <= 32'd0;
            cdc_snap_t2_p1_cfo_iq  <= 32'd0;
            cdc_snap_ch_tap_seq_iq <= 16'd0;
            cdc_snap_ntsc_stat_iq  <= 13'd0;
        end else begin
            // 2-FF sync request toggles from s_axi_aclk
            cdc_ctrl_req_iq1 <= cdc_ctrl_req_tog;
            cdc_ctrl_req_iq2 <= cdc_ctrl_req_iq1;
            cdc_snap_req_iq1 <= cdc_snap_req_axi;
            cdc_snap_req_iq2 <= cdc_snap_req_iq1;

            // Default FFT config handshake progression
            if (!fft_aresetn) begin
                m_axis_fft_cfg_tvalid <= 1'b1;
                m_axis_fft_cfg_tdata  <= iq_fft_cfg;
            end else if (m_axis_fft_cfg_tvalid && m_axis_fft_cfg_tready) begin
                m_axis_fft_cfg_tvalid <= 1'b0;
            end

            // Atomically latch stable control shadow registers on toggle arrival
            if (cdc_ctrl_req_iq2 != cdc_ctrl_ack_iq) begin
                iq_ctrl         <= cdc_ctrl_shadow;
                iq_fft_cfg      <= cdc_fft_shadow;
                iq_ntsc_cfg     <= cdc_ntsc_cfg_shadow;
                iq_ntsc_vc_w0   <= cdc_ntsc_vc_shadow;
                iq_ntsc_aud_w0  <= cdc_ntsc_aud_shadow;
                iq_ntsc_trap1   <= cdc_ntsc_t1_shadow;
                iq_ntsc_trap2   <= cdc_ntsc_t2_shadow;
                cdc_ctrl_ack_iq <= cdc_ctrl_req_iq2;
                if (cdc_fft_pulse_shadow) begin
                    m_axis_fft_cfg_tvalid <= 1'b1;
                    m_axis_fft_cfg_tdata  <= cdc_fft_shadow;
                end
            end

            // Atomically snapshot telemetry when requested by s_axi_aclk
            if (cdc_snap_req_iq2 != cdc_snap_ack_iq) begin
                cdc_snap_stat_iq   <= status_word_iq;
                cdc_snap_cfo_iq    <= w_cfo_inc;
                cdc_snap_peak_iq   <= w_corr_peak;
                cdc_snap_sym_iq    <= w_sym_count;
                cdc_snap_dma_iq    <= dma_word_cnt;
                cdc_snap_ts_ok_iq  <= w_ts_ok_pkts;
                cdc_snap_ts_bad_iq <= w_ts_bad_pkts;
                cdc_snap_ts_fix_iq <= w_ts_rs_fixes;
                cdc_snap_mer_zz_iq <= w_mer_zz;
                cdc_snap_mer_zh_iq <= w_mer_zh;
                cdc_snap_mer_hh_iq <= w_mer_hh;
                cdc_snap_mer_cnt_iq <= w_mer_cnt;
                cdc_snap_tps_bits_iq   <= w_tps_bits;
                cdc_snap_tps_weak_iq   <= w_tps_weak;
                cdc_snap_tps_cnt_iq    <= w_tps_cnt;
                cdc_snap_t2_p1_stat_iq <= {w_t2_p1_cnt, w_t2_p1_norm, w_t2_p1_det};
                cdc_snap_t2_p1_cfo_iq  <= w_t2_p1_cfo;
                cdc_snap_ch_tap_seq_iq <= w_dvbt_ch_tap_seq;
                cdc_snap_ntsc_stat_iq  <= {w_ntsc_iq_peak, w_ntsc_vc_locked};
                cdc_snap_ack_iq        <= cdc_snap_req_iq2;
            end
        end
    end

endmodule

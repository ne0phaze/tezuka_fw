`timescale 1ns / 1ps

// ============================================================================
// AXI4-Lite Wrapper for DVB-T 2K QPSK TX Core (Tezuka LibreSDR Integration)
// ============================================================================
// Drops inline on the Tezuka TX Channel-0 path between util_ad9361_dac_upack
// and tx_fir_interpolator / iq_xo_corrector / axi_ad9361_dac_fifo:
//   - s_axi_aclk : 100 MHz Zynq FCLK_CLK0
//   - iq_clk     : AD9361 divclk baseband sample clock (6.857143 MHz)
//
// Clock-Domain Crossing (CDC):
//   - Control (s_axi_aclk -> iq_clk): Coalescing req/ack toggle handshake with
//     stable shadow registers (zero torn buses, zero dropped writes, zero stall).
//   - Status  (iq_clk -> s_axi_aclk): Free-running coherent snapshot handshake
//     (atomic multi-register telemetry capture with zero torn 32-bit reads).
//
// Register Map (4 KB window at 0x43C40000):
//   0x00 CTRL       (R/W): [0] enable (0=raw IQ bypass, 1=DVB-T 2K TX)
//                          [2:1] gi_sel (00=1/32, 01=1/16, 10=1/8, 11=1/4)
//                          [3] soft_reset (resets BOTH dvbt_tx_core & xfft_tx!)
//                          [4] interp3_en (0=1x 3..8MHz, 1=3x 67.6 dB FIR 1..2MHz)
//                          [7:5] fec_code (TPS: 000=1/2, 001=2/3, 010=3/4, 011=5/6, 100=7/8)
//                          [9:8] win_sel  (RC edge window: 00=off, 01=8-samp, 10/11=16-samp)
//                          [11:10] mod_sel (00=QPSK, 01=16-QAM, 10=64-QAM)
//                          [12] tx_chan2  (0=TX1: AD9363 DAC channel I0/Q0, 1=TX2: I1/Q1)
//                               While enabled, the OTHER channel is driven with zeros.
//                               Software detects support by reading bit 12 back
//                               (older v3/v4/v5 bitstreams return 0).
//                          [13] hw_fec_en (0=packed 32b symbol words, 1=raw 188B TS HW TX FEC)
//   0x04 MAGIC      (RO) : 32'h44565458 ("DVTX")
//   0x08 STATUS     (RO) : [0] tx_active, [1] fifo_underrun, [8:2] sym_idx,
//                          [10:9] frame_num, [20:11] fifo_level (0..512)
//   0x0C SYM_COUNT  (RO) : 32-bit OFDM symbols transmitted
//   0x10 UNDERRUNS  (RO) : 32-bit DMA underrun count
//   0x14 TX_GAIN    (R/W): [15:0] Q12 digital output gain (def 4096 = 1.0x)
//   0x18 FFT_CFG    (R/W): [15:0] xfft s_axis_config_tdata (def 16'h0AB4:
//                          FWD_INV=0 IFFT, SCALE_SCH=/256 -> ~2022 LSB RMS)
//   0x1C CLIP_COUNT (RO) : 32-bit DAC/gain clipped sample count
//   0x20 ERR_COUNT  (RO) : [15:0] DMA header resync discards, [31:16] sym seq gaps
//   0x24 CAP_VER    (RO) : 32'h0006003F (v6: bit0=RC win, bit1=clip, bit2=CDC, bit3=16/64-QAM, bit4=HW TX FEC,
//                          bit5=1x full rate: 3..8 MHz channels without 3x interpolation);
//                          32'h0005002F when built with ENABLE_HW_FEC=0
// ============================================================================

module dvbt_tx_axi #(
    parameter integer C_S_AXI_ADDR_WIDTH = 8,
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer FFT_OUT_BITREV     = 1,  // must match the xfft IP output_ordering
    parameter integer ENABLE_HW_FEC      = 1,
    parameter integer ENABLE_T2_HWFEC    = 0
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

    // Baseband TX IQ Stream Interface (iq_clk = util_ad9361_divclk_clk_out)
    input  wire                          iq_clk,
    input  wire                          iq_rst_n,

    output wire                          upack_rd_en,
    input  wire                          upack_rd_valid,
    input  wire [15:0]                   upack_i_in,
    input  wire [15:0]                   upack_q_in,
    // Channel 2 (TX2) DMA samples: util_ad9361_dac_upack fifo_rd_data_2/3
    input  wire [15:0]                   upack_i2_in,
    input  wire [15:0]                   upack_q2_in,

    input  wire                          dac_rd_req,
    output wire                          dac_valid_out,
    output wire [15:0]                   dac_i_out,
    output wire [15:0]                   dac_q_out,
    // Channel 2 (TX2) DAC samples: axi_ad9361_dac_fifo din_data_2/3
    output wire [15:0]                   dac_i2_out,
    output wire [15:0]                   dac_q2_out,

    // Synchronized reset output for external Xilinx xfft_dvbt_tx_2k IP
    output wire                          fft_aresetn,

    // External Xilinx xfft v9.1 2K IFFT Interface (iq_clk domain)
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

    localparam [31:0] CORE_MAGIC = 32'h4456_5458; // "DVTX"
    // bit5 = 1x full rate, bit6 = DVB-T2 2K OFDM + P1 TX mode (CTRL[14]),
    // bit8 (0x100) = Dedicated 100% Hardware-FEC DVB-T2 TX pipeline (CTRL[15])
    localparam [31:0] CAP_VER    = (ENABLE_T2_HWFEC != 0 && ENABLE_HW_FEC != 0) ? 32'h000B_037F :
                                   ((ENABLE_T2_HWFEC != 0) ? 32'h000A_017F :
                                   ((ENABLE_HW_FEC != 0)  ? 32'h0009_007F : 32'h0009_006F));

    // ------------------------------------------------------------------------
    // AXI4-Lite Control Registers (s_axi_aclk domain)
    // ------------------------------------------------------------------------
    reg        reg_enable;
    reg [1:0]  reg_gi_sel;
    reg        reg_soft_rst;
    reg        reg_interp3;
    reg [2:0]  reg_fec_code;
    reg [1:0]  reg_win_sel;
    reg [1:0]  reg_mod_sel;
    reg        reg_chan2;
    reg        reg_hw_fec_en;
    reg        reg_t2_mode;
    reg        reg_t2_hw_fec_en;
    reg [1:0]  reg_nb_div;
    reg        reg_dpd_en;
    reg [15:0] reg_tx_gain;
    reg [15:0] reg_fft_cfg;
    reg [15:0] reg_cfr_cfg; // [14:0] cfr_thresh (0=off), [15] cfr_soft (0=hard radial, 1=soft knee)
    // Memoryless PA DPD 128-entry complex gain LUT interface (s_axi_aclk domain)
    reg [6:0]  reg_dpd_addr;
    reg        dpd_wr_en_q;
    reg [6:0]  dpd_wr_addr_q;
    reg [31:0] dpd_wr_data_q;
    wire [31:0] w_dpd_rd_data;
    // Dedicated HW-FEC DVB-T2 TX configuration & L1 loader (s_axi_aclk domain)
    reg [26:0] reg_t2_tx_cfg;
    reg [12:0] reg_t2_l1_addr;
    reg        t2_l1_wr_en_q;
    reg [12:0] t2_l1_wr_addr_q;
    reg [1:0]  t2_l1_wr_data_q;
    wire [31:0] w_t2_tx_frames;

    // CDC Control Shadow Registers (s_axi_aclk -> iq_clk req/ack handshake)
    reg [18:0] cdc_ctrl_shadow;
    reg [15:0] cdc_gain_shadow;
    reg [15:0] cdc_fft_shadow;
    reg [15:0] cdc_cfr_shadow;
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
    reg [20:0] axi_stat_snap;
    reg [31:0] axi_sym_snap;
    reg [31:0] axi_und_snap;
    reg [31:0] axi_clip_snap;
    reg [31:0] axi_cfr_snap;
    reg [31:0] axi_dpd_snap;
    reg [31:0] axi_err_snap;

    // Signals driven from iq_clk domain (declared here for forward visibility)
    reg        cdc_ctrl_ack_iq;
    reg        cdc_snap_ack_iq;
    reg [20:0] cdc_snap_stat_iq;
    reg [31:0] cdc_snap_sym_iq;
    reg [31:0] cdc_snap_und_iq;
    reg [31:0] cdc_snap_clip_iq;
    reg [31:0] cdc_snap_cfr_iq;
    reg [31:0] cdc_snap_dpd_iq;
    reg [31:0] cdc_snap_err_iq;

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
            reg_gi_sel           <= 2'b00;      // GI 1/32
            reg_soft_rst         <= 1'b0;
            reg_interp3          <= 1'b1;       // Default 3x (2 MHz @ 6.857M)
            reg_fec_code         <= 3'b001;     // Default FEC 2/3
            reg_win_sel          <= 2'b00;      // Default windowing off (daemon enables RC)
            reg_mod_sel          <= 2'b00;      // Default QPSK
            reg_chan2            <= 1'b0;       // Default TX1
            reg_hw_fec_en        <= 1'b0;       // Default legacy packed-symbol mode
            reg_t2_mode          <= 1'b0;       // Default DVB-T mode (1 = DVB-T2 2K OFDM + P1)
            reg_t2_hw_fec_en     <= 1'b0;
            reg_nb_div           <= 2'd0;       // Default 1x (narrowband HB bypassed)
            reg_dpd_en           <= 1'b0;       // Default PA DPD LUT bypassed
            reg_tx_gain          <= 16'd4096;   // 1.0x Q12
            reg_fft_cfg          <= 16'h0AB4;   // FWD_INV=0 (IFFT), SCALE_SCH=/256
            reg_cfr_cfg          <= 16'd0;      // CFR bypassed by default
            reg_dpd_addr         <= 7'd0;
            dpd_wr_en_q          <= 1'b0;
            dpd_wr_addr_q        <= 7'd0;
            dpd_wr_data_q        <= 32'd0;
            reg_t2_tx_cfg        <= 27'd0;
            reg_t2_l1_addr       <= 13'd0;
            t2_l1_wr_en_q        <= 1'b0;
            t2_l1_wr_addr_q      <= 13'd0;
            t2_l1_wr_data_q      <= 2'd0;

            cdc_ctrl_shadow      <= 19'h00030;  // dpd=0, nb_div=0, t2_hw=0, t2=0, hw_fec=0, chan2=0, mod=QPSK, win=00, fec=001, interp3=1, enable=0
            cdc_gain_shadow      <= 16'd4096;
            cdc_fft_shadow       <= 16'h0AB4;
            cdc_cfr_shadow       <= 16'd0;
            cdc_fft_pulse_shadow <= 1'b0;
            cdc_ctrl_req_tog     <= 1'b0;
            cdc_ctrl_dirty       <= 1'b0;
            cdc_fft_dirty        <= 1'b0;
            cdc_ctrl_ack_s1      <= 1'b0;
            cdc_ctrl_ack_s2      <= 1'b0;

            cdc_snap_req_axi     <= 1'b1;       // Start free-running telemetry snapshots
            cdc_snap_ack_s1      <= 1'b0;
            cdc_snap_ack_s2      <= 1'b0;
            axi_stat_snap        <= 21'd0;
            axi_sym_snap         <= 32'd0;
            axi_und_snap         <= 32'd0;
            axi_clip_snap        <= 32'd0;
            axi_cfr_snap         <= 32'd0;
            axi_dpd_snap         <= 32'd0;
            axi_err_snap         <= 32'd0;
        end else begin
            // Default 1-cycle pulse clears for RAM writers
            t2_l1_wr_en_q <= 1'b0;
            dpd_wr_en_q   <= 1'b0;

            // 2-FF sync handshake acks from iq_clk
            cdc_ctrl_ack_s1 <= cdc_ctrl_ack_iq;
            cdc_ctrl_ack_s2 <= cdc_ctrl_ack_s1;
            cdc_snap_ack_s1 <= cdc_snap_ack_iq;
            cdc_snap_ack_s2 <= cdc_snap_ack_s1;

            // Launch coalesced control shadow transfer when previous req has been acked
            if ((cdc_ctrl_req_tog == cdc_ctrl_ack_s2) && cdc_ctrl_dirty) begin
                cdc_ctrl_shadow      <= {reg_dpd_en, reg_nb_div, reg_t2_hw_fec_en, reg_t2_mode, reg_hw_fec_en, reg_chan2, reg_mod_sel, reg_win_sel, reg_fec_code, reg_interp3, reg_soft_rst, reg_gi_sel, reg_enable};
                cdc_gain_shadow      <= reg_tx_gain;
                cdc_fft_shadow       <= reg_fft_cfg;
                cdc_cfr_shadow       <= reg_cfr_cfg;
                cdc_fft_pulse_shadow <= cdc_fft_dirty;
                cdc_ctrl_req_tog     <= ~cdc_ctrl_req_tog;
                cdc_ctrl_dirty       <= 1'b0;
                cdc_fft_dirty        <= 1'b0;
            end

            // Atomically copy completed coherent telemetry snapshot from iq_clk and trigger next
            if (cdc_snap_ack_s2 == cdc_snap_req_axi) begin
                axi_stat_snap    <= cdc_snap_stat_iq;
                axi_sym_snap     <= cdc_snap_sym_iq;
                axi_und_snap     <= cdc_snap_und_iq;
                axi_clip_snap    <= cdc_snap_clip_iq;
                axi_cfr_snap     <= cdc_snap_cfr_iq;
                axi_dpd_snap     <= cdc_snap_dpd_iq;
                axi_err_snap     <= cdc_snap_err_iq;
                cdc_snap_req_axi <= ~cdc_snap_req_axi;
            end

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

            if (do_write && !s_axi_bvalid) begin
                aw_hold       <= 1'b0;
                w_hold        <= 1'b0;
                s_axi_bvalid  <= 1'b1;
                s_axi_bresp   <= 2'b00;
                case (wr_addr_eff[7:2])
                    6'h00: begin
                        if (wr_strb_eff[0]) begin
                            reg_enable   <= wr_data_eff[0];
                            reg_gi_sel   <= wr_data_eff[2:1];
                            reg_soft_rst <= wr_data_eff[3];
                            reg_interp3  <= wr_data_eff[4];
                            reg_fec_code <= wr_data_eff[7:5];
                        end
                        if (wr_strb_eff[1]) begin
                            reg_win_sel      <= wr_data_eff[9:8];
                            reg_mod_sel      <= wr_data_eff[11:10];
                            reg_chan2        <= wr_data_eff[12];
                            reg_hw_fec_en    <= (ENABLE_HW_FEC != 0) ? wr_data_eff[13] : 1'b0;
                            reg_t2_mode      <= wr_data_eff[14];
                            reg_t2_hw_fec_en <= (ENABLE_T2_HWFEC != 0) ? wr_data_eff[15] : 1'b0;
                        end
                        if (wr_strb_eff[2]) begin
                            reg_nb_div       <= wr_data_eff[17:16];
                            reg_dpd_en       <= wr_data_eff[18];
                        end
                        if (wr_strb_eff[0] || wr_strb_eff[1] || wr_strb_eff[2]) begin
                            cdc_ctrl_dirty <= 1'b1;
                            if (wr_strb_eff[0]) cdc_fft_dirty <= 1'b1;
                        end
                    end
                    6'h05: begin
                        if (wr_strb_eff[0]) reg_tx_gain[7:0]  <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_tx_gain[15:8] <= wr_data_eff[15:8];
                        if (wr_strb_eff[0] || wr_strb_eff[1]) cdc_ctrl_dirty <= 1'b1;
                    end
                    6'h06: begin
                        if (wr_strb_eff[0]) reg_fft_cfg[7:0]  <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_fft_cfg[15:8] <= wr_data_eff[15:8];
                        if (wr_strb_eff[0] || wr_strb_eff[1]) begin
                            cdc_ctrl_dirty <= 1'b1;
                            cdc_fft_dirty  <= 1'b1;
                        end
                    end
                    6'h0A: begin // 0x28 T2_TX_CFG
                        if (wr_strb_eff[0]) reg_t2_tx_cfg[7:0]   <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_t2_tx_cfg[15:8]  <= wr_data_eff[15:8];
                        if (wr_strb_eff[2]) reg_t2_tx_cfg[23:16] <= wr_data_eff[23:16];
                        if (wr_strb_eff[3]) reg_t2_tx_cfg[26:24] <= wr_data_eff[26:24];
                    end
                    6'h0B: begin // 0x2C T2_TX_L1_ADDR
                        if (wr_strb_eff[0]) reg_t2_l1_addr[7:0]  <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_t2_l1_addr[12:8] <= wr_data_eff[12:8];
                    end
                    6'h0C: begin // 0x30 T2_TX_L1_DATA (write + auto-increment addr)
                        if (ENABLE_T2_HWFEC != 0 && wr_strb_eff[0]) begin
                            t2_l1_wr_en_q   <= 1'b1;
                            t2_l1_wr_addr_q <= reg_t2_l1_addr;
                            t2_l1_wr_data_q <= wr_data_eff[1:0];
                            reg_t2_l1_addr  <= reg_t2_l1_addr + 13'd1;
                        end
                    end
                    6'h0E: begin // 0x38 TX_CFR_CFG: [14:0]=cfr_thresh (0=off), [15]=cfr_soft
                        if (wr_strb_eff[0]) reg_cfr_cfg[7:0]  <= wr_data_eff[7:0];
                        if (wr_strb_eff[1]) reg_cfr_cfg[15:8] <= wr_data_eff[15:8];
                        if (wr_strb_eff[0] || wr_strb_eff[1]) cdc_ctrl_dirty <= 1'b1;
                    end
                    6'h10: begin // 0x40 TX_DPD_ADDR: [6:0] LUT entry index 0..127
                        if (wr_strb_eff[0]) reg_dpd_addr <= wr_data_eff[6:0];
                    end
                    6'h11: begin // 0x44 TX_DPD_DATA: {g_q[15:0], g_i[15:0]} Q13 (write auto-increments addr)
                        if (wr_strb_eff == 4'hF) begin
                            dpd_wr_en_q   <= 1'b1;
                            dpd_wr_addr_q <= reg_dpd_addr;
                            dpd_wr_data_q <= wr_data_eff;
                            reg_dpd_addr  <= reg_dpd_addr + 7'd1;
                        end
                    end
                    default: ;
                endcase
            end

            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid  <= 1'b0;
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
            end

            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rvalid  <= 1'b1;
                s_axi_rresp   <= 2'b00;
                case (s_axi_araddr[7:2])
                    6'h00: s_axi_rdata <= {13'd0, reg_dpd_en, reg_nb_div, reg_t2_hw_fec_en, reg_t2_mode, reg_hw_fec_en, reg_chan2, reg_mod_sel, reg_win_sel, reg_fec_code, reg_interp3, reg_soft_rst, reg_gi_sel, reg_enable};
                    6'h01: s_axi_rdata <= CORE_MAGIC;
                    6'h02: s_axi_rdata <= {11'd0, axi_stat_snap};
                    6'h03: s_axi_rdata <= axi_sym_snap;
                    6'h04: s_axi_rdata <= axi_und_snap;
                    6'h05: s_axi_rdata <= {16'd0, reg_tx_gain};
                    6'h06: s_axi_rdata <= {16'd0, reg_fft_cfg};
                    6'h07: s_axi_rdata <= axi_clip_snap;
                    6'h08: s_axi_rdata <= axi_err_snap;
                    6'h09: s_axi_rdata <= CAP_VER;
                    6'h0A: s_axi_rdata <= {5'd0, reg_t2_tx_cfg};
                    6'h0B: s_axi_rdata <= {19'd0, reg_t2_l1_addr};
                    6'h0D: s_axi_rdata <= w_t2_tx_frames;
                    6'h0E: s_axi_rdata <= {16'd0, reg_cfr_cfg};
                    6'h0F: s_axi_rdata <= axi_cfr_snap;
                    6'h10: s_axi_rdata <= {25'd0, reg_dpd_addr};
                    6'h11: s_axi_rdata <= w_dpd_rd_data;
                    6'h12: s_axi_rdata <= axi_dpd_snap;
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

    reg [18:0] iq_ctrl;
    (* dont_touch = "true" *) reg [15:0] iq_gain;
    reg [15:0] iq_fft_cfg;
    (* dont_touch = "true" *) reg [15:0] iq_cfr;

    wire       iq_enable        = iq_ctrl[0];
    wire [1:0] iq_gi_sel        = iq_ctrl[2:1];
    wire       iq_soft_rst      = iq_ctrl[3];
    wire       iq_interp3       = iq_ctrl[4];
    wire [2:0] iq_fec_code      = iq_ctrl[7:5];
    wire [1:0] iq_win_sel       = iq_ctrl[9:8];
    wire [1:0] iq_mod_sel       = iq_ctrl[11:10];
    wire       iq_chan2         = iq_ctrl[12];
    wire       iq_hw_fec_en     = iq_ctrl[13];
    wire       iq_t2_mode       = iq_ctrl[14];
    wire       iq_t2_hw_fec_en  = iq_ctrl[15];
    wire [1:0] iq_nb_div        = iq_ctrl[17:16];
    wire       iq_dpd_en        = iq_ctrl[18];

    // Hold Xilinx xfft_dvbt_tx_2k in reset whenever disabled or soft_reset=1!
    assign fft_aresetn = iq_rst_n && iq_enable && !iq_soft_rst;

    // ------------------------------------------------------------------------
    // DVB-T 2K QPSK / 16-QAM / 64-QAM TX Core Instantiation (iq_clk domain)
    // ------------------------------------------------------------------------
    assign s_axis_fft_tready = 1'b1;

    wire        w_tx_active;
    wire        w_fifo_underrun;
    wire [6:0]  w_sym_idx;
    wire [1:0]  w_frame_num;
    wire [9:0]  w_fifo_level;
    wire [31:0] w_sym_count;
    wire [31:0] w_underrun_count;
    wire [31:0] w_clip_count;
    wire [31:0] w_cfr_clip_count;
    wire [31:0] w_dpd_clip_count;
    wire [15:0] w_hdr_err_count;
    wire [15:0] w_seq_err_count;

    // ------------------------------------------------------------------------
    // RF channel select (TX1 / TX2)
    //   disabled : both channels pass through untouched (stock, combinational)
    //   enabled  : the core reads DMA samples from the selected channel and
    //              drives the selected DAC channel; the other DAC channel is
    //              forced to zero so the unused port carries no signal.
    // ------------------------------------------------------------------------
    wire        sel2 = iq_enable && iq_chan2;
    wire [15:0] core_i_in = sel2 ? upack_i2_in : upack_i_in;
    wire [15:0] core_q_in = sel2 ? upack_q2_in : upack_q_in;
    wire [15:0] core_i_out;
    wire [15:0] core_q_out;
    assign dac_i_out  = sel2 ? 16'd0 : core_i_out;
    assign dac_q_out  = sel2 ? 16'd0 : core_q_out;
    assign dac_i2_out = !iq_enable ? upack_i2_in : (iq_chan2 ? core_i_out : 16'd0);
    assign dac_q2_out = !iq_enable ? upack_q2_in : (iq_chan2 ? core_q_out : 16'd0);

    // ------------------------------------------------------------------------
    // Optional Dedicated 100% Hardware-FEC DVB-T2 TX Engine (100 MHz s_axi_aclk)
    //   upack (iq_clk, raw 188B TS 32b LE) -> async FIFO -> dvbt2_tx_top (100 MHz)
    //   -> async FIFO -> dvbt_tx_core (iq_clk, t2_mode=1, 0x5432 stream)
    // ------------------------------------------------------------------------
    wire        core_upack_rd_en;
    wire        core_upack_rd_valid;
    wire [15:0] core_feed_i;
    wire [15:0] core_feed_q;

    generate
        if (ENABLE_T2_HWFEC != 0) begin : gen_t2_hwfec_tx
            wire iq_t2_active  = iq_rst_n && iq_enable && !iq_soft_rst && iq_t2_hw_fec_en;
            wire axi_t2_active = s_axi_aresetn && reg_enable && !reg_soft_rst && reg_t2_hw_fec_en;

            // iq_clk -> s_axi_aclk raw 188B MPEG-TS FIFO (256 x 32-bit, 0.5 BRAM36)
            wire        t2_in_full;
            wire        t2_in_empty;
            wire [31:0] t2_in_rdata;
            reg         t2_rd_tog;
            always @(posedge iq_clk) begin
                if (!iq_t2_active) t2_rd_tog <= 1'b0;
                else               t2_rd_tog <= ~t2_rd_tog;
            end
            wire t2_upack_rd_en = iq_t2_active && !t2_in_full && t2_rd_tog;

            // s_axi_aclk 1-word FWFT adapter into dvbt2_tx_top
            reg         t2_in_pend;
            reg         t2_in_v;
            reg  [31:0] t2_in_word;
            wire        t2_tx_in_ready;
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
                    end else if (t2_in_v && t2_tx_in_ready) begin
                        t2_in_v    <= 1'b0;
                    end
                end
            end

            dvbt_async_fifo #(
                .W         (32),
                .AW        (8),
                .BLOCK_RAM (1)
            ) u_t2_tx_in_fifo (
                .wclk    (iq_clk),
                .wrst_n  (iq_t2_active),
                .w_en    (upack_rd_valid),
                .w_data  ({core_q_in, core_i_in}),
                .w_full  (t2_in_full),
                .rclk    (s_axi_aclk),
                .rrst_n  (axi_t2_active),
                .r_en    (t2_in_r_en),
                .r_data  (t2_in_rdata),
                .r_empty (t2_in_empty)
            );

            // Full Hardware DVB-T2 TX Pipeline (BBFramer + BCH + LDPC + TI + FI + P2/SP + P1)
            wire [31:0] t2_tx_out_word;
            wire        t2_tx_out_valid;
            wire        t2_out_full;
            wire        t2_out_empty;
            wire [31:0] t2_out_rdata;

            dvbt2_tx_top #(
                .EMIT_P1_DATA   (0)
            ) u_dvbt2_tx_top (
                .clk            (s_axi_aclk),
                .rst_n          (s_axi_aresetn),
                .enable         (axi_t2_active),
                .cfg_rate       (reg_t2_tx_cfg[2:0]),
                .cfg_mod        (reg_t2_tx_cfg[4:3]),
                .cfg_gi_code    (reg_t2_tx_cfg[7:5]),
                .cfg_pp         (reg_t2_tx_cfg[10:8]),
                .cfg_l_data     (reg_t2_tx_cfg[18:11]),
                .cfg_n_fec      (reg_t2_tx_cfg[26:19]),
                .l1_wr_en       (t2_l1_wr_en_q),
                .l1_wr_addr     (t2_l1_wr_addr_q),
                .l1_wr_data     (t2_l1_wr_data_q),
                .in_word        (t2_in_word),
                .in_valid       (t2_in_v),
                .in_ready       (t2_tx_in_ready),
                .out_word       (t2_tx_out_word),
                .out_valid      (t2_tx_out_valid),
                .out_ready      (!t2_out_full),
                .frames_emitted (w_t2_tx_frames)
            );

            // s_axi_aclk -> iq_clk 0x5432 OFDM carrier FIFO (512 x 32-bit, 0.5 BRAM36)
            wire t2_out_r_en = iq_t2_active && core_upack_rd_en && !t2_out_empty;
            reg  t2_out_rvalid;
            always @(posedge iq_clk) begin
                if (!iq_t2_active) t2_out_rvalid <= 1'b0;
                else               t2_out_rvalid <= t2_out_r_en;
            end

            dvbt_async_fifo #(
                .W         (32),
                .AW        (9),
                .BLOCK_RAM (1)
            ) u_t2_tx_out_fifo (
                .wclk    (s_axi_aclk),
                .wrst_n  (axi_t2_active),
                .w_en    (t2_tx_out_valid),
                .w_data  (t2_tx_out_word),
                .w_full  (t2_out_full),
                .rclk    (iq_clk),
                .rrst_n  (iq_t2_active),
                .r_en    (t2_out_r_en),
                .r_data  (t2_out_rdata),
                .r_empty (t2_out_empty)
            );

            assign upack_rd_en         = iq_t2_active ? t2_upack_rd_en      : core_upack_rd_en;
            assign core_upack_rd_valid = iq_t2_active ? t2_out_rvalid       : upack_rd_valid;
            assign core_feed_i         = iq_t2_active ? t2_out_rdata[15:0]  : core_i_in;
            assign core_feed_q         = iq_t2_active ? t2_out_rdata[31:16] : core_q_in;
        end else begin : gen_no_t2_hwfec_tx
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_t2_tx = iq_t2_hw_fec_en ^ t2_l1_wr_en_q ^ (^t2_l1_wr_addr_q) ^ (^t2_l1_wr_data_q);
            /* verilator lint_on UNUSEDSIGNAL */
            assign w_t2_tx_frames      = 32'd0;
            assign upack_rd_en         = core_upack_rd_en;
            assign core_upack_rd_valid = upack_rd_valid;
            assign core_feed_i         = core_i_in;
            assign core_feed_q         = core_q_in;
        end
    endgenerate

    dvbt_tx_core #(
        .FFT_OUT_BITREV(FFT_OUT_BITREV),
        .ENABLE_HW_FEC (ENABLE_HW_FEC),
        .P1_ROM_INIT   (ENABLE_T2_HWFEC)
    ) u_dvbt_tx_core (
        .clk               (iq_clk),
        .rst_n             (iq_rst_n && !iq_soft_rst),
        .enable            (iq_enable),
        .gi_sel            (iq_gi_sel),
        .interp3_en        (iq_interp3),
        .nb_div            (iq_nb_div),
        .fec_code          (iq_fec_code),
        .win_sel           (iq_win_sel),
        .mod_sel           (iq_mod_sel),
        .hw_fec_en         (iq_hw_fec_en),
        .t2_mode           (iq_t2_mode),
        .tx_gain           (iq_gain),
        .cfr_thresh        (iq_cfr[14:0]),
        .cfr_soft          (iq_cfr[15]),
        .dpd_en            (iq_dpd_en),
        .dpd_wr_clk        (s_axi_aclk),
        .dpd_wr_en         (dpd_wr_en_q),
        .dpd_wr_addr       (dpd_wr_addr_q),
        .dpd_wr_data       (dpd_wr_data_q),
        .dpd_rd_addr       (reg_dpd_addr),
        .dpd_rd_data       (w_dpd_rd_data),
        .upack_rd_en       (core_upack_rd_en),
        .upack_rd_valid    (core_upack_rd_valid),
        .upack_i_in        (core_feed_i),
        .upack_q_in        (core_feed_q),
        .dac_rd_req        (dac_rd_req),
        .dac_valid_out     (dac_valid_out),
        .dac_i_out         (core_i_out),
        .dac_q_out         (core_q_out),
        .m_axis_fft_tvalid (m_axis_fft_tvalid),
        .m_axis_fft_tdata  (m_axis_fft_tdata),
        .m_axis_fft_tlast  (m_axis_fft_tlast),
        .m_axis_fft_tready (m_axis_fft_tready),
        .s_axis_fft_tvalid (s_axis_fft_tvalid),
        .s_axis_fft_tdata  (s_axis_fft_tdata),
        .s_axis_fft_tlast  (s_axis_fft_tlast),
        .tx_active         (w_tx_active),
        .fifo_underrun     (w_fifo_underrun),
        .cur_sym_idx       (w_sym_idx),
        .cur_frame_num     (w_frame_num),
        .fifo_level        (w_fifo_level),
        .sym_count         (w_sym_count),
        .underrun_count    (w_underrun_count),
        .clip_count        (w_clip_count),
        .cfr_clip_count    (w_cfr_clip_count),
        .dpd_clip_count    (w_dpd_clip_count),
        .hdr_err_count     (w_hdr_err_count),
        .seq_err_count     (w_seq_err_count)
    );

    wire [20:0] status_word_iq = {w_fifo_level, w_frame_num, w_sym_idx, w_fifo_underrun, w_tx_active};

    always @(posedge iq_clk) begin
        if (!iq_rst_n) begin
            cdc_ctrl_req_iq1      <= 1'b0;
            cdc_ctrl_req_iq2      <= 1'b0;
            cdc_ctrl_ack_iq       <= 1'b0;
            iq_ctrl               <= 19'h00030; // dpd=0, nb_div=0, t2_hw=0, t2=0, hw_fec=0, chan2=0, mod=QPSK, win=00, fec=001, interp3=1, enable=0
            iq_gain               <= 16'd4096;
            iq_fft_cfg            <= 16'h0AB4;
            iq_cfr                <= 16'd0;
            m_axis_fft_cfg_tvalid <= 1'b1;
            m_axis_fft_cfg_tdata  <= 16'h0AB4;

            cdc_snap_req_iq1      <= 1'b0;
            cdc_snap_req_iq2      <= 1'b0;
            cdc_snap_ack_iq       <= 1'b0;
            cdc_snap_stat_iq      <= 21'd0;
            cdc_snap_sym_iq       <= 32'd0;
            cdc_snap_und_iq       <= 32'd0;
            cdc_snap_clip_iq      <= 32'd0;
            cdc_snap_cfr_iq       <= 32'd0;
            cdc_snap_dpd_iq       <= 32'd0;
            cdc_snap_err_iq       <= 32'd0;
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
                iq_gain         <= cdc_gain_shadow;
                iq_fft_cfg      <= cdc_fft_shadow;
                iq_cfr          <= cdc_cfr_shadow;
                cdc_ctrl_ack_iq <= cdc_ctrl_req_iq2;
                if (cdc_fft_pulse_shadow) begin
                    m_axis_fft_cfg_tvalid <= 1'b1;
                    m_axis_fft_cfg_tdata  <= cdc_fft_shadow;
                end
            end

            // Atomically snapshot telemetry when requested by s_axi_aclk
            if (cdc_snap_req_iq2 != cdc_snap_ack_iq) begin
                cdc_snap_stat_iq <= status_word_iq;
                cdc_snap_sym_iq  <= w_sym_count;
                cdc_snap_und_iq  <= w_underrun_count;
                cdc_snap_clip_iq <= w_clip_count;
                cdc_snap_cfr_iq  <= w_cfr_clip_count;
                cdc_snap_dpd_iq  <= w_dpd_clip_count;
                cdc_snap_err_iq  <= {w_seq_err_count, w_hdr_err_count};
                cdc_snap_ack_iq  <= cdc_snap_req_iq2;
            end
        end
    end

endmodule

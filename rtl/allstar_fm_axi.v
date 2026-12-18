// ============================================================================
// allstar_fm_axi.v — Top-Level LibreSDR Zynq-7020 FPGA AllStar/EchoLink NBFM
// Full-DSP Transceiver Core (AXI4-Lite @ 0x43C50000, MAGIC="ASLF")
// ============================================================================
// Splices inline onto AD9363A RX1/RX2 & TX1/TX2 at Fs = 1.536 MSPS:
//   - Boots safely in bypass / TX-muted mode (CTRL = 0)
//   - Full Hardware DSP on Zynq-7020 PL:
//       * RX: 32x CIC + 2-pole NBFM channel LPF (12.5/25 kHz) -> CORDIC FM
//             demod -> RSSI + HF noise squelch -> de-emphasis + 300 Hz HPF ->
//             8 kSPS RX Audio FIFO (512 deep)
//       * Sub-audible RX: Hardware CTCSS Goertzel (50 EIA PL tones) &
//             Hardware DCS 134.4 bps Golay(23,12) decoder
//       * DTMF RX: Full Hardware 8-Tone Goertzel ITU-T Q.24 DTMF decoder ->
//             16-deep Hardware DTMF FIFO + DTMF audio muting gate!
//       * TX: 8 kSPS TX Audio FIFO (512 deep) -> 6x interp + 3 kHz LPF +
//             pre-emphasis + limiter + HW CTCSS/DCS encoder (w/ reverse burst) +
//             HW Morse CW ID engine + HW courtesy beep DDS -> smooth 1.536 MSPS
//             FM I/Q modulator w/ hard zero-leakage PTT mute!
//
// Register Map (byte offsets from 0x43C50000):
//   0x00 CTRL          [0] enable, [1] ptt_req, [2] bw_narrow (1=12.5k, 0=25k),
//                      [3] deemph_en, [4] hpf_en, [5] preemph_en,
//                      [6] rx_ctcss_en, [7] rx_dcs_en, [8] rx_dcs_inv,
//                      [9] tx_ctcss_en, [10] tx_dcs_en, [11] tx_dcs_inv,
//                      [12] rev_burst_en, [13] dtmf_en, [14] dtmf_mute_audio,
//                      [15] rx_port_sel (0=RX1,1=RX2), [16] tx_port_sel (0=TX1,1=TX2),
//                      [17] loopback_en (internal TX IQ -> RX IQ bench loopback!),
//                      [19:18] cor_mode (0=carrier/noise, 1=carrier+ctcss, 2=carrier+dcs, 3=open)
//   0x04 STATUS (RO)   [0] enabled, [1] ptt_active, [2] sql_open, [3] ctcss_lock,
//                      [4] dcs_lock, [5] cor_active, [6] dtmf_active,
//                      [7] cw_busy, [8] beep_busy,
//                      [17:9] rx_fifo_level, [26:18] tx_fifo_level, [31:27] dtmf_fifo_level
//   0x08 MAGIC (RO)    0x41534C46 ("ASLF")
//   0x0C VERSION (RO)  0x00010000 (v1.0)
//   0x10 SQL_TH        [15:0] rssi_open_th, [31:16] rssi_close_th
//   0x14 NOISE_TH      [15:0] noise_open_th, [31:16] noise_close_th
//   0x18 TELEMETRY(RO) [15:0] rssi_mag, [31:16] noise_lvl
//   0x1C PEAK_DEV (RO) [15:0] peak_dev (6827 = 5.0 kHz), [31:16] tx_underruns
//   0x20 RX_GAIN_DEV   [15:0] rx_gain_q8 (256=1.0x), [31:16] dev_gain (27307=5kHz, 13653=2.5kHz)
//   0x24 TX_IQ_SCALE   [15:0] tx_iq_scale (16384), [31:16] ctcss_tx_amp
//   0x28 RX_CTCSS_CFG  [17:0] ctcss_coeff_q15 (signed)
//   0x2C RX_CTCSS_TH   [31:0] ctcss_thresh
//   0x30 RX_CTCSS_PWR  [31:0] ctcss_power (RO)
//   0x34 TX_CTCSS_INC  [31:0] ctcss_tx_inc (round(f/48000 * 2^32))
//   0x38 DCS_CFG       [22:0] dcs_codeword (shared or RX/TX), [31:24] dcs_tx_amp_hi (amp = val << 6)
//   0x3C DTMF_TH       [31:0] dtmf_thresh
//   0x40 DTMF_POP (RO) [3:0] digit, [8] valid (reading pops 1 entry from HW DTMF FIFO!)
//   0x44 RX_AUDIO (RO) [15:0] signed PCM sample, [16] valid (reading pops 1 sample from RX FIFO!)
//   0x48 TX_AUDIO (WO) [15:0] signed PCM sample (writing pushes 1 sample into TX FIFO!)
//   0x4C BEEP_INC      [31:0] beep_inc
//   0x50 BEEP_CTRL     [15:0] beep_dur_ms, [30:16] beep_amp, [31] trigger (self-clearing)
//   0x54 CW_INC        [31:0] cw_inc
//   0x58 CW_CTRL       [15:0] cw_dot_ms, [23:16] cw_amp_hi (<<7), [29:24] cw_len, [30] abort, [31] trigger
//   0x5C CW_CHAR (WO)  [7:0] ascii char, [12:8] addr (0..31) — writes 1 byte into HW CW buffer
//   0x60 FIFO_CLR (WO) [0] clr_rx, [1] clr_tx, [2] clr_dtmf, [3] clr_underrun
// ============================================================================
`timescale 1ns / 1ps

module allstar_fm_axi (
    // AXI4-Lite Slave (sys_cpu_clk @ 100 MHz)
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,
    input  wire [7:0]  s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output reg  [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]  s_axi_araddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    // AD9363A IQ clock domain (1.536 MHz)
    input  wire        iq_clk,
    input  wire        iq_rst_n,

    // Inline RX splice (RX1 + RX2)
    input  wire signed [15:0] rx1_i_in,
    input  wire signed [15:0] rx1_q_in,
    input  wire signed [15:0] rx2_i_in,
    input  wire signed [15:0] rx2_q_in,
    input  wire        rx_strobe_in,
    output wire signed [15:0] rx_i_out,
    output wire signed [15:0] rx_q_out,
    output wire        rx_strobe_out,

    // Inline TX splice (TX1 + TX2)
    input  wire signed [15:0] upack_i1_in,
    input  wire signed [15:0] upack_q1_in,
    input  wire signed [15:0] upack_i2_in,
    input  wire signed [15:0] upack_q2_in,
    input  wire        upack_rd_valid,
    output wire        upack_rd_en,
    input  wire        dac_rd_req,
    output wire signed [15:0] dac_i1_out,
    output wire signed [15:0] dac_q1_out,
    output wire signed [15:0] dac_i2_out,
    output wire signed [15:0] dac_q2_out,
    output wire        dac_valid_out
);

    localparam [31:0] MAGIC_VAL   = 32'h41534C46; // "ASLF"
    localparam [31:0] VERSION_VAL = 32'h00010100; // v1.1 (+192 kHz Fs/8 Low-IF RX/TX)

    // ------------------------------------------------------------------------
    // Configuration registers (AXI clock domain, static/slowly changing -> synced to iq_clk)
    // ------------------------------------------------------------------------
    reg [31:0] reg_ctrl;
    reg [31:0] reg_sql_th;
    reg [31:0] reg_noise_th;
    reg [31:0] reg_rx_gain_dev;
    reg [31:0] reg_tx_iq_scale;
    reg [31:0] reg_ctcss_coeff;
    reg [31:0] reg_ctcss_th;
    reg [31:0] reg_tx_ctcss_inc;
    reg [31:0] reg_dcs_cfg;
    reg [31:0] reg_dtmf_th;
    reg [31:0] reg_beep_inc;
    reg [31:0] reg_beep_ctrl;
    reg [31:0] reg_cw_inc;
    reg [31:0] reg_cw_ctrl;

    // Toggle CDC pulses from AXI -> iq_clk for one-shot triggers
    reg        axi_beep_tog;
    reg        axi_cw_trig_tog;
    reg        axi_cw_abort_tog;
    reg        axi_cw_we_tog;
    reg [4:0]  axi_cw_we_addr;
    reg [7:0]  axi_cw_we_data;

    // ------------------------------------------------------------------------
    // Dual-Clock (Gray-pointer) Async FIFOs:
    //   1. RX Audio FIFO: 512 x 16-bit (iq_clk write -> s_axi_aclk read)
    //   2. TX Audio FIFO: 512 x 16-bit (s_axi_aclk write -> iq_clk read)
    //   3. DTMF FIFO:      16 x  4-bit (iq_clk write -> s_axi_aclk read)
    // ------------------------------------------------------------------------
    function [9:0] bin2gray10;
        input [9:0] b;
        begin
            bin2gray10 = b ^ (b >> 1);
        end
    endfunction

    function [9:0] gray2bin10;
        input [9:0] g;
        integer j;
        begin
            gray2bin10[9] = g[9];
            for (j = 8; j >= 0; j = j - 1)
                gray2bin10[j] = gray2bin10[j+1] ^ g[j];
        end
    endfunction

    function [4:0] bin2gray5;
        input [4:0] b;
        begin
            bin2gray5 = b ^ (b >> 1);
        end
    endfunction

    function [4:0] gray2bin5;
        input [4:0] g;
        integer j;
        begin
            gray2bin5[4] = g[4];
            for (j = 3; j >= 0; j = j - 1)
                gray2bin5[j] = gray2bin5[j+1] ^ g[j];
        end
    endfunction

    // RX Audio FIFO (512 x 16)
    reg signed [15:0] rx_fifo_mem [0:511];
    reg [9:0] rx_wr_ptr_iq, rx_wr_gray_iq;
    reg [9:0] rx_wr_gray_s1, rx_wr_gray_s2;
    reg [9:0] rx_rd_ptr_ax, rx_rd_gray_ax;
    reg [9:0] rx_rd_gray_s1, rx_rd_gray_s2;

    wire [9:0] rx_wr_bin_ax  = gray2bin10(rx_wr_gray_s2);
    wire [9:0] rx_rd_bin_iq  = gray2bin10(rx_rd_gray_s2);
    wire [9:0] rx_lvl_ax     = rx_wr_bin_ax - rx_rd_ptr_ax;
    wire       rx_empty_ax   = (rx_lvl_ax == 10'd0);
    wire       rx_full_iq    = ((rx_wr_ptr_iq - rx_rd_bin_iq) >= 10'd511);

    // TX Audio FIFO (512 x 16)
    reg signed [15:0] tx_fifo_mem [0:511];
    reg [9:0] tx_wr_ptr_ax, tx_wr_gray_ax;
    reg [9:0] tx_wr_gray_s1, tx_wr_gray_s2;
    reg [9:0] tx_rd_ptr_iq, tx_rd_gray_iq;
    reg [9:0] tx_rd_gray_s1, tx_rd_gray_s2;

    wire [9:0] tx_wr_bin_iq  = gray2bin10(tx_wr_gray_s2);
    wire [9:0] tx_rd_bin_ax  = gray2bin10(tx_rd_gray_s2);
    wire [9:0] tx_lvl_ax     = tx_wr_ptr_ax - tx_rd_bin_ax;
    wire       tx_full_ax    = (tx_lvl_ax >= 10'd511);
    wire       tx_empty_iq   = (tx_wr_bin_iq == tx_rd_ptr_iq);

    // Hardware DTMF FIFO (16 x 4)
    reg [3:0] dtmf_fifo_mem [0:15];
    reg [4:0] dtmf_wr_ptr_iq, dtmf_wr_gray_iq;
    reg [4:0] dtmf_wr_gray_s1, dtmf_wr_gray_s2;
    reg [4:0] dtmf_rd_ptr_ax, dtmf_rd_gray_ax;
    reg [4:0] dtmf_rd_gray_s1, dtmf_rd_gray_s2;

    wire [4:0] dtmf_wr_bin_ax = gray2bin5(dtmf_wr_gray_s2);
    wire [4:0] dtmf_rd_bin_iq = gray2bin5(dtmf_rd_gray_s2);
    wire [4:0] dtmf_lvl_ax    = dtmf_wr_bin_ax - dtmf_rd_ptr_ax;
    wire       dtmf_empty_ax  = (dtmf_lvl_ax == 5'd0);
    wire       dtmf_full_iq   = ((dtmf_wr_ptr_iq - dtmf_rd_bin_iq) >= 5'd15);

    // ------------------------------------------------------------------------
    // CDC synchronizers: AXI -> iq_clk
    // ------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    reg [31:0] ctrl_s1, ctrl_iq;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [2:0]  beep_tog_s, cw_trig_tog_s, cw_abort_tog_s, cw_we_tog_s;

    wire core_en_iq      = ctrl_iq[0];
    wire ptt_req_iq      = ctrl_iq[1];
    wire bw_narrow_iq    = ctrl_iq[2];
    wire deemph_en_iq    = ctrl_iq[3];
    wire hpf_en_iq       = ctrl_iq[4];
    wire preemph_en_iq   = ctrl_iq[5];
    wire rx_ctcss_en_iq  = ctrl_iq[6];
    wire rx_dcs_en_iq    = ctrl_iq[7];
    wire rx_dcs_inv_iq   = ctrl_iq[8];
    wire tx_ctcss_en_iq  = ctrl_iq[9];
    wire tx_dcs_en_iq    = ctrl_iq[10];
    wire tx_dcs_inv_iq   = ctrl_iq[11];
    wire rev_burst_en_iq = ctrl_iq[12];
    wire dtmf_en_iq      = ctrl_iq[13];
    wire dtmf_mute_iq    = ctrl_iq[14];
    wire rx_port_sel_iq  = ctrl_iq[15];
    wire tx_port_sel_iq  = ctrl_iq[16];
    wire loopback_en_iq  = ctrl_iq[17];
    wire [1:0] cor_mode_iq = ctrl_iq[19:18];
    wire low_if_en_iq    = ctrl_iq[20];

    wire beep_trig_iq  = beep_tog_s[2]     ^ beep_tog_s[1];
    wire cw_trig_iq    = cw_trig_tog_s[2]  ^ cw_trig_tog_s[1];
    wire cw_abort_iq   = cw_abort_tog_s[2] ^ cw_abort_tog_s[1];
    wire cw_we_iq      = cw_we_tog_s[2]    ^ cw_we_tog_s[1];

    // ------------------------------------------------------------------------
    // DSP Subsystem Instantiations (iq_clk domain)
    // ------------------------------------------------------------------------
    wire signed [15:0] tx_i_iq, tx_q_iq;
    wire               tx_valid_iq;
    wire               tick_48k_iq;
    wire               ptt_active_iq, cw_busy_iq, beep_busy_iq;
    wire signed [15:0] sub_tone_iq, aux_tone_iq;
    wire               tx_fifo_rd_iq;

    // Select RX1, RX2, or internal TX->RX RF loopback
    wire signed [15:0] rx_sel_i = loopback_en_iq ? tx_i_iq : (rx_port_sel_iq ? rx2_i_in : rx1_i_in);
    wire signed [15:0] rx_sel_q = loopback_en_iq ? tx_q_iq : (rx_port_sel_iq ? rx2_q_in : rx1_q_in);
    wire               rx_sel_v = loopback_en_iq ? tx_valid_iq : rx_strobe_in;

    // Pass RX straight through to Maia-SDR / IIO waterfall unchanged!
    assign rx_i_out      = rx1_i_in;
    assign rx_q_out      = rx1_q_in;
    assign rx_strobe_out = rx_strobe_in;

    // 1. CIC Decimator + Channel LPF (1.536 MSPS -> 48 kSPS)
    wire signed [15:0] ch_i_48k, ch_q_48k;
    wire               ch_valid_48k;

    allstar_cic_decim u_cic_decim (
        .clk       (iq_clk),
        .rst_n     (iq_rst_n),
        .en        (core_en_iq),
        .bw_narrow (bw_narrow_iq),
        .low_if_en (low_if_en_iq),
        .re_in     (rx_sel_i),
        .im_in     (rx_sel_q),
        .strobe_in (rx_sel_v),
        .i_out     (ch_i_48k),
        .q_out     (ch_q_48k),
        .valid_out (ch_valid_48k)
    );

    // 2. CORDIC FM Demodulator + RSSI + Noise Squelch + De-emph + 300 Hz HPF + 8 kSPS decim
    wire signed [15:0] raw_8k_iq, voice_8k_iq;
    wire               valid_8k_iq;
    wire [15:0]        rssi_mag_iq, noise_lvl_iq, peak_dev_iq;
    wire               sql_open_iq;

    allstar_fm_demod u_fm_demod (
        .clk            (iq_clk),
        .rst_n          (iq_rst_n),
        .en             (core_en_iq),
        .deemph_en      (deemph_en_iq),
        .hpf_en         (hpf_en_iq),
        .rssi_open_th   (reg_sql_th[15:0]),
        .rssi_close_th  (reg_sql_th[31:16]),
        .noise_open_th  (reg_noise_th[15:0]),
        .noise_close_th (reg_noise_th[31:16]),
        .rx_gain_q8     (reg_rx_gain_dev[15:0]),
        .i_in           (ch_i_48k),
        .q_in           (ch_q_48k),
        .valid_in       (ch_valid_48k),
        .raw_8k         (raw_8k_iq),
        .voice_8k       (voice_8k_iq),
        .valid_8k       (valid_8k_iq),
        .rssi_mag       (rssi_mag_iq),
        .noise_lvl      (noise_lvl_iq),
        .peak_dev       (peak_dev_iq),
        .sql_open       (sql_open_iq)
    );

    // 3. Hardware CTCSS Goertzel & DCS Golay(23,12) Sub-Audible Decoder
    wire        ctcss_lock_iq, dcs_lock_iq;
    wire [31:0] ctcss_power_iq;

    allstar_ctcss_dcs u_ctcss_dcs (
        .clk             (iq_clk),
        .rst_n           (iq_rst_n),
        .en              (core_en_iq),
        .ctcss_en        (rx_ctcss_en_iq),
        .dcs_en          (rx_dcs_en_iq),
        .dcs_invert      (rx_dcs_inv_iq),
        .ctcss_coeff_q15 (reg_ctcss_coeff[17:0]),
        .ctcss_thresh    (reg_ctcss_th),
        .dcs_codeword    (reg_dcs_cfg[22:0]),
        .raw_8k          (raw_8k_iq),
        .valid_8k        (valid_8k_iq),
        .ctcss_lock      (ctcss_lock_iq),
        .dcs_lock        (dcs_lock_iq),
        .ctcss_power     (ctcss_power_iq)
    );

    // 4. Hardware 8-Tone Goertzel DTMF Decoder
    wire       dtmf_pulse_iq, dtmf_active_iq;
    wire [3:0] dtmf_digit_iq;

    allstar_dtmf_hw u_dtmf_hw (
        .clk         (iq_clk),
        .rst_n       (iq_rst_n),
        .en          (core_en_iq & dtmf_en_iq),
        .dtmf_thresh (reg_dtmf_th),
        .audio_8k    (voice_8k_iq),
        .valid_8k    (valid_8k_iq),
        .dtmf_pulse  (dtmf_pulse_iq),
        .dtmf_digit  (dtmf_digit_iq),
        .dtmf_active (dtmf_active_iq)
    );

    // Combined COR (Carrier Operated Relay) logic
    reg cor_active_iq;
    always @(*) begin
        case (cor_mode_iq)
            2'd0: cor_active_iq = sql_open_iq;
            2'd1: cor_active_iq = sql_open_iq & ctcss_lock_iq;
            2'd2: cor_active_iq = sql_open_iq & dcs_lock_iq;
            2'd3: cor_active_iq = 1'b1; // Open squelch / bench monitor
        endcase
    end

    // 5. Hardware CTCSS/DCS TX Encoder, Courtesy Beep DDS & Morse CW ID Engine
    allstar_tone_cw_gen u_tone_cw (
        .clk             (iq_clk),
        .rst_n           (iq_rst_n),
        .en              (core_en_iq),
        .tick_48k        (tick_48k_iq),
        .ptt_req         (ptt_req_iq),
        .tx_ctcss_en     (tx_ctcss_en_iq),
        .tx_dcs_en       (tx_dcs_en_iq),
        .tx_dcs_invert   (tx_dcs_inv_iq),
        .rev_burst_en    (rev_burst_en_iq),
        .ctcss_tx_inc    (reg_tx_ctcss_inc),
        .ctcss_tx_amp    (reg_tx_iq_scale[31:16]),
        .dcs_tx_codeword (reg_dcs_cfg[22:0]),
        .dcs_tx_amp      ({2'b00, reg_dcs_cfg[31:24], 6'd0}),
        .beep_trig       (beep_trig_iq),
        .beep_inc        (reg_beep_inc),
        .beep_amp        ({1'b0, reg_beep_ctrl[30:16]}),
        .beep_dur_ms     (reg_beep_ctrl[15:0]),
        .cw_buf_we       (cw_we_iq),
        .cw_buf_addr     (axi_cw_we_addr),
        .cw_buf_data     (axi_cw_we_data),
        .cw_len          (reg_cw_ctrl[29:24]),
        .cw_trig         (cw_trig_iq),
        .cw_abort        (cw_abort_iq),
        .cw_inc          (reg_cw_inc),
        .cw_amp          ({1'b0, reg_cw_ctrl[23:16], 7'd0}),
        .cw_dot_ms       (reg_cw_ctrl[15:0]),
        .ptt_active      (ptt_active_iq),
        .cw_busy         (cw_busy_iq),
        .beep_busy       (beep_busy_iq),
        .sub_out         (sub_tone_iq),
        .aux_out         (aux_tone_iq)
    );

    // 6. Hardware NBFM Modulator (8 kSPS -> 48 kSPS -> 1.536 MSPS I/Q)
    wire signed [15:0] tx_fifo_head_iq = tx_fifo_mem[tx_rd_ptr_iq[8:0]];

    allstar_fm_mod u_fm_mod (
        .clk              (iq_clk),
        .rst_n            (iq_rst_n),
        .en               (core_en_iq),
        .ptt_active       (ptt_active_iq),
        .ptt_voice_en     (ptt_req_iq),
        .preemph_en       (preemph_en_iq),
        .low_if_en        (low_if_en_iq),
        .dev_gain         (reg_rx_gain_dev[31:16]),
        .tx_iq_scale      (reg_tx_iq_scale[15:0]),
        .dac_rd_req       (dac_rd_req),
        .fifo_voice_data  (tx_fifo_head_iq),
        .fifo_voice_valid (!tx_empty_iq),
        .fifo_voice_rd    (tx_fifo_rd_iq),
        .sub_in           (sub_tone_iq),
        .aux_in           (aux_tone_iq),
        .tick_48k         (tick_48k_iq),
        .i_out            (tx_i_iq),
        .q_out            (tx_q_iq),
        .valid_out        (tx_valid_iq)
    );

    // Inline TX splice: bypass when disabled (core_en_iq == 0); drive TX1 or TX2 when enabled
    assign upack_rd_en   = core_en_iq ? 1'b0 : dac_rd_req;
    assign dac_i1_out    = !core_en_iq ? upack_i1_in : (!tx_port_sel_iq ? tx_i_iq : 16'sd0);
    assign dac_q1_out    = !core_en_iq ? upack_q1_in : (!tx_port_sel_iq ? tx_q_iq : 16'sd0);
    assign dac_i2_out    = !core_en_iq ? upack_i2_in : ( tx_port_sel_iq ? tx_i_iq : 16'sd0);
    assign dac_q2_out    = !core_en_iq ? upack_q2_in : ( tx_port_sel_iq ? tx_q_iq : 16'sd0);
    assign dac_valid_out = !core_en_iq ? upack_rd_valid : tx_valid_iq;

    // ------------------------------------------------------------------------
    // iq_clk FIFO write/read logic + TX underrun counter
    // ------------------------------------------------------------------------
    reg [15:0] tx_underrun_iq;

    always @(posedge iq_clk) begin
        if (!iq_rst_n) begin
            ctrl_s1         <= 32'd0;
            ctrl_iq         <= 32'd0;
            beep_tog_s      <= 3'd0;
            cw_trig_tog_s   <= 3'd0;
            cw_abort_tog_s  <= 3'd0;
            cw_we_tog_s     <= 3'd0;
            rx_wr_ptr_iq    <= 10'd0;
            rx_wr_gray_iq   <= 10'd0;
            rx_rd_gray_s1   <= 10'd0;
            rx_rd_gray_s2   <= 10'd0;
            tx_rd_ptr_iq    <= 10'd0;
            tx_rd_gray_iq   <= 10'd0;
            tx_wr_gray_s1   <= 10'd0;
            tx_wr_gray_s2   <= 10'd0;
            dtmf_wr_ptr_iq  <= 5'd0;
            dtmf_wr_gray_iq <= 5'd0;
            dtmf_rd_gray_s1 <= 5'd0;
            dtmf_rd_gray_s2 <= 5'd0;
            tx_underrun_iq  <= 16'd0;
        end else begin
            ctrl_s1        <= reg_ctrl;
            ctrl_iq        <= ctrl_s1;
            beep_tog_s     <= {beep_tog_s[1:0], axi_beep_tog};
            cw_trig_tog_s  <= {cw_trig_tog_s[1:0], axi_cw_trig_tog};
            cw_abort_tog_s <= {cw_abort_tog_s[1:0], axi_cw_abort_tog};
            cw_we_tog_s    <= {cw_we_tog_s[1:0], axi_cw_we_tog};

            rx_rd_gray_s1   <= rx_rd_gray_ax;
            rx_rd_gray_s2   <= rx_rd_gray_s1;
            tx_wr_gray_s1   <= tx_wr_gray_ax;
            tx_wr_gray_s2   <= tx_wr_gray_s1;
            dtmf_rd_gray_s1 <= dtmf_rd_gray_ax;
            dtmf_rd_gray_s2 <= dtmf_rd_gray_s1;

            // Push 8 kSPS RX voice audio into RX FIFO (muting audio when DTMF is active if enabled)
            if (core_en_iq && valid_8k_iq && !rx_full_iq) begin
                rx_fifo_mem[rx_wr_ptr_iq[8:0]] <= (dtmf_mute_iq && dtmf_active_iq) ? 16'sd0 : voice_8k_iq;
                rx_wr_ptr_iq  <= rx_wr_ptr_iq + 10'd1;
                rx_wr_gray_iq <= bin2gray10(rx_wr_ptr_iq + 10'd1);
            end

            // Pop 8 kSPS TX voice audio from TX FIFO
            if (tx_fifo_rd_iq && !tx_empty_iq) begin
                tx_rd_ptr_iq  <= tx_rd_ptr_iq + 10'd1;
                tx_rd_gray_iq <= bin2gray10(tx_rd_ptr_iq + 10'd1);
            end else if (core_en_iq && ptt_req_iq && tick_48k_iq && tx_empty_iq) begin
                if (tx_underrun_iq != 16'hFFFF) tx_underrun_iq <= tx_underrun_iq + 16'd1;
            end

            // Push hardware-decoded DTMF digits into 16-entry DTMF FIFO
            if (core_en_iq && dtmf_pulse_iq && !dtmf_full_iq) begin
                dtmf_fifo_mem[dtmf_wr_ptr_iq[3:0]] <= dtmf_digit_iq;
                dtmf_wr_ptr_iq  <= dtmf_wr_ptr_iq + 5'd1;
                dtmf_wr_gray_iq <= bin2gray5(dtmf_wr_ptr_iq + 5'd1);
            end
        end
    end

    // ------------------------------------------------------------------------
    // CDC synchronizers: iq_clk -> s_axi_aclk for live status bits
    // ------------------------------------------------------------------------
    reg [8:0] status_s1, status_ax;
    wire [8:0] status_iq = {beep_busy_iq, cw_busy_iq, dtmf_active_iq, cor_active_iq,
                            dcs_lock_iq, ctcss_lock_iq, sql_open_iq, ptt_active_iq, core_en_iq};

    // ------------------------------------------------------------------------
    // AXI4-Lite Slave Read/Write Logic (s_axi_aclk @ 100 MHz)
    // ------------------------------------------------------------------------
    reg        aw_hold, w_hold;
    /* verilator lint_off UNUSEDSIGNAL */
    reg [7:0]  aw_addr_reg;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [31:0] w_data_reg;

    wire do_write = aw_hold && w_hold && !s_axi_bvalid;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready    <= 1'b0;
            s_axi_wready     <= 1'b0;
            s_axi_bresp      <= 2'b00;
            s_axi_bvalid     <= 1'b0;
            s_axi_arready    <= 1'b0;
            s_axi_rdata      <= 32'd0;
            s_axi_rresp      <= 2'b00;
            s_axi_rvalid     <= 1'b0;
            aw_hold          <= 1'b0;
            w_hold           <= 1'b0;
            aw_addr_reg      <= 8'd0;
            w_data_reg       <= 32'd0;

            reg_ctrl         <= 32'd0;                  // Boot safely disabled / muted!
            reg_sql_th       <= {16'd150, 16'd250};     // Hardware-calibrated RSSI close/open hysteresis (AD9363A slow_attack)
            reg_noise_th     <= {16'd4000, 16'd2500};   // Default HF noise squelch thresholds
            reg_rx_gain_dev  <= {16'd27307, 16'd256};   // +/-5 kHz dev, 1.0x RX gain
            reg_tx_iq_scale  <= {16'd2200, 16'd16384};  // CTCSS amp + TX I/Q amplitude
            reg_ctcss_coeff  <= 32'd65334;              // 100.0 Hz PL default
            reg_ctcss_th     <= 32'd50000;
            reg_tx_ctcss_inc <= 32'd8947849;            // 100.0 Hz @ 48 kSPS
            reg_dcs_cfg      <= {8'd28, 1'b0, 23'h0};
            reg_dtmf_th      <= 32'd18000;
            reg_beep_inc     <= 32'd89478485;           // 1000 Hz @ 48 kSPS
            reg_beep_ctrl    <= {1'b0, 15'd4000, 16'd100};
            reg_cw_inc       <= 32'd71582788;           // 800 Hz @ 48 kSPS
            reg_cw_ctrl      <= {2'b00, 6'd0, 8'd32, 16'd60};

            axi_beep_tog     <= 1'b0;
            axi_cw_trig_tog  <= 1'b0;
            axi_cw_abort_tog <= 1'b0;
            axi_cw_we_tog    <= 1'b0;
            axi_cw_we_addr   <= 5'd0;
            axi_cw_we_data   <= 8'd0;

            rx_wr_gray_s1    <= 10'd0;
            rx_wr_gray_s2    <= 10'd0;
            rx_rd_ptr_ax     <= 10'd0;
            rx_rd_gray_ax    <= 10'd0;
            tx_wr_ptr_ax     <= 10'd0;
            tx_wr_gray_ax    <= 10'd0;
            tx_rd_gray_s1    <= 10'd0;
            tx_rd_gray_s2    <= 10'd0;
            dtmf_wr_gray_s1  <= 5'd0;
            dtmf_wr_gray_s2  <= 5'd0;
            dtmf_rd_ptr_ax   <= 5'd0;
            dtmf_rd_gray_ax  <= 5'd0;
            status_s1        <= 9'd0;
            status_ax        <= 9'd0;
        end else begin
            // Synchronize status & FIFO Gray pointers into AXI clock domain
            rx_wr_gray_s1   <= rx_wr_gray_iq;
            rx_wr_gray_s2   <= rx_wr_gray_s1;
            tx_rd_gray_s1   <= tx_rd_gray_iq;
            tx_rd_gray_s2   <= tx_rd_gray_s1;
            dtmf_wr_gray_s1 <= dtmf_wr_gray_iq;
            dtmf_wr_gray_s2 <= dtmf_wr_gray_s1;
            status_s1       <= status_iq;
            status_ax       <= status_s1;

            // AXI Write Address & Data handshake
            s_axi_awready <= (!aw_hold && s_axi_awvalid);
            if (!aw_hold && s_axi_awvalid) begin
                aw_hold     <= 1'b1;
                aw_addr_reg <= s_axi_awaddr;
            end
            s_axi_wready <= (!w_hold && s_axi_wvalid);
            if (!w_hold && s_axi_wvalid) begin
                w_hold     <= 1'b1;
                w_data_reg <= s_axi_wdata;
            end

            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            if (do_write) begin
                aw_hold      <= 1'b0;
                w_hold       <= 1'b0;
                s_axi_bvalid <= 1'b1;
                s_axi_bresp  <= 2'b00;

                if (|s_axi_wstrb) begin
                    case (aw_addr_reg[7:2])
                        6'h00: reg_ctrl         <= w_data_reg;
                        6'h04: reg_sql_th       <= w_data_reg;
                        6'h05: reg_noise_th     <= w_data_reg;
                        6'h08: reg_rx_gain_dev  <= w_data_reg;
                        6'h09: reg_tx_iq_scale  <= w_data_reg;
                        6'h0A: reg_ctcss_coeff  <= w_data_reg;
                        6'h0B: reg_ctcss_th     <= w_data_reg;
                        6'h0D: reg_tx_ctcss_inc <= w_data_reg;
                        6'h0E: reg_dcs_cfg      <= w_data_reg;
                        6'h0F: reg_dtmf_th      <= w_data_reg;
                        6'h12: begin
                            // Push 1 signed 16-bit PCM sample into TX Audio FIFO
                            if (!tx_full_ax) begin
                                tx_fifo_mem[tx_wr_ptr_ax[8:0]] <= w_data_reg[15:0];
                                tx_wr_ptr_ax  <= tx_wr_ptr_ax + 10'd1;
                                tx_wr_gray_ax <= bin2gray10(tx_wr_ptr_ax + 10'd1);
                            end
                        end
                        6'h13: reg_beep_inc <= w_data_reg;
                        6'h14: begin
                            reg_beep_ctrl <= {1'b0, w_data_reg[30:0]};
                            if (w_data_reg[31]) axi_beep_tog <= ~axi_beep_tog;
                        end
                        6'h15: reg_cw_inc <= w_data_reg;
                        6'h16: begin
                            reg_cw_ctrl <= {2'b00, w_data_reg[29:0]};
                            if (w_data_reg[31]) axi_cw_trig_tog  <= ~axi_cw_trig_tog;
                            if (w_data_reg[30]) axi_cw_abort_tog <= ~axi_cw_abort_tog;
                        end
                        6'h17: begin
                            axi_cw_we_addr <= w_data_reg[12:8];
                            axi_cw_we_data <= w_data_reg[7:0];
                            axi_cw_we_tog  <= ~axi_cw_we_tog;
                        end
                        6'h18: begin
                            // Soft-drain RX/DTMF read pointers on AXI side
                            if (w_data_reg[0]) begin
                                rx_rd_ptr_ax  <= rx_wr_bin_ax;
                                rx_rd_gray_ax <= bin2gray10(rx_wr_bin_ax);
                            end
                            if (w_data_reg[2]) begin
                                dtmf_rd_ptr_ax  <= dtmf_wr_bin_ax;
                                dtmf_rd_gray_ax <= bin2gray5(dtmf_wr_bin_ax);
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // AXI Read Address & Data handshake
            s_axi_arready <= (!s_axi_rvalid && s_axi_arvalid);
            if (!s_axi_rvalid && s_axi_arvalid) begin
                s_axi_rvalid <= 1'b1;
                s_axi_rresp  <= 2'b00;
                case (s_axi_araddr[7:2])
                    6'h00: s_axi_rdata <= reg_ctrl;
                    6'h01: s_axi_rdata <= {dtmf_lvl_ax[4:0], tx_lvl_ax[8:0], rx_lvl_ax[8:0], status_ax};
                    6'h02: s_axi_rdata <= MAGIC_VAL;
                    6'h03: s_axi_rdata <= VERSION_VAL;
                    6'h04: s_axi_rdata <= reg_sql_th;
                    6'h05: s_axi_rdata <= reg_noise_th;
                    6'h06: s_axi_rdata <= {noise_lvl_iq, rssi_mag_iq};
                    6'h07: s_axi_rdata <= {tx_underrun_iq, peak_dev_iq};
                    6'h08: s_axi_rdata <= reg_rx_gain_dev;
                    6'h09: s_axi_rdata <= reg_tx_iq_scale;
                    6'h0A: s_axi_rdata <= reg_ctcss_coeff;
                    6'h0B: s_axi_rdata <= reg_ctcss_th;
                    6'h0C: s_axi_rdata <= ctcss_power_iq;
                    6'h0D: s_axi_rdata <= reg_tx_ctcss_inc;
                    6'h0E: s_axi_rdata <= reg_dcs_cfg;
                    6'h0F: s_axi_rdata <= reg_dtmf_th;
                    6'h10: begin
                        if (!dtmf_empty_ax) begin
                            s_axi_rdata     <= {23'd0, 1'b1, 4'd0, dtmf_fifo_mem[dtmf_rd_ptr_ax[3:0]]};
                            dtmf_rd_ptr_ax  <= dtmf_rd_ptr_ax + 5'd1;
                            dtmf_rd_gray_ax <= bin2gray5(dtmf_rd_ptr_ax + 5'd1);
                        end else begin
                            s_axi_rdata <= 32'd0;
                        end
                    end
                    6'h11: begin
                        if (!rx_empty_ax) begin
                            s_axi_rdata   <= {15'd0, 1'b1, rx_fifo_mem[rx_rd_ptr_ax[8:0]]};
                            rx_rd_ptr_ax  <= rx_rd_ptr_ax + 10'd1;
                            rx_rd_gray_ax <= bin2gray10(rx_rd_ptr_ax + 10'd1);
                        end else begin
                            s_axi_rdata <= 32'd0;
                        end
                    end
                    6'h13: s_axi_rdata <= reg_beep_inc;
                    6'h14: s_axi_rdata <= reg_beep_ctrl;
                    6'h15: s_axi_rdata <= reg_cw_inc;
                    6'h16: s_axi_rdata <= reg_cw_ctrl;
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end

endmodule

`timescale 1ns / 1ps

// ============================================================================
// Top-Level DVB-T 2K QPSK RX PL Core (Tezuka Inline Slot Compatible)
// ============================================================================
// Drops directly into the Tezuka RX Channel-0 inline slot between
// mux_decim_{i,q} and cs12_8mux_chan0 / util_ad9361_adc_pack:
//   - enable == 0 (bypass): passes raw 16-bit I/Q untouched for iio_readdev
//   - enable == 1, hw_fec_en == 0 (legacy soft-bit RX):
//       gi_sync -> [external Xilinx 2K xfft IP] -> pilot_eq ->
//       sym_deinterleaver -> packed 32-bit 8-bit soft bits {Y1, X1, Y0, X0}
//   - enable == 1, hw_fec_en == 1 (Phase 2 full hardware FEC RX):
//       ... -> sym_deinterleaver -> dvbt_rx_fec (Depunc + K=7 Viterbi +
//       0x47/0xB8 Sync + Forney I=12,M=17 + RS(204,188) + PRBS) ->
//       packed 32-bit 188-byte MPEG-TS stream (47 words/pkt, {B3,B2,B1,B0})
// ============================================================================

module dvbt_rx_core #(
    parameter integer ENABLE_HW_FEC     = 1,
    parameter integer FFT_IN_BITREV     = 0,
    parameter integer ENABLE_DVBT_DEMOD = 1,
    parameter integer SYMD_LLR_BITS     = 8
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        fec_clk,      // HW FEC decoder clock (see dvbt_rx_fec.v)
    input  wire        fec_clk_ok,   // fec_clk running (MMCM locked)

    // Control inputs (from AXI-Lite control register)
    input  wire        enable,       // 0 = raw IQ bypass, 1 = DVB-T RX
    input  wire [1:0]  gi_sel,       // 00=1/32, 01=1/16, 10=1/8, 11=1/4
    input  wire        decim3_en,    // 0 = 1x (6 MHz @ 6.857M), 1 = 3x FIR (2 MHz @ 2.286M)
    input  wire [1:0]  nb_div,       // 0=1x, 1=2x, 2=4x, 3=8x HB decimator ahead of decim3_fir
    input  wire [1:0]  sp_smooth,    // pilot channel-estimate smoothing: 0=off, 1/2/3 = 3/5/7 taps
    input  wire        hw_fec_en,    // 0 = soft-bit DMA, 1 = HW FEC 188B MPEG-TS DMA
    input  wire [2:0]  fec_code,     // 0..4 = Rate 1/2, 2/3, 3/4, 5/6, 7/8
    input  wire        fec_auto,     // 1 = auto-search all code rates while unlocked
    input  wire [1:0]  constel,      // 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM (3 = QPSK)
    input  wire        t2_rx_en,     // 0 = DVB-T RX, 1 = DVB-T2 2K P1-locked HW FFT streamer
    input  wire [2:0]  t2_gi_sel,    // DVB-T2 GI: 0=1/32, 1=1/16, 2=1/8, 3=1/4, 4=1/128, 5=19/256, 6=19/128
    input  wire [1:0]  ntsc_mode,    // 0=DVB-T/T2, 1=FPGA AM-VSB RX DSP, 2=FPGA FM-ATV RX DSP
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0] ntsc_cfg,     // [0]=invert, [1]=aud_en, [2]=fm_notch_en, [15:8]=aud_decim, [31:16]=fm_a0
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [31:0] ntsc_vc_w0,   // Nominal AM-VSB visual-carrier NCO step
    input  wire [31:0] ntsc_aud_w0,  // Sound-subcarrier NCO step
    input  wire [31:0] ntsc_trap1,   // {im[15:0], re[15:0]} Q14 sound trap stage 1
    input  wire [31:0] ntsc_trap2,   // {im[15:0], re[15:0]} Q14 sound trap stage 2

    // Baseband RX IQ input (from mux_decim_{i,q})
    input  wire        in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,

    // Output to util_ad9361_adc_pack -> axi_ad9361_adc_dma
    // Bypass: raw 16-bit I/Q; Soft-bit: {Y1,X1,Y0,X0}; HW FEC: {B3,B2,B1,B0} TS
    output wire        out_valid,
    output wire [15:0] out_i,
    output wire [15:0] out_q,

    // External 2K FFT AXI4-Stream interface (connects to Xilinx xfft v9.1 IP)
    output wire        m_axis_fft_tvalid,
    output wire [31:0] m_axis_fft_tdata,
    output wire        m_axis_fft_tlast,

    input  wire        s_axis_fft_tvalid,
    input  wire [31:0] s_axis_fft_tdata,
    input  wire        s_axis_fft_tlast,

    // Status / telemetry (to AXI-Lite status registers)
    output wire        gi_locked,
    output wire        eq_locked,
    output wire signed [31:0] cfo_phase_inc,
    output wire signed [6:0]  icfo_shift,
    output wire [1:0]  l_mod4,
    output wire [4:0]  agc_shift,
    output wire [31:0] corr_peak_mag,
    output wire [31:0] sym_count,
    // MER telemetry from pilot_eq
    output wire [31:0] mer_sum_zz,
    output wire [31:0] mer_sum_zh,
    output wire [31:0] mer_sum_hh,
    output wire [15:0] mer_count,
    // TPS telemetry from pilot_eq
    output wire [67:0] tps_bits,
    output wire [6:0]  tps_weak,
    output wire [15:0] tps_count,

    // Hardware FEC status / telemetry
    output wire        ts_locked,
    output wire [2:0]  active_fec_code,
    output wire [2:0]  active_punc_phase,
    output wire        fec_fifo_overflow,
    output wire [31:0] ts_ok_pkts,
    output wire [31:0] ts_bad_pkts,
    output wire [31:0] ts_rs_fixes,

    // Always-on ETSI EN 302 755 DVB-T2 P1 Preamble Detector telemetry
    output wire        t2_p1_detected,
    output wire [14:0] t2_p1_peak_norm,
    output wire [15:0] t2_p1_count,
    output wire [31:0] t2_p1_cfo_vec,

    // Live 54-bin in-band channel tilt & per-bin MER tap (iq_clk -> TDP BRAM Port A)
    output wire        ch_tap_we,
    output wire [7:0]  ch_tap_addr,
    output wire [31:0] ch_tap_wdata,
    output wire [15:0] ch_tap_seq,

    // FPGA Analog NTSC RX DSP 16 kHz packed PCM audio & live status
    output wire        ntsc_aud_valid,
    output wire [31:0] ntsc_aud_word,
    output wire        ntsc_vc_locked,
    output wire [11:0] ntsc_iq_peak
);

    wire        ntsc_active = enable && (ntsc_mode != 2'd0);
    wire        core_rst_n  = rst_n & enable & ~ntsc_active;

    // Optional FPGA Analog NTSC (AM-VSB & FM-ATV) Hardware RX Baseband & Audio Demodulator
    wire        ntsc_out_valid;
    wire [15:0] ntsc_out_i;
    wire [15:0] ntsc_out_q;

    ntsc_rx_dsp u_ntsc_rx_dsp (
        .clk            (clk),
        .rst_n          (rst_n & enable),
        .ntsc_mode      (ntsc_mode),
        .cfg_invert     (ntsc_cfg[0]),
        .cfg_aud_en     (ntsc_cfg[1]),
        .cfg_fm_notch_en(ntsc_cfg[2]),
        .cfg_aud_decim  (ntsc_cfg[15:8]),
        .cfg_fm_a0      ($signed(ntsc_cfg[31:16])),
        .cfg_vc_w0      ($signed(ntsc_vc_w0)),
        .cfg_aud_w0     (ntsc_aud_w0),
        .cfg_trap1      (ntsc_trap1),
        .cfg_trap2      (ntsc_trap2),
        .in_valid       (in_valid),
        .in_i           (in_i),
        .in_q           (in_q),
        .out_valid      (ntsc_out_valid),
        .out_i          (ntsc_out_i),
        .out_q          (ntsc_out_q),
        .aud_word_valid (ntsc_aud_valid),
        .aud_word_data  (ntsc_aud_word),
        .vc_locked      (ntsc_vc_locked),
        .iq_peak_out    (ntsc_iq_peak)
    );

    // Optional narrowband 2x/4x/8x Half-Band decimator (0 BRAM, 6 DSP) ahead of 3x FIR
    wire               nb_out_valid;
    wire signed [15:0] nb_out_i;
    wire signed [15:0] nb_out_q;

    nb_decim_hb u_nb_decim_hb (
        .clk       (clk),
        .rst_n     (core_rst_n),
        .nb_div    (nb_div),
        .in_valid  (in_valid),
        .in_i      (in_i),
        .in_q      (in_q),
        .out_valid (nb_out_valid),
        .out_i     (nb_out_i),
        .out_q     (nb_out_q)
    );

    // Optional inline 41-tap symmetric 3x FIR decimator (6.857 -> 2.286 MSPS)
    wire        gi_in_valid;
    wire signed [15:0] gi_in_i;
    wire signed [15:0] gi_in_q;

    decim3_fir u_decim3_fir (
        .clk       (clk),
        .rst_n     (core_rst_n),
        .decim3_en (decim3_en),
        .in_valid  (nb_out_valid),
        .in_i      (nb_out_i),
        .in_q      (nb_out_q),
        .out_valid (gi_in_valid),
        .out_i     (gi_in_i),
        .out_q     (gi_in_q)
    );

    // Block 1: GI Sync & Fractional CFO Corrector (DVB-T mode, omitted when ENABLE_DVBT_DEMOD=0)
    wire        dvbt_fft_tvalid;
    wire [31:0] dvbt_fft_tdata;
    wire        dvbt_fft_tlast;
    wire signed [1:0] eq_cp_wrap_step;

    generate
        if (ENABLE_DVBT_DEMOD != 0) begin : gen_gi_sync
            gi_sync #(
                .N_FFT(2048)
            ) u_gi_sync (
                .clk           (clk),
                .rst_n         (core_rst_n & ~t2_rx_en),
                .gi_sel        (gi_sel),
                .cp_wrap_step  (eq_cp_wrap_step),
                .in_valid      (gi_in_valid),
                .in_i          (gi_in_i),
                .in_q          (gi_in_q),
                .m_axis_tvalid (dvbt_fft_tvalid),
                .m_axis_tdata  (dvbt_fft_tdata),
                .m_axis_tlast  (dvbt_fft_tlast),
                /* verilator lint_off PINCONNECTEMPTY */
                .sym_start     (),
                /* verilator lint_on PINCONNECTEMPTY */
                .locked        (gi_locked),
                .cfo_phase_inc (cfo_phase_inc),
                .corr_peak_mag (corr_peak_mag),
                .sym_count     (sym_count)
            );
        end else begin : gen_no_gi_sync
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_gi_sel = ^gi_sel;
            /* verilator lint_on UNUSEDSIGNAL */
            assign dvbt_fft_tvalid = 1'b0;
            assign dvbt_fft_tdata  = 32'd0;
            assign dvbt_fft_tlast  = 1'b0;
            assign gi_locked       = 1'b0;
            assign cfo_phase_inc   = 32'sd0;
            assign corr_peak_mag   = 32'd0;
            assign sym_count       = 32'd0;
        end
    endgenerate

    // Block 1b: Always-On ETSI EN 302 755 DVB-T2 P1 Preamble Hardware Detector
    // Runs whenever core is enabled (works identically for 6 MHz 1x and 2 MHz 3x!)
    wire t2_p1_pulse;
    dvbt2_p1_sync u_dvbt2_p1_sync (
        .clk          (clk),
        .rst_n        (core_rst_n),
        .in_valid     (gi_in_valid),
        .in_i         (gi_in_i),
        .in_q         (gi_in_q),
        .p1_pulse     (t2_p1_pulse),
        .p1_detected  (t2_p1_detected),
        .p1_peak_norm (t2_p1_peak_norm),
        .p1_count     (t2_p1_count),
        .p1_cfo_vec   (t2_p1_cfo_vec)
    );

    // Block 1c: DVB-T2 2K P1-Locked OFDM Symbol Framer & Natural-Order Carrier Streamer
    // Delays gi_in by 32 samples so p1_pulse (~24 samples after P1 end) arrives 8 samples BEFORE P2[0]!
    reg [31:0] t2_dly [0:31];
    reg [4:0]  t2_dly_ptr;
    reg [31:0] t2_dly_out;
    integer t2i;
    initial begin
        for (t2i = 0; t2i < 32; t2i = t2i + 1) t2_dly[t2i] = 32'd0;
    end

    reg [9:0] t2_gi_len;
    always @(*) begin
        case (t2_gi_sel)
            3'd0:    t2_gi_len = 10'd64;  // 1/32
            3'd1:    t2_gi_len = 10'd128; // 1/16
            3'd2:    t2_gi_len = 10'd256; // 1/8
            3'd3:    t2_gi_len = 10'd512; // 1/4
            3'd4:    t2_gi_len = 10'd16;  // 1/128
            3'd5:    t2_gi_len = 10'd152; // 19/256
            3'd6:    t2_gi_len = 10'd304; // 19/128
            default: t2_gi_len = 10'd64;
        endcase
    end

    // T2 RX Framer FSM: IDLE -> SKIP -> FEED (never aborts in-flight 2048-sample xfft!)
    // Safe CP backoff = min(GI/4, 16) centers FFT window inside CP for +/-16-sample jitter immunity.
    wire [4:0]  t2_backoff     = (t2_gi_len >= 10'd64) ? 5'd16 : {1'b0, t2_gi_len[5:2]};
    wire [10:0] t2_skip_target = 11'd8 + {1'b0, t2_gi_len} - {6'd0, t2_backoff};
    wire [11:0] t2_max_adv     = {2'b00, t2_gi_len} - 12'd1;

    localparam [1:0] T2F_IDLE = 2'd0;
    localparam [1:0] T2F_SKIP = 2'd1;
    localparam [1:0] T2F_FEED = 2'd2;
    reg [1:0]  t2f_state;
    reg [10:0] t2f_cnt;
    reg        t2f_fft_valid;
    reg [31:0] t2f_fft_data;
    reg        t2f_fft_last;
    reg [11:0] t2f_sym_idx;
    reg        t2_p1_pend;
    reg [10:0] t2_p1_skip;
    reg [11:0] t2_p1_late;

    // Track whether each in-flight FFT symbol is sym 0 (8-deep FIFO avoids wrap on pipelined xfft)
    reg [7:0]  t2_is_first_q;
    reg [11:0] t2_sym_idx_q [0:7];
    reg [2:0]  t2_q_wr, t2_q_rd;

    // Ping-pong 4096x32 full-precision FFT output reorder BRAM (bit-reversed xfft -> natural k=0..1704)
    (* ram_style = "block" *) reg [31:0] t2_fft_mem [0:4095];
    initial begin
        for (t2i = 0; t2i < 4096; t2i = t2i + 1) t2_fft_mem[t2i] = 32'd0;
    end
    reg        t2_wr_bank;
    reg [10:0] t2_wr_cnt;
    wire [10:0] t2_wr_bin = (FFT_IN_BITREV != 0)
        ? {t2_wr_cnt[0], t2_wr_cnt[1], t2_wr_cnt[2], t2_wr_cnt[3], t2_wr_cnt[4], t2_wr_cnt[5],
           t2_wr_cnt[6], t2_wr_cnt[7], t2_wr_cnt[8], t2_wr_cnt[9], t2_wr_cnt[10]}
        : t2_wr_cnt;

    reg        t2_rd_bank;
    reg        t2_rd_active;
    reg [10:0] t2_rd_k;        // 0 = header word, 1..1705 = carriers k=0..1704
    reg [1:0]  t2_banks_ready;
    reg [31:0] t2_mem_rd_data;
    reg        t2_out_valid;
    reg [15:0] t2_out_i;
    reg [15:0] t2_out_q;
    reg        t2_rd_p1_valid;
    reg        t2_rd_p1_hdr;
    reg [31:0] t2_rd_p1_hdr_word;

    wire        peq_fft_wr_en;
    wire [11:0] peq_fft_wr_addr;
    wire [31:0] peq_fft_wr_data;
    wire [11:0] peq_fft_rd_addr;

    wire [10:0] t2_rd_bin = (t2_rd_k + 11'd172) ^ 11'd1024;
    wire        t2_fft_wr_done = t2_rx_en && s_axis_fft_tvalid && (s_axis_fft_tlast || (t2_wr_cnt == 11'd2047));
    wire        t2_rd_done     = t2_rd_active && (t2_rd_k == 11'd1705);

    // Single shared 4096x32 FFT output BRAM (-4 RAMB36): DVB-T pilot_eq (t2_rx_en=0) & DVB-T2 (t2_rx_en=1)
    wire        shared_fft_wr_en   = t2_rx_en ? (core_rst_n && s_axis_fft_tvalid) : peq_fft_wr_en;
    wire [11:0] shared_fft_wr_addr = t2_rx_en ? {t2_wr_bank, t2_wr_bin}           : peq_fft_wr_addr;
    wire [31:0] shared_fft_wr_data = t2_rx_en ? s_axis_fft_tdata                  : peq_fft_wr_data;
    wire [11:0] shared_fft_rd_addr = t2_rx_en ? {t2_rd_bank, t2_rd_bin}           : peq_fft_rd_addr;
    wire        shared_fft_rd_en   = t2_rx_en ? (core_rst_n && t2_rd_active && (t2_rd_k < 11'd1705)) : 1'b1;

    always @(posedge clk) begin
        if (shared_fft_wr_en)
            t2_fft_mem[shared_fft_wr_addr] <= shared_fft_wr_data;
        if (shared_fft_rd_en)
            t2_mem_rd_data <= t2_fft_mem[shared_fft_rd_addr];
    end

    always @(posedge clk) begin
        if (!core_rst_n || !t2_rx_en) begin
            t2_dly_ptr       <= 5'd0;
            t2_dly_out       <= 32'd0;
            t2f_state        <= T2F_IDLE;
            t2f_cnt          <= 11'd0;
            t2f_fft_valid    <= 1'b0;
            t2f_fft_data     <= 32'd0;
            t2f_fft_last     <= 1'b0;
            t2f_sym_idx      <= 12'd0;
            t2_p1_pend       <= 1'b0;
            t2_p1_skip       <= 11'd0;
            t2_p1_late       <= 12'd0;
            t2_is_first_q    <= 8'd0;
            t2_sym_idx_q[0]  <= 12'd0; t2_sym_idx_q[1] <= 12'd0;
            t2_sym_idx_q[2]  <= 12'd0; t2_sym_idx_q[3] <= 12'd0;
            t2_sym_idx_q[4]  <= 12'd0; t2_sym_idx_q[5] <= 12'd0;
            t2_sym_idx_q[6]  <= 12'd0; t2_sym_idx_q[7] <= 12'd0;
            t2_q_wr          <= 3'd0;
            t2_q_rd          <= 3'd0;
            t2_wr_bank       <= 1'b0;
            t2_wr_cnt        <= 11'd0;
            t2_rd_bank       <= 1'b0;
            t2_rd_active     <= 1'b0;
            t2_rd_k          <= 11'd0;
            t2_banks_ready   <= 2'd0;
            t2_rd_p1_valid   <= 1'b0;
            t2_rd_p1_hdr     <= 1'b0;
            t2_rd_p1_hdr_word <= 32'd0;
            t2_out_valid     <= 1'b0;
            t2_out_i         <= 16'd0;
            t2_out_q         <= 16'd0;
        end else begin
            t2f_fft_valid <= 1'b0;
            t2f_fft_last  <= 1'b0;

            if (gi_in_valid) begin
                t2_dly_out         <= t2_dly[t2_dly_ptr];
                t2_dly[t2_dly_ptr] <= {gi_in_q, gi_in_i};
                t2_dly_ptr         <= t2_dly_ptr + 5'd1;
            end

            // Zero-abort P1 resync: never truncate an in-flight 2048-sample xfft frame!
            // If P1 arrives during IDLE/SKIP, jump straight to SKIP(t2_skip_target).
            // If P1 arrives during FEED (e.g. dummy sym during P1), latch t2_p1_pend and let
            // xfft receive all 2048 samples cleanly, then align P2[0] (and absorb any negative
            // SFO / early-P1 late count across subsequent GI skips).
            if (t2_p1_pulse && (t2f_state != T2F_FEED)) begin
                t2f_state   <= T2F_SKIP;
                t2f_cnt     <= t2_skip_target;
                t2f_sym_idx <= 12'd0;
                t2_p1_pend  <= 1'b0;
                t2_p1_skip  <= 11'd0;
                t2_p1_late  <= 12'd0;
            end else begin
                if (t2_p1_pulse && (t2f_state == T2F_FEED)) begin
                    t2_p1_pend <= 1'b1;
                    t2_p1_skip <= t2_skip_target;
                    t2_p1_late <= 12'd0;
                end

                if (gi_in_valid) begin
                    case (t2f_state)
                        T2F_SKIP: begin
                            if (t2f_cnt <= 11'd1) begin
                                t2f_state <= T2F_FEED;
                                t2f_cnt   <= 11'd0;
                            end else begin
                                t2f_cnt <= t2f_cnt - 11'd1;
                            end
                        end
                        T2F_FEED: begin
                            t2f_fft_valid <= 1'b1;
                            t2f_fft_data  <= t2_dly_out;
                            t2f_fft_last  <= (t2f_cnt == 11'd2047);
                            if (t2f_cnt == 11'd0) begin
                                t2_is_first_q[t2_q_wr] <= (t2f_sym_idx == 12'd0);
                                t2_sym_idx_q[t2_q_wr]  <= t2f_sym_idx;
                                t2_q_wr                <= t2_q_wr + 3'd1;
                            end
                            if (t2f_cnt == 11'd2047) begin
                                if (t2_p1_pulse) begin
                                    t2_p1_pend  <= 1'b0;
                                    t2_p1_skip  <= 11'd0;
                                    t2_p1_late  <= 12'd0;
                                    t2f_sym_idx <= 12'd0;
                                    t2f_state   <= T2F_SKIP;
                                    t2f_cnt     <= t2_skip_target;
                                end else if (t2_p1_pend) begin
                                    t2_p1_pend  <= 1'b0;
                                    t2_p1_skip  <= 11'd0;
                                    t2f_sym_idx <= 12'd0;
                                    if (t2_p1_skip > 11'd1) begin
                                        t2f_state  <= T2F_SKIP;
                                        t2f_cnt    <= t2_p1_skip - 11'd1;
                                        t2_p1_late <= 12'd0;
                                    end else if (t2_p1_skip == 11'd1) begin
                                        t2f_state  <= T2F_FEED;
                                        t2f_cnt    <= 11'd0;
                                        t2_p1_late <= 12'd0;
                                    end else begin
                                        t2f_state  <= T2F_FEED;
                                        t2f_cnt    <= 11'd0;
                                        t2_p1_late <= (t2_p1_late < 12'd4095) ? (t2_p1_late + 12'd1) : 12'd4095;
                                    end
                                end else begin
                                    t2f_sym_idx <= t2f_sym_idx + 12'd1;
                                    t2f_state   <= T2F_SKIP;
                                    if (t2_p1_late == 12'd0) begin
                                        t2f_cnt <= {1'b0, t2_gi_len};
                                    end else if (t2_p1_late <= t2_max_adv) begin
                                        t2f_cnt    <= {1'b0, t2_gi_len} - t2_p1_late[10:0];
                                        t2_p1_late <= 12'd0;
                                    end else begin
                                        t2f_cnt    <= 11'd1;
                                        t2_p1_late <= t2_p1_late - t2_max_adv;
                                    end
                                end
                            end else begin
                                t2f_cnt <= t2f_cnt + 11'd1;
                                if (t2_p1_pend && !t2_p1_pulse) begin
                                    if (t2_p1_skip > 11'd0)
                                        t2_p1_skip <= t2_p1_skip - 11'd1;
                                    else if (t2_p1_late < 12'd4095)
                                        t2_p1_late <= t2_p1_late + 12'd1;
                                end
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // Capture FFT outputs into ping-pong reorder BRAM
            if (s_axis_fft_tvalid) begin
                if (s_axis_fft_tlast || (t2_wr_cnt == 11'd2047)) begin
                    t2_wr_cnt  <= 11'd0;
                    t2_wr_bank <= ~t2_wr_bank;
                end else begin
                    t2_wr_cnt <= t2_wr_cnt + 11'd1;
                end
            end

            case ({t2_fft_wr_done, t2_rd_done})
                2'b10: if (t2_banks_ready < 2'd2) t2_banks_ready <= t2_banks_ready + 2'd1;
                2'b01: if (t2_banks_ready > 2'd0) t2_banks_ready <= t2_banks_ready - 2'd1;
                default: ;
            endcase

            // Stream 1 header word (0xD2F2_...) + 1705 natural-order IQ carriers -> DMA
            t2_rd_p1_valid <= 1'b0;
            if (!t2_rd_active) begin
                if (t2_banks_ready > 2'd0) begin
                    t2_rd_active   <= 1'b1;
                    t2_rd_k        <= 11'd0;
                    t2_q_rd        <= t2_q_rd + 3'd1;
                    // Emit header immediately on next pipeline cycle
                    t2_rd_p1_valid    <= 1'b1;
                    t2_rd_p1_hdr      <= 1'b1;
                    t2_rd_p1_hdr_word <= {16'hD2F2, t2_is_first_q[t2_q_rd], 3'b000, t2_sym_idx_q[t2_q_rd]};
                end
            end else begin
                if (t2_rd_k < 11'd1705) begin
                    t2_rd_p1_valid <= 1'b1;
                    t2_rd_p1_hdr   <= 1'b0;
                    t2_rd_k        <= t2_rd_k + 11'd1;
                end else begin
                    t2_rd_active <= 1'b0;
                    t2_rd_bank   <= ~t2_rd_bank;
                end
            end

            t2_out_valid <= t2_rd_p1_valid;
            if (t2_rd_p1_valid) begin
                if (t2_rd_p1_hdr) begin
                    t2_out_i <= t2_rd_p1_hdr_word[15:0];
                    t2_out_q <= t2_rd_p1_hdr_word[31:16];
                end else begin
                    t2_out_i <= t2_mem_rd_data[15:0];
                    t2_out_q <= t2_mem_rd_data[31:16];
                end
            end
        end
    end

    // Shared 2K FFT input mux (DVB-T vs DVB-T2 RX)
    assign m_axis_fft_tvalid = t2_rx_en ? t2f_fft_valid : dvbt_fft_tvalid;
    assign m_axis_fft_tdata  = t2_rx_en ? t2f_fft_data  : dvbt_fft_tdata;
    assign m_axis_fft_tlast  = t2_rx_en ? t2f_fft_last  : dvbt_fft_tlast;

    // Block 3 & 4: DVB-T Pilot Equalizer + Symbol De-Interleaver (omitted when ENABLE_DVBT_DEMOD=0)
    wire        soft_out_valid;
    wire [15:0] soft_out_i;
    wire [15:0] soft_out_q;
    wire        grp_valid;
    wire [47:0] grp_llr;

    generate
        if (ENABLE_DVBT_DEMOD != 0) begin : gen_dvbt_demod
            wire        eq_valid;
            wire signed [7:0] eq_re;
            wire signed [7:0] eq_im;
            wire [47:0] eq_llr;
            wire [10:0] eq_q;
            wire        eq_sym_odd;
            wire        eq_last;
            /* verilator lint_off UNUSEDSIGNAL */
            wire [1:0]  grp_constel;
            wire [15:0] unused_eq_soft = {eq_re, eq_im};
            /* verilator lint_on UNUSEDSIGNAL */

            pilot_eq #(
                .FFT_IN_BITREV   (FFT_IN_BITREV),
                .USE_EXT_FFT_MEM (1)
            ) u_pilot_eq (
                .clk           (clk),
                .rst_n         (core_rst_n & ~t2_rx_en),
                .gi_locked     (gi_locked),
                .sp_smooth     (sp_smooth),
                .constel       (constel),
                .llr_hi_rate   (fec_code >= 3'd2),
                .s_axis_tvalid (s_axis_fft_tvalid),
                .s_axis_tdata  (s_axis_fft_tdata),
                .s_axis_tlast  (s_axis_fft_tlast),
                .out_valid     (eq_valid),
                .out_re        (eq_re),
                .out_im        (eq_im),
                .out_llr       (eq_llr),
                .out_q         (eq_q),
                .out_sym_odd   (eq_sym_odd),
                .out_last      (eq_last),
                .eq_locked     (eq_locked),
                .icfo_shift    (icfo_shift),
                .l_mod4_out    (l_mod4),
                .agc_shift_out (agc_shift),
                .mer_sum_zz    (mer_sum_zz),
                .mer_sum_zh    (mer_sum_zh),
                .mer_sum_hh    (mer_sum_hh),
                .mer_count     (mer_count),
                .tps_bits      (tps_bits),
                .tps_weak      (tps_weak),
                .tps_count     (tps_count),
                .cp_wrap_step  (eq_cp_wrap_step),
                .ch_tap_we     (ch_tap_we),
                .ch_tap_addr   (ch_tap_addr),
                .ch_tap_wdata  (ch_tap_wdata),
                .ch_tap_seq    (ch_tap_seq),
                .ext_fft_wr_en   (peq_fft_wr_en),
                .ext_fft_wr_addr (peq_fft_wr_addr),
                .ext_fft_wr_data (peq_fft_wr_data),
                .ext_fft_rd_addr (peq_fft_rd_addr),
                .ext_fft_rd_data (t2_mem_rd_data)
            );

            sym_deinterleaver #(
                .LLR_BITS    (SYMD_LLR_BITS)
            ) u_sym_deinterleaver (
                .clk         (clk),
                .rst_n       (core_rst_n),
                .constel     (constel),
                .in_valid    (eq_valid),
                .in_llr      (eq_llr),
                .in_q        (eq_q),
                .in_sym_odd  (eq_sym_odd),
                .in_last     (eq_last),
                .out_valid   (soft_out_valid),
                .out_i       (soft_out_i),
                .out_q       (soft_out_q),
                .grp_valid   (grp_valid),
                .grp_llr     (grp_llr),
                .grp_constel (grp_constel)
            );
        end else begin : gen_no_dvbt_demod
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_demod_cfg = (^sp_smooth) ^ (^constel);
            /* verilator lint_on UNUSEDSIGNAL */
            assign peq_fft_wr_en   = 1'b0;
            assign peq_fft_wr_addr = 12'd0;
            assign peq_fft_wr_data = 32'd0;
            assign peq_fft_rd_addr = 12'd0;
            assign soft_out_valid  = 1'b0;
            assign soft_out_i      = 16'd0;
            assign soft_out_q      = 16'd0;
            assign grp_valid       = 1'b0;
            assign eq_cp_wrap_step = 2'sd0;
            assign grp_llr        = 48'd0;
            assign eq_locked      = 1'b0;
            assign icfo_shift     = 7'sd0;
            assign l_mod4         = 2'd0;
            assign agc_shift      = 5'd0;
            assign mer_sum_zz     = 32'd0;
            assign mer_sum_zh     = 32'd0;
            assign mer_sum_hh     = 32'd0;
            assign mer_count      = 16'd0;
            assign tps_bits       = 68'd0;
            assign tps_weak       = 7'd0;
            assign tps_count      = 16'd0;
            assign ch_tap_we      = 1'b0;
            assign ch_tap_addr    = 8'd0;
            assign ch_tap_wdata   = 32'd0;
            assign ch_tap_seq     = 16'd0;
        end
    endgenerate

    // Block 5: Optional Phase 2 Full Hardware RX FEC (Depunc -> Viterbi -> Sync/Forney -> RS204 -> PRBS)
    wire        fec_out_valid;
    wire [15:0] fec_out_i;
    wire [15:0] fec_out_q;
    wire        use_hw_fec;

    generate
        if (ENABLE_HW_FEC != 0) begin : gen_hw_fec
            assign use_hw_fec = hw_fec_en;
            dvbt_rx_fec u_dvbt_rx_fec (
                .clk               (clk),
                .rst_n             (core_rst_n & hw_fec_en),
                .fec_clk           (fec_clk),
                .fec_clk_ok        (fec_clk_ok),
                .fec_code_cfg      (fec_code),
                .fec_auto          (fec_auto),
                .constel           (constel),
                .in_valid          (grp_valid),
                .in_grp            (grp_llr),
                .out_valid         (fec_out_valid),
                .out_i             (fec_out_i),
                .out_q             (fec_out_q),
                .ts_locked         (ts_locked),
                .active_fec_code   (active_fec_code),
                .active_punc_phase (active_punc_phase),
                .fifo_overflow     (fec_fifo_overflow),
                .ts_ok_pkts        (ts_ok_pkts),
                .ts_bad_pkts       (ts_bad_pkts),
                .ts_rs_fixes       (ts_rs_fixes)
            );
        end else begin : gen_no_hw_fec
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_fec_cfg = hw_fec_en ^ (^fec_code) ^ fec_auto ^ grp_valid ^ (^grp_llr) ^
                                  fec_clk ^ fec_clk_ok;
            /* verilator lint_on UNUSEDSIGNAL */
            assign use_hw_fec        = 1'b0;
            assign fec_out_valid     = 1'b0;
            assign fec_out_i         = 16'd0;
            assign fec_out_q         = 16'd0;
            assign ts_locked         = 1'b0;
            assign active_fec_code   = 3'd0;
            assign active_punc_phase = 3'd0;
            assign fec_fifo_overflow = 1'b0;
            assign ts_ok_pkts        = 32'd0;
            assign ts_bad_pkts       = 32'd0;
            assign ts_rs_fixes       = 32'd0;
        end
    endgenerate

    wire        dvbt_out_valid = ntsc_active ? ntsc_out_valid : (t2_rx_en ? t2_out_valid : (use_hw_fec ? fec_out_valid : soft_out_valid));
    wire [15:0] dvbt_out_i     = ntsc_active ? ntsc_out_i     : (t2_rx_en ? t2_out_i     : (use_hw_fec ? fec_out_i     : soft_out_i));
    wire [15:0] dvbt_out_q     = ntsc_active ? ntsc_out_q     : (t2_rx_en ? t2_out_q     : (use_hw_fec ? fec_out_q     : soft_out_q));

    // Bypass mux: enable=0 -> raw IQ; enable=1 -> soft bits or HW-decoded 188B TS
    assign out_valid = enable ? dvbt_out_valid : in_valid;
    assign out_i     = enable ? dvbt_out_i     : in_i;
    assign out_q     = enable ? dvbt_out_q     : in_q;

endmodule

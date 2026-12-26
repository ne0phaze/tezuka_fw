`timescale 1ns / 1ps

// ============================================================================
// DVB-T 2K QPSK / 16-QAM / 64-QAM TX FPGA Core (OFDM + IFFT + GI + 3x FIR)
// ============================================================================
// Consumes packed 32-bit symbol words from util_ad9361_dac_upack:
//   - QPSK   (mod_sel=00):  96 words/sym (1 hdr +  95 data, 16x 2b/word, last=8)
//   - 16-QAM (mod_sel=01): 190 words/sym (1 hdr + 189 data,  8x 4b/word, exact)
//   - 64-QAM (mod_sel=10): 304 words/sym (1 hdr + 303 data,  5x 6b/word, last=2)
//   - word[0] : Header ([31:16] = 16'hD7BF superframe sync or 16'hD7B7 normal,
//               [9:2] = sym_idx 0..67, [1:0] = frame_num 0..3 when sync)
//
// Builds exact ETSI EN 300 744 2K active carriers (45 continual pilots, 142
// scattered pilots, 17 DBPSK BCH-protected TPS carriers, 1512 Gray-mapped
// QPSK / 16-QAM / 64-QAM data carriers), runs external Xilinx xfft v9.1 2K
// IFFT, inserts Guard Interval (1/32..1/4), applies optional raised-cosine
// edge windowing, scales by programmable Q12 tx_gain, and upsamples 3x via
// 57-tap -67.6 dB Remez polyphase FIR for fixed-clock full-duplex!
// ============================================================================

module dvbt_tx_core #(
    // 1: the xfft IP emits bit-reversed order and the core writes each sample to its
    // bit-reversed time_mem address. That removes the IP's natural-order reorder pass
    // (~2048 cycles of latency and its reorder BRAM), which the 1x rate (3..8 MHz,
    // one iq_clk per output sample) needs to keep the 4-bank ring ahead of the readout.
    // Must match CONFIG.output_ordering in vivado/integrate_dvbt_tx.tcl.
    parameter integer FFT_OUT_BITREV = 1,
    parameter integer ENABLE_HW_FEC  = 1,
    parameter integer P1_ROM_INIT    = 0   // 1 = initialize p1_mem with built-in ETSI P1 ROM (supports 0x5432_0003)
) (
    input  wire        clk,
    input  wire        rst_n,

    // Control inputs (iq_clk domain)
    input  wire        enable,       // 0 = raw IQ bypass, 1 = DVB-T TX modulator
    input  wire [1:0]  gi_sel,       // 00=1/32 (64), 01=1/16 (128), 10=1/8 (256), 11=1/4 (512)
    input  wire        interp3_en,   // 0 = 1x (3..8 MHz), 1 = 3x 67.6 dB polyphase FIR (1..2 MHz)
    input  wire [1:0]  nb_div,       // 0=1x, 1=2x, 2=4x, 3=8x HB interpolator after interp3_fir
    input  wire [2:0]  fec_code,     // TPS code rate: 000=1/2, 001=2/3, 010=3/4, 011=5/6, 100=7/8
    input  wire [1:0]  win_sel,      // Symbol-edge RC window: 00=off, 01=8-samp, 10/11=16-samp
    input  wire [1:0]  mod_sel,      // Constellation: 00=QPSK, 01=16-QAM, 10=64-QAM
    input  wire        hw_fec_en,    // 0 = packed 32b symbol words, 1 = raw 188B MPEG-TS HW TX FEC
    input  wire        t2_mode,      // 0 = DVB-T 2K, 1 = DVB-T2 2K (0x5432 framed P1 + 1705-carrier OFDM)
    input  wire [15:0] tx_gain,      // Q12 digital output scale (4096 = 1.0x)
    input  wire [14:0] cfr_thresh,   // Radial CFR ceiling in DAC LSBs (0 = bypassed, e.g. 28000)
    input  wire        cfr_soft,     // 0 = hard radial limit (optimal before FIR), 1 = 2-slope soft knee
    input  wire        dpd_en,       // 0 = bypass PA DPD LUT, 1 = enable post-interpolator AM-AM/AM-PM DPD
    input  wire        dpd_wr_clk,   // AXI clock (100 MHz) for DPD LUT Port A
    input  wire        dpd_wr_en,
    input  wire [6:0]  dpd_wr_addr,
    input  wire [31:0] dpd_wr_data,
    input  wire [6:0]  dpd_rd_addr,
    output wire [31:0] dpd_rd_data,

    // Upstream interface from util_ad9361_dac_upack
    output wire        upack_rd_en,
    input  wire        upack_rd_valid,
    input  wire [15:0] upack_i_in,
    input  wire [15:0] upack_q_in,

    // Downstream interface to tx_fir_interpolator / iq_xo_corrector / dac_fifo
    input  wire        dac_rd_req,
    output wire        dac_valid_out,
    output wire [15:0] dac_i_out,
    output wire [15:0] dac_q_out,

    // External Xilinx xfft v9.1 2K IFFT interface (FWD_INV = 0)
    output reg         m_axis_fft_tvalid,
    output reg  [31:0] m_axis_fft_tdata,
    output reg         m_axis_fft_tlast,
    input  wire        m_axis_fft_tready,

    input  wire        s_axis_fft_tvalid,
    input  wire [31:0] s_axis_fft_tdata,
    input  wire        s_axis_fft_tlast,

    // Telemetry
    output wire        tx_active,
    output wire        fifo_underrun,
    output reg  [6:0]  cur_sym_idx,
    output reg  [1:0]  cur_frame_num,
    output wire [9:0]  fifo_level,
    output reg  [31:0] sym_count,
    output reg  [31:0] underrun_count,
    output reg  [31:0] clip_count,
    output reg  [31:0] cfr_clip_count,
    output reg  [31:0] dpd_clip_count,
    output reg  [15:0] hdr_err_count,
    output reg  [15:0] seq_err_count
);

    localparam integer K_MAX = 1704;
    // Exact ETSI EN 300 744 relative amplitudes (all data constellations normalized to RMS = 12000):
    //   Pilots (CP/SP) = 4/3          = 16000
    //   TPS            = 1.0          = 12000
    //   QPSK   (1/sqrt(2))            =  8485
    //   16-QAM (1/sqrt(10)): +/-1,3   =  3795, 11384
    //   64-QAM (1/sqrt(42)): +/-1,3,5,7 = 1852, 5555, 9258, 12961
    localparam signed [15:0] AMP_PILOT = 16'sd16000;
    localparam signed [15:0] AMP_TPS   = 16'sd12000;
    localparam signed [15:0] AMP_QPSK  = 16'sd8485;

    wire core_rst_n = rst_n & enable;

    // GI length decode (supports DVB-T 1/32..1/4 and all 7 ETSI EN 302 755 DVB-T2 2K GIs!)
    function [9:0] decode_gi_len;
        input [2:0] gsel;
        begin
            case (gsel)
                3'd0:    decode_gi_len = 10'd64;  // 1/32
                3'd1:    decode_gi_len = 10'd128; // 1/16
                3'd2:    decode_gi_len = 10'd256; // 1/8
                3'd3:    decode_gi_len = 10'd512; // 1/4
                3'd4:    decode_gi_len = 10'd16;  // 1/128 (DVB-T2)
                3'd5:    decode_gi_len = 10'd152; // 19/256 (DVB-T2)
                3'd6:    decode_gi_len = 10'd304; // 19/128 (DVB-T2)
                default: decode_gi_len = 10'd64;
            endcase
        end
    endfunction

    reg [3:0]  t_bank_has_p1;       // 1 = stream p1_mem[0..2047] immediately BEFORE reading this time_mem bank
    reg [1:0]  freq_bank_has_p1;    // carries P1-before-symbol tag from freq_mem -> IFFT -> time_mem
    reg [3:0]  ifft_p1_fifo;        // 4-entry FIFO matching up to 4 in-flight IFFT frames
    reg        p1_buf_busy;         // 1 = p1_mem holds an unread P1 preamble (blocks next P1 write)
    reg        p1_attach_next;      // 1 = next MP_T2_FREQ symbol carries t_bank_has_p1=1
    reg        t_rd_in_p1;          // 1 = currently streaming p1_mem[0..2047] ahead of t_rd_bank
    reg [2:0]  t_bank_gi   [0:3];   // per-bank GI code (3-bit for all 7 DVB-T2 GIs)
    reg [2:0]  freq_bank_gi[0:1];   // carries T2 header GI code from freq_mem -> IFFT -> time_mem
    reg [2:0]  ifft_gi_fifo[0:3];   // tiny 4-entry FIFO matching up to 4 in-flight IFFT frames
    reg [1:0]  ifft_gi_wr, ifft_gi_rd;

    wire       cur_bank_p1 = t2_mode && t_rd_in_p1;
    wire [9:0] gi_len      = cur_bank_p1 ? 10'd0 :
                             (t2_mode ? decode_gi_len(t_bank_gi[t_rd_bank]) : decode_gi_len({1'b0, gi_sel}));

    // Modulation framing decode (words/symbol and symbols/word - 1)
    reg [8:0] sym_words;
    reg [3:0] syms_per_word_m1;
    always @(*) begin
        case (mod_sel)
            2'b01:   begin sym_words = 9'd190; syms_per_word_m1 = 4'd7;  end // 16-QAM: 1 + 189x8
            2'b10:   begin sym_words = 9'd304; syms_per_word_m1 = 4'd4;  end // 64-QAM: 1 + 303x5 (last=2)
            default: begin sym_words = 9'd96;  syms_per_word_m1 = 4'd15; end // QPSK  : 1 +  95x16 (last=8)
        endcase
    end

    // ------------------------------------------------------------------------
    // ETSI EN 300 744 2K Tables: PRBS, Continual Pilots (45), TPS (17)
    // ------------------------------------------------------------------------
    reg prbs_neg [0:2047];
    `include "dvbt_2k_prbs_init.vh"

    function is_cp;
        input [10:0] k;
        begin
            case (k)
                11'd0,    11'd48,   11'd54,   11'd87,   11'd141,  11'd156,  11'd192,  11'd201,  11'd255,
                11'd279,  11'd282,  11'd333,  11'd432,  11'd450,  11'd483,  11'd525,  11'd531,  11'd618,
                11'd636,  11'd714,  11'd759,  11'd765,  11'd780,  11'd804,  11'd873,  11'd888,  11'd918,
                11'd939,  11'd942,  11'd969,  11'd984,  11'd1050, 11'd1101, 11'd1107, 11'd1110, 11'd1137,
                11'd1140, 11'd1146, 11'd1206, 11'd1269, 11'd1323, 11'd1377, 11'd1491, 11'd1683, 11'd1704:
                    is_cp = 1'b1;
                default:
                    is_cp = 1'b0;
            endcase
        end
    endfunction

    function is_tps;
        input [10:0] k;
        begin
            case (k)
                11'd34,   11'd50,   11'd209,  11'd346,  11'd413,  11'd569,  11'd595,  11'd688,  11'd790,
                11'd901,  11'd1073, 11'd1219, 11'd1262, 11'd1286, 11'd1469, 11'd1594, 11'd1687:
                    is_tps = 1'b1;
                default:
                    is_tps = 1'b0;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // Stage 1: 1024 x 32-bit Input Word FIFO (1x RAMB36E1; holds >3 full 64-QAM syms)
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] in_fifo [0:1023];
    reg [9:0]  fifo_wr_ptr;
    reg [9:0]  fifo_rd_ptr;
    reg [10:0] fifo_cnt;
    reg [31:0] fifo_rd_data;

    integer init_i;
    initial begin
        for (init_i = 0; init_i < 1024; init_i = init_i + 1)
            in_fifo[init_i] = 32'd0;
    end

    // Optional Hardware TX FEC Frontend (raw 188B MPEG-TS -> packed 32b OFDM symbol words)
    wire        fec_upack_req;
    wire        fec_word_valid;
    wire [31:0] fec_word_data;
    wire        use_hw_fec;

    generate
        if (ENABLE_HW_FEC != 0) begin : gen_hw_tx_fec
            assign use_hw_fec = hw_fec_en && !t2_mode;
            dvbt_tx_fec u_dvbt_tx_fec (
                .clk            (clk),
                .rst_n          (core_rst_n & hw_fec_en & ~t2_mode),
                .fec_code       (fec_code),
                .mod_sel        (mod_sel),
                .upack_rd_en    (fec_upack_req),
                .upack_rd_valid (upack_rd_valid),
                .upack_i_in     (upack_i_in),
                .upack_q_in     (upack_q_in),
                .out_ready      (fifo_cnt < 11'd640), // 384w headroom > 304w 64-QAM sym; holds 2 full 64-QAM syms concurrently!
                .out_valid      (fec_word_valid),
                .out_word       (fec_word_data)
            );
        end else begin : gen_no_hw_tx_fec
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_tx_fec = hw_fec_en;
            /* verilator lint_on UNUSEDSIGNAL */
            assign use_hw_fec     = 1'b0;
            assign fec_upack_req  = 1'b0;
            assign fec_word_valid = 1'b0;
            assign fec_word_data  = 32'd0;
        end
    endgenerate

    wire        fifo_push    = core_rst_n && (use_hw_fec ? fec_word_valid : upack_rd_valid) && (fifo_cnt < 11'd1023);
    wire [31:0] fifo_wr_word = use_hw_fec ? fec_word_data : {upack_q_in, upack_i_in};
    reg         fifo_pop;

    // Pull from DMA unpacker whenever FIFO (or HW TX FEC skid) has headroom
    wire tx_upack_req = core_rst_n && (use_hw_fec ? fec_upack_req : (fifo_cnt < 11'd960));
    assign upack_rd_en = enable ? tx_upack_req : dac_rd_req;
    assign fifo_level  = fifo_cnt[10] ? 10'd1023 : fifo_cnt[9:0];

    wire [9:0] fifo_rd_addr_next = fifo_pop ? (fifo_rd_ptr + 10'd1) : fifo_rd_ptr;

    // Dedicated reset-free Simple Dual-Port FWFT BRAM block for in_fifo
    always @(posedge clk) begin
        if (fifo_push)
            in_fifo[fifo_wr_ptr] <= fifo_wr_word;
        fifo_rd_data <= in_fifo[fifo_rd_addr_next];
    end

    always @(posedge clk) begin
        if (!core_rst_n) begin
            fifo_wr_ptr <= 10'd0;
            fifo_rd_ptr <= 10'd0;
            fifo_cnt    <= 11'd0;
        end else begin
            if (fifo_push) fifo_wr_ptr <= fifo_wr_ptr + 10'd1;
            if (fifo_pop)  fifo_rd_ptr <= fifo_rd_ptr + 10'd1;
            case ({fifo_push, fifo_pop})
                2'b10: fifo_cnt <= fifo_cnt + 11'd1;
                2'b01: fifo_cnt <= fifo_cnt - 11'd1;
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Stage 2: 2K Carrier Mapper -> Ping-Pong 4096 x 32 Frequency BRAM
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] freq_mem [0:4095];
    initial begin
        for (init_i = 0; init_i < 4096; init_i = init_i + 1)
            freq_mem[init_i] = 32'd0;
    end

    localparam [2:0] MP_IDLE    = 3'd0;
    localparam [2:0] MP_W0_USE  = 3'd1;
    localparam [2:0] MP_RUN     = 3'd2;
    localparam [2:0] MP_T2_FREQ = 3'd3; // DVB-T2: stream 1705 complex IQ carriers -> freq_mem
    localparam [2:0] MP_T2_P1   = 3'd4; // DVB-T2: stream 2048 time-domain P1 IQ -> time_mem direct

    reg [2:0]  mp_state;
    reg [10:0] t2_p1_cnt;       // 0 .. 2047 direct P1 time-sample counter
    reg        freq_wr_bank;
    reg        freq_rd_bank;
    reg [1:0]  freq_avail;      // 0, 1, or 2 mapped symbols ready for IFFT
    reg [10:0] mp_k;            // 0 .. 1704
    reg [10:0] mp_next_sp;      // next scattered pilot carrier index
    reg [31:0] mp_word;         // current packed constellation shift register
    reg [3:0]  mp_dibit_rem;    // symbols left in mp_word (0..15/7/4)
    reg [8:0]  mp_words_popped; // words popped for this symbol (0..96/190/304)
    reg        mp_tps_phase;    // DBPSK TPS carrier polarity
    reg        mp_seen_first;   // 1 after first valid header synced (enables seq_err tracking)

    reg        freq_wr_en;
    reg        freq_wr_bank_d;
    reg [10:0] freq_wr_addr;
    reg [31:0] freq_wr_data;
    reg [31:0] freq_rd_data;

    // TPS generator for current symbol
    wire tps_cur_bit;
    dvbt_tx_tps u_tps (
        .mod_sel   (mod_sel),
        .fec_code  (fec_code),
        .gi_sel    (gi_sel),
        .frame_num (cur_frame_num),
        .sym_idx   (cur_sym_idx),
        .tps_bit   (tps_cur_bit)
    );

    // Carrier classification for current mp_k
    wire mp_is_pilot = is_cp(mp_k) || (mp_k == mp_next_sp);
    wire mp_is_tps   = !mp_is_pilot && is_tps(mp_k);
    wire mp_is_data  = !mp_is_pilot && !mp_is_tps;

    // ETSI EN 300 744 Figure 9 Gray-mapped PAM levels (normalized so E[|I+jQ|^2] = 12000^2)
    function signed [15:0] qam_axis_amp;
        input [1:0] msel;
        input [2:0] bits; // {b_sign, b_mid, b_lsb} -> {y0,y2,y4} for I, {y1,y3,y5} for Q
        begin
            case (msel)
                2'b01: begin // 16-QAM: uses bits[2:1] = {y0,y2} or {y1,y3}
                    case (bits[2:1])
                        2'b00:   qam_axis_amp =  16'sd11384; // +3 / sqrt(10)
                        2'b01:   qam_axis_amp =  16'sd3795;  // +1 / sqrt(10)
                        2'b11:   qam_axis_amp = -16'sd3795;  // -1 / sqrt(10)
                        default: qam_axis_amp = -16'sd11384; // -3 / sqrt(10)
                    endcase
                end
                2'b10: begin // 64-QAM: uses bits[2:0] = {y0,y2,y4} or {y1,y3,y5}
                    case (bits)
                        3'b000:  qam_axis_amp =  16'sd12961; // +7 / sqrt(42)
                        3'b001:  qam_axis_amp =  16'sd9258;  // +5 / sqrt(42)
                        3'b011:  qam_axis_amp =  16'sd5555;  // +3 / sqrt(42)
                        3'b010:  qam_axis_amp =  16'sd1852;  // +1 / sqrt(42)
                        3'b110:  qam_axis_amp = -16'sd1852;  // -1 / sqrt(42)
                        3'b111:  qam_axis_amp = -16'sd5555;  // -3 / sqrt(42)
                        3'b101:  qam_axis_amp = -16'sd9258;  // -5 / sqrt(42)
                        default: qam_axis_amp = -16'sd12961; // -7 / sqrt(42)
                    endcase
                end
                default: begin // QPSK: uses bits[2] = y0 or y1
                    qam_axis_amp = bits[2] ? -AMP_QPSK : AMP_QPSK;
                end
            endcase
        end
    endfunction

    wire signed [15:0] mp_pilot_re = prbs_neg[mp_k] ? -AMP_PILOT : AMP_PILOT;
    wire               mp_tps_neg  = prbs_neg[mp_k] ^ mp_tps_phase;
    wire signed [15:0] mp_tps_re   = mp_tps_neg ? -AMP_TPS : AMP_TPS;
    wire signed [15:0] mp_data_re  = qam_axis_amp(mod_sel, {mp_word[0], mp_word[2], mp_word[4]});
    wire signed [15:0] mp_data_im  = qam_axis_amp(mod_sel, {mp_word[1], mp_word[3], mp_word[5]});

    wire [10:0] mp_fft_bin = (mp_k + 11'd172) ^ 11'd1024; // natural IFFT order!

    // IFFT input streamer state (reads freq_mem[{freq_rd_bank, 0..2047}])
    reg        iff_active;
    reg [10:0] iff_cnt;
    reg        iff_p1_valid;
    reg        iff_p1_last;
    reg        iff_p1_guard;

    wire [10:0] iff_shifted = iff_cnt ^ 11'd1024;
    wire        iff_is_guard = (iff_shifted < 11'd172) || (iff_shifted > 11'd1876);

    // Track number of time-domain banks available (4-bank ring) & IFFT frames in flight
    reg [2:0]  time_avail;     // 0 .. 4 completed symbols in time_mem
    reg [2:0]  ifft_inflight;  // symbols currently inside xfft pipeline
    // Symbols from IFFT start to end of readout: at most 4, one time_mem bank each, so a bank is
    // never overwritten. At 1x rate the IFFT holds ~2 symbol periods, so all 4 are needed.
    wire [3:0] time_pipeline_load = {1'b0, time_avail} + {1'b0, ifft_inflight};

    // Dedicated reset-free Simple Dual-Port BRAM block for freq_mem
    // Gate read on iff_step so backpressure (m_axis_fft_tready == 0) never
    // overwrites freq_rd_data with bin n+1 while iff_p1_* still holds bin n!
    always @(posedge clk) begin
        if (core_rst_n && freq_wr_en)
            freq_mem[{freq_wr_bank_d, freq_wr_addr}] <= freq_wr_data;
        if (core_rst_n && iff_step)
            freq_rd_data <= freq_mem[{freq_rd_bank, iff_cnt}];
    end

    wire mp_hdr_sync      = (fifo_rd_data[31:16] == 16'hD7BF);
    wire mp_hdr_norm      = (fifo_rd_data[31:16] == 16'hD7B7);
    wire mp_t2_p1_hdr     = (fifo_rd_data[31:16] == 16'h5432) && (fifo_rd_data[1:0] == 2'b01);
    wire mp_t2_p1_rom_hdr = (fifo_rd_data[31:16] == 16'h5432) && (fifo_rd_data[1:0] == 2'b11);
    wire mp_t2_frq_hdr    = (fifo_rd_data[31:16] == 16'h5432) && (fifo_rd_data[1:0] == 2'b10);
    wire mp_hdr_valid     = t2_mode ? (mp_t2_p1_hdr || mp_t2_p1_rom_hdr || mp_t2_frq_hdr) : (mp_hdr_sync || mp_hdr_norm);

    // Combinational next-pop request for FWFT in_fifo (DVB-T: 96/190/304w; DVB-T2: 1+1705w OFDM or 1+2048w P1)
    always @(*) begin
        fifo_pop = 1'b0;
        if (core_rst_n) begin
            case (mp_state)
                MP_IDLE: begin
                    if ((fifo_cnt >= 11'd2) && !mp_hdr_valid)
                        fifo_pop = 1'b1; // discard misaligned word until valid header resyncs
                    else if (!t2_mode && mp_hdr_valid && (fifo_cnt >= {2'b0, sym_words}) && (freq_avail < 2'd2))
                        fifo_pop = 1'b1; // DVB-T: pop word[0] (header) -> fifo_rd_data becomes word[1]
                    else if (t2_mode && mp_t2_frq_hdr && (fifo_cnt >= 11'd2) && (freq_avail < 2'd2))
                        fifo_pop = 1'b1; // DVB-T2 OFDM: pop 0x5432_xx02 header -> word[1] is carrier k=0
                    else if (t2_mode && (mp_t2_p1_hdr || mp_t2_p1_rom_hdr) && (fifo_cnt >= 11'd2) && !p1_buf_busy && !p1_attach_next)
                        fifo_pop = 1'b1; // DVB-T2 P1: stream directly into dedicated p1_mem or trigger built-in P1 ROM!
                end
                MP_W0_USE: begin
                    fifo_pop = 1'b1; // pop word[1] -> fifo_rd_data becomes word[2]
                end
                MP_RUN: begin
                    // Pop remaining data words on the last constellation symbol of each 32-bit word
                    if (mp_is_data && (mp_dibit_rem == 4'd0) && (mp_words_popped < sym_words))
                        fifo_pop = 1'b1;
                end
                MP_T2_FREQ: begin
                    if (fifo_cnt > 11'd0)
                        fifo_pop = 1'b1;
                end
                MP_T2_P1: begin
                    if (fifo_cnt > 11'd0)
                        fifo_pop = 1'b1;
                end
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Stage 3: GI Inserter (4-Bank Ring 8192 x 32 Time-Domain BRAM)
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] time_mem [0:8191];
    initial begin
        for (init_i = 0; init_i < 8192; init_i = init_i + 1)
            time_mem[init_i] = 32'd0;
    end

    reg [1:0]  t_wr_bank;
    reg [10:0] t_wr_cnt;
    // Output sample n of a bit-reversed xfft frame is time sample bitrev11(n)
    wire [10:0] t_wr_addr = (FFT_OUT_BITREV != 0)
        ? {t_wr_cnt[0], t_wr_cnt[1], t_wr_cnt[2], t_wr_cnt[3], t_wr_cnt[4], t_wr_cnt[5],
           t_wr_cnt[6], t_wr_cnt[7], t_wr_cnt[8], t_wr_cnt[9], t_wr_cnt[10]}
        : t_wr_cnt;
    reg [1:0]  t_rd_bank;
    reg        t_rd_active;
    reg [11:0] t_rd_pos;    // 0 .. (2048 + gi_len - 1)
    reg [31:0] t_rd_data;

    wire [11:0] sym_total_m1 = 12'd2047 + {2'b0, gi_len};
    // Map symbol read position [0 .. gi_len-1] -> [2048-gi_len .. 2047], [gi_len .. end] -> [0 .. 2047]
    /* verilator lint_off UNUSEDSIGNAL */
    wire [11:0] t_rd_addr_full = (t_rd_pos < {2'b0, gi_len}) ?
                                 (12'd2048 - {2'b0, gi_len} + t_rd_pos) :
                                 (t_rd_pos - {2'b0, gi_len});
    /* verilator lint_on UNUSEDSIGNAL */
    wire [10:0] t_rd_addr = t_rd_addr_full[10:0];

    // Pull signal from 3x upsampler
    wire interp_in_req;
    reg  gi_p1_valid;
    reg  gi_p1_zero;
    reg [11:0] gi_p1_pos;

    // Raised-cosine symbol-edge windowing (overlap-and-add over first 8 or 16 GI samples)
    // Stores the 16-sample cyclic postfix (x_{n-1}[0..15]) captured at gi_p1_pos = gi_len..gi_len+15
    // so zero extra BRAM ports are needed and the 2048-sample useful FFT window is 100% untouched!
    reg signed [15:0] prev_post_i [0:15];
    reg signed [15:0] prev_post_q [0:15];
    reg               prev_sym_valid;

    // Q15 raised-cosine weight: w[m] = round(32768 * 0.5 * (1 - cos(pi * (m + 0.5) / W)))
    function [15:0] rc_weight;
        input [1:0] sel;
        input [3:0] m;
        begin
            if (sel == 2'd1) begin
                case (m[2:0])
                    3'd0: rc_weight = 16'd315;
                    3'd1: rc_weight = 16'd2761;
                    3'd2: rc_weight = 16'd7282;
                    3'd3: rc_weight = 16'd13188;
                    3'd4: rc_weight = 16'd19580;
                    3'd5: rc_weight = 16'd25486;
                    3'd6: rc_weight = 16'd30007;
                    default: rc_weight = 16'd32453;
                endcase
            end else begin
                case (m)
                    4'd0:  rc_weight = 16'd79;
                    4'd1:  rc_weight = 16'd705;
                    4'd2:  rc_weight = 16'd1935;
                    4'd3:  rc_weight = 16'd3719;
                    4'd4:  rc_weight = 16'd5990;
                    4'd5:  rc_weight = 16'd8661;
                    4'd6:  rc_weight = 16'd11628;
                    4'd7:  rc_weight = 16'd14778;
                    4'd8:  rc_weight = 16'd17990;
                    4'd9:  rc_weight = 16'd21140;
                    4'd10: rc_weight = 16'd24107;
                    4'd11: rc_weight = 16'd26778;
                    4'd12: rc_weight = 16'd29049;
                    4'd13: rc_weight = 16'd30833;
                    4'd14: rc_weight = 16'd32063;
                    default: rc_weight = 16'd32689;
                endcase
            end
        end
    endfunction

    // Dedicated reset-free Simple Dual-Port BRAM blocks for time_mem (4 banks) and p1_mem/p1_rom (1 bank)
    // Keeping p1_mem separate eliminates the IFFT pipeline drain bubble around P1 at 6 MHz 1x!
    wire [31:0] p1_rd_data;
    /* verilator lint_off UNUSEDSIGNAL */
    wire        t2_p1_wr_en = (mp_state == MP_T2_P1) && (fifo_cnt > 11'd0);
    /* verilator lint_on UNUSEDSIGNAL */

    always @(posedge clk) begin
        if (core_rst_n && s_axis_fft_tvalid)
            time_mem[{t_wr_bank, t_wr_addr}] <= s_axis_fft_tdata;
        if (core_rst_n && interp_in_req)
            t_rd_data <= time_mem[{t_rd_bank, t_rd_addr}];
    end

    generate
        if (P1_ROM_INIT != 0) begin : gen_p1_rom
            (* rom_style = "block" *) reg [31:0] p1_rom [0:2047];
            `include "dvbt2_p1_rom_init.vh"
            reg [31:0] p1_rd_reg;
            always @(posedge clk) begin
                if (core_rst_n && interp_in_req)
                    p1_rd_reg <= p1_rom[t_rd_pos[10:0]];
            end
            assign p1_rd_data = p1_rd_reg;
        end else begin : gen_p1_ram
            (* ram_style = "block" *) reg [31:0] p1_mem [0:2047];
            integer p1_init_i;
            initial begin
                for (p1_init_i = 0; p1_init_i < 2048; p1_init_i = p1_init_i + 1)
                    p1_mem[p1_init_i] = 32'd0;
            end
            reg [31:0] p1_rd_reg;
            always @(posedge clk) begin
                if (core_rst_n && t2_p1_wr_en)
                    p1_mem[t2_p1_cnt] <= fifo_rd_data;
                if (core_rst_n && interp_in_req)
                    p1_rd_reg <= p1_mem[t_rd_pos[10:0]];
            end
            assign p1_rd_data = p1_rd_reg;
        end
    endgenerate

    // Raised-cosine symbol-edge blend + programmable Q12 digital output gain (4096 = 1.0x)
    reg  gi_p1_is_p1;
    wire [31:0]        gi_raw_word = gi_p1_is_p1 ? p1_rd_data : t_rd_data;
    wire signed [15:0] gi_raw_i    = gi_p1_zero ? 16'sd0 : $signed(gi_raw_word[15:0]);
    wire signed [15:0] gi_raw_q    = gi_p1_zero ? 16'sd0 : $signed(gi_raw_word[31:16]);
    wire win_active_samp = !gi_p1_zero && !gi_p1_is_p1 && (
        ((win_sel == 2'd1) && (gi_p1_pos < 12'd8)) ||
        ((win_sel >= 2'd2) && (gi_p1_pos < 12'd16))
    );
    wire [15:0]        w_cur_u = rc_weight(win_sel, gi_p1_pos[3:0]);
    wire signed [16:0] w_cur_s = $signed({1'b0, w_cur_u});
    wire signed [15:0] prv_i   = prev_sym_valid ? prev_post_i[gi_p1_pos[3:0]] : 16'sd0;
    wire signed [15:0] prv_q   = prev_sym_valid ? prev_post_q[gi_p1_pos[3:0]] : 16'sd0;
    wire signed [16:0] win_di  = $signed({gi_raw_i[15], gi_raw_i}) - $signed({prv_i[15], prv_i});
    wire signed [16:0] win_dq  = $signed({gi_raw_q[15], gi_raw_q}) - $signed({prv_q[15], prv_q});
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [33:0] win_i_full = $signed({{3{prv_i[15]}}, prv_i, 15'd0}) + (win_di * w_cur_s) + 34'sd16384;
    wire signed [33:0] win_q_full = $signed({{3{prv_q[15]}}, prv_q, 15'd0}) + (win_dq * w_cur_s) + 34'sd16384;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [15:0] gi_win_i = win_active_samp ? win_i_full[30:15] : gi_raw_i;
    wire signed [15:0] gi_win_q = win_active_samp ? win_q_full[30:15] : gi_raw_q;

    // 64-entry Q11 reciprocal LUT for radial OFDM CFR: round(2048 / (1 + (k + 0.5)/64))
    function [11:0] cfr_recip_lut;
        input [5:0] k;
        begin
            case (k)
                6'd0:  cfr_recip_lut = 12'd2032; 6'd1:  cfr_recip_lut = 12'd2001;
                6'd2:  cfr_recip_lut = 12'd1971; 6'd3:  cfr_recip_lut = 12'd1942;
                6'd4:  cfr_recip_lut = 12'd1913; 6'd5:  cfr_recip_lut = 12'd1886;
                6'd6:  cfr_recip_lut = 12'd1859; 6'd7:  cfr_recip_lut = 12'd1833;
                6'd8:  cfr_recip_lut = 12'd1808; 6'd9:  cfr_recip_lut = 12'd1783;
                6'd10: cfr_recip_lut = 12'd1759; 6'd11: cfr_recip_lut = 12'd1736;
                6'd12: cfr_recip_lut = 12'd1713; 6'd13: cfr_recip_lut = 12'd1691;
                6'd14: cfr_recip_lut = 12'd1670; 6'd15: cfr_recip_lut = 12'd1649;
                6'd16: cfr_recip_lut = 12'd1628; 6'd17: cfr_recip_lut = 12'd1608;
                6'd18: cfr_recip_lut = 12'd1589; 6'd19: cfr_recip_lut = 12'd1570;
                6'd20: cfr_recip_lut = 12'd1551; 6'd21: cfr_recip_lut = 12'd1533;
                6'd22: cfr_recip_lut = 12'd1515; 6'd23: cfr_recip_lut = 12'd1498;
                6'd24: cfr_recip_lut = 12'd1481; 6'd25: cfr_recip_lut = 12'd1464;
                6'd26: cfr_recip_lut = 12'd1448; 6'd27: cfr_recip_lut = 12'd1432;
                6'd28: cfr_recip_lut = 12'd1417; 6'd29: cfr_recip_lut = 12'd1402;
                6'd30: cfr_recip_lut = 12'd1387; 6'd31: cfr_recip_lut = 12'd1372;
                6'd32: cfr_recip_lut = 12'd1358; 6'd33: cfr_recip_lut = 12'd1344;
                6'd34: cfr_recip_lut = 12'd1331; 6'd35: cfr_recip_lut = 12'd1317;
                6'd36: cfr_recip_lut = 12'd1304; 6'd37: cfr_recip_lut = 12'd1291;
                6'd38: cfr_recip_lut = 12'd1279; 6'd39: cfr_recip_lut = 12'd1266;
                6'd40: cfr_recip_lut = 12'd1254; 6'd41: cfr_recip_lut = 12'd1242;
                6'd42: cfr_recip_lut = 12'd1231; 6'd43: cfr_recip_lut = 12'd1219;
                6'd44: cfr_recip_lut = 12'd1208; 6'd45: cfr_recip_lut = 12'd1197;
                6'd46: cfr_recip_lut = 12'd1186; 6'd47: cfr_recip_lut = 12'd1176;
                6'd48: cfr_recip_lut = 12'd1165; 6'd49: cfr_recip_lut = 12'd1155;
                6'd50: cfr_recip_lut = 12'd1145; 6'd51: cfr_recip_lut = 12'd1135;
                6'd52: cfr_recip_lut = 12'd1125; 6'd53: cfr_recip_lut = 12'd1116;
                6'd54: cfr_recip_lut = 12'd1106; 6'd55: cfr_recip_lut = 12'd1097;
                6'd56: cfr_recip_lut = 12'd1088; 6'd57: cfr_recip_lut = 12'd1079;
                6'd58: cfr_recip_lut = 12'd1070; 6'd59: cfr_recip_lut = 12'd1061;
                6'd60: cfr_recip_lut = 12'd1053; 6'd61: cfr_recip_lut = 12'd1044;
                6'd62: cfr_recip_lut = 12'd1036; default: cfr_recip_lut = 12'd1028;
            endcase
        end
    endfunction

    // Stage 4a (Cycle 1): Raised-cosine window + radial CFR magnitude/reciprocal LUT
    // Registered into cfr_s1_* so Stage 4a (1 DSP) and Stage 4b (2 DSPs) each clear
    // the 32 ns Vivado multicycle timing budget with >15 ns of margin!
    wire signed [16:0] cfr_ni    = -$signed({gi_win_i[15], gi_win_i});
    wire signed [16:0] cfr_nq    = -$signed({gi_win_q[15], gi_win_q});
    wire [16:0]        cfr_abs_i = gi_win_i[15] ? cfr_ni[16:0] : {1'b0, gi_win_i};
    wire [16:0]        cfr_abs_q = gi_win_q[15] ? cfr_nq[16:0] : {1'b0, gi_win_q};
    wire [16:0]        cfr_mag_a = (cfr_abs_i >= cfr_abs_q) ? cfr_abs_i : cfr_abs_q;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [16:0]        cfr_mag_b = (cfr_abs_i >= cfr_abs_q) ? cfr_abs_q : cfr_abs_i;
    /* verilator lint_on UNUSEDSIGNAL */

    wire [17:0] cfr_r_s0  = {1'b0, cfr_mag_a} + {4'd0, cfr_mag_b[16:3]};
    wire [17:0] cfr_r_s1  = {1'b0, cfr_mag_a} - {5'd0, cfr_mag_a[16:4]} + {3'd0, cfr_mag_b[16:2]} + {4'd0, cfr_mag_b[16:3]};
    wire [17:0] cfr_r_s2  = {1'b0, cfr_mag_a} - {4'd0, cfr_mag_a[16:3]} - {6'd0, cfr_mag_a[16:5]} + {2'd0, cfr_mag_b[16:1]} + {5'd0, cfr_mag_b[16:4]};
    wire [17:0] cfr_r_01  = (cfr_r_s0 >= cfr_r_s1) ? cfr_r_s0 : cfr_r_s1;
    wire [17:0] cfr_r_18  = (cfr_r_01 >= cfr_r_s2) ? cfr_r_01 : cfr_r_s2;
    wire [15:0] cfr_r_raw = (|cfr_r_18[17:16]) ? 16'hFFFF : cfr_r_18[15:0];

    reg [3:0] cfr_msb;
    always @(*) begin
        if      (cfr_r_raw[15]) cfr_msb = 4'd15;
        else if (cfr_r_raw[14]) cfr_msb = 4'd14;
        else if (cfr_r_raw[13]) cfr_msb = 4'd13;
        else if (cfr_r_raw[12]) cfr_msb = 4'd12;
        else if (cfr_r_raw[11]) cfr_msb = 4'd11;
        else if (cfr_r_raw[10]) cfr_msb = 4'd10;
        else if (cfr_r_raw[9])  cfr_msb = 4'd9;
        else if (cfr_r_raw[8])  cfr_msb = 4'd8;
        else if (cfr_r_raw[7])  cfr_msb = 4'd7;
        else if (cfr_r_raw[6])  cfr_msb = 4'd6;
        else                    cfr_msb = 4'd5;
    end
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] cfr_r_norm = cfr_r_raw << (4'd15 - cfr_msb);
    /* verilator lint_on UNUSEDSIGNAL */
    wire [11:0] cfr_inv_m  = cfr_recip_lut(cfr_r_norm[14:9]);

    // Pipeline registers between Stage 4a (RC win + |z| + recip LUT) and Stage 4b (CFR gain + TX_GAIN)
    reg               cfr_s1_valid;
    reg signed [15:0] cfr_s1_i;
    reg signed [15:0] cfr_s1_q;
    reg [11:0]        cfr_s1_inv_m;
    reg [3:0]         cfr_s1_msb;
    reg               cfr_s1_small;
    reg               cfr_s1_allow;

    // Stage 4b (Cycle 2): Radial CFR gain cap + Q12 TX gain multiply + saturation
    wire [26:0] cfr_prod   = cfr_thresh * cfr_s1_inv_m;
    wire [27:0] cfr_g_sh   = {cfr_prod, 1'b0} >> cfr_s1_msb;
    wire [15:0] cfr_g_raw  = (cfr_s1_small || (|cfr_g_sh[27:16])) ? 16'hFFFF : cfr_g_sh[15:0];
    wire [16:0] cfr_g_s17  = {2'b00, tx_gain[15:1]} + {3'b000, cfr_g_raw[15:2]} + {4'b0000, cfr_g_raw[15:3]};
    wire [15:0] cfr_g_soft = cfr_g_s17[16] ? 16'hFFFF : cfr_g_s17[15:0];
    wire [15:0] cfr_g_lim  = (cfr_soft && (cfr_g_soft < cfr_g_raw)) ? cfr_g_soft : cfr_g_raw;
    wire        cfr_en     = (cfr_thresh != 15'd0) && cfr_s1_allow;
    wire        cfr_hit    = cfr_en && (cfr_g_lim < tx_gain);
    wire [15:0] eff_gain_u = cfr_hit ? cfr_g_lim : tx_gain;

    wire signed [16:0] gain_s   = $signed({1'b0, eff_gain_u});
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] sc_i_full = (cfr_s1_i * gain_s) + 33'sd2048;
    wire signed [32:0] sc_q_full = (cfr_s1_q * gain_s) + 33'sd2048;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [20:0] sc_i_21   = sc_i_full[32:12];
    wire signed [20:0] sc_q_21   = sc_q_full[32:12];
    wire               sc_clip_i = (sc_i_21 > 21'sd32767) || (sc_i_21 < -21'sd32768);
    wire               sc_clip_q = (sc_q_21 > 21'sd32767) || (sc_q_21 < -21'sd32768);

    function signed [15:0] sat16_21;
        input signed [20:0] v;
        begin
            if (v > 21'sd32767)
                sat16_21 = 16'sd32767;
            else if (v < -21'sd32768)
                sat16_21 = -16'sd32768;
            else
                sat16_21 = v[15:0];
        end
    endfunction

    reg               gi_out_valid;
    reg               gi_out_clip;
    reg signed [15:0] gi_out_i;
    reg signed [15:0] gi_out_q;
    reg               underrun_latched;

    // ------------------------------------------------------------------------
    // Stage 4: 57-Tap -67.6 dB Polyphase 3x Upsampler -> Optional 2x/4x/8x HB
    // ------------------------------------------------------------------------
    wire               nb_in_req;
    wire               tx_fir_valid;
    wire               tx_fir_clip;
    wire signed [15:0] tx_fir_i;
    wire signed [15:0] tx_fir_q;
    wire               tx_nb_valid;
    wire               tx_nb_clip;
    wire signed [15:0] tx_nb_i;
    wire signed [15:0] tx_nb_q;

    interp3_fir u_interp3_fir (
        .clk        (clk),
        .rst_n      (core_rst_n),
        .interp3_en (interp3_en),
        .in_req     (interp_in_req),
        .in_valid   (gi_out_valid),
        .in_i       (gi_out_i),
        .in_q       (gi_out_q),
        .out_req    (nb_in_req),
        .out_valid  (tx_fir_valid),
        .out_i      (tx_fir_i),
        .out_q      (tx_fir_q),
        .out_clip   (tx_fir_clip)
    );

    nb_interp_hb u_nb_interp_hb (
        .clk        (clk),
        .rst_n      (core_rst_n),
        .nb_div     (nb_div),
        .in_req     (nb_in_req),
        .in_valid   (tx_fir_valid),
        .in_i       (tx_fir_i),
        .in_q       (tx_fir_q),
        .out_req    (dac_rd_req),
        .out_valid  (tx_nb_valid),
        .out_i      (tx_nb_i),
        .out_q      (tx_nb_q),
        .out_clip   (tx_nb_clip)
    );

    // Stage 5: Optional Memoryless PA Pre-Distortion (DPD) Complex AM-AM / AM-PM LUT
    wire               tx_dpd_valid;
    wire               tx_dpd_clip;
    wire signed [15:0] tx_dpd_i;
    wire signed [15:0] tx_dpd_q;

    tx_dpd_lut u_tx_dpd_lut (
        .wr_clk      (dpd_wr_clk),
        .wr_en       (dpd_wr_en),
        .wr_addr     (dpd_wr_addr),
        .wr_data     (dpd_wr_data),
        .rd_addr_axi (dpd_rd_addr),
        .rd_data_axi (dpd_rd_data),
        .clk         (clk),
        .rst_n       (core_rst_n),
        .dpd_en      (dpd_en),
        .in_valid    (tx_nb_valid),
        .in_i        (tx_nb_i),
        .in_q        (tx_nb_q),
        .out_valid   (tx_dpd_valid),
        .out_i       (tx_dpd_i),
        .out_q       (tx_dpd_q),
        .out_clip    (tx_dpd_clip)
    );

    // ------------------------------------------------------------------------
    // Main Sequential Control Logic
    // ------------------------------------------------------------------------
    wire freq_push_done = ((mp_state == MP_RUN) && (mp_k == K_MAX[10:0])) ||
                          ((mp_state == MP_T2_FREQ) && (fifo_cnt > 11'd0) && (mp_k == K_MAX[10:0]));
    wire iff_start      = !iff_active && (freq_avail > 2'd0) && (time_pipeline_load < 4'd4);
    wire iff_step       = iff_active && (!m_axis_fft_tvalid || m_axis_fft_tready);
    wire iff_finish     = iff_step && (iff_cnt == 11'd2047);

    wire t_wr_fft_done  = s_axis_fft_tvalid && (s_axis_fft_tlast || (t_wr_cnt == 11'd2047));
    wire t_wr_done      = t_wr_fft_done;
    wire t_rd_done      = t_rd_active && !t_rd_in_p1 && interp_in_req && (t_rd_pos == sym_total_m1);
    wire [1:0] t_rd_bank_next = t_rd_bank + 2'd1;
    wire       next_bank_has_p1 = t2_mode && (
        (t_wr_fft_done && (t_wr_bank == t_rd_bank_next)) ? ifft_p1_fifo[ifft_gi_rd] : t_bank_has_p1[t_rd_bank_next]
    );

    /* verilator lint_off UNUSEDSIGNAL */
    wire [11:0] gi_post_off = gi_p1_pos - {2'b0, gi_len};
    /* verilator lint_on UNUSEDSIGNAL */
    integer pi;

    always @(posedge clk) begin
        if (!core_rst_n) begin
            mp_state         <= MP_IDLE;
            t2_p1_cnt        <= 11'd0;
            t_bank_has_p1    <= 4'b0000;
            freq_bank_has_p1 <= 2'b00;
            ifft_p1_fifo     <= 4'b0000;
            p1_buf_busy      <= 1'b0;
            p1_attach_next   <= 1'b0;
            t_rd_in_p1       <= 1'b0;
            t_bank_gi[0]     <= 3'd0; t_bank_gi[1] <= 3'd0; t_bank_gi[2] <= 3'd0; t_bank_gi[3] <= 3'd0;
            freq_bank_gi[0]  <= 3'd0; freq_bank_gi[1] <= 3'd0;
            ifft_gi_fifo[0]  <= 3'd0; ifft_gi_fifo[1] <= 3'd0; ifft_gi_fifo[2] <= 3'd0; ifft_gi_fifo[3] <= 3'd0;
            ifft_gi_wr       <= 2'd0;
            ifft_gi_rd       <= 2'd0;
            gi_p1_is_p1      <= 1'b0;
            freq_wr_bank     <= 1'b0;
            freq_rd_bank     <= 1'b0;
            freq_avail       <= 2'd0;
            mp_k             <= 11'd0;
            mp_next_sp       <= 11'd0;
            mp_word          <= 32'd0;
            mp_dibit_rem     <= 4'd0;
            mp_words_popped  <= 9'd0;
            mp_tps_phase     <= 1'b0;
            mp_seen_first    <= 1'b0;
            cur_sym_idx      <= 7'd0;
            cur_frame_num    <= 2'd0;
            freq_wr_en       <= 1'b0;
            freq_wr_bank_d   <= 1'b0;
            freq_wr_addr     <= 11'd0;
            freq_wr_data     <= 32'd0;

            iff_active       <= 1'b0;
            iff_cnt          <= 11'd0;
            iff_p1_valid     <= 1'b0;
            iff_p1_last      <= 1'b0;
            iff_p1_guard     <= 1'b0;
            m_axis_fft_tvalid <= 1'b0;
            m_axis_fft_tdata  <= 32'd0;
            m_axis_fft_tlast  <= 1'b0;

            t_wr_bank        <= 2'd0;
            t_wr_cnt         <= 11'd0;
            t_rd_bank        <= 2'd0;
            t_rd_active      <= 1'b0;
            t_rd_pos         <= 12'd0;
            time_avail       <= 3'd0;
            ifft_inflight    <= 3'd0;
            gi_p1_valid      <= 1'b0;
            gi_p1_zero       <= 1'b1;
            gi_p1_pos        <= 12'd0;
            cfr_s1_valid     <= 1'b0;
            cfr_s1_i         <= 16'sd0;
            cfr_s1_q         <= 16'sd0;
            cfr_s1_inv_m     <= 12'd2032;
            cfr_s1_msb       <= 4'd5;
            cfr_s1_small     <= 1'b1;
            cfr_s1_allow     <= 1'b0;
            prev_sym_valid   <= 1'b0;
            for (pi = 0; pi < 16; pi = pi + 1) begin
                prev_post_i[pi] <= 16'sd0;
                prev_post_q[pi] <= 16'sd0;
            end
            gi_out_valid     <= 1'b0;
            gi_out_clip      <= 1'b0;
            gi_out_i         <= 16'sd0;
            gi_out_q         <= 16'sd0;
            underrun_latched <= 1'b0;
            sym_count        <= 32'd0;
            underrun_count   <= 32'd0;
            clip_count       <= 32'd0;
            cfr_clip_count   <= 32'd0;
            dpd_clip_count   <= 32'd0;
            hdr_err_count    <= 16'd0;
            seq_err_count    <= 16'd0;
        end else begin
            freq_wr_en <= 1'b0;

            // ----------------------------------------------------------------
            // 1. Carrier Mapper FSM (reads 96/190/304 words/sym -> freq_mem)
            // ----------------------------------------------------------------
            case (mp_state)
                MP_IDLE: begin
                    if ((fifo_cnt >= 11'd2) && !mp_hdr_valid) begin
                        // Misaligned DMA word discarded during header resync
                        hdr_err_count <= hdr_err_count + 16'd1;
                    end else if (!t2_mode && mp_hdr_valid && (fifo_cnt >= {2'b0, sym_words}) && (freq_avail < 2'd2)) begin
                        // FWFT: fifo_rd_data ALREADY holds valid word[0] (header)!
                        if (mp_seen_first && (fifo_rd_data[8:2] != cur_sym_idx))
                            seq_err_count <= seq_err_count + 16'd1;
                        mp_seen_first <= 1'b1;
                        if (mp_hdr_sync) begin
                            cur_sym_idx   <= fifo_rd_data[8:2];
                            cur_frame_num <= fifo_rd_data[1:0];
                            mp_next_sp    <= {7'd0, fifo_rd_data[3:2], 2'b00} - {9'd0, fifo_rd_data[3:2]};
                        end else begin
                            cur_sym_idx   <= fifo_rd_data[8:2];
                            mp_next_sp    <= {7'd0, fifo_rd_data[3:2], 2'b00} - {9'd0, fifo_rd_data[3:2]};
                        end
                        mp_words_popped <= 9'd1;
                        mp_state        <= MP_W0_USE;
                    end else if (t2_mode && mp_t2_frq_hdr && (fifo_cnt >= 11'd2) && (freq_avail < 2'd2)) begin
                        freq_bank_gi[freq_wr_bank]     <= fifo_rd_data[6:4];
                        freq_bank_has_p1[freq_wr_bank] <= p1_attach_next;
                        p1_attach_next                 <= 1'b0;
                        mp_k                           <= 11'd0;
                        mp_state                       <= MP_T2_FREQ;
                    end else if (t2_mode && mp_t2_p1_rom_hdr && (fifo_cnt >= 11'd2) && !p1_buf_busy && !p1_attach_next) begin
                        p1_buf_busy    <= 1'b1;
                        p1_attach_next <= 1'b1;
                    end else if (t2_mode && mp_t2_p1_hdr && (fifo_cnt >= 11'd2) && !p1_buf_busy && !p1_attach_next) begin
                        t2_p1_cnt   <= 11'd0;
                        p1_buf_busy <= 1'b1;
                        mp_state    <= MP_T2_P1;
                    end
                end

                MP_W0_USE: begin
                    // FWFT: fifo_rd_data holds word[1]; cur_sym_idx/cur_frame_num now settled for u_tps!
                    if (cur_sym_idx == 7'd0)
                        mp_tps_phase <= 1'b0; // s0 init bit -> reference polarity w_k
                    else
                        mp_tps_phase <= mp_tps_phase ^ tps_cur_bit;

                    mp_word         <= fifo_rd_data;
                    mp_dibit_rem    <= syms_per_word_m1;
                    mp_words_popped <= 9'd2;
                    mp_k            <= 11'd0;
                    mp_state        <= MP_RUN;
                end

                MP_RUN: begin
                    freq_wr_en     <= 1'b1;
                    freq_wr_bank_d <= freq_wr_bank;
                    freq_wr_addr   <= mp_fft_bin;
                    if (mp_is_pilot) begin
                        freq_wr_data <= {16'sd0, mp_pilot_re};
                    end else if (mp_is_tps) begin
                        freq_wr_data <= {16'sd0, mp_tps_re};
                    end else begin
                        freq_wr_data <= {mp_data_im, mp_data_re};
                        if (mp_dibit_rem == 4'd0) begin
                            mp_word      <= fifo_rd_data;
                            mp_dibit_rem <= syms_per_word_m1;
                            if (mp_words_popped < sym_words)
                                mp_words_popped <= mp_words_popped + 9'd1;
                        end else begin
                            case (mod_sel)
                                2'b01:   mp_word <= {4'b0000,   mp_word[31:4]};
                                2'b10:   mp_word <= {6'b000000, mp_word[31:6]};
                                default: mp_word <= {2'b00,     mp_word[31:2]};
                            endcase
                            mp_dibit_rem <= mp_dibit_rem - 4'd1;
                        end
                    end

                    if (mp_k == mp_next_sp)
                        mp_next_sp <= mp_next_sp + 11'd12;

                    if (mp_k == K_MAX[10:0]) begin
                        freq_wr_bank <= ~freq_wr_bank;
                        if (cur_sym_idx == 7'd67) begin
                            cur_sym_idx   <= 7'd0;
                            cur_frame_num <= cur_frame_num + 2'd1;
                        end else begin
                            cur_sym_idx <= cur_sym_idx + 7'd1;
                        end
                        mp_state <= MP_IDLE;
                    end else begin
                        mp_k <= mp_k + 11'd1;
                    end
                end

                MP_T2_FREQ: begin
                    if (fifo_cnt > 11'd0) begin
                        freq_wr_en     <= 1'b1;
                        freq_wr_bank_d <= freq_wr_bank;
                        freq_wr_addr   <= mp_fft_bin;
                        freq_wr_data   <= fifo_rd_data; // Pre-mapped complex carrier {Q[15:0], I[15:0]}
                        if (mp_k == K_MAX[10:0]) begin
                            freq_wr_bank <= ~freq_wr_bank;
                            mp_state     <= MP_IDLE;
                        end else begin
                            mp_k <= mp_k + 11'd1;
                        end
                    end
                end

                MP_T2_P1: begin
                    if (fifo_cnt > 11'd0) begin
                        if (t2_p1_cnt == 11'd2047) begin
                            t2_p1_cnt      <= 11'd0;
                            p1_attach_next <= 1'b1;
                            mp_state       <= MP_IDLE;
                        end else begin
                            t2_p1_cnt <= t2_p1_cnt + 11'd1;
                        end
                    end
                end

                default: mp_state <= MP_IDLE;
            endcase

            // Update freq_avail counter
            case ({freq_push_done, iff_finish})
                2'b10: freq_avail <= freq_avail + 2'd1;
                2'b01: freq_avail <= freq_avail - 2'd1;
                default: ;
            endcase

            // ----------------------------------------------------------------
            // 2. Frequency BRAM -> Xilinx 2K IFFT Streamer
            // ----------------------------------------------------------------
            if (!m_axis_fft_tvalid || m_axis_fft_tready) begin
                m_axis_fft_tvalid <= iff_p1_valid;
                m_axis_fft_tlast  <= iff_p1_last;
                m_axis_fft_tdata  <= iff_p1_guard ? 32'd0 : freq_rd_data;
                iff_p1_valid      <= 1'b0;
                iff_p1_last       <= 1'b0;
            end

            if (iff_start) begin
                iff_active              <= 1'b1;
                iff_cnt                 <= 11'd0;
                ifft_gi_fifo[ifft_gi_wr] <= freq_bank_gi[freq_rd_bank];
                ifft_p1_fifo[ifft_gi_wr] <= freq_bank_has_p1[freq_rd_bank];
                ifft_gi_wr              <= ifft_gi_wr + 2'd1;
            end else if (iff_step) begin
                iff_p1_valid <= 1'b1;
                iff_p1_last  <= (iff_cnt == 11'd2047);
                iff_p1_guard <= iff_is_guard;
                if (iff_cnt == 11'd2047) begin
                    iff_active   <= 1'b0;
                    freq_rd_bank <= ~freq_rd_bank;
                end else begin
                    iff_cnt <= iff_cnt + 11'd1;
                end
            end

            // Track IFFT in-flight frames
            case ({iff_start, t_wr_fft_done})
                2'b10: ifft_inflight <= ifft_inflight + 3'd1;
                2'b01: ifft_inflight <= ifft_inflight - 3'd1;
                default: ;
            endcase

            // ----------------------------------------------------------------
            // 3. IFFT Output Capture -> 4-Bank time_mem
            // ----------------------------------------------------------------
            if (s_axis_fft_tvalid) begin
                if (s_axis_fft_tlast || (t_wr_cnt == 11'd2047)) begin
                    t_bank_has_p1[t_wr_bank] <= ifft_p1_fifo[ifft_gi_rd];
                    t_bank_gi[t_wr_bank]     <= ifft_gi_fifo[ifft_gi_rd];
                    ifft_gi_rd               <= ifft_gi_rd + 2'd1;
                    t_wr_cnt                 <= 11'd0;
                    t_wr_bank                <= t_wr_bank + 2'd1;
                end else begin
                    t_wr_cnt <= t_wr_cnt + 11'd1;
                end
            end

            case ({t_wr_done, t_rd_done})
                2'b10: time_avail <= time_avail + 3'd1;
                2'b01: time_avail <= time_avail - 3'd1;
                default: ;
            endcase

            // ----------------------------------------------------------------
            // 4. GI Inserter Readout (paced by interp_in_req)
            // ----------------------------------------------------------------
            gi_p1_valid <= 1'b0;
            if (interp_in_req) begin
                gi_p1_valid <= 1'b1;
                if (t_rd_active) begin
                    gi_p1_is_p1 <= cur_bank_p1;
                    gi_p1_zero  <= 1'b0;
                    gi_p1_pos   <= t_rd_pos;
                    if (t_rd_in_p1 && (t_rd_pos == 12'd2047)) begin
                        // Finished streaming P1 preamble from p1_mem -> immediately stream P2[0] from t_rd_bank!
                        sym_count                 <= sym_count + 32'd1;
                        t_rd_in_p1                <= 1'b0;
                        t_bank_has_p1[t_rd_bank]  <= 1'b0;
                        p1_buf_busy               <= 1'b0;
                        t_rd_pos                  <= 12'd0;
                    end else if (!t_rd_in_p1 && (t_rd_pos == sym_total_m1)) begin
                        sym_count <= sym_count + 32'd1;
                        t_rd_bank <= t_rd_bank_next;
                        t_rd_pos  <= 12'd0;
                        // Stay active if another symbol is already buffered (or arriving right now)
                        if (time_avail > 3'd1 || t_wr_done) begin
                            t_rd_active <= 1'b1;
                            t_rd_in_p1  <= next_bank_has_p1;
                        end else begin
                            t_rd_active      <= 1'b0;
                            t_rd_in_p1       <= 1'b0;
                            underrun_latched <= 1'b1;
                            underrun_count   <= underrun_count + 32'd1;
                        end
                    end else begin
                        t_rd_pos <= t_rd_pos + 12'd1;
                    end
                end else begin
                    // Pre-check next-cycle startup without emitting an extra silent sample.
                    if (time_avail >= (t2_mode ? 3'd2 : 3'd1)) begin
                        t_rd_active <= 1'b1;
                        t_rd_in_p1  <= t2_mode && t_bank_has_p1[t_rd_bank];
                        gi_p1_is_p1 <= t2_mode && t_bank_has_p1[t_rd_bank];
                        t_rd_pos    <= 12'd1; // sample 0 is being read right now!
                        gi_p1_pos   <= 12'd0;
                        gi_p1_zero  <= 1'b0;
                    end else begin
                        gi_p1_is_p1 <= 1'b0;
                        gi_p1_pos   <= 12'd0;
                        gi_p1_zero  <= 1'b1;
                    end
                end
            end

            // Stage 4a: Capture 16-sample cyclic postfix and register windowed sample + CFR recip LUT
            cfr_s1_valid <= gi_p1_valid;
            if (gi_p1_valid) begin
                cfr_s1_i     <= gi_win_i;
                cfr_s1_q     <= gi_win_q;
                cfr_s1_inv_m <= cfr_inv_m;
                cfr_s1_msb   <= cfr_msb;
                cfr_s1_small <= (cfr_r_raw < 16'd64);
                cfr_s1_allow <= !gi_p1_zero && !gi_p1_is_p1;
                if (gi_p1_zero) begin
                    prev_sym_valid <= 1'b0;
                end else if ((gi_p1_pos >= {2'b0, gi_len}) && (gi_p1_pos < ({2'b0, gi_len} + 12'd16))) begin
                    prev_post_i[gi_post_off[3:0]] <= $signed(t_rd_data[15:0]);
                    prev_post_q[gi_post_off[3:0]] <= $signed(t_rd_data[31:16]);
                    if (gi_post_off[3:0] == 4'd15)
                        prev_sym_valid <= 1'b1;
                end
            end

            // Stage 4b: Register radial-CFR + TX_GAIN scaled GI output -> interp3_fir
            gi_out_valid <= cfr_s1_valid;
            gi_out_clip  <= cfr_s1_valid && (sc_clip_i || sc_clip_q);
            if (cfr_s1_valid) begin
                gi_out_i <= sat16_21(sc_i_21);
                gi_out_q <= sat16_21(sc_q_21);
            end

            // Count clipped output samples across baseband gain, 3x FIR, narrowband HB & PA DPD stages
            if ((gi_out_valid && gi_out_clip) || (interp3_en && tx_fir_clip) || ((nb_div != 2'd0) && tx_nb_clip) || (dpd_en && tx_dpd_clip))
                clip_count <= clip_count + 32'd1;
            if (cfr_s1_valid && cfr_hit)
                cfr_clip_count <= cfr_clip_count + 32'd1;
            if (dpd_en && tx_dpd_clip)
                dpd_clip_count <= dpd_clip_count + 32'd1;
        end
    end

    assign tx_active     = core_rst_n && t_rd_active;
    assign fifo_underrun = underrun_latched;

    // Bypass mux: enable=0 -> stock Tezuka raw IQ TX; enable=1 -> FPGA DVB-T TX
    assign dac_valid_out = enable ? tx_dpd_valid : upack_rd_valid;
    assign dac_i_out     = enable ? tx_dpd_i     : upack_i_in;
    assign dac_q_out     = enable ? tx_dpd_q     : upack_q_in;

endmodule

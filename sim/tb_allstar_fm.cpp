// ============================================================================
// tb_allstar_fm.cpp — Full Closed-Loop Verilator Verification Testbench
// for LibreSDR AllStar/EchoLink Full-DSP NBFM FPGA Core (rtl/allstar_fm_axi.v)
// ============================================================================
// Verifies end-to-end over AXI4-Lite + 1.536 MSPS IQ loopback:
//   1. AXI MAGIC ("ASLF"), VERSION, and hard zero-leakage TX mute when unkeyed
//   2. Closed-loop 1 kHz NBFM TX -> 1.536 MSPS IQ -> CIC/CORDIC RX demod + RSSI + SQL
//   3. Hardware CTCSS 100.0 Hz encode -> Goertzel decode lock & 141.3 Hz rejection
//   4. Hardware DCS Golay(23,12) encode -> decode lock
//   5. Hardware 8-Tone Goertzel DTMF decoder across "*3501#" over FM RF loopback
//   6. Hardware Morse CW ID engine ("N0") generation & RX audio recovery
// ============================================================================
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vallstar_fm_axi.h"
#include "verilated.h"

static constexpr double PI = 3.14159265358979323846;

// Register offsets
enum {
    REG_CTRL         = 0x00,
    REG_STATUS       = 0x04,
    REG_MAGIC        = 0x08,
    REG_VERSION      = 0x0C,
    REG_SQL_TH       = 0x10,
    REG_NOISE_TH     = 0x14,
    REG_TELEMETRY    = 0x18,
    REG_PEAK_DEV     = 0x1C,
    REG_RX_GAIN_DEV  = 0x20,
    REG_TX_IQ_SCALE  = 0x24,
    REG_CTCSS_COEFF  = 0x28,
    REG_CTCSS_TH     = 0x2C,
    REG_CTCSS_PWR    = 0x30,
    REG_TX_CTCSS_INC = 0x34,
    REG_DCS_CFG      = 0x38,
    REG_DTMF_TH      = 0x3C,
    REG_DTMF_POP     = 0x40,
    REG_RX_AUDIO     = 0x44,
    REG_TX_AUDIO     = 0x48,
    REG_BEEP_INC     = 0x4C,
    REG_BEEP_CTRL    = 0x50,
    REG_CW_INC       = 0x54,
    REG_CW_CTRL      = 0x58,
    REG_CW_CHAR      = 0x5C,
    REG_FIFO_CLR     = 0x60,
};

struct SimHarness {
    Vallstar_fm_axi top;
    uint64_t iq_ticks = 0;

    SimHarness() {
        top.s_axi_aclk    = 0;
        top.s_axi_aresetn = 0;
        top.s_axi_awaddr  = 0;
        top.s_axi_awvalid = 0;
        top.s_axi_wdata   = 0;
        top.s_axi_wstrb   = 0xF;
        top.s_axi_wvalid  = 0;
        top.s_axi_bready  = 1;
        top.s_axi_araddr  = 0;
        top.s_axi_arvalid = 0;
        top.s_axi_rready  = 1;

        top.iq_clk         = 0;
        top.iq_rst_n       = 0;
        top.rx1_i_in       = 0;
        top.rx1_q_in       = 0;
        top.rx2_i_in       = 0;
        top.rx2_q_in       = 0;
        top.rx_strobe_in   = 1;
        top.upack_i1_in    = 0;
        top.upack_q1_in    = 0;
        top.upack_i2_in    = 0;
        top.upack_q2_in    = 0;
        top.upack_rd_valid = 1;
        top.dac_rd_req     = 1;
    }

    void tick_axi() {
        top.s_axi_aclk = 1; top.eval();
        top.s_axi_aclk = 0; top.eval();
    }

    void tick_iq(int n = 1) {
        for (int i = 0; i < n; ++i) {
            top.iq_clk = 1; top.eval();
            top.iq_clk = 0; top.eval();
            // Advance AXI clock a few cycles so CDC stays responsive
            for (int a = 0; a < 2; ++a) tick_axi();
            iq_ticks++;
        }
    }

    void reset() {
        top.s_axi_aresetn = 0;
        top.iq_rst_n = 0;
        for (int i = 0; i < 8; ++i) tick_iq();
        top.s_axi_aresetn = 1;
        top.iq_rst_n = 1;
        for (int i = 0; i < 8; ++i) tick_iq();
    }

    void axi_write(uint8_t addr, uint32_t data) {
        top.s_axi_awaddr  = addr;
        top.s_axi_awvalid = 1;
        top.s_axi_wdata   = data;
        top.s_axi_wstrb   = 0xF;
        top.s_axi_wvalid  = 1;
        top.s_axi_bready  = 1;
        int aw_done = 0, w_done = 0;
        for (int guard = 0; guard < 32; ++guard) {
            tick_axi();
            if (top.s_axi_awready) { aw_done = 1; top.s_axi_awvalid = 0; }
            if (top.s_axi_wready)  { w_done  = 1; top.s_axi_wvalid  = 0; }
            if (aw_done && w_done && top.s_axi_bvalid) break;
        }
        top.s_axi_awvalid = 0;
        top.s_axi_wvalid  = 0;
        tick_axi();
    }

    uint32_t axi_read(uint8_t addr) {
        top.s_axi_araddr  = addr;
        top.s_axi_arvalid = 1;
        top.s_axi_rready  = 1;
        uint32_t val = 0;
        for (int guard = 0; guard < 32; ++guard) {
            tick_axi();
            if (top.s_axi_arready) top.s_axi_arvalid = 0;
            if (top.s_axi_rvalid) {
                val = top.s_axi_rdata;
                break;
            }
        }
        top.s_axi_arvalid = 0;
        tick_axi();
        return val;
    }

    // Push 1 audio sample (8 kSPS) and advance 192 IQ clocks (1.536M / 8k = 192), draining RX FIFO
    void step_audio_sample(int16_t tx_sample, std::vector<int16_t>* rx_out, std::string* dtmf_out) {
        static const char* DMAP = "0123456789ABCD*#";
        axi_write(REG_TX_AUDIO, (uint16_t)tx_sample);
        tick_iq(192);
        // Drain any available RX samples
        for (int k = 0; k < 4; ++k) {
            uint32_t r = axi_read(REG_RX_AUDIO);
            if (!(r & (1U << 16))) break;
            if (rx_out) rx_out->push_back((int16_t)(r & 0xFFFFU));
        }
        // Drain any decoded HW DTMF digits
        for (int k = 0; k < 4; ++k) {
            uint32_t d = axi_read(REG_DTMF_POP);
            if (!(d & (1U << 8))) break;
            if (dtmf_out) dtmf_out->push_back(DMAP[d & 0xFU]);
        }
    }
};

// Standard Golay(23,12) DCS encoder: 9-bit octal code + 3-bit marker (100b) + 11-bit parity
static uint32_t dcs_golay23(uint16_t octal_code) {
    // Convert octal digits (e.g. 023 -> binary 0*64 + 2*8 + 3 = 19)
    uint32_t data = ((octal_code & 0x1FFU) | (4U << 9)); // 12-bit: [11:9]=100, [8:0]=code
    // Generator polynomial for Golay(23,12): 0xAE3 (x^11 + x^9 + x^7 + x^6 + x^5 + x + 1)
    uint32_t rem = data << 11;
    for (int i = 22; i >= 11; --i) {
        if (rem & (1U << i)) rem ^= (0xC75U << (i - 11));
    }
    return ((data << 11) | (rem & 0x7FFU)) & 0x7FFFFFU;
}

static uint32_t ctcss_coeff_q15(double freq_hz) {
    int32_t c = (int32_t)llround(2.0 * std::cos(2.0 * PI * freq_hz / 8000.0) * 32768.0);
    return (uint32_t)(c & 0x3FFFF);
}

static uint32_t dds_inc_48k(double freq_hz) {
    return (uint32_t)llround((freq_hz / 48000.0) * 4294967296.0);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    SimHarness sim;
    sim.reset();

    // ------------------------------------------------------------------------
    // TEST 1: AXI Magic, Version, and Hard Unkeyed Zero-Leakage Mute
    // ------------------------------------------------------------------------
    uint32_t magic = sim.axi_read(REG_MAGIC);
    uint32_t ver   = sim.axi_read(REG_VERSION);
    printf("[1/6] MAGIC=0x%08X VER=0x%08X\n", magic, ver);
    if (magic != 0x41534C46U || ver != 0x00010000U) {
        fprintf(stderr, "FAIL: unexpected MAGIC/VERSION\n");
        return 1;
    }

    // Enable core with PTT=0 -> must output exact 0, 0 on DAC!
    sim.axi_write(REG_CTRL, (1U << 0) | (1U << 17));
    sim.tick_iq(64);
    if (sim.top.dac_i1_out != 0 || sim.top.dac_q1_out != 0) {
        fprintf(stderr, "FAIL: TX not muted when PTT=0 (I=%d Q=%d)\n", sim.top.dac_i1_out, sim.top.dac_q1_out);
        return 1;
    }
    printf("      PASS: Hard zero-leakage TX mute confirmed.\n");

    // ------------------------------------------------------------------------
    // TEST 2: Closed-Loop 1 kHz NBFM Audio Loopback + RSSI + Squelch + Dev
    // ------------------------------------------------------------------------
    // CTRL: enable(0) | ptt(1) | hpf(4) | loopback(17)
    uint32_t ctrl_base = (1U << 0) | (1U << 1) | (1U << 4) | (1U << 17);
    sim.axi_write(REG_SQL_TH, (800U << 16) | 1200U);
    sim.axi_write(REG_NOISE_TH, (12000U << 16) | 8000U);
    sim.axi_write(REG_RX_GAIN_DEV, (27307U << 16) | 256U); // +/-5 kHz dev, 1.0x RX gain
    sim.axi_write(REG_TX_IQ_SCALE, (2600U << 16) | 16384U);
    sim.axi_write(REG_CTRL, ctrl_base);

    std::vector<int16_t> rx_pcm;
    for (int n = 0; n < 640; ++n) { // 80 ms @ 8 kSPS
        int16_t s = (int16_t)llround(9000.0 * std::sin(2.0 * PI * 1000.0 * n / 8000.0));
        sim.step_audio_sample(s, &rx_pcm, nullptr);
    }
    uint32_t st  = sim.axi_read(REG_STATUS);
    uint32_t tel = sim.axi_read(REG_TELEMETRY);
    uint32_t dev = sim.axi_read(REG_PEAK_DEV) & 0xFFFFU;
    uint16_t rssi = tel & 0xFFFFU;
    uint16_t noise = (tel >> 16) & 0xFFFFU;

    // Measure 1 kHz tone power vs broadband noise in tail 400 samples
    double re1k = 0.0, im1k = 0.0, tot_e = 0.0;
    int start = (int)rx_pcm.size() > 400 ? (int)rx_pcm.size() - 400 : 0;
    int cnt = (int)rx_pcm.size() - start;
    for (int i = 0; i < cnt; ++i) {
        double v = (double)rx_pcm[start + i];
        tot_e += v * v;
        double ph = 2.0 * PI * 1000.0 * i / 8000.0;
        re1k += v * std::cos(ph);
        im1k += v * std::sin(ph);
    }
    double tone_e = 2.0 * (re1k * re1k + im1k * im1k) / (double)cnt;
    double snr_db = 10.0 * std::log10(tone_e / std::max(1.0, tot_e - tone_e));
    printf("[2/6] NBFM 1 kHz Loopback: samples=%zu RSSI=%u Noise=%u PeakDev=%u (%.2f kHz) SQL=%d SNR=%.1f dB\n",
           rx_pcm.size(), rssi, noise, dev, (dev * 5.0) / 6827.0, (st >> 2) & 1, snr_db);
    if (!((st >> 2) & 1) || rssi < 5000 || snr_db < 15.0) {
        fprintf(stderr, "FAIL: NBFM loopback check failed\n");
        return 1;
    }
    printf("      PASS: Clean NBFM modulation/demodulation + RSSI + Squelch verified.\n");

    // ------------------------------------------------------------------------
    // TEST 3: Hardware CTCSS 100.0 Hz Encode -> Goertzel Decode Lock & Reject
    // ------------------------------------------------------------------------
    sim.axi_write(REG_CTCSS_COEFF, ctcss_coeff_q15(100.0));
    sim.axi_write(REG_CTCSS_TH, 5000U);
    sim.axi_write(REG_TX_CTCSS_INC, dds_inc_48k(100.0));
    sim.axi_write(REG_CTRL, ctrl_base | (1U << 6) | (1U << 9) | (1U << 18)); // rx_ctcss + tx_ctcss + cor_mode=1

    for (int n = 0; n < 1800; ++n) { // 225 ms (>2 Goertzel blocks)
        sim.step_audio_sample(0, nullptr, nullptr);
    }
    st = sim.axi_read(REG_STATUS);
    uint32_t pl_pwr = sim.axi_read(REG_CTCSS_PWR);
    int pl_lock_ok = (st >> 3) & 1;
    int cor_ok     = (st >> 5) & 1;
    printf("[3/6] HW CTCSS 100.0 Hz: lock=%d cor=%d power=%u\n", pl_lock_ok, cor_ok, pl_pwr);
    if (!pl_lock_ok || !cor_ok) {
        fprintf(stderr, "FAIL: Hardware CTCSS 100.0 Hz failed to lock\n");
        return 1;
    }

    // Now retune RX CTCSS to 141.3 Hz while TX stays on 100.0 Hz -> must unlock!
    sim.axi_write(REG_CTCSS_COEFF, ctcss_coeff_q15(141.3));
    for (int n = 0; n < 2600; ++n) { // 325 ms (>3 blocks, past miss hysteresis)
        sim.step_audio_sample(0, nullptr, nullptr);
    }
    st = sim.axi_read(REG_STATUS);
    uint32_t pl_pwr_wrong = sim.axi_read(REG_CTCSS_PWR);
    int pl_lock_wrong = (st >> 3) & 1;
    printf("      HW CTCSS wrong-tone (141.3 vs 100.0 Hz): lock=%d power=%u\n", pl_lock_wrong, pl_pwr_wrong);
    if (pl_lock_wrong != 0) {
        fprintf(stderr, "FAIL: Hardware CTCSS falsely locked on wrong tone\n");
        return 1;
    }
    printf("      PASS: Hardware CTCSS lock & wrong-tone rejection verified.\n");

    // ------------------------------------------------------------------------
    // TEST 4: Hardware DCS Golay(23,12) Code 023 Encode -> Decode Lock
    // ------------------------------------------------------------------------
    uint32_t dcs_cw = dcs_golay23(023);
    sim.axi_write(REG_DCS_CFG, (44U << 24) | dcs_cw); // amp = 44<<6 = 2816
    sim.axi_write(REG_CTRL, ctrl_base | (1U << 7) | (1U << 10) | (2U << 18)); // rx_dcs + tx_dcs + cor_mode=2
    int dcs_locked = 0;
    for (int n = 0; n < 4500; ++n) { // ~560 ms (~3.3 codewords @ 134.4 bps)
        sim.step_audio_sample(0, nullptr, nullptr);
        if ((sim.axi_read(REG_STATUS) >> 4) & 1) { dcs_locked = 1; break; }
    }
    printf("[4/6] HW DCS 023 (Golay 0x%06X): lock=%d\n", dcs_cw, dcs_locked);
    if (!dcs_locked) {
        fprintf(stderr, "FAIL: Hardware DCS 023 failed to lock\n");
        return 1;
    }
    printf("      PASS: Hardware DCS Golay(23,12) encode/decode verified.\n");

    // ------------------------------------------------------------------------
    // TEST 5: Hardware 8-Tone Goertzel DTMF Decoder over FM RF Loopback ("*3501#")
    // ------------------------------------------------------------------------
    sim.axi_write(REG_DTMF_TH, 15000U);
    sim.axi_write(REG_FIFO_CLR, 0x7U);
    sim.axi_write(REG_CTRL, ctrl_base | (1U << 13) | (1U << 14)); // dtmf_en + dtmf_mute

    struct DtmfTone { char ch; double f1; double f2; };
    const DtmfTone seq[] = {
        {'*', 941.0, 1209.0},
        {'3', 697.0, 1477.0},
        {'5', 770.0, 1336.0},
        {'0', 941.0, 1336.0},
        {'1', 697.0, 1209.0},
        {'#', 941.0, 1477.0},
    };
    std::string decoded;
    for (const auto& t : seq) {
        // 80 ms tone (640 samples @ 8 kSPS)
        for (int n = 0; n < 640; ++n) {
            int16_t s = (int16_t)llround(
                5200.0 * std::sin(2.0 * PI * t.f1 * n / 8000.0) +
                5200.0 * std::sin(2.0 * PI * t.f2 * n / 8000.0));
            sim.step_audio_sample(s, nullptr, &decoded);
        }
        // 60 ms inter-digit silence (480 samples @ 8 kSPS)
        for (int n = 0; n < 480; ++n) {
            sim.step_audio_sample(0, nullptr, &decoded);
        }
    }
    printf("[5/6] HW DTMF Decoder over FM Loopback: expected=\"*3501#\" decoded=\"%s\"\n", decoded.c_str());
    if (decoded != "*3501#") {
        fprintf(stderr, "FAIL: Hardware DTMF decode mismatch\n");
        return 1;
    }
    printf("      PASS: All 6 DTMF digits decoded cleanly in FPGA hardware.\n");

    // ------------------------------------------------------------------------
    // TEST 6: Hardware Morse CW ID Generator ("N0")
    // ------------------------------------------------------------------------
    const char* cw_str = "N0";
    for (int i = 0; cw_str[i]; ++i) {
        sim.axi_write(REG_CW_CHAR, ((uint32_t)i << 8) | (uint8_t)cw_str[i]);
        sim.tick_iq(4);
    }
    sim.axi_write(REG_CW_INC, dds_inc_48k(800.0));
    sim.axi_write(REG_CTRL, ctrl_base); // voice silent, CW mixes in HW
    sim.axi_write(REG_FIFO_CLR, 0x1U);
    // dot_ms = 20 ms (fast sim), amp_hi = 48 (48<<7 = 6144), len = 2, trigger = bit 31
    sim.axi_write(REG_CW_CTRL, (1U << 31) | (2U << 24) | (48U << 16) | 20U);

    int saw_cw_busy = 0;
    std::vector<int16_t> cw_rx;
    double cw_max = 0.0;
    for (int n = 0; n < 1200; ++n) {
        sim.step_audio_sample(0, &cw_rx, nullptr);
        if ((sim.axi_read(REG_STATUS) >> 7) & 1) saw_cw_busy = 1;
    }
    for (int16_t s : cw_rx) {
        if (std::fabs((double)s) > cw_max) cw_max = std::fabs((double)s);
    }
    printf("[6/6] HW Morse CW ID (\"N0\"): saw_busy=%d rx_peak=%.0f\n", saw_cw_busy, cw_max);
    if (!saw_cw_busy || cw_max < 1500.0) {
        fprintf(stderr, "FAIL: Hardware Morse CW ID did not modulate cleanly\n");
        return 1;
    }
    printf("      PASS: Hardware Morse CW ID verified.\n");
    printf("=== ALL 6 ALLSTAR FULL-DSP FPGA VERILATOR TESTS PASSED! ===\n");
    return 0;
}

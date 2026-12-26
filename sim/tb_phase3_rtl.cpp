// ============================================================================
// Phase 3 RTL End-to-End Verilator Verification Suite (3A + 3B + 3C)
// ============================================================================
// Tests all three Phase 3 FPGA upgrades inside real dvbt_tx_axi + dvbt_rx_axi:
//   1. 3B (TX PA DPD LUT): Verifies 128-entry AXI R/W, Rapp PA linearization
//      (+AM-AM & AM-PM compensation) improving 64-QAM MER and ACLR shoulders!
//   2. 3C (RX 54-bin Channel Tilt & Per-Bin MER Tap): Feeds a tilted
//      frequency-selective channel into dvbt_rx_axi and verifies 54-bin
//      |H(f)|^2 tilt accuracy and per-bin MER across the full 2K passband!
//   3. 3A (FPGA Analog NTSC AM-VSB & FM-ATV HW RX DSP): Streams genuine 525i
//      SMPTE color bars + 1 kHz FM audio IQ into dvbt_rx_axi ntsc_mode=1 & 2,
//      decodes 2:1 packed CVBS via ntsc_demod_process_cvbs() + reads 16 kHz
//      HW PCM FIFO, verifying lock, color bars, and 1 kHz audio tone SNR!
// ============================================================================

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

#include "Vdvbt_tx_axi.h"
#include "Vdvbt_rx_axi.h"
#include "verilated.h"

#include "ntsc_demod.h"
#include "ntsc_tx_core.h"

static constexpr double PI_D = 3.14159265358979323846;

static uint16_t bitrev11(uint16_t v) {
    uint16_t r = 0;
    for (int i = 0; i < 11; ++i) r = (uint16_t)((r << 1) | ((v >> i) & 1));
    return r;
}

static void fft_2k(std::vector<std::complex<double>>& a, bool inverse) {
    const int N = 2048;
    for (int i = 1, j = 0; i < N; ++i) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (int len = 2; len <= N; len <<= 1) {
        double ang = (inverse ? 2.0 : -2.0) * PI_D / len;
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (int i = 0; i < N; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (int j = 0; j < len / 2; ++j) {
                auto u = a[i + j];
                auto v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

struct XfftModel {
    bool inverse;
    double scale;
    bool bitrev_out;
    std::vector<std::complex<double>> in_buf;
    std::deque<uint32_t> out_q;
    std::deque<uint8_t> out_last;

    XfftModel(bool inv, double sc, bool br) : inverse(inv), scale(sc), bitrev_out(br) {
        in_buf.reserve(2048);
    }
    void reset() { in_buf.clear(); out_q.clear(); out_last.clear(); }
    void step(bool tvalid, uint32_t tdata, bool tlast, bool& out_v, uint32_t& out_d, bool& out_l) {
        if (tvalid) {
            int16_t re = (int16_t)(tdata & 0xFFFFU);
            int16_t im = (int16_t)((tdata >> 16) & 0xFFFFU);
            in_buf.emplace_back((double)re, (double)im);
            if (tlast || in_buf.size() == 2048) {
                if (in_buf.size() == 2048) {
                    fft_2k(in_buf, inverse);
                    for (int i = 0; i < 2048; ++i) {
                        int idx = bitrev_out ? bitrev11((uint16_t)i) : i;
                        int ri = (int)std::llround(in_buf[idx].real() * scale);
                        int ii = (int)std::llround(in_buf[idx].imag() * scale);
                        if (ri > 32767) ri = 32767; else if (ri < -32768) ri = -32768;
                        if (ii > 32767) ii = 32767; else if (ii < -32768) ii = -32768;
                        uint32_t w = ((uint32_t)(uint16_t)(int16_t)ii << 16) | (uint16_t)(int16_t)ri;
                        out_q.push_back(w);
                        out_last.push_back(i == 2047 ? 1 : 0);
                    }
                }
                in_buf.clear();
            }
        }
        if (!out_q.empty()) {
            out_v = true;
            out_d = out_q.front(); out_q.pop_front();
            out_l = out_last.front() != 0; out_last.pop_front();
        } else {
            out_v = false; out_d = 0; out_l = false;
        }
    }
};

// AXI4-Lite helpers
template <typename T>
static void axi_write(T* dut, uint8_t addr, uint32_t val, int& cyc) {
    dut->s_axi_awaddr = addr;
    dut->s_axi_awvalid = 1;
    dut->s_axi_wdata = val;
    dut->s_axi_wstrb = 0xF;
    dut->s_axi_wvalid = 1;
    dut->s_axi_bready = 1;
    for (int t = 0; t < 32; ++t) {
        dut->s_axi_aclk = 0; dut->iq_clk = 0; dut->eval();
        dut->s_axi_aclk = 1; dut->iq_clk = 1; dut->eval();
        cyc++;
        if (dut->s_axi_awready) dut->s_axi_awvalid = 0;
        if (dut->s_axi_wready)  dut->s_axi_wvalid = 0;
        if (dut->s_axi_bvalid) {
            dut->s_axi_aclk = 0; dut->iq_clk = 0; dut->eval();
            dut->s_axi_aclk = 1; dut->iq_clk = 1; dut->eval();
            cyc++;
            break;
        }
    }
    dut->s_axi_awvalid = 0; dut->s_axi_wvalid = 0; dut->s_axi_bready = 0;
}

template <typename T>
static uint32_t axi_read(T* dut, uint8_t addr, int& cyc) {
    dut->s_axi_araddr = addr;
    dut->s_axi_arvalid = 1;
    dut->s_axi_rready = 1;
    uint32_t res = 0;
    for (int t = 0; t < 32; ++t) {
        dut->s_axi_aclk = 0; dut->iq_clk = 0; dut->eval();
        dut->s_axi_aclk = 1; dut->iq_clk = 1; dut->eval();
        cyc++;
        if (dut->s_axi_arready) dut->s_axi_arvalid = 0;
        if (dut->s_axi_rvalid) {
            res = dut->s_axi_rdata;
            dut->s_axi_aclk = 0; dut->iq_clk = 0; dut->eval();
            dut->s_axi_aclk = 1; dut->iq_clk = 1; dut->eval();
            cyc++;
            break;
        }
    }
    dut->s_axi_arvalid = 0; dut->s_axi_rready = 0;
    return res;
}

// Nonlinear Rapp PA + AM-PM model (Asat=18000, p=2.5, peak -14 deg phase shift)
static std::complex<double> pa_model(std::complex<double> x) {
    const double Asat = 18000.0;
    const double p = 2.5;
    double r = std::abs(x);
    if (r < 1e-6) return x;
    double u = r / Asat;
    double am_gain = 1.0 / std::pow(1.0 + std::pow(u, 2.0 * p), 1.0 / (2.0 * p));
    double phi = (-14.0 * PI_D / 180.0) * (u * u) / (1.0 + u * u);
    return x * (am_gain * std::complex<double>(std::cos(phi), std::sin(phi)));
}

// Compute out-of-band ACLR (dB) and in-band passband power for 3x oversampled DVB-T IQ
static double measure_aclr_db(const std::vector<std::complex<double>>& iq) {
    const int N = 2048;
    int blocks = (int)iq.size() / N;
    if (blocks < 4) return 0.0;
    std::vector<double> psd(N, 0.0);
    std::vector<std::complex<double>> buf(N);
    for (int b = 2; b < blocks; ++b) {
        for (int i = 0; i < N; ++i) {
            double w = 0.5 - 0.5 * std::cos(2.0 * PI_D * i / (N - 1));
            buf[i] = iq[b * N + i] * w;
        }
        fft_2k(buf, false);
        for (int i = 0; i < N; ++i) psd[i] += std::norm(buf[i]);
    }
    // 3x oversampled 2K DVB-T occupies bins [-284..+284] (1705/6 = 284); adjacent channel = [340..880]
    double in_p = 0.0, adj_p = 0.0;
    for (int k = -260; k <= 260; ++k) in_p += psd[(k + N) & (N - 1)];
    for (int k = 360; k <= 880; ++k) {
        adj_p += psd[(k + N) & (N - 1)];
        adj_p += psd[(-k + N) & (N - 1)];
    }
    adj_p *= 0.5;
    return 10.0 * std::log10((adj_p + 1e-18) / (in_p + 1e-18));
}

static std::vector<std::complex<double>> run_tx_64qam(bool enable_dpd) {
    Vdvbt_tx_axi tx;
    XfftModel ifft(true, 1.0 / 256.0, true);
    int cyc = 0;
    tx.s_axi_aclk = 0; tx.s_axi_aresetn = 0;
    tx.iq_clk = 0; tx.iq_rst_n = 0;
    tx.s_axi_awvalid = 0; tx.s_axi_wvalid = 0; tx.s_axi_bready = 0;
    tx.s_axi_arvalid = 0; tx.s_axi_rready = 0;
    tx.upack_rd_valid = 0; tx.upack_i_in = 0; tx.upack_q_in = 0;
    tx.upack_i2_in = 0; tx.upack_q2_in = 0;
    tx.dac_rd_req = 1;
    tx.m_axis_fft_cfg_tready = 1; tx.m_axis_fft_tready = 1;
    tx.s_axis_fft_tvalid = 0; tx.s_axis_fft_tdata = 0; tx.s_axis_fft_tlast = 0;
    for (int i = 0; i < 8; ++i) {
        tx.s_axi_aclk = 0; tx.iq_clk = 0; tx.eval();
        tx.s_axi_aclk = 1; tx.iq_clk = 1; tx.eval();
    }
    tx.s_axi_aresetn = 1; tx.iq_rst_n = 1;
    for (int i = 0; i < 8; ++i) {
        tx.s_axi_aclk = 0; tx.iq_clk = 0; tx.eval();
        tx.s_axi_aclk = 1; tx.iq_clk = 1; tx.eval();
    }

    // Program exact inverse Rapp + AM-PM DPD table into 0x40/0x44
    const double Asat = 18000.0;
    const double p = 2.5;
    const double lin_target = 0.72; // linear small-signal gain target so peaks stay inside DAC headroom
    axi_write(&tx, 0x40, 0, cyc);
    uint32_t expected_entry40 = 0;
    for (int k = 0; k < 128; ++k) {
        double r_in = (k + 0.5) * 256.0;
        double y_des = r_in * lin_target;
        if (y_des > Asat * 0.96) y_des = Asat * 0.96;
        // Exact inverse of Rapp AM-AM: r_pa = y / (1 - (y/Asat)^(2p))^(1/(2p))
        double ratio = y_des / Asat;
        double denom = 1.0 - std::pow(ratio, 2.0 * p);
        if (denom < 0.04) denom = 0.04;
        double r_pre = y_des / std::pow(denom, 1.0 / (2.0 * p));
        double g_mag = r_pre / r_in;
        if (g_mag > 3.5) g_mag = 3.5;
        double u = r_pre / Asat;
        double phi_pa = (-14.0 * PI_D / 180.0) * (u * u) / (1.0 + u * u);
        double phi_pre = -phi_pa;
        int16_t gi = (int16_t)std::llround(g_mag * std::cos(phi_pre) * 8192.0);
        int16_t gq = (int16_t)std::llround(g_mag * std::sin(phi_pre) * 8192.0);
        uint32_t w = ((uint32_t)(uint16_t)gq << 16) | (uint16_t)gi;
        if (k == 40) expected_entry40 = w;
        axi_write(&tx, 0x44, w, cyc);
    }
    // Verify AXI readback of entry 40
    axi_write(&tx, 0x40, 40, cyc);
    uint32_t rb40 = axi_read(&tx, 0x44, cyc);
    if (rb40 != expected_entry40) {
        std::fprintf(stderr, "[3B] FAIL: DPD LUT readback mismatch got=0x%08X exp=0x%08X\n", rb40, expected_entry40);
        std::exit(1);
    }

    // Configure 64-QAM Rate 2/3, 3x FIR, RC win=2, HW TX FEC, gain=15000, CFR=25000
    axi_write(&tx, 0x14, 15000U, cyc);
    axi_write(&tx, 0x38, 25000U, cyc);
    uint32_t ctrl = 1U | (0U << 1) | (1U << 4) | (1U << 5) | (2U << 8) | (2U << 10) | (1U << 13) | (enable_dpd ? (1U << 18) : 0U);
    axi_write(&tx, 0x00, ctrl, cyc);

    // Feed deterministic 188B MPEG-TS packets (47 words/pkt)
    std::vector<uint32_t> ts_words;
    uint32_t lfsr = 0x12345678U;
    for (int p_idx = 0; p_idx < 300; ++p_idx) {
        uint8_t pkt[188];
        pkt[0] = 0x47; pkt[1] = 0x01; pkt[2] = 0x00; pkt[3] = (uint8_t)(0x10 | (p_idx & 0xF));
        for (int b = 4; b < 188; ++b) {
            lfsr = lfsr * 1664525U + 1013904223U;
            pkt[b] = (uint8_t)(lfsr >> 24);
        }
        for (int w = 0; w < 47; ++w) {
            uint32_t wd = (uint32_t)pkt[4*w] | ((uint32_t)pkt[4*w+1] << 8) |
                          ((uint32_t)pkt[4*w+2] << 16) | ((uint32_t)pkt[4*w+3] << 24);
            ts_words.push_back(wd);
        }
    }

    std::vector<std::complex<double>> out_iq;
    out_iq.reserve(280000);
    size_t wpos = 0;
    bool prev_rd = false;
    uint32_t prev_w = 0;
    for (int step = 0; step < 300000; ++step) {
        bool fv = false, fl = false; uint32_t fd = 0;
        ifft.step(tx.m_axis_fft_tvalid != 0, tx.m_axis_fft_tdata, tx.m_axis_fft_tlast != 0, fv, fd, fl);
        tx.s_axis_fft_tvalid = fv ? 1 : 0;
        tx.s_axis_fft_tdata  = fd;
        tx.s_axis_fft_tlast  = fl ? 1 : 0;
        tx.upack_rd_valid = prev_rd ? 1 : 0;
        tx.upack_i_in = (uint16_t)(prev_w & 0xFFFFU);
        tx.upack_q_in = (uint16_t)((prev_w >> 16) & 0xFFFFU);

        tx.s_axi_aclk = 0; tx.iq_clk = 0; tx.eval();
        tx.s_axi_aclk = 1; tx.iq_clk = 1; tx.eval();

        prev_rd = (tx.upack_rd_en != 0);
        if (prev_rd) {
            prev_w = ts_words[wpos % ts_words.size()];
            wpos++;
        }
        if (tx.dac_valid_out && step > 35000) {
            int16_t di = (int16_t)tx.dac_i_out;
            int16_t dq = (int16_t)tx.dac_q_out;
            out_iq.emplace_back((double)di, (double)dq);
        }
    }
    return out_iq;
}

static bool test_3b_and_3c() {
    std::printf("\n=== TEST 1 (3B): Hardware TX PA Pre-Distortion (DPD) LUT ===\n");
    auto iq_off = run_tx_64qam(false);
    auto iq_on  = run_tx_64qam(true);

    std::vector<std::complex<double>> pa_off(iq_off.size()), pa_on(iq_on.size());
    for (size_t i = 0; i < iq_off.size(); ++i) pa_off[i] = pa_model(iq_off[i] * 1.0);
    for (size_t i = 0; i < iq_on.size(); ++i)  pa_on[i]  = pa_model(iq_on[i]);

    double aclr_off = measure_aclr_db(pa_off);
    double aclr_on  = measure_aclr_db(pa_on);
    std::printf("[3B] PA output ACLR: DPD OFF = %.2f dB | DPD ON = %.2f dB (improvement = %+.2f dB)\n",
                aclr_off, aclr_on, aclr_off - aclr_on);
    if (aclr_on > aclr_off - 8.0) {
        std::fprintf(stderr, "[3B] FAIL: Expected >= 8 dB ACLR improvement from PA DPD!\n");
        return false;
    }

    // Also run pa_off vs pa_on through dvbt_rx_axi to verify MER gain AND 3C Channel Tilt/MER Tap!
    auto run_rx = [](const std::vector<std::complex<double>>& rx_iq, bool apply_tilt,
                     double& out_mer, std::vector<double>& bin_hpwr_db, std::vector<double>& bin_mer_db) -> bool {
        Vdvbt_rx_axi rx;
        XfftModel fft(false, 1.0 / 64.0, false);
        int cyc = 0;
        rx.s_axi_aclk = 0; rx.s_axi_aresetn = 0; rx.fec_clk_sim = 0;
        rx.iq_clk = 0; rx.iq_rst_n = 0;
        rx.s_axi_awvalid = 0; rx.s_axi_wvalid = 0; rx.s_axi_bready = 0;
        rx.s_axi_arvalid = 0; rx.s_axi_rready = 0;
        rx.strobe_in = 0; rx.re_in = 0; rx.im_in = 0; rx.re2_in = 0; rx.im2_in = 0;
        rx.m_axis_fft_cfg_tready = 1; rx.m_axis_fft_tready = 1;
        rx.s_axis_fft_tvalid = 0; rx.s_axis_fft_tdata = 0; rx.s_axis_fft_tlast = 0;
        for (int i = 0; i < 8; ++i) {
            rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.fec_clk_sim = 0; rx.eval();
            rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.fec_clk_sim = 1; rx.eval();
        }
        rx.s_axi_aresetn = 1; rx.iq_rst_n = 1;
        for (int i = 0; i < 8; ++i) {
            rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.fec_clk_sim = 0; rx.eval();
            rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.fec_clk_sim = 1; rx.eval();
        }
        // Enable DVB-T RX: 3x decimator, GI=1/32, HW FEC, Rate 2/3, 64-QAM (constel=2)
        uint32_t ctrl = 1U | (0U << 1) | (1U << 4) | (1U << 6) | (1U << 7) | (1U << 11) | (2U << 14);
        axi_write(&rx, 0x00, ctrl, cyc);

        // Optional tilted complex FIR channel (simple 2-tap complex slope: h[0]=1.0, h[1]=0.35j -> ~+6 dB across BW)
        std::complex<double> prev_s(0.0, 0.0);
        for (size_t k = 0; k < rx_iq.size(); ++k) {
            std::complex<double> s = rx_iq[k] * 0.12;
            if (apply_tilt) {
                // Frequency-tilted channel: H(w) = 1.0 + 0.45*j*e^(-j*w) -> |H(w)|^2 = 1.2025 + 0.9*sin(w)
                // Across 3x-oversampled passband w in [-pi/3, +pi/3]: +5.9 dB linear tilt!
                std::complex<double> y = s + std::complex<double>(0.0, 0.45) * prev_s;
                prev_s = s;
                s = y * 0.75;
            }
            int ri = (int)std::llround(s.real());
            int ii = (int)std::llround(s.imag());
            if (ri > 32767) ri = 32767; else if (ri < -32768) ri = -32768;
            if (ii > 32767) ii = 32767; else if (ii < -32768) ii = -32768;

            bool fv = false, fl = false; uint32_t fd = 0;
            fft.step(rx.m_axis_fft_tvalid != 0, rx.m_axis_fft_tdata, rx.m_axis_fft_tlast != 0, fv, fd, fl);
            rx.s_axis_fft_tvalid = fv ? 1 : 0;
            rx.s_axis_fft_tdata  = fd;
            rx.s_axis_fft_tlast  = fl ? 1 : 0;
            rx.strobe_in = 1;
            rx.re_in = (uint16_t)(int16_t)ri;
            rx.im_in = (uint16_t)(int16_t)ii;

            for (int sub = 0; sub < 2; ++sub) {
                rx.fec_clk_sim = 0;
                if (sub == 0) { rx.s_axi_aclk = 0; rx.iq_clk = 0; }
                rx.eval();
                rx.fec_clk_sim = 1;
                if (sub == 0) { rx.s_axi_aclk = 1; rx.iq_clk = 1; }
                rx.eval();
            }
        }
        // Let CDC snapshots flush
        for (int i = 0; i < 40; ++i) {
            rx.strobe_in = 0;
            rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.fec_clk_sim = 0; rx.eval();
            rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.fec_clk_sim = 1; rx.eval();
        }
        uint32_t st = axi_read(&rx, 0x08, cyc);
        uint32_t meta = axi_read(&rx, 0x88, cyc);
        uint32_t nbins = (meta >> 17) & 0x7FU;
        uint32_t seq   = meta & 0xFFFFU;
        if (nbins != 54 || seq == 0 || ((st & 3U) != 3U)) {
            std::fprintf(stderr, "[3C] FAIL: st=0x%08X nbins=%u seq=%u\n", st, nbins, seq);
            return false;
        }
        bin_hpwr_db.clear(); bin_mer_db.clear();
        double sum_zz = 0, sum_zh = 0, sum_hh = 0;
        for (int b = 0; b < 54; ++b) {
            axi_write(&rx, 0x80, (uint32_t)(b * 4 + 0), cyc);
            uint32_t hpwr = axi_read(&rx, 0x84, cyc);
            axi_write(&rx, 0x80, (uint32_t)(b * 4 + 1), cyc);
            uint32_t zz   = axi_read(&rx, 0x84, cyc);
            axi_write(&rx, 0x80, (uint32_t)(b * 4 + 2), cyc);
            uint32_t zh   = axi_read(&rx, 0x84, cyc);
            axi_write(&rx, 0x80, (uint32_t)(b * 4 + 3), cyc);
            uint32_t hh   = axi_read(&rx, 0x84, cyc);
            sum_zz += (double)zz; sum_zh += (double)zh; sum_hh += (double)hh;
            bin_hpwr_db.push_back(hpwr > 0 ? 10.0 * std::log10((double)hpwr) : -99.0);
            double den = 2.0 * (double)zz * (double)hh - (double)zh * (double)zh;
            double m = (zh > 0 && hh > 0) ? (den <= 0.0 ? 50.0 : 10.0 * std::log10((double)zh * (double)zh / den)) : 0.0;
            if (m > 50.0) m = 50.0;
            bin_mer_db.push_back(m);
        }
        double den = 2.0 * sum_zz * sum_hh - sum_zh * sum_zh;
        out_mer = (den <= 0.0) ? 50.0 : 10.0 * std::log10(sum_zh * sum_zh / den);
        return true;
    };

    double mer_off = 0, mer_on = 0, mer_tilt = 0;
    std::vector<double> hp_off, bm_off, hp_on, bm_on, hp_tilt, bm_tilt;
    if (!run_rx(pa_off, false, mer_off, hp_off, bm_off)) return false;
    if (!run_rx(pa_on,  false, mer_on,  hp_on,  bm_on))  return false;
    std::printf("[3B] 64-QAM RX MER through PA: DPD OFF = %.2f dB | DPD ON = %.2f dB (gain = %+.2f dB)\n",
                mer_off, mer_on, mer_on - mer_off);
    if (mer_on < mer_off + 6.0) {
        std::fprintf(stderr, "[3B] FAIL: Expected >= +6 dB MER improvement through nonlinear PA!\n");
        return false;
    }

    std::printf("\n=== TEST 2 (3C): Live 54-Bin In-Band Channel Tilt & Per-Carrier MER Tap ===\n");
    if (!run_rx(pa_on, true, mer_tilt, hp_tilt, bm_tilt)) return false;
    // Compare tilt: average of upper bins [44..50] minus lower bins [3..9]
    double flat_lo = 0, flat_hi = 0, tilt_lo = 0, tilt_hi = 0, mer_avg = 0;
    for (int b = 3; b <= 9; ++b)  { flat_lo += hp_on[b];   tilt_lo += hp_tilt[b]; }
    for (int b = 44; b <= 50; ++b){ flat_hi += hp_on[b];   tilt_hi += hp_tilt[b]; }
    for (int b = 2; b <= 51; ++b) mer_avg += bm_on[b];
    double flat_slope = (flat_hi - flat_lo) / 7.0;
    double tilt_slope = (tilt_hi - tilt_lo) / 7.0;
    mer_avg /= 50.0;
    std::printf("[3C] Flat channel slope = %+.2f dB | Tilted channel slope = %+.2f dB (expected ~+5.0..+6.5 dB)\n",
                flat_slope, tilt_slope);
    std::printf("[3C] 54-bin mean per-carrier MER = %.2f dB (overall %.2f dB)\n", mer_avg, mer_on);
    if (std::fabs(flat_slope) > 1.2 || tilt_slope < 4.0 || tilt_slope > 7.5 || mer_avg < 30.0) {
        std::fprintf(stderr, "[3C] FAIL: Channel tilt or per-bin MER out of expected bounds!\n");
        return false;
    }
    return true;
}

static bool test_3a_ntsc(NtscMode mode) {
    const char* name = (mode == NTSC_MODE_AM_VSB) ? "AM-VSB (9.6 MSPS, 4.5 MHz audio)" : "FM-ATV (14.4 MSPS, 6.0 MHz audio)";
    std::printf("\n=== TEST 3 (3A): FPGA Hardware NTSC RX DSP — %s ===\n", name);
    double fs_hz   = (mode == NTSC_MODE_AM_VSB) ? NTSC_AM_FS_HZ : NTSC_FM_FS_HZ;
    double aud_mhz = (mode == NTSC_MODE_AM_VSB) ? 4.5 : 6.0;

    size_t n_iq = 0;
    int16_t* iq_buf = ntsc_build_iq_buffer(mode, fs_hz, aud_mhz, 1000.0, &n_iq);
    if (!iq_buf || n_iq == 0) { std::fprintf(stderr, "[3A] Failed to generate NTSC IQ\n"); return false; }

    Vdvbt_rx_axi rx;
    int cyc = 0;
    rx.s_axi_aclk = 0; rx.s_axi_aresetn = 0; rx.fec_clk_sim = 0;
    rx.iq_clk = 0; rx.iq_rst_n = 0;
    rx.s_axi_awvalid = 0; rx.s_axi_wvalid = 0; rx.s_axi_bready = 0;
    rx.s_axi_arvalid = 0; rx.s_axi_rready = 0;
    rx.strobe_in = 0; rx.re_in = 0; rx.im_in = 0; rx.re2_in = 0; rx.im2_in = 0;
    rx.m_axis_fft_cfg_tready = 1; rx.m_axis_fft_tready = 1;
    rx.s_axis_fft_tvalid = 0; rx.s_axis_fft_tdata = 0; rx.s_axis_fft_tlast = 0;
    for (int i = 0; i < 8; ++i) {
        rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.eval();
        rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.eval();
    }
    rx.s_axi_aresetn = 1; rx.iq_rst_n = 1;
    for (int i = 0; i < 8; ++i) {
        rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.eval();
        rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.eval();
    }

    // Program FPGA NTSC RX DSP registers (0x8C..0x9C)
    uint32_t decim = (mode == NTSC_MODE_AM_VSB) ? 60U : 90U;
    double w_fm = 2.0 * PI_D * (aud_mhz * 1e6) / fs_hz;
    double cw = std::cos(w_fm);
    int16_t fm_a0 = (int16_t)std::llround((-cw / (1.0 - cw)) * 32768.0);
    uint32_t ntsc_cfg = (0U) | (1U << 1) | (1U << 2) | (decim << 8) | ((uint32_t)(uint16_t)fm_a0 << 16);
    int32_t  vc_w0  = (int32_t)std::llround((-NTSC_AM_CARRIER_OFF_HZ / fs_hz) * 4294967296.0);
    double aud_bb = (mode == NTSC_MODE_AM_VSB) ? (aud_mhz * 1e6 - NTSC_AM_CARRIER_OFF_HZ) : (aud_mhz * 1e6);
    uint32_t aud_w0 = (uint32_t)std::llround((aud_bb / fs_hz) * 4294967296.0);
    auto make_trap = [&](double f_hz) -> uint32_t {
        double w = 2.0 * PI_D * f_hz / fs_hz;
        int16_t re = (int16_t)std::llround(std::cos(w) * 16384.0);
        int16_t im = (int16_t)std::llround(std::sin(w) * 16384.0);
        return ((uint32_t)(uint16_t)im << 16) | (uint16_t)re;
    };
    axi_write(&rx, 0x8C, ntsc_cfg, cyc);
    axi_write(&rx, 0x90, (uint32_t)vc_w0, cyc);
    axi_write(&rx, 0x94, aud_w0, cyc);
    axi_write(&rx, 0x98, make_trap(aud_bb - 20000.0), cyc);
    axi_write(&rx, 0x9C, make_trap(aud_bb + 20000.0), cyc);
    uint32_t mode_bits = (mode == NTSC_MODE_AM_VSB) ? (1U << 23) : (2U << 23);
    axi_write(&rx, 0x00, 1U | mode_bits, cyc);

    // Wait 12 cycles for CDC handshake
    for (int i = 0; i < 12; ++i) {
        rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.eval();
        rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.eval();
    }

    // Stream ~55 ms (~3.3 fields) scaled to realistic 12-bit AD9363A slow_attack AGC (~+-900 LSBs)
    // using real 2R2T AD9363A 1-in-4 strobe_in cadence (l_clk = 4 * Fs) AND +35 kHz TX crystal offset!
    size_t total_samp = (size_t)(fs_hz * 0.055);
    std::vector<int16_t> cvbs_out;
    cvbs_out.reserve(total_samp + 1024);
    std::vector<int16_t> aud_pcm;
    aud_pcm.reserve(2048);

    double cfo_hz = (mode == NTSC_MODE_AM_VSB) ? 35000.0 : 0.0;
    double cfo_ph = 0.0;
    double cfo_step = 2.0 * PI_D * cfo_hz / fs_hz;

    for (size_t k = 0; k < total_samp; ++k) {
        size_t idx = k % n_iq;
        double si = (double)(iq_buf[2 * idx] >> 4); // Realistic 12-bit AD9363A amplitude (~+-930)
        double sq = (double)(iq_buf[2 * idx + 1] >> 4);
        int16_t ii, qq;
        if (cfo_hz != 0.0) {
            double c = std::cos(cfo_ph), s = std::sin(cfo_ph);
            cfo_ph += cfo_step;
            if (cfo_ph > PI_D) cfo_ph -= 2.0 * PI_D;
            ii = (int16_t)std::llround(si * c - sq * s);
            qq = (int16_t)std::llround(sq * c + si * s);
        } else {
            ii = (int16_t)si;
            qq = (int16_t)sq;
        }
        // 1 active strobe clock + 3 idle clocks = exact AD9363A 2R2T l_clk = 4 * Fs cadence!
        for (int sub = 0; sub < 4; ++sub) {
            rx.strobe_in = (sub == 0) ? 1 : 0;
            rx.re_in = (uint16_t)ii;
            rx.im_in = (uint16_t)qq;
            rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.eval();
            rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.eval();

            if (rx.strobe_out) {
                cvbs_out.push_back((int16_t)rx.re_out);
                cvbs_out.push_back((int16_t)rx.im_out);
            }
        }
        // Drain hardware 16 kHz audio FIFO periodically
        if ((k & 4095U) == 4095U) {
            rx.strobe_in = 0;
            for (int d = 0; d < 32; ++d) {
                uint32_t st = axi_read(&rx, 0xA0, cyc);
                if (!(st & 1U)) break;
                uint32_t aw = axi_read(&rx, 0xA4, cyc);
                aud_pcm.push_back((int16_t)(aw & 0xFFFFU));
                aud_pcm.push_back((int16_t)((aw >> 16) & 0xFFFFU));
            }
        }
    }
    rx.strobe_in = 0;
    for (int i = 0; i < 32; ++i) {
        rx.s_axi_aclk = 0; rx.iq_clk = 0; rx.eval();
        rx.s_axi_aclk = 1; rx.iq_clk = 1; rx.eval();
    }
    uint32_t aud_stat = axi_read(&rx, 0xA0, cyc);
    int vc_locked = (int)((aud_stat >> 16) & 1U);
    int iq_peak   = (int)((aud_stat >> 20) & 0xFFFU);

    // Feed FPGA packed CVBS stream into C line/color/JPEG backend
    auto* dem = (NtscDemod*)std::calloc(1, sizeof(NtscDemod));
    int frames = 0;
    auto on_frame = [](const uint8_t*, size_t, void* u) { (*(int*)u)++; };
    ntsc_demod_init(dem, mode, fs_hz, 1, 0, aud_mhz, on_frame, &frames, nullptr, nullptr);
    ntsc_demod_process_cvbs(dem, cvbs_out.data(), cvbs_out.size());

    // Measure 1 kHz audio tone SNR on FPGA hardware 16 kHz PCM output using exact least-squares tone fit
    // (ntsc_tx_core.h snaps tone_hz to an integer cycle count over 66.733 ms -> ~1004.0 Hz!)
    double aud_snr_db = -99.0;
    if (aud_pcm.size() > 480) {
        const int N = 256;
        const int off = (int)aud_pcm.size() - N;
        double dur_s = (double)n_iq / fs_hz;
        double f_tone = std::round(1000.0 * dur_s) / dur_s;
        double w = 2.0 * PI_D * f_tone / 16000.0;
        double mean = 0.0;
        for (int i = 0; i < N; ++i) mean += (double)aud_pcm[off + i];
        mean /= N;
        // Least-squares fit x[i] = A*cos(w*i) + B*sin(w*i)
        double cc = 0, ss = 0, cs = 0, xc = 0, xs = 0;
        for (int i = 0; i < N; ++i) {
            double c = std::cos(w * i), s = std::sin(w * i);
            double x = (double)aud_pcm[off + i] - mean;
            cc += c * c; ss += s * s; cs += c * s;
            xc += x * c; xs += x * s;
        }
        double det = cc * ss - cs * cs;
        double A = (ss * xc - cs * xs) / det;
        double B = (cc * xs - cs * xc) / det;
        double sig_p = 0.0, err_p = 0.0;
        for (int i = 0; i < N; ++i) {
            double x = (double)aud_pcm[off + i] - mean;
            double fit = A * std::cos(w * i) + B * std::sin(w * i);
            sig_p += fit * fit;
            err_p += (x - fit) * (x - fit);
        }
        if (err_p < 1e-6) err_p = 1e-6;
        aud_snr_db = 10.0 * std::log10(sig_p / err_p);
    }

    // Check SMPTE 7-bar Y luma ordering (White > Yellow > Cyan > Green > Magenta > Red > Blue)
    double bar_y[7] = {0};
    for (int b = 0; b < 7; ++b) {
        int x0 = b * (NTSC_OUT_W / 7) + 12;
        int x1 = (b + 1) * (NTSC_OUT_W / 7) - 12;
        double sum = 0.0; int cnt = 0;
        for (int y = 40; y < 120; ++y)
            for (int x = x0; x < x1; ++x) { sum += dem->fld_y[y * NTSC_OUT_W + x]; cnt++; }
        bar_y[b] = sum / cnt;
    }
    bool mono_ok = (bar_y[0] > bar_y[1] - 4) && (bar_y[1] > bar_y[2] + 5) &&
                   (bar_y[2] > bar_y[3] + 5) && (bar_y[3] > bar_y[4] + 15) &&
                   (bar_y[4] > bar_y[5] + 5) && (bar_y[5] > bar_y[6] + 15);

    std::printf("[3A] %s: vc_locked=%d iq_peak=%d | hsync=%d vsync=%d color=%d frames=%d | aud_pcm=%zu (1kHz SNR=%.1f dB)\n",
                name, vc_locked, iq_peak, dem->hsync_locked, dem->vsync_locked, dem->color_locked,
                frames, aud_pcm.size(), aud_snr_db);
    std::printf("[3A] SMPTE 7-bar Y: W=%.0f Y=%.0f C=%.0f G=%.0f M=%.0f R=%.0f B=%.0f (monotonic=%s)\n",
                bar_y[0], bar_y[1], bar_y[2], bar_y[3], bar_y[4], bar_y[5], bar_y[6], mono_ok ? "OK" : "FAIL");

    bool ok = dem->hsync_locked && dem->vsync_locked && dem->color_locked && frames >= 1 &&
              mono_ok && aud_snr_db >= 30.0 && (mode == NTSC_MODE_FM_ATV || vc_locked == 1);
    std::free(dem);
    std::free(iq_buf);
    if (!ok) {
        std::fprintf(stderr, "[3A] FAIL on %s!\n", name);
        return false;
    }
    return true;
}

int main() {
    if (!test_3b_and_3c()) return 1;
    if (!test_3a_ntsc(NTSC_MODE_AM_VSB)) return 1;
    if (!test_3a_ntsc(NTSC_MODE_FM_ATV)) return 1;
    std::printf("\n=== ALL PHASE 3 (3A + 3B + 3C) RTL TESTS PASSED ===\n");
    return 0;
}

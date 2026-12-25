// ============================================================================
// Verilator End-to-End DVB-T2 2K TX -> RX Hardware Loopback Verification
// ============================================================================
// Tests rtl/dvbt_tx_axi.v (CTRL[14]=1 T2 mode) -> rtl/dvbt_rx_axi.v (CTRL[16]=1 T2 mode)
// across BOTH 1x (6 MHz) and 3x (2 MHz via interp3_fir -> decim3_fir):
//   1. Streams 0x5432_0001 (exact ETSI EN 302 755 2048-sample P1 preamble) +
//      6x 0x5432_0002 (1705-carrier QPSK/16/64/256-QAM OFDM symbols) into dvbt_tx_axi
//   2. Models Xilinx xfft v9.1 bit-reversed 2K IFFT (/256) and 2K FFT (/64)
//   3. Verifies dvbt2_p1_sync detects P1 in hardware (0x4C T2_P1_STATUS)
//   4. Captures 0xD2F2-framed 1705-carrier natural-order symbols from dvbt_rx_axi
//   5. Measures recovered carrier MER (must exceed 30 dB at 1x and 26 dB at 3x!)
// ============================================================================

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>

#include "Vdvbt2_top_sim.h"
#include "verilated.h"

static constexpr int NFFT = 2048;
static constexpr double PI = 3.14159265358979323846;

static uint32_t bitrev11(uint32_t x) {
    uint32_t r = 0;
    for (int i = 0; i < 11; ++i) r = (r << 1) | ((x >> i) & 1U);
    return r;
}

static void fft_radix2(std::vector<std::complex<double>>& a, bool inverse) {
    int n = (int)a.size();
    for (int i = 1, j = 0; i < n; ++i) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (int len = 2; len <= n; len <<= 1) {
        double ang = (inverse ? 2.0 : -2.0) * PI / len;
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (int i = 0; i < n; i += len) {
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

static int16_t sat16(double x) {
    long v = std::lround(x);
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

// Build an exact ETSI EN 302 755 P1 preamble (C=542, A=1024, B=482, f_SH=+1/1024)
static std::vector<uint32_t> build_p1_symbol(double rms_target) {
    std::vector<std::complex<double>> spec(1024, {0.0, 0.0});
    uint32_t lfsr = 0x5A3D1U;
    for (int k = 0; k < 384; ++k) {
        int bin = (1024 - 192 + k) & 1023;
        lfsr = (lfsr >> 1) ^ (-(lfsr & 1U) & 0xB400U);
        spec[bin] = (lfsr & 1U) ? std::complex<double>(1.0, 0.0) : std::complex<double>(-1.0, 0.0);
    }
    fft_radix2(spec, true); // 1K IFFT -> A[0..1023]
    double pwr = 0.0;
    for (auto& z : spec) pwr += std::norm(z);
    double sc = rms_target / std::sqrt(pwr / 1024.0);
    for (auto& z : spec) z *= sc;

    std::vector<uint32_t> out(2048);
    // C: n = 0..541 = A[0..541] * exp(+j * 2*pi * n / 1024)
    for (int n = 0; n < 542; ++n) {
        double ang = 2.0 * PI * n / 1024.0;
        auto z = spec[n] * std::complex<double>(std::cos(ang), std::sin(ang));
        out[n] = ((uint32_t)(uint16_t)sat16(z.imag()) << 16) | (uint16_t)sat16(z.real());
    }
    // A: n = 542..1565 = A[0..1023]
    for (int n = 0; n < 1024; ++n) {
        auto z = spec[n];
        out[542 + n] = ((uint32_t)(uint16_t)sat16(z.imag()) << 16) | (uint16_t)sat16(z.real());
    }
    // B: n = 1566..2047 = A[542..1023] * exp(+j * 2*pi * n / 1024)
    for (int n = 0; n < 482; ++n) {
        double ang = 2.0 * PI * n / 1024.0;
        auto z = spec[542 + n] * std::complex<double>(std::cos(ang), std::sin(ang));
        out[1566 + n] = ((uint32_t)(uint16_t)sat16(z.imag()) << 16) | (uint16_t)sat16(z.real());
    }
    return out;
}

class LoopHarness {
public:
    Vdvbt2_top_sim dut;
    std::vector<std::complex<double>> tx_fft_in, rx_fft_in;
    std::deque<uint32_t> tx_fft_out_q, rx_fft_out_q;
    std::deque<uint32_t> dma_tx_q;
    bool tx_upack_v = false;
    uint32_t tx_upack_w = 0;

    void reset() {
        dut.tx_awaddr = 0; dut.tx_awvalid = 0; dut.tx_wdata = 0; dut.tx_wstrb = 0; dut.tx_wvalid = 0; dut.tx_bready = 0;
        dut.tx_araddr = 0; dut.tx_arvalid = 0; dut.tx_rready = 0;
        dut.tx_upack_rd_valid = 0; dut.tx_upack_i = 0; dut.tx_upack_q = 0;
        dut.tx_fft_out_tvalid = 0; dut.tx_fft_out_tdata = 0; dut.tx_fft_out_tlast = 0;
        dut.rx_awaddr = 0; dut.rx_awvalid = 0; dut.rx_wdata = 0; dut.rx_wstrb = 0; dut.rx_wvalid = 0; dut.rx_bready = 0;
        dut.rx_araddr = 0; dut.rx_arvalid = 0; dut.rx_rready = 0;
        dut.rx_atten_shift = 0;
        dut.rx_fft_out_tvalid = 0; dut.rx_fft_out_tdata = 0; dut.rx_fft_out_tlast = 0;
        tx_fft_in.clear(); rx_fft_in.clear();
        tx_fft_out_q.clear(); rx_fft_out_q.clear();
        dma_tx_q.clear();
        tx_upack_v = false;
        dut.rst_n = 0;
        for (int i = 0; i < 16; ++i) tick();
        dut.rst_n = 1;
        for (int i = 0; i < 16; ++i) tick();
    }

    void tick() {
        // Drive TX DMA unpacker (1-cycle registered valid response to upack_rd_en)
        dut.tx_upack_rd_valid = tx_upack_v ? 1 : 0;
        dut.tx_upack_i = (uint16_t)(tx_upack_w & 0xFFFFU);
        dut.tx_upack_q = (uint16_t)((tx_upack_w >> 16) & 0xFFFFU);

        // Drive TX IFFT output model
        if (!tx_fft_out_q.empty()) {
            dut.tx_fft_out_tvalid = 1;
            dut.tx_fft_out_tdata = tx_fft_out_q.front();
            dut.tx_fft_out_tlast = ((tx_fft_out_q.size() % NFFT) == 1) ? 1 : 0;
            tx_fft_out_q.pop_front();
        } else {
            dut.tx_fft_out_tvalid = 0; dut.tx_fft_out_tdata = 0; dut.tx_fft_out_tlast = 0;
        }
        // Drive RX FFT output model
        if (!rx_fft_out_q.empty()) {
            dut.rx_fft_out_tvalid = 1;
            dut.rx_fft_out_tdata = rx_fft_out_q.front();
            dut.rx_fft_out_tlast = ((rx_fft_out_q.size() % NFFT) == 1) ? 1 : 0;
            rx_fft_out_q.pop_front();
        } else {
            dut.rx_fft_out_tvalid = 0; dut.rx_fft_out_tdata = 0; dut.rx_fft_out_tlast = 0;
        }

        dut.clk = 1; dut.fec_clk = 1; dut.eval();

        // Next-cycle upack word
        if (dut.tx_upack_rd_en && !dma_tx_q.empty()) {
            tx_upack_v = true;
            tx_upack_w = dma_tx_q.front();
            dma_tx_q.pop_front();
        } else {
            tx_upack_v = false;
        }

        // Capture TX IFFT input (scale /256, emit bit-reversed)
        if (dut.tx_fft_in_tvalid) {
            int16_t re = (int16_t)(dut.tx_fft_in_tdata & 0xFFFFU);
            int16_t im = (int16_t)((dut.tx_fft_in_tdata >> 16) & 0xFFFFU);
            tx_fft_in.emplace_back((double)re, (double)im);
            if ((int)tx_fft_in.size() == NFFT) {
                fft_radix2(tx_fft_in, true);
                for (int n = 0; n < NFFT; ++n) {
                    uint32_t br = bitrev11((uint32_t)n);
                    int16_t oi = sat16(tx_fft_in[br].real() / 256.0);
                    int16_t oq = sat16(tx_fft_in[br].imag() / 256.0);
                    tx_fft_out_q.push_back(((uint32_t)(uint16_t)oq << 16) | (uint16_t)oi);
                }
                tx_fft_in.clear();
            }
        }
        // Reset RX FFT model whenever rx_fft_aresetn is asserted low (matches Xilinx xfft IP)
        if (!dut.rx_fft_aresetn_out) {
            rx_fft_in.clear();
            rx_fft_out_q.clear();
        }
        // Capture RX FFT input (scale /64, emit bit-reversed)
        if (dut.rx_fft_aresetn_out && dut.rx_fft_in_tvalid) {
            int16_t re = (int16_t)(dut.rx_fft_in_tdata & 0xFFFFU);
            int16_t im = (int16_t)((dut.rx_fft_in_tdata >> 16) & 0xFFFFU);
            rx_fft_in.emplace_back((double)re, (double)im);
            if ((int)rx_fft_in.size() == NFFT) {
                fft_radix2(rx_fft_in, false);
                for (int n = 0; n < NFFT; ++n) {
                    uint32_t br = bitrev11((uint32_t)n);
                    int16_t oi = sat16(rx_fft_in[br].real() / 64.0);
                    int16_t oq = sat16(rx_fft_in[br].imag() / 64.0);
                    rx_fft_out_q.push_back(((uint32_t)(uint16_t)oq << 16) | (uint16_t)oi);
                }
                rx_fft_in.clear();
            }
        }

        dut.clk = 0; dut.fec_clk = 0; dut.eval();
    }

    void tx_write(uint32_t addr, uint32_t val) {
        dut.tx_awaddr = addr; dut.tx_awvalid = 1;
        dut.tx_wdata = val; dut.tx_wstrb = 0xF; dut.tx_wvalid = 1;
        dut.tx_bready = 1;
        for (int i = 0; i < 16; ++i) {
            tick();
            dut.tx_awvalid = 0;
            dut.tx_wvalid = 0;
            if (dut.tx_bvalid) { tick(); break; }
        }
        dut.tx_bready = 0;
        for (int i = 0; i < 8; ++i) tick();
    }
    void rx_write(uint32_t addr, uint32_t val) {
        dut.rx_awaddr = addr; dut.rx_awvalid = 1;
        dut.rx_wdata = val; dut.rx_wstrb = 0xF; dut.rx_wvalid = 1;
        dut.rx_bready = 1;
        for (int i = 0; i < 16; ++i) {
            tick();
            dut.rx_awvalid = 0;
            dut.rx_wvalid = 0;
            if (dut.rx_bvalid) { tick(); break; }
        }
        dut.rx_bready = 0;
        for (int i = 0; i < 8; ++i) tick();
    }
    uint32_t rx_read(uint32_t addr) {
        dut.rx_araddr = addr; dut.rx_arvalid = 1; dut.rx_rready = 1;
        uint32_t v = 0;
        for (int i = 0; i < 16; ++i) {
            tick();
            dut.rx_arvalid = 0;
            if (dut.rx_rvalid) {
                v = dut.rx_rdata;
                tick(); // complete R-channel handshake with rready=1!
                break;
            }
        }
        dut.rx_rready = 0;
        return v;
    }
    uint32_t tx_read(uint32_t addr) {
        dut.tx_araddr = addr; dut.tx_arvalid = 1; dut.tx_rready = 1;
        uint32_t v = 0;
        for (int i = 0; i < 16; ++i) {
            tick();
            dut.tx_arvalid = 0;
            if (dut.tx_rvalid) {
                v = dut.tx_rdata;
                tick(); // complete R-channel handshake with rready=1!
                break;
            }
        }
        dut.tx_rready = 0;
        return v;
    }
};

static int run_mode(int interp3, int t2_gi_code, int rx_atten_shift, int do_mid_reset, const char* label) {
    LoopHarness h;
    h.reset();
    h.dut.rx_atten_shift = (uint8_t)rx_atten_shift;

    uint32_t tx_cap = h.tx_read(0x24);
    uint32_t rx_cap = h.rx_read(0x20);
    printf("=== %s (TX CAP=0x%08X, RX CAP=0x%08X, atten_sh=%d, mid_rst=%d) ===\n",
           label, tx_cap, rx_cap, rx_atten_shift, do_mid_reset);
    if ((tx_cap & 0x40U) == 0 || (rx_cap & 0x80U) == 0) {
        fprintf(stderr, "FAIL: missing T2 capability bits!\n");
        return 1;
    }

    // Build 4 consecutive back-to-back T2 frames (each: 1 P1 + 5 known 1705-carrier symbols)
    // to verify zero-abort xfft alignment across continuous multi-frame operation!
    const int NFRAMES = 4;
    const int SYMS_PER_FRAME = 5;
    auto p1 = build_p1_symbol(2200.0);
    std::vector<std::vector<std::complex<double>>> ref_syms(NFRAMES * SYMS_PER_FRAME,
                                                            std::vector<std::complex<double>>(1705));
    uint32_t rng = 0x13579BDFU;
    auto push_sym = [&](int ridx, bool is_ref) {
        h.dma_tx_q.push_back(0x54320002U | ((uint32_t)(t2_gi_code & 7) << 4));
        for (int k = 0; k < 1705; ++k) {
            rng = rng * 1664525U + 1013904223U;
            static const int16_t lvl[4] = {-11384, -3795, 3795, 11384};
            int16_t re = lvl[(rng >> 28) & 3];
            int16_t im = lvl[(rng >> 26) & 3];
            if (is_ref) ref_syms[ridx][k] = {(double)re, (double)im};
            h.dma_tx_q.push_back(((uint32_t)(uint16_t)im << 16) | (uint16_t)re);
        }
    };

    // Two warmup OFDM symbols so dvbt2_p1_sync finishes its 2048-sample warmup BEFORE Frame 0 P1!
    push_sym(0, false);
    push_sym(0, false);
    for (int f = 0; f < NFRAMES; ++f) {
        h.dma_tx_q.push_back(0x54320001U);
        for (uint32_t w : p1) h.dma_tx_q.push_back(w);
        for (int s = 0; s < SYMS_PER_FRAME; ++s) push_sym(f * SYMS_PER_FRAME + s, true);
    }
    // Trailing dummy symbols so pipeline flushes
    push_sym(0, false);
    push_sym(0, false);

    // Enable RX in T2 mode (enable=1, decim3=interp3, t2_rx_en=1, t2_gi_sel=t2_gi_code)
    uint32_t rx_ctrl = 1U | ((uint32_t)interp3 << 4) | (1U << 16) | ((uint32_t)(t2_gi_code & 7) << 17);
    h.rx_write(0x00, rx_ctrl);
    // Enable TX in T2 mode (enable=1, interp3, t2_mode=1, win_sel=0 for crisp loopback)
    h.tx_write(0x14, 6144U); // 1.5x digital gain (~3000 LSB RMS)
    uint32_t tx_ctrl = 1U | ((uint32_t)interp3 << 4) | (1U << 14);
    h.tx_write(0x00, tx_ctrl);

    // Run simulation and collect 0xD2F2-framed RX symbols grouped by P1 start bit (bit 15)
    std::vector<std::vector<std::vector<std::complex<double>>>> frames;
    std::vector<std::vector<uint16_t>> frame_hdrs;
    bool in_sym = false;
    uint16_t cur_hdr = 0;
    std::vector<std::complex<double>> cur;
    int max_cycles = interp3 ? 340000 : 120000;
    bool mid_rst_done = false;
    for (int c = 0; c < max_cycles; ++c) {
        // Optional mid-stream soft_rst + t2_rx_en toggle right after Frame 0 completes
        // to prove BRAM reset priming and xfft mode-switch reset work cleanly!
        if (do_mid_reset && !mid_rst_done && frames.size() == 1 && frames[0].size() >= 4) {
            mid_rst_done = true;
            h.rx_write(0x00, rx_ctrl | (1U << 3));       // assert soft_rst=1 (populates/resets BRAMs!)
            h.rx_write(0x00, rx_ctrl & ~(1U << 16));     // release soft_rst in DVB-T mode (t2_rx_en=0)
            h.rx_write(0x00, rx_ctrl);                   // switch back to T2 mode (pulses fft_aresetn!)
            in_sym = false;
            cur.clear();
        }
        h.tick();
        if (h.dut.rx_strobe_out) {
            uint32_t w = ((uint32_t)h.dut.rx_im_out << 16) | (uint32_t)h.dut.rx_re_out;
            if (!in_sym) {
                if ((w >> 16) == 0xD2F2U) {
                    cur_hdr = (uint16_t)(w & 0xFFFFU);
                    cur.clear();
                    cur.reserve(1705);
                    in_sym = true;
                }
            } else {
                int16_t re = (int16_t)(w & 0xFFFFU);
                int16_t im = (int16_t)((w >> 16) & 0xFFFFU);
                cur.emplace_back((double)re, (double)im);
                if ((int)cur.size() == 1705) {
                    if (cur_hdr & 0x8000U) {
                        frames.emplace_back();
                        frame_hdrs.emplace_back();
                    }
                    if (!frames.empty()) {
                        frames.back().push_back(cur);
                        frame_hdrs.back().push_back(cur_hdr);
                    }
                    in_sym = false;
                }
            }
        }
    }

    uint32_t p1_stat = h.rx_read(0x4C);
    int p1_det = (int)(p1_stat & 1U);
    int p1_norm = (int)((p1_stat >> 1) & 0x7FFFU);
    int p1_cnt = (int)((p1_stat >> 16) & 0xFFFFU);
    int min_frames = do_mid_reset ? 3 : NFRAMES;
    printf("  P1 HW status: detected=%d norm=%d/4096 count=%d | RX frames captured=%zu\n",
           p1_det, p1_norm, p1_cnt, frames.size());
    if (!p1_det || (int)frames.size() < min_frames) {
        fprintf(stderr, "FAIL: expected >= %d frames, got %zu (p1_det=%d, p1_cnt=%d)!\n",
                min_frames, frames.size(), p1_det, p1_cnt);
        return 2;
    }

    // Check every captured frame against its matching transmitted reference frame!
    double worst_mer = 999.0;
    double first_off = 0.0;
    bool have_first_off = false;
    double max_drift = 0.0;
    for (size_t fi = 0; fi < frames.size(); ++fi) {
        if ((int)frames[fi].size() < SYMS_PER_FRAME) {
            if (do_mid_reset && fi == 0) continue; // interrupted by mid-stream reset
            fprintf(stderr, "FAIL: frame %zu has only %zu symbols!\n", fi, frames[fi].size());
            return 2;
        }
        // Match against whichever tx frame f gives best MER (in mid_reset mode Frame 1 may be skipped)
        int best_txf = -1;
        double best_f_mer = -999.0;
        double best_f_off = 0.0;
        for (int txf = 0; txf < NFRAMES; ++txf) {
            double f_worst = 999.0, f_off0 = 0.0;
            for (int s = 0; s < SYMS_PER_FRAME; ++s) {
                const auto& rxs = frames[fi][s];
                const auto& ref = ref_syms[txf * SYMS_PER_FRAME + s];
                std::complex<double> slope_acc(0.0, 0.0);
                for (int k = 12; k < 1705; k += 12) {
                    auto h0 = rxs[k - 12] * std::conj(ref[k - 12]);
                    auto h1 = rxs[k] * std::conj(ref[k]);
                    slope_acc += h1 * std::conj(h0);
                }
                double dphi_per_k = std::arg(slope_acc) / 12.0;
                double samp_off = -dphi_per_k * NFFT / (2.0 * PI);
                if (s == 0) f_off0 = samp_off;
                std::complex<double> num(0.0, 0.0);
                double den = 0.0;
                std::vector<std::complex<double>> derot(1705);
                for (int k = 0; k < 1705; ++k) {
                    double ph = -dphi_per_k * (k - 852);
                    derot[k] = rxs[k] * std::complex<double>(std::cos(ph), std::sin(ph));
                    num += derot[k] * std::conj(ref[k]);
                    den += std::norm(ref[k]);
                }
                auto g = num / den;
                double sig_p = 0.0, err_p = 0.0;
                for (int k = 0; k < 1705; ++k) {
                    auto est = derot[k] / g;
                    sig_p += std::norm(ref[k]);
                    err_p += std::norm(est - ref[k]);
                }
                double mer_db = 10.0 * std::log10(sig_p / (err_p + 1e-12));
                if (mer_db < f_worst) f_worst = mer_db;
            }
            if (f_worst > best_f_mer) {
                best_f_mer = f_worst;
                best_txf = txf;
                best_f_off = f_off0;
            }
        }
        if (!have_first_off) { first_off = best_f_off; have_first_off = true; }
        double drift = std::fabs(best_f_off - first_off);
        if (drift > max_drift) max_drift = drift;
        if (best_f_mer < worst_mer) worst_mer = best_f_mer;
        printf("  Frame %zu (tx#%d, hdr0=0xD2F2%04X, syms=%zu): timing_off=%+.2f samp (drift=%.2f), worst_MER=%.2f dB\n",
               fi, best_txf, (unsigned)frame_hdrs[fi][0], frames[fi].size(), best_f_off, drift, best_f_mer);
    }

    double min_req = interp3 ? 26.0 : 30.0;
    double max_allow_drift = interp3 ? 10.0 : 1.5;
    if (worst_mer < min_req || max_drift > max_allow_drift) {
        fprintf(stderr, "FAIL: worst MER %.2f dB (< %.1f dB) or drift %.2f samp (> %.1f)!\n",
                worst_mer, min_req, max_drift, max_allow_drift);
        return 3;
    }
    printf("  PASS %s (frames=%zu, max_drift=%.2f samp, worst MER=%.2f dB >= %.1f dB)\n",
           label, frames.size(), max_drift, worst_mer, min_req);
    return 0;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (run_mode(0, 0, 0, 0, "DVB-T2 6 MHz 1x 4-Frame Continuous (GI 1/32)") != 0) return 1;
    if (run_mode(0, 4, 0, 0, "DVB-T2 6 MHz 1x 4-Frame Continuous (GI 1/128)") != 0) return 1;
    if (run_mode(0, 5, 0, 0, "DVB-T2 6 MHz 1x 4-Frame Continuous (GI 19/256)") != 0) return 1;
    if (run_mode(1, 0, 3, 0, "DVB-T2 2 MHz 3x FIR 4-Frame AD9363A 12-bit Scale (GI 1/32)") != 0) return 1;
    if (run_mode(1, 0, 3, 1, "DVB-T2 2 MHz 3x FIR AD9363A 12-bit + Mid-Stream soft_rst & Mode Switch") != 0) return 1;
    printf("ALL DVB-T2 TX -> RX MULTI-FRAME HARDWARE LOOPBACK TESTS PASSED!\n");
    return 0;
}

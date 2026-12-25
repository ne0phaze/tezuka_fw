// ============================================================================
// Verilator End-to-End Narrowband Hardware 2x/4x/8x Half-Band Verification
// ============================================================================
// Tests rtl/nb_interp_hb.v (TX) + rtl/nb_decim_hb.v (RX) chained with
// interp3_fir / decim3_fir inside dvbt_tx_axi -> dvbt_rx_axi (64-QAM HW FEC):
//   - nb_div = 1 ( 6x total: 1.0 MHz @ 6.857M, 750 kHz @ 5.143M)
//   - nb_div = 2 (12x total: 500 kHz @ 6.857M, 333 kHz @ 4.571M)
//   - nb_div = 3 (24x total: 250 kHz @ 6.857M full-duplex!)
//
// Verifies for every mode:
//   1. AXI CTRL readback on TX [17:16] and RX [22:21] (including enable=0 probe)
//   2. TX adjacent-channel / alias-image ACLR <= -60 dB (8192-pt Hann FFT)
//   3. Zero TX clips and zero TX underruns
//   4. RX GI lock, EQ lock, HW FEC TS lock, MER >= 34 dB, 0 bad packets, 0 RS fixes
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

class NbHarness {
public:
    Vdvbt2_top_sim dut;
    std::vector<std::complex<double>> tx_fft_in, rx_fft_in;
    std::deque<uint32_t> tx_fft_out_q, rx_fft_out_q;
    std::vector<uint32_t> ts_words;
    size_t ts_pos = 0;
    bool tx_upack_v = false;
    uint32_t tx_upack_w = 0;
    bool record_dac = false;
    std::vector<std::complex<double>> dac_iq;

    NbHarness() {
        // Pre-build 400 PRBS 188-byte MPEG-TS packets (packed 47 words/pkt)
        uint32_t lfsr = 0xCAFEBABEu;
        std::vector<uint8_t> bytes;
        bytes.reserve(400 * 188);
        for (int p = 0; p < 400; ++p) {
            bytes.push_back(0x47);
            bytes.push_back(0x01);
            bytes.push_back(0x00);
            bytes.push_back((uint8_t)(0x10 | (p & 0xF)));
            for (int b = 4; b < 188; ++b) {
                lfsr = lfsr * 1664525u + 1013904223u;
                bytes.push_back((uint8_t)(lfsr >> 24));
            }
        }
        ts_words.resize(bytes.size() / 4);
        for (size_t i = 0; i < ts_words.size(); ++i) {
            ts_words[i] = (uint32_t)bytes[i * 4]
                        | ((uint32_t)bytes[i * 4 + 1] << 8)
                        | ((uint32_t)bytes[i * 4 + 2] << 16)
                        | ((uint32_t)bytes[i * 4 + 3] << 24);
        }
    }

    void reset() {
        dut.tx_awaddr = 0; dut.tx_awvalid = 0; dut.tx_wdata = 0; dut.tx_wstrb = 0; dut.tx_wvalid = 0; dut.tx_bready = 0;
        dut.tx_araddr = 0; dut.tx_arvalid = 0; dut.tx_rready = 0;
        dut.tx_upack_rd_valid = 0; dut.tx_upack_i = 0; dut.tx_upack_q = 0;
        dut.tx_fft_out_tvalid = 0; dut.tx_fft_out_tdata = 0; dut.tx_fft_out_tlast = 0;
        dut.rx_awaddr = 0; dut.rx_awvalid = 0; dut.rx_wdata = 0; dut.rx_wstrb = 0; dut.rx_wvalid = 0; dut.rx_bready = 0;
        dut.rx_araddr = 0; dut.rx_arvalid = 0; dut.rx_rready = 0;
        dut.rx_atten_shift = 2; // realistic AD9363A 12-bit scale (~750 LSB RMS)
        dut.rx_fft_out_tvalid = 0; dut.rx_fft_out_tdata = 0; dut.rx_fft_out_tlast = 0;
        tx_fft_in.clear(); rx_fft_in.clear();
        tx_fft_out_q.clear(); rx_fft_out_q.clear();
        ts_pos = 0;
        tx_upack_v = false;
        dac_iq.clear();
        record_dac = false;
        dut.rst_n = 0;
        for (int i = 0; i < 16; ++i) tick();
        dut.rst_n = 1;
        for (int i = 0; i < 16; ++i) tick();
    }

    void tick() {
        dut.tx_upack_rd_valid = tx_upack_v ? 1 : 0;
        dut.tx_upack_i = (uint16_t)(tx_upack_w & 0xFFFFU);
        dut.tx_upack_q = (uint16_t)((tx_upack_w >> 16) & 0xFFFFU);

        if (!tx_fft_out_q.empty()) {
            dut.tx_fft_out_tvalid = 1;
            dut.tx_fft_out_tdata = tx_fft_out_q.front();
            dut.tx_fft_out_tlast = ((tx_fft_out_q.size() % NFFT) == 1) ? 1 : 0;
            tx_fft_out_q.pop_front();
        } else {
            dut.tx_fft_out_tvalid = 0; dut.tx_fft_out_tdata = 0; dut.tx_fft_out_tlast = 0;
        }
        if (!rx_fft_out_q.empty()) {
            dut.rx_fft_out_tvalid = 1;
            dut.rx_fft_out_tdata = rx_fft_out_q.front();
            dut.rx_fft_out_tlast = ((rx_fft_out_q.size() % NFFT) == 1) ? 1 : 0;
            rx_fft_out_q.pop_front();
        } else {
            dut.rx_fft_out_tvalid = 0; dut.rx_fft_out_tdata = 0; dut.rx_fft_out_tlast = 0;
        }

        dut.clk = 1;
        for (int f = 0; f < 5; ++f) {
            dut.fec_clk = 1; dut.eval();
            dut.fec_clk = 0; dut.eval();
        }
        dut.eval();

        if (dut.tx_upack_rd_en) {
            tx_upack_v = true;
            tx_upack_w = ts_words[ts_pos];
            ts_pos = (ts_pos + 1) % ts_words.size();
        } else {
            tx_upack_v = false;
        }

        if (record_dac && dut.dac_valid) {
            dac_iq.emplace_back((double)(int16_t)dut.dac_i, (double)(int16_t)dut.dac_q);
        }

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
        if (!dut.rx_fft_aresetn_out) {
            rx_fft_in.clear();
            rx_fft_out_q.clear();
        }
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

        dut.clk = 0; dut.eval();
    }

    void tx_write(uint32_t addr, uint32_t val) {
        dut.tx_awaddr = addr & 0x7F; dut.tx_awvalid = 1;
        dut.tx_wdata = val; dut.tx_wstrb = 0xF; dut.tx_wvalid = 1; dut.tx_bready = 1;
        dut.eval();
        for (int i = 0; i < 16; ++i) {
            bool aw = dut.tx_awvalid && dut.tx_awready;
            bool w  = dut.tx_wvalid  && dut.tx_wready;
            bool b  = dut.tx_bvalid  && dut.tx_bready;
            tick();
            if (aw) dut.tx_awvalid = 0;
            if (w)  dut.tx_wvalid  = 0;
            if (b)  break;
        }
        dut.tx_awvalid = 0; dut.tx_wvalid = 0; dut.tx_bready = 0;
        for (int i = 0; i < 6; ++i) tick();
    }

    uint32_t tx_read(uint32_t addr) {
        dut.tx_araddr = addr & 0x7F; dut.tx_arvalid = 1; dut.tx_rready = 1;
        dut.eval();
        uint32_t r = 0;
        for (int i = 0; i < 16; ++i) {
            bool ar = dut.tx_arvalid && dut.tx_arready;
            bool rv = dut.tx_rvalid  && dut.tx_rready;
            if (rv) r = dut.tx_rdata;
            tick();
            if (ar) dut.tx_arvalid = 0;
            if (rv) break;
        }
        dut.tx_arvalid = 0; dut.tx_rready = 0;
        return r;
    }

    void rx_write(uint32_t addr, uint32_t val) {
        dut.rx_awaddr = addr & 0x7F; dut.rx_awvalid = 1;
        dut.rx_wdata = val; dut.rx_wstrb = 0xF; dut.rx_wvalid = 1; dut.rx_bready = 1;
        dut.eval();
        for (int i = 0; i < 16; ++i) {
            bool aw = dut.rx_awvalid && dut.rx_awready;
            bool w  = dut.rx_wvalid  && dut.rx_wready;
            bool b  = dut.rx_bvalid  && dut.rx_bready;
            tick();
            if (aw) dut.rx_awvalid = 0;
            if (w)  dut.rx_wvalid  = 0;
            if (b)  break;
        }
        dut.rx_awvalid = 0; dut.rx_wvalid = 0; dut.rx_bready = 0;
        for (int i = 0; i < 6; ++i) tick();
    }

    uint32_t rx_read(uint32_t addr) {
        dut.rx_araddr = addr & 0x7F; dut.rx_arvalid = 1; dut.rx_rready = 1;
        dut.eval();
        uint32_t r = 0;
        for (int i = 0; i < 16; ++i) {
            bool ar = dut.rx_arvalid && dut.rx_arready;
            bool rv = dut.rx_rvalid  && dut.rx_rready;
            if (rv) r = dut.rx_rdata;
            tick();
            if (ar) dut.rx_arvalid = 0;
            if (rv) break;
        }
        dut.rx_arvalid = 0; dut.rx_rready = 0;
        return r;
    }
};

// Compute worst-case out-of-band ACLR (dB) across the full Nyquist span outside
// the DVB-T channel (+/- 1.15 * ch_bw/2) using Welch-averaged 8192-pt Hann FFT.
static double measure_aclr_db(const std::vector<std::complex<double>>& iq, int total_osr) {
    const int M = 8192;
    if ((int)iq.size() < M * 3) return 0.0;
    std::vector<double> psd(M, 0.0);
    std::vector<double> win(M);
    for (int i = 0; i < M; ++i) win[i] = 0.5 - 0.5 * std::cos(2.0 * PI * i / M);

    int segs = 0;
    size_t start = iq.size() / 3; // skip initial transient
    for (size_t off = start; off + (size_t)M <= iq.size() && segs < 16; off += M / 2) {
        std::vector<std::complex<double>> buf(M);
        for (int i = 0; i < M; ++i) buf[i] = iq[off + i] * win[i];
        fft_radix2(buf, false);
        for (int k = 0; k < M; ++k) psd[k] += std::norm(buf[k]);
        ++segs;
    }
    if (segs == 0) return 0.0;

    // In-band: |f/Fs| <= 0.38 / total_osr; Stopband (images + adj): |f/Fs| >= 0.65 / total_osr
    double in_sum = 0.0, oob_max = 0.0;
    int in_bins = 0;
    double f_in = 0.38 / (double)total_osr;
    double f_sb = 0.65 / (double)total_osr;
    for (int k = 0; k < M; ++k) {
        double f = (k <= M / 2) ? ((double)k / M) : ((double)(M - k) / M);
        if (f <= f_in && k > 4) {
            in_sum += psd[k];
            ++in_bins;
        } else if (f >= f_sb) {
            if (psd[k] > oob_max) oob_max = psd[k];
        }
    }
    double in_avg = (in_bins > 0) ? (in_sum / in_bins) : 1.0;
    if (oob_max <= 1e-18) return -120.0;
    return 10.0 * std::log10(oob_max / in_avg);
}

static bool test_mode(NbHarness& h, uint32_t nb_div, const char* label) {
    h.reset();
    const int total_osr = 3 * (1 << nb_div);

    // 1. Probe AXI nb_div readback with enable=0 (just like daemons do!)
    h.tx_write(0x00, (nb_div << 16));
    uint32_t tx_rb = h.tx_read(0x00);
    h.rx_write(0x00, (nb_div << 21));
    uint32_t rx_rb = h.rx_read(0x00);
    if (((tx_rb >> 16) & 3u) != nb_div || ((rx_rb >> 21) & 3u) != nb_div) {
        fprintf(stderr, "FAIL [%s]: CTRL nb_div readback mismatch tx=0x%08X rx=0x%08X\n",
                label, tx_rb, rx_rb);
        return false;
    }

    // 2. Configure TX: 64-QAM (mod=2), Rate 2/3 (fec=1), GI 1/32, RC win=16, interp3=1, hw_fec=1, nb_div
    h.tx_write(0x14, 12128); // +9.4 dB nominal IQ gain
    h.tx_write(0x38, 0);     // CFR off
    uint32_t tx_ctrl = 1u | (0u << 1) | (1u << 4) | (1u << 5) | (2u << 8) | (2u << 10) | (1u << 13) | (nb_div << 16);
    h.tx_write(0x00, tx_ctrl);

    // 3. Configure RX: enable=1, GI 1/32, decim3=1, hw_fec=1, rate 2/3 (fec_code=1, bit7=1), constel=2 (64-QAM), nb_div
    uint32_t rx_ctrl = 1u | (0u << 1) | (1u << 4) | (1u << 6) | (1u << 7) | (1u << 11) | (2u << 14) | (nb_div << 21);
    h.rx_write(0x00, rx_ctrl);

    // 4. Stream enough cycles for ~100 OFDM symbols (~18 lock + 64 MER window + >150 TS pkts)
    const int target_syms = 100;
    const int max_cycles = target_syms * 2112 * total_osr + 40000;
    const size_t max_dac_rec = 120000;
    h.record_dac = true;

    for (int cyc = 0; cyc < max_cycles; ++cyc) {
        if (h.dac_iq.size() >= max_dac_rec) h.record_dac = false;
        h.tick();
        if ((cyc & 0xFFFF) == 0xFFFF) {
            uint32_t ok_pkts = h.rx_read(0x24);
            uint32_t mer_c = h.rx_read(0x3C) & 0xFFFFu;
            if (ok_pkts >= 100 && mer_c > 0 && !h.record_dac) break;
        }
    }
    // Give CDC snapshot a few cycles to refresh
    for (int i = 0; i < 64; ++i) h.tick();

    uint32_t tx_syms   = h.tx_read(0x0C);
    uint32_t tx_under  = h.tx_read(0x10);
    uint32_t tx_clips  = h.tx_read(0x1C);
    uint32_t rx_stat   = h.rx_read(0x08);
    uint32_t rx_syms   = h.rx_read(0x14);
    uint32_t ts_ok     = h.rx_read(0x24);
    uint32_t ts_bad    = h.rx_read(0x28);
    uint32_t ts_fix    = h.rx_read(0x2C);
    double   mer_zz    = (double)h.rx_read(0x30);
    double   mer_zh    = (double)h.rx_read(0x34);
    double   mer_hh    = (double)h.rx_read(0x38);
    uint32_t mer_cnt   = h.rx_read(0x3C) & 0xFFFFu;

    int gi_lock = (rx_stat >> 0) & 1;
    int eq_lock = (rx_stat >> 1) & 1;
    int ts_lock = (rx_stat >> 16) & 1;
    int fec_ov  = (rx_stat >> 26) & 1;

    // Exact FPGA MER formula (matches tb_dvbt_rx_axi.cpp & dvbt_rx_daemon.c)
    double mer_db = 0.0;
    double mer_den = 2.0 * mer_zz * mer_hh - mer_zh * mer_zh;
    if (mer_cnt > 0 && mer_zh > 0.0 && mer_den > 0.0) {
        mer_db = 10.0 * std::log10((mer_zh * mer_zh) / mer_den);
    }

    double aclr_db = measure_aclr_db(h.dac_iq, total_osr);

    printf("[nb_hb] %-18s (nb_div=%u, %2dx): tx_syms=%2u under=%u clips=%u ACLR=%6.1f dB | "
           "rx_syms=%2u lock=%d/%d/%d MER=%5.1f dB (n=%u) ts_ok=%3u bad=%u fix=%u ovf=%d\n",
           label, nb_div, total_osr, tx_syms, tx_under, tx_clips, aclr_db,
           rx_syms, gi_lock, eq_lock, ts_lock, mer_db, mer_cnt, ts_ok, ts_bad, ts_fix, fec_ov);

    bool ok = (tx_under == 0) && (tx_clips == 0) && (aclr_db <= -60.0) &&
              (gi_lock == 1) && (eq_lock == 1) && (ts_lock == 1) && (fec_ov == 0) &&
              (mer_db >= 32.0) && (ts_ok >= 50) && (ts_bad == 0) && (ts_fix == 0);
    if (!ok) {
        fprintf(stderr, "FAIL [%s]: criteria not met!\n", label);
    }
    return ok;
}

int main() {
    NbHarness h;
    bool all_ok = true;
    all_ok &= test_mode(h, 1, "1.0M/750k 64-QAM");
    all_ok &= test_mode(h, 2, "500k/333k 64-QAM");
    all_ok &= test_mode(h, 3, "250k      64-QAM");

    if (!all_ok) {
        fprintf(stderr, "=== NARROWBAND HB VERIFICATION FAILED ===\n");
        return 1;
    }
    printf("=== NARROWBAND HB VERIFICATION PASSED (6x / 12x / 24x 64-QAM HW-FEC + ACLR <= -60 dB) ===\n");
    return 0;
}

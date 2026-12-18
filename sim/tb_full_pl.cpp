#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>

#include "Vdvbt_rx_core.h"
#include "verilated.h"

static constexpr double FS = 48e6 / 7.0;
static constexpr int N_FFT = 2048;

// Exact in-place radix-2 Cooley-Tukey FFT (natural-order output, matching Xilinx xfft)
static void fft2048(std::vector<std::complex<double>>& a) {
    const int n = N_FFT;
    for (int i = 1, j = 0; i < n; ++i) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (int len = 2; len <= n; len <<= 1) {
        double ang = -2.0 * M_PI / len;
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (int i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (int j = 0; j < len / 2; ++j) {
                std::complex<double> u = a[i + j];
                std::complex<double> v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

static inline int16_t sat16(double x) {
    long v = std::lround(x);
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return static_cast<int16_t>(v);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    const char* in_path  = (argc > 1) ? argv[1] : "captures/repeater_6m_qpsk.cs16";
    const char* out_path = (argc > 2) ? argv[2] : "sim/pl_softbits.s8";
    const size_t offset  = (argc > 3) ? std::strtoull(argv[3], nullptr, 10) : 13714286ULL; // 2.0 s
    const size_t n_samp  = (argc > 4) ? std::strtoull(argv[4], nullptr, 10) : 1500000ULL;  // ~219 ms (~710 syms)
    const int decim3     = (argc > 5) ? std::atoi(argv[5]) : 0;
    const size_t mid_rst = (argc > 6) ? std::strtoull(argv[6], nullptr, 10) : 0ULL;
    const int drop_sym   = (argc > 7) ? std::atoi(argv[7]) : 0;
    const int sp_smooth  = (argc > 8) ? std::atoi(argv[8]) : 0;   // 0=off, 1/2/3 = 3/5/7 taps
    const double eff_fs  = decim3 ? (FS / 3.0) : FS;

    FILE* fin = std::fopen(in_path, "rb");
    if (!fin) { std::perror("fopen input"); return 1; }
    if (std::fseek(fin, static_cast<long>(offset * 4), SEEK_SET) != 0) {
        std::perror("fseek"); std::fclose(fin); return 1;
    }
    std::vector<int16_t> iq(n_samp * 2);
    size_t got = std::fread(iq.data(), sizeof(int16_t), n_samp * 2, fin);
    std::fclose(fin);
    size_t num_samples = got / 2;

    FILE* fout = std::fopen(out_path, "wb");
    if (!fout) { std::perror("fopen output"); return 1; }

    auto* dut = new Vdvbt_rx_core;
    dut->clk               = 0;
    dut->rst_n             = 0;
    dut->enable            = 1;
    dut->gi_sel            = 0; // GI = 1/32
    dut->decim3_en         = decim3 ? 1 : 0;
    dut->sp_smooth         = static_cast<uint8_t>(sp_smooth & 3);
    dut->hw_fec_en         = 0; // Legacy packed soft-bit output
    dut->fec_code          = 0;
    dut->fec_auto          = 0;
    dut->fec_clk           = 0;   // HW FEC unused here (soft-bit output); runs on the sample clock
    dut->fec_clk_ok        = 1;
    dut->in_valid          = 0;
    dut->in_i              = 0;
    dut->in_q              = 0;
    dut->s_axis_fft_tvalid = 0;
    dut->s_axis_fft_tdata  = 0;
    dut->s_axis_fft_tlast  = 0;

    auto tick = [&]() {
        dut->clk = 1; dut->fec_clk = 1;
        dut->eval();
        dut->clk = 0; dut->fec_clk = 0;
        dut->eval();
    };

    for (int i = 0; i < 16; ++i) tick();
    dut->rst_n = 1;
    for (int i = 0; i < 4; ++i) tick();

    // Behavioral Xilinx xfft v9.1 model: collects 2048 time samples, computes
    // scaled 2K FFT (/32 -> 16-bit), streams 2048 natural-order bins back to pilot_eq
    std::vector<std::complex<double>> fft_in_buf;
    fft_in_buf.reserve(N_FFT);
    struct FftBeat { uint32_t data; bool last; };
    std::deque<FftBeat> fft_out_q;

    bool saw_gi_lock = false;
    bool saw_eq_lock = false;
    // MER telemetry: one reading per 64 symbols (pilot_eq MER block)
    uint16_t last_mer_cnt = 0;
    std::vector<double> mer_db;
    auto mer_from_sums = [](double zz, double zh, double hh) {
        double den = 2.0 * zz * hh - zh * zh;
        return (den > 0.0 && zh > 0.0) ? 10.0 * std::log10(zh * zh / den) : 99.0;
    };
    int fft_sym_num = 0;
    size_t out_words = 0;
    std::vector<uint8_t> out_bytes;
    out_bytes.reserve(65536);

    for (size_t n = 0; n < num_samples + 4096; ++n) {
        if (mid_rst > 0 && n == mid_rst) {
            std::printf("[pl] Injecting mid-stream soft_reset pulse at sample %zu...\n", n);
            dut->rst_n = 0;
            dut->in_valid = 0;
            fft_in_buf.clear();
            fft_out_q.clear();
            for (int r = 0; r < 16; ++r) tick();
            dut->rst_n = 1;
            saw_gi_lock = false;
            saw_eq_lock = false;
        }
        if (n < num_samples) {
            dut->in_valid = 1;
            dut->in_i     = static_cast<uint16_t>(iq[2 * n]);
            dut->in_q     = static_cast<uint16_t>(iq[2 * n + 1]);
        } else {
            dut->in_valid = 0;
        }

        // Drive next FFT output bin into pilot_eq if available
        if (!fft_out_q.empty()) {
            dut->s_axis_fft_tvalid = 1;
            dut->s_axis_fft_tdata  = fft_out_q.front().data;
            dut->s_axis_fft_tlast  = fft_out_q.front().last ? 1 : 0;
            fft_out_q.pop_front();
        } else {
            dut->s_axis_fft_tvalid = 0;
            dut->s_axis_fft_tdata  = 0;
            dut->s_axis_fft_tlast  = 0;
        }

        tick();

        // Capture gi_sync -> xfft output
        if (dut->m_axis_fft_tvalid) {
            int16_t xi = static_cast<int16_t>(dut->m_axis_fft_tdata & 0xFFFF);
            int16_t xq = static_cast<int16_t>((dut->m_axis_fft_tdata >> 16) & 0xFFFF);
            fft_in_buf.emplace_back(static_cast<double>(xi), static_cast<double>(xq));
            if (dut->m_axis_fft_tlast || fft_in_buf.size() == N_FFT) {
                if (fft_in_buf.size() == N_FFT) {
                    fft_sym_num++;
                    if (drop_sym > 0 && fft_sym_num == drop_sym) {
                        std::printf("[pl] Injecting 1-symbol slip (dropping FFT symbol #%d) to test HW SP recovery!\n", fft_sym_num);
                    } else {
                        fft2048(fft_in_buf);
                        // Scale by /32 (5 bits, matching Xilinx xfft scale_sch for 12-bit OFDM input)
                        for (int k = 0; k < N_FFT; ++k) {
                            uint16_t re = static_cast<uint16_t>(sat16(fft_in_buf[k].real() / 32.0));
                            uint16_t im = static_cast<uint16_t>(sat16(fft_in_buf[k].imag() / 32.0));
                            fft_out_q.push_back({ (static_cast<uint32_t>(im) << 16) | re, k == N_FFT - 1 });
                        }
                    }
                }
                fft_in_buf.clear();
            }
        }

        if (dut->mer_count != last_mer_cnt) {
            last_mer_cnt = dut->mer_count;
            double m = mer_from_sums(dut->mer_sum_zz, dut->mer_sum_zh, dut->mer_sum_hh);
            mer_db.push_back(m);
            std::printf("[pl] MER reading %u: %.2f dB (ZZ=%u ZH=%u HH=%u)\n", (unsigned)last_mer_cnt, m,
                        (unsigned)dut->mer_sum_zz, (unsigned)dut->mer_sum_zh, (unsigned)dut->mer_sum_hh);
        }
        if (!saw_gi_lock && dut->gi_locked) {
            saw_gi_lock = true;
            std::printf("[pl] GI LOCKED at sample %zu (%.2f ms)\n", n, 1000.0 * n / FS);
        }
        if (!saw_eq_lock && dut->eq_locked) {
            saw_eq_lock = true;
            int icfo = (dut->icfo_shift & 0x40) ? (int)dut->icfo_shift - 128 : (int)dut->icfo_shift;
            int32_t inc = static_cast<int32_t>(dut->cfo_phase_inc);
            double fcfo = static_cast<double>(inc) / 4294967296.0 * eff_fs;
            std::printf("[pl] EQ LOCKED at sample %zu (%.2f ms): icfo=%+d carriers, frac_cfo=%+.2f Hz, l_mod4=%d (decim3=%d)\n",
                        n, 1000.0 * n / FS, icfo, fcfo, dut->l_mod4, decim3);
        }

        // Capture sym_deinterleaver packed 32-bit soft-bit words -> little-endian byte stream
        if (dut->out_valid) {
            uint16_t oi = dut->out_i;
            uint16_t oq = dut->out_q;
            out_bytes.push_back(static_cast<uint8_t>(oi & 0xFF));        // X0
            out_bytes.push_back(static_cast<uint8_t>((oi >> 8) & 0xFF)); // Y0
            out_bytes.push_back(static_cast<uint8_t>(oq & 0xFF));        // X1
            out_bytes.push_back(static_cast<uint8_t>((oq >> 8) & 0xFF)); // Y1
            out_words++;
            if (out_bytes.size() >= 65536) {
                std::fwrite(out_bytes.data(), 1, out_bytes.size(), fout);
                out_bytes.clear();
            }
        }
    }

    if (!out_bytes.empty()) {
        std::fwrite(out_bytes.data(), 1, out_bytes.size(), fout);
    }
    std::fclose(fout);

    int icfo = (dut->icfo_shift & 0x40) ? (int)dut->icfo_shift - 128 : (int)dut->icfo_shift;
    double fcfo = static_cast<double>(static_cast<int32_t>(dut->cfo_phase_inc)) / 4294967296.0 * eff_fs;
    std::printf("\n=== Full PL Verilator Summary ===\n");
    std::printf("Input IQ samples : %zu (%.1f ms, decim3=%d)\n", num_samples, 1000.0 * num_samples / FS, decim3);
    std::printf("GI locked        : %s | EQ locked: %s\n", saw_gi_lock ? "YES" : "NO", saw_eq_lock ? "YES" : "NO");
    std::printf("Final CFO        : icfo=%+d bins, frac=%+.2f Hz (total %+.1f Hz)\n",
                icfo, fcfo, icfo * eff_fs / N_FFT + fcfo);
    std::printf("Final AGC shift  : %u\n", dut->agc_shift);
    std::printf("Emitted DMA words: %zu (%zu soft-bit bytes, %.1f symbols)\n",
                out_words, out_words * 4, (out_words * 4) / 3024.0);
    std::printf("Soft bits file   : %s\n", out_path);
    if (!mer_db.empty()) {
        // mean of the readings in the linear domain, the first one excluded when there are
        // several (it may start right after lock)
        size_t first = mer_db.size() > 1 ? 1 : 0;
        double lin = 0.0;
        for (size_t i = first; i < mer_db.size(); ++i) lin += std::pow(10.0, -mer_db[i] / 10.0);
        lin /= static_cast<double>(mer_db.size() - first);
        std::printf("MER (FPGA)       : %.2f dB over %zu readings\n", -10.0 * std::log10(lin), mer_db.size() - first);
    } else {
        std::printf("MER (FPGA)       : no reading\n");
    }

    delete dut;
    return (saw_gi_lock && saw_eq_lock && out_words > 50000) ? 0 : 1;
}

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>

#include "Vdvbt_tx_core.h"
#include "verilated.h"
#include "dvbt_tx_fec.h"   // app/dvbt/src, on the include path

static constexpr int N_FFT = 2048;

// The xfft IP is configured for bit-reversed output (rtl FFT_OUT_BITREV=1): output beat n carries
// time sample bitrev11(n), and the core writes it back to its natural address.
static inline int br11(int n) { int r = 0; for (int b = 0; b < 11; ++b) r |= ((n >> b) & 1) << (10 - b); return r; }

// Exact in-place radix-2 IFFT (matching Xilinx xfft v9.1 FWD_INV=0, SCALE_SCH=/256)
static void ifft2048_scaled(std::vector<std::complex<double>>& a, double scale) {
    for (int i = 1, j = 0; i < N_FFT; ++i) {
        int bit = N_FFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (int len = 2; len <= N_FFT; len <<= 1) {
        double ang = +2.0 * M_PI / len; // +2pi for IFFT!
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (int i = 0; i < N_FFT; i += len) {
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
    for (int k = 0; k < N_FFT; ++k) a[k] /= scale;
}

static inline int16_t sat16(double x) {
    long v = std::lround(x);
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return static_cast<int16_t>(v);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* out_iq   = (argc > 1) ? argv[1] : "/tmp/fpga_tx_test.cs16";
    const int interp3    = (argc > 2) ? std::atoi(argv[2]) : 1;
    const int fec23      = (argc > 3) ? std::atoi(argv[3]) : 1;
    const int n_ts_pkts  = (argc > 4) ? std::atoi(argv[4]) : 800;
    const int stress     = (argc > 5) ? std::atoi(argv[5]) : 0;
    const int win_sel    = (argc > 6) ? std::atoi(argv[6]) : 0;
    const int tx_gain    = (argc > 7) ? std::atoi(argv[7]) : 4096;
    const int gi_sel     = (argc > 8) ? std::atoi(argv[8]) : 0;   // 0..3 = GI 1/32, 1/16, 1/8, 1/4
    const int mod_code   = (argc > 9) ? std::atoi(argv[9]) : 0;   // 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM
    // usage: tb out.cs16 [interp3 rate packets stress win gain gi mod]
    // argv[3] is the TPS code rate: 0 = 1/2, 1 = 2/3, 2 = 3/4, 3 = 5/6, 4 = 7/8
    static const char* const kRate[5] = {"1/2", "2/3", "3/4", "5/6", "7/8"};
    static const char* const kMod[3]  = {"QPSK", "16-QAM", "64-QAM"};
    if (mod_code < 0 || mod_code > 2) { std::fprintf(stderr, "[tx_tb] bad modulation %d\n", mod_code); return 2; }
    const size_t sym_words = static_cast<size_t>(dvbt_tx_fec_sym_words(mod_code));

    // 1. Generate deterministic 188-byte MPEG-TS packets & encode with app/dvbt/src/dvbt_tx_fec.h
    DvbtTxFec fec;
    dvbt_tx_fec_init_ex(&fec, fec23, mod_code);
    std::vector<uint32_t> dma_words;
    dma_words.reserve(static_cast<size_t>(n_ts_pkts) * 120 * (mod_code + 1));
    if (stress) {
        // Inject 3 misaligned garbage DMA words to exercise header resync (0xD7BF/0xD7B7)
        dma_words.push_back(0x12345678U);
        dma_words.push_back(0xDEADBEEFU);
        dma_words.push_back(0x0000CAFEU);
    }
    uint32_t sym_tmp[2 * DVBT_TX_MAX_SYM_WORDS];

    for (int p = 0; p < n_ts_pkts; ++p) {
        uint8_t pkt[188];
        pkt[0] = 0x47;
        pkt[1] = 0x01;
        pkt[2] = 0x00;
        pkt[3] = static_cast<uint8_t>(0x10 | (p & 0x0F));
        for (int b = 4; b < 188; ++b) {
            pkt[b] = static_cast<uint8_t>((p * 37 + b * 13) & 0xFF);
        }
        int ns = dvbt_tx_fec_feed_ts(&fec, pkt, sym_tmp);
        for (int s = 0; s < ns; ++s) {
            dma_words.insert(dma_words.end(),
                             sym_tmp + s * sym_words,
                             sym_tmp + (s + 1) * sym_words);
        }
    }
    size_t total_syms = dma_words.size() / sym_words;
    std::printf("[tx_tb] Encoded %d TS pkts -> %zu OFDM symbols (%zu DMA words, interp3=%d, %s, fec=%s)\n",
                n_ts_pkts, total_syms, dma_words.size(), interp3, kMod[mod_code],
                kRate[(fec23 >= 0 && fec23 <= 4) ? fec23 : 1]);

    // 2. Drive rtl/dvbt_tx_core.v + behavioral Xilinx 2K IFFT
    Vdvbt_tx_core dut;
    dut.clk               = 0;
    dut.rst_n             = 0;
    dut.enable            = 1;
    dut.gi_sel            = static_cast<uint8_t>(gi_sel & 3);
    dut.interp3_en        = interp3 ? 1 : 0;
    dut.fec_code          = static_cast<uint8_t>((fec23 >= 0 && fec23 <= 4) ? fec23 : 1);
    dut.mod_sel           = static_cast<uint8_t>(mod_code);
    dut.hw_fec_en         = 0;             // SW FEC symbol stream
    dut.win_sel           = static_cast<uint8_t>(win_sel & 3);
    dut.tx_gain           = static_cast<uint16_t>(tx_gain & 0xFFFF);
    dut.upack_rd_valid    = 0;
    dut.upack_i_in        = 0;
    dut.upack_q_in        = 0;
    dut.dac_rd_req        = 0;
    dut.m_axis_fft_tready = 1;
    dut.s_axis_fft_tvalid = 0;
    dut.s_axis_fft_tdata  = 0;
    dut.s_axis_fft_tlast  = 0;

    auto tick = [&]() { dut.clk = 1; dut.eval(); dut.clk = 0; dut.eval(); };
    for (int i = 0; i < 16; ++i) tick();
    dut.rst_n = 1;

    std::vector<std::complex<double>> ifft_in;
    ifft_in.reserve(N_FFT);
    struct Beat { uint32_t d; bool last; };
    std::deque<Beat> ifft_q;

    FILE* fout = std::fopen(out_iq, "wb");
    if (!fout) { std::perror("fopen out_iq"); return 1; }
    std::vector<int16_t> out_buf;
    out_buf.reserve(65536);

    size_t rd_idx = 0;
    bool prev_upack_req = false;
    size_t iq_emitted = 0;
    double sum_sq = 0.0;
    int max_abs = 0;

    const size_t sym_len = 2048U + (64U << (gi_sel & 3));   // samples per symbol with the guard interval
    size_t max_cycles = total_syms * (interp3 ? 3 * sym_len : sym_len) * (stress ? 5 : 1) + 40000;
    for (size_t cyc = 0; cyc < max_cycles; ++cyc) {
        // Model util_ad9361_dac_upack 1-cycle read latency
        if (prev_upack_req && rd_idx < dma_words.size()) {
            uint32_t w = dma_words[rd_idx++];
            dut.upack_rd_valid = 1;
            dut.upack_i_in     = static_cast<uint16_t>(w & 0xFFFF);
            dut.upack_q_in     = static_cast<uint16_t>((w >> 16) & 0xFFFF);
        } else {
            dut.upack_rd_valid = 0;
        }
        // In stress mode: exercise 1-in-5 dac_rd_req gaps (interp3_fir phase alignment)
        // and periodic m_axis_fft_tready=0 backpressure (IFFT input skew)!
        dut.dac_rd_req        = stress ? ((cyc % 5) == 0 ? 1 : 0) : 1;
        dut.m_axis_fft_tready = stress ? ((cyc % 7) != 0 ? 1 : 0) : 1;

        // Feed IFFT output back into dvbt_tx_core
        if (!ifft_q.empty()) {
            dut.s_axis_fft_tvalid = 1;
            dut.s_axis_fft_tdata  = ifft_q.front().d;
            dut.s_axis_fft_tlast  = ifft_q.front().last ? 1 : 0;
            ifft_q.pop_front();
        } else {
            dut.s_axis_fft_tvalid = 0;
            dut.s_axis_fft_tdata  = 0;
            dut.s_axis_fft_tlast  = 0;
        }

        prev_upack_req = (dut.upack_rd_en != 0);

        // True synchronous AXI-Stream capture BEFORE posedge clk (tvalid && tready handshake)
        bool cap_fft = (dut.m_axis_fft_tvalid && dut.m_axis_fft_tready);
        uint32_t cap_fft_data = dut.m_axis_fft_tdata;
        bool cap_fft_last = (dut.m_axis_fft_tlast != 0);

        tick();

        if (cap_fft) {
            int16_t re = static_cast<int16_t>(cap_fft_data & 0xFFFF);
            int16_t im = static_cast<int16_t>((cap_fft_data >> 16) & 0xFFFF);
            ifft_in.emplace_back(static_cast<double>(re), static_cast<double>(im));
            if (cap_fft_last || ifft_in.size() == N_FFT) {
                if (ifft_in.size() == N_FFT) {
                    ifft2048_scaled(ifft_in, 256.0); // matches 16'h0AB4 (/256)
                    for (int k = 0; k < N_FFT; ++k) {
                        uint16_t oi = static_cast<uint16_t>(sat16(ifft_in[br11(k)].real()));
                        uint16_t oq = static_cast<uint16_t>(sat16(ifft_in[br11(k)].imag()));
                        ifft_q.push_back({ (static_cast<uint32_t>(oq) << 16) | oi, k == N_FFT - 1 });
                    }
                } else {
                    std::fprintf(stderr, "[tx_tb] ERROR: IFFT frame length mismatch %zu != %d!\n", ifft_in.size(), N_FFT);
                }
                ifft_in.clear();
            }
        }

        if (dut.dac_valid_out && dut.tx_active) {
            int16_t di = static_cast<int16_t>(dut.dac_i_out);
            int16_t dq = static_cast<int16_t>(dut.dac_q_out);
            out_buf.push_back(di);
            out_buf.push_back(dq);
            sum_sq += (double)di * di + (double)dq * dq;
            if (std::abs(di) > max_abs) max_abs = std::abs(di);
            if (std::abs(dq) > max_abs) max_abs = std::abs(dq);
            iq_emitted++;
            if (out_buf.size() >= 65536) {
                std::fwrite(out_buf.data(), sizeof(int16_t), out_buf.size(), fout);
                out_buf.clear();
            }
        }

        if (dut.sym_count >= total_syms) break;
    }

    if (!out_buf.empty()) std::fwrite(out_buf.data(), sizeof(int16_t), out_buf.size(), fout);
    std::fclose(fout);

    double rms = (iq_emitted > 0) ? std::sqrt(sum_sq / (double)iq_emitted) : 0.0;
    std::printf("[tx_tb] Emitted %zu IQ samples (%u syms, %u underruns, %u clips, %u hdr_err, %u seq_err) | win=%d gain=%d | RMS=%.1f LSB | Peak=%d LSB | PAPR=%.1f dB\n",
                iq_emitted, dut.sym_count, dut.underrun_count, dut.clip_count,
                dut.hdr_err_count, dut.seq_err_count, win_sel, tx_gain, rms, max_abs,
                (rms > 0) ? 20.0 * std::log10(max_abs / rms) : 0.0);
    return (dut.sym_count >= total_syms - 2) ? 0 : 1;
}

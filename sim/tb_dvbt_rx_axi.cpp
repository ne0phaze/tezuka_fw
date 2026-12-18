#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>

#include "Vdvbt_rx_axi.h"
#include "verilated.h"
#include "dvbt_tps.h"   // app/dvbt/src, on the include path

static constexpr double FS = 48e6 / 7.0;
static constexpr int N_FFT = 2048;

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
    const char* in_path = (argc > 1) ? argv[1] : "captures/repeater_6m_qpsk.cs16";
    // start sample in the capture (default 2.0 s into the repeater capture)
    const unsigned long long start = (argc > 2) ? std::strtoull(argv[2], nullptr, 10) : 13714286ULL;
    const unsigned rx_gi = (argc > 3) ? (unsigned)(std::atoi(argv[3]) & 3) : 0U;   // RX guard interval for the HW FEC run
    // HW FEC run: code rate 0..4 (1/2 .. 7/8, set in CTRL[13:11], auto off) or -1 = auto search from 1/2
    const int fec_sel    = (argc > 4) ? std::atoi(argv[4]) : -1;
    const int rx_decim3  = (argc > 5) ? std::atoi(argv[5]) : 0;      // 1 = 2 MHz signal (CTRL[4])
    const int fec_ratio  = (argc > 6) ? std::max(1, std::atoi(argv[6])) : 2;   // fec_clk cycles per iq_clk
    const size_t n_fec   = (argc > 7) ? std::strtoull(argv[7], nullptr, 10) : 600000ULL;  // HW FEC run samples
    const unsigned rx_const = (argc > 8) ? (unsigned)(std::atoi(argv[8]) & 3) : 0U;   // CTRL[15:14]: 0 QPSK, 1 16-QAM, 2 64-QAM

    FILE* fin = std::fopen(in_path, "rb");
    if (!fin) { std::perror("fopen"); return 1; }
    std::fseek(fin, static_cast<long>(start * 4), SEEK_SET);
    const size_t n_samp = 150000;
    std::vector<int16_t> iq(n_samp * 2);
    if (std::fread(iq.data(), sizeof(int16_t), n_samp * 2, fin) != n_samp * 2) {
        std::perror("fread"); std::fclose(fin); return 1;
    }
    std::fclose(fin);

    auto* dut = new Vdvbt_rx_axi;
    dut->s_axi_aclk = 0;
    dut->s_axi_aresetn = 0;
    dut->s_axi_awaddr = 0; dut->s_axi_awvalid = 0;
    dut->s_axi_wdata = 0; dut->s_axi_wstrb = 0; dut->s_axi_wvalid = 0;
    dut->s_axi_bready = 0;
    dut->s_axi_araddr = 0; dut->s_axi_arvalid = 0; dut->s_axi_rready = 0;
    dut->iq_clk = 0; dut->iq_rst_n = 0;
    dut->strobe_in = 0; dut->re_in = 0; dut->im_in = 0;
    dut->re2_in = 0; dut->im2_in = 0;
    dut->m_axis_fft_cfg_tready = 1;
    dut->m_axis_fft_tready = 1;
    dut->s_axis_fft_tvalid = 0; dut->s_axis_fft_tdata = 0; dut->s_axis_fft_tlast = 0;

    bool saw_fft_cfg = false;
    uint16_t fft_cfg_word = 0;

    // One iq_clk / s_axi_aclk period = fec_ratio fec_clk periods (the FEC runs faster, as in hardware)
    dut->fec_clk_sim = 0;
    auto tick_both = [&]() {
        for (int p = 0; p < 2 * fec_ratio; ++p) {
            const int slow = (p < fec_ratio) ? 1 : 0;
            dut->s_axi_aclk = slow; dut->iq_clk = slow; dut->fec_clk_sim = (p & 1) ? 0 : 1;
            dut->eval();
            if (p == 0 && dut->m_axis_fft_cfg_tvalid && dut->m_axis_fft_cfg_tready) {
                saw_fft_cfg = true;
                fft_cfg_word = dut->m_axis_fft_cfg_tdata;
            }
        }
    };

    auto axi_read = [&](uint32_t addr) -> uint32_t {
        dut->s_axi_araddr = addr;
        dut->s_axi_arvalid = 1;
        dut->s_axi_rready = 1;
        uint32_t val = 0;
        for (int t = 0; t < 16; ++t) {
            tick_both();
            if (dut->s_axi_arvalid && dut->s_axi_arready) dut->s_axi_arvalid = 0;
            if (dut->s_axi_rvalid) {
                val = dut->s_axi_rdata;
                tick_both();
                break;
            }
        }
        dut->s_axi_arvalid = 0;
        dut->s_axi_rready = 0;
        return val;
    };

    auto axi_write = [&](uint32_t addr, uint32_t val) {
        dut->s_axi_awaddr = addr; dut->s_axi_awvalid = 1;
        dut->s_axi_wdata = val; dut->s_axi_wstrb = 0xF; dut->s_axi_wvalid = 1;
        dut->s_axi_bready = 1;
        for (int t = 0; t < 16; ++t) {
            tick_both();
            if (dut->s_axi_awvalid && dut->s_axi_awready) dut->s_axi_awvalid = 0;
            if (dut->s_axi_wvalid && dut->s_axi_wready) dut->s_axi_wvalid = 0;
            if (dut->s_axi_bvalid) {
                tick_both();
                break;
            }
        }
        dut->s_axi_awvalid = 0; dut->s_axi_wvalid = 0; dut->s_axi_bready = 0;
    };

    for (int i = 0; i < 8; ++i) tick_both();
    dut->s_axi_aresetn = 1;
    dut->iq_rst_n = 1;
    for (int i = 0; i < 8; ++i) tick_both();

    // 1. Verify MAGIC & CAP_VER registers
    uint32_t magic = axi_read(0x04);
    uint32_t cap   = axi_read(0x20);
    std::printf("[axi] MAGIC = 0x%08X (expected 0x44564254) | CAP_VER = 0x%08X\n", magic, cap);
    if (magic != 0x44564254) { std::fprintf(stderr, "MAGIC mismatch!\n"); return 1; }
    if ((cap & 0x7U) != 0x7U) { std::fprintf(stderr, "CAP_VER missing HW FEC bit2!\n"); return 1; }

    // 2. Verify bypass mode (enable = 0 default): RX1 must pass bit-exact even with garbage on RX2
    int bypass_ok = 1;
    for (int i = 0; i < 100; ++i) {
        dut->strobe_in = 1;
        dut->re_in  = static_cast<uint16_t>(iq[2 * i]);
        dut->im_in  = static_cast<uint16_t>(iq[2 * i + 1]);
        dut->re2_in = static_cast<uint16_t>(0x5A5A ^ i);
        dut->im2_in = static_cast<uint16_t>(0xA5A5 ^ i);
        dut->eval();
        if (!dut->strobe_out ||
            dut->re_out != static_cast<uint16_t>(iq[2 * i]) ||
            dut->im_out != static_cast<uint16_t>(iq[2 * i + 1])) {
            bypass_ok = 0;
        }
        tick_both();
    }
    dut->strobe_in = 0;
    dut->re2_in = 0; dut->im2_in = 0;
    std::printf("[axi] Bypass mode bit-exact check: %s\n", bypass_ok ? "PASS" : "FAIL");
    if (!bypass_ok) return 1;

    // 2b. CTRL[10:9] pilot-smoothing bits read back on a bitstream that has them
    bool smooth_rb_ok = true;
    for (uint32_t v : {0x200u, 0x400u, 0x600u, 0x00u}) {
        axi_write(0x00, v);
        uint32_t rb = axi_read(0x00);
        if (rb != v) smooth_rb_ok = false;
        std::printf("[axi] CTRL write 0x%03X -> readback 0x%03X\n", v, rb);
    }
    std::printf("[axi] CTRL[10:9] pilot-smoothing readback: %s\n", smooth_rb_ok ? "PASS" : "FAIL");


    // 2b. Verify CTRL[5] (rx_chan2) readback probe
    axi_write(0x00, 0x00000020);
    uint32_t probe_rb = axi_read(0x00);
    axi_write(0x00, 0x00000000);
    std::printf("[axi] CTRL[5] rx_chan2 probe: 0x%08X (%s)\n",
                probe_rb, ((probe_rb >> 5) & 1U) ? "PASS" : "FAIL");
    if (!((probe_rb >> 5) & 1U)) return 1;

    auto run_channel_test = [&](bool use_rx2) -> bool {
        // Assert soft_reset briefly to start clean between RX1 and RX2 tests
        axi_write(0x00, (use_rx2 ? 0x20U : 0x00U) | 0x08U);
        for (int i = 0; i < 16; ++i) tick_both();

        saw_fft_cfg = false;
        fft_cfg_word = 0;
        axi_write(0x00, (use_rx2 ? 0x20U : 0x00U) | 0x01U);
        uint32_t ctrl_rb = axi_read(0x00);
        std::printf("[axi][%s] CTRL readback = 0x%08X\n", use_rx2 ? "RX2" : "RX1", ctrl_rb);

        std::vector<std::complex<double>> fft_in;
        fft_in.reserve(N_FFT);
        struct Beat { uint32_t d; bool l; };
        std::deque<Beat> fft_q;

        for (size_t n = 0; n < n_samp; ++n) {
            dut->strobe_in = 1;
            if (use_rx2) {
                dut->re_in  = 0;
                dut->im_in  = 0;
                dut->re2_in = static_cast<uint16_t>(iq[2 * n]);
                dut->im2_in = static_cast<uint16_t>(iq[2 * n + 1]);
            } else {
                dut->re_in  = static_cast<uint16_t>(iq[2 * n]);
                dut->im_in  = static_cast<uint16_t>(iq[2 * n + 1]);
                dut->re2_in = 0;
                dut->im2_in = 0;
            }
            if (!fft_q.empty()) {
                dut->s_axis_fft_tvalid = 1;
                dut->s_axis_fft_tdata = fft_q.front().d;
                dut->s_axis_fft_tlast = fft_q.front().l ? 1 : 0;
                fft_q.pop_front();
            } else {
                dut->s_axis_fft_tvalid = 0;
                dut->s_axis_fft_tlast = 0;
            }
            tick_both();

            if (dut->m_axis_fft_cfg_tvalid) {
                saw_fft_cfg = true;
                fft_cfg_word = dut->m_axis_fft_cfg_tdata;
            }
            if (dut->m_axis_fft_tvalid) {
                int16_t xi = static_cast<int16_t>(dut->m_axis_fft_tdata & 0xFFFF);
                int16_t xq = static_cast<int16_t>((dut->m_axis_fft_tdata >> 16) & 0xFFFF);
                fft_in.emplace_back(static_cast<double>(xi), static_cast<double>(xq));
                if (dut->m_axis_fft_tlast || fft_in.size() == N_FFT) {
                    if (fft_in.size() == N_FFT) {
                        fft2048(fft_in);
                        // /64 scaling matching SCALE_SCH=12'h555 (0x0AAB)
                        for (int k = 0; k < N_FFT; ++k) {
                            uint16_t re = static_cast<uint16_t>(sat16(fft_in[k].real() / 64.0));
                            uint16_t im = static_cast<uint16_t>(sat16(fft_in[k].imag() / 64.0));
                            fft_q.push_back({ (static_cast<uint32_t>(im) << 16) | re, k == N_FFT - 1 });
                        }
                    }
                    fft_in.clear();
                }
            }
        }
        dut->strobe_in = 0;
        dut->re_in = 0; dut->im_in = 0; dut->re2_in = 0; dut->im2_in = 0;
        for (int i = 0; i < 16; ++i) tick_both();

        uint32_t status = axi_read(0x08);
        int32_t cfo_inc = static_cast<int32_t>(axi_read(0x0C));
        uint32_t peak   = axi_read(0x10);
        uint32_t syms   = axi_read(0x14);
        uint32_t dwords = axi_read(0x18);

        int gi_lck = status & 1;
        int eq_lck = (status >> 1) & 1;
        int l_mod4 = (status >> 2) & 3;
        int agc_sh = (status >> 4) & 0x1F;
        int icfo   = (status >> 9) & 0x7F;
        if (icfo & 0x40) icfo -= 128;
        double fcfo = static_cast<double>(cfo_inc) / 4294967296.0 * FS;

        std::printf("[axi][%s] FFT_CFG=%s(0x%04X) gi=%d eq=%d l=%d agc=%d icfo=%+d fcfo=%+.1fHz peak=%u syms=%u dwords=%u\n",
                    use_rx2 ? "RX2" : "RX1", saw_fft_cfg ? "YES" : "NO", fft_cfg_word,
                    gi_lck, eq_lck, l_mod4, agc_sh, icfo, fcfo, peak, syms, dwords);
        return saw_fft_cfg && (fft_cfg_word == 0x0AAB) && gi_lck && eq_lck && (icfo == 7) && (dwords > 20000);
    };

    bool ok_rx1 = run_channel_test(false);
    bool ok_rx2 = run_channel_test(true);

    // 3. Verify Phase 2 HW FEC mode (CTRL[6]=hw_fec_en=1, CTRL[8]=fec_auto=1) end-to-end IQ -> 188B MPEG-TS!
    bool ok_hwfec = false;
    {
        axi_write(0x00, 0x00000008U); // soft_reset
        for (int i = 0; i < 16; ++i) tick_both();
        // enable=1, gi, hw_fec_en=1 (bit6), decim3 (bit4); fec_sel < 0: fec_auto=1 (bit8) from rate 1/2,
        // else the code rate in CTRL[13:11] (CAP_VER bit 5) with auto off
        const uint32_t ctrl_hw = 0x00000041U | (rx_gi << 1) | (rx_decim3 ? 0x10U : 0U) |
                                 (fec_sel < 0 ? 0x100U : (static_cast<uint32_t>(fec_sel & 7) << 11)) |
                                 (rx_const << 14);
        axi_write(0x00, ctrl_hw);
        uint32_t ctrl_rb = axi_read(0x00);
        std::printf("[axi][HW_FEC] CTRL readback = 0x%08X (expected 0x%08X), fec_clk = %d x iq_clk\n",
                    ctrl_rb, ctrl_hw, fec_ratio);

        // Read n_fec IQ samples (default 600,000 = 87.5 ms) for full GI+EQ+Viterbi+Forney+RS+PRBS lock!
        FILE* f2 = std::fopen(in_path, "rb");
        std::vector<int16_t> iq2(n_fec * 2);
        bool rd_ok = false;
        if (f2) {
            std::fseek(f2, static_cast<long>(start * 4), SEEK_SET);
            rd_ok = (std::fread(iq2.data(), sizeof(int16_t), n_fec * 2, f2) == n_fec * 2);
            std::fclose(f2);
        }
        std::vector<uint8_t> ts_bytes;
        if (rd_ok) {
            std::vector<std::complex<double>> fft_in;
            fft_in.reserve(N_FFT);
            struct Beat { uint32_t d; bool l; };
            std::deque<Beat> fft_q;
            for (size_t n = 0; n < n_fec; ++n) {
                dut->strobe_in = 1;
                dut->re_in  = static_cast<uint16_t>(iq2[2 * n]);
                dut->im_in  = static_cast<uint16_t>(iq2[2 * n + 1]);
                dut->re2_in = 0; dut->im2_in = 0;
                if (!fft_q.empty()) {
                    dut->s_axis_fft_tvalid = 1;
                    dut->s_axis_fft_tdata  = fft_q.front().d;
                    dut->s_axis_fft_tlast  = fft_q.front().l ? 1 : 0;
                    fft_q.pop_front();
                } else {
                    dut->s_axis_fft_tvalid = 0;
                    dut->s_axis_fft_tlast  = 0;
                }
                tick_both();
                if (dut->strobe_out) {
                    ts_bytes.push_back(dut->re_out & 0xFF);
                    ts_bytes.push_back((dut->re_out >> 8) & 0xFF);
                    ts_bytes.push_back(dut->im_out & 0xFF);
                    ts_bytes.push_back((dut->im_out >> 8) & 0xFF);
                }
                if (dut->m_axis_fft_tvalid) {
                    int16_t xi = static_cast<int16_t>(dut->m_axis_fft_tdata & 0xFFFF);
                    int16_t xq = static_cast<int16_t>((dut->m_axis_fft_tdata >> 16) & 0xFFFF);
                    fft_in.emplace_back(static_cast<double>(xi), static_cast<double>(xq));
                    if (dut->m_axis_fft_tlast || fft_in.size() == N_FFT) {
                        if (fft_in.size() == N_FFT) {
                            fft2048(fft_in);
                            for (int k = 0; k < N_FFT; ++k) {
                                uint16_t re = static_cast<uint16_t>(sat16(fft_in[k].real() / 64.0));
                                uint16_t im = static_cast<uint16_t>(sat16(fft_in[k].imag() / 64.0));
                                fft_q.push_back({ (static_cast<uint32_t>(im) << 16) | re, k == N_FFT - 1 });
                            }
                        }
                        fft_in.clear();
                    }
                }
            }
            dut->strobe_in = 0;
            for (int i = 0; i < 64; ++i) tick_both();
            uint32_t st     = axi_read(0x08);
            uint32_t dwords = axi_read(0x18);
            uint32_t ok_p   = axi_read(0x24);
            uint32_t bad_p  = axi_read(0x28);
            uint32_t rs_f   = axi_read(0x2C);
            int ts_lck = (st >> 16) & 1;
            int act_23 = (st >> 17) & 1;
            int act_code  = (st >> 20) & 7;
            int act_phase = (st >> 23) & 7;
            int fec_ovf   = (st >> 26) & 1;
            static const char* const kRateName[8] = {"1/2", "2/3", "3/4", "5/6", "7/8", "?", "?", "?"};
            size_t np = ts_bytes.size() / 188;
            size_t s47 = 0;
            for (size_t p = 0; p < np; ++p) if (ts_bytes[p * 188] == 0x47) s47++;
            std::printf("[axi][HW_FEC] ts_locked=%d act_r23=%d ok_pkts=%u bad_pkts=%u rs_fixes=%u dwords=%u (ts_pkts=%zu, 0x47=%zu/%zu)\n",
                        ts_lck, act_23, ok_p, bad_p, rs_f, dwords, np, s47, np);
            std::printf("[axi][HW_FEC] rate %s punc_phase=%d fifo_overflow=%d\n",
                        kRateName[act_code], act_phase, fec_ovf);
            // MER telemetry through the AXI snapshot (CAP_VER bit 3): count before and after
            uint32_t mer_c0 = axi_read(0x3C) & 0xFFFFU;
            double mer_zz = axi_read(0x30), mer_zh = axi_read(0x34), mer_hh = axi_read(0x38);
            uint32_t mer_c1 = axi_read(0x3C) & 0xFFFFU;
            double mer_den = 2.0 * mer_zz * mer_hh - mer_zh * mer_zh;
            double mer = (mer_den > 0.0 && mer_zh > 0.0) ? 10.0 * std::log10(mer_zh * mer_zh / mer_den) : -1.0;
            bool mer_ok = ((cap >> 3) & 1U) && (mer_c0 == mer_c1) && (mer_c1 > 0) && (mer > 0.0);
            std::printf("[axi][HW_FEC] MER readings=%u ZZ=%.0f ZH=%.0f HH=%.0f -> MER %.2f dB: %s\n",
                        mer_c1, mer_zz, mer_zh, mer_hh, mer, mer_ok ? "PASS" : "FAIL");
            // TPS through the AXI snapshot (CAP_VER bit 4): TPS_STAT before and after the bits
            uint32_t tps_s0 = axi_read(0x48);
            uint32_t tps_lo = axi_read(0x40), tps_mid = axi_read(0x44);
            uint32_t tps_s1 = axi_read(0x48);
            DvbtTps tps;
            int tps_ok = ((cap >> 4) & 1U) && (tps_s0 == tps_s1) && ((tps_s1 >> 16) > 0) &&
                         dvbt_tps_decode(tps_lo, tps_mid, tps_s1, &tps);
            if (tps_ok)
                std::printf("[axi][TPS] frames=%u weak=%u frame_num=%d %s rate %s GI %s %s hier=%d len=%d: PASS\n",
                            tps_s1 >> 16, (tps_s1 >> 4) & 0x7FU, tps.frame_num, dvbt_tps_const_str(tps.constellation),
                            dvbt_tps_rate_str(tps.rate_hp), dvbt_tps_gi_str(tps.gi), tps.mode ? "8K" : "2K",
                            tps.hierarchy, tps.length);
            else
                std::printf("[axi][TPS] frames=%u cap=0x%08X stat=0x%08X/0x%08X bits=%08X%08X: FAIL\n",
                            tps_s1 >> 16, cap, tps_s0, tps_s1, tps_mid, tps_lo);
            ok_hwfec = (ctrl_rb == ctrl_hw) && (ts_lck == 1) && (fec_ovf == 0) &&
                       (fec_sel < 0 ? act_23 == 0 : act_code == fec_sel) &&
                       (ok_p > 100) && (bad_p == 0) && (dwords == ok_p * 47U) &&
                       (ts_bytes.size() == ok_p * 188U) && (s47 == np) && mer_ok;
        }
    }

    bool ok = smooth_rb_ok && ok_rx1 && ok_rx2 && ok_hwfec;
    std::printf("[axi] VERDICT      : %s (RX1=%s, RX2=%s, HW_FEC=%s)\n",
                ok ? "PASS" : "FAIL", ok_rx1 ? "PASS" : "FAIL", ok_rx2 ? "PASS" : "FAIL",
                ok_hwfec ? "PASS" : "FAIL");
    delete dut;
    return ok ? 0 : 1;
}

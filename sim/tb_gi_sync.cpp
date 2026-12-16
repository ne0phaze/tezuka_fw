#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vgi_sync.h"
#include "verilated.h"

static constexpr double FS = 48e6 / 7.0; // 6,857,142.857 Hz

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    const char* in_path  = (argc > 1) ? argv[1] : "captures/repeater_6m_qpsk.cs16";
    const char* out_path = (argc > 2) ? argv[2] : "sim/gi_sync_out.cs16";
    const int   gi_sel   = (argc > 3) ? std::atoi(argv[3]) : 0; // 0 = 1/32 (64)
    const size_t offset  = (argc > 4) ? std::strtoull(argv[4], nullptr, 10) : 13714286ULL; // 2.0 s
    const size_t n_samp  = (argc > 5) ? std::strtoull(argv[5], nullptr, 10) : 500000ULL;

    FILE* fin = std::fopen(in_path, "rb");
    if (!fin) {
        std::perror("fopen input");
        return 1;
    }
    if (std::fseek(fin, static_cast<long>(offset * 4), SEEK_SET) != 0) {
        std::perror("fseek");
        std::fclose(fin);
        return 1;
    }

    std::vector<int16_t> iq(n_samp * 2);
    size_t got = std::fread(iq.data(), sizeof(int16_t), n_samp * 2, fin);
    std::fclose(fin);
    size_t num_samples = got / 2;
    if (num_samples < 20000) {
        std::fprintf(stderr, "Input too short: %zu complex samples\n", num_samples);
        return 1;
    }

    FILE* fout = std::fopen(out_path, "wb");
    if (!fout) {
        std::perror("fopen output");
        return 1;
    }

    auto* dut = new Vgi_sync;
    dut->clk          = 0;
    dut->rst_n        = 0;
    dut->gi_sel       = gi_sel & 0x3;
    dut->cp_wrap_step = 0;
    dut->in_valid     = 0;
    dut->in_i     = 0;
    dut->in_q     = 0;

    auto tick = [&]() {
        dut->clk = 1;
        dut->eval();
        dut->clk = 0;
        dut->eval();
    };

    for (int i = 0; i < 16; ++i) tick();
    dut->rst_n = 1;
    for (int i = 0; i < 4; ++i) tick();

    bool was_locked = false;
    size_t lock_sample = 0;
    int cur_frame_len = 0;
    int bad_frames = 0;
    int total_frames = 0;
    std::vector<int16_t> out_buf;
    out_buf.reserve(4096);

    for (size_t n = 0; n < num_samples; ++n) {
        dut->in_valid = 1;
        dut->in_i     = static_cast<uint16_t>(iq[2 * n]);
        dut->in_q     = static_cast<uint16_t>(iq[2 * n + 1]);
        tick();

        if (!was_locked && dut->locked) {
            was_locked = true;
            lock_sample = n;
            std::printf("[gi_sync] LOCKED at sample %zu (%.2f ms, ~%.1f symbols)\n",
                        lock_sample, 1000.0 * lock_sample / FS, lock_sample / 2112.0);
        }

        if (dut->m_axis_tvalid) {
            int16_t oi = static_cast<int16_t>(dut->m_axis_tdata & 0xFFFF);
            int16_t oq = static_cast<int16_t>((dut->m_axis_tdata >> 16) & 0xFFFF);
            out_buf.push_back(oi);
            out_buf.push_back(oq);
            cur_frame_len++;

            if (dut->m_axis_tlast) {
                if (cur_frame_len != 2048) {
                    std::fprintf(stderr, "ERROR: frame %d length = %d (expected 2048)\n",
                                 total_frames, cur_frame_len);
                    bad_frames++;
                }
                if (!out_buf.empty()) {
                    std::fwrite(out_buf.data(), sizeof(int16_t), out_buf.size(), fout);
                    out_buf.clear();
                }
                total_frames++;
                cur_frame_len = 0;

                if (total_frames == 1 || total_frames == 5 || total_frames == 20 || (total_frames % 50 == 0)) {
                    int32_t inc = static_cast<int32_t>(dut->cfo_phase_inc);
                    double cfo_hz = static_cast<double>(inc) / 4294967296.0 * FS;
                    std::printf("[gi_sync] sym=%4d  locked=%d  cfo_inc=%+8d (%+8.2f Hz)  peak_mag=%u\n",
                                total_frames, dut->locked, inc, cfo_hz, dut->corr_peak_mag);
                }
            }
        }
    }

    // Flush trailing pipeline cycles
    dut->in_valid = 0;
    for (int i = 0; i < 64; ++i) {
        tick();
        if (dut->m_axis_tvalid) {
            int16_t oi = static_cast<int16_t>(dut->m_axis_tdata & 0xFFFF);
            int16_t oq = static_cast<int16_t>((dut->m_axis_tdata >> 16) & 0xFFFF);
            out_buf.push_back(oi);
            out_buf.push_back(oq);
            cur_frame_len++;
            if (dut->m_axis_tlast) {
                if (cur_frame_len != 2048) bad_frames++;
                std::fwrite(out_buf.data(), sizeof(int16_t), out_buf.size(), fout);
                out_buf.clear();
                total_frames++;
                cur_frame_len = 0;
            }
        }
    }

    std::fclose(fout);

    int32_t final_inc = static_cast<int32_t>(dut->cfo_phase_inc);
    double final_cfo_hz = static_cast<double>(final_inc) / 4294967296.0 * FS;
    std::printf("\n=== Verilator gi_sync Summary ===\n");
    std::printf("Input samples  : %zu (%.1f ms)\n", num_samples, 1000.0 * num_samples / FS);
    std::printf("Locked         : %s (at sample %zu)\n", was_locked ? "YES" : "NO", lock_sample);
    std::printf("Emitted frames : %d (bad length frames: %d)\n", total_frames, bad_frames);
    std::printf("Final frac CFO : %+.2f Hz (phase_inc=%+d)\n", final_cfo_hz, final_inc);
    std::printf("Output written : %s\n", out_path);

    delete dut;
    return (was_locked && total_frames >= 50 && bad_frames == 0) ? 0 : 1;
}

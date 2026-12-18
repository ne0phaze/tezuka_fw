#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vdvbt_rx_fec.h"
#include "verilated.h"

// Runs Vdvbt_rx_fec on a signed 8-bit soft-bit file [X0, Y0, X1, Y1, ...]
// mimicking the exact 1512-active / 600-idle OFDM symbol timing of sym_deinterleaver.v,
// writes decoded 188B MPEG-TS to out_ts, and verifies 0x47 sync + RS counters.
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 3) {
        std::fprintf(stderr, "Usage: %s <softbits.s8> <out.ts> [rate23=0|1] [auto=0|1] [byte_shift=0|1|2]\n", argv[0]);
        return 1;
    }
    const char* in_path  = argv[1];
    const char* out_path = argv[2];
    int rate23     = (argc > 3) ? std::atoi(argv[3]) : 0;
    int fec_auto   = (argc > 4) ? std::atoi(argv[4]) : 0;
    int byte_shift = (argc > 5) ? std::atoi(argv[5]) : 0;

    FILE* fin = std::fopen(in_path, "rb");
    if (!fin) { std::perror("fopen input"); return 1; }
    std::fseek(fin, 0, SEEK_END);
    long fsz = std::ftell(fin);
    std::fseek(fin, byte_shift, SEEK_SET);
    size_t n_pairs = (fsz > byte_shift) ? (size_t)(fsz - byte_shift) / 2 : 0;
    std::vector<int8_t> soft(n_pairs * 2);
    if (std::fread(soft.data(), 1, n_pairs * 2, fin) != n_pairs * 2) {
        std::perror("fread"); std::fclose(fin); return 1;
    }
    std::fclose(fin);

    auto* dut = new Vdvbt_rx_fec;
    dut->clk = 0; dut->rst_n = 0;
    dut->fec_clk = 0; dut->fec_clk_ok = 1;   // FEC clock = sample clock here
    dut->fec_code_cfg = rate23 ? 1 : 0;
    dut->fec_auto     = fec_auto ? 1 : 0;
    dut->constel      = 0;
    dut->in_valid = 0; dut->in_grp = 0;

    std::vector<uint8_t> ts_out;
    ts_out.reserve(n_pairs / 4);
    uint64_t lock_cycle = 0;
    uint64_t cycle = 0;

    auto tick = [&]() {
        // 2x fec_clk per iq_clk (hardware is 7.3x: 50 MHz / 6.857 MHz) so rates 3/4..7/8 drain cleanly
        dut->clk = 1; dut->fec_clk = 1; dut->eval();
        if (dut->out_valid) {
            ts_out.push_back(dut->out_i & 0xFF);
            ts_out.push_back((dut->out_i >> 8) & 0xFF);
            ts_out.push_back(dut->out_q & 0xFF);
            ts_out.push_back((dut->out_q >> 8) & 0xFF);
        }
        if (lock_cycle == 0 && dut->ts_locked) lock_cycle = cycle;
        dut->fec_clk = 0; dut->eval();
        dut->clk = 0; dut->fec_clk = 1; dut->eval();
        dut->fec_clk = 0; dut->eval();
        cycle++;
    };

    for (int i = 0; i < 8; ++i) tick();
    dut->rst_n = 1;
    for (int i = 0; i < 4; ++i) tick();

    // Feed in realistic 2K GI=1/32 symbol bursts: 1512 valid clocks + 600 idle clocks
    size_t idx = 0;
    while (idx < n_pairs) {
        for (int s = 0; s < 1512 && idx < n_pairs; ++s, ++idx) {
            dut->in_valid = 1;
            uint64_t x0 = static_cast<uint8_t>(soft[2 * idx]);
            uint64_t x1 = static_cast<uint8_t>(soft[2 * idx + 1]);
            dut->in_grp = x0 | (x1 << 8);
            tick();
        }
        dut->in_valid = 0;
        for (int g = 0; g < 600; ++g) tick();
    }
    for (int g = 0; g < 4000; ++g) tick();

    FILE* fout = std::fopen(out_path, "wb");
    if (!fout) { std::perror("fopen out"); delete dut; return 1; }
    if (!ts_out.empty()) std::fwrite(ts_out.data(), 1, ts_out.size(), fout);
    std::fclose(fout);

    size_t n_pkts = ts_out.size() / 188;
    size_t sync_ok = 0;
    for (size_t p = 0; p < n_pkts; ++p) {
        if (ts_out[p * 188] == 0x47) sync_ok++;
    }

    std::printf("[hw_fec] pairs=%zu shift=%d cfg_r23=%d auto=%d -> locked=%d (at cyc %llu) active_r23=%d punc_ph=%d | ok=%u bad=%u rs_fix=%u | pkts=%zu (0x47=%zu/%zu, rem=%zu)\n",
                n_pairs, byte_shift, rate23, fec_auto,
                dut->ts_locked, (unsigned long long)lock_cycle,
                dut->active_fec_code == 1, dut->active_punc_phase,
                dut->ts_ok_pkts, dut->ts_bad_pkts, dut->ts_rs_fixes,
                n_pkts, sync_ok, n_pkts, ts_out.size() % 188);

    bool ok = (dut->ts_locked == 1) && (dut->ts_ok_pkts > 50) &&
              (dut->ts_bad_pkts == 0) && (ts_out.size() % 188 == 0) &&
              (sync_ok == n_pkts) && (n_pkts == dut->ts_ok_pkts);
    delete dut;
    return ok ? 0 : 1;
}

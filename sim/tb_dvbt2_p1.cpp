#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>
#include "Vdvbt2_p1_sync.h"
#include "verilated.h"

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <iq_cs16_file> [expected_min_p1] [expected_max_p1]\n", argv[0]);
        return 1;
    }
    int exp_min = (argc >= 3) ? atoi(argv[2]) : 1;
    int exp_max = (argc >= 4) ? atoi(argv[3]) : 1000;

    FILE* f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 1; }
    fseek(f, 0, SEEK_END);
    long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    size_t nsamp = (size_t)fsz / 4;
    if (nsamp > 2000000) nsamp = 2000000;
    std::vector<int16_t> buf(nsamp * 2);
    size_t got = fread(buf.data(), 4, nsamp, f);
    fclose(f);

    Vdvbt2_p1_sync dut;
    dut.clk = 0; dut.rst_n = 0; dut.in_valid = 0; dut.in_i = 0; dut.in_q = 0;
    for (int i = 0; i < 8; ++i) {
        dut.clk = 1; dut.eval();
        dut.clk = 0; dut.eval();
    }
    dut.rst_n = 1;

    int pulses = 0;
    for (size_t n = 0; n < got; ++n) {
        dut.in_valid = 1;
        dut.in_i = buf[2 * n];
        dut.in_q = buf[2 * n + 1];
        dut.clk = 1; dut.eval();
        if (dut.p1_pulse) {
            pulses++;
            printf("  [P1 #%d] sample=%zu norm=%u/4096 detected=%u count=%u\n",
                   pulses, n, (unsigned)dut.p1_peak_norm, (unsigned)dut.p1_detected, (unsigned)dut.p1_count);
        }
        dut.clk = 0; dut.eval();
    }
    printf("SUMMARY %s: samples=%zu pulses=%d (expected %d..%d)\n",
           argv[1], got, pulses, exp_min, exp_max);
    return (pulses >= exp_min && pulses <= exp_max) ? 0 : 2;
}

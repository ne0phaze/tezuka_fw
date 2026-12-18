// ============================================================================
// Verilator Bit-Exact Testbench for rtl/dvbt2_tx_fec.v
// Verifies ALL 24 (4 Modulations x 6 PLP Code Rates) + multiple fec_idx blocks
// bit-for-bit (0 LSB difference on every cell!) against sw/dvbt2_tx.h!
// ============================================================================
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include "Vdvbt2_tx_fec.h"
#include "verilated.h"
#include "../sw/dvbt2_tx.h"

static void step(Vdvbt2_tx_fec* dut) {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

static int verify_mode(Vdvbt2_tx_fec* dut, uint8_t mod, uint8_t cod, uint8_t fec_idx) {
    static dvbt2_tx_t ref_tx;
    dvbt2_tx_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bw_hz   = 2000000.0;
    cfg.mod     = mod;
    cfg.cod     = cod;
    cfg.gi_code = 0;
    cfg.pp      = 7;
    dvbt2_tx_init(&ref_tx, &cfg);

    const uint8_t rate_idx = (uint8_t)(cod + 1);
    const int k_bch = DVBT2_RATES[rate_idx].k_bch;
    const int n_bytes = k_bch / 8;
    const int n_cells = ref_tx.fp.n_cells_fec;

    // Deterministic PRBS BBFrame payload
    std::vector<uint8_t> bb(n_bytes);
    uint32_t s = 0x12345678u ^ ((uint32_t)mod << 20) ^ ((uint32_t)cod << 12) ^ fec_idx;
    for (int i = 0; i < n_bytes; i++) {
        s = s * 1664525u + 1013904223u;
        bb[i] = (uint8_t)(s >> 24);
    }

    // 1. Software reference (sw/dvbt2_tx.h — already bit-exact vs GNU Radio gr-dtv!)
    for (int i = 0; i < n_bytes; i++) {
        uint8_t v = bb[i];
        for (int b = 7; b >= 0; b--) ref_tx.cw_bits[i * 8 + (7 - b)] = (uint8_t)((v >> b) & 1U);
    }
    dvbt2_bbscramble_bits(ref_tx.cw_bits, k_bch);
    dvbt2_bch_encode(ref_tx.cw_bits, k_bch);
    dvbt2_ldpc_encode(ref_tx.cw_bits, rate_idx);

    std::vector<uint32_t> ref_cells(n_cells, 0);
    const uint16_t shift_p = dvbt2_cell_shift_P(n_cells, fec_idx);
    const int bps = ref_tx.fp.bps;
    for (int c = 0; c < n_cells; c++) {
        uint8_t sym = 0;
        for (int b = 0; b < bps; b++)
            sym = (uint8_t)((sym << 1) | ref_tx.cw_bits[ref_tx.bit_intl[c * bps + b]]);
        int pos = (int)ref_tx.cell_L0[c] + (int)shift_p;
        if (pos >= n_cells) pos -= n_cells;
        ref_cells[pos] = ref_tx.const_iq[sym];
    }

    // 2. Drive RTL DUT (ensure idle first)
    while (dut->busy) step(dut);
    dut->start_frame = 1;
    dut->cfg_rate    = rate_idx;
    dut->cfg_mod     = mod;
    dut->cfg_fec_idx = fec_idx;
    dut->in_valid    = 0;
    dut->out_ready   = 1;
    step(dut);
    dut->start_frame = 0;

    std::vector<uint32_t> rtl_cells(n_cells, 0);
    std::vector<uint8_t>  seen(n_cells, 0);
    int in_pos = 0, out_cnt = 0;
    int cycles = 0;
    const int max_cycles = 500000;

    while (cycles < max_cycles) {
        if (in_pos < n_bytes) {
            dut->in_byte  = bb[in_pos];
            dut->in_valid = 1;
        } else {
            dut->in_valid = 0;
        }
        int accept_in = (in_pos < n_bytes && dut->in_ready);
        step(dut);
        cycles++;
        if (accept_in) in_pos++;

        if (dut->out_valid) {
            int idx = dut->out_cell_idx;
            if (idx < 0 || idx >= n_cells) {
                printf("FAIL mod=%u cod=%u fidx=%u: out_cell_idx=%d out of range [0..%d)\n",
                       mod, cod, fec_idx, idx, n_cells);
                return 1;
            }
            if (seen[idx]) {
                printf("FAIL mod=%u cod=%u fidx=%u: duplicate out_cell_idx=%d at out_cnt=%d\n",
                       mod, cod, fec_idx, idx, out_cnt);
                return 1;
            }
            seen[idx] = 1;
            rtl_cells[idx] = dut->out_iq;
            out_cnt++;
            if (dut->out_last) break;
        }
    }

    if (out_cnt != n_cells) {
        printf("FAIL mod=%u cod=%u fidx=%u: out_cnt=%d != n_cells=%d (cycles=%d)\n",
               mod, cod, fec_idx, out_cnt, n_cells, cycles);
        return 1;
    }

    int errs = 0;
    for (int i = 0; i < n_cells; i++) {
        if (rtl_cells[i] != ref_cells[i]) {
            if (errs < 5) {
                printf("  MISMATCH cell %d: rtl=0x%08X ref=0x%08X\n", i, rtl_cells[i], ref_cells[i]);
            }
            errs++;
        }
    }
    static const char* kMod[4] = {"QPSK  ", "16-QAM", "64-QAM", "256QAM"};
    static const char* kCod[6] = {"1/2", "3/5", "2/3", "3/4", "4/5", "5/6"};
    double mbps_100m = (double)(k_bch - 80) * 100.0 / (double)cycles; // Mbps @ 100 MHz
    printf("  %s %s (fidx=%2u) | %4d cells | %6d cyc (%5.1f Mbps @ 100MHz) | errs=%d -> %s\n",
           kMod[mod], kCod[cod], fec_idx, n_cells, cycles, mbps_100m, errs, errs == 0 ? "PASS" : "FAIL");
    return errs == 0 ? 0 : 1;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vdvbt2_tx_fec* dut = new Vdvbt2_tx_fec;
    dut->rst_n = 0;
    dut->start_frame = 0;
    dut->in_valid = 0;
    dut->out_ready = 1;
    for (int i = 0; i < 4; i++) step(dut);
    dut->rst_n = 1;
    step(dut);

    printf("=== Stage 1 Verilator Bit-Exact Test: rtl/dvbt2_tx_fec.v vs sw/dvbt2_tx.h ===\n");
    int fail = 0, total = 0;
    for (uint8_t mod = 0; mod < 4; mod++) {
        for (uint8_t cod = 0; cod < 6; cod++) {
            uint8_t fidx = (uint8_t)((mod * 7 + cod * 5) & 63);
            fail += verify_mode(dut, mod, cod, fidx);
            total++;
        }
    }
    printf("Result: %d/%d modes bit-exact PASS (0 LSB diff)\n", total - fail, total);
    delete dut;
    return fail ? 1 : 0;
}

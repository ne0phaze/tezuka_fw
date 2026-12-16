#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vdvbt2_tx_top.h"
#include "verilated.h"
#include "dvbt2_tx.h"
#include "dvbt2_rx.h"

static void step(Vdvbt2_tx_top *dut) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

static uint32_t g_prng = 0xCAFEBABEU;
static uint8_t next_rand_byte(void) {
    g_prng ^= g_prng << 13;
    g_prng ^= g_prng >> 17;
    g_prng ^= g_prng << 5;
    return (uint8_t)(g_prng & 0xFFU);
}

// Convert sw/dvbt2_tx.h precomputed l1_p2_iq[fidx][sym*324 + c] to 2-bit compact codes for RTL l1_ram
static void load_l1_to_dut(Vdvbt2_tx_top *dut, const dvbt2_tx_t *tx) {
    for (int f = 0; f < 2; f++) {
        for (int sym = 0; sym < 8; sym++) {
            for (int c = 0; c < 324; c++) {
                uint32_t w = tx->l1_p2_iq[f][sym * 324 + c];
                int16_t re = (int16_t)(w & 0xFFFFU);
                int16_t im = (int16_t)((w >> 16) & 0xFFFFU);
                uint8_t code = 0;
                if (c < 230) {
                    code = (re < 0) ? 1 : 0;
                } else {
                    code = (uint8_t)(((re < 0) ? 2 : 0) | ((im < 0) ? 1 : 0));
                }
                dut->l1_wr_en   = 1;
                dut->l1_wr_addr = (uint16_t)(f * 2592 + sym * 324 + c);
                dut->l1_wr_data = code;
                step(dut);
            }
        }
    }
    dut->l1_wr_en = 0;
}

static int run_mode_test(Vdvbt2_tx_top *dut, const char *name,
                         uint8_t mod, uint8_t cod, uint8_t gi_code, uint8_t pp,
                         uint16_t l_data, uint16_t n_fec) {
    // 1. Setup software reference TX with identical forced (l_data, n_fec)
    static dvbt2_tx_t ref_tx;
    static dvbt2_rx_t rx;
    dvbt2_tx_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bw_hz       = 6000000.0;
    cfg.mod         = mod;
    cfg.cod         = cod;
    cfg.gi_code     = gi_code;
    cfg.pp          = pp;
    cfg.freq_hz     = 1255000000U;
    cfg.force_ldata = l_data;
    cfg.force_nfec  = n_fec;
    dvbt2_tx_init(&ref_tx, &cfg);

    // Prepare 2 full T2 frames of deterministic 188B MPEG-TS packets
    std::vector<uint8_t> ts_bytes;
    std::vector<std::vector<uint32_t>> ref_frames;
    uint8_t cc = 0;
    int pkts_sent = 0;
    while (ref_frames.size() < 2) {
        uint8_t pkt[188];
        pkt[0] = 0x47;
        pkt[1] = 0x01;
        pkt[2] = 0x00;
        pkt[3] = (uint8_t)(0x10 | (cc++ & 0x0F));
        for (int i = 4; i < 188; i++) pkt[i] = next_rand_byte();
        ts_bytes.insert(ts_bytes.end(), pkt, pkt + 188);
        pkts_sent++;
        size_t nw = dvbt2_tx_push_ts(&ref_tx, pkt);
        if (nw > 0) {
            ref_frames.emplace_back(ref_tx.dma_buf, ref_tx.dma_buf + nw);
        }
    }
    // Add a few padding TS packets so RTL pipeline has plenty of bytes after frame 1
    for (int k = 0; k < 8; k++) {
        uint8_t pkt[188];
        memset(pkt, 0xFF, sizeof(pkt));
        pkt[0] = 0x47; pkt[1] = 0x1F; pkt[2] = 0xFF; pkt[3] = 0x10;
        ts_bytes.insert(ts_bytes.end(), pkt, pkt + 188);
    }

    // 2. Reset DUT, load L1 RAM, enable TX
    dut->rst_n     = 0;
    dut->enable    = 0;
    dut->in_valid  = 0;
    dut->out_ready = 1;
    dut->l1_wr_en  = 0;
    for (int i = 0; i < 6; i++) step(dut);
    dut->rst_n = 1;
    step(dut);

    load_l1_to_dut(dut, &ref_tx);

    dut->cfg_rate    = (uint8_t)(cod + 1);
    dut->cfg_mod     = mod;
    dut->cfg_gi_code = gi_code;
    dut->cfg_pp      = pp;
    dut->cfg_l_data  = (uint8_t)l_data;
    dut->cfg_n_fec   = (uint8_t)n_fec;
    dut->enable      = 1;

    // 3. Stream raw 188B TS as 32-bit LE words and collect 2 full 0x5432 T2 frames
    const size_t expected_words = ref_frames[0].size() + ref_frames[1].size();
    std::vector<uint32_t> rtl_words;
    rtl_words.reserve(expected_words + 64);

    size_t n_in_words = ts_bytes.size() / 4;
    size_t in_w = 0;
    uint64_t cycles = 0;
    const uint64_t max_cycles = 8000000ULL;
    uint64_t f1_done_cyc = 0;

    while (rtl_words.size() < expected_words && cycles < max_cycles) {
        if (in_w < n_in_words) {
            uint32_t w = (uint32_t)ts_bytes[in_w * 4]
                       | ((uint32_t)ts_bytes[in_w * 4 + 1] << 8)
                       | ((uint32_t)ts_bytes[in_w * 4 + 2] << 16)
                       | ((uint32_t)ts_bytes[in_w * 4 + 3] << 24);
            dut->in_word  = w;
            dut->in_valid = 1;
        } else {
            dut->in_valid = 0;
        }
        dut->eval();
        int acc = (in_w < n_in_words && dut->in_ready);
        step(dut);
        cycles++;
        if (acc) in_w++;
        if (dut->out_valid) {
            rtl_words.push_back(dut->out_word);
            if (rtl_words.size() == ref_frames[0].size()) f1_done_cyc = cycles;
        }
    }

    if (rtl_words.size() < expected_words) {
        printf("  %-22s | TIMEOUT got=%zu/%zu words after %llu cyc (frames=%u)\n",
               name, rtl_words.size(), expected_words, (unsigned long long)cycles, dut->frames_emitted);
        return 1;
    }

    // 4. Bit-exact comparison against sw/dvbt2_tx.h on BOTH frames (ping-pong + frame_idx 0 & 1!)
    size_t diffs = 0;
    for (int f = 0; f < 2; f++) {
        size_t base = (f == 0) ? 0 : ref_frames[0].size();
        for (size_t i = 0; i < ref_frames[f].size(); i++) {
            uint32_t r = rtl_words[base + i];
            uint32_t e = ref_frames[f][i];
            if (r != e) {
                if (diffs < 8) {
                    printf("    DIFF f=%d word=%zu: rtl=0x%08X ref=0x%08X\n", f, i, r, e);
                }
                diffs++;
            }
        }
    }

    // 5. Also decode the RTL 0x5432 output through sw/dvbt2_rx.h (skip P1, feed 1705 carriers as 0xD2F2)
    struct RxCap {
        std::vector<uint8_t> out_bytes;
    } cap;
    dvbt2_rx_init(&rx, [](const uint8_t pkt[188], void *u) {
        auto *c = (RxCap *)u;
        c->out_bytes.insert(c->out_bytes.end(), pkt, pkt + 188);
    }, &cap);

    std::vector<uint32_t> rx_dma;
    size_t pos = 0;
    for (int f = 0; f < 2; f++) {
        // Expect 0x54320001 + 2048 P1
        if (rtl_words[pos] != 0x54320001U) diffs++;
        pos += 1 + 2048;
        int tot_s = 8 + l_data;
        for (int s = 0; s < tot_s; s++) {
            uint32_t hdr = rtl_words[pos++];
            if ((hdr & 0xFFFF000FU) != 0x54320002U) diffs++;
            uint32_t rxhdr = 0xD2F20000U | (s == 0 ? 0x8000U : 0U) | (uint32_t)s;
            rx_dma.push_back(rxhdr);
            for (int k = 0; k < 1705; k++) rx_dma.push_back(rtl_words[pos++]);
        }
    }
    dvbt2_rx_feed_dma_words(&rx, rx_dma.data(), rx_dma.size());

    size_t rx_pkts = cap.out_bytes.size() / 188;
    size_t ts_errs = 0;
    for (size_t i = 0; i < cap.out_bytes.size() && i < ts_bytes.size(); i++) {
        if (cap.out_bytes[i] != ts_bytes[i]) ts_errs++;
    }

    uint64_t f2_cyc = cycles - f1_done_cyc;
    double mbps_100 = (double)(n_fec * (ref_tx.fp.k_bch - 80)) / ((double)f2_cyc / 100.0e6) / 1.0e6;
    int pass = (diffs == 0 && ts_errs == 0 && rx_pkts > 20 && rx.fec_ok == (uint64_t)(2 * n_fec) && rx.fec_fail == 0);
    printf("  %-22s | L=%2u Nf=%2u | %6llu cyc (%4.1fM@100) | diffs=%zu | RX_TS=%zu/%d err=%zu MER=%.1fdB | %s\n",
           name, l_data, n_fec, (unsigned long long)f2_cyc, mbps_100, diffs, rx_pkts, pkts_sent, ts_errs, rx.mer_db,
           pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

int main() {
    auto *dut = new Vdvbt2_tx_top;
    printf("=== Phase 2.1 Verilator Bit-Exact Full HW DVB-T2 TX Pipeline Test ===\n");
    int fails = 0;
    // All 4 modulations x varied rates, GIs, and Pilot Patterns (all n_fec*n_cells <= 32768!)
    fails += run_mode_test(dut, "QPSK   1/2 GI1/32 PP7", 0, 0, 0, 7, 16, 4);
    fails += run_mode_test(dut, "QPSK   2/3 GI1/16 PP4", 0, 2, 1, 4, 18, 4);
    fails += run_mode_test(dut, "16-QAM 2/3 GI1/32 PP7", 1, 2, 0, 7, 16, 8);
    fails += run_mode_test(dut, "16-QAM 3/5 GI1/8  PP2", 1, 1, 2, 2, 18, 8);
    fails += run_mode_test(dut, "64-QAM 3/4 GI1/128 PP7",2, 3, 4, 7, 16, 12);
    fails += run_mode_test(dut, "64-QAM 5/6 GI1/4  PP1", 2, 5, 3, 1, 20, 12);
    fails += run_mode_test(dut, "256QAM 2/3 GI1/32 PP7", 3, 2, 0, 7, 16, 16);
    fails += run_mode_test(dut, "256QAM 5/6 GI19/256 P4",3, 5, 5, 4, 18, 16);
    printf("Result: %s (failures=%d)\n", fails == 0 ? "ALL 8 FULL-PIPELINE MODES BIT-EXACT PASS!" : "FAILED", fails);
    delete dut;
    return fails ? 1 : 0;
}

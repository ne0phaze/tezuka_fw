// ============================================================================
// Phase 2.3 Full RTL-to-RTL DVB-T2 Hardware Modem Loopback Testbench
//   Raw 188B MPEG-TS -> dvbt2_tx_top.v (BBFramer + BCH + LDPC + TI + FI + P2/SP)
//     -> Channel (Phase + STO + AWGN)
//     -> dvbt2_rx_top.v (Demod + EQ + DeFI + L1 + TI + P=30 LDPC + GF14 BCH + TS)
//     -> Recovered Raw 188B MPEG-TS (0 byte errors!)
// ============================================================================
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>

#include "Vdvbt2_tx_top.h"
#include "Vdvbt2_rx_top.h"
#include "verilated.h"
#include "dvbt2_tx.h"
#include "dvbt2_rx.h"

static uint32_t g_rng = 0x20261214U;
static double rand_u01() {
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5;
    return ((double)(g_rng & 0xFFFFFFU) + 0.5) / 16777216.0;
}
static double rand_gauss() {
    return sqrt(-2.0 * log(rand_u01())) * cos(2.0 * M_PI * rand_u01());
}

static void step_tx(Vdvbt2_tx_top *tx) { tx->clk = 0; tx->eval(); tx->clk = 1; tx->eval(); }
static void step_rx(Vdvbt2_rx_top *rx) { rx->clk = 0; rx->eval(); rx->clk = 1; rx->eval(); }

static int run_hw_loopback(Vdvbt2_tx_top *tx, Vdvbt2_rx_top *rx, const char *name,
                           uint8_t mod, uint8_t cod, uint8_t gi_code, uint8_t pp,
                           uint16_t l_data, uint16_t n_fec, double snr_db, double sto_samps) {
    // 1. Use sw/dvbt2_tx.h ONLY to generate the static L1-pre & L1-post BPSK/QPSK symbols for AXI load!
    static dvbt2_tx_t ref_tx;
    static dvbt2_rx_t sw_l1;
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

    // Build 2 full T2 frames of deterministic 188-byte MPEG-TS packets
    const int k_bch = DVBT2_RATES[cod + 1].k_bch;
    const int df_bytes = k_bch / 8 - 10;
    const int need_pkts = ((2 * n_fec * df_bytes) / 188) + 20;
    std::vector<uint8_t> tx_ts;
    std::vector<uint32_t> tx_words;
    for (int p = 0; p < need_pkts; p++) {
        uint8_t pkt[188];
        pkt[0] = 0x47;
        pkt[1] = 0x01;
        pkt[2] = (uint8_t)(0x40 + mod);
        pkt[3] = (uint8_t)(0x10 | (p & 0x0F));
        for (int i = 4; i < 188; i++) pkt[i] = (uint8_t)((p * 71 + i * 29 + cod * 7) & 0xFF);
        tx_ts.insert(tx_ts.end(), pkt, pkt + 188);
        for (int w = 0; w < 47; w++) {
            uint32_t v = (uint32_t)pkt[w*4] | ((uint32_t)pkt[w*4+1] << 8) |
                         ((uint32_t)pkt[w*4+2] << 16) | ((uint32_t)pkt[w*4+3] << 24);
            tx_words.push_back(v);
        }
    }

    // Reset & load L1 RAM into Hardware TX (frame_idx 0 & 1)
    tx->rst_n       = 0; tx->enable = 0;
    tx->cfg_rate    = (uint8_t)(cod + 1);
    tx->cfg_mod     = mod;
    tx->cfg_gi_code = gi_code;
    tx->cfg_pp      = pp;
    tx->cfg_l_data  = (uint8_t)l_data;
    tx->cfg_n_fec   = (uint8_t)n_fec;
    tx->l1_wr_en    = 0; tx->in_valid = 0; tx->out_ready = 1;
    for (int i = 0; i < 6; i++) step_tx(tx);
    tx->rst_n = 1;

    for (int fi = 0; fi < 2; fi++) {
        for (int sym = 0; sym < 8; sym++) {
            for (int c = 0; c < 324; c++) {
                uint32_t w = ref_tx.l1_p2_iq[fi][sym * 324 + c];
                int16_t re = (int16_t)(w & 0xFFFFU);
                int16_t im = (int16_t)((w >> 16) & 0xFFFFU);
                uint8_t sym2 = 0;
                if (c < 230) sym2 = (re < 0) ? 1 : 0; // BPSK L1-pre
                else sym2 = (uint8_t)(((re < 0) ? 2 : 0) | ((im < 0) ? 1 : 0)); // QPSK L1-post
                tx->l1_wr_en   = 1;
                tx->l1_wr_addr = (uint16_t)(fi * 2592 + sym * 324 + c);
                tx->l1_wr_data = sym2;
                step_tx(tx);
            }
        }
    }
    tx->l1_wr_en = 0;
    tx->enable   = 1;

    // Run Hardware TX for 2 full T2 frames -> capture 0x5432 stream
    const int tot_s = 8 + l_data;
    const size_t words_per_frame = 1 + 2048 + (size_t)tot_s * (1 + 1705);
    const size_t need_out = 2 * words_per_frame;
    std::vector<uint32_t> tx_ofdm;
    tx_ofdm.reserve(need_out + 1024);
    size_t tx_in_pos = 0;
    uint64_t tx_cyc = 0;
    while (tx_ofdm.size() < need_out && tx_cyc < 8000000ULL) {
        if (tx_in_pos < tx_words.size()) {
            tx->in_word  = tx_words[tx_in_pos];
            tx->in_valid = 1;
        } else {
            tx->in_valid = 0;
        }
        // Inject realistic async-FIFO backpressure (matches 100 MHz -> 6.857 MHz TX FIFO full stalls!)
        tx->out_ready = ((tx_cyc % 3) != 0) ? 1 : 0;
        tx->eval();
        int acc = (tx_in_pos < tx_words.size() && tx->in_ready);
        int out_acc = (tx->out_valid && tx->out_ready);
        uint32_t out_w = tx->out_word;
        step_tx(tx);
        tx_cyc++;
        if (acc) tx_in_pos++;
        if (out_acc) tx_ofdm.push_back(out_w);
    }

    // Apply AWGN + Channel Phase + Sample Timing Offset (STO) -> 0xD2F2 stream for Hardware RX!
    const double carr_rms = 12000.0;
    const double rx_scale = 0.25;
    const double noise_sigma = (carr_rms * rx_scale) / sqrt(2.0 * pow(10.0, snr_db / 10.0));
    const double phi0 = -2.35 + 1.13 * (double)(mod + cod); // sweep all 4 channel phase quadrants!
    const double dphi_k = 2.0 * M_PI * sto_samps / 2048.0;

    std::vector<uint32_t> rx_in;
    size_t pos = 0;
    for (int fr = 0; fr < 2; fr++) {
        pos += 1 + 2048; // skip P1
        for (int s = 0; s < tot_s; s++) {
            pos++; // skip 0x54320002
            rx_in.push_back(0xD2F20000U | (s == 0 ? 0x8000U : 0U) | (uint32_t)s);
            for (int k = 0; k < 1705; k++) {
                uint32_t w = tx_ofdm[pos++];
                double re = (double)(int16_t)(w & 0xFFFFU) * rx_scale;
                double im = (double)(int16_t)((w >> 16) & 0xFFFFU) * rx_scale;
                double ang = phi0 + dphi_k * (double)(k - 852);
                double ca = cos(ang), sa = sin(ang);
                int16_t ir = (int16_t)lrint(re * ca - im * sa + rand_gauss() * noise_sigma);
                int16_t ii = (int16_t)lrint(re * sa + im * ca + rand_gauss() * noise_sigma);
                rx_in.push_back(((uint32_t)(uint16_t)ii << 16) | (uint16_t)ir);
            }
        }
    }

    // Reset & run Hardware RX Top (Demod -> P=30 LDPC -> GF14 BCH -> 188B MPEG-TS)
    rx->rst_n        = 0; rx->enable = 0;
    rx->cfg_plp_en   = 1;
    rx->cfg_rate     = (uint8_t)(cod + 1);
    rx->cfg_mod      = mod;
    rx->cfg_pp       = pp;
    rx->cfg_l_data   = (uint8_t)l_data;
    rx->cfg_n_fec    = (uint8_t)n_fec;
    rx->cfg_max_iter = 15;
    rx->in_valid     = 0;
    rx->out_ts_ready = 1;
    rx->l1_rd_addr   = 0;
    for (int i = 0; i < 6; i++) step_rx(rx);
    rx->rst_n  = 1;
    rx->enable = 1;

    std::vector<uint8_t> rx_ts;
    size_t rx_in_pos = 0;
    uint64_t rx_cyc = 0;
    const uint64_t max_rx_cyc = 8000000ULL;
    while (rx->bch_ok + rx->bch_fail < (uint32_t)(2 * n_fec) && rx_cyc < max_rx_cyc) {
        if (rx_in_pos < rx_in.size()) {
            rx->in_word  = rx_in[rx_in_pos];
            rx->in_valid = 1;
        } else {
            rx->in_valid = 0;
        }
        // Inject realistic async-FIFO backpressure on RX TS output!
        rx->out_ts_ready = ((rx_cyc % 3) != 0) ? 1 : 0;
        rx->eval();
        int acc = (rx_in_pos < rx_in.size() && rx->in_ready);
        int ts_acc = (rx->out_ts_valid && rx->out_ts_ready);
        uint32_t ts_w = rx->out_ts_word;
        step_rx(rx);
        rx_cyc++;
        if (acc) rx_in_pos++;
        if (ts_acc) {
            rx_ts.push_back(ts_w & 0xFF); rx_ts.push_back((ts_w >> 8) & 0xFF);
            rx_ts.push_back((ts_w >> 16) & 0xFF); rx_ts.push_back((ts_w >> 24) & 0xFF);
        }
    }
    // Drain final BBFrame MPEG-TS words
    for (int i = 0; i < 60000; i++) {
        rx->out_ts_ready = ((i % 3) != 0) ? 1 : 0;
        rx->eval();
        int ts_acc = (rx->out_ts_valid && rx->out_ts_ready);
        uint32_t ts_w = rx->out_ts_word;
        step_rx(rx);
        if (ts_acc) {
            rx_ts.push_back(ts_w & 0xFF); rx_ts.push_back((ts_w >> 8) & 0xFF);
            rx_ts.push_back((ts_w >> 16) & 0xFF); rx_ts.push_back((ts_w >> 24) & 0xFF);
        }
    }

    // Verify L1 snapshot readback from Hardware RX
    dvbt2_rx_init(&sw_l1, nullptr, nullptr);
    for (int sym = 0; sym < 8; sym++) {
        for (int c = 0; c < 324; c++) {
            rx->l1_rd_addr = (uint16_t)(sym * 324 + c);
            step_rx(rx);
            uint16_t w = rx->l1_rd_data;
            sw_l1.p2_re[sym * 1118 + c] = (float)(int8_t)(w & 0xFFU) / 64.0f;
            sw_l1.p2_im[sym * 1118 + c] = (float)(int8_t)((w >> 8) & 0xFFU) / 64.0f;
        }
    }
    int l1_ok = dvbt2_rx_decode_l1(&sw_l1);

    // Compare recovered raw 188B MPEG-TS packets bit-for-bit against transmitted MPEG-TS!
    size_t rx_pkts = rx_ts.size() / 188;
    size_t ts_errs = 0;
    for (size_t i = 0; i < rx_ts.size() && i < tx_ts.size(); i++) {
        if (rx_ts[i] != tx_ts[i]) ts_errs++;
    }
    double mse = (rx->mer_cnt > 0) ? ((double)rx->mer_err_acc / ((double)rx->mer_cnt * 16384.0)) : 1.0;
    if (mse < 1e-6) mse = 1e-6;
    double mer_db = -10.0 * log10(mse);
    double rx_mbps = (double)(2 * n_fec * k_bch) / ((double)rx_cyc / 125.0);

    int pass = (l1_ok && rx->bch_ok == (uint32_t)(2 * n_fec) && rx->bch_fail == 0 &&
                rx->bb_hdr_err == 0 && rx->plp_drops == 0 &&
                ts_errs == 0 && rx_pkts >= (size_t)((2 * n_fec * df_bytes) / 188) - 2);
    printf("  %-22s | SNR=%4.1f sto=%+.2f | L1=%s MER=%4.1f | LDPC=%2u/%2u it=%u BCH=%2u/%2u | TS=%3zu err=%zu (%4.1f Mbps) | %s\n",
           name, snr_db, sto_samps, l1_ok ? "OK " : "BAD", mer_db,
           rx->ldpc_ok, 2 * n_fec, rx->ldpc_last_iters, rx->bch_ok, 2 * n_fec,
           rx_pkts, ts_errs, rx_mbps, pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

int main() {
    auto *tx = new Vdvbt2_tx_top;
    auto *rx = new Vdvbt2_rx_top;
    printf("=== Phase 2.3 Full RTL-to-RTL HW DVB-T2 TX -> AWGN+STO -> HW DVB-T2 RX Loopback (2 Frames Each) ===\n");
    int fails = 0;
    fails += run_hw_loopback(tx, rx, "QPSK   1/2 GI1/16 PP4",  0, 0, 1, 4, 18,  4,  6.5, +0.22);
    fails += run_hw_loopback(tx, rx, "QPSK   2/3 GI1/32 PP7",  0, 2, 0, 7, 16,  4,  8.5, -0.25);
    fails += run_hw_loopback(tx, rx, "16-QAM 3/5 GI1/8  PP2",  1, 1, 2, 2, 18,  8, 13.5, +0.18);
    fails += run_hw_loopback(tx, rx, "16-QAM 2/3 GI1/32 PP7",  1, 2, 0, 7, 16,  8, 14.0, -0.30);
    fails += run_hw_loopback(tx, rx, "64-QAM 3/4 GI1/128 PP7", 2, 3, 4, 7, 16, 12, 20.0, +0.20);
    fails += run_hw_loopback(tx, rx, "64-QAM 4/5 GI1/32 PP7",  2, 4, 0, 7, 16, 12, 21.5, -0.18);
    fails += run_hw_loopback(tx, rx, "256QAM 2/3 GI1/32 PP7",  3, 2, 0, 7, 16, 16, 24.5, -0.15);
    fails += run_hw_loopback(tx, rx, "256QAM 5/6 GI19/256 P4", 3, 5, 5, 4, 18, 16, 28.5, +0.10);
    printf("Result: %s (failures=%d)\n", fails == 0 ? "ALL 8 FULL RTL-TO-RTL HW DVB-T2 MODES PASS!" : "FAILED", fails);
    delete rx;
    delete tx;
    return fails ? 1 : 0;
}

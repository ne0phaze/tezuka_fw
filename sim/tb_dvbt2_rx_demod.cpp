#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>

#include "Vdvbt2_rx_demod.h"
#include "verilated.h"
#include "dvbt2_tx.h"
#include "dvbt2_rx.h"

static void step(Vdvbt2_rx_demod *dut) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

static uint32_t g_rng = 0x13572468U;
static double rand_u01(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return ((double)(g_rng & 0xFFFFFFU) + 0.5) / 16777216.0;
}
static double rand_gauss(void) {
    double u1 = rand_u01(), u2 = rand_u01();
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

static int run_rx_demod_test(Vdvbt2_rx_demod *dut, const char *name,
                             uint8_t mod, uint8_t cod, uint8_t gi_code, uint8_t pp,
                             uint16_t l_data, uint16_t n_fec, double snr_db, double sto_samps) {
    static dvbt2_tx_t tx;
    static dvbt2_rx_t sw_rx;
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
    dvbt2_tx_init(&tx, &cfg);

    // Generate 1 full T2 frame of deterministic MPEG-TS packets
    std::vector<uint8_t> tx_ts;
    uint8_t cc = 0;
    size_t nw = 0;
    while (nw == 0) {
        uint8_t pkt[188];
        pkt[0] = 0x47; pkt[1] = 0x01; pkt[2] = 0x00; pkt[3] = (uint8_t)(0x10 | (cc++ & 0x0F));
        for (int i = 4; i < 188; i++) pkt[i] = (uint8_t)((i * 37 + cc * 13) & 0xFF);
        tx_ts.insert(tx_ts.end(), pkt, pkt + 188);
        nw = dvbt2_tx_push_ts(&tx, pkt);
    }

    // Channel: apply constant phase rotation + sample timing slope + AWGN to TX 1705 carriers -> 0xD2F2 stream
    const double carr_rms = 12000.0;
    const double rx_scale = 0.25; // ~3000 RMS (realistic AD9363A 2K FFT output level!)
    const double noise_sigma = (carr_rms * rx_scale) / sqrt(2.0 * pow(10.0, snr_db / 10.0));
    const double phi0 = 0.73; // arbitrary channel phase
    const double dphi_k = 2.0 * M_PI * sto_samps / 2048.0;

    std::vector<uint32_t> rx_words;
    size_t pos = 1 + 2048; // skip P1
    int tot_s = 8 + l_data;
    for (int s = 0; s < tot_s; s++) {
        pos++; // skip 0x54320002 hdr
        rx_words.push_back(0xD2F20000U | (s == 0 ? 0x8000U : 0U) | (uint32_t)s);
        for (int k = 0; k < 1705; k++) {
            uint32_t w = tx.dma_buf[pos++];
            double re = (double)(int16_t)(w & 0xFFFFU) * rx_scale;
            double im = (double)(int16_t)((w >> 16) & 0xFFFFU) * rx_scale;
            double ang = phi0 + dphi_k * (double)(k - 852);
            double ca = cos(ang), sa = sin(ang);
            double yr = re * ca - im * sa + rand_gauss() * noise_sigma;
            double yi = re * sa + im * ca + rand_gauss() * noise_sigma;
            int16_t ir = (int16_t)lrint(yr);
            int16_t ii = (int16_t)lrint(yi);
            rx_words.push_back(((uint32_t)(uint16_t)ii << 16) | (uint16_t)ir);
        }
    }

    // Reset & configure RTL DUT
    dut->rst_n         = 0;
    dut->enable        = 0;
    dut->cfg_plp_en    = 1;
    dut->cfg_rate      = (uint8_t)(cod + 1);
    dut->cfg_mod       = mod;
    dut->cfg_pp        = pp;
    dut->cfg_l_data    = (uint8_t)l_data;
    dut->cfg_n_fec     = (uint8_t)n_fec;
    dut->in_valid      = 0;
    dut->out_llr_ready = 1;
    dut->l1_rd_addr    = 0;
    for (int i = 0; i < 6; i++) step(dut);
    dut->rst_n  = 1;
    dut->enable = 1;

    // Stream rx_words into RTL RX Demod & collect n_fec x 16,200 6-bit LLRs
    std::vector<std::vector<int8_t>> fec_llrs;
    std::vector<int8_t> cur_llr(DVBT2_N_LDPC, 0);
    int llr_cnt = 0;
    size_t in_pos = 0;
    uint64_t cyc = 0;
    const uint64_t max_cyc = 3000000ULL;

    while ((int)fec_llrs.size() < n_fec && cyc < max_cyc) {
        if (in_pos < rx_words.size()) {
            dut->in_word  = rx_words[in_pos];
            dut->in_valid = 1;
        } else {
            dut->in_valid = 0;
        }
        dut->eval();
        int acc = (in_pos < rx_words.size() && dut->in_ready);
        step(dut);
        cyc++;
        if (acc) in_pos++;

        if (dut->out_llr_valid) {
            int idx = dut->out_llr_idx;
            int8_t v = (int8_t)dut->out_llr;
            // Sign-extend 6-bit signed LLR to int8_t (native [-31..+31] gives 4x headroom in int8 posterior!)
            if (v & 0x20) v = (int8_t)(v | 0xC0);
            if (idx >= 0 && idx < DVBT2_N_LDPC) cur_llr[idx] = v;
            llr_cnt++;
            if (dut->out_llr_last) {
                fec_llrs.push_back(cur_llr);
                std::fill(cur_llr.begin(), cur_llr.end(), 0);
                llr_cnt = 0;
            }
        }
    }

    // Read back L1 snapshot RAM & verify sw/dvbt2_rx.h decodes L1-pre & L1-post!
    std::vector<uint8_t> out_ts;
    dvbt2_rx_init(&sw_rx, [](const uint8_t pkt[188], void *u) {
        auto *v = (std::vector<uint8_t> *)u;
        v->insert(v->end(), pkt, pkt + 188);
    }, &out_ts);
    for (int sym = 0; sym < 8; sym++) {
        for (int c = 0; c < 324; c++) {
            dut->l1_rd_addr = (uint16_t)(sym * 324 + c);
            step(dut);
            uint16_t w = dut->l1_rd_data;
            int8_t re = (int8_t)(w & 0xFFU);
            int8_t im = (int8_t)((w >> 8) & 0xFFU);
            sw_rx.p2_re[sym * 1118 + c] = (float)re / 64.0f;
            sw_rx.p2_im[sym * 1118 + c] = (float)im / 64.0f;
        }
    }
    int l1_ok = dvbt2_rx_decode_l1(&sw_rx);

    // Decode RTL-generated 6-bit LLRs with LDPC + BCH + TS extractor
    int fec_ok = 0, fec_fail = 0, it_sum = 0;
    dvbt2_ldpc_h_t h_plp;
    dvbt2_ldpc_build_h(&h_plp, (uint8_t)(cod + 1));
    int k_bch = DVBT2_RATES[cod + 1].k_bch;
    for (auto &ll : fec_llrs) {
        int it = dvbt2_ldpc_decode(&h_plp, ll.data(), sw_rx.bits_buf, 15);
        if (it >= 0 && dvbt2_bch_decode(sw_rx.bits_buf, k_bch) >= 0) {
            fec_ok++;
            it_sum += it;
            dvbt2_rx_extract_ts(&sw_rx, k_bch);
        } else {
            fec_fail++;
        }
    }

    size_t rx_pkts = out_ts.size() / 188;
    size_t ts_errs = 0;
    for (size_t i = 0; i < out_ts.size() && i < tx_ts.size(); i++) {
        if (out_ts[i] != tx_ts[i]) ts_errs++;
    }
    double mse = (dut->mer_cnt > 0) ? ((double)dut->mer_err_acc / ((double)dut->mer_cnt * 16384.0)) : 1.0;
    if (mse < 1e-6) mse = 1e-6;
    double mer_db = -10.0 * log10(mse);
    double avg_it = fec_ok ? ((double)it_sum / fec_ok) : 99.0;

    int pass = (l1_ok && fec_ok == n_fec && fec_fail == 0 && ts_errs == 0 && rx_pkts >= (tx_ts.size() / 188) - 2);
    printf("  %-22s | SNR=%4.1fdB sto=%+.2f | L1=%s | MER=%4.1fdB | FEC=%2d/%2d it=%3.1f | TS=%3zu err=%zu | %s\n",
           name, snr_db, sto_samps, l1_ok ? "OK " : "BAD", mer_db, fec_ok, n_fec, avg_it, rx_pkts, ts_errs,
           pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

int main() {
    auto *dut = new Vdvbt2_rx_demod;
    printf("=== Phase 2.2 Verilator HW DVB-T2 RX Demod + Equalizer + 6-bit LLR Test ===\n");
    int fails = 0;
    fails += run_rx_demod_test(dut, "QPSK   2/3 GI1/32 PP7",  0, 2, 0, 7, 16,  4,  8.5, +0.25);
    fails += run_rx_demod_test(dut, "16-QAM 2/3 GI1/32 PP7",  1, 2, 0, 7, 16,  8, 14.0, -0.30);
    fails += run_rx_demod_test(dut, "16-QAM 3/5 GI1/8  PP2",  1, 1, 2, 2, 18,  8, 13.5, +0.18);
    fails += run_rx_demod_test(dut, "64-QAM 3/4 GI1/128 PP7", 2, 3, 4, 7, 16, 12, 20.0, +0.20);
    fails += run_rx_demod_test(dut, "256QAM 2/3 GI1/32 PP7",  3, 2, 0, 7, 16, 16, 24.5, -0.15);
    fails += run_rx_demod_test(dut, "256QAM 5/6 GI19/256 P4", 3, 5, 5, 4, 18, 16, 28.5, +0.10);
    printf("Result: %s (failures=%d)\n", fails == 0 ? "ALL 6 AWGN+STO RX DEMOD MODES PASS!" : "FAILED", fails);
    delete dut;
    return fails ? 1 : 0;
}

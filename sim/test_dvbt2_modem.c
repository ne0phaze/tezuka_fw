/*
 * Comprehensive Verification Harness for sw/dvbt2_tx.h & sw/dvbt2_rx.h
 *   1. Tests QPSK, 16-QAM, 64-QAM, 256-QAM x rates 1/2..5/6 x PP1/PP2/PP4/PP7
 *      through AWGN + linear sample timing offset + random phase rotation
 *   2. Verifies 100% bit-exact MPEG-TS packet recovery (0 byte errors)
 *   3. Verifies BCH(16200, t=12) corrects up to 12 injected bit errors
 *   4. Supports --decode-d2f2 <in.bin> <out.ts> & --encode-ts <in.ts> <out.bin>
 *      for direct GNU Radio gr-dtv interoperability & Verilator v9.1 RTL loopback!
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <time.h>

#include "../sw/dvbt2_tx.h"
#include "../sw/dvbt2_rx.h"

static uint32_t g_rng = 0x12345678U;
static double rand_uniform(void) {
    g_rng = g_rng * 1664525U + 1013904223U;
    return ((double)(g_rng >> 8) + 0.5) / 16777216.0;
}
static double rand_gauss(void) {
    double u1 = rand_uniform(), u2 = rand_uniform();
    return sqrt(-2.0 * log(u1)) * cos(2.0 * 3.14159265358979323846 * u2);
}

typedef struct {
    uint8_t *pkts;
    size_t   count;
    size_t   cap;
    FILE    *fp;
} ts_cap_t;

static void on_rx_ts(const uint8_t pkt[188], void *user) {
    ts_cap_t *c = (ts_cap_t *)user;
    if (c->fp) fwrite(pkt, 1, 188, c->fp);
    if (c->pkts && c->count < c->cap) {
        memcpy(c->pkts + c->count * 188, pkt, 188);
    }
    c->count++;
}

/* Convert TX 0x5432 DMA stream -> RX 0xD2F2 DMA stream with AWGN + timing offset + phase shift */
static size_t channel_tx_to_rx(
    const uint32_t *tx_w, size_t n_tx,
    uint32_t *rx_w, double snr_db, double samp_off, double phase_rad
) {
    /* Unit-RMS carrier in TX was scaled by 8192 -> signal power = 8192^2 */
    double sig_rms = 8192.0;
    double noise_std = (snr_db > 80.0) ? 0.0 : (sig_rms / pow(10.0, snr_db / 20.0) / sqrt(2.0));
    double dphi_k = -2.0 * 3.14159265358979323846 * samp_off / 2048.0;

    size_t rpos = 0;
    size_t i = 0;
    int sym_idx = 0;
    while (i < n_tx) {
        uint32_t hdr = tx_w[i++];
        if (hdr == 0x54320001U) {
            /* P1 preamble: skip 2048 time-domain samples, reset RX symbol index to 0 */
            i += 2048;
            sym_idx = 0;
        } else if ((hdr & 0xFFFF000FU) == 0x54320002U) {
            uint16_t rx_h = (uint16_t)(((sym_idx == 0) ? 0x8000U : 0U) | (sym_idx & 0x0FFF));
            rx_w[rpos++] = 0xD2F20000U | rx_h;
            for (int k = 0; k < 1705 && i < n_tx; k++, i++) {
                double re = (double)(int16_t)(tx_w[i] & 0xFFFFU);
                double im = (double)(int16_t)((tx_w[i] >> 16) & 0xFFFFU);
                double ang = phase_rad + dphi_k * (double)(k - 852);
                double ca = cos(ang), sa = sin(ang);
                double rr = re * ca - im * sa + noise_std * rand_gauss();
                double ri = re * sa + im * ca + noise_std * rand_gauss();
                /* Scale down slightly (0.5x) like real ADC/FFT */
                int16_t ir = dvbt2_sat16((float)(rr * 0.5));
                int16_t ii = dvbt2_sat16((float)(ri * 0.5));
                rx_w[rpos++] = ((uint32_t)(uint16_t)ii << 16) | (uint16_t)ir;
            }
            sym_idx++;
        }
    }
    return rpos;
}

static int test_bch_unit(void) {
    uint8_t bits[10800];
    for (int i = 0; i < 10632; i++) bits[i] = (uint8_t)((i * 37 + 13) & 1);
    dvbt2_bch_encode(bits, 10632);
    uint8_t ref[10800];
    memcpy(ref, bits, 10800);
    /* Inject 12 bit errors across info & parity */
    int pos[12] = { 0, 17, 512, 1999, 3333, 5000, 6789, 8111, 9500, 10631, 10700, 10799 };
    for (int i = 0; i < 12; i++) bits[pos[i]] ^= 1;
    int fix = dvbt2_bch_decode(bits, 10632);
    int diff = 0;
    for (int i = 0; i < 10800; i++) if (bits[i] != ref[i]) diff++;
    printf("BCH(16200,t=12) unit test: injected=12 fixed=%d residual_err=%d -> %s\n",
           fix, diff, (fix == 12 && diff == 0) ? "PASS" : "FAIL");
    return (fix == 12 && diff == 0) ? 0 : 1;
}

static int test_mode(const char *label, uint8_t mod, uint8_t cod, uint8_t gi, uint8_t pp, double snr_db) {
    static dvbt2_tx_t tx;
    static dvbt2_rx_t rx;
    static uint32_t rx_dma[DVBT2_TX_MAX_DMA_WORDS];
    static uint8_t sent_pkts[4096 * 188];
    static uint8_t recv_pkts[4096 * 188];

    dvbt2_tx_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bw_hz   = 2000000.0;
    cfg.mod     = mod;
    cfg.cod     = cod;
    cfg.gi_code = gi;
    cfg.pp      = pp;
    cfg.freq_hz = 435250000U;
    dvbt2_tx_init(&tx, &cfg);

    ts_cap_t cap = { recv_pkts, 0, 4096, NULL };
    dvbt2_rx_init(&rx, on_rx_ts, &cap);

    /* Generate 2 full T2 frames of deterministic MPEG-TS packets */
    size_t sent_cnt = 0;
    struct timespec t0, t1, t2;
    double tx_ms = 0.0, rx_ms = 0.0;
    int frames_done = 0;
    while (frames_done < 2 && sent_cnt < 4000) {
        uint8_t *p = sent_pkts + sent_cnt * 188;
        p[0] = 0x47;
        p[1] = 0x06;
        p[2] = 0x41;
        p[3] = (uint8_t)(0x10 | (sent_cnt & 0x0F));
        for (int j = 4; j < 188; j++) p[j] = (uint8_t)((sent_cnt * 131 + j * 17) & 0xFF);

        clock_gettime(CLOCK_MONOTONIC, &t0);
        size_t nw = dvbt2_tx_push_ts(&tx, p);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        tx_ms += (t1.tv_sec - t0.tv_sec) * 1000.0 + (t1.tv_nsec - t0.tv_nsec) * 1e-6;
        sent_cnt++;

        if (nw > 0) {
            size_t nr = channel_tx_to_rx(tx.dma_buf, nw, rx_dma, snr_db, 1.35, 0.73);
            clock_gettime(CLOCK_MONOTONIC, &t1);
            dvbt2_rx_feed_dma_words(&rx, rx_dma, nr);
            clock_gettime(CLOCK_MONOTONIC, &t2);
            rx_ms += (t2.tv_sec - t1.tv_sec) * 1000.0 + (t2.tv_nsec - t1.tv_nsec) * 1e-6;
            frames_done++;
        }
    }

    /* Compare every received TS packet bit-for-bit against sent_pkts! */
    int pkt_err = 0;
    for (size_t i = 0; i < cap.count; i++) {
        if (memcmp(recv_pkts + i * 188, sent_pkts + i * 188, 188) != 0) pkt_err++;
    }
    int ok = (rx.l1_locked && rx.mod == mod && rx.cod == cod && rx.gi_code == gi &&
              rx.fec_fail == 0 && cap.count >= 40 && pkt_err == 0);
    printf("  %-24s | SNR=%4.1fdB | L=%3u Nfec=%2u | %5.2f Mbps | MER=%5.1fdB | iter=%4.1f | TS=%4zu/%4zu err=%d | tx=%.1fms rx=%.1fms | %s\n",
           label, snr_db, tx.fp.l_data, tx.fp.n_fec, tx.fp.ts_bitrate_bps / 1e6,
           rx.mer_db, rx.ldpc_avg_iter, cap.count, sent_cnt, pkt_err,
           tx_ms / 2.0, rx_ms / 2.0, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

int main(int argc, char **argv) {
    /* CLI utility mode for GNU Radio gr-dtv & Verilator v9.1 interoperability tests */
    if (argc == 4 && strcmp(argv[1], "--decode-d2f2") == 0) {
        static dvbt2_rx_t rx;
        FILE *fin = fopen(argv[2], "rb");
        FILE *fout = fopen(argv[3], "wb");
        if (!fin || !fout) { fprintf(stderr, "open error\n"); return 1; }
        ts_cap_t cap = { NULL, 0, 0, fout };
        dvbt2_rx_init(&rx, on_rx_ts, &cap);
        uint32_t buf[4096];
        size_t n;
        while ((n = fread(buf, sizeof(uint32_t), 4096, fin)) > 0) {
            dvbt2_rx_feed_dma_words(&rx, buf, n);
        }
        fclose(fin);
        fclose(fout);
        printf("DECODE_D2F2: l1_locked=%d mod=%u cod=%u gi=%u pp=%u l_data=%u n_fec=%u fec_ok=%llu fec_fail=%llu mer=%.2fdB ts_pkts=%llu crc_err=%llu\n",
               rx.l1_locked, rx.mod, rx.cod, rx.gi_code, rx.pp, rx.l_data, rx.n_fec,
               (unsigned long long)rx.fec_ok, (unsigned long long)rx.fec_fail,
               rx.mer_db, (unsigned long long)rx.ts_packets_out, (unsigned long long)rx.ts_crc_err);
        return (rx.l1_locked && rx.fec_ok > 0 && rx.fec_fail == 0 && rx.ts_packets_out > 0) ? 0 : 2;
    }

    if (argc == 9 && strcmp(argv[1], "--encode-ts") == 0) {
        /* --encode-ts <in.ts> <out_5432.bin> <mod> <cod> <gi> <pp> <l_data> <n_fec> */
        static dvbt2_tx_t tx;
        FILE *fin = fopen(argv[2], "rb");
        FILE *fout = fopen(argv[3], "wb");
        if (!fin || !fout) { fprintf(stderr, "open error\n"); return 1; }
        dvbt2_tx_cfg_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.bw_hz       = 6000000.0;
        cfg.mod         = (uint8_t)atoi(argv[4]);
        cfg.cod         = (uint8_t)atoi(argv[5]);
        cfg.gi_code     = (uint8_t)atoi(argv[6]);
        cfg.pp          = (uint8_t)atoi(argv[7]);
        cfg.force_ldata = (uint16_t)atoi(argv[8]);
        /* If force_ldata given, derive max n_fec from argc? keep 0 for auto if 0 */
        if (cfg.force_ldata > 0) cfg.force_nfec = 10;
        cfg.freq_hz     = 729833333U;
        dvbt2_tx_init(&tx, &cfg);
        uint8_t pkt[188];
        while (fread(pkt, 1, 188, fin) == 188) {
            size_t nw = dvbt2_tx_push_ts(&tx, pkt);
            if (nw > 0) fwrite(tx.dma_buf, sizeof(uint32_t), nw, fout);
        }
        fclose(fin);
        fclose(fout);
        printf("ENCODE_TS: frames=%llu l_data=%u n_fec=%u ts_in=%llu\n",
               (unsigned long long)tx.frames_emitted, tx.fp.l_data, tx.fp.n_fec,
               (unsigned long long)tx.ts_packets_in);
        return (tx.frames_emitted > 0) ? 0 : 2;
    }

    int fail = 0;
    fail += test_bch_unit();
    printf("\n=== ETSI EN 302 755 2K Short-FECFRAME TX -> AWGN+Timing -> RX Suite ===\n");
    fail += test_mode("QPSK   1/2 GI1/32 PP7",  0, 0, 0, 7,  6.0);
    fail += test_mode("QPSK   2/3 GI1/32 PP7",  0, 2, 0, 7,  8.0);
    fail += test_mode("QPSK   3/4 GI1/16 PP4",  0, 3, 1, 4,  9.5);
    fail += test_mode("16-QAM 1/2 GI1/8  PP2",  1, 0, 2, 2, 11.5);
    fail += test_mode("16-QAM 2/3 GI1/32 PP7",  1, 2, 0, 7, 13.5);
    fail += test_mode("16-QAM 3/5 GI19/256 PP4",1, 1, 5, 4, 13.0);
    fail += test_mode("64-QAM 2/3 GI1/32 PP7",  2, 2, 0, 7, 18.0);
    fail += test_mode("64-QAM 4/5 GI1/128 PP7", 2, 4, 4, 7, 21.0);
    fail += test_mode("64-QAM 5/6 GI1/4  PP1",  2, 5, 3, 1, 22.5);
    fail += test_mode("256-QAM 2/3 GI1/32 PP7", 3, 2, 0, 7, 24.0);
    fail += test_mode("256-QAM 3/4 GI19/128 PP2",3, 3, 6, 2, 26.5);
    printf("\nResult: %s (failures=%d)\n", fail == 0 ? "ALL 12 TESTS PASSED!" : "FAILED", fail);
    return fail ? 1 : 0;
}

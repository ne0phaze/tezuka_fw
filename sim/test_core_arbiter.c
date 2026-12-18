// Offline Unit Test for Cognitive RX Signal-Classifier & Auto-Core Arbiter
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../sw/dvbt_core_arbiter.h"

static uint32_t g_rng = 0xCAFEBABEU;
static double randu(void) {
    g_rng = g_rng * 1664525U + 1013904223U;
    return (double)(g_rng >> 8) / 16777216.0;
}
static double randn(void) {
    double u1 = randu() + 1e-9, u2 = randu();
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}
static int16_t clamp16(double x) {
    if (x > 32767.0) return 32767;
    if (x < -32768.0) return -32768;
    return (int16_t)llround(x);
}

int main(void) {
    const double fs = 6857143.0;
    int fails = 0;

    // 1. Live Repeater DVB-T Capture (captures/repeater_6m_qpsk.cs16, optional local fixture)
    {
        FILE* f = fopen("captures/repeater_6m_qpsk.cs16", "rb");
        if (!f) {
            printf("[1. Live DVB-T ] SKIP (optional captures/repeater_6m_qpsk.cs16 not present)\n");
        } else {
            size_t n = 40000;
            int16_t* iq = (int16_t*)malloc(n * 4);
            size_t got = fread(iq, 4, n, f);
            fclose(f);
            ArbiterMetrics m;
            arbiter_classify_iq(iq, got, fs, &m);
            free(iq);
            printf("[1. Live DVB-T ] class=%-7s conf=%.2f kurt=%.2f CP=%.2f P1=%.2f AM=%.2f FM=%.2f | %s\n",
                   arbiter_class_name(m.sig_class), m.confidence, m.kurtosis,
                   m.ofdm_cp_score, m.t2_p1_score, m.am_hsync_score, m.fm_hsync_score, m.reason);
            if (m.sig_class != ARB_SIG_DVBT) fails++;
        }
    }

    // 2. Synthetic ETSI EN 302 755 DVB-T2 (P1 C-A-B + OFDM)
    {
        size_t n = 12000;
        int16_t* iq = (int16_t*)calloc(n * 2, sizeof(int16_t));
        // Random OFDM-like A[0..1023]
        double ar[1024], aq[1024];
        for (int k = 0; k < 1024; ++k) { ar[k] = randn() * 4000.0; aq[k] = randn() * 4000.0; }
        size_t off = 1500;
        for (int k = 0; k < 542; ++k) {
            double ang = 2.0 * M_PI * k / 1024.0;
            double cs = cos(ang), sn = sin(ang);
            iq[2*(off+k)]   = clamp16(ar[k]*cs - aq[k]*sn);
            iq[2*(off+k)+1] = clamp16(ar[k]*sn + aq[k]*cs);
        }
        for (int k = 0; k < 1024; ++k) {
            iq[2*(off+542+k)]   = clamp16(ar[k]);
            iq[2*(off+542+k)+1] = clamp16(aq[k]);
        }
        for (int k = 0; k < 482; ++k) {
            double ang = 2.0 * M_PI * k / 1024.0;
            double cs = cos(ang), sn = sin(ang);
            iq[2*(off+1566+k)]   = clamp16(ar[542+k]*cs - aq[542+k]*sn);
            iq[2*(off+1566+k)+1] = clamp16(ar[542+k]*sn + aq[542+k]*cs);
        }
        for (size_t i = off + 2048; i < n; ++i) {
            iq[2*i] = clamp16(randn() * 4000.0); iq[2*i+1] = clamp16(randn() * 4000.0);
        }
        ArbiterMetrics m;
        arbiter_classify_iq(iq, n, fs, &m);
        free(iq);
        printf("[2. DVB-T2 P1  ] class=%-7s conf=%.2f kurt=%.2f CP=%.2f P1=%.2f AM=%.2f FM=%.2f | %s\n",
               arbiter_class_name(m.sig_class), m.confidence, m.kurtosis,
               m.ofdm_cp_score, m.t2_p1_score, m.am_hsync_score, m.fm_hsync_score, m.reason);
        if (m.sig_class != ARB_SIG_DVBT2) fails++;
    }

    // 3. Synthetic Analog NTSC AM-VSB (15.734 kHz HSYNC tips + active video bars)
    {
        size_t n = 16000;
        int16_t* iq = (int16_t*)malloc(n * 4);
        double line_samp = fs / 15734.264;
        for (size_t i = 0; i < n; ++i) {
            double u = fmod((double)i, line_samp) / line_samp;
            double amp = (u < 0.074) ? 12000.0 : (u < 0.17) ? 9000.0 : (3000.0 + 4500.0 * floor(u * 7.0) / 7.0);
            double ph = 2.0 * M_PI * (1500000.0 / fs) * (double)i;
            iq[2*i]   = clamp16(amp * cos(ph) + randn() * 150.0);
            iq[2*i+1] = clamp16(amp * sin(ph) + randn() * 150.0);
        }
        ArbiterMetrics m;
        arbiter_classify_iq(iq, n, fs, &m);
        free(iq);
        printf("[3. NTSC AM-VSB] class=%-7s conf=%.2f kurt=%.2f CP=%.2f P1=%.2f AM=%.2f FM=%.2f | %s\n",
               arbiter_class_name(m.sig_class), m.confidence, m.kurtosis,
               m.ofdm_cp_score, m.t2_p1_score, m.am_hsync_score, m.fm_hsync_score, m.reason);
        if (m.sig_class != ARB_SIG_NTSC_AM) fails++;
    }

    // 4. Synthetic Analog NTSC FM-ATV (constant envelope, 15.734 kHz FM frequency deviation)
    {
        size_t n = 16000;
        int16_t* iq = (int16_t*)malloc(n * 4);
        double line_samp = fs / 15734.264;
        double ph = 0.0;
        for (size_t i = 0; i < n; ++i) {
            double u = fmod((double)i, line_samp) / line_samp;
            double video = (u < 0.074) ? -1.0 : (u < 0.17) ? -0.4 : (0.1 + 0.8 * floor(u * 7.0) / 7.0);
            ph += 2.0 * M_PI * (video * 1200000.0 / fs);
            iq[2*i]   = clamp16(10000.0 * cos(ph) + randn() * 150.0);
            iq[2*i+1] = clamp16(10000.0 * sin(ph) + randn() * 150.0);
        }
        ArbiterMetrics m;
        arbiter_classify_iq(iq, n, fs, &m);
        free(iq);
        printf("[4. NTSC FM-ATV] class=%-7s conf=%.2f kurt=%.2f CP=%.2f P1=%.2f AM=%.2f FM=%.2f | %s\n",
               arbiter_class_name(m.sig_class), m.confidence, m.kurtosis,
               m.ofdm_cp_score, m.t2_p1_score, m.am_hsync_score, m.fm_hsync_score, m.reason);
        if (m.sig_class != ARB_SIG_NTSC_FM) fails++;
    }

    // 5. Synthetic DVB-S/S2 QPSK (4 samples/sym RRC-filtered single-carrier)
    {
        size_t n = 16000;
        int16_t* iq = (int16_t*)malloc(n * 4);
        double sr[4096], sq[4096];
        for (int k = 0; k < 4096; ++k) {
            sr[k] = (randu() < 0.5) ? 8000.0 : -8000.0;
            sq[k] = (randu() < 0.5) ? 8000.0 : -8000.0;
        }
        // Simple raised-cosine pulse shaping (4 sps)
        for (size_t i = 0; i < n; ++i) {
            int s0 = (int)(i / 4), ph = (int)(i % 4);
            double w = 0.5 - 0.5 * cos(M_PI * (double)ph / 4.0);
            double r = sr[s0] * (1.0 - 0.35 * w) + sr[(s0 + 1) & 4095] * (0.35 * w);
            double q = sq[s0] * (1.0 - 0.35 * w) + sq[(s0 + 1) & 4095] * (0.35 * w);
            iq[2*i]   = clamp16(r + randn() * 250.0);
            iq[2*i+1] = clamp16(q + randn() * 250.0);
        }
        ArbiterMetrics m;
        arbiter_classify_iq(iq, n, fs, &m);
        free(iq);
        printf("[5. DVB-S/S2   ] class=%-7s conf=%.2f kurt=%.2f CP=%.2f P1=%.2f AM=%.2f FM=%.2f | %s\n",
               arbiter_class_name(m.sig_class), m.confidence, m.kurtosis,
               m.ofdm_cp_score, m.t2_p1_score, m.am_hsync_score, m.fm_hsync_score, m.reason);
        if (m.sig_class != ARB_SIG_DVBS) fails++;

        // Verify Anti-Ping-Pong Arbiter Policy (3 hits, TX-on-air guard, 30s cooldown)
        CoreArbiterState arb;
        arbiter_init(&arb);
        arb.auto_swap = 1;
        char target[48] = "";
        int r1 = arbiter_evaluate(&arb, &m, "tezuka_dvbt", 0, 1000, target, sizeof(target));
        int r2 = arbiter_evaluate(&arb, &m, "tezuka_dvbt", 0, 1001, target, sizeof(target));
        int r3_tx = arbiter_evaluate(&arb, &m, "tezuka_dvbt", 1, 1002, target, sizeof(target)); // blocked by TX ON AIR!
        int r3_ok = arbiter_evaluate(&arb, &m, "tezuka_dvbt", 0, 1003, target, sizeof(target)); // fires!
        int r_cd  = arbiter_evaluate(&arb, &m, "tezuka_dvbt", 0, 1010, target, sizeof(target)); // blocked by cooldown!
        printf("[Arbiter Policy] h1=%d h2=%d tx_guard=%d swap_ok=%d(->%s) cooldown=%d\n",
               r1, r2, r3_tx, r3_ok, target, r_cd);
        if (r1 != 0 || r2 != 0 || r3_tx != 0 || r3_ok != 1 || strcmp(target, "tezuka_stock") != 0 || r_cd != 0)
            fails++;
    }

    // 6. Pure AWGN Noise
    {
        size_t n = 16000;
        int16_t* iq = (int16_t*)malloc(n * 4);
        for (size_t i = 0; i < n; ++i) {
            iq[2*i] = clamp16(randn() * 800.0);
            iq[2*i+1] = clamp16(randn() * 800.0);
        }
        ArbiterMetrics m;
        arbiter_classify_iq(iq, n, fs, &m);
        free(iq);
        printf("[6. AWGN Noise ] class=%-7s conf=%.2f kurt=%.2f CP=%.2f P1=%.2f AM=%.2f FM=%.2f | %s\n",
               arbiter_class_name(m.sig_class), m.confidence, m.kurtosis,
               m.ofdm_cp_score, m.t2_p1_score, m.am_hsync_score, m.fm_hsync_score, m.reason);
        if (m.sig_class != ARB_SIG_NOISE) fails++;
    }

    if (fails == 0) {
        printf("ALL 6 COGNITIVE RX SIGNAL-CLASSIFIER & ARBITER TESTS PASSED!\n");
        return 0;
    }
    fprintf(stderr, "FAILED (%d failures)\n", fails);
    return 1;
}

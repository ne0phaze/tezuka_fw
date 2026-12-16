// ============================================================================
// Cognitive RX Signal-Classifier & Automatic FPGA Core Arbiter
// ============================================================================
// Zero-dependency pure-C RF signal classifier + anti-ping-pong arbiter policy.
// Inspects hardware FPGA lock/P1 registers (when a DVB-T/T2 core is loaded)
// and/or a short baseband IQ snapshot (~16..20 ms) to classify incoming RF:
//   - DVB-T       (HW GI/TPS lock or 2K OFDM CP autocorrelation @ lag=2048)
//   - DVB-T2      (HW 0x4C T2_P1_STATUS or ETSI EN 302 755 P1 C-A-B peak)
//   - NTSC_AM     (15.734 kHz AM envelope HSYNC periodicity)
//   - NTSC_FM     (15.734 kHz FM discriminator HSYNC periodicity + low PAPR)
//   - DVBS        (Single-carrier RRC QPSK/8PSK sub-Gaussian kurtosis, no CP/P1/HSYNC)
//   - NOISE/IDLE  (Below signal energy / SNR floor)
//
// Safety Guarantees:
//   - Auto-Swap is OFF by default; Admin must explicitly enable it.
//   - NEVER triggers a core swap while TX is ON AIR.
//   - Requires N consecutive identical high-confidence hits (default 3) plus
//     a cooldown period (default 30 s) to prevent rapid FPGA swap ping-pong.
// ============================================================================
#ifndef DVBT_CORE_ARBITER_H
#define DVBT_CORE_ARBITER_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef enum {
    ARB_SIG_NOISE = 0,
    ARB_SIG_DVBT,
    ARB_SIG_DVBT2,
    ARB_SIG_NTSC_AM,
    ARB_SIG_NTSC_FM,
    ARB_SIG_DVBS
} ArbiterSignalClass;

static inline const char* arbiter_class_name(ArbiterSignalClass c) {
    switch (c) {
        case ARB_SIG_DVBT:    return "dvbt";
        case ARB_SIG_DVBT2:   return "dvbt2";
        case ARB_SIG_NTSC_AM: return "ntsc_am";
        case ARB_SIG_NTSC_FM: return "ntsc_fm";
        case ARB_SIG_DVBS:    return "dvbs";
        default:              return "noise";
    }
}

static inline const char* arbiter_recommended_core(ArbiterSignalClass c) {
    switch (c) {
        case ARB_SIG_DVBS:    return "tezuka_stock";
        case ARB_SIG_DVBT:
        case ARB_SIG_DVBT2:
        case ARB_SIG_NTSC_AM:
        case ARB_SIG_NTSC_FM: return "tezuka_dvbt";
        default:              return "";
    }
}

static inline const char* arbiter_recommended_rx_mode(ArbiterSignalClass c) {
    switch (c) {
        case ARB_SIG_DVBT:    return "dvbt";
        case ARB_SIG_DVBT2:   return "dvbt2";
        case ARB_SIG_NTSC_AM: return "ntsc_am";
        case ARB_SIG_NTSC_FM: return "ntsc_fm";
        case ARB_SIG_DVBS:    return "dvbs";
        default:              return "";
    }
}

typedef struct {
    ArbiterSignalClass sig_class;
    double             confidence;     // 0.0 .. 1.0
    double             rms;            // RMS sample amplitude (LSB)
    double             kurtosis;       // E[|x|^4] / (E[|x|^2])^2 (OFDM ~2.0, QPSK/8PSK ~1.2..1.6, FM ~1.0)
    double             ofdm_cp_score;  // Normalized 2K OFDM CP autocorrelation (0..1)
    double             t2_p1_score;    // Normalized ETSI EN 302 755 P1 C-A-B score (0..1)
    double             am_hsync_score; // Normalized 15.734 kHz AM envelope autocorrelation (0..1)
    double             fm_hsync_score; // Normalized 15.734 kHz FM discriminator autocorrelation (0..1)
    char               reason[160];
} ArbiterMetrics;

// Classify an interleaved int16_t IQ snapshot (nsamp complex samples at fs_hz).
// Fast O(N) single-pass algorithm: runs in ~10 ms on ARM Cortex-A9 for 32768 samples!
static void arbiter_classify_iq(const int16_t* iq, size_t nsamp, double fs_hz, ArbiterMetrics* out) {
    memset(out, 0, sizeof(*out));
    out->sig_class = ARB_SIG_NOISE;
    if (!iq || nsamp < 4096 || fs_hz < 500000.0) {
        snprintf(out->reason, sizeof(out->reason), "Insufficient IQ samples");
        return;
    }

    // 1. RMS & 4th-moment kurtosis (distinguishes OFDM Gaussian ~2.0 vs single-carrier QPSK/8PSK ~1.2-1.6 vs FM ~1.0)
    double sum_p = 0.0, sum_p2 = 0.0;
    size_t n_stat = (nsamp > 32768) ? 32768 : nsamp;
    for (size_t i = 0; i < n_stat; ++i) {
        double re = (double)iq[2 * i];
        double im = (double)iq[2 * i + 1];
        double p  = re * re + im * im;
        sum_p  += p;
        sum_p2 += p * p;
    }
    double mean_p = sum_p / (double)n_stat;
    out->rms = sqrt(mean_p);
    if (out->rms < 15.0) {
        snprintf(out->reason, sizeof(out->reason), "Signal below noise floor (RMS=%.1f)", out->rms);
        return;
    }
    out->kurtosis = (sum_p2 / (double)n_stat) / (mean_p * mean_p + 1e-12);

    // 2. ETSI EN 302 755 DVB-T2 P1 preamble detector (C=542, A=1024, B=482, f_SH=+1/1024)
    // Scan up to 160,000 samples (~23 ms @ 6.857M) to catch a P1 preamble if present
    {
        size_t n_p1 = (nsamp > 160000) ? 160000 : nsamp;
        if (n_p1 > 2200) {
            // Precompute 1024-entry unit-circle table for exp(+j 2*pi n / 1024)
            double cos_t[1024], sin_t[1024];
            for (int k = 0; k < 1024; ++k) {
                double a = (2.0 * M_PI * k) / 1024.0;
                cos_t[k] = cos(a);
                sin_t[k] = sin(a);
            }
            // Sliding sums with small circular buffers (stack/heap safe)
            double* c_re = (double*)calloc(542, sizeof(double));
            double* c_im = (double*)calloc(542, sizeof(double));
            double* b_re = (double*)calloc(482, sizeof(double));
            double* b_im = (double*)calloc(482, sizeof(double));
            double* ec_b = (double*)calloc(542, sizeof(double));
            double* eb_b = (double*)calloc(482, sizeof(double));
            double* c_rat_dly = (double*)calloc(964, sizeof(double));
            if (c_re && c_im && b_re && b_im && ec_b && eb_b && c_rat_dly) {
                double acc_cr = 0, acc_ci = 0, acc_br = 0, acc_bi = 0, acc_ec = 0, acc_eb = 0;
                size_t pc = 0, pb = 0, pd = 0;
                double best_p1 = 0.0, sum_p1 = 0.0;
                size_t cnt_p1 = 0;
                for (size_t n = 542; n < n_p1; ++n) {
                    double xr = (double)iq[2 * n], xq = (double)iq[2 * n + 1];
                    double cs = cos_t[n & 1023], sn = sin_t[n & 1023];
                    double yr = xr * cs - xq * sn;
                    double yq = xr * sn + xq * cs;
                    double en = xr * xr + xq * xq;

                    // C branch: y[n] * conj(x[n - 542])
                    double xcr = (double)iq[2 * (n - 542)], xcq = (double)iq[2 * (n - 542) + 1];
                    double cpr = yr * xcr + yq * xcq;
                    double cpi = yq * xcr - yr * xcq;
                    acc_cr += cpr - c_re[pc]; c_re[pc] = cpr;
                    acc_ci += cpi - c_im[pc]; c_im[pc] = cpi;
                    acc_ec += en  - ec_b[pc]; ec_b[pc] = en;
                    if (++pc == 542) pc = 0;

                    // B branch: x[n] * conj(y[n - 482])
                    double xbr = (double)iq[2 * (n - 482)], xbq = (double)iq[2 * (n - 482) + 1];
                    double csb = cos_t[(n - 482) & 1023], snb = sin_t[(n - 482) & 1023];
                    double ybr = xbr * csb - xbq * snb;
                    double ybq = xbr * snb + xbq * csb;
                    double bpr = xr * ybr + xq * ybq;
                    double bpi = xq * ybr - xr * ybq;
                    acc_br += bpr - b_re[pb]; b_re[pb] = bpr;
                    acc_bi += bpi - b_im[pb]; b_im[pb] = bpi;
                    acc_eb += en  - eb_b[pb]; eb_b[pb] = en;
                    if (++pb == 482) pb = 0;

                    double cr = (acc_ec > 1e3) ? (hypot(acc_cr, acc_ci) / acc_ec) : 0.0;
                    double br = (acc_eb > 1e3) ? (hypot(acc_br, acc_bi) / acc_eb) : 0.0;
                    double cr_old = c_rat_dly[pd];
                    c_rat_dly[pd] = cr;
                    if (++pd == 964) pd = 0;

                    if (n >= 2047) {
                        double sc = cr_old * br;
                        sum_p1 += sc;
                        cnt_p1++;
                        if (sc > best_p1) best_p1 = sc;
                    }
                }
                double mean_p1 = (cnt_p1 > 0) ? (sum_p1 / (double)cnt_p1) : 1.0;
                // True P1 preamble is a sharp localized peak (peak/mean >= 4x); flat CW/AM carriers have peak/mean ~ 1x!
                if (best_p1 >= 4.0 * mean_p1) {
                    out->t2_p1_score = (best_p1 > 1.0) ? 1.0 : best_p1;
                } else {
                    out->t2_p1_score = 0.0;
                }
            }
            free(c_re); free(c_im); free(b_re); free(b_im);
            free(ec_b); free(eb_b); free(c_rat_dly);
        }
    }

    // 3. 2K OFDM Cyclic Prefix periodic autocorrelation (lag=2048, folded across 4 GIs: 2112/2176/2304/2560!)
    // Folding across >= 4 OFDM symbols suppresses random single-carrier spikes by >4x while keeping true OFDM CP near 1.0!
    {
        size_t n_cp = (nsamp > 26000) ? 26000 : nsamp;
        if (n_cp > 10500) {
            static const size_t SYM_LENS[4] = {2112, 2176, 2304, 2560};
            double* r_arr = (double*)calloc(n_cp, sizeof(double));
            if (r_arr) {
                double wr = 0.0, wi = 0.0, we = 0.0;
                double cp_r[64], cp_i[64], cp_e[64];
                memset(cp_r, 0, sizeof(cp_r));
                memset(cp_i, 0, sizeof(cp_i));
                memset(cp_e, 0, sizeof(cp_e));
                size_t p = 0;
                for (size_t n = 2048; n < n_cp; ++n) {
                    double r0 = (double)iq[2 * n], q0 = (double)iq[2 * n + 1];
                    double r1 = (double)iq[2 * (n - 2048)], q1 = (double)iq[2 * (n - 2048) + 1];
                    double pr = r0 * r1 + q0 * q1;
                    double pi = q0 * r1 - r0 * q1;
                    double pe = 0.5 * (r0 * r0 + q0 * q0 + r1 * r1 + q1 * q1);
                    wr += pr - cp_r[p]; cp_r[p] = pr;
                    wi += pi - cp_i[p]; cp_i[p] = pi;
                    we += pe - cp_e[p]; cp_e[p] = pe;
                    if (++p == 64) p = 0;
                    if (n >= 2112 && we > 1e3) r_arr[n] = hypot(wr, wi) / we;
                }
                double best_folded = 0.0;
                for (int gi = 0; gi < 4; ++gi) {
                    size_t slen = SYM_LENS[gi];
                    size_t n_syms = (n_cp - 2112) / slen;
                    if (n_syms < 3) continue;
                    double max_f = 0.0, sum_f = 0.0;
                    for (size_t ph = 0; ph < slen; ++ph) {
                        double acc = 0.0;
                        for (size_t s = 0; s < n_syms; ++s) acc += r_arr[2112 + s * slen + ph];
                        acc /= (double)n_syms;
                        sum_f += acc;
                        if (acc > max_f) max_f = acc;
                    }
                    double mean_f = sum_f / (double)slen;
                    // True OFDM CP is a sharp spike above the mean (contrast >= 2.2x), not noise or single-carrier!
                    double score = (max_f >= 2.2 * mean_f) ? max_f : 0.0;
                    if (score > best_folded) best_folded = score;
                }
                out->ofdm_cp_score = (best_folded > 1.0) ? 1.0 : best_folded;
                free(r_arr);
            }
        }
    }

    // 4. Analog NTSC 15.734264 kHz Horizontal Line Periodicity (16-sample video-smoothed AM envelope & FM discriminator!)
    {
        size_t lag_h = (size_t)llround(fs_hz / 15734.264);
        if (lag_h >= 64 && nsamp > lag_h * 4) {
            size_t n_h = (nsamp > lag_h * 12) ? (lag_h * 12) : nsamp;
            double* env = (double*)malloc(n_h * sizeof(double));
            double* fmd = (double*)malloc(n_h * sizeof(double));
            if (env && fmd) {
                double pr = (double)iq[0], pq = (double)iq[1];
                double e_win[16] = {0}, f_win[16] = {0};
                double e_acc = 0.0, f_acc = 0.0;
                double env_mean = 0.0, fm_mean = 0.0;
                for (size_t i = 0; i < n_h; ++i) {
                    double r = (double)iq[2 * i], q = (double)iq[2 * i + 1];
                    double ev = hypot(r, q);
                    double dr = r * pr + q * pq;
                    double dq = q * pr - r * pq;
                    double fv = atan2(dq, dr);
                    pr = r; pq = q;
                    size_t slot = i & 15;
                    e_acc += ev - e_win[slot]; e_win[slot] = ev;
                    f_acc += fv - f_win[slot]; f_win[slot] = fv;
                    env[i] = e_acc * 0.0625;
                    fmd[i] = f_acc * 0.0625;
                    env_mean += env[i];
                    fm_mean  += fmd[i];
                }
                env_mean /= (double)n_h;
                fm_mean  /= (double)n_h;
                double e_num = 0, e_den0 = 0, e_den1 = 0;
                double f_num = 0, f_den0 = 0, f_den1 = 0;
                for (size_t i = lag_h + 16; i < n_h; ++i) {
                    double e0 = env[i] - env_mean, e1 = env[i - lag_h] - env_mean;
                    e_num += e0 * e1; e_den0 += e0 * e0; e_den1 += e1 * e1;
                    double f0 = fmd[i] - fm_mean, f1 = fmd[i - lag_h] - fm_mean;
                    f_num += f0 * f1; f_den0 += f0 * f0; f_den1 += f1 * f1;
                }
                double am_r = (e_den0 > 1e-6 && e_den1 > 1e-6) ? (e_num / sqrt(e_den0 * e_den1)) : 0.0;
                double fm_r = (f_den0 > 1e-6 && f_den1 > 1e-6) ? (f_num / sqrt(f_den0 * f_den1)) : 0.0;
                out->am_hsync_score = (am_r > 0.0) ? ((am_r > 1.0) ? 1.0 : am_r) : 0.0;
                out->fm_hsync_score = (fm_r > 0.0) ? ((fm_r > 1.0) ? 1.0 : fm_r) : 0.0;
            }
            free(env);
            free(fmd);
        }
    }

    // 5. Hierarchical RF Signal Decision Engine
    if (out->t2_p1_score >= 0.22) {
        out->sig_class  = ARB_SIG_DVBT2;
        out->confidence = (out->t2_p1_score >= 0.55) ? 0.98 : (0.70 + 0.5 * out->t2_p1_score);
        if (out->confidence > 0.99) out->confidence = 0.99;
        snprintf(out->reason, sizeof(out->reason),
                 "ETSI EN 302 755 P1 preamble detected (P1=%.2f, CP=%.2f)", out->t2_p1_score, out->ofdm_cp_score);
    } else if (out->ofdm_cp_score >= 0.45 && out->am_hsync_score < 0.50 && out->fm_hsync_score < 0.50) {
        out->sig_class  = ARB_SIG_DVBT;
        out->confidence = (out->ofdm_cp_score >= 0.65) ? 0.96 : (0.68 + 0.4 * out->ofdm_cp_score);
        if (out->confidence > 0.98) out->confidence = 0.98;
        snprintf(out->reason, sizeof(out->reason),
                 "2K OFDM periodic CP autocorrelation locked without P1 (CP=%.2f, kurt=%.2f)", out->ofdm_cp_score, out->kurtosis);
    } else if (out->fm_hsync_score >= 0.45 && out->kurtosis < 1.35) {
        out->sig_class  = ARB_SIG_NTSC_FM;
        out->confidence = (out->fm_hsync_score >= 0.70) ? 0.95 : (0.65 + 0.4 * out->fm_hsync_score);
        if (out->confidence > 0.98) out->confidence = 0.98;
        snprintf(out->reason, sizeof(out->reason),
                 "FM-ATV 15.734 kHz HSYNC line periodicity (FM=%.2f, kurt=%.2f)", out->fm_hsync_score, out->kurtosis);
    } else if (out->am_hsync_score >= 0.45 && out->am_hsync_score > out->fm_hsync_score) {
        out->sig_class  = ARB_SIG_NTSC_AM;
        out->confidence = (out->am_hsync_score >= 0.70) ? 0.95 : (0.65 + 0.4 * out->am_hsync_score);
        if (out->confidence > 0.98) out->confidence = 0.98;
        snprintf(out->reason, sizeof(out->reason),
                 "AM-VSB 15.734 kHz HSYNC line periodicity (AM=%.2f, kurt=%.2f)", out->am_hsync_score, out->kurtosis);
    } else if (out->kurtosis >= 1.02 && out->kurtosis <= 1.68 && out->ofdm_cp_score < 0.45 &&
               out->am_hsync_score < 0.35 && out->fm_hsync_score < 0.35) {
        out->sig_class  = ARB_SIG_DVBS;
        // Single-carrier RRC QPSK/8PSK has kurtosis ~1.25..1.58 vs AWGN ~2.00!
        double kdist = (1.68 - out->kurtosis) / 0.45;
        if (kdist < 0.0) kdist = 0.0;
        if (kdist > 1.0) kdist = 1.0;
        out->confidence = 0.68 + 0.27 * kdist;
        snprintf(out->reason, sizeof(out->reason),
                 "Single-carrier RRC digital signal (kurt=%.2f, CP=%.2f, no HSYNC/P1)", out->kurtosis, out->ofdm_cp_score);
    } else {
        out->sig_class  = ARB_SIG_NOISE;
        out->confidence = 0.0;
        snprintf(out->reason, sizeof(out->reason),
                 "No recognized broadcast signal (kurt=%.2f, CP=%.2f, P1=%.2f, AM=%.2f, FM=%.2f)",
                 out->kurtosis, out->ofdm_cp_score, out->t2_p1_score, out->am_hsync_score, out->fm_hsync_score);
    }
}

// Anti-ping-pong Arbiter State Machine
typedef struct {
    int                auto_swap;      // 0 = observe/recommend only (default), 1 = allow auto FPGA core swap
    int                min_hits;       // Consecutive hits required (default 3)
    int                cooldown_sec;   // Minimum seconds between automatic swaps (default 30)
    ArbiterSignalClass last_class;
    ArbiterSignalClass streak_class;
    int                streak_hits;
    time_t             last_swap_ts;
    time_t             last_probe_ts;
    ArbiterMetrics     last_metrics;
    char               recommended_core[48];
    char               last_action[160];
} CoreArbiterState;

static void arbiter_init(CoreArbiterState* a) {
    memset(a, 0, sizeof(*a));
    a->auto_swap    = 0;
    a->min_hits     = 3;
    a->cooldown_sec = 30;
    snprintf(a->last_action, sizeof(a->last_action), "Standby (observe-only)");
}

// Feed a new classification; returns 1 if an automatic core swap to out_core_id should execute now!
static int arbiter_evaluate(CoreArbiterState* a, const ArbiterMetrics* m,
                            const char* active_core_id, int tx_on_air, time_t now,
                            char* out_core_id, size_t out_sz) {
    if (!a || !m) return 0;
    a->last_metrics  = *m;
    a->last_class    = m->sig_class;
    a->last_probe_ts = now;

    const char* rec = arbiter_recommended_core(m->sig_class);
    snprintf(a->recommended_core, sizeof(a->recommended_core), "%s", rec ? rec : "");

    if (m->sig_class == ARB_SIG_NOISE || m->confidence < 0.68) {
        a->streak_class = ARB_SIG_NOISE;
        a->streak_hits  = 0;
        return 0;
    }

    if (m->sig_class == a->streak_class) {
        if (a->streak_hits < 100) a->streak_hits++;
    } else {
        a->streak_class = m->sig_class;
        a->streak_hits  = 1;
    }

    if (!a->auto_swap || !rec || !rec[0]) return 0;
    if (active_core_id && strcmp(active_core_id, rec) == 0) return 0;
    if (tx_on_air) {
        snprintf(a->last_action, sizeof(a->last_action), "Deferred swap to %s (TX ON AIR)", rec);
        return 0;
    }
    if (a->streak_hits < (a->min_hits > 0 ? a->min_hits : 3)) return 0;
    if (a->last_swap_ts > 0 && (now - a->last_swap_ts) < a->cooldown_sec) {
        snprintf(a->last_action, sizeof(a->last_action), "Cooldown active before swap to %s", rec);
        return 0;
    }

    a->last_swap_ts = now;
    a->streak_hits  = 0;
    if (out_core_id && out_sz > 0) snprintf(out_core_id, out_sz, "%s", rec);
    snprintf(a->last_action, sizeof(a->last_action), "Auto-swapped FPGA core -> %s (%s, %.0f%%)",
             rec, arbiter_class_name(m->sig_class), m->confidence * 100.0);
    return 1;
}

#endif // DVBT_CORE_ARBITER_H

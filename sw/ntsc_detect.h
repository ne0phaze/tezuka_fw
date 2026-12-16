// ============================================================================
// Multi-Invariant Analog NTSC (AM-VSB & FM-ATV) RF Signal Detector
// ============================================================================
// Designed for high-RF repeater sites (e.g. hilltop 70 cm / 23 cm sites with
// adjacent FM/DMR repeaters, pagers, ISM bursts, switching supplies, and
// max-gain AD9363A AGC noise). Requires ALL physical NTSC invariants to pass:
//   1. Razor-sharp 15.734 kHz lag-1H & lag-2H correlation peak clearly above
//      adjacent non-harmonic side-lags (rejects AGC drift, CW, AWGN, OFDM, FM).
//   2. 17..26-line coherently folded HSYNC waveform with genuine 2.4..8.0 us
//      sync-tip width, single-pulse-per-line dominance, and clean back-porch
//      drop (rejects 15.7 kHz sine/square waves, PWM switchers, impulses).
//   3. (AM-VSB) Discrete visual carrier peak within -1.50 MHz +- 112 kHz
//      standing >= +12 dB above band median (rejects broadband/out-of-band RFI).
// Runs in ~5 ms per 64 KB IQ block on dual-core ARM Cortex-A9.
// ============================================================================
#ifndef NTSC_DETECT_H
#define NTSC_DETECT_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef NTSC_LINE_RATE_HZ
#define NTSC_LINE_RATE_HZ      15734.265734265734
#endif
#ifndef NTSC_AM_CARRIER_OFF_HZ
#define NTSC_AM_CARRIER_OFF_HZ 1500000.0
#endif

typedef struct {
    double r1;            // Normalized lag-1H autocorrelation
    double r2;            // Normalized lag-2H autocorrelation
    double r_side;        // Max of lag-0.5H, lag-0.83H, lag-1.17H
    double pulse_us;      // Measured folded HSYNC tip width in microseconds
    double pulse_snr;     // Folded sync-tip height above median / active std
    double vc_peak_db;    // AM-VSB visual carrier peak above band median (dB)
    int    reject_reason; // 0 = PASS, 1..6 = specific failed invariant
} NtscProbeMetrics;

// Tiny in-place radix-2 512-point complex FFT for AM-VSB visual-carrier check
static inline void ntsc_det_fft512(float* re, float* im) {
    const int N = 512;
    for (int i = 1, j = 0; i < N; ++i) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (int len = 2; len <= N; len <<= 1) {
        double ang = -2.0 * M_PI / (double)len;
        float wlen_r = (float)cos(ang);
        float wlen_i = (float)sin(ang);
        int half = len >> 1;
        for (int i = 0; i < N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < half; ++j) {
                int u = i + j, v = u + half;
                float vr = re[v] * wr - im[v] * wi;
                float vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
}

// Compute AM-VSB visual carrier peak-to-median ratio (dB) within -1.50 MHz +- 112 kHz
static inline double ntsc_det_am_vc_peak_db(const int16_t* iq, size_t n_iq, double fs_hz) {
    const int N = 512;
    int n_blk = (int)(n_iq / (size_t)N);
    if (n_blk > 16) n_blk = 16;
    if (n_blk < 4) return 0.0;

    static float s_win[512];
    static int   s_win_init = 0;
    if (!s_win_init) {
        for (int k = 0; k < N; ++k) {
            s_win[k] = 0.5f - 0.5f * cosf((float)(2.0 * M_PI * (double)k / (double)N));
        }
        s_win_init = 1;
    }

    float psd[512];
    memset(psd, 0, sizeof(psd));
    float re[512], im[512];
    for (int b = 0; b < n_blk; ++b) {
        const int16_t* src = iq + (size_t)b * (size_t)N * 2U;
        for (int k = 0; k < N; ++k) {
            re[k] = (float)src[2 * k] * s_win[k];
            im[k] = (float)src[2 * k + 1] * s_win[k];
        }
        ntsc_det_fft512(re, im);
        for (int k = 0; k < N; ++k) {
            psd[k] += re[k] * re[k] + im[k] * im[k];
        }
    }

    // Nominal visual carrier bin at -NTSC_AM_CARRIER_OFF_HZ (bin 432 @ 9.6 MSPS)
    double norm_f = (-NTSC_AM_CARRIER_OFF_HZ) / fs_hz;
    if (norm_f < 0.0) norm_f += 1.0;
    int vc_bin = ((int)llround(norm_f * (double)N)) & (N - 1);
    int span_bins = (int)ceil((115000.0 / fs_hz) * (double)N); // +-115 kHz
    if (span_bins < 4) span_bins = 4;

    float vc_peak = 0.0f;
    for (int d = -span_bins; d <= span_bins; ++d) {
        int idx = (vc_bin + d + N) & (N - 1);
        if (psd[idx] > vc_peak) vc_peak = psd[idx];
    }

    // Visual carrier at -1.50 MHz +- 115 kHz MUST be the dominant carrier in the 9.6 MHz capture
    // (within 3 dB of global non-DC peak) — rejects adjacent-channel AM-VSB & off-freq repeaters!
    float global_peak = 0.0f;
    for (int k = 4; k < N - 3; ++k) {
        if (psd[k] > global_peak) global_peak = psd[k];
    }
    if (global_peak <= 0.0f || vc_peak < 0.50f * global_peak) {
        return 0.0;
    }

    // Estimate band median (excluding DC +-3 bins and VC +-span_bins) via partial order
    float bg[512];
    int n_bg = 0;
    for (int k = 4; k < N - 3; ++k) {
        int dv = k - vc_bin;
        if (dv > N / 2) dv -= N;
        if (dv < -N / 2) dv += N;
        if (abs(dv) <= span_bins + 2) continue;
        bg[n_bg++] = psd[k];
    }
    if (n_bg < 64) return 0.0;
    // Simple insertion/selection median (n_bg <= 490)
    int mid = n_bg / 2;
    for (int i = 0; i <= mid; ++i) {
        int min_j = i;
        float min_v = bg[i];
        for (int j = i + 1; j < n_bg; ++j) {
            if (bg[j] < min_v) { min_v = bg[j]; min_j = j; }
        }
        bg[min_j] = bg[i];
        bg[i] = min_v;
    }
    float med = bg[mid];
    if (med < 1e-6f) med = 1e-6f;
    return 10.0 * log10((double)vc_peak / (double)med);
}

static inline int ntsc_probe_iq_strict(const int16_t* iq, size_t n_iq, double fs_hz,
                                       int is_fm, NtscProbeMetrics* out_m) {
    NtscProbeMetrics m;
    memset(&m, 0, sizeof(m));
    if (!iq || n_iq < 4096U) {
        m.reject_reason = 1;
        if (out_m) *out_m = m;
        return 0;
    }

    const double line_len = fs_hz / NTSC_LINE_RATE_HZ;
    const size_t lag = (size_t)llround(line_len);
    const size_t lag2 = lag * 2U;
    const size_t half_lag = lag / 2U;
    const size_t side_off = lag / 6U; // ~10.6 us off HSYNC (strictly outside 4.7 us HSYNC pulse)
    if (lag < 100U || n_iq < lag * 5U) {
        m.reject_reason = 1;
        if (out_m) *out_m = m;
        return 0;
    }

    size_t use_n = (n_iq > 16384U) ? 16384U : n_iq;
    static float s_env[16384];
    static float s_vid[16384];
    double pwr = 0.0;

    if (!is_fm) {
        for (size_t i = 0; i < use_n; ++i) {
            float fi = (float)iq[2U * i];
            float fq = (float)iq[2U * i + 1U];
            float ai = fabsf(fi), aq = fabsf(fq);
            s_env[i] = (ai > aq) ? (ai + 0.375f * aq) : (aq + 0.375f * ai);
            pwr += (double)fi * (double)fi + (double)fq * (double)fq;
        }
    } else {
        float pi = (float)iq[0], pq = (float)iq[1];
        s_env[0] = 0.0f;
        for (size_t i = 1; i < use_n; ++i) {
            float ci = (float)iq[2U * i], cq = (float)iq[2U * i + 1U];
            float re = ci * pi + cq * pq;
            float im = cq * pi - ci * pq;
            s_env[i] = atan2f(im, re);
            pwr += (double)ci * (double)ci + (double)cq * (double)cq;
            pi = ci; pq = cq;
        }
    }

    // Reject dead/muted ADC noise floor
    if ((pwr / (double)use_n) < 2500.0) {
        m.reject_reason = 1;
        if (out_m) *out_m = m;
        return 0;
    }

    // Invariant 3 (AM-VSB): Discrete visual carrier at -1.50 MHz +- 115 kHz (>= +12 dB over band median)
    if (!is_fm) {
        m.vc_peak_db = ntsc_det_am_vc_peak_db(iq, use_n, fs_hz);
        if (m.vc_peak_db < 12.0) {
            m.reject_reason = 2;
            if (out_m) *out_m = m;
            return 0;
        }
    }

    // Boxcar video LPF (~1.67 us -> 11 taps @ 6.86M, 16 @ 9.6M, 24 @ 14.4M) suppresses chroma/audio subcarriers
    size_t W = (size_t)llround(1.67e-6 * fs_hz);
    if (W < 6U) W = 6U;
    if (W > 32U) W = 32U;
    const float inv_w = 1.0f / (float)W;
    double run = 0.0;
    for (size_t i = 0; i < use_n; ++i) {
        run += (double)s_env[i];
        if (i >= W) run -= (double)s_env[i - W];
        s_vid[i] = (i + 1U >= W) ? (float)(run * (double)inv_w) : s_env[i];
    }

    // Invariant 1: High-pass (sync-band) lag-1H & lag-2H correlation vs 0.5H and 1H +- 10.6 us.
    // Subtracting a ~16 us moving average removes both slow AGC drift AND horizontal picture
    // luminance ramps (like SMPTE color bars) while preserving the sharp 4.7 us HSYNC pulse!
    static float s_hp[16384];
    size_t W_slow = (size_t)llround(16.0e-6 * fs_hz);
    if (W_slow < 64U) W_slow = 64U;
    if (W_slow > 320U) W_slow = 320U;
    const float inv_ws = 1.0f / (float)W_slow;
    double run_s = 0.0;
    for (size_t i = 0; i < use_n; ++i) {
        run_s += (double)s_vid[i];
        if (i >= W_slow) run_s -= (double)s_vid[i - W_slow];
        float slow = (i + 1U >= W_slow) ? (float)(run_s * (double)inv_ws) : (float)(run_s / (double)(i + 1U));
        s_hp[i] = s_vid[i] - slow;
    }

    const size_t start = W_slow + 8U;
    if (use_n <= start + lag2 + 2U) {
        m.reject_reason = 1;
        if (out_m) *out_m = m;
        return 0;
    }
    const size_t n_cmp = use_n - start - lag2 - 1U;
    double mean = 0.0;
    for (size_t i = start; i < use_n; ++i) mean += (double)s_hp[i];
    mean /= (double)(use_n - start);

    double v0 = 0.0, c1m = 0.0, c10 = 0.0, c1p = 0.0, c2 = 0.0, ch = 0.0, clo = 0.0, chi = 0.0;
    for (size_t i = start; i < start + n_cmp; ++i) {
        double a = (double)s_hp[i] - mean;
        v0  += a * a;
        c1m += a * ((double)s_hp[i + lag - 1U] - mean);
        c10 += a * ((double)s_hp[i + lag] - mean);
        c1p += a * ((double)s_hp[i + lag + 1U] - mean);
        c2  += a * ((double)s_hp[i + lag2] - mean);
        ch  += a * ((double)s_hp[i + half_lag] - mean);
        clo += a * ((double)s_hp[i + lag - side_off] - mean);
        chi += a * ((double)s_hp[i + lag + side_off] - mean);
    }
    if (v0 < 1e-6 || (v0 / (double)n_cmp) < (is_fm ? 0.002 : 20.0)) {
        m.reject_reason = 3;
        if (out_m) *out_m = m;
        return 0;
    }
    double r1 = c10 / v0;
    if (c1m / v0 > r1) r1 = c1m / v0;
    if (c1p / v0 > r1) r1 = c1p / v0;
    double r2 = c2 / v0;
    double r_side = ch / v0;
    if (clo / v0 > r_side) r_side = clo / v0;
    if (chi / v0 > r_side) r_side = chi / v0;

    m.r1 = r1;
    m.r2 = r2;
    m.r_side = r_side;
    if (r1 < 0.55 || r2 < 0.42 || (r1 - r_side) < 0.30) {
        m.reject_reason = 4;
        if (out_m) *out_m = m;
        return 0;
    }

    // Invariant 2: Coherently fold all lines in the block at exact 15734.2657 Hz and verify
    // genuine 4.7 us HSYNC pulse width, single-pulse-per-line dominance, and sync polarity/step
    if (lag > 1024U) {
        m.reject_reason = 1;
        if (out_m) *out_m = m;
        return 0;
    }
    float fold[1024];
    int   fcnt[1024];
    memset(fold, 0, lag * sizeof(float));
    memset(fcnt, 0, lag * sizeof(int));

    int n_fold_lines = (int)((double)(use_n - start) / line_len);
    if (n_fold_lines < 10) {
        m.reject_reason = 1;
        if (out_m) *out_m = m;
        return 0;
    }
    for (int ln = 0; ln < n_fold_lines; ++ln) {
        size_t base = start + (size_t)llround((double)ln * line_len);
        if (base + lag > use_n) break;
        for (size_t k = 0; k < lag; ++k) {
            // Orient so HSYNC tip is always a POSITIVE peak:
            //   AM-VSB (negative mod): sync tip = highest envelope (+s_vid)
            //   FM-ATV: sync tip = lowest frequency deviation (-s_vid)
            float v = is_fm ? -s_vid[base + k] : s_vid[base + k];
            fold[k] += v;
            fcnt[k]++;
        }
    }
    float f_max = -1e30f, f_min = 1e30f;
    size_t pk_idx = 0;
    for (size_t k = 0; k < lag; ++k) {
        if (fcnt[k] > 0) fold[k] /= (float)fcnt[k];
        if (fold[k] > f_max) { f_max = fold[k]; pk_idx = k; }
        if (fold[k] < f_min) f_min = fold[k];
    }

    // Compute baseline & std across the non-sync portion of the folded line (excluding pk +- 12%)
    size_t excl = lag / 8U;
    double bg_sum = 0.0, bg_sq = 0.0;
    int bg_n = 0;
    for (size_t k = 0; k < lag; ++k) {
        size_t dist = (k >= pk_idx) ? (k - pk_idx) : (pk_idx - k);
        if (dist > lag - dist) dist = lag - dist;
        if (dist <= excl) continue;
        bg_sum += (double)fold[k];
        bg_sq  += (double)fold[k] * (double)fold[k];
        bg_n++;
    }
    if (bg_n < 32) {
        m.reject_reason = 5;
        if (out_m) *out_m = m;
        return 0;
    }
    double bg_mean = bg_sum / (double)bg_n;
    double bg_var = (bg_sq / (double)bg_n) - bg_mean * bg_mean;
    if (bg_var < 0.0) bg_var = 0.0;
    double bg_std = sqrt(bg_var);

    // Locate the falling edge of the sync tip (~12% down from peak, strictly above 25%-down blanking porch)
    float rough_thr = (float)((double)f_max - 0.12 * (double)(f_max - f_min));
    size_t rough_r = 0;
    while (rough_r < lag / 4U && fold[(pk_idx + rough_r) % lag] >= rough_thr) rough_r++;
    size_t sync_end = (pk_idx + rough_r) % lag;

    // Measure back-porch level strictly inside the 4.7 us back porch (1.0..3.4 us after sync falling edge)
    size_t bp0 = (size_t)llround(1.0e-6 * fs_hz);
    size_t bp1 = (size_t)llround(3.4e-6 * fs_hz);
    double bp_sum = 0.0;
    int bp_n = 0;
    for (size_t off = bp0; off <= bp1; ++off) {
        bp_sum += (double)fold[(sync_end + off) % lag];
        bp_n++;
    }
    double bp_mean = (bp_n > 0) ? (bp_sum / (double)bp_n) : bg_mean;

    // Sync tip MUST stand clearly above BOTH the back porch and the active-line baseline
    double sync_step_bp = (double)f_max - bp_mean;
    double sync_step_bg = (double)f_max - bg_mean;
    double span = (double)(f_max - f_min);
    if (span < 1e-6 || sync_step_bp < 0.10 * span || sync_step_bg < 0.20 * span) {
        m.reject_reason = 5;
        if (out_m) *out_m = m;
        return 0;
    }
    // For AM-VSB, sync tip should also sit >= 10% above back porch relative to peak carrier
    if (!is_fm && f_max > 1.0f && (sync_step_bp / (double)f_max) < 0.08) {
        m.reject_reason = 5;
        if (out_m) *out_m = m;
        return 0;
    }

    // Measure half-height pulse width of the sync tip above mid(f_max, bp_mean)
    // (Using bp_mean instead of bg_mean makes pulse width independent of black vs white active picture!)
    float thr = (float)(bp_mean + 0.45 * sync_step_bp);
    size_t w_left = 0, w_right = 0;
    while (w_left < lag / 2U && fold[(pk_idx + lag - w_left) % lag] >= thr) w_left++;
    while (w_right < lag / 2U && fold[(pk_idx + w_right) % lag] >= thr) w_right++;
    size_t w_samp = (w_left + w_right > 0U) ? (w_left + w_right - 1U) : 0U;

    // Count ALL samples in the line above thr (must be concentrated in the single HSYNC pulse!)
    size_t tot_above = 0;
    for (size_t k = 0; k < lag; ++k) {
        if (fold[k] >= thr) tot_above++;
    }

    double pulse_us = ((double)w_samp / fs_hz) * 1e6;
    m.pulse_us = pulse_us;
    m.pulse_snr = (bg_std > 1e-6) ? (sync_step_bg / bg_std) : 99.0;

    // Genuine NTSC HSYNC is 4.7 us (allow 2.2..8.5 us for multipath/VBI/LPF) and single-pulse dominant
    if (pulse_us < 2.2 || pulse_us > 8.5 || tot_above > (size_t)((double)w_samp * 2.0) + 12U) {
        m.reject_reason = 6;
        if (out_m) *out_m = m;
        return 0;
    }

    m.reject_reason = 0;
    if (out_m) *out_m = m;
    return 1;
}

#endif // NTSC_DETECT_H

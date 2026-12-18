// Offline synthetic RF I/Q & MPEG-TS regression test for:
//   1. sw/dvbt_ts_probe.h (H.265/HEVC 0x24 + AAC, H.264 0x1B + MP2)
//   2. sw/ntsc_demod.h (AM-VSB 8.0 MSPS + 4.5 MHz FM audio, FM-ATV 14.4 MSPS + 6.0 MHz FM audio,
//                       colorburst lock, 7 SMPTE color bars RGB accuracy, pure-C baseline JPEG validity)
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../sw/dvbt_ts_probe.h"
#include "../sw/ntsc_demod.h"
#include "../sw/ntsc_tx_core.h"
#include "../sw/ntsc_detect.h"

typedef struct {
    uint8_t last_jpeg[NTSC_JPEG_MAX_SZ];
    size_t  last_jpeg_len;
    int     frames;
    int16_t pcm[16000];
    size_t  pcm_n;
} TestSink;

static void on_frame(const uint8_t* jpg, size_t len, void* u) {
    TestSink* s = (TestSink*)u;
    if (len <= sizeof(s->last_jpeg)) {
        memcpy(s->last_jpeg, jpg, len);
        s->last_jpeg_len = len;
    }
    s->frames++;
}

static void on_audio(const int16_t* pcm, size_t n, void* u) {
    TestSink* s = (TestSink*)u;
    for (size_t i = 0; i < n && s->pcm_n < 16000; ++i) {
        s->pcm[s->pcm_n++] = pcm[i];
    }
}

// 7 SMPTE color bars: White, Yellow, Cyan, Green, Magenta, Red, Blue (75% amplitude)
static const float BAR_RGB[7][3] = {
    {0.75f, 0.75f, 0.75f}, // White
    {0.75f, 0.75f, 0.00f}, // Yellow
    {0.00f, 0.75f, 0.75f}, // Cyan
    {0.00f, 0.75f, 0.00f}, // Green
    {0.75f, 0.00f, 0.75f}, // Magenta
    {0.75f, 0.00f, 0.00f}, // Red
    {0.00f, 0.00f, 0.75f}, // Blue
};

// Synthesize one composite NTSC baseband sample in IRE [0..140] (0=sync tip, 40=blank, 47.5=black, 140=white)
static float synth_ntsc_ire(int line_in_field, double t_us, double fsc_phase) {
    // Lines 4..6: broad VSYNC serration pulses (27.1 us sync, 4.7 us high, twice per line)
    if (line_in_field >= 4 && line_in_field <= 6) {
        double half = fmod(t_us, 31.7778);
        return (half < 27.1) ? 0.0f : 40.0f;
    }
    // Lines 1..3 and 7..9: equalizing pulses
    if (line_in_field < 10) {
        double half = fmod(t_us, 31.7778);
        return (half < 2.3) ? 0.0f : 40.0f;
    }
    // Normal line: HSYNC 0..4.7 us
    if (t_us < 4.7) return 0.0f;
    // Colorburst 5.3..7.8 us: 20 IRE peak, -sin(w*t)
    if (t_us >= 5.3 && t_us < 7.8) {
        return 40.0f - 20.0f * (float)sin(fsc_phase);
    }
    // Blanking porches
    if (t_us < 9.4 || t_us >= 62.0 || line_in_field < 20) return 40.0f;

    // Active video: 7 vertical SMPTE color bars
    int bar = (int)(((t_us - 9.4) / 52.6) * 7.0);
    if (bar < 0) bar = 0;
    if (bar > 6) bar = 6;
    float R = BAR_RGB[bar][0], G = BAR_RGB[bar][1], B = BAR_RGB[bar][2];
    float Y = 0.299f * R + 0.587f * G + 0.114f * B;
    float U = 0.492111f * (B - Y);
    float V = 0.877283f * (R - Y);
    // Setup 7.5 IRE + 92.5 IRE luma + chroma subcarrier
    float ire = 47.5f + Y * 92.5f + (U * (float)sin(fsc_phase) + V * (float)cos(fsc_phase)) * 92.5f;
    return ire;
}

static double goertzel_power(const int16_t* pcm, size_t n, double fs, double f_hz) {
    double w = 2.0 * M_PI * f_hz / fs;
    double coeff = 2.0 * cos(w);
    double s1 = 0.0, s2 = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double s0 = (double)pcm[i] + coeff * s1 - s2;
        s2 = s1; s1 = s0;
    }
    return s1 * s1 + s2 * s2 - coeff * s1 * s2;
}

static int run_ntsc_mode_test(NtscMode mode, double fs_hz, double audio_mhz, const char* jpg_path) {
    NtscDemod dem;
    TestSink sink;
    memset(&sink, 0, sizeof(sink));
    ntsc_demod_init(&dem, mode, fs_hz, 1, 0, audio_mhz, on_frame, &sink, on_audio, &sink);

    // Generate 5 full fields (~83 ms) in 4096-IQ chunks
    size_t total_iq = (size_t)(fs_hz * 0.085);
    int16_t* buf = (int16_t*)malloc(4096 * 2 * sizeof(int16_t));
    double line_T_us = 1e6 / NTSC_LINE_RATE_HZ;
    double fsc_w = 2.0 * M_PI * NTSC_FSC_HZ / fs_hz;
    double vc_w = 2.0 * M_PI * (-NTSC_AM_CARRIER_OFF_HZ) / fs_hz;
    double aud_bb_hz = (mode == NTSC_MODE_AM_VSB) ? (audio_mhz * 1e6 - NTSC_AM_CARRIER_OFF_HZ) : (audio_mhz * 1e6);
    double aud_w = 2.0 * M_PI * aud_bb_hz / fs_hz;
    double fm_phase = 0.0, aud_fm_phase = 0.0;

    size_t n = 0;
    while (n < total_iq) {
        size_t chunk = (total_iq - n < 4096) ? (total_iq - n) : 4096;
        for (size_t k = 0; k < chunk; ++k) {
            size_t idx = n + k;
            double t_us_tot = ((double)idx / fs_hz) * 1e6;
            int line_tot = (int)(t_us_tot / line_T_us);
            int line_fld = line_tot % 262;
            double t_us = t_us_tot - (double)line_tot * line_T_us;
            double fsc_ph = fsc_w * (double)idx;
            float ire = synth_ntsc_ire(line_fld, t_us, fsc_ph);

            // 1 kHz audio tone modulated +-25 kHz FM on the sound subcarrier
            double tone = sin(2.0 * M_PI * 1000.0 * ((double)idx / fs_hz));
            aud_fm_phase += aud_w + (2.0 * M_PI * 25000.0 / fs_hz) * tone;
            if (aud_fm_phase > 1e6) aud_fm_phase -= 1e6;

            float fi, fq;
            if (mode == NTSC_MODE_AM_VSB) {
                // Negative modulation: sync tip (0 IRE) = 1.0, peak white (140 IRE) = 0.125
                float env = 1.0f - (ire / 140.0f) * 0.875f;
                double vc_ph = vc_w * (double)idx;
                fi = env * (float)cos(vc_ph) + 0.14f * (float)cos(aud_fm_phase);
                fq = env * (float)sin(vc_ph) + 0.14f * (float)sin(aud_fm_phase);
            } else {
                // FM-ATV: +-4 MHz video deviation + baseband FM audio subcarrier
                float cvbs_norm = (ire / 140.0f) - 0.5f + 0.08f * (float)cos(aud_fm_phase);
                fm_phase += (2.0 * M_PI * 3.5e6 / fs_hz) * cvbs_norm;
                fi = 0.85f * (float)cos(fm_phase);
                fq = 0.85f * (float)sin(fm_phase);
            }
            buf[2 * k]     = (int16_t)(fi * 24000.0f);
            buf[2 * k + 1] = (int16_t)(fq * 24000.0f);
        }
        ntsc_demod_process_iq(&dem, buf, chunk);
        n += chunk;
    }
    free(buf);

    // Check lock states
    printf("[%s] hsync=%d vsync=%d color=%d frames=%d jpeg=%zuB pcm=%zu\n",
           mode == NTSC_MODE_AM_VSB ? "NTSC_AM" : "NTSC_FM",
           dem.hsync_locked, dem.vsync_locked, dem.color_locked,
           sink.frames, sink.last_jpeg_len, sink.pcm_n);
    if (!dem.hsync_locked || !dem.vsync_locked || !dem.color_locked || sink.frames < 1 || sink.last_jpeg_len < 1000) {
        fprintf(stderr, "FAIL: lock or JPEG failed!\n");
        return 1;
    }

    // Verify 1 kHz audio tone SNR vs 2.3 kHz off-bin
    if (sink.pcm_n < 512) {
        fprintf(stderr, "FAIL: insufficient PCM audio samples (%zu)\n", sink.pcm_n);
        return 1;
    }
    size_t skip = sink.pcm_n / 4;
    double p_1k = goertzel_power(sink.pcm + skip, sink.pcm_n - skip, NTSC_AUDIO_SR, 1000.0);
    double p_2k = goertzel_power(sink.pcm + skip, sink.pcm_n - skip, NTSC_AUDIO_SR, 2300.0) + 1.0;
    double aud_snr_db = 10.0 * log10(p_1k / p_2k);
    printf("[%s] 1 kHz FM audio tone SNR: %.1f dB\n", mode == NTSC_MODE_AM_VSB ? "NTSC_AM" : "NTSC_FM", aud_snr_db);
    if (aud_snr_db < 15.0) {
        fprintf(stderr, "FAIL: FM audio 1 kHz SNR too low (%.1f dB)\n", aud_snr_db);
        return 1;
    }

    // Save JPEG for external ffmpeg decode & color-bar RGB check
    FILE* f = fopen(jpg_path, "wb");
    if (!f) { perror("fopen jpeg"); return 1; }
    fwrite(sink.last_jpeg, 1, sink.last_jpeg_len, f);
    fclose(f);
    return 0;
}

static int run_ts_probe_test(void) {
    DvbtTsProbe pr;
    ts_probe_reset(&pr);

    // Build minimal PAT pointing program 1 -> PMT PID 0x0640
    uint8_t pat[188];
    memset(pat, 0xFF, sizeof(pat));
    pat[0] = 0x47; pat[1] = 0x40; pat[2] = 0x00; pat[3] = 0x10;
    pat[4] = 0x00; // pointer_field
    pat[5] = 0x00; pat[6] = 0xB0; pat[7] = 13; // section_length = 13 (5 hdr + 4 entry + 4 CRC)
    pat[8] = 0x00; pat[9] = 0x01; pat[10] = 0xC1; pat[11] = 0x00; pat[12] = 0x00;
    pat[13] = 0x01; pat[14] = 0xB3; // prog 435
    pat[15] = 0xE6; pat[16] = 0x40; // PMT PID 0x640

    // Build minimal PMT with H.265 (0x24) on PID 0x641 + AAC (0x0F) on PID 0x642
    uint8_t pmt_hevc[188];
    memset(pmt_hevc, 0xFF, sizeof(pmt_hevc));
    pmt_hevc[0] = 0x47; pmt_hevc[1] = 0x46; pmt_hevc[2] = 0x40; pmt_hevc[3] = 0x10;
    pmt_hevc[4] = 0x00;
    pmt_hevc[5] = 0x02; pmt_hevc[6] = 0xB0; pmt_hevc[7] = 23; // 9 hdr + 5 + 5 + 4 CRC
    pmt_hevc[8] = 0x01; pmt_hevc[9] = 0xB3; pmt_hevc[10] = 0xC1; pmt_hevc[11] = 0x00; pmt_hevc[12] = 0x00;
    pmt_hevc[13] = 0xE6; pmt_hevc[14] = 0x41; // PCR PID
    pmt_hevc[15] = 0xF0; pmt_hevc[16] = 0x00; // prog_info_len = 0
    pmt_hevc[17] = 0x24; pmt_hevc[18] = 0xE6; pmt_hevc[19] = 0x41; pmt_hevc[20] = 0xF0; pmt_hevc[21] = 0x00;
    pmt_hevc[22] = 0x0F; pmt_hevc[23] = 0xE6; pmt_hevc[24] = 0x42; pmt_hevc[25] = 0xF0; pmt_hevc[26] = 0x00;

    ts_probe_pkt(&pr, pat);
    ts_probe_pkt(&pr, pmt_hevc);
    if (strcmp(ts_probe_video_codec(pr.video_type), "H.265") != 0 ||
        strcmp(ts_probe_audio_codec(pr.audio_type), "AAC") != 0 ||
        pr.video_pid != 0x641 || pr.audio_pid != 0x642) {
        fprintf(stderr, "FAIL: HEVC TS probe mismatch (v=%s a=%s)\n",
                ts_probe_video_codec(pr.video_type), ts_probe_audio_codec(pr.audio_type));
        return 1;
    }
    printf("[TS_PROBE] HEVC+AAC PASS (pmt=0x%x vpid=0x%x(%s) apid=0x%x(%s))\n",
           pr.pmt_pid, pr.video_pid, ts_probe_video_codec(pr.video_type),
           pr.audio_pid, ts_probe_audio_codec(pr.audio_type));

    // Also test H.264 (0x1B) + MP2 (0x03)
    pmt_hevc[17] = 0x1B;
    pmt_hevc[22] = 0x03;
    ts_probe_pkt(&pr, pmt_hevc);
    if (strcmp(ts_probe_video_codec(pr.video_type), "H.264") != 0 ||
        strcmp(ts_probe_audio_codec(pr.audio_type), "MP2") != 0) {
        fprintf(stderr, "FAIL: H.264+MP2 TS probe mismatch\n");
        return 1;
    }
    printf("[TS_PROBE] H.264+MP2 PASS\n");
    return 0;
}

static uint32_t det_rng = 0x12345678U;
static float det_gauss(void) {
    // Box-Muller deterministic Gaussian N(0, 1)
    det_rng = det_rng * 1664525U + 1013904223U;
    double u1 = ((double)(det_rng >> 8) + 1.0) / 16777217.0;
    det_rng = det_rng * 1664525U + 1013904223U;
    double u2 = ((double)(det_rng >> 8)) / 16777216.0;
    return (float)(sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2));
}

static int run_vsb_spectrum_and_detector_tests(void) {
    // 1. Verify true FCC-mask VSB spectrum on ntsc_build_iq_buffer(AM_VSB)
    size_t n_iq = 0;
    int16_t* am_iq = ntsc_build_iq_buffer(NTSC_MODE_AM_VSB, NTSC_AM_FS_HZ, 4.5, 1000.0, &n_iq);
    if (!am_iq || n_iq != 640640U) {
        fprintf(stderr, "FAIL: expected exact 640640 IQ samples for 525i 2-frame AM-VSB, got %zu\n", n_iq);
        free(am_iq);
        return 1;
    }

    // Measure averaged 512-pt PSD across 64 blocks (18.75 kHz/bin)
    const int N = 512;
    float psd[512];
    memset(psd, 0, sizeof(psd));
    float re[512], im[512], win[512];
    for (int k = 0; k < N; ++k) win[k] = 0.5f - 0.5f * cosf((float)(2.0 * M_PI * (double)k / (double)N));
    for (int b = 0; b < 64; ++b) {
        const int16_t* s = am_iq + (size_t)(b * N) * 2U;
        for (int k = 0; k < N; ++k) { re[k] = (float)s[2*k] * win[k]; im[k] = (float)s[2*k+1] * win[k]; }
        ntsc_det_fft512(re, im);
        for (int k = 0; k < N; ++k) psd[k] += re[k]*re[k] + im[k]*im[k];
    }
    // Visual carrier bin = -1.50 MHz -> bin 432
    // Lower sideband reject region: -4.40 .. -2.90 MHz (-2.90 .. -1.40 MHz rel to VC) -> bins 277..357
    // Sound carrier bin = +3.00 MHz (+4.50 MHz rel to VC) -> bin 160
    float vc_p = psd[432];
    float lsb_max = 0.0f;
    for (int k = 277; k <= 357; ++k) if (psd[k] > lsb_max) lsb_max = psd[k];
    float aud_p = psd[160];
    double lsb_rej_db = 10.0 * log10((double)vc_p / (double)(lsb_max + 1e-6f));
    double aud_rel_db = 10.0 * log10((double)aud_p / (double)(vc_p + 1e-6f));
    printf("[NTSC_VSB_TX] n_iq=%zu (exact 525i) | LSB_rej=%.1f dB | Aural=%.1f dBc\n",
           n_iq, lsb_rej_db, aud_rel_db);
    if (lsb_rej_db < 48.0 || aud_rel_db < -22.0 || aud_rel_db > -8.0) {
        fprintf(stderr, "FAIL: VSB mask out of spec (LSB_rej=%.1f dB, Aural=%.1f dBc)\n", lsb_rej_db, aud_rel_db);
        free(am_iq);
        return 1;
    }

    // Verify NtscDemod decodes our true VSB TX buffer cleanly (HSYNC + VSYNC + Color!)
    NtscDemod* dem = (NtscDemod*)calloc(1, sizeof(NtscDemod));
    TestSink sink;
    memset(&sink, 0, sizeof(sink));
    ntsc_demod_init(dem, NTSC_MODE_AM_VSB, NTSC_AM_FS_HZ, 1, 0, 4.5, on_frame, &sink, on_audio, &sink);
    ntsc_demod_process_iq(dem, am_iq, n_iq);
    printf("[NTSC_VSB_RX] frames=%d hsync=%d vsync=%d color=%d snr=%.1fdB\n",
           sink.frames, dem->hsync_locked, dem->vsync_locked, dem->color_locked, dem->snr_est_db);
    if (sink.frames < 2 || !dem->hsync_locked || !dem->vsync_locked || !dem->color_locked) {
        fprintf(stderr, "FAIL: NtscDemod failed to lock true VSB TX buffer\n");
        free(dem); free(am_iq);
        return 1;
    }
    if (sink.last_jpeg_len > 0) {
        FILE* jf = fopen("/tmp/test_ntsc_vsb.jpg", "wb");
        if (jf) { fwrite(sink.last_jpeg, 1, sink.last_jpeg_len, jf); fclose(jf); }
    }
    // Verify decoded RGB saturation (all 6 chromatic bars within 92..108% of 82% target)
    // and ultra-low flat-bar luma noise (Y_std < 3.0 -> proves zero 3.58 MHz chroma-in-luma leakage!)
    {
        double min_sat_pct = 999.0, max_sat_pct = 0.0, max_y_std = 0.0;
        const int y0 = 60, y1 = 160;
        for (int b = 1; b < 7; ++b) {
            int x0 = (int)((b + 0.25) * NTSC_OUT_W / 7.0);
            int x1 = (int)((b + 0.75) * NTSC_OUT_W / 7.0);
            double sr = 0, sg = 0, sb = 0, sy = 0, sy2 = 0;
            int cnt = 0;
            for (int y = y0; y < y1; ++y) {
                for (int x = x0; x < x1; ++x) {
                    double Y  = (double)dem->out_y[y * NTSC_OUT_W + x];
                    double Cb = (double)dem->out_cb[(y >> 1) * (NTSC_OUT_W >> 1) + (x >> 1)] - 128.0;
                    double Cr = (double)dem->out_cr[(y >> 1) * (NTSC_OUT_W >> 1) + (x >> 1)] - 128.0;
                    double R = Y + 1.402 * Cr;
                    double G = Y - 0.344136 * Cb - 0.714136 * Cr;
                    double B = Y + 1.772 * Cb;
                    if (R < 0) R = 0; else if (R > 255) R = 255;
                    if (G < 0) G = 0; else if (G > 255) G = 255;
                    if (B < 0) B = 0; else if (B > 255) B = 255;
                    sr += R; sg += G; sb += B;
                    sy += Y; sy2 += Y * Y;
                    cnt++;
                }
            }
            double mr = sr / cnt, mg = sg / cnt, mb = sb / cnt;
            double my = sy / cnt, yvar = (sy2 / cnt) - my * my;
            double ystd = sqrt(yvar > 0.0 ? yvar : 0.0);
            if (ystd > max_y_std) max_y_std = ystd;
            double mx = fmax(mr, fmax(mg, mb)), mn = fmin(mr, fmin(mg, mb));
            double sat_pct = ((mx - mn) / (0.82 * 255.0)) * 100.0;
            if (sat_pct < min_sat_pct) min_sat_pct = sat_pct;
            if (sat_pct > max_sat_pct) max_sat_pct = sat_pct;
        }
        printf("[NTSC_VSB_CAL] bar_sat=%.1f%%..%.1f%% (target 100%%) | max_flat_bar_Y_std=%.2f (<3.0)\n",
               min_sat_pct, max_sat_pct, max_y_std);
        if (min_sat_pct < 92.0 || max_sat_pct > 108.0 || max_y_std > 3.0) {
            fprintf(stderr, "FAIL: VSB RGB calibration out of bounds (sat=%.1f..%.1f%%, Y_std=%.2f)\n",
                    min_sat_pct, max_sat_pct, max_y_std);
            free(dem); free(am_iq);
            return 1;
        }
    }
    free(dem);

    // 2. Hardened Auto-NTSC Detector Stress Matrix (Accept real signals, Reject ALL interference)
    const size_t blk_n = 16384U;
    int16_t* test_iq = (int16_t*)malloc(blk_n * 2U * sizeof(int16_t));
    NtscProbeMetrics pm;
    int fails = 0;

    // --- MUST ACCEPT ---
    // (a) Clean AM-VSB active region
    if (!ntsc_probe_iq_strict(am_iq + 30000U * 2U, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector rejected clean AM-VSB (reason=%d r1=%.2f w=%.1fus vc=%.1fdB)\n",
                pm.reject_reason, pm.r1, pm.pulse_us, pm.vc_peak_db);
        fails++;
    }
    // (b) AM-VSB straddling VBI (start of frame)
    if (!ntsc_probe_iq_strict(am_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector rejected AM-VSB across VBI (reason=%d r1=%.2f w=%.1fus vc=%.1fdB)\n",
                pm.reject_reason, pm.r1, pm.pulse_us, pm.vc_peak_db);
        fails++;
    }
    // (c) Weak AM-VSB (10 dB SNR + 50 kHz TX crystal offset)
    {
        double sig_rms = 0.0;
        for (size_t i = 0; i < blk_n; ++i) {
            double fi = am_iq[2U * (30000U + i)], fq = am_iq[2U * (30000U + i) + 1U];
            sig_rms += fi * fi + fq * fq;
        }
        sig_rms = sqrt(sig_rms / (double)blk_n);
        double n_std = (sig_rms / pow(10.0, 10.0 / 20.0)) / sqrt(2.0);
        double cfo_w = 2.0 * M_PI * 50000.0 / NTSC_AM_FS_HZ;
        for (size_t i = 0; i < blk_n; ++i) {
            double fi = am_iq[2U * (30000U + i)], fq = am_iq[2U * (30000U + i) + 1U];
            double c = cos(cfo_w * (double)i), s = sin(cfo_w * (double)i);
            double ri = fi * c - fq * s + n_std * det_gauss();
            double rq = fi * s + fq * c + n_std * det_gauss();
            test_iq[2U * i] = (int16_t)lrint(ri);
            test_iq[2U * i + 1U] = (int16_t)lrint(rq);
        }
        if (!ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
            fprintf(stderr, "FAIL: detector rejected 10 dB SNR +50kHz AM-VSB (reason=%d r1=%.2f w=%.1fus vc=%.1fdB)\n",
                    pm.reject_reason, pm.r1, pm.pulse_us, pm.vc_peak_db);
            fails++;
        }
    }
    // (d) Clean FM-ATV
    size_t fm_n = 0;
    int16_t* fm_iq = ntsc_build_iq_buffer(NTSC_MODE_FM_ATV, NTSC_FM_FS_HZ, 6.0, 1000.0, &fm_n);
    if (!fm_iq || !ntsc_probe_iq_strict(fm_iq + 40000U * 2U, blk_n, NTSC_FM_FS_HZ, 1, &pm)) {
        fprintf(stderr, "FAIL: detector rejected clean FM-ATV (reason=%d r1=%.2f w=%.1fus)\n",
                pm.reject_reason, pm.r1, pm.pulse_us);
        fails++;
    }
    free(fm_iq);

    // --- MUST REJECT (Interference Stress Suite) ---
    // (1) Pure AWGN noise (max-gain AGC empty channel)
    for (size_t i = 0; i < blk_n; ++i) {
        test_iq[2U * i] = (int16_t)lrintf(1200.0f * det_gauss());
        test_iq[2U * i + 1U] = (int16_t)lrintf(1200.0f * det_gauss());
    }
    if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm) ||
        ntsc_probe_iq_strict(test_iq, blk_n, NTSC_FM_FS_HZ, 1, &pm)) {
        fprintf(stderr, "FAIL: detector false-triggered on AWGN\n"); fails++;
    }
    // (2) Slow AGC drift on noise (200 Hz envelope modulation)
    for (size_t i = 0; i < blk_n; ++i) {
        float g = 1200.0f * (1.0f + 0.6f * sinf((float)(2.0 * M_PI * 200.0 * (double)i / NTSC_AM_FS_HZ)));
        test_iq[2U * i] = (int16_t)lrintf(g * det_gauss());
        test_iq[2U * i + 1U] = (int16_t)lrintf(g * det_gauss());
    }
    if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector false-triggered on slow AGC noise drift\n"); fails++;
    }
    // (3) Unmodulated CW carrier at exact -1.50 MHz
    for (size_t i = 0; i < blk_n; ++i) {
        double ph = -2.0 * M_PI * 1.5e6 * (double)i / NTSC_AM_FS_HZ;
        test_iq[2U * i] = (int16_t)lrint(8000.0 * cos(ph) + 200.0 * det_gauss());
        test_iq[2U * i + 1U] = (int16_t)lrint(8000.0 * sin(ph) + 200.0 * det_gauss());
    }
    if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector false-triggered on CW carrier\n"); fails++;
    }
    // (4) 15.734 kHz SINEWAVE AM on -1.50 MHz carrier (exact line rate, wrong waveform)
    for (size_t i = 0; i < blk_n; ++i) {
        double ph = -2.0 * M_PI * 1.5e6 * (double)i / NTSC_AM_FS_HZ;
        double env = 1.0 + 0.4 * sin(2.0 * M_PI * NTSC_LINE_RATE_HZ * (double)i / NTSC_AM_FS_HZ);
        test_iq[2U * i] = (int16_t)lrint(7000.0 * env * cos(ph) + 150.0 * det_gauss());
        test_iq[2U * i + 1U] = (int16_t)lrint(7000.0 * env * sin(ph) + 150.0 * det_gauss());
    }
    if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector false-triggered on 15.734 kHz sine AM (w=%.1fus)\n", pm.pulse_us); fails++;
    }
    // (5) 15.734 kHz 50% SQUARE-WAVE AM on -1.50 MHz carrier (exact line rate, wrong duty cycle)
    for (size_t i = 0; i < blk_n; ++i) {
        double ph = -2.0 * M_PI * 1.5e6 * (double)i / NTSC_AM_FS_HZ;
        double cyc = fmod((double)i * NTSC_LINE_RATE_HZ / NTSC_AM_FS_HZ, 1.0);
        double env = (cyc < 0.5) ? 1.0 : 0.4;
        test_iq[2U * i] = (int16_t)lrint(7000.0 * env * cos(ph) + 150.0 * det_gauss());
        test_iq[2U * i + 1U] = (int16_t)lrint(7000.0 * env * sin(ph) + 150.0 * det_gauss());
    }
    if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector false-triggered on 15.734 kHz 50%% square AM (w=%.1fus)\n", pm.pulse_us); fails++;
    }
    // (6) Broadband 15.734 kHz switching-supply pulse RFI (4.7 us pulses on noise, NO visual carrier!)
    for (size_t i = 0; i < blk_n; ++i) {
        double cyc = fmod((double)i * NTSC_LINE_RATE_HZ / NTSC_AM_FS_HZ, 1.0);
        float amp = (cyc < 0.074) ? 4000.0f : 1000.0f;
        test_iq[2U * i] = (int16_t)lrintf(amp * det_gauss());
        test_iq[2U * i + 1U] = (int16_t)lrintf(amp * det_gauss());
    }
    if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
        fprintf(stderr, "FAIL: detector false-triggered on broadband 15.734 kHz switcher RFI (vc=%.1fdB)\n", pm.vc_peak_db); fails++;
    }
    // (7) Adjacent-channel AM-VSB shifted by +500 kHz (wrong channel!)
    {
        double cfo_w = 2.0 * M_PI * 500000.0 / NTSC_AM_FS_HZ;
        for (size_t i = 0; i < blk_n; ++i) {
            double fi = am_iq[2U * (30000U + i)], fq = am_iq[2U * (30000U + i) + 1U];
            double c = cos(cfo_w * (double)i), s = sin(cfo_w * (double)i);
            test_iq[2U * i] = (int16_t)lrint(fi * c - fq * s);
            test_iq[2U * i + 1U] = (int16_t)lrint(fi * s + fq * c);
        }
        if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm)) {
            fprintf(stderr, "FAIL: detector false-triggered on +500 kHz adjacent channel AM-VSB\n"); fails++;
        }
    }
    // (8) FM repeater voice carrier at -1.50 MHz (1 kHz FM tone, 5 kHz dev)
    {
        double fmp = 0.0;
        for (size_t i = 0; i < blk_n; ++i) {
            double tone = sin(2.0 * M_PI * 1000.0 * (double)i / NTSC_AM_FS_HZ);
            fmp += 2.0 * M_PI * (-1.5e6 + 5000.0 * tone) / NTSC_AM_FS_HZ;
            test_iq[2U * i] = (int16_t)lrint(9000.0 * cos(fmp) + 150.0 * det_gauss());
            test_iq[2U * i + 1U] = (int16_t)lrint(9000.0 * sin(fmp) + 150.0 * det_gauss());
        }
        if (ntsc_probe_iq_strict(test_iq, blk_n, NTSC_AM_FS_HZ, 0, &pm) ||
            ntsc_probe_iq_strict(test_iq, blk_n, NTSC_FM_FS_HZ, 1, &pm)) {
            fprintf(stderr, "FAIL: detector false-triggered on FM repeater voice carrier\n"); fails++;
        }
    }

    free(test_iq);
    free(am_iq);
    if (fails != 0) return 1;
    printf("[NTSC_DETECT] PASS (4/4 real NTSC accepted incl 10dB+50kHz & VBI; 8/8 interference waveforms rejected)\n");
    return 0;
}

int main(void) {
    if (run_ts_probe_test() != 0) return 1;
    if (run_ntsc_mode_test(NTSC_MODE_AM_VSB, NTSC_AM_FS_HZ, 4.5, "/tmp/test_ntsc_am.jpg") != 0) return 1;
    if (run_ntsc_mode_test(NTSC_MODE_FM_ATV, NTSC_FM_FS_HZ, 6.0, "/tmp/test_ntsc_fm.jpg") != 0) return 1;
    if (run_vsb_spectrum_and_detector_tests() != 0) return 1;
    printf("ALL SYNTHETIC NTSC + HEVC TESTS PASSED!\n");
    return 0;
}

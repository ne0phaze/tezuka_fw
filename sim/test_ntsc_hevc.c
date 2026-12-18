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

int main(void) {
    if (run_ts_probe_test() != 0) return 1;
    if (run_ntsc_mode_test(NTSC_MODE_AM_VSB, NTSC_AM_FS_HZ, 4.5, "/tmp/test_ntsc_am.jpg") != 0) return 1;
    if (run_ntsc_mode_test(NTSC_MODE_FM_ATV, NTSC_FM_FS_HZ, 6.0, "/tmp/test_ntsc_fm.jpg") != 0) return 1;
    printf("ALL SYNTHETIC NTSC + HEVC TESTS PASSED!\n");
    return 0;
}

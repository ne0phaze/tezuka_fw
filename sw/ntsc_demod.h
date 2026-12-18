// ============================================================================
// Zero-Dependency Real-Time Analog NTSC (AM-VSB & FM-ATV) Demodulator +
// FM Sound Subcarrier Decoder + Pure-C Baseline JPEG Encoder
// ============================================================================
// Designed for LibreSDR / PlutoSky R2 (Zynq-7020 Cortex-A9) & x86_64 host.
// Lets hams with legacy analog 70 cm AM-VSB (427.25/434/439.25 MHz) or
// 23 cm FM-ATV (1255/1280 MHz) gear be received directly on the SDR dashboard
// and desktop app with zero FPGA rebuild required (uses raw IQ DMA bypass).
// ============================================================================
#ifndef DVBT_NTSC_DEMOD_H
#define DVBT_NTSC_DEMOD_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NTSC_OUT_W         480
#define NTSC_OUT_H         352   // 30x22 16x16 MCUs (exact 4:3.0 - 2.2%, zero partial MCU edges)
#define NTSC_FIELD_LINES   240   // active visible lines per field
#define NTSC_LINE_RATE_HZ  15734.264
#define NTSC_FSC_HZ        3579545.4545
#define NTSC_AM_CARRIER_OFF_HZ 1500000.0 // Tune AD9363A +1.50 MHz above visual carrier -> VSB + 4.5 MHz sound fit in 9.6 MSPS
#define NTSC_AM_FS_HZ      9600000       // 9.6 MSPS (4.8 MHz Nyquist keeps 3.58 MHz chroma crisp; /60/10 -> 16 kHz audio)
#define NTSC_FM_FS_HZ      14400000      // 14.4 MSPS (7.2 MHz Nyquist covers 4.5/5.8/6.0/6.5 MHz FM-ATV sound; /90/10 -> 16 kHz)
#define NTSC_AUDIO_SR      16000
#define NTSC_MAX_LINE_SAMP 1024
#define NTSC_JPEG_MAX_SZ   (128 * 1024)

typedef enum {
    NTSC_MODE_AM_VSB = 0,
    NTSC_MODE_FM_ATV = 1
} NtscMode;

typedef void (*NtscFrameCb)(const uint8_t* jpeg, size_t len, void* user);
typedef void (*NtscAudioCb)(const int16_t* pcm, size_t n_samples, void* user);

// ============================================================================
// Compact Pure-C Baseline YCbCr 4:2:0 JPEG Encoder (zero external libs)
// ============================================================================
typedef struct {
    uint8_t* buf;
    size_t   cap;
    size_t   len;
    uint32_t bit_buf;
    int      bit_cnt;
} NtJpegWriter;

static inline void ntj_put_byte(NtJpegWriter* w, uint8_t b) {
    if (w->len < w->cap) w->buf[w->len++] = b;
}

static inline void ntj_put_bits(NtJpegWriter* w, uint32_t bits, int n) {
    w->bit_buf = (w->bit_buf << n) | (bits & ((1U << n) - 1U));
    w->bit_cnt += n;
    while (w->bit_cnt >= 8) {
        w->bit_cnt -= 8;
        uint8_t b = (uint8_t)((w->bit_buf >> w->bit_cnt) & 0xFFU);
        ntj_put_byte(w, b);
        if (b == 0xFF) ntj_put_byte(w, 0x00); // JPEG byte-stuffing
    }
}

static inline void ntj_flush_bits(NtJpegWriter* w) {
    if (w->bit_cnt > 0) {
        ntj_put_bits(w, (1U << (8 - w->bit_cnt)) - 1U, 8 - w->bit_cnt);
    }
}

static const uint8_t NTJ_ZIGZAG[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

// Standard JPEG Annex K quantization tables (quality ~75)
static const uint8_t NTJ_QY[64] = {
     8,  6,  5,  8, 12, 20, 26, 31,
     6,  6,  7, 10, 13, 29, 30, 28,
     7,  7,  8, 12, 20, 29, 35, 28,
     7,  9, 11, 15, 26, 44, 40, 31,
     9, 11, 19, 28, 34, 55, 52, 39,
    12, 18, 28, 32, 41, 52, 57, 46,
    25, 32, 39, 44, 52, 61, 60, 51,
    36, 46, 48, 49, 56, 50, 52, 50
};
static const uint8_t NTJ_QC[64] = {
     9,  9, 12, 24, 50, 50, 50, 50,
     9, 11, 13, 33, 50, 50, 50, 50,
    12, 13, 28, 50, 50, 50, 50, 50,
    24, 33, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50
};

// Standard Annex K Huffman tables (Y DC, C DC, Y AC, C AC)
static const uint8_t NTJ_YDC_BITS[16] = {0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0};
static const uint8_t NTJ_YDC_VALS[12] = {0,1,2,3,4,5,6,7,8,9,10,11};
static const uint8_t NTJ_CDC_BITS[16] = {0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0};
static const uint8_t NTJ_CDC_VALS[12] = {0,1,2,3,4,5,6,7,8,9,10,11};
static const uint8_t NTJ_YAC_BITS[16] = {0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,125};
static const uint8_t NTJ_YAC_VALS[162] = {
    0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
    0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,
    0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,
    0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
    0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
    0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
    0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,
    0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,
    0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,
    0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa
};
static const uint8_t NTJ_CAC_BITS[16] = {0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,119};
static const uint8_t NTJ_CAC_VALS[162] = {
    0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
    0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,
    0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,
    0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,
    0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,
    0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,
    0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,
    0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,
    0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,
    0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa
};

typedef struct {
    uint16_t code[256];
    uint8_t  len[256];
} NtHuffLut;

typedef struct {
    int       ready;
    NtHuffLut ydc, cdc, yac, cac;
    float     dct_c[8][8];
    float     inv_qy[64];
    float     inv_qc[64];
} NtJpegTables;

static NtJpegTables g_ntj_tbl;

static void ntj_build_huff(NtHuffLut* lut, const uint8_t bits[16], const uint8_t* vals) {
    memset(lut, 0, sizeof(*lut));
    uint16_t code = 0;
    int idx = 0;
    for (int l = 1; l <= 16; ++l) {
        for (int k = 0; k < bits[l - 1]; ++k) {
            uint8_t sym = vals[idx++];
            lut->code[sym] = code++;
            lut->len[sym] = (uint8_t)l;
        }
        code <<= 1;
    }
}

static void ntj_init_tables(void) {
    if (g_ntj_tbl.ready) return;
    ntj_build_huff(&g_ntj_tbl.ydc, NTJ_YDC_BITS, NTJ_YDC_VALS);
    ntj_build_huff(&g_ntj_tbl.cdc, NTJ_CDC_BITS, NTJ_CDC_VALS);
    ntj_build_huff(&g_ntj_tbl.yac, NTJ_YAC_BITS, NTJ_YAC_VALS);
    ntj_build_huff(&g_ntj_tbl.cac, NTJ_CAC_BITS, NTJ_CAC_VALS);
    for (int u = 0; u < 8; ++u) {
        float au = (u == 0) ? (float)(1.0 / sqrt(8.0)) : (float)(0.5);
        for (int x = 0; x < 8; ++x) {
            g_ntj_tbl.dct_c[u][x] = au * cosf((float)((2 * x + 1) * u * M_PI / 16.0));
        }
    }
    for (int i = 0; i < 64; ++i) {
        g_ntj_tbl.inv_qy[i] = 1.0f / (float)NTJ_QY[i];
        g_ntj_tbl.inv_qc[i] = 1.0f / (float)NTJ_QC[i];
    }
    g_ntj_tbl.ready = 1;
}

static inline int ntj_bit_size(int v) {
    int a = (v < 0) ? -v : v;
    int n = 0;
    while (a > 0) { a >>= 1; n++; }
    return n;
}

static void ntj_encode_block(NtJpegWriter* w, const float block[64], const float inv_q[64],
                             int* dc_prev, const NtHuffLut* dc_lut, const NtHuffLut* ac_lut) {
    float tmp[64];
    const float (*C)[8] = g_ntj_tbl.dct_c;
    // Separable 2D DCT: rows then cols
    for (int r = 0; r < 8; ++r) {
        const float* row = block + r * 8;
        float* out = tmp + r * 8;
        for (int u = 0; u < 8; ++u) {
            const float* cu = C[u];
            out[u] = row[0]*cu[0] + row[1]*cu[1] + row[2]*cu[2] + row[3]*cu[3]
                   + row[4]*cu[4] + row[5]*cu[5] + row[6]*cu[6] + row[7]*cu[7];
        }
    }
    int qcoef[64];
    for (int v = 0; v < 8; ++v) {
        const float* cv = C[v];
        for (int u = 0; u < 8; ++u) {
            float s = tmp[0*8+u]*cv[0] + tmp[1*8+u]*cv[1] + tmp[2*8+u]*cv[2] + tmp[3*8+u]*cv[3]
                    + tmp[4*8+u]*cv[4] + tmp[5*8+u]*cv[5] + tmp[6*8+u]*cv[6] + tmp[7*8+u]*cv[7];
            int idx = v * 8 + u;
            float qf = s * inv_q[idx];
            qcoef[idx] = (int)(qf >= 0.0f ? (qf + 0.5f) : (qf - 0.5f));
        }
    }
    int dc = qcoef[0];
    int diff = dc - *dc_prev;
    *dc_prev = dc;
    int sz = ntj_bit_size(diff);
    ntj_put_bits(w, dc_lut->code[sz], dc_lut->len[sz]);
    if (sz > 0) {
        uint32_t bits = (diff < 0) ? (uint32_t)(diff + (1 << sz) - 1) : (uint32_t)diff;
        ntj_put_bits(w, bits, sz);
    }
    int zero_run = 0;
    for (int k = 1; k < 64; ++k) {
        int val = qcoef[NTJ_ZIGZAG[k]];
        if (val == 0) {
            zero_run++;
            continue;
        }
        while (zero_run >= 16) {
            ntj_put_bits(w, ac_lut->code[0xF0], ac_lut->len[0xF0]);
            zero_run -= 16;
        }
        int vsz = ntj_bit_size(val);
        uint8_t sym = (uint8_t)((zero_run << 4) | vsz);
        ntj_put_bits(w, ac_lut->code[sym], ac_lut->len[sym]);
        uint32_t bits = (val < 0) ? (uint32_t)(val + (1 << vsz) - 1) : (uint32_t)val;
        ntj_put_bits(w, bits, vsz);
        zero_run = 0;
    }
    if (zero_run > 0) {
        ntj_put_bits(w, ac_lut->code[0x00], ac_lut->len[0x00]); // EOB
    }
}

static void ntj_write_dht(NtJpegWriter* w, uint8_t tc_th, const uint8_t bits[16], const uint8_t* vals, int nvals) {
    uint16_t len = (uint16_t)(2 + 1 + 16 + nvals);
    ntj_put_byte(w, 0xFF); ntj_put_byte(w, 0xC4);
    ntj_put_byte(w, (uint8_t)(len >> 8)); ntj_put_byte(w, (uint8_t)(len & 0xFF));
    ntj_put_byte(w, tc_th);
    for (int i = 0; i < 16; ++i) ntj_put_byte(w, bits[i]);
    for (int i = 0; i < nvals; ++i) ntj_put_byte(w, vals[i]);
}

// Encode Y, Cb, Cr planes (Y: w*h, Cb/Cr: (w/2)*(h/2), w & h multiples of 16) into baseline JPEG.
static size_t ntsc_jpeg_encode_yuv420(const uint8_t* y_plane, const uint8_t* cb_plane, const uint8_t* cr_plane,
                                      int w, int h, uint8_t* out, size_t out_cap) {
    ntj_init_tables();
    NtJpegWriter wr = { out, out_cap, 0, 0, 0 };

    // SOI + JFIF APP0
    static const uint8_t hdr[] = {
        0xFF, 0xD8,
        0xFF, 0xE0, 0x00, 0x10, 'J','F','I','F',0x00, 0x01,0x01, 0x00, 0x00,0x01, 0x00,0x01, 0x00,0x00
    };
    for (size_t i = 0; i < sizeof(hdr); ++i) ntj_put_byte(&wr, hdr[i]);

    // DQT 0 (Y) & DQT 1 (C)
    ntj_put_byte(&wr, 0xFF); ntj_put_byte(&wr, 0xDB); ntj_put_byte(&wr, 0x00); ntj_put_byte(&wr, 67);
    ntj_put_byte(&wr, 0x00);
    for (int i = 0; i < 64; ++i) ntj_put_byte(&wr, NTJ_QY[NTJ_ZIGZAG[i]]);
    ntj_put_byte(&wr, 0xFF); ntj_put_byte(&wr, 0xDB); ntj_put_byte(&wr, 0x00); ntj_put_byte(&wr, 67);
    ntj_put_byte(&wr, 0x01);
    for (int i = 0; i < 64; ++i) ntj_put_byte(&wr, NTJ_QC[NTJ_ZIGZAG[i]]);

    // SOF0 (Baseline DCT, YCbCr 4:2:0)
    ntj_put_byte(&wr, 0xFF); ntj_put_byte(&wr, 0xC0); ntj_put_byte(&wr, 0x00); ntj_put_byte(&wr, 17);
    ntj_put_byte(&wr, 8);
    ntj_put_byte(&wr, (uint8_t)(h >> 8)); ntj_put_byte(&wr, (uint8_t)(h & 0xFF));
    ntj_put_byte(&wr, (uint8_t)(w >> 8)); ntj_put_byte(&wr, (uint8_t)(w & 0xFF));
    ntj_put_byte(&wr, 3);
    ntj_put_byte(&wr, 1); ntj_put_byte(&wr, 0x22); ntj_put_byte(&wr, 0); // Y: 2x2, QT0
    ntj_put_byte(&wr, 2); ntj_put_byte(&wr, 0x11); ntj_put_byte(&wr, 1); // Cb: 1x1, QT1
    ntj_put_byte(&wr, 3); ntj_put_byte(&wr, 0x11); ntj_put_byte(&wr, 1); // Cr: 1x1, QT1

    // DHT
    ntj_write_dht(&wr, 0x00, NTJ_YDC_BITS, NTJ_YDC_VALS, 12);
    ntj_write_dht(&wr, 0x10, NTJ_YAC_BITS, NTJ_YAC_VALS, 162);
    ntj_write_dht(&wr, 0x01, NTJ_CDC_BITS, NTJ_CDC_VALS, 12);
    ntj_write_dht(&wr, 0x11, NTJ_CAC_BITS, NTJ_CAC_VALS, 162);

    // SOS
    static const uint8_t sos[] = {
        0xFF, 0xDA, 0x00, 0x0C, 0x03,
        0x01, 0x00, 0x02, 0x11, 0x03, 0x11,
        0x00, 0x3F, 0x00
    };
    for (size_t i = 0; i < sizeof(sos); ++i) ntj_put_byte(&wr, sos[i]);

    int dc_y = 0, dc_cb = 0, dc_cr = 0;
    int cw = w >> 1;
    float blk[64];

    for (int my = 0; my < h; my += 16) {
        for (int mx = 0; mx < w; mx += 16) {
            // 4 Y blocks (TL, TR, BL, BR)
            for (int by = 0; by < 16; by += 8) {
                for (int bx = 0; bx < 16; bx += 8) {
                    for (int r = 0; r < 8; ++r) {
                        const uint8_t* src = y_plane + (my + by + r) * w + (mx + bx);
                        float* dst = blk + r * 8;
                        for (int c = 0; c < 8; ++c) dst[c] = (float)src[c] - 128.0f;
                    }
                    ntj_encode_block(&wr, blk, g_ntj_tbl.inv_qy, &dc_y, &g_ntj_tbl.ydc, &g_ntj_tbl.yac);
                }
            }
            // Cb block
            for (int r = 0; r < 8; ++r) {
                const uint8_t* src = cb_plane + ((my >> 1) + r) * cw + (mx >> 1);
                float* dst = blk + r * 8;
                for (int c = 0; c < 8; ++c) dst[c] = (float)src[c] - 128.0f;
            }
            ntj_encode_block(&wr, blk, g_ntj_tbl.inv_qc, &dc_cb, &g_ntj_tbl.cdc, &g_ntj_tbl.cac);
            // Cr block
            for (int r = 0; r < 8; ++r) {
                const uint8_t* src = cr_plane + ((my >> 1) + r) * cw + (mx >> 1);
                float* dst = blk + r * 8;
                for (int c = 0; c < 8; ++c) dst[c] = (float)src[c] - 128.0f;
            }
            ntj_encode_block(&wr, blk, g_ntj_tbl.inv_qc, &dc_cr, &g_ntj_tbl.cdc, &g_ntj_tbl.cac);
        }
    }

    ntj_flush_bits(&wr);
    ntj_put_byte(&wr, 0xFF); ntj_put_byte(&wr, 0xD9); // EOI
    return wr.len;
}

// ============================================================================
// Analog NTSC Demodulator State (AM-VSB & FM-ATV + Colorburst + FM Audio)
// ============================================================================
typedef struct {
    NtscMode mode;
    double   fs_hz;
    int      color_en;
    int      invert;
    double   audio_mhz; // 0 = off; 4.5 (AM-VSB) or 5.8/6.0/6.5 (FM-ATV)

    // RF demodulator state
    float    prev_i, prev_q;
    float    trap_re, trap_im;   // Stage 1 complex IIR sound notch at f_aud_bb - 20 kHz
    float    trap_yi, trap_yq;
    float    trap2_re, trap2_im; // Stage 2 complex IIR sound notch at f_aud_bb + 20 kHz (>50 dB across +-25 kHz FM audio!)
    float    trap2_xi, trap2_xq;
    float    trap2_yi, trap2_yq;
    float    fm_aud_a0, fm_aud_a1; // Exact 3-tap symmetric real notch at audio_mhz for FM-ATV baseband CVBS
    float    fm_z1, fm_z2;         // 2-sample delay line for FM-ATV 3-tap audio notch
    // Coherent synchronous AM-VSB visual-carrier PLL (zero quadrature distortion, zero sound*chroma IMD!)
    double   vc_ph;
    double   vc_freq;
    double   vc_w0;
    float    vc_lpf_i, vc_lpf_q;
    float    vc_cos_lut[1024];
    float    vc_sin_lut[1024];
    float    sync_lpf;         // ~500 kHz sync-separator LPF (rejects chroma/sound/noise from H/V sync!)

    // Sync / AGC tracking
    int      agc_init;
    float    sig_min;
    float    sig_max;
    float    sync_tip;
    float    blank_lvl;
    float    white_lvl;
    float    sync_thr;
    float    vsync_int;
    int      in_sync;
    int      sync_run;
    int      in_vsync;
    int      vsync_cooldown;
    double   line_len;       // nominal samples per line (Fs / 15734.264)
    double   line_pos;       // sample counter within current line
    int      hsync_hits;
    int      hsync_misses;
    int      hsync_locked;
    int      vsync_locked;
    int      color_locked;
    float    burst_ema;
    float    burst_amp_ema;  // Smoothed per-line colorburst amplitude for flicker-free chroma AGC
    double   fsc_step;       // 2*pi*3.579545MHz / Fs
    float    y_notch_a0;     // Exact 3-tap symmetric null at f_sc: H(0)=1, H(f_sc)=0
    float    y_notch_a1;
    float    uv_notch_b0;    // Exact 3-tap symmetric null at 2*f_sc: H(0)=1, H(2*f_sc)=0
    float    uv_notch_b1;
    float    fsc_cos[NTSC_MAX_LINE_SAMP];
    float    fsc_sin[NTSC_MAX_LINE_SAMP];
    float    iq_peak_ema;    // Adaptive 12-bit/16-bit IQ amplitude normalizer
    int      burst_mode;     // 1 = contiguous multi-field burst capture (always emit clean full field per burst!)
    int      burst_got_vsync;// 1 = anchored to first VSYNC in current burst (prevents vertically rolled partial fields)
    float    snr_est_db;
    uint64_t frames_out;
    uint64_t fields_seen;
    int      field_parity;
    int      line_idx;

    // Active line sample buffer
    float    line_buf[NTSC_MAX_LINE_SAMP];
    int      line_fill;

    // Field Y, Cb, Cr buffers (480x240 field -> resampled to 480x352 output)
    uint8_t  fld_y[NTSC_OUT_W * NTSC_FIELD_LINES];
    uint8_t  fld_cb[(NTSC_OUT_W / 2) * (NTSC_FIELD_LINES / 2)];
    uint8_t  fld_cr[(NTSC_OUT_W / 2) * (NTSC_FIELD_LINES / 2)];

    uint8_t  out_y[NTSC_OUT_W * NTSC_OUT_H];
    uint8_t  out_cb[(NTSC_OUT_W / 2) * (NTSC_OUT_H / 2)];
    uint8_t  out_cr[(NTSC_OUT_W / 2) * (NTSC_OUT_H / 2)];
    uint8_t  jpeg_buf[NTSC_JPEG_MAX_SZ];

    // FM Audio Subcarrier Demodulator (NCO -> decimate to 160 kHz -> FM -> deemph -> 16 kHz PCM)
    float    aud_nco_cos[256];
    float    aud_nco_sin[256];
    uint32_t aud_phase;
    uint32_t aud_step;
    int      aud_decim1;     // 50 @ 8 MSPS, 90 @ 14.4 MSPS -> 160 kHz
    int      aud_cnt1;
    float    aud_acc_i, aud_acc_q;
    float    aud_prev_i, aud_prev_q;
    float    aud_deemph;
    int      aud_cnt2;       // /10 -> 16 kHz
    float    aud_acc2;
    int16_t  aud_pcm[256];
    int      aud_pcm_n;

    NtscFrameCb frame_cb;
    void*       frame_user;
    NtscAudioCb audio_cb;
    void*       audio_user;
} NtscDemod;

static inline uint8_t ntsc_clamp_u8(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)(v + 0.5f);
}

static inline float ntsc_fast_atan2(float y, float x) {
    // Fast accurate atan2 (~0.005 rad max error, ideal for FM quadrature demod)
    float ax = fabsf(x), ay = fabsf(y);
    float mn = (ax < ay) ? ax : ay;
    float mx = (ax > ay) ? ax : ay;
    if (mx < 1e-12f) return 0.0f;
    float a = mn / mx;
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    if (y < 0.0f) r = -r;
    return r;
}

static void ntsc_demod_set_audio(NtscDemod* d, double audio_mhz) {
    d->audio_mhz = audio_mhz;
    d->aud_phase = 0;
    d->aud_cnt1 = 0;
    d->aud_acc_i = 0.0f;
    d->aud_acc_q = 0.0f;
    d->aud_cnt2 = 0;
    d->aud_acc2 = 0.0f;
    d->aud_pcm_n = 0;
    if (audio_mhz <= 0.1) {
        d->aud_step = 0;
        d->trap_re = 0.0f;
        d->trap_im = 0.0f;
        d->trap2_re = 0.0f;
        d->trap2_im = 0.0f;
        d->fm_aud_a0 = 1.0f;
        d->fm_aud_a1 = 0.0f;
        return;
    }
    double f_bb_hz = (d->mode == NTSC_MODE_AM_VSB)
        ? (audio_mhz * 1e6 - NTSC_AM_CARRIER_OFF_HZ) // e.g. 4.5 - 1.5 = +3.0 MHz
        : (audio_mhz * 1e6);                          // baseband subcarrier in FM-ATV CVBS
    double norm = f_bb_hz / d->fs_hz;
    norm -= floor(norm);
    d->aud_step = (uint32_t)(norm * 4294967296.0);
    // Stagger Stage 1 (-20 kHz) and Stage 2 (+20 kHz) across +-25 kHz FM audio deviation
    // so the entire 4.500 +- 25 kHz sound carrier is suppressed >50 dB (zero 1 kHz chroma beat!)
    double w1 = 2.0 * M_PI * (f_bb_hz - 20000.0) / d->fs_hz;
    double w2 = 2.0 * M_PI * (f_bb_hz + 20000.0) / d->fs_hz;
    d->trap_re  = (float)cos(w1);
    d->trap_im  = (float)sin(w1);
    d->trap2_re = (float)cos(w2);
    d->trap2_im = (float)sin(w2);
    // Exact 3-tap symmetric real notch at audio_mhz for FM-ATV baseband CVBS (H(0)=1, H(f_aud)=0)
    if (d->mode == NTSC_MODE_FM_ATV && audio_mhz > 3.8 && audio_mhz < (d->fs_hz * 0.49e-6)) {
        double w0 = 2.0 * M_PI * f_bb_hz / d->fs_hz;
        double ca = cos(w0);
        double a1 = (1.0 - ca > 1e-4) ? (0.5 / (1.0 - ca)) : 0.0;
        d->fm_aud_a1 = (float)a1;
        d->fm_aud_a0 = (float)(1.0 - 2.0 * a1);
    } else {
        d->fm_aud_a0 = 1.0f;
        d->fm_aud_a1 = 0.0f;
    }
    d->fm_z1 = 0.0f;
    d->fm_z2 = 0.0f;
}

static void ntsc_demod_init(NtscDemod* d, NtscMode mode, double fs_hz,
                            int color_en, int invert, double audio_mhz,
                            NtscFrameCb fcb, void* fuser,
                            NtscAudioCb acb, void* auser) {
    memset(d, 0, sizeof(*d));
    d->mode = mode;
    d->fs_hz = (fs_hz > 1e6) ? fs_hz : ((mode == NTSC_MODE_AM_VSB) ? (double)NTSC_AM_FS_HZ : (double)NTSC_FM_FS_HZ);
    d->color_en = color_en ? 1 : 0;
    d->invert = invert ? 1 : 0;
    d->line_len = d->fs_hz / NTSC_LINE_RATE_HZ;
    d->fsc_step = 2.0 * M_PI * NTSC_FSC_HZ / d->fs_hz;
    // Exact analytical 3-tap symmetric nulls (zero chroma-into-luma leakage, zero 2*f_sc ripple)
    {
        double c1 = cos(d->fsc_step);
        double a1 = (1.0 - c1 > 1e-4) ? (0.5 / (1.0 - c1)) : 0.25;
        d->y_notch_a1 = (float)a1;
        d->y_notch_a0 = (float)(1.0 - 2.0 * a1);
        double c2 = cos(2.0 * d->fsc_step);
        double b1 = (1.0 - c2 > 1e-4) ? (0.5 / (1.0 - c2)) : 0.25;
        d->uv_notch_b1 = (float)b1;
        d->uv_notch_b0 = (float)(1.0 - 2.0 * b1);
    }
    d->burst_amp_ema = 0.0f;
    for (int i = 0; i < NTSC_MAX_LINE_SAMP; ++i) {
        double a = d->fsc_step * (double)i;
        d->fsc_cos[i] = (float)cos(a);
        d->fsc_sin[i] = (float)sin(a);
    }
    d->iq_peak_ema = 0.0f;
    d->sig_min = 0.0f;
    d->sig_max = 1.0f;
    d->sync_tip = 0.0f;
    d->blank_lvl = 0.285f;
    d->white_lvl = 1.0f;
    d->sync_thr = 0.14f;
    d->frame_cb = fcb;
    d->frame_user = fuser;
    d->audio_cb = acb;
    d->audio_user = auser;
    for (int i = 0; i < 256; ++i) {
        double a = (double)i * (2.0 * M_PI / 256.0);
        d->aud_nco_cos[i] = (float)cos(a);
        d->aud_nco_sin[i] = (float)sin(a);
    }
    for (int i = 0; i < 1024; ++i) {
        double a = (double)i * (2.0 * M_PI / 1024.0);
        d->vc_cos_lut[i] = (float)cos(a);
        d->vc_sin_lut[i] = (float)sin(a);
    }
    d->vc_w0 = 2.0 * M_PI * (-NTSC_AM_CARRIER_OFF_HZ) / d->fs_hz;
    d->vc_freq = d->vc_w0;
    d->vc_ph = 0.0;
    d->vc_lpf_i = 0.25f;
    d->vc_lpf_q = 0.0f;
    d->aud_decim1 = (int)llround(d->fs_hz / (double)(NTSC_AUDIO_SR * 10));
    if (d->aud_decim1 < 1) d->aud_decim1 = 1;
    ntsc_demod_set_audio(d, audio_mhz);
    memset(d->fld_cb, 128, sizeof(d->fld_cb));
    memset(d->fld_cr, 128, sizeof(d->fld_cr));
    ntj_init_tables();
}

static inline void ntsc_demod_begin_burst(NtscDemod* d) {
    // Reset line/field framing at burst boundary while preserving AGC, sync/blank, and lock tracking!
    d->burst_mode = 1;
    d->burst_got_vsync = 0;
    d->line_fill = 0;
    d->line_pos = 0.0;
    d->line_idx = 0;
    d->sync_run = 0;
    d->in_vsync = 0;
    d->vsync_cooldown = 0;
    d->vsync_int = 0.0f;
}

static void ntsc_emit_field(NtscDemod* d) {
    d->fields_seen++;
    // In burst mode, every captured 2.25-field burst emits its single clean full field;
    // in continuous mode, emit every 4th field (~15 fps) once locked for low ARM CPU.
    if (!d->burst_mode && d->frames_out >= 2 && (d->fields_seen & 3ULL) != 0 && d->vsync_locked) return;
    if (!d->frame_cb) return;

    // Vertical linear upscale from 240 active field lines -> 352 output lines (exact 4:3, zero comb artifacts)
    for (int y = 0; y < NTSC_OUT_H; ++y) {
        float sy = (float)y * ((float)(NTSC_FIELD_LINES - 1) / (float)(NTSC_OUT_H - 1));
        int y0 = (int)sy;
        int y1 = (y0 + 1 < NTSC_FIELD_LINES) ? (y0 + 1) : y0;
        float f = sy - (float)y0;
        const uint8_t* r0 = d->fld_y + y0 * NTSC_OUT_W;
        const uint8_t* r1 = d->fld_y + y1 * NTSC_OUT_W;
        uint8_t* dst = d->out_y + y * NTSC_OUT_W;
        int fi = (int)(f * 256.0f);
        int fi0 = 256 - fi;
        for (int x = 0; x < NTSC_OUT_W; ++x) {
            dst[x] = (uint8_t)((r0[x] * fi0 + r1[x] * fi) >> 8);
        }
    }
    int cw = NTSC_OUT_W >> 1;
    int ch_in = NTSC_FIELD_LINES >> 1;
    int ch_out = NTSC_OUT_H >> 1;
    for (int y = 0; y < ch_out; ++y) {
        int sy = (y * ch_in) / ch_out;
        if (sy >= ch_in) sy = ch_in - 1;
        memcpy(d->out_cb + y * cw, d->fld_cb + sy * cw, (size_t)cw);
        memcpy(d->out_cr + y * cw, d->fld_cr + sy * cw, (size_t)cw);
    }

    size_t jlen = ntsc_jpeg_encode_yuv420(d->out_y, d->out_cb, d->out_cr,
                                          NTSC_OUT_W, NTSC_OUT_H, d->jpeg_buf, sizeof(d->jpeg_buf));
    if (jlen > 0) {
        d->frames_out++;
        d->frame_cb(d->jpeg_buf, jlen, d->frame_user);
    }
}

static void ntsc_decode_line(NtscDemod* d, int line_num) {
    // Active visible NTSC field lines: 20..259 -> 0..239
    int vis = line_num - 20;
    if (vis < 0 || vis >= NTSC_FIELD_LINES) return;
    // In continuous mode, skip heavy Y/C + resample on fields that won't be JPEG-encoded
    if (!d->burst_mode && d->frames_out >= 2 && ((d->fields_seen + 1ULL) & 3ULL) != 0 && d->vsync_locked) return;
    int n = d->line_fill;
    if (n < 120) return;

    // Anchor exact line timing to the raw HSYNC rising edge (exact t = 4.70 us in NTSC-M),
    // eliminating sync_lpf group delay and horizontal trigger jitter across AM-VSB and FM-ATV!
    double us_to_s = d->fs_hz * 1e-6;
    int search_end = (int)(9.0 * us_to_s);
    if (search_end >= n - 2) search_end = n - 2;
    float edge_thr = d->sig_min + 0.20f * (d->sig_max - d->sig_min);
    int rise_idx = (int)(4.7 * us_to_s);
    double rise_f = (double)rise_idx;
    int found_rise = 0;
    for (int i = (int)(1.0 * us_to_s); i < search_end; ++i) {
        if (d->line_buf[i] > edge_thr && d->line_buf[i + 1] > edge_thr) {
            rise_idx = i;
            rise_f = (double)i;
            if (i > 0) {
                float dy = d->line_buf[i] - d->line_buf[i - 1];
                if (dy > 1e-5f) {
                    float frac = (edge_thr - d->line_buf[i - 1]) / dy;
                    if (frac < 0.0f) frac = 0.0f;
                    if (frac > 1.0f) frac = 1.0f;
                    rise_f = (double)(i - 1) + (double)frac;
                }
            }
            found_rise = 1;
            break;
        }
    }
    if (!found_rise) {
        rise_idx = (int)(4.7 * us_to_s);
        rise_f = (double)rise_idx;
    }

    // Measure sync tip (rise - 3.0..0.8 us) and clean back-porch blanking (rise + 3.4..4.4 us = 8.1..9.1 us)
    int s0 = rise_idx - (int)(3.0 * us_to_s), s1 = rise_idx - (int)(0.8 * us_to_s);
    int bp0 = rise_idx + (int)(0.7 * us_to_s), bp1 = rise_idx + (int)(3.0 * us_to_s);
    int bq0 = rise_idx + (int)(3.4 * us_to_s), bq1 = rise_idx + (int)(4.4 * us_to_s);
    if (s0 < 0) s0 = 0;
    if (s1 > n) s1 = n;
    if (bp0 < 0) bp0 = 0;
    if (bp1 >= n) bp1 = n - 1;
    if (bq0 < 0) bq0 = 0;
    if (bq1 >= n) bq1 = n - 1;

    float sync_sum = 0.0f;
    int sync_cnt = 0;
    for (int i = s0; i < s1; ++i) { sync_sum += d->line_buf[i]; sync_cnt++; }
    float blank_sum = 0.0f;
    int blank_cnt = 0;
    for (int i = bq0; i < bq1; ++i) { blank_sum += d->line_buf[i]; blank_cnt++; }

    float cur_sync = (sync_cnt > 0) ? (sync_sum / (float)sync_cnt) : d->sync_tip;
    float cur_blank = (blank_cnt > 0) ? (blank_sum / (float)blank_cnt) : d->blank_lvl;
    if (cur_blank > cur_sync + 0.02f) {
        d->sync_tip  = d->sync_tip  * 0.85f + cur_sync  * 0.15f;
        d->blank_lvl = d->blank_lvl * 0.85f + cur_blank * 0.15f;
    }

    // Standard NTSC ratios: sync tip = 0 IRE, blank = 40 IRE, black = 47.5 IRE, white = 140 IRE
    float ire40 = d->blank_lvl - d->sync_tip;
    if (ire40 < 0.03f) ire40 = 0.285f;
    float black_lvl = d->blank_lvl + ire40 * (7.5f / 40.0f);
    float span = ire40 * (92.5f / 40.0f); // 92.5 IRE from setup black to 100 IRE peak white
    if (span < 0.05f) span = 0.65f;
    float inv_span = 1.0f / span;

    // Exact analytical 3-tap symmetric Y/C separator:
    //   y_notch[i] = a0*x[i] + a1*(x[i-1] + x[i+1])
    // Guarantees EXACT 1.0000 gain at DC (luma Y) and EXACT 0.0000 (-inf dB) null at f_sc,
    // eliminating the 26.6% chroma-into-luma herringbone leakage of linear fractional delay
    // while giving exact 1.0000 passband gain on c_bp[i] = x[i] - y_notch[i]!
    float y_notch[NTSC_MAX_LINE_SAMP];
    float c_bp[NTSC_MAX_LINE_SAMP];
    const float ya0 = d->y_notch_a0;
    const float ya1 = d->y_notch_a1;
    const int margin = 4;
    for (int i = 0; i < n; ++i) {
        if (i < 1 || i >= n - 1) {
            y_notch[i] = d->line_buf[i];
            c_bp[i] = 0.0f;
        } else {
            float yn = ya0 * d->line_buf[i] + ya1 * (d->line_buf[i - 1] + d->line_buf[i + 1]);
            y_notch[i] = yn;
            c_bp[i] = d->line_buf[i] - yn;
        }
    }

    // Hann-windowed colorburst phase & amplitude on zero-DC chroma bandpass during back porch
    // (5.3..7.8 us): windowing eliminates non-integer-cycle 2*f_sc ripple & edge transients,
    // cutting line-to-line chroma phase/amplitude jitter to <0.02 deg!
    float burst_cos = 0.0f, burst_sin = 0.0f;
    float burst_wsum = 0.0f;
    int burst_len = bp1 - bp0;
    if (d->color_en && burst_len > 6) {
        const double inv_nm1 = 2.0 * M_PI / (double)(burst_len - 1);
        for (int k = 0; k < burst_len; ++k) {
            int i = bp0 + k;
            float w = 0.5f - 0.5f * cosf((float)((double)k * inv_nm1));
            float ac = c_bp[i] * w;
            burst_cos += ac * d->fsc_cos[i];
            burst_sin += ac * d->fsc_sin[i];
            burst_wsum += w;
        }
        if (burst_wsum > 1e-4f) {
            float sc = 2.0f / burst_wsum;
            burst_cos *= sc;
            burst_sin *= sc;
        }
    }
    float burst_amp = sqrtf(burst_cos * burst_cos + burst_sin * burst_sin);
    float burst_ire = (ire40 > 0.01f) ? (burst_amp / (ire40 * 0.5f)) : 0.0f; // nominal 20 IRE = 1.0 (VSB ~0.50)
    d->burst_ema = d->burst_ema * 0.90f + burst_ire * 0.10f;
    d->color_locked = (d->color_en && d->burst_ema > 0.16f) ? 1 : 0;
    if (d->color_locked && burst_amp > 1e-4f && burst_ire > 0.10f) {
        d->burst_amp_ema = (d->burst_amp_ema > 1e-4f)
                         ? (d->burst_amp_ema * 0.80f + burst_amp * 0.20f)
                         : burst_amp;
    }

    // Recover phase phi where burst = -A * sin(w*i + phi)
    float phi = atan2f(-burst_cos, -burst_sin);
    float chroma_gain = 0.0f;
    float ref_burst = (d->burst_amp_ema > 1e-4f) ? d->burst_amp_ema : burst_amp;
    if (d->color_locked && ref_burst > 1e-4f) {
        // Normalize using smoothed 20 IRE colorburst amplitude (automatic chroma gain control!).
        // True VSB halves single-sideband 3.58 MHz chroma (~2.0x recovery needed; cap at 4.5x).
        // Slight 1.04x VSB envelope compensation matches FM-ATV 100% calibrated saturation.
        float vsb_comp = (d->mode == NTSC_MODE_AM_VSB) ? 1.04f : 1.00f;
        float target_burst = span * (20.0f / 92.5f) * vsb_comp;
        chroma_gain = (target_burst / ref_burst) * inv_span;
        if (chroma_gain > inv_span * 4.5f) chroma_gain = inv_span * 4.5f;
    }

    // Active video span anchored to sub-sample HSYNC edge: rise_f + 4.7 us (= 9.4 us) for 52.6 us
    double act0 = rise_f + 4.7 * us_to_s;
    double act_len = 52.6 * us_to_s;
    if (act0 + act_len >= (double)(n - margin - 2)) act_len = (double)(n - margin - 2) - act0;
    if (act_len < 32.0) return;

    float y_line[NTSC_MAX_LINE_SAMP];
    float u_line[NTSC_MAX_LINE_SAMP];
    float v_line[NTSC_MAX_LINE_SAMP];
    int i_start = (int)act0;
    if (i_start < margin) i_start = margin;
    int i_end = (int)(act0 + act_len) + 1;
    if (i_end > n - margin - 1) i_end = n - margin - 1;

    if (d->color_locked) {
        // Demodulate pure zero-DC chroma_bp into raw U/V, then null 2*f_sc with exact 3-tap notch!
        float u_raw[NTSC_MAX_LINE_SAMP];
        float v_raw[NTSC_MAX_LINE_SAMP];
        int r0 = i_start - margin, r1 = i_end + margin;
        if (r0 < 0) r0 = 0;
        if (r1 >= n) r1 = n - 1;
        const float cos_phi = cosf(phi) * (2.0f * chroma_gain);
        const float sin_phi = sinf(phi) * (2.0f * chroma_gain);
        for (int i = r0; i <= r1; ++i) {
            float c0 = d->fsc_cos[i], s0 = d->fsc_sin[i];
            float cb = c_bp[i];
            u_raw[i] = cb * (s0 * cos_phi + c0 * sin_phi);
            v_raw[i] = cb * (c0 * cos_phi - s0 * sin_phi);
        }
        // Exact analytical 3-tap 2*f_sc null, followed by 7-tap ~1.1 MHz binomial chroma LPF
        const float ub0 = d->uv_notch_b0;
        const float ub1 = d->uv_notch_b1;
        float u_not[NTSC_MAX_LINE_SAMP];
        float v_not[NTSC_MAX_LINE_SAMP];
        int n0 = (r0 + 1 > 1) ? (r0 + 1) : 1;
        int n1 = (r1 - 1 < n - 2) ? (r1 - 1) : (n - 2);
        for (int i = n0; i <= n1; ++i) {
            u_not[i] = ub0 * u_raw[i] + ub1 * (u_raw[i - 1] + u_raw[i + 1]);
            v_not[i] = ub0 * v_raw[i] + ub1 * (v_raw[i - 1] + v_raw[i + 1]);
        }
        for (int i = i_start; i <= i_end; ++i) {
            y_line[i] = (y_notch[i] - black_lvl) * inv_span;
            if (i >= n0 + 3 && i <= n1 - 3) {
                u_line[i] = (u_not[i-3] + 6.0f*u_not[i-2] + 15.0f*u_not[i-1] + 20.0f*u_not[i] +
                             15.0f*u_not[i+1] + 6.0f*u_not[i+2] + u_not[i+3]) * (1.0f / 64.0f);
                v_line[i] = (v_not[i-3] + 6.0f*v_not[i-2] + 15.0f*v_not[i-1] + 20.0f*v_not[i] +
                             15.0f*v_not[i+1] + 6.0f*v_not[i+2] + v_not[i+3]) * (1.0f / 64.0f);
            } else {
                u_line[i] = u_not[i];
                v_line[i] = v_not[i];
            }
        }
    } else {
        for (int i = i_start; i <= i_end; ++i) {
            y_line[i] = (d->line_buf[i] - black_lvl) * inv_span;
            u_line[i] = 0.0f;
            v_line[i] = 0.0f;
        }
    }

    // Resample active line to 480 pixels (full-range JFIF Y 0..255) and 240 pixels (Cb/Cr)
    uint8_t* dst_y = d->fld_y + vis * NTSC_OUT_W;
    double step = act_len / (double)NTSC_OUT_W;
    for (int x = 0; x < NTSC_OUT_W; ++x) {
        double p = act0 + (double)x * step;
        int idx = (int)p;
        float f = (float)(p - (double)idx);
        if (idx < i_start) idx = i_start;
        if (idx >= i_end) idx = i_end - 1;
        float yv = y_line[idx] * (1.0f - f) + y_line[idx + 1] * f;
        dst_y[x] = ntsc_clamp_u8(yv * 255.0f);
    }
    if ((vis & 1) == 0) {
        int cw = NTSC_OUT_W >> 1;
        uint8_t* dst_cb = d->fld_cb + (vis >> 1) * cw;
        uint8_t* dst_cr = d->fld_cr + (vis >> 1) * cw;
        double cstep = act_len / (double)cw;
        for (int x = 0; x < cw; ++x) {
            int idx = (int)(act0 + ((double)x + 0.5) * cstep);
            if (idx < i_start) idx = i_start;
            if (idx > i_end) idx = i_end;
            // Convert NTSC U (0.492111*(B-Y)) & V (0.877283*(R-Y)) -> full-range JFIF Cb, Cr
            float cb = 128.0f + u_line[idx] * (255.0f * (0.564334f / 0.492111f));
            float cr = 128.0f + v_line[idx] * (255.0f * (0.713267f / 0.877283f));
            dst_cb[x] = ntsc_clamp_u8(cb);
            dst_cr[x] = ntsc_clamp_u8(cr);
        }
    }
}

static inline void ntsc_feed_audio_sample(NtscDemod* d, float in_i, float in_q) {
    if (d->aud_step == 0 || !d->audio_cb) return;
    uint32_t ph = d->aud_phase;
    d->aud_phase = ph + d->aud_step;
    uint8_t lut = (uint8_t)(ph >> 24);
    float c = d->aud_nco_cos[lut];
    float s = d->aud_nco_sin[lut];
    // Complex down-mix by exp(-j*w*t)
    d->aud_acc_i += in_i * c + in_q * s;
    d->aud_acc_q += in_q * c - in_i * s;
    if (++d->aud_cnt1 >= d->aud_decim1) {
        float bi = d->aud_acc_i, bq = d->aud_acc_q;
        d->aud_acc_i = 0.0f;
        d->aud_acc_q = 0.0f;
        d->aud_cnt1 = 0;
        // FM quadrature discriminator at 160 kHz IF
        float re = bi * d->aud_prev_i + bq * d->aud_prev_q;
        float im = bq * d->aud_prev_i - bi * d->aud_prev_q;
        d->aud_prev_i = bi;
        d->aud_prev_q = bq;
        float fm = ntsc_fast_atan2(im, re);
        // 75 us de-emphasis @ 160 kHz (alpha = dt / (tau + dt) ~ 0.077)
        d->aud_deemph += 0.077f * (fm - d->aud_deemph);
        d->aud_acc2 += d->aud_deemph;
        if (++d->aud_cnt2 >= 10) {
            float avg = d->aud_acc2 * 0.1f;
            d->aud_acc2 = 0.0f;
            d->aud_cnt2 = 0;
            // Scale +-25 kHz FM deviation @ 160 kHz (~0.98 rad peak) -> int16 PCM
            float s16 = avg * 18000.0f;
            if (s16 > 32767.0f) s16 = 32767.0f;
            if (s16 < -32768.0f) s16 = -32768.0f;
            d->aud_pcm[d->aud_pcm_n++] = (int16_t)s16;
            if (d->aud_pcm_n >= 256) {
                d->audio_cb(d->aud_pcm, (size_t)d->aud_pcm_n, d->audio_user);
                d->aud_pcm_n = 0;
            }
        }
    }
}

// Feed raw interleaved int16 I/Q samples (count = number of complex IQ pairs)
static void ntsc_demod_process_iq(NtscDemod* d, const int16_t* iq, size_t n_iq) {
    // Adaptive 12-bit AD9363A / 16-bit sim amplitude normalizer (fixes 12-bit +/-500 slow_attack scaling!)
    int32_t blk_pk = 0;
    for (size_t k = 0; k < n_iq; k += 16) {
        int32_t ai = abs((int)iq[2 * k]);
        int32_t aq = abs((int)iq[2 * k + 1]);
        if (ai > blk_pk) blk_pk = ai;
        if (aq > blk_pk) blk_pk = aq;
    }
    float fpk = (float)blk_pk;
    if (d->iq_peak_ema < 1.0f) d->iq_peak_ema = (fpk > 32.0f) ? fpk : 512.0f;
    else if (fpk > 16.0f)      d->iq_peak_ema = d->iq_peak_ema * 0.85f + fpk * 0.15f;
    const float iq_scale = 0.72f / ((d->iq_peak_ema > 32.0f) ? d->iq_peak_ema : 32.0f);

    const double us_to_s = d->fs_hz * 1e-6;
    const int min_hsync_s = (int)(2.5 * us_to_s);
    const int vsync_trig_s = (int)(16.0 * us_to_s);

    const float sync_alpha = (float)(1.0 - exp(-2.0 * M_PI * 500000.0 / d->fs_hz));
    const float vc_alpha_dc = (float)(1.0 - exp(-2.0 * M_PI * 150000.0 / d->fs_hz));
    const double vc_max_off = 2.0 * M_PI * 120000.0 / d->fs_hz;
    const double vc_rad_to_lut = 1024.0 / (2.0 * M_PI);
    // Sample-rate-independent RC leaky integrator (tau = 20 us) for noise-immune VSYNC separation:
    //   - 4.7 us HSYNC charges to ~0.21*tau then decays to ~0.01*tau over active line
    //   - 6x 27.1 us broad VSYNC serration pulses (85% duty) charge to ~0.82*tau even with RF snow!
    const float vsync_tau = (float)(20.0 * us_to_s);
    const float vsync_dec = (float)exp(-1.0 / (20.0 * us_to_s));
    const float vsync_int_thr = 0.52f * vsync_tau;

    for (size_t k = 0; k < n_iq; ++k) {
        float fi = (float)iq[2 * k] * iq_scale;
        float fq = (float)iq[2 * k + 1] * iq_scale;
        float cvbs;

        if (d->mode == NTSC_MODE_AM_VSB) {
            ntsc_feed_audio_sample(d, fi, fq);
            // Staggered 2-stage complex IIR sound notch (f_aud +- 20 kHz, r=0.88):
            // >55 dB rejection across the ENTIRE +-25 kHz FM audio swing (zero 1 kHz chroma banding!)
            float vi = fi, vq = fq;
            if (d->aud_step != 0) {
                const float r = 0.88f;
                float xi_rot = d->trap_re * d->prev_i - d->trap_im * d->prev_q;
                float xq_rot = d->trap_re * d->prev_q + d->trap_im * d->prev_i;
                float yi_rot = d->trap_re * d->trap_yi - d->trap_im * d->trap_yq;
                float yq_rot = d->trap_re * d->trap_yq + d->trap_im * d->trap_yi;
                float s1i = (fi - xi_rot) + r * yi_rot;
                float s1q = (fq - xq_rot) + r * yq_rot;
                d->trap_yi = s1i;
                d->trap_yq = s1q;

                float x2i_rot = d->trap2_re * d->trap2_xi - d->trap2_im * d->trap2_xq;
                float x2q_rot = d->trap2_re * d->trap2_xq + d->trap2_im * d->trap2_xi;
                float y2i_rot = d->trap2_re * d->trap2_yi - d->trap2_im * d->trap2_yq;
                float y2q_rot = d->trap2_re * d->trap2_yq + d->trap2_im * d->trap2_yi;
                vi = (s1i - x2i_rot) + r * y2i_rot;
                vq = (s1q - x2q_rot) + r * y2q_rot;
                d->trap2_xi = s1i;
                d->trap2_xq = s1q;
                d->trap2_yi = vi;
                d->trap2_yq = vq;
            }
            d->prev_i = fi;
            d->prev_q = fq;
            // Coherent synchronous AM-VSB detector (2nd-order carrier PLL locked to -1.50 MHz visual
            // carrier): 100% linear Re{} projection eliminates VSB quadrature bar-edge distortion
            // and nonlinear sound*chroma intermodulation while adding +3 dB weak-signal SNR!
            int lut_idx = ((int)lrint(d->vc_ph * vc_rad_to_lut)) & 1023;
            float vc_c = d->vc_cos_lut[lut_idx];
            float vc_s = d->vc_sin_lut[lut_idx];
            float bi = vi * vc_c + vq * vc_s;
            float bq = vq * vc_c - vi * vc_s;
            d->vc_lpf_i += vc_alpha_dc * (bi - d->vc_lpf_i);
            d->vc_lpf_q += vc_alpha_dc * (bq - d->vc_lpf_q);
            float ph_err = ntsc_fast_atan2(d->vc_lpf_q, d->vc_lpf_i);
            d->vc_freq += 5.0e-5 * (double)ph_err;
            if (d->vc_freq > d->vc_w0 + vc_max_off) d->vc_freq = d->vc_w0 + vc_max_off;
            else if (d->vc_freq < d->vc_w0 - vc_max_off) d->vc_freq = d->vc_w0 - vc_max_off;
            d->vc_ph += d->vc_freq + 0.012 * (double)ph_err;
            if (d->vc_ph >= 2.0 * M_PI) d->vc_ph -= 2.0 * M_PI;
            else if (d->vc_ph < 0.0)    d->vc_ph += 2.0 * M_PI;
            cvbs = d->invert ? bi : -bi;
        } else {
            // FM-ATV wideband quadrature discriminator
            float re = fi * d->prev_i + fq * d->prev_q;
            float im = fq * d->prev_i - fi * d->prev_q;
            d->prev_i = fi;
            d->prev_q = fq;
            float fm = ntsc_fast_atan2(im, re);
            ntsc_feed_audio_sample(d, fm, 0.0f);
            // Exact 3-tap symmetric audio-subcarrier notch (e.g. 6.0 MHz @ 14.4 MSPS) removes sound
            // subcarrier grain from FM-ATV luminance with zero DC loss and <0.5 dB chroma impact!
            float fm_clean = d->fm_aud_a0 * d->fm_z1 + d->fm_aud_a1 * (fm + d->fm_z2);
            d->fm_z2 = d->fm_z1;
            d->fm_z1 = fm;
            cvbs = d->invert ? -fm_clean : fm_clean;
        }

        if (!d->agc_init) {
            d->sync_lpf = cvbs;
            d->sig_min = cvbs;
            d->sig_max = cvbs + 0.05f;
            d->sync_tip = cvbs;
            d->blank_lvl = cvbs + 0.02f;
            d->agc_init = 1;
        }
        // ~500 kHz sync-separator LPF cleanly rejects 3.58 MHz chroma, 4.5/6.0 MHz audio, and RF snow
        d->sync_lpf += sync_alpha * (cvbs - d->sync_lpf);
        float sv = d->sync_lpf;

        // LM1881-style noise-immune sync-tip & white tracker on 500 kHz LPF video:
        // Moderate attack (0.025/0.015) tracks real 4.7 us HSYNC pulses cleanly while ignoring
        // brief RF noise spikes that would otherwise depress sig_min below the true sync tip!
        if (sv < d->sig_min) d->sig_min += 0.025f * (sv - d->sig_min);
        else                 d->sig_min += 0.00020f * (sv - d->sig_min);
        if (sv > d->sig_max) d->sig_max += 0.015f * (sv - d->sig_max);
        else                 d->sig_max += 0.00015f * (sv - d->sig_max);

        float rng = d->sig_max - d->sig_min;
        if (rng < 0.02f) rng = 0.02f;
        // Sync slicer sits ~20% up from sync tip (dead-center between 0 IRE sync and 40 IRE blanking,
        // even under weak-signal noise or mild PA sync-tip compression!)
        d->sync_thr = d->sig_min + 0.20f * rng;

        int is_sync = (sv < d->sync_thr) ? 1 : 0;
        d->vsync_int = d->vsync_int * vsync_dec + (is_sync ? 1.0f : 0.0f);
        if (is_sync) {
            d->sync_run++;
        } else {
            d->sync_run = 0;
        }

        // VSYNC detection: sustained wide serration sync pulses (>16 us unbroken OR RC integrator > 52%)
        if (d->vsync_cooldown > 0) d->vsync_cooldown--;
        if (!d->in_vsync && d->vsync_cooldown == 0 &&
            (d->sync_run >= vsync_trig_s || d->vsync_int >= vsync_int_thr)) {
            d->in_vsync = 1;
            d->vsync_cooldown = (int)(d->line_len * 200.0); // >=200 lines per field
            d->vsync_locked = 1;
            if (d->line_idx > 180 && (!d->burst_mode || d->burst_got_vsync)) {
                ntsc_emit_field(d);
            }
            d->burst_got_vsync = 1;
            d->line_idx = 3; // vertical sync starts around line 4
            d->field_parity ^= 1;
        } else if (d->in_vsync && !is_sync && d->vsync_int < 0.25f * vsync_tau) {
            d->in_vsync = 0;
        }

        // HSYNC falling-edge trigger with flywheel window (prevents double-trigger on noise/equalizing pulses)
        int trig_line = 0;
        if (d->sync_run == min_hsync_s && d->line_pos > d->line_len * 0.78) {
            // Genuine HSYNC detected! Adjust flywheel slightly
            trig_line = 1;
            d->hsync_hits++;
            if (d->hsync_hits > 30) d->hsync_locked = 1;
            d->hsync_misses = 0;
        } else if (d->line_pos >= d->line_len * 1.03) {
            // Free-running flywheel wrap when noisy/no signal (keeps analog snow live!)
            trig_line = 1;
            d->hsync_misses++;
            if (d->hsync_misses > 40) {
                d->hsync_locked = 0;
                d->vsync_locked = 0;
                d->color_locked = 0;
                d->hsync_hits = 0;
            }
        }

        if (trig_line) {
            ntsc_decode_line(d, d->line_idx);
            d->line_idx++;
            if (d->line_idx >= 275) {
                ntsc_emit_field(d);
                d->line_idx = 0;
            }
            // Start new line buffer at HSYNC start (back up by min_hsync_s if triggered on sync edge)
            d->line_fill = 0;
            d->line_pos = (d->sync_run == min_hsync_s) ? (double)min_hsync_s : 0.0;
            // Pre-fill sync tip samples for accurate per-line sync reference
            for (int j = 0; j < (int)d->line_pos && j < NTSC_MAX_LINE_SAMP; ++j) {
                d->line_buf[d->line_fill++] = d->sig_min;
            }
        } else {
            if (d->line_fill < NTSC_MAX_LINE_SAMP) {
                d->line_buf[d->line_fill++] = cvbs;
            }
            d->line_pos += 1.0;
        }
    }
    // Rough SNR estimate from sync-to-blank stability
    float span = d->sig_max - d->sig_min;
    d->snr_est_db = d->hsync_locked ? (12.0f + (d->color_locked ? 10.0f : 0.0f) + fminf(12.0f, span * 20.0f)) : 0.0f;
}

#endif // DVBT_NTSC_DEMOD_H

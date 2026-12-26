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
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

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
    // Fast integer AAN 8x8 DCT reciprocal quantization tables (Q20 fixed-point, fits in uint16_t):
    // inv_q_aan[v*8+u] = round(2^20 / (16 * a_v * a_u * Q[v*8+u]))
    // Matches 2D AAN output scale (input << 2 -> row >> 1 -> col = 16 * a_v * a_u * DCT_ortho).
    uint16_t  aan_inv_qy[64];
    uint16_t  aan_inv_qc[64];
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
    static const double AAN_S[8] = {
        1.0,
        1.3870398453221475, // sqrt(2) * cos(1*pi/16)
        1.3065629648763766, // sqrt(2) * cos(2*pi/16)
        1.1758756024193588, // sqrt(2) * cos(3*pi/16)
        1.0,                // sqrt(2) * cos(4*pi/16)
        0.7856949583871022, // sqrt(2) * cos(5*pi/16)
        0.5411961001461970, // sqrt(2) * cos(6*pi/16)
        0.2758993792829430  // sqrt(2) * cos(7*pi/16)
    };
    for (int v = 0; v < 8; ++v) {
        for (int u = 0; u < 8; ++u) {
            int i = v * 8 + u;
            double denom = 16.0 * AAN_S[v] * AAN_S[u];
            long qy = llround(1048576.0 / (denom * (double)NTJ_QY[i]));
            long qc = llround(1048576.0 / (denom * (double)NTJ_QC[i]));
            g_ntj_tbl.aan_inv_qy[i] = (uint16_t)(qy > 65535L ? 65535L : (qy < 1L ? 1L : qy));
            g_ntj_tbl.aan_inv_qc[i] = (uint16_t)(qc > 65535L ? 65535L : (qc < 1L ? 1L : qc));
        }
    }
    g_ntj_tbl.ready = 1;
}

static inline int ntj_bit_size(int v) {
    unsigned int a = (unsigned int)((v < 0) ? -v : v);
    return a ? (32 - __builtin_clz(a)) : 0;
}

// Fast integer 8x8 AAN Forward DCT + symmetric Q20 quantization -> int16_t qcoef[64].
// On ARM Cortex-A9 NEON, processes all 8 rows/cols simultaneously in int16x8_t registers
// using single-cycle VQRDMULH.S16 (~8x faster than naive scalar float matrix DCT!).
static inline void ntj_fdct_quant_8x8(const uint8_t* src, int stride,
                                      const uint16_t inv_q[64], int16_t qcoef[64]) {
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
    const int16x8_t c128 = vdupq_n_s16(128);
    // Load 8x8 uint8 -> (val - 128) << 2 in int16x8_t (range [-512..+508], +2 bits precision!)
    int16x8_t r0 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 0 * stride))), c128), 2);
    int16x8_t r1 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 1 * stride))), c128), 2);
    int16x8_t r2 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 2 * stride))), c128), 2);
    int16x8_t r3 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 3 * stride))), c128), 2);
    int16x8_t r4 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 4 * stride))), c128), 2);
    int16x8_t r5 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 5 * stride))), c128), 2);
    int16x8_t r6 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 6 * stride))), c128), 2);
    int16x8_t r7 = vshlq_n_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(src + 7 * stride))), c128), 2);

#define NTJ_NEON_TRANSPOSE8(a0,a1,a2,a3,a4,a5,a6,a7) do { \
    int16x8x2_t t0_ = vtrnq_s16((a0), (a1)); \
    int16x8x2_t t1_ = vtrnq_s16((a2), (a3)); \
    int16x8x2_t t2_ = vtrnq_s16((a4), (a5)); \
    int16x8x2_t t3_ = vtrnq_s16((a6), (a7)); \
    int32x4x2_t u0_ = vtrnq_s32(vreinterpretq_s32_s16(t0_.val[0]), vreinterpretq_s32_s16(t1_.val[0])); \
    int32x4x2_t u1_ = vtrnq_s32(vreinterpretq_s32_s16(t0_.val[1]), vreinterpretq_s32_s16(t1_.val[1])); \
    int32x4x2_t u2_ = vtrnq_s32(vreinterpretq_s32_s16(t2_.val[0]), vreinterpretq_s32_s16(t3_.val[0])); \
    int32x4x2_t u3_ = vtrnq_s32(vreinterpretq_s32_s16(t2_.val[1]), vreinterpretq_s32_s16(t3_.val[1])); \
    (a0) = vreinterpretq_s16_s32(vcombine_s32(vget_low_s32(u0_.val[0]),  vget_low_s32(u2_.val[0]))); \
    (a1) = vreinterpretq_s16_s32(vcombine_s32(vget_low_s32(u1_.val[0]),  vget_low_s32(u3_.val[0]))); \
    (a2) = vreinterpretq_s16_s32(vcombine_s32(vget_low_s32(u0_.val[1]),  vget_low_s32(u2_.val[1]))); \
    (a3) = vreinterpretq_s16_s32(vcombine_s32(vget_low_s32(u1_.val[1]),  vget_low_s32(u3_.val[1]))); \
    (a4) = vreinterpretq_s16_s32(vcombine_s32(vget_high_s32(u0_.val[0]), vget_high_s32(u2_.val[0]))); \
    (a5) = vreinterpretq_s16_s32(vcombine_s32(vget_high_s32(u1_.val[0]), vget_high_s32(u3_.val[0]))); \
    (a6) = vreinterpretq_s16_s32(vcombine_s32(vget_high_s32(u0_.val[1]), vget_high_s32(u2_.val[1]))); \
    (a7) = vreinterpretq_s16_s32(vcombine_s32(vget_high_s32(u1_.val[1]), vget_high_s32(u3_.val[1]))); \
} while (0)

#define NTJ_NEON_AAN_1D(d0,d1,d2,d3,d4,d5,d6,d7) do { \
    int16x8_t m0_ = vaddq_s16((d0), (d7)); int16x8_t m7_ = vsubq_s16((d0), (d7)); \
    int16x8_t m1_ = vaddq_s16((d1), (d6)); int16x8_t m6_ = vsubq_s16((d1), (d6)); \
    int16x8_t m2_ = vaddq_s16((d2), (d5)); int16x8_t m5_ = vsubq_s16((d2), (d5)); \
    int16x8_t m3_ = vaddq_s16((d3), (d4)); int16x8_t m4_ = vsubq_s16((d3), (d4)); \
    int16x8_t m10_ = vaddq_s16(m0_, m3_); int16x8_t m13_ = vsubq_s16(m0_, m3_); \
    int16x8_t m11_ = vaddq_s16(m1_, m2_); int16x8_t m12_ = vsubq_s16(m1_, m2_); \
    (d0) = vaddq_s16(m10_, m11_); \
    (d4) = vsubq_s16(m10_, m11_); \
    int16x8_t z1_ = vqrdmulhq_n_s16(vaddq_s16(m12_, m13_), 23170); \
    (d2) = vaddq_s16(m13_, z1_); \
    (d6) = vsubq_s16(m13_, z1_); \
    m10_ = vaddq_s16(m4_, m5_); \
    m11_ = vaddq_s16(m5_, m6_); \
    m12_ = vaddq_s16(m6_, m7_); \
    int16x8_t z5_ = vqrdmulhq_n_s16(vsubq_s16(m10_, m12_), 12540); \
    int16x8_t z2_ = vaddq_s16(vqrdmulhq_n_s16(m10_, 17734), z5_); \
    int16x8_t z4_ = vaddq_s16(vaddq_s16(m12_, vqrdmulhq_n_s16(m12_, 10045)), z5_); \
    int16x8_t z3_ = vqrdmulhq_n_s16(m11_, 23170); \
    int16x8_t z11_ = vaddq_s16(m7_, z3_); \
    int16x8_t z13_ = vsubq_s16(m7_, z3_); \
    (d5) = vaddq_s16(z13_, z2_); \
    (d3) = vsubq_s16(z13_, z2_); \
    (d1) = vaddq_s16(z11_, z4_); \
    (d7) = vsubq_s16(z11_, z4_); \
} while (0)

    // Pass 1 (columns of transposed = rows of input), then scale >> 1 to prevent col-pass overflow
    NTJ_NEON_TRANSPOSE8(r0, r1, r2, r3, r4, r5, r6, r7);
    NTJ_NEON_AAN_1D(r0, r1, r2, r3, r4, r5, r6, r7);
    r0 = vrshrq_n_s16(r0, 1); r1 = vrshrq_n_s16(r1, 1);
    r2 = vrshrq_n_s16(r2, 1); r3 = vrshrq_n_s16(r3, 1);
    r4 = vrshrq_n_s16(r4, 1); r5 = vrshrq_n_s16(r5, 1);
    r6 = vrshrq_n_s16(r6, 1); r7 = vrshrq_n_s16(r7, 1);

    // Pass 2 (transpose back -> columns of input)
    NTJ_NEON_TRANSPOSE8(r0, r1, r2, r3, r4, r5, r6, r7);
    NTJ_NEON_AAN_1D(r0, r1, r2, r3, r4, r5, r6, r7);

    // Symmetric Q20 quantization (8 lanes at a time)
    const int16x8_t vzero = vdupq_n_s16(0);
    const uint32x4_t vhalf = vdupq_n_u32(1U << 19);
#define NTJ_NEON_QUANT_ROW(rv, row_idx) do { \
    uint16x8_t ax_ = vreinterpretq_u16_s16(vabsq_s16((rv))); \
    uint16x8_t iq_ = vld1q_u16(inv_q + (row_idx) * 8); \
    uint32x4_t lo_ = vaddq_u32(vmull_u16(vget_low_u16(ax_),  vget_low_u16(iq_)),  vhalf); \
    uint32x4_t hi_ = vaddq_u32(vmull_u16(vget_high_u16(ax_), vget_high_u16(iq_)), vhalf); \
    uint16x8_t mag_ = vshrq_n_u16(vcombine_u16(vshrn_n_u32(lo_, 16), vshrn_n_u32(hi_, 16)), 4); \
    int16x8_t smag_ = vreinterpretq_s16_u16(mag_); \
    int16x8_t qv_ = vbslq_s16(vcltq_s16((rv), vzero), vnegq_s16(smag_), smag_); \
    vst1q_s16(qcoef + (row_idx) * 8, qv_); \
} while (0)
    NTJ_NEON_QUANT_ROW(r0, 0); NTJ_NEON_QUANT_ROW(r1, 1);
    NTJ_NEON_QUANT_ROW(r2, 2); NTJ_NEON_QUANT_ROW(r3, 3);
    NTJ_NEON_QUANT_ROW(r4, 4); NTJ_NEON_QUANT_ROW(r5, 5);
    NTJ_NEON_QUANT_ROW(r6, 6); NTJ_NEON_QUANT_ROW(r7, 7);
#undef NTJ_NEON_QUANT_ROW
#undef NTJ_NEON_AAN_1D
#undef NTJ_NEON_TRANSPOSE8
#else
    int32_t tmp[64];
#define NTJ_MUL_Q15(x, c) (((int32_t)(x) * (c) + 16384) >> 15)
    // Pass 1: rows (input shifted << 2, output shifted >> 1 with rounding)
    for (int r = 0; r < 8; ++r) {
        const uint8_t* p = src + r * stride;
        int32_t d0 = ((int32_t)p[0] - 128) * 4, d1 = ((int32_t)p[1] - 128) * 4;
        int32_t d2 = ((int32_t)p[2] - 128) * 4, d3 = ((int32_t)p[3] - 128) * 4;
        int32_t d4 = ((int32_t)p[4] - 128) * 4, d5 = ((int32_t)p[5] - 128) * 4;
        int32_t d6 = ((int32_t)p[6] - 128) * 4, d7 = ((int32_t)p[7] - 128) * 4;
        int32_t m0 = d0 + d7, m7 = d0 - d7;
        int32_t m1 = d1 + d6, m6 = d1 - d6;
        int32_t m2 = d2 + d5, m5 = d2 - d5;
        int32_t m3 = d3 + d4, m4 = d3 - d4;
        int32_t m10 = m0 + m3, m13 = m0 - m3;
        int32_t m11 = m1 + m2, m12 = m1 - m2;
        int32_t z1 = NTJ_MUL_Q15(m12 + m13, 23170);
        int32_t* o = tmp + r * 8;
        o[0] = (m10 + m11 + 1) >> 1;
        o[4] = (m10 - m11 + 1) >> 1;
        o[2] = (m13 + z1 + 1) >> 1;
        o[6] = (m13 - z1 + 1) >> 1;
        m10 = m4 + m5; m11 = m5 + m6; m12 = m6 + m7;
        int32_t z5 = NTJ_MUL_Q15(m10 - m12, 12540);
        int32_t z2 = NTJ_MUL_Q15(m10, 17734) + z5;
        int32_t z4 = m12 + NTJ_MUL_Q15(m12, 10045) + z5;
        int32_t z3 = NTJ_MUL_Q15(m11, 23170);
        int32_t z11 = m7 + z3, z13 = m7 - z3;
        o[5] = (z13 + z2 + 1) >> 1;
        o[3] = (z13 - z2 + 1) >> 1;
        o[1] = (z11 + z4 + 1) >> 1;
        o[7] = (z11 - z4 + 1) >> 1;
    }
    // Pass 2: columns + symmetric Q20 quantization
    for (int u = 0; u < 8; ++u) {
        int32_t d0 = tmp[0*8+u], d1 = tmp[1*8+u], d2 = tmp[2*8+u], d3 = tmp[3*8+u];
        int32_t d4 = tmp[4*8+u], d5 = tmp[5*8+u], d6 = tmp[6*8+u], d7 = tmp[7*8+u];
        int32_t m0 = d0 + d7, m7 = d0 - d7;
        int32_t m1 = d1 + d6, m6 = d1 - d6;
        int32_t m2 = d2 + d5, m5 = d2 - d5;
        int32_t m3 = d3 + d4, m4 = d3 - d4;
        int32_t m10 = m0 + m3, m13 = m0 - m3;
        int32_t m11 = m1 + m2, m12 = m1 - m2;
        int32_t z1 = NTJ_MUL_Q15(m12 + m13, 23170);
        int32_t col[8];
        col[0] = m10 + m11;
        col[4] = m10 - m11;
        col[2] = m13 + z1;
        col[6] = m13 - z1;
        m10 = m4 + m5; m11 = m5 + m6; m12 = m6 + m7;
        int32_t z5 = NTJ_MUL_Q15(m10 - m12, 12540);
        int32_t z2 = NTJ_MUL_Q15(m10, 17734) + z5;
        int32_t z4 = m12 + NTJ_MUL_Q15(m12, 10045) + z5;
        int32_t z3 = NTJ_MUL_Q15(m11, 23170);
        int32_t z11 = m7 + z3, z13 = m7 - z3;
        col[5] = z13 + z2;
        col[3] = z13 - z2;
        col[1] = z11 + z4;
        col[7] = z11 - z4;
        for (int v = 0; v < 8; ++v) {
            int idx = v * 8 + u;
            int32_t x = col[v];
            uint32_t ax = (uint32_t)(x < 0 ? -x : x);
            int32_t qm = (int32_t)((ax * (uint32_t)inv_q[idx] + (1U << 19)) >> 20);
            qcoef[idx] = (int16_t)(x < 0 ? -qm : qm);
        }
    }
#undef NTJ_MUL_Q15
#endif
}

static void ntj_encode_block_u8(NtJpegWriter* w, const uint8_t* src, int stride,
                                const uint16_t inv_q[64], int* dc_prev,
                                const NtHuffLut* dc_lut, const NtHuffLut* ac_lut) {
    int16_t qcoef[64];
    ntj_fdct_quant_8x8(src, stride, inv_q, qcoef);

    int dc = (int)qcoef[0];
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
        int val = (int)qcoef[NTJ_ZIGZAG[k]];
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

    for (int my = 0; my < h; my += 16) {
        for (int mx = 0; mx < w; mx += 16) {
            // 4 Y blocks (TL, TR, BL, BR) directly from Y plane (zero float copy!)
            ntj_encode_block_u8(&wr, y_plane + (my + 0) * w + (mx + 0), w,
                                g_ntj_tbl.aan_inv_qy, &dc_y, &g_ntj_tbl.ydc, &g_ntj_tbl.yac);
            ntj_encode_block_u8(&wr, y_plane + (my + 0) * w + (mx + 8), w,
                                g_ntj_tbl.aan_inv_qy, &dc_y, &g_ntj_tbl.ydc, &g_ntj_tbl.yac);
            ntj_encode_block_u8(&wr, y_plane + (my + 8) * w + (mx + 0), w,
                                g_ntj_tbl.aan_inv_qy, &dc_y, &g_ntj_tbl.ydc, &g_ntj_tbl.yac);
            ntj_encode_block_u8(&wr, y_plane + (my + 8) * w + (mx + 8), w,
                                g_ntj_tbl.aan_inv_qy, &dc_y, &g_ntj_tbl.ydc, &g_ntj_tbl.yac);
            // Cb & Cr blocks
            ntj_encode_block_u8(&wr, cb_plane + (my >> 1) * cw + (mx >> 1), cw,
                                g_ntj_tbl.aan_inv_qc, &dc_cb, &g_ntj_tbl.cdc, &g_ntj_tbl.cac);
            ntj_encode_block_u8(&wr, cr_plane + (my >> 1) * cw + (mx >> 1), cw,
                                g_ntj_tbl.aan_inv_qc, &dc_cr, &g_ntj_tbl.cdc, &g_ntj_tbl.cac);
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
    int      burst_emitted;  // 1 = clean full field emitted in current burst (early-exit remaining burst samples!)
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
    d->burst_emitted = 0;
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
        if (fi < 0) fi = 0;
        if (fi > 256) fi = 256;
        int fi0 = 256 - fi;
        if (fi == 0) {
            memcpy(dst, r0, NTSC_OUT_W);
        } else if (fi == 256) {
            memcpy(dst, r1, NTSC_OUT_W);
        } else {
            int x = 0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
            const uint8x8_t vfi0 = vdup_n_u8((uint8_t)fi0);
            const uint8x8_t vfi1 = vdup_n_u8((uint8_t)fi);
            for (; x + 8 <= NTSC_OUT_W; x += 8) {
                uint16x8_t acc = vmull_u8(vld1_u8(r0 + x), vfi0);
                acc = vmlal_u8(acc, vld1_u8(r1 + x), vfi1);
                vst1_u8(dst + x, vshrn_n_u16(acc, 8));
            }
#endif
            for (; x < NTSC_OUT_W; ++x) {
                dst[x] = (uint8_t)((r0[x] * fi0 + r1[x] * fi) >> 8);
            }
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
        d->burst_emitted = 1;
        d->frame_cb(d->jpeg_buf, jlen, d->frame_user);
    }
}

static void ntsc_decode_line(NtscDemod* d, int line_num) {
    // Active visible NTSC field lines: 20..259 -> 0..239
    int vis = line_num - 20;
    if (vis < 0 || vis >= NTSC_FIELD_LINES) return;
    // In burst mode while locked, skip decoding discarded partial lines before the first VSYNC
    if (d->burst_mode && d->vsync_locked && !d->burst_got_vsync) return;
    // In continuous mode, skip heavy Y/C + resample on fields that won't be JPEG-encoded
    if (!d->burst_mode && d->frames_out >= 2 && ((d->fields_seen + 1ULL) & 3ULL) != 0 && d->vsync_locked) return;
    int n = d->line_fill;
    if (n < 120) return;

    // Anchor exact line timing to the raw HSYNC rising edge (exact t = 4.70 us in NTSC-M),
    // requiring sync-tip presence first so front-porch samples can NEVER false-trigger rise_idx!
    double us_to_s = d->fs_hz * 1e-6;
    int search_end = (int)(10.0 * us_to_s);
    if (search_end >= n - 2) search_end = n - 2;
    float edge_thr = d->sig_min + 0.20f * (d->sig_max - d->sig_min);
    int rise_idx = (int)(4.7 * us_to_s);
    double rise_f = (double)rise_idx;
    int found_rise = 0;
    int saw_sync = 0;
    for (int i = (int)(0.5 * us_to_s); i < search_end; ++i) {
        if (!saw_sync) {
            if (d->line_buf[i] <= edge_thr) saw_sync = 1;
            continue;
        }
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
    y_notch[0] = d->line_buf[0]; c_bp[0] = 0.0f;
    y_notch[n - 1] = d->line_buf[n - 1]; c_bp[n - 1] = 0.0f;
    {
        int i = 1;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
        const float32x4_t vya0 = vdupq_n_f32(ya0);
        const float32x4_t vya1 = vdupq_n_f32(ya1);
        for (; i + 4 <= n - 1; i += 4) {
            float32x4_t xm = vld1q_f32(d->line_buf + i - 1);
            float32x4_t x0 = vld1q_f32(d->line_buf + i);
            float32x4_t xp = vld1q_f32(d->line_buf + i + 1);
            float32x4_t yn = vmlaq_f32(vmulq_f32(vya0, x0), vya1, vaddq_f32(xm, xp));
            vst1q_f32(y_notch + i, yn);
            vst1q_f32(c_bp + i, vsubq_f32(x0, yn));
        }
#endif
        for (; i < n - 1; ++i) {
            float yn = ya0 * d->line_buf[i] + ya1 * (d->line_buf[i - 1] + d->line_buf[i + 1]);
            y_notch[i] = yn;
            c_bp[i] = d->line_buf[i] - yn;
        }
    }

    // Hann-windowed colorburst phase & amplitude on zero-DC chroma bandpass during back porch
    // (5.3..7.8 us): fast 2nd-order recurrence avoids 30+ cosf() calls per line!
    float burst_cos = 0.0f, burst_sin = 0.0f;
    float burst_wsum = 0.0f;
    int burst_len = bp1 - bp0;
    if (d->color_en && burst_len > 6) {
        const float step_w = (float)(2.0 * M_PI / (double)(burst_len - 1));
        const float c_step = cosf(step_w);
        const float two_c  = 2.0f * c_step;
        float c_prev = c_step; // cos(-step_w)
        float c_curr = 1.0f;   // cos(0)
        for (int k = 0; k < burst_len; ++k) {
            int i = bp0 + k;
            float w = 0.5f - 0.5f * c_curr;
            float c_next = two_c * c_curr - c_prev;
            c_prev = c_curr;
            c_curr = c_next;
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
        {
            int i = r0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
            const float32x4_t vcphi = vdupq_n_f32(cos_phi);
            const float32x4_t vsphi = vdupq_n_f32(sin_phi);
            for (; i + 4 <= r1 + 1; i += 4) {
                float32x4_t c0 = vld1q_f32(d->fsc_cos + i);
                float32x4_t s0 = vld1q_f32(d->fsc_sin + i);
                float32x4_t cb = vld1q_f32(c_bp + i);
                float32x4_t ru = vmlaq_f32(vmulq_f32(s0, vcphi), c0, vsphi);
                float32x4_t rv = vmlsq_f32(vmulq_f32(c0, vcphi), s0, vsphi);
                vst1q_f32(u_raw + i, vmulq_f32(cb, ru));
                vst1q_f32(v_raw + i, vmulq_f32(cb, rv));
            }
#endif
            for (; i <= r1; ++i) {
                float c0 = d->fsc_cos[i], s0 = d->fsc_sin[i];
                float cb = c_bp[i];
                u_raw[i] = cb * (s0 * cos_phi + c0 * sin_phi);
                v_raw[i] = cb * (c0 * cos_phi - s0 * sin_phi);
            }
        }
        // Exact analytical 3-tap 2*f_sc null, followed by 7-tap ~1.1 MHz binomial chroma LPF
        const float ub0 = d->uv_notch_b0;
        const float ub1 = d->uv_notch_b1;
        float u_not[NTSC_MAX_LINE_SAMP];
        float v_not[NTSC_MAX_LINE_SAMP];
        int n0 = (r0 + 1 > 1) ? (r0 + 1) : 1;
        int n1 = (r1 - 1 < n - 2) ? (r1 - 1) : (n - 2);
        {
            int i = n0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
            const float32x4_t vub0 = vdupq_n_f32(ub0);
            const float32x4_t vub1 = vdupq_n_f32(ub1);
            for (; i + 4 <= n1 + 1; i += 4) {
                float32x4_t um = vld1q_f32(u_raw + i - 1);
                float32x4_t u0 = vld1q_f32(u_raw + i);
                float32x4_t up = vld1q_f32(u_raw + i + 1);
                vst1q_f32(u_not + i, vmlaq_f32(vmulq_f32(vub0, u0), vub1, vaddq_f32(um, up)));
                float32x4_t vm = vld1q_f32(v_raw + i - 1);
                float32x4_t v0 = vld1q_f32(v_raw + i);
                float32x4_t vp = vld1q_f32(v_raw + i + 1);
                vst1q_f32(v_not + i, vmlaq_f32(vmulq_f32(vub0, v0), vub1, vaddq_f32(vm, vp)));
            }
#endif
            for (; i <= n1; ++i) {
                u_not[i] = ub0 * u_raw[i] + ub1 * (u_raw[i - 1] + u_raw[i + 1]);
                v_not[i] = ub0 * v_raw[i] + ub1 * (v_raw[i - 1] + v_raw[i + 1]);
            }
        }
        {
            int b0 = (i_start > n0 + 3) ? i_start : (n0 + 3);
            int b1 = (i_end < n1 - 3) ? i_end : (n1 - 3);
            for (int i = i_start; i < b0 && i <= i_end; ++i) {
                y_line[i] = (y_notch[i] - black_lvl) * inv_span;
                u_line[i] = u_not[i];
                v_line[i] = v_not[i];
            }
            int i = b0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
            const float32x4_t vblk = vdupq_n_f32(black_lvl);
            const float32x4_t vinv = vdupq_n_f32(inv_span);
            const float32x4_t vc6  = vdupq_n_f32(6.0f);
            const float32x4_t vc15 = vdupq_n_f32(15.0f);
            const float32x4_t vc20 = vdupq_n_f32(20.0f);
            const float32x4_t vc64 = vdupq_n_f32(1.0f / 64.0f);
            for (; i + 4 <= b1 + 1; i += 4) {
                vst1q_f32(y_line + i, vmulq_f32(vsubq_f32(vld1q_f32(y_notch + i), vblk), vinv));
                float32x4_t us = vaddq_f32(vld1q_f32(u_not + i - 3), vld1q_f32(u_not + i + 3));
                us = vmlaq_f32(us, vc6,  vaddq_f32(vld1q_f32(u_not + i - 2), vld1q_f32(u_not + i + 2)));
                us = vmlaq_f32(us, vc15, vaddq_f32(vld1q_f32(u_not + i - 1), vld1q_f32(u_not + i + 1)));
                us = vmlaq_f32(us, vc20, vld1q_f32(u_not + i));
                vst1q_f32(u_line + i, vmulq_f32(us, vc64));
                float32x4_t vs = vaddq_f32(vld1q_f32(v_not + i - 3), vld1q_f32(v_not + i + 3));
                vs = vmlaq_f32(vs, vc6,  vaddq_f32(vld1q_f32(v_not + i - 2), vld1q_f32(v_not + i + 2)));
                vs = vmlaq_f32(vs, vc15, vaddq_f32(vld1q_f32(v_not + i - 1), vld1q_f32(v_not + i + 1)));
                vs = vmlaq_f32(vs, vc20, vld1q_f32(v_not + i));
                vst1q_f32(v_line + i, vmulq_f32(vs, vc64));
            }
#endif
            for (; i <= b1; ++i) {
                y_line[i] = (y_notch[i] - black_lvl) * inv_span;
                u_line[i] = (u_not[i-3] + 6.0f*u_not[i-2] + 15.0f*u_not[i-1] + 20.0f*u_not[i] +
                             15.0f*u_not[i+1] + 6.0f*u_not[i+2] + u_not[i+3]) * (1.0f / 64.0f);
                v_line[i] = (v_not[i-3] + 6.0f*v_not[i-2] + 15.0f*v_not[i-1] + 20.0f*v_not[i] +
                             15.0f*v_not[i+1] + 6.0f*v_not[i+2] + v_not[i+3]) * (1.0f / 64.0f);
            }
            for (int j = b1 + 1; j <= i_end; ++j) {
                if (j >= i_start) {
                    y_line[j] = (y_notch[j] - black_lvl) * inv_span;
                    u_line[j] = u_not[j];
                    v_line[j] = v_not[j];
                }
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
    // Pre-clamp & convert y_line[i_start..i_end] -> Q4 int16 [0..4080] via ARM NEON so the
    // 480-pixel bilinear horizontal resample runs in pure branchless integer arithmetic!
    int16_t y_q4[NTSC_MAX_LINE_SAMP];
    {
        int i = i_start;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
        const float32x4_t vzero = vdupq_n_f32(0.0f);
        const float32x4_t vmax  = vdupq_n_f32(4080.0f);
        const float32x4_t v4080 = vdupq_n_f32(255.0f * 16.0f);
        for (; i + 4 <= i_end + 1; i += 4) {
            float32x4_t yv = vmulq_f32(vld1q_f32(y_line + i), v4080);
            yv = vminq_f32(vmaxq_f32(yv, vzero), vmax);
            int16x4_t q4 = vmovn_s32(vcvtq_s32_f32(yv));
            vst1_s16(y_q4 + i, q4);
        }
#endif
        for (; i <= i_end; ++i) {
            float yv = y_line[i] * (255.0f * 16.0f);
            if (yv <= 0.0f) y_q4[i] = 0;
            else if (yv >= 4080.0f) y_q4[i] = 4080;
            else y_q4[i] = (int16_t)(yv + 0.5f);
        }
    }
    uint8_t* dst_y = d->fld_y + vis * NTSC_OUT_W;
    uint32_t pos_q16 = (uint32_t)(act0 * 65536.0);
    const uint32_t step_q16 = (uint32_t)((act_len / (double)NTSC_OUT_W) * 65536.0);
    for (int x = 0; x < NTSC_OUT_W; ++x) {
        int idx = (int)(pos_q16 >> 16);
        int f4  = (int)((pos_q16 >> 12) & 15U);
        pos_q16 += step_q16;
        if (idx < i_start) idx = i_start;
        if (idx >= i_end) idx = i_end - 1;
        int y0 = (int)y_q4[idx];
        int y1 = (int)y_q4[idx + 1];
        dst_y[x] = (uint8_t)((y0 * (16 - f4) + y1 * f4 + 128) >> 8);
    }
    if ((vis & 1) == 0) {
        int cw = NTSC_OUT_W >> 1;
        uint8_t* dst_cb = d->fld_cb + (vis >> 1) * cw;
        uint8_t* dst_cr = d->fld_cr + (vis >> 1) * cw;
        const uint32_t cstep_q16 = step_q16 << 1;
        uint32_t cpos_q16 = (uint32_t)((act0 + 0.5 * (act_len / (double)cw)) * 65536.0);
        const float u_to_cb = 255.0f * (0.564334f / 0.492111f);
        const float v_to_cr = 255.0f * (0.713267f / 0.877283f);
        for (int x = 0; x < cw; ++x) {
            int idx = (int)(cpos_q16 >> 16);
            cpos_q16 += cstep_q16;
            if (idx < i_start) idx = i_start;
            if (idx > i_end) idx = i_end;
            dst_cb[x] = ntsc_clamp_u8(128.0f + u_line[idx] * u_to_cb);
            dst_cr[x] = ntsc_clamp_u8(128.0f + v_line[idx] * v_to_cr);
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

static inline void ntsc_s16_to_f32_scaled(const int16_t* src, float* dst, int n, float scale) {
    int i = 0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
    const float32x4_t vsc = vdupq_n_f32(scale);
    for (; i + 8 <= n; i += 8) {
        int16x8_t v = vld1q_s16(src + i);
        float32x4_t lo = vcvtq_f32_s32(vmovl_s16(vget_low_s16(v)));
        float32x4_t hi = vcvtq_f32_s32(vmovl_s16(vget_high_s16(v)));
        vst1q_f32(dst + i,     vmulq_f32(lo, vsc));
        vst1q_f32(dst + i + 4, vmulq_f32(hi, vsc));
    }
#endif
    for (; i < n; ++i) dst[i] = (float)src[i] * scale;
}

// Feed pre-demodulated 16-bit real CVBS samples from FPGA ntsc_rx_dsp (2 samples per 32-bit DMA word).
// Skips all 9.6/14.4 MSPS IQ scaling, complex sound traps, carrier PLL, FM atan2, and audio NCO DSP!
// Runs a 4x-decimated (2.4 / 3.6 MSPS) shift-only zero-multiply sync separator with zero-copy line
// slicing directly out of cvbs_s16[], converting only the 240 active lines via ARM NEON!
static inline void ntsc_demod_process_cvbs(NtscDemod* d, const int16_t* cvbs_s16, size_t n_samp) {
    if (n_samp < 4) return;
    float cvbs_scale;
    if (d->mode == NTSC_MODE_FM_ATV) {
        cvbs_scale = (float)(M_PI / 32768.0); // FPGA CORDIC [-32768..+32767] == [-pi..+pi] rad
    } else {
        int32_t blk_pk = 0;
        for (size_t k = 0; k < n_samp; k += 16) {
            int32_t av = abs((int)cvbs_s16[k]);
            if (av > blk_pk) blk_pk = av;
        }
        float fpk = (float)blk_pk;
        if (d->iq_peak_ema < 1.0f) d->iq_peak_ema = (fpk > 32.0f) ? fpk : 512.0f;
        else if (fpk > 16.0f)      d->iq_peak_ema = d->iq_peak_ema * 0.85f + fpk * 0.15f;
        cvbs_scale = 0.72f / ((d->iq_peak_ema > 32.0f) ? d->iq_peak_ema : 32.0f);
    }

    const double us_to_s  = d->fs_hz * 1e-6;
    const double us_to_s4 = us_to_s * 0.25; // 4x decimated sync rate: 2.4 MSPS (AM) / 3.6 MSPS (FM)
    const int min_hsync4     = (int)(2.5 * us_to_s4);
    const int min_hsync_s    = min_hsync4 * 4;
    const int vsync_trig4    = (int)(16.0 * us_to_s4);
    const int line_win_lo4   = (int)(d->line_len * 0.78 * 0.25);
    const int line_win_hi4   = (int)(d->line_len * 1.03 * 0.25);
    const int vsync_cd_reset = (int)(d->line_len * 200.0 * 0.25);

    // 1-pole leaky integrator with shift=6 (tau = 64 dec4 steps = 26.7 us @ 9.6M, 17.8 us @ 14.4M)
    const int32_t vsync_thr_q16 = 32 << 16; // 50% of tau=64 (HSYNC <= 23%, VSYNC serration ~84%)
    const int32_t vsync_rel_q16 = 16 << 16; // 25% of tau=64

    const double f_to_q12 = 4096.0 / (double)cvbs_scale;
    const float  q12_to_f = cvbs_scale * (1.0f / 4096.0f);
    int32_t rng_min_q12 = (int32_t)llround(0.02 * f_to_q12);
    if (rng_min_q12 < 1) rng_min_q12 = 1;

    if (!d->agc_init) {
        float c0 = (float)cvbs_s16[0] * cvbs_scale;
        d->sync_lpf  = c0;
        d->sig_min   = c0;
        d->sig_max   = c0 + 0.05f;
        d->sync_tip  = c0;
        d->blank_lvl = c0 + 0.02f;
        d->agc_init  = 1;
    }

    double sl_d = (double)d->sync_lpf * f_to_q12;
    double mn_d = (double)d->sig_min  * f_to_q12;
    double mx_d = (double)d->sig_max  * f_to_q12;
    if (sl_d >  1.5e8) sl_d =  1.5e8; else if (sl_d < -1.5e8) sl_d = -1.5e8;
    if (mn_d >  1.5e8) mn_d =  1.5e8; else if (mn_d < -1.5e8) mn_d = -1.5e8;
    if (mx_d >  1.5e8) mx_d =  1.5e8; else if (mx_d < -1.5e8) mx_d = -1.5e8;

    int32_t s_lpf          = (int32_t)llround(sl_d);
    int32_t s_min          = (int32_t)llround(mn_d);
    int32_t s_max          = (int32_t)llround(mx_d);
    int32_t vsync_int_q16  = (int32_t)llround((double)d->vsync_int * 16384.0);
    int     sync_run4      = d->sync_run >> 2;
    int     in_vsync       = d->in_vsync;
    int     vsync_cooldown = d->vsync_cooldown >> 2;
    int     line_idx       = d->line_idx;
    int     line_pos4      = ((int)d->line_pos) >> 2;
    int     hsync_hits     = d->hsync_hits;
    int     hsync_misses   = d->hsync_misses;
    int     hsync_locked   = d->hsync_locked;
    int     vsync_locked   = d->vsync_locked;
    int     burst_mode     = d->burst_mode;
    int     burst_got_vs   = d->burst_got_vsync;
    size_t  line_start_k   = 0;

    int cap_line = (line_idx >= 20 && line_idx < 20 + NTSC_FIELD_LINES &&
                    !(burst_mode && vsync_locked && !burst_got_vs));

    const size_t n4 = n_samp & ~(size_t)3U;
    for (size_t k = 0; k < n4; k += 4) {
        // 4-tap boxcar pre-LPF (nulls 3.58 MHz chroma & 4.5 MHz audio) + 1-pole shift LPF (zero multiplies!)
        int32_t avg4 = (int32_t)cvbs_s16[k] + (int32_t)cvbs_s16[k + 1]
                     + (int32_t)cvbs_s16[k + 2] + (int32_t)cvbs_s16[k + 3];
        int32_t x_q12 = avg4 * 1024;
        s_lpf += (x_q12 - s_lpf) >> 1;
        int32_t sv = s_lpf;

        if (sv < s_min) s_min += (sv - s_min) >> 3;
        else            s_min += (sv - s_min) >> 12;
        if (sv > s_max) s_max += (sv - s_max) >> 3;
        else            s_max += (sv - s_max) >> 12;

        int32_t rng = s_max - s_min;
        if (rng < rng_min_q12) rng = rng_min_q12;
        // 20.3% sync slice threshold: (1/8 + 1/16 + 1/64) * rng — zero multiplies!
        int32_t s_thr = s_min + (rng >> 3) + (rng >> 4) + (rng >> 6);

        int is_sync = (sv < s_thr) ? 1 : 0;
        vsync_int_q16 = vsync_int_q16 - (vsync_int_q16 >> 6) + (is_sync << 16);
        if (is_sync) sync_run4++;
        else         sync_run4 = 0;

        if (vsync_cooldown > 0) vsync_cooldown--;
        if (!in_vsync && vsync_cooldown == 0 &&
            (sync_run4 >= vsync_trig4 || vsync_int_q16 >= vsync_thr_q16)) {
            in_vsync = 1;
            vsync_cooldown = vsync_cd_reset;
            vsync_locked = 1;
            if (line_idx > 180 && (!burst_mode || burst_got_vs)) {
                d->vsync_locked = vsync_locked;
                d->hsync_locked = hsync_locked;
                ntsc_emit_field(d);
                if (burst_mode && d->burst_emitted) break;
            }
            burst_got_vs = 1;
            line_idx = 3;
            d->field_parity ^= 1;
            cap_line = 0;
        } else if (in_vsync && !is_sync && vsync_int_q16 < vsync_rel_q16) {
            in_vsync = 0;
        }

        int trig_line = 0;
        if (sync_run4 == min_hsync4 && line_pos4 > line_win_lo4) {
            trig_line = 1;
            hsync_hits++;
            if (hsync_hits > 30) hsync_locked = 1;
            hsync_misses = 0;
        } else if (line_pos4 >= line_win_hi4) {
            trig_line = 1;
            hsync_misses++;
            if (hsync_misses > 40) {
                hsync_locked = 0;
                vsync_locked = 0;
                d->color_locked = 0;
                hsync_hits = 0;
            }
        }

        if (trig_line) {
            if (cap_line && k > line_start_k) {
                size_t raw_len = k - line_start_k;
                int n_line = (raw_len > (size_t)NTSC_MAX_LINE_SAMP) ? NTSC_MAX_LINE_SAMP : (int)raw_len;
                if (n_line >= 120) {
                    d->sig_min = (float)s_min * q12_to_f;
                    d->sig_max = (float)s_max * q12_to_f;
                    d->vsync_locked = vsync_locked;
                    d->burst_got_vsync = burst_got_vs;
                    d->line_fill = n_line;
                    ntsc_s16_to_f32_scaled(cvbs_s16 + line_start_k, d->line_buf, n_line, cvbs_scale);
                    ntsc_decode_line(d, line_idx);
                }
            }
            line_idx++;
            if (line_idx >= 275) {
                d->vsync_locked = vsync_locked;
                d->hsync_locked = hsync_locked;
                ntsc_emit_field(d);
                line_idx = 0;
            }
            if (burst_mode && d->burst_emitted) break;
            cap_line = (line_idx >= 20 && line_idx < 20 + NTSC_FIELD_LINES &&
                        !(burst_mode && vsync_locked && !burst_got_vs));
            if (sync_run4 == min_hsync4) {
                line_pos4 = min_hsync4;
                size_t back_s = (min_hsync_s > 4) ? (size_t)(min_hsync_s - 4) : 0;
                line_start_k = (k >= back_s) ? (k - back_s) : 0;
            } else {
                line_pos4 = 0;
                line_start_k = k;
            }
        } else {
            line_pos4++;
        }
    }

    d->sync_lpf        = (float)s_lpf * q12_to_f;
    d->sig_min         = (float)s_min * q12_to_f;
    d->sig_max         = (float)s_max * q12_to_f;
    d->sync_thr        = d->sig_min + 0.20f * fmaxf(0.02f, d->sig_max - d->sig_min);
    d->vsync_int       = (float)vsync_int_q16 * (1.0f / 16384.0f);
    d->sync_run        = sync_run4 << 2;
    d->in_vsync        = in_vsync;
    d->vsync_cooldown  = vsync_cooldown << 2;
    d->line_idx        = line_idx;
    d->line_pos        = (double)(line_pos4 << 2);
    d->line_fill       = 0;
    d->hsync_hits      = hsync_hits;
    d->hsync_misses    = hsync_misses;
    d->hsync_locked    = hsync_locked;
    d->vsync_locked    = vsync_locked;
    d->burst_got_vsync = burst_got_vs;

    float span = d->sig_max - d->sig_min;
    d->snr_est_db = d->hsync_locked ? (12.0f + (d->color_locked ? 10.0f : 0.0f) + fminf(12.0f, span * 20.0f)) : 0.0f;
}

#endif // DVBT_NTSC_DEMOD_H

// ============================================================================
// allstar_codecs.h — Standalone Multi-Codec Audio Engine for AllStarLink IAX2
// ============================================================================
// Priority Order (Highest Quality -> Lowest Quality, GSM least preferred):
//   1. SLIN      (0x0040, 'H') : 16-bit Signed Linear 8 kHz PCM (128 kbps, BE)
//   2. ULAW      (0x0004, 'D') : ITU-T G.711 u-law              ( 64 kbps)
//   3. ALAW      (0x0008, 'E') : ITU-T G.711 A-law              ( 64 kbps)
//   4. G726      (0x0800, 'F') : ITU-T G.726-32 RFC 3551        ( 32 kbps)
//   5. G726_AAL2 (0x0010, 'N') : ITU-T G.726-32 AAL2            ( 32 kbps)
//   6. ADPCM     (0x0020, 'G') : Dialogic OKI 4-bit ADPCM       ( 32 kbps)
//   7. GSM       (0x0002, 'C') : ETSI GSM 06.10 Full-Rate       ( 13 kbps)
//
// Zero external runtime dependencies: GSM 06.10 uses vendored TU Berlin libgsm
// (sw/third_party/gsm, permissive license); all others are pure inline C.
// ============================================================================
#ifndef ALLSTAR_CODECS_H
#define ALLSTAR_CODECS_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "third_party/gsm/inc/gsm.h"

// Asterisk / RFC 5456 IAX2 AST_FORMAT_* bitmasks
#define ASL_FMT_GSM       (1U << 1)   // 0x0002 ('C')
#define ASL_FMT_ULAW      (1U << 2)   // 0x0004 ('D')
#define ASL_FMT_ALAW      (1U << 3)   // 0x0008 ('E')
#define ASL_FMT_G726_AAL2 (1U << 4)   // 0x0010 ('N')
#define ASL_FMT_ADPCM     (1U << 5)   // 0x0020 ('G')
#define ASL_FMT_SLIN      (1U << 6)   // 0x0040 ('H')
#define ASL_FMT_G726      (1U << 11)  // 0x0800 ('F')

#define ASL_FMT_ALL_SUPPORTED \
    (ASL_FMT_SLIN | ASL_FMT_ULAW | ASL_FMT_ALAW | ASL_FMT_G726 | \
     ASL_FMT_G726_AAL2 | ASL_FMT_ADPCM | ASL_FMT_GSM)

// IAX2 IE 0x2D (CODEC_PREFS) wire string: highest quality -> GSM last
// ('H'=SLIN, 'D'=ULAW, 'E'=ALAW, 'F'=G726, 'N'=G726_AAL2, 'G'=ADPCM, 'C'=GSM)
#define ASL_IAX_CODEC_PREFS_STR "HDEFNGC"

static inline const char* asl_codec_name(uint32_t fmt) {
    switch (fmt) {
        case ASL_FMT_SLIN:      return "SLIN";
        case ASL_FMT_ULAW:      return "ULAW";
        case ASL_FMT_ALAW:      return "ALAW";
        case ASL_FMT_G726:      return "G726";
        case ASL_FMT_G726_AAL2: return "G726-AAL2";
        case ASL_FMT_ADPCM:     return "ADPCM";
        case ASL_FMT_GSM:       return "GSM";
        case 0:                 return "NONE";
        default:                return "UNSUPPORTED";
    }
}

static inline int asl_codec_kbps(uint32_t fmt) {
    switch (fmt) {
        case ASL_FMT_SLIN:      return 128;
        case ASL_FMT_ULAW:      return 64;
        case ASL_FMT_ALAW:      return 64;
        case ASL_FMT_G726:      return 32;
        case ASL_FMT_G726_AAL2: return 32;
        case ASL_FMT_ADPCM:     return 32;
        case ASL_FMT_GSM:       return 13;
        default:                return 0;
    }
}

static inline int asl_codec_is_supported(uint32_t fmt) {
    return (fmt != 0U) && ((fmt & ASL_FMT_ALL_SUPPORTED) == fmt) && ((fmt & (fmt - 1U)) == 0U);
}

// Pick highest-quality supported codec from a capability bitmask (GSM always last!)
static inline uint32_t asl_codec_pick_best(uint32_t mask) {
    static const uint32_t pref[] = {
        ASL_FMT_SLIN,
        ASL_FMT_ULAW,
        ASL_FMT_ALAW,
        ASL_FMT_G726,
        ASL_FMT_G726_AAL2,
        ASL_FMT_ADPCM,
        ASL_FMT_GSM
    };
    for (size_t i = 0; i < sizeof(pref) / sizeof(pref[0]); ++i) {
        if (mask & pref[i]) return pref[i];
    }
    return 0U;
}

// ============================================================================
// 1. ITU-T G.711 u-law & A-law (8 kSPS, 64 kbps)
// ============================================================================
static inline uint8_t asl_lin2ulaw(int16_t pcm) {
    int sign = (pcm < 0) ? 0x80 : 0;
    int mag  = (pcm < 0) ? -(int)pcm : (int)pcm;
    if (mag > 32635) mag = 32635;
    mag += 0x84;
    int exp = 7;
    for (int mask = 0x4000; (mag & mask) == 0 && exp > 0; --exp, mask >>= 1) {}
    int mant = (mag >> (exp + 3)) & 0x0F;
    return (uint8_t)(~(sign | (exp << 4) | mant));
}

static inline int16_t asl_ulaw2lin(uint8_t u) {
    u = (uint8_t)(~u);
    int sign = (u & 0x80);
    int exp  = (u >> 4) & 0x07;
    int mant = (u & 0x0F);
    int t    = ((mant << 3) + 0x84) << exp;
    t -= 0x84;
    return (int16_t)(sign ? -t : t);
}

static inline uint8_t asl_lin2alaw(int16_t pcm) {
    int mask = (pcm >= 0) ? 0xD5 : 0x55;
    int mag  = (pcm >= 0) ? (int)pcm : (-(int)pcm - 1);
    if (mag < 0) mag = 0;
    if (mag > 32767) mag = 32767;
    int seg = 0;
    static const int seg_end[8] = {0xFF, 0x1FF, 0x3FF, 0x7FF, 0xFFF, 0x1FFF, 0x3FFF, 0x7FFF};
    while (seg < 8 && mag > seg_end[seg]) ++seg;
    if (seg >= 8) return (uint8_t)(0x7F ^ mask);
    int aval = seg << 4;
    if (seg < 2) aval |= (mag >> 4) & 0x0F;
    else         aval |= (mag >> (seg + 3)) & 0x0F;
    return (uint8_t)(aval ^ mask);
}

static inline int16_t asl_alaw2lin(uint8_t a) {
    a ^= 0x55;
    int t   = (a & 0x0F) << 4;
    int seg = (a & 0x70) >> 4;
    switch (seg) {
        case 0: t += 8; break;
        case 1: t += 0x108; break;
        default: t += 0x108; t <<= (seg - 1); break;
    }
    return (int16_t)((a & 0x80) ? t : -t);
}

// ============================================================================
// 2. Dialogic OKI ADPCM (Asterisk AST_FORMAT_ADPCM, 32 kbps, high nibble first)
// ============================================================================
typedef struct {
    int ssindex;
    int signal;
} AslAdpcmState;

static inline void asl_adpcm_init(AslAdpcmState* st) {
    st->ssindex = 0;
    st->signal  = 0;
}

static const int16_t ASL_OKI_STEPS[49] = {
    16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253,
    279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876,
    963, 1060, 1166, 1282, 1411, 1552
};
static const int8_t ASL_OKI_INDSFT[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8
};

static inline int16_t asl_adpcm_decode_nib(uint8_t code, AslAdpcmState* st) {
    int ss = ASL_OKI_STEPS[st->ssindex];
    int diff = ss >> 3;
    if (code & 4) diff += ss;
    if (code & 2) diff += ss >> 1;
    if (code & 1) diff += ss >> 2;
    if (code & 8) st->signal -= diff;
    else          st->signal += diff;
    if (st->signal > 2047)  st->signal = 2047;
    if (st->signal < -2048) st->signal = -2048;
    st->ssindex += ASL_OKI_INDSFT[code & 0x0F];
    if (st->ssindex < 0)  st->ssindex = 0;
    if (st->ssindex > 48) st->ssindex = 48;
    return (int16_t)(st->signal << 4);
}

static inline uint8_t asl_adpcm_encode_smp(int16_t pcm, AslAdpcmState* st) {
    int ss = ASL_OKI_STEPS[st->ssindex];
    int diff = (pcm >> 4) - st->signal;
    uint8_t code = 0;
    if (diff < 0) { code = 8; diff = -diff; }
    int q = ss;
    if (diff >= q) { code |= 4; diff -= q; }
    q >>= 1;
    if (diff >= q) { code |= 2; diff -= q; }
    q >>= 1;
    if (diff >= q) { code |= 1; }
    (void)asl_adpcm_decode_nib(code, st);
    return code;
}

// ============================================================================
// 3. ITU-T G.726-32 ADPCM (4-bit, 32 kbps — CCITT reference algorithm)
//    Supports both RFC 3551 (low nibble first) and AAL2 (high nibble first).
// ============================================================================
typedef struct {
    int yl;      // Locked/steady-state step size (32..32767 scaled)
    int yu;      // Unlocked/fast step size
    int dms;     // Short-term average of F(I)
    int dml;     // Long-term average of F(I)
    int ap;      // Step-size adaptation weighting
    int a[2];    // 2nd-order pole predictor coefficients
    int b[6];    // 6th-order zero predictor coefficients
    int pk[2];   // Previous signs of dq + sez
    int dq[6];   // Previous quantized differences (float rep)
    int sr[2];   // Previous reconstructed signals (float rep)
    int td;      // Delayed tone detect
} AslG726State;

static inline void asl_g726_init(AslG726State* s) {
    memset(s, 0, sizeof(*s));
    s->yl = 34816;
    s->yu = 544;
    for (int i = 0; i < 6; ++i) s->dq[i] = 32;
    for (int i = 0; i < 2; ++i) s->sr[i] = 32;
}

static inline int asl_g726_quan(int val, const int* tbl, int sz) {
    int i;
    for (i = 0; i < sz; ++i) {
        if (val < tbl[i]) break;
    }
    return i;
}

static inline int asl_g726_fmult(int an, int srn) {
    static const int p2[15] = {1,2,4,8,16,32,64,128,256,512,1024,2048,4096,8192,16384};
    int anmag = (an > 0) ? an : ((-an) & 0x1FFF);
    int anexp = asl_g726_quan(anmag, p2, 15) - 6;
    int anmant = (anmag == 0) ? 32 : ((anexp >= 0) ? (anmag >> anexp) : (anmag << -anexp));
    int wanexp = anexp + ((srn >> 6) & 0x0F) - 13;
    int wanmant = (anmant * (srn & 0x3F) + 0x30) >> 4;
    int retval = (wanexp >= 0) ? ((wanmant << wanexp) & 0x7FFF) : (wanmant >> -wanexp);
    return (((an ^ srn) < 0) ? -retval : retval);
}

static inline int asl_g726_pred_zero(const AslG726State* s) {
    int sezi = asl_g726_fmult(s->b[0] >> 2, s->dq[0]);
    for (int i = 1; i < 6; ++i) sezi += asl_g726_fmult(s->b[i] >> 2, s->dq[i]);
    return sezi;
}

static inline int asl_g726_pred_pole(const AslG726State* s) {
    return asl_g726_fmult(s->a[1] >> 2, s->sr[1]) + asl_g726_fmult(s->a[0] >> 2, s->sr[0]);
}

static inline int asl_g726_step_size(const AslG726State* s) {
    if (s->ap >= 256) return s->yu;
    int y = s->yl >> 6;
    int dif = s->yu - y;
    int al = s->ap >> 2;
    if (dif > 0) y += (dif * al) >> 6;
    else if (dif < 0) y += (dif * al + 0x3F) >> 6;
    return y;
}

static inline int asl_g726_reconstruct(int sign, int dqln, int y) {
    int dql = dqln + (y >> 2);
    if (dql < 0) return (sign) ? -0x8000 : 0;
    int dex = (dql >> 7) & 15;
    int dqt = 128 + (dql & 127);
    int dq  = (dqt << 7) >> (14 - dex);
    return (sign) ? (dq - 0x8000) : dq;
}

static inline void asl_g726_update(int y, int wi, int fi, int dq, int sr, int dqsez, AslG726State* s) {
    static const int p2[15] = {1,2,4,8,16,32,64,128,256,512,1024,2048,4096,8192,16384};
    int mag = dq & 0x7FFF;
    int dq0 = (mag == 0) ? ((dq >= 0) ? 0x20 : 0xFC20) : 0;
    if (mag != 0) {
        int exp = asl_g726_quan(mag, p2, 15);
        dq0 = (dq >= 0) ? ((exp << 6) + ((mag << 6) >> exp))
                        : ((exp << 6) + ((mag << 6) >> exp) - 0x400);
    }
    int pk0 = (dqsez < 0) ? 1 : 0;
    int sigpk = (dqsez == 0) ? 1 : 0;
    int tr = (s->td == 1 && mag > 2972) ? 1 : 0;

    int yu = y + ((wi - y) >> 5);
    if (yu < 544) yu = 544;
    else if (yu > 5120) yu = 5120;
    s->yu = yu;
    s->yl += yu + ((-s->yl) >> 6);

    int a2p = 0;
    if (tr == 1) {
        s->a[0] = s->a[1] = 0;
        for (int i = 0; i < 6; ++i) s->b[i] = 0;
    } else {
        int pks1 = pk0 ^ s->pk[0];
        a2p = s->a[1] - (s->a[1] >> 7);
        if (dqsez != 0) {
            int fa1 = (pks1) ? s->a[0] : -s->a[0];
            if (fa1 < -8191) a2p -= 0x100;
            else if (fa1 > 8191) a2p += 0xFF;
            else a2p += fa1 >> 5;
            if (pk0 ^ s->pk[1]) {
                if (a2p <= -12160) a2p = -12288;
                else if (a2p >= 12416) a2p = 12288;
                else a2p -= 0x80;
            } else {
                if (a2p <= -12416) a2p = -12288;
                else if (a2p >= 12160) a2p = 12288;
                else a2p += 0x80;
            }
        }
        s->a[1] = a2p;
        s->a[0] -= s->a[0] >> 8;
        if (dqsez != 0) {
            if (pks1 == 0) s->a[0] += 192;
            else           s->a[0] -= 192;
        }
        int a1ul = 15360 - a2p;
        if (s->a[0] < -a1ul) s->a[0] = -a1ul;
        else if (s->a[0] > a1ul) s->a[0] = a1ul;
        for (int i = 0; i < 6; ++i) {
            s->b[i] -= s->b[i] >> 8;
            if (dq & 0x7FFF) {
                if ((dq ^ s->dq[i]) >= 0) s->b[i] += 128;
                else                      s->b[i] -= 128;
            }
        }
    }
    for (int i = 5; i > 0; --i) s->dq[i] = s->dq[i - 1];
    s->dq[0] = dq0;
    int srmag = (sr < 0) ? (-sr) : sr;
    int sr0;
    if (srmag == 0) {
        sr0 = 0x20;
    } else if (srmag > 32767) {
        sr0 = (sr < 0) ? 0xFBFF : 0x3FF;
    } else {
        int exp = asl_g726_quan(srmag, p2, 15);
        sr0 = (exp << 6) + ((srmag << 6) >> exp);
        if (sr < 0) sr0 = sr0 - 0x400;
    }
    s->sr[1] = s->sr[0];
    s->sr[0] = sr0;
    s->pk[1] = s->pk[0];
    s->pk[0] = pk0;
    s->td = (tr == 1) ? 0 : ((a2p < -11776) ? 1 : 0);
    s->dms += (fi - s->dms) >> 5;
    s->dml += (((fi << 2) - s->dml) >> 7);
    if (tr == 1) s->ap = 256;
    else if (y < 1536) s->ap += (0x200 - s->ap) >> 4;
    else if (s->td == 1) s->ap += (0x200 - s->ap) >> 4;
    else if (abs((s->dms << 2) - s->dml) >= (s->dml >> 3)) s->ap += (0x200 - s->ap) >> 4;
    else s->ap += (-s->ap) >> 4;
    (void)sigpk;
}

static inline uint8_t asl_g726_encode_smp(int16_t sl, AslG726State* s) {
    static const int qtab[7] = {-124, 80, 178, 246, 300, 349, 400};
    static const int dqlntab[16] = {-2048,4,135,213,273,323,373,425,425,373,323,273,213,135,4,-2048};
    static const int witab[16]   = {-12,18,41,64,112,198,355,1122,1122,355,198,112,64,41,18,-12};
    static const int fitab[16]   = {0,0,0,0x200,0x200,0x200,0x600,0xE00,0xE00,0x600,0x200,0x200,0x200,0,0,0};
    static const int p2[15]      = {1,2,4,8,16,32,64,128,256,512,1024,2048,4096,8192,16384};

    int sezi = asl_g726_pred_zero(s);
    int sez  = sezi >> 1;
    int se   = (sezi + asl_g726_pred_pole(s)) >> 1;
    int d    = (sl >> 2) - se; // 14-bit linear dynamic range
    int y    = asl_g726_step_size(s);

    int dqm  = abs(d);
    int exp  = asl_g726_quan(dqm >> 1, p2, 15);
    int mant = ((dqm << 7) >> exp) & 0x7F;
    int dl   = (exp << 7) + mant;
    int dln  = dl - (y >> 2);
    int i    = asl_g726_quan(dln, qtab, 7);
    if (d < 0) i = 15 - i;
    else if (i == 0) i = 15;

    int dq = asl_g726_reconstruct(i & 8, dqlntab[i], y);
    int sr = (dq < 0) ? (se - (dq & 0x3FFF)) : (se + dq);
    int dqsez = sr + sez - se;
    asl_g726_update(y, witab[i] << 5, fitab[i], dq, sr, dqsez, s);
    return (uint8_t)(i & 0x0F);
}

static inline int16_t asl_g726_decode_nib(uint8_t code, AslG726State* s) {
    static const int dqlntab[16] = {-2048,4,135,213,273,323,373,425,425,373,323,273,213,135,4,-2048};
    static const int witab[16]   = {-12,18,41,64,112,198,355,1122,1122,355,198,112,64,41,18,-12};
    static const int fitab[16]   = {0,0,0,0x200,0x200,0x200,0x600,0xE00,0xE00,0x600,0x200,0x200,0x200,0,0,0};

    int i    = code & 0x0F;
    int sezi = asl_g726_pred_zero(s);
    int sez  = sezi >> 1;
    int se   = (sezi + asl_g726_pred_pole(s)) >> 1;
    int y    = asl_g726_step_size(s);
    int dq   = asl_g726_reconstruct(i & 8, dqlntab[i], y);
    int sr   = (dq < 0) ? (se - (dq & 0x3FFF)) : (se + dq);
    int dqsez = sr - se + sez;
    asl_g726_update(y, witab[i] << 5, fitab[i], dq, sr, dqsez, s);
    int out = sr << 2;
    if (out > 32767)  out = 32767;
    if (out < -32768) out = -32768;
    return (int16_t)out;
}

// ============================================================================
// 4. Unified Per-Peer Multi-Codec Context (Encode & Decode 20 ms = 160 samples)
// ============================================================================
typedef struct {
    AslAdpcmState adpcm_enc;
    AslAdpcmState adpcm_dec;
    AslG726State  g726_enc;
    AslG726State  g726_dec;
    gsm           gsm_enc;
    gsm           gsm_dec;
} AslCodecCtx;

static inline void asl_codec_ctx_init(AslCodecCtx* ctx) {
    memset(ctx, 0, sizeof(*ctx));
    asl_adpcm_init(&ctx->adpcm_enc);
    asl_adpcm_init(&ctx->adpcm_dec);
    asl_g726_init(&ctx->g726_enc);
    asl_g726_init(&ctx->g726_dec);
}

static inline void asl_codec_ctx_destroy(AslCodecCtx* ctx) {
    if (!ctx) return;
    if (ctx->gsm_enc) { gsm_destroy(ctx->gsm_enc); ctx->gsm_enc = NULL; }
    if (ctx->gsm_dec) { gsm_destroy(ctx->gsm_dec); ctx->gsm_dec = NULL; }
}

// Encode nsamples (normally 160 = 20 ms @ 8 kHz) into wire payload for `fmt`.
// Returns encoded byte length, or -1 if codec unsupported.
static inline int asl_codec_encode(AslCodecCtx* ctx, uint32_t fmt,
                                   const int16_t* pcm, int nsamples,
                                   uint8_t* out, int out_cap) {
    if (!ctx || !pcm || !out || nsamples <= 0) return -1;
    switch (fmt) {
        case ASL_FMT_SLIN: {
            int need = nsamples * 2;
            if (need > out_cap) return -1;
            for (int i = 0; i < nsamples; ++i) {
                uint16_t v = (uint16_t)pcm[i];
                out[2 * i]     = (uint8_t)(v >> 8);   // RFC 5456 network big-endian!
                out[2 * i + 1] = (uint8_t)(v & 0xFF);
            }
            return need;
        }
        case ASL_FMT_ULAW: {
            if (nsamples > out_cap) return -1;
            for (int i = 0; i < nsamples; ++i) out[i] = asl_lin2ulaw(pcm[i]);
            return nsamples;
        }
        case ASL_FMT_ALAW: {
            if (nsamples > out_cap) return -1;
            for (int i = 0; i < nsamples; ++i) out[i] = asl_lin2alaw(pcm[i]);
            return nsamples;
        }
        case ASL_FMT_G726: {
            int pairs = nsamples / 2;
            if (pairs > out_cap) return -1;
            for (int i = 0; i < pairs; ++i) {
                uint8_t n0 = asl_g726_encode_smp(pcm[2 * i],     &ctx->g726_enc);
                uint8_t n1 = asl_g726_encode_smp(pcm[2 * i + 1], &ctx->g726_enc);
                out[i] = (uint8_t)((n1 << 4) | (n0 & 0x0F)); // RFC 3551: low nibble first
            }
            return pairs;
        }
        case ASL_FMT_G726_AAL2: {
            int pairs = nsamples / 2;
            if (pairs > out_cap) return -1;
            for (int i = 0; i < pairs; ++i) {
                uint8_t n0 = asl_g726_encode_smp(pcm[2 * i],     &ctx->g726_enc);
                uint8_t n1 = asl_g726_encode_smp(pcm[2 * i + 1], &ctx->g726_enc);
                out[i] = (uint8_t)((n0 << 4) | (n1 & 0x0F)); // AAL2: high nibble first
            }
            return pairs;
        }
        case ASL_FMT_ADPCM: {
            int pairs = nsamples / 2;
            if (pairs > out_cap) return -1;
            for (int i = 0; i < pairs; ++i) {
                uint8_t n0 = asl_adpcm_encode_smp(pcm[2 * i],     &ctx->adpcm_enc);
                uint8_t n1 = asl_adpcm_encode_smp(pcm[2 * i + 1], &ctx->adpcm_enc);
                out[i] = (uint8_t)((n0 << 4) | (n1 & 0x0F)); // Asterisk Dialogic: high nibble first
            }
            return pairs;
        }
        case ASL_FMT_GSM: {
            if (nsamples != 160 || out_cap < 33) return -1;
            if (!ctx->gsm_enc) {
                ctx->gsm_enc = gsm_create();
                if (!ctx->gsm_enc) return -1;
            }
            gsm_signal tmp[160];
            for (int i = 0; i < 160; ++i) tmp[i] = (gsm_signal)pcm[i];
            gsm_encode(ctx->gsm_enc, tmp, (gsm_byte*)out);
            return 33;
        }
        default:
            return -1;
    }
}

// Decode wire payload for `fmt` into 8 kSPS signed 16-bit PCM.
// Returns decoded sample count, or -1 if codec unsupported.
static inline int asl_codec_decode(AslCodecCtx* ctx, uint32_t fmt,
                                   const uint8_t* in, int in_len,
                                   int16_t* pcm_out, int max_samples) {
    if (!ctx || !in || !pcm_out || in_len <= 0) return -1;
    switch (fmt) {
        case ASL_FMT_SLIN: {
            int n = in_len / 2;
            if (n > max_samples) n = max_samples;
            for (int i = 0; i < n; ++i) {
                pcm_out[i] = (int16_t)(((uint16_t)in[2 * i] << 8) | in[2 * i + 1]);
            }
            return n;
        }
        case ASL_FMT_ULAW: {
            int n = (in_len < max_samples) ? in_len : max_samples;
            for (int i = 0; i < n; ++i) pcm_out[i] = asl_ulaw2lin(in[i]);
            return n;
        }
        case ASL_FMT_ALAW: {
            int n = (in_len < max_samples) ? in_len : max_samples;
            for (int i = 0; i < n; ++i) pcm_out[i] = asl_alaw2lin(in[i]);
            return n;
        }
        case ASL_FMT_G726: {
            int n = 0;
            for (int i = 0; i < in_len && n + 2 <= max_samples; ++i) {
                pcm_out[n++] = asl_g726_decode_nib(in[i] & 0x0F, &ctx->g726_dec);
                pcm_out[n++] = asl_g726_decode_nib((in[i] >> 4) & 0x0F, &ctx->g726_dec);
            }
            return n;
        }
        case ASL_FMT_G726_AAL2: {
            int n = 0;
            for (int i = 0; i < in_len && n + 2 <= max_samples; ++i) {
                pcm_out[n++] = asl_g726_decode_nib((in[i] >> 4) & 0x0F, &ctx->g726_dec);
                pcm_out[n++] = asl_g726_decode_nib(in[i] & 0x0F, &ctx->g726_dec);
            }
            return n;
        }
        case ASL_FMT_ADPCM: {
            int n = 0;
            for (int i = 0; i < in_len && n + 2 <= max_samples; ++i) {
                pcm_out[n++] = asl_adpcm_decode_nib((in[i] >> 4) & 0x0F, &ctx->adpcm_dec);
                pcm_out[n++] = asl_adpcm_decode_nib(in[i] & 0x0F, &ctx->adpcm_dec);
            }
            return n;
        }
        case ASL_FMT_GSM: {
            if (!ctx->gsm_dec) {
                ctx->gsm_dec = gsm_create();
                if (!ctx->gsm_dec) return -1;
            }
            int total = 0;
            for (int off = 0; off + 33 <= in_len && total + 160 <= max_samples; off += 33) {
                gsm_signal tmp[160];
                if (gsm_decode(ctx->gsm_dec, (gsm_byte*)(in + off), tmp) != 0) break;
                for (int k = 0; k < 160; ++k) pcm_out[total + k] = (int16_t)tmp[k];
                total += 160;
            }
            return total;
        }
        default:
            return -1;
    }
}

#endif // ALLSTAR_CODECS_H

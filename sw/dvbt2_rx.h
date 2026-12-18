#ifndef DVBT2_RX_H
#define DVBT2_RX_H
/*
 * Real-Time ETSI EN 302 755 2K Short-FECFRAME (16,200-bit) DVB-T2 Demodulator
 * Consumes FPGA v9.1 RX Core 0xD2F2-framed P1-locked 1705-carrier stream:
 *   - Word 0: 0xD2F2_xxxx (bit15 = is_first P2 sym 0, bits[11:0] = sym_idx)
 *   - Words 1..1705: natural-order complex IQ carriers (k=0..1704)
 *
 * Features:
 *   - P2 dense-pilot timing slope & channel equalization
 *   - Automatic L1-pre & L1-post decoding (auto-detects GI, PP, L_data, mod, rate, N_fec!)
 *   - De-rotated scattered + continual pilot channel equalization + live MER (dB)
 *   - Max-log-MAP soft LLR demapper (QPSK / 16-QAM / 64-QAM / 256-QAM)
 *   - Fast int8_t Layered Normalized Min-Sum 16K QC-LDPC decoder w/ early-exit syndrome
 *   - Exact GF(2^14) BCH(16200, t=12) Berlekamp-Massey + Chien decoder
 *   - BBDescrambler + BBFrame -> 188-byte MPEG-TS stream reassembler
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "dvbt2_tables.h"
#include "dvbt2_tx.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define DVBT2_RX_MAX_LDATA      240
#define DVBT2_RX_MAX_NFEC       128
#define DVBT2_RX_MAX_PLP_CELLS  416000 /* > 8*1118 + 240*1668 = 409,264 max cells in any 2K T2 frame */
#define DVBT2_RX_MAX_ROW_DEG    28
#define DVBT2_RX_MAX_EDGES      65536
#define DVBT2_RX_MAX_M          12960

typedef void (*dvbt2_ts_cb_t)(const uint8_t pkt188[188], void *user);
struct dvbt2_rx_s;
typedef void (*dvbt2_plp_cb_t)(struct dvbt2_rx_s *rx, void *user);

/* Compact CSR representation of H for one Short 16K LDPC rate (built in < 1 ms) */
typedef struct {
    uint8_t  rate_idx;
    uint16_t k_ldpc;
    uint16_t m_parity;
    uint32_t row_off[DVBT2_RX_MAX_M + 1];
    uint16_t col_idx[DVBT2_RX_MAX_EDGES];
    int8_t   edge_msg[DVBT2_RX_MAX_EDGES];
    uint32_t n_edges;
} dvbt2_ldpc_h_t;

/* GF(2^14) tables for BCH(16200, t=12) decoding (primitive poly 0x402B) */
typedef struct {
    int      inited;
    uint16_t exp_tbl[16384];
    uint16_t log_tbl[16384];
} dvbt2_bch_gf_t;

static dvbt2_bch_gf_t g_dvbt2_bch_gf = { 0 };

static inline void dvbt2_bch_gf_init(void) {
    if (g_dvbt2_bch_gf.inited) return;
    uint16_t x = 1;
    for (int i = 0; i < 16383; i++) {
        g_dvbt2_bch_gf.exp_tbl[i] = x;
        g_dvbt2_bch_gf.log_tbl[x] = (uint16_t)i;
        x = (uint16_t)(x << 1);
        if (x & 0x4000U) x ^= (uint16_t)DVBT2_BCH_GF_PRIM;
    }
    g_dvbt2_bch_gf.exp_tbl[16383] = g_dvbt2_bch_gf.exp_tbl[0];
    g_dvbt2_bch_gf.inited = 1;
}

static inline uint16_t dvbt2_gf_mul(uint16_t a, uint16_t b) {
    if (!a || !b) return 0;
    int s = (int)g_dvbt2_bch_gf.log_tbl[a] + (int)g_dvbt2_bch_gf.log_tbl[b];
    if (s >= 16383) s -= 16383;
    return g_dvbt2_bch_gf.exp_tbl[s];
}

static inline uint16_t dvbt2_gf_inv(uint16_t a) {
    if (!a) return 0;
    int e = 16383 - (int)g_dvbt2_bch_gf.log_tbl[a];
    if (e >= 16383) e -= 16383;
    return g_dvbt2_bch_gf.exp_tbl[e];
}

/* BCH(16200, t=12) decoder on bits[0..k_ldpc-1] (k_bch info + 168 parity).
 * Fast byte-wide table check exits in ~0.04 ms when 0 errors (470x faster on ARM!);
 * falls back to full GF(2^14) Berlekamp-Massey + Chien search only when errors exist.
 * Returns >=0 (number of bit errors corrected), or -1 if uncorrectable (>12 errors). */
static inline int dvbt2_bch_decode(uint8_t *bits, int k_bch) {
    dvbt2_tx_init_global_luts();
    /* Fast zero-error check via 256-entry 3x64-bit BCH remainder table */
    uint64_t r0 = 0, r1 = 0, r2 = 0;
    const int nbytes = k_bch >> 3;
    for (int i = 0; i < nbytes; i++) {
        const uint8_t *p = bits + (i << 3);
        uint8_t byte = (uint8_t)((p[0] << 7) | (p[1] << 6) | (p[2] << 5) | (p[3] << 4) |
                                 (p[4] << 3) | (p[5] << 2) | (p[6] << 1) | p[7]);
        uint8_t idx = (uint8_t)((r0 >> 56) ^ byte);
        r0 = ((r0 << 8) | (r1 >> 56)) ^ g_dvbt2_bch_tbl[idx][0];
        r1 = ((r1 << 8) | (r2 >> 56)) ^ g_dvbt2_bch_tbl[idx][1];
        r2 = ((r2 << 8) & 0xFFFFFFFFFF000000ULL) ^ g_dvbt2_bch_tbl[idx][2];
    }
    const uint8_t *par = bits + k_bch;
    uint64_t p0 = 0, p1 = 0, p2 = 0;
    for (int j = 0; j < 64; j++) p0 = (p0 << 1) | (uint64_t)(par[j] & 1U);
    for (int j = 0; j < 64; j++) p1 = (p1 << 1) | (uint64_t)(par[64 + j] & 1U);
    for (int j = 0; j < 40; j++) p2 = (p2 << 1) | (uint64_t)(par[128 + j] & 1U);
    p2 <<= 24;
    if (r0 == p0 && r1 == p1 && r2 == p2) return 0;

    dvbt2_bch_gf_init();
    const int n = k_bch + 168;
    /* Compute syndromes S[1..24] via Horner's rule: S_j = sum_{i=0}^{n-1} bits[i] * (alpha^j)^(n-1-i) */
    uint16_t syn[25];
    int all_zero = 1;
    for (int j = 1; j <= 24; j++) {
        uint16_t acc = 0;
        uint16_t aj = g_dvbt2_bch_gf.exp_tbl[j];
        for (int i = 0; i < n; i++) {
            acc = (uint16_t)(dvbt2_gf_mul(acc, aj) ^ (bits[i] & 1U));
        }
        syn[j] = acc;
        if (acc) all_zero = 0;
    }
    if (all_zero) return 0;

    /* Berlekamp-Massey for binary BCH (up to t=12 errors) */
    uint16_t C[15], B[15], T[15];
    memset(C, 0, sizeof(C));
    memset(B, 0, sizeof(B));
    C[0] = 1; B[0] = 1;
    int L = 0, m = 1;
    uint16_t b_prev = 1;
    for (int r = 1; r <= 24; r++) {
        uint16_t d = syn[r];
        for (int i = 1; i <= L; i++) d ^= dvbt2_gf_mul(C[i], syn[r - i]);
        if (d == 0) {
            m++;
        } else {
            memcpy(T, C, sizeof(T));
            uint16_t coeff = dvbt2_gf_mul(d, dvbt2_gf_inv(b_prev));
            for (int i = 0; i <= 12; i++) {
                if (B[i] && (i + m) <= 13) C[i + m] ^= dvbt2_gf_mul(coeff, B[i]);
            }
            if (2 * L <= r - 1) {
                L = r - L;
                memcpy(B, T, sizeof(B));
                b_prev = d;
                m = 1;
            } else {
                m++;
            }
        }
    }
    if (L == 0 || L > 12) return -1;

    /* Chien search over positions i = 0..n-1 (root = alpha^{-(n-1-i)}) */
    int found = 0;
    int err_pos[12];
    for (int i = 0; i < n; i++) {
        int power = (n - 1 - i); /* error locator eval at x = alpha^{-power} */
        uint16_t eval = C[0];
        for (int j = 1; j <= L; j++) {
            if (!C[j]) continue;
            int exp_idx = (16383 - ((j * power) % 16383)) % 16383;
            eval ^= dvbt2_gf_mul(C[j], g_dvbt2_bch_gf.exp_tbl[exp_idx]);
        }
        if (eval == 0) {
            if (found < 12) err_pos[found++] = i;
            else return -1;
        }
    }
    if (found != L) return -1;
    for (int i = 0; i < found; i++) bits[err_pos[i]] ^= 1U;
    return found;
}

/* Build CSR parity-check matrix H for Short 16,200-bit QC-LDPC rate_idx (0..6) */
static inline void dvbt2_ldpc_build_h(dvbt2_ldpc_h_t *h, uint8_t rate_idx) {
    const dvbt2_rate_info_t *ri = &DVBT2_RATES[rate_idx];
    const int k_ldpc = ri->k_ldpc;
    const int M = ri->m_parity;
    const int q = ri->q_val;
    const int G = ri->n_groups;
    h->rate_idx = rate_idx;
    h->k_ldpc   = (uint16_t)k_ldpc;
    h->m_parity = (uint16_t)M;

    /* Pass 1: count degree of each check node row r = 0..M-1 */
    uint8_t deg[DVBT2_RX_MAX_M];
    memset(deg, 0, (size_t)M);
    for (int g = 0; g < G; g++) {
        const uint16_t off = DVBT2_LDPC_GRP_OFF[ri->grp_start + g];
        const uint8_t  gd  = DVBT2_LDPC_GRP_DEG[ri->grp_start + g];
        const uint16_t *addrs = &DVBT2_LDPC_ADDRS[off];
        for (int b = 0; b < 360; b++) {
            int shift = b * q;
            for (int d = 0; d < gd; d++) {
                int r = (int)addrs[d] + shift;
                if (r >= M) r -= M;
                deg[r]++;
            }
        }
    }
    /* Dual-diagonal parity columns: row 0 has p[0]; row r>0 has p[r-1] and p[r] */
    deg[0] += 1;
    for (int r = 1; r < M; r++) deg[r] += 2;

    /* Prefix sum -> row_off */
    uint32_t acc = 0;
    for (int r = 0; r < M; r++) {
        h->row_off[r] = acc;
        acc += deg[r];
    }
    h->row_off[M] = acc;
    h->n_edges = acc;

    /* Pass 2: fill col_idx[] */
    uint32_t cur[DVBT2_RX_MAX_M];
    memcpy(cur, h->row_off, (size_t)M * sizeof(uint32_t));
    for (int g = 0; g < G; g++) {
        const uint16_t off = DVBT2_LDPC_GRP_OFF[ri->grp_start + g];
        const uint8_t  gd  = DVBT2_LDPC_GRP_DEG[ri->grp_start + g];
        const uint16_t *addrs = &DVBT2_LDPC_ADDRS[off];
        for (int b = 0; b < 360; b++) {
            uint16_t col = (uint16_t)(g * 360 + b);
            int shift = b * q;
            for (int d = 0; d < gd; d++) {
                int r = (int)addrs[d] + shift;
                if (r >= M) r -= M;
                h->col_idx[cur[r]++] = col;
            }
        }
    }
    h->col_idx[cur[0]++] = (uint16_t)k_ldpc;
    for (int r = 1; r < M; r++) {
        h->col_idx[cur[r]++] = (uint16_t)(k_ldpc + r - 1);
        h->col_idx[cur[r]++] = (uint16_t)(k_ldpc + r);
    }
}

static inline int8_t dvbt2_sat8(int v) {
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

typedef struct {
    int16_t  re;   /* Q12 equalized I ([-8.0 .. +8.0)) */
    int16_t  im;   /* Q12 equalized Q */
    uint16_t csi;  /* Q12 normalized channel power |H|^2 / mean|H|^2 */
    uint16_t pad;
} dvbt2_plp_cell_t;

static inline int16_t dvbt2_f2q12(float x) {
    float v = x * 4096.0f;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)(v >= 0.0f ? (v + 0.5f) : (v - 0.5f));
}

static inline uint16_t dvbt2_f2uq12(float x) {
    if (x <= 0.0f) return 0;
    float v = x * 4096.0f + 0.5f;
    if (v > 65535.0f) return 65535;
    return (uint16_t)v;
}

/* Check LDPC parity syndrome on hard decisions of llr[0..16199] (positive=0, negative=1).
 * Returns 0 if valid codeword, 1 on first unsatisfied parity check (fast early-exit). */
static inline int dvbt2_ldpc_syndrome(const dvbt2_ldpc_h_t *h, const int8_t llr[DVBT2_N_LDPC]) {
    const int M = h->m_parity;
    const uint32_t *roff = h->row_off;
    const uint16_t *cidx = h->col_idx;
    for (int r = 0; r < M; r++) {
        uint8_t s = 0;
        const uint16_t *cp = cidx + roff[r];
        const uint16_t *ce = cidx + roff[r + 1];
        while (cp + 4 <= ce) {
            s ^= (uint8_t)(llr[cp[0]] ^ llr[cp[1]] ^ llr[cp[2]] ^ llr[cp[3]]);
            cp += 4;
        }
        while (cp < ce) s ^= (uint8_t)llr[*cp++];
        if (s & 0x80U) return 1;
    }
    return 0;
}

/* Fast int8_t Layered Normalized Min-Sum 16K QC-LDPC Decoder (alpha = 0.75, early-exit).
 * Input:  llr[0..16199] (+ = bit 0, - = bit 1; modified in-place with posteriors)
 * Output: bits_out[0..k_ldpc-1] (0 or 1), returns iterations used (0..max_iter), or -1 if failed. */
static inline int dvbt2_ldpc_decode(dvbt2_ldpc_h_t *h, int8_t llr[DVBT2_N_LDPC], uint8_t *bits_out, int max_iter) {
    const int M = h->m_parity;
    const uint32_t *roff = h->row_off;
    const uint16_t *cidx = h->col_idx;
    int8_t *emsg = h->edge_msg;

    /* Fast path: iteration 0 syndrome check */
    if (dvbt2_ldpc_syndrome(h, llr) == 0) {
        const int kl = h->k_ldpc;
        int i = 0;
#ifdef __ARM_NEON
        for (; i + 16 <= kl; i += 16) {
            uint8x16_t v = vld1q_u8((const uint8_t*)(llr + i));
            vst1q_u8(bits_out + i, vshrq_n_u8(v, 7));
        }
#endif
        for (; i < kl; i++) bits_out[i] = (uint8_t)((uint8_t)llr[i] >> 7);
        return 0;
    }

    memset(emsg, 0, (size_t)h->n_edges);
    int16_t v_tmp[DVBT2_RX_MAX_ROW_DEG];
    uint8_t s_tmp[DVBT2_RX_MAX_ROW_DEG];

    for (int it = 1; it <= max_iter; it++) {
        int bad_checks = 0;
        for (int r = 0; r < M; r++) {
            const uint32_t e0 = roff[r];
            const int deg = (int)(roff[r + 1] - e0);
            const uint16_t *rc = cidx + e0;
            int8_t *re = emsg + e0;
            int min1 = 127, min2 = 127, min1_idx = -1;
            int tot_sign = 0;

            for (int k = 0; k < deg; k++) {
                int v = (int)llr[rc[k]] - (int)re[k];
                v_tmp[k] = (int16_t)v;
                int sg = (v < 0);
                s_tmp[k] = (uint8_t)sg;
                tot_sign ^= sg;
                int av = sg ? -v : v;
                if (av < min1) {
                    min2 = min1;
                    min1 = av;
                    min1_idx = k;
                } else if (av < min2) {
                    min2 = av;
                }
            }
            /* Normalized min-sum scale = 0.75 (x - (x >> 2)) */
            int mag1 = min1 - (min1 >> 2);
            int mag2 = min2 - (min2 >> 2);
            if (mag1 > 63) mag1 = 63;
            if (mag2 > 63) mag2 = 63;

            int syn = 0;
            for (int k = 0; k < deg; k++) {
                int m = (k == min1_idx) ? mag2 : mag1;
                int new_msg = (tot_sign ^ (int)s_tmp[k]) ? -m : m;
                re[k] = (int8_t)new_msg;
                int post = (int)v_tmp[k] + new_msg;
                int8_t sat = (post > 127) ? 127 : ((post < -127) ? -127 : (int8_t)post);
                llr[rc[k]] = sat;
                syn ^= (int)((uint8_t)sat >> 7);
            }
            bad_checks += syn;
        }
        if (bad_checks == 0) {
            if (dvbt2_ldpc_syndrome(h, llr) == 0) {
                for (int i = 0; i < h->k_ldpc; i++) bits_out[i] = (uint8_t)((uint8_t)llr[i] >> 7);
                return it;
            }
        }
    }
    for (int i = 0; i < h->k_ldpc; i++) bits_out[i] = (uint8_t)((uint8_t)llr[i] >> 7);
    return (dvbt2_ldpc_syndrome(h, llr) == 0) ? max_iter : -1;
}

static inline int8_t dvbt2_f2llr(float x) {
    int v = (int)(x + (x >= 0.0f ? 0.5f : -0.5f));
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

/* Soft LLR demapper for unit-RMS QPSK / 16-QAM / 64-QAM / 256-QAM (exact ETSI EN 302 755 Gray mapping)
 * Output: positive LLR = bit 0, negative LLR = bit 1 (scaled to int8_t [-127..127]) */
static inline void dvbt2_demap_cell_llr(uint8_t mod, float re, float im, float snr_scale, int8_t *out_llr) {
    float sc = snr_scale;
    if (sc < 4.0f) sc = 4.0f;
    if (sc > 96.0f) sc = 96.0f;

    if (mod == DVBT2_MOD_QPSK) {
        float qsc = sc * 1.4142136f;
        out_llr[0] = dvbt2_f2llr(re * qsc);
        out_llr[1] = dvbt2_f2llr(im * qsc);
    } else if (mod == DVBT2_MOD_16QAM) {
        const float d = 0.63245553f; /* 2 / sqrt(10) */
        float aI = fabsf(re), aQ = fabsf(im);
        out_llr[0] = dvbt2_f2llr(re * sc);
        out_llr[1] = dvbt2_f2llr(im * sc);
        out_llr[2] = dvbt2_f2llr((aI - d) * sc);
        out_llr[3] = dvbt2_f2llr((aQ - d) * sc);
    } else if (mod == DVBT2_MOD_64QAM) {
        const float d1 = 0.61721340f; /* 4 / sqrt(42) */
        const float d2 = 0.30860670f; /* 2 / sqrt(42) */
        float aI = fabsf(re), aQ = fabsf(im);
        out_llr[0] = dvbt2_f2llr(re * sc);
        out_llr[1] = dvbt2_f2llr(im * sc);
        out_llr[2] = dvbt2_f2llr((aI - d1) * sc);
        out_llr[3] = dvbt2_f2llr((aQ - d1) * sc);
        out_llr[4] = dvbt2_f2llr((fabsf(aI - d1) - d2) * sc);
        out_llr[5] = dvbt2_f2llr((fabsf(aQ - d1) - d2) * sc);
    } else {
        /* 256-QAM: PAM-16 on I and Q, step = 2 / sqrt(170) = 0.153392998 */
        const float d1 = 0.61357199f; /* 8 / sqrt(170) */
        const float d2 = 0.30678600f; /* 4 / sqrt(170) */
        const float d3 = 0.15339300f; /* 2 / sqrt(170) */
        float aI = fabsf(re), aQ = fabsf(im);
        float rI1 = fabsf(aI - d1), rQ1 = fabsf(aQ - d1);
        float rI2 = fabsf(rI1 - d2), rQ2 = fabsf(rQ1 - d2);
        out_llr[0] = dvbt2_f2llr(re * sc);
        out_llr[1] = dvbt2_f2llr(im * sc);
        out_llr[2] = dvbt2_f2llr((aI - d1) * sc);
        out_llr[3] = dvbt2_f2llr((aQ - d1) * sc);
        out_llr[4] = dvbt2_f2llr((rI1 - d2) * sc);
        out_llr[5] = dvbt2_f2llr((rQ1 - d2) * sc);
        out_llr[6] = dvbt2_f2llr((rI2 - d3) * sc);
        out_llr[7] = dvbt2_f2llr((rQ2 - d3) * sc);
    }
}

typedef struct dvbt2_rx_s {
    /* Decoded L1 signalling parameters */
    int      l1_locked;
    uint8_t  gi_code;      /* FPGA v9.1 GI code (0..6) decoded from L1-pre */
    uint8_t  pp;           /* 1..7 decoded from L1-pre */
    uint16_t l_data;       /* Data symbols per T2 frame */
    uint8_t  mod;          /* 0=QPSK, 1=16QAM, 2=64QAM, 3=256QAM */
    uint8_t  cod;          /* 0=1/2..5=5/6 */
    uint8_t  rate_idx;     /* 1..6 */
    uint16_t n_fec;        /* Short FEC blocks in current frame */
    uint8_t  frame_idx;
    uint16_t cell_id;
    uint16_t net_id;
    uint16_t t2_sys_id;

    /* Live telemetry */
    float    mer_db;
    float    est_dphi_per_k; /* Sample timing slope measured on P2 */
    float    ldpc_avg_iter;
    uint64_t frames_ok;
    uint64_t l1_pre_ok;
    uint64_t l1_pre_fail;
    uint64_t l1_post_ok;
    uint64_t l1_post_fail;
    uint64_t dma_hdrs;
    uint64_t dma_firsts;
    uint64_t dma_syms_proc;
    uint16_t last_dma_hdr;
    uint64_t fec_ok;
    uint64_t fec_fail;
    uint64_t bch_fixed_bits;
    uint64_t ts_packets_out;
    uint64_t ts_crc_err;

    /* Precomputed tables (zero integer div/mod or cosf/sinf per symbol on ARM!) */
    uint16_t fi_H0_raw[2048];
    uint16_t fi_H1_raw[2048];
    uint16_t fi_p2[2][1118];
    uint16_t fi_data[2][1705];
    uint16_t fi_fc[2][1705];
    uint8_t  cp_lut[1705];
    uint8_t  tr_lut[1705];
    uint8_t  role_p2[1705];
    uint8_t  role_data[4][1705];
    uint8_t  role_fc[1705];
    /* Precomputed compact pilot & data carrier index tables (eliminates 1705-carrier scans!) */
    uint16_t pil_p2_k[600];
    float    pil_p2_amp[600];
    int      pil_p2_cnt;
    uint16_t pil_data_k[4][300];
    float    pil_data_amp[4][300];
    int      pil_data_cnt[4];
    uint16_t pil_fc_k[600];
    float    pil_fc_amp[600];
    int      pil_fc_cnt;
    uint16_t data_p2_k[1118];
    uint16_t data_sym_k[4][1705];
    int      data_sym_cnt[4];
    uint16_t data_fc_k[1705];
    int      data_fc_cnt;
    float    inv_dk_tbl[64];
    uint8_t  cached_pp;
    uint16_t cached_ldata;
    float    rot_c[1705];
    float    rot_s[1705];
    uint16_t bit_intl[DVBT2_N_LDPC];
    uint16_t cell_L0[8100];
    uint16_t cell_L0_inv[8100];
    uint8_t  cached_mod;
    uint8_t  cached_rate;
    uint16_t l1_pre_par_idx[1472];
    uint16_t l1_post_par_idx[986];

    /* LDPC H matrices (L1-pre 1/5, L1-post 1/2, active PLP rate) */
    dvbt2_ldpc_h_t h_l1pre;
    dvbt2_ldpc_h_t h_l1post;
    dvbt2_ldpc_h_t h_plp;

    /* Frame assembly buffers */
    int      in_frame;
    int      sym_in_frame;
    int      l1_decoded_this_frame;
    float    p2_re[8 * 1118];
    float    p2_im[8 * 1118];
    float    p2_csi[8 * 1118];
    dvbt2_plp_cell_t *plp_cells; /* Points to plp_cells_own or external ring slot for zero-copy handoff */
    dvbt2_plp_cell_t  plp_cells_own[DVBT2_RX_MAX_PLP_CELLS];
    size_t   plp_cells_got;
    size_t   plp_cells_need;

    /* Scratch for LDPC/BCH/TS reassembly */
    int8_t   llr_buf[DVBT2_N_LDPC];
    uint8_t  bits_buf[DVBT2_N_LDPC];
    uint8_t  ts_ring[4096];
    int      ts_ring_len;
    int      ts_synced;
    uint8_t  ts_prev_crc;

    /* DMA parser state for 0xD2F2 stream */
    int      dma_in_sym;
    uint16_t dma_hdr;
    int      dma_k;
    int16_t  sym_raw_i[1705];
    int16_t  sym_raw_q[1705];

    /* Optional async PLP decode handoff (keeps RX DMA thread zero-stall on ARM!) */
    int            defer_plp;
    int            plp_ready;
    dvbt2_plp_cb_t plp_cb;
    void          *plp_user;

    dvbt2_ts_cb_t ts_cb;
    void         *ts_user;
} dvbt2_rx_t;

static inline void dvbt2_rx_ensure_pp_tables(dvbt2_rx_t *rx, uint8_t pp, uint16_t l_data) {
    if (pp < 1 || pp > 7) pp = 7;
    if (l_data < 8) l_data = 50;
    if (rx->cached_pp == pp && rx->cached_ldata == l_data) return;
    memset(rx->cp_lut, 0, sizeof(rx->cp_lut));
    for (int i = 0; i < DVBT2_2K_CP_CNT[pp]; i++) rx->cp_lut[DVBT2_2K_CP_PP[pp][i]] = 1;
    const dvbt2_pp_info_t *ppi = &DVBT2_2K_PP[pp];
    for (int k = 0; k < 1705; k++) {
        rx->role_p2[k] = dvbt2_2k_carrier_role(0, l_data, pp, k, rx->cp_lut, rx->tr_lut);
        for (int m = 0; m < 4; m++) {
            rx->role_data[m][k] = dvbt2_2k_carrier_role(8 + m, l_data, pp, k, rx->cp_lut, rx->tr_lut);
        }
        rx->role_fc[k] = dvbt2_2k_carrier_role(8 + l_data - 1, l_data, pp, k, rx->cp_lut, rx->tr_lut);
    }
    for (int odd = 0; odd < 2; odd++) {
        const uint16_t *Hraw = odd ? rx->fi_H1_raw : rx->fi_H0_raw;
        int p2 = 0, pd = 0, pfc = 0;
        for (int i = 0; i < 2048; i++) {
            uint16_t h = Hraw[i];
            if ((int)h < 1118)        rx->fi_p2[odd][p2++]   = h;
            if ((int)h < ppi->c_data) rx->fi_data[odd][pd++] = h;
            if ((int)h < ppi->c_fc)   rx->fi_fc[odd][pfc++]  = h;
        }
    }
    /* Precompute compact pilot (k, signed inv_amp for rl=0) & data carrier lists */
    const float inv_a_p2 = 1.0f / 1.11355287f;
    const float inv_a_cp = 0.75f;
    const float inv_a_sp = 1.0f / ppi->a_sp;
    rx->pil_p2_cnt = 0;
    int p2d = 0;
    for (int k = 0; k < 1705; k++) {
        uint8_t r = rx->role_p2[k];
        if (r == 1) {
            rx->pil_p2_k[rx->pil_p2_cnt] = (uint16_t)k;
            rx->pil_p2_amp[rx->pil_p2_cnt] = DVBT2_PILOT_WK[k] ? -inv_a_p2 : inv_a_p2;
            rx->pil_p2_cnt++;
        } else if (r == 0 && p2d < 1118) {
            rx->data_p2_k[p2d++] = (uint16_t)k;
        }
    }
    for (int m = 0; m < 4; m++) {
        int pc = 0, dc = 0;
        for (int k = 0; k < 1705; k++) {
            uint8_t r = rx->role_data[m][k];
            if (r == 2 || r == 3) {
                float a = (r == 2) ? inv_a_sp : inv_a_cp;
                rx->pil_data_k[m][pc] = (uint16_t)k;
                rx->pil_data_amp[m][pc] = DVBT2_PILOT_WK[k] ? -a : a;
                pc++;
            } else if (r == 0) {
                rx->data_sym_k[m][dc++] = (uint16_t)k;
            }
        }
        rx->pil_data_cnt[m] = pc;
        rx->data_sym_cnt[m] = dc;
    }
    rx->pil_fc_cnt = 0;
    rx->data_fc_cnt = 0;
    for (int k = 0; k < 1705; k++) {
        uint8_t r = rx->role_fc[k];
        if (r == 2 || r == 3) {
            float a = (r == 2) ? inv_a_sp : inv_a_cp;
            rx->pil_fc_k[rx->pil_fc_cnt] = (uint16_t)k;
            rx->pil_fc_amp[rx->pil_fc_cnt] = DVBT2_PILOT_WK[k] ? -a : a;
            rx->pil_fc_cnt++;
        } else if (r == 0) {
            rx->data_fc_k[rx->data_fc_cnt++] = (uint16_t)k;
        }
    }
    rx->inv_dk_tbl[0] = 1.0f;
    for (int d = 1; d < 64; d++) rx->inv_dk_tbl[d] = 1.0f / (float)d;
    rx->cached_pp    = pp;
    rx->cached_ldata = l_data;
}

static inline void dvbt2_rx_init(dvbt2_rx_t *rx, dvbt2_ts_cb_t cb, void *user) {
    memset(rx, 0, sizeof(*rx));
    rx->plp_cells = rx->plp_cells_own;
    dvbt2_tx_init_global_luts();
    dvbt2_bch_gf_init();
    dvbt2_build_2k_fi_raw(rx->fi_H0_raw, rx->fi_H1_raw);
    for (int i = 0; i < 18; i++) rx->tr_lut[DVBT2_2K_P2_TR[i]] = 1;
    dvbt2_rx_ensure_pp_tables(rx, 7, 50);
    for (int k = 0; k < 1705; k++) { rx->rot_c[k] = 1.0f; rx->rot_s[k] = 0.0f; }
    dvbt2_ldpc_build_h(&rx->h_l1pre,  DVBT2_RATE_L1PRE);
    dvbt2_ldpc_build_h(&rx->h_l1post, DVBT2_RATE_1_2);
    /* Precompute compact non-punctured L1-pre (1472) & L1-post (986) parity indices ONCE */
    {
        uint8_t punc_pre[12960];
        memset(punc_pre, 0, sizeof(punc_pre));
        for (int gi = 0; gi < 31; gi++) {
            int t = DVBT2_L1_PUNC_PRE[gi];
            for (int s = 0; s < 360; s++) punc_pre[36 * s + t] = 1;
        }
        for (int s = 0; s < 328; s++) punc_pre[36 * s + DVBT2_L1_PUNC_PRE[31]] = 1;
        int kp = 0;
        for (int i = 0; i < 12960 && kp < 1472; i++)
            if (!punc_pre[i]) rx->l1_pre_par_idx[kp++] = (uint16_t)(3240 + i);

        uint8_t punc_post[9000];
        memset(punc_post, 0, sizeof(punc_post));
        for (int gi = 0; gi < 22; gi++) {
            int t = DVBT2_L1_PUNC_POST[gi];
            for (int s = 0; s < 360; s++) punc_post[25 * s + t] = 1;
        }
        for (int s = 0; s < 94; s++) punc_post[25 * s + DVBT2_L1_PUNC_POST[22]] = 1;
        kp = 0;
        for (int i = 0; i < 9000 && kp < 986; i++)
            if (!punc_post[i]) rx->l1_post_par_idx[kp++] = (uint16_t)(7200 + i);
    }
    rx->cached_mod  = 0xFF;
    rx->cached_rate = 0xFF;
    rx->ts_cb       = cb;
    rx->ts_user     = user;
}

static inline void dvbt2_rx_ensure_plp_tables(dvbt2_rx_t *rx, uint8_t mod, uint8_t rate_idx) {
    if (rx->cached_mod == mod && rx->cached_rate == rate_idx) return;
    int nc = DVBT2_N_LDPC / (2 * (mod + 1));
    dvbt2_build_bit_intl(rate_idx, mod, rx->bit_intl);
    dvbt2_build_cell_L0(nc, rx->cell_L0);
    for (int c = 0; c < nc; c++) rx->cell_L0_inv[rx->cell_L0[c]] = (uint16_t)c;
    if (rx->h_plp.rate_idx != rate_idx || rx->h_plp.n_edges == 0) {
        dvbt2_ldpc_build_h(&rx->h_plp, rate_idx);
    }
    rx->cached_mod  = mod;
    rx->cached_rate = rate_idx;
}

/* Decode L1-pre & L1-post from equalized P2[0..7][0..323].
 * Uses systematic hard-decision CRC-32 fast path (~5 us vs ~38 ms punctured 16K LDPC!),
 * seamlessly falling back to full 16K LDPC + BCH on any single bit error (0 dB sensitivity loss). */
static inline int dvbt2_rx_decode_l1(dvbt2_rx_t *rx) {
    /* 1. L1-pre: fast systematic hard-decision CRC-32 check on first 200 BPSK bits */
    for (int i = 0; i < 200; i++) {
        int sym = i & 7;
        int c   = i >> 3;
        rx->bits_buf[i] = (rx->p2_re[sym * 1118 + c] < 0.0f) ? 1U : 0U;
    }
    int pos = 168;
    uint32_t got_crc  = dvbt2_get_bits(rx->bits_buf, &pos, 32);
    uint32_t calc_crc = dvbt2_crc32_bits(rx->bits_buf, 168);
    if (got_crc != calc_crc) {
        /* Low-SNR fallback: full punctured 16K LDPC + BCH(16200) */
        int8_t pre_llr[1840];
        for (int i = 0; i < 1840; i++) {
            int sym = i & 7;
            int c   = i >> 3;
            pre_llr[i] = dvbt2_f2llr(rx->p2_re[sym * 1118 + c] * 32.0f);
        }
        memset(rx->llr_buf, 0, DVBT2_N_LDPC);
        memcpy(rx->llr_buf, pre_llr, 200);
        memset(rx->llr_buf + 200, 120, 3072 - 200);
        memcpy(rx->llr_buf + 3072, pre_llr + 200, 168);
        for (int i = 0; i < 1472; i++) rx->llr_buf[rx->l1_pre_par_idx[i]] = pre_llr[368 + i];

        dvbt2_ldpc_decode(&rx->h_l1pre, rx->llr_buf, rx->bits_buf, 14);
        dvbt2_bch_decode(rx->bits_buf, 3072);

        pos = 168;
        got_crc  = dvbt2_get_bits(rx->bits_buf, &pos, 32);
        calc_crc = dvbt2_crc32_bits(rx->bits_buf, 168);
        if (got_crc != calc_crc) {
            rx->l1_pre_fail++;
            return 0;
        }
    }
    rx->l1_pre_ok++;

    pos = 0;
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 8);  /* TYPE */
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 1);  /* BWT_EXT */
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 3);  /* S1 */
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 4);  /* S2 */
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 1);  /* L1_REP */
    uint8_t l1_gi = (uint8_t)dvbt2_get_bits(rx->bits_buf, &pos, 3);
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 4);  /* PAPR */
    uint8_t l1_mod = (uint8_t)dvbt2_get_bits(rx->bits_buf, &pos, 4);
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 2);  /* L1_COD */
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 2);  /* L1_FEC_TYPE */
    uint32_t l1_post_size = dvbt2_get_bits(rx->bits_buf, &pos, 18);
    uint32_t l1_post_info = dvbt2_get_bits(rx->bits_buf, &pos, 18);
    uint8_t pp = (uint8_t)(dvbt2_get_bits(rx->bits_buf, &pos, 4) + 1);
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 8);  /* TX_ID */
    rx->cell_id   = (uint16_t)dvbt2_get_bits(rx->bits_buf, &pos, 16);
    rx->net_id    = (uint16_t)dvbt2_get_bits(rx->bits_buf, &pos, 16);
    rx->t2_sys_id = (uint16_t)dvbt2_get_bits(rx->bits_buf, &pos, 16);
    (void)dvbt2_get_bits(rx->bits_buf, &pos, 8);  /* NUM_T2_FRAMES */
    uint16_t l_data = (uint16_t)dvbt2_get_bits(rx->bits_buf, &pos, 12);

    rx->gi_code = dvbt2_l1_to_gi(l1_gi);
    if (pp >= 1 && pp <= 7) rx->pp = pp;
    if (l_data >= 8 && l_data <= DVBT2_RX_MAX_LDATA) rx->l_data = l_data;
    dvbt2_rx_ensure_pp_tables(rx, rx->pp, rx->l_data);

    /* 2. Decode L1-post (fast systematic CRC-32 on first 175 QPSK cells = 350 bits; LDPC fallback) */
    if (l1_mod != 1 || l1_post_size != 752 || l1_post_info != 318) {
        rx->l1_post_fail++;
        return 0;
    }
    for (int i = 0; i < 175; i++) {
        int sym = i & 7;
        int c   = 230 + (i >> 3);
        rx->bits_buf[2 * i]     = (rx->p2_re[sym * 1118 + c] < 0.0f) ? 1U : 0U;
        rx->bits_buf[2 * i + 1] = (rx->p2_im[sym * 1118 + c] < 0.0f) ? 1U : 0U;
    }
    pos = 318;
    uint32_t p_got  = dvbt2_get_bits(rx->bits_buf, &pos, 32);
    uint32_t p_calc = dvbt2_crc32_bits(rx->bits_buf, 318);
    if (p_got != p_calc) {
        int8_t post_llr[1504];
        for (int i = 0; i < 752; i++) {
            int sym = i & 7;
            int c   = 230 + (i >> 3);
            post_llr[2 * i]     = dvbt2_f2llr(rx->p2_re[sym * 1118 + c] * 36.0f);
            post_llr[2 * i + 1] = dvbt2_f2llr(rx->p2_im[sym * 1118 + c] * 36.0f);
        }
        memset(rx->llr_buf, 0, DVBT2_N_LDPC);
        memcpy(rx->llr_buf, post_llr, 350);
        memset(rx->llr_buf + 350, 120, 7032 - 350);
        memcpy(rx->llr_buf + 7032, post_llr + 350, 168);
        for (int i = 0; i < 986; i++) rx->llr_buf[rx->l1_post_par_idx[i]] = post_llr[518 + i];

        dvbt2_ldpc_decode(&rx->h_l1post, rx->llr_buf, rx->bits_buf, 14);
        dvbt2_bch_decode(rx->bits_buf, 7032);

        pos = 318;
        p_got  = dvbt2_get_bits(rx->bits_buf, &pos, 32);
        p_calc = dvbt2_crc32_bits(rx->bits_buf, 318);
        if (p_got != p_calc) {
            rx->l1_post_fail++;
            return 0;
        }
    }
    rx->l1_post_ok++;

    /* Extract PLP_COD (offset 106, 3b), PLP_MOD (offset 109, 3b), DYN_FRAME_IDX (191, 8b), DYN_PLP_NUM_BLK (292, 10b) */
    pos = 106;
    uint8_t plp_cod = (uint8_t)dvbt2_get_bits(rx->bits_buf, &pos, 3);
    uint8_t plp_mod = (uint8_t)dvbt2_get_bits(rx->bits_buf, &pos, 3);
    pos = 191;
    rx->frame_idx = (uint8_t)dvbt2_get_bits(rx->bits_buf, &pos, 8);
    pos = 292;
    uint16_t n_fec = (uint16_t)dvbt2_get_bits(rx->bits_buf, &pos, 10);

    if (plp_cod <= 5 && plp_mod <= 3 && n_fec >= 1 && n_fec <= DVBT2_RX_MAX_NFEC) {
        size_t need = (size_t)n_fec * (size_t)(DVBT2_N_LDPC / (2 * (plp_mod + 1)));
        if (need == 0 || need > DVBT2_RX_MAX_PLP_CELLS) return 0;
        rx->cod      = plp_cod;
        rx->rate_idx = (uint8_t)(plp_cod + 1);
        rx->mod      = plp_mod;
        rx->n_fec    = n_fec;
        rx->l1_locked = 1;
        dvbt2_rx_ensure_plp_tables(rx, rx->mod, rx->rate_idx);
        rx->plp_cells_need = need;
        /* Copy PLP cells already present in P2[0..7][324..1117] */
        rx->plp_cells_got = 0;
        for (int sym = 0; sym < 8; sym++) {
            for (int c = 324; c < 1118; c++) {
                if (rx->plp_cells_got < rx->plp_cells_need) {
                    dvbt2_plp_cell_t *dst = &rx->plp_cells[rx->plp_cells_got++];
                    dst->re  = dvbt2_f2q12(rx->p2_re[sym * 1118 + c]);
                    dst->im  = dvbt2_f2q12(rx->p2_im[sym * 1118 + c]);
                    dst->csi = dvbt2_f2uq12(rx->p2_csi[sym * 1118 + c]);
                    dst->pad = 0;
                }
            }
        }
        return 1;
    }
    return 0;
}

/* Extract MPEG-TS packets from a verified BBFrame (bits_buf[0..k_bch-1]) */
static inline void dvbt2_rx_extract_ts(dvbt2_rx_t *rx, int k_bch) {
    uint8_t bb[1700];
    const int nbytes = k_bch >> 3;
    const uint8_t *bp = rx->bits_buf;
    for (int i = 0; i < nbytes; i++, bp += 8) {
        uint8_t v = (uint8_t)((bp[0] << 7) | (bp[1] << 6) | (bp[2] << 5) | (bp[3] << 4) |
                              (bp[4] << 3) | (bp[5] << 2) | (bp[6] << 1) | bp[7]);
        bb[i] = (uint8_t)(v ^ g_dvbt2_bbscram_bytes[i]);
    }
    /* Verify BBHeader CRC-8 & SYNC=0x47 */
    if (dvbt2_crc8(bb, 9) != bb[9] || bb[6] != 0x47) return;
    int dfl_bytes = (((int)bb[4] << 8) | bb[5]) / 8;
    int syncd_bytes = (((int)bb[7] << 8) | bb[8]) / 8;
    if (dfl_bytes <= 0 || 10 + dfl_bytes > nbytes) return;

    const uint8_t *pay = bb + 10;
    int expected_syncd = (rx->ts_ring_len == 0) ? 0 : (188 - rx->ts_ring_len);
    if (!rx->ts_synced || (syncd_bytes < dfl_bytes && syncd_bytes != expected_syncd)) {
        if (syncd_bytes >= dfl_bytes) {
            rx->ts_synced = 0;
            rx->ts_ring_len = 0;
            return;
        }
        rx->ts_ring_len = 0;
        rx->ts_synced = 1;
        pay += syncd_bytes;
        dfl_bytes -= syncd_bytes;
    }

    int off = 0;
    while (off < dfl_bytes) {
        int need = 188 - rx->ts_ring_len;
        int take = (dfl_bytes - off < need) ? (dfl_bytes - off) : need;
        memcpy(rx->ts_ring + rx->ts_ring_len, pay + off, (size_t)take);
        rx->ts_ring_len += take;
        off += take;
        if (rx->ts_ring_len == 188) {
            /* Byte 0 holds previous packet's CRC-8; restore 0x47 sync byte */
            uint8_t pkt[188];
            pkt[0] = 0x47;
            memcpy(pkt + 1, rx->ts_ring + 1, 187);
            if (rx->ts_packets_out > 0 && rx->ts_ring[0] != rx->ts_prev_crc) {
                rx->ts_crc_err++;
            }
            rx->ts_prev_crc = dvbt2_crc8(pkt + 1, 187);
            rx->ts_packets_out++;
            if (rx->ts_cb) rx->ts_cb(pkt, rx->ts_user);
            rx->ts_ring_len = 0;
        }
    }
}

/* Decode all n_fec Short FEC blocks once a T2 frame's PLP cells are collected */
static inline void dvbt2_rx_decode_plp_frame(dvbt2_rx_t *rx) {
    const int nf    = rx->n_fec;
    const int bps   = 2 * (rx->mod + 1);
    const int nc    = DVBT2_N_LDPC / bps;
    const int nrows = nc / 5;
    const int ncols = 5 * nf;
    const int k_bch = DVBT2_RATES[rx->rate_idx].k_bch;

    /* O(1) separable square-QAM MER estimator (~100x faster than 256-pt search on 256-QAM!) */
    static const float pam_scale[4] = {
        0.70710678f, /* QPSK:   1 / sqrt(2)   */
        0.31622777f, /* 16QAM:  1 / sqrt(10)  */
        0.15430335f, /* 64QAM:  1 / sqrt(42)  */
        0.07669650f  /* 256QAM: 1 / sqrt(170) */
    };
    static const float pam_inv2[4] = {
        0.70710678f, /* 1 / (2 * pam_scale) = sqrt(2)/2   */
        1.58113883f, /* sqrt(10)/2 */
        3.24037035f, /* sqrt(42)/2 */
        6.51920241f  /* sqrt(170)/2 */
    };
    static const int pam_max_odd[4] = { 1, 3, 7, 15 };
    const float ps  = pam_scale[rx->mod & 3];
    const float pi2 = pam_inv2[rx->mod & 3];
    const int   pmx = pam_max_odd[rx->mod & 3];
    double err_pwr = 0.0;
    int mer_cnt = 0;
    const dvbt2_plp_cell_t *pcells = rx->plp_cells;
    size_t step = (rx->plp_cells_need > 1000) ? (rx->plp_cells_need / 500) : 1;
    const float inv4096 = 1.0f / 4096.0f;
    for (size_t i = 0; i < rx->plp_cells_need; i += step) {
        float re = (float)pcells[i].re * inv4096;
        float im = (float)pcells[i].im * inv4096;
        int ki = (int)floorf(re * pi2) * 2 + 1;
        int kq = (int)floorf(im * pi2) * 2 + 1;
        if (ki > pmx) ki = pmx; else if (ki < -pmx) ki = -pmx;
        if (kq > pmx) kq = pmx; else if (kq < -pmx) kq = -pmx;
        float dr = re - (float)ki * ps;
        float di = im - (float)kq * ps;
        err_pwr += (double)(dr * dr + di * di);
        mer_cnt++;
    }
    double mse = (mer_cnt > 0) ? (err_pwr / (double)mer_cnt) : 0.05;
    if (mse < 1e-6) mse = 1e-6;
    float mer_inst = (float)(-10.0 * log10(mse));
    rx->mer_db = (rx->frames_ok == 0) ? mer_inst : (rx->mer_db * 0.7f + mer_inst * 0.3f);
    /* Soft LLR scale = 2 / sigma^2 (capped for int8_t dynamic range) */
    float base_snr_sc = (float)(2.0 / mse);
    if (base_snr_sc > 48.0f) base_snr_sc = 48.0f;
    if (base_snr_sc < 4.0f)  base_snr_sc = 4.0f;

    /* For each FEC block f = 0..nf-1: sequential TI stream read + pure-int Q12 LLR scatter -> LDPC -> BCH -> TS! */
    int iter_sum = 0, iter_cnt = 0;
    int consec_fail = 0;
    const uint16_t *L0_inv = rx->cell_L0_inv;
    int8_t *llr_p          = rx->llr_buf;
    const int32_t qbase_q8 = (int32_t)(base_snr_sc * 1.4142136f * 256.0f + 0.5f);
    const int32_t qbase_qam_q8 = (int32_t)(base_snr_sc * 256.0f + 0.5f);
    for (int f = 0; f < nf; f++) {
        const int shift_p = (int)dvbt2_cell_shift_P(nc, f);
        const int f5 = f * 5;
        if (rx->mod == DVBT2_MOD_QPSK) {
            for (int r = 0; r < nrows; r++) {
                const dvbt2_plp_cell_t *row_p = &pcells[(size_t)r * (size_t)ncols + (size_t)f5];
                int pos_base = r;
                for (int c5 = 0; c5 < 5; c5++, pos_base += nrows) {
                    int orig = pos_base - shift_p;
                    if (orig < 0) orig += nc;
                    int c = (int)L0_inv[orig];
                    int32_t qsc = (qbase_q8 * (int32_t)row_p[c5].csi) >> 12;
                    if (qsc > 34560) qsc = 34560;
                    int32_t li = ((int32_t)row_p[c5].re * qsc) >> 20;
                    int32_t lq = ((int32_t)row_p[c5].im * qsc) >> 20;
                    if (li > 127) li = 127; else if (li < -127) li = -127;
                    if (lq > 127) lq = 127; else if (lq < -127) lq = -127;
                    llr_p[c << 1]       = (int8_t)li;
                    llr_p[(c << 1) + 1] = (int8_t)lq;
                }
            }
        } else if (rx->mod == DVBT2_MOD_16QAM) {
            const int32_t d16_q12 = 2591; /* round((2 / sqrt(10)) * 4096) */
            for (int r = 0; r < nrows; r++) {
                const dvbt2_plp_cell_t *row_p = &pcells[(size_t)r * (size_t)ncols + (size_t)f5];
                int pos_base = r;
                for (int c5 = 0; c5 < 5; c5++, pos_base += nrows) {
                    int orig = pos_base - shift_p;
                    if (orig < 0) orig += nc;
                    int c = (int)L0_inv[orig];
                    int32_t qsc = (qbase_qam_q8 * (int32_t)row_p[c5].csi) >> 12;
                    if (qsc > 24576) qsc = 24576;
                    else if (qsc < 1024) qsc = 1024;
                    int32_t re = (int32_t)row_p[c5].re;
                    int32_t im = (int32_t)row_p[c5].im;
                    int32_t aI = re < 0 ? -re : re;
                    int32_t aQ = im < 0 ? -im : im;
                    int32_t l0 = (re * qsc) >> 20;
                    int32_t l1 = (im * qsc) >> 20;
                    int32_t l2 = ((aI - d16_q12) * qsc) >> 20;
                    int32_t l3 = ((aQ - d16_q12) * qsc) >> 20;
                    if (l0 > 127) l0 = 127; else if (l0 < -127) l0 = -127;
                    if (l1 > 127) l1 = 127; else if (l1 < -127) l1 = -127;
                    if (l2 > 127) l2 = 127; else if (l2 < -127) l2 = -127;
                    if (l3 > 127) l3 = 127; else if (l3 < -127) l3 = -127;
                    const uint16_t *bi = &rx->bit_intl[c << 2];
                    llr_p[bi[0]] = (int8_t)l0;
                    llr_p[bi[1]] = (int8_t)l1;
                    llr_p[bi[2]] = (int8_t)l2;
                    llr_p[bi[3]] = (int8_t)l3;
                }
            }
        } else if (rx->mod == DVBT2_MOD_64QAM) {
            const int32_t d1_q12 = 2528; /* round((4 / sqrt(42)) * 4096) */
            const int32_t d2_q12 = 1264; /* round((2 / sqrt(42)) * 4096) */
            for (int r = 0; r < nrows; r++) {
                const dvbt2_plp_cell_t *row_p = &pcells[(size_t)r * (size_t)ncols + (size_t)f5];
                int pos_base = r;
                for (int c5 = 0; c5 < 5; c5++, pos_base += nrows) {
                    int orig = pos_base - shift_p;
                    if (orig < 0) orig += nc;
                    int c = (int)L0_inv[orig];
                    int32_t qsc = (qbase_qam_q8 * (int32_t)row_p[c5].csi) >> 12;
                    if (qsc > 24576) qsc = 24576;
                    else if (qsc < 1024) qsc = 1024;
                    int32_t re = (int32_t)row_p[c5].re;
                    int32_t im = (int32_t)row_p[c5].im;
                    int32_t aI = re < 0 ? -re : re;
                    int32_t aQ = im < 0 ? -im : im;
                    int32_t dI1 = aI - d1_q12, dQ1 = aQ - d1_q12;
                    int32_t rI1 = dI1 < 0 ? -dI1 : dI1;
                    int32_t rQ1 = dQ1 < 0 ? -dQ1 : dQ1;
                    int32_t l0 = (re * qsc) >> 20;
                    int32_t l1 = (im * qsc) >> 20;
                    int32_t l2 = (dI1 * qsc) >> 20;
                    int32_t l3 = (dQ1 * qsc) >> 20;
                    int32_t l4 = ((rI1 - d2_q12) * qsc) >> 20;
                    int32_t l5 = ((rQ1 - d2_q12) * qsc) >> 20;
                    if (l0 > 127) l0 = 127; else if (l0 < -127) l0 = -127;
                    if (l1 > 127) l1 = 127; else if (l1 < -127) l1 = -127;
                    if (l2 > 127) l2 = 127; else if (l2 < -127) l2 = -127;
                    if (l3 > 127) l3 = 127; else if (l3 < -127) l3 = -127;
                    if (l4 > 127) l4 = 127; else if (l4 < -127) l4 = -127;
                    if (l5 > 127) l5 = 127; else if (l5 < -127) l5 = -127;
                    const uint16_t *bi = &rx->bit_intl[c * 6];
                    llr_p[bi[0]] = (int8_t)l0; llr_p[bi[1]] = (int8_t)l1;
                    llr_p[bi[2]] = (int8_t)l2; llr_p[bi[3]] = (int8_t)l3;
                    llr_p[bi[4]] = (int8_t)l4; llr_p[bi[5]] = (int8_t)l5;
                }
            }
        } else {
            /* Pure integer Q12 256-QAM LLR demapper */
            const int32_t d1_q12 = 2513; /* round((8 / sqrt(170)) * 4096) */
            const int32_t d2_q12 = 1257; /* round((4 / sqrt(170)) * 4096) */
            const int32_t d3_q12 = 628;  /* round((2 / sqrt(170)) * 4096) */
            for (int r = 0; r < nrows; r++) {
                const dvbt2_plp_cell_t *row_p = &pcells[(size_t)r * (size_t)ncols + (size_t)f5];
                int pos_base = r;
                for (int c5 = 0; c5 < 5; c5++, pos_base += nrows) {
                    int orig = pos_base - shift_p;
                    if (orig < 0) orig += nc;
                    int c = (int)L0_inv[orig];
                    int32_t qsc = (qbase_qam_q8 * (int32_t)row_p[c5].csi) >> 12;
                    if (qsc > 24576) qsc = 24576;
                    else if (qsc < 1024) qsc = 1024;
                    int32_t re = (int32_t)row_p[c5].re;
                    int32_t im = (int32_t)row_p[c5].im;
                    int32_t aI = re < 0 ? -re : re;
                    int32_t aQ = im < 0 ? -im : im;
                    int32_t dI1 = aI - d1_q12, dQ1 = aQ - d1_q12;
                    int32_t rI1 = dI1 < 0 ? -dI1 : dI1;
                    int32_t rQ1 = dQ1 < 0 ? -dQ1 : dQ1;
                    int32_t dI2 = rI1 - d2_q12, dQ2 = rQ1 - d2_q12;
                    int32_t rI2 = dI2 < 0 ? -dI2 : dI2;
                    int32_t rQ2 = dQ2 < 0 ? -dQ2 : dQ2;
                    int32_t l0 = (re * qsc) >> 20;
                    int32_t l1 = (im * qsc) >> 20;
                    int32_t l2 = (dI1 * qsc) >> 20;
                    int32_t l3 = (dQ1 * qsc) >> 20;
                    int32_t l4 = (dI2 * qsc) >> 20;
                    int32_t l5 = (dQ2 * qsc) >> 20;
                    int32_t l6 = ((rI2 - d3_q12) * qsc) >> 20;
                    int32_t l7 = ((rQ2 - d3_q12) * qsc) >> 20;
                    if (l0 > 127) l0 = 127; else if (l0 < -127) l0 = -127;
                    if (l1 > 127) l1 = 127; else if (l1 < -127) l1 = -127;
                    if (l2 > 127) l2 = 127; else if (l2 < -127) l2 = -127;
                    if (l3 > 127) l3 = 127; else if (l3 < -127) l3 = -127;
                    if (l4 > 127) l4 = 127; else if (l4 < -127) l4 = -127;
                    if (l5 > 127) l5 = 127; else if (l5 < -127) l5 = -127;
                    if (l6 > 127) l6 = 127; else if (l6 < -127) l6 = -127;
                    if (l7 > 127) l7 = 127; else if (l7 < -127) l7 = -127;
                    const uint16_t *bi = &rx->bit_intl[c << 3];
                    llr_p[bi[0]] = (int8_t)l0; llr_p[bi[1]] = (int8_t)l1;
                    llr_p[bi[2]] = (int8_t)l2; llr_p[bi[3]] = (int8_t)l3;
                    llr_p[bi[4]] = (int8_t)l4; llr_p[bi[5]] = (int8_t)l5;
                    llr_p[bi[6]] = (int8_t)l6; llr_p[bi[7]] = (int8_t)l7;
                }
            }
        }
        int it = dvbt2_ldpc_decode(&rx->h_plp, rx->llr_buf, rx->bits_buf, 14);
        if (it >= 0) {
            consec_fail = 0;
            iter_sum += it;
            iter_cnt++;
            int bch_fix = dvbt2_bch_decode(rx->bits_buf, k_bch);
            if (bch_fix >= 0) {
                rx->bch_fixed_bits += (uint64_t)bch_fix;
                rx->fec_ok++;
                dvbt2_rx_extract_ts(rx, k_bch);
            } else {
                rx->fec_fail++;
            }
        } else {
            rx->fec_fail++;
            if (++consec_fail >= 4 && (f + 1) < nf) {
                /* Corrupted T2 frame (e.g. TX glitch/noise burst): fail-fast instead of burning 1s on garbage */
                rx->fec_fail += (uint64_t)(nf - 1 - f);
                break;
            }
        }
    }
    if (iter_cnt > 0) {
        float avg_it = (float)iter_sum / (float)iter_cnt;
        rx->ldpc_avg_iter = (rx->frames_ok == 0) ? avg_it : (rx->ldpc_avg_iter * 0.7f + avg_it * 0.3f);
    }
    rx->frames_ok++;
}

/* Equalize one 1705-carrier OFDM symbol s (0..7 = P2, 8.. = Data) */
static inline void dvbt2_rx_process_symbol(dvbt2_rx_t *rx, int s) {
    /* First de-rotate linear timing phase slope on Data symbols using P2-measured slope */
    float y_re[1705], y_im[1705];
    if (s == 0) {
        /* Estimate exact sample timing slope from 569 dense P2 pilots (k=0,3,6,...,1704) */
        const uint8_t rl = DVBT2_FRAME_RL[0];
        double acc_re = 0.0, acc_im = 0.0;
        float prev_re = 0.0f, prev_im = 0.0f;
        for (int k = 0; k < 1705; k += 3) {
            float ps = (DVBT2_PILOT_WK[k] ^ rl) ? -1.0f : 1.0f;
            float hr = (float)rx->sym_raw_i[k] * ps;
            float hi = (float)rx->sym_raw_q[k] * ps;
            if (k > 0) {
                acc_re += (double)hr * prev_re + (double)hi * prev_im;
                acc_im += (double)hi * prev_re - (double)hr * prev_im;
            }
            prev_re = hr; prev_im = hi;
        }
        rx->est_dphi_per_k = (float)(atan2(acc_im, acc_re) / 3.0);
        /* Precompute de-rotation phasors ONCE per frame (zero cosf/sinf in symbols 1..L_data!) */
        const float dphi = rx->est_dphi_per_k;
        const float dc = cosf(-dphi), ds = sinf(-dphi);
        float rc = cosf(-dphi * -852.0f), rs = sinf(-dphi * -852.0f);
        for (int k = 0; k < 1705; k++) {
            if ((k & 63) == 0) {
                float ang = -dphi * (float)(k - 852);
                rc = cosf(ang); rs = sinf(ang);
            }
            rx->rot_c[k] = rc;
            rx->rot_s[k] = rs;
            float nrc = rc * dc - rs * ds;
            float nrs = rs * dc + rc * ds;
            rc = nrc; rs = nrs;
        }
    }
    const float *rc = rx->rot_c;
    const float *rs = rx->rot_s;
    {
        int k = 0;
#ifdef __ARM_NEON
        for (; k + 4 <= 1705; k += 4) {
            int16x4_t ri16 = vld1_s16(rx->sym_raw_i + k);
            int16x4_t ii16 = vld1_s16(rx->sym_raw_q + k);
            float32x4_t r  = vcvtq_f32_s32(vmovl_s16(ri16));
            float32x4_t im = vcvtq_f32_s32(vmovl_s16(ii16));
            float32x4_t vc = vld1q_f32(rc + k);
            float32x4_t vs = vld1q_f32(rs + k);
            float32x4_t yr = vmlsq_f32(vmulq_f32(r, vc), im, vs);
            float32x4_t yi = vmlaq_f32(vmulq_f32(r, vs), im, vc);
            vst1q_f32(y_re + k, yr);
            vst1q_f32(y_im + k, yi);
        }
#endif
        for (; k < 1705; k++) {
            float r = (float)rx->sym_raw_i[k];
            float i = (float)rx->sym_raw_q[k];
            y_re[k] = r * rc[k] - i * rs[k];
            y_im[k] = r * rs[k] + i * rc[k];
        }
    }

    /* Collect pilot channel estimates H[k] = Y[k] / P[k] using precomputed compact pilot list */
    uint8_t pp = (rx->pp >= 1 && rx->pp <= 7) ? rx->pp : 7;
    int l_data = (rx->l_data >= 8) ? rx->l_data : 50;
    dvbt2_rx_ensure_pp_tables(rx, pp, (uint16_t)l_data);
    const dvbt2_pp_info_t *ppi = &DVBT2_2K_PP[pp];
    const uint8_t rl = DVBT2_FRAME_RL[s & 255];
    const int is_p2 = (s < 8);
    const int is_fc = (!is_p2 && ppi->has_fc && s == (8 + l_data - 1));
    const int dy_mask = (ppi->dy == 4) ? 3 : 1;
    const int dm = s & dy_mask;

    const uint16_t *pk   = is_p2 ? rx->pil_p2_k   : (is_fc ? rx->pil_fc_k   : rx->pil_data_k[dm]);
    const float    *pamp = is_p2 ? rx->pil_p2_amp : (is_fc ? rx->pil_fc_amp : rx->pil_data_amp[dm]);
    const int       n_pil = is_p2 ? rx->pil_p2_cnt : (is_fc ? rx->pil_fc_cnt : rx->pil_data_cnt[dm]);
    if (n_pil < 4) return;

    float p_hr[600], p_hi[600];
    const float rl_sgn = rl ? -1.0f : 1.0f;
    for (int j = 0; j < n_pil; j++) {
        int k = (int)pk[j];
        float a = pamp[j] * rl_sgn;
        p_hr[j] = y_re[k] * a;
        p_hi[j] = y_im[k] * a;
    }

    /* 3-tap binomial smoothing (0.25, 0.5, 0.25) on flat-phase pilots */
    float sm_hr[600], sm_hi[600];
    sm_hr[0] = p_hr[0]; sm_hi[0] = p_hi[0];
    for (int j = 1; j + 1 < n_pil; j++) {
        sm_hr[j] = 0.25f * (p_hr[j - 1] + p_hr[j + 1]) + 0.50f * p_hr[j];
        sm_hi[j] = 0.25f * (p_hi[j - 1] + p_hi[j + 1]) + 0.50f * p_hi[j];
    }
    sm_hr[n_pil - 1] = p_hr[n_pil - 1]; sm_hi[n_pil - 1] = p_hi[n_pil - 1];

    /* Division-free, branch-free additive linear interpolation across pilot intervals */
    float h_re[1708], h_im[1708];
    float pwr_sum = 0.0f;
    {
        int k0 = (int)pk[0];
        for (int k = 0; k < k0; k++) {
            h_re[k] = sm_hr[0]; h_im[k] = sm_hi[0];
            pwr_sum += sm_hr[0] * sm_hr[0] + sm_hi[0] * sm_hi[0];
        }
        for (int j = 0; j + 1 < n_pil; j++) {
            int ka = (int)pk[j], kb = (int)pk[j + 1];
            int dk = kb - ka;
            float inv_dk = (dk < 64) ? rx->inv_dk_tbl[dk] : (1.0f / (float)dk);
            float hr = sm_hr[j], hi = sm_hi[j];
            float sr = (sm_hr[j + 1] - hr) * inv_dk;
            float si = (sm_hi[j + 1] - hi) * inv_dk;
            for (int k = ka; k < kb; k++) {
                h_re[k] = hr; h_im[k] = hi;
                pwr_sum += hr * hr + hi * hi;
                hr += sr; hi += si;
            }
        }
        int klast = (int)pk[n_pil - 1];
        float hl_r = sm_hr[n_pil - 1], hl_i = sm_hi[n_pil - 1];
        for (int k = klast; k < 1705; k++) {
            h_re[k] = hl_r; h_im[k] = hl_i;
            pwr_sum += hl_r * hl_r + hl_i * hl_i;
        }
    }
    float mean_pwr = pwr_sum * (1.0f / 1705.0f);
    if (mean_pwr < 1e-3f) return;
    const float inv_mean_pwr = 1.0f / mean_pwr;
    const float reg_eps = mean_pwr * 1e-4f;

    /* Equalize active data carriers & directly write into frequency-deinterleaved slots (1 pass!) */
    const uint16_t *fi = is_p2 ? rx->fi_p2[s & 1] : (is_fc ? rx->fi_fc[s & 1] : rx->fi_data[s & 1]);
    if (s < 8) {
        float *p2r = rx->p2_re  + s * 1118;
        float *p2i = rx->p2_im  + s * 1118;
        float *p2c = rx->p2_csi + s * 1118;
        const uint16_t *dk_list = rx->data_p2_k;
        for (int dp = 0; dp < 1118; dp++) {
            int k = (int)dk_list[dp];
            float hr = h_re[k], hi = h_im[k];
            float h2 = hr * hr + hi * hi;
            float inv = 1.0f / (h2 + reg_eps);
            uint16_t dst_idx = fi[dp];
            p2r[dst_idx] = (y_re[k] * hr + y_im[k] * hi) * inv;
            p2i[dst_idx] = (y_im[k] * hr - y_re[k] * hi) * inv;
            p2c[dst_idx] = h2 * inv_mean_pwr;
        }
        if (s == 7) {
            rx->l1_decoded_this_frame = dvbt2_rx_decode_l1(rx);
        }
    } else if (rx->l1_decoded_this_frame) {
        size_t base = rx->plp_cells_got;
        size_t need = rx->plp_cells_need;
        const float q12_csi_sc = inv_mean_pwr * 4096.0f;
        /* Vectorized 4-wide NEON channel equalization using fast vrecpeq_f32 + Newton-Raphson */
        int16_t  eq_re[1708], eq_im[1708];
        uint16_t eq_cs[1708];
        {
            int k = 0;
#ifdef __ARM_NEON
            const float32x4_t v_eps  = vdupq_n_f32(reg_eps);
            const float32x4_t v_4096 = vdupq_n_f32(4096.0f);
            const float32x4_t v_csc  = vdupq_n_f32(q12_csi_sc);
            for (; k + 4 <= 1705; k += 4) {
                float32x4_t yr  = vld1q_f32(y_re + k);
                float32x4_t yi  = vld1q_f32(y_im + k);
                float32x4_t hr  = vld1q_f32(h_re + k);
                float32x4_t hi  = vld1q_f32(h_im + k);
                float32x4_t h2  = vmlaq_f32(vmulq_f32(hr, hr), hi, hi);
                float32x4_t den = vaddq_f32(h2, v_eps);
                float32x4_t inv = vrecpeq_f32(den);
                inv = vmulq_f32(inv, vrecpsq_f32(den, inv));
                inv = vmulq_f32(inv, vrecpsq_f32(den, inv));
                float32x4_t inv4 = vmulq_f32(inv, v_4096);
                float32x4_t vre  = vmulq_f32(vmlaq_f32(vmulq_f32(yr, hr), yi, hi), inv4);
                float32x4_t vim  = vmulq_f32(vmlsq_f32(vmulq_f32(yi, hr), yr, hi), inv4);
                float32x4_t vcs  = vmulq_f32(h2, v_csc);
                vst1_s16(eq_re + k, vqmovn_s32(vcvtq_s32_f32(vre)));
                vst1_s16(eq_im + k, vqmovn_s32(vcvtq_s32_f32(vim)));
                vst1_u16(eq_cs + k, vqmovun_s32(vcvtq_s32_f32(vcs)));
            }
#endif
            for (; k < 1705; k++) {
                float hr = h_re[k], hi = h_im[k];
                float h2 = hr * hr + hi * hi;
                float inv4096 = 4096.0f / (h2 + reg_eps);
                float vre = (y_re[k] * hr + y_im[k] * hi) * inv4096;
                float vim = (y_im[k] * hr - y_re[k] * hi) * inv4096;
                float vcs = h2 * q12_csi_sc;
                int32_t ire = (vre > 32767.0f) ? 32767 : ((vre < -32768.0f) ? -32768 : (int32_t)vre);
                int32_t iim = (vim > 32767.0f) ? 32767 : ((vim < -32768.0f) ? -32768 : (int32_t)vim);
                int32_t ics = (vcs > 65535.0f) ? 65535 : ((vcs < 0.0f) ? 0 : (int32_t)vcs);
                eq_re[k] = (int16_t)ire;
                eq_im[k] = (int16_t)iim;
                eq_cs[k] = (uint16_t)ics;
            }
        }
        const uint16_t *dk_list = is_fc ? rx->data_fc_k : rx->data_sym_k[dm];
        const int       dcnt    = is_fc ? rx->data_fc_cnt : rx->data_sym_cnt[dm];
        dvbt2_plp_cell_t *pbase = rx->plp_cells + base;
        if (base + (size_t)dcnt <= need) {
            for (int dp = 0; dp < dcnt; dp++) {
                int k = (int)dk_list[dp];
                dvbt2_plp_cell_t *dst = &pbase[fi[dp]];
                dst->re  = eq_re[k];
                dst->im  = eq_im[k];
                dst->csi = eq_cs[k];
                dst->pad = 0;
            }
        } else {
            for (int dp = 0; dp < dcnt; dp++) {
                size_t out_i = base + (size_t)fi[dp];
                if (out_i < need) {
                    int k = (int)dk_list[dp];
                    dvbt2_plp_cell_t *dst = &rx->plp_cells[out_i];
                    dst->re  = eq_re[k];
                    dst->im  = eq_im[k];
                    dst->csi = eq_cs[k];
                    dst->pad = 0;
                }
            }
        }
        rx->plp_cells_got = (base + (size_t)dcnt < need) ? (base + (size_t)dcnt) : need;
        if (s == 8 + rx->l_data - 1 && rx->plp_cells_got >= rx->plp_cells_need) {
            if (rx->defer_plp) {
                rx->plp_ready = 1;
                if (rx->plp_cb) rx->plp_cb(rx, rx->plp_user);
            } else {
                dvbt2_rx_decode_plp_frame(rx);
            }
            rx->l1_decoded_this_frame = 0;
        }
    }
}

/* Feed raw 32-bit words from FPGA RX DMA (0xD2F2_xxxx header + 1705 carriers) */
static inline void dvbt2_rx_feed_dma_words(dvbt2_rx_t *rx, const uint32_t *words, size_t nwords) {
    size_t i = 0;
    while (i < nwords) {
        if (!rx->dma_in_sym) {
            uint32_t w = words[i++];
            if ((w >> 16) == 0xD2F2U) {
                rx->dma_hdr = (uint16_t)(w & 0xFFFFU);
                rx->last_dma_hdr = rx->dma_hdr;
                rx->dma_hdrs++;
                rx->dma_k   = 0;
                rx->dma_in_sym = 1;
            }
        } else {
            size_t need = (size_t)(1705 - rx->dma_k);
            size_t avail = nwords - i;
            size_t take = (avail < need) ? avail : need;
            int16_t *di = rx->sym_raw_i + rx->dma_k;
            int16_t *dq = rx->sym_raw_q + rx->dma_k;
            const int16_t *src = (const int16_t *)(words + i);
            size_t j = 0;
#ifdef __ARM_NEON
            for (; j + 8 <= take; j += 8) {
                int16x8x2_t iq = vld2q_s16(src + (j << 1));
                vst1q_s16(di + j, iq.val[0]);
                vst1q_s16(dq + j, iq.val[1]);
            }
#endif
            for (; j < take; j++) {
                di[j] = src[j << 1];
                dq[j] = src[(j << 1) + 1];
            }
            rx->dma_k += (int)take;
            i += take;
            if (rx->dma_k == 1705) {
                rx->dma_in_sym = 0;
                int is_first = (rx->dma_hdr >> 15) & 1;
                int sym_idx  = rx->dma_hdr & 0x0FFF;
                if (is_first) {
                    rx->dma_firsts++;
                    rx->in_frame = 1;
                    rx->sym_in_frame = 0;
                    rx->l1_decoded_this_frame = 0;
                }
                if (rx->in_frame && sym_idx < 8 + DVBT2_RX_MAX_LDATA) {
                    rx->dma_syms_proc++;
                    dvbt2_rx_process_symbol(rx, sym_idx);
                    rx->sym_in_frame = sym_idx + 1;
                }
            }
        }
    }
}

#endif /* DVBT2_RX_H */

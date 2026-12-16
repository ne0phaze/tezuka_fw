// dvbt_mux.h - TEZUKA transmitter multiplexer: several input programs -> one MPTS with DVB SI
//
// Each source (the RTMP feed, the repeater PC's spectrum + IAX feed over UDP, ...) is one input MPEG-TS
// program and becomes one output DVB service with its own PCR clock (no re-timing across sources).
// The modulator thread calls mux_next() once per output packet slot (CBR at the channel mux rate);
// ingest threads call mux_source_push(). Header-only; also used by the host tool sim/tb_mux.c.
//
// Output, per service i: PMT pid_base, first video pid_base+1 (carries the PCR), audio pid_base+2,
// pid_base+4, +5 ... (pid_base+3 is skipped: for service 1, base 0x640, it is the WW7T data PID 0x643).
// Service 1 therefore keeps the single-program layout receivers already know (SID 435, PMT 0x640,
// V 0x641, A 0x642, data 0x643).
//
// Tables: PAT/PMT every 100 ms, SDT / NIT / EIT p/f every 500 ms, TDT / TOT every 5 s (only once the
// clock is synced), WW7T directory (table 0xFD on 0x643) every 1 s.
//
// PCR: per source clock recovery. The source's PCR is fitted against packet arrival time (least-squares
// slope for the clock rate, lower envelope for the offset, so network jitter only ever adds delay), the
// output clock rate is steered like a PLL (no rate jumps), and every output PCR is the output slot
// time mapped into the source clock.
// The output PCR therefore follows the CBR output position exactly (no jitter from the network or the
// queue) while staying on the source's own time base, so its PTS / DTS are untouched. PCR-only packets
// are inserted when a source sends PCRs less often than every 30 ms (DVB limit 40 ms).
#ifndef DVBT_MUX_H
#define DVBT_MUX_H

#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include "dvbt_si.h"

#define MUX_MAX_SRC     4
#define MUX_MAX_ES      8
#define MUX_Q_PKTS      4096        // per source (~1.3 s at 4.5 Mbit/s)
#define MUX_Q_MAX_NS    500000000LL // drop oldest beyond 500 ms of queued input (at ingest)
#define MUX_Q_EXPIRE_NS 1500000000LL // scheduler: drop packets this far behind the output slot clock
                                     // (> MUX_Q_MAX_NS + the slot clock's max lead over real time, 1 s)
#define MUX_RUN_NS      2000000000LL
#define MUX_DATA_PID    0x0643
#define MUX_CS_N        64           // recent PCR samples for the offset envelope
#define MUX_CS_BLK      32           // 2 s blocks for the clock-rate fit (64 s)
#define MUX_PCR_GAP_NS  30000000LL   // insert a PCR-only packet after 30 ms without a PCR
#define MUX_PLL_TAU     20.0         // s: offset error is corrected through the rate over ~20 s
#define MUX_DK_MAX      2e-6         // max change of the output clock rate: 2 ppm per second
#define MUX_PCR_WRAP    ((double)(1ULL << 33) * 300.0)

typedef struct { uint8_t pkt[188]; int64_t t_ns; } MuxQPkt;

typedef struct {
    uint16_t in_pid, out_pid;
    uint8_t  type;
    uint8_t  is_video, is_audio, is_data;
    uint8_t  desc[64];
    uint16_t desc_len;
    int      audio_index;            // 0.. among the source's audio streams
    uint64_t out_pkts;
    int      in_cc;                  // last input continuity counter (-1 = none yet)
} MuxEs;

// PSI section reassembly for one input PID (sections may span packets)
typedef struct { uint8_t buf[1024]; int len, need; } MuxSecAsm;

// section boundary tracking on an output PID (no bytes kept): open while a section is incomplete
typedef struct { int rem; uint8_t hdr[3]; int hn; } MuxSecTrk;

typedef struct {
    // ---- configuration (under Mux.lock) ----
    int      enabled;
    char     kind[8];                // "rtmp", "udp", "tcp"
    int      port;
    char     key[48];
    uint16_t sid, lcn, pid_base;
    int      priority;               // 1 = never rate-capped (service 1)
    int      cap_kbps;               // > 0: token-bucket cap for non-priority sources
    char     name[33];               // service name ("" -> derived from the callsign)
    char     provider[33];
    char     ev_name[48], ev_text[96];
    char     audio_lang[4][4];
    char     audio_label[4][16];
    // ---- runtime (under lock) ----
    pthread_mutex_t lock;
    MuxQPkt* q;
    int      q_head, q_count;
    uint16_t in_pmt_pid;             // from the source PAT (first program)
    int      in_pmt_ver;             // -1 until parsed
    uint32_t in_pmt_crc;             // CRC of the PMT section the ES map was built from (0 = none)
    MuxSecAsm psi_asm[2];            // [0] PAT, [1] PMT
    uint16_t in_pcr_pid, out_pcr_pid;
    int      n_es;
    MuxEs    es[MUX_MAX_ES];
    int      map_gen;                // bumps whenever the ES map changes
    int      sess_gen;               // bumps when the source restarts (a new publisher session)
    int64_t  last_rx_ns;
    int      disc_pending;           // set the discontinuity flag on the next PCR (source restart)
    double   tokens_bits;
    int64_t  tok_ns;
    // stats
    uint64_t in_pkts, out_pkts, drop_pkts, cap_skips, pcr_count, pcr_inserted, cs_resets, in_cc_err;
    int64_t  delay_max_ns, delay_sum_ns;
    // clock recovery (under lock): samples of (unwrapped input PCR in ns, arrival ns)
    double   cs_x[MUX_CS_N], cs_y[MUX_CS_N];
    int      cs_n, cs_head;
    double   cs_k, cs_kest, cs_off, cs_off_target;   // model: t_arrival = cs_off + cs_k * pcr_ns
    int      cs_locked;
    int64_t  cs_upd_ns;
    double   pcr_wraps;                       // input PCR unwrap: number of 2^33*300 wraps
    double   blk_x0, blk_min, blk_minx;       // current 2 s block: start, min(arrival - pcr) and where
    int      blk_n;
    double   bx[32], bo[32];                  // block minima (x, arrival - pcr)
    int      bn, bhead;
    double   pcr_last_raw;
    int64_t  last_pcr_slot_ns;                // output slot time of the last PCR we emitted
    double   pcr_err_max_ns;                  // |restamped - model| seen at lock time (diagnostic)
} MuxSource;

typedef struct {
    pthread_mutex_t lock;
    int        enabled;
    int        n_src;
    MuxSource  src[MUX_MAX_SRC];
    uint16_t   tsid, onid, network_id;
    char       network_name[33];
    int        default_src;
    int        default_audio;        // index into the default source's audio streams
    SiDelivery dv;
    int        muxrate_bps;
    // output state (mod thread)
    uint8_t    cc[8192];
    uint8_t    pend[64][188];
    int        pend_head, pend_count;
    int64_t    slot;
    int64_t    next_pat, next_sdt, next_nit, next_eit, next_tdt, next_dir;
    // table versions + content signatures (CRC of the last body) for automatic version bumps
    uint8_t    ver_pat, ver_pmt[MUX_MAX_SRC], ver_sdt, ver_nit, ver_eit[MUX_MAX_SRC][2], ver_dir;
    uint32_t   sig_pat, sig_pmt[MUX_MAX_SRC], sig_sdt, sig_nit, sig_eit[MUX_MAX_SRC][2], sig_dir;
    // output stats
    uint64_t   out_pkts, null_pkts, si_pkts, data_pkts;
    char       callsign[32];
    int        map_gen_sent[MUX_MAX_SRC];   // ES map generation last signalled in a PMT
    int        pend_remap;                  // the pending SI holds a changed PMT: media waits behind it
    // WW7T directory: built on its timer, sent only at a section boundary of PID 0x643
    uint8_t    dir_sec[188];
    size_t     dir_len;
    MuxSecTrk  data_trk;                    // forwarded sections on 0x643
    int64_t    data_trk_ns;                 // slot time of the last forwarded 0x643 packet
    int        data_trk_sess;               // source 1's session the open section belongs to
} Mux;

#define MUX_DATA_SEC_STALE_NS 500000000LL   // an unfinished 0x643 section older than this is abandoned

// ------------------------------------------------------------------------------------------------
static inline int64_t mux_now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static inline void mux_init(Mux* m) {
    memset(m, 0, sizeof(*m));
    pthread_mutex_init(&m->lock, NULL);
    m->tsid = 435; m->onid = 435; m->network_id = 435;
    snprintf(m->network_name, sizeof(m->network_name), "TEZUKA");
    for (int i = 0; i < MUX_MAX_SRC; ++i) {
        MuxSource* s = &m->src[i];
        pthread_mutex_init(&s->lock, NULL);
        s->q = (MuxQPkt*)calloc(MUX_Q_PKTS, sizeof(MuxQPkt));
        if (!s->q) { fprintf(stderr, "[mux] OOM allocating source %d queue\n", i); }
        s->in_pmt_ver = -1;
        s->sid = (uint16_t)(435 + i);
        s->lcn = (uint16_t)(1 + i);
        s->pid_base = (uint16_t)(0x640 + 0x10 * i);
        s->priority = (i == 0);
        snprintf(s->provider, sizeof(s->provider), "TEZUKA");
    }
    m->ver_pat = 1; m->ver_sdt = 1; m->ver_nit = 1; m->ver_dir = 1;
}

static inline int mux_is_video(uint8_t t) { return t == 0x01 || t == 0x02 || t == 0x10 || t == 0x1B || t == 0x24; }
static inline int mux_is_audio(uint8_t t, const uint8_t* d, int dl) {
    if (t == 0x03 || t == 0x04 || t == 0x0F || t == 0x11 || t == 0x81 || t == 0x87) return 1;
    if (t == 0x06) {   // PES private data: AC-3 / E-AC-3 / AAC descriptors mark audio
        for (int i = 0; i + 1 < dl; i += 2 + d[i + 1])
            if (d[i] == 0x6A || d[i] == 0x7A || d[i] == 0x7C) return 1;
    }
    return 0;
}

// Copy only whole descriptors from a descriptor loop into dst (at most cap bytes); returns the bytes copied.
// A descriptor that does not fit, or that the loop truncates, ends the copy.
static inline int mux_copy_desc(uint8_t* dst, int cap, const uint8_t* src, int len) {
    int o = 0;
    for (int d = 0; d + 2 <= len; ) {
        int dl = 2 + src[d + 1];
        if (d + dl > len || o + dl > cap) break;
        memcpy(dst + o, src + d, (size_t)dl);
        o += dl; d += dl;
    }
    return o;
}

// Output PIDs per service (base = pid_base): +0 PMT, +1 video, +2 +4..+8 audio (+3 is 0x643 for service 1),
// +9..+0xE other streams, +0xF PCR-only. The next service starts at base + 0x10, so they never overlap.
#define MUX_OTHER_PIDS 6

// Build the output ES map for a source from its parsed PMT (under s->lock). A stream with no free output
// PID gets out_pid 0: it is left out of the PMT and its packets are dropped.
static inline void mux_map_es(MuxSource* s, int is_first_service) {
    int next_audio = 0, next_other = 0;
    int have_video = 0;
    static const uint16_t audio_pids[] = {2, 4, 5, 6, 7, 8};
    for (int i = 0; i < s->n_es; ++i) {
        MuxEs* e = &s->es[i];
        e->is_video = (uint8_t)(!have_video && mux_is_video(e->type));
        e->is_audio = (uint8_t)mux_is_audio(e->type, e->desc, e->desc_len);
        int ww7t = 0;
        for (int k = 0; k + 6 <= e->desc_len && k + 2 + e->desc[k + 1] <= e->desc_len; k += 2 + e->desc[k + 1])
            if (e->desc[k] == 0x05 && e->desc[k + 1] >= 4 && memcmp(&e->desc[k + 2], "WW7T", 4) == 0) ww7t = 1;
        e->is_data = (uint8_t)(!e->is_video && !e->is_audio && (ww7t || e->in_pid == MUX_DATA_PID));
        e->out_pid = 0;
        if (e->is_video) { e->out_pid = (uint16_t)(s->pid_base + 1); have_video = 1; }
        else if (e->is_audio && next_audio < 6) { e->audio_index = next_audio; e->out_pid = (uint16_t)(s->pid_base + audio_pids[next_audio++]); }
        else if (e->is_data && is_first_service) e->out_pid = MUX_DATA_PID;
        else if (next_other < MUX_OTHER_PIDS) e->out_pid = (uint16_t)(s->pid_base + 9 + next_other++);
        if (e->is_audio && !e->out_pid) e->is_audio = 0;
    }
    s->out_pcr_pid = 0;
    for (int i = 0; i < s->n_es; ++i)
        if (s->es[i].in_pid == s->in_pcr_pid) s->out_pcr_pid = s->es[i].out_pid;
    if (!s->out_pcr_pid && s->in_pcr_pid != 0x1FFF) s->out_pcr_pid = (uint16_t)(s->pid_base + 0xF);  // PCR-only PID
    s->map_gen++;
}

static inline void mux_parse_section(MuxSource* s, const uint8_t* sec, int len, uint16_t pid, int first_service) {
    if (len < 12 || si_crc32(sec, (size_t)len) != 0) return;
    if (pid == 0 && sec[0] == 0x00) {
        for (int i = 8; i + 4 <= len - 4; i += 4) {
            uint16_t prog = (uint16_t)((sec[i] << 8) | sec[i + 1]);
            uint16_t pmt = (uint16_t)(((sec[i + 2] & 0x1F) << 8) | sec[i + 3]);
            if (prog != 0) {
                if (pmt != s->in_pmt_pid) { s->in_pmt_pid = pmt; s->in_pmt_ver = -1; s->in_pmt_crc = 0; s->psi_asm[1].need = 0; }
                break;
            }
        }
    } else if (s->in_pmt_pid && pid == s->in_pmt_pid && sec[0] == 0x02) {
        // compare the content (its CRC), not only the version: a new publisher may reuse PID and version
        uint32_t crc = ((uint32_t)sec[len - 4] << 24) | ((uint32_t)sec[len - 3] << 16) | ((uint32_t)sec[len - 2] << 8) | sec[len - 1];
        if (s->in_pmt_crc && crc == s->in_pmt_crc) return;
        s->in_pmt_crc = crc;
        // remember the old stream list: queued packets belong to it
        int old_n = s->n_es;
        uint32_t old_key[MUX_MAX_ES];
        for (int k = 0; k < old_n; ++k) old_key[k] = ((uint32_t)s->es[k].in_pid << 8) | s->es[k].type;
        s->in_pmt_ver = (sec[5] >> 1) & 0x1F;
        s->in_pcr_pid = (uint16_t)(((sec[8] & 0x1F) << 8) | sec[9]);
        int pil = ((sec[10] & 0x0F) << 8) | sec[11];
        int i = 12 + pil, end = len - 4;
        s->n_es = 0;
        while (i + 5 <= end && s->n_es < MUX_MAX_ES) {
            MuxEs* e = &s->es[s->n_es];
            memset(e, 0, sizeof(*e));
            e->in_cc = -1;
            e->type = sec[i];
            e->in_pid = (uint16_t)(((sec[i + 1] & 0x1F) << 8) | sec[i + 2]);
            int esl = ((sec[i + 3] & 0x0F) << 8) | sec[i + 4];
            if (i + 5 + esl > end) break;
            e->desc_len = (uint16_t)mux_copy_desc(e->desc, (int)sizeof(e->desc), &sec[i + 5], esl);
            s->n_es++;
            i += 5 + esl;
        }
        // a different stream list (PIDs or stream types): the queued packets were sent under the old PMT
        // and could be a different stream or codec on a reused PID, so they are dropped, not remapped
        int changed = (old_n != s->n_es);
        for (int k = 0; !changed && k < old_n; ++k)
            changed = (old_key[k] != (((uint32_t)s->es[k].in_pid << 8) | s->es[k].type));
        if (old_n > 0 && changed && s->q_count > 0) {
            s->drop_pkts += (uint64_t)s->q_count;
            s->q_head = 0; s->q_count = 0;
            s->disc_pending = 1;
        }
        mux_map_es(s, first_service);
    }
}

// append payload bytes to a PSI section being assembled; parses every section that completes
static inline void mux_asm_bytes(MuxSource* s, MuxSecAsm* a, const uint8_t* d, int n, uint16_t pid, int first) {
    int i = 0;
    while (i < n && a->need > 0) {
        if (a->len < 3) {                                       // header: learn the section length
            a->buf[a->len++] = d[i++];
            if (a->len == 3) {
                int tot = 3 + (((a->buf[1] & 0x0F) << 8) | a->buf[2]);
                if (tot > (int)sizeof(a->buf) || tot < 12) { a->need = 0; a->len = 0; return; }
                a->need = tot;
            }
            continue;
        }
        int k = a->need - a->len;
        if (k > n - i) k = n - i;
        memcpy(a->buf + a->len, d + i, (size_t)k);
        a->len += k; i += k;
        if (a->len == a->need) {
            mux_parse_section(s, a->buf, a->len, pid, first);
            a->need = 0; a->len = 0;
            if (i < n && d[i] != 0xFF) a->need = 3;            // another section follows in this packet
        }
    }
}

// one input PAT / PMT packet (under s->lock); sections may span several packets
static inline void mux_parse_psi(MuxSource* s, const uint8_t* p, uint16_t pid, int first_service) {
    MuxSecAsm* a = &s->psi_asm[pid == 0 ? 0 : 1];
    int afc = (p[3] >> 4) & 3, off = 4;
    if (afc == 0 || afc == 2) return;
    if (afc == 3) off += 1 + p[4];
    if (off >= 188) return;
    const uint8_t* d = p + off;
    int n = 188 - off;
    if (p[1] & 0x40) {                                          // PUSI: pointer field
        int ptr = d[0];
        if (1 + ptr > n) { a->need = 0; a->len = 0; return; }
        if (a->need > 0) mux_asm_bytes(s, a, d + 1, ptr, pid, first_service);   // tail of the previous one
        a->need = 3; a->len = 0;
        mux_asm_bytes(s, a, d + 1 + ptr, n - 1 - ptr, pid, first_service);
    } else if (a->need > 0) {
        mux_asm_bytes(s, a, d, n, pid, first_service);
    }
}

// section boundary tracking on an output PID: feed every forwarded packet of that PID
static inline void mux_trk_bytes(MuxSecTrk* t, const uint8_t* d, int n) {
    int i = 0;
    while (i < n) {
        if (t->rem > 0) { int k = (n - i < t->rem) ? n - i : t->rem; t->rem -= k; i += k; continue; }
        if (t->hn == 0 && d[i] == 0xFF) return;                // stuffing to the end of the packet
        t->hdr[t->hn++] = d[i++];
        if (t->hn == 3) { t->rem = ((t->hdr[1] & 0x0F) << 8) | t->hdr[2]; t->hn = 0; }
    }
}

static inline void mux_trk_packet(MuxSecTrk* t, const uint8_t* p) {
    int afc = (p[3] >> 4) & 3, off = 4;
    if (afc == 0 || afc == 2) return;
    if (afc == 3) off += 1 + p[4];
    if (off >= 188) return;
    const uint8_t* d = p + off;
    int n = 188 - off;
    if (p[1] & 0x40) {
        int ptr = d[0];
        if (1 + ptr > n) { t->rem = 0; t->hn = 0; return; }
        mux_trk_bytes(t, d + 1, ptr);                           // finishes the previous section
        t->rem = 0; t->hn = 0;
        mux_trk_bytes(t, d + 1 + ptr, n - 1 - ptr);
    } else if (t->rem > 0 || t->hn > 0) {
        mux_trk_bytes(t, d, n);
    }
}

static inline int mux_trk_open(const MuxSecTrk* t) { return t->rem > 0 || t->hn > 0; }

// ---- clock recovery ---------------------------------------------------------------------------
static inline int mux_pcr_get(const uint8_t* p, uint64_t* pcr);

// add one (input PCR, arrival) sample (under s->lock). Model: t_arrival = cs_off + cs_k * pcr_ns.
// Clock recovery like a PLL, so the output PCR rate never jumps:
//  - cs_kest: source clock rate from a straight line through per-block minimum delays (2 s blocks, up to
//    64 s); the minimum of each block discards network jitter, the long baseline gives < 1 ppm.
//  - offset error e = lower envelope of the recent samples (least-delayed packet) - model offset.
//  - the model rate cs_k steers toward cs_kest + e / MUX_PLL_TAU, changing by at most MUX_DK_MAX per
//    second; the model stays continuous at every update. Locks on the first PCR with rate 1.
static inline void mux_cs_sample(MuxSource* s, uint64_t pcr27, int64_t t_ns) {
    double raw = (double)pcr27;
    if (s->cs_n && raw + MUX_PCR_WRAP / 2 < s->pcr_last_raw) s->pcr_wraps += 1.0;   // PCR wrapped
    s->pcr_last_raw = raw;
    double x = (raw + s->pcr_wraps * MUX_PCR_WRAP) / 0.027;                       // ns on the source clock
    double y = (double)t_ns;
    if (s->cs_locked && fabs(y - (s->cs_off + s->cs_k * x)) > 5e8) {             // jump: restart
        s->cs_n = 0; s->cs_head = 0; s->bn = 0; s->bhead = 0; s->blk_n = 0;   // the rings refill from 0
        s->cs_locked = 0; s->disc_pending = 1; s->cs_resets++;
    }
    s->cs_x[s->cs_head] = x; s->cs_y[s->cs_head] = y;
    s->cs_head = (s->cs_head + 1) % MUX_CS_N;
    if (s->cs_n < MUX_CS_N) s->cs_n++;
    // per-block minimum of (arrival - pcr) -> source clock rate estimate
    double d0 = y - x;
    if (s->blk_n == 0) { s->blk_x0 = x; s->blk_min = d0; s->blk_minx = x; }
    else if (d0 < s->blk_min) { s->blk_min = d0; s->blk_minx = x; }
    s->blk_n++;
    if (x - s->blk_x0 >= 2e9) {
        s->bx[s->bhead] = s->blk_minx; s->bo[s->bhead] = s->blk_min;
        s->bhead = (s->bhead + 1) % MUX_CS_BLK;
        if (s->bn < MUX_CS_BLK) s->bn++;
        s->blk_n = 0;
        if (s->bn >= 3) {
            double xr = s->bx[(s->bhead + MUX_CS_BLK - 1) % MUX_CS_BLK], sx = 0, so = 0, sxx = 0, sxo = 0;
            for (int i = 0; i < s->bn; ++i) { double u = s->bx[i] - xr, v = s->bo[i]; sx += u; so += v; sxx += u * u; sxo += u * v; }
            double n = (double)s->bn, den = n * sxx - sx * sx;
            double drift = (den > 0) ? (n * sxo - sx * so) / den : 0.0;
            if (drift > 300e-6) drift = 300e-6;
            if (drift < -300e-6) drift = -300e-6;
            s->cs_kest = 1.0 + drift;
        }
    }
    if (!s->cs_locked) {
        s->cs_k = 1.0; s->cs_kest = 1.0;
        s->cs_off = y - x; s->cs_locked = 1; s->cs_upd_ns = t_ns;
        return;
    }
    double env = 1e300;
    for (int i = 0; i < s->cs_n; ++i) { double o = s->cs_y[i] - s->cs_k * s->cs_x[i]; if (o < env) env = o; }
    s->cs_off_target = env;
    double e = env - s->cs_off;                             // > 0: packets arrive later than the model
    double kt = s->cs_kest + e / (MUX_PLL_TAU * 1e9);
    if (kt > s->cs_kest + 50e-6) kt = s->cs_kest + 50e-6;
    if (kt < s->cs_kest - 50e-6) kt = s->cs_kest - 50e-6;
    double dt = (double)(t_ns - s->cs_upd_ns) * 1e-9;
    double dkmax = MUX_DK_MAX * (dt > 0 ? dt : 0);
    double dk = kt - s->cs_k;
    if (dk > dkmax) dk = dkmax;
    if (dk < -dkmax) dk = -dkmax;
    double cur = s->cs_off + s->cs_k * x;                   // keep the model continuous at this point
    s->cs_k += dk;
    s->cs_off = cur - s->cs_k * x;
    s->cs_upd_ns = t_ns;
}

// output PCR (27 MHz, wrapped) for a packet leaving at t_slot_ns
static inline uint64_t mux_cs_pcr(const MuxSource* s, int64_t t_slot_ns) {
    double x = ((double)t_slot_ns - s->cs_off) / s->cs_k;      // ns on the source clock
    double p = fmod(x * 0.027, MUX_PCR_WRAP);
    if (p < 0) p += MUX_PCR_WRAP;
    return (uint64_t)llround(p) % (uint64_t)MUX_PCR_WRAP;
}

// Ingest: n packets that arrived at t_ns (CLOCK_MONOTONIC) for source si
static inline void mux_source_push(Mux* m, int si, const uint8_t* pkts, int n, int64_t t_ns) {
    if (si < 0 || si >= MUX_MAX_SRC) return;
    MuxSource* s = &m->src[si];
    pthread_mutex_lock(&s->lock);
    if (s->last_rx_ns && t_ns - s->last_rx_ns > 1000000000LL) {    // source restarted: a new session
        s->disc_pending = 1;
        s->sess_gen++;
        s->in_pmt_crc = 0;                           // re-read its PMT even if PID and version are the same
        s->psi_asm[0].need = s->psi_asm[1].need = 0;
        for (int k = 0; k < s->n_es; ++k) s->es[k].in_cc = -1;
    }
    for (int k = 0; k < n; ++k) {
        const uint8_t* p = pkts + 188 * k;
        if (p[0] != 0x47) continue;
        uint16_t pid = (uint16_t)(((p[1] & 0x1F) << 8) | p[2]);
        s->in_pkts++;
        if (pid == 0x1FFF) continue;
        if (pid == 0 || (s->in_pmt_pid && pid == s->in_pmt_pid)) { mux_parse_psi(s, p, pid, si == 0); continue; }
        if (pid < 0x20) continue;                    // the source's own SI is replaced by ours
        uint64_t pcr_in;
        if (pid == s->in_pcr_pid && mux_pcr_get(p, &pcr_in)) mux_cs_sample(s, pcr_in, t_ns);
        if (s->q_count >= MUX_Q_PKTS) {              // full: drop the oldest
            s->q_head = (s->q_head + 1) % MUX_Q_PKTS; s->q_count--; s->drop_pkts++;
        }
        MuxQPkt* q = &s->q[(s->q_head + s->q_count) % MUX_Q_PKTS];
        memcpy(q->pkt, p, 188);
        q->t_ns = t_ns;
        s->q_count++;
    }
    while (s->q_count > 0 && t_ns - s->q[s->q_head].t_ns > MUX_Q_MAX_NS) {   // too old: shed
        s->q_head = (s->q_head + 1) % MUX_Q_PKTS; s->q_count--; s->drop_pkts++;
    }
    s->last_rx_ns = t_ns;
    pthread_mutex_unlock(&s->lock);
}

// caller holds s->lock (last_rx_ns is written by the ingest threads under it)
static inline int mux_src_running(const MuxSource* s, int64_t now) {
    return s->enabled && s->last_rx_ns && (now - s->last_rx_ns) < MUX_RUN_NS;
}

// for callers that hold only the mux lock
static inline int mux_src_running_lk(MuxSource* s, int64_t now) {
    pthread_mutex_lock(&s->lock);
    int r = mux_src_running(s, now);
    pthread_mutex_unlock(&s->lock);
    return r;
}

// ---- SI generation -------------------------------------------------------------------------------
static inline void mux_pend_section(Mux* m, const uint8_t* sec, size_t len, uint16_t pid) {
    uint8_t tmp[8][188];
    int n = si_section_to_ts(sec, len, pid, &m->cc[pid], tmp, 8);
    for (int i = 0; i < n && m->pend_count < 64; ++i) {
        memcpy(m->pend[(m->pend_head + m->pend_count) % 64], tmp[i], 188);
        m->pend_count++;
    }
}

// bump `ver` when the table body (everything except the version byte and CRC) changed
static inline void mux_version(uint8_t* sec, size_t len, uint8_t* ver, uint32_t* sig, int long_form) {
    if (!len) return;
    uint8_t save = sec[5];
    if (long_form) sec[5] = 0;
    uint32_t c = si_crc32(sec, len - (long_form ? 4 : 0));
    if (long_form) sec[5] = save;
    if (*sig && c != *sig) *ver = (uint8_t)((*ver + 1) & 0x1F);
    *sig = c;
}

static inline size_t mux_rebuild(uint8_t* sec, size_t len, uint8_t ver) {
    sec[5] = (uint8_t)(0xC1 | ((ver & 0x1F) << 1));
    uint32_t c = si_crc32(sec, len - 4);
    sec[len - 4] = (uint8_t)(c >> 24); sec[len - 3] = (uint8_t)(c >> 16);
    sec[len - 2] = (uint8_t)(c >> 8);  sec[len - 1] = (uint8_t)c;
    return len;
}

static inline void mux_service_name(const Mux* m, const MuxSource* s, int i, char* out, size_t n) {
    if (s->name[0]) snprintf(out, n, "%s", s->name);
    else if (i == 0) snprintf(out, n, "%s", m->callsign[0] ? m->callsign : "TEZUKA");
    else snprintf(out, n, "%.20s Spectrum", m->callsign[0] ? m->callsign : "TEZUKA");
}

static inline int mux_clock_synced(time_t now) { return now > 1735689600; }   // after 2025-01-01

// Receivers such as the HiDes IT9070 IRDs play the first audio stream listed in the PMT. Move the default
// service's chosen audio stream (default_audio, an index among the source's audio streams) ahead of the
// other audio entries; the rest keep their order. The PMT content changes, so mux_version() bumps the
// version and receivers re-read it and switch audio without losing lock. Out-of-range index: no change.
static inline void mux_pmt_default_audio_first(SiEs* es, int* es_audio, int ne, int default_audio) {
    int first = -1, want = -1;
    for (int k = 0; k < ne; ++k) {
        if (es_audio[k] < 0) continue;
        if (first < 0) first = k;
        if (es_audio[k] == default_audio) { want = k; break; }
    }
    if (first < 0 || want <= first) return;
    SiEs keep = es[want];
    int keep_a = es_audio[want];
    for (int k = want; k > first; --k) { es[k] = es[k - 1]; es_audio[k] = es_audio[k - 1]; }
    es[first] = keep;
    es_audio[first] = keep_a;
}

static inline void mux_emit_pat_pmt(Mux* m) {
    uint8_t sec[SI_MAX_SECTION];
    uint16_t sids[MUX_MAX_SRC], pmts[MUX_MAX_SRC];
    int n = 0;
    for (int i = 0; i < m->n_src; ++i) if (m->src[i].enabled) { sids[n] = m->src[i].sid; pmts[n] = m->src[i].pid_base; n++; }
    size_t l = si_build_pat(sec, sizeof(sec), m->tsid, 0, SI_PID_NIT, n, sids, pmts);
    mux_version(sec, l, &m->ver_pat, &m->sig_pat, 1);
    if (l) { mux_rebuild(sec, l, m->ver_pat); mux_pend_section(m, sec, l, SI_PID_PAT); }
    for (int i = 0; i < m->n_src; ++i) {
        MuxSource* s = &m->src[i];
        if (!s->enabled) continue;
        SiEs es[MUX_MAX_ES + 1];
        int es_audio[MUX_MAX_ES + 1];                     // source audio index of each entry, -1 = not audio
        int ne = 0;
        pthread_mutex_lock(&s->lock);
        uint16_t pcr = s->out_pcr_pid ? s->out_pcr_pid : 0x1FFF;
        for (int k = 0; k < s->n_es && ne < MUX_MAX_ES; ++k) {
            MuxEs* e = &s->es[k];
            if (e->is_data && i == 0) continue;           // the WW7T entry is added below, once
            if (!e->out_pid) continue;                    // no free output PID: not carried
            es_audio[ne] = e->is_audio ? e->audio_index : -1;
            SiEs* o = &es[ne++];
            o->stream_type = e->type;
            o->pid = e->out_pid;
            o->desc_len = 0;
            const char* lang = (e->is_audio && e->audio_index < 4) ? s->audio_lang[e->audio_index] : "";
            for (int d = 0; d + 2 <= e->desc_len; d += 2 + e->desc[d + 1]) {  // keep the source's descriptors
                int dl = 2 + e->desc[d + 1];
                if (d + dl > e->desc_len) break;                              // whole descriptors only
                if (lang[0] && e->desc[d] == 0x0A) continue;                  // ... except a replaced language
                if (o->desc_len + dl > (int)sizeof(o->desc) - 6) break;
                memcpy(&o->desc[o->desc_len], &e->desc[d], (size_t)dl);
                o->desc_len = (uint16_t)(o->desc_len + dl);
            }
            if (lang[0]) o->desc_len = (uint16_t)(o->desc_len + si_desc_iso639(&o->desc[o->desc_len], lang));
        }
        pthread_mutex_unlock(&s->lock);
        if (i == m->default_src) mux_pmt_default_audio_first(es, es_audio, ne, m->default_audio);
        if (i == 0) {
            SiEs* o = &es[ne++];
            o->stream_type = 0x05; o->pid = MUX_DATA_PID;
            o->desc_len = (uint16_t)si_desc_registration(o->desc, "WW7T");
        }
        l = si_build_pmt(sec, sizeof(sec), s->sid, 0, pcr, es, ne);
        mux_version(sec, l, &m->ver_pmt[i], &m->sig_pmt[i], 1);
        if (l) { mux_rebuild(sec, l, m->ver_pmt[i]); mux_pend_section(m, sec, l, s->pid_base); }
    }
}

static inline void mux_services(Mux* m, SiService* sv, int* n, int64_t now_ns, int eit_ok) {
    *n = 0;
    for (int i = 0; i < m->n_src; ++i) {
        MuxSource* s = &m->src[i];
        if (!s->enabled) continue;
        SiService* o = &sv[(*n)++];
        memset(o, 0, sizeof(*o));
        o->sid = s->sid; o->lcn = s->lcn;
        o->running = (uint8_t)mux_src_running_lk(s, now_ns);
        o->eit_pf = (uint8_t)eit_ok;
        snprintf(o->provider, sizeof(o->provider), "%s", s->provider[0] ? s->provider : "TEZUKA");
        mux_service_name(m, s, i, o->name, sizeof(o->name));
    }
}

static inline void mux_emit_sdt_nit_eit(Mux* m, int64_t now_ns, time_t now) {
    uint8_t sec[SI_MAX_SECTION];
    SiService sv[MUX_MAX_SRC];
    int n = 0, eit_ok = mux_clock_synced(now);
    mux_services(m, sv, &n, now_ns, eit_ok);
    size_t l = si_build_sdt(sec, sizeof(sec), m->tsid, m->onid, 0, sv, n);
    mux_version(sec, l, &m->ver_sdt, &m->sig_sdt, 1);
    if (l) { mux_rebuild(sec, l, m->ver_sdt); mux_pend_section(m, sec, l, SI_PID_SDT); }
    l = si_build_nit(sec, sizeof(sec), m->network_id, 0, m->network_name, m->tsid, m->onid, &m->dv, sv, n);
    mux_version(sec, l, &m->ver_nit, &m->sig_nit, 1);
    if (l) { mux_rebuild(sec, l, m->ver_nit); mux_pend_section(m, sec, l, SI_PID_NIT); }
    if (!eit_ok) return;
    int k = 0;
    for (int i = 0; i < m->n_src; ++i) {
        MuxSource* s = &m->src[i];
        if (!s->enabled) continue;
        SiEvent ev;
        memset(&ev, 0, sizeof(ev));
        time_t hour = now - (now % 3600);
        ev.event_id = (uint16_t)((hour / 3600) & 0xFFFF);
        ev.start = hour; ev.duration_s = 3600;
        ev.running = sv[k].running;
        snprintf(ev.lang, sizeof(ev.lang), "eng");
        snprintf(ev.name, sizeof(ev.name), "%s", s->ev_name[0] ? s->ev_name : (i == 0 ? "Live repeater" : "Spectrum + IAX audio"));
        snprintf(ev.text, sizeof(ev.text), "%s", s->ev_text);
        // present and following are one sub-table: both carry the version the present section drives
        // (following is always empty here)
        for (unsigned sn = 0; sn < 2; ++sn) {
            l = si_build_eit_pf(sec, sizeof(sec), s->sid, m->tsid, m->onid, 0, sn, sn == 0 ? &ev : NULL);
            if (sn == 0) mux_version(sec, l, &m->ver_eit[i][0], &m->sig_eit[i][0], 1);
            if (l) { mux_rebuild(sec, l, m->ver_eit[i][0]); mux_pend_section(m, sec, l, SI_PID_EIT); }
        }
        k++;
    }
}

static inline void mux_emit_time(Mux* m, time_t now) {
    if (!mux_clock_synced(now)) return;
    uint8_t sec[64];
    size_t l = si_build_tdt(sec, sizeof(sec), now);
    if (l) mux_pend_section(m, sec, l, SI_PID_TDT);
    l = si_build_tot(sec, sizeof(sec), now);
    if (l) mux_pend_section(m, sec, l, SI_PID_TDT);
}

static inline void mux_emit_directory(Mux* m, int64_t now_ns) {
    SiDirService dsv[MUX_MAX_SRC];
    int n = 0;
    unsigned def_sid = 0, def_v = 0, def_a = 0;
    for (int i = 0; i < m->n_src; ++i) {
        MuxSource* s = &m->src[i];
        if (!s->enabled) continue;
        SiDirService* d = &dsv[n++];
        memset(d, 0, sizeof(*d));
        d->sid = s->sid; d->lcn = s->lcn;
        mux_service_name(m, s, i, d->name, sizeof(d->name));
        pthread_mutex_lock(&s->lock);                    // running flag and stream list from one snapshot
        d->running = (uint8_t)mux_src_running(s, now_ns);
        for (int k = 0; k < s->n_es; ++k) {
            MuxEs* e = &s->es[k];
            if (e->is_video && !d->video_pid) d->video_pid = e->out_pid;
            if (e->is_audio && d->n_audio < 4) {
                SiDirAudio* a = &d->audio[d->n_audio++];
                a->pid = e->out_pid;
                const char* lg = (e->audio_index < 4 && s->audio_lang[e->audio_index][0]) ? s->audio_lang[e->audio_index] : "und";
                snprintf(a->lang, sizeof(a->lang), "%.3s", lg);
                snprintf(a->label, sizeof(a->label), "%s", e->audio_index < 4 ? s->audio_label[e->audio_index] : "");
            }
        }
        pthread_mutex_unlock(&s->lock);
        if (i == m->default_src) {
            def_sid = d->sid; def_v = d->video_pid;
            int ai = (m->default_audio >= 0 && m->default_audio < d->n_audio) ? m->default_audio : 0;
            def_a = d->n_audio ? d->audio[ai].pid : 0;
        }
    }
    uint8_t sec[188];
    size_t l = si_build_ww7t_directory(sec, sizeof(sec), 0, def_sid, def_v, def_a, dsv, n);
    if (!l) return;
    // directory version: bump when the body (bytes 5.. without CRC) changed
    uint32_t c = si_crc32(sec + 5, l - 9);
    if (m->sig_dir && c != m->sig_dir) m->ver_dir++;
    m->sig_dir = c;
    sec[4] = m->ver_dir;
    uint32_t crc = si_crc32(sec, l - 4);
    sec[l - 4] = (uint8_t)(crc >> 24); sec[l - 3] = (uint8_t)(crc >> 16); sec[l - 2] = (uint8_t)(crc >> 8); sec[l - 1] = (uint8_t)crc;
    // held until PID 0x643 is at a section boundary (it also carries the app's forwarded sections)
    memcpy(m->dir_sec, sec, l);
    m->dir_len = l;
}

// ---- PCR -----------------------------------------------------------------------------------------
static inline int mux_pcr_get(const uint8_t* p, uint64_t* pcr) {
    if (!(p[3] & 0x20) || p[4] < 7 || !(p[5] & 0x10)) return 0;
    uint64_t base = ((uint64_t)p[6] << 25) | ((uint64_t)p[7] << 17) | ((uint64_t)p[8] << 9) |
                    ((uint64_t)p[9] << 1) | (p[10] >> 7);
    uint64_t ext = ((uint64_t)(p[10] & 1) << 8) | p[11];
    *pcr = base * 300 + ext;
    return 1;
}

static inline void mux_pcr_set(uint8_t* p, uint64_t pcr) {
    const uint64_t wrap = (1ULL << 33) * 300ULL;
    pcr %= wrap;
    uint64_t base = pcr / 300, ext = pcr % 300;
    p[6] = (uint8_t)(base >> 25); p[7] = (uint8_t)(base >> 17); p[8] = (uint8_t)(base >> 9);
    p[9] = (uint8_t)(base >> 1);
    p[10] = (uint8_t)(((base & 1) << 7) | 0x7E | ((ext >> 8) & 1));
    p[11] = (uint8_t)ext;
}

// ---- main entry: next output packet ---------------------------------------------------------------
// t_slot_ns: the time this slot goes out (same clock as the arrival times). now: wall clock for TDT/EIT.
static inline void mux_next(Mux* m, uint8_t out[188], int64_t t_slot_ns, time_t now) {
    pthread_mutex_lock(&m->lock);
    int pps = m->muxrate_bps > 0 ? m->muxrate_bps / 1504 : 1300;
    if (pps < 50) pps = 50;
    int64_t sl = m->slot++;
    // a source's ES map changed (first PMT, or a new version): signal it before any of its packets
    int remap = 0;
    for (int i = 0; i < m->n_src; ++i) {
        MuxSource* s = &m->src[i];
        pthread_mutex_lock(&s->lock);
        if (s->enabled && s->map_gen != m->map_gen_sent[i]) { m->map_gen_sent[i] = s->map_gen; remap = 1; }
        pthread_mutex_unlock(&s->lock);
    }
    if (remap) { mux_emit_pat_pmt(m); m->next_pat = sl + pps / 10; m->pend_remap = 1; }
    if (m->pend_count == 0) {
        if (sl >= m->next_pat) { mux_emit_pat_pmt(m); m->next_pat = sl + pps / 10; }
        else if (sl >= m->next_sdt) { mux_emit_sdt_nit_eit(m, t_slot_ns, now); m->next_sdt = sl + pps / 2; }
        else if (sl >= m->next_tdt) { mux_emit_time(m, now); m->next_tdt = sl + pps * 5; }
    }
    if (!m->dir_len && sl >= m->next_dir) { mux_emit_directory(m, t_slot_ns); m->next_dir = sl + pps; }
    // PCR-only packet for a source whose PCRs are further apart than MUX_PCR_GAP_NS. It may interrupt an
    // SI burst (different PIDs), so a long carousel never pushes a PCR past 40 ms; not while a changed
    // PMT is still queued (its PCR PID may be new).
    if (!m->pend_remap) {
        for (int i = 0; i < m->n_src; ++i) {
            MuxSource* s = &m->src[i];
            if (!s->enabled) continue;
            pthread_mutex_lock(&s->lock);
            int due = s->cs_locked && s->out_pcr_pid && s->map_gen == m->map_gen_sent[i] &&
                      mux_src_running(s, t_slot_ns) &&
                      s->last_pcr_slot_ns && (t_slot_ns - s->last_pcr_slot_ns) > MUX_PCR_GAP_NS;
            if (due) {
                uint16_t opid = s->out_pcr_pid;
                memset(out, 0xFF, 188);
                out[0] = 0x47;
                out[1] = (uint8_t)((opid >> 8) & 0x1F); out[2] = (uint8_t)(opid & 0xFF);
                out[3] = (uint8_t)(0x20 | ((m->cc[opid] - 1) & 0x0F));   // adaptation only: CC of the last packet
                out[4] = 183; out[5] = 0x10;                             // PCR_flag
                if (s->disc_pending) { out[5] |= 0x80; s->disc_pending = 0; }
                mux_pcr_set(out, mux_cs_pcr(s, t_slot_ns));
                s->last_pcr_slot_ns = t_slot_ns;
                s->pcr_count++;
                s->pcr_inserted++;
                m->out_pkts++;
                pthread_mutex_unlock(&s->lock);
                pthread_mutex_unlock(&m->lock);
                return;
            }
            pthread_mutex_unlock(&s->lock);
        }
    }
    if (m->pend_count > 0) {
        memcpy(out, m->pend[m->pend_head], 188);
        m->pend_head = (m->pend_head + 1) % 64;
        m->pend_count--;
        if (m->pend_count == 0) m->pend_remap = 0;
        m->si_pkts++;
        m->out_pkts++;
        pthread_mutex_unlock(&m->lock);
        return;
    }
    // WW7T directory: only between whole sections on 0x643. An unfinished section is abandoned when service 1's
    // publisher restarted, or when no continuation came for MUX_DATA_SEC_STALE_NS (lost or expired packets):
    // receivers drop it anyway, and the directory must not wait on it forever.
    if (mux_trk_open(&m->data_trk)) {
        int sess = 0;
        if (m->n_src > 0) {                                  // written by ingest under src[0].lock
            pthread_mutex_lock(&m->src[0].lock);
            sess = m->src[0].sess_gen;
            pthread_mutex_unlock(&m->src[0].lock);
        }
        if (sess != m->data_trk_sess || t_slot_ns - m->data_trk_ns > MUX_DATA_SEC_STALE_NS) {
            m->data_trk.rem = 0; m->data_trk.hn = 0;
        }
    }
    if (m->dir_len && !mux_trk_open(&m->data_trk)) {
        uint8_t tmp[1][188];
        int n = si_section_to_ts(m->dir_sec, m->dir_len, MUX_DATA_PID, &m->cc[MUX_DATA_PID], tmp, 1);
        m->dir_len = 0;
        if (n == 1) {
            memcpy(out, tmp[0], 188);
            m->data_pkts++;
            m->si_pkts++;
            m->out_pkts++;
            pthread_mutex_unlock(&m->lock);
            return;
        }
    }
    // next source packet: priority sources (service 1) first, so overload is shed from the capped extras;
    // oldest arrival among sources of the same class. Packets too far behind the slot clock are expired.
    int best = -1;
    int64_t best_t = 0;
    for (int pass = 0; pass < 2 && best < 0; ++pass) {
        for (int i = 0; i < m->n_src; ++i) {
            MuxSource* s = &m->src[i];
            if (!s->enabled || (pass == 0) != (s->priority != 0)) continue;
            pthread_mutex_lock(&s->lock);
            while (s->q_count > 0 && t_slot_ns - s->q[s->q_head].t_ns > MUX_Q_EXPIRE_NS) {
                s->q_head = (s->q_head + 1) % MUX_Q_PKTS; s->q_count--; s->drop_pkts++;
            }
            if (s->q_count > 0 && s->n_es > 0 && s->map_gen == m->map_gen_sent[i] && !m->pend_remap) {
                int ok = 1;
                if (!s->priority && s->cap_kbps > 0) {
                    if (s->tok_ns == 0) s->tok_ns = t_slot_ns;
                    s->tokens_bits += (double)(t_slot_ns - s->tok_ns) * 1e-9 * s->cap_kbps * 1000.0;
                    s->tok_ns = t_slot_ns;
                    if (s->tokens_bits > 64.0 * 1504) s->tokens_bits = 64.0 * 1504;   // burst <= 64 packets
                    if (s->tokens_bits < 1504.0) { ok = 0; s->cap_skips++; }
                }
                if (ok && (best < 0 || s->q[s->q_head].t_ns < best_t)) { best = i; best_t = s->q[s->q_head].t_ns; }
            }
            pthread_mutex_unlock(&s->lock);
        }
    }
    while (best >= 0) {
        MuxSource* s = &m->src[best];
        pthread_mutex_lock(&s->lock);
        // the ES map may have changed since the pick (ingest thread): never send media of a map whose PMT
        // has not gone out yet
        if (s->q_count == 0 || s->map_gen != m->map_gen_sent[best]) { pthread_mutex_unlock(&s->lock); break; }
        MuxQPkt* q = &s->q[s->q_head];
        s->q_head = (s->q_head + 1) % MUX_Q_PKTS; s->q_count--;
        uint16_t pid = (uint16_t)(((q->pkt[1] & 0x1F) << 8) | q->pkt[2]);
        uint16_t opid = 0;
        MuxEs* e = NULL;
        for (int k = 0; k < s->n_es; ++k) if (s->es[k].in_pid == pid) { e = &s->es[k]; opid = e->out_pid; break; }
        if (!e && pid == s->in_pcr_pid) opid = s->out_pcr_pid;
        if (!opid) { s->drop_pkts++; pthread_mutex_unlock(&s->lock); continue; }   // not in the PMT (yet)
        if (e && (q->pkt[3] & 0x10)) {          // input continuity (losses upstream of the mux, e.g. UDP)
            int cc = q->pkt[3] & 0x0F;
            if (e->in_cc >= 0 && cc != ((e->in_cc + 1) & 0x0F) && cc != e->in_cc) s->in_cc_err++;
            e->in_cc = cc;
        }
        memcpy(out, q->pkt, 188);
        out[1] = (uint8_t)((out[1] & 0xE0) | ((opid >> 8) & 0x1F));
        out[2] = (uint8_t)(opid & 0xFF);
        if (out[3] & 0x10) { out[3] = (uint8_t)((out[3] & 0xF0) | (m->cc[opid] & 0x0F)); m->cc[opid] = (uint8_t)((m->cc[opid] + 1) & 0x0F); }
        else out[3] = (uint8_t)((out[3] & 0xF0) | ((m->cc[opid] - 1) & 0x0F));   // adaptation only: CC not incremented
        if (opid == MUX_DATA_PID) {                                             // section boundaries on 0x643
            if (s->sess_gen != m->data_trk_sess) { m->data_trk.rem = 0; m->data_trk.hn = 0; m->data_trk_sess = s->sess_gen; }
            mux_trk_packet(&m->data_trk, out);
            m->data_trk_ns = t_slot_ns;
        }
        uint64_t pcr;
        if (pid == s->in_pcr_pid && mux_pcr_get(out, &pcr)) {
            int64_t d = t_slot_ns - q->t_ns;                 // queue delay (stats)
            if (d < 0) d = 0;
            if (s->cs_locked) mux_pcr_set(out, mux_cs_pcr(s, t_slot_ns));
            else mux_pcr_set(out, pcr + (uint64_t)((d * 27) / 1000));   // before lock: queue-delay re-stamp
            if (s->disc_pending) { out[5] |= 0x80; s->disc_pending = 0; }   // discontinuity_indicator
            s->last_pcr_slot_ns = t_slot_ns;
            s->pcr_count++;
            s->delay_sum_ns += d;
            if (d > s->delay_max_ns) s->delay_max_ns = d;
        }
        if (!s->priority && s->cap_kbps > 0) s->tokens_bits -= 1504.0;
        if (e) e->out_pkts++;
        s->out_pkts++;
        m->out_pkts++;
        pthread_mutex_unlock(&s->lock);
        pthread_mutex_unlock(&m->lock);
        return;
    }
    memset(out, 0xFF, 188);
    out[0] = 0x47; out[1] = 0x1F; out[2] = 0xFF; out[3] = 0x10;
    m->null_pkts++;
    m->out_pkts++;
    pthread_mutex_unlock(&m->lock);
}

// ---- helpers for the transmitter ----------------------------------------------------------------
static inline int mux_enabled_count(Mux* m) {
    int n = 0;
    pthread_mutex_lock(&m->lock);
    for (int i = 0; i < m->n_src; ++i) n += m->src[i].enabled ? 1 : 0;
    pthread_mutex_unlock(&m->lock);
    return n;
}

// Bit rate of a CBR TS file from its first and last PCR on the first PCR PID (test card pacing in mux mode).
// Leaves the file position at the start. Returns 2 Mbit/s if it cannot tell.
static inline double mux_ts_file_bitrate(FILE* f) {
    double rate = 2000000.0;
    if (!f) return rate;
    fseek(f, 0, SEEK_SET);
    uint8_t p[188];
    long k = 0, k0 = -1, k1 = -1;
    int pid0 = -1;
    uint64_t pcr0 = 0, pcr1 = 0, pcr;
    while (fread(p, 1, 188, f) == 188) {
        if (p[0] == 0x47 && mux_pcr_get(p, &pcr)) {
            int pid = ((p[1] & 0x1F) << 8) | p[2];
            if (pid0 < 0) { pid0 = pid; k0 = k; pcr0 = pcr; }
            else if (pid == pid0) { k1 = k; pcr1 = pcr; }
        }
        k++;
    }
    if (k0 >= 0 && k1 > k0 && pcr1 > pcr0) rate = (double)(k1 - k0) * 1504.0 / ((double)(pcr1 - pcr0) / 27e6);
    fseek(f, 0, SEEK_SET);
    return rate;
}

// ---- status JSON ----------------------------------------------------------------------------------
// JSON string escape (quotes, backslash, control characters); out always NUL-terminated
static inline const char* mux_json_esc(const char* in, char* out, size_t n) {
    size_t o = 0;
    if (!n) return out;
    for (const unsigned char* p = (const unsigned char*)in; *p && o + 1 < n; ++p) {
        if (*p == '"' || *p == '\\') { if (o + 2 >= n) break; out[o++] = '\\'; out[o++] = (char)*p; }
        else if (*p < 0x20) { if (o + 6 >= n) break; o += (size_t)snprintf(out + o, n - o, "\\u%04x", *p); }
        else out[o++] = (char)*p;
    }
    out[o] = 0;
    return out;
}

static inline int mux_status_json(Mux* m, char* out, size_t sz) {
    int64_t now = mux_now_ns();
    size_t pos = 0;
#define MUXJ(...) do { if (pos + 1 < sz) { int _n = snprintf(out + pos, sz - pos, __VA_ARGS__); if (_n > 0) pos = (pos + (size_t)_n < sz) ? pos + (size_t)_n : sz - 1; } } while (0)
    pthread_mutex_lock(&m->lock);
    MUXJ("{\"enabled\":%s,\"tsid\":%u,\"muxrate_bps\":%d,\"default_service\":%u,\"out_pkts\":%llu,"
         "\"null_pkts\":%llu,\"si_pkts\":%llu,\"directory_pkts\":%llu,\"sources\":[",
         m->enabled ? "true" : "false", m->tsid, m->muxrate_bps,
         (m->default_src >= 0 && m->default_src < m->n_src) ? m->src[m->default_src].sid : 0,
         (unsigned long long)m->out_pkts, (unsigned long long)m->null_pkts, (unsigned long long)m->si_pkts,
         (unsigned long long)m->data_pkts);
    for (int i = 0; i < m->n_src; ++i) {
        MuxSource* s = &m->src[i];
        char nm0[33], nm[200], kd[64];
        mux_service_name(m, s, i, nm0, sizeof(nm0));
        mux_json_esc(nm0, nm, sizeof(nm));
        mux_json_esc(s->kind, kd, sizeof(kd));
        pthread_mutex_lock(&s->lock);
        MUXJ("%s{\"index\":%d,\"enabled\":%s,\"kind\":\"%s\",\"port\":%d,\"service_id\":%u,\"lcn\":%u,\"name\":\"%s\","
             "\"pmt_pid\":%u,\"running\":%s,\"in_pkts\":%llu,\"out_pkts\":%llu,\"drop_pkts\":%llu,\"cap_skips\":%llu,"
             "\"cap_kbps\":%d,\"queue_pkts\":%d,\"pcr_delay_avg_ms\":%.1f,\"pcr_delay_max_ms\":%.1f,"
             "\"clock_locked\":%s,\"clock_ppm\":%.2f,\"pcr_inserted\":%llu,\"clock_resets\":%llu,\"in_cc_errors\":%llu,\"es\":[",
             i ? "," : "", i, s->enabled ? "true" : "false", kd, s->port, s->sid, s->lcn, nm, s->pid_base,
             mux_src_running(s, now) ? "true" : "false", (unsigned long long)s->in_pkts, (unsigned long long)s->out_pkts,
             (unsigned long long)s->drop_pkts, (unsigned long long)s->cap_skips, s->cap_kbps, s->q_count,
             s->pcr_count ? s->delay_sum_ns / 1e6 / (double)s->pcr_count : 0.0, s->delay_max_ns / 1e6,
             s->cs_locked ? "true" : "false", s->cs_locked ? (s->cs_k - 1.0) * 1e6 : 0.0,
             (unsigned long long)s->pcr_inserted, (unsigned long long)s->cs_resets, (unsigned long long)s->in_cc_err);
        for (int k = 0; k < s->n_es; ++k)
            MUXJ("%s{\"type\":%u,\"in_pid\":%u,\"out_pid\":%u,\"kind\":\"%s\",\"out_pkts\":%llu}", k ? "," : "",
                 s->es[k].type, s->es[k].in_pid, s->es[k].out_pid,
                 s->es[k].is_video ? "video" : s->es[k].is_audio ? "audio" : s->es[k].is_data ? "data" : "other",
                 (unsigned long long)s->es[k].out_pkts);
        MUXJ("]}");
        pthread_mutex_unlock(&s->lock);
    }
    MUXJ("]}");
    pthread_mutex_unlock(&m->lock);
#undef MUXJ
    return (int)pos;
}

#endif // DVBT_MUX_H

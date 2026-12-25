// dvbt_ws_pacer.h - Zero-copy in-process CBR MPEG-TS Pacer & PCR/CC/PAT/PMT/SDT Restamper
//
// Replaces the forked `ffmpeg_remux` child process on the browser `/ws/tx` WebSocket path.
// Runs directly inside `tx_mod_thread` at the exact hardware-crystal CBR slot cadence
// (DVB-T or DVB-T2, 250 kHz narrowband .. 8 MHz wideband):
//   - Zero startup probesize/analyzeduration/muxdelay buffering (~500 ms latency win)
//   - Zero child process / pipe / loopback TCP copy overhead
//   - Instantaneous mid-stream BW / FEC / Mod / Standard switches without respawning FFmpeg
//   - Strict ISO/IEC 13818-1 & ETSI EN 300 468 compliance:
//       * Exact 27 MHz CBR PCR restamping with 80 ms T-STD lead (PTS - PCR ~= +80 ms)
//       * Slew-limited PLL (<= 30 ppm) tracking PC-vs-SDR crystal drift with zero PCR jitter
//       * PCR-only adaptation packet insertion every 25 ms (DVB limit: 40 ms)
//       * Periodic PAT + PMT carousel every 80 ms
//       * Continuous per-PID Continuity Counters (0 CC errors)
#ifndef DVBT_WS_PACER_H
#define DVBT_WS_PACER_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "dvbt_mux.h"

#define WS_PACER_PCR_LEAD_MS   80LL          // PTS - PCR target headroom (T-STD safe for HW STBs)
#define WS_PACER_PCR_GAP_NS    25000000LL    // Insert PCR-only packet after 25 ms (DVB max = 40 ms)
#define WS_PACER_PAT_GAP_NS    80000000LL    // Re-emit PAT + PMT every 80 ms
#define WS_PACER_SDT_GAP_NS    250000000LL   // Emit SDT every 250 ms
#define WS_PACER_MAX_SLEW_PPM  30.0          // Max PLL correction rate (30 ppm)

typedef struct {
    int      active;
    uint32_t sess_gen;
    int64_t  t_slot_ns;       // Current CBR output slot time (ns, CLOCK_MONOTONIC domain)
    double   slot_frac_ns;    // Sub-nanosecond fractional accumulator for exact CBR pacing
    int      last_muxrate;

    // Cached PAT / PMT packets & discovered PIDs
    int      has_pat;
    int      has_pmt;
    int      pmt_due_now;
    uint8_t  pat_pkt[188];
    uint8_t  pmt_pkt[188];
    uint16_t pmt_pid;
    uint16_t pcr_pid;
    uint16_t tsid;
    uint16_t sid;

    // Periodic SI/PCR timers (in t_slot_ns domain)
    int64_t  next_pat_ns;
    int64_t  next_pmt_ns;
    int64_t  next_sdt_ns;
    int64_t  last_pcr_slot_ns;

    // Continuity counter per PID (next CC to assign for payload-bearing packets)
    uint8_t  cc[8192];
    uint8_t  cc_seen[8192];

    // 27 MHz PCR clock anchor & unwrap state
    int      pcr_locked;
    int      disc_pending;
    double   pcr_offset_27;   // output_pcr_27 = t_slot_ns * 0.027 + pcr_offset_27
    double   pcr_last_raw;    // last raw input PCR (0 .. MUX_PCR_WRAP)
    double   pcr_wraps;       // wrap count for monotonic unwrap
    int64_t  last_pll_ns;     // last PLL update slot time

    // Diagnostics
    uint64_t pkts_out;
    uint64_t pcr_restamped;
    uint64_t pcr_inserted;
    uint64_t si_inserted;
    uint64_t pcr_resets;
} WsTsPacer;

static inline void ws_pacer_reset(WsTsPacer* p, uint32_t sess_gen) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
    p->sess_gen = sess_gen;
    p->pmt_pid  = 0x0640;
    p->pcr_pid  = 0x0641;
    p->tsid     = 435;
    p->sid      = 435;
    p->disc_pending = 1;
}

static inline void ws_pacer_stamp_cc(WsTsPacer* p, uint8_t pkt[188]) {
    uint16_t pid = (uint16_t)(((pkt[1] & 0x1F) << 8) | pkt[2]);
    if (pid == 0x1FFF) return;
    uint8_t afc = (pkt[3] >> 4) & 3U;
    if (afc & 1U) {
        uint8_t cc = p->cc[pid] & 0x0FU;
        pkt[3] = (uint8_t)((pkt[3] & 0xF0U) | cc);
        p->cc[pid] = (uint8_t)((cc + 1U) & 0x0FU);
        p->cc_seen[pid] = 1;
    } else if (p->cc_seen[pid]) {
        // Adaptation-only packet keeps previous payload packet's CC per ISO/IEC 13818-1
        uint8_t cc = (uint8_t)((p->cc[pid] - 1U) & 0x0FU);
        pkt[3] = (uint8_t)((pkt[3] & 0xF0U) | cc);
    }
}

// Compute current CBR 27 MHz PCR at t_slot_ns wrapped cleanly into [0, 2^33 * 300)
static inline uint64_t ws_pacer_pcr_at(const WsTsPacer* p, int64_t t_slot_ns) {
    double v = (double)t_slot_ns * 0.027 + p->pcr_offset_27;
    double w = MUX_PCR_WRAP;
    v = fmod(v, w);
    if (v < 0.0) v += w;
    return (uint64_t)(v + 0.5);
}

// Advance CBR slot clock by one 188-byte packet at `muxrate_bps` (supports live RF rate changes!)
static inline int64_t ws_pacer_advance_slot(WsTsPacer* p, int muxrate_bps, int64_t now_ns) {
    if (muxrate_bps < 50000) muxrate_bps = 50000;
    if (p->t_slot_ns == 0) {
        p->t_slot_ns = now_ns;
        p->slot_frac_ns = 0.0;
        p->next_pat_ns = now_ns;
        p->next_pmt_ns = now_ns;
        p->next_sdt_ns = now_ns;
        p->last_muxrate = muxrate_bps;
        return p->t_slot_ns;
    }
    double step = 1504.0e9 / (double)muxrate_bps;
    p->slot_frac_ns += step;
    int64_t whole = (int64_t)p->slot_frac_ns;
    p->slot_frac_ns -= (double)whole;
    p->t_slot_ns += whole;
    p->last_muxrate = muxrate_bps;

    // Re-anchor softly if slot clock ever drifts > 400 ms away from monotonic wall time
    // (e.g., after an RF retune mute or pause) while preserving PCR continuity.
    int64_t diff = p->t_slot_ns - now_ns;
    if (diff < -400000000LL || diff > 1000000000LL) {
        if (p->pcr_locked) {
            // Preserve exact PCR value across re-anchor
            double cur_pcr = (double)p->t_slot_ns * 0.027 + p->pcr_offset_27;
            p->t_slot_ns = now_ns;
            p->pcr_offset_27 = cur_pcr - (double)now_ns * 0.027;
        } else {
            p->t_slot_ns = now_ns;
        }
        p->slot_frac_ns = 0.0;
        p->next_pat_ns = now_ns;
        p->next_pmt_ns = now_ns;
        p->next_sdt_ns = now_ns;
        p->last_pcr_slot_ns = now_ns;
    }
    return p->t_slot_ns;
}

// Parse PMT PID & TSID/SID from a single-packet PAT
static inline void ws_pacer_sniff_pat(WsTsPacer* p, const uint8_t pkt[188]) {
    if (pkt[0] != 0x47 || !(pkt[1] & 0x40U)) return;
    int afc = (pkt[3] >> 4) & 3;
    if (!(afc & 1)) return;
    int off = 4;
    if (afc == 3) off += 1 + pkt[4];
    if (off >= 188) return;
    off += 1 + pkt[off]; // pointer_field
    if (off + 12 > 188 || pkt[off] != 0x00) return;
    int slen = ((pkt[off + 1] & 0x0F) << 8) | pkt[off + 2];
    int end = off + 3 + slen - 4;
    if (end > 188) end = 188;
    p->tsid = (uint16_t)((pkt[off + 3] << 8) | pkt[off + 4]);
    for (int pos = off + 8; pos + 4 <= end; pos += 4) {
        uint16_t prog = (uint16_t)((pkt[pos] << 8) | pkt[pos + 1]);
        uint16_t mpid = (uint16_t)(((pkt[pos + 2] & 0x1F) << 8) | pkt[pos + 3]);
        if (prog != 0 && mpid >= 0x0020 && mpid < 0x1FFF) {
            p->sid = prog;
            p->pmt_pid = mpid;
            break;
        }
    }
}

// Parse PCR PID from a single-packet PMT
static inline void ws_pacer_sniff_pmt(WsTsPacer* p, const uint8_t pkt[188]) {
    if (pkt[0] != 0x47 || !(pkt[1] & 0x40U)) return;
    int afc = (pkt[3] >> 4) & 3;
    if (!(afc & 1)) return;
    int off = 4;
    if (afc == 3) off += 1 + pkt[4];
    if (off >= 188) return;
    off += 1 + pkt[off];
    if (off + 12 > 188 || pkt[off] != 0x02) return;
    uint16_t pcr = (uint16_t)(((pkt[off + 8] & 0x1F) << 8) | pkt[off + 9]);
    if (pcr >= 0x0020 && pcr < 0x1FFF) p->pcr_pid = pcr;
}

// Check if a scheduled PCR-only, PAT, or PMT packet should occupy this output slot BEFORE popping media.
// Returns 1 if `out` was populated (do NOT pop media ring this slot), 0 otherwise.
// Note: SDT is returned as code 2 so caller can populate it using its live callsign/SDT builder.
static inline int ws_pacer_step_due(WsTsPacer* p, uint8_t out[188], int64_t t_slot_ns) {
    // 1. Highest priority: PCR-only packet if >25 ms elapsed since last PCR (guarantees <40 ms DVB spec)
    if (p->pcr_locked && p->pcr_pid >= 0x0020 && p->pcr_pid < 0x1FFF &&
        (t_slot_ns - p->last_pcr_slot_ns) >= WS_PACER_PCR_GAP_NS) {
        uint16_t pid = p->pcr_pid;
        memset(out, 0xFF, 188);
        out[0] = 0x47;
        out[1] = (uint8_t)((pid >> 8) & 0x1FU);
        out[2] = (uint8_t)(pid & 0xFFU);
        out[3] = 0x20U; // adaptation only
        ws_pacer_stamp_cc(p, out);
        out[4] = 183;
        out[5] = 0x10U; // PCR_flag
        if (p->disc_pending) {
            out[5] |= 0x80U;
            p->disc_pending = 0;
        }
        mux_pcr_set(out, ws_pacer_pcr_at(p, t_slot_ns));
        p->last_pcr_slot_ns = t_slot_ns;
        p->pcr_inserted++;
        p->pkts_out++;
        return 1;
    }

    // 2. Follow-up PMT right after a scheduled PAT
    if (p->pmt_due_now && p->has_pmt) {
        memcpy(out, p->pmt_pkt, 188);
        ws_pacer_stamp_cc(p, out);
        p->pmt_due_now = 0;
        p->next_pmt_ns = t_slot_ns + WS_PACER_PAT_GAP_NS;
        p->si_inserted++;
        p->pkts_out++;
        return 1;
    }

    // 3. Periodic PAT (every 80 ms) -> triggers PMT on next slot
    if (p->has_pat && t_slot_ns >= p->next_pat_ns) {
        memcpy(out, p->pat_pkt, 188);
        ws_pacer_stamp_cc(p, out);
        p->next_pat_ns = t_slot_ns + WS_PACER_PAT_GAP_NS;
        if (p->has_pmt) p->pmt_due_now = 1;
        p->si_inserted++;
        p->pkts_out++;
        return 1;
    }

    // 4. Periodic PMT if PAT hasn't fired yet
    if (p->has_pmt && t_slot_ns >= p->next_pmt_ns) {
        memcpy(out, p->pmt_pkt, 188);
        ws_pacer_stamp_cc(p, out);
        p->next_pmt_ns = t_slot_ns + WS_PACER_PAT_GAP_NS;
        p->si_inserted++;
        p->pkts_out++;
        return 1;
    }

    // 5. Periodic SDT (every 250 ms) — caller fills with live operator callsign
    if (t_slot_ns >= p->next_sdt_ns) {
        p->next_sdt_ns = t_slot_ns + WS_PACER_SDT_GAP_NS;
        p->si_inserted++;
        p->pkts_out++;
        return 2;
    }

    return 0;
}

// Process one popped 188B TS packet from `/ws/tx` ring in-place for transmission at `t_slot_ns`.
static inline void ws_pacer_process_pkt(WsTsPacer* p, uint8_t pkt[188], int64_t t_slot_ns) {
    if (pkt[0] != 0x47) return;
    uint16_t pid = (uint16_t)(((pkt[1] & 0x1F) << 8) | pkt[2]);

    if (pid == 0x0000) {
        ws_pacer_sniff_pat(p, pkt);
        memcpy(p->pat_pkt, pkt, 188);
        p->has_pat = 1;
        p->next_pat_ns = t_slot_ns + WS_PACER_PAT_GAP_NS;
    } else if (pid == p->pmt_pid) {
        ws_pacer_sniff_pmt(p, pkt);
        memcpy(p->pmt_pkt, pkt, 188);
        p->has_pmt = 1;
        p->next_pmt_ns = t_slot_ns + WS_PACER_PAT_GAP_NS;
        p->pmt_due_now = 0;
    } else if (pid == p->pcr_pid) {
        uint64_t in_pcr = 0;
        if (mux_pcr_get(pkt, &in_pcr)) {
            double raw = (double)in_pcr;
            double lead_27 = (double)(WS_PACER_PCR_LEAD_MS * 27000LL);
            if (!p->pcr_locked) {
                p->pcr_last_raw = raw;
                p->pcr_wraps = 0.0;
                p->pcr_offset_27 = (raw - lead_27) - (double)t_slot_ns * 0.027;
                p->pcr_locked = 1;
                p->last_pll_ns = t_slot_ns;
                if (p->disc_pending) {
                    pkt[5] |= 0x80U; // discontinuity_indicator on first locked PCR
                    p->disc_pending = 0;
                }
            } else {
                // Unwrap 33-bit * 300 PCR cleanly
                double delta = raw - p->pcr_last_raw;
                if (delta < -0.5 * MUX_PCR_WRAP) p->pcr_wraps += 1.0;
                else if (delta > 0.5 * MUX_PCR_WRAP) p->pcr_wraps -= 1.0;
                p->pcr_last_raw = raw;
                double unwrapped = raw + p->pcr_wraps * MUX_PCR_WRAP;
                double target_pcr = unwrapped - lead_27;
                double pred_pcr = (double)t_slot_ns * 0.027 + p->pcr_offset_27;
                double err = target_pcr - pred_pcr;

                if (fabs(err) > 27000000.0 * 1.5) {
                    // Major discontinuity (encoder restart / seek): re-anchor immediately
                    p->pcr_offset_27 = target_pcr - (double)t_slot_ns * 0.027;
                    pkt[5] |= 0x80U;
                    p->pcr_resets++;
                } else {
                    // Slew-limited PLL: tracks PC-vs-SDR crystal offset without adding jitter
                    double dt_s = (double)(t_slot_ns - p->last_pll_ns) * 1e-9;
                    if (dt_s < 0.001) dt_s = 0.001;
                    if (dt_s > 0.5)   dt_s = 0.5;
                    double max_step = dt_s * WS_PACER_MAX_SLEW_PPM * 27.0; // ppm * 27e6 / 1e6 = ppm * 27
                    double step = err * 0.04;
                    if (step >  max_step) step =  max_step;
                    if (step < -max_step) step = -max_step;
                    p->pcr_offset_27 += step;
                }
                p->last_pll_ns = t_slot_ns;
            }
            mux_pcr_set(pkt, ws_pacer_pcr_at(p, t_slot_ns));
            p->last_pcr_slot_ns = t_slot_ns;
            p->pcr_restamped++;
        }
    }

    ws_pacer_stamp_cc(p, pkt);
    p->pkts_out++;
}

#endif // DVBT_WS_PACER_H

// PTS probe: latency measurement through the air.
//
// With the environment variable DVBT_PTS_LOG set to a file path, a daemon writes one line per
// video PES header it sees: "<CLOCK_MONOTONIC seconds> <PID> <PTS>". dvbt_tx_daemon logs at
// ingest (the sender's packets arriving), dvbt_rx_daemon at the demodulator's output. On a board
// that transmits and receives the same stream (through a repeater, for example), matching the
// PTS values of the two files gives the delay of TX + RF + repeater + RX for each video frame;
// tools/pts_latency.py does the matching. A repeater that re-encodes the video changes the PTS
// values, so then nothing matches. Off (no cost but one getenv at start) when unset.
#ifndef DVBT_PTS_PROBE_H
#define DVBT_PTS_PROBE_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static FILE* g_pts_probe = NULL;
static int g_pts_probe_init = 0;

static void pts_probe_open(void) {
    if (g_pts_probe_init) return;
    g_pts_probe_init = 1;
    const char* path = getenv("DVBT_PTS_LOG");
    if (!path || !*path) return;
    g_pts_probe = fopen(path, "a");
    if (g_pts_probe) {
        setvbuf(g_pts_probe, NULL, _IOLBF, 0);
        fprintf(stderr, "[pts] logging video PTS arrival times to %s\n", path);
    }
}

// One 188-byte TS packet: logs it when it starts a video PES (stream_id 0xE0..0xEF) with a PTS
static inline void pts_probe_pkt(const uint8_t* p) {
    if (!g_pts_probe || p[0] != 0x47 || !(p[1] & 0x40)) return;
    int afc = (p[3] >> 4) & 3;
    if (!(afc & 1)) return;                         // no payload
    int off = 4;
    if (afc == 3) off += 1 + p[4];
    if (off + 14 > 188) return;
    const uint8_t* q = p + off;
    if (q[0] != 0 || q[1] != 0 || q[2] != 1 || (q[3] & 0xF0) != 0xE0 || !(q[7] & 0x80)) return;
    uint64_t pts = ((uint64_t)((q[9] >> 1) & 7) << 30) | ((uint64_t)q[10] << 22) |
                   ((uint64_t)(q[11] >> 1) << 15) | ((uint64_t)q[12] << 7) | (uint64_t)(q[13] >> 1);
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    fprintf(g_pts_probe, "%ld.%06ld %u %llu\n", (long)ts.tv_sec, ts.tv_nsec / 1000L,
            (unsigned)(((p[1] & 0x1F) << 8) | p[2]), (unsigned long long)pts);
}

#endif

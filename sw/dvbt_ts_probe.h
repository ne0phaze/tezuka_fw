// Lightweight MPEG-TS PAT/PMT stream codec probe (zero allocation, O(1) per packet).
// Detects video codec (H.265/HEVC, H.264/AVC, MPEG-2, MPEG-1, MPEG-4) and
// audio codec (AAC, MP2/MPEG-1/2, AC-3) from live 188-byte TS packets for /api/status.
#ifndef DVBT_TS_PROBE_H
#define DVBT_TS_PROBE_H

#include <stdint.h>
#include <string.h>

typedef struct {
    uint16_t pmt_pid;
    uint16_t video_pid;
    uint16_t audio_pid;
    uint8_t  video_type;   // ISO/IEC 13818-1 stream_type (0x1B=H.264, 0x24=H.265/HEVC, 0x02=MPEG-2)
    uint8_t  audio_type;   // 0x0F/0x11=AAC, 0x03/0x04=MP2, 0x81=AC-3
    uint32_t pmt_seen;
} DvbtTsProbe;

static inline void ts_probe_reset(DvbtTsProbe* pr) {
    if (!pr) return;
    memset(pr, 0, sizeof(*pr));
}

static inline const char* ts_probe_video_codec(uint8_t st) {
    switch (st) {
        case 0x24: return "H.265";
        case 0x1B: return "H.264";
        case 0x02: return "MPEG-2";
        case 0x01: return "MPEG-1";
        case 0x10: return "MPEG-4";
        default:   return "";
    }
}

static inline const char* ts_probe_audio_codec(uint8_t st) {
    switch (st) {
        case 0x0F:
        case 0x11: return "AAC";
        case 0x03:
        case 0x04: return "MP2";
        case 0x81: return "AC-3";
        case 0x87: return "E-AC-3";
        default:   return "";
    }
}

// Feed one 188-byte TS packet. Fast-path returns immediately for non-PAT/PMT packets.
static inline void ts_probe_pkt(DvbtTsProbe* pr, const uint8_t* p) {
    if (!pr || !p || p[0] != 0x47) return;
    if (p[1] & 0x80) return; // TEI set
    uint16_t pid = (uint16_t)(((p[1] & 0x1F) << 8) | p[2]);
    if (pid != 0x0000 && (pr->pmt_pid == 0 || pid != pr->pmt_pid)) return;
    if (!(p[1] & 0x40)) return; // require PUSI=1 for single-packet PAT/PMT sections

    int afc = (p[3] >> 4) & 3;
    if (!(afc & 1)) return;
    int off = 4;
    if (afc == 3) off += 1 + p[4];
    if (off >= 188) return;
    int ptr = p[off];
    off += 1 + ptr;
    if (off + 8 > 188) return;

    const uint8_t* sec = p + off;
    uint8_t table_id = sec[0];
    int sec_len = ((sec[1] & 0x0F) << 8) | sec[2];
    int end = off + 3 + sec_len - 4; // exclude 4-byte CRC32
    if (end > 188) end = 188;

    if (pid == 0x0000 && table_id == 0x00) {
        // PAT: find first non-NIT program_number != 0
        for (int pos = off + 8; pos + 4 <= end; pos += 4) {
            uint16_t prog = (uint16_t)((p[pos] << 8) | p[pos + 1]);
            uint16_t map_pid = (uint16_t)(((p[pos + 2] & 0x1F) << 8) | p[pos + 3]);
            if (prog != 0 && map_pid >= 0x0020 && map_pid < 0x1FFF) {
                pr->pmt_pid = map_pid;
                break;
            }
        }
        return;
    }

    if (pid == pr->pmt_pid && table_id == 0x02) {
        if (off + 12 > end) return;
        int prog_info_len = ((p[off + 10] & 0x0F) << 8) | p[off + 11];
        int pos = off + 12 + prog_info_len;
        uint8_t vtype = 0, atype = 0;
        uint16_t vpid = 0, apid = 0;
        while (pos + 5 <= end) {
            uint8_t st = p[pos];
            uint16_t epid = (uint16_t)(((p[pos + 1] & 0x1F) << 8) | p[pos + 2]);
            int es_len = ((p[pos + 3] & 0x0F) << 8) | p[pos + 4];
            if (!vtype && (st == 0x24 || st == 0x1B || st == 0x02 || st == 0x01 || st == 0x10)) {
                vtype = st;
                vpid = epid;
            } else if (!atype && (st == 0x0F || st == 0x11 || st == 0x03 || st == 0x04 || st == 0x81 || st == 0x87)) {
                atype = st;
                apid = epid;
            } else if (!atype && st == 0x06 && pos + 5 + es_len <= end) {
                // DVB private data: check AC-3 (0x6A) / E-AC-3 (0x7A) descriptor
                for (int d = pos + 5; d + 2 <= pos + 5 + es_len; ) {
                    uint8_t tag = p[d], dlen = p[d + 1];
                    if (tag == 0x6A) { atype = 0x81; apid = epid; break; }
                    if (tag == 0x7A) { atype = 0x87; apid = epid; break; }
                    d += 2 + dlen;
                }
            }
            pos += 5 + es_len;
        }
        if (vtype) { pr->video_type = vtype; pr->video_pid = vpid; }
        if (atype) { pr->audio_type = atype; pr->audio_pid = apid; }
        pr->pmt_seen++;
    }
}

#endif // DVBT_TS_PROBE_H

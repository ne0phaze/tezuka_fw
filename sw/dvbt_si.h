// dvbt_si.h - MPEG-2 PSI / DVB SI table builders for the TEZUKA transmitter multiplexer
//
// PAT, PMT, SDT actual, NIT actual, EIT present/following actual, TDT, TOT (ISO/IEC 13818-1, EN 300 468)
// and the WW7T "mux directory" private section (table 0xFD) on the app data PID 0x643.
// Header-only; shared by dvbt_tx_daemon (via dvbt_mux.h) and the host test tool sim/tb_mux.c.
//
// Every builder writes one complete section (header ... CRC) into `out` and returns its length, or 0 if
// it does not fit. si_section_to_ts() splits a section into 188-byte TS packets (pointer_field 0 in the
// first, 0xFF stuffing) and advances the PID's continuity counter.
#ifndef DVBT_SI_H
#define DVBT_SI_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <time.h>

#define SI_PID_PAT  0x0000
#define SI_PID_NIT  0x0010
#define SI_PID_SDT  0x0011
#define SI_PID_EIT  0x0012
#define SI_PID_TDT  0x0014
#define SI_PID_NULL 0x1FFF

#define SI_MAX_SECTION 1024   // PSI sections are <= 1021 + 3 bytes

// CRC-32/MPEG-2: poly 0x04C11DB7, init 0xFFFFFFFF, no reflection, no final XOR
static inline uint32_t si_crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= ((uint32_t)data[i] << 24);
        for (int b = 0; b < 8; ++b) crc = (crc & 0x80000000U) ? ((crc << 1) ^ 0x04C11DB7U) : (crc << 1);
    }
    return crc;
}

// Finish a section: write section_length into bytes 1-2 (keeping the top flag nibble of byte 1), append
// CRC if `with_crc`. `pos` = bytes written so far (excluding CRC). Returns the total length.
static inline size_t si_finish(uint8_t* out, size_t pos, int with_crc, size_t cap) {
    if (with_crc) {
        if (pos + 4 > cap) return 0;
        size_t slen = pos + 4 - 3;
        out[1] = (uint8_t)((out[1] & 0xF0) | ((slen >> 8) & 0x0F));
        out[2] = (uint8_t)(slen & 0xFF);
        uint32_t c = si_crc32(out, pos);
        out[pos++] = (uint8_t)(c >> 24); out[pos++] = (uint8_t)(c >> 16);
        out[pos++] = (uint8_t)(c >> 8);  out[pos++] = (uint8_t)c;
    } else {
        size_t slen = pos - 3;
        out[1] = (uint8_t)((out[1] & 0xF0) | ((slen >> 8) & 0x0F));
        out[2] = (uint8_t)(slen & 0xFF);
    }
    return pos;
}

static inline void si_put16(uint8_t* p, unsigned v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

// Long-form section header: table_id, flags, id (tsid / program / service / network), version, sec, last
static inline size_t si_long_header(uint8_t* out, uint8_t table_id, uint8_t flags_hi, unsigned id_ext,
                                    unsigned version, unsigned sec, unsigned last) {
    out[0] = table_id;
    out[1] = flags_hi;   // e.g. 0xB0 (PAT/PMT) or 0xF0 (DVB SI with reserved_future_use = 1)
    out[2] = 0;
    si_put16(&out[3], id_ext);
    out[5] = (uint8_t)(0xC1 | ((version & 0x1F) << 1));   // current_next_indicator = 1
    out[6] = (uint8_t)sec;
    out[7] = (uint8_t)last;
    return 8;
}

// ---- section -> TS packets ---------------------------------------------------------------------
// Returns the number of packets written into pkts (each 188 bytes); max_pkts bounds the output.
static inline int si_section_to_ts(const uint8_t* sec, size_t len, uint16_t pid, uint8_t* cc,
                                   uint8_t (*pkts)[188], int max_pkts) {
    int n = 0;
    size_t off = 0;
    while (off < len && n < max_pkts) {
        uint8_t* p = pkts[n];
        memset(p, 0xFF, 188);
        p[0] = 0x47;
        p[1] = (uint8_t)(((off == 0) ? 0x40 : 0x00) | ((pid >> 8) & 0x1F));
        p[2] = (uint8_t)(pid & 0xFF);
        p[3] = (uint8_t)(0x10 | (*cc & 0x0F));
        *cc = (uint8_t)((*cc + 1) & 0x0F);
        size_t hp = 4;
        if (off == 0) p[hp++] = 0x00;   // pointer_field
        size_t room = 188 - hp, take = (len - off < room) ? (len - off) : room;
        memcpy(p + hp, sec + off, take);
        off += take;
        n++;
    }
    return (off >= len) ? n : 0;
}

// ---- PAT -----------------------------------------------------------------------------------------
static inline size_t si_build_pat(uint8_t* out, size_t cap, unsigned tsid, unsigned version, unsigned nit_pid,
                                  int n, const uint16_t* sids, const uint16_t* pmt_pids) {
    if (cap < 12 + 4 * (size_t)(n + 1)) return 0;
    size_t pos = si_long_header(out, 0x00, 0xB0, tsid, version, 0, 0);
    si_put16(&out[pos], 0); si_put16(&out[pos + 2], 0xE000 | (nit_pid & 0x1FFF)); pos += 4;
    for (int i = 0; i < n; ++i) {
        si_put16(&out[pos], sids[i]); si_put16(&out[pos + 2], 0xE000 | (pmt_pids[i] & 0x1FFF)); pos += 4;
    }
    return si_finish(out, pos, 1, cap);
}

// ---- PMT -----------------------------------------------------------------------------------------
typedef struct {
    uint8_t  stream_type;
    uint16_t pid;
    uint8_t  desc[96];   // ES_info descriptors (copied from the source PMT, plus ours)
    uint16_t desc_len;
} SiEs;

static inline size_t si_build_pmt(uint8_t* out, size_t cap, unsigned sid, unsigned version, unsigned pcr_pid,
                                  const SiEs* es, int n) {
    size_t pos = si_long_header(out, 0x02, 0xB0, sid, version, 0, 0);
    if (pos + 4 > cap) return 0;
    si_put16(&out[pos], 0xE000 | (pcr_pid & 0x1FFF)); pos += 2;
    si_put16(&out[pos], 0xF000); pos += 2;             // program_info_length = 0
    for (int i = 0; i < n; ++i) {
        if (pos + 5 + es[i].desc_len + 4 > cap) return 0;
        out[pos++] = es[i].stream_type;
        si_put16(&out[pos], 0xE000 | (es[i].pid & 0x1FFF)); pos += 2;
        si_put16(&out[pos], 0xF000 | (es[i].desc_len & 0x0FFF)); pos += 2;
        memcpy(&out[pos], es[i].desc, es[i].desc_len); pos += es[i].desc_len;
    }
    return si_finish(out, pos, 1, cap);
}

// ISO 639 language descriptor (0x0A), audio_type 0 (undefined)
static inline size_t si_desc_iso639(uint8_t* d, const char* lang) {
    d[0] = 0x0A; d[1] = 4;
    for (int i = 0; i < 3; ++i) d[2 + i] = (uint8_t)((lang && lang[i]) ? lang[i] : "und"[i]);
    d[5] = 0x00;
    return 6;
}

// Registration descriptor (0x05) with a 4-character format identifier
static inline size_t si_desc_registration(uint8_t* d, const char* fourcc) {
    d[0] = 0x05; d[1] = 4; memcpy(&d[2], fourcc, 4);
    return 6;
}

// ---- SDT actual ------------------------------------------------------------------------------------
typedef struct {
    uint16_t sid;
    uint16_t lcn;
    uint8_t  running;          // 1 = running (running_status 4), 0 = not running (1)
    uint8_t  eit_pf;           // EIT present/following signalled
    char     provider[33];     // NUL-padded to 32 bytes on air (repeater requirement, like the original SDT)
    char     name[33];
} SiService;

static inline size_t si_padded32(uint8_t* d, const char* s) {
    memset(d, 0, 32);
    for (size_t i = 0; i < 31 && s && s[i]; ++i) {
        unsigned char c = (unsigned char)s[i];
        d[i] = (c >= 0x20 && c <= 0x7E) ? c : '_';
    }
    return 32;
}

static inline size_t si_build_sdt(uint8_t* out, size_t cap, unsigned tsid, unsigned onid, unsigned version,
                                  const SiService* sv, int n) {
    size_t pos = si_long_header(out, 0x42, 0xF0, tsid, version, 0, 0);
    if (pos + 3 > cap) return 0;
    si_put16(&out[pos], onid); pos += 2;
    out[pos++] = 0xFF;
    for (int i = 0; i < n; ++i) {
        const size_t dl = 2 + 1 + 1 + 32 + 1 + 32;    // service_descriptor
        if (pos + 5 + dl + 4 > cap) return 0;
        si_put16(&out[pos], sv[i].sid); pos += 2;
        out[pos++] = (uint8_t)(0xFC | (sv[i].eit_pf ? 0x01 : 0x00));
        unsigned rs = sv[i].running ? 4 : 1;
        si_put16(&out[pos], (rs << 13) | (unsigned)dl); pos += 2;   // free_CA_mode = 0
        out[pos++] = 0x48; out[pos++] = (uint8_t)(dl - 2);
        out[pos++] = 0x01;                                          // digital television service
        out[pos++] = 32; pos += si_padded32(&out[pos], sv[i].provider);
        out[pos++] = 32; pos += si_padded32(&out[pos], sv[i].name);
    }
    return si_finish(out, pos, 1, cap);
}

// ---- NIT actual -----------------------------------------------------------------------------------
typedef struct {
    uint32_t freq_hz;
    double   bw_mhz;
    int      mod_code;     // 0 QPSK, 1 16-QAM, 2 64-QAM
    int      fec_code;     // 0 1/2, 1 2/3, 2 3/4, 3 5/6, 4 7/8
    int      gi_sel;       // 0 1/32, 1 1/16, 2 1/8, 3 1/4
} SiDelivery;

static inline size_t si_build_nit(uint8_t* out, size_t cap, unsigned network_id, unsigned version,
                                  const char* network_name, unsigned tsid, unsigned onid, const SiDelivery* dv,
                                  const SiService* sv, int n) {
    size_t pos = si_long_header(out, 0x40, 0xF0, network_id, version, 0, 0);
    size_t nl = network_name ? strlen(network_name) : 0;
    if (nl > 32) nl = 32;
    if (pos + 2 + 2 + nl + 2 > cap) return 0;
    si_put16(&out[pos], 0xF000 | (unsigned)(2 + nl)); pos += 2;
    out[pos++] = 0x40; out[pos++] = (uint8_t)nl; memcpy(&out[pos], network_name, nl); pos += nl;
    size_t ts_loop_len_at = pos; pos += 2;
    size_t ts_start = pos;
    si_put16(&out[pos], tsid); si_put16(&out[pos + 2], onid); pos += 4;
    size_t td_len_at = pos; pos += 2;
    size_t td_start = pos;
    // terrestrial_delivery_system_descriptor (0x5A)
    if (pos + 13 > cap) return 0;
    out[pos++] = 0x5A; out[pos++] = 11;
    uint32_t f10 = dv ? dv->freq_hz / 10U : 0;
    out[pos++] = (uint8_t)(f10 >> 24); out[pos++] = (uint8_t)(f10 >> 16);
    out[pos++] = (uint8_t)(f10 >> 8);  out[pos++] = (uint8_t)f10;
    // bandwidth 0=8, 1=7, 2=6, 3=5 MHz; narrower amateur modes are signalled as 5 MHz (closest coded value)
    unsigned bwc = 2;
    if (dv) bwc = (dv->bw_mhz >= 7.5) ? 0 : (dv->bw_mhz >= 6.5) ? 1 : (dv->bw_mhz >= 5.5) ? 2 : 3;
    out[pos++] = (uint8_t)((bwc << 5) | 0x1F);   // priority HP, no time slicing, no MPE-FEC, reserved
    unsigned con = dv ? (unsigned)(dv->mod_code & 3) : 0, cr = dv ? (unsigned)(dv->fec_code & 7) : 0;
    out[pos++] = (uint8_t)((con << 6) | (0 << 3) | cr);            // non-hierarchical
    unsigned gi = dv ? (unsigned)(dv->gi_sel & 3) : 0;
    out[pos++] = (uint8_t)((0 << 5) | (gi << 3) | (0 << 1) | 0);   // LP rate, guard, 2k, other_frequency 0
    out[pos++] = 0xFF; out[pos++] = 0xFF; out[pos++] = 0xFF; out[pos++] = 0xFF;
    // service_list_descriptor (0x41)
    if (pos + 2 + 3 * (size_t)n > cap) return 0;
    out[pos++] = 0x41; out[pos++] = (uint8_t)(3 * n);
    for (int i = 0; i < n; ++i) { si_put16(&out[pos], sv[i].sid); out[pos + 2] = 0x01; pos += 3; }
    // private_data_specifier (EACEM 0x00000028) + logical_channel_descriptor (0x83)
    if (pos + 6 + 2 + 4 * (size_t)n + 4 > cap) return 0;
    out[pos++] = 0x5F; out[pos++] = 4; out[pos++] = 0; out[pos++] = 0; out[pos++] = 0; out[pos++] = 0x28;
    out[pos++] = 0x83; out[pos++] = (uint8_t)(4 * n);
    for (int i = 0; i < n; ++i) {
        si_put16(&out[pos], sv[i].sid);
        si_put16(&out[pos + 2], 0xFC00 | (sv[i].lcn & 0x3FF));   // visible_service_flag = 1
        pos += 4;
    }
    si_put16(&out[td_len_at], 0xF000 | (unsigned)(pos - td_start));
    si_put16(&out[ts_loop_len_at], 0xF000 | (unsigned)(pos - ts_start));
    return si_finish(out, pos, 1, cap);
}

// ---- time helpers (UTC) -----------------------------------------------------------------------------
static inline uint8_t si_bcd(unsigned v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

// 5-byte UTC: MJD (16 bit) + hh mm ss BCD
static inline void si_utc5(uint8_t* p, time_t t) {
    struct tm tm;
    gmtime_r(&t, &tm);
    unsigned mjd = (unsigned)(t / 86400) + 40587U;
    si_put16(p, mjd);
    p[2] = si_bcd((unsigned)tm.tm_hour); p[3] = si_bcd((unsigned)tm.tm_min); p[4] = si_bcd((unsigned)tm.tm_sec);
}

// ---- EIT present / following actual ---------------------------------------------------------------
typedef struct {
    uint16_t event_id;
    time_t   start;
    unsigned duration_s;
    uint8_t  running;          // running_status 4 / 1
    char     lang[4];
    char     name[48];
    char     text[96];
} SiEvent;

// section_number 0 = present, 1 = following; ev = NULL writes an empty section
static inline size_t si_build_eit_pf(uint8_t* out, size_t cap, unsigned sid, unsigned tsid, unsigned onid,
                                     unsigned version, unsigned section, const SiEvent* ev) {
    size_t pos = si_long_header(out, 0x4E, 0xF0, sid, version, section, 1);
    if (pos + 6 > cap) return 0;
    si_put16(&out[pos], tsid); si_put16(&out[pos + 2], onid); pos += 4;
    out[pos++] = 1;       // segment_last_section_number
    out[pos++] = 0x4E;    // last_table_id
    if (ev) {
        size_t nl = strlen(ev->name), tl = strlen(ev->text);
        if (nl > 47) nl = 47;
        if (tl > 95) tl = 95;
        size_t dl = 2 + 3 + 1 + nl + 1 + tl;
        if (pos + 12 + dl + 4 > cap) return 0;
        si_put16(&out[pos], ev->event_id); pos += 2;
        si_utc5(&out[pos], ev->start); pos += 5;
        unsigned d = ev->duration_s;
        out[pos++] = si_bcd(d / 3600); out[pos++] = si_bcd((d / 60) % 60); out[pos++] = si_bcd(d % 60);
        si_put16(&out[pos], ((unsigned)(ev->running ? 4 : 1) << 13) | (unsigned)dl); pos += 2;
        out[pos++] = 0x4D; out[pos++] = (uint8_t)(dl - 2);
        for (int i = 0; i < 3; ++i) out[pos++] = (uint8_t)(ev->lang[i] ? ev->lang[i] : "eng"[i]);
        out[pos++] = (uint8_t)nl; memcpy(&out[pos], ev->name, nl); pos += nl;
        out[pos++] = (uint8_t)tl; memcpy(&out[pos], ev->text, tl); pos += tl;
    }
    return si_finish(out, pos, 1, cap);
}

// ---- TDT / TOT -----------------------------------------------------------------------------------------
static inline size_t si_build_tdt(uint8_t* out, size_t cap, time_t now) {
    if (cap < 8) return 0;
    out[0] = 0x70; out[1] = 0x70; out[2] = 0;   // section_syntax_indicator 0, reserved bits
    si_utc5(&out[3], now);
    return si_finish(out, 8, 0, cap);
}

static inline size_t si_build_tot(uint8_t* out, size_t cap, time_t now) {
    if (cap < 14 + 4) return 0;
    out[0] = 0x73; out[1] = 0x70; out[2] = 0;
    si_utc5(&out[3], now);
    si_put16(&out[8], 0xF000);                  // descriptors_loop_length = 0 (UTC, no local offset)
    return si_finish(out, 10, 1, cap);
}

// ---- WW7T mux directory (private section 0xFD on PID 0x643) -----------------------------------------
// Fits one TS packet (<= 183 bytes incl. CRC). Layout, after the 3-byte private-section header (0xFD,
// 0x30 | length):
//   [3] format 1  [4] directory version  [5-6] default service_id  [7-8] default video PID
//   [9-10] default audio PID  [11] service count, then per service:
//     sid(2) lcn(2) flags(1: bit0 running, bit1 has video) video_pid(2) name_len(1) name
//     audio_count(1), per audio: pid(2) lang(3) label_len(1) label
//   then CRC-32/MPEG-2 (4).
typedef struct {
    uint16_t pid;
    char     lang[4];
    char     label[16];
} SiDirAudio;

typedef struct {
    uint16_t   sid, lcn, video_pid;
    uint8_t    running;
    char       name[33];
    int        n_audio;
    SiDirAudio audio[4];
} SiDirService;

static inline size_t si_build_ww7t_directory(uint8_t* out, size_t cap, unsigned dir_version,
                                             unsigned def_sid, unsigned def_vpid, unsigned def_apid,
                                             const SiDirService* sv, int n) {
    if (cap > 183) cap = 183;                    // one TS packet
    if (cap < 16) return 0;
    out[0] = 0xFD; out[1] = 0x30; out[2] = 0;
    size_t pos = 3;
    out[pos++] = 1;
    out[pos++] = (uint8_t)dir_version;
    si_put16(&out[pos], def_sid); si_put16(&out[pos + 2], def_vpid); si_put16(&out[pos + 4], def_apid); pos += 6;
    size_t count_at = pos++;
    int written = 0;
    // every service is always listed: names / labels are shortened until the whole list fits one packet
    // (4 services x 4 audios with empty strings need 148 bytes, so the last step always fits)
    static const size_t name_max[] = {24, 20, 16, 12, 8, 4, 0}, label_max[] = {12, 12, 8, 8, 4, 4, 0};
    size_t nmax = 0, lmax = 0;
    for (int step = 0; step < 7; ++step) {
        nmax = name_max[step]; lmax = label_max[step];
        size_t need = pos;
        for (int i = 0; i < n; ++i) {
            size_t nl = strlen(sv[i].name);
            need += 2 + 2 + 1 + 2 + 1 + (nl > nmax ? nmax : nl) + 1;
            int na = sv[i].n_audio > 4 ? 4 : sv[i].n_audio;
            for (int a = 0; a < na; ++a) { size_t ll = strlen(sv[i].audio[a].label); need += 2 + 3 + 1 + (ll > lmax ? lmax : ll); }
        }
        if (need + 4 <= cap) break;
        if (step == 6) return 0;
    }
    for (int i = 0; i < n; ++i) {
        size_t nl = strlen(sv[i].name);
        if (nl > nmax) nl = nmax;
        int na = sv[i].n_audio > 4 ? 4 : sv[i].n_audio;
        si_put16(&out[pos], sv[i].sid); si_put16(&out[pos + 2], sv[i].lcn); pos += 4;
        out[pos++] = (uint8_t)((sv[i].running ? 1 : 0) | (sv[i].video_pid ? 2 : 0));
        si_put16(&out[pos], sv[i].video_pid); pos += 2;
        out[pos++] = (uint8_t)nl; memcpy(&out[pos], sv[i].name, nl); pos += nl;
        out[pos++] = (uint8_t)na;
        for (int a = 0; a < na; ++a) {
            size_t ll = strlen(sv[i].audio[a].label);
            if (ll > lmax) ll = lmax;
            si_put16(&out[pos], sv[i].audio[a].pid); pos += 2;
            for (int k = 0; k < 3; ++k) out[pos++] = (uint8_t)(sv[i].audio[a].lang[k] ? sv[i].audio[a].lang[k] : "und"[k]);
            out[pos++] = (uint8_t)ll; memcpy(&out[pos], sv[i].audio[a].label, ll); pos += ll;
        }
        written++;
    }
    out[count_at] = (uint8_t)written;
    // private section without section_syntax: length covers everything after byte 2, CRC included
    if (pos + 4 > cap) return 0;
    size_t slen = pos + 4 - 3;
    out[1] = (uint8_t)(0x30 | ((slen >> 8) & 0x0F));
    out[2] = (uint8_t)slen;
    uint32_t c = si_crc32(out, pos);
    out[pos++] = (uint8_t)(c >> 24); out[pos++] = (uint8_t)(c >> 16); out[pos++] = (uint8_t)(c >> 8); out[pos++] = (uint8_t)c;
    return pos;
}

#endif // DVBT_SI_H

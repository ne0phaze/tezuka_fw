// dvbt_perf.h — 1 Hz board performance sampler for the Tezuka DVB-T daemons (Task-Manager style telemetry).
//
// Samples, once a second, from /proc and sysfs (no hardware access, well under 1 % of one A9 core):
//   cpu    total / user / system / irq / iowait %, per-core %, load average, uptime
//   mem    total / available / used %
//   net    per interface (non-loopback) rx / tx Mbit/s and packets/s
//   temp_c Zynq die temperature (XADC)
//   procs  CPU % (of one core), RSS and threads of the DVB-T processes
//   rx     receiver pipeline (from /tmp/dvbt_rx_perf.json, written by dvbt_rx_daemon once a second)
//   tx     transmitter pipeline (from the daemon's own /api/tx/status JSON, via a callback)
// and keeps the last PERF_HIST samples for:
//   GET /api/perf               latest sample            GET /api/perf?history=N   last N samples
//   GET /api/perf/stream        Server-Sent Events: the history, then one "perf" event per second
#ifndef DVBT_PERF_H
#define DVBT_PERF_H

#include <dirent.h>
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define PERF_HIST          120
#define PERF_SLOT          8192   // one sample incl. fpga.blocks (typ. 3-4 KB)
#define PERF_MAX_CORES     8
#define PERF_MAX_IF        4
#define PERF_MAX_PIDS      96
#define PERF_MAX_SSE       6
#define PERF_RX_FILE       "/tmp/dvbt_rx_perf.json"

typedef void (*PerfTxJsonFn)(char* out, size_t sz);

typedef struct {
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    char            hist[PERF_HIST][PERF_SLOT];
    uint64_t        seq;              // samples taken (latest is hist[(seq-1) % PERF_HIST])
    int             sse_clients;
    PerfTxJsonFn    tx_json;
    volatile int*   stop;
} PerfState;

static PerfState g_perf = {PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, {{0}}, 0, 0, NULL, NULL};

// Bytes the TX daemon handed to the TX DMA (or the iio_writedev fallback pipe); incremented by the mod thread.
static uint64_t g_perf_tx_dma_bytes = 0;

#define PERF_UTIL_FILE   "/boot/dvbt/fpga_util.json"
#define PERF_BITSTREAM   "/boot/system_top.bin"

// ---- small parsing helpers --------------------------------------------------------------------
static int perf_read_file(const char* path, char* buf, size_t sz) {
    FILE* f = fopen(path, "r");
    if (!f) return -1;
    size_t n = fread(buf, 1, sz - 1, f);
    fclose(f);
    buf[n] = '\0';
    return (int)n;
}

// Value of "key": in a flat-ish JSON text (first occurrence at or after `from`).
static double perf_jnum(const char* js, const char* key, double def) {
    if (!js) return def;
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char* p = strstr(js, pat);
    if (!p) return def;
    p += strlen(pat);
    if (*p == 't') return 1.0;   // true
    if (*p == 'f') return 0.0;   // false
    char* e = NULL;
    double v = strtod(p, &e);
    return (e == p) ? def : v;
}

static const char* perf_jobj(const char* js, const char* key) {
    if (!js) return NULL;
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":{", key);
    return strstr(js, pat);
}

// ---- samplers -----------------------------------------------------------------------------------
typedef struct { unsigned long long user, nice, sys, idle, iow, irq, sirq, steal; } PerfCpu;

static int perf_read_cpus(PerfCpu* all, PerfCpu* cores, int* ncores) {
    char buf[4096];
    if (perf_read_file("/proc/stat", buf, sizeof(buf)) <= 0) return -1;
    *ncores = 0;
    for (char* line = buf; line && *line; ) {
        char* nl = strchr(line, '\n');
        if (nl) *nl = '\0';
        if (strncmp(line, "cpu", 3) == 0) {
            PerfCpu c = {0};
            const char* p = line + 3;
            int idx = -1;
            if (*p >= '0' && *p <= '9') idx = atoi(p);
            while (*p && *p != ' ') p++;
            sscanf(p, "%llu %llu %llu %llu %llu %llu %llu %llu", &c.user, &c.nice, &c.sys, &c.idle, &c.iow, &c.irq,
                   &c.sirq, &c.steal);
            if (idx < 0) *all = c;
            else if (idx < PERF_MAX_CORES) { cores[idx] = c; if (idx + 1 > *ncores) *ncores = idx + 1; }
        } else if (line != buf) {
            break;
        }
        line = nl ? nl + 1 : NULL;
    }
    return 0;
}

static unsigned long long perf_cpu_total(const PerfCpu* c) {
    return c->user + c->nice + c->sys + c->idle + c->iow + c->irq + c->sirq + c->steal;
}

static double perf_pct(unsigned long long part, unsigned long long tot) {
    return tot ? 100.0 * (double)part / (double)tot : 0.0;
}

typedef struct { char name[16]; unsigned long long rxb, txb, rxp, txp; } PerfIf;

static int perf_read_net(PerfIf* ifs) {
    char buf[4096];
    if (perf_read_file("/proc/net/dev", buf, sizeof(buf)) <= 0) return 0;
    int n = 0;
    char* line = strchr(buf, '\n');
    if (line) line = strchr(line + 1, '\n');   // skip the two header lines
    while (line && *(++line) && n < PERF_MAX_IF) {
        char* nl = strchr(line, '\n');
        if (nl) *nl = '\0';
        char* colon = strchr(line, ':');
        if (colon) {
            *colon = '\0';
            char* nm = line;
            while (*nm == ' ') nm++;
            if (strcmp(nm, "lo") != 0 && strncmp(nm, "sit", 3) != 0) {
                PerfIf f = {{0}, 0, 0, 0, 0};
                snprintf(f.name, sizeof(f.name), "%s", nm);
                unsigned long long v[16] = {0};
                sscanf(colon + 1, "%llu %llu %llu %llu %llu %llu %llu %llu %llu %llu", &v[0], &v[1], &v[2], &v[3],
                       &v[4], &v[5], &v[6], &v[7], &v[8], &v[9]);
                f.rxb = v[0]; f.rxp = v[1]; f.txb = v[8]; f.txp = v[9];
                ifs[n++] = f;
            }
        }
        line = nl;
    }
    return n;
}

static char g_perf_xadc[96] = "";

static void perf_find_xadc(void) {
    for (int i = 0; i < 8; ++i) {
        char p[96], nm[32];
        snprintf(p, sizeof(p), "/sys/bus/iio/devices/iio:device%d/name", i);
        if (perf_read_file(p, nm, sizeof(nm)) > 0 && strncmp(nm, "xadc", 4) == 0) {
            snprintf(g_perf_xadc, sizeof(g_perf_xadc), "/sys/bus/iio/devices/iio:device%d", i);
            return;
        }
    }
}

static double perf_xadc_volts(const char* chan) {   // e.g. "in_voltage0_vccint" -> V, or -1
    if (!g_perf_xadc[0]) return -1.0;
    char p[160], b[32];
    snprintf(p, sizeof(p), "%s/%s_raw", g_perf_xadc, chan);
    if (perf_read_file(p, b, sizeof(b)) <= 0) return -1.0;
    double raw = atof(b);
    snprintf(p, sizeof(p), "%s/%s_scale", g_perf_xadc, chan);
    if (perf_read_file(p, b, sizeof(b)) <= 0) return -1.0;
    return raw * atof(b) / 1000.0;
}

// Validate PERF_UTIL_FILE against PERF_BITSTREAM using both file size and cached SHA-256 digest
// (uncompressed Zynq-7020 .bin files have identical fixed size, so size alone cannot detect a reflash).
static int perf_bitstream_matches(const char* util_json) {
    struct stat st;
    double want_sz = perf_jnum(util_json, "bitstream_bytes", -1);
    if (stat(PERF_BITSTREAM, &st) != 0) return (want_sz > 0) ? 0 : 1;
    if (want_sz > 0 && (double)st.st_size != want_sz) return 0;

    // Check optional "bitstream_sha256" hex prefix / full digest if recorded in fpga_util.json
    const char* sp = strstr(util_json, "\"bitstream_sha256\"");
    if (!sp) return 1;
    sp = strchr(sp + 18, ':');
    if (!sp) return 0;
    sp = strchr(sp, '"');
    if (!sp) return 0;
    ++sp;
    char want_hex[65];
    size_t wlen = 0;
    while (sp[wlen] && sp[wlen] != '"' && wlen < 64) {
        want_hex[wlen] = sp[wlen];
        ++wlen;
    }
    want_hex[wlen] = '\0';
    if (wlen < 8) return 0;

    // Cache SHA-256 of PERF_BITSTREAM keyed by (st_ino, st_size, st_mtime)
    static int    s_have = 0;
    static ino_t  s_ino = 0;
    static off_t  s_size = 0;
    static time_t s_mtime = 0;
    static char   s_hex[65];
    if (!s_have || s_ino != st.st_ino || s_size != st.st_size || s_mtime != st.st_mtime) {
        s_have = 0;
        if (st.st_size <= 0 || st.st_size > 16 * 1024 * 1024) return 0;
        FILE* f = fopen(PERF_BITSTREAM, "rb");
        if (!f) return 0;
        size_t sz = (size_t)st.st_size;
        uint8_t* buf = (uint8_t*)malloc(sz);
        if (!buf) { fclose(f); return 0; }
        size_t nr = fread(buf, 1, sz, f);
        fclose(f);
        if (nr != sz) { free(buf); return 0; }
        uint8_t dig[32];
        dvbt_sha256(buf, nr, dig);
        free(buf);
        static const char hx[] = "0123456789abcdef";
        for (int i = 0; i < 32; ++i) {
            s_hex[2 * i]     = hx[(dig[i] >> 4) & 0xFU];
            s_hex[2 * i + 1] = hx[dig[i] & 0xFU];
        }
        s_hex[64] = '\0';
        s_ino = st.st_ino; s_size = st.st_size; s_mtime = st.st_mtime; s_have = 1;
    }
    return strncasecmp(s_hex, want_hex, wlen) == 0;
}

// Static utilisation of the loaded bitstream, from PERF_UTIL_FILE (written when the bitstream is installed):
//   {"bitstream_bytes":N,"bitstream_sha256":"...","lut_pct":..,"ff_pct":..,"bram_pct":..,"dsp_pct":..}
static int perf_util_json(char* out, size_t sz) {
    char b[512];
    if (perf_read_file(PERF_UTIL_FILE, b, sizeof(b)) <= 0) return 0;
    if (!perf_bitstream_matches(b)) return 0;
    double lut = perf_jnum(b, "lut_pct", -1), ff = perf_jnum(b, "ff_pct", -1);
    double bram = perf_jnum(b, "bram_pct", -1), dsp = perf_jnum(b, "dsp_pct", -1);
    size_t pos = 0;
    int first = 1;
    out[0] = '\0';
    const char* names[4] = {"lut_pct", "ff_pct", "bram_pct", "dsp_pct"};
    double vals[4] = {lut, ff, bram, dsp};
    for (int i = 0; i < 4; ++i) {
        if (vals[i] < 0) continue;
        int n = snprintf(out + pos, sz - pos, "%s\"%s\":%.1f", first ? "" : ",", names[i], vals[i]);
        if (n < 0 || pos + (size_t)n >= sz) break;
        pos += (size_t)n;
        first = 0;
    }
    return first ? 0 : 1;
}

// Static per-block shares from PERF_UTIL_FILE "blocks":[{"name":"dvbt_mod","lut_pct":..,..},..] (Vivado hierarchical
// utilisation, scripts/fpga_util_json.py --hier). Returns the number of blocks copied (same bitstream digest check).
static size_t perf_append(char* out, size_t pos, size_t sz, const char* fmt, ...) __attribute__((format(printf, 4, 5)));
typedef struct { char name[24]; double lut, ff, bram, dsp; int used; } PerfBlockUtil;
#define PERF_MAX_BLOCKS 16
static int perf_util_blocks(PerfBlockUtil* out, int max) {
    static char b[4096];
    if (perf_read_file(PERF_UTIL_FILE, b, sizeof(b)) <= 0) return 0;
    if (!perf_bitstream_matches(b)) return 0;
    const char* p = strstr(b, "\"blocks\"");   // tolerate JSON written with or without spaces
    if (!p || !(p = strchr(p, '['))) return 0;
    ++p;
    int n = 0;
    while (n < max && (p = strchr(p, '{')) != NULL) {
        const char* e = strchr(p, '}');
        if (!e) break;
        char obj[256];
        size_t len = (size_t)(e - p + 1);
        if (len >= sizeof(obj)) len = sizeof(obj) - 1;
        memcpy(obj, p, len);
        obj[len] = '\0';
        const char* nm = strstr(obj, "\"name\"");
        if (nm && (nm = strchr(nm + 6, '"')) != NULL) {
            nm += 1;
            size_t k = 0;
            while (nm[k] && nm[k] != '"' && k < sizeof(out[n].name) - 1) { out[n].name[k] = nm[k]; ++k; }
            out[n].name[k] = '\0';
            out[n].lut = perf_jnum(obj, "lut_pct", -1);
            out[n].ff = perf_jnum(obj, "ff_pct", -1);
            out[n].bram = perf_jnum(obj, "bram_pct", -1);
            out[n].dsp = perf_jnum(obj, "dsp_pct", -1);
            out[n].used = 0;
            ++n;
        }
        p = e + 1;
        if (*p == ']') break;
    }
    return n;
}

// One fpga.blocks row: runtime values (< 0 = not measured, left out) + the block's static share
static size_t perf_block_row(char* out, size_t pos, size_t cap, int first, const char* name, double busy, double mbps,
                             double fifo, long long errors, PerfBlockUtil* bu, int nbu) {
    pos = perf_append(out, pos, cap, "%s{\"name\":\"%s\"", first ? "" : ",", name);
    if (busy >= 0.0) pos = perf_append(out, pos, cap, ",\"busy_pct\":%.1f", busy);
    if (mbps >= 0.0) pos = perf_append(out, pos, cap, ",\"mbps\":%.3f", mbps);
    if (fifo >= 0.0) pos = perf_append(out, pos, cap, ",\"fifo_pct\":%.1f", fifo);
    if (errors >= 0) pos = perf_append(out, pos, cap, ",\"errors\":%lld", errors);
    for (int i = 0; i < nbu; ++i) {
        if (bu[i].used || strcmp(bu[i].name, name) != 0) continue;
        bu[i].used = 1;
        if (bu[i].lut >= 0) pos = perf_append(out, pos, cap, ",\"lut_pct\":%.1f", bu[i].lut);
        if (bu[i].ff >= 0) pos = perf_append(out, pos, cap, ",\"ff_pct\":%.1f", bu[i].ff);
        if (bu[i].bram >= 0) pos = perf_append(out, pos, cap, ",\"bram_pct\":%.1f", bu[i].bram);
        if (bu[i].dsp >= 0) pos = perf_append(out, pos, cap, ",\"dsp_pct\":%.1f", bu[i].dsp);
        break;
    }
    return perf_append(out, pos, cap, "}");
}

// OFDM symbols per second for a DVB-T 2K mode at an effective sample rate (gi_sel 0..3 = 1/32..1/4)
static double perf_sym_rate(double fs_eff, int gi_sel) {
    static const int glen[4] = {64, 128, 256, 512};
    return fs_eff / (2048.0 + (double)glen[gi_sel & 3]);
}

static double perf_temp_c(void) {
    if (!g_perf_xadc[0]) return -999.0;
    char p[128], b[32];
    double raw, off, scale;
    snprintf(p, sizeof(p), "%s/in_temp0_raw", g_perf_xadc);
    if (perf_read_file(p, b, sizeof(b)) <= 0) return -999.0;
    raw = atof(b);
    snprintf(p, sizeof(p), "%s/in_temp0_offset", g_perf_xadc);
    off = (perf_read_file(p, b, sizeof(b)) > 0) ? atof(b) : 0.0;
    snprintf(p, sizeof(p), "%s/in_temp0_scale", g_perf_xadc);
    scale = (perf_read_file(p, b, sizeof(b)) > 0) ? atof(b) : 0.0;
    return (raw + off) * scale / 1000.0;
}

// Processes shown in the "procs" list (aggregated by name)
static const char* const g_perf_procs[] = {"dvbt_rx_daemon", "dvbt_tx_daemon", "ffmpeg_remux",
                                           "dvbt_ssdpd", "socat", "maia-httpd", "iiod"};
#define PERF_NPROCS ((int)(sizeof(g_perf_procs) / sizeof(g_perf_procs[0])))

typedef struct { int pid; unsigned long long ticks; } PerfPid;

typedef struct {
    double cpu_pct;
    long   rss_kb;
    int    threads, count;
} PerfProcAgg;

static PerfPid g_perf_pids[PERF_MAX_PIDS];
static int     g_perf_npids;

static void perf_scan_procs(PerfProcAgg* agg, double dt, long hz, long page_kb) {
    memset(agg, 0, sizeof(PerfProcAgg) * PERF_NPROCS);
    PerfPid now[PERF_MAX_PIDS];
    int nnow = 0;
    DIR* d = opendir("/proc");
    if (!d) return;
    struct dirent* e;
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] < '1' || e->d_name[0] > '9') continue;
        char p[300], b[512];
        snprintf(p, sizeof(p), "/proc/%.255s/stat", e->d_name);
        if (perf_read_file(p, b, sizeof(b)) <= 0) continue;
        char* lp = strchr(b, '(');
        char* rp = strrchr(b, ')');
        if (!lp || !rp || rp < lp) continue;
        *rp = '\0';
        const char* comm = lp + 1;
        int which = -1;
        for (int i = 0; i < PERF_NPROCS; ++i) {
            if (strncmp(comm, g_perf_procs[i], 15) == 0) { which = i; break; }
        }
        if (which < 0) continue;
        // fields after ')': 3=state ... 14=utime 15=stime ... 20=num_threads ... 24=rss
        unsigned long long ut = 0, st = 0;
        long thr = 0, rss = 0;
        char* f = rp + 2;
        int field = 3;
        char* sv = NULL;
        for (char* tok = strtok_r(f, " ", &sv); tok; tok = strtok_r(NULL, " ", &sv), ++field) {
            if (field == 14) ut = strtoull(tok, NULL, 10);
            else if (field == 15) st = strtoull(tok, NULL, 10);
            else if (field == 20) thr = atol(tok);
            else if (field == 24) { rss = atol(tok); break; }
        }
        int pid = atoi(e->d_name);
        unsigned long long ticks = ut + st;
        for (int i = 0; i < g_perf_npids; ++i) {
            if (g_perf_pids[i].pid == pid && ticks >= g_perf_pids[i].ticks && dt > 0.0) {
                agg[which].cpu_pct += 100.0 * (double)(ticks - g_perf_pids[i].ticks) / (double)hz / dt;
                break;
            }
        }
        agg[which].rss_kb += rss * page_kb;
        agg[which].threads += (int)thr;
        agg[which].count++;
        if (nnow < PERF_MAX_PIDS) { now[nnow].pid = pid; now[nnow].ticks = ticks; nnow++; }
    }
    closedir(d);
    memcpy(g_perf_pids, now, sizeof(PerfPid) * (size_t)nnow);
    g_perf_npids = nnow;
}

// ---- the 1 Hz thread ----------------------------------------------------------------------------
static size_t perf_append(char* out, size_t pos, size_t sz, const char* fmt, ...) {
    if (pos >= sz) return pos;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(out + pos, sz - pos, fmt, ap);
    va_end(ap);
    if (n < 0) return pos;
    return (pos + (size_t)n < sz) ? pos + (size_t)n : sz - 1;
}

static double perf_now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

static void* perf_thread_fn(void* arg) {
    (void)arg;
    long hz = sysconf(_SC_CLK_TCK);
    if (hz <= 0) hz = 100;
    long page_kb = sysconf(_SC_PAGESIZE) / 1024;
    if (page_kb <= 0) page_kb = 4;
    perf_find_xadc();

    PerfCpu c0 = {0}, k0[PERF_MAX_CORES];
    memset(k0, 0, sizeof(k0));
    int nc0 = 0;
    PerfIf if0[PERF_MAX_IF];
    int nif0 = 0;
    double t0 = perf_now_s();
    unsigned long long tx_in0 = 0, tx_null0 = 0;
    int have_tx0 = 0;
    // PL ("fpga") counters: previous raw values and the underrun running total
    uint64_t f_txb0 = __atomic_load_n(&g_perf_tx_dma_bytes, __ATOMIC_RELAXED);
    uint32_t f_txsym0 = 0, f_rxsym0 = 0, f_rxw0 = 0, f_txund0 = 0;
    int f_have_tx0 = 0, f_have_rx0 = 0;
    unsigned long long f_und_total = 0;
    PerfProcAgg agg[PERF_NPROCS];
    perf_read_cpus(&c0, k0, &nc0);
    nif0 = perf_read_net(if0);
    perf_scan_procs(agg, 0.0, hz, page_kb);
    char* txj = (char*)malloc(4096);
    char* rxj = (char*)malloc(2048);
    char* s = (char*)malloc(PERF_SLOT);
    if (!txj || !rxj || !s) { free(txj); free(rxj); free(s); return NULL; }

    while (!(g_perf.stop && *g_perf.stop)) {
        // sleep to the next whole second of the monotonic clock
        double next = (double)((long long)perf_now_s() + 1);
        while (!(g_perf.stop && *g_perf.stop)) {
            double rem = next - perf_now_s();
            if (rem <= 0.0) break;
            struct timespec ts = {0, (long)((rem > 0.2 ? 0.2 : rem) * 1e9)};
            nanosleep(&ts, NULL);
        }
        double t1 = perf_now_s(), dt = t1 - t0;
        if (dt <= 0.0) dt = 1.0;

        PerfCpu c1 = {0}, k1[PERF_MAX_CORES];
        memset(k1, 0, sizeof(k1));
        int nc1 = 0;
        perf_read_cpus(&c1, k1, &nc1);
        PerfIf if1[PERF_MAX_IF];
        int nif1 = perf_read_net(if1);
        perf_scan_procs(agg, dt, hz, page_kb);

        struct timeval wall;
        gettimeofday(&wall, NULL);
        size_t pos = 0;
        pos = perf_append(s, pos, PERF_SLOT, "{\"t_ms\":%lld,\"interval_ms\":%.0f",
                          (long long)wall.tv_sec * 1000LL + wall.tv_usec / 1000, dt * 1000.0);

        unsigned long long dtot = perf_cpu_total(&c1) - perf_cpu_total(&c0);
        unsigned long long didle = (c1.idle - c0.idle);
        pos = perf_append(s, pos, PERF_SLOT,
                          ",\"cpu\":{\"total_pct\":%.1f,\"user_pct\":%.1f,\"sys_pct\":%.1f,\"irq_pct\":%.1f,\"iowait_pct\":%.1f,"
                          "\"cores\":[",
                          100.0 - perf_pct(didle + (c1.iow - c0.iow), dtot), perf_pct((c1.user - c0.user) + (c1.nice - c0.nice), dtot),
                          perf_pct(c1.sys - c0.sys, dtot), perf_pct((c1.irq - c0.irq) + (c1.sirq - c0.sirq), dtot),
                          perf_pct(c1.iow - c0.iow, dtot));
        for (int i = 0; i < nc1; ++i) {
            unsigned long long t = perf_cpu_total(&k1[i]) - perf_cpu_total(&k0[i]);
            unsigned long long id = (k1[i].idle - k0[i].idle) + (k1[i].iow - k0[i].iow);
            pos = perf_append(s, pos, PERF_SLOT, "%s%.1f", i ? "," : "", 100.0 - perf_pct(id, t));
        }
        {
            char la[128] = "", up[64] = "";
            double l1 = 0, l5 = 0, l15 = 0, ups = 0;
            if (perf_read_file("/proc/loadavg", la, sizeof(la)) > 0) sscanf(la, "%lf %lf %lf", &l1, &l5, &l15);
            if (perf_read_file("/proc/uptime", up, sizeof(up)) > 0) ups = atof(up);
            pos = perf_append(s, pos, PERF_SLOT, "],\"ncores\":%d,\"load1\":%.2f,\"load5\":%.2f,\"load15\":%.2f,\"uptime_s\":%.0f}",
                              nc1, l1, l5, l15, ups);
        }
        {
            char mi[2048];
            long tot = 0, avail = 0;
            if (perf_read_file("/proc/meminfo", mi, sizeof(mi)) > 0) {
                const char* p = strstr(mi, "MemTotal:");
                if (p) tot = atol(p + 9);
                p = strstr(mi, "MemAvailable:");
                if (p) avail = atol(p + 13);
            }
            pos = perf_append(s, pos, PERF_SLOT, ",\"mem\":{\"total_kb\":%ld,\"available_kb\":%ld,\"used_pct\":%.1f}",
                              tot, avail, tot > 0 ? 100.0 * (double)(tot - avail) / (double)tot : 0.0);
        }
        pos = perf_append(s, pos, PERF_SLOT, ",\"net\":[");
        int first = 1;
        for (int i = 0; i < nif1; ++i) {
            for (int j = 0; j < nif0; ++j) {
                if (strcmp(if1[i].name, if0[j].name) != 0) continue;
                pos = perf_append(s, pos, PERF_SLOT,
                                  "%s{\"iface\":\"%s\",\"rx_mbps\":%.3f,\"tx_mbps\":%.3f,\"rx_pps\":%.0f,\"tx_pps\":%.0f}",
                                  first ? "" : ",", if1[i].name, (double)(if1[i].rxb - if0[j].rxb) * 8.0 / dt / 1e6,
                                  (double)(if1[i].txb - if0[j].txb) * 8.0 / dt / 1e6, (double)(if1[i].rxp - if0[j].rxp) / dt,
                                  (double)(if1[i].txp - if0[j].txp) / dt);
                first = 0;
            }
        }
        double tc = perf_temp_c();
        if (tc > -900.0) pos = perf_append(s, pos, PERF_SLOT, "],\"temp_c\":%.1f,\"procs\":[", tc);
        else pos = perf_append(s, pos, PERF_SLOT, "],\"temp_c\":null,\"procs\":[");
        first = 1;
        for (int i = 0; i < PERF_NPROCS; ++i) {
            if (!agg[i].count) continue;
            pos = perf_append(s, pos, PERF_SLOT, "%s{\"name\":\"%s\",\"cpu_pct\":%.1f,\"rss_kb\":%ld,\"threads\":%d,\"count\":%d}",
                              first ? "" : ",", g_perf_procs[i], agg[i].cpu_pct, agg[i].rss_kb, agg[i].threads, agg[i].count);
            first = 0;
        }
        pos = perf_append(s, pos, PERF_SLOT, "]");

        // receiver: the RX daemon's own 1 Hz stats file (no HTTP, so it works with access control on)
        struct stat rst;
        int rx_fresh = 0;
        if (agg[0].count && stat(PERF_RX_FILE, &rst) == 0 && perf_read_file(PERF_RX_FILE, rxj, 2048) > 0 && rxj[0] == '{') {
            double age = difftime(time(NULL), rst.st_mtime);
            rx_fresh = (age <= 3.0);
            size_t rl = strlen(rxj);
            while (rl > 0 && (rxj[rl - 1] == '\n' || rxj[rl - 1] == ' ')) rxj[--rl] = '\0';
            pos = perf_append(s, pos, PERF_SLOT, ",\"rx\":{\"stale\":%s,%s", age > 3.0 ? "true" : "false", rxj + 1);
        } else {
            pos = perf_append(s, pos, PERF_SLOT, ",\"rx\":null");
        }

        // transmitter: fields from this daemon's /api/tx/status JSON
        if (g_perf.tx_json) {
            g_perf.tx_json(txj, 4096);
            const char* lat = perf_jobj(txj, "latency");
            const char* fp = perf_jobj(txj, "fpga");
            unsigned long long in_p = (unsigned long long)perf_jnum(txj, "in_pkts", 0);
            unsigned long long nu_p = (unsigned long long)perf_jnum(txj, "null_pkts", 0);
            double in_mbps = 0.0, null_mbps = 0.0;
            if (have_tx0 && in_p >= tx_in0) in_mbps = (double)(in_p - tx_in0) * 188.0 * 8.0 / dt / 1e6;
            if (have_tx0 && nu_p >= tx_null0) null_mbps = (double)(nu_p - tx_null0) * 188.0 * 8.0 / dt / 1e6;
            tx_in0 = in_p; tx_null0 = nu_p; have_tx0 = 1;
            pos = perf_append(s, pos, PERF_SLOT,
                              ",\"tx\":{\"on_air\":%s,\"armed\":%s,\"freq_mhz\":%.3f,\"muxrate_bps\":%.0f,\"hw_fs_mhz\":%.3f,"
                              "\"in_mbps\":%.3f,\"null_mbps\":%.3f,\"payload_pct\":%.0f,\"ingest_backlog_ms\":%.1f,"
                              "\"ring_drops\":%.0f,\"catchup_drops\":%.0f,\"underruns\":%.0f,\"clip_count\":%.0f,\"fifo_level\":%.0f}",
                              perf_jnum(txj, "on_air", 0) > 0.5 ? "true" : "false",
                              perf_jnum(txj, "armed", 0) > 0.5 ? "true" : "false",
                              perf_jnum(txj, "freq_mhz", 0), perf_jnum(txj, "muxrate_bps", 0), perf_jnum(txj, "hw_fs_mhz", 0),
                              in_mbps, null_mbps, perf_jnum(lat, "payload_pct", -1), perf_jnum(lat, "ingest_backlog_ms", 0),
                              perf_jnum(txj, "ring_drops", 0), perf_jnum(lat, "catchup_drops", 0),
                              perf_jnum(fp, "underruns", 0), perf_jnum(fp, "clip_count", 0), perf_jnum(fp, "fifo_level", 0));
        }

        // PL datapath ("fpga"): only fields that are measured; the whole key is left out if none are
        {
            char fj[4608];
            size_t fpos = 0;
            int nf = 0;
            // runtime values per block (< 0 = not measured)
            double tx_mbps = -1, tx_busy = -1, tx_fifo = -1, rx_mbps = -1, rx_busy = -1, rx_fifo = -1;
            long long tx_err = -1, rx_ovf = -1;
            int tx_hwfec = 0, rx_hwfec = 0;
#define PERF_FADD(...) do { fpos = perf_append(fj, fpos, sizeof(fj), "%s", nf ? "," : ""); \
                            fpos = perf_append(fj, fpos, sizeof(fj), __VA_ARGS__); nf++; } while (0)
            const char* fp = g_perf.tx_json ? perf_jobj(txj, "fpga") : NULL;
            if (fp && perf_jnum(fp, "present", 0) > 0.5) {
                uint64_t txb = __atomic_load_n(&g_perf_tx_dma_bytes, __ATOMIC_RELAXED);
                uint32_t txsym = (uint32_t)perf_jnum(fp, "sym_count", 0);
                uint32_t txund = (uint32_t)perf_jnum(fp, "underruns", 0);
                int tx_on = perf_jnum(txj, "on_air", 0) > 0.5;
                tx_mbps = (double)(txb - f_txb0) * 8.0 / dt / 1e6;
                tx_hwfec = perf_jnum(fp, "hw_fec", 0) > 0.5;
                PERF_FADD("\"dma_tx_mbps\":%.3f", tx_mbps);
                if (f_have_tx0) {
                    // share of the interval the modulator was fed: symbols out / symbol rate of the mode
                    double bw = perf_jnum(txj, "bw_mhz", 0);
                    int gi = (int)perf_jnum(txj, "gi_sel", 0);
                    double rate = perf_sym_rate(bw * 8e6 / 7.0, gi);
                    double busy = 0.0;
                    if (tx_on && rate > 0 && txsym >= f_txsym0) busy = 100.0 * (double)(txsym - f_txsym0) / dt / rate;
                    if (busy > 100.0) busy = 100.0;
                    PERF_FADD("\"dma_tx_busy_pct\":%.1f", busy);
                    tx_busy = busy;
                    f_und_total += (txund >= f_txund0) ? (txund - f_txund0) : txund;   // FPGA counter reset -> restart
                }
                double fl = perf_jnum(fp, "fifo_level", 0);
                double fcap = (tx_hwfec || fl > 512.0) ? 1024.0 : 512.0;
                tx_fifo = 100.0 * fl / fcap;
                if (tx_fifo > 100.0) tx_fifo = 100.0;
                tx_err = (long long)f_und_total;
                PERF_FADD("\"tx_fifo_pct\":%.1f", tx_fifo);
                PERF_FADD("\"underflows\":%llu", f_und_total);
                f_txb0 = txb; f_txsym0 = txsym; f_txund0 = txund; f_have_tx0 = 1;
            }
            if (rx_fresh && perf_jnum(rxj, "fpga_present", 0) > 0.5) {
                uint32_t rxsym = (uint32_t)perf_jnum(rxj, "fpga_sym_count", 0);
                uint32_t rxw = (uint32_t)perf_jnum(rxj, "fpga_dma_words", 0);
                // Rebaseline if RX counters decreased (core soft-reset / reacquisition) instead of wrapping 32-bit
                if (f_have_rx0 && rxsym >= f_rxsym0 && rxw >= f_rxw0) {
                    double fs = perf_jnum(rxj, "fs_hz", 0);
                    if (perf_jnum(rxj, "fpga_decim3", 0) > 0.5) fs /= 3.0;
                    double rate = perf_sym_rate(fs, (int)perf_jnum(rxj, "gi_sel", 0));
                    double busy = (rate > 0) ? 100.0 * (double)(rxsym - f_rxsym0) / dt / rate : 0.0;
                    if (busy > 100.0) busy = 100.0;
                    rx_mbps = (double)(rxw - f_rxw0) * 32.0 / dt / 1e6;
                    rx_busy = busy;
                    PERF_FADD("\"dma_rx_mbps\":%.3f", rx_mbps);
                    PERF_FADD("\"dma_rx_busy_pct\":%.1f", busy);
                }
                f_rxsym0 = rxsym; f_rxw0 = rxw; f_have_rx0 = 1;
                rx_hwfec = perf_jnum(rxj, "hw_fec", 0) > 0.5;
                // RX DMA ring fill (IIO data_available) and ADC DMA overflows: only if the RX daemon measured them
                rx_fifo = perf_jnum(rxj, "dma_fill_pct", -1);
                double ovf = perf_jnum(rxj, "dma_overflows", -1);
                if (rx_fifo >= 0) PERF_FADD("\"rx_fifo_pct\":%.1f", rx_fifo);
                if (ovf >= 0) { rx_ovf = (long long)ovf; PERF_FADD("\"overflows\":%lld", rx_ovf); }
            } else {
                f_have_rx0 = 0;
            }
            if (tc > -900.0) PERF_FADD("\"xadc_temp_c\":%.1f", tc);
            double vint = perf_xadc_volts("in_voltage0_vccint"), vaux = perf_xadc_volts("in_voltage1_vccaux");
            if (vint > 0) PERF_FADD("\"vccint_v\":%.3f", vint);
            if (vaux > 0) PERF_FADD("\"vccaux_v\":%.3f", vaux);
            char uj[160];
            if (perf_util_json(uj, sizeof(uj))) PERF_FADD("\"util\":{%s}", uj);
#undef PERF_FADD
            // One row per PL block: the DVB-T cores and their DMA channels with runtime counters, then any other
            // block that only has a static utilisation share. The RX rows need a fresh RX file.
            char bj[3584];
            size_t bpos = 0;
            int nb = 0;
            PerfBlockUtil bu[PERF_MAX_BLOCKS];
            int nbu = perf_util_blocks(bu, PERF_MAX_BLOCKS);
            if (tx_mbps >= 0) {
                bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, "dvbt_mod", tx_busy, -1, tx_fifo, tx_err, bu, nbu);
                if (tx_hwfec) bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, "tx_fec", -1, tx_mbps, -1, -1, bu, nbu);
                bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, "TX DMA", tx_busy, tx_mbps, -1, tx_err, bu, nbu);
            }
            if (rx_mbps >= 0 || rx_ovf >= 0) {
                double rx_ts = rx_fresh ? perf_jnum(rxj, "ts_mbps", -1) : -1;
                long long rx_bad = rx_fresh ? (long long)perf_jnum(rxj, "bad_pkts", -1) : -1;
                bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, "dvbt_demod", rx_busy, -1, -1, -1, bu, nbu);
                if (rx_hwfec) bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, "rx_fec", -1, rx_ts, -1, rx_bad, bu, nbu);
                bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, "RX DMA", rx_busy, rx_mbps, rx_fifo, rx_ovf, bu, nbu);
            }
            for (int i = 0; i < nbu; ++i)
                if (!bu[i].used) bpos = perf_block_row(bj, bpos, sizeof(bj), nb++ == 0, bu[i].name, -1, -1, -1, -1, bu, nbu);
            if (nb) {
                if (nf) fpos = perf_append(fj, fpos, sizeof(fj), ",");
                fpos = perf_append(fj, fpos, sizeof(fj), "\"blocks\":[%s]", bj);
                nf++;
            }
            if (nf) pos = perf_append(s, pos, PERF_SLOT, ",\"fpga\":{%s}", fj);
        }
        pos = perf_append(s, pos, PERF_SLOT, "}");

        pthread_mutex_lock(&g_perf.lock);
        memcpy(g_perf.hist[g_perf.seq % PERF_HIST], s, pos + 1);
        g_perf.seq++;
        pthread_cond_broadcast(&g_perf.cond);
        pthread_mutex_unlock(&g_perf.lock);

        c0 = c1;
        memcpy(k0, k1, sizeof(k0));
        nc0 = nc1;
        memcpy(if0, if1, sizeof(if0));
        nif0 = nif1;
        t0 = t1;
    }
    (void)nc0;
    free(txj); free(rxj); free(s);
    return NULL;
}

static void perf_start(PerfTxJsonFn tx_json, volatile int* stop_flag) {
    g_perf.tx_json = tx_json;
    g_perf.stop = stop_flag;
    pthread_t tid;
    if (pthread_create(&tid, NULL, perf_thread_fn, NULL) == 0) pthread_detach(tid);
}

// ---- HTTP -----------------------------------------------------------------------------------------
static int perf_send_all(int fd, const char* b, size_t n) {
    while (n > 0) {
        ssize_t w = send(fd, b, n, MSG_NOSIGNAL);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return -1;
        b += w;
        n -= (size_t)w;
    }
    return 0;
}

static int perf_query_int(const char* raw_path, const char* key, int def) {
    const char* q = strchr(raw_path, '?');
    if (!q) return def;
    char pat[32];
    snprintf(pat, sizeof(pat), "%s=", key);
    const char* p = strstr(q, pat);
    return p ? atoi(p + strlen(pat)) : def;
}

// GET /api/perf[?history=N]
static void perf_handle_get(int fd, const char* raw_path) {
    int nh = perf_query_int(raw_path, "history", 0);
    if (nh > PERF_HIST) nh = PERF_HIST;
    size_t cap = (size_t)(nh > 0 ? nh : 1) * PERF_SLOT + 256;
    char* body = (char*)malloc(cap);
    if (!body) return;
    size_t pos = 0;
    pthread_mutex_lock(&g_perf.lock);
    uint64_t seq = g_perf.seq;
    if (seq == 0) {
        pos = perf_append(body, 0, cap, "{\"ok\":false,\"error\":\"warming up\"}");
    } else if (nh <= 0) {
        const char* last = g_perf.hist[(seq - 1) % PERF_HIST];
        pos = perf_append(body, 0, cap, "{\"ok\":true,\"seq\":%llu,%s", (unsigned long long)(seq - 1), last + 1);
    } else {
        uint64_t n = (uint64_t)nh;
        if (n > seq) n = seq;
        pos = perf_append(body, 0, cap, "{\"ok\":true,\"seq\":%llu,\"interval_ms\":1000,\"samples\":[",
                          (unsigned long long)(seq - 1));
        for (uint64_t i = seq - n; i < seq; ++i)
            pos = perf_append(body, pos, cap, "%s%s", i == seq - n ? "" : ",", g_perf.hist[i % PERF_HIST]);
        pos = perf_append(body, pos, cap, "]}");
    }
    pthread_mutex_unlock(&g_perf.lock);
    char hdr[384];
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\n"
                      "X-Content-Type-Options: nosniff\r\nX-Frame-Options: SAMEORIGIN\r\n"
                      "Referrer-Policy: no-referrer\r\nCache-Control: no-store\r\n"
                      "Content-Length: %zu\r\nConnection: close\r\n\r\n", pos);
    struct timeval stv = {2, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
    if (hl > 0 && (size_t)hl < sizeof(hdr) && perf_send_all(fd, hdr, (size_t)hl) == 0) (void)perf_send_all(fd, body, pos);
    free(body);
}

typedef struct { int fd; int history; } PerfSseArg;

static int perf_sse_event(int fd, uint64_t id, const char* json) {
    char head[48];
    int hl = snprintf(head, sizeof(head), "id: %llu\nevent: perf\ndata: ", (unsigned long long)id);
    if (perf_send_all(fd, head, (size_t)hl) != 0) return -1;
    if (perf_send_all(fd, json, strlen(json)) != 0) return -1;
    return perf_send_all(fd, "\n\n", 2);
}

static void* perf_sse_thread(void* arg) {
    PerfSseArg a = *(PerfSseArg*)arg;
    free(arg);
    struct timeval stv = {5, 0};
    setsockopt(a.fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
    const char* hdr =
        "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache, no-transform\r\n"
        "Access-Control-Allow-Origin: *\r\nX-Accel-Buffering: no\r\nConnection: keep-alive\r\n\r\nretry: 2000\n\n";
    char* buf = (char*)malloc(PERF_SLOT);
    int ok = buf && perf_send_all(a.fd, hdr, strlen(hdr)) == 0;
    uint64_t sent = 0;
    if (ok) {
        pthread_mutex_lock(&g_perf.lock);
        uint64_t seq = g_perf.seq;
        uint64_t n = (uint64_t)(a.history < 0 ? 0 : a.history);
        if (n > PERF_HIST) n = PERF_HIST;
        if (n > seq) n = seq;
        sent = seq - n;
        pthread_mutex_unlock(&g_perf.lock);
    }
    double last_tx = perf_now_s();
    while (ok && !(g_perf.stop && *g_perf.stop)) {
        pthread_mutex_lock(&g_perf.lock);
        if (sent >= g_perf.seq) {
            struct timespec dl;
            clock_gettime(CLOCK_REALTIME, &dl);
            dl.tv_sec += 2;
            pthread_cond_timedwait(&g_perf.cond, &g_perf.lock, &dl);
        }
        uint64_t seq = g_perf.seq;
        if (seq > sent + PERF_HIST) sent = seq - PERF_HIST;   // fell behind: skip what was overwritten
        int have = (sent < seq);
        if (have) memcpy(buf, g_perf.hist[sent % PERF_HIST], PERF_SLOT);
        pthread_mutex_unlock(&g_perf.lock);
        if (have) {
            if (perf_sse_event(a.fd, sent, buf) != 0) break;
            sent++;
            last_tx = perf_now_s();
        } else if (perf_now_s() - last_tx > 15.0) {
            if (perf_send_all(a.fd, ": ping\n\n", 8) != 0) break;
            last_tx = perf_now_s();
        }
    }
    free(buf);
    close(a.fd);
    pthread_mutex_lock(&g_perf.lock);
    g_perf.sse_clients--;
    pthread_mutex_unlock(&g_perf.lock);
    return NULL;
}

// GET /api/perf/stream[?history=N] (default N = PERF_HIST). Returns 1 if the fd was handed to the stream thread.
static int perf_handle_stream(int fd, const char* raw_path) {
    pthread_mutex_lock(&g_perf.lock);
    int busy = (g_perf.sse_clients >= PERF_MAX_SSE);
    if (!busy) g_perf.sse_clients++;
    pthread_mutex_unlock(&g_perf.lock);
    if (busy) {
        const char* jb = "{\"ok\":false,\"error\":\"too many perf streams\"}";
        char r[256];
        int rl = snprintf(r, sizeof(r), "HTTP/1.1 503 Service Unavailable\r\nContent-Type: application/json\r\n"
                          "Access-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s", strlen(jb), jb);
        (void)perf_send_all(fd, r, (size_t)rl);
        return 0;
    }
    PerfSseArg* a = (PerfSseArg*)malloc(sizeof(PerfSseArg));
    pthread_t tid;
    if (a) {
        a->fd = fd;
        a->history = perf_query_int(raw_path, "history", PERF_HIST);
        struct timeval tv0 = {0, 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv0, sizeof(tv0));
        if (pthread_create(&tid, NULL, perf_sse_thread, a) == 0) {
            pthread_detach(tid);
            return 1;
        }
        free(a);
    }
    pthread_mutex_lock(&g_perf.lock);
    g_perf.sse_clients--;
    pthread_mutex_unlock(&g_perf.lock);
    return 0;
}

#endif  // DVBT_PERF_H

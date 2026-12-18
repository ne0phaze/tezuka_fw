#ifndef DVBT_AUTH_H
#define DVBT_AUTH_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <sys/syscall.h>
#include <errno.h>

// ============================================================================
// Hardened Multi-User Authentication, RBAC, Device Pairing & Access-Review Engine
// Shared by LibreSDR / PlutoSky R2 dvbt_tx_daemon (:8089) and dvbt_rx_daemon (:8088)
//
// Files:
//   /boot/dvbt/auth.json        (mode 0600) — global enabled, allow_register & pairing flags
//   /boot/dvbt/users.json       (mode 0600) — NDJSON user table (active/pending/disabled + roles)
//   /boot/dvbt/paired.json      (mode 0600) — paired app devices (SHA-256 of permanent 256-bit tokens)
//   /tmp/dvbt_sessions.txt      (mode 0600) — active 256-bit ramfs session tokens
//   /tmp/dvbt_pair_code.txt     (mode 0600) — current one-time 6-digit pairing code (10 min TTL)
//
// Security hardening:
//   - 10,000-iteration salted SHA-256 password hashing (constant-time verify)
//   - Enforced password policy (8..128 chars, upper + lower + digit, no username, rejects common passwords)
//   - Device pairing (companion app compatible): permanent 256-bit tokens stored as SHA-256 hashes only
//   - Per-IP exponential backoff rate limiting (supports CF-Connecting-IP / X-Forwarded-For)
//   - Role-based access control: viewer (RX watch), operator (RX+TX), admin (full + access review)
//   - Instant session/token invalidation when an account is disabled/deleted or a device is unpaired
//   - Multi-Cookie header scanning for HTTP/2 reverse proxies (Cloudflare Tunnel, Nginx, Caddy)
// ============================================================================

#define DVBT_AUTH_MAX_SESSIONS 32
#define DVBT_AUTH_MAX_USERS    48
#define DVBT_AUTH_MAX_PENDING  20
#define DVBT_AUTH_ITERS        10000
#define DVBT_AUTH_RL_SLOTS     32

#define DVBT_ROLE_NONE     0
#define DVBT_ROLE_VIEWER   1
#define DVBT_ROLE_MAIA     2
#define DVBT_ROLE_OPERATOR 3
#define DVBT_ROLE_OP_MAIA  4
#define DVBT_ROLE_ADMIN    5

#define DVBT_AUTH_FN static __attribute__((unused))

static inline const char* dvbt_auth_file_path(void) {
    const char* p = getenv("DVBT_AUTH_FILE");
    return (p && p[0]) ? p : "/boot/dvbt/auth.json";
}

static inline const char* dvbt_users_file_path(void) {
    const char* p = getenv("DVBT_USERS_FILE");
    return (p && p[0]) ? p : "/boot/dvbt/users.json";
}

static inline const char* dvbt_sess_file_path(void) {
    const char* p = getenv("DVBT_SESS_FILE");
    return (p && p[0]) ? p : "/tmp/dvbt_sessions.txt";
}

static inline const char* dvbt_net_lock_file_path(void) {
    const char* p = getenv("DVBT_NET_LOCK_FILE");
    return (p && p[0]) ? p : "/boot/dvbt/net_lock.json";
}

static inline const char* dvbt_access_log_file_path(void) {
    const char* p = getenv("DVBT_ACCESS_LOG_FILE");
    return (p && p[0]) ? p : "/boot/dvbt/access.log";
}

static inline const char* dvbt_ntp_file_path(void) {
    const char* p = getenv("DVBT_NTP_FILE");
    return (p && p[0]) ? p : "/boot/dvbt/ntp.json";
}

// Power-loss-safe atomic file writer (temp file + fsync + atomic rename + dir fsync).
// Refuses to write under /boot/ unless /boot is an actual mounted SD partition (st_dev != /).
DVBT_AUTH_FN int dvbt_boot_sd_mounted(void) {
    struct stat sb_boot, sb_root;
    if (stat("/boot", &sb_boot) != 0 || stat("/", &sb_root) != 0) return 0;
    return (sb_boot.st_dev != sb_root.st_dev) ? 1 : 0;
}

DVBT_AUTH_FN int dvbt_atomic_write_file(const char* path, mode_t mode, const char* data, size_t len) {
    if (!path || !data) return -1;
    if (strncmp(path, "/boot/", 6) == 0 && !dvbt_boot_sd_mounted()) return -1;
    static unsigned tmp_seq = 0;
    unsigned seq = __sync_add_and_fetch(&tmp_seq, 1u);
    char tmp[360];
    int n = snprintf(tmp, sizeof(tmp), "%s.tmp.%ld.%u", path, (long)getpid(), seq);
    if (n <= 0 || (size_t)n >= sizeof(tmp)) return -1;
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, mode);
    if (fd < 0) return -1;
    size_t off = 0;
    while (off < len) {
        ssize_t w = write(fd, data + off, len - off);
        if (w <= 0) {
            close(fd);
            unlink(tmp);
            return -1;
        }
        off += (size_t)w;
    }
    (void)fsync(fd);
    if (close(fd) != 0) {
        unlink(tmp);
        return -1;
    }
    if (rename(tmp, path) != 0) {
        unlink(tmp);
        return -1;
    }
    const char* slash = strrchr(path, '/');
    if (slash && slash > path) {
        char dir[320];
        size_t dlen = (size_t)(slash - path);
        if (dlen < sizeof(dir)) {
            memcpy(dir, path, dlen);
            dir[dlen] = '\0';
            int dfd = open(dir, O_RDONLY);
            if (dfd >= 0) {
                (void)fsync(dfd);
                close(dfd);
            }
        }
    }
    return 0;
}

static inline int dvbt_role_from_str(const char* s) {
    if (!s) return DVBT_ROLE_VIEWER;
    if (strcmp(s, "admin") == 0)         return DVBT_ROLE_ADMIN;
    if (strcmp(s, "operator_maia") == 0) return DVBT_ROLE_OP_MAIA;
    if (strcmp(s, "operator") == 0)      return DVBT_ROLE_OPERATOR;
    if (strcmp(s, "maia") == 0)          return DVBT_ROLE_MAIA;
    if (strcmp(s, "viewer") == 0)        return DVBT_ROLE_VIEWER;
    return DVBT_ROLE_VIEWER;
}

static inline const char* dvbt_role_to_str(int r) {
    if (r >= DVBT_ROLE_ADMIN)    return "admin";
    if (r == DVBT_ROLE_OP_MAIA)  return "operator_maia";
    if (r == DVBT_ROLE_OPERATOR) return "operator";
    if (r == DVBT_ROLE_MAIA)     return "maia";
    if (r >= DVBT_ROLE_VIEWER)   return "viewer";
    return "none";
}

static inline int dvbt_role_can_tx(int r) {
    return (r >= DVBT_ROLE_OPERATOR);
}

static inline int dvbt_role_can_maia(int r) {
    return (r == DVBT_ROLE_MAIA || r == DVBT_ROLE_OP_MAIA || r >= DVBT_ROLE_ADMIN);
}

static inline int dvbt_role_is_admin(int r) {
    return (r >= DVBT_ROLE_ADMIN);
}

// ---- Minimal FIPS 180-4 SHA-256 -------------------------------------------
static inline uint32_t dvbt_rotr32(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

DVBT_AUTH_FN void dvbt_sha256(const uint8_t* msg, size_t len, uint8_t out[32]) {
    static const uint32_t K[64] = {
        0x428a2f98U,0x71374491U,0xb5c0fbcfU,0xe9b5dba5U,0x3956c25bU,0x59f111f1U,0x923f82a4U,0xab1c5ed5U,
        0xd807aa98U,0x12835b01U,0x243185beU,0x550c7dc3U,0x72be5d74U,0x80deb1feU,0x9bdc06a7U,0xc19bf174U,
        0xe49b69c1U,0xefbe4786U,0x0fc19dc6U,0x240ca1ccU,0x2de92c6fU,0x4a7484aaU,0x5cb0a9dcU,0x76f988daU,
        0x983e5152U,0xa831c66dU,0xb00327c8U,0xbf597fc7U,0xc6e00bf3U,0xd5a79147U,0x06ca6351U,0x14292967U,
        0x27b70a85U,0x2e1b2138U,0x4d2c6dfcU,0x53380d13U,0x650a7354U,0x766a0abbU,0x81c2c92eU,0x92722c85U,
        0xa2bfe8a1U,0xa81a664bU,0xc24b8b70U,0xc76c51a3U,0xd192e819U,0xd6990624U,0xf40e3585U,0x106aa070U,
        0x19a4c116U,0x1e376c08U,0x2748774cU,0x34b0bcb5U,0x391c0cb3U,0x4ed8aa4aU,0x5b9cca4fU,0x682e6ff3U,
        0x748f82eeU,0x78a5636fU,0x84c87814U,0x8cc70208U,0x90befffaU,0xa4506cebU,0xbef9a3f7U,0xc67178f2U
    };
    uint32_t h[8] = {
        0x6a09e667U,0xbb67ae85U,0x3c6ef372U,0xa54ff53aU,
        0x510e527fU,0x9b05688cU,0x1f83d9abU,0x5be0cd19U
    };
    size_t padded = ((len + 9 + 63) / 64) * 64;
    uint8_t stack_buf[256];
    uint8_t* buf = (padded <= sizeof(stack_buf)) ? stack_buf : (uint8_t*)malloc(padded);
    if (!buf) return;
    memset(buf, 0, padded);
    if (len > 0) memcpy(buf, msg, len);
    buf[len] = 0x80;
    uint64_t bit_len = (uint64_t)len * 8ULL;
    for (int i = 0; i < 8; ++i) buf[padded - 1 - i] = (uint8_t)((bit_len >> (i * 8)) & 0xFFU);

    for (size_t off = 0; off < padded; off += 64) {
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = ((uint32_t)buf[off + 4*i] << 24) | ((uint32_t)buf[off + 4*i + 1] << 16) |
                   ((uint32_t)buf[off + 4*i + 2] << 8) | (uint32_t)buf[off + 4*i + 3];
        }
        for (int i = 16; i < 64; ++i) {
            uint32_t s0 = dvbt_rotr32(w[i-15], 7) ^ dvbt_rotr32(w[i-15], 18) ^ (w[i-15] >> 3);
            uint32_t s1 = dvbt_rotr32(w[i-2], 17) ^ dvbt_rotr32(w[i-2], 19) ^ (w[i-2] >> 10);
            w[i] = w[i-16] + s0 + w[i-7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t S1 = dvbt_rotr32(e, 6) ^ dvbt_rotr32(e, 11) ^ dvbt_rotr32(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = hh + S1 + ch + K[i] + w[i];
            uint32_t S0 = dvbt_rotr32(a, 2) ^ dvbt_rotr32(a, 13) ^ dvbt_rotr32(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    if (buf != stack_buf) free(buf);
    for (int i = 0; i < 8; ++i) {
        out[4*i]     = (uint8_t)(h[i] >> 24);
        out[4*i + 1] = (uint8_t)(h[i] >> 16);
        out[4*i + 2] = (uint8_t)(h[i] >> 8);
        out[4*i + 3] = (uint8_t)(h[i] & 0xFFU);
    }
}

DVBT_AUTH_FN void dvbt_bytes_to_hex(const uint8_t* in, size_t n, char* out) {
    static const char hx[] = "0123456789abcdef";
    for (size_t i = 0; i < n; ++i) {
        out[2*i]     = hx[(in[i] >> 4) & 0xFU];
        out[2*i + 1] = hx[in[i] & 0xFU];
    }
    out[2*n] = '\0';
}

static int dvbt_ct_eq(const char* a, const char* b) {
    size_t la = strlen(a), lb = strlen(b);
    if (la != lb) return 0;
    unsigned char diff = 0;
    for (size_t i = 0; i < la; ++i) diff |= (unsigned char)(a[i] ^ b[i]);
    return diff == 0;
}

DVBT_AUTH_FN int dvbt_rand_hex(size_t nbytes, char* out_hex) {
    uint8_t buf[64];
    if (nbytes > 32) nbytes = 32;
    int fd = open("/dev/urandom", O_RDONLY);
    size_t got = 0;
    if (fd >= 0) {
        while (got < nbytes) {
            size_t want = nbytes - got;
            if (want > 32) want = 32;
            ssize_t r = read(fd, buf + got, want);
            if (r <= 0) break;
            got += (size_t)r;
        }
        close(fd);
    }
#ifdef SYS_getrandom
    while (got < nbytes) {
        long r = syscall(SYS_getrandom, buf + got, nbytes - got, 0);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) break;
        got += (size_t)r;
    }
#endif
    if (got < nbytes) {
        out_hex[0] = '\0';
        return -1;
    }
    dvbt_bytes_to_hex(buf, nbytes, out_hex);
    return 0;
}

DVBT_AUTH_FN void dvbt_auth_hash_pw(const char* salt_hex, const char* pw, char out_hex[65]) {
    size_t slen = strlen(salt_hex), plen = strlen(pw);
    uint8_t init_buf[256];
    size_t ilen = 0;
    if (slen > 64) slen = 64;
    if (plen > 180) plen = 180;
    memcpy(init_buf, salt_hex, slen); ilen += slen;
    init_buf[ilen++] = ':';
    memcpy(init_buf + ilen, pw, plen); ilen += plen;

    uint8_t digest[32];
    dvbt_sha256(init_buf, ilen, digest);

    uint8_t step[96];
    for (int i = 0; i < DVBT_AUTH_ITERS; ++i) {
        memcpy(step, digest, 32);
        memcpy(step + 32, salt_hex, slen);
        dvbt_sha256(step, 32 + slen, digest);
    }
    dvbt_bytes_to_hex(digest, 32, out_hex);
}

// ---- Password Policy Enforcement -------------------------------------------
DVBT_AUTH_FN int dvbt_auth_validate_password(const char* username, const char* pw, char* err_out, size_t err_sz) {
    size_t len = pw ? strlen(pw) : 0;
    if (len < 8 || len > 128) {
        snprintf(err_out, err_sz, "Password must be 8-128 characters long");
        return 0;
    }
    int has_up = 0, has_lo = 0, has_dig = 0;
    for (size_t i = 0; i < len; ++i) {
        unsigned char c = (unsigned char)pw[i];
        if (c < 0x20 || c > 0x7E) {
            snprintf(err_out, err_sz, "Password must use printable ASCII characters");
            return 0;
        }
        if (c >= 'A' && c <= 'Z') has_up = 1;
        else if (c >= 'a' && c <= 'z') has_lo = 1;
        else if (c >= '0' && c <= '9') has_dig = 1;
    }
    if (!has_up || !has_lo || !has_dig) {
        snprintf(err_out, err_sz, "Password must include uppercase, lowercase, and a number");
        return 0;
    }
    // Lowercase copy for username & common-password checks
    char low[132];
    for (size_t i = 0; i < len && i < sizeof(low) - 1; ++i) low[i] = (char)tolower((unsigned char)pw[i]);
    low[len < sizeof(low) ? len : sizeof(low) - 1] = '\0';

    if (username && strlen(username) >= 3) {
        char ulow[36];
        size_t ul = strlen(username);
        if (ul >= sizeof(ulow)) ul = sizeof(ulow) - 1;
        for (size_t i = 0; i < ul; ++i) ulow[i] = (char)tolower((unsigned char)username[i]);
        ulow[ul] = '\0';
        if (strstr(low, ulow) != NULL) {
            snprintf(err_out, err_sz, "Password cannot contain your username");
            return 0;
        }
    }
    static const char* weak[] = {
        "password", "password1", "password123", "12345678", "123456789", "qwerty123",
        "admin123", "admin1234", "welcome1", "welcome123", "changeme1", "letmein1",
        "libresdr1", "tezuka123", "tezuka123", "abc12345", "iloveyou1", NULL
    };
    for (int i = 0; weak[i]; ++i) {
        if (strcmp(low, weak[i]) == 0) {
            snprintf(err_out, err_sz, "Password is too common — choose a stronger password");
            return 0;
        }
    }
    return 1;
}

// ---- JSON Parsing (with proper \" / \\ unescaping for complex passwords) ---
static int dvbt_auth_jstr(const char* b, const char* k, char* out, size_t sz) {
    if (!b || !k || !out || sz == 0) return -1;
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '"') return -1;
    p++;
    size_t j = 0;
    while (*p && *p != '"') {
        if (*p == '\\' && p[1]) {
            p++;
            char c = *p;
            if (c == 'n') c = '\n';
            else if (c == 'r') c = '\r';
            else if (c == 't') c = '\t';
            if (j + 1 < sz) out[j++] = c;
            p++;
        } else {
            if (j + 1 < sz) out[j++] = *p;
            p++;
        }
    }
    if (*p != '"') return -1;
    out[j] = '\0';
    return 0;
}

static int dvbt_auth_jbool(const char* b, const char* k, int* out) {
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    while (*p == ':' || *p == ' ' || *p == '\t') p++;
    if (strncmp(p, "true", 4) == 0 || *p == '1') { *out = 1; return 0; }
    if (strncmp(p, "false", 5) == 0 || *p == '0') { *out = 0; return 0; }
    return -1;
}

static int dvbt_auth_jll(const char* b, const char* k, long long* out) {
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    *out = strtoll(p + 1, NULL, 10);
    return 0;
}

DVBT_AUTH_FN void dvbt_auth_sanitize_user(const char* in, char* out, size_t sz) {
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j + 1 < sz && j < 24; ++i) {
        unsigned char c = (unsigned char)in[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.') {
            out[j++] = (char)c;
        }
    }
    out[j] = '\0';
}

DVBT_AUTH_FN void dvbt_auth_sanitize_text(const char* in, char* out, size_t sz) {
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j + 1 < sz; ++i) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 0x20 && c <= 0x7E && c != '"' && c != '\\' && c != '<' && c != '>' && c != '\n' && c != '\r') {
            out[j++] = (char)c;
        }
    }
    while (j > 0 && out[j - 1] == ' ') j--;
    out[j] = '\0';
}

// ---- Global Auth Config & Multi-User Store ---------------------------------
typedef struct {
    int  enabled;
    int  allow_register;
    int  pairing;      // 1 = app/device pairing enabled (default ON, compatible with companion app)
    char username[32]; // legacy primary admin username (v1.1 compat)
    char salt[40];     // legacy primary admin salt
    char hash[68];     // legacy primary admin hash
} DvbtAuthConfig;

typedef struct {
    char      username[32];
    char      callsign[24];
    char      pending_callsign[24];
    char      role[16];     // "admin", "operator", "viewer"
    char      status[16];   // "active", "pending", "disabled"
    char      salt[40];
    char      hash[68];
    char      note[96];
    long long created;
} DvbtUser;

DVBT_AUTH_FN int dvbt_auth_validate_callsign(const char* raw, char* clean, size_t clean_sz) {
    if (!raw || !clean || clean_sz < 4) return 0;
    size_t j = 0;
    int has_alpha = 0, has_digit = 0;
    for (size_t i = 0; raw[i]; ++i) {
        unsigned char c = (unsigned char)raw[i];
        if (c == ' ') continue;
        if (c >= 'a' && c <= 'z') c = (unsigned char)(c - 'a' + 'A');
        if (c >= 'A' && c <= 'Z') has_alpha = 1;
        else if (c >= '0' && c <= '9') has_digit = 1;
        else if (c != '-') return 0;
        if (j + 1 >= clean_sz || j >= 12) return 0;
        clean[j++] = (char)c;
    }
    clean[j] = '\0';
    return (j >= 3 && j <= 12 && has_alpha && has_digit) ? 1 : 0;
}

static void dvbt_auth_load(DvbtAuthConfig* cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->allow_register = 1;
    cfg->pairing = 1;
    snprintf(cfg->username, sizeof(cfg->username), "admin");
    FILE* f = fopen(dvbt_auth_file_path(), "r");
    if (!f) return;
    char buf[512] = {0};
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';
    int en = 0, reg = 1, pr = 1;
    if (dvbt_auth_jbool(buf, "enabled", &en) == 0) cfg->enabled = en ? 1 : 0;
    if (dvbt_auth_jbool(buf, "allow_register", &reg) == 0) cfg->allow_register = reg ? 1 : 0;
    if (dvbt_auth_jbool(buf, "pairing", &pr) == 0) cfg->pairing = pr ? 1 : 0;
    (void)dvbt_auth_jstr(buf, "username", cfg->username, sizeof(cfg->username));
    (void)dvbt_auth_jstr(buf, "salt", cfg->salt, sizeof(cfg->salt));
    (void)dvbt_auth_jstr(buf, "hash", cfg->hash, sizeof(cfg->hash));
}

DVBT_AUTH_FN int dvbt_auth_save(const DvbtAuthConfig* cfg) {
    char buf[512];
    int n = snprintf(buf, sizeof(buf),
                     "{\"enabled\":%s,\"allow_register\":%s,\"pairing\":%s,\"username\":\"%s\",\"salt\":\"%s\",\"hash\":\"%s\"}\n",
                     cfg->enabled ? "true" : "false",
                     cfg->allow_register ? "true" : "false",
                     cfg->pairing ? "true" : "false",
                     cfg->username, cfg->salt, cfg->hash);
    if (n <= 0 || (size_t)n >= sizeof(buf)) return -1;
    return dvbt_atomic_write_file(dvbt_auth_file_path(), 0600, buf, (size_t)n);
}

static int dvbt_users_save(const DvbtUser* users, int count) {
    size_t cap = (size_t)(count > 0 ? count : 1) * 512U + 64U;
    char* buf = (char*)malloc(cap);
    if (!buf) return -1;
    size_t pos = 0;
    for (int i = 0; i < count; ++i) {
        int n = snprintf(buf + pos, cap - pos,
                         "{\"username\":\"%s\",\"callsign\":\"%s\",\"pending_callsign\":\"%s\",\"role\":\"%s\",\"status\":\"%s\","
                         "\"salt\":\"%s\",\"hash\":\"%s\",\"note\":\"%s\",\"created\":%lld}\n",
                         users[i].username, users[i].callsign, users[i].pending_callsign, users[i].role, users[i].status,
                         users[i].salt, users[i].hash, users[i].note, users[i].created);
        if (n <= 0 || pos + (size_t)n >= cap) {
            free(buf);
            return -1;
        }
        pos += (size_t)n;
    }
    int rc = dvbt_atomic_write_file(dvbt_users_file_path(), 0600, buf, pos);
    free(buf);
    return rc;
}

static int dvbt_users_load(DvbtUser users[DVBT_AUTH_MAX_USERS]) {
    int cnt = 0;
    FILE* f = fopen(dvbt_users_file_path(), "r");
    if (f) {
        char line[512];
        while (fgets(line, sizeof(line), f) && cnt < DVBT_AUTH_MAX_USERS) {
            DvbtUser u;
            memset(&u, 0, sizeof(u));
            if (dvbt_auth_jstr(line, "username", u.username, sizeof(u.username)) == 0 && u.username[0]) {
                (void)dvbt_auth_jstr(line, "callsign", u.callsign, sizeof(u.callsign));
                (void)dvbt_auth_jstr(line, "pending_callsign", u.pending_callsign, sizeof(u.pending_callsign));
                if (dvbt_auth_jstr(line, "role", u.role, sizeof(u.role)) != 0) snprintf(u.role, sizeof(u.role), "viewer");
                if (dvbt_auth_jstr(line, "status", u.status, sizeof(u.status)) != 0) snprintf(u.status, sizeof(u.status), "pending");
                (void)dvbt_auth_jstr(line, "salt", u.salt, sizeof(u.salt));
                (void)dvbt_auth_jstr(line, "hash", u.hash, sizeof(u.hash));
                (void)dvbt_auth_jstr(line, "note", u.note, sizeof(u.note));
                (void)dvbt_auth_jll(line, "created", &u.created);
                users[cnt++] = u;
            }
        }
        fclose(f);
        return cnt;
    }
    // Seamless v1.1 -> v1.2 auto-migration: seed primary admin from auth.json if present
    DvbtAuthConfig ac;
    dvbt_auth_load(&ac);
    if (ac.username[0] && strlen(ac.salt) >= 8 && strlen(ac.hash) == 64) {
        DvbtUser u;
        memset(&u, 0, sizeof(u));
        snprintf(u.username, sizeof(u.username), "%s", ac.username);
        snprintf(u.role, sizeof(u.role), "admin");
        snprintf(u.status, sizeof(u.status), "active");
        snprintf(u.salt, sizeof(u.salt), "%s", ac.salt);
        snprintf(u.hash, sizeof(u.hash), "%s", ac.hash);
        snprintf(u.note, sizeof(u.note), "Primary administrator");
        u.created = (long long)time(NULL);
        users[0] = u;
        (void)dvbt_users_save(users, 1);
        return 1;
    }
    return 0;
}

static int dvbt_users_find(const DvbtUser* users, int cnt, const char* username) {
    for (int i = 0; i < cnt; ++i) {
        if (strcasecmp(users[i].username, username) == 0) return i;
    }
    return -1;
}

DVBT_AUTH_FN int dvbt_users_count_pending(void) {
    DvbtUser users[DVBT_AUTH_MAX_USERS];
    int cnt = dvbt_users_load(users);
    int p = 0;
    for (int i = 0; i < cnt; ++i) {
        if (strcmp(users[i].status, "pending") == 0) p++;
        else if (users[i].pending_callsign[0] != '\0') p++;
    }
    return p;
}

DVBT_AUTH_FN int dvbt_users_get_callsign(const char* username, char* out_cs, size_t cs_sz,
                                         char* out_pend, size_t pend_sz) {
    if (out_cs && cs_sz > 0) out_cs[0] = '\0';
    if (out_pend && pend_sz > 0) out_pend[0] = '\0';
    if (!username || !username[0]) return 0;
    DvbtUser users[DVBT_AUTH_MAX_USERS];
    int cnt = dvbt_users_load(users);
    int idx = dvbt_users_find(users, cnt, username);
    if (idx < 0) return 0;
    if (out_cs && cs_sz > 0) snprintf(out_cs, cs_sz, "%s", users[idx].callsign);
    if (out_pend && pend_sz > 0) snprintf(out_pend, pend_sz, "%s", users[idx].pending_callsign);
    return users[idx].callsign[0] ? 1 : 0;
}

// ---- Session Management (ramfs) --------------------------------------------
static int dvbt_auth_is_hex64(const char* s) {
    if (!s || strlen(s) != 64) return 0;
    for (int i = 0; i < 64; ++i) {
        char c = s[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return 0;
    }
    return 1;
}

DVBT_AUTH_FN void dvbt_auth_sessions_clear(void) {
    (void)unlink(dvbt_sess_file_path());
}

typedef struct { char tok[65]; long long exp; char user[32]; char role[16]; } DvbtSessRow;

static int dvbt_sess_lock_acquire(void) {
    char lpath[320];
    int n = snprintf(lpath, sizeof(lpath), "%s.lock", dvbt_sess_file_path());
    if (n <= 0 || (size_t)n >= sizeof(lpath)) return -1;
    int fd = open(lpath, O_RDWR | O_CREAT, 0600);
    if (fd >= 0) (void)flock(fd, LOCK_EX);
    return fd;
}

static void dvbt_sess_lock_release(int lfd) {
    if (lfd >= 0) {
        (void)flock(lfd, LOCK_UN);
        close(lfd);
    }
}

static int dvbt_sess_write_rows(const DvbtSessRow* rows, int cnt) {
    char buf[DVBT_AUTH_MAX_SESSIONS * 160 + 64];
    size_t pos = 0;
    for (int i = 0; i < cnt; ++i) {
        int n = snprintf(buf + pos, sizeof(buf) - pos, "%s %lld %s %s\n",
                         rows[i].tok, rows[i].exp, rows[i].user, rows[i].role);
        if (n < 0 || pos + (size_t)n >= sizeof(buf)) break;
        pos += (size_t)n;
    }
    return dvbt_atomic_write_file(dvbt_sess_file_path(), 0600, buf, pos);
}

DVBT_AUTH_FN int dvbt_auth_session_create(const char* username, const char* role, long ttl_sec, char out_tok[65]) {
    if (dvbt_rand_hex(32, out_tok) != 0) return -1;
    time_t now = time(NULL);
    time_t exp = now + (ttl_sec > 60 ? ttl_sec : 43200);

    int lfd = dvbt_sess_lock_acquire();
    DvbtSessRow rows[DVBT_AUTH_MAX_SESSIONS];
    int cnt = 0;

    FILE* fr = fopen(dvbt_sess_file_path(), "r");
    if (fr) {
        char line[192];
        while (fgets(line, sizeof(line), fr)) {
            char t[65] = {0}, u[32] = {0}, rl[16] = "admin";
            long long e = 0;
            int nf = sscanf(line, "%64s %lld %31s %15s", t, &e, u, rl);
            if (nf >= 3 && dvbt_auth_is_hex64(t) && e > (long long)now) {
                if (cnt < DVBT_AUTH_MAX_SESSIONS) {
                    memcpy(rows[cnt].tok, t, 65);
                    rows[cnt].exp = e;
                    memcpy(rows[cnt].user, u, 32);
                    snprintf(rows[cnt].role, sizeof(rows[cnt].role), "%s", rl);
                    cnt++;
                }
            }
        }
        fclose(fr);
    }
    if (cnt >= DVBT_AUTH_MAX_SESSIONS) {
        memmove(&rows[0], &rows[1], (size_t)(DVBT_AUTH_MAX_SESSIONS - 1) * sizeof(DvbtSessRow));
        cnt = DVBT_AUTH_MAX_SESSIONS - 1;
    }
    memcpy(rows[cnt].tok, out_tok, 65);
    rows[cnt].exp = (long long)exp;
    snprintf(rows[cnt].user, sizeof(rows[cnt].user), "%.31s", username);
    snprintf(rows[cnt].role, sizeof(rows[cnt].role), "%.15s", role && role[0] ? role : "viewer");
    cnt++;

    int rc = dvbt_sess_write_rows(rows, cnt);
    dvbt_sess_lock_release(lfd);
    return rc;
}

DVBT_AUTH_FN void dvbt_auth_session_revoke(const char* tok) {
    if (!dvbt_auth_is_hex64(tok)) return;
    time_t now = time(NULL);
    int lfd = dvbt_sess_lock_acquire();
    DvbtSessRow rows[DVBT_AUTH_MAX_SESSIONS];
    int cnt = 0;
    FILE* fr = fopen(dvbt_sess_file_path(), "r");
    if (!fr) { dvbt_sess_lock_release(lfd); return; }
    char line[192];
    while (fgets(line, sizeof(line), fr)) {
        char t[65] = {0}, u[32] = {0}, rl[16] = "admin";
        long long e = 0;
        if (sscanf(line, "%64s %lld %31s %15s", t, &e, u, rl) >= 3 && dvbt_auth_is_hex64(t) && e > (long long)now) {
            if (!dvbt_ct_eq(t, tok) && cnt < DVBT_AUTH_MAX_SESSIONS) {
                memcpy(rows[cnt].tok, t, 65);
                rows[cnt].exp = e;
                memcpy(rows[cnt].user, u, 32);
                snprintf(rows[cnt].role, sizeof(rows[cnt].role), "%s", rl);
                cnt++;
            }
        }
    }
    fclose(fr);
    (void)dvbt_sess_write_rows(rows, cnt);
    dvbt_sess_lock_release(lfd);
}

DVBT_AUTH_FN void dvbt_auth_session_revoke_user(const char* username) {
    if (!username || !username[0]) return;
    time_t now = time(NULL);
    int lfd = dvbt_sess_lock_acquire();
    DvbtSessRow rows[DVBT_AUTH_MAX_SESSIONS];
    int cnt = 0;
    FILE* fr = fopen(dvbt_sess_file_path(), "r");
    if (!fr) { dvbt_sess_lock_release(lfd); return; }
    char line[192];
    while (fgets(line, sizeof(line), fr)) {
        char t[65] = {0}, u[32] = {0}, rl[16] = "admin";
        long long e = 0;
        if (sscanf(line, "%64s %lld %31s %15s", t, &e, u, rl) >= 3 && dvbt_auth_is_hex64(t) && e > (long long)now) {
            if (strcasecmp(u, username) != 0 && cnt < DVBT_AUTH_MAX_SESSIONS) {
                memcpy(rows[cnt].tok, t, 65);
                rows[cnt].exp = e;
                memcpy(rows[cnt].user, u, 32);
                snprintf(rows[cnt].role, sizeof(rows[cnt].role), "%s", rl);
                cnt++;
            }
        }
    }
    fclose(fr);
    (void)dvbt_sess_write_rows(rows, cnt);
    dvbt_sess_lock_release(lfd);
}

DVBT_AUTH_FN void dvbt_auth_sessions_shift_from_epoch(long long delta_sec) {
    if (delta_sec <= 86400LL) return;
    int lfd = dvbt_sess_lock_acquire();
    DvbtSessRow rows[DVBT_AUTH_MAX_SESSIONS];
    int cnt = 0;
    FILE* fr = fopen(dvbt_sess_file_path(), "r");
    if (!fr) { dvbt_sess_lock_release(lfd); return; }
    char line[192];
    while (fgets(line, sizeof(line), fr) && cnt < DVBT_AUTH_MAX_SESSIONS) {
        char t[65] = {0}, u[32] = {0}, rl[16] = "admin";
        long long e = 0;
        if (sscanf(line, "%64s %lld %31s %15s", t, &e, u, rl) >= 3 && dvbt_auth_is_hex64(t)) {
            if (e < 1000000000LL) e += delta_sec;
            memcpy(rows[cnt].tok, t, 65);
            rows[cnt].exp = e;
            memcpy(rows[cnt].user, u, 32);
            snprintf(rows[cnt].role, sizeof(rows[cnt].role), "%s", rl);
            cnt++;
        }
    }
    fclose(fr);
    (void)dvbt_sess_write_rows(rows, cnt);
    dvbt_sess_lock_release(lfd);
}

static int dvbt_auth_session_valid(const char* tok, char* out_user, size_t user_sz, int* out_role) {
    if (!dvbt_auth_is_hex64(tok)) return 0;
    FILE* f = fopen(dvbt_sess_file_path(), "r");
    if (!f) return 0;
    time_t now = time(NULL);
    char line[192];
    int ok = 0;
    char found_u[32] = {0};
    int found_role = DVBT_ROLE_VIEWER;
    while (fgets(line, sizeof(line), f)) {
        char t[65] = {0}, u[32] = {0}, rl[16] = "admin";
        long long e = 0;
        if (sscanf(line, "%64s %lld %31s %15s", t, &e, u, rl) >= 3 && e > (long long)now && dvbt_ct_eq(t, tok)) {
            snprintf(found_u, sizeof(found_u), "%s", u);
            found_role = dvbt_role_from_str(rl);
            ok = 1;
            break;
        }
    }
    fclose(f);
    if (!ok) return 0;

    // Cross-check live user store so disabled/deleted/demoted accounts take effect IMMEDIATELY
    DvbtUser users[DVBT_AUTH_MAX_USERS];
    int ucnt = dvbt_users_load(users);
    if (ucnt > 0) {
        int idx = dvbt_users_find(users, ucnt, found_u);
        if (idx < 0 || strcmp(users[idx].status, "active") != 0) return 0;
        found_role = dvbt_role_from_str(users[idx].role);
    }
    if (out_user && user_sz > 0) snprintf(out_user, user_sz, "%s", found_u);
    if (out_role) *out_role = found_role;
    return 1;
}

static int dvbt_auth_extract_token(const char* req, const char* raw_path, char out_tok[65]) {
    out_tok[0] = '\0';
    const char* hdr_end = strstr(req, "\r\n\r\n");
    // 1. Authorization: Bearer <64-hex>
    const char* a = strcasestr(req, "\r\nAuthorization:");
    if (a && (!hdr_end || a < hdr_end)) {
        a += 16;
        while (*a == ' ' || *a == '\t') a++;
        if (strncasecmp(a, "Bearer ", 7) == 0) {
            a += 7;
            while (*a == ' ') a++;
            size_t i = 0;
            while (i < 64 && a[i] && a[i] != '\r' && a[i] != '\n' && a[i] != ' ') {
                out_tok[i] = a[i]; i++;
            }
            out_tok[i] = '\0';
            if (dvbt_auth_is_hex64(out_tok)) return 1;
            out_tok[0] = '\0';
        }
    }
    // 2. Cookie: ... dvbt_auth=<64-hex> (scans ALL Cookie headers for HTTP/2 reverse proxies)
    const char* scan = req;
    while (scan && (!hdr_end || scan < hdr_end)) {
        const char* ck = strcasestr(scan, "\r\nCookie:");
        if (!ck || (hdr_end && ck >= hdr_end)) break;
        const char* line_end = strstr(ck + 2, "\r\n");
        const char* p = strstr(ck, "dvbt_auth=");
        if (p && (!line_end || p < line_end)) {
            p += 10;
            size_t i = 0;
            while (i < 64 && p[i] && p[i] != ';' && p[i] != '\r' && p[i] != '\n' && p[i] != ' ') {
                out_tok[i] = p[i]; i++;
            }
            out_tok[i] = '\0';
            if (dvbt_auth_is_hex64(out_tok)) return 1;
            out_tok[0] = '\0';
        }
        scan = line_end ? line_end : NULL;
    }
    // 3. Query string: ?token=<64-hex> or &token=<64-hex>
    if (raw_path) {
        const char* q = strchr(raw_path, '?');
        if (q) {
            const char* p = strstr(q, "token=");
            if (p && (p == q + 1 || *(p - 1) == '&')) {
                p += 6;
                size_t i = 0;
                while (i < 64 && p[i] && p[i] != '&' && p[i] != ' ' && p[i] != '\r' && p[i] != '\n') {
                    out_tok[i] = p[i]; i++;
                }
                out_tok[i] = '\0';
                if (dvbt_auth_is_hex64(out_tok)) return 1;
                out_tok[0] = '\0';
            }
        }
    }
    return 0;
}

DVBT_AUTH_FN int dvbt_req_is_https(const char* req) {
    const char* hdr_end = strstr(req, "\r\n\r\n");
    const char* h = strcasestr(req, "\r\nX-Forwarded-Proto:");
    if (h && (!hdr_end || h < hdr_end)) {
        h += 20;
        while (*h == ' ' || *h == '\t') h++;
        if (strncasecmp(h, "https", 5) == 0) return 1;
    }
    const char* cf = strcasestr(req, "\r\nCF-Visitor:");
    if (cf && (!hdr_end || cf < hdr_end) && strstr(cf, "https") && (!hdr_end || strstr(cf, "https") < hdr_end)) {
        return 1;
    }
    return 0;
}

DVBT_AUTH_FN int dvbt_req_is_cloudflare(const char* req) {
    if (!req) return 0;
    const char* hdr_end = strstr(req, "\r\n\r\n");
    const char* a = strcasestr(req, "\r\nCF-Connecting-IP:");
    if (a && (!hdr_end || a < hdr_end)) return 1;
    const char* b = strcasestr(req, "\r\nCF-Ray:");
    if (b && (!hdr_end || b < hdr_end)) return 1;
    const char* c = strcasestr(req, "\r\nCF-Visitor:");
    if (c && (!hdr_end || c < hdr_end)) return 1;
    return 0;
}

// Returns 1 if IPv4/IPv6 string is loopback, RFC1918 LAN, link-local, or CGNAT/Tailscale (100.64.0.0/10).
DVBT_AUTH_FN int dvbt_ip_is_private(const char* ip) {
    if (!ip || !ip[0]) return 0;
    if (strncasecmp(ip, "::ffff:", 7) == 0) ip += 7;
    if (strcmp(ip, "::1") == 0) return 1;
    if (strchr(ip, ':') != NULL) {
        if ((ip[0] == 'f' || ip[0] == 'F') &&
            (ip[1] == 'c' || ip[1] == 'C' || ip[1] == 'd' || ip[1] == 'D')) return 1;
        if ((ip[0] == 'f' || ip[0] == 'F') && (ip[1] == 'e' || ip[1] == 'E') &&
            (ip[2] == '8' || ip[2] == '9' || ip[2] == 'a' || ip[2] == 'A' || ip[2] == 'b' || ip[2] == 'B')) return 1;
        return 0;
    }
    unsigned a = 0, b = 0, c = 0, d = 0;
    char extra = 0;
    if (sscanf(ip, "%u.%u.%u.%u%c", &a, &b, &c, &d, &extra) != 4) return 0;
    if (a > 255 || b > 255 || c > 255 || d > 255) return 0;
    if (a == 127) return 1;                         // 127.0.0.0/8 loopback
    if (a == 10) return 1;                          // 10.0.0.0/8 RFC1918
    if (a == 192 && b == 168) return 1;             // 192.168.0.0/16 RFC1918
    if (a == 172 && b >= 16 && b <= 31) return 1;   // 172.16.0.0/12 RFC1918
    if (a == 169 && b == 254) return 1;             // 169.254.0.0/16 link-local
    if (a == 100 && b >= 64 && b <= 127) return 1;  // 100.64.0.0/10 CGNAT / Tailscale
    return 0;
}

DVBT_AUTH_FN int dvbt_req_is_proxied(const char* req) {
    if (!req) return 0;
    if (dvbt_req_is_cloudflare(req)) return 1;
    const char* hdr_end = strstr(req, "\r\n\r\n");
    const char* xff = strcasestr(req, "\r\nX-Forwarded-For:");
    if (xff && (!hdr_end || xff < hdr_end)) return 1;
    const char* fwd = strcasestr(req, "\r\nForwarded:");
    if (fwd && (!hdr_end || fwd < hdr_end)) return 1;
    const char* xfh = strcasestr(req, "\r\nX-Forwarded-Host:");
    if (xfh && (!hdr_end || xfh < hdr_end)) return 1;
    return 0;
}

DVBT_AUTH_FN int dvbt_req_is_remote(const char* req, const char* peer_ip) {
    if (dvbt_req_is_proxied(req)) return 1;
    if (peer_ip && peer_ip[0] && !dvbt_ip_is_private(peer_ip)) return 1;
    return 0;
}

// ---- Device Pairing (TEZUKA Mobile / Desktop App Compatible) ---------------
// A client (such as the companion app on iOS/Android/Windows/Linux) pairs once and
// keeps a permanent 256-bit token. The board stores only SHA-256(token) in
// /boot/dvbt/paired.json (mode 0600). Paired devices hold DVBT_ROLE_ADMIN.
// On an open LAN board with 0 paired devices, the first device pairs without a
// code; subsequent devices — and ALL devices when password protection is enabled
// or connecting remotely — require the one-time 6-digit code shown on /pair or
// in the Operator -> Access Control dashboard.
#define DVBT_PAIR_MAX      16
#define DVBT_PAIR_CODE_TTL 600

typedef struct {
    char      id[12];
    char      name[40];
    char      hash[68];
    long long created;
} DvbtPairDev;

static inline const char* dvbt_pair_file_path(void) {
    const char* p = getenv("DVBT_PAIR_FILE");
    if (p && p[0]) return p;
    return dvbt_boot_sd_mounted() ? "/boot/dvbt/paired.json" : "/tmp/dvbt_paired.json";
}

static inline const char* dvbt_pair_code_file_path(void) {
    const char* p = getenv("DVBT_PAIR_CODE_FILE");
    return (p && p[0]) ? p : "/tmp/dvbt_pair_code.txt";
}

static int dvbt_pair_lock_acquire(const char* target_path) {
    if (!target_path || !target_path[0]) return -1;
    if (strncmp(target_path, "/boot/", 6) == 0 && !dvbt_boot_sd_mounted()) return -1;
    char lpath[360];
    int n = snprintf(lpath, sizeof(lpath), "%s.lock", target_path);
    if (n <= 0 || (size_t)n >= sizeof(lpath)) return -1;
    int fd = open(lpath, O_RDWR | O_CREAT, 0600);
    if (fd >= 0) (void)flock(fd, LOCK_EX);
    return fd;
}

static void dvbt_pair_lock_release(int lfd) {
    if (lfd >= 0) {
        (void)flock(lfd, LOCK_UN);
        close(lfd);
    }
}

static void dvbt_pair_token_hash(const char* tok, char out_hex[65]) {
    uint8_t d[32];
    dvbt_sha256((const uint8_t*)tok, strlen(tok), d);
    dvbt_bytes_to_hex(d, 32, out_hex);
}

// One device per line. "name" is written last so free text cannot shadow earlier keys.
DVBT_AUTH_FN int dvbt_pair_load(DvbtPairDev devs[DVBT_PAIR_MAX]) {
    FILE* f = fopen(dvbt_pair_file_path(), "r");
    if (!f) return 0;
    char line[320];
    int cnt = 0;
    while (cnt < DVBT_PAIR_MAX && fgets(line, sizeof(line), f)) {
        DvbtPairDev* d = &devs[cnt];
        memset(d, 0, sizeof(*d));
        if (dvbt_auth_jstr(line, "id", d->id, sizeof(d->id)) != 0 || !d->id[0]) continue;
        if (dvbt_auth_jstr(line, "hash", d->hash, sizeof(d->hash)) != 0 || !dvbt_auth_is_hex64(d->hash)) continue;
        (void)dvbt_auth_jll(line, "created", &d->created);
        const char* nm = strstr(line, "\"name\":");
        if (nm) (void)dvbt_auth_jstr(nm, "name", d->name, sizeof(d->name));
        cnt++;
    }
    fclose(f);
    return cnt;
}

static int dvbt_pair_save(const DvbtPairDev* devs, int cnt) {
    char buf[DVBT_PAIR_MAX * 224 + 8];
    size_t off = 0;
    for (int i = 0; i < cnt; ++i) {
        int n = snprintf(buf + off, sizeof(buf) - off,
                         "{\"id\":\"%s\",\"hash\":\"%s\",\"created\":%lld,\"name\":\"%s\"}\n",
                         devs[i].id, devs[i].hash, devs[i].created, devs[i].name);
        if (n <= 0 || (size_t)n >= sizeof(buf) - off) return -1;
        off += (size_t)n;
    }
    return dvbt_atomic_write_file(dvbt_pair_file_path(), 0600, buf, off);
}

DVBT_AUTH_FN int dvbt_pair_count(void) {
    DvbtPairDev devs[DVBT_PAIR_MAX];
    return dvbt_pair_load(devs);
}

// 1 when tok matches a paired device (copies out its name and id).
DVBT_AUTH_FN int dvbt_pair_token_valid(const char* tok, char* out_name, size_t name_sz, char* out_id, size_t id_sz) {
    if (!dvbt_auth_is_hex64(tok)) return 0;
    DvbtPairDev devs[DVBT_PAIR_MAX];
    int cnt = dvbt_pair_load(devs);
    if (cnt <= 0) return 0;
    char h[65];
    dvbt_pair_token_hash(tok, h);
    int hit = -1;
    for (int i = 0; i < cnt; ++i) {
        if (dvbt_ct_eq(devs[i].hash, h)) hit = i;
    }
    if (hit < 0) return 0;
    if (out_name && name_sz > 0) snprintf(out_name, name_sz, "%s", devs[hit].name);
    if (out_id && id_sz > 0) snprintf(out_id, id_sz, "%s", devs[hit].id);
    return 1;
}

// Pairs a new device: 0 = ok (token & id copied out), -1 = entropy/storage error, -2 = full.
DVBT_AUTH_FN int dvbt_pair_add(const char* name, char out_tok[65], char out_id[12]) {
    out_tok[0] = '\0';
    out_id[0] = '\0';
    int lfd = dvbt_pair_lock_acquire(dvbt_pair_file_path());
    DvbtPairDev devs[DVBT_PAIR_MAX];
    int cnt = dvbt_pair_load(devs);
    if (cnt >= DVBT_PAIR_MAX) {
        dvbt_pair_lock_release(lfd);
        return -2;
    }
    char id_hex[9];
    if (dvbt_rand_hex(32, out_tok) != 0 || dvbt_rand_hex(4, id_hex) != 0) {
        out_tok[0] = '\0';
        dvbt_pair_lock_release(lfd);
        return -1;
    }
    DvbtPairDev* d = &devs[cnt];
    memset(d, 0, sizeof(*d));
    snprintf(d->id, sizeof(d->id), "%s", id_hex);
    dvbt_auth_sanitize_text(name ? name : "", d->name, sizeof(d->name));
    if (!d->name[0]) snprintf(d->name, sizeof(d->name), "Device %s", id_hex);
    dvbt_pair_token_hash(out_tok, d->hash);
    d->created = (long long)time(NULL);
    if (dvbt_pair_save(devs, cnt + 1) != 0) {
        out_tok[0] = '\0';
        dvbt_pair_lock_release(lfd);
        return -1;
    }
    snprintf(out_id, 12, "%s", d->id);
    dvbt_pair_lock_release(lfd);
    return 0;
}

// 1 = removed, 0 = not found, -1 = storage error.
DVBT_AUTH_FN int dvbt_pair_remove(const char* id) {
    if (!id || !id[0]) return 0;
    int lfd = dvbt_pair_lock_acquire(dvbt_pair_file_path());
    DvbtPairDev devs[DVBT_PAIR_MAX];
    int cnt = dvbt_pair_load(devs);
    int hit = -1;
    for (int i = 0; i < cnt; ++i) {
        if (strcmp(devs[i].id, id) == 0) hit = i;
    }
    if (hit < 0) {
        dvbt_pair_lock_release(lfd);
        return 0;
    }
    if (hit < cnt - 1) memmove(&devs[hit], &devs[hit + 1], (size_t)(cnt - 1 - hit) * sizeof(DvbtPairDev));
    int rc = dvbt_pair_save(devs, cnt - 1) == 0 ? 1 : -1;
    dvbt_pair_lock_release(lfd);
    return rc;
}

// Returns current 6-digit pairing code, generating a fresh one if absent or expired. 0 = ok.
DVBT_AUTH_FN int dvbt_pair_code_get(char out[8], long* out_ttl) {
    out[0] = '\0';
    int lfd = dvbt_pair_lock_acquire(dvbt_pair_code_file_path());
    time_t now = time(NULL);
    FILE* f = fopen(dvbt_pair_code_file_path(), "r");
    if (f) {
        char c[8] = {0};
        long long exp = 0;
        int nf = fscanf(f, "%6s %lld", c, &exp);
        fclose(f);
        if (nf == 2 && strlen(c) == 6 && exp > (long long)now && exp <= (long long)now + DVBT_PAIR_CODE_TTL) {
            snprintf(out, 8, "%s", c);
            if (out_ttl) *out_ttl = (long)(exp - (long long)now);
            dvbt_pair_lock_release(lfd);
            return 0;
        }
    }
    char hx[9];
    if (dvbt_rand_hex(4, hx) != 0) {
        dvbt_pair_lock_release(lfd);
        return -1;
    }
    snprintf(out, 8, "%06lu", strtoul(hx, NULL, 16) % 1000000UL);
    char buf[48];
    int n = snprintf(buf, sizeof(buf), "%s %lld\n", out, (long long)now + DVBT_PAIR_CODE_TTL);
    if (n <= 0 || dvbt_atomic_write_file(dvbt_pair_code_file_path(), 0600, buf, (size_t)n) != 0) {
        out[0] = '\0';
        dvbt_pair_lock_release(lfd);
        return -1;
    }
    if (out_ttl) *out_ttl = DVBT_PAIR_CODE_TTL;
    dvbt_pair_lock_release(lfd);
    return 0;
}

// 1 when code matches the active unexpired pairing code. Strictly single-use: unlinks on match.
// Does NOT create a new code if none has been displayed yet.
DVBT_AUTH_FN int dvbt_pair_code_check(const char* code) {
    if (!code || strlen(code) != 6) return 0;
    for (int i = 0; i < 6; ++i) {
        if (code[i] < '0' || code[i] > '9') return 0;
    }
    int lfd = dvbt_pair_lock_acquire(dvbt_pair_code_file_path());
    time_t now = time(NULL);
    FILE* f = fopen(dvbt_pair_code_file_path(), "r");
    if (!f) {
        dvbt_pair_lock_release(lfd);
        return 0;
    }
    char cur[8] = {0};
    long long exp = 0;
    int nf = fscanf(f, "%6s %lld", cur, &exp);
    fclose(f);
    if (nf != 2 || strlen(cur) != 6 || exp <= (long long)now || exp > (long long)now + DVBT_PAIR_CODE_TTL) {
        dvbt_pair_lock_release(lfd);
        return 0;
    }
    if (!dvbt_ct_eq(cur, code)) {
        dvbt_pair_lock_release(lfd);
        return 0;
    }
    (void)unlink(dvbt_pair_code_file_path());
    dvbt_pair_lock_release(lfd);
    return 1;
}

// 1 when peer_ip is a direct local-network peer or loopback 127.0.0.1 / ::1.
// Explicitly rejects 127.0.0.2 (used by the local socat TLS wrapper) so unauthenticated
// TLS clients cannot pretend to be plain-HTTP LAN peers for pairing-code disclosure.
DVBT_AUTH_FN int dvbt_peer_is_lan(const char* ip) {
    if (!ip || !ip[0]) return 0;
    if (strncasecmp(ip, "::ffff:", 7) == 0) ip += 7;
    if (strcmp(ip, "::1") == 0) return 1;
    if (strchr(ip, ':') != NULL) return dvbt_ip_is_private(ip);
    unsigned a = 0, b = 0, c = 0, d = 0;
    char extra = 0;
    if (sscanf(ip, "%u.%u.%u.%u%c", &a, &b, &c, &d, &extra) != 4) return 0;
    if (a > 255 || b > 255 || c > 255 || d > 255) return 0;
    if (a == 127) return (b == 0 && c == 0 && d == 1) ? 1 : 0;
    if (a == 10) return 1;
    if (a == 172 && b >= 16 && b <= 31) return 1;
    if (a == 192 && b == 168) return 1;
    if (a == 169 && b == 254) return 1;
    if (a == 100 && b >= 64 && b <= 127) return 1;
    return 0;
}

DVBT_AUTH_FN int dvbt_auth_check_paired_request(const char* req, const char* raw_path,
                                                char* out_name, size_t name_sz,
                                                char* out_id, size_t id_sz) {
    if (out_name && name_sz > 0) out_name[0] = '\0';
    if (out_id && id_sz > 0) out_id[0] = '\0';
    DvbtAuthConfig cfg;
    dvbt_auth_load(&cfg);
    if (!cfg.pairing) return 0;
    char tok[65];
    if (!dvbt_auth_extract_token(req, raw_path, tok)) return 0;
    return dvbt_pair_token_valid(tok, out_name, name_sz, out_id, id_sz);
}

// Returns 1 if request is authorized:
// - If password protection is enabled: requires a valid active session token OR (when pairing is enabled)
//   a valid paired device token (granted DVBT_ROLE_ADMIN).
// - If password protection is disabled (fresh SD / open LAN mode): ONLY allowed from direct private LAN
//   (fails CLOSED for Cloudflare Tunnel, reverse-proxied, or public-IP remote requests!).
DVBT_AUTH_FN int dvbt_auth_check_request_role_ex(const char* req, const char* raw_path, const char* peer_ip,
                                                 int* out_enabled, char* out_user, size_t user_sz, int* out_role) {
    DvbtAuthConfig cfg;
    dvbt_auth_load(&cfg);
    if (out_enabled) *out_enabled = cfg.enabled;
    if (!cfg.enabled) {
        if (dvbt_req_is_remote(req, peer_ip)) {
            if (out_user && user_sz > 0) out_user[0] = '\0';
            if (out_role) *out_role = DVBT_ROLE_NONE;
            return 0;
        }
        if (out_user && user_sz > 0) out_user[0] = '\0';
        if (cfg.pairing) {
            char tok[65];
            if (dvbt_auth_extract_token(req, raw_path, tok)) {
                (void)dvbt_pair_token_valid(tok, out_user, user_sz, NULL, 0);
            }
        }
        if (out_role) *out_role = DVBT_ROLE_ADMIN;
        return 1;
    }
    char tok[65];
    if (!dvbt_auth_extract_token(req, raw_path, tok)) {
        if (out_role) *out_role = DVBT_ROLE_NONE;
        return 0;
    }
    if (dvbt_auth_session_valid(tok, out_user, user_sz, out_role)) {
        return 1;
    }
    if (cfg.pairing && dvbt_pair_token_valid(tok, out_user, user_sz, NULL, 0)) {
        if (out_role) *out_role = DVBT_ROLE_ADMIN;
        return 1;
    }
    if (out_role) *out_role = DVBT_ROLE_NONE;
    return 0;
}

DVBT_AUTH_FN int dvbt_auth_check_request_ex(const char* req, const char* raw_path, const char* peer_ip,
                                            int* out_enabled, char* out_user, size_t user_sz) {
    return dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, out_enabled, out_user, user_sz, NULL);
}

// Validate Origin header against Host header (blocks cross-site CSRF & CSWSH).
// Allows absent Origin (native desktop apps / curl) and same-hostname cross-port LAN requests
// (e.g. http://<sdr-ip>:80 -> http://<sdr-ip>:8089), while rejecting foreign domains and Origin: null.
static int dvbt_extract_hostname(const char* s, char* out, size_t out_sz) {
    if (!s || !out || out_sz < 2) return 0;
    while (*s == ' ' || *s == '\t') s++;
    if (strncasecmp(s, "http://", 7) == 0) s += 7;
    else if (strncasecmp(s, "https://", 8) == 0) s += 8;
    size_t i = 0;
    if (*s == '[') {
        s++;
        while (s[i] && s[i] != ']' && s[i] != '\r' && s[i] != '\n' && i + 1 < out_sz) {
            out[i] = (char)tolower((unsigned char)s[i]);
            i++;
        }
        if (s[i] != ']') return 0;
    } else {
        while (s[i] && s[i] != ':' && s[i] != '/' && s[i] != '\r' && s[i] != '\n' && s[i] != ' ' && i + 1 < out_sz) {
            out[i] = (char)tolower((unsigned char)s[i]);
            i++;
        }
    }
    out[i] = '\0';
    return i > 0;
}

DVBT_AUTH_FN int dvbt_origin_allowed(const char* req) {
    if (!req) return 1;
    const char* hdr_end = strstr(req, "\r\n\r\n");
    const char* oh = strcasestr(req, "\r\nOrigin:");
    if (!oh || (hdr_end && oh >= hdr_end)) return 1; // native client / non-browser
    oh += 9;
    while (*oh == ' ' || *oh == '\t') oh++;
    if (strncasecmp(oh, "null", 4) == 0 && (oh[4] == '\r' || oh[4] == '\n' || oh[4] == ' ' || !oh[4])) return 0;
    char ohost[128] = {0}, hhost[128] = {0};
    if (!dvbt_extract_hostname(oh, ohost, sizeof(ohost))) return 0;
    const char* hh = strcasestr(req, "\r\nHost:");
    if (!hh || (hdr_end && hh >= hdr_end)) return 0;
    hh += 7;
    if (!dvbt_extract_hostname(hh, hhost, sizeof(hhost))) return 0;
    if (strcmp(ohost, hhost) == 0) return 1;
    // Also tolerate reverse proxies rewriting Host -> 127.0.0.1 while preserving X-Forwarded-Host
    if (strcmp(hhost, "127.0.0.1") == 0 || strcmp(hhost, "localhost") == 0) {
        const char* xfh = strcasestr(req, "\r\nX-Forwarded-Host:");
        if (xfh && (!hdr_end || xfh < hdr_end)) {
            char xhost[128] = {0};
            if (dvbt_extract_hostname(xfh + 19, xhost, sizeof(xhost)) && strcmp(ohost, xhost) == 0) return 1;
        }
    }
    return 0;
}

// Reject path traversal segments (.., %2e, %2f, %5c, \) in reverse-proxied URL paths.
DVBT_AUTH_FN int dvbt_path_is_safe(const char* raw_path) {
    if (!raw_path || raw_path[0] != '/') return 0;
    for (const char* p = raw_path; *p && *p != '?'; ++p) {
        if (*p == '\\') return 0;
        if (p[0] == '.' && p[1] == '.') return 0;
        if (p[0] == '%' && p[1] && p[2]) {
            char a = (char)tolower((unsigned char)p[1]);
            char b = (char)tolower((unsigned char)p[2]);
            if ((a == '2' && (b == 'e' || b == 'f')) || (a == '5' && b == 'c') || (a == '0' && b == '0'))
                return 0;
        }
    }
    return 1;
}

// ---- Per-IP Exponential Rate Limiter (supports CF-Connecting-IP) -----------
typedef struct {
    char   ip[48];
    int    fails;
    time_t lock_until;
    time_t last_seen;
} DvbtRateSlot;

typedef struct {
    DvbtRateSlot slots[DVBT_AUTH_RL_SLOTS];
} DvbtRateTable;

static int dvbt_is_valid_ip_chars(const char* s, size_t n) {
    if (n < 3 || n > 45) return 0;
    int has_sep = 0;
    for (size_t i = 0; i < n; ++i) {
        char c = s[i];
        if (c == '.' || c == ':') { has_sep = 1; continue; }
        if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')) continue;
        return 0;
    }
    return has_sep;
}

DVBT_AUTH_FN void dvbt_auth_client_ip(const char* req, const char* peer_ip, char out[48]) {
    const char* hdr_end = strstr(req, "\r\n\r\n");
    // Only trust CF-Connecting-IP when arriving via a private/loopback cloudflared tunnel with CF-Ray present
    if (peer_ip && dvbt_ip_is_private(peer_ip)) {
        const char* ray = strcasestr(req, "\r\nCF-Ray:");
        const char* h = strcasestr(req, "\r\nCF-Connecting-IP:");
        if (ray && (!hdr_end || ray < hdr_end) && h && (!hdr_end || h < hdr_end)) {
            h += 19;
            while (*h == ' ' || *h == '\t') h++;
            size_t i = 0;
            while (i < 47 && h[i] && h[i] != '\r' && h[i] != '\n' && h[i] != ',' && h[i] != ' ') {
                out[i] = h[i]; i++;
            }
            out[i] = '\0';
            if (dvbt_is_valid_ip_chars(out, i)) return;
        }
    }
    // Trust X-Real-IP only from loopback reverse proxy (e.g. dvbt_tx_daemon -> dvbt_rx_daemon)
    if (peer_ip && (strcmp(peer_ip, "127.0.0.1") == 0 || strcmp(peer_ip, "::1") == 0)) {
        const char* xr = strcasestr(req, "\r\nX-Real-IP:");
        if (xr && (!hdr_end || xr < hdr_end)) {
            xr += 12;
            while (*xr == ' ' || *xr == '\t') xr++;
            size_t i = 0;
            while (i < 47 && xr[i] && xr[i] != '\r' && xr[i] != '\n' && xr[i] != ',' && xr[i] != ' ') {
                out[i] = xr[i]; i++;
            }
            out[i] = '\0';
            if (dvbt_is_valid_ip_chars(out, i)) return;
        }
    }
    snprintf(out, 48, "%.47s", (peer_ip && peer_ip[0]) ? peer_ip : "unknown");
}

DVBT_AUTH_FN int dvbt_rl_check(DvbtRateTable* rt, const char* ip, long* out_wait) {
    time_t now = time(NULL);
    for (int i = 0; i < DVBT_AUTH_RL_SLOTS; ++i) {
        if (rt->slots[i].ip[0] && strcmp(rt->slots[i].ip, ip) == 0) {
            if (rt->slots[i].lock_until > now) {
                if (out_wait) *out_wait = (long)(rt->slots[i].lock_until - now);
                return 0;
            }
            return 1;
        }
    }
    return 1;
}

DVBT_AUTH_FN void dvbt_rl_record_fail(DvbtRateTable* rt, const char* ip, int thresh, long base_lock_sec) {
    time_t now = time(NULL);
    int idx = -1, oldest = 0;
    for (int i = 0; i < DVBT_AUTH_RL_SLOTS; ++i) {
        if (rt->slots[i].ip[0] && strcmp(rt->slots[i].ip, ip) == 0) { idx = i; break; }
        if (!rt->slots[i].ip[0]) { idx = i; break; }
        if (rt->slots[i].last_seen < rt->slots[oldest].last_seen) oldest = i;
    }
    if (idx < 0) idx = oldest;
    if (strcmp(rt->slots[idx].ip, ip) != 0) {
        snprintf(rt->slots[idx].ip, sizeof(rt->slots[idx].ip), "%s", ip);
        rt->slots[idx].fails = 0;
        rt->slots[idx].lock_until = 0;
    }
    rt->slots[idx].fails++;
    rt->slots[idx].last_seen = now;
    if (rt->slots[idx].fails >= thresh) {
        int exp = (rt->slots[idx].fails / thresh) - 1;
        if (exp < 0) exp = 0;
        if (exp > 4) exp = 4;
        long mult = 1L << exp;
        rt->slots[idx].lock_until = now + base_lock_sec * mult;
    }
}

DVBT_AUTH_FN void dvbt_rl_clear(DvbtRateTable* rt, const char* ip) {
    for (int i = 0; i < DVBT_AUTH_RL_SLOTS; ++i) {
        if (rt->slots[i].ip[0] && strcmp(rt->slots[i].ip, ip) == 0) {
            rt->slots[i].fails = 0;
            rt->slots[i].lock_until = 0;
            return;
        }
    }
}

// ---- Net-Time RX Frequency Lock (/boot/dvbt/net_lock.json) -----------------
typedef struct {
    int manual;        // 1 = RX locked for non-admins right now
    int sched_enabled; // 1 = automatic schedule active
    int day;           // -1 = every day, 0 = Sun .. 6 = Sat
    int start_min;     // 0..1439 (local minutes from midnight)
    int end_min;       // 0..1439 (local minutes from midnight)
    int tz_offset_min; // offset from UTC in minutes (e.g. -480 for PST, -420 for PDT)
} DvbtNetLock;

DVBT_AUTH_FN void dvbt_net_lock_load(DvbtNetLock* nl) {
    nl->manual = 0;
    nl->sched_enabled = 0;
    nl->day = -1;
    nl->start_min = 1140; // 19:00
    nl->end_min = 1260;   // 21:00
    nl->tz_offset_min = -480;
    FILE* f = fopen(dvbt_net_lock_file_path(), "r");
    if (!f) return;
    char buf[512] = {0};
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';
    int b = 0;
    long long v = 0;
    if (dvbt_auth_jbool(buf, "manual", &b) == 0) nl->manual = b ? 1 : 0;
    if (dvbt_auth_jbool(buf, "sched_enabled", &b) == 0) nl->sched_enabled = b ? 1 : 0;
    if (dvbt_auth_jll(buf, "day", &v) == 0 && v >= -1 && v <= 6) nl->day = (int)v;
    if (dvbt_auth_jll(buf, "start_min", &v) == 0 && v >= 0 && v < 1440) nl->start_min = (int)v;
    if (dvbt_auth_jll(buf, "end_min", &v) == 0 && v >= 0 && v < 1440) nl->end_min = (int)v;
    if (dvbt_auth_jll(buf, "tz_offset_min", &v) == 0 && v >= -720 && v <= 840) nl->tz_offset_min = (int)v;
}

DVBT_AUTH_FN int dvbt_net_lock_save(const DvbtNetLock* nl) {
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
                     "{\"manual\":%s,\"sched_enabled\":%s,\"day\":%d,\"start_min\":%d,\"end_min\":%d,\"tz_offset_min\":%d}\n",
                     nl->manual ? "true" : "false",
                     nl->sched_enabled ? "true" : "false",
                     nl->day, nl->start_min, nl->end_min, nl->tz_offset_min);
    if (n <= 0 || (size_t)n >= sizeof(buf)) return -1;
    return dvbt_atomic_write_file(dvbt_net_lock_file_path(), 0644, buf, (size_t)n);
}

DVBT_AUTH_FN int dvbt_net_lock_is_active(const DvbtNetLock* nl) {
    if (!nl) return 0;
    if (nl->manual) return 1;
    if (!nl->sched_enabled) return 0;
    time_t adj = time(NULL) + (time_t)nl->tz_offset_min * 60;
    struct tm tm_loc;
    if (!gmtime_r(&adj, &tm_loc)) return 0;
    int cur_min = tm_loc.tm_hour * 60 + tm_loc.tm_min;
    int wday = tm_loc.tm_wday;
    if (nl->start_min <= nl->end_min) {
        if (nl->day >= 0 && wday != nl->day) return 0;
        return (cur_min >= nl->start_min && cur_min < nl->end_min) ? 1 : 0;
    } else {
        // Overnight window (e.g. 23:00 -> 01:00)
        if (cur_min >= nl->start_min) {
            return (nl->day < 0 || wday == nl->day) ? 1 : 0;
        }
        if (cur_min < nl->end_min) {
            int prev_day = (wday + 6) % 7;
            return (nl->day < 0 || prev_day == nl->day) ? 1 : 0;
        }
        return 0;
    }
}

// ---- Ring-Capped Access Log (/boot/dvbt/access.log, mode 0600) -------------
#define DVBT_ACCESS_LOG_MAX 200

DVBT_AUTH_FN void dvbt_access_log(const char* ip, const char* user, const char* role,
                                  const char* event, const char* detail) {
    char ip_c[48] = "", u_c[32] = "", r_c[24] = "", ev_c[32] = "", dt_c[128] = "";
    dvbt_auth_sanitize_text(ip ? ip : "", ip_c, sizeof(ip_c));
    dvbt_auth_sanitize_text(user ? user : "", u_c, sizeof(u_c));
    dvbt_auth_sanitize_text(role ? role : "", r_c, sizeof(r_c));
    dvbt_auth_sanitize_text(event ? event : "", ev_c, sizeof(ev_c));
    dvbt_auth_sanitize_text(detail ? detail : "", dt_c, sizeof(dt_c));

    const char* path = dvbt_access_log_file_path();
    if (strncmp(path, "/boot/", 6) == 0 && !dvbt_boot_sd_mounted()) return;
    int fd = open(path, O_WRONLY | O_CREAT | O_APPEND, 0600);
    if (fd < 0) return;
    (void)flock(fd, LOCK_EX);
    FILE* f = fdopen(fd, "a");
    if (!f) { (void)flock(fd, LOCK_UN); close(fd); return; }
    fprintf(f, "{\"ts\":%lld,\"ip\":\"%s\",\"user\":\"%s\",\"role\":\"%s\",\"event\":\"%s\",\"detail\":\"%s\"}\n",
            (long long)time(NULL), ip_c, u_c, r_c, ev_c, dt_c);
    fflush(f);
    (void)flock(fd, LOCK_UN);
    fclose(f);

    // Compact to newest DVBT_ACCESS_LOG_MAX entries atomically if file grows past ~48 KB
    struct stat st;
    if (stat(path, &st) == 0 && st.st_size > 48 * 1024) {
        FILE* fr = fopen(path, "r");
        if (!fr) return;
        char* ring[DVBT_ACCESS_LOG_MAX];
        memset(ring, 0, sizeof(ring));
        size_t total = 0;
        char line[384];
        while (fgets(line, sizeof(line), fr)) {
            size_t slot = total % DVBT_ACCESS_LOG_MAX;
            free(ring[slot]);
            ring[slot] = strdup(line);
            total++;
        }
        fclose(fr);
        size_t keep = (total < DVBT_ACCESS_LOG_MAX) ? total : DVBT_ACCESS_LOG_MAX;
        size_t start = total - keep;
        size_t buf_cap = keep * 384 + 64;
        char* buf = (char*)malloc(buf_cap);
        if (buf) {
            size_t bpos = 0;
            for (size_t i = 0; i < keep; ++i) {
                const char* s = ring[(start + i) % DVBT_ACCESS_LOG_MAX];
                if (!s) continue;
                size_t sl = strlen(s);
                if (bpos + sl < buf_cap) { memcpy(buf + bpos, s, sl); bpos += sl; }
            }
            (void)dvbt_atomic_write_file(path, 0600, buf, bpos);
            free(buf);
        }
        for (int i = 0; i < DVBT_ACCESS_LOG_MAX; ++i) free(ring[i]);
    }
}

DVBT_AUTH_FN int dvbt_access_log_clear(const char* ip, const char* admin_user) {
    const char* path = dvbt_access_log_file_path();
    if (dvbt_atomic_write_file(path, 0600, "", 0) != 0) return -1;
    dvbt_access_log(ip, admin_user, "admin", "LOG_CLEARED", "Access log cleared by administrator");
    return 0;
}

DVBT_AUTH_FN char* dvbt_access_log_read_json(void) {
    char* ring[DVBT_ACCESS_LOG_MAX];
    memset(ring, 0, sizeof(ring));
    size_t total = 0;
    FILE* fr = fopen(dvbt_access_log_file_path(), "r");
    if (fr) {
        char line[384];
        while (fgets(line, sizeof(line), fr)) {
            size_t len = strlen(line);
            while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) line[--len] = '\0';
            if (len < 2 || line[0] != '{' || line[len - 1] != '}') continue;
            size_t slot = total % DVBT_ACCESS_LOG_MAX;
            free(ring[slot]);
            ring[slot] = strdup(line);
            total++;
        }
        fclose(fr);
    }
    size_t keep = (total < DVBT_ACCESS_LOG_MAX) ? total : DVBT_ACCESS_LOG_MAX;
    size_t cap = 64 + keep * 400;
    char* out = (char*)malloc(cap);
    if (!out) {
        for (int i = 0; i < DVBT_ACCESS_LOG_MAX; ++i) free(ring[i]);
        return NULL;
    }
    size_t pos = (size_t)snprintf(out, cap, "{\"ok\":true,\"entries\":[");
    // Emit newest-first so admin sees latest events at the top
    size_t emitted = 0;
    for (size_t i = 0; i < keep; ++i) {
        size_t idx = (total - 1 - i) % DVBT_ACCESS_LOG_MAX;
        const char* s = ring[idx];
        if (!s) continue;
        size_t sl = strlen(s);
        if (pos + sl + 8 >= cap) break;
        if (emitted > 0) out[pos++] = ',';
        memcpy(out + pos, s, sl);
        pos += sl;
        emitted++;
    }
    out[pos++] = ']';
    out[pos++] = '}';
    out[pos] = '\0';
    for (int i = 0; i < DVBT_ACCESS_LOG_MAX; ++i) free(ring[i]);
    return out;
}

#endif // DVBT_AUTH_H

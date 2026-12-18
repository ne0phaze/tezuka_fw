// ============================================================================
// allstar_config.h — Secure AllStar/EchoLink Hotspot Config, Credential Vault,
// RF Channel Presets, Favorite Nodes & User-Programmable DTMF Macros
// ============================================================================
// Security guarantees:
//   - Stored at /boot/dvbt/allstar/config.json (or $ALLSTAR_CFG_DIR) with 0600
//   - AllStar & EchoLink passwords are encrypted at rest with a device-bound
//     256-bit key (/boot/dvbt/allstar/.vault_key, 0600) using SHA-256 CTR +
//     random 128-bit IV ("enc:v1:<iv_hex>:<ct_hex>")
//   - Plaintext passwords are NEVER returned by GET API responses (only
//     has_allstar_password / has_echolink_password booleans)
//   - Amateur band TX validator enforces 2m / 1.25m / 70cm / 33cm safety
// ============================================================================
#ifndef ALLSTAR_CONFIG_H
#define ALLSTAR_CONFIG_H

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "dvbt_auth.h" // Reuses SHA-256 + CSPRNG helpers from Tezuka auth stack

#define ALLSTAR_MAX_MACROS    24
#define ALLSTAR_MAX_PRESETS   16
#define ALLSTAR_MAX_FAVORITES 24

typedef struct {
    char code[16];     // e.g. "*51"
    char label[48];    // e.g. "Connect Local Hub"
    char action[24];   // connect_allstar | monitor_allstar | connect_echolink | disconnect_node | disconnect_all | switch_preset | parrot_test | cw_id | announce_status | toggle_tx_inhibit
    char target[48];   // node number or preset index/name
    int  enabled;
} AllstarDtmfMacro;

typedef struct {
    char   label[40];
    double rx_freq_mhz;
    double tx_freq_mhz;
    double rx_ctcss_hz;
    double tx_ctcss_hz;
    int    rx_dcs_code;
    int    tx_dcs_code;
    int    bw_narrow;   // 1 = 12.5 kHz, 0 = 25 kHz
    char   sql_mode[16];// carrier | ctcss | dcs | open
} AllstarRfPreset;

typedef struct {
    char label[48];
    char network[16];  // "allstar" or "echolink"
    char node[24];     // AllStar node # or EchoLink node # / callsign
    char mode[16];     // "transceive" or "monitor"
} AllstarFavorite;

typedef struct {
    // RF & Simplex/Split Transceiver Settings
    double rx_freq_mhz;
    double tx_freq_mhz;
    int    bw_narrow;          // 0 = 25 kHz (+/-5 kHz), 1 = 12.5 kHz (+/-2.5 kHz)
    int    tx_port;            // 1 = TX1, 2 = TX2
    int    rx_port;            // 1 = RX1, 2 = RX2
    double tx_atten_db;        // -89.75 .. 0.0 dB (default -25.0 dB safe SHARI bench level)
    char   rx_gain_mode[24];   // "slow_attack" or "manual"
    int    rx_gain_db;         // 0..71 dB (manual mode)
    double ppm_trim;           // -25..+25 ppm fine trim
    int    low_if_en;          // 1 = +/-192 kHz (Fs/8) Low-IF on FPGA v1.1+, 0 = Zero-IF
    int    simplex_rx_lo_pd;   // 1 = power down RX_LO during simplex TX (kills AD9363A dual-VCO pulling!)
    int    tx_inhibit;         // Safety RF TX inhibit switch
    int    bench_allow_oob;    // 0 = strict amateur band TX lockout

    // Squelch, PL/CTCSS, DCS & Audio DSP
    char   sql_mode[16];       // "carrier", "ctcss", "dcs", "open"
    int    rssi_open_th;       // FPGA CORDIC RSSI open threshold
    int    rssi_close_th;      // FPGA CORDIC RSSI close threshold
    int    noise_open_th;      // FPGA HF noise squelch open threshold (0=off)
    int    noise_close_th;     // FPGA HF noise squelch close threshold
    double rx_ctcss_hz;        // 0.0 = off, else 67.0..254.1 Hz
    double tx_ctcss_hz;        // 0.0 = off, else 67.0..254.1 Hz
    int    rx_dcs_code;        // 0 = off, else octal DCS code (e.g. 23 -> 023)
    int    tx_dcs_code;        // 0 = off, else octal DCS code
    int    dcs_invert;         // 1 = inverted DCS polarity
    int    rev_burst_en;       // 1 = 180-deg CTCSS reverse burst / DCS turnoff
    int    deemph_en;          // 1 = 750 us RX de-emphasis
    int    preemph_en;         // 1 = 750 us TX pre-emphasis
    int    hpf_en;             // 1 = 300 Hz RX CTCSS washout HPF
    double rx_audio_gain;      // 0.1..4.0 (default 1.0)
    double tx_audio_gain;      // 0.1..4.0 (default 1.0)
    int    tot_sec;            // Max TX time-out timer (10..600 s, default 180)
    int    hang_ms;            // TX hang time after remote unkey (0..3000 ms, default 350)
    int    courtesy_en;        // 1 = hardware courtesy beep
    int    courtesy_hz;        // 400..2000 Hz (default 880)
    int    courtesy_ms;        // 30..400 ms (default 90)
    int    cw_id_en;           // 1 = periodic hardware Morse CW ID
    char   cw_id_text[32];     // e.g. "DE N0CALL/L"
    int    cw_id_interval_sec; // 300..900 s (default 600 = 10 min FCC Part 97.119)
    int    cw_wpm;             // 12..30 WPM (default 20)
    int    cw_hz;              // 500..1200 Hz (default 800)

    // AllStarLink Node Identity & Credentials (password encrypted on disk!)
    int    allstar_enabled;
    int    allstar_allow_inbound; // 1 = accept inbound IAX2 NEW calls from remote AllStar nodes
    char   allstar_node[24];
    char   allstar_callsign[24];
    char   allstar_password[128];
    int    allstar_iax_port;
    char   allstar_reg_server[96];

    // EchoLink Node Identity & Credentials (password encrypted on disk!)
    int    echolink_enabled;
    char   echolink_callsign[24]; // e.g. "N0CALL-L"
    char   echolink_node[24];     // 6-digit EchoLink node #
    char   echolink_password[128];
    char   echolink_server[96];   // default "servers.echolink.org"
    char   echolink_location[64];
    int    echolink_max_stns;

    // Hardware DTMF Control Settings & Custom Macros
    int    dtmf_en;
    int    dtmf_mute_audio;       // Mute RF DTMF tones before sending to network
    int    dtmf_allow_connect;    // *2 / *3
    int    dtmf_allow_disconnect; // *1 / *73
    int    dtmf_allow_status;     // *70 / *81
    int    dtmf_allow_parrot;     // *55
    int    dtmf_allow_cwid;       // *80
    char   dtmf_pin[16];          // Optional PIN prefix for protected commands (encrypted at rest)

    int              macro_cnt;
    AllstarDtmfMacro macros[ALLSTAR_MAX_MACROS];

    int             preset_cnt;
    AllstarRfPreset presets[ALLSTAR_MAX_PRESETS];

    int             fav_cnt;
    AllstarFavorite favorites[ALLSTAR_MAX_FAVORITES];
} AllstarConfig;

static const char* allstar_cfg_dir(void) {
    const char* env = getenv("ALLSTAR_CFG_DIR");
    if (env && env[0]) return env;
    if (access("/boot/dvbt", W_OK) == 0) return "/boot/dvbt/allstar";
    return "/tmp/tezuka_allstar";
}

static void allstar_json_esc(const char* src, char* dst, size_t sz) {
    if (!dst || sz == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t o = 0;
    for (const unsigned char* p = (const unsigned char*)src; *p && o + 2 < sz; ++p) {
        if (*p == '"' || *p == '\\') { dst[o++] = '\\'; dst[o++] = (char)*p; }
        else if (*p == '\n') { dst[o++] = '\\'; dst[o++] = 'n'; }
        else if (*p == '\r') { dst[o++] = '\\'; dst[o++] = 'r'; }
        else if (*p == '\t') { dst[o++] = '\\'; dst[o++] = 't'; }
        else if (*p >= 0x20) { dst[o++] = (char)*p; }
    }
    dst[o] = '\0';
}

// Validate TX frequency falls inside standard US/ITU VHF/UHF amateur allocations
static int allstar_freq_is_amateur_tx(double mhz) {
    if (mhz >= 144.0 && mhz <= 148.0) return 1; // 2m
    if (mhz >= 222.0 && mhz <= 225.0) return 1; // 1.25m
    if (mhz >= 420.0 && mhz <= 450.0) return 1; // 70cm
    if (mhz >= 902.0 && mhz <= 928.0) return 1; // 33cm
    return 0;
}

static int allstar_freq_is_valid_rx(double mhz) {
    return (mhz >= 70.0 && mhz <= 6000.0) ? 1 : 0;
}

// ----------------------------------------------------------------------------
// Device-bound secret vault (SHA-256 CTR stream encryption with random 128-bit IV)
// ----------------------------------------------------------------------------
static int allstar_vault_get_key(uint8_t key_out[32]) {
    char dir[256], kpath[300];
    snprintf(dir, sizeof(dir), "%s", allstar_cfg_dir());
    (void)mkdir(dir, 0700);
    snprintf(kpath, sizeof(kpath), "%s/.vault_key", dir);

    int fd = open(kpath, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        ssize_t n = read(fd, key_out, 32);
        close(fd);
        if (n == 32) return 0;
    }

    // Generate fresh 32-byte key from /dev/urandom
    int ufd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (ufd < 0) return -1;
    ssize_t rn = read(ufd, key_out, 32);
    close(ufd);
    if (rn != 32) return -1;

    fd = open(kpath, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0) return -1;
    (void)fchmod(fd, 0600);
    ssize_t wn = write(fd, key_out, 32);
    (void)fsync(fd);
    close(fd);
    return (wn == 32) ? 0 : -1;
}

static int allstar_hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void allstar_vault_keystream(const uint8_t key[32], const uint8_t iv[16],
                                    uint32_t ctr, uint8_t block[32]) {
    uint8_t inp[52];
    memcpy(inp, key, 32);
    memcpy(inp + 32, iv, 16);
    inp[48] = (uint8_t)(ctr >> 24);
    inp[49] = (uint8_t)(ctr >> 16);
    inp[50] = (uint8_t)(ctr >> 8);
    inp[51] = (uint8_t)(ctr & 0xFF);
    dvbt_sha256(inp, sizeof(inp), block);
}

static void allstar_vault_encrypt(const char* plain, char* out, size_t out_sz) {
    if (!out || out_sz == 0) return;
    out[0] = '\0';
    if (!plain || !plain[0]) return;

    uint8_t key[32], iv[16];
    if (allstar_vault_get_key(key) != 0) return;
    int ufd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (ufd < 0) return;
    if (read(ufd, iv, 16) != 16) { close(ufd); return; }
    close(ufd);

    size_t plen = strlen(plain);
    if (plen > 120) plen = 120;
    size_t need = 7 + 32 + 1 + plen * 2 + 1;
    if (need > out_sz) return;

    static const char* HEX = "0123456789abcdef";
    size_t pos = 0;
    memcpy(out, "enc:v1:", 7); pos = 7;
    for (int i = 0; i < 16; ++i) {
        out[pos++] = HEX[iv[i] >> 4];
        out[pos++] = HEX[iv[i] & 0xF];
    }
    out[pos++] = ':';

    uint8_t ks[32];
    for (size_t i = 0; i < plen; ++i) {
        if ((i & 31) == 0) allstar_vault_keystream(key, iv, (uint32_t)(i >> 5), ks);
        uint8_t c = ((uint8_t)plain[i]) ^ ks[i & 31];
        out[pos++] = HEX[c >> 4];
        out[pos++] = HEX[c & 0xF];
    }
    out[pos] = '\0';
}

static void allstar_vault_decrypt(const char* enc, char* out, size_t out_sz) {
    if (!out || out_sz == 0) return;
    out[0] = '\0';
    if (!enc || !enc[0]) return;
    if (strncmp(enc, "enc:v1:", 7) != 0) {
        // Legacy plaintext fallback (automatically re-encrypted on next save)
        snprintf(out, out_sz, "%s", enc);
        return;
    }
    const char* iv_hex = enc + 7;
    if (strlen(iv_hex) < 33 || iv_hex[32] != ':') return;

    uint8_t key[32], iv[16];
    if (allstar_vault_get_key(key) != 0) return;
    for (int i = 0; i < 16; ++i) {
        int hi = allstar_hex_val(iv_hex[i * 2]);
        int lo = allstar_hex_val(iv_hex[i * 2 + 1]);
        if (hi < 0 || lo < 0) return;
        iv[i] = (uint8_t)((hi << 4) | lo);
    }
    const char* ct_hex = iv_hex + 33;
    size_t clen = strlen(ct_hex) / 2;
    if (clen >= out_sz) clen = out_sz - 1;
    uint8_t ks[32];
    for (size_t i = 0; i < clen; ++i) {
        int hi = allstar_hex_val(ct_hex[i * 2]);
        int lo = allstar_hex_val(ct_hex[i * 2 + 1]);
        if (hi < 0 || lo < 0) break;
        if ((i & 31) == 0) allstar_vault_keystream(key, iv, (uint32_t)(i >> 5), ks);
        out[i] = (char)(((uint8_t)((hi << 4) | lo)) ^ ks[i & 31]);
    }
    out[clen] = '\0';
}

// ----------------------------------------------------------------------------
// Minimal JSON field extractors
// ----------------------------------------------------------------------------
static int asl_jstr(const char* src, const char* key, char* out, size_t sz) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(src, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    if (*p != '"') return -1;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < sz) {
        if (*p == '\\' && p[1]) p++;
        out[i++] = *p++;
    }
    out[i] = '\0';
    return 0;
}

static int asl_jdouble(const char* src, const char* key, double* out) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(src, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    char* end = NULL;
    double v = strtod(p, &end);
    if (end == p) return -1;
    *out = v;
    return 0;
}

static int asl_jint(const char* src, const char* key, int* out) {
    double v = 0.0;
    if (asl_jdouble(src, key, &v) != 0) return -1;
    *out = (int)llround(v);
    return 0;
}

static int asl_jbool(const char* src, const char* key, int* out) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(src, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    if (strncmp(p, "true", 4) == 0 || *p == '1') { *out = 1; return 0; }
    if (strncmp(p, "false", 5) == 0 || *p == '0') { *out = 0; return 0; }
    return -1;
}

static void allstar_config_defaults(AllstarConfig* c) {
    memset(c, 0, sizeof(*c));
    c->rx_freq_mhz        = 430.4125;  // WWARA 70cm low-power simplex hotspot default
    c->tx_freq_mhz        = 430.4125;
    c->bw_narrow          = 0;         // 25 kHz standard amateur FM (+/-5 kHz)
    c->tx_port            = 1;
    c->rx_port            = 1;
    c->tx_atten_db        = -25.0;     // Safe SHARI local handheld output level
    snprintf(c->rx_gain_mode, sizeof(c->rx_gain_mode), "slow_attack");
    c->rx_gain_db         = 40;
    c->ppm_trim           = 0.0;
    c->low_if_en          = 1;         // +/-192 kHz Low-IF default on FPGA v1.1+
    c->simplex_rx_lo_pd   = 1;         // Power down RX_LO during simplex TX (eliminates VCO pulling!)
    c->tx_inhibit         = 0;
    c->bench_allow_oob    = 0;

    snprintf(c->sql_mode, sizeof(c->sql_mode), "carrier");
    c->rssi_open_th       = 250;
    c->rssi_close_th      = 150;
    c->noise_open_th      = 2800;
    c->noise_close_th     = 4200;
    c->rx_ctcss_hz        = 0.0;
    c->tx_ctcss_hz        = 0.0;
    c->rx_dcs_code        = 0;
    c->tx_dcs_code        = 0;
    c->dcs_invert         = 0;
    c->rev_burst_en       = 1;
    c->deemph_en          = 1;
    c->preemph_en         = 1;
    c->hpf_en             = 1;
    c->rx_audio_gain      = 1.0;
    c->tx_audio_gain      = 1.0;
    c->tot_sec            = 180;
    c->hang_ms            = 350;
    c->courtesy_en        = 1;
    c->courtesy_hz        = 880;
    c->courtesy_ms        = 90;
    c->cw_id_en           = 1;
    snprintf(c->cw_id_text, sizeof(c->cw_id_text), "DE N0CALL/L");
    c->cw_id_interval_sec = 600;
    c->cw_wpm             = 20;
    c->cw_hz              = 800;

    c->allstar_enabled       = 0;
    c->allstar_allow_inbound = 1;
    c->allstar_iax_port      = 4569;
    snprintf(c->allstar_reg_server, sizeof(c->allstar_reg_server), "register.allstarlink.org");

    c->echolink_enabled   = 0;
    snprintf(c->echolink_server, sizeof(c->echolink_server), "servers.echolink.org");
    snprintf(c->echolink_location, sizeof(c->echolink_location), "LibreSDR AllStar Hotspot");
    c->echolink_max_stns  = 4;

    c->dtmf_en               = 1;
    c->dtmf_mute_audio       = 1;
    c->dtmf_allow_connect    = 1;
    c->dtmf_allow_disconnect = 1;
    c->dtmf_allow_status     = 1;
    c->dtmf_allow_parrot     = 1;
    c->dtmf_allow_cwid       = 1;

    // Seed helpful SHARI-style default DTMF macros
    c->macro_cnt = 4;
    snprintf(c->macros[0].code, sizeof(c->macros[0].code), "*51");
    snprintf(c->macros[0].label, sizeof(c->macros[0].label), "Disconnect All Links");
    snprintf(c->macros[0].action, sizeof(c->macros[0].action), "disconnect_all");
    c->macros[0].enabled = 1;

    snprintf(c->macros[1].code, sizeof(c->macros[1].code), "*52");
    snprintf(c->macros[1].label, sizeof(c->macros[1].label), "RF Audio Parrot Check");
    snprintf(c->macros[1].action, sizeof(c->macros[1].action), "parrot_test");
    c->macros[1].enabled = 1;

    snprintf(c->macros[2].code, sizeof(c->macros[2].code), "*53");
    snprintf(c->macros[2].label, sizeof(c->macros[2].label), "Send Hardware CW ID");
    snprintf(c->macros[2].action, sizeof(c->macros[2].action), "cw_id");
    c->macros[2].enabled = 1;

    snprintf(c->macros[3].code, sizeof(c->macros[3].code), "*54");
    snprintf(c->macros[3].label, sizeof(c->macros[3].label), "Switch to WWARA 1.25m SNP 1");
    snprintf(c->macros[3].action, sizeof(c->macros[3].action), "switch_preset");
    snprintf(c->macros[3].target, sizeof(c->macros[3].target), "1");
    c->macros[3].enabled = 1;

    // Seed official WWARA 2m & 1.25m SNP frequency pairs (calling & voice simplex omitted)
    c->preset_cnt = 2;
    snprintf(c->presets[0].label, sizeof(c->presets[0].label), "WWARA 2m SNP (144.690/145.290)");
    c->presets[0].rx_freq_mhz = 144.690;
    c->presets[0].tx_freq_mhz = 145.290;
    c->presets[0].rx_ctcss_hz = 100.0;
    c->presets[0].tx_ctcss_hz = 100.0;
    c->presets[0].bw_narrow   = 0;
    snprintf(c->presets[0].sql_mode, sizeof(c->presets[0].sql_mode), "ctcss");

    snprintf(c->presets[1].label, sizeof(c->presets[1].label), "WWARA 1.25m SNP 1 (222.400/224.000)");
    c->presets[1].rx_freq_mhz = 222.400;
    c->presets[1].tx_freq_mhz = 224.000;
    c->presets[1].rx_ctcss_hz = 100.0;
    c->presets[1].tx_ctcss_hz = 100.0;
    c->presets[1].bw_narrow   = 0;
    snprintf(c->presets[1].sql_mode, sizeof(c->presets[1].sql_mode), "ctcss");

    // Seed AllStar Parrot (55553) as Favorite #1 + EchoLink *ECHOTEST* (*9999)
    c->fav_cnt = 2;
    snprintf(c->favorites[0].label, sizeof(c->favorites[0].label), "AllStar Parrot (55553)");
    snprintf(c->favorites[0].network, sizeof(c->favorites[0].network), "allstar");
    snprintf(c->favorites[0].node, sizeof(c->favorites[0].node), "55553");
    snprintf(c->favorites[0].mode, sizeof(c->favorites[0].mode), "transceive");

    snprintf(c->favorites[1].label, sizeof(c->favorites[1].label), "EchoLink *ECHOTEST*");
    snprintf(c->favorites[1].network, sizeof(c->favorites[1].network), "echolink");
    snprintf(c->favorites[1].node, sizeof(c->favorites[1].node), "9999");
    snprintf(c->favorites[1].mode, sizeof(c->favorites[1].mode), "transceive");
}

static int allstar_config_save(const AllstarConfig* c) {
    char dir[256], path[300], tmp[320];
    snprintf(dir, sizeof(dir), "%s", allstar_cfg_dir());
    (void)mkdir(dir, 0700);
    snprintf(path, sizeof(path), "%s/config.json", dir);
    snprintf(tmp, sizeof(tmp), "%s/config.json.tmp", dir);

    char asl_pw_enc[320] = "", el_pw_enc[320] = "", pin_enc[160] = "";
    allstar_vault_encrypt(c->allstar_password, asl_pw_enc, sizeof(asl_pw_enc));
    allstar_vault_encrypt(c->echolink_password, el_pw_enc, sizeof(el_pw_enc));
    allstar_vault_encrypt(c->dtmf_pin, pin_enc, sizeof(pin_enc));

    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0) return -1;
    (void)fchmod(fd, 0600);
    FILE* f = fdopen(fd, "w");
    if (!f) { close(fd); return -1; }

    char e1[128], e2[128], e3[128], e4[128], e5[128], e6[128], e7[128];
    allstar_json_esc(c->rx_gain_mode, e1, sizeof(e1));
    allstar_json_esc(c->sql_mode, e2, sizeof(e2));
    allstar_json_esc(c->cw_id_text, e3, sizeof(e3));
    allstar_json_esc(c->allstar_node, e4, sizeof(e4));
    allstar_json_esc(c->allstar_callsign, e5, sizeof(e5));
    allstar_json_esc(c->allstar_reg_server, e6, sizeof(e6));
    allstar_json_esc(c->echolink_callsign, e7, sizeof(e7));

    char e8[128], e9[128], e10[128];
    allstar_json_esc(c->echolink_node, e8, sizeof(e8));
    allstar_json_esc(c->echolink_server, e9, sizeof(e9));
    allstar_json_esc(c->echolink_location, e10, sizeof(e10));

    fprintf(f,
        "{\n"
        "  \"rx_freq_mhz\": %.6f,\n"
        "  \"tx_freq_mhz\": %.6f,\n"
        "  \"bw_narrow\": %s,\n"
        "  \"tx_port\": %d,\n"
        "  \"rx_port\": %d,\n"
        "  \"tx_atten_db\": %.2f,\n"
        "  \"rx_gain_mode\": \"%s\",\n"
        "  \"rx_gain_db\": %d,\n"
        "  \"ppm_trim\": %.2f,\n"
        "  \"low_if_en\": %s,\n"
        "  \"simplex_rx_lo_pd\": %s,\n"
        "  \"tx_inhibit\": %s,\n"
        "  \"bench_allow_oob\": %s,\n"
        "  \"sql_mode\": \"%s\",\n"
        "  \"rssi_open_th\": %d,\n"
        "  \"rssi_close_th\": %d,\n"
        "  \"noise_open_th\": %d,\n"
        "  \"noise_close_th\": %d,\n"
        "  \"rx_ctcss_hz\": %.1f,\n"
        "  \"tx_ctcss_hz\": %.1f,\n"
        "  \"rx_dcs_code\": %d,\n"
        "  \"tx_dcs_code\": %d,\n"
        "  \"dcs_invert\": %s,\n"
        "  \"rev_burst_en\": %s,\n"
        "  \"deemph_en\": %s,\n"
        "  \"preemph_en\": %s,\n"
        "  \"hpf_en\": %s,\n"
        "  \"rx_audio_gain\": %.2f,\n"
        "  \"tx_audio_gain\": %.2f,\n"
        "  \"tot_sec\": %d,\n"
        "  \"hang_ms\": %d,\n"
        "  \"courtesy_en\": %s,\n"
        "  \"courtesy_hz\": %d,\n"
        "  \"courtesy_ms\": %d,\n"
        "  \"cw_id_en\": %s,\n"
        "  \"cw_id_text\": \"%s\",\n"
        "  \"cw_id_interval_sec\": %d,\n"
        "  \"cw_wpm\": %d,\n"
        "  \"cw_hz\": %d,\n"
        "  \"allstar_enabled\": %s,\n"
        "  \"allstar_allow_inbound\": %s,\n"
        "  \"allstar_node\": \"%s\",\n"
        "  \"allstar_callsign\": \"%s\",\n"
        "  \"allstar_password_enc\": \"%s\",\n"
        "  \"allstar_iax_port\": %d,\n"
        "  \"allstar_reg_server\": \"%s\",\n"
        "  \"echolink_enabled\": %s,\n"
        "  \"echolink_callsign\": \"%s\",\n"
        "  \"echolink_node\": \"%s\",\n"
        "  \"echolink_password_enc\": \"%s\",\n"
        "  \"echolink_server\": \"%s\",\n"
        "  \"echolink_location\": \"%s\",\n"
        "  \"echolink_max_stns\": %d,\n"
        "  \"dtmf_en\": %s,\n"
        "  \"dtmf_mute_audio\": %s,\n"
        "  \"dtmf_allow_connect\": %s,\n"
        "  \"dtmf_allow_disconnect\": %s,\n"
        "  \"dtmf_allow_status\": %s,\n"
        "  \"dtmf_allow_parrot\": %s,\n"
        "  \"dtmf_allow_cwid\": %s,\n"
        "  \"dtmf_pin_enc\": \"%s\",\n",
        c->rx_freq_mhz, c->tx_freq_mhz, c->bw_narrow ? "true" : "false",
        c->tx_port, c->rx_port, c->tx_atten_db, e1, c->rx_gain_db, c->ppm_trim,
        c->low_if_en ? "true" : "false", c->simplex_rx_lo_pd ? "true" : "false",
        c->tx_inhibit ? "true" : "false", c->bench_allow_oob ? "true" : "false",
        e2, c->rssi_open_th, c->rssi_close_th, c->noise_open_th, c->noise_close_th,
        c->rx_ctcss_hz, c->tx_ctcss_hz, c->rx_dcs_code, c->tx_dcs_code,
        c->dcs_invert ? "true" : "false", c->rev_burst_en ? "true" : "false",
        c->deemph_en ? "true" : "false", c->preemph_en ? "true" : "false", c->hpf_en ? "true" : "false",
        c->rx_audio_gain, c->tx_audio_gain, c->tot_sec, c->hang_ms,
        c->courtesy_en ? "true" : "false", c->courtesy_hz, c->courtesy_ms,
        c->cw_id_en ? "true" : "false", e3, c->cw_id_interval_sec, c->cw_wpm, c->cw_hz,
        c->allstar_enabled ? "true" : "false", c->allstar_allow_inbound ? "true" : "false", e4, e5, asl_pw_enc, c->allstar_iax_port, e6,
        c->echolink_enabled ? "true" : "false", e7, e8, el_pw_enc, e9, e10, c->echolink_max_stns,
        c->dtmf_en ? "true" : "false", c->dtmf_mute_audio ? "true" : "false",
        c->dtmf_allow_connect ? "true" : "false", c->dtmf_allow_disconnect ? "true" : "false",
        c->dtmf_allow_status ? "true" : "false", c->dtmf_allow_parrot ? "true" : "false",
        c->dtmf_allow_cwid ? "true" : "false", pin_enc);

    // Macros array
    fprintf(f, "  \"macros\": [");
    for (int i = 0; i < c->macro_cnt && i < ALLSTAR_MAX_MACROS; ++i) {
        char mc[32], ml[96], ma[48], mt[96];
        allstar_json_esc(c->macros[i].code, mc, sizeof(mc));
        allstar_json_esc(c->macros[i].label, ml, sizeof(ml));
        allstar_json_esc(c->macros[i].action, ma, sizeof(ma));
        allstar_json_esc(c->macros[i].target, mt, sizeof(mt));
        fprintf(f, "%s{\"code\":\"%s\",\"label\":\"%s\",\"action\":\"%s\",\"target\":\"%s\",\"enabled\":%s}",
                i ? "," : "", mc, ml, ma, mt, c->macros[i].enabled ? "true" : "false");
    }
    fprintf(f, "],\n");

    // RF Presets array
    fprintf(f, "  \"presets\": [");
    for (int i = 0; i < c->preset_cnt && i < ALLSTAR_MAX_PRESETS; ++i) {
        char pl[80], ps[32];
        allstar_json_esc(c->presets[i].label, pl, sizeof(pl));
        allstar_json_esc(c->presets[i].sql_mode, ps, sizeof(ps));
        fprintf(f, "%s{\"label\":\"%s\",\"rx_freq_mhz\":%.6f,\"tx_freq_mhz\":%.6f,"
                   "\"rx_ctcss_hz\":%.1f,\"tx_ctcss_hz\":%.1f,\"rx_dcs_code\":%d,\"tx_dcs_code\":%d,"
                   "\"bw_narrow\":%s,\"sql_mode\":\"%s\"}",
                i ? "," : "", pl, c->presets[i].rx_freq_mhz, c->presets[i].tx_freq_mhz,
                c->presets[i].rx_ctcss_hz, c->presets[i].tx_ctcss_hz,
                c->presets[i].rx_dcs_code, c->presets[i].tx_dcs_code,
                c->presets[i].bw_narrow ? "true" : "false", ps);
    }
    fprintf(f, "],\n");

    // Favorites array
    fprintf(f, "  \"favorites\": [");
    for (int i = 0; i < c->fav_cnt && i < ALLSTAR_MAX_FAVORITES; ++i) {
        char fl[96], fn[32], fnd[48], fm[32];
        allstar_json_esc(c->favorites[i].label, fl, sizeof(fl));
        allstar_json_esc(c->favorites[i].network, fn, sizeof(fn));
        allstar_json_esc(c->favorites[i].node, fnd, sizeof(fnd));
        allstar_json_esc(c->favorites[i].mode, fm, sizeof(fm));
        fprintf(f, "%s{\"label\":\"%s\",\"network\":\"%s\",\"node\":\"%s\",\"mode\":\"%s\"}",
                i ? "," : "", fl, fn, fnd, fm);
    }
    fprintf(f, "]\n}\n");

    fflush(f);
    (void)fsync(fileno(f));
    fclose(f);
    return rename(tmp, path);
}

static void allstar_parse_macros_arr(const char* json, AllstarConfig* c) {
    const char* p = strstr(json, "\"macros\"");
    if (!p) return;
    p = strchr(p, '[');
    if (!p) return;
    const char* end = strchr(p, ']');
    if (!end) return;
    c->macro_cnt = 0;
    const char* cur = p + 1;
    while (cur < end && c->macro_cnt < ALLSTAR_MAX_MACROS) {
        const char* ob = strchr(cur, '{');
        if (!ob || ob >= end) break;
        const char* cb = strchr(ob, '}');
        if (!cb || cb > end) break;
        size_t len = (size_t)(cb - ob + 1);
        char obj[512];
        if (len >= sizeof(obj)) len = sizeof(obj) - 1;
        memcpy(obj, ob, len); obj[len] = '\0';
        AllstarDtmfMacro m;
        memset(&m, 0, sizeof(m));
        m.enabled = 1;
        (void)asl_jstr(obj, "code", m.code, sizeof(m.code));
        (void)asl_jstr(obj, "label", m.label, sizeof(m.label));
        (void)asl_jstr(obj, "action", m.action, sizeof(m.action));
        (void)asl_jstr(obj, "target", m.target, sizeof(m.target));
        (void)asl_jbool(obj, "enabled", &m.enabled);
        if (m.code[0] && m.action[0]) c->macros[c->macro_cnt++] = m;
        cur = cb + 1;
    }
}

static void allstar_parse_presets_arr(const char* json, AllstarConfig* c) {
    const char* p = strstr(json, "\"presets\"");
    if (!p) return;
    p = strchr(p, '[');
    if (!p) return;
    const char* end = strchr(p, ']');
    if (!end) return;
    c->preset_cnt = 0;
    const char* cur = p + 1;
    while (cur < end && c->preset_cnt < ALLSTAR_MAX_PRESETS) {
        const char* ob = strchr(cur, '{');
        if (!ob || ob >= end) break;
        const char* cb = strchr(ob, '}');
        if (!cb || cb > end) break;
        size_t len = (size_t)(cb - ob + 1);
        char obj[512];
        if (len >= sizeof(obj)) len = sizeof(obj) - 1;
        memcpy(obj, ob, len); obj[len] = '\0';
        AllstarRfPreset pr;
        memset(&pr, 0, sizeof(pr));
        snprintf(pr.sql_mode, sizeof(pr.sql_mode), "ctcss");
        (void)asl_jstr(obj, "label", pr.label, sizeof(pr.label));
        (void)asl_jdouble(obj, "rx_freq_mhz", &pr.rx_freq_mhz);
        (void)asl_jdouble(obj, "tx_freq_mhz", &pr.tx_freq_mhz);
        (void)asl_jdouble(obj, "rx_ctcss_hz", &pr.rx_ctcss_hz);
        (void)asl_jdouble(obj, "tx_ctcss_hz", &pr.tx_ctcss_hz);
        (void)asl_jint(obj, "rx_dcs_code", &pr.rx_dcs_code);
        (void)asl_jint(obj, "tx_dcs_code", &pr.tx_dcs_code);
        (void)asl_jbool(obj, "bw_narrow", &pr.bw_narrow);
        (void)asl_jstr(obj, "sql_mode", pr.sql_mode, sizeof(pr.sql_mode));
        if (allstar_freq_is_valid_rx(pr.rx_freq_mhz)) {
            if (pr.tx_freq_mhz < 70.0) pr.tx_freq_mhz = pr.rx_freq_mhz;
            c->presets[c->preset_cnt++] = pr;
        }
        cur = cb + 1;
    }
}

static void allstar_parse_favorites_arr(const char* json, AllstarConfig* c) {
    const char* p = strstr(json, "\"favorites\"");
    if (!p) return;
    p = strchr(p, '[');
    if (!p) return;
    const char* end = strchr(p, ']');
    if (!end) return;
    c->fav_cnt = 0;
    const char* cur = p + 1;
    while (cur < end && c->fav_cnt < ALLSTAR_MAX_FAVORITES) {
        const char* ob = strchr(cur, '{');
        if (!ob || ob >= end) break;
        const char* cb = strchr(ob, '}');
        if (!cb || cb > end) break;
        size_t len = (size_t)(cb - ob + 1);
        char obj[512];
        if (len >= sizeof(obj)) len = sizeof(obj) - 1;
        memcpy(obj, ob, len); obj[len] = '\0';
        AllstarFavorite fv;
        memset(&fv, 0, sizeof(fv));
        snprintf(fv.network, sizeof(fv.network), "allstar");
        snprintf(fv.mode, sizeof(fv.mode), "transceive");
        (void)asl_jstr(obj, "label", fv.label, sizeof(fv.label));
        (void)asl_jstr(obj, "network", fv.network, sizeof(fv.network));
        (void)asl_jstr(obj, "node", fv.node, sizeof(fv.node));
        (void)asl_jstr(obj, "mode", fv.mode, sizeof(fv.mode));
        if (fv.node[0]) c->favorites[c->fav_cnt++] = fv;
        cur = cb + 1;
    }
}

static void allstar_config_load(AllstarConfig* c) {
    allstar_config_defaults(c);
    char path[300];
    snprintf(path, sizeof(path), "%s/config.json", allstar_cfg_dir());
    FILE* f = fopen(path, "r");
    if (!f) return;
    char* buf = (char*)calloc(1, 32768);
    if (!buf) { fclose(f); return; }
    size_t n = fread(buf, 1, 32767, f);
    fclose(f);
    buf[n] = '\0';

    (void)asl_jdouble(buf, "rx_freq_mhz", &c->rx_freq_mhz);
    (void)asl_jdouble(buf, "tx_freq_mhz", &c->tx_freq_mhz);
    (void)asl_jbool(buf, "bw_narrow", &c->bw_narrow);
    (void)asl_jint(buf, "tx_port", &c->tx_port);
    (void)asl_jint(buf, "rx_port", &c->rx_port);
    (void)asl_jdouble(buf, "tx_atten_db", &c->tx_atten_db);
    (void)asl_jstr(buf, "rx_gain_mode", c->rx_gain_mode, sizeof(c->rx_gain_mode));
    (void)asl_jint(buf, "rx_gain_db", &c->rx_gain_db);
    (void)asl_jdouble(buf, "ppm_trim", &c->ppm_trim);
    (void)asl_jbool(buf, "low_if_en", &c->low_if_en);
    (void)asl_jbool(buf, "simplex_rx_lo_pd", &c->simplex_rx_lo_pd);
    (void)asl_jbool(buf, "tx_inhibit", &c->tx_inhibit);
    (void)asl_jbool(buf, "bench_allow_oob", &c->bench_allow_oob);
    (void)asl_jstr(buf, "sql_mode", c->sql_mode, sizeof(c->sql_mode));
    (void)asl_jint(buf, "rssi_open_th", &c->rssi_open_th);
    (void)asl_jint(buf, "rssi_close_th", &c->rssi_close_th);
    (void)asl_jint(buf, "noise_open_th", &c->noise_open_th);
    (void)asl_jint(buf, "noise_close_th", &c->noise_close_th);
    (void)asl_jdouble(buf, "rx_ctcss_hz", &c->rx_ctcss_hz);
    (void)asl_jdouble(buf, "tx_ctcss_hz", &c->tx_ctcss_hz);
    (void)asl_jint(buf, "rx_dcs_code", &c->rx_dcs_code);
    (void)asl_jint(buf, "tx_dcs_code", &c->tx_dcs_code);
    (void)asl_jbool(buf, "dcs_invert", &c->dcs_invert);
    (void)asl_jbool(buf, "rev_burst_en", &c->rev_burst_en);
    (void)asl_jbool(buf, "deemph_en", &c->deemph_en);
    (void)asl_jbool(buf, "preemph_en", &c->preemph_en);
    (void)asl_jbool(buf, "hpf_en", &c->hpf_en);
    (void)asl_jdouble(buf, "rx_audio_gain", &c->rx_audio_gain);
    (void)asl_jdouble(buf, "tx_audio_gain", &c->tx_audio_gain);
    (void)asl_jint(buf, "tot_sec", &c->tot_sec);
    (void)asl_jint(buf, "hang_ms", &c->hang_ms);
    (void)asl_jbool(buf, "courtesy_en", &c->courtesy_en);
    (void)asl_jint(buf, "courtesy_hz", &c->courtesy_hz);
    (void)asl_jint(buf, "courtesy_ms", &c->courtesy_ms);
    (void)asl_jbool(buf, "cw_id_en", &c->cw_id_en);
    (void)asl_jstr(buf, "cw_id_text", c->cw_id_text, sizeof(c->cw_id_text));
    (void)asl_jint(buf, "cw_id_interval_sec", &c->cw_id_interval_sec);
    (void)asl_jint(buf, "cw_wpm", &c->cw_wpm);
    (void)asl_jint(buf, "cw_hz", &c->cw_hz);

    (void)asl_jbool(buf, "allstar_enabled", &c->allstar_enabled);
    (void)asl_jbool(buf, "allstar_allow_inbound", &c->allstar_allow_inbound);
    (void)asl_jstr(buf, "allstar_node", c->allstar_node, sizeof(c->allstar_node));
    (void)asl_jstr(buf, "allstar_callsign", c->allstar_callsign, sizeof(c->allstar_callsign));
    (void)asl_jint(buf, "allstar_iax_port", &c->allstar_iax_port);
    (void)asl_jstr(buf, "allstar_reg_server", c->allstar_reg_server, sizeof(c->allstar_reg_server));
    char enc[320] = "";
    if (asl_jstr(buf, "allstar_password_enc", enc, sizeof(enc)) == 0 && enc[0]) {
        allstar_vault_decrypt(enc, c->allstar_password, sizeof(c->allstar_password));
    }

    (void)asl_jbool(buf, "echolink_enabled", &c->echolink_enabled);
    (void)asl_jstr(buf, "echolink_callsign", c->echolink_callsign, sizeof(c->echolink_callsign));
    (void)asl_jstr(buf, "echolink_node", c->echolink_node, sizeof(c->echolink_node));
    (void)asl_jstr(buf, "echolink_server", c->echolink_server, sizeof(c->echolink_server));
    (void)asl_jstr(buf, "echolink_location", c->echolink_location, sizeof(c->echolink_location));
    (void)asl_jint(buf, "echolink_max_stns", &c->echolink_max_stns);
    enc[0] = '\0';
    if (asl_jstr(buf, "echolink_password_enc", enc, sizeof(enc)) == 0 && enc[0]) {
        allstar_vault_decrypt(enc, c->echolink_password, sizeof(c->echolink_password));
    }

    (void)asl_jbool(buf, "dtmf_en", &c->dtmf_en);
    (void)asl_jbool(buf, "dtmf_mute_audio", &c->dtmf_mute_audio);
    (void)asl_jbool(buf, "dtmf_allow_connect", &c->dtmf_allow_connect);
    (void)asl_jbool(buf, "dtmf_allow_disconnect", &c->dtmf_allow_disconnect);
    (void)asl_jbool(buf, "dtmf_allow_status", &c->dtmf_allow_status);
    (void)asl_jbool(buf, "dtmf_allow_parrot", &c->dtmf_allow_parrot);
    (void)asl_jbool(buf, "dtmf_allow_cwid", &c->dtmf_allow_cwid);
    enc[0] = '\0';
    if (asl_jstr(buf, "dtmf_pin_enc", enc, sizeof(enc)) == 0 && enc[0]) {
        allstar_vault_decrypt(enc, c->dtmf_pin, sizeof(c->dtmf_pin));
    }

    allstar_parse_macros_arr(buf, c);
    allstar_parse_presets_arr(buf, c);
    allstar_parse_favorites_arr(buf, c);
    free(buf);
}

// Serialize config to JSON with ALL passwords/PINs strictly REDACTED!
static void allstar_config_to_safe_json(const AllstarConfig* c, char* out, size_t sz) {
    char e1[128], e2[128], e3[128], e4[128], e5[128], e6[128], e7[128], e8[128], e9[128], e10[128];
    allstar_json_esc(c->rx_gain_mode, e1, sizeof(e1));
    allstar_json_esc(c->sql_mode, e2, sizeof(e2));
    allstar_json_esc(c->cw_id_text, e3, sizeof(e3));
    allstar_json_esc(c->allstar_node, e4, sizeof(e4));
    allstar_json_esc(c->allstar_callsign, e5, sizeof(e5));
    allstar_json_esc(c->allstar_reg_server, e6, sizeof(e6));
    allstar_json_esc(c->echolink_callsign, e7, sizeof(e7));
    allstar_json_esc(c->echolink_node, e8, sizeof(e8));
    allstar_json_esc(c->echolink_server, e9, sizeof(e9));
    allstar_json_esc(c->echolink_location, e10, sizeof(e10));

    size_t pos = 0;
    pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0,
        "{\"ok\":true,"
        "\"rx_freq_mhz\":%.6f,\"tx_freq_mhz\":%.6f,\"bw_narrow\":%s,"
        "\"tx_port\":%d,\"rx_port\":%d,\"tx_atten_db\":%.2f,"
        "\"rx_gain_mode\":\"%s\",\"rx_gain_db\":%d,\"ppm_trim\":%.2f,"
        "\"low_if_en\":%s,\"simplex_rx_lo_pd\":%s,"
        "\"tx_inhibit\":%s,\"bench_allow_oob\":%s,"
        "\"sql_mode\":\"%s\",\"rssi_open_th\":%d,\"rssi_close_th\":%d,"
        "\"noise_open_th\":%d,\"noise_close_th\":%d,"
        "\"rx_ctcss_hz\":%.1f,\"tx_ctcss_hz\":%.1f,\"rx_dcs_code\":%d,\"tx_dcs_code\":%d,"
        "\"dcs_invert\":%s,\"rev_burst_en\":%s,\"deemph_en\":%s,\"preemph_en\":%s,\"hpf_en\":%s,"
        "\"rx_audio_gain\":%.2f,\"tx_audio_gain\":%.2f,"
        "\"tot_sec\":%d,\"hang_ms\":%d,\"courtesy_en\":%s,\"courtesy_hz\":%d,\"courtesy_ms\":%d,"
        "\"cw_id_en\":%s,\"cw_id_text\":\"%s\",\"cw_id_interval_sec\":%d,\"cw_wpm\":%d,\"cw_hz\":%d,"
        "\"allstar_enabled\":%s,\"allstar_allow_inbound\":%s,\"allstar_node\":\"%s\",\"allstar_callsign\":\"%s\","
        "\"has_allstar_password\":%s,\"allstar_iax_port\":%d,\"allstar_reg_server\":\"%s\","
        "\"echolink_enabled\":%s,\"echolink_callsign\":\"%s\",\"echolink_node\":\"%s\","
        "\"has_echolink_password\":%s,\"echolink_server\":\"%s\",\"echolink_location\":\"%s\",\"echolink_max_stns\":%d,"
        "\"dtmf_en\":%s,\"dtmf_mute_audio\":%s,\"dtmf_allow_connect\":%s,\"dtmf_allow_disconnect\":%s,"
        "\"dtmf_allow_status\":%s,\"dtmf_allow_parrot\":%s,\"dtmf_allow_cwid\":%s,\"has_dtmf_pin\":%s,"
        "\"macros\":[",
        c->rx_freq_mhz, c->tx_freq_mhz, c->bw_narrow ? "true" : "false",
        c->tx_port, c->rx_port, c->tx_atten_db, e1, c->rx_gain_db, c->ppm_trim,
        c->low_if_en ? "true" : "false", c->simplex_rx_lo_pd ? "true" : "false",
        c->tx_inhibit ? "true" : "false", c->bench_allow_oob ? "true" : "false",
        e2, c->rssi_open_th, c->rssi_close_th, c->noise_open_th, c->noise_close_th,
        c->rx_ctcss_hz, c->tx_ctcss_hz, c->rx_dcs_code, c->tx_dcs_code,
        c->dcs_invert ? "true" : "false", c->rev_burst_en ? "true" : "false",
        c->deemph_en ? "true" : "false", c->preemph_en ? "true" : "false", c->hpf_en ? "true" : "false",
        c->rx_audio_gain, c->tx_audio_gain,
        c->tot_sec, c->hang_ms, c->courtesy_en ? "true" : "false", c->courtesy_hz, c->courtesy_ms,
        c->cw_id_en ? "true" : "false", e3, c->cw_id_interval_sec, c->cw_wpm, c->cw_hz,
        c->allstar_enabled ? "true" : "false", c->allstar_allow_inbound ? "true" : "false", e4, e5,
        c->allstar_password[0] ? "true" : "false", c->allstar_iax_port, e6,
        c->echolink_enabled ? "true" : "false", e7, e8,
        c->echolink_password[0] ? "true" : "false", e9, e10, c->echolink_max_stns,
        c->dtmf_en ? "true" : "false", c->dtmf_mute_audio ? "true" : "false",
        c->dtmf_allow_connect ? "true" : "false", c->dtmf_allow_disconnect ? "true" : "false",
        c->dtmf_allow_status ? "true" : "false", c->dtmf_allow_parrot ? "true" : "false",
        c->dtmf_allow_cwid ? "true" : "false", c->dtmf_pin[0] ? "true" : "false");

    for (int i = 0; i < c->macro_cnt && i < ALLSTAR_MAX_MACROS; ++i) {
        char mc[32], ml[96], ma[48], mt[96];
        allstar_json_esc(c->macros[i].code, mc, sizeof(mc));
        allstar_json_esc(c->macros[i].label, ml, sizeof(ml));
        allstar_json_esc(c->macros[i].action, ma, sizeof(ma));
        allstar_json_esc(c->macros[i].target, mt, sizeof(mt));
        pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0,
            "%s{\"code\":\"%s\",\"label\":\"%s\",\"action\":\"%s\",\"target\":\"%s\",\"enabled\":%s}",
            i ? "," : "", mc, ml, ma, mt, c->macros[i].enabled ? "true" : "false");
    }
    pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0, "],\"presets\":[");
    for (int i = 0; i < c->preset_cnt && i < ALLSTAR_MAX_PRESETS; ++i) {
        char pl[80], ps[32];
        allstar_json_esc(c->presets[i].label, pl, sizeof(pl));
        allstar_json_esc(c->presets[i].sql_mode, ps, sizeof(ps));
        pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0,
            "%s{\"label\":\"%s\",\"rx_freq_mhz\":%.6f,\"tx_freq_mhz\":%.6f,"
            "\"rx_ctcss_hz\":%.1f,\"tx_ctcss_hz\":%.1f,\"rx_dcs_code\":%d,\"tx_dcs_code\":%d,"
            "\"bw_narrow\":%s,\"sql_mode\":\"%s\"}",
            i ? "," : "", pl, c->presets[i].rx_freq_mhz, c->presets[i].tx_freq_mhz,
            c->presets[i].rx_ctcss_hz, c->presets[i].tx_ctcss_hz,
            c->presets[i].rx_dcs_code, c->presets[i].tx_dcs_code,
            c->presets[i].bw_narrow ? "true" : "false", ps);
    }
    pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0, "],\"favorites\":[");
    for (int i = 0; i < c->fav_cnt && i < ALLSTAR_MAX_FAVORITES; ++i) {
        char fl[96], fn[32], fnd[48], fm[32];
        allstar_json_esc(c->favorites[i].label, fl, sizeof(fl));
        allstar_json_esc(c->favorites[i].network, fn, sizeof(fn));
        allstar_json_esc(c->favorites[i].node, fnd, sizeof(fnd));
        allstar_json_esc(c->favorites[i].mode, fm, sizeof(fm));
        pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0,
            "%s{\"label\":\"%s\",\"network\":\"%s\",\"node\":\"%s\",\"mode\":\"%s\"}",
            i ? "," : "", fl, fn, fnd, fm);
    }
    snprintf(out + pos, (pos < sz) ? (sz - pos) : 0, "]}");
}

#endif // ALLSTAR_CONFIG_H

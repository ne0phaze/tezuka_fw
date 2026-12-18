// dvbt_devname.h - the board's friendly device name for the DVB-T daemons
//
// The Dashboard's Operator page sets it (u-boot env device_name); api_controller.sh
// writes the name in use (the env value, or a default such as LibreSDR-3A7F) to
// /tmp/device_name. This reads that file, keeps only the characters the Dashboard
// allows (letters, digits, space . _ - ( ) # +, so the result is always safe inside
// JSON and XML), and falls back to the hostname while the file does not exist yet.
#ifndef DVBT_DEVNAME_H
#define DVBT_DEVNAME_H

#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define DVBT_DEVNAME_FILE "/tmp/device_name"
#define DVBT_DEVNAME_MAX  32

static inline int dvbt_devname_char_ok(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
           c == ' ' || c == '.' || c == '_' || c == '-' || c == '(' || c == ')' || c == '#' || c == '+';
}

// out: at least DVBT_DEVNAME_MAX + 1 bytes. Returns 1 when the name came from the file.
static inline int dvbt_device_name(char* out, size_t sz) {
    char buf[96] = "";
    size_t n = 0;
    FILE* f = fopen(DVBT_DEVNAME_FILE, "r");
    if (f) {
        if (!fgets(buf, sizeof(buf), f)) buf[0] = '\0';
        fclose(f);
    }
    for (const char* p = buf; *p && n + 1 < sz && n < DVBT_DEVNAME_MAX; ++p)
        if (dvbt_devname_char_ok(*p)) out[n++] = *p;
    while (n > 0 && out[n - 1] == ' ') --n;
    out[n] = '\0';
    if (n > 0) return 1;
    char host[64] = "";
    gethostname(host, sizeof(host) - 1);
    for (const char* p = host; *p && n + 1 < sz && n < DVBT_DEVNAME_MAX; ++p)
        if (dvbt_devname_char_ok(*p)) out[n++] = *p;
    out[n] = '\0';
    if (n == 0 && sz > 6) snprintf(out, sz, "Tezuka");
    return 0;
}

#endif // DVBT_DEVNAME_H

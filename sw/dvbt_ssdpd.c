// ============================================================================
// LibreSDR DVB-T device discovery daemon: SSDP (UPnP 1.1) + DNS-SD (avahi)
// ============================================================================
// Lets client apps (Windows, macOS, iOS, Android, Linux) find the board on the
// LAN without knowing its IP address. See docs/API.md section 8.
//
//   SSDP  : UDP 239.255.255.250:1900. Sends NOTIFY ssdp:alive at start-up and
//           every announce interval, ssdp:byebye on exit, and answers M-SEARCH
//           (multicast or unicast) for:
//             ssdp:all, upnp:rootdevice, uuid:<uuid>,
//             urn:schemas-tezuka-dvbt:device:DvbtTransceiver:1,
//             urn:schemas-tezuka-dvbt:service:DvbtRx:1,
//             urn:schemas-tezuka-dvbt:service:DvbtTx:1
//           Only requests from the same IPv4 subnet as the receiving interface
//           are answered (no off-link reflection / amplification).
//   HTTP  : :8087  GET /description.xml  (UPnP device description)
//                  GET /device.json      (app-friendly capabilities summary)
//   DNS-SD: writes /etc/avahi/services/tezuka-dvbt.service (_tezuka-dvbt._tcp,
//           port 8087) and SIGHUPs avahi-daemon, if avahi is present.
//
// No secrets are ever published: only whether login/pairing is enabled and
// where the auth/pairing endpoints are (/api/pair, /api/pair/status, /pair,
// and /api/auth/login, /api/auth/status).
//
// Build (ARM): arm-linux-gnueabihf-gcc -O2 -static -Wall -Wextra -Werror
//                  sw/dvbt_ssdpd.c -o sw/dvbt_ssdpd_arm   (or: make arm)
// ============================================================================

#define _GNU_SOURCE
#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/utsname.h>
#include <time.h>
#include <unistd.h>

#include "dvbt_devname.h"

#define SSDP_ADDR "239.255.255.250"
#define SSDP_PORT 1900
#define DEV_TYPE  "urn:schemas-tezuka-dvbt:device:DvbtTransceiver:1"
#define SVC_RX    "urn:schemas-tezuka-dvbt:service:DvbtRx:1"
#define SVC_TX    "urn:schemas-tezuka-dvbt:service:DvbtTx:1"
#define DVBT_SW_VERSION "1.12.0"
#define MAX_IF 16

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

static struct {
    char cfg_dir[200];
    int  http_port;
    int  announce_s;
    int  max_age;
    int  allow_loopback;   // testing: also serve 127.0.0.0/8
    char name_override[96];
    char avahi_dir[200];
    int  rx_port, tx_port;
} O = {"/boot/dvbt", 8087, 300, 1800, 0, "", "/etc/avahi/services", 8088, 8089};

static char g_uuid[48];      // without "uuid:" prefix
static unsigned g_bootid = 1;
static char g_server[160];

typedef struct {
    char     name[IF_NAMESIZE];
    int      index;
    struct in_addr addr, mask;
} Iface;

static Iface g_if[MAX_IF];
static int g_nif = 0;

// ---------------------------------------------------------------------------
static double now_mono(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

static int read_line_file(const char* path, char* out, size_t sz) {
    FILE* f = fopen(path, "r");
    if (!f) return -1;
    if (!fgets(out, (int)sz, f)) { fclose(f); return -1; }
    fclose(f);
    out[strcspn(out, "\r\n")] = '\0';
    return 0;
}

// Keep printable ASCII only and escape for XML/JSON by dropping risky chars.
static void sanitize(const char* in, char* out, size_t sz) {
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 1 < sz; ++i) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 0x20 && c < 0x7F && c != '"' && c != '\\' && c != '<' && c != '>' && c != '&')
            out[j++] = (char)c;
    }
    out[j] = '\0';
}

static void scan_ifaces(void) {
    struct ifaddrs* ifa = NULL;
    g_nif = 0;
    if (getifaddrs(&ifa) != 0) return;
    for (struct ifaddrs* p = ifa; p && g_nif < MAX_IF; p = p->ifa_next) {
        if (!p->ifa_addr || p->ifa_addr->sa_family != AF_INET || !p->ifa_netmask) continue;
        if (!(p->ifa_flags & IFF_UP)) continue;
        int lo = (p->ifa_flags & IFF_LOOPBACK) != 0;
        if (lo && !O.allow_loopback) continue;
        if (!lo && !(p->ifa_flags & IFF_MULTICAST)) continue;
        Iface* f = &g_if[g_nif++];
        snprintf(f->name, sizeof(f->name), "%s", p->ifa_name);
        f->index = (int)if_nametoindex(p->ifa_name);
        f->addr = ((struct sockaddr_in*)p->ifa_addr)->sin_addr;
        f->mask = ((struct sockaddr_in*)p->ifa_netmask)->sin_addr;
    }
    freeifaddrs(ifa);
}

static const Iface* iface_for_local(struct in_addr local) {
    for (int i = 0; i < g_nif; ++i)
        if (g_if[i].addr.s_addr == local.s_addr) return &g_if[i];
    return NULL;
}

static const Iface* iface_for_peer(struct in_addr peer) {
    for (int i = 0; i < g_nif; ++i)
        if ((g_if[i].addr.s_addr & g_if[i].mask.s_addr) == (peer.s_addr & g_if[i].mask.s_addr)) return &g_if[i];
    return NULL;
}

// ---------------------------------------------------------------------------
static void load_identity(void) {
    char p[300];
    snprintf(p, sizeof(p), "%s/device_uuid", O.cfg_dir);
    if (read_line_file(p, g_uuid, sizeof(g_uuid)) != 0 || strlen(g_uuid) != 36) {
        // Stable per board: derive from the first Ethernet-like MAC address.
        uint8_t mac[6] = {0};
        int have = 0;
        int s = socket(AF_INET, SOCK_DGRAM, 0);
        struct ifaddrs* ifa = NULL;
        if (s >= 0 && getifaddrs(&ifa) == 0) {
            for (struct ifaddrs* q = ifa; q && !have; q = q->ifa_next) {
                if (!q->ifa_name || (q->ifa_flags & IFF_LOOPBACK)) continue;
                struct ifreq r;
                memset(&r, 0, sizeof(r));
                snprintf(r.ifr_name, sizeof(r.ifr_name), "%s", q->ifa_name);
                if (ioctl(s, SIOCGIFHWADDR, &r) == 0) {
                    memcpy(mac, r.ifr_hwaddr.sa_data, 6);
                    if (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) have = 1;
                }
            }
            freeifaddrs(ifa);
        }
        if (s >= 0) close(s);
        if (!have) {
            int rf = open("/dev/urandom", O_RDONLY);
            if (rf >= 0) { if (read(rf, mac, 6) != 6) mac[0] = 0x02; close(rf); }
        }
        snprintf(g_uuid, sizeof(g_uuid), "d7b7d7b7-0000-1000-8000-%02x%02x%02x%02x%02x%02x",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        FILE* f = fopen(p, "w");
        if (f) { fprintf(f, "%s\n", g_uuid); fclose(f); }
    }
    char b[32];
    snprintf(p, sizeof(p), "%s/ssdp_bootid", O.cfg_dir);
    if (read_line_file(p, b, sizeof(b)) == 0) g_bootid = (unsigned)strtoul(b, NULL, 10) + 1U;
    if (g_bootid == 0 || g_bootid > 0x7FFFFFFFU) g_bootid = 1;
    FILE* f = fopen(p, "w");
    if (f) { fprintf(f, "%u\n", g_bootid); fclose(f); }

    struct utsname u;
    if (uname(&u) == 0)
        snprintf(g_server, sizeof(g_server), "Linux/%.40s UPnP/1.1 TezukaDVBT/%s", u.release, DVBT_SW_VERSION);
    else
        snprintf(g_server, sizeof(g_server), "Linux UPnP/1.1 TezukaDVBT/%s", DVBT_SW_VERSION);
}

// Minimal JSON lookups for the small flat files the TX daemon writes
// (operator.json, auth.json). Returns 0 when the key is found.
static int read_small_file(const char* path, char* buf, size_t sz) {
    FILE* f = fopen(path, "r");
    if (!f) return -1;
    size_t n = fread(buf, 1, sz - 1, f);
    fclose(f);
    buf[n] = '\0';
    return 0;
}

static const char* json_value(const char* b, const char* k) {
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat);
    if (!p) return NULL;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t') p++;
    if (*p != ':') return NULL;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static int json_str(const char* b, const char* k, char* out, size_t sz) {
    const char* p = json_value(b, k);
    if (!p || *p != '"') return -1;
    p++;
    size_t j = 0;
    while (*p && *p != '"' && j + 1 < sz) out[j++] = *p++;
    out[j] = '\0';
    return 0;
}

static int json_bool(const char* b, const char* k, int* out) {
    const char* p = json_value(b, k);
    if (!p) return -1;
    if (strncmp(p, "true", 4) == 0) { *out = 1; return 0; }
    if (strncmp(p, "false", 5) == 0) { *out = 0; return 0; }
    return -1;
}

// Station callsign: the operator profile (operator.json, set from the dashboard's
// Initial Station Setup) is authoritative, as in dvbt_tx_daemon; tx_callsign.txt
// is only the legacy fallback when no profile exists.
static void station_callsign(char* out, size_t sz) {
    char p[300], buf[512], cs[64] = "";
    out[0] = '\0';
    snprintf(p, sizeof(p), "%s/operator.json", O.cfg_dir);
    if (read_small_file(p, buf, sizeof(buf)) == 0 &&
        json_str(buf, "callsign", cs, sizeof(cs)) == 0 && cs[0]) {
        sanitize(cs, out, sz);
        if (out[0]) return;
    }
    snprintf(p, sizeof(p), "%s/tx_callsign.txt", O.cfg_dir);
    if (read_line_file(p, cs, sizeof(cs)) == 0) sanitize(cs, out, sz);
}

// Whether the daemons require authentication (auth.json: "enabled") and
// whether device pairing is enabled (auth.json: "pairing", default true).
// Only those flags are read; nothing sensitive from auth.json is published.
static int auth_enabled(void) {
    char p[300], buf[512];
    int en = 0;
    snprintf(p, sizeof(p), "%s/auth.json", O.cfg_dir);
    if (read_small_file(p, buf, sizeof(buf)) == 0) (void)json_bool(buf, "enabled", &en);
    return en;
}

static int pairing_enabled(void) {
    char p[300], buf[512];
    int pr = 1;
    snprintf(p, sizeof(p), "%s/auth.json", O.cfg_dir);
    if (read_small_file(p, buf, sizeof(buf)) == 0) (void)json_bool(buf, "pairing", &pr);
    return pr;
}

static void friendly_name(char* out, size_t sz, char* callsign, size_t csz) {
    station_callsign(callsign, csz);
    if (O.name_override[0]) { sanitize(O.name_override, out, sz); return; }
    char dn[DVBT_DEVNAME_MAX + 1];
    if (dvbt_device_name(dn, sizeof(dn))) { snprintf(out, sz, "%s", dn); return; }
    char host[64] = "libresdr";
    gethostname(host, sizeof(host) - 1);
    char h2[64];
    sanitize(host, h2, sizeof(h2));
    if (callsign[0]) snprintf(out, sz, "%s DVB-T (%s)", callsign, h2);
    else snprintf(out, sz, "LibreSDR DVB-T (%s)", h2);
}

static int port_open(int port) {
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return 0;
    fcntl(s, F_SETFL, O_NONBLOCK);
    struct sockaddr_in a = {0};
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    int ok = 0;
    if (connect(s, (struct sockaddr*)&a, sizeof(a)) == 0) ok = 1;
    else if (errno == EINPROGRESS) {
        struct pollfd pf = {.fd = s, .events = POLLOUT};
        if (poll(&pf, 1, 200) == 1) {
            int err = 0; socklen_t l = sizeof(err);
            getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &l);
            ok = (err == 0);
        }
    }
    close(s);
    return ok;
}

// ---------------------------------------------------------------------------
// SSDP messages
// ---------------------------------------------------------------------------
static void http_date(char* out, size_t sz) {
    time_t t = time(NULL);
    struct tm g;
    gmtime_r(&t, &g);
    strftime(out, sz, "%a, %d %b %Y %H:%M:%S GMT", &g);
}

static void usn_for(const char* nt, char* out, size_t sz) {
    if (strncmp(nt, "uuid:", 5) == 0) snprintf(out, sz, "uuid:%s", g_uuid);
    else snprintf(out, sz, "uuid:%s::%s", g_uuid, nt);
}

static void send_notify(int sock, const Iface* f, const char* nt, int alive) {
    char loc[96], usn[160], msg[1024];
    snprintf(loc, sizeof(loc), "http://%s:%d/description.xml", inet_ntoa(f->addr), O.http_port);
    usn_for(nt, usn, sizeof(usn));
    int n;
    if (alive) {
        n = snprintf(msg, sizeof(msg),
                     "NOTIFY * HTTP/1.1\r\nHOST: " SSDP_ADDR ":1900\r\nCACHE-CONTROL: max-age=%d\r\n"
                     "LOCATION: %s\r\nNT: %s\r\nNTS: ssdp:alive\r\nSERVER: %s\r\nUSN: %s\r\n"
                     "BOOTID.UPNP.ORG: %u\r\nCONFIGID.UPNP.ORG: 1\r\n"
                     "X-DVBT-DEVICE-JSON: http://%s:%d/device.json\r\n\r\n",
                     O.max_age, loc, nt, g_server, usn, g_bootid, inet_ntoa(f->addr), O.http_port);
    } else {
        n = snprintf(msg, sizeof(msg),
                     "NOTIFY * HTTP/1.1\r\nHOST: " SSDP_ADDR ":1900\r\nNT: %s\r\nNTS: ssdp:byebye\r\n"
                     "USN: %s\r\nBOOTID.UPNP.ORG: %u\r\nCONFIGID.UPNP.ORG: 1\r\n\r\n", nt, usn, g_bootid);
    }
    struct in_addr ifa = f->addr;
    setsockopt(sock, IPPROTO_IP, IP_MULTICAST_IF, &ifa, sizeof(ifa));
    struct sockaddr_in dst = {0};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(SSDP_PORT);
    inet_pton(AF_INET, SSDP_ADDR, &dst.sin_addr);
    if (n > 0 && (size_t)n < sizeof(msg))
        (void)sendto(sock, msg, (size_t)n, 0, (struct sockaddr*)&dst, sizeof(dst));
}

static void notify_all(int sock, int alive) {
    char uu[64];
    snprintf(uu, sizeof(uu), "uuid:%s", g_uuid);
    const char* nts[] = {"upnp:rootdevice", uu, DEV_TYPE, SVC_RX, SVC_TX};
    for (int i = 0; i < g_nif; ++i) {
        if (g_if[i].addr.s_addr == htonl(INADDR_LOOPBACK) && !O.allow_loopback) continue;
        for (size_t k = 0; k < sizeof(nts) / sizeof(nts[0]); ++k) send_notify(sock, &g_if[i], nts[k], alive);
    }
}

static void send_response(int sock, const struct sockaddr_in* to, const Iface* f, const char* st) {
    char date[64], usn[160], msg[1024];
    http_date(date, sizeof(date));
    usn_for(st, usn, sizeof(usn));
    int n = snprintf(msg, sizeof(msg),
                     "HTTP/1.1 200 OK\r\nCACHE-CONTROL: max-age=%d\r\nDATE: %s\r\nEXT:\r\n"
                     "LOCATION: http://%s:%d/description.xml\r\nSERVER: %s\r\nST: %s\r\nUSN: %s\r\n"
                     "BOOTID.UPNP.ORG: %u\r\nCONFIGID.UPNP.ORG: 1\r\n"
                     "X-DVBT-DEVICE-JSON: http://%s:%d/device.json\r\n\r\n",
                     O.max_age, date, inet_ntoa(f->addr), O.http_port, g_server, st, usn, g_bootid,
                     inet_ntoa(f->addr), O.http_port);
    if (n > 0 && (size_t)n < sizeof(msg))
        (void)sendto(sock, msg, (size_t)n, 0, (const struct sockaddr*)to, sizeof(*to));
}

static int header_value(const char* msg, const char* name, char* out, size_t sz) {
    size_t nl = strlen(name);
    const char* p = msg;
    while ((p = strstr(p, "\r\n")) != NULL) {
        p += 2;
        if (strncasecmp(p, name, nl) == 0 && p[nl] == ':') {
            const char* v = p + nl + 1;
            while (*v == ' ' || *v == '\t') v++;
            size_t n = strcspn(v, "\r\n");
            if (n >= sz) n = sz - 1;
            memcpy(out, v, n);
            out[n] = '\0';
            while (n > 0 && (out[n - 1] == ' ' || out[n - 1] == '\t')) out[--n] = '\0';
            return 0;
        }
    }
    return -1;
}

// Requested type matches ours if the URN prefix is equal and the requested
// version is <= the version we implement (UPnP Device Architecture 1.1 1.3.2).
static int urn_match(const char* req, const char* ours) {
    const char* rc = strrchr(req, ':');
    const char* oc = strrchr(ours, ':');
    if (!rc || !oc || (rc - req) != (oc - ours) || strncmp(req, ours, (size_t)(rc - req)) != 0) return 0;
    char* ep = NULL;
    long rv = strtol(rc + 1, &ep, 10);
    if (!ep || ep == rc + 1 || *ep != '\0') return 0;
    long ov = strtol(oc + 1, NULL, 10);
    return rv >= 1 && rv <= ov;
}

static void handle_msearch(int sock, const char* msg, const struct sockaddr_in* from, struct in_addr local) {
    if (strncmp(msg, "M-SEARCH * HTTP/1.1\r\n", 21) != 0) return;
    char man[64] = "", st[200] = "", mx[16] = "";
    if (header_value(msg, "MAN", man, sizeof(man)) != 0 || strstr(man, "ssdp:discover") == NULL) return;
    if (header_value(msg, "ST", st, sizeof(st)) != 0) return;
    (void)header_value(msg, "MX", mx, sizeof(mx));

    // Answer only on-link requesters (anti-reflection), strictly on the receiving interface's subnet.
    const Iface* f = NULL;
    if (local.s_addr != 0) {
        f = iface_for_local(local);
        if (!f || (f->addr.s_addr & f->mask.s_addr) != (from->sin_addr.s_addr & f->mask.s_addr)) return;
    } else {
        f = iface_for_peer(from->sin_addr);
        if (!f) return;
    }

    // Spread responses over a short random delay (bounded, MX may be up to 5 s)
    int mxv = atoi(mx);
    if (mxv > 0) {
        int maxms = (mxv > 1 ? 1 : mxv) * 200;
        struct timespec d = {0, (long)(rand() % (maxms + 1)) * 1000000L};
        nanosleep(&d, NULL);
    }
    char uu[64];
    snprintf(uu, sizeof(uu), "uuid:%s", g_uuid);
    if (strcmp(st, "ssdp:all") == 0) {
        const char* all[] = {"upnp:rootdevice", uu, DEV_TYPE, SVC_RX, SVC_TX};
        for (size_t k = 0; k < sizeof(all) / sizeof(all[0]); ++k) send_response(sock, from, f, all[k]);
    } else if (strcmp(st, "upnp:rootdevice") == 0) {
        send_response(sock, from, f, "upnp:rootdevice");
    } else if (strcasecmp(st, uu) == 0) {
        send_response(sock, from, f, uu);
    } else if (urn_match(st, DEV_TYPE)) {
        send_response(sock, from, f, DEV_TYPE);
    } else if (urn_match(st, SVC_RX)) {
        send_response(sock, from, f, SVC_RX);
    } else if (urn_match(st, SVC_TX)) {
        send_response(sock, from, f, SVC_TX);
    }
}

// ---------------------------------------------------------------------------
// HTTP: /description.xml and /device.json
// ---------------------------------------------------------------------------
static void send_http(int fd, int code, const char* ctype, const char* body) {
    char hdr[400];
    int n = snprintf(hdr, sizeof(hdr),
                     "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
                     "Cache-Control: no-cache\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n",
                     code, code == 200 ? "OK" : "Not Found", ctype, strlen(body));
    if (n > 0 && (size_t)n < sizeof(hdr)) {
        (void)send(fd, hdr, (size_t)n, MSG_NOSIGNAL);
        (void)send(fd, body, strlen(body), MSG_NOSIGNAL);
    }
}

static void build_description(char* out, size_t sz, const char* ip) {
    char name[96], cs[48], model[96] = "LibreSDR";
    friendly_name(name, sizeof(name), cs, sizeof(cs));
    char m[96];
    if (read_line_file("/proc/device-tree/model", m, sizeof(m)) == 0) sanitize(m, model, sizeof(model));
    snprintf(out, sz,
             "<?xml version=\"1.0\"?>\n"
             "<root xmlns=\"urn:schemas-upnp-org:device-1-0\" configId=\"1\">\n"
             "  <specVersion><major>1</major><minor>1</minor></specVersion>\n"
             "  <device>\n"
             "    <deviceType>" DEV_TYPE "</deviceType>\n"
             "    <friendlyName>%s</friendlyName>\n"
             "    <manufacturer>tezuka_fw</manufacturer>\n"
             "    <manufacturerURL>https://github.com/ne0phaze/tezuka_fw</manufacturerURL>\n"
             "    <modelDescription>DVB-T 2K transceiver on Tezuka firmware</modelDescription>\n"
             "    <modelName>%s</modelName>\n"
             "    <modelNumber>%s</modelNumber>\n"
             "    <UDN>uuid:%s</UDN>\n"
             "    <presentationURL>http://%s/</presentationURL>\n"
             "    <serviceList>\n"
             "      <service><serviceType>" SVC_RX "</serviceType><serviceId>urn:tezuka-dvbt:serviceId:rx</serviceId>"
             "<SCPDURL>/device.json</SCPDURL><controlURL>http://%s:%d/api/config</controlURL><eventSubURL></eventSubURL></service>\n"
             "      <service><serviceType>" SVC_TX "</serviceType><serviceId>urn:tezuka-dvbt:serviceId:tx</serviceId>"
             "<SCPDURL>/device.json</SCPDURL><controlURL>http://%s:%d/api/tx/status</controlURL><eventSubURL></eventSubURL></service>\n"
             "    </serviceList>\n"
             "  </device>\n"
             "</root>\n",
             name, model, DVBT_SW_VERSION, g_uuid, ip, ip, O.rx_port, ip, O.tx_port);
}

static void build_device_json(char* out, size_t sz, const char* ip) {
    char name[96], cs[48], model[96] = "LibreSDR", fw[64] = "", host[64] = "";
    friendly_name(name, sizeof(name), cs, sizeof(cs));
    char m[96];
    if (read_line_file("/proc/device-tree/model", m, sizeof(m)) == 0) sanitize(m, model, sizeof(model));
    FILE* f = fopen("/etc/libiio.ini", "r");
    if (f) {
        char line[160];
        while (fgets(line, sizeof(line), f)) {
            if (strncmp(line, "fw_version=", 11) == 0) {
                line[strcspn(line, "\r\n")] = '\0';
                sanitize(line + 11, fw, sizeof(fw));
            }
        }
        fclose(f);
    }
    char h[64] = "";
    gethostname(h, sizeof(h) - 1);
    sanitize(h, host, sizeof(host));
    int rx = port_open(O.rx_port), tx = port_open(O.tx_port);
    int a_en = auth_enabled(), p_en = pairing_enabled();
    char auth_blk[512];
    if (p_en) {
        snprintf(auth_blk, sizeof(auth_blk),
                 "\"auth\":{\"type\":\"pairing\",\"enabled\":%s,\"pairing\":true,"
                 "\"pair\":\"http://%s:%d/api/pair\",\"status\":\"http://%s:%d/api/pair/status\","
                 "\"code_page\":\"http://%s:%d/pair\",\"login\":\"http://%s:%d/api/auth/login\","
                 "\"auth_status\":\"http://%s:%d/api/auth/status\","
                 "\"header\":\"Authorization: Bearer\",\"cookie\":\"dvbt_auth\"}",
                 a_en ? "true" : "false", ip, O.tx_port, ip, O.tx_port,
                 ip, O.tx_port, ip, O.tx_port, ip, O.tx_port);
    } else {
        snprintf(auth_blk, sizeof(auth_blk),
                 "\"auth\":{\"type\":\"session\",\"enabled\":%s,\"pairing\":false,"
                 "\"login\":\"http://%s:%d/api/auth/login\",\"status\":\"http://%s:%d/api/auth/status\","
                 "\"header\":\"Authorization: Bearer\",\"cookie\":\"dvbt_auth\"}",
                 a_en ? "true" : "false", ip, O.tx_port, ip, O.tx_port);
    }
    char dev_name[DVBT_DEVNAME_MAX + 1];
    dvbt_device_name(dev_name, sizeof(dev_name));
    snprintf(out, sz,
             "{\"schema\":1,\"uuid\":\"%s\",\"friendly_name\":\"%s\",\"device_name\":\"%s\",\"callsign\":\"%s\","
             "\"model\":\"%s\",\"hostname\":\"%s\",\"ip\":\"%s\",\"boot_id\":%u,"
             "\"software\":{\"dvbt\":\"%s\",\"tezuka_fw\":\"%s\"},"
             "\"services\":{"
             "\"dashboard\":{\"url\":\"http://%s/\"},"
             "\"rx\":{\"present\":%s,\"port\":%d,\"status\":\"http://%s:%d/api/status\","
             "\"config\":\"http://%s:%d/api/config\",\"stream\":\"http://%s:%d/stream.ts\",\"web\":\"http://%s/DVB-T/\"},"
             "\"tx\":{\"present\":%s,\"port\":%d,\"status\":\"http://%s:%d/api/tx/status\","
             "\"api_base\":\"http://%s:%d/api/tx/\",\"auth_header\":\"Authorization\",\"web\":\"http://%s/DVB-T/tx.html\"},"
             "\"ingest\":{\"rtmp\":\"rtmp://%s:1935/live\",\"udp\":\"udp://%s:5000\"}},"
             "%s}",
             g_uuid, name, dev_name, cs, model, host, ip, g_bootid, DVBT_SW_VERSION, fw,
             ip,
             rx ? "true" : "false", O.rx_port, ip, O.rx_port, ip, O.rx_port, ip, O.rx_port, ip,
             tx ? "true" : "false", O.tx_port, ip, O.tx_port, ip, O.tx_port, ip,
             ip, ip,
             auth_blk);
}

static void handle_http(int cfd) {
    char req[2048];
    size_t tot = 0;
    double deadline = now_mono() + 2.0;
    while (tot < sizeof(req) - 1) {
        double left = deadline - now_mono();
        if (left <= 0) break;
        struct pollfd pf = {.fd = cfd, .events = POLLIN};
        if (poll(&pf, 1, (int)(left * 1000) + 1) <= 0) break;
        ssize_t n = recv(cfd, req + tot, sizeof(req) - 1 - tot, 0);
        if (n <= 0) break;
        tot += (size_t)n;
        req[tot] = '\0';
        if (strstr(req, "\r\n\r\n")) break;
    }
    if (tot == 0) return;
    req[tot] = '\0';
    char method[8] = "", path[128] = "";
    if (sscanf(req, "%7s %127s", method, path) != 2) return;
    char* qm = strchr(path, '?');
    if (qm) *qm = '\0';
    struct sockaddr_in me;
    socklen_t ml = sizeof(me);
    getsockname(cfd, (struct sockaddr*)&me, &ml);
    char ip[32];
    snprintf(ip, sizeof(ip), "%s", inet_ntoa(me.sin_addr));
    static char body[4096];
    if (strcmp(method, "GET") != 0) { send_http(cfd, 404, "text/plain", "Not Found"); return; }
    if (strcmp(path, "/description.xml") == 0) {
        build_description(body, sizeof(body), ip);
        send_http(cfd, 200, "text/xml; charset=\"utf-8\"", body);
    } else if (strcmp(path, "/device.json") == 0) {
        build_device_json(body, sizeof(body), ip);
        send_http(cfd, 200, "application/json", body);
    } else {
        send_http(cfd, 404, "text/plain", "Not Found");
    }
}

// ---------------------------------------------------------------------------
// DNS-SD via avahi (static service file)
// ---------------------------------------------------------------------------
static void publish_avahi(void) {
    struct stat st;
    if (stat(O.avahi_dir, &st) != 0 || !S_ISDIR(st.st_mode)) return;
    char p[300], cs[48], name[96];
    friendly_name(name, sizeof(name), cs, sizeof(cs));
    snprintf(p, sizeof(p), "%s/tezuka-dvbt.service", O.avahi_dir);
    FILE* f = fopen(p, "w");
    if (!f) return;
    fprintf(f,
            "<?xml version=\"1.0\" standalone='no'?>\n"
            "<!DOCTYPE service-group SYSTEM \"avahi-service.dtd\">\n"
            "<service-group>\n"
            "  <name>%s</name>\n"
            "  <service>\n"
            "    <type>_tezuka-dvbt._tcp</type>\n"
            "    <port>%d</port>\n"
            "    <txt-record>path=/device.json</txt-record>\n"
            "    <txt-record>uuid=%s</txt-record>\n"
            "    <txt-record>rx=%d</txt-record>\n"
            "    <txt-record>tx=%d</txt-record>\n"
            "    <txt-record>ver=%s</txt-record>\n"
            "  </service>\n"
            "</service-group>\n",
            name, O.http_port, g_uuid, O.rx_port, O.tx_port, DVBT_SW_VERSION);
    fclose(f);
    char pid[32];
    if (read_line_file("/var/run/avahi-daemon/pid", pid, sizeof(pid)) == 0 && atoi(pid) > 1)
        kill((pid_t)atoi(pid), SIGHUP);
}

// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    int opt;
    while ((opt = getopt(argc, argv, "c:p:n:a:m:A:LR:T:h")) != -1) {
        switch (opt) {
            case 'c': snprintf(O.cfg_dir, sizeof(O.cfg_dir), "%s", optarg); break;
            case 'p': O.http_port = atoi(optarg); break;
            case 'n': snprintf(O.name_override, sizeof(O.name_override), "%s", optarg); break;
            case 'a': O.announce_s = atoi(optarg) < 10 ? 10 : atoi(optarg); break;
            case 'm': O.max_age = atoi(optarg) < 60 ? 60 : atoi(optarg); break;
            case 'A': snprintf(O.avahi_dir, sizeof(O.avahi_dir), "%s", optarg); break;
            case 'L': O.allow_loopback = 1; break;
            case 'R': O.rx_port = atoi(optarg); break;
            case 'T': O.tx_port = atoi(optarg); break;
            default:
                fprintf(stderr, "Usage: %s [-c /boot/dvbt] [-p 8087] [-n name] [-a announce_s] [-m max_age]\n"
                                "          [-A avahi_services_dir] [-R 8088] [-T 8089] [-L (loopback, tests)]\n", argv[0]);
                return 1;
        }
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    srand((unsigned)time(NULL) ^ (unsigned)getpid());

    load_identity();
    scan_ifaces();
    publish_avahi();

    // SSDP socket
    int us = socket(AF_INET, SOCK_DGRAM, 0);
    int one = 1;
    setsockopt(us, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    // SO_REUSEADDR (not SO_REUSEPORT): lets other SSDP listeners share :1900 for
    // multicast, while unicast M-SEARCH is never load-balanced away from us.
    setsockopt(us, IPPROTO_IP, IP_PKTINFO, &one, sizeof(one));
    unsigned char ttl = 2, loop = 1;
    setsockopt(us, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
    setsockopt(us, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
    struct sockaddr_in ua = {0};
    ua.sin_family = AF_INET;
    ua.sin_port = htons(SSDP_PORT);
    ua.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(us, (struct sockaddr*)&ua, sizeof(ua)) < 0) { perror("[ssdp] bind :1900"); return 1; }
    for (int i = 0; i < g_nif; ++i) {
        struct ip_mreq mr;
        inet_pton(AF_INET, SSDP_ADDR, &mr.imr_multiaddr);
        mr.imr_interface = g_if[i].addr;
        if (setsockopt(us, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mr, sizeof(mr)) == 0)
            fprintf(stderr, "[ssdp] listening on %s (%s)\n", g_if[i].name, inet_ntoa(g_if[i].addr));
    }

    // HTTP socket
    int hs = socket(AF_INET, SOCK_STREAM, 0);
    setsockopt(hs, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in ha = {0};
    ha.sin_family = AF_INET;
    ha.sin_port = htons((uint16_t)O.http_port);
    ha.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(hs, (struct sockaddr*)&ha, sizeof(ha)) < 0 || listen(hs, 8) < 0) {
        perror("[ssdp] http bind");
        return 1;
    }
    fprintf(stderr, "[ssdp] uuid:%s bootid=%u http=:%d\n", g_uuid, g_bootid, O.http_port);

    // Initial announcements (twice, spec recommends repeating as UDP is unreliable)
    notify_all(us, 1);
    double next_announce = now_mono() + 1.0;
    int initial_repeats = 1;
    double next_rescan = now_mono() + 30.0;

    while (!g_stop) {
        struct pollfd pf[2] = {{.fd = us, .events = POLLIN}, {.fd = hs, .events = POLLIN}};
        int pr = poll(pf, 2, 500);
        double t = now_mono();
        if (pr > 0 && (pf[0].revents & POLLIN)) {
            char buf[1500];
            struct sockaddr_in from;
            char cbuf[128];
            struct iovec iov = {.iov_base = buf, .iov_len = sizeof(buf) - 1};
            struct msghdr mh = {0};
            mh.msg_name = &from;
            mh.msg_namelen = sizeof(from);
            mh.msg_iov = &iov;
            mh.msg_iovlen = 1;
            mh.msg_control = cbuf;
            mh.msg_controllen = sizeof(cbuf);
            ssize_t n = recvmsg(us, &mh, 0);
            if (n > 0) {
                buf[n] = '\0';
                struct in_addr local = {0};
                for (struct cmsghdr* c = CMSG_FIRSTHDR(&mh); c; c = CMSG_NXTHDR(&mh, c)) {
                    if (c->cmsg_level == IPPROTO_IP && c->cmsg_type == IP_PKTINFO) {
                        struct in_pktinfo* pi = (struct in_pktinfo*)CMSG_DATA(c);
                        local = pi->ipi_spec_dst;
                    }
                }
                handle_msearch(us, buf, &from, local);
            }
        }
        if (pr > 0 && (pf[1].revents & POLLIN)) {
            int c = accept(hs, NULL, NULL);
            if (c >= 0) { handle_http(c); close(c); }
        }
        if (t >= next_rescan) {
            // Pick up new / changed interfaces (DHCP, USB gadget, Wi-Fi dongle)
            int old_n = g_nif;
            struct in_addr old[MAX_IF];
            for (int i = 0; i < old_n; ++i) old[i] = g_if[i].addr;
            scan_ifaces();
            int changed = (old_n != g_nif);
            for (int i = 0; i < g_nif; ++i) {
                int seen = 0;
                for (int k = 0; k < old_n; ++k) if (old[k].s_addr == g_if[i].addr.s_addr) seen = 1;
                if (!seen) {
                    changed = 1;
                    struct ip_mreq mr;
                    inet_pton(AF_INET, SSDP_ADDR, &mr.imr_multiaddr);
                    mr.imr_interface = g_if[i].addr;
                    setsockopt(us, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mr, sizeof(mr));
                }
            }
            if (changed) { notify_all(us, 1); publish_avahi(); }
            next_rescan = t + 30.0;
        }
        if (t >= next_announce) {
            notify_all(us, 1);
            if (initial_repeats > 0) { initial_repeats--; next_announce = t + 3.0; }
            else next_announce = t + O.announce_s;
        }
    }
    notify_all(us, 0); // ssdp:byebye
    close(us);
    close(hs);
    return 0;
}

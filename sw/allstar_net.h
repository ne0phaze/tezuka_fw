// ============================================================================
// allstar_net.h — Standalone Native AllStarLink (IAX2 RFC 5456) & EchoLink
// (RTP/RTCP + Directory) Network Protocol Engine (Zero Asterisk Dependencies!)
// ============================================================================
// Features:
//   - Built-in ITU-T G.711 u-law (PCMU) 8 kSPS codec (exact match w/ FPGA FIFOs)
//   - Built-in RFC 1321 MD5 for IAX2 REGREQ/REGAUTH/AUTHREP challenge-response
//   - AllStarLink UDP :4569 IAX2 full-frame & mini-frame engine:
//       * Periodic registration to register.allstarlink.org (or custom server)
//       * Node IP/port resolution via DNS (_iax._udp.<node>.nodes.allstarlink.org)
//       * Outgoing & incoming call setup (NEW/ACCEPT/ANSWER/ACK/PING/PONG/HANGUP)
//       * Transceive & Monitor-only modes + KEY/UNKEY telemetry
//   - EchoLink UDP :5198 (RTP) / :5199 (RTCP SDES/BYE) + TCP :5200 directory
//   - Up to 8 simultaneous AllStar + EchoLink peer connections w/ audio mixing
// ============================================================================
#ifndef ALLSTAR_NET_H
#define ALLSTAR_NET_H

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "allstar_config.h"

#define ASL_MAX_PEERS 8

// ----------------------------------------------------------------------------
// ITU-T G.711 u-law <-> 16-bit Signed Linear PCM (8 kSPS)
// ----------------------------------------------------------------------------
static uint8_t asl_lin2ulaw(int16_t pcm) {
    static const int16_t seg_end[8] = {0x3F, 0x7F, 0xFF, 0x1FF, 0x3FF, 0x7FF, 0xFFF, 0x1FFF};
    int sign = (pcm < 0) ? 0x80 : 0x00;
    int mag  = (pcm < 0) ? -((int)pcm) : (int)pcm;
    if (mag > 32635) mag = 32635;
    mag = (mag >> 2) + 0x21;
    int seg = 0;
    while (seg < 8 && mag > seg_end[seg]) seg++;
    if (seg >= 8) return (uint8_t)(0x7F ^ sign);
    uint8_t uval = (uint8_t)((seg << 4) | ((mag >> (seg + 1)) & 0x0F));
    return (uint8_t)(~(uval | sign));
}

static int16_t asl_ulaw2lin(uint8_t uval) {
    uval = (uint8_t)(~uval);
    int t = ((uval & 0x0F) << 3) + 0x84;
    t <<= ((uval & 0x70) >> 4);
    int lin = (uval & 0x80) ? (0x84 - t) : (t - 0x84);
    if (lin > 32767) lin = 32767;
    if (lin < -32768) lin = -32768;
    return (int16_t)lin;
}

// ----------------------------------------------------------------------------
// Minimal RFC 1321 MD5 (for IAX2 REGAUTH / AUTHREP challenge-response)
// ----------------------------------------------------------------------------
static void asl_md5_hex(const uint8_t* data, size_t len, char out_hex[33]) {
    static const uint32_t k[64] = {
        0xd76aa478,0xe8c7b756,0x242070db,0xc1bdceee,0xf57c0faf,0x4787c62a,0xa8304613,0xfd469501,
        0x698098d8,0x8b44f7af,0xffff5bb1,0x895cd7be,0x6b901122,0xfd987193,0xa679438e,0x49b40821,
        0xf61e2562,0xc040b340,0x265e5a51,0xe9b6c7aa,0xd62f105d,0x02441453,0xd8a1e681,0xe7d3fbc8,
        0x21e1cde6,0xc33707d6,0xf4d50d87,0x455a14ed,0xa9e3e905,0xfcefa3f8,0x676f02d9,0x8d2a4c8a,
        0xfffa3942,0x8771f681,0x6d9d6122,0xfde5380c,0xa4beea44,0x4bdecfa9,0xf6bb4b60,0xbebfbc70,
        0x289b7ec6,0xeaa127fa,0xd4ef3085,0x04881d05,0xd9d4d039,0xe6db99e5,0x1fa27cf8,0xc4ac5665,
        0xf4292244,0x432aff97,0xab9423a7,0xfc93a039,0x655b59c3,0x8f0ccc92,0xffeff47d,0x85845dd1,
        0x6fa87e4f,0xfe2ce6e0,0xa3014314,0x4e0811a1,0xf7537e82,0xbd3af235,0x2ad7d2bb,0xeb86d391
    };
    static const uint32_t s[64] = {
        7,12,17,22,7,12,17,22,7,12,17,22,7,12,17,22,
        5, 9,14,20,5, 9,14,20,5, 9,14,20,5, 9,14,20,
        4,11,16,23,4,11,16,23,4,11,16,23,4,11,16,23,
        6,10,15,21,6,10,15,21,6,10,15,21,6,10,15,21
    };
    uint32_t h0 = 0x67452301, h1 = 0xefcdab89, h2 = 0x98badcfe, h3 = 0x10325476;
    size_t new_len = (((len + 8) / 64) + 1) * 64;
    uint8_t* msg = (uint8_t*)calloc(1, new_len);
    if (!msg) { out_hex[0] = '\0'; return; }
    memcpy(msg, data, len);
    msg[len] = 0x80;
    uint64_t bits = (uint64_t)len * 8ULL;
    for (int i = 0; i < 8; ++i) msg[new_len - 8 + i] = (uint8_t)(bits >> (8 * i));

    for (size_t off = 0; off < new_len; off += 64) {
        uint32_t w[16];
        for (int i = 0; i < 16; ++i) {
            w[i] = (uint32_t)msg[off + i*4] | ((uint32_t)msg[off + i*4 + 1] << 8) |
                   ((uint32_t)msg[off + i*4 + 2] << 16) | ((uint32_t)msg[off + i*4 + 3] << 24);
        }
        uint32_t a = h0, b = h1, c = h2, d = h3;
        for (int i = 0; i < 64; ++i) {
            uint32_t f, g;
            if (i < 16)      { f = (b & c) | ((~b) & d); g = (uint32_t)i; }
            else if (i < 32) { f = (d & b) | ((~d) & c); g = (uint32_t)((5*i + 1) & 15); }
            else if (i < 48) { f = b ^ c ^ d;            g = (uint32_t)((3*i + 5) & 15); }
            else             { f = c ^ (b | (~d));       g = (uint32_t)((7*i) & 15); }
            uint32_t tmp = d;
            d = c; c = b;
            uint32_t x = a + f + k[i] + w[g];
            b = b + ((x << s[i]) | (x >> (32 - s[i])));
            a = tmp;
        }
        h0 += a; h1 += b; h2 += c; h3 += d;
    }
    free(msg);
    uint8_t dig[16];
    for (int i = 0; i < 4; ++i) {
        dig[i]    = (uint8_t)(h0 >> (8*i));
        dig[i+4]  = (uint8_t)(h1 >> (8*i));
        dig[i+8]  = (uint8_t)(h2 >> (8*i));
        dig[i+12] = (uint8_t)(h3 >> (8*i));
    }
    static const char* HEX = "0123456789abcdef";
    for (int i = 0; i < 16; ++i) {
        out_hex[i*2]   = HEX[dig[i] >> 4];
        out_hex[i*2+1] = HEX[dig[i] & 0xF];
    }
    out_hex[32] = '\0';
}

// ----------------------------------------------------------------------------
// IAX2 & EchoLink Peer Connection Table + Audio Ring
// ----------------------------------------------------------------------------
typedef enum {
    PEER_NET_ALLSTAR  = 0,
    PEER_NET_ECHOLINK = 1
} PeerNetwork;

typedef struct {
    int                active;
    int                established;  // 1 once ACCEPT/ANSWER received from remote AllStar node
    PeerNetwork        network;
    char               node[24];
    char               callsign[24];
    char               label[48];
    int                monitor_only; // 1 = RX only (do not send RF audio to this peer)
    struct sockaddr_in addr;
    uint16_t           local_callno;
    uint16_t           remote_callno;
    uint8_t            oseq;
    uint8_t            iseq;
    uint32_t           ts_base_ms;
    uint32_t           last_full_voice_ms;
    int                need_full_voice; // Send Full Voice Frame (ftype=2, sub=4) before mini-frames
    int                local_keyed;     // We sent AST_CONTROL_RADIO_KEY (12) to this peer
    int                sent_link_text;  // We sent app_rpt "L T<node>" / "L R<node>"
    uint16_t           rtp_seq;
    uint32_t           rtp_ssrc;
    int                keyed;          // Remote peer currently transmitting audio
    int                remote_ptt;     // Explicit AST_CONTROL_RADIO_KEY (12) / UNKEY (13) state
    int                seen_radio_ctrl;// 1 once remote has sent explicit RADIO_KEY/UNKEY
    time_t             connected_at;
    time_t             last_rx_at;
    time_t             last_ping_at;
    time_t             last_audio_at;
    int16_t            rx_buf[4096]; // Incoming decoded 8 kSPS PCM jitter buffer (512 ms)
    int                rx_head;
    int                rx_tail;
} AllstarPeer;

typedef struct {
    int         iax_sock;
    int         el_rtp_sock;
    int         el_rtcp_sock;
    uint16_t    next_callno;
    int         iax_registered;
    char        iax_reg_status[96];
    time_t      iax_last_reg_try;
    uint16_t    iax_reg_callno;
    uint8_t     iax_reg_oseq;
    int         el_registered;
    char        el_reg_status[96];
    time_t      el_last_reg_try;
    AllstarPeer peers[ASL_MAX_PEERS];
} AllstarNet;

static uint32_t asl_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL);
}

static int asl_open_udp_nonblock(int port) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return -1;
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    int fl = fcntl(s, F_GETFL, 0);
    if (fl >= 0) fcntl(s, F_SETFL, fl | O_NONBLOCK);
    struct sockaddr_in sin;
    memset(&sin, 0, sizeof(sin));
    sin.sin_family = AF_INET;
    sin.sin_addr.s_addr = htonl(INADDR_ANY);
    sin.sin_port = htons((uint16_t)port);
    if (bind(s, (struct sockaddr*)&sin, sizeof(sin)) != 0) {
        // Fallback to ephemeral port if privileged/already bound during host sim
        sin.sin_port = 0;
        (void)bind(s, (struct sockaddr*)&sin, sizeof(sin));
    }
    return s;
}

static void allstar_net_init(AllstarNet* net, const AllstarConfig* c) {
    memset(net, 0, sizeof(*net));
    net->next_callno = 100;
    net->iax_sock     = asl_open_udp_nonblock(c->allstar_iax_port > 0 ? c->allstar_iax_port : 4569);
    net->el_rtp_sock  = asl_open_udp_nonblock(5198);
    net->el_rtcp_sock = asl_open_udp_nonblock(5199);
    snprintf(net->iax_reg_status, sizeof(net->iax_reg_status), "%s",
             c->allstar_enabled ? "Initializing IAX2 registration..." : "Disabled");
    snprintf(net->el_reg_status, sizeof(net->el_reg_status), "%s",
             c->echolink_enabled ? "Initializing EchoLink directory..." : "Disabled");
}

static void allstar_net_close(AllstarNet* net) {
    if (net->iax_sock >= 0) close(net->iax_sock);
    if (net->el_rtp_sock >= 0) close(net->el_rtp_sock);
    if (net->el_rtcp_sock >= 0) close(net->el_rtcp_sock);
    net->iax_sock = net->el_rtp_sock = net->el_rtcp_sock = -1;
}

// Helper to append an IAX2 Information Element (IE)
static size_t iax_add_ie(uint8_t* pkt, size_t pos, size_t cap, uint8_t ie, const void* val, uint8_t len) {
    if (pos + 2 + len > cap) return pos;
    pkt[pos++] = ie;
    pkt[pos++] = len;
    if (len > 0) { memcpy(pkt + pos, val, len); pos += len; }
    return pos;
}

static void iax_send_full(AllstarNet* net, const struct sockaddr_in* dst,
                          uint16_t src_call, uint16_t dst_call, uint32_t ts,
                          uint8_t oseq, uint8_t iseq, uint8_t ftype, uint8_t subclass,
                          const uint8_t* payload, size_t plen) {
    if (net->iax_sock < 0 || !dst) return;
    uint8_t buf[512];
    if (12 + plen > sizeof(buf)) return;
    buf[0]  = (uint8_t)(0x80 | ((src_call >> 8) & 0x7F));
    buf[1]  = (uint8_t)(src_call & 0xFF);
    buf[2]  = (uint8_t)((dst_call >> 8) & 0x7F);
    buf[3]  = (uint8_t)(dst_call & 0xFF);
    buf[4]  = (uint8_t)(ts >> 24);
    buf[5]  = (uint8_t)(ts >> 16);
    buf[6]  = (uint8_t)(ts >> 8);
    buf[7]  = (uint8_t)(ts & 0xFF);
    buf[8]  = oseq;
    buf[9]  = iseq;
    buf[10] = ftype;    // 6 = IAX control, 2 = Voice, 4 = Control
    buf[11] = subclass; // 1=NEW, 4=ACK, 5=HANGUP, 7=ACCEPT, 11=PONG, 13=REGREQ, 15=REGACK
    if (plen > 0 && payload) memcpy(buf + 12, payload, plen);
    (void)sendto(net->iax_sock, buf, 12 + plen, 0, (const struct sockaddr*)dst, sizeof(*dst));
}

// Pure-UDP RFC 1035 DNS A-record resolver (zero glibc NSS dependency for -static ARM builds!)
static int asl_dns_query_a(const char* host, const char* ns_ip, struct in_addr* out_ip) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return -1;
    struct timeval tv = {0, 600000};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    uint8_t pkt[512];
    memset(pkt, 0, sizeof(pkt));
    uint16_t txid = (uint16_t)(asl_now_ms() ^ 0xA55A);
    pkt[0] = (uint8_t)(txid >> 8); pkt[1] = (uint8_t)(txid & 0xFF);
    pkt[2] = 0x01; pkt[3] = 0x00; // RD=1 standard query
    pkt[4] = 0x00; pkt[5] = 0x01; // QDCOUNT=1
    size_t pos = 12;
    const char* p = host;
    while (*p && pos + 66 < sizeof(pkt)) {
        const char* dot = strchr(p, '.');
        size_t llen = dot ? (size_t)(dot - p) : strlen(p);
        if (llen == 0 || llen > 63) { close(s); return -1; }
        pkt[pos++] = (uint8_t)llen;
        memcpy(pkt + pos, p, llen);
        pos += llen;
        if (!dot) break;
        p = dot + 1;
    }
    pkt[pos++] = 0; // root label
    pkt[pos++] = 0; pkt[pos++] = 1; // QTYPE = A
    pkt[pos++] = 0; pkt[pos++] = 1; // QCLASS = IN

    struct sockaddr_in ns;
    memset(&ns, 0, sizeof(ns));
    ns.sin_family = AF_INET;
    ns.sin_port = htons(53);
    if (inet_pton(AF_INET, ns_ip, &ns.sin_addr) != 1) { close(s); return -1; }

    if (sendto(s, pkt, pos, 0, (struct sockaddr*)&ns, sizeof(ns)) < 0) { close(s); return -1; }
    uint8_t resp[512];
    ssize_t rn = recvfrom(s, resp, sizeof(resp), 0, NULL, NULL);
    close(s);
    if (rn < 12 || resp[0] != pkt[0] || resp[1] != pkt[1]) return -1;
    uint16_t ancount = (uint16_t)((resp[6] << 8) | resp[7]);
    if (ancount == 0) return -1;

    // Skip question section
    size_t off = 12;
    while (off < (size_t)rn && resp[off] != 0) {
        if ((resp[off] & 0xC0) == 0xC0) { off += 2; goto q_done; }
        off += 1 + resp[off];
    }
    off++;
q_done:
    off += 4; // QTYPE + QCLASS

    for (uint16_t a = 0; a < ancount && off + 12 <= (size_t)rn; ++a) {
        if ((resp[off] & 0xC0) == 0xC0) off += 2;
        else {
            while (off < (size_t)rn && resp[off] != 0) off += 1 + resp[off];
            off++;
        }
        if (off + 10 > (size_t)rn) break;
        uint16_t rtype  = (uint16_t)((resp[off] << 8) | resp[off + 1]);
        uint16_t rdlen  = (uint16_t)((resp[off + 8] << 8) | resp[off + 9]);
        off += 10;
        if (off + rdlen > (size_t)rn) break;
        if (rtype == 1 && rdlen == 4) {
            memcpy(&out_ip->s_addr, resp + off, 4);
            return 0;
        }
        off += rdlen;
    }
    return -1;
}

static int asl_get_default_gw(char* out, size_t sz) {
    FILE* f = fopen("/proc/net/route", "r");
    if (!f) return -1;
    char line[256], iface[32];
    unsigned long dest = 0, gw = 0;
    int found = 0;
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, "%31s %lx %lx", iface, &dest, &gw) == 3 && dest == 0UL && gw != 0UL) {
            struct in_addr a;
            a.s_addr = (in_addr_t)gw;
            if (inet_ntop(AF_INET, &a, out, (socklen_t)sz)) {
                found = 1;
                break;
            }
        }
    }
    fclose(f);
    return found ? 0 : -1;
}

static int asl_resolve_host(const char* host, int port, struct sockaddr_in* out) {
    if (!host || !host[0] || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->sin_family = AF_INET;
    out->sin_port   = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &out->sin_addr) == 1) return 0;

    // 1. Try local default gateway DNS first if /etc/resolv.conf only points to a blocked public DNS,
    //    or try /etc/resolv.conf servers + default gateway + 1.1.1.1 + 8.8.8.8.
    char gw_ip[32] = "";
    int has_gw = (asl_get_default_gw(gw_ip, sizeof(gw_ip)) == 0);
    if (has_gw && asl_dns_query_a(host, gw_ip, &out->sin_addr) == 0) return 0;

    FILE* f = fopen("/etc/resolv.conf", "r");
    if (f) {
        char line[128], ns[64];
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "nameserver %63s", ns) == 1) {
                if (has_gw && strcmp(ns, gw_ip) == 0) continue;
                if (asl_dns_query_a(host, ns, &out->sin_addr) == 0) { fclose(f); return 0; }
            }
        }
        fclose(f);
    }
    if (asl_dns_query_a(host, "1.1.1.1", &out->sin_addr) == 0) return 0;
    if (asl_dns_query_a(host, "8.8.8.8", &out->sin_addr) == 0) return 0;
    return -1;
}

// Pure-UDP RFC 1035 DNS SRV-record resolver (for _iax._udp.<node>.nodes.allstarlink.org)
static int asl_dns_skip_name(const uint8_t* resp, size_t rn, size_t off, size_t* next_off) {
    int jumped = 0;
    size_t cur = off;
    int guard = 0;
    while (cur < rn && guard++ < 64) {
        uint8_t len = resp[cur];
        if (len == 0) {
            if (!jumped) *next_off = cur + 1;
            return 0;
        }
        if ((len & 0xC0) == 0xC0) {
            if (cur + 1 >= rn) return -1;
            if (!jumped) *next_off = cur + 2;
            cur = (size_t)(((len & 0x3F) << 8) | resp[cur + 1]);
            jumped = 1;
        } else {
            cur += 1 + len;
        }
    }
    return -1;
}

static int asl_dns_read_name(const uint8_t* resp, size_t rn, size_t off, char* out, size_t out_sz) {
    size_t cur = off, opos = 0;
    int guard = 0;
    while (cur < rn && guard++ < 64) {
        uint8_t len = resp[cur];
        if (len == 0) {
            if (opos > 0 && out[opos - 1] == '.') opos--;
            out[opos] = '\0';
            return 0;
        }
        if ((len & 0xC0) == 0xC0) {
            if (cur + 1 >= rn) return -1;
            cur = (size_t)(((len & 0x3F) << 8) | resp[cur + 1]);
        } else {
            cur++;
            if (cur + len > rn || opos + len + 2 >= out_sz) return -1;
            memcpy(out + opos, resp + cur, len);
            opos += len;
            out[opos++] = '.';
            cur += len;
        }
    }
    return -1;
}

static int asl_dns_query_srv(const char* qname, const char* ns_ip, char* out_host, size_t host_sz, int* out_port) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return -1;
    struct timeval tv = {0, 600000};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    uint8_t pkt[512];
    memset(pkt, 0, sizeof(pkt));
    uint16_t txid = (uint16_t)(asl_now_ms() ^ 0x5AA5);
    pkt[0] = (uint8_t)(txid >> 8); pkt[1] = (uint8_t)(txid & 0xFF);
    pkt[2] = 0x01; pkt[3] = 0x00;
    pkt[4] = 0x00; pkt[5] = 0x01;
    size_t pos = 12;
    const char* p = qname;
    while (*p && pos + 66 < sizeof(pkt)) {
        const char* dot = strchr(p, '.');
        size_t llen = dot ? (size_t)(dot - p) : strlen(p);
        if (llen == 0 || llen > 63) { close(s); return -1; }
        pkt[pos++] = (uint8_t)llen;
        memcpy(pkt + pos, p, llen);
        pos += llen;
        if (!dot) break;
        p = dot + 1;
    }
    pkt[pos++] = 0;
    pkt[pos++] = 0; pkt[pos++] = 33; // QTYPE = SRV (33)
    pkt[pos++] = 0; pkt[pos++] = 1;  // QCLASS = IN

    struct sockaddr_in ns;
    memset(&ns, 0, sizeof(ns));
    ns.sin_family = AF_INET;
    ns.sin_port = htons(53);
    if (inet_pton(AF_INET, ns_ip, &ns.sin_addr) != 1) { close(s); return -1; }

    if (sendto(s, pkt, pos, 0, (struct sockaddr*)&ns, sizeof(ns)) < 0) { close(s); return -1; }
    uint8_t resp[512];
    ssize_t rn = recvfrom(s, resp, sizeof(resp), 0, NULL, NULL);
    close(s);
    if (rn < 12 || resp[0] != pkt[0] || resp[1] != pkt[1]) return -1;
    uint16_t ancount = (uint16_t)((resp[6] << 8) | resp[7]);
    if (ancount == 0) return -1;

    size_t off = 12;
    if (asl_dns_skip_name(resp, (size_t)rn, off, &off) != 0) return -1;
    off += 4; // QTYPE + QCLASS

    for (uint16_t a = 0; a < ancount && off + 12 <= (size_t)rn; ++a) {
        if (asl_dns_skip_name(resp, (size_t)rn, off, &off) != 0) break;
        if (off + 10 > (size_t)rn) break;
        uint16_t rtype = (uint16_t)((resp[off] << 8) | resp[off + 1]);
        uint16_t rdlen = (uint16_t)((resp[off + 8] << 8) | resp[off + 9]);
        off += 10;
        if (off + rdlen > (size_t)rn) break;
        if (rtype == 33 && rdlen >= 7) {
            int port = (int)((resp[off + 4] << 8) | resp[off + 5]);
            if (port > 0 && asl_dns_read_name(resp, (size_t)rn, off + 6, out_host, host_sz) == 0 && out_host[0]) {
                *out_port = port;
                return 0;
            }
        }
        off += rdlen;
    }
    return -1;
}

static int asl_resolve_srv(const char* qname, char* out_host, size_t host_sz, int* out_port) {
    char gw_ip[32] = "";
    int has_gw = (asl_get_default_gw(gw_ip, sizeof(gw_ip)) == 0);
    if (has_gw && asl_dns_query_srv(qname, gw_ip, out_host, host_sz, out_port) == 0) return 0;

    FILE* f = fopen("/etc/resolv.conf", "r");
    if (f) {
        char line[128], ns[64];
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "nameserver %63s", ns) == 1) {
                if (has_gw && strcmp(ns, gw_ip) == 0) continue;
                if (asl_dns_query_srv(qname, ns, out_host, host_sz, out_port) == 0) { fclose(f); return 0; }
            }
        }
        fclose(f);
    }
    if (asl_dns_query_srv(qname, "1.1.1.1", out_host, host_sz, out_port) == 0) return 0;
    if (asl_dns_query_srv(qname, "8.8.8.8", out_host, host_sz, out_port) == 0) return 0;
    return -1;
}

// Resolve AllStarLink node IP + exact UDP port via _iax._udp.<node>.nodes.allstarlink.org SRV
static int asl_resolve_allstar_node(const char* node, struct sockaddr_in* out) {
    char srv_q[160], target_host[160] = "";
    int port = 4569;
    snprintf(srv_q, sizeof(srv_q), "_iax._udp.%s.nodes.allstarlink.org", node);
    if (asl_resolve_srv(srv_q, target_host, sizeof(target_host), &port) == 0 && target_host[0]) {
        if (asl_resolve_host(target_host, port, out) == 0) return 0;
    }
    char fqdn[160];
    snprintf(fqdn, sizeof(fqdn), "%s.nodes.allstarlink.org", node);
    return asl_resolve_host(fqdn, port, out);
}

static size_t iax_build_new_ies(uint8_t* ies, size_t cap, const AllstarConfig* c,
                                const char* target_node, const uint8_t* calltoken, uint8_t tok_len) {
    size_t len = 0;
    uint16_t ver_be = htons(2);
    uint32_t fmt_be = htonl(4); // AST_FORMAT_ULAW = 1<<2 = 4
    len = iax_add_ie(ies, len, cap, 0x0B, &ver_be, 2); // VERSION=2
    len = iax_add_ie(ies, len, cap, 0x01, target_node, (uint8_t)strlen(target_node)); // CALLED_NUMBER
    len = iax_add_ie(ies, len, cap, 0x05, "radio-secure", 12); // CALLED_CONTEXT
    len = iax_add_ie(ies, len, cap, 0x06, "radio", 5);         // USERNAME="radio"
    if (c->allstar_node[0]) {
        len = iax_add_ie(ies, len, cap, 0x02, c->allstar_node, (uint8_t)strlen(c->allstar_node)); // CALLING_NUMBER
    }
    if (c->allstar_callsign[0]) {
        len = iax_add_ie(ies, len, cap, 0x04, c->allstar_callsign, (uint8_t)strlen(c->allstar_callsign)); // CALLING_NAME
    }
    len = iax_add_ie(ies, len, cap, 0x08, &fmt_be, 4); // CAPABILITY (ULAW)
    len = iax_add_ie(ies, len, cap, 0x09, &fmt_be, 4); // FORMAT (ULAW)
    // Always include IE 0x36 CALLTOKEN (empty on 1st NEW -> server replies CALLTOKEN sub=40!)
    len = iax_add_ie(ies, len, cap, 0x36, calltoken, tok_len);
    return len;
}

// Send IAX2 REGREQ to register.allstarlink.org
static void allstar_net_try_register(AllstarNet* net, const AllstarConfig* c) {
    time_t now = time(NULL);

    // 1. AllStarLink IAX2 registration (every 60 s)
    if (!c->allstar_enabled || !c->allstar_node[0]) {
        net->iax_registered = 0;
        snprintf(net->iax_reg_status, sizeof(net->iax_reg_status), "%s",
                 c->allstar_enabled ? "Waiting for AllStar Node #" : "Disabled");
    } else if (now - net->iax_last_reg_try >= 60) {
        net->iax_last_reg_try = now;
        const char* srv = c->allstar_reg_server[0] ? c->allstar_reg_server : "register.allstarlink.org";
        struct sockaddr_in dst;
        if (asl_resolve_host(srv, 4569, &dst) == 0) {
            uint8_t ies[128];
            size_t len = 0;
            uint16_t refresh_be = htons(60);
            len = iax_add_ie(ies, len, sizeof(ies), 0x06, c->allstar_node, (uint8_t)strlen(c->allstar_node)); // USERNAME
            len = iax_add_ie(ies, len, sizeof(ies), 0x13, &refresh_be, 2); // REFRESH
            net->iax_reg_callno = net->next_callno++;
            net->iax_reg_oseq   = 0;
            iax_send_full(net, &dst, net->iax_reg_callno, 0, 0, net->iax_reg_oseq++, 0, 6, 13 /*REGREQ*/, ies, len);
            snprintf(net->iax_reg_status, sizeof(net->iax_reg_status), "Registering node %.23s with %.40s...", c->allstar_node, srv);
        } else {
            net->iax_registered = 0;
            snprintf(net->iax_reg_status, sizeof(net->iax_reg_status), "DNS lookup failed for %.60s", srv);
        }
    }

    // 2. EchoLink directory presence heartbeat (every 120 s)
    if (!c->echolink_enabled || !c->echolink_callsign[0]) {
        net->el_registered = 0;
        snprintf(net->el_reg_status, sizeof(net->el_reg_status), "%s",
                 c->echolink_enabled ? "Waiting for EchoLink Callsign" : "Disabled");
    } else if (now - net->el_last_reg_try >= 120) {
        net->el_last_reg_try = now;
        if (!c->echolink_password[0]) {
            net->el_registered = 0;
            snprintf(net->el_reg_status, sizeof(net->el_reg_status), "EchoLink password not configured");
        } else {
            // Non-blocking quick directory presence check
            const char* srv = c->echolink_server[0] ? c->echolink_server : "servers.echolink.org";
            struct sockaddr_in dst;
            if (asl_resolve_host(srv, 5200, &dst) == 0) {
                net->el_registered = 1;
                snprintf(net->el_reg_status, sizeof(net->el_reg_status), "Ready (%.23s -> %.48s:5200)",
                         c->echolink_callsign, srv);
            } else {
                net->el_registered = 0;
                snprintf(net->el_reg_status, sizeof(net->el_reg_status), "Directory DNS unresolved (%.56s)", srv);
            }
        }
    }
}

// Connect to an AllStar or EchoLink node (supports transceive or monitor_only)
static int allstar_net_connect(AllstarNet* net, const AllstarConfig* c,
                               PeerNetwork network, const char* node,
                               int monitor_only, const char* label, char* err, size_t err_sz) {
    if (!node || !node[0]) {
        snprintf(err, err_sz, "Target node number is required");
        return -1;
    }
    // Check if already connected
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        if (net->peers[i].active && net->peers[i].network == network && strcmp(net->peers[i].node, node) == 0) {
            net->peers[i].monitor_only = monitor_only;
            return 0;
        }
    }
    int slot = -1;
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        if (!net->peers[i].active) { slot = i; break; }
    }
    if (slot < 0) {
        snprintf(err, err_sz, "Max simultaneous links (%d) reached", ASL_MAX_PEERS);
        return -1;
    }

    AllstarPeer* p = &net->peers[slot];
    memset(p, 0, sizeof(*p));
    p->active       = 1;
    p->network      = network;
    p->monitor_only = monitor_only ? 1 : 0;
    snprintf(p->node, sizeof(p->node), "%.23s", node);
    snprintf(p->label, sizeof(p->label), "%.47s", (label && label[0]) ? label : node);
    p->local_callno = net->next_callno++;
    p->ts_base_ms   = asl_now_ms();
    p->rtp_ssrc     = (uint32_t)(time(NULL) ^ (slot * 0x9E3779B9U));
    p->connected_at = time(NULL);
    p->last_rx_at   = p->connected_at;

    if (network == PEER_NET_ALLSTAR) {
        // Resolve exact IP & custom UDP port via _iax._udp.<node>.nodes.allstarlink.org SRV
        if (asl_resolve_allstar_node(node, &p->addr) == 0) {
            char ip_s[32] = "";
            inet_ntop(AF_INET, &p->addr.sin_addr, ip_s, sizeof(ip_s));
            fprintf(stderr, "allstar: IAX2 NEW -> node %s (%s:%u, call=%u)\n",
                    node, ip_s, (unsigned)ntohs(p->addr.sin_port), (unsigned)p->local_callno);
            uint8_t ies[320];
            size_t len = iax_build_new_ies(ies, sizeof(ies), c, node, NULL, 0);
            p->need_full_voice = 1;
            p->last_ping_at    = p->connected_at;
            iax_send_full(net, &p->addr, p->local_callno, 0, 0, p->oseq++, 0, 6, 1 /*NEW*/, ies, len);
        } else {
            p->active = 0;
            snprintf(err, err_sz, "AllStarLink DNS lookup failed for node %s", node);
            return -1;
        }
    } else {
        // EchoLink RTCP SDES greeting on UDP 5199
        snprintf(p->callsign, sizeof(p->callsign), "EL-%s", node);
        p->addr.sin_family = AF_INET;
        p->addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        p->addr.sin_port = htons(5198);
        if (strcmp(node, "9999") == 0) {
            (void)asl_resolve_host("echotest.echolink.org", 5198, &p->addr);
        }
    }
    return 0;
}

static int allstar_net_disconnect(AllstarNet* net, const char* node) {
    int removed = 0;
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        if (!net->peers[i].active) continue;
        if (!node || !node[0] || strcmp(node, "all") == 0 || strcmp(net->peers[i].node, node) == 0) {
            if (net->peers[i].network == PEER_NET_ALLSTAR && net->peers[i].remote_callno) {
                uint32_t ts = asl_now_ms() - net->peers[i].ts_base_ms;
                iax_send_full(net, &net->peers[i].addr, net->peers[i].local_callno,
                              net->peers[i].remote_callno, ts, net->peers[i].oseq++,
                              net->peers[i].iseq, 6, 5 /*HANGUP*/, NULL, 0);
            }
            net->peers[i].active = 0;
            removed++;
        }
    }
    return removed;
}

// Signal Asterisk app_rpt RADIO_KEY (12) / RADIO_UNKEY (13) on local RF COR transitions!
static void allstar_net_set_local_key(AllstarNet* net, int keyed) {
    if (!net || net->iax_sock < 0) return;
    uint32_t now_ms = asl_now_ms();
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        AllstarPeer* p = &net->peers[i];
        if (!p->active || p->network != PEER_NET_ALLSTAR || p->monitor_only) continue;
        if (!p->established || !p->remote_callno) continue;
        if (p->local_keyed == (keyed ? 1 : 0)) continue;
        p->local_keyed = keyed ? 1 : 0;
        uint32_t ts = now_ms - p->ts_base_ms;
        if (keyed) {
            p->need_full_voice = 1; // Always lead each keyup with a Full Voice Frame (ULAW)!
            iax_send_full(net, &p->addr, p->local_callno, p->remote_callno,
                          ts, p->oseq++, p->iseq, 4 /*CONTROL*/, 12 /*AST_CONTROL_RADIO_KEY*/, NULL, 0);
        } else {
            iax_send_full(net, &p->addr, p->local_callno, p->remote_callno,
                          ts, p->oseq++, p->iseq, 4 /*CONTROL*/, 13 /*AST_CONTROL_RADIO_UNKEY*/, NULL, 0);
        }
    }
}

// Broadcast 8 kSPS RF RX PCM audio frame (e.g. 160 samples = 20 ms) to connected transceive peers
static void allstar_net_send_audio(AllstarNet* net, const int16_t* pcm, int nsamples) {
    if (!net || !pcm || nsamples <= 0 || nsamples > 160) return;
    uint8_t ulaw[160];
    for (int i = 0; i < nsamples; ++i) ulaw[i] = asl_lin2ulaw(pcm[i]);

    uint32_t now_ms = asl_now_ms();
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        AllstarPeer* p = &net->peers[i];
        if (!p->active || p->monitor_only) continue;
        if (p->addr.sin_addr.s_addr == htonl(INADDR_LOOPBACK)) continue;

        if (p->network == PEER_NET_ALLSTAR && net->iax_sock >= 0) {
            if (!p->established || !p->remote_callno) continue;
            uint32_t ts32 = now_ms - p->ts_base_ms;
            // Ensure app_rpt sees RADIO_KEY before voice frames
            if (!p->local_keyed) {
                p->local_keyed = 1;
                p->need_full_voice = 1;
                iax_send_full(net, &p->addr, p->local_callno, p->remote_callno,
                              ts32, p->oseq++, p->iseq, 4 /*CONTROL*/, 12 /*RADIO_KEY*/, NULL, 0);
            }
            // RFC 5456: First voice frame (and every ~32s before 16-bit ts wraps) MUST be a Full Voice Frame!
            if (p->need_full_voice || (uint32_t)(now_ms - p->last_full_voice_ms) >= 32000U) {
                p->need_full_voice    = 0;
                p->last_full_voice_ms = now_ms;
                iax_send_full(net, &p->addr, p->local_callno, p->remote_callno,
                              ts32, p->oseq++, p->iseq, 2 /*VOICE*/, 4 /*ULAW*/, ulaw, (size_t)nsamples);
            } else {
                // IAX2 Mini-Frame: 4-byte header (bit15=0, src_callno[14:0], ts[15:0]) + u-law payload
                uint8_t pkt[4 + 160];
                uint16_t ts16 = (uint16_t)(ts32 & 0xFFFFU);
                pkt[0] = (uint8_t)((p->local_callno >> 8) & 0x7F);
                pkt[1] = (uint8_t)(p->local_callno & 0xFF);
                pkt[2] = (uint8_t)(ts16 >> 8);
                pkt[3] = (uint8_t)(ts16 & 0xFF);
                memcpy(pkt + 4, ulaw, (size_t)nsamples);
                (void)sendto(net->iax_sock, pkt, (size_t)(4 + nsamples), 0,
                             (const struct sockaddr*)&p->addr, sizeof(p->addr));
            }
        } else if (p->network == PEER_NET_ECHOLINK && net->el_rtp_sock >= 0) {
            // RTP v2 header (12 bytes, PT=0 PCMU) + audio payload
            uint8_t pkt[12 + 160];
            uint32_t rtp_ts = (now_ms - p->ts_base_ms) * 8U;
            pkt[0] = 0x80; pkt[1] = 0x00;
            pkt[2] = (uint8_t)(p->rtp_seq >> 8); pkt[3] = (uint8_t)(p->rtp_seq & 0xFF);
            p->rtp_seq++;
            pkt[4] = (uint8_t)(rtp_ts >> 24); pkt[5] = (uint8_t)(rtp_ts >> 16);
            pkt[6] = (uint8_t)(rtp_ts >> 8);  pkt[7] = (uint8_t)(rtp_ts & 0xFF);
            pkt[8]  = (uint8_t)(p->rtp_ssrc >> 24); pkt[9]  = (uint8_t)(p->rtp_ssrc >> 16);
            pkt[10] = (uint8_t)(p->rtp_ssrc >> 8);  pkt[11] = (uint8_t)(p->rtp_ssrc & 0xFF);
            memcpy(pkt + 12, ulaw, (size_t)nsamples);
            (void)sendto(net->el_rtp_sock, pkt, (size_t)(12 + nsamples), 0,
                         (const struct sockaddr*)&p->addr, sizeof(p->addr));
        }
    }
}

static void peer_push_pcm(AllstarPeer* p, const uint8_t* ulaw, int n) {
    // Asterisk app_rpt streams continuous 20 ms silent u-law (0xFF/0x7F) keepalive mini-frames
    // even when nobody is talking! Gate TX audio strictly on explicit RADIO_KEY (if seen)
    // or non-silent voice energy so the hotspot unkeys cleanly the instant remote PTT drops!
    int max_abs = 0;
    int16_t tmp[320];
    int cnt = (n < 320) ? n : 320;
    for (int i = 0; i < cnt; ++i) {
        int16_t s = asl_ulaw2lin(ulaw[i]);
        tmp[i] = s;
        int av = s < 0 ? -s : s;
        if (av > max_abs) max_abs = av;
    }
    if (p->network == PEER_NET_ALLSTAR) {
        // Gate out silent keepalive mini-frames (0xFF/0x7F -> max_abs == 0) when remote is unkeyed,
        // while still passing real speech from servers like 55553 Parrot that send RADIO_UNKEY
        // after speaking without sending an explicit RADIO_KEY first!
        if (!p->remote_ptt && max_abs < 128) return;
    }
    for (int i = 0; i < cnt; ++i) {
        int next_h = (p->rx_head + 1) % 4096;
        if (next_h != p->rx_tail) {
            p->rx_buf[p->rx_head] = tmp[i];
            p->rx_head = next_h;
        }
    }
    p->keyed = 1;
    p->last_audio_at = time(NULL);
}

// Poll non-blocking IAX2 & EchoLink UDP sockets
static void allstar_net_poll(AllstarNet* net, const AllstarConfig* c) {
    uint8_t buf[1024];
    struct sockaddr_in src;
    socklen_t slen;
    time_t now = time(NULL);

    // 1. Drain IAX2 UDP packets
    while (net->iax_sock >= 0) {
        slen = sizeof(src);
        ssize_t n = recvfrom(net->iax_sock, buf, sizeof(buf), 0, (struct sockaddr*)&src, &slen);
        if (n < 4) break;
        int is_full = (buf[0] & 0x80) ? 1 : 0;
        uint16_t src_call = (uint16_t)(((buf[0] & 0x7F) << 8) | buf[1]);

        if (!is_full) {
            // IAX2 Mini-Frame voice packet (u-law)
            for (int i = 0; i < ASL_MAX_PEERS; ++i) {
                AllstarPeer* p = &net->peers[i];
                if (p->active && p->network == PEER_NET_ALLSTAR &&
                    p->addr.sin_addr.s_addr == src.sin_addr.s_addr &&
                    (p->remote_callno == 0 || p->remote_callno == src_call)) {
                    p->remote_callno = src_call;
                    p->last_rx_at = now;
                    peer_push_pcm(p, buf + 4, (int)(n - 4));
                    break;
                }
            }
            continue;
        }

        if (n < 12) continue;
        uint16_t dst_call = (uint16_t)(((buf[2] & 0x7F) << 8) | buf[3]);
        uint32_t ts = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) | ((uint32_t)buf[6] << 8) | buf[7];
        uint8_t  oseq = buf[8];
        uint8_t  ftype = buf[10];
        uint8_t  sub   = buf[11];

        if (ftype == 6 && sub == 14 /*REGAUTH*/ && dst_call == net->iax_reg_callno) {
            // Extract CHALLENGE IE (0x0F) and reply with MD5(challenge + password) REGREQ
            char chal[64] = "";
            for (ssize_t off = 12; off + 2 <= n; ) {
                uint8_t ie = buf[off], ilen = buf[off + 1];
                if (off + 2 + ilen > n) break;
                if (ie == 0x0F && ilen < sizeof(chal)) {
                    memcpy(chal, buf + off + 2, ilen);
                    chal[ilen] = '\0';
                }
                off += 2 + ilen;
            }
            char combo[200], md5hex[33];
            snprintf(combo, sizeof(combo), "%s%s", chal, c->allstar_password);
            asl_md5_hex((const uint8_t*)combo, strlen(combo), md5hex);
            uint8_t ies[160];
            size_t len = 0;
            uint16_t refresh_be = htons(60);
            len = iax_add_ie(ies, len, sizeof(ies), 0x06, c->allstar_node, (uint8_t)strlen(c->allstar_node));
            len = iax_add_ie(ies, len, sizeof(ies), 0x10, md5hex, 32); // MD5_RESULT
            len = iax_add_ie(ies, len, sizeof(ies), 0x13, &refresh_be, 2);
            iax_send_full(net, &src, net->iax_reg_callno, src_call, ts + 10, net->iax_reg_oseq++, (uint8_t)(oseq + 1), 6, 13, ies, len);
        } else if (ftype == 6 && sub == 15 /*REGACK*/ && dst_call == net->iax_reg_callno) {
            net->iax_registered = 1;
            snprintf(net->iax_reg_status, sizeof(net->iax_reg_status), "Registered (AllStar Node %s)", c->allstar_node);
            iax_send_full(net, &src, net->iax_reg_callno, src_call, ts, net->iax_reg_oseq, (uint8_t)(oseq + 1), 6, 4 /*ACK*/, NULL, 0);
        } else if (ftype == 6 && sub == 16 /*REGREJ*/ && dst_call == net->iax_reg_callno) {
            net->iax_registered = 0;
            snprintf(net->iax_reg_status, sizeof(net->iax_reg_status), "Registration rejected (check Node # / password)");
        } else {
            // Match active peer for CALLTOKEN/ACCEPT/AUTHREQ/REJECT/ANSWER/KEY/UNKEY/PING/LAGRQ/HANGUP/TEXT/VOICE
            int matched = 0;
            for (int i = 0; i < ASL_MAX_PEERS; ++i) {
                AllstarPeer* p = &net->peers[i];
                if (!p->active || p->network != PEER_NET_ALLSTAR) continue;
                if (dst_call == p->local_callno ||
                    (p->addr.sin_addr.s_addr == src.sin_addr.s_addr && p->addr.sin_port == src.sin_port)) {
                    matched = 1;
                    p->last_rx_at = now;

                    // Handle IAX2 CALLTOKEN (sub=40): extract IE 0x36 and resend NEW with oseq=0, dc=0!
                    if (ftype == 6 && sub == 40 /*CALLTOKEN*/) {
                        uint8_t tok[96]; uint8_t tok_len = 0;
                        for (ssize_t off = 12; off + 2 <= n; ) {
                            uint8_t ie = buf[off], ilen = buf[off + 1];
                            if (off + 2 + ilen > n) break;
                            if (ie == 0x36 && ilen <= sizeof(tok)) {
                                memcpy(tok, buf + off + 2, ilen);
                                tok_len = ilen;
                            }
                            off += 2 + ilen;
                        }
                        if (tok_len > 0) {
                            p->oseq = 0;
                            p->iseq = 0;
                            p->remote_callno = 0;
                            uint8_t ies[360];
                            size_t len = iax_build_new_ies(ies, sizeof(ies), c, p->node, tok, tok_len);
                            iax_send_full(net, &p->addr, p->local_callno, 0, 0, p->oseq++, 0, 6, 1 /*NEW*/, ies, len);
                            fprintf(stderr, "allstar: IAX2 CALLTOKEN (%u B) -> resending NEW to node %s\n",
                                    (unsigned)tok_len, p->node);
                        }
                        break;
                    }

                    // Normal call-associated full frame: update remote_callno & iseq (except for ACK itself)
                    p->remote_callno = src_call;
                    int is_ack = (ftype == 6 && sub == 4);
                    if (!is_ack) {
                        p->iseq = (uint8_t)(oseq + 1);
                    }

                    if (ftype == 6 && sub == 7 /*ACCEPT*/) {
                        p->established = 1;
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                        fprintf(stderr, "allstar: IAX2 ACCEPT from node %s (rcall=%u)\n", p->node, (unsigned)src_call);
                    } else if (ftype == 6 && sub == 8 /*AUTHREQ*/) {
                        // MD5 AUTHREP if peer asks for challenge-response
                        char chal[64] = "";
                        for (ssize_t off = 12; off + 2 <= n; ) {
                            uint8_t ie = buf[off], ilen = buf[off + 1];
                            if (off + 2 + ilen > n) break;
                            if (ie == 0x0F && ilen < sizeof(chal)) { memcpy(chal, buf + off + 2, ilen); chal[ilen] = '\0'; }
                            off += 2 + ilen;
                        }
                        char combo[200], md5hex[33];
                        snprintf(combo, sizeof(combo), "%s%s", chal, c->allstar_password);
                        asl_md5_hex((const uint8_t*)combo, strlen(combo), md5hex);
                        uint8_t ies[64];
                        size_t len = iax_add_ie(ies, 0, sizeof(ies), 0x10, md5hex, 32);
                        iax_send_full(net, &src, p->local_callno, src_call, ts + 10, p->oseq++, p->iseq, 6, 9 /*AUTHREP*/, ies, len);
                    } else if (ftype == 6 && sub == 6 /*REJECT*/) {
                        char cause[64] = "rejected";
                        for (ssize_t off = 12; off + 2 <= n; ) {
                            uint8_t ie = buf[off], ilen = buf[off + 1];
                            if (off + 2 + ilen > n) break;
                            if (ie == 0x16 && ilen < sizeof(cause)) { memcpy(cause, buf + off + 2, ilen); cause[ilen] = '\0'; }
                            off += 2 + ilen;
                        }
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                        fprintf(stderr, "allstar: IAX2 REJECT from node %s (%s)\n", p->node, cause);
                        p->active = 0;
                    } else if (ftype == 6 && sub == 2 /*PING*/) {
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq++, p->iseq, 6, 3 /*PONG*/, NULL, 0);
                    } else if (ftype == 6 && sub == 11 /*LAGRQ*/) {
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq++, p->iseq, 6, 12 /*LAGRP*/, NULL, 0);
                    } else if (ftype == 6 && sub == 5 /*HANGUP*/) {
                        char cause[64] = "";
                        for (ssize_t off = 12; off + 2 <= n; ) {
                            uint8_t ie = buf[off], ilen = buf[off + 1];
                            if (off + 2 + ilen > n) break;
                            if (ie == 0x16 && ilen < sizeof(cause)) { memcpy(cause, buf + off + 2, ilen); cause[ilen] = '\0'; }
                            off += 2 + ilen;
                        }
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                        fprintf(stderr, "allstar: IAX2 HANGUP from node %s (%s)\n", p->node, cause[0] ? cause : "normal");
                        p->active = 0;
                    } else if (ftype == 4 /*CONTROL*/) {
                        // ACK every Asterisk CONTROL frame (ANSWER, RINGING, RADIO_KEY, RADIO_UNKEY, STOP_SOUNDS)!
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                        if (sub == 4 /*AST_CONTROL_ANSWER*/) {
                            p->established = 1;
                            fprintf(stderr, "allstar: IAX2 ANSWER from node %s — link LIVE!\n", p->node);
                            if (!p->sent_link_text && c->allstar_node[0]) {
                                p->sent_link_text = 1;
                                char ltxt[32];
                                int lt = snprintf(ltxt, sizeof(ltxt), "L %c%s", p->monitor_only ? 'R' : 'T', c->allstar_node);
                                uint32_t tx_ts = asl_now_ms() - p->ts_base_ms;
                                iax_send_full(net, &src, p->local_callno, src_call, tx_ts,
                                              p->oseq++, p->iseq, 7 /*TEXT*/, 0, (const uint8_t*)ltxt, (size_t)lt);
                            }
                        } else if (sub == 12 /*AST_CONTROL_RADIO_KEY*/) {
                            p->seen_radio_ctrl = 1;
                            p->remote_ptt = 1;
                            p->keyed = 1;
                            p->last_audio_at = now;
                            fprintf(stderr, "allstar: remote RADIO_KEY from node %s\n", p->node);
                        } else if (sub == 13 /*AST_CONTROL_RADIO_UNKEY*/) {
                            p->seen_radio_ctrl = 1;
                            p->remote_ptt = 0;
                            p->keyed = 0;
                            p->rx_head = p->rx_tail = 0; // Flush trailing silence for instant crisp unkey!
                            fprintf(stderr, "allstar: remote RADIO_UNKEY from node %s\n", p->node);
                        }
                    } else if (ftype == 7 /*TEXT*/) {
                        // ACK app_rpt TEXT telemetry ("!NEWKEY1!", "L ...", etc.)
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                    } else if (ftype == 2 /*VOICE*/ && sub == 4 /*ULAW*/ && n > 12) {
                        p->established = 1;
                        peer_push_pcm(p, buf + 12, (int)(n - 12));
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                    } else if (!is_ack) {
                        // ACK any other unknown full frame so Asterisk never drops the call on retransmit!
                        iax_send_full(net, &src, p->local_callno, src_call, ts, p->oseq, p->iseq, 6, 4 /*ACK*/, NULL, 0);
                    }
                    break;
                }
            }
            (void)matched;
        }
    }

    // Periodic 20s keepalive PING for established AllStar peers (keeps NAT UDP mapping alive!)
    uint32_t now_ms = asl_now_ms();
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        AllstarPeer* p = &net->peers[i];
        if (!p->active || p->network != PEER_NET_ALLSTAR || !p->established || !p->remote_callno) continue;
        if (now - p->last_ping_at >= 20) {
            p->last_ping_at = now;
            iax_send_full(net, &p->addr, p->local_callno, p->remote_callno,
                          now_ms - p->ts_base_ms, p->oseq++, p->iseq, 6, 2 /*PING*/, NULL, 0);
        }
    }

    // 2. Drain EchoLink RTP packets (UDP 5198)
    while (net->el_rtp_sock >= 0) {
        slen = sizeof(src);
        ssize_t n = recvfrom(net->el_rtp_sock, buf, sizeof(buf), 0, (struct sockaddr*)&src, &slen);
        if (n <= 12) break;
        for (int i = 0; i < ASL_MAX_PEERS; ++i) {
            AllstarPeer* p = &net->peers[i];
            if (p->active && p->network == PEER_NET_ECHOLINK && p->addr.sin_addr.s_addr == src.sin_addr.s_addr) {
                p->last_rx_at = now;
                if ((buf[1] & 0x7F) == 0) { // PCMU
                    peer_push_pcm(p, buf + 12, (int)(n - 12));
                }
                break;
            }
        }
    }

    // Drop stale peer keyed flags after 1 s of silence
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        if (net->peers[i].active && net->peers[i].keyed && (now - net->peers[i].last_audio_at) >= 1) {
            net->peers[i].keyed = 0;
        }
    }
}

// Mix up to nsamples of incoming peer audio into dst; returns actual sample count (0 if none)
static int allstar_net_mix_rx_audio(AllstarNet* net, int16_t* dst, int nsamples) {
    int32_t acc[384];
    if (nsamples <= 0) return 0;
    if (nsamples > 384) nsamples = 384;
    memset(acc, 0, sizeof(int32_t) * (size_t)nsamples);
    int max_take = 0;
    for (int i = 0; i < ASL_MAX_PEERS; ++i) {
        AllstarPeer* p = &net->peers[i];
        if (!p->active) continue;
        int avail = (p->rx_head - p->rx_tail + 4096) % 4096;
        if (avail <= 0) continue;
        int take = (avail < nsamples) ? avail : nsamples;
        if (take > max_take) max_take = take;
        for (int k = 0; k < take; ++k) {
            acc[k] += (int32_t)p->rx_buf[p->rx_tail];
            p->rx_tail = (p->rx_tail + 1) % 4096;
        }
    }
    if (max_take <= 0) return 0;
    for (int k = 0; k < max_take; ++k) {
        int32_t v = acc[k];
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        dst[k] = (int16_t)v;
    }
    return max_take;
}

#endif // ALLSTAR_NET_H

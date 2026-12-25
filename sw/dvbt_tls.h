// dvbt_tls.h - Lightweight In-Process mbedTLS 3.6 Server & Unified Plain/TLS Connection Layer
//
// Eliminates forked `socat` TLS proxy processes (:8488, :8489, :443) and loopback double-copies
// inside dvbt_rx_daemon and dvbt_tx_daemon while preserving the real client IP on every socket.
//
// Prioritizes NEON-friendly ChaCha20-Poly1305 (TLS 1.3 + TLS 1.2) + TLS Session Tickets for
// sub-millisecond browser reconnects on dual-core Cortex-A9.
//
// Compile with `-DDVBT_WITH_MBEDTLS -Ibuild/mbedtls/<target>/include` and link
// `-lmbedtls -lmbedx509 -lmbedcrypto`. Without `-DDVBT_WITH_MBEDTLS`, compiles as a clean
// plaintext-only stub so builds without mbedTLS continue working seamlessly.
#ifndef DVBT_TLS_H
#define DVBT_TLS_H

#include <errno.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#ifdef DVBT_WITH_MBEDTLS
#include <psa/crypto.h>
#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>
#include <mbedtls/error.h>
#include <mbedtls/pk.h>
#include <mbedtls/ssl.h>
#include <mbedtls/ssl_ciphersuites.h>
#include <mbedtls/ssl_ticket.h>
#include <mbedtls/x509_crt.h>
#endif

typedef struct {
    int ready;
#ifdef DVBT_WITH_MBEDTLS
    mbedtls_entropy_context  entropy;
    mbedtls_ctr_drbg_context ctr_drbg;
    mbedtls_x509_crt         srvcert;
    mbedtls_pk_context       pkey;
    mbedtls_ssl_config       conf;
    mbedtls_ssl_ticket_context ticket_ctx;
    int                      tickets_ok;
#endif
} DvbtTlsServer;

typedef struct {
#ifdef DVBT_WITH_MBEDTLS
    mbedtls_ssl_context ssl;
#endif
    int fd;
} DvbtTlsSession;

typedef struct {
    int             fd;
    DvbtTlsSession* tls; // NULL for plaintext TCP, non-NULL for in-process TLS
    int             keep_alive;
} DvbtConn;

#ifdef DVBT_WITH_MBEDTLS
static int dvbt_tls_bio_send(void* ctx, const unsigned char* buf, size_t len) {
    DvbtTlsSession* s = (DvbtTlsSession*)ctx;
    if (!s || s->fd < 0) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    ssize_t n = send(s->fd, buf, len, MSG_NOSIGNAL);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
            return MBEDTLS_ERR_SSL_WANT_WRITE;
        return MBEDTLS_ERR_SSL_CONN_EOF;
    }
    return (int)n;
}

static int dvbt_tls_bio_recv(void* ctx, unsigned char* buf, size_t len) {
    DvbtTlsSession* s = (DvbtTlsSession*)ctx;
    if (!s || s->fd < 0) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    ssize_t n = recv(s->fd, buf, len, 0);
    if (n == 0) return MBEDTLS_ERR_SSL_CONN_EOF;
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
            return MBEDTLS_ERR_SSL_WANT_READ;
        return MBEDTLS_ERR_SSL_CONN_EOF;
    }
    return (int)n;
}

static int dvbt_tls_bio_recv_timeout(void* ctx, unsigned char* buf, size_t len, uint32_t timeout_ms) {
    DvbtTlsSession* s = (DvbtTlsSession*)ctx;
    if (!s || s->fd < 0) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    if (timeout_ms > 0) {
        struct pollfd pfd = {.fd = s->fd, .events = POLLIN, .revents = 0};
        int pr;
        do {
            pr = poll(&pfd, 1, (int)timeout_ms);
        } while (pr < 0 && errno == EINTR);
        if (pr == 0) return MBEDTLS_ERR_SSL_TIMEOUT;
        if (pr < 0)  return MBEDTLS_ERR_SSL_CONN_EOF;
    }
    return dvbt_tls_bio_recv(ctx, buf, len);
}
#endif

static inline int dvbt_tls_server_init(DvbtTlsServer* srv, const char* cert_path, const char* key_path) {
    memset(srv, 0, sizeof(*srv));
#ifdef DVBT_WITH_MBEDTLS
    if (!cert_path || !cert_path[0] || !key_path || !key_path[0]) return -1;
    if (access(cert_path, R_OK) != 0 || access(key_path, R_OK) != 0) return -1;

    psa_status_t pst = psa_crypto_init();
    if (pst != PSA_SUCCESS) {
        fprintf(stderr, "[tls] psa_crypto_init failed (%d)\n", (int)pst);
        return -1;
    }

    mbedtls_entropy_init(&srv->entropy);
    mbedtls_ctr_drbg_init(&srv->ctr_drbg);
    mbedtls_x509_crt_init(&srv->srvcert);
    mbedtls_pk_init(&srv->pkey);
    mbedtls_ssl_config_init(&srv->conf);
    mbedtls_ssl_ticket_init(&srv->ticket_ctx);

    const char* pers = "dvbt_inproc_tls";
    int rc = mbedtls_ctr_drbg_seed(&srv->ctr_drbg, mbedtls_entropy_func, &srv->entropy,
                                   (const unsigned char*)pers, strlen(pers));
    if (rc != 0) {
        fprintf(stderr, "[tls] ctr_drbg_seed failed (-0x%04x)\n", (unsigned)(-rc));
        goto fail;
    }
    rc = mbedtls_x509_crt_parse_file(&srv->srvcert, cert_path);
    if (rc != 0) {
        fprintf(stderr, "[tls] cert parse failed %s (-0x%04x)\n", cert_path, (unsigned)(-rc));
        goto fail;
    }
    rc = mbedtls_pk_parse_keyfile(&srv->pkey, key_path, NULL, mbedtls_ctr_drbg_random, &srv->ctr_drbg);
    if (rc != 0) {
        fprintf(stderr, "[tls] key parse failed %s (-0x%04x)\n", key_path, (unsigned)(-rc));
        goto fail;
    }
    rc = mbedtls_ssl_config_defaults(&srv->conf, MBEDTLS_SSL_IS_SERVER,
                                     MBEDTLS_SSL_TRANSPORT_STREAM, MBEDTLS_SSL_PRESET_DEFAULT);
    if (rc != 0) {
        fprintf(stderr, "[tls] ssl_config_defaults failed (-0x%04x)\n", (unsigned)(-rc));
        goto fail;
    }
    mbedtls_ssl_conf_rng(&srv->conf, mbedtls_ctr_drbg_random, &srv->ctr_drbg);
    rc = mbedtls_ssl_conf_own_cert(&srv->conf, &srv->srvcert, &srv->pkey);
    if (rc != 0) {
        fprintf(stderr, "[tls] ssl_conf_own_cert failed (-0x%04x)\n", (unsigned)(-rc));
        goto fail;
    }

    // Force NEON-friendly ChaCha20-Poly1305 for TLS 1.3 on Cortex-A9 (no ARMv8 AES-CE),
    // with TLS 1.2 ChaCha20 -> AES-128-GCM fallback for any legacy client.
    // (mbedTLS 3.6 TLS 1.3 picks the client's first offered match, so offering only
    //  TLS_CHACHA20_POLY1305_SHA256 for TLS 1.3 avoids 3-4x slower software AES-256-GCM.)
    static const int k_ciphersuites[] = {
#ifdef MBEDTLS_TLS1_3_CHACHA20_POLY1305_SHA256
        MBEDTLS_TLS1_3_CHACHA20_POLY1305_SHA256,
#endif
#ifdef MBEDTLS_TLS_ECDHE_ECDSA_WITH_CHACHA20_POLY1305_SHA256
        MBEDTLS_TLS_ECDHE_ECDSA_WITH_CHACHA20_POLY1305_SHA256,
#endif
#ifdef MBEDTLS_TLS_ECDHE_RSA_WITH_CHACHA20_POLY1305_SHA256
        MBEDTLS_TLS_ECDHE_RSA_WITH_CHACHA20_POLY1305_SHA256,
#endif
#ifdef MBEDTLS_TLS_ECDHE_ECDSA_WITH_AES_128_GCM_SHA256
        MBEDTLS_TLS_ECDHE_ECDSA_WITH_AES_128_GCM_SHA256,
#endif
#ifdef MBEDTLS_TLS_ECDHE_RSA_WITH_AES_128_GCM_SHA256
        MBEDTLS_TLS_ECDHE_RSA_WITH_AES_128_GCM_SHA256,
#endif
        0
    };
    mbedtls_ssl_conf_ciphersuites(&srv->conf, k_ciphersuites);
    mbedtls_ssl_conf_preference_order(&srv->conf, MBEDTLS_SSL_SRV_CIPHERSUITE_ORDER_SERVER);

    // Enable TLS 1.3 + TLS 1.2 Session Tickets so browser reconnects skip RSA-2048 sign on Cortex-A9
#ifdef MBEDTLS_SSL_SESSION_TICKETS
    if (mbedtls_ssl_ticket_setup(&srv->ticket_ctx, mbedtls_ctr_drbg_random, &srv->ctr_drbg,
                                 MBEDTLS_CIPHER_AES_128_GCM, 86400) == 0) {
        mbedtls_ssl_conf_session_tickets_cb(&srv->conf, mbedtls_ssl_ticket_write,
                                            mbedtls_ssl_ticket_parse, &srv->ticket_ctx);
#ifdef MBEDTLS_SSL_PROTO_TLS1_3
        mbedtls_ssl_conf_tls13_key_exchange_modes(&srv->conf, MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_ALL);
        mbedtls_ssl_conf_new_session_tickets(&srv->conf, 2);
#endif
        srv->tickets_ok = 1;
    }
#endif

    srv->ready = 1;
    fprintf(stderr, "[tls] In-process mbedTLS 3.6 ready (ChaCha20-Poly1305 priority, tickets=%s, cert=%s)\n",
            srv->tickets_ok ? "on" : "off", cert_path);
    return 0;

fail:
    mbedtls_ssl_ticket_free(&srv->ticket_ctx);
    mbedtls_ssl_config_free(&srv->conf);
    mbedtls_pk_free(&srv->pkey);
    mbedtls_x509_crt_free(&srv->srvcert);
    mbedtls_ctr_drbg_free(&srv->ctr_drbg);
    mbedtls_entropy_free(&srv->entropy);
    return -1;
#else
    (void)cert_path; (void)key_path;
    return -1;
#endif
}

static inline void dvbt_tls_server_free(DvbtTlsServer* srv) {
    if (!srv || !srv->ready) return;
#ifdef DVBT_WITH_MBEDTLS
    mbedtls_ssl_ticket_free(&srv->ticket_ctx);
    mbedtls_ssl_config_free(&srv->conf);
    mbedtls_pk_free(&srv->pkey);
    mbedtls_x509_crt_free(&srv->srvcert);
    mbedtls_ctr_drbg_free(&srv->ctr_drbg);
    mbedtls_entropy_free(&srv->entropy);
#endif
    srv->ready = 0;
}

static inline void dvbt_conn_init_plain(DvbtConn* c, int fd) {
    c->fd = fd;
    c->tls = NULL;
    c->keep_alive = 0;
}

static inline int dvbt_conn_handshake(DvbtConn* c, DvbtTlsServer* srv, int fd, int timeout_ms) {
    c->fd = fd;
    c->tls = NULL;
    c->keep_alive = 0;
#ifdef DVBT_WITH_MBEDTLS
    if (!srv || !srv->ready || fd < 0) return -1;
    DvbtTlsSession* s = (DvbtTlsSession*)calloc(1, sizeof(DvbtTlsSession));
    if (!s) return -1;
    s->fd = fd;
    mbedtls_ssl_init(&s->ssl);
    if (mbedtls_ssl_setup(&s->ssl, &srv->conf) != 0) {
        mbedtls_ssl_free(&s->ssl);
        free(s);
        return -1;
    }
    mbedtls_ssl_set_bio(&s->ssl, s, dvbt_tls_bio_send, dvbt_tls_bio_recv, dvbt_tls_bio_recv_timeout);
    struct timeval tv = { timeout_ms / 1000, (timeout_ms % 1000) * 1000 };
    if (timeout_ms <= 0) { tv.tv_sec = 4; tv.tv_usec = 0; }
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    int rc;
    while ((rc = mbedtls_ssl_handshake(&s->ssl)) != 0) {
        if (rc == MBEDTLS_ERR_SSL_WANT_READ || rc == MBEDTLS_ERR_SSL_WANT_WRITE) {
            struct pollfd pfd = {.fd = fd, .events = (rc == MBEDTLS_ERR_SSL_WANT_READ) ? POLLIN : POLLOUT};
            int pr = poll(&pfd, 1, timeout_ms > 0 ? timeout_ms : 4000);
            if (pr <= 0) break;
            continue;
        }
        break;
    }
    if (rc != 0) {
        mbedtls_ssl_free(&s->ssl);
        free(s);
        return -1;
    }
    c->tls = s;
    return 0;
#else
    (void)srv; (void)timeout_ms;
    return -1;
#endif
}

static inline int dvbt_conn_has_pending(const DvbtConn* c) {
#ifdef DVBT_WITH_MBEDTLS
    if (c && c->tls) return (mbedtls_ssl_get_bytes_avail(&c->tls->ssl) > 0) ? 1 : 0;
#else
    (void)c;
#endif
    return 0;
}

static inline ssize_t dvbt_conn_recv(DvbtConn* c, void* buf, size_t len) {
    if (!c || c->fd < 0) return -1;
#ifdef DVBT_WITH_MBEDTLS
    if (c->tls) {
        for (;;) {
            int rc = mbedtls_ssl_read(&c->tls->ssl, (unsigned char*)buf, len);
            if (rc > 0) return (ssize_t)rc;
            if (rc == 0 || rc == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY || rc == MBEDTLS_ERR_SSL_CONN_EOF)
                return 0;
            if (rc == MBEDTLS_ERR_SSL_WANT_READ || rc == MBEDTLS_ERR_SSL_WANT_WRITE) {
                errno = EAGAIN;
                return -1;
            }
            if (rc == MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET) continue;
            errno = EIO;
            return -1;
        }
    }
#endif
    return recv(c->fd, buf, len, 0);
}

static inline ssize_t dvbt_conn_recv_nb(DvbtConn* c, void* buf, size_t len) {
    if (!c || c->fd < 0) return -1;
#ifdef DVBT_WITH_MBEDTLS
    if (c->tls) {
        // Non-blocking read on an O_NONBLOCK socket (or after checking poll/pending)
        int rc = mbedtls_ssl_read(&c->tls->ssl, (unsigned char*)buf, len);
        if (rc > 0) return (ssize_t)rc;
        if (rc == 0 || rc == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY || rc == MBEDTLS_ERR_SSL_CONN_EOF)
            return 0;
        if (rc == MBEDTLS_ERR_SSL_WANT_READ || rc == MBEDTLS_ERR_SSL_WANT_WRITE ||
            rc == MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET) {
            errno = EAGAIN;
            return -1;
        }
        errno = EIO;
        return -1;
    }
#endif
    return recv(c->fd, buf, len, MSG_DONTWAIT);
}

// Blocking send-all (plaintext or TLS). Returns 0 on success, -1 on error.
static inline int dvbt_conn_send_all(DvbtConn* c, const void* buf, size_t len) {
    if (!c || c->fd < 0) return -1;
    const uint8_t* p = (const uint8_t*)buf;
#ifdef DVBT_WITH_MBEDTLS
    if (c->tls) {
        while (len > 0) {
            size_t chunk = (len > 16384U) ? 16384U : len;
            int rc = mbedtls_ssl_write(&c->tls->ssl, p, chunk);
            if (rc > 0) {
                p += (size_t)rc;
                len -= (size_t)rc;
            } else if (rc == MBEDTLS_ERR_SSL_WANT_WRITE || rc == MBEDTLS_ERR_SSL_WANT_READ) {
                struct pollfd pfd = {.fd = c->fd, .events = (rc == MBEDTLS_ERR_SSL_WANT_READ) ? POLLIN : POLLOUT};
                int pr = poll(&pfd, 1, 5000);
                if (pr <= 0) return -1;
            } else {
                return -1;
            }
        }
        return 0;
    }
#endif
    while (len > 0) {
        ssize_t n = send(c->fd, p, len, MSG_NOSIGNAL);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                struct pollfd pfd = {.fd = c->fd, .events = POLLOUT};
                if (poll(&pfd, 1, 5000) <= 0) return -1;
                continue;
            }
            return -1;
        }
        p += (size_t)n;
        len -= (size_t)n;
    }
    return 0;
}

// Non-blocking send (for /stream.ts broadcaster on O_NONBLOCK socket).
// Returns: >0 bytes written, -2 if EAGAIN/WANT_WRITE (caller waits POLLOUT), -1 on fatal error.
static inline ssize_t dvbt_conn_send_nb(DvbtConn* c, const void* buf, size_t len) {
    if (!c || c->fd < 0) return -1;
#ifdef DVBT_WITH_MBEDTLS
    if (c->tls) {
        size_t chunk = (len > 16384U) ? 16384U : len;
        int rc = mbedtls_ssl_write(&c->tls->ssl, (const unsigned char*)buf, chunk);
        if (rc > 0) return (ssize_t)rc;
        if (rc == MBEDTLS_ERR_SSL_WANT_WRITE || rc == MBEDTLS_ERR_SSL_WANT_READ) return -2;
        return -1;
    }
#endif
    ssize_t n = send(c->fd, buf, len, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n > 0) return n;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return -2;
    return -1;
}

static inline void dvbt_conn_close(DvbtConn* c) {
    if (!c) return;
#ifdef DVBT_WITH_MBEDTLS
    if (c->tls) {
        // Best-effort non-blocking close_notify (never stalls teardown)
        (void)mbedtls_ssl_close_notify(&c->tls->ssl);
        mbedtls_ssl_free(&c->tls->ssl);
        free(c->tls);
        c->tls = NULL;
    }
#endif
    if (c->fd >= 0) {
        close(c->fd);
        c->fd = -1;
    }
}

#endif // DVBT_TLS_H

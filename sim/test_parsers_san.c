// Host-side ASan + UBSan unit & randomized corpus harness for network/TS parsers
// Covers: sw/dvbt_auth.h, sw/dvbt_ts_probe.h, sw/dvbt_pts_probe.h, sw/dvbt_si.h, sw/dvbt_mux.h
#define _GNU_SOURCE
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../sw/dvbt_auth.h"
#include "../sw/dvbt_ts_probe.h"
#include "../sw/dvbt_pts_probe.h"
#include "../sw/dvbt_mux.h"
#include "../sw/dvbt_ws_pacer.h"

static uint32_t rng_state = 0x13579BDFU;
static uint32_t xorshift32(void) {
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static void test_auth_parsers(void) {
    char out[64];
    int b = 0;
    long long v = 0;

    // 1. JSON string / bool / ll edge cases
    const char* json_cases[] = {
        "",
        "{}",
        "{\"k\":\"v\"}",
        "{\"k\":\"\\\"escaped\\\\\\n\\t\"}",
        "{\"k\":\"unterminated",
        "{\"k\":",
        "{\"k\":true,\"n\":-9223372036854775807}",
        "{\"k\":false,\"n\":9223372036854775807}",
        "{\"k\":9999999999999999999999999999999999999}",
        "{\"k\":\"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\"}",
        "{\"key_prefix\":1,\"k\":42}",
        "{\"k\":null}",
    };
    for (size_t i = 0; i < sizeof(json_cases) / sizeof(json_cases[0]); ++i) {
        (void)dvbt_auth_jstr(json_cases[i], "k", out, sizeof(out));
        (void)dvbt_auth_jstr(json_cases[i], "k", out, 1);
        (void)dvbt_auth_jbool(json_cases[i], "k", &b);
        (void)dvbt_auth_jll(json_cases[i], "n", &v);
        (void)dvbt_auth_jll(json_cases[i], "k", &v);
    }

    // Randomized JSON-like payloads
    char fuzz_buf[257];
    for (int iter = 0; iter < 5000; ++iter) {
        size_t len = xorshift32() % 256U;
        for (size_t j = 0; j < len; ++j) {
            static const char alph[] = "{}\":,truefals0123456789-\\ \t\r\nabk";
            fuzz_buf[j] = alph[xorshift32() % (sizeof(alph) - 1U)];
        }
        fuzz_buf[len] = '\0';
        (void)dvbt_auth_jstr(fuzz_buf, "k", out, sizeof(out));
        (void)dvbt_auth_jbool(fuzz_buf, "k", &b);
        (void)dvbt_auth_jll(fuzz_buf, "k", &v);
    }

    // 2. HTTP Origin / Host / Path traversal / Client IP / Token extraction
    assert(dvbt_path_is_safe("/") == 1);
    assert(dvbt_path_is_safe("/api/status") == 1);
    assert(dvbt_path_is_safe("/../etc/passwd") == 0);
    assert(dvbt_path_is_safe("/%2e%2e/etc/passwd") == 0);
    assert(dvbt_path_is_safe("/%2E%2fsecret") == 0);
    assert(dvbt_path_is_safe("/foo\\bar") == 0);
    assert(dvbt_path_is_safe("/foo%00bar") == 0);
    assert(dvbt_path_is_safe("") == 0);
    assert(dvbt_path_is_safe(NULL) == 0);

    const char* http_cases[] = {
        "GET / HTTP/1.1\r\nHost: 192.168.1.10\r\nOrigin: http://192.168.1.10:8089\r\n\r\n",
        "GET / HTTP/1.1\r\nHost: 192.168.1.10\r\nOrigin: https://evil.example\r\n\r\n",
        "GET / HTTP/1.1\r\nHost: 192.168.1.10\r\nOrigin: null\r\n\r\n",
        "GET / HTTP/1.1\r\nHost: [::1]:8089\r\nOrigin: http://[::1]\r\n\r\n",
        "GET / HTTP/1.1\r\nHost: [unterminated\r\nOrigin: http://[unterminated\r\n\r\n",
        "GET / HTTP/1.1\r\nHost: 127.0.0.1:8089\r\nX-Forwarded-Host: sdr.example.com\r\nOrigin: https://sdr.example.com\r\n\r\n",
        "GET /?token=0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef HTTP/1.1\r\nCF-Ray: abc\r\nCF-Connecting-IP: 203.0.113.5\r\n\r\n",
        "GET / HTTP/1.1\r\nCookie: foo=1; dvbt_auth=0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef\r\nX-Real-IP: 198.51.100.7\r\n\r\n",
        "GET / HTTP/1.1\r\nAuthorization: Bearer bad\r\nCF-Ray: x\r\nCF-Connecting-IP: not-an-ip;rm -rf\r\n\r\n",
        "\r\n\r\n",
        "",
    };
    assert(dvbt_origin_allowed(http_cases[0]) == 1);
    assert(dvbt_origin_allowed(http_cases[1]) == 0);
    assert(dvbt_origin_allowed(http_cases[2]) == 0);
    assert(dvbt_origin_allowed(http_cases[3]) == 1);
    assert(dvbt_origin_allowed(http_cases[5]) == 1);

    char ip[48], tok[65];
    for (size_t i = 0; i < sizeof(http_cases) / sizeof(http_cases[0]); ++i) {
        (void)dvbt_origin_allowed(http_cases[i]);
        dvbt_auth_client_ip(http_cases[i], "127.0.0.1", ip);
        dvbt_auth_client_ip(http_cases[i], "198.51.100.1", ip);
        (void)dvbt_auth_extract_token(http_cases[i], "/?token=abc", tok);
    }

    // 3. Rate limiter wrap-around & eviction
    DvbtRateTable rt;
    memset(&rt, 0, sizeof(rt));
    for (int i = 0; i < DVBT_AUTH_RL_SLOTS * 3; ++i) {
        char rip[32];
        snprintf(rip, sizeof(rip), "10.0.%d.%d", i / 256, i & 255);
        long wait_s = 0;
        (void)dvbt_rl_check(&rt, rip, &wait_s);
        dvbt_rl_record_fail(&rt, rip, 3, 10);
        dvbt_rl_record_fail(&rt, rip, 3, 10);
        dvbt_rl_record_fail(&rt, rip, 3, 10);
        assert(dvbt_rl_check(&rt, rip, &wait_s) == 0);
        dvbt_rl_clear(&rt, rip);
        assert(dvbt_rl_check(&rt, rip, &wait_s) == 1);
    }
    printf("  PASS auth/HTTP/JSON/rate-limit parser fuzz (5000+ cases)\n");
}

static void test_ts_and_mux_parsers(void) {
    DvbtTsProbe pr;
    ts_probe_reset(&pr);
    pts_probe_open();

    // Feed random & adversarial 188B TS packets into ts_probe_pkt + pts_probe_pkt
    uint8_t pkt[188];
    for (int i = 0; i < 20000; ++i) {
        for (int j = 0; j < 188; ++j) pkt[j] = (uint8_t)(xorshift32() & 0xFFU);
        pkt[0] = 0x47;
        // Bias some packets toward PAT (PID 0) and current PMT PID with PUSI=1
        if ((i & 3) == 0) {
            pkt[1] = 0x40;
            pkt[2] = 0x00;
        } else if ((i & 3) == 1 && pr.pmt_pid) {
            pkt[1] = (uint8_t)(0x40 | ((pr.pmt_pid >> 8) & 0x1F));
            pkt[2] = (uint8_t)(pr.pmt_pid & 0xFF);
        }
        ts_probe_pkt(&pr, pkt);
        pts_probe_pkt(pkt);
    }

    // Feed adversarial packets into Mux (PAT/PMT/PCR/section reassembly + output scheduler)
    Mux* m = (Mux*)calloc(1, sizeof(Mux));
    assert(m != NULL);
    mux_init(m);
    m->enabled = 1;
    m->n_src = 1;
    m->tsid = 435; m->onid = 435; m->network_id = 435;
    m->src[0].enabled = 1;
    m->src[0].sid = 435;
    m->src[0].lcn = 1;
    m->src[0].pid_base = 0x0640;
    m->src[0].priority = 1;
    m->muxrate_bps = 2488235;
    snprintf(m->callsign, sizeof(m->callsign), "N0CALL");

    int64_t t_ns = 1000000000LL;
    uint8_t out_pkt[188];
    for (int i = 0; i < 5000; ++i) {
        for (int j = 0; j < 188; ++j) pkt[j] = (uint8_t)(xorshift32() & 0xFFU);
        pkt[0] = 0x47;
        if ((i % 16) == 0) {
            // Valid PAT pointing to PMT 0x0640
            uint16_t sid = 435, pmt = 0x0640;
            uint8_t sec[128];
            size_t sl = si_build_pat(sec, sizeof(sec), 435, (unsigned)(i & 31), SI_PID_NIT, 1, &sid, &pmt);
            uint8_t cc = (uint8_t)(i & 15);
            uint8_t pkts[2][188];
            int np = si_section_to_ts(sec, sl, SI_PID_PAT, &cc, pkts, 2);
            if (np > 0) mux_source_push(m, 0, pkts[0], np, t_ns);
        } else if ((i % 16) == 1) {
            // Valid PMT with H.265 + MP2
            SiEs es[2];
            memset(es, 0, sizeof(es));
            es[0].stream_type = 0x24; es[0].pid = 0x0641;
            es[1].stream_type = 0x03; es[1].pid = 0x0642;
            uint8_t sec[128];
            size_t sl = si_build_pmt(sec, sizeof(sec), 435, (unsigned)(i & 31), 0x0641, es, 2);
            uint8_t cc = (uint8_t)(i & 15);
            uint8_t pkts[2][188];
            int np = si_section_to_ts(sec, sl, 0x0640, &cc, pkts, 2);
            if (np > 0) mux_source_push(m, 0, pkts[0], np, t_ns);
        } else {
            mux_source_push(m, 0, pkt, 1, t_ns);
        }
        mux_next(m, out_pkt, t_ns, 1700000000);
        assert(out_pkt[0] == 0x47);
        t_ns += 600000LL;
    }

    char jbuf[4096];
    (void)mux_status_json(m, jbuf, sizeof(jbuf));
    free(m);

    // Deterministic + fuzz validation of WsTsPacer (in-process /ws/tx CBR PCR/PAT/PMT/CC restamper)
    WsTsPacer wp;
    ws_pacer_reset(&wp, 1);
    wp.active = 1;
    uint8_t pat_sec[64], pmt_sec[64], pat_pkts[2][188], pmt_pkts[2][188];
    uint16_t sid = 435, pmt_pid = 0x0640;
    size_t pl = si_build_pat(pat_sec, sizeof(pat_sec), 435, 0, SI_PID_NIT, 1, &sid, &pmt_pid);
    uint8_t tmp_cc = 0;
    assert(si_section_to_ts(pat_sec, pl, SI_PID_PAT, &tmp_cc, pat_pkts, 2) == 1);
    SiEs wes[2];
    memset(wes, 0, sizeof(wes));
    wes[0].stream_type = 0x24; wes[0].pid = 0x0641;
    wes[1].stream_type = 0x03; wes[1].pid = 0x0642;
    size_t ml = si_build_pmt(pmt_sec, sizeof(pmt_sec), 435, 0, 0x0641, wes, 2);
    tmp_cc = 0;
    assert(si_section_to_ts(pmt_sec, ml, 0x0640, &tmp_cc, pmt_pkts, 2) == 1);

    int64_t wall_ns = 1000000000LL;
    uint8_t expected_cc[8192];
    uint8_t seen_cc[8192];
    memset(expected_cc, 0, sizeof(expected_cc));
    memset(seen_cc, 0, sizeof(seen_cc));
    int64_t prev_pcr_slot = -1;
    int64_t max_pcr_gap_ns = 0;
    uint64_t prev_pcr_val = 0;
    int pat_count = 0, pmt_count = 0, sdt_due_count = 0;
    int fed_pat = 0, fed_pmt = 0;

    // Simulate 1.2 s across a live mid-stream muxrate switch: 250 kHz (200 kbps) -> 6 MHz (4.524 Mbps)
    for (int slot = 0; slot < 2500; ++slot) {
        int muxrate = (slot < 300) ? 200000 : 4524000;
        int64_t t_slot = ws_pacer_advance_slot(&wp, muxrate, wall_ns);
        wall_ns = t_slot;
        uint8_t op[188];
        int due = ws_pacer_step_due(&wp, op, t_slot);
        if (due == 2) {
            sdt_due_count++;
            continue;
        }
        if (due == 0) {
            if (!fed_pat) {
                memcpy(op, pat_pkts[0], 188);
                fed_pat = 1;
            } else if (!fed_pmt) {
                memcpy(op, pmt_pkts[0], 188);
                fed_pmt = 1;
            } else if ((slot % 100) == 2) {
                // Simulated browser video frame start carrying PCR = PTS (100 ms apart)
                memset(op, 0xAA, 188);
                op[0] = 0x47; op[1] = 0x46; op[2] = 0x41; op[3] = 0x30;
                op[4] = 7; op[5] = 0x10;
                uint64_t in_pcr = (uint64_t)((t_slot - 1000000000LL) * 27LL / 1000LL) + 2700000ULL;
                mux_pcr_set(op, in_pcr);
            } else {
                // Media continuation packet on video PID
                memset(op, 0x55, 188);
                op[0] = 0x47; op[1] = 0x06; op[2] = 0x41; op[3] = 0x10;
            }
            ws_pacer_process_pkt(&wp, op, t_slot);
        }
        assert(op[0] == 0x47);
        uint16_t pid = (uint16_t)(((op[1] & 0x1F) << 8) | op[2]);
        uint8_t afc = (op[3] >> 4) & 3U;
        uint8_t cc = op[3] & 0x0FU;
        if (pid != 0x1FFF) {
            if (afc & 1U) {
                if (seen_cc[pid]) assert(cc == expected_cc[pid]);
                expected_cc[pid] = (uint8_t)((cc + 1U) & 0x0FU);
                seen_cc[pid] = 1;
            } else if (seen_cc[pid]) {
                assert(cc == (uint8_t)((expected_cc[pid] - 1U) & 0x0FU));
            }
        }
        if (pid == 0x0000) pat_count++;
        if (pid == 0x0640) pmt_count++;
        uint64_t pcr_out = 0;
        if (pid == 0x0641 && mux_pcr_get(op, &pcr_out)) {
            if (prev_pcr_slot >= 0) {
                int64_t gap = t_slot - prev_pcr_slot;
                if (gap > max_pcr_gap_ns) max_pcr_gap_ns = gap;
                assert(pcr_out >= prev_pcr_val);
            }
            prev_pcr_slot = t_slot;
            prev_pcr_val = pcr_out;
        }
    }
    assert(wp.pcr_locked == 1);
    assert(wp.pcr_restamped > 10);
    assert(wp.pcr_inserted > 10);
    assert(pat_count >= 5 && pmt_count >= 5 && sdt_due_count >= 2);
    assert(max_pcr_gap_ns <= 32000000LL); // well below 40 ms DVB spec even across 250 kHz -> 6 MHz switch!

    // Fuzz WsTsPacer with 5000 random packets
    for (int i = 0; i < 5000; ++i) {
        for (int j = 0; j < 188; ++j) pkt[j] = (uint8_t)(xorshift32() & 0xFFU);
        pkt[0] = 0x47;
        ws_pacer_process_pkt(&wp, pkt, wall_ns + (int64_t)i * 500000LL);
    }
    printf("  PASS TS probe / PTS probe / SI / Mux / WsTsPacer (max PCR gap=%.1f ms, 0 CC err, 30000+ pkts)\n",
           (double)max_pcr_gap_ns / 1e6);
}

int main(void) {
    printf("=== Running ASan/UBSan C Parser Fuzz Harness ===\n");
    test_auth_parsers();
    test_ts_and_mux_parsers();
    printf("=== ALL C PARSER SANITIZER CHECKS PASSED ===\n");
    return 0;
}

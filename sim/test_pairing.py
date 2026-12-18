#!/usr/bin/env python3
"""
End-to-end tests for TEZUKA / Carlos device pairing across dvbt_tx_daemon,
dvbt_rx_daemon, and dvbt_ssdpd.

Runs completely offline on localhost ephemeral ports using temporary state files
(DVBT_*_FILE env overrides) — no SDR hardware or root privileges needed.

Usage:
  python3 sim/test_pairing.py
"""
import argparse
import hashlib
import http.client
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FAILS = []


def check(cond, desc):
    print(("  PASS " if cond else "  FAIL ") + desc)
    if not cond:
        FAILS.append(desc)


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_port(port, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return True
        except OSError:
            time.sleep(0.05)
    return False


def req_http(port, method, path, body=None, headers=None, read_limit=None):
    hdrs = dict(headers or {})
    data = None
    if body is not None:
        if isinstance(body, (dict, list)):
            data = json.dumps(body).encode("utf-8")
            hdrs.setdefault("Content-Type", "application/json")
        elif isinstance(body, str):
            data = body.encode("utf-8")
        else:
            data = body
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
    try:
        conn.request(method, path, body=data, headers=hdrs)
        resp = conn.getresponse()
        raw = resp.read(read_limit) if read_limit is not None else resp.read()
        out_hdrs = {k.lower(): v for k, v in resp.getheaders()}
        parsed = None
        if "application/json" in out_hdrs.get("content-type", ""):
            try:
                parsed = json.loads(raw.decode("utf-8"))
            except Exception:
                parsed = None
        return resp.status, out_hdrs, raw.decode("utf-8", "replace"), parsed
    finally:
        conn.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--txd", default=os.path.join(ROOT, "sim/dvbt_tx_daemon"))
    ap.add_argument("--rxd", default=os.path.join(ROOT, "sim/dvbt_rx_daemon"))
    ap.add_argument("--ssdpd", default=os.path.join(ROOT, "sim/dvbt_ssdpd"))
    args = ap.parse_args()

    tmp = tempfile.mkdtemp(prefix="dvbt_pair_test_")
    cfg = os.path.join(tmp, "cfg")
    os.makedirs(cfg, exist_ok=True)

    auth_file = os.path.join(cfg, "auth.json")
    users_file = os.path.join(cfg, "users.json")
    sess_file = os.path.join(tmp, "sessions.txt")
    pair_file = os.path.join(cfg, "paired.json")
    pair_code_file = os.path.join(tmp, "pair_code.txt")
    net_lock_file = os.path.join(cfg, "net_lock.json")
    access_log_file = os.path.join(cfg, "access.log")
    ntp_file = os.path.join(cfg, "ntp.json")

    tx_port = free_port()
    rx_port = free_port()
    ssdp_port = free_port()

    env = os.environ.copy()
    env.update({
        "DVBT_AUTH_FILE": auth_file,
        "DVBT_USERS_FILE": users_file,
        "DVBT_SESS_FILE": sess_file,
        "DVBT_PAIR_FILE": pair_file,
        "DVBT_PAIR_CODE_FILE": pair_code_file,
        "DVBT_NET_LOCK_FILE": net_lock_file,
        "DVBT_ACCESS_LOG_FILE": access_log_file,
        "DVBT_NTP_FILE": ntp_file,
    })

    txd = subprocess.Popen(
        [args.txd, "-p", str(tx_port), "-f", "0", "-H", os.path.join(ROOT, "web/tx_standalone.html")],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    rxd = subprocess.Popen(
        [args.rxd, "-T", "-i", "-", "-w", str(rx_port), "-W", os.path.join(ROOT, "web")],
        env=env, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    ssdpd = subprocess.Popen(
        [args.ssdpd, "-c", cfg, "-p", str(ssdp_port), "-L", "-R", str(rx_port), "-T", str(tx_port)],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )

    try:
        check(wait_port(tx_port), f"TX daemon listening on :{tx_port}")
        check(wait_port(rx_port), f"RX daemon listening on :{rx_port}")
        check(wait_port(ssdp_port), f"SSDP HTTP listening on :{ssdp_port}")

        print("=== 1. Open LAN Mode & First-Device Pairing ===")
        st, _, _, dj = req_http(ssdp_port, "GET", "/device.json")
        au = (dj or {}).get("auth", {})
        check(
            st == 200 and au.get("type") == "pairing" and au.get("enabled") is False
            and au.get("pairing") is True
            and au.get("pair", "").endswith(f":{tx_port}/api/pair")
            and au.get("status", "").endswith(f":{tx_port}/api/pair/status")
            and au.get("code_page", "").endswith(f":{tx_port}/pair")
            and au.get("login", "").endswith(f":{tx_port}/api/auth/login"),
            "device.json advertises pairing + session URLs (enabled=false on open LAN)",
        )

        st, _, _, j = req_http(tx_port, "GET", "/api/pair/status")
        check(
            st == 200 and j and j["ok"] and j["pairing"] is True and j["paired"] is False
            and j["devices"] == 0 and j["code_required"] is False,
            "GET /api/pair/status (0 devices, open LAN -> code_required=false)",
        )

        st, _, _, j = req_http(tx_port, "GET", "/api/pair/code")
        check(st == 200 and j and j["ok"] and j["code_required"] is False and j["code"] == "",
              "GET /api/pair/code (0 devices, open LAN -> no code needed yet)")

        # Cloudflare / Remote must fail closed on open LAN mode
        cf_hdrs = {"CF-Ray": "8a1b2c3d-SEA", "CF-Connecting-IP": "198.51.100.42"}
        st, _, _, j = req_http(tx_port, "GET", "/api/pair/status", headers=cf_hdrs)
        check(st == 403 and j and j.get("remote_locked") is True,
              "GET /api/pair/status blocked via Cloudflare in open LAN mode")
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "RemoteEvil"}, headers=cf_hdrs)
        check(st == 403 and j and j.get("remote_locked") is True,
              "POST /api/pair blocked via Cloudflare in open LAN mode")
        st, _, _, _ = req_http(tx_port, "GET", "/pair", headers=cf_hdrs)
        check(st == 403, "GET /pair blocked via Cloudflare in open LAN mode")

        # CSRF cross-origin POST must be rejected
        st, _, _, _ = req_http(tx_port, "POST", "/api/pair", body={"name": "CsrfApp"},
                               headers={"Origin": "https://evil.example"})
        check(st == 403, "POST /api/pair rejects foreign Origin header (CSRF)")

        # First device pairs without a code
        st, hdrs, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "TEZUKA iPhone"})
        tok1 = (j or {}).get("token", "")
        id1 = (j or {}).get("id", "")
        check(
            st == 200 and j and j["ok"] and len(tok1) == 64 and len(id1) == 8 and j.get("first") is True
            and f"dvbt_auth={tok1}" in hdrs.get("set-cookie", "") and "HttpOnly" in hdrs.get("set-cookie", ""),
            "First device pairs without code -> 64-hex token + HttpOnly cookie",
        )

        # Verify paired.json stores SHA-256 hash, never plaintext token
        p_raw = open(pair_file, "r", encoding="utf-8").read()
        tok1_hash = hashlib.sha256(tok1.encode()).hexdigest()
        check(tok1 not in p_raw and tok1_hash in p_raw,
              "paired.json stores SHA-256 hash only, never plaintext token")

        st, _, _, j = req_http(tx_port, "GET", "/api/pair/status", headers={"Authorization": f"Bearer {tok1}"})
        check(
            st == 200 and j and j["paired"] is True and j["devices"] == 1
            and j["id"] == id1 and j["name"] == "TEZUKA iPhone" and j["code_required"] is False,
            "GET /api/pair/status recognizes paired Bearer token",
        )

        print("=== 2. Second Device Pairing (6-Digit Single-Use Code) ===")
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "TEZUKA Android"})
        check(st == 403 and j and j.get("code_required") is True,
              "Second device without code -> 403 code_required=true")

        st, _, _, j = req_http(tx_port, "GET", "/api/pair/code")
        code2 = (j or {}).get("code", "")
        check(st == 200 and j and j["code_required"] is True and len(code2) == 6 and code2.isdigit(),
              f"GET /api/pair/code returns 6-digit code ({code2})")

        bad_code = "000000" if code2 != "000000" else "999999"
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "TEZUKA Android", "code": bad_code})
        check(st == 403 and j and j.get("code_required") is True, "Wrong 6-digit code -> 403")

        # Send code as integer (Carlos's API supports both string and integer)
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "TEZUKA Android", "code": int(code2)})
        tok2 = (j or {}).get("token", "")
        id2 = (j or {}).get("id", "")
        check(st == 200 and j and j["ok"] and len(tok2) == 64 and j.get("first") is False,
              "Second device pairs with integer 6-digit code")

        # Replay of used code must fail
        st, _, _, _ = req_http(tx_port, "POST", "/api/pair", body={"name": "ReplayApp", "code": code2})
        check(st == 403, "Reused 6-digit code is rejected (strictly single-use)")

        st, _, _, j = req_http(tx_port, "GET", "/api/pair/devices", headers={"Authorization": f"Bearer {tok2}"})
        devs = (j or {}).get("devices", [])
        check(
            st == 200 and len(devs) == 2
            and any(d["id"] == id2 and d["self"] is True for d in devs)
            and any(d["id"] == id1 and d["self"] is False for d in devs),
            "GET /api/pair/devices lists both devices with accurate self flag",
        )

        # Unpair self (empty body)
        st, _, _, j = req_http(tx_port, "POST", "/api/pair/unpair", body={},
                               headers={"Authorization": f"Bearer {tok2}"})
        check(st == 200 and j and j["ok"] is True, "POST /api/pair/unpair {} unpairs calling device")
        st, _, _, j = req_http(tx_port, "GET", "/api/pair/status", headers={"Authorization": f"Bearer {tok2}"})
        check(st == 200 and j and j["paired"] is False and j["devices"] == 1,
              "Unpaired device token is immediately no longer paired")

        print("=== 3. Password-Protected Mode + Multi-Daemon Auth + RBAC ===")
        st, _, _, j = req_http(tx_port, "POST", "/api/auth/config", body={
            "enabled": True, "username": "w7admin", "password": "StrongPass99!"
        })
        adm_tok = (j or {}).get("token", "")
        check(st == 200 and j and j["ok"] and len(adm_tok) == 64,
              "Enabled password protection (admin session created)")

        st, _, _, dj = req_http(ssdp_port, "GET", "/device.json")
        check(st == 200 and dj["auth"]["type"] == "pairing" and dj["auth"]["enabled"] is True,
              "device.json updates auth.enabled=true with type=pairing")

        # Unauthenticated calls fail with 401 auth_required=true on BOTH daemons
        st, _, _, j = req_http(tx_port, "GET", "/api/tx/status")
        check(st == 401 and j and j.get("auth_required") is True,
              "TX daemon rejects unauthenticated request with 401 auth_required=true")
        st, _, _, j = req_http(rx_port, "GET", "/api/status")
        check(st == 401 and j and j.get("auth_required") is True,
              "RX daemon rejects unauthenticated request with 401 auth_required=true")

        # Paired device tok1 stays authenticated across BOTH daemons!
        st, _, _, j = req_http(tx_port, "GET", "/api/tx/status", headers={"Authorization": f"Bearer {tok1}"})
        check(
            st == 200 and j and j.get("ok") is True and "device_name" in j
            and isinstance(j.get("safety"), dict) and "op_mode" in j["safety"]
            and "netmode_rem_s" in j["safety"],
            "Paired device token accesses TX daemon /api/tx/status (with device_name + op_mode)",
        )
        st, _, _, j = req_http(tx_port, "POST", "/api/tx/heartbeat", body={},
                               headers={"Authorization": f"Bearer {tok1}"})
        check(st == 200 and j and j.get("ok") is True and "op_mode" in j,
              "POST /api/tx/heartbeat returns op_mode for app compatibility")
        st, _, _, j = req_http(tx_port, "GET", "/api/auth/status", headers={"Authorization": f"Bearer {tok1}"})
        check(
            st == 200 and j and j["authenticated"] is True and j["paired"] is True
            and j["role"] == "admin" and j["username"] == "TEZUKA iPhone",
            "GET /api/auth/status reports paired=true, role=admin, username=<device name>",
        )
        st, _, _, j = req_http(rx_port, "GET", "/api/status", headers={"Authorization": f"Bearer {tok1}"})
        check(
            st == 200 and j is not None
            and all(k in j for k in (
                "device_name", "mer_db", "tps", "rx_note", "decoder",
                "capabilities", "locks", "cfo_hz", "ts_bitrate_bps", "repeat_out", "bw_mhz",
            ))
            and isinstance(j["locks"], dict) and "stage" in j["locks"]
            and isinstance(j["decoder"], dict) and "modulation" in j["decoder"]
            and isinstance(j["capabilities"], dict) and "modulations" in j["capabilities"],
            "RX /api/status exposes full companion app telemetry (MER/TPS/decoder/caps/locks/device_name)",
        )
        st, _, _, j = req_http(rx_port, "POST", "/api/repeat", body={"enabled": False},
                               headers={"Authorization": f"Bearer {tok1}"})
        check(st == 200 and j and j.get("ok") is True and j.get("repeat_out") is False,
              "Paired device token can toggle RX POST /api/repeat")
        st, _, _, j = req_http(rx_port, "GET", "/api/metrics", headers={"Authorization": f"Bearer {tok1}"})
        check(st == 200 and j is not None, "Paired device token has admin access to RX /api/metrics")

        # Query-string ?token= on /stream.ts (MPEG-TS player) — just verify HTTP 200 response headers
        conn = http.client.HTTPConnection("127.0.0.1", rx_port, timeout=2.0)
        conn.request("GET", f"/stream.ts?token={tok1}")
        resp = conn.getresponse()
        check(resp.status == 200, "Paired device ?token= authorized on RX /stream.ts")
        conn.close()

        # Admin unpairs device 1 -> immediate revocation on both daemons
        st, _, _, j = req_http(tx_port, "POST", "/api/pair/unpair", body={"id": id1},
                               headers={"Authorization": f"Bearer {adm_tok}"})
        check(st == 200 and j and j["ok"] is True, "Web admin unpairs device via /api/pair/unpair")
        st, _, _, _ = req_http(tx_port, "GET", "/api/tx/status", headers={"Authorization": f"Bearer {tok1}"})
        check(st == 401, "Unpaired token immediately rejected by TX daemon")
        st, _, _, _ = req_http(rx_port, "GET", "/api/status", headers={"Authorization": f"Bearer {tok1}"})
        check(st == 401, "Unpaired token immediately rejected by RX daemon")

        print("=== 4. Security: Password-Protected Board with 0 Paired Devices ===")
        st, _, _, j = req_http(tx_port, "GET", "/api/pair/status")
        check(st == 200 and j and j["devices"] == 0 and j["code_required"] is True,
              "With password auth ON & 0 paired devices -> code_required=true (no codeless bypass)")
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "AttackerNoCode"})
        check(st == 403 and j and j.get("code_required") is True,
              "Unauthenticated codeless POST /api/pair rejected when password auth is ON")
        st, _, _, _ = req_http(tx_port, "GET", "/api/pair/code")
        check(st == 403, "Unauthenticated GET /api/pair/code rejected when password auth is ON")
        st, _, body_txt, _ = req_http(tx_port, "GET", "/pair")
        check(st == 200 and "/api/auth/login" in body_txt and "/api/pair/code" not in body_txt,
              "Unauthenticated GET /pair serves Sign-In gate when password auth is ON")

        # Register + approve a viewer account and verify viewer CANNOT view code or manage pairings
        st, _, _, j = req_http(tx_port, "POST", "/api/auth/register", body={
            "username": "viewer1", "callsign": "N0VWR", "note": "Viewer", "password": "ViewerPass99!"
        })
        check(st in (200, 201, 202) and j and j["ok"], f"Registered viewer test account (HTTP {st})")
        st, _, _, j = req_http(tx_port, "POST", "/api/auth/users/review",
                               body={"username": "viewer1", "action": "approve", "role": "viewer"},
                               headers={"Authorization": f"Bearer {adm_tok}"})
        check(st == 200 and j and j["ok"], "Approved viewer test account")
        st, _, _, j = req_http(tx_port, "POST", "/api/auth/login",
                               body={"username": "viewer1", "password": "ViewerPass99!"})
        vwr_tok = (j or {}).get("token", "")
        check(st == 200 and len(vwr_tok) == 64, "Viewer signed in")
        st, _, _, _ = req_http(tx_port, "GET", "/api/pair/code", headers={"Authorization": f"Bearer {vwr_tok}"})
        check(st == 403, "Viewer blocked from GET /api/pair/code")
        st, _, _, _ = req_http(tx_port, "GET", "/pair", headers={"Authorization": f"Bearer {vwr_tok}"})
        check(st == 403, "Viewer blocked from GET /pair")
        st, _, _, _ = req_http(tx_port, "GET", "/api/pair/devices", headers={"Authorization": f"Bearer {vwr_tok}"})
        check(st == 403, "Viewer blocked from GET /api/pair/devices")
        st, _, _, _ = req_http(tx_port, "POST", "/api/pair/config", body={"pairing": False},
                               headers={"Authorization": f"Bearer {vwr_tok}"})
        check(st == 403, "Viewer blocked from POST /api/pair/config")

        # Logged-in Admin CAN view /pair & get the 6-digit code even with 0 paired devices
        st, _, body_txt, _ = req_http(tx_port, "GET", "/pair", headers={"Cookie": f"dvbt_auth={adm_tok}"})
        check(st == 200 and "/api/pair/code" in body_txt,
              "Authenticated Admin GET /pair serves pairing code page")
        st, _, _, j = req_http(tx_port, "GET", "/api/pair/code", headers={"Authorization": f"Bearer {adm_tok}"})
        code3 = (j or {}).get("code", "")
        check(st == 200 and j and j["code_required"] is True and len(code3) == 6,
              f"Authenticated Admin gets 6-digit code ({code3}) with 0 paired devices")

        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "TEZUKA Linux", "code": code3})
        tok3 = (j or {}).get("token", "")
        check(st == 200 and j and j["ok"] and len(tok3) == 64,
              "companion app pairs via admin-issued 6-digit code under password auth")
        st, _, _, _ = req_http(rx_port, "GET", "/api/status", headers={"Authorization": f"Bearer {tok3}"})
        check(st == 200, "Newly paired TEZUKA Linux token accesses RX daemon")

        # Remote (Cloudflare) pairing works ONLY with admin-issued 6-digit code when password auth is ON
        st, _, _, _ = req_http(tx_port, "GET", "/api/pair/code", headers=cf_hdrs)
        check(st == 403, "Remote unauthenticated GET /api/pair/code blocked via Cloudflare")
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "RemoteNoCode"}, headers=cf_hdrs)
        check(st == 403 and j and j.get("code_required") is True,
              "Remote codeless POST /api/pair rejected via Cloudflare")
        st, _, _, jc = req_http(tx_port, "GET", "/api/pair/code", headers={"Authorization": f"Bearer {adm_tok}"})
        st, _, _, jp = req_http(tx_port, "POST", "/api/pair",
                                body={"name": "TEZUKA Remote", "code": jc["code"]}, headers=cf_hdrs)
        tok_rem = (jp or {}).get("token", "")
        id_rem = (jp or {}).get("id", "")
        check(st == 200 and jp and jp["ok"] and len(tok_rem) == 64,
              "Remote companion app pairs via Cloudflare with admin-issued 6-digit code")
        st, _, _, _ = req_http(tx_port, "GET", "/api/tx/status",
                               headers={**cf_hdrs, "Authorization": f"Bearer {tok_rem}"})
        check(st == 200, "Remote paired token authenticates over Cloudflare")
        req_http(tx_port, "POST", "/api/pair/unpair", body={"id": id_rem},
                 headers={"Authorization": f"Bearer {adm_tok}"})

        print("=== 5. Rate Limit, Max Devices (16), and Pairing Toggle OFF ===")
        # Verify 16-device cap before tripping rate limit on our loopback IP
        for idx in range(2, 17):
            st, _, _, jc = req_http(tx_port, "GET", "/api/pair/code", headers={"Authorization": f"Bearer {adm_tok}"})
            assert st == 200 and jc and len(jc["code"]) == 6
            st, _, _, jp = req_http(tx_port, "POST", "/api/pair", body={"name": f"Dev{idx}", "code": jc["code"]})
            if st != 200:
                check(False, f"Expected pair #{idx} to succeed, got {st}: {jp}")
                break
        else:
            check(True, "Paired up to DVBT_PAIR_MAX (16) devices cleanly")

        st, _, _, jc = req_http(tx_port, "GET", "/api/pair/code", headers={"Authorization": f"Bearer {adm_tok}"})
        st, _, _, jp = req_http(tx_port, "POST", "/api/pair", body={"name": "Dev17", "code": jc["code"]})
        check(st == 409, "17th paired device rejected with 409 Conflict")

        # Unpair one device so rate-limit test can exercise wrong-code path
        st, _, _, jd = req_http(tx_port, "GET", "/api/pair/devices", headers={"Authorization": f"Bearer {adm_tok}"})
        rm_id = jd["devices"][-1]["id"]
        req_http(tx_port, "POST", "/api/pair/unpair", body={"id": rm_id},
                 headers={"Authorization": f"Bearer {adm_tok}"})

        # 5 wrong codes -> 6th hits 429 Too Many Requests
        for _ in range(5):
            st, _, _, _ = req_http(tx_port, "POST", "/api/pair", body={"name": "Brute", "code": "111111"})
            assert st == 403
        st, _, _, j = req_http(tx_port, "POST", "/api/pair", body={"name": "Brute", "code": "111111"})
        check(st == 429 and j and "wait" in j.get("error", ""),
              "Rate limiter locks out after 5 wrong pairing codes (429 Too Many Requests)")

        # Toggle pairing OFF -> immediately rejects paired tokens, switches SSDP device.json to session
        st, _, _, j = req_http(tx_port, "POST", "/api/pair/config", body={"pairing": False},
                               headers={"Authorization": f"Bearer {adm_tok}"})
        check(st == 200 and j and j["pairing"] is False, "Admin disables pairing via /api/pair/config")
        st, _, _, _ = req_http(tx_port, "GET", "/api/tx/status", headers={"Authorization": f"Bearer {tok3}"})
        check(st == 401, "Paired token rejected on TX daemon when pairing is disabled")
        st, _, _, _ = req_http(rx_port, "GET", "/api/status", headers={"Authorization": f"Bearer {tok3}"})
        check(st == 401, "Paired token rejected on RX daemon when pairing is disabled")
        st, _, _, _ = req_http(tx_port, "GET", "/api/tx/status", headers={"Authorization": f"Bearer {adm_tok}"})
        check(st == 200, "Admin password session still works when pairing is disabled")
        st, _, _, j = req_http(tx_port, "GET", "/api/pair/status")
        check(st == 200 and j and j["pairing"] is False and j["paired"] is False,
              "GET /api/pair/status reports pairing=false")
        st, _, _, _ = req_http(tx_port, "GET", "/api/pair/code", headers={"Authorization": f"Bearer {adm_tok}"})
        check(st == 400, "GET /api/pair/code returns 400 when pairing is disabled")
        st, _, _, dj = req_http(ssdp_port, "GET", "/device.json")
        check(st == 200 and dj["auth"]["type"] == "session" and dj["auth"]["pairing"] is False,
              "device.json switches to auth.type=session when pairing is disabled")

    finally:
        for p in (ssdpd, rxd, txd):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(3)
                except subprocess.TimeoutExpired:
                    p.kill()
        shutil.rmtree(tmp, ignore_errors=True)

    print("PAIRING TESTS: " + ("PASS" if not FAILS else f"FAIL ({len(FAILS)})"))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())

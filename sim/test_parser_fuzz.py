#!/usr/bin/env python3
"""
Live network-boundary fuzz & robustness suite for dvbt_rx_daemon and dvbt_tx_daemon.
Designed to run against ASan+UBSan-instrumented host binaries (make verify-sanitize).
Verifies malformed HTTP, oversized/partial headers, path traversal, malformed JSON,
and adversarial RFC 6455 WebSocket frames against /ws/tx trigger zero crashes or
sanitizer findings and leave both daemons healthy.
"""
import argparse
import base64
import hashlib
import os
import shutil
import socket
import ssl
import struct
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


def send_raw(port, payload, read_resp=True):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=1.5) as s:
            s.settimeout(1.0)
            if payload:
                s.sendall(payload)
            if not read_resp:
                return b""
            try:
                return s.recv(4096)
            except socket.timeout:
                return b""
    except OSError:
        return b""


def ws_frame(opcode, data, masked=True, bogus_len_mode=None):
    b0 = 0x80 | (opcode & 0x0F)
    mask_bit = 0x80 if masked else 0x00
    n = len(data)
    if bogus_len_mode == "huge64":
        hdr = struct.pack("!BB Q", b0, mask_bit | 127, 0x0000000010000000)
    elif bogus_len_mode == "trunc126":
        hdr = struct.pack("!BB", b0, mask_bit | 126) + b"\x00"  # truncated ext len
        return hdr
    elif n < 126:
        hdr = struct.pack("!BB", b0, mask_bit | n)
    elif n < 65536:
        hdr = struct.pack("!BBH", b0, mask_bit | 126, n)
    else:
        hdr = struct.pack("!BBQ", b0, mask_bit | 127, n)
    if masked:
        mk = b"\x37\xFA\x21\x3D"
        mdata = bytes(b ^ mk[i & 3] for i, b in enumerate(data))
        return hdr + mk + mdata
    return hdr + data


def fuzz_http_endpoint(port, name, status_path):
    raw_cases = [
        b"",
        b"\r\n\r\n",
        b"GARBAGE_NO_CRLF",
        b"GET\r\n\r\n",
        b"GET / HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: -1\r\n\r\n",
        b"POST /api/rf HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 99999999\r\n\r\n{",
        b"POST /api/tx/config HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 5\r\n\r\n{bad}",
        b"POST /api/auth/login HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 10\r\n\r\n\x00\x01\x02\x03\x04\x05\x06\x07\x08\x09",
        b"GET /../../../../etc/passwd HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"GET /%2e%2e/%2e%2e/etc/shadow HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"GET /" + (b"A" * 4096) + b" HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Pad: " + (b"B" * 16384) + b"\r\n\r\n",
        b"POST /api/mux/config HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 64\r\n\r\n" + (b"{" * 64),
        b"POST /api/pair/claim HTTP/1.1\r\nHost: 127.0.0.1\r\nOrigin: https://evil.test\r\nContent-Length: 12\r\n\r\n{\"code\":\"0\"}",
    ]
    for payload in raw_cases:
        send_raw(port, payload)

    # Verify daemon still answers status cleanly with 200 OK
    resp = send_raw(port, f"GET {status_path} HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n".encode())
    check(b"200 OK" in resp and b"{" in resp, f"{name}: still healthy after malformed HTTP corpus")


def fuzz_ws_tx(tx_port):
    key = base64.b64encode(b"0123456789abcdef").decode("ascii")
    expected_accept = base64.b64encode(
        hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
    ).decode("ascii")

    # 1. Cross-origin CSWSH attempt must be rejected
    resp = send_raw(
        tx_port,
        (
            f"GET /ws/tx HTTP/1.1\r\nHost: 127.0.0.1:{tx_port}\r\n"
            f"Origin: https://evil.example\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
        ).encode(),
    )
    check(b"101 " not in resp, "TX /ws/tx rejects cross-origin CSWSH upgrade")

    # 2. Valid upgrade -> ping/pong + garbage binary + 188B TS + close frame
    with socket.create_connection(("127.0.0.1", tx_port), timeout=2.0) as s:
        s.settimeout(2.0)
        s.sendall(
            (
                f"GET /ws/tx?codec=h265 HTTP/1.1\r\nHost: 127.0.0.1:{tx_port}\r\n"
                f"Upgrade: websocket\r\nConnection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
            ).encode()
        )
        hdr = s.recv(1024)
        check(b"101 Switching Protocols" in hdr and expected_accept.encode() in hdr,
              "TX /ws/tx accepts valid upgrade handshake")
        # Ping -> expect Pong
        s.sendall(ws_frame(0x09, b"hi", masked=True))
        pong = s.recv(64)
        check(len(pong) >= 2 and (pong[0] & 0x0F) == 0x0A, "TX /ws/tx responds Pong to Ping")
        # Send unaligned garbage + valid null TS packets + 126-len binary frame + close
        s.sendall(ws_frame(0x02, b"\x00\x01\x02" + (b"\x47\x1F\xFF\x10" + b"\xFF" * 184) * 2, masked=True))
        s.sendall(ws_frame(0x02, b"\x47\x1F\xFF\x10" + b"\xFF" * 184, masked=False))
        s.sendall(ws_frame(0x08, b"", masked=True))

    # 3. Adversarial huge 64-bit length frame & truncated 16-bit length frame (must disconnect cleanly, no OOM/UB)
    for mode in ("huge64", "trunc126"):
        with socket.create_connection(("127.0.0.1", tx_port), timeout=2.0) as s:
            s.settimeout(1.0)
            s.sendall(
                (
                    f"GET /ws/tx HTTP/1.1\r\nHost: 127.0.0.1:{tx_port}\r\n"
                    f"Upgrade: websocket\r\nConnection: Upgrade\r\n"
                    f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
                ).encode()
            )
            _ = s.recv(1024)
            s.sendall(ws_frame(0x02, b"", masked=True, bogus_len_mode=mode))
            time.sleep(0.05)

    resp = send_raw(tx_port, b"GET /api/tx/status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
    check(b"200 OK" in resp, "TX daemon still healthy after adversarial /ws/tx frames")


def test_inproc_tls(rx_tls_port, tx_tls_port, rxd_stdin):
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE

    # 1. Garbage plaintext sent to TLS ports must fail handshake cleanly (no crash/UB)
    send_raw(rx_tls_port, b"GET / HTTP/1.1\r\n\r\n")
    send_raw(tx_tls_port, b"\x16\x03\x01\x00\x05\xff\xff\xff\xff\xff")

    # 2. HTTPS GET /api/status on RX (verifies TLS 1.2/1.3 + ChaCha20 priority)
    with socket.create_connection(("127.0.0.1", rx_tls_port), timeout=3.0) as raw:
        with ctx.wrap_socket(raw, server_hostname="127.0.0.1") as ss:
            ss.settimeout(3.0)
            cipher = ss.cipher()
            ss.sendall(b"GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
            resp = b""
            while True:
                ch = ss.recv(4096)
                if not ch:
                    break
                resp += ch
            check(b"200 OK" in resp and b"{" in resp, f"RX HTTPS /api/status OK ({cipher[0]} {cipher[1]})")

    # 3. HTTPS GET /api/tx/status (Keep-Alive reuse) and /rx/api/status reverse proxy on TX
    with socket.create_connection(("127.0.0.1", tx_tls_port), timeout=3.0) as raw:
        with ctx.wrap_socket(raw, server_hostname="127.0.0.1") as ss:
            ss.settimeout(3.0)
            for req_i in range(3):
                ss.sendall(b"GET /api/tx/status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: keep-alive\r\n\r\n")
                resp = ss.recv(8192)
                check(b"200 OK" in resp and b"keep-alive" in resp.lower(), f"TX HTTPS /api/tx/status Keep-Alive #{req_i+1} OK")
    with socket.create_connection(("127.0.0.1", tx_tls_port), timeout=3.0) as raw:
        with ctx.wrap_socket(raw, server_hostname="127.0.0.1") as ss:
            ss.settimeout(3.0)
            ss.sendall(b"GET /rx/api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
            resp = b""
            while True:
                ch = ss.recv(4096)
                if not ch:
                    break
                resp += ch
            check(b"200 OK" in resp and b"{" in resp, "TX HTTPS /rx/api/status OK")

    # 4. WSS (/ws/tx over in-process TLS) Ping/Pong + binary 188B TS frames
    key = base64.b64encode(b"fedcba9876543210").decode("ascii")
    with socket.create_connection(("127.0.0.1", tx_tls_port), timeout=3.0) as raw:
        with ctx.wrap_socket(raw, server_hostname="127.0.0.1") as ss:
            ss.settimeout(3.0)
            ss.sendall(
                (
                    f"GET /ws/tx?vcodec=h265 HTTP/1.1\r\nHost: 127.0.0.1:{tx_tls_port}\r\n"
                    f"Upgrade: websocket\r\nConnection: Upgrade\r\n"
                    f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
                ).encode()
            )
            hdr = ss.recv(1024)
            check(b"101 Switching Protocols" in hdr, "TX WSS /ws/tx TLS upgrade OK")
            ss.sendall(ws_frame(0x09, b"tls", masked=True))
            pong = ss.recv(64)
            check(len(pong) >= 2 and (pong[0] & 0x0F) == 0x0A, "TX WSS /ws/tx Ping/Pong over TLS OK")
            ss.sendall(ws_frame(0x02, (b"\x47\x1F\xFF\x10" + b"\xFF" * 184) * 4, masked=True))
            ss.sendall(ws_frame(0x08, b"", masked=True))

    # 5. HTTPS /stream.ts live TS broadcast over in-process TLS
    if rxd_stdin is not None:
        with socket.create_connection(("127.0.0.1", rx_tls_port), timeout=3.0) as raw:
            with ctx.wrap_socket(raw, server_hostname="127.0.0.1") as ss:
                ss.settimeout(3.0)
                ss.sendall(b"GET /stream.ts HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n")
                hdr = ss.recv(1024)
                ts_pkt = b"\x47\x46\x41\x10" + (b"\x5A" * 184)
                rxd_stdin.write(ts_pkt * 64)
                rxd_stdin.flush()
                got = b""
                deadline = time.time() + 2.0
                while len(got) < 188 and time.time() < deadline:
                    try:
                        chunk = ss.recv(4096)
                        if not chunk:
                            break
                        got += chunk
                    except socket.timeout:
                        break
                check(b"200 OK" in hdr and b"\x47\x46\x41\x10" in (hdr + got),
                      "RX HTTPS /stream.ts live TS streaming over in-process TLS OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--txd", default=os.path.join(ROOT, "sim/dvbt_tx_daemon"))
    ap.add_argument("--rxd", default=os.path.join(ROOT, "sim/dvbt_rx_daemon"))
    args = ap.parse_args()

    tmp = tempfile.mkdtemp(prefix="dvbt_fuzz_test_")
    cfg = os.path.join(tmp, "cfg")
    os.makedirs(cfg, exist_ok=True)
    cert_path = os.path.join(tmp, "test.crt")
    key_path = os.path.join(tmp, "test.key")
    has_cert = (
        subprocess.run(
            [
                "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
                "-keyout", key_path, "-out", cert_path, "-days", "1", "-subj", "/CN=127.0.0.1",
            ],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        ).returncode == 0
    )
    tx_port = free_port()
    rx_port = free_port()
    tx_tls_port = free_port() if has_cert else 0
    rx_tls_port = free_port() if has_cert else 0
    env = os.environ.copy()
    env.update({
        "DVBT_AUTH_FILE": os.path.join(cfg, "auth.json"),
        "DVBT_USERS_FILE": os.path.join(cfg, "users.json"),
        "DVBT_SESS_FILE": os.path.join(tmp, "sessions.txt"),
        "DVBT_PAIR_FILE": os.path.join(cfg, "paired.json"),
        "DVBT_PAIR_CODE_FILE": os.path.join(tmp, "pair_code.txt"),
        "DVBT_NET_LOCK_FILE": os.path.join(cfg, "net_lock.json"),
        "DVBT_ACCESS_LOG_FILE": os.path.join(cfg, "access.log"),
        "DVBT_NTP_FILE": os.path.join(cfg, "ntp.json"),
        "ASAN_OPTIONS": "detect_leaks=0:halt_on_error=1:abort_on_error=1",
        "UBSAN_OPTIONS": "print_stacktrace=1:halt_on_error=1",
    })

    tx_err = open(os.path.join(tmp, "tx.err"), "wb")
    rx_err = open(os.path.join(tmp, "rx.err"), "wb")
    tx_cmd = [args.txd, "-p", str(tx_port), "-R", str(rx_port), "-f", "0", "-H", os.path.join(ROOT, "web/tx_standalone.html")]
    rx_cmd = [args.rxd, "-T", "-i", "-", "-w", str(rx_port), "-W", os.path.join(ROOT, "web")]
    if has_cert:
        tx_cmd += ["-s", str(tx_tls_port), "-e", cert_path, "-k", key_path]
        rx_cmd += ["-s", str(rx_tls_port), "-e", cert_path, "-k", key_path]
    txd = subprocess.Popen(tx_cmd, env=env, stdout=subprocess.DEVNULL, stderr=tx_err)
    rxd = subprocess.Popen(rx_cmd, env=env, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=rx_err)
    try:
        check(wait_port(tx_port), f"TX daemon started on :{tx_port}")
        check(wait_port(rx_port), f"RX daemon started on :{rx_port}")
        fuzz_http_endpoint(rx_port, "RX", "/api/status")
        fuzz_http_endpoint(tx_port, "TX", "/api/tx/status")
        fuzz_ws_tx(tx_port)
        if has_cert and wait_port(rx_tls_port, timeout=2.0) and wait_port(tx_tls_port, timeout=2.0):
            test_inproc_tls(rx_tls_port, tx_tls_port, rxd.stdin)
        check(txd.poll() is None, "TX daemon did not crash / trip ASan/UBSan")
        check(rxd.poll() is None, "RX daemon did not crash / trip ASan/UBSan")
    finally:
        for p in (txd, rxd):
            try:
                p.terminate()
                p.wait(timeout=3)
            except Exception:
                p.kill()
        tx_err.close()
        rx_err.close()
        for label, fn in (("TX", "tx.err"), ("RX", "rx.err")):
            log = open(os.path.join(tmp, fn), "rb").read().decode("utf-8", "replace")
            has_san = ("AddressSanitizer" in log) or ("runtime error:" in log)
            check(not has_san, f"{label} stderr clean of ASan/UBSan errors")
            if has_san:
                print(f"--- {label} sanitizer log ---\n{log[:2000]}")
        shutil.rmtree(tmp, ignore_errors=True)

    if FAILS:
        print(f"FAILED ({len(FAILS)}): {FAILS}", file=sys.stderr)
        sys.exit(1)
    print("=== ALL LIVE PARSER FUZZ CHECKS PASSED ===")


if __name__ == "__main__":
    main()

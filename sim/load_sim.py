#!/usr/bin/env python3
"""
LibreSDR DVB-T Multi-Viewer Load Simulator & Telemetry Harness
==============================================================
Simulates N concurrent browser viewers watching /stream.ts while polling
/api/status (HTTP/1.1 Keep-Alive), fetching /index.html + /mpegts.js, and
optionally injecting slow/stalled viewers and TLS (socat OPENSSL-LISTEN) or
single-port TX proxy (/rx/*) hops.

Can run in TWO modes:
  1. Local self-contained harness (default):
     Demodulates captures/repeater_6m_qpsk.cs16 once to /tmp/dvbt_soft.bin
     and launches sim/dvbt_rx_daemon (-b 0 real-time 4.524 Mbps DVB-T FEC 1/2),
     optionally behind socat TLS (--tls) and/or sim/dvbt_tx_daemon (--via-tx-proxy).
  2. Live LibreSDR target mode:
     python3 sim/load_sim.py --target https://<sdr-ip>:8488 --viewers 4 --duration 30
     python3 sim/load_sim.py --target https://<sdr-ip>:8489 --prefix /rx --viewers 4 --duration 30

Writes structured logs (metrics.jsonl + summary.json) to --log-dir for
before/after regression comparisons and bottleneck analysis.
"""

import argparse
import getpass
import http.client
import json
import os
import signal
import socket
import ssl
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple
from urllib.parse import urlparse


ROOT_DIR = Path(__file__).resolve().parent.parent


@dataclass
class ViewerStats:
    viewer_id: int
    is_slow: bool = False
    connected: bool = False
    ttfb_ms: float = 0.0
    first_ts_ms: float = 0.0
    bytes_rx: int = 0
    ts_pkts: int = 0
    sync_losses: int = 0
    cc_errors: int = 0
    max_gap_ms: float = 0.0
    gaps_gt_250ms: int = 0
    chunk_gaps_ms: List[float] = field(default_factory=list)
    tls_cipher: str = ""
    transfer_encoding: str = ""
    cf_ray: str = ""
    error: str = ""
    start_ts: float = 0.0
    end_ts: float = 0.0


@dataclass
class PollerStats:
    viewer_id: int
    requests: int = 0
    errors: int = 0
    reconnects: int = 0
    latencies_ms: List[float] = field(default_factory=list)
    tls_cipher: str = ""


class TsContinuityTracker:
    """Strict 188-byte MPEG-TS 0x47 sync + per-PID continuity counter checker."""

    def __init__(self):
        self.buf = bytearray()
        self.synced = False
        self.pkts = 0
        self.sync_losses = 0
        self.cc_errors = 0
        self.last_cc: Dict[int, int] = {}

    def feed(self, data: bytes):
        self.buf.extend(data)
        b = self.buf
        pos = 0
        n = len(b)

        while True:
            if not self.synced:
                idx = b.find(0x47, pos)
                if idx < 0:
                    pos = n
                    break
                if idx + 188 < n and b[idx + 188] == 0x47:
                    pos = idx
                    self.synced = True
                elif idx + 188 >= n:
                    pos = idx
                    break
                else:
                    pos = idx + 1
                    continue

            if pos + 188 > n:
                break

            if b[pos] != 0x47:
                self.sync_losses += 1
                self.synced = False
                pos += 1
                continue

            self.pkts += 1
            b1 = b[pos + 1]
            b2 = b[pos + 2]
            b3 = b[pos + 3]
            pid = ((b1 & 0x1F) << 8) | b2
            afc = (b3 >> 4) & 0x03
            cc = b3 & 0x0F
            has_payload = (afc & 0x01) != 0

            # Ignore NULL packets (0x1FFF) and check payload-bearing packets
            if pid != 0x1FFF and has_payload:
                discontinuity = False
                if (afc & 0x02) != 0 and pos + 5 < n:
                    af_len = b[pos + 4]
                    if af_len > 0 and (b[pos + 5] & 0x80):
                        discontinuity = True
                prev = self.last_cc.get(pid)
                if prev is not None and not discontinuity:
                    expected = (prev + 1) & 0x0F
                    # MPEG-TS allows one duplicate packet (cc == prev)
                    if cc != expected and cc != prev:
                        self.cc_errors += 1
                self.last_cc[pid] = cc

            pos += 188

        if pos > 0:
            del self.buf[:pos]


class ChunkedDecoder:
    """Incremental HTTP/1.1 Transfer-Encoding: chunked decoder (used by Cloudflare/reverse proxies)."""

    def __init__(self):
        self.buf = bytearray()
        self.chunk_rem = -1  # -1 = waiting for size line, -2 = waiting for trailing CRLF
        self.eof = False

    def feed(self, data: bytes) -> bytes:
        if not data or self.eof:
            return b""
        self.buf.extend(data)
        out = bytearray()
        b = self.buf
        while True:
            if self.chunk_rem == -1:
                nl = b.find(b"\r\n")
                if nl < 0:
                    break
                line = bytes(b[:nl]).split(b";", 1)[0].strip()
                del b[: nl + 2]
                if not line:
                    continue
                try:
                    sz = int(line, 16)
                except ValueError:
                    self.eof = True
                    break
                if sz == 0:
                    self.eof = True
                    break
                self.chunk_rem = sz
            elif self.chunk_rem > 0:
                if not b:
                    break
                take = min(len(b), self.chunk_rem)
                out.extend(b[:take])
                del b[:take]
                self.chunk_rem -= take
                if self.chunk_rem == 0:
                    self.chunk_rem = -2
            elif self.chunk_rem == -2:
                if len(b) < 2:
                    break
                if b[:2] == b"\r\n":
                    del b[:2]
                self.chunk_rem = -1
        return bytes(out)


def format_host_header(host: str, port: int, use_tls: bool) -> str:
    if (use_tls and port == 443) or (not use_tls and port == 80):
        return host
    return f"{host}:{port}"


def build_auth_headers(token: str, cookie_only: bool = False) -> Dict[str, str]:
    hdrs: Dict[str, str] = {}
    if token:
        hdrs["Cookie"] = f"dvbt_auth={token}"
        if not cookie_only:
            hdrs["Authorization"] = f"Bearer {token}"
    return hdrs


def parse_http_headers(hdr_bytes: bytes) -> Tuple[str, Dict[str, str]]:
    lines = hdr_bytes.decode("iso-8859-1", "replace").split("\r\n")
    status_line = lines[0] if lines else ""
    hdrs: Dict[str, str] = {}
    for ln in lines[1:]:
        if ":" in ln:
            k, v = ln.split(":", 1)
            hdrs[k.strip().lower()] = v.strip()
    return status_line, hdrs


def make_ssl_context() -> ssl.SSLContext:
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE
    return ctx


def open_socket(host: str, port: int, use_tls: bool, timeout: float = 5.0) -> Tuple[socket.socket, str]:
    raw = socket.create_connection((host, port), timeout=timeout)
    raw.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    cipher = ""
    if use_tls:
        ctx = make_ssl_context()
        ss = ctx.wrap_socket(raw, server_hostname=host)
        cinfo = ss.cipher()
        if cinfo:
            cipher = f"{cinfo[0]} ({cinfo[1]})"
        return ss, cipher
    return raw, "plain"


def stream_viewer_worker(
    viewer_id: int,
    host: str,
    port: int,
    use_tls: bool,
    path: str,
    token: str,
    duration_s: float,
    stop_evt: threading.Event,
    stats: ViewerStats,
    slow_kbps: float = 0.0,
    cookie_only: bool = False,
):
    stats.is_slow = slow_kbps > 0.0
    stats.start_ts = time.monotonic()
    req_path = path + (f"?token={token}" if (token and not cookie_only) else "")
    host_hdr = format_host_header(host, port, use_tls)
    auth_lines = ""
    if token:
        auth_lines += f"Cookie: dvbt_auth={token}\r\n"
        if not cookie_only:
            auth_lines += f"Authorization: Bearer {token}\r\n"
    sock = None
    tracker = TsContinuityTracker()
    chunked_dec: Optional[ChunkedDecoder] = None

    try:
        t_conn = time.monotonic()
        sock, cipher = open_socket(host, port, use_tls, timeout=8.0)
        stats.tls_cipher = cipher
        req = (
            f"GET {req_path} HTTP/1.1\r\n"
            f"Host: {host_hdr}\r\n"
            f"User-Agent: dvbt-load-sim/{viewer_id}\r\n"
            f"Accept: */*\r\n"
            f"{auth_lines}"
            f"Connection: close\r\n\r\n"
        ).encode("ascii")
        sock.sendall(req)

        # Read HTTP response header
        hdr_buf = bytearray()
        while b"\r\n\r\n" not in hdr_buf:
            chunk = sock.recv(4096)
            if not chunk:
                stats.error = "EOF before HTTP header"
                return
            hdr_buf.extend(chunk)
            if len(hdr_buf) > 32768:
                stats.error = "Header too large"
                return

        sep = hdr_buf.index(b"\r\n\r\n")
        status_line, resp_hdrs = parse_http_headers(bytes(hdr_buf[:sep]))
        stats.transfer_encoding = resp_hdrs.get("transfer-encoding", "")
        stats.cf_ray = resp_hdrs.get("cf-ray", "")
        if "200" not in status_line:
            stats.error = f"HTTP status: {status_line}"
            return

        if "chunked" in stats.transfer_encoding.lower():
            chunked_dec = ChunkedDecoder()

        stats.connected = True
        stats.ttfb_ms = (time.monotonic() - t_conn) * 1000.0
        extra = bytes(hdr_buf[sep + 4:])
        if extra:
            payload = chunked_dec.feed(extra) if chunked_dec else extra
            if payload:
                stats.bytes_rx += len(payload)
                tracker.feed(payload)
                if tracker.pkts > 0 and stats.first_ts_ms == 0.0:
                    stats.first_ts_ms = (time.monotonic() - t_conn) * 1000.0

        last_rx = time.monotonic()
        t_end = stats.start_ts + duration_s
        sock.settimeout(2.0)

        while not stop_evt.is_set() and time.monotonic() < t_end:
            try:
                chunk = sock.recv(16384)
            except socket.timeout:
                gap_ms = (time.monotonic() - last_rx) * 1000.0
                if gap_ms > stats.max_gap_ms:
                    stats.max_gap_ms = gap_ms
                stats.gaps_gt_250ms += 1
                continue
            if not chunk:
                stats.error = "Unexpected stream EOF"
                break

            payload = chunked_dec.feed(chunk) if chunked_dec else chunk
            if chunked_dec and chunked_dec.eof:
                stats.error = "Unexpected chunked EOF"
                break
            if not payload:
                continue

            now = time.monotonic()
            gap_ms = (now - last_rx) * 1000.0
            last_rx = now
            if gap_ms > stats.max_gap_ms:
                stats.max_gap_ms = gap_ms
            if gap_ms > 250.0:
                stats.gaps_gt_250ms += 1
            if len(stats.chunk_gaps_ms) < 5000:
                stats.chunk_gaps_ms.append(gap_ms)

            stats.bytes_rx += len(payload)
            tracker.feed(payload)
            if tracker.pkts > 0 and stats.first_ts_ms == 0.0:
                stats.first_ts_ms = (now - t_conn) * 1000.0

            if slow_kbps > 0.0:
                # Deliberately throttle read pace to simulate a congested WiFi/WAN viewer
                delay = (len(payload) * 8.0) / (slow_kbps * 1000.0)
                if delay > 0.001:
                    time.sleep(min(delay, 0.25))
                    last_rx = time.monotonic()
    except Exception as exc:
        stats.error = str(exc)
    finally:
        stats.end_ts = time.monotonic()
        stats.ts_pkts = tracker.pkts
        stats.sync_losses = tracker.sync_losses
        stats.cc_errors = tracker.cc_errors
        if sock:
            try:
                sock.close()
            except Exception:
                pass


def status_poller_worker(
    viewer_id: int,
    host: str,
    port: int,
    use_tls: bool,
    status_path: str,
    token: str,
    interval_s: float,
    duration_s: float,
    stop_evt: threading.Event,
    stats: PollerStats,
    keep_alive: bool = True,
):
    """Simulates a browser tab polling /api/status every interval_s with Keep-Alive."""
    t_end = time.monotonic() + duration_s
    headers = {"Connection": "keep-alive" if keep_alive else "close"}
    headers.update(build_auth_headers(token))

    conn: Optional[http.client.HTTPConnection] = None
    ssl_ctx = make_ssl_context() if use_tls else None

    def make_conn():
        if use_tls:
            return http.client.HTTPSConnection(host, port, timeout=5.0, context=ssl_ctx)
        return http.client.HTTPConnection(host, port, timeout=5.0)

    try:
        while not stop_evt.is_set() and time.monotonic() < t_end:
            t0 = time.monotonic()
            try:
                if conn is None or not keep_alive:
                    if conn is not None:
                        try:
                            conn.close()
                        except Exception:
                            pass
                    conn = make_conn()
                    stats.reconnects += 1
                conn.request("GET", status_path, headers=headers)
                resp = conn.getresponse()
                _ = resp.read()
                dt_ms = (time.monotonic() - t0) * 1000.0
                if use_tls and not stats.tls_cipher and conn.sock is not None:
                    try:
                        cinfo = conn.sock.cipher()
                        if cinfo:
                            stats.tls_cipher = f"{cinfo[0]} ({cinfo[1]})"
                    except Exception:
                        pass
                if resp.status == 200:
                    stats.requests += 1
                    stats.latencies_ms.append(dt_ms)
                else:
                    stats.errors += 1
                if not keep_alive or (resp.getheader("Connection") or "").lower() == "close":
                    conn.close()
                    conn = None
            except Exception:
                stats.errors += 1
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass
                    conn = None

            rem = interval_s - (time.monotonic() - t0)
            if rem > 0.005:
                stop_evt.wait(rem)
    finally:
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass


def page_reload_worker(
    host: str,
    port: int,
    use_tls: bool,
    prefix: str,
    token: str,
    interval_s: float,
    duration_s: float,
    stop_evt: threading.Event,
    counters: Dict[str, int],
):
    """Periodically fetches /index.html + /mpegts.js to simulate new browsers loading the UI."""
    t_end = time.monotonic() + duration_s
    ssl_ctx = make_ssl_context() if use_tls else None
    paths = (
        ["/DVB-T/index.html", "/DVB-T/mpegts.js"]
        if prefix == "/rx"
        else [f"{prefix}/index.html", f"{prefix}/mpegts.js"]
    )
    hdrs = {"Connection": "keep-alive"}
    hdrs.update(build_auth_headers(token))
    while not stop_evt.is_set() and time.monotonic() < t_end:
        conn = None
        try:
            conn = (
                http.client.HTTPSConnection(host, port, timeout=6.0, context=ssl_ctx)
                if use_tls
                else http.client.HTTPConnection(host, port, timeout=6.0)
            )
            for p in paths:
                conn.request("GET", p, headers=hdrs)
                resp = conn.getresponse()
                body = resp.read()
                if resp.status == 200:
                    counters["reloads_ok"] += 1
                    counters["reload_bytes"] += len(body)
                else:
                    counters["reloads_err"] += 1
        except Exception:
            counters["reloads_err"] += 1
        finally:
            if conn:
                try:
                    conn.close()
                except Exception:
                    pass
        stop_evt.wait(interval_s)


def probe_web_pages(host: str, port: int, use_tls: bool, prefix: str, token: str) -> dict:
    """Simulate a real browser cold-loading Receiver & Webcam pages and initiating /stream.ts."""
    ssl_ctx = make_ssl_context() if use_tls else None
    report: dict = {"pages": {}, "stream_probes": {}}
    pages = (
        ["/", "/DVB-T/index.html", "/DVB-T/webcam.html", "/DVB-T/mpegts.js", "/rx/api/status", "/rx/api/metrics"]
        if prefix == "/rx"
        else ["/index.html", "/mpegts.js", "/api/status", "/api/metrics"]
    )
    for p in pages:
        t0 = time.monotonic()
        conn = None
        try:
            conn = (
                http.client.HTTPSConnection(host, port, timeout=8.0, context=ssl_ctx)
                if use_tls
                else http.client.HTTPConnection(host, port, timeout=8.0)
            )
            hdrs = {"Connection": "close"}
            hdrs.update(build_auth_headers(token, cookie_only=True))
            conn.request("GET", p, headers=hdrs)
            resp = conn.getresponse()
            body = resp.read()
            dt_ms = round((time.monotonic() - t0) * 1000.0, 1)
            text_head = body[:4096].decode("utf-8", "replace")
            info = {
                "status": resp.status,
                "bytes": len(body),
                "ms": dt_ms,
                "content_type": resp.getheader("Content-Type") or "",
                "content_encoding": resp.getheader("Content-Encoding") or "",
                "server": resp.getheader("Server") or "",
                "cf_cache": resp.getheader("CF-Cache-Status") or "",
                "cf_ray": resp.getheader("CF-Ray") or "",
                "has_single_port_tag": "__DVBT_SINGLE_PORT__" in text_head,
                "has_via_cf_tag": "__DVBT_VIA_CF__" in text_head,
                "got_login_page": "Sign In" in text_head and "/api/auth/login" in text_head,
                "head_snippet": text_head[:180].replace("\n", " ").replace("\r", ""),
            }
            report["pages"][p] = info
        except Exception as exc:
            report["pages"][p] = {"status": 0, "error": str(exc)}
        finally:
            if conn:
                try:
                    conn.close()
                except Exception:
                    pass

    # Probe initial /stream.ts startup with BOTH cookie-only (exact browser login behavior) and bearer+token
    stream_path = f"{prefix}/stream.ts"
    for mode_name, ck_only in [("cookie_only", True), ("token_and_cookie", False)]:
        st = ViewerStats(viewer_id=99)
        evt = threading.Event()
        stream_viewer_worker(
            viewer_id=99,
            host=host,
            port=port,
            use_tls=use_tls,
            path=stream_path,
            token=token,
            duration_s=2.5,
            stop_evt=evt,
            stats=st,
            slow_kbps=0.0,
            cookie_only=ck_only,
        )
        report["stream_probes"][mode_name] = {
            "connected": st.connected,
            "ttfb_ms": round(st.ttfb_ms, 1),
            "first_ts_ms": round(st.first_ts_ms, 1),
            "bytes_rx": st.bytes_rx,
            "ts_pkts": st.ts_pkts,
            "sync_losses": st.sync_losses,
            "transfer_encoding": st.transfer_encoding,
            "cf_ray": st.cf_ray,
            "cipher": st.tls_cipher,
            "error": st.error,
        }
    return report


def fetch_json_status(host: str, port: int, use_tls: bool, path: str, token: str = "") -> Tuple[int, Optional[dict]]:
    conn = None
    try:
        if use_tls:
            conn = http.client.HTTPSConnection(host, port, timeout=3.0, context=make_ssl_context())
        else:
            conn = http.client.HTTPConnection(host, port, timeout=3.0)
        hdrs = {"Connection": "close"}
        hdrs.update(build_auth_headers(token))
        conn.request("GET", path, headers=hdrs)
        resp = conn.getresponse()
        raw = resp.read()
        if resp.status == 200:
            return 200, json.loads(raw.decode("utf-8", "replace"))
        return resp.status, None
    except Exception:
        return 0, None
    finally:
        if conn:
            try:
                conn.close()
            except Exception:
                pass


def fetch_json(host: str, port: int, use_tls: bool, path: str, token: str = "") -> Optional[dict]:
    _, data = fetch_json_status(host, port, use_tls, path, token)
    return data


def login_for_token(host: str, auth_port: int, use_tls: bool, username: str, password: str) -> str:
    """Authenticate via POST /api/auth/login on the TX gateway (:8489/:8089) and return the session token."""
    conn = None
    try:
        if use_tls:
            conn = http.client.HTTPSConnection(host, auth_port, timeout=5.0, context=make_ssl_context())
        else:
            conn = http.client.HTTPConnection(host, auth_port, timeout=5.0)
        payload = json.dumps({"username": username, "password": password, "remember": False}).encode("utf-8")
        conn.request(
            "POST",
            "/api/auth/login",
            body=payload,
            headers={"Content-Type": "application/json", "Connection": "close"},
        )
        resp = conn.getresponse()
        raw = resp.read().decode("utf-8", "replace")
        data = json.loads(raw) if raw.strip().startswith("{") else {}
        if resp.status == 200 and data.get("ok"):
            tok = data.get("token") or ""
            if not tok:
                sc = resp.getheader("Set-Cookie") or ""
                for part in sc.split(";"):
                    ps = part.strip()
                    if ps.startswith("dvbt_auth=") or ps.startswith("dvbt_session="):
                        tok = ps.split("=", 1)[1]
                        break
            return tok
        raise RuntimeError(f"Login failed (HTTP {resp.status}): {data.get('error', raw[:120])}")
    finally:
        if conn:
            try:
                conn.close()
            except Exception:
                pass


def read_proc_cpu_ticks(pid: int) -> Optional[int]:
    """Read utime + stime + cutime + cstime (in clock ticks) for a local process."""
    try:
        with open(f"/proc/{pid}/stat", "r", encoding="ascii") as f:
            parts = f.read().rsplit(")", 1)[1].split()
        # fields after comm: utime=11, stime=12, cutime=13, cstime=14 (0-indexed)
        return int(parts[11]) + int(parts[12]) + int(parts[13]) + int(parts[14])
    except Exception:
        return None


def ensure_soft_bits_cache(capture_path: Path, cache_path: Path):
    if cache_path.exists() and cache_path.stat().st_size > 1_000_000:
        return
    pl_bin = ROOT_DIR / "sw" / "pl_demod_live"
    if not pl_bin.exists():
        raise RuntimeError(f"Missing {pl_bin} — run 'make host' first.")
    if not capture_path.exists():
        raise RuntimeError(f"Missing capture {capture_path}")
    print(f"[harness] Generating cached DVB-T soft-bit fixture {cache_path} from {capture_path.name}...")
    tmp = cache_path.with_suffix(".tmp")
    with open(tmp, "wb") as fout:
        proc = subprocess.run([str(pl_bin), "-i", str(capture_path)], stdout=fout, stderr=subprocess.PIPE, check=True)
        _ = proc
    tmp.replace(cache_path)
    print(f"[harness] Cached {cache_path.stat().st_size / 1e6:.2f} MB of live 1080p DVB-T soft bits.")


def generate_self_signed_cert(cert_dir: Path) -> Tuple[Path, Path]:
    cert = cert_dir / "test.crt"
    key = cert_dir / "test.key"
    subprocess.run(
        [
            "openssl", "req", "-x509", "-newkey", "ec",
            "-pkeyopt", "ec_paramgen_curve:prime256v1",
            "-keyout", str(key), "-out", str(cert),
            "-days", "1", "-nodes", "-subj", "/CN=localhost",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=True,
    )
    return cert, key


def wait_port(host: str, port: int, timeout_s: float = 10.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.1)
    return False


def run_scenario(
    label: str,
    host: str,
    port: int,
    use_tls: bool,
    prefix: str,
    token: str,
    viewers: int,
    slow_viewers: int,
    slow_kbps: float,
    duration_s: float,
    poll_interval_s: float,
    keep_alive: bool,
    reload_interval_s: float,
    metrics_host: str,
    metrics_port: int,
    metrics_tls: bool,
    metrics_path: str,
    log_jsonl_path: Path,
    socat_pid: Optional[int] = None,
    cookie_only: bool = False,
) -> dict:
    stream_path = f"{prefix}/stream.ts"
    status_path = f"{prefix}/api/status"

    stop_evt = threading.Event()
    v_stats = [ViewerStats(viewer_id=i) for i in range(viewers)]
    p_stats = [PollerStats(viewer_id=i) for i in range(viewers)]
    reload_counters = {"reloads_ok": 0, "reloads_err": 0, "reload_bytes": 0}
    threads: List[threading.Thread] = []

    m_before = fetch_json(metrics_host, metrics_port, metrics_tls, metrics_path, token) or {}

    # Launch stream viewers + paired status pollers (just like real browser tabs!)
    for i in range(viewers):
        is_slow = i < slow_viewers
        t_v = threading.Thread(
            target=stream_viewer_worker,
            args=(i, host, port, use_tls, stream_path, token, duration_s, stop_evt, v_stats[i], slow_kbps if is_slow else 0.0, cookie_only),
            daemon=True,
        )
        t_p = threading.Thread(
            target=status_poller_worker,
            args=(i, host, port, use_tls, status_path, token, poll_interval_s, duration_s, stop_evt, p_stats[i], keep_alive),
            daemon=True,
        )
        threads.extend([t_v, t_p])

    if reload_interval_s > 0.0:
        threads.append(
            threading.Thread(
                target=page_reload_worker,
                args=(host, port, use_tls, prefix, token, reload_interval_s, duration_s, stop_evt, reload_counters),
                daemon=True,
            )
        )

    t0 = time.monotonic()
    for th in threads:
        th.start()

    # Sample server /api/metrics every 1.0 s into JSONL
    samples: List[dict] = []
    clk_tck = os.sysconf(os.sysconf_names["SC_CLK_TCK"])
    prev_socat_ticks = read_proc_cpu_ticks(socat_pid) if socat_pid else None
    prev_sample_t = time.monotonic()

    with open(log_jsonl_path, "a", encoding="utf-8") as jf:
        while time.monotonic() - t0 < duration_s:
            time.sleep(1.0)
            now = time.monotonic()
            m = fetch_json(metrics_host, metrics_port, metrics_tls, metrics_path, token)
            socat_cpu_pct = 0.0
            if socat_pid:
                cur_ticks = read_proc_cpu_ticks(socat_pid)
                if cur_ticks is not None and prev_socat_ticks is not None:
                    dt = now - prev_sample_t
                    if dt > 0.05:
                        socat_cpu_pct = ((cur_ticks - prev_socat_ticks) / clk_tck) / dt * 100.0
                prev_socat_ticks = cur_ticks
            prev_sample_t = now
            if m:
                rec = {
                    "scenario": label,
                    "t_sec": round(now - t0, 2),
                    "socat_cpu_pct": round(socat_cpu_pct, 1),
                    **m,
                }
                samples.append(rec)
                jf.write(json.dumps(rec) + "\n")
                jf.flush()

    stop_evt.set()
    for th in threads:
        th.join(timeout=4.0)

    m_after = fetch_json(metrics_host, metrics_port, metrics_tls, metrics_path, token) or {}

    # Aggregate results separately for healthy viewers vs deliberately throttled slow viewers
    healthy = [v for v in v_stats if not v.is_slow]
    slow = [v for v in v_stats if v.is_slow]

    def mbps_of(v: ViewerStats) -> float:
        dt = max(v.end_ts - v.start_ts, 0.001)
        return (v.bytes_rx * 8.0) / dt / 1e6

    all_poll_lats = [x for p in p_stats for x in p.latencies_ms]
    poll_reqs = sum(p.requests for p in p_stats)
    poll_errs = sum(p.errors for p in p_stats)
    poll_reconn = sum(p.reconnects for p in p_stats)

    healthy_mbps = [mbps_of(v) for v in healthy]
    healthy_max_gap = max((v.max_gap_ms for v in healthy), default=0.0)
    healthy_sync_losses = sum(v.sync_losses for v in healthy)
    healthy_errors = [v.error for v in healthy if v.error]
    healthy_cc_errors = sum(v.cc_errors for v in healthy)
    healthy_ttfb_max = max((v.ttfb_ms for v in healthy), default=0.0)
    healthy_first_ts_max = max((v.first_ts_ms for v in healthy), default=0.0)
    te_modes = sorted({v.transfer_encoding for v in v_stats if v.transfer_encoding})
    cf_rays = [v.cf_ray for v in v_stats if v.cf_ray][:2]

    delta_reqs = int(m_after.get("http_reqs_total", 0)) - int(m_before.get("http_reqs_total", 0))
    delta_ka = int(m_after.get("http_keepalive_reuses", 0)) - int(m_before.get("http_keepalive_reuses", 0))
    delta_stalls = int(m_after.get("pipe_full_stalls", 0)) - int(m_before.get("pipe_full_stalls", 0))
    delta_drops = int(m_after.get("stream_drops_total", 0)) - int(m_before.get("stream_drops_total", 0))
    delta_sysfs = int(m_after.get("sysfs_reads", 0)) - int(m_before.get("sysfs_reads", 0))

    avg_cpu = statistics.mean(s.get("proc_cpu_pct", 0.0) for s in samples) if samples else 0.0
    peak_cpu = max((s.get("proc_cpu_pct", 0.0) for s in samples), default=0.0)
    avg_socat_cpu = statistics.mean(s.get("socat_cpu_pct", 0.0) for s in samples) if samples else 0.0
    max_pipe = max((s.get("pipe_slots_max", 0) for s in samples), default=0)
    max_lock_wait_us = max((s.get("stage2_lock_wait_us_max", 0) for s in samples), default=0)
    rss_mb = (m_after.get("rss_kb", 0) or 0) / 1024.0
    ciphers = sorted({v.tls_cipher for v in v_stats if v.tls_cipher} | {p.tls_cipher for p in p_stats if p.tls_cipher})

    p95_poll = (
        sorted(all_poll_lats)[int(0.95 * (len(all_poll_lats) - 1))]
        if all_poll_lats
        else 0.0
    )
    max_poll = max(all_poll_lats, default=0.0)

    # Pass/Fail criteria for healthy viewers
    passed = True
    reasons = []
    if len(healthy_errors) > 0:
        passed = False
        reasons.append(f"viewer_errors={healthy_errors}")
    if healthy_sync_losses > 0:
        passed = False
        reasons.append(f"sync_losses={healthy_sync_losses}")
    if delta_stalls > 0:
        passed = False
        reasons.append(f"pipe_full_stalls={delta_stalls}")
    if healthy and min(healthy_mbps) < 3.5:
        passed = False
        reasons.append(f"low_viewer_mbps={min(healthy_mbps):.2f}")
    if healthy_max_gap > 500.0:
        passed = False
        reasons.append(f"max_gap_ms={healthy_max_gap:.1f}")
    if poll_errs > 0:
        passed = False
        reasons.append(f"status_poll_errors={poll_errs}")
    if slow_viewers == 0 and delta_drops > 0:
        passed = False
        reasons.append(f"server_ring_drops={delta_drops}")

    return {
        "scenario": label,
        "passed": passed,
        "fail_reasons": reasons,
        "viewers_total": viewers,
        "viewers_healthy": len(healthy),
        "viewers_slow": len(slow),
        "tls": use_tls,
        "ciphers": ciphers,
        "keep_alive": keep_alive,
        "duration_s": duration_s,
        "healthy_mbps_min": round(min(healthy_mbps), 3) if healthy_mbps else 0.0,
        "healthy_mbps_avg": round(statistics.mean(healthy_mbps), 3) if healthy_mbps else 0.0,
        "healthy_ttfb_max_ms": round(healthy_ttfb_max, 1),
        "healthy_first_ts_max_ms": round(healthy_first_ts_max, 1),
        "transfer_encoding": te_modes,
        "cf_rays": cf_rays,
        "healthy_max_gap_ms": round(healthy_max_gap, 1),
        "healthy_sync_losses": healthy_sync_losses,
        "healthy_cc_errors": healthy_cc_errors,
        "healthy_ts_pkts": sum(v.ts_pkts for v in healthy),
        "slow_mbps_avg": round(statistics.mean(mbps_of(v) for v in slow), 3) if slow else 0.0,
        "status_polls_ok": poll_reqs,
        "status_polls_err": poll_errs,
        "status_reconnects": poll_reconn,
        "status_p95_ms": round(p95_poll, 2),
        "status_max_ms": round(max_poll, 2),
        "reloads_ok": reload_counters["reloads_ok"],
        "reloads_err": reload_counters["reloads_err"],
        "server_cpu_avg_pct": round(avg_cpu, 1),
        "server_cpu_peak_pct": round(peak_cpu, 1),
        "socat_cpu_avg_pct": round(avg_socat_cpu, 1),
        "server_rss_mb": round(rss_mb, 2),
        "pipe_slots_max": max_pipe,
        "pipe_full_stalls_delta": delta_stalls,
        "stage2_lock_wait_us_max": max_lock_wait_us,
        "server_ring_drops_delta": delta_drops,
        "server_http_reqs_delta": delta_reqs,
        "server_keepalive_reuses_delta": delta_ka,
        "server_sysfs_reads_delta": delta_sysfs,
    }


def print_summary_table(results: List[dict]):
    print("\n" + "=" * 116)
    print(
        f"{'SCENARIO':<24} {'PASS':<5} {'VIEW':<5} {'Mbps(min)':>9} {'MaxGap':>8} "
        f"{'SyncL':>5} {'PipeMax':>7} {'Stall':>5} {'LockUs':>6} {'CPU%':>6} {'TLS%':>5} {'PollP95':>8} {'KA-Reuse':>8}"
    )
    print("-" * 116)
    for r in results:
        verdict = "PASS" if r["passed"] else "FAIL"
        vstr = f"{r['viewers_healthy']}+{r['viewers_slow']}s" if r["viewers_slow"] else str(r["viewers_total"])
        print(
            f"{r['scenario']:<24} {verdict:<5} {vstr:<5} "
            f"{r['healthy_mbps_min']:>9.2f} {r['healthy_max_gap_ms']:>7.1f}ms "
            f"{r['healthy_sync_losses']:>5d} {r['pipe_slots_max']:>7d} {r['pipe_full_stalls_delta']:>5d} "
            f"{r['stage2_lock_wait_us_max']:>6d} {r['server_cpu_avg_pct']:>5.1f}% {r['socat_cpu_avg_pct']:>4.1f}% "
            f"{r['status_p95_ms']:>7.2f}ms {r['server_keepalive_reuses_delta']:>8d}"
        )
        if not r["passed"]:
            print(f"    -> FAIL REASONS: {', '.join(r['fail_reasons'])}")
    print("=" * 116)


def main():
    ap = argparse.ArgumentParser(description="LibreSDR DVB-T Multi-Viewer Load Simulator & Telemetry Harness")
    ap.add_argument("--target", default="", help="Live target URL, e.g. http://<sdr-ip>:8088 or https://<sdr-ip>:8489 (empty = launch local harness)")
    ap.add_argument("--prefix", default="", help="URL path prefix (e.g. '/rx' when targeting :8089/:8489 TX gateway)")
    ap.add_argument("--token", default="", help="Optional bearer/query auth token")
    ap.add_argument("--user", default="", help="Username for automatic POST /api/auth/login (prompts for password if --password omitted)")
    ap.add_argument("--password", default="", help="Password for --user (prefer omitting to use hidden prompt)")
    ap.add_argument("--auth-port", type=int, default=0, help="Port for /api/auth/login (default: target port if 443/8489/8089, else 8489/8089)")
    ap.add_argument("--cloudflare", action="store_true", help="Shorthand for Cloudflare/443 single-port mode (sets --prefix /rx and runs initial webpage boot probe)")
    ap.add_argument("--cookie-only", action="store_true", help="Authenticate /stream.ts using HttpOnly Cookie only (matches browser page-load before localStorage token)")
    ap.add_argument("--probe-pages", action="store_true", help="Run cold webpage startup probe (/DVB-T/index.html, /DVB-T/webcam.html, /mpegts.js, /rx/stream.ts)")
    ap.add_argument("--probe-only", action="store_true", help="Run only the cold webpage + /stream.ts startup probe and exit")
    ap.add_argument("--ramp", default="1,2,4,8", help="Comma-separated viewer counts to step through (default: 1,2,4,8)")
    ap.add_argument("--duration", type=float, default=10.0, help="Seconds per ramp step (default: 10)")
    ap.add_argument("--poll-ms", type=float, default=500.0, help="/api/status poll interval per viewer in ms (default: 500)")
    ap.add_argument("--tls", action="store_true", help="In local harness mode, wrap daemon in socat OPENSSL-LISTEN with ChaCha20 cipher suite")
    ap.add_argument("--via-tx-proxy", action="store_true", help="In local harness mode, route traffic through sim/dvbt_tx_daemon /rx/* reverse proxy")
    ap.add_argument("--no-keepalive", action="store_true", help="Force Connection: close on status pollers (A/B test vs Keep-Alive)")
    ap.add_argument("--slow-viewers", type=int, default=0, help="Number of deliberately throttled slow viewers per step (chaos isolation test)")
    ap.add_argument("--slow-kbps", type=float, default=400.0, help="Throttle rate for slow viewers in kbps (default: 400)")
    ap.add_argument("--reload-sec", type=float, default=2.5, help="Interval for simulated full UI reloads (/index.html + /mpegts.js); 0 disables")
    ap.add_argument("--capture", default=str(ROOT_DIR / "captures" / "repeater_6m_qpsk.cs16"), help="IQ capture for local harness")
    ap.add_argument("--log-dir", default="", help="Directory to write metrics.jsonl and summary.json")
    args = ap.parse_args()

    ramp_counts = [int(x.strip()) for x in args.ramp.split(",") if x.strip()]
    ts_tag = time.strftime("%Y%m%d_%H%M%S")
    log_dir = Path(args.log_dir) if args.log_dir else (ROOT_DIR / "logs" / f"load_sim_{ts_tag}")
    log_dir.mkdir(parents=True, exist_ok=True)
    jsonl_path = log_dir / "metrics.jsonl"
    summary_path = log_dir / "summary.json"

    procs: List[subprocess.Popen] = []
    tmp_dir: Optional[tempfile.TemporaryDirectory] = None
    socat_pid: Optional[int] = None
    page_probe_report: Optional[dict] = None

    try:
        if args.target:
            u = urlparse(args.target)
            host = u.hostname or "127.0.0.1"
            use_tls = u.scheme == "https"
            port = u.port or (443 if use_tls else 80)
            is_cf_or_443 = args.cloudflare or (port in (443, 80))
            if args.prefix:
                prefix = args.prefix.rstrip("/")
            elif is_cf_or_443 or port in (8489, 8089):
                prefix = "/rx"
            else:
                prefix = ""
            metrics_host, metrics_port, metrics_tls = host, port, use_tls
            metrics_path = f"{prefix}/api/metrics"
            if args.user and not args.token:
                pw = args.password if args.password else getpass.getpass(f"Password for {args.user}@{host}: ")
                if args.auth_port:
                    auth_port = args.auth_port
                elif port in (443, 80, 8489, 8089):
                    auth_port = port
                else:
                    auth_port = 8489 if use_tls else 8089
                args.token = login_for_token(host, auth_port, use_tls, args.user, pw)
                print(f"[load_sim] Authenticated as '{args.user}' via {'https' if use_tls else 'http'}://{format_host_header(host, auth_port, use_tls)}/api/auth/login")
            st_code, pre_m = fetch_json_status(metrics_host, metrics_port, metrics_tls, metrics_path, args.token)
            if st_code == 401:
                raise RuntimeError(
                    f"Target returned 401 Unauthorized on {metrics_path}. "
                    f"Re-run with --user <username> (will prompt for password) or --token <session-token>."
                )
            print(f"[load_sim] Targeting live SDR: {args.target}{prefix} (pre-check HTTP {st_code}, locked={bool(pre_m and pre_m.get('ts_locked'))})")
            if args.probe_pages or args.probe_only or is_cf_or_443:
                print("[load_sim] Running cold webpage + /stream.ts startup probe (cookie-only vs token+cookie)...")
                page_probe_report = probe_web_pages(host, port, use_tls, prefix, args.token)
                for pg, pi in page_probe_report["pages"].items():
                    print(
                        f"  [page] {pg:<22} HTTP={pi.get('status')} {pi.get('bytes',0):>7}B {pi.get('ms',0):>6.1f}ms "
                        f"sp={pi.get('has_single_port_tag')} cf={pi.get('has_via_cf_tag')} cache={pi.get('cf_cache') or '-'}"
                    )
                for sm, si in page_probe_report["stream_probes"].items():
                    print(
                        f"  [stream:{sm:<16}] ok={si['connected']} ttfb={si['ttfb_ms']}ms first_ts={si['first_ts_ms']}ms "
                        f"pkts={si['ts_pkts']} sync_err={si['sync_losses']} te='{si['transfer_encoding']}' "
                        f"cf_ray='{si['cf_ray']}' err='{si['error']}'"
                    )
                if args.probe_only:
                    safe_args = {k: ("<redacted>" if k in ("password", "token") and v else v) for k, v in vars(args).items()}
                    with open(summary_path, "w", encoding="utf-8") as sf:
                        json.dump({"args": safe_args, "page_probe": page_probe_report}, sf, indent=2)
                    print(f"[load_sim] Probe report saved to: {summary_path}")
                    sys.exit(0)
        else:
            rx_bin = ROOT_DIR / "sim" / "dvbt_rx_daemon"
            if not rx_bin.exists():
                raise RuntimeError(f"Missing {rx_bin} — run 'make host' first.")
            soft_cache = Path("/tmp/dvbt_soft.bin")
            ensure_soft_bits_cache(Path(args.capture), soft_cache)

            rx_port = 18088
            tx_port = 18089
            tls_port = 18488
            host = "127.0.0.1"
            metrics_host, metrics_port, metrics_tls = host, rx_port, False
            metrics_path = "/api/metrics"

            rx_log = open(log_dir / "dvbt_rx_daemon.log", "wb")
            p_rx = subprocess.Popen(
                [str(rx_bin), "-i", str(soft_cache), "-b", "0", "-r", "1/2", "-w", str(rx_port), "-W", str(ROOT_DIR / "web")],
                stdout=subprocess.DEVNULL,
                stderr=rx_log,
            )
            procs.append(p_rx)
            if not wait_port(host, rx_port, 10.0):
                raise RuntimeError("dvbt_rx_daemon failed to bind HTTP port")

            # Wait for FEC lock before starting measurements
            for _ in range(40):
                m = fetch_json(host, rx_port, False, "/api/metrics")
                if m and m.get("ts_locked"):
                    break
                time.sleep(0.15)

            upstream_port = rx_port
            prefix = ""

            if args.via_tx_proxy:
                tx_bin = ROOT_DIR / "sim" / "dvbt_tx_daemon"
                if not tx_bin.exists():
                    raise RuntimeError(f"Missing {tx_bin} — run 'make host' first.")
                tx_log = open(log_dir / "dvbt_tx_daemon.log", "wb")
                p_tx = subprocess.Popen(
                    [str(tx_bin), "-p", str(tx_port), "-R", str(rx_port), "-H", str(ROOT_DIR / "web" / "tx_standalone.html")],
                    stdout=subprocess.DEVNULL,
                    stderr=tx_log,
                )
                procs.append(p_tx)
                if not wait_port(host, tx_port, 10.0):
                    raise RuntimeError("dvbt_tx_daemon failed to bind HTTP port")
                upstream_port = tx_port
                prefix = "/rx"

            if args.tls:
                tmp_dir = tempfile.TemporaryDirectory()
                cert, key = generate_self_signed_cert(Path(tmp_dir.name))
                ssl_cnf = Path(tmp_dir.name) / "openssl.cnf"
                ssl_cnf.write_text(
                    "openssl_conf = openssl_init\n"
                    "[openssl_init]\nssl_conf = ssl_sect\n"
                    "[ssl_sect]\nsystem_default = system_default_sect\n"
                    "[system_default_sect]\n"
                    "Ciphersuites = TLS_CHACHA20_POLY1305_SHA256:TLS_AES_128_GCM_SHA256\n"
                    "CipherString = ECDHE-ECDSA-CHACHA20-POLY1305:ECDHE-RSA-CHACHA20-POLY1305:"
                    "ECDHE-ECDSA-AES128-GCM-SHA256:ECDHE-RSA-AES128-GCM-SHA256\n",
                    encoding="ascii",
                )
                socat_env = os.environ.copy()
                socat_env["OPENSSL_CONF"] = str(ssl_cnf)
                p_socat = subprocess.Popen(
                    [
                        "socat",
                        f"OPENSSL-LISTEN:{tls_port},reuseaddr,fork,nodelay,cert={cert},key={key},verify=0",
                        f"TCP:127.0.0.1:{upstream_port},nodelay",
                    ],
                    env=socat_env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                procs.append(p_socat)
                socat_pid = p_socat.pid
                if not wait_port(host, tls_port, 10.0):
                    raise RuntimeError("socat TLS wrapper failed to bind port")
                port = tls_port
                use_tls = True
            else:
                port = upstream_port
                use_tls = False

            print(
                f"[load_sim] Local harness ready -> {'https' if use_tls else 'http'}://{host}:{port}{prefix} "
                f"(rx_pid={p_rx.pid}{f', socat_pid={socat_pid}' if socat_pid else ''})"
            )

        results: List[dict] = []
        mode_tag = ("tls" if use_tls else "http") + ("+txp" if args.via_tx_proxy else "") + ("+noKA" if args.no_keepalive else "+KA")

        for n in ramp_counts:
            slow_n = min(args.slow_viewers, max(0, n - 1)) if n > 1 else 0
            label = f"{n}v_{mode_tag}" + (f"_{slow_n}slow" if slow_n else "")
            print(f"[load_sim] Running scenario '{label}' ({args.duration:.1f}s, poll={args.poll_ms:.0f}ms)...")
            res = run_scenario(
                label=label,
                host=host,
                port=port,
                use_tls=use_tls,
                prefix=prefix,
                token=args.token,
                viewers=n,
                slow_viewers=slow_n,
                slow_kbps=args.slow_kbps,
                duration_s=args.duration,
                poll_interval_s=args.poll_ms / 1000.0,
                keep_alive=not args.no_keepalive,
                reload_interval_s=args.reload_sec,
                metrics_host=metrics_host,
                metrics_port=metrics_port,
                metrics_tls=metrics_tls,
                metrics_path=metrics_path,
                log_jsonl_path=jsonl_path,
                socat_pid=socat_pid,
                cookie_only=args.cookie_only,
            )
            results.append(res)
            time.sleep(0.5)

        print_summary_table(results)
        safe_args = {k: ("<redacted>" if k in ("password", "token") and v else v) for k, v in vars(args).items()}
        out_doc = {"args": safe_args, "results": results}
        if page_probe_report is not None:
            out_doc["page_probe"] = page_probe_report
        with open(summary_path, "w", encoding="utf-8") as sf:
            json.dump(out_doc, sf, indent=2)
        print(f"[load_sim] Logs saved to: {log_dir}")
        print(f"           - Time-series telemetry: {jsonl_path}")
        print(f"           - Scorecard summary:     {summary_path}")

        all_ok = all(r["passed"] for r in results)
        sys.exit(0 if all_ok else 1)

    finally:
        for p in reversed(procs):
            try:
                p.send_signal(signal.SIGTERM)
            except Exception:
                pass
        for p in reversed(procs):
            try:
                p.wait(timeout=3.0)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass
        if tmp_dir:
            tmp_dir.cleanup()


if __name__ == "__main__":
    main()

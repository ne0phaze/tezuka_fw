# Tezuka LibreSDR DVB-T HTTP & WebSocket API Reference

This document describes all HTTP REST, MPEG-TS streaming, and WebSocket APIs exposed by the **Tezuka LibreSDR Zynq-7020 DVB-T firmware** (`v1.7` / FPGA v6–v7) and the companion **Webcam Studio** desktop/Python app (`app/dvbt_cam_rs/`, `sw/dvbt_cam.py`).

---

## 1. Ports, Base URLs & Reverse Proxy (Cloudflare Tunnel)

| Service | LAN HTTP | LAN HTTPS (`socat`) | Purpose |
|---|---|---|---|
| **Single-Port Gateway & TX Daemon** (`dvbt_tx_daemon`) | `http://<sdr-ip>:8089` | `https://<sdr-ip>:8489` | **Recommended single entry point** for Cloudflare Tunnel / Nginx / Caddy: serves Dashboard (`/`), RX/TX/Webcam UIs, Auth API, TX API, Webcam WebSocket (`/ws/tx`), and proxies `/rx/*` → `127.0.0.1:8088/*` |
| **RX Daemon** (`dvbt_rx_daemon`) | `http://<sdr-ip>:8088` | `https://<sdr-ip>:8488` | Direct DVB-T RX control (`/api/status`, `/api/config`) and live MPEG-TS stream (`/stream.ts`) |
| **Tezuka Web Server** (`maia-httpd`) | `http://<sdr-ip>:80` | `https://<sdr-ip>:443` | Upstream Tezuka static web UI & Maia SDR waterfall |
| **Media Ingest (LAN/VPN only)** | RTMP `:1935` · UDP `:5000` · TCP `:9002` | — | Unauthenticated live MPEG-TS / RTMP ingest (**keep private on LAN/VPN**) |
| **Local Webcam Studio** (`sw/dvbt_cam.py`) | `http://127.0.0.1:8090` | — | Optional PC-side FFmpeg/NVENC/OBSBOT companion web UI |

### Cloudflare Tunnel / Reverse Proxy Setup
Point your single public hostname directly to **`HTTP <sdr-ip>:8089`** with an empty Path:
- **Subdomain / Domain**: e.g. `sdr.example.com`
- **Path**: *(blank)*
- **Service**: `HTTP` → `<sdr-ip>:8089`

When accessed through `:8089`, all HTML pages receive `<script>window.__DVBT_SINGLE_PORT__=1;</script>` and automatically route every API call, WebSocket (`wss://<host>/ws/tx`), and RX video stream (`/rx/stream.ts`) over **same-origin port 443**.

---

## 2. Authentication, RBAC & Access Review

Authentication is **disabled by default on LAN only** on a fresh SD card (open LAN mode) and can be enabled anytime via **Operator → Access Control & Account Review** or `POST /api/auth/config`. **Remote / Cloudflare Tunnel / reverse-proxied / public-IP requests always fail closed (`403 Remote Access Locked`) until password protection is enabled from the local network (LAN)**, and password protection cannot be disabled remotely.

- **Credential & user stores**:
  - `/boot/dvbt/auth.json` (`0600`) — global `enabled` and `allow_register` flags.
  - `/boot/dvbt/users.json` (`0600`, NDJSON) — up to 48 user accounts (`admin` / `operator` / `viewer`, status `active` / `pending` / `disabled`), salted **10,000-iteration SHA-256** hashes, constant-time verify. Existing `v1.1` `/boot/dvbt/auth.json` installs auto-migrate seamlessly.
- **Session store**: `/tmp/dvbt_sessions.txt` (`0600`, ramfs, up to 32 concurrent 256-bit `/dev/urandom` tokens, cleared on reboot).
- **Enforced password policy**: 8–128 printable ASCII chars, must include uppercase + lowercase + number, cannot contain the username, and rejects common weak passwords.
- **Hardening**:
  - `HttpOnly; SameSite=Lax` cookies (plus `Secure` automatically when `X-Forwarded-Proto: https` or `CF-Visitor` indicates HTTPS).
  - Security headers on all responses: `X-Content-Type-Options: nosniff`, `X-Frame-Options: SAMEORIGIN`, `Referrer-Policy: no-referrer`, `Cache-Control: no-store, no-cache, must-revalidate, private`.
  - Per-IP exponential rate-limiting (reads `CF-Connecting-IP` or socket IP): 5 failed logins → 60s backoff (doubling up to 16×), 3 registrations → 5 min cooldown, max 20 pending review queue, constant-work dummy hash for unknown usernames.
  - Concurrency caps (`8` RX proxy streams, `2` TX WebSockets) and instant session invalidation when an account is disabled, deleted, or demoted.
- **Role-Based Access Control (RBAC)**:
  - `viewer`: watch RX video (`/rx/stream.ts`) and read status (`GET /api/tx/status`, `GET /rx/api/status`, `GET /api/operator`) — `403 Forbidden` on TX keying, RX tuning, WebSocket `/ws/tx`, diagnostics, and user management.
  - `operator`: everything in `viewer` + RX tuning (`POST /rx/api/config`), TX control (`/api/tx/start`, `/stop`, `/atten`, `/callsign`, `/inhibit`), and Webcam WebSocket (`/ws/tx`).
  - `admin`: full access + station operator profile updates, `/api/metrics`, `/api/admin/sdr_mode`, and user Access Review.
- **How to supply a token** (any one of the three):
  1. HTTP header: `Authorization: Bearer <64-hex-token>`
  2. HTTP cookie: `Cookie: dvbt_auth=<64-hex-token>` *(supports multiple `Cookie:` header lines from HTTP/2 reverse proxies)*
  3. Query parameter: `?token=<64-hex-token>` *(used by legacy cross-port `/stream.ts` and `/ws/tx`)*
- **Unauthorized / Forbidden responses**:
  ```json
  HTTP/1.1 401 Unauthorized
  {"ok":false,"auth_required":true,"error":"Authentication required"}

  HTTP/1.1 403 Forbidden
  {"ok":false,"error":"Operator or Admin role required to transmit"}
  ```
- **Server-side HTML login & registration gate**: When enabled, unauthenticated `GET` requests to `/`, `/DVB-T/index.html`, `/DVB-T/tx.html`, or `/DVB-T/webcam.html` on `:8089` receive a self-contained Sign In / Request Account HTML page directly from C (never serving Dashboard HTML before login).

### `GET /api/auth/status` *(Public)*
Checks whether password protection and public registration are enabled, whether the caller is authenticated, and returns `pending_count` for admins.

**Response (`200 OK`)**:
```json
{
  "ok": true,
  "enabled": true,
  "allow_register": true,
  "authenticated": true,
  "username": "admin",
  "role": "admin",
  "callsign": "NOCALL",
  "pending_callsign": "",
  "pending_count": 1
}
```

### `POST /api/auth/login` *(Public, per-IP exponential rate-limited)*
Authenticates against `/boot/dvbt/users.json` and issues a 256-bit session token + `Set-Cookie: dvbt_auth=...; Path=/; HttpOnly; SameSite=Lax[; Secure]`.

**Request**:
```json
{
  "username": "admin",
  "password": "StrongPassword123!",
  "remember": true
}
```
- `remember`: `true` → 7-day TTL (`604800` s); `false` → 12-hour TTL (`43200` s).
- Pending accounts return `403` (`"Account is pending admin approval"`), disabled accounts return `403` (`"Account is disabled"`).

**Response (`200 OK`)**:
```json
{
  "ok": true,
  "enabled": true,
  "authenticated": true,
  "token": "<64-hex-token>",
  "username": "admin",
  "role": "admin",
  "expires_in": 604800
}
```

### `POST /api/auth/register` *(Public when `enabled && allow_register`, per-IP rate-limited)*
Submits a new account request in `pending` state (cannot sign in until approved by an admin). Requires a valid amateur radio callsign (3–12 chars, letters + number), name (`note` or `name`, at least 2 chars), and compliant password.

**Request**:
```json
{
  "username": "w7abc",
  "callsign": "W7ABC",
  "note": "Club member",
  "password": "StrongPassword123!"
}
```

**Response (`201 Created`)**:
```json
{"ok":true,"status":"pending","message":"Access request submitted — awaiting admin approval."}
```

### `POST /api/auth/callsign_request` *(Authenticated)*
Submits a callsign change request (`{"callsign": "W7XYZ"}`) for admin review. The user's verified callsign remains locked for all TX operations until an admin approves the change.

### `GET /api/auth/users` *(Admin only)*
Lists all pending, active, and disabled accounts (including any `pending_callsign` change requests; never exposing password salts or hashes).

### `POST /api/auth/users/review` *(Admin only)*
Approves, rejects, disables, enables, deletes, changes the role of an account, or reviews callsign changes (prevents removing/demoting the last active admin; immediately revokes sessions on disable/delete).

**Request**:
```json
{
  "username": "w7abc",
  "action": "approve",
  "role": "operator"
}
```
- `action`: `"approve"`, `"reject"`, `"disable"`, `"enable"`, `"delete"`, `"role"`, `"approve_callsign"`, `"reject_callsign"`, or `"set_callsign"`.
- `role`: `"viewer"` (RX only), `"maia"` (RX + read-only Maia SDR waterfall), `"operator"` (RX + TX + Webcam), `"operator_maia"` (RX + TX + Webcam + read-only Maia SDR), or `"admin"` (full).
- `callsign`: required for `"set_callsign"`.

### `GET /api/admin/net_lock` *(Authenticated)* & `POST /api/admin/net_lock` *(Admin only)*
Reads or updates the net-time RX frequency lock (`/boot/dvbt/net_lock.json`). When `manual` is `true` or the current time falls inside the configured `sched_enabled` window (`day` `-1`..`6`, `start_min`, `end_min`, `tz_offset_min`), non-admin calls to `POST /api/config` on the RX daemon return `403 Forbidden`.

### `GET /api/admin/access_log` *(Admin only)* & `POST /api/admin/access_log/clear` *(Admin only)*
Returns the newest 200 entries (newest-first) from the station access log or clears the log. Events include logins, failures, registrations, callsign change requests/blocks, account reviews, TX/RX actions, net-lock updates, NTP syncs, and forbidden access attempts.

### `GET /api/admin/ntp` *(Admin only)* & `POST /api/admin/ntp` *(Admin only)*
Reads or updates the built-in SNTP time synchronization configuration (`/boot/dvbt/ntp.json`, default `pool.ntp.org`) and optionally triggers an immediate sync (`{"enabled": true, "server": "pool.ntp.org", "sync_now": true}`).

### `POST /api/auth/register_toggle` *(Admin only)*
Enables or closes public account registration (`{"allow_register": true|false}`).

### `POST /api/auth/logout` *(Public / Authenticated)*
Revokes the presented session token and expires the `dvbt_auth` cookie.

**Response (`200 OK`)**:
```json
{"ok":true,"authenticated":false}
```

### `POST /api/auth/config` *(Admin only when already enabled)*
Enables, updates, or disables password protection and persists `/boot/dvbt/auth.json` + `/boot/dvbt/users.json`.

**Request**:
```json
{
  "enabled": true,
  "username": "admin",
  "password": "StrongPassword123!",
  "current_password": "OldPassword123!"
}
```
- `current_password` is required whenever auth is already enabled.
- `password` must satisfy the password policy (8+ chars, uppercase, lowercase, number, no username, not common).
- Enabling/updating invalidates prior sessions and returns a fresh `token` so the caller stays signed in.

---

## 3. Station / Operator Profile (`:8089` / `:8489`)

### `GET /api/operator` *(Protected)*
Returns the persisted operator identity from `/boot/dvbt/operator.json`.

**Response (`200 OK`)**:
```json
{
  "ok": true,
  "configured": true,
  "name": "Operator",
  "callsign": "W7ABC",
  "locator": "CN87",
  "tx_callsign": "W7ABC"
}
```

### `POST /api/operator` *(Protected)*
Updates station identity on SD card and immediately updates the live DVB-T TX SDT (`PID 0x0011`) callsign (no reboot).

**Request**:
```json
{
  "name": "Operator",
  "callsign": "W7ABC",
  "locator": "CN87",
  "skip": false
}
```
- Setting `"skip": true` with an empty callsign marks first-run setup complete in Receive-Only (`SWL`) mode.

---

## 4. DVB-T Transmitter Control & Ingest (`:8089` / `:8489`)

> **RF Safety**: The TX daemon always boots muted (`-89 dB`, `TX_LO powerdown = 1`) and automatically mutes on stop, inhibit, VOX stream timeout (2 s), or process shutdown.

### `GET /api/tx/status` *(Protected)*
Returns full transmitter, AD9363A hardware, ring buffer, and FPGA (`0x43C40000`) telemetry.

**Response (`200 OK`)**:
```json
{
  "ok": true,
  "standalone_fpga": true,
  "running": false,
  "on_air": false,
  "armed": false,
  "auto_key": true,
  "inhibit": false,
  "freq_mhz": 435.250,
  "bw_mhz": 2,
  "fec_rate": "2/3",
  "atten_db": -5.0,
  "callsign": "W7ABC",
  "source": "udp",
  "ts_file": "/boot/dvbt/test_pattern.ts",
  "udp_port": 5000,
  "tcp_port": 9002,
  "rtmp_port": 1935,
  "rtmp_ready": true,
  "hw_atten": "-89.000000 dB",
  "hw_fs_mhz": 6.857,
  "hw_powerdown": 1,
  "summary": "Idle (TX muted)",
  "in_pkts": 0,
  "null_pkts": 0,
  "ring_count": 0,
  "ring_drops": 0,
  "latency": {
    "ingest_backlog_ms": 38.9,
    "tcp_queued_bytes": 0,
    "tcp_client": true,
    "tcp_live": true,
    "catchup_drops": 493,
    "payload_pct": 67,
    "keyup_ms": 131,
    "last_unkey_ms": 69,
    "unkey_reason": "eof",
    "unkey_idle_ms": 2000,
    "catchup_ms": 50
  },
  "fpga": {
    "present": true,
    "tx_active": false,
    "sym_count": 0,
    "underruns": 0,
    "fifo_level": 0
  }
}
```

### `POST /api/tx/start` *(Protected)*
Arms Auto-Key VOX standby or immediately keys RF transmission (blocked when `inhibit` is active).

**Request** *(all fields optional; omitted fields keep current values)*:
```json
{
  "freq_mhz": 435.250,
  "bw_mhz": 2,
  "fec_rate": "2/3",
  "atten_db": -5.0,
  "callsign": "W7ABC",
  "source": "udp",
  "auto_key": true
}
```
- `bw_mhz`: `2` (3× 67.6 dB Remez FIR) or `6` (1× direct). 3..8 MHz need a bitstream with `fpga.full_rate` true
  (TX `CAP_VER` bit 5); on an older one the daemon refuses to key and `summary` says the bitstream cannot transmit that bandwidth.
- `fec_rate`: `"2/3"` (`2.011 Mbps` @ 2 MHz) or `"1/2"` (`1.508 Mbps` @ 2 MHz, `4.524 Mbps` @ 6 MHz).
- `source`: `"udp"`, `"tcp"`, or a safe SD test card path `"file:/boot/dvbt/test_pattern.ts"` (`test_smpte.ts`, `test_motion.ts`).
- `auto_key`: `true` keeps RF muted until live MPEG-TS arrives on RTMP `:1935` / UDP `:5000` / TCP `:9002` / WebSocket `/ws/tx`. It unkeys as soon as a TCP source (including the RTMP and browser remuxers) closes and the queue drains, or after `unkey_idle_ms` (default 2000 ms, `-U <ms>` on the command line) with no input.

**`latency` object in `/api/tx/status`:**
- `ingest_backlog_ms`: TS waiting to be modulated (TCP socket queue + ring), in ms at the channel mux rate.
- `tcp_client` / `tcp_live`: a TCP `:9002` client is connected / it is local (the RTMP or browser remuxer). For a local client the daemon sheds null packets (`catchup_drops`) only while more than `catchup_ms` (default 50 ms, `-C <ms>`, `0` = off) is queued, so a start-up burst from OBS does not become permanent delay while normal frame-by-frame bursts pass untouched. External TCP senders keep lossless backpressure, which paces an unpaced file sender.
- `payload_pct`: non-null share of the last second of input, as a percentage of the channel capacity. Near 100 means the encoder bitrate is too high for the channel and latency will grow.
- `keyup_ms`: first input packet to RF unmuted, for the last key-up.
- `last_unkey_ms` / `unkey_reason`: last input packet to RF muted, and why: `eof`, `idle`, `stop`, `inhibit`, `restart`, `dma_error` or `underrun`.
- `unkey_idle_ms`, `catchup_ms`: the settings in use.

`clkref` (read-only, from the LibreSDR VCTCXO lock block at `0x43C00000`; Tezuka's `gpsdo_boot.sh` selects the
10 MHz input at boot and locks to it as soon as a reference is connected):

- `hw`: `false` on boards without the block (e.g. Pluto+); the other fields are then absent.
- `source`: `10mhz`, `pps` or `none` (the selected input).
- `ref_present` / `locked`: a reference is seen / the oscillator is locked to it.
- `dac`: the oscillator's live DAC code (constant while holding without a reference).

`session`: summary of the current transmission (`active: true`, live) or of the last one (kept after unkey
until the next key-up); `{"valid": false}` until the first key-up after the daemon starts.

- `duration_s`, `ended_ago_s` (-1 while active), `unkey_reason` / `unkey_ms` (empty / -1 while active), `keyup_ms`.
- The settings used: `freq_mhz`, `modulation`, `fec_rate`, `gi_str`, `atten_db`, `iq_gain_db`.
- Ingest: `in_pkts`, `null_pkts`, `catchup_drops` (nulls shed by the live catch-up), `ring_drops` (packets lost
  to a full queue), `payload_avg_pct` / `payload_max_pct` (share of the channel carrying non-null data, from the
  one-second samples), `backlog_max_ms` (peak queue). Zero / -1 for the SD test card, which bypasses ingest.
- FPGA, read before the core is disabled at unkey: `symbols`, `underruns`, `clips`, `clips_per_s`, `hdr_errors`,
  `seq_errors`.

### `POST /api/tx/stop` *(Protected)*
Immediately stops transmission, clears the TX TS ring buffer, and mutes the AD9363A (`-89 dB`, TX LO powerdown).

### `POST /api/tx/atten` *(Operator / Admin)*
Live on-air TX attenuation adjustment (`-89.0` to `0.0` dB).

### `POST /api/tx/iq_gain` *(Operator / Admin)*
Live on-air FPGA digital IQ drive level adjustment (`-12.0` to `+20.0` dB, Q12 `TX_REG_GAIN`, `{"iq_gain_db": 9.4}`).

**Request**:
```json
{"atten_db": -8.0}
```

### `POST /api/tx/callsign` *(Protected)*
Updates the 32-byte NUL-padded SDT (`PID 0x0011`) station callsign live on air and persists to `/boot/dvbt/operator.json` + `/boot/dvbt/tx_callsign.txt`.

**Request**:
```json
{"callsign": "W7ABC"}
```

### `POST /api/tx/inhibit` *(Protected)*
Enables or clears the software TX INHIBIT lockout (forces RF muted and blocks all keying).

**Request**:
```json
{"inhibit": true}
```

### `GET /ws/tx` *(WebSocket Upgrade — Protected)*
RFC 6455 binary WebSocket endpoint for browser-only **DVB-T Webcam** (`web/webcam_browser.html`).
- Accepts binary frames (`opcode 0x02` / `0x00`) carrying 188-byte MPEG-TS packets (H.264 Annex-B + optional ADTS AAC).
- Pipes packets into onboard zero-transcode `ffmpeg_remux` (`-muxrate 2010800|1508100|4524300`, `-bsf:v h264_metadata=aud=insert:tick_rate=60000/1001`, `-pcr_period 20`) → local `tcp://127.0.0.1:9002`.
- Authenticate via `Cookie: dvbt_auth=<token>` (automatic on same-origin) or query string `wss://<host>/ws/tx?token=<token>`.

---

## 5. DVB-T Receiver Control & Live Stream (`:8088` / `:8488`, or `/rx/*` on `:8089`)

All RX endpoints are available directly on `:8088`/`:8488` **and** proxied under `/rx/*` on the single-port `:8089` gateway (e.g., `/rx/api/status`, `/rx/api/config`, `/rx/stream.ts`).

### `GET /api/status` *(Protected)*
Returns live demodulator, FEC, AD9363A RF, and FPGA (`0x43C30000`) lock telemetry.

**Response (`200 OK`)**:
```json
{
  "ok": true,
  "error": "",
  "arch": "ARM-NEON-DualCore",
  "dma_mode": "direct_mmap",
  "net_lock": false,
  "ts_locked": true,
  "ok_pkts": 268521,
  "bad_pkts": 0,
  "rs_fixes": 0,
  "ts_mbps": 4.524,
  "fec_mbps": 4.82,
  "http_clients": 1,
  "stream_drops": 0,
  "proc_cpu_pct": 89.2,
  "pipe_used": 1,
  "pipe_max": 5,
  "pipe_stalls": 0,
  "freq_hz": 1255000000,
  "bw_hz": 6500000,
  "fs_hz": 6857143,
  "fec_rate": "1/2",
  "gain_mode": "slow_attack",
  "gain_db": 55.0,
  "rssi_db": 72.5,
  "gi_sel": 0,
  "fpga": {
    "present": true,
    "gi_locked": true,
    "eq_locked": true,
    "decim3": false,
    "icfo_bins": 5,
    "fcfo_hz": -1445.0,
    "agc_shift": 11,
    "dma_words": 123456789
  }
}
```

### `GET /api/metrics` *(Protected — Admin Only)*
Lightweight runtime & multi-viewer telemetry snapshot used by `sim/load_sim.py` (also available at `/rx/api/metrics` on `:8089`). Restricted to the `admin` role (`403 Forbidden` for viewers/operators). Supports HTTP/1.1 Keep-Alive.

**Response (`200 OK`)**:
```json
{
  "ok": true,
  "ts_locked": true,
  "ok_pkts": 268521,
  "bad_pkts": 0,
  "rs_fixes": 0,
  "ts_mbps": 4.524,
  "fec_mbps": 4.90,
  "vit_mbps": 8.42,
  "stage2_mbps": 27.6,
  "proc_cpu_pct": 89.2,
  "rss_kb": 7752,
  "pipe_slots_used": 1,
  "pipe_slots_max": 5,
  "pipe_slots_cap": 64,
  "pipe_full_stalls": 0,
  "shared_ring_bytes": 4098400,
  "ring_wr_bytes": 123456784,
  "client_max_lag_bytes": 5264,
  "stage2_lock_wait_us_max": 165,
  "http_clients": 2,
  "http_clients_max": 16,
  "http_workers": 2,
  "http_conns_total": 14,
  "http_reqs_total": 182,
  "http_keepalive_reuses": 160,
  "http_503_total": 0,
  "stream_bytes_sent": 246913568,
  "stream_drops_total": 0,
  "stream_drops_clients": 0,
  "stream_zombies_reaped": 0,
  "sysfs_reads": 60
}
```

### `POST /api/config` *(Protected)*
Retunes AD9363A RX LO, FPGA 3× FIR decimation, Guard Interval, Viterbi FEC rate, and RX AGC/manual gain (while keeping the shared `6.857143 MSPS` clock locked for full-duplex TX).

**Request**:
```json
{
  "freq_mhz": 1255.000,
  "bw_mhz": 6,
  "fec_rate": "1/2",
  "gi_sel": 0,
  "gain_mode": "slow_attack",
  "gain_db": 50
}
```
- `bw_mhz`: `2` (enables FPGA 3× Kaiser FIR decimator), `4`, `6` (`1×`), `7`, or `8`.
- `fec_rate`: `"1/2"` or `"2/3"`.
- `gi_sel`: `0` (`1/32`), `1` (`1/16`), `2` (`1/8`), `3` (`1/4`).
- `gain_mode`: `"slow_attack"`, `"fast_attack"`, or `"manual"` (`gain_db`: `0..73`).
- `vit_bits` *(optional)*: Viterbi soft-decision width, `3` or `4` (default `4`, daemon `-V`). 4 bits decodes better at the edge of the link at the same CPU cost.
- `soft_target` *(optional)*: adaptive soft-bit gain ahead of the 3-bit Viterbi: the daemon scales soft bits (gain 1–4) so their mean magnitude sits near this value. Default `140` (daemon `-A`); `0` turns it off. `/api/status` reports `soft_target`, `soft_gain` (gain in use) and `soft_mean` (measured mean |soft| before the gain).

`/api/status` also reports `cpu` (`total_pct`, `main_pct`, `viterbi_pct`, `ber_pct`, `stage2_pct`: the daemon's process CPU and the wall time of each pipeline stage, as a percentage of one core over the last 0.5 s; the stage figures can overlap when the threads compete for the cores) and `ber_every` (the pre-Viterbi BER estimate runs on 1 decoded chunk in N, daemon `-E`, default 8; `-E 1` = every chunk). It also reports `vit_bits`, `pre_vit_ber` (channel bit error rate before the Viterbi, from re-encoding the decoded bits; `-1` when not enough data) and `snr_est_db` (the QPSK Es/N0 that gives that BER; `-99` when out of range). Both are valid while the TS is locked.
- `pilot_smooth` *(optional)*: `1` (off), `3`, `5` or `7` taps of frequency smoothing on the scattered-pilot channel estimate (FPGA CTRL[10:9] (v1.7 layout; CTRL[8:6] are the HW FEC bits)). Default `5` (daemon `-P`). Ignored on bitstreams without it; `/api/status` reports `pilot_smooth` (taps in use) and `pilot_smooth_select` (supported). About +1.4 dB of sensitivity at threshold on the bench; wider smoothing assumes less multipath (5 taps ≈ 19 µs of echo, the 1/32 guard interval is 28 µs).

### `GET /stream.ts` *(Protected — MPEG-TS HTTP Stream)*
Live 188-byte MPEG-TS stream (`Content-Type: video/mp2t`, `TCP_NODELAY`, `X-Accel-Buffering: no`, shared `4.1 MB` ring supporting up to **16 concurrent viewers**, with automatic 25-second stalled/zombie client reaping). Playable in browsers via `mpegts.js`, VLC, or `ffplay`:
```bash
# Open LAN mode
ffplay http://<sdr-ip>:8088/stream.ts

# With password protection enabled
ffplay "http://<sdr-ip>:8088/stream.ts?token=<64-hex-token>"
```

---

## 6. Local PC Webcam Studio Companion API (`sw/dvbt_cam.py`, `127.0.0.1:8090`)

Runs locally on the user's PC (Linux / Windows / macOS) and binds only to loopback (`127.0.0.1:8090`):

| Method & Path | Description |
|---|---|
| `GET /api/status` | Current studio mode (`idle` / `preview` / `streaming`), active encoder (`h264_nvenc` / `h264_videotoolbox` / `libx264`), devices, saved config (`~/.config/dvbt_cam.json`), and FFmpeg stats |
| `GET /api/devices` | Re-scans local video (`V4L2`/`dshow`/`avfoundation`) and audio capture devices |
| `POST /api/config` | Persists studio settings to `~/.config/dvbt_cam.json` |
| `POST /api/preview/start` | Starts low-latency local camera JPEG preview loop |
| `POST /api/stream/start` | Starts single-slice CBR H.264 + AAC MPEG-TS stream directly to SDR UDP `:5000` or TCP `:9002` (optionally auto-arming SDR TX) |
| `POST /api/stop` | Stops local capture/encoder (`{"mute_sdr": true}` also calls SDR `/api/tx/stop`) |
| `GET /preview.jpg` | Latest local camera preview JPEG frame (`< 50 ms` latency) |
| `POST /api/ping` | Triggers a 400 ms green bottom-left latency marker pulse for end-to-end delay measurement |
| `POST /api/debug/save` | Writes a timestamped JSON diagnostic snapshot (encoder, FFmpeg stderr, SDR TX & RX status, latency readings) to `logs/` |
| `GET /api/cam/state` | Queries OBSBOT UVC XU + V4L2 camera controls (auto-hides dock if non-OBSBOT camera) |
| `POST /api/cam/set` | Updates an OBSBOT control (`{"cmd": "ai_mode|wake|sleep|ptz_reset|zoom|fov|hdr|...", "value": ...}`) |

---

## 7. Quick `curl` Examples

```bash
# 1. Check auth status
curl -s http://<sdr-ip>:8089/api/auth/status

# 2. Sign in and capture session token
TOKEN=$(curl -s -X POST http://<sdr-ip>:8089/api/auth/login \
  -H 'Content-Type: application/json' \
  -d '{"username":"admin","password":"your-password","remember":true}' \
  | python3 -c 'import sys,json; print(json.load(sys.stdin)["token"])')

# 3. Query TX status and proxied RX status over single port :8089
curl -s -H "Authorization: Bearer $TOKEN" http://<sdr-ip>:8089/api/tx/status
curl -s -H "Authorization: Bearer $TOKEN" http://<sdr-ip>:8089/rx/api/status

# 4. Tune RX to 435.25 MHz (2 MHz BW, FEC 2/3)
curl -s -X POST -H "Authorization: Bearer $TOKEN" -H 'Content-Type: application/json' \
  -d '{"freq_mhz":435.25,"bw_mhz":2,"fec_rate":"2/3","gi_sel":0,"gain_mode":"slow_attack"}' \
  http://<sdr-ip>:8089/rx/api/config

# 5. Emergency stop & mute TX
curl -s -X POST -H "Authorization: Bearer $TOKEN" -H 'Content-Type: application/json' \
  -d '{}' http://<sdr-ip>:8089/api/tx/stop
```

---

## 8. Device Discovery (SSDP + DNS-SD, `sw/dvbt_ssdpd.c`, `:8087`)

With `dvbt_ssdpd` installed (`make sw/dvbt_ssdpd_arm && ./scripts/install_ssdp.sh <sdr-ip>`), apps find the board on the LAN without knowing its IP address. The board also shows up in Windows *Network*.

The daemon publishes no secrets. It only says whether login is enabled and where the session-auth endpoints of section 2 are.

### SSDP (UDP `239.255.255.250:1900`, UPnP 1.1)

- At start-up and periodically, the daemon sends `NOTIFY ssdp:alive`. On exit it sends `ssdp:byebye`.
- It answers `M-SEARCH` requests, multicast or unicast, for these search targets:
  - `ssdp:all`
  - `upnp:rootdevice`
  - `uuid:<uuid>`
  - `urn:schemas-tezuka-dvbt:device:DvbtTransceiver:1`
  - `urn:schemas-tezuka-dvbt:service:DvbtRx:1`
  - `urn:schemas-tezuka-dvbt:service:DvbtTx:1`
- It only answers requesters on the same IPv4 subnet as the interface the request arrived on.
- Each response carries:
  - `LOCATION: http://<ip>:8087/description.xml`
  - `X-DVBT-DEVICE-JSON: http://<ip>:8087/device.json`
  - `BOOTID.UPNP.ORG`

### DNS-SD

If avahi is present, the daemon writes `/etc/avahi/services/tezuka-dvbt.service` (`_tezuka-dvbt._tcp`, port 8087).

### `GET :8087/device.json` *(Public)*

```json
{
  "schema": 1, "uuid": "…", "friendly_name": "N0CALL DVB-T (libre)", "callsign": "N0CALL",
  "model": "LibreSDR Rev.5 (Z7020/AD9363)", "hostname": "libre", "ip": "192.168.2.1", "boot_id": 3,
  "software": {"dvbt": "1.4", "tezuka_fw": "…"},
  "services": {
    "dashboard": {"url": "http://192.168.2.1/"},
    "rx": {"present": true, "port": 8088, "status": "http://…:8088/api/status", "config": "…/api/config",
           "stream": "http://…:8088/stream.ts", "web": "http://…/DVB-T/"},
    "tx": {"present": true, "port": 8089, "status": "http://…:8089/api/tx/status", "api_base": "http://…:8089/api/tx/",
           "auth_header": "Authorization", "web": "http://…/DVB-T/tx.html"},
    "ingest": {"rtmp": "rtmp://…:1935/live", "udp": "udp://…:5000"}
  },
  "auth": {"type": "session", "enabled": false, "login": "http://…:8089/api/auth/login",
           "status": "http://…:8089/api/auth/status", "header": "Authorization: Bearer", "cookie": "dvbt_auth"}
}
```

- **`callsign`:** comes from the operator profile (`/boot/dvbt/operator.json`, section 3). The daemon falls back to `tx_callsign.txt` only when the profile has no callsign.
- **`present`:** whether that daemon's port is accepting connections.
- **`GET :8087/description.xml`:** the matching UPnP device description.

### Reference client

`tools/dvbt_discover.py` is the reference client:

- `python3 tools/dvbt_discover.py` sends a multicast search on every local IPv4 interface.
- `--unicast <ip>` asks one host directly.
- `--listen <seconds>` passively watches `NOTIFY` announcements.

`sim/test_ssdp.py` tests the daemon on a host.

---

## 9. RF Port Select (TX1/TX2, RX1/RX2)

On a 2R2T AD9363 (LibreSDR, Pluto+), the DVB-T cores can use either RF channel. Both settings default to port 1.

### Requirements and detection

- **Bitstream:** needs the channel-select build, which adds TX `CTRL[12]` (keeping `CTRL[11:10]` for v5 16/64-QAM `mod_sel`) and RX `CTRL[5]` (see `docs/vivado_integration.md`).
- **Detection:** the daemons write the bit, then read it back.
  - On older bitstreams it reads back 0. `rf_port_select` is then `false` and everything stays on port 1.
  - `CAP_VER` is unchanged, so installers that check it keep working.

### TX (`:8089`)

- **Selecting the port:** `POST /api/tx/start` accepts `"rf_port": 1|2`. The daemon CLI flag is `-c 1|2`.
- **When it takes effect:** the port is latched at key-up. The FPGA channel bit, the DMA channel pair (`voltage0/1` or `voltage2/3`) and the attenuation all follow it.
- **Persistence:** the choice is saved in `/boot/dvbt/tx_rf.json` (`"rf_port"`).
- **Muting:**
  - Whenever the TX is idle or muted, **both** `out_voltage0_hardwaregain` and `out_voltage1_hardwaregain` are held at -89 dB.
  - While on air, the unused port stays at -89 dB.
  - The FPGA also drives zeros on the unused DAC channel.
- **`GET /api/tx/status`** adds:
  - `rf_port`: the active or next port;
  - `rf_port_select`: `true` when the bitstream supports the channel select;
  - `hw_atten`: the attenuation of the selected port.

### RX (`:8088`)

- **Selecting the port:** `POST /api/config` accepts `"rf_port": 1|2`. The daemon CLI flag is `-c 1|2`.
- **Gain and RSSI:** `gain_mode`, `gain_db` and `rssi_db` use `in_voltage<port-1>_*`.
- **Demodulator input only:** the selection switches only the demodulator input. The raw IQ bypass of a disabled core always carries RX1.
- **`GET /api/status`** adds `rf_port` and `rf_port_select`.

### Two-board pair test (`tools/board_test.py`)

```bash
python3 tools/board_test.py <tx-board> loopback --dummy-loads --rf-port 2 --rx-host <rx-board>
```

- **What it does:** keys the TX board on TX2 and receives on the RX board's RX2.
- **Restoring the RX board:** afterwards it puts the RX board's previous port, frequency, bandwidth and FEC back.
- **Port refusal:** it refuses to run `--rf-port 2` on a board whose bitstream lacks the channel select.

---

## 10. FPGA v6 / v7 Hardware FEC, Pilot Smoothing & Full-Rate TX Registers (`v1.7+` / FPGA v7)

FPGA v6 moved both **RX FEC** and **TX FEC** into the XC7Z020 PL while preserving 100% backwards compatibility with v4/v5 bitstreams. **FPGA v7** (`firmware/system_top_v7.bin` + `firmware/fpga_util.json`) adds in-line RX scattered-pilot smoothing (`CTRL[10:9]`) and 1× full-rate 3–8 MHz TX (`CAP_VER[5]`).

### RX Core (`0x43C30000`)
- **`CAP_VER` (`0x20`)**: `0x00060007` (bit 2 = HW RX FEC present).
- **`CTRL` (`0x00`)**: `CTRL[6]=hw_fec_en` (188-byte MPEG-TS DMA pass-through), `CTRL[7]=fec_rate_23` (`0=1/2`, `1=2/3`), `CTRL[8]=fec_auto` (autonomous rate + puncture-phase search), `CTRL[10:9]=pilot_smooth` (`00=off`, `01=3-tap`, `10=5-tap`, `11=7-tap`; FPGA v7, detected by readback).
- **`STATUS` (`0x08`)**: `STATUS[16]=ts_locked`, `STATUS[17]=active_fec_23`, `STATUS[19:18]=active_punc_phase`.
- **Telemetry Counters**: `0x24 TS_OK_PKTS`, `0x28 TS_BAD_PKTS`, `0x2C TS_RS_FIXES`.
- **`GET /api/status` & `GET /api/metrics`** (proxied at `/rx/api/status`, `/rx/api/metrics`):
  - Reports `"arch": "FPGA-HW-FEC"` and `"hw_fec": true` when FPGA v6/v7 HW RX FEC is active (`-N` forces SW ARM NEON fallback).
  - Supports up to **32 concurrent `/stream.ts` viewers** (`MAX_HTTP_CLIENTS=32`, `MAX_HTTP_WORKERS=48`, TX reverse-proxy cap `64`) via a single 4.1 MB shared broadcast ring with 25 s zombie-socket reaping.

### TX Core (`0x43C40000`)
- **`CAP_VER` (`0x24`)**: `0x0006003F` on FPGA v7 (`0x0006001F` on v6; bit 3 = QAM16/64, bit 4 = HW TX FEC present, bit 5 = 1× full-rate 3–8 MHz TX).
- **`CTRL` (`0x00`)**: `CTRL[13]=hw_fec_en` (raw 188-byte MPEG-TS DMA input -> PRBS -> RS(204,188) -> Forney -> K=7 Conv+Punc -> QPSK/16-QAM/64-QAM Bit & 2K Symbol Interleaver).

### Local 1-Slice WASM Browser Worker Static Assets
Both `:8089` (`dvbt_tx_daemon`) and `:8088` (`dvbt_rx_daemon`) serve the self-hosted single-slice H.264 WebAssembly encoder assets with `Cache-Control: public, max-age=300`:
- `GET /DVB-T/h264_1slice_worker.js` (`application/javascript`)
- `GET /DVB-T/h264_1slice.js` (`application/javascript`)
- `GET /DVB-T/h264_1slice.wasm` (`application/wasm`)

## 11. Board Performance (“Task Manager”) (`:8089` / `:8489`, `sw/dvbt_perf.h`)

The TX daemon samples the board once a second (LibreSDR and Pluto+) and keeps the last 120 samples.
Everything is read from `/proc`, `/sys` and tmpfs (no SD-card or flash writes); the sampler costs well under
1 % of one core. Same authentication as `/api/tx/status` (any logged-in role).

### `GET /api/perf` *(Protected)*
The latest sample, with `"ok":true` and `seq` (sample number) added. `GET /api/perf?history=N` (N ≤ 120)
returns `{"ok":true,"seq":…,"interval_ms":1000,"samples":[…]}`, oldest first. Before the first sample (1 s
after the daemon starts) it returns `{"ok":false,"error":"warming up"}`.

```json
{"ok":true,"seq":42,"t_ms":1795738747752,"interval_ms":1000,
 "cpu":{"total_pct":55.8,"user_pct":48.1,"sys_pct":5.2,"irq_pct":2.5,"iowait_pct":0.0,"cores":[70.6,41.6],
        "ncores":2,"load1":1.64,"load5":1.52,"load15":1.48,"uptime_s":86400},
 "mem":{"total_kb":894524,"available_kb":722252,"used_pct":19.6},
 "net":[{"iface":"eth0","rx_mbps":0.047,"tx_mbps":4.6,"rx_pps":12,"tx_pps":410}],
 "temp_c":49.6,
 "procs":[{"name":"dvbt_rx_daemon","cpu_pct":103.0,"rss_kb":7748,"threads":6,"count":1}, …],
 "rx":{"stale":false,"ts_locked":true,"freq_hz":1255000000,"bw_hz":6500000,"gain_db":56.0,"rssi_db":76.25,
       "rf_port":1,"fec_rate":"1/2","ok_pkts":82228,"bad_pkts":40,"rs_fixes":12,"ts_mbps":4.513,"fec_mbps":4.929,
       "vit_mbps":7.1,"stage2_mbps":40.2,"pipe_used":2,"pipe_max":5,"pipe_cap":64,"pipe_stalls":0,
       "pre_vit_ber":2.1e-03,"snr_est_db":10.6,"proc_cpu_pct":102.5,"rss_kb":7748,
       "cpu":{"total_pct":102,"main_pct":22,"viterbi_pct":64,"ber_pct":3,"stage2_pct":14,"ber_every":8}},
 "tx":{"on_air":false,"armed":true,"freq_mhz":437.75,"muxrate_bps":2010695,"hw_fs_mhz":6.857,"in_mbps":0.0,
       "null_mbps":0.0,"payload_pct":-1,"ingest_backlog_ms":0.0,"ring_drops":0,"catchup_drops":0,"underruns":0,
       "clip_count":0,"fifo_level":0}}
```

| Field | Meaning |
|---|---|
| `t_ms` | board wall clock (ms since 1970) when the sample was taken; `interval_ms` = time since the previous one |
| `cpu.total_pct` | all cores, 0–100 % (busy = not idle and not iowait); `cores[]` per core, 0–100 % each |
| `cpu.user_pct` / `sys_pct` / `irq_pct` / `iowait_pct` | split of the total (irq includes softirq) |
| `mem.used_pct` | `(MemTotal − MemAvailable) / MemTotal` |
| `net[]` | each non-loopback interface: Mbit/s and packets/s since the previous sample |
| `temp_c` | Zynq die temperature (XADC); `null` if not available |
| `procs[]` | DVB-T related processes present (`dvbt_rx_daemon`, `dvbt_tx_daemon`, `ffmpeg_remux`, `dvbt_ssdpd`, `socat`, `maia-httpd`, `iiod`): `cpu_pct` is % of **one** core (a process can exceed 100 % on 2 cores), `rss_kb` resident memory |
| `rx` | `null` on a TX-only board (Pluto+) or if the receiver is not running. Written by `dvbt_rx_daemon` to `/tmp/dvbt_rx_perf.json` (tmpfs) once a second; `stale:true` if that file is older than 3 s. `cpu.*` are the receiver's per-stage shares (% of one core); `pre_vit_ber` / `snr_est_db` are `-1` / `-99` when not locked |
| `tx` | transmitter: `in_mbps` / `null_mbps` are the TS input and null-packet rates, `payload_pct` the useful share of the channel while on air (`-1` when idle), `hw_fs_mhz` the AD9363 sample rate (must be 6.857 for the 2 / 6 MHz modes) |

#### `fpga` (optional) — PL datapath
Present only when at least one value is measured; individual fields are left out when not measurable on that
board / image (no nulls, never a placeholder 0). Example (LibreSDR v1.7 image `56ba74d4` receiving the Pluto+ TX2
at 906 MHz, 6 MHz QPSK 1/2, hardware RX FEC; 2026-11-27):
```json
"fpga":{"dma_tx_mbps":0.0,"dma_tx_busy_pct":0.0,"tx_fifo_pct":0.0,"underflows":0,
        "dma_rx_mbps":4.572,"dma_rx_busy_pct":100.0,"rx_fifo_pct":0.0,"overflows":0,
        "xadc_temp_c":48.7,"vccint_v":0.981,"vccaux_v":1.784,
        "util":{"lut_pct":79.8,"ff_pct":49.0,"bram_pct":62.1,"dsp_pct":87.7},
        "blocks":[{"name":"dvbt_mod","busy_pct":0.0,"fifo_pct":0.0,"errors":0,"lut_pct":2.8,"ff_pct":2.0,"bram_pct":9.3,"dsp_pct":20.0},
                  {"name":"tx_fec","mbps":0.0,"lut_pct":1.8,"ff_pct":0.5,"bram_pct":3.9,"dsp_pct":0.0},
                  {"name":"TX DMA","busy_pct":0.0,"mbps":0.0,"errors":0,"lut_pct":0.8,"ff_pct":0.5,"bram_pct":0.7,"dsp_pct":0.0},
                  {"name":"dvbt_demod","busy_pct":100.0,"lut_pct":21.0,"ff_pct":9.9,"bram_pct":15.0,"dsp_pct":18.6},
                  {"name":"rx_fec","mbps":4.524,"errors":82,"lut_pct":6.5,"ff_pct":2.5,"bram_pct":2.5,"dsp_pct":0.0},
                  {"name":"RX DMA","busy_pct":100.0,"mbps":4.572,"fifo_pct":0.0,"errors":0,"lut_pct":0.8,"ff_pct":0.6,"bram_pct":0.7,"dsp_pct":0.0},
                  {"name":"tx_ifft","lut_pct":5.7,"ff_pct":5.0,"bram_pct":1.8,"dsp_pct":6.8},
                  {"name":"rx_fft","lut_pct":5.9,"ff_pct":5.2,"bram_pct":3.2,"dsp_pct":6.8},
                  {"name":"tx_fir","lut_pct":1.1,"ff_pct":1.2,"bram_pct":0.0,"dsp_pct":9.1},
                  {"name":"xo_corrector","lut_pct":6.8,"ff_pct":3.0,"bram_pct":0.0,"dsp_pct":5.5},
                  {"name":"ad9361_if","lut_pct":14.7,"ff_pct":12.0,"bram_pct":1.4,"dsp_pct":12.7},
                  {"name":"maia_sdr","lut_pct":6.4,"ff_pct":3.3,"bram_pct":20.7,"dsp_pct":8.2}]}
```
| Field | Source and meaning |
|---|---|
| `dma_tx_mbps` | bytes the TX daemon pushed to the TX DMA (PS → PL: OFDM symbol words, or 188-byte TS packets with HW TX FEC; not IQ samples) |
| `dma_tx_busy_pct` | TX core symbol counter / the mode's symbol rate: the share of the interval the modulator was fed (100 % while on air, 0 idle) |
| `tx_fifo_pct` | TX core FIFO level / 512 (STATUS[20:11]), sampled once a second |
| `underflows` | TX core underrun counter, as a running total since the TX daemon started |
| `dma_rx_mbps` | RX core `DMA_WORDS` counter × 32 bit (PL → PS: soft bits, or TS packets with HW RX FEC), LibreSDR only |
| `dma_rx_busy_pct` | RX core `SYM_COUNT` / the expected OFDM symbol rate: the share of the interval the demodulator had a DVB-T signal (0 without one) |
| `rx_fifo_pct` | fill of the RX DMA ring: the IIO buffer's `data_available` / (blocks × block size), i.e. received data the RX daemon has not taken yet (0 while it keeps up; 100 % = the ring is full and the next block overflows). Sent only when the RX daemon can read it |
| `overflows` | ADC DMA overflows: axi_ad9361 `REG_DMA_STATUS` (0x79020088) bit 2, a sticky hardware flag. The RX daemon clears it at start, polls it once a second and clears it again, so this is the running total of 1 s intervals that saw at least one overflow |
| `xadc_temp_c`, `vccint_v`, `vccaux_v` | Zynq XADC (`iio:device*` named `xadc`) |
| `util` | static use of the loaded bitstream from `/boot/dvbt/fpga_util.json` (`scripts/fpga_util_json.py <placed.rpt> <system_top.bin>`); reported only while `/boot/system_top.bin` has the size recorded there |
| `blocks` | one row per PL block (below). Present when any block has a runtime counter or a static share |

`load_pct` is no longer sent: it was only the higher of the two DMA busy values, not a measure of the whole
programmable logic.

**`fpga.blocks[]`** — only `name` is always present; every other field is left out when not measured.

| `name` | runtime fields |
|---|---|
| `dvbt_mod` | DVB-T TX core: `busy_pct` (= `dma_tx_busy_pct`), `fifo_pct` (= `tx_fifo_pct`), `errors` (= `underflows`) |
| `tx_fec` | HW TX FEC inside the TX core (v6 bitstream, LibreSDR): `mbps` (TS into the FEC) |
| `TX DMA` | `busy_pct`, `mbps` (= `dma_tx_mbps`), `errors` (underflows) |
| `dvbt_demod` | DVB-T RX core: `busy_pct` (= `dma_rx_busy_pct`) |
| `rx_fec` | HW RX FEC inside the RX core (v6): `mbps` (decoded TS), `errors` (RS-uncorrectable packets, running total) |
| `RX DMA` | `busy_pct`, `mbps` (= `dma_rx_mbps`), `fifo_pct` (= `rx_fifo_pct`), `errors` (= `overflows`) |
| `tx_ifft`, `rx_fft`, `tx_fir`, `xo_corrector`, `ad9361_if`, `maia_sdr` | static share only |

`lut_pct` / `ff_pct` / `bram_pct` / `dsp_pct` are the block's static share of the device from the bitstream's
hierarchical utilisation (`scripts/fpga_util_hier.tcl` on the routed checkpoint, then `scripts/fpga_util_json.py
... --hier <report>`, stored as `blocks` in `/boot/dvbt/fpga_util.json`). The receive rows need a running RX
daemon whose stats are less than 3 s old.

`rx` comes from `/tmp/dvbt_rx_perf.json`, which the RX daemon now refreshes at least once a second even with no
signal; after 1.5 s without decoded data it reports `ts_locked: false` and zero rates (`/api/status` too).
`rx.hw_fec` says whether the FPGA FEC (v6) or the ARM decoder is running.

### `GET /api/perf/stream` *(Protected)*
Server-Sent Events (`text/event-stream`): first the stored history (default all 120 samples; `?history=N`, `0`
for none), then one event per second. Each event is `id: <seq>`, `event: perf`, `data: <same JSON as a
sample>`. A `: ping` comment is sent if nothing else was sent for 15 s. Up to 6 concurrent streams
(`503` beyond that). Browsers: `new EventSource("/api/perf/stream")`.

## 12. Repeater multiplexer (`:8089`, `sw/dvbt_mux.h`)

Mux mode puts extra DVB services next to the main input (service 1) with full PSI / SI. Design, PID layout,
tables, timing and the WW7T `0xFD` directory format: [docs/mux.md](mux.md).

### `GET /api/mux/config` *(Protected)* / `POST /api/mux/config` *(Admin)*
Flat JSON; the POST merges only the keys it gets, saves `/boot/dvbt/mux.json` and re-keys the TX if mux
mode was switched while on air. Returns the full configuration.
```json
{"enabled":true,"default_service":0,"default_audio":0,"network_name":"TEZUKA",
 "s0_enabled":true,"s0_kind":"main","s0_port":0,"s0_name":"","s0_provider":"TEZUKA","s0_lcn":1,"s0_cap_kbps":0,
 "s0_lang":"eng","s0_label":"RTMP","s0_event":"","s0_event_text":"","s0_service_id":435,"s0_pmt_pid":1600,
 "s1_enabled":true,"s1_kind":"udp","s1_port":5002,"s1_name":"","s1_lcn":2,"s1_cap_kbps":800,"s1_label":"IAX", ...}
```

### `GET /api/mux/status` *(Protected)*
`{"ok":true,"mux":{...}}`: output packet / null / SI / directory counts, default service, and per source:
`running`, `in_pkts`, `out_pkts`, `drop_pkts`, `cap_skips`, `queue_pkts`, `in_cc_errors` (losses before the
board), `clock_locked`, `clock_ppm`, `pcr_inserted`, `clock_resets`, `pcr_delay_avg_ms` / `_max_ms`, and
`es` (`type`, `in_pid`, `out_pid`, `kind`, `out_pkts`).

`/api/tx/status` adds `mux_enabled`.

use crate::cam_ctrl;
use crate::engine::{
    browse_folder, BrowseResult, default_pair_device_name, fx_delete_asset, fx_list_assets,
    fx_cam_diag_once, fx_model_status_json, fx_person_mask, fx_prepare_model, fx_read_asset,
    fx_read_model_asset, fx_save_asset, fx_vision_diag_update, hide_console, is_safe_host,
    normalize_bw_mhz, normalize_fec_rate, normalize_gi_sel, normalize_modulation, normalize_tx_standard, presets_to_json,
    reconcile_devices, resolve_cmd_exe, sanitize_pair_name, sanitize_presets_json, save_config,
    scan_slideshow_dir, scan_slideshow_summary, CamEngine,
};
use std::process::{Command, Stdio};
use crate::json::Json;
use crate::tiny_gunzip;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fs;
use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
#[cfg(unix)]
use std::os::unix::io::AsRawFd;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
#[cfg(unix)]
use std::sync::atomic::AtomicI32;
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

static EMBEDDED_WEBCAM_HTML_GZ: &[u8] = include_bytes!("../assets/webcam.html.gz");
static EMBEDDED_MPEGTS_JS_GZ: &[u8] = include_bytes!("../assets/mpegts.js.gz");
static EMBEDDED_FX_WORKER_JS_GZ: &[u8] = include_bytes!("../assets/fx_worker.js.gz");
static EMBEDDED_HEVC_RX_PLAYER_JS_GZ: &[u8] = include_bytes!("../assets/hevc_rx_player.js.gz");
static EMBEDDED_HEVC_DEC_WORKER_JS_GZ: &[u8] = include_bytes!("../assets/hevc_dec_worker.js.gz");
static EMBEDDED_HEVC_DEC_WASM_GZ: &[u8] = include_bytes!("../assets/hevc_dec.wasm.gz");

fn embedded_stock_bg(id: &str) -> Option<&'static [u8]> {
    match id {
        "stock_repeater" => Some(include_bytes!("../stock_bg/stock_repeater.jpg")),
        "stock_studio" => Some(include_bytes!("../stock_bg/stock_studio.jpg")),
        "stock_shack" => Some(include_bytes!("../stock_bg/stock_shack.jpg")),
        "stock_cabin" => Some(include_bytes!("../stock_bg/stock_cabin.jpg")),
        "stock_winter_forest" => Some(include_bytes!("../stock_bg/stock_winter_forest.jpg")),
        "stock_space" => Some(include_bytes!("../stock_bg/stock_space.jpg")),
        "stock_beach" => Some(include_bytes!("../stock_bg/stock_beach.jpg")),
        _ => None,
    }
}

#[cfg(unix)]
static G_WAKE_WR: AtomicI32 = AtomicI32::new(-1);
#[cfg(windows)]
static G_WAKE_PORT: AtomicU16 = AtomicU16::new(0);
static G_SERVER_PORT: AtomicU16 = AtomicU16::new(8090);
static G_SKIP_EXIT_MUTE: AtomicBool = AtomicBool::new(false);
static G_SKIP_EXIT_SLEEP: AtomicBool = AtomicBool::new(false);

pub fn skip_exit_mute() -> bool {
    G_SKIP_EXIT_MUTE.load(Ordering::Acquire)
}

pub fn skip_exit_sleep() -> bool {
    G_SKIP_EXIT_SLEEP.load(Ordering::Acquire)
}

fn is_safe_token(tok: &str) -> bool {
    !tok.is_empty() && tok.len() <= 256 && tok.bytes().all(|b| b >= 0x21 && b <= 0x7E)
}

fn is_local_host_hdr(host: &str, port: u16) -> bool {
    let h = host.trim().to_ascii_lowercase();
    h == format!("127.0.0.1:{}", port)
        || h == format!("localhost:{}", port)
        || h == "127.0.0.1"
        || h == "localhost"
}

fn is_local_origin_hdr(origin: &str, port: u16) -> bool {
    let o = origin.trim().to_ascii_lowercase();
    o == format!("http://127.0.0.1:{}", port) || o == format!("http://localhost:{}", port)
}

#[cfg(unix)]
#[repr(C)]
struct PollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

#[cfg(target_os = "macos")]
type NfdsT = u32;
#[cfg(all(unix, not(target_os = "macos")))]
type NfdsT = u64;

#[cfg(unix)]
extern "C" {
    fn poll(fds: *mut PollFd, nfds: NfdsT, timeout: i32) -> i32;
    fn pipe(fds: *mut i32) -> i32;
    fn fcntl(fd: i32, cmd: i32, ...) -> i32;
    fn read(fd: i32, buf: *mut std::ffi::c_void, count: usize) -> isize;
    fn write(fd: i32, buf: *const std::ffi::c_void, count: usize) -> isize;
    fn close(fd: i32) -> i32;
}

pub fn wake_http_server() {
    #[cfg(unix)]
    {
        let fd = G_WAKE_WR.load(Ordering::Relaxed);
        if fd >= 0 {
            let b = 1u8;
            unsafe {
                let _ = write(fd, (&b as *const u8) as *const std::ffi::c_void, 1);
            }
        }
    }
    #[cfg(windows)]
    {
        let port = G_WAKE_PORT.load(Ordering::Relaxed);
        if port != 0 {
            let _ = TcpStream::connect_timeout(
                &SocketAddr::from(([127, 0, 0, 1], port)),
                Duration::from_millis(200),
            );
        }
    }
}

pub struct HttpResp {
    pub status: i32,
    pub body: String,
    pub err: String,
}

fn find_header_end(b: &[u8]) -> Option<usize> {
    b.windows(4).position(|w| w == b"\r\n\r\n")
}

pub fn sdr_http_request(
    host: &str,
    port: u16,
    path: &str,
    method: &str,
    json_body: &str,
    timeout_ms: u64,
    token: &str,
) -> HttpResp {
    if host.is_empty() || !is_safe_host(host) {
        return HttpResp { status: 0, body: String::new(), err: "Invalid host".to_string() };
    }
    let addr = match format!("{}:{}", host, port).to_socket_addrs().ok().and_then(|mut i| i.next()) {
        Some(a) => a,
        None => return HttpResp { status: 0, body: String::new(), err: "Resolve failed".to_string() },
    };
    let mut stream = match TcpStream::connect_timeout(&addr, Duration::from_millis(timeout_ms)) {
        Ok(s) => s,
        Err(e) => return HttpResp { status: 0, body: String::new(), err: e.to_string() },
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(timeout_ms)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(timeout_ms)));
    let _ = stream.set_nodelay(true);

    let mut req = String::with_capacity(192 + host.len() + path.len() + token.len() + json_body.len());
    req.push_str(method);
    req.push(' ');
    req.push_str(path);
    req.push_str(" HTTP/1.1\r\nHost: ");
    req.push_str(host);
    req.push(':');
    req.push_str(&port.to_string());
    req.push_str("\r\nConnection: close\r\n");
    if is_safe_token(token) {
        req.push_str("Authorization: Bearer ");
        req.push_str(token);
        req.push_str("\r\nCookie: dvbt_auth=");
        req.push_str(token);
        req.push_str("\r\n");
    }
    if !json_body.is_empty() {
        req.push_str("Content-Type: application/json\r\nContent-Length: ");
        req.push_str(&json_body.len().to_string());
        req.push_str("\r\n");
    }
    req.push_str("\r\n");
    req.push_str(json_body);

    if stream.write_all(req.as_bytes()).is_err() {
        return HttpResp { status: 0, body: String::new(), err: "Send failed".to_string() };
    }
    let mut raw = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    loop {
        match stream.read(&mut tmp) {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                raw.extend_from_slice(&tmp[..n]);
                if raw.len() > 1048576 { break; }
            }
        }
    }
    let hend = match find_header_end(&raw) {
        Some(i) => i,
        None => return HttpResp { status: 0, body: String::new(), err: "Empty HTTP response".to_string() },
    };
    let head = String::from_utf8_lossy(&raw[..hend]);
    let status = head
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse::<i32>().ok())
        .unwrap_or(0);
    let body = String::from_utf8_lossy(&raw[hend + 4..]).to_string();
    HttpResp { status, body, err: String::new() }
}

pub fn discover_sdrs_ssdp(timeout_ms: u64) -> Json {
    let mut arr = Json::array();
    let sock = match UdpSocket::bind("0.0.0.0:0") {
        Ok(s) => s,
        Err(_) => return arr,
    };
    let msearch = "M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\nMAN: \"ssdp:discover\"\r\nMX: 1\r\nST: urn:schemas-tezuka-dvbt:device:Transceiver:1\r\n\r\n";
    let _ = sock.send_to(msearch.as_bytes(), "239.255.255.250:1900");

    let mut seen = BTreeSet::new();
    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    let mut buf = [0u8; 2048];
    while Instant::now() < deadline {
        let rem = deadline.saturating_duration_since(Instant::now());
        if rem.is_zero() { break; }
        let _ = sock.set_read_timeout(Some(rem));
        let (n, from) = match sock.recv_from(&mut buf) {
            Ok(v) => v,
            Err(_) => break,
        };
        let lo = String::from_utf8_lossy(&buf[..n]).to_ascii_lowercase();
        if !lo.contains("tezuka") && !lo.contains("dvbt") { continue; }
        let ip = from.ip().to_string();
        if !seen.insert(ip.clone()) { continue; }
        let mut d = Json::object();
        d.set("ip", ip.as_str());
        d.set("name", "LibreSDR DVB-T");
        d.set("callsign", "");
        let info = sdr_http_request(&ip, 8087, "/device.json", "GET", "", 800, "");
        if info.status == 200 {
            if let Some(dj) = Json::parse(&info.body) {
                let cs = dj.get("callsign").as_str("");
                if !cs.is_empty() { d.set("callsign", cs); }
                let fnm = dj.get("friendly_name").as_str("");
                if !fnm.is_empty() { d.set("name", fnm); }
            }
        }
        arr.push(d);
    }
    arr
}

fn send_http_bytes_extra(s: &mut TcpStream, code: i32, ctype: &str, data: &[u8], extra_hdr: &str) {
    let reason = match code {
        200 => "OK",
        204 => "No Content",
        400 => "Bad Request",
        401 => "Unauthorized",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        409 => "Conflict",
        429 => "Too Many Requests",
        502 => "Bad Gateway",
        503 => "Service Unavailable",
        _ => "Error",
    };
    let cc = if extra_hdr.to_ascii_lowercase().contains("cache-control:") {
        ""
    } else {
        "Cache-Control: no-store\r\n"
    };
    let hdr = format!(
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nX-Content-Type-Options: nosniff\r\nX-Frame-Options: SAMEORIGIN\r\nReferrer-Policy: no-referrer\r\n{}{}Connection: close\r\n\r\n",
        code, reason, ctype, data.len(), extra_hdr, cc
    );
    let _ = s.write_all(hdr.as_bytes());
    if !data.is_empty() {
        let _ = s.write_all(data);
    }
}

fn send_http_bytes(s: &mut TcpStream, code: i32, ctype: &str, data: &[u8]) {
    send_http_bytes_extra(s, code, ctype, data, "");
}

fn send_http_json(s: &mut TcpStream, j: &Json, code: i32) {
    let b = j.dump();
    send_http_bytes(s, code, "application/json", b.as_bytes());
}

fn parse_query_u32(query: &str, key: &str) -> Option<u32> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key {
                return v.parse::<u32>().ok();
            }
        }
    }
    None
}

fn url_decode_simple(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' && i + 2 < b.len() {
            let h1 = (b[i + 1] as char).to_digit(16);
            let h2 = (b[i + 2] as char).to_digit(16);
            if let (Some(a), Some(c)) = (h1, h2) {
                out.push(((a << 4) | c) as u8);
                i += 3;
                continue;
            }
        } else if b[i] == b'+' {
            out.push(b' ');
            i += 1;
            continue;
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).to_string()
}

fn parse_query_str(query: &str, key: &str) -> Option<String> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key {
                return Some(url_decode_simple(v));
            }
        }
    }
    None
}

fn recv_http_request(s: &mut TcpStream) -> Option<(String, String, String, BTreeMap<String, String>, Vec<u8>)> {
    let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
    let mut buf = Vec::with_capacity(2048);
    let mut tmp = [0u8; 4096];
    let hend = loop {
        if let Some(i) = find_header_end(&buf) {
            break i;
        }
        if buf.len() >= 65536 {
            return None;
        }
        let n = s.read(&mut tmp).ok()?;
        if n == 0 { return None; }
        buf.extend_from_slice(&tmp[..n]);
    };
    let head = String::from_utf8_lossy(&buf[..hend]).to_string();
    let mut body = buf[hend + 4..].to_vec();

    let mut lines = head.split("\r\n");
    let req_line = lines.next()?;
    let mut parts = req_line.split_whitespace();
    let method = parts.next()?.to_string();
    let raw_path = parts.next()?;
    let (path_s, query_s) = match raw_path.split_once('?') {
        Some((p, q)) => (p, q),
        None => (raw_path, ""),
    };
    let path = path_s.to_string();
    let query = query_s.to_string();

    let mut headers = BTreeMap::new();
    let mut content_len: usize = 0;
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            let kl = k.trim().to_ascii_lowercase();
            let vt = v.trim().to_string();
            if kl == "content-length" {
                content_len = vt.parse::<usize>().unwrap_or(0);
            }
            headers.insert(kl, vt);
        }
    }
    let max_body = if path == "/api/fx/upload" { 16 * 1024 * 1024 } else { 4 * 1024 * 1024 };
    if content_len > max_body {
        return None;
    }
    while body.len() < content_len {
        let want = (content_len - body.len()).min(tmp.len());
        let n = match s.read(&mut tmp[..want]) {
            Ok(0) | Err(_) => return None,
            Ok(n) => n,
        };
        body.extend_from_slice(&tmp[..n]);
    }
    body.truncate(content_len);
    Some((method, path, query, headers, body))
}

fn handle_screen_keepalive(
    mut client: TcpStream,
    engine: Arc<CamEngine>,
    web_dir: String,
    stop_flag: &'static AtomicBool,
) {
    let ok_ka = b"HTTP/1.1 204 No Content\r\nContent-Length: 0\r\nCache-Control: no-store\r\nConnection: keep-alive\r\n\r\n";
    while !stop_flag.load(Ordering::Relaxed) {
        let (method, path, query, hdrs, body) = match recv_http_request(&mut client) {
            Some(v) => v,
            None => break,
        };
        if method == "POST" && path == "/api/screen/frame" {
            engine.push_screen_jpeg(body);
            if client.write_all(ok_ka).is_err() {
                break;
            }
        } else {
            // Browser reused the keep-alive TCP socket for another API route (e.g. /api/slideshow/scan):
            // dispatch it cleanly instead of returning 400!
            handle_parsed_request(client, method, path, query, hdrs, body, &engine, &web_dir, stop_flag);
            break;
        }
    }
}

fn proxy_rx_http_stream(
    client: &mut TcpStream,
    sdr_ip: &str,
    sdr_tok: &str,
    up_path: &str,
    content_type: &str,
    stop_flag: &AtomicBool,
) {
    if sdr_ip.is_empty() || !is_safe_host(sdr_ip) {
        send_http_bytes(client, 400, "text/plain", b"No SDR IP configured");
        return;
    }
    let addr = match format!("{}:8088", sdr_ip).to_socket_addrs().ok().and_then(|mut i| i.next()) {
        Some(a) => a,
        None => {
            send_http_bytes(client, 502, "text/plain", b"Cannot connect to SDR RX :8088");
            return;
        }
    };
    let mut up = match TcpStream::connect_timeout(&addr, Duration::from_secs(5)) {
        Ok(s) => s,
        Err(_) => {
            send_http_bytes(client, 502, "text/plain", b"Cannot connect to SDR RX :8088");
            return;
        }
    };
    let _ = up.set_nodelay(true);
    let _ = client.set_nodelay(true);
    let mut req = format!("GET {} HTTP/1.1\r\nHost: {}:8088\r\nConnection: close\r\n", up_path, sdr_ip);
    if is_safe_token(sdr_tok) {
        req.push_str(&format!("Authorization: Bearer {}\r\nCookie: dvbt_auth={}\r\n", sdr_tok, sdr_tok));
    }
    req.push_str("\r\n");
    if up.write_all(req.as_bytes()).is_err() { return; }

    let _ = up.set_read_timeout(Some(Duration::from_secs(5)));
    let mut hbuf = Vec::new();
    let mut tmp = [0u8; 4096];
    let hend = loop {
        if let Some(i) = find_header_end(&hbuf) { break i; }
        if hbuf.len() >= 16384 { return; }
        match up.read(&mut tmp) {
            Ok(0) | Err(_) => return,
            Ok(n) => hbuf.extend_from_slice(&tmp[..n]),
        }
    };
    let head = String::from_utf8_lossy(&hbuf[..hend]);
    let status = head.lines().next().and_then(|l| l.split_whitespace().nth(1)).and_then(|v| v.parse::<i32>().ok()).unwrap_or(502);
    let leftover = &hbuf[hend + 4..];
    if status != 200 {
        send_http_bytes(client, status, "text/plain", leftover);
        return;
    }

    let hdr = format!("HTTP/1.1 200 OK\r\nContent-Type: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n", content_type);
    if client.write_all(hdr.as_bytes()).is_err() { return; }
    if !leftover.is_empty() && client.write_all(leftover).is_err() { return; }

    let _ = up.set_read_timeout(Some(Duration::from_millis(500)));
    let _ = client.set_write_timeout(Some(Duration::from_secs(5)));
    let _ = client.set_nonblocking(true);
    let mut chunk = [0u8; 188 * 64];
    let mut probe = [0u8; 16];
    while !stop_flag.load(Ordering::Relaxed) {
        match up.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => {
                let _ = client.set_nonblocking(false);
                if client.write_all(&chunk[..n]).is_err() { break; }
                let _ = client.set_nonblocking(true);
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock || e.kind() == ErrorKind::TimedOut => {
                match client.read(&mut probe) {
                    Ok(0) => break,
                    Err(e2) if e2.kind() != ErrorKind::WouldBlock => break,
                    _ => continue,
                }
            }
            Err(_) => break,
        }
    }
}

// Local low-latency HEVC (H.265) -> H.264 MPEG-TS transcode proxy for browsers without native hvc1 MSE support
fn proxy_rx_transcode_h264(client: &mut TcpStream, sdr_ip: &str, sdr_tok: &str, use_nvenc: bool, stop_flag: &'static AtomicBool) {
    if sdr_ip.is_empty() || !is_safe_host(sdr_ip) {
        send_http_bytes(client, 400, "text/plain", b"No SDR IP configured");
        return;
    }
    let exe = resolve_cmd_exe("ffmpeg");
    let mut cmd = Command::new(&exe);
    hide_console(&mut cmd);
    cmd.args([
        "-hide_banner", "-loglevel", "error",
        "-fflags", "+nobuffer+genpts", "-flags", "low_delay",
        "-rw_timeout", "5000000",
    ]);
    if is_safe_token(sdr_tok) {
        cmd.args(["-headers", &format!("Authorization: Bearer {}\r\nCookie: dvbt_auth={}\r\n", sdr_tok, sdr_tok)]);
    }
    cmd.args([
        "-analyzeduration", "250000", "-probesize", "131072",
        "-f", "mpegts", "-i", &format!("http://{}:8088/stream.ts", sdr_ip),
        "-map", "0:v:0", "-map", "0:a?",
    ]);
    if use_nvenc {
        cmd.args([
            "-c:v", "h264_nvenc", "-preset", "p1", "-tune", "ll", "-rc", "cbr",
            "-zerolatency", "1", "-bf", "0", "-g", "30", "-b:v", "3000k",
            "-pix_fmt", "yuv420p",
        ]);
    } else {
        // Cap x264 threads to 1.0x physical cores (max 8) with sliced-threads=1 + lookahead-threads=1
        // so high-core CPUs never thrash context switches or starve worker threads.
        let topo = crate::simd_ops::detect_cpu_topology();
        let x264_t = topo.physical_cores.clamp(2, 8).to_string();
        let x264_params = format!(
            "sliced-threads=1:threads={}:lookahead-threads=1:bframes=0:rc-lookahead=0:sync-lookahead=0:repeat-headers=1:aud=1:keyint=30:min-keyint=30:scenecut=0",
            x264_t
        );
        cmd.args([
            "-vf", "scale=min(1280\\,iw):-2:flags=fast_bilinear",
            "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency", "-threads", &x264_t,
            "-x264-params", &x264_params,
            "-pix_fmt", "yuv420p", "-g", "30", "-b:v", "2200k",
        ]);
    }
    cmd.args([
        "-c:a", "copy",
        "-flush_packets", "1", "-muxdelay", "0", "-muxpreload", "0", "-max_interleave_delta", "50000",
        "-f", "mpegts", "-mpegts_flags", "+resend_headers", "pipe:1",
    ]);
    let mut child = match cmd.stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::null()).spawn() {
        Ok(c) => c,
        Err(_) => {
            send_http_bytes(client, 502, "text/plain", b"Failed to start local HEVC->H.264 ffmpeg transcoder");
            return;
        }
    };
    let mut out = match child.stdout.take() {
        Some(o) => o,
        None => { let _ = child.kill(); let _ = child.wait(); return; }
    };
    let _ = client.set_nodelay(true);
    let _ = client.set_write_timeout(Some(Duration::from_secs(5)));

    // Watchdog thread kills ffmpeg promptly if browser disconnects or app shuts down while out.read() is blocked
    let child_arc = Arc::new(Mutex::new(child));
    let done = Arc::new(AtomicBool::new(false));
    #[cfg(unix)]
    let client_fd = client.as_raw_fd();
    let wd_child = Arc::clone(&child_arc);
    let wd_done = Arc::clone(&done);
    let wd = thread::spawn(move || {
        while !wd_done.load(Ordering::Relaxed) {
            if stop_flag.load(Ordering::Relaxed) {
                if let Ok(mut ch) = wd_child.lock() { let _ = ch.kill(); }
                break;
            }
            #[cfg(unix)]
            {
                let mut pfd = PollFd { fd: client_fd, events: 0x0019 /* POLLIN|POLLERR|POLLHUP */, revents: 0 };
                let r = unsafe { poll(&mut pfd as *mut PollFd, 1, 150) };
                if r > 0 && (pfd.revents & 0x0019) != 0 {
                    if let Ok(mut ch) = wd_child.lock() { let _ = ch.kill(); }
                    break;
                }
            }
            #[cfg(windows)]
            {
                thread::sleep(Duration::from_millis(150));
            }
        }
    });

    let mut buf = [0u8; 188 * 32];
    let mut sent_hdr = false;
    while !stop_flag.load(Ordering::Relaxed) {
        match out.read(&mut buf) {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                if !sent_hdr {
                    let hdr = b"HTTP/1.1 200 OK\r\nContent-Type: video/mp2t\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
                    if client.write_all(hdr).is_err() { break; }
                    sent_hdr = true;
                }
                if client.write_all(&buf[..n]).is_err() { break; }
            }
        }
    }
    if !sent_hdr {
        send_http_bytes(client, 502, "text/plain", b"Upstream HEVC stream unavailable");
    }
    done.store(true, Ordering::Relaxed);
    if let Ok(mut ch) = child_arc.lock() {
        let _ = ch.kill();
        let _ = ch.wait();
    }
    let _ = wd.join();
}

fn stream_mjpeg_mode(mut client: TcpStream, engine: Arc<CamEngine>, stop_flag: &'static AtomicBool, fx_cam: bool) {
    let _ = client.set_write_timeout(Some(Duration::from_secs(5)));
    let hdr = b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
    #[cfg(unix)]
    let fd = client.as_raw_fd();
    if client.write_all(hdr).is_ok() {
        let mut last_seq = 0u64;
        let mut logged_diag = false;
        let mut pkt = Vec::with_capacity(131072);
        while !stop_flag.load(Ordering::Relaxed) {
            let next = if fx_cam {
                engine.get_latest_fx_cam_jpeg(last_seq, 1000)
            } else {
                engine.get_latest_jpeg(last_seq, 1000)
            };
            if let Some((jpg, seq)) = next {
                if seq != last_seq {
                    last_seq = seq;
                    if fx_cam && !logged_diag {
                        if let Some(diag) = fx_cam_diag_once() {
                            engine.log_event("FXCAM", &diag);
                            logged_diag = true;
                        }
                    }
                    pkt.clear();
                    use std::io::Write as _;
                    let _ = write!(&mut pkt, "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n", jpg.len());
                    pkt.extend_from_slice(&jpg);
                    pkt.extend_from_slice(b"\r\n");
                    if client.write_all(&pkt).is_err() { break; }
                    continue;
                }
            }
            // No new frame arrived within 1s — check if browser closed the preview socket
            #[cfg(unix)]
            {
                let mut pfd = PollFd { fd, events: 0x0019 /* POLLIN|POLLERR|POLLHUP */, revents: 0 };
                if unsafe { poll(&mut pfd as *mut PollFd, 1, 0) } > 0 {
                    if (pfd.revents & 0x0018) != 0 { break; }
                    let mut probe = [0u8; 8];
                    let _ = client.set_nonblocking(true);
                    let closed = match client.read(&mut probe) {
                        Ok(0) => true,
                        Err(e) if e.kind() != ErrorKind::WouldBlock => true,
                        _ => false,
                    };
                    let _ = client.set_nonblocking(false);
                    if closed { break; }
                }
            }
            #[cfg(windows)]
            {
                let mut probe = [0u8; 8];
                let _ = client.set_nonblocking(true);
                let closed = match client.read(&mut probe) {
                    Ok(0) => true,
                    Err(e) if e.kind() != ErrorKind::WouldBlock => true,
                    _ => false,
                };
                let _ = client.set_nonblocking(false);
                if closed { break; }
            }
        }
    }
}

fn handle_client(mut client: TcpStream, engine: &Arc<CamEngine>, web_dir: &str, stop_flag: &'static AtomicBool) {
    let _ = client.set_nodelay(true);
    let (method, path, query, headers, body) = match recv_http_request(&mut client) {
        Some(v) => v,
        None => return,
    };
    handle_parsed_request(client, method, path, query, headers, body, engine, web_dir, stop_flag);
}

fn handle_parsed_request(
    mut client: TcpStream,
    method: String,
    path: String,
    query: String,
    headers: BTreeMap<String, String>,
    body: Vec<u8>,
    engine: &Arc<CamEngine>,
    web_dir: &str,
    stop_flag: &'static AtomicBool,
) {

    let srv_port = G_SERVER_PORT.load(Ordering::Relaxed);
    // Block DNS rebinding and cross-site CSRF from external websites visited in the user's browser.
    if let Some(host) = headers.get("host") {
        if !is_local_host_hdr(host, srv_port) {
            send_http_bytes(&mut client, 403, "text/plain", b"Forbidden: invalid Host");
            return;
        }
    }
    if let Some(sfs) = headers.get("sec-fetch-site") {
        let sf = sfs.trim().to_ascii_lowercase();
        if sf != "same-origin" && sf != "none" {
            send_http_bytes(&mut client, 403, "text/plain", b"Forbidden: cross-site request");
            return;
        }
    }
    if let Some(origin) = headers.get("origin") {
        if !is_local_origin_hdr(origin, srv_port) {
            send_http_bytes(&mut client, 403, "text/plain", b"Forbidden: invalid Origin");
            return;
        }
    }
    if method == "POST" && path != "/api/screen/frame" && path != "/api/testcard/frame" {
        let ct_ok = headers
            .get("content-type")
            .map(|v| v.to_ascii_lowercase().contains("application/json"))
            .unwrap_or(false);
        let hdr_ok = headers.get("x-dvbt-app").map(|v| v.trim() == "1").unwrap_or(false);
        let beacon_stop_ok = path == "/api/stop"
            && headers.get("sec-fetch-site").map(|v| v.trim().eq_ignore_ascii_case("same-origin")).unwrap_or(false);
        if !ct_ok && !hdr_ok && !beacon_stop_ok && !body.is_empty() {
            send_http_bytes(&mut client, 403, "text/plain", b"Forbidden: application/json required");
            return;
        }
    }

    let accepts_gzip = headers
        .get("accept-encoding")
        .map(|v| v.to_ascii_lowercase().contains("gzip"))
        .unwrap_or(false);

    let load_asset = |c: &mut TcpStream, fname: &str, emb_gz: &[u8], ctype: &str| {
        if !web_dir.is_empty() {
            if let Ok(disk) = fs::read(Path::new(web_dir).join(fname)) {
                send_http_bytes(c, 200, ctype, &disk);
                return;
            }
        }
        if accepts_gzip {
            send_http_bytes_extra(c, 200, ctype, emb_gz, "Content-Encoding: gzip\r\nVary: Accept-Encoding\r\n");
        } else if let Some(plain) = tiny_gunzip::gunzip(emb_gz) {
            send_http_bytes(c, 200, ctype, &plain);
        } else {
            send_http_bytes(c, 500, "text/plain", b"Asset decompression failed");
        }
    };

    if method == "GET" {
        match path.as_str() {
            "/" | "/index.html" | "/webcam.html" => load_asset(&mut client, "webcam.html", EMBEDDED_WEBCAM_HTML_GZ, "text/html; charset=utf-8"),
            "/mpegts.js" => load_asset(&mut client, "mpegts.js", EMBEDDED_MPEGTS_JS_GZ, "application/javascript; charset=utf-8"),
            "/hevc_rx_player.js" => load_asset(&mut client, "hevc_rx_player.js", EMBEDDED_HEVC_RX_PLAYER_JS_GZ, "application/javascript; charset=utf-8"),
            "/hevc_dec_worker.js" => load_asset(&mut client, "hevc_dec_worker.js", EMBEDDED_HEVC_DEC_WORKER_JS_GZ, "application/javascript; charset=utf-8"),
            "/hevc_dec.wasm" => load_asset(&mut client, "hevc_dec.wasm", EMBEDDED_HEVC_DEC_WASM_GZ, "application/wasm"),
            "/api/status" => {
                send_http_json(&mut client, &engine.status_json(), 200);
            }
            "/api/devices" => {
                let mut out = Json::object();
                out.set("ok", true);
                out.set("devices", engine.refresh_devices().to_json());
                send_http_json(&mut client, &out, 200);
            }
            "/api/presets" => {
                let (ip, tok, local_presets) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone(), s.cfg.tx_presets.clone())
                };
                let mut final_presets = local_presets.clone();
                let mut final_rx = Json::array();
                let mut synced_sdr = false;
                if !ip.is_empty() && is_safe_host(&ip) {
                    let r = sdr_http_request(&ip, 8089, "/api/presets", "GET", "", 1500, &tok);
                    if r.status == 200 {
                        if let Some(j) = Json::parse(&r.body) {
                            if matches!(j.get("rx"), Json::Arr(_)) {
                                final_rx = j.get("rx").clone();
                            }
                            let sdr_tx = sanitize_presets_json(j.get("tx"));
                            if !sdr_tx.is_empty() {
                                final_presets = sdr_tx;
                                let mut s = engine.state.lock().unwrap();
                                s.cfg.tx_presets = final_presets.clone();
                                save_config(&s.cfg);
                                synced_sdr = true;
                            } else if !local_presets.is_empty() {
                                let mut push = Json::object();
                                push.set("tx", presets_to_json(&local_presets));
                                let pr = sdr_http_request(&ip, 8089, "/api/presets", "POST", &push.dump(), 1500, &tok);
                                synced_sdr = pr.status == 200;
                            } else {
                                synced_sdr = true;
                            }
                        }
                    }
                }
                let mut out = Json::object();
                out.set("ok", true);
                out.set("rx", final_rx);
                out.set("tx", presets_to_json(&final_presets));
                out.set("synced_sdr", synced_sdr);
                send_http_json(&mut client, &out, 200);
            }
            "/api/sdr/discover" => {
                let mut out = Json::object();
                out.set("ok", true);
                out.set("devices", discover_sdrs_ssdp(1200));
                send_http_json(&mut client, &out, 200);
            }
            "/api/camctrl/state" => {
                let (vdev, vc) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.video_dev.clone(), s.cfg.visca.clone())
                };
                send_http_json(&mut client, &cam_ctrl::get_camera_state(&vdev, &vc), 200);
            }
            "/api/fx/assets" => {
                send_http_json(&mut client, &fx_list_assets(), 200);
            }
            p if p.starts_with("/api/fx/stock/") => {
                let raw = &p["/api/fx/stock/".len()..];
                let id = raw.strip_suffix(".jpg").unwrap_or(raw);
                if let Some(bytes) = embedded_stock_bg(id) {
                    send_http_bytes_extra(
                        &mut client,
                        200,
                        "image/jpeg",
                        bytes,
                        "Cache-Control: public, max-age=86400\r\n",
                    );
                } else {
                    send_http_bytes(&mut client, 404, "text/plain", b"Not Found");
                }
            }
            p if p.starts_with("/api/fx/asset/") => {
                let rest = &p["/api/fx/asset/".len()..];
                if let Some((kind, fname)) = rest.split_once('/') {
                    let dec = url_decode_simple(fname);
                    if let Some((data, mime)) = fx_read_asset(kind, &dec) {
                        send_http_bytes(&mut client, 200, mime, &data);
                    } else {
                        send_http_bytes(&mut client, 404, "text/plain", b"Not Found");
                    }
                } else {
                    send_http_bytes(&mut client, 404, "text/plain", b"Not Found");
                }
            }
            "/favicon.ico" => {
                send_http_bytes(&mut client, 204, "image/x-icon", b"");
            }
            "/preview.mjpg" => {
                // Detach long-lived stream so API worker returns to pool immediately
                let eng = Arc::clone(engine);
                thread::spawn(move || stream_mjpeg_mode(client, eng, stop_flag, false));
                return;
            }
            "/api/fx/cam.mjpg" => {
                let eng = Arc::clone(engine);
                thread::spawn(move || stream_mjpeg_mode(client, eng, stop_flag, true));
                return;
            }
            "/api/fx/worker.js" => {
                send_http_bytes_extra(
                    &mut client,
                    200,
                    "application/javascript; charset=utf-8",
                    EMBEDDED_FX_WORKER_JS_GZ,
                    "Content-Encoding: gzip\r\nCache-Control: no-cache\r\n",
                );
            }
            "/api/fx/model_status" => {
                let st = fx_model_status_json();
                send_http_json(&mut client, &st, 200);
            }
            p if p.starts_with("/api/fx/mp/") => {
                let fname = &p["/api/fx/mp/".len()..];
                match fx_read_model_asset(fname) {
                    Ok((data, mime, is_gz)) => {
                        let extra = if is_gz {
                            "Content-Encoding: gzip\r\nCache-Control: public, max-age=86400\r\n"
                        } else {
                            "Cache-Control: public, max-age=86400\r\n"
                        };
                        send_http_bytes_extra(&mut client, 200, mime, data.as_slice(), extra);
                    }
                    Err(err) => {
                        engine.log_event("FX", &format!("model asset failed ({}): {}", fname, err));
                        send_http_bytes(&mut client, 502, "text/plain", err.as_bytes());
                    }
                }
            }
            "/api/sdr/pair_status" => {
                let (ip, tok, auth_mode, pair_name) = {
                    let s = engine.state.lock().unwrap();
                    (
                        s.cfg.sdr_ip.clone(),
                        s.cfg.sdr_token.clone(),
                        s.cfg.sdr_auth_mode.clone(),
                        s.cfg.sdr_pair_name.clone(),
                    )
                };
                let mut out = Json::object();
                out.set("ok", false);
                out.set("pair_supported", false);
                out.set("pairing", false);
                out.set("paired", false);
                out.set("code_required", true);
                out.set("auth_mode", auth_mode.as_str());
                out.set("pair_name", pair_name.as_str());
                if !ip.is_empty() && is_safe_host(&ip) {
                    out.set("pair_page_url", format!("http://{}:8089/pair", ip));
                    let pr = sdr_http_request(&ip, 8089, "/api/pair/status", "GET", "", 1500, &tok);
                    if pr.status == 200 {
                        if let Some(jr) = Json::parse(&pr.body) {
                            let pairing = jr.get("pairing").as_bool(false);
                            out.set("ok", true);
                            out.set("pair_supported", pairing);
                            out.set("pairing", pairing);
                            out.set("paired", jr.get("paired").as_bool(false));
                            out.set("code_required", jr.get("code_required").as_bool(true));
                            out.set("device_name", jr.get("device_name").as_str(""));
                            out.set("device_id", jr.get("device_id").as_str(""));
                            out.set("devices", jr.get("devices").as_int(0));
                            out.set("max_devices", jr.get("max_devices").as_int(16));
                        }
                    } else if pr.status > 0 {
                        out.set("ok", true);
                        out.set("pair_supported", false);
                    }
                }
                send_http_json(&mut client, &out, 200);
            }
            "/api/photos/albums" => {
                let res = engine.list_photo_albums();
                send_http_json(&mut client, &res, 200);
            }
            "/api/screen/sources" => {
                let res = engine.list_screen_sources();
                send_http_json(&mut client, &res, 200);
            }
            "/proxy/sdr/perf" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "No SDR IP configured");
                    send_http_json(&mut client, &e, 400);
                    return;
                }
                let hist = parse_query_u32(&query, "history").map(|n| n.min(120)).unwrap_or(0);
                let up_path = if hist > 0 {
                    format!("/api/perf?history={}", hist)
                } else {
                    "/api/perf".to_string()
                };
                let r = sdr_http_request(&ip, 8089, &up_path, "GET", "", 2500, &tok);
                if r.status == 200 {
                    send_http_bytes(&mut client, 200, "application/json", r.body.as_bytes());
                } else if r.status == 401 {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("auth_required", true);
                    e.set("error", "Authentication required");
                    send_http_json(&mut client, &e, 401);
                } else {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", if r.err.is_empty() { format!("HTTP {}", r.status) } else { r.err });
                    send_http_json(&mut client, &e, if r.status > 0 { r.status } else { 502 });
                }
            }
            "/proxy/sdr/status" => {
                let (ip, mut tok, user, pass, auth_mode, pair_name, failed_key) = {
                    let s = engine.state.lock().unwrap();
                    (
                        s.cfg.sdr_ip.clone(),
                        s.cfg.sdr_token.clone(),
                        s.cfg.sdr_user.clone(),
                        s.cfg.sdr_pass.clone(),
                        s.cfg.sdr_auth_mode.clone(),
                        s.cfg.sdr_pair_name.clone(),
                        s.auto_login_failed_key.clone(),
                    )
                };
                let mut out = Json::object();
                out.set("ok", false);
                out.set("auth_required", false);
                out.set("auth_user", user.as_str());
                out.set("auth_mode", auth_mode.as_str());
                out.set("pair_name", pair_name.as_str());
                out.set("pair_supported", true);
                out.set("pair_code_required", true);
                out.set("paired", auth_mode == "paired" && !tok.is_empty());
                out.set("pair_revoked", false);
                out.set("pair_device_name", "");
                out.set("pair_page_url", if !ip.is_empty() && is_safe_host(&ip) { format!("http://{}:8089/pair", ip) } else { String::new() });
                out.set("rx", Json::Null);
                out.set("tx", Json::Null);
                if !ip.is_empty() && is_safe_host(&ip) {
                    let mut rt = sdr_http_request(&ip, 8089, "/api/tx/status", "GET", "", 1200, &tok);
                    let mut rr = if rt.status == 0 {
                        HttpResp { status: 0, body: String::new(), err: rt.err.clone() }
                    } else {
                        sdr_http_request(&ip, 8088, "/api/status", "GET", "", 1200, &tok)
                    };
                    // If the SDR rebooted (wiping ramfs /tmp/dvbt_sessions.txt) or the 7-day session token expired,
                    // seamlessly re-authenticate once using saved Remember-login credentials (session fallback only).
                    if (rt.status == 401 || rr.status == 401) && auth_mode != "paired" && !user.is_empty() && !pass.is_empty() {
                        let attempt_key = format!("{}|{}|{}", ip, user, pass);
                        if failed_key != attempt_key {
                            let mut lb = Json::object();
                            lb.set("username", user.as_str());
                            lb.set("password", pass.as_str());
                            lb.set("remember", true);
                            let lr = sdr_http_request(&ip, 8089, "/api/auth/login", "POST", &lb.dump(), 2500, "");
                            let mut renewed = false;
                            if lr.status == 200 {
                                if let Some(jr) = Json::parse(&lr.body) {
                                    if jr.get("ok").as_bool(false) {
                                        let new_tok = jr.get("token").as_str("");
                                        if is_safe_token(&new_tok) {
                                            tok = new_tok.clone();
                                            let mut st = engine.state.lock().unwrap();
                                            st.cfg.sdr_token = new_tok;
                                            st.cfg.sdr_auth_mode = "session".to_string();
                                            st.auto_login_failed_key.clear();
                                            save_config(&st.cfg);
                                            renewed = true;
                                        }
                                    }
                                }
                            }
                            if renewed {
                                rt = sdr_http_request(&ip, 8089, "/api/tx/status", "GET", "", 1200, &tok);
                                rr = sdr_http_request(&ip, 8088, "/api/status", "GET", "", 1200, &tok);
                            } else if lr.status == 401 || lr.status == 403 || lr.status == 429 {
                                let mut st = engine.state.lock().unwrap();
                                st.auto_login_failed_key = attempt_key;
                            }
                        }
                    }
                    let mut auth_req = false;
                    let mut dev_name = String::new();
                    if rt.status == 401 { auth_req = true; }
                    else if rt.status == 200 {
                        if let Some(j) = Json::parse(&rt.body) {
                            let dn = j.get("device_name").as_str("");
                            if !dn.is_empty() { dev_name = dn; }
                            out.set("tx", j);
                            out.set("ok", true);
                        }
                    }
                    if rr.status == 401 { auth_req = true; }
                    else if rr.status == 200 {
                        if let Some(j) = Json::parse(&rr.body) {
                            if dev_name.is_empty() {
                                let dn = j.get("device_name").as_str("");
                                if !dn.is_empty() { dev_name = dn; }
                            }
                            out.set("rx", j);
                            out.set("ok", true);
                        }
                    }
                    if !dev_name.is_empty() {
                        out.set("pair_device_name", dev_name.as_str());
                    }
                    if auth_req {
                        out.set("auth_required", true);
                        out.set("paired", false);
                        // Probe board pairing capabilities so UI prioritizes Pairing or auto-falls back to user/pass
                        let pr = sdr_http_request(&ip, 8089, "/api/pair/status", "GET", "", 1200, &tok);
                        if pr.status == 200 {
                            if let Some(jr) = Json::parse(&pr.body) {
                                let pairing_on = jr.get("pairing").as_bool(false);
                                let is_paired = jr.get("paired").as_bool(false);
                                out.set("pair_supported", pairing_on);
                                out.set("pair_code_required", jr.get("code_required").as_bool(true));
                                out.set("paired", is_paired);
                                let dn = jr.get("device_name").as_str("");
                                if !dn.is_empty() { out.set("pair_device_name", dn.as_str()); }
                                if auth_mode == "paired" && !tok.is_empty() && !is_paired {
                                    out.set("pair_revoked", true);
                                }
                            }
                        } else if pr.status > 0 {
                            out.set("pair_supported", false);
                        }
                    }
                }
                send_http_json(&mut client, &out, 200);
            }
            "/proxy/rx/stream.ts" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                let use_nv = engine.nvenc_ok;
                let want_tc = parse_query_str(&query, "transcode").unwrap_or_default() == "h264";
                thread::spawn(move || {
                    if want_tc {
                        proxy_rx_transcode_h264(&mut client, &ip, &tok, use_nv, stop_flag);
                    } else {
                        proxy_rx_http_stream(&mut client, &ip, &tok, "/stream.ts", "video/mp2t", stop_flag);
                    }
                });
                return;
            }
            "/proxy/rx/ntsc.mjpg" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                thread::spawn(move || {
                    proxy_rx_http_stream(&mut client, &ip, &tok, "/ntsc.mjpg", "multipart/x-mixed-replace; boundary=frame", stop_flag);
                });
                return;
            }
            "/proxy/rx/ntsc.wav" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                thread::spawn(move || {
                    proxy_rx_http_stream(&mut client, &ip, &tok, "/ntsc.wav", "audio/wav", stop_flag);
                });
                return;
            }
            _ => send_http_bytes(&mut client, 404, "text/plain", b"Not Found"),
        }
        return;
    }

    if method == "POST" {
        if path == "/api/screen/frame" {
            engine.push_screen_jpeg(body);
            let ok_ka = b"HTTP/1.1 204 No Content\r\nContent-Length: 0\r\nCache-Control: no-store\r\nConnection: keep-alive\r\n\r\n";
            if client.write_all(ok_ka).is_ok() {
                let eng = Arc::clone(engine);
                let wd = web_dir.to_string();
                thread::spawn(move || handle_screen_keepalive(client, eng, wd, stop_flag));
            }
            return;
        }
        if path == "/api/testcard/frame" {
            let ok_img = engine.set_testcard_image(body);
            let mut ok = Json::object();
            ok.set("ok", ok_img);
            send_http_json(&mut client, &ok, if ok_img { 200 } else { 400 });
            return;
        }
        if path == "/api/fx/cam/start" {
            let jbody = Json::parse(&String::from_utf8_lossy(&body)).unwrap_or_else(Json::object);
            let dev = jbody.get("video_dev").as_str("");
            let res = engine.start_native_fx_cam(&dev);
            send_http_json(&mut client, &res, if res.get("ok").as_bool(false) { 200 } else { 400 });
            return;
        }
        if path == "/api/fx/cam/stop" {
            engine.stop_native_fx_cam();
            let mut ok = Json::object();
            ok.set("ok", true);
            send_http_json(&mut client, &ok, 200);
            return;
        }
        if path == "/api/fx/prepare" {
            let model = parse_query_str(&query, "model").unwrap_or_else(|| "multiclass".to_string());
            let res = fx_prepare_model(&model);
            send_http_json(&mut client, &res, 200);
            return;
        }
        if path == "/api/fx/mask" {
            let w = parse_query_u32(&query, "w").unwrap_or(0) as i32;
            let h = parse_query_u32(&query, "h").unwrap_or(0) as i32;
            if let Some(mask) = fx_person_mask(&body, w, h) {
                if let Some(diag) = fx_vision_diag_update() {
                    engine.log_event("VISION", &diag);
                }
                send_http_bytes(&mut client, 200, "application/octet-stream", &mask);
            } else {
                if let Some(diag) = fx_vision_diag_update() {
                    engine.log_event("VISION", &diag);
                }
                send_http_bytes(&mut client, 501, "text/plain", b"Native Vision segmentation unavailable");
            }
            return;
        }
        if path == "/api/fx/upload" {
            let kind = parse_query_str(&query, "kind").unwrap_or_default();
            let name = parse_query_str(&query, "name").unwrap_or_default();
            let res = fx_save_asset(&kind, &name, &body);
            let code = if res.get("ok").as_bool(false) { 200 } else { 400 };
            send_http_json(&mut client, &res, code);
            return;
        }
        if path == "/api/screen/clear" {
            engine.clear_screen_jpeg();
            let mut ok = Json::object();
            ok.set("ok", true);
            send_http_json(&mut client, &ok, 200);
            return;
        }
        let body_str = String::from_utf8_lossy(&body);
        let jbody = Json::parse(&body_str).unwrap_or_else(Json::object);
        match path.as_str() {
            "/api/presets" => {
                let clean = sanitize_presets_json(jbody.get("tx"));
                let (ip, tok) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.tx_presets = clean.clone();
                    save_config(&s.cfg);
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                let mut synced_sdr = false;
                if !ip.is_empty() && is_safe_host(&ip) {
                    let mut push = Json::object();
                    push.set("tx", presets_to_json(&clean));
                    let pr = sdr_http_request(&ip, 8089, "/api/presets", "POST", &push.dump(), 2000, &tok);
                    synced_sdr = pr.status == 200;
                }
                let mut out = Json::object();
                out.set("ok", true);
                out.set("tx", presets_to_json(&clean));
                out.set("synced_sdr", synced_sdr);
                send_http_json(&mut client, &out, 200);
            }
            "/api/config" => {
                let (dl, dld) = {
                    let mut s = engine.state.lock().unwrap();
                    let prev_ip = s.cfg.sdr_ip.clone();
                    s.cfg.merge_from(&jbody, false);
                    reconcile_devices(&mut s);
                    if s.cfg.sdr_ip != prev_ip {
                        s.auto_login_failed_key.clear();
                    }
                    save_config(&s.cfg);
                    (s.cfg.debug_log, s.cfg.debug_log_dir.clone())
                };
                engine.sync_log_config(dl, &dld);
                engine.notify_overlay();
                send_http_json(&mut client, &engine.status_json(), 200);
            }
            "/api/sdr/pair" => {
                let mut ip = jbody.get("sdr_ip").as_str("").trim().to_string();
                let mut dev_name = jbody.get("name").as_str("").trim().to_string();
                {
                    let s = engine.state.lock().unwrap();
                    if ip.is_empty() { ip = s.cfg.sdr_ip.clone(); }
                    if dev_name.is_empty() { dev_name = s.cfg.sdr_pair_name.clone(); }
                }
                dev_name = sanitize_pair_name(&dev_name);
                if dev_name.is_empty() { dev_name = default_pair_device_name(); }
                let code: String = jbody
                    .get("code")
                    .as_str("")
                    .chars()
                    .filter(|c| c.is_ascii_alphanumeric())
                    .take(16)
                    .collect();
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Enter a valid LibreSDR IP address first.");
                    send_http_json(&mut client, &e, 400);
                } else {
                    let mut pb = Json::object();
                    pb.set("name", dev_name.as_str());
                    if !code.is_empty() {
                        pb.set("code", code.as_str());
                    }
                    let r = sdr_http_request(&ip, 8089, "/api/pair", "POST", &pb.dump(), 3500, "");
                    if r.status == 200 {
                        if let Some(jr) = Json::parse(&r.body) {
                            if jr.get("ok").as_bool(false) {
                                let tok_in = jr.get("token").as_str("");
                                if is_safe_token(&tok_in) {
                                    let saved_name = {
                                        let nm = jr.get("name").as_str("");
                                        if nm.is_empty() { dev_name.clone() } else { sanitize_pair_name(&nm) }
                                    };
                                    {
                                        let mut st = engine.state.lock().unwrap();
                                        st.cfg.sdr_ip = ip;
                                        st.cfg.sdr_token = tok_in;
                                        st.cfg.sdr_auth_mode = "paired".to_string();
                                        st.cfg.sdr_pair_name = saved_name.clone();
                                        st.cfg.sdr_pass.clear();
                                        st.auto_login_failed_key.clear();
                                        save_config(&st.cfg);
                                    }
                                    let mut ok = Json::object();
                                    ok.set("ok", true);
                                    ok.set("paired", true);
                                    ok.set("auth_mode", "paired");
                                    ok.set("name", saved_name.as_str());
                                    ok.set("id", jr.get("id").as_str(""));
                                    send_http_json(&mut client, &ok, 200);
                                    return;
                                }
                            }
                        }
                    }
                    let mut msg = if r.err.is_empty() {
                        format!("HTTP {}", r.status)
                    } else {
                        format!("Cannot reach SDR: {}", r.err)
                    };
                    let mut e = Json::object();
                    e.set("ok", false);
                    if let Some(jr) = Json::parse(&r.body) {
                        let em = jr.get("error").as_str("");
                        if !em.is_empty() { msg = em; }
                        if jr.has("code_required") {
                            e.set("code_required", jr.get("code_required").as_bool(true));
                        }
                        if jr.has("pairing") {
                            e.set("pairing", jr.get("pairing").as_bool(false));
                        }
                        if jr.has("retry_after") {
                            e.set("retry_after", jr.get("retry_after").as_int(0));
                        }
                    }
                    e.set("error", msg);
                    send_http_json(&mut client, &e, if r.status > 0 { r.status } else { 502 });
                }
            }
            "/api/sdr/login" => {
                let mut ip = jbody.get("sdr_ip").as_str("").trim().to_string();
                if ip.is_empty() {
                    ip = engine.state.lock().unwrap().cfg.sdr_ip.clone();
                }
                let user = jbody.get("username").as_str("").trim().to_string();
                let pass = jbody.get("password").as_str("");
                let remember = if jbody.has("remember") { jbody.get("remember").as_bool(true) } else { true };
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Enter a valid LibreSDR IP address first.");
                    send_http_json(&mut client, &e, 400);
                } else {
                    let mut lb = Json::object();
                    lb.set("username", user.as_str());
                    lb.set("password", pass.as_str());
                    lb.set("remember", true);
                    let r = sdr_http_request(&ip, 8089, "/api/auth/login", "POST", &lb.dump(), 3000, "");
                    if r.status == 200 {
                        if let Some(jr) = Json::parse(&r.body) {
                            if jr.get("ok").as_bool(false) {
                                let u = {
                                    let s = jr.get("username").as_str("");
                                    if s.is_empty() { user.clone() } else { s }
                                };
                                let tok_in = jr.get("token").as_str("");
                                {
                                    let mut st = engine.state.lock().unwrap();
                                    st.cfg.sdr_ip = ip;
                                    st.cfg.sdr_token = if is_safe_token(&tok_in) { tok_in } else { String::new() };
                                    st.cfg.sdr_user = u.clone();
                                    st.cfg.sdr_auth_mode = "session".to_string();
                                    if remember {
                                        st.cfg.sdr_pass = pass.to_string();
                                    } else {
                                        st.cfg.sdr_pass.clear();
                                    }
                                    st.auto_login_failed_key.clear();
                                    save_config(&st.cfg);
                                }
                                let mut ok = Json::object();
                                ok.set("ok", true);
                                ok.set("auth_mode", "session");
                                ok.set("username", u);
                                ok.set("role", jr.get("role").as_str(""));
                                send_http_json(&mut client, &ok, 200);
                                return;
                            }
                        }
                    }
                    let mut msg = if r.err.is_empty() { format!("HTTP {}", r.status) } else { format!("Cannot reach SDR: {}", r.err) };
                    if let Some(jr) = Json::parse(&r.body) {
                        let em = jr.get("error").as_str("");
                        if !em.is_empty() { msg = em; }
                    }
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", msg);
                    send_http_json(&mut client, &e, if r.status > 0 { r.status } else { 502 });
                }
            }
            "/api/sdr/logout" => {
                let (ip, tok, auth_mode) = {
                    let mut s = engine.state.lock().unwrap();
                    let prev = (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone(), s.cfg.sdr_auth_mode.clone());
                    s.cfg.sdr_token.clear();
                    if prev.2 != "paired" {
                        s.cfg.sdr_user.clear();
                    }
                    s.cfg.sdr_pass.clear();
                    s.cfg.sdr_auth_mode.clear();
                    s.auto_login_failed_key.clear();
                    save_config(&s.cfg);
                    prev
                };
                if !ip.is_empty() && !tok.is_empty() && is_safe_host(&ip) {
                    if auth_mode == "paired" {
                        let _ = sdr_http_request(&ip, 8089, "/api/pair/unpair", "POST", "{}", 1500, &tok);
                    } else {
                        let _ = sdr_http_request(&ip, 8089, "/api/auth/logout", "POST", "{}", 1500, &tok);
                    }
                }
                let mut ok = Json::object();
                ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/browse_dir" => {
                let init = jbody.get("initial").as_str("");
                let title = jbody.get("title").as_str("");
                let mut out = Json::object();
                match browse_folder(&init, &title) {
                    BrowseResult::Selected { path, backend } => {
                        engine.log_event("BROWSE", &format!("ok backend={} title={}", backend, title));
                        out.set("ok", true);
                        out.set("path", path.as_str());
                        out.set("backend", backend);
                    }
                    BrowseResult::Cancelled { backend } => {
                        engine.log_event("BROWSE", &format!("cancelled backend={} title={}", backend, title));
                        out.set("ok", false);
                        out.set("cancelled", true);
                        out.set("backend", backend);
                    }
                    BrowseResult::Unavailable { reason } => {
                        engine.log_event("WARN", &format!("browse_dir unavailable: {}", reason));
                        out.set("ok", false);
                        out.set("unavailable", true);
                        out.set("error", reason.as_str());
                    }
                }
                send_http_json(&mut client, &out, 200);
            }
            "/api/slideshow/scan" => {
                let dir = jbody.get("dir").as_str("");
                let summary = scan_slideshow_summary(&dir);
                send_http_json(&mut client, &summary, 200);
            }
            "/api/slideshow/nav" => {
                let dir = jbody.get("dir").as_int(1) as i32;
                engine.nav_slideshow(dir);
                let mut out = Json::object();
                out.set("ok", true);
                send_http_json(&mut client, &out, 200);
            }
            "/api/photos/select" => {
                let aid = jbody.get("album_id").as_str("");
                let res = engine.select_photo_album(&aid);
                send_http_json(&mut client, &res, 200);
            }
            "/api/screen/select" => {
                let sid = jbody.get("source_id").as_str("");
                let res = engine.start_native_screen(&sid);
                send_http_json(&mut client, &res, 200);
            }
            "/api/fx/delete" => {
                let kind = jbody.get("kind").as_str("");
                let name = jbody.get("name").as_str("");
                let res = fx_delete_asset(&kind, &name);
                send_http_json(&mut client, &res, 200);
            }
            "/api/calibration/capture" => {
                let tgt = jbody.get("target").as_str("upper");
                let res = engine.capture_rx_calibration(&tgt);
                let code = if res.get("ok").as_bool(false) { 200 } else { 400 };
                send_http_json(&mut client, &res, code);
            }
            "/api/calibration/save" => {
                let save_dir = jbody.get("save_dir").as_str("");
                let doc = jbody.get("calibration").clone();
                let res = engine.save_calibration_json(&doc, &save_dir);
                send_http_json(&mut client, &res, if res.get("ok").as_bool(false) { 200 } else { 500 });
            }
            "/api/preview/start" => {
                let ok = engine.start_preview(Some(&jbody));
                send_http_json(&mut client, &engine.status_json(), if ok { 200 } else { 400 });
            }
            "/api/stream/start" => {
                let (cfg_save, want_arm, ip, tok, bw, fec, gi, mod_s, std_s, t2_pp, freq, tx_port, tr, ss_dir) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.merge_from(&jbody, false);
                    let ss_dir = if s.cfg.input_mode == "slideshow" { Some(s.cfg.slideshow_dir.clone()) } else { None };
                    (
                        s.cfg.clone(),
                        s.cfg.arm_sdr_tx,
                        s.cfg.sdr_ip.clone(),
                        s.cfg.sdr_token.clone(),
                        s.cfg.bw_mhz,
                        s.cfg.fec_rate.clone(),
                        s.cfg.gi_sel,
                        s.cfg.modulation.clone(),
                        s.cfg.tx_standard.clone(),
                        s.cfg.t2_pp,
                        s.cfg.tx_freq_mhz,
                        s.cfg.tx_rf_port,
                        if s.cfg.transport == "tcp" { "tcp" } else { "udp" }.to_string(),
                        ss_dir,
                    )
                };
                save_config(&cfg_save);
                let ss_blocked = ss_dir
                    .as_ref()
                    .map(|d| d.is_empty() || scan_slideshow_dir(d).is_empty())
                    .unwrap_or(false);
                let is_ntsc_tx = std_s == "ntsc_am" || std_s == "ntsc_fm";
                let mut arm_err = String::new();
                let mut armed_ok = false;
                let mut gen_after_stop: Option<u64> = None;
                if (want_arm || is_ntsc_tx) && (!ss_blocked || is_ntsc_tx) && !ip.is_empty() && is_safe_host(&ip) {
                    engine.stop();
                    gen_after_stop = Some(engine.lifecycle_gen());
                    let mut arm = Json::object();
                    arm.set("standard", std_s.as_str());
                    arm.set("t2_pp", t2_pp);
                    arm.set("freq_mhz", freq);
                    arm.set("bw_mhz", bw);
                    arm.set("fec_rate", fec);
                    arm.set("gi_sel", gi);
                    arm.set("modulation", mod_s);
                    arm.set("source", tr.as_str());
                    if tr == "tcp" && !is_ntsc_tx {
                        arm.set("live_tcp", true);
                    }
                    arm.set("auto_key", !is_ntsc_tx);
                    arm.set("require_heartbeat", true);
                    if is_ntsc_tx {
                        arm.set("ntsc_audio_mhz", if std_s == "ntsc_fm" { 6.0 } else { 4.5 });
                    }
                    arm.set("rf_port", if tx_port == 2 { 2 } else { 1 });
                    let r = sdr_http_request(&ip, 8089, "/api/tx/start", "POST", &arm.dump(), 2500, &tok);
                    if r.status == 401 {
                        arm_err = "LibreSDR requires sign-in before TX can be armed.".to_string();
                    } else if r.status != 200 {
                        if let Some(ej) = Json::parse(&r.body) {
                            let em = ej.get("error").as_str("");
                            if !em.is_empty() {
                                arm_err = format!("SDR TX arm rejected: {}", em);
                            }
                        }
                        if arm_err.is_empty() {
                            arm_err = if r.err.is_empty() {
                                format!("SDR TX arm failed (HTTP {})", r.status)
                            } else {
                                format!("Could not arm SDR TX: {}", r.err)
                            };
                        }
                    } else {
                        armed_ok = true;
                    }
                } else if is_ntsc_tx {
                    arm_err = "Enter a valid LibreSDR IP address before starting Analog NTSC TX.".to_string();
                }
                let cancelled = gen_after_stop.map(|g| engine.lifecycle_gen() != g).unwrap_or(false);
                if cancelled {
                    if armed_ok {
                        sdr_http_request(&ip, 8089, "/api/tx/stop", "POST", "{}", 1500, &tok);
                    }
                    send_http_json(&mut client, &engine.status_json(), 409);
                } else if !arm_err.is_empty() {
                    engine.state.lock().unwrap().last_error = arm_err;
                    send_http_json(&mut client, &engine.status_json(), 400);
                } else if is_ntsc_tx {
                    let ok = engine.start_ntsc_card(&std_s);
                    if ok {
                        engine.notify_heartbeat();
                    }
                    send_http_json(&mut client, &engine.status_json(), if ok { 200 } else { 400 });
                } else {
                    let ok = engine.start_stream(Some(&jbody), false);
                    if ok {
                        engine.notify_heartbeat();
                    } else if armed_ok {
                        // Roll back SDR TX arm if local ffmpeg failed to launch
                        sdr_http_request(&ip, 8089, "/api/tx/stop", "POST", "{}", 1500, &tok);
                    }
                    send_http_json(&mut client, &engine.status_json(), if ok { 200 } else { 400 });
                }
            }
            "/api/stop" => {
                engine.log_event("STOP", &format!("reason={}", jbody.get("reason").as_str("ui")));
                engine.stop();
                let (vdev, ip, tok, arm_tx) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.video_dev.clone(), s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone(), s.cfg.arm_sdr_tx)
                };
                if jbody.get("sleep_cam").as_bool(false) {
                    cam_ctrl::sleep_if_obsbot(&vdev);
                }
                let mute = if jbody.has("mute_sdr") {
                    jbody.get("mute_sdr").as_bool(false)
                } else {
                    arm_tx
                };
                if mute && !ip.is_empty() && is_safe_host(&ip) {
                    sdr_http_request(&ip, 8089, "/api/tx/stop", "POST", "{}", 2000, &tok);
                }
                send_http_json(&mut client, &engine.status_json(), 200);
            }
            "/api/debug/event" => {
                let cat = jbody.get("cat").as_str("UI");
                let msg = jbody.get("msg").as_str("");
                if !msg.is_empty() { engine.log_event(&cat, &msg); }
                let mut ok = Json::object(); ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/debug/clear" => {
                engine.clear_live_log();
                let mut ok = Json::object(); ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/latency/ping" => {
                let sw = jbody.get("server_watch").as_bool(false);
                let mut out = Json::object();
                out.set("ok", true);
                out.set("sent_ms", engine.trigger_ping_opts(sw));
                send_http_json(&mut client, &out, 200);
            }
            "/api/latency/watch" => {
                let en = jbody.get("enable").as_bool(true);
                engine.set_optical_watch(en);
                let mut ok = Json::object(); ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/latency/result" => {
                engine.add_ping_result(&jbody);
                let mut ok = Json::object(); ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/cam/wake" => {
                let mut vdev = jbody.get("video_dev").as_str("");
                let valid_dev = {
                    let s = engine.state.lock().unwrap();
                    if vdev.is_empty() { vdev = s.cfg.video_dev.clone(); }
                    vdev.is_empty() || s.devices.videos.iter().any(|v| v.id == vdev)
                };
                if !valid_dev {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Unknown or unapproved video device");
                    send_http_json(&mut client, &e, 400);
                } else {
                    let woke = cam_ctrl::ensure_awake(&vdev);
                    let mut ok = Json::object();
                    ok.set("ok", true);
                    ok.set("woke", woke);
                    send_http_json(&mut client, &ok, 200);
                }
            }
            "/api/camctrl/action" => {
                let mut vdev = jbody.get("video_dev").as_str("");
                let (vc, valid_dev) = {
                    let s = engine.state.lock().unwrap();
                    if vdev.is_empty() { vdev = s.cfg.video_dev.clone(); }
                    let ok_dev = vdev.is_empty() || s.devices.videos.iter().any(|v| v.id == vdev);
                    (s.cfg.visca.clone(), ok_dev)
                };
                if !valid_dev {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Unknown or unapproved video device");
                    send_http_json(&mut client, &e, 400);
                } else {
                    let act = jbody.get("action").as_str("");
                    let res = cam_ctrl::apply_camera_action(&vdev, &vc, &act, jbody.get("value"));
                    let ok = res.get("ok").as_bool(false);
                    if matches!(act.as_str(), "pan_left" | "pan_right" | "tilt_up" | "tilt_down" | "ptz_center" | "sleep" | "wake" | "ai_mode") {
                        engine.log_event("PTZ", &format!("action={} dev={} ok={}", act, vdev, ok));
                    }
                    send_http_json(&mut client, &res, if ok { 200 } else { 400 });
                }
            }
            "/api/camctrl/visca" => {
                let (vdev, vc) = {
                    let mut s = engine.state.lock().unwrap();
                    if jbody.has("enabled") { s.cfg.visca.enabled = jbody.get("enabled").as_bool(false); }
                    if jbody.has("host") { s.cfg.visca.host = jbody.get("host").as_str("").trim().to_string(); }
                    if jbody.has("port") { s.cfg.visca.port = jbody.get("port").as_int(52381) as i32; }
                    if jbody.has("proto") { s.cfg.visca.proto = jbody.get("proto").as_str("udp"); }
                    s.cfg.normalize();
                    save_config(&s.cfg);
                    (s.cfg.video_dev.clone(), s.cfg.visca.clone())
                };
                send_http_json(&mut client, &cam_ctrl::get_camera_state(&vdev, &vc), 200);
            }
            "/api/debug/fx_log" => {
                let msg = jbody.get("msg").as_str("");
                let save_dir = jbody.get("save_dir").as_str("");
                if !msg.is_empty() {
                    engine.log_fx_event(&msg, &save_dir);
                }
                let mut ok = Json::object();
                ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/debug/save" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                let mut stx = Json::Null;
                let mut srx = Json::Null;
                let mut sperf = Json::Null;
                if !ip.is_empty() && is_safe_host(&ip) {
                    let rt = sdr_http_request(&ip, 8089, "/api/tx/status", "GET", "", 1500, &tok);
                    if let Some(j) = Json::parse(&rt.body) { stx = j; }
                    let rr = sdr_http_request(&ip, 8088, "/api/status", "GET", "", 1500, &tok);
                    if let Some(j) = Json::parse(&rr.body) { srx = j; }
                    let rp = sdr_http_request(&ip, 8089, "/api/perf", "GET", "", 1500, &tok);
                    if let Some(j) = Json::parse(&rp.body) { sperf = j; }
                }
                let out = engine.save_debug_log(&jbody, &stx, &srx, &sperf, &jbody.get("save_dir").as_str(""));
                send_http_json(&mut client, &out, 200);
            }
            "/proxy/tx/stop" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/tx/stop", "POST", "{}", 2000, &tok));
            }
            "/proxy/tx/heartbeat" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut ok = Json::object(); ok.set("ok", true);
                    send_http_json(&mut client, &ok, 200);
                } else {
                    relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/tx/heartbeat", "POST", "{}", 1500, &tok));
                }
            }
            "/proxy/tx/freq" => {
                let f = jbody.get("freq_mhz").as_num(434.0);
                let (ip, tok, bw, fec, gi, mod_s, std_s, t2_pp, tx_port, src, is_streaming) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.tx_freq_mhz = f;
                    if jbody.has("bw_mhz") { s.cfg.bw_mhz = normalize_bw_mhz(jbody.get("bw_mhz").as_num(2.0)); }
                    if jbody.has("fec_rate") { s.cfg.fec_rate = normalize_fec_rate(&jbody.get("fec_rate").as_str("2/3")); }
                    if jbody.has("gi_sel") { s.cfg.gi_sel = normalize_gi_sel(jbody.get("gi_sel").as_int(0) as i32); }
                    if jbody.has("modulation") { s.cfg.modulation = normalize_modulation(&jbody.get("modulation").as_str("QPSK")); }
                    if jbody.has("tx_standard") { s.cfg.tx_standard = normalize_tx_standard(&jbody.get("tx_standard").as_str("dvbt")); }
                    if jbody.has("standard") { s.cfg.tx_standard = normalize_tx_standard(&jbody.get("standard").as_str("dvbt")); }
                    if jbody.has("t2_pp") { let p = jbody.get("t2_pp").as_int(0) as i32; s.cfg.t2_pp = if (0..=7).contains(&p) { p } else { 0 }; }
                    if jbody.has("rf_port") { s.cfg.tx_rf_port = if jbody.get("rf_port").as_int(1) == 2 { 2 } else { 1 }; }
                    if jbody.has("tx_rf_port") { s.cfg.tx_rf_port = if jbody.get("tx_rf_port").as_int(1) == 2 { 2 } else { 1 }; }
                    save_config(&s.cfg);
                    (
                        s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone(), s.cfg.bw_mhz,
                        s.cfg.fec_rate.clone(), s.cfg.gi_sel, s.cfg.modulation.clone(),
                        s.cfg.tx_standard.clone(), s.cfg.t2_pp,
                        s.cfg.tx_rf_port, if s.cfg.transport == "tcp" { "tcp" } else { "udp" }.to_string(),
                        s.mode == "streaming",
                    )
                };
                if ip.is_empty() || !is_streaming {
                    let mut ok = Json::object();
                    ok.set("ok", true);
                    ok.set("freq_mhz", f);
                    ok.set("saved_only", !is_streaming);
                    send_http_json(&mut client, &ok, 200);
                } else {
                    let mut b = Json::object();
                    b.set("standard", std_s); b.set("t2_pp", t2_pp);
                    b.set("freq_mhz", f); b.set("bw_mhz", bw); b.set("fec_rate", fec);
                    b.set("gi_sel", gi); b.set("modulation", mod_s); b.set("source", src.as_str());
                    if src == "tcp" { b.set("live_tcp", true); }
                    b.set("auto_key", true); b.set("require_heartbeat", true);
                    b.set("rf_port", if tx_port == 2 { 2 } else { 1 });
                    relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/tx/start", "POST", &b.dump(), 2500, &tok));
                }
            }
            "/proxy/tx/atten" => {
                let (ip, tok) = { let s = engine.state.lock().unwrap(); (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone()) };
                let mut b = Json::object(); b.set("atten_db", jbody.get("atten_db").as_num(-5.0));
                relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/tx/atten", "POST", &b.dump(), 2000, &tok));
            }
            "/proxy/tx/iq_gain" => {
                let (ip, tok) = { let s = engine.state.lock().unwrap(); (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone()) };
                let mut b = Json::object(); b.set("iq_gain_db", jbody.get("iq_gain_db").as_num(0.0));
                relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/tx/iq_gain", "POST", &b.dump(), 2000, &tok));
            }
            "/proxy/rx/config" => {
                let (ip, tok) = { let s = engine.state.lock().unwrap(); (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone()) };
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut e = Json::object(); e.set("ok", false); e.set("error", "No SDR IP configured");
                    send_http_json(&mut client, &e, 400);
                } else {
                    relay_resp(&mut client, sdr_http_request(&ip, 8088, "/api/config", "POST", &jbody.dump(), 2500, &tok));
                }
            }
            "/proxy/tx/port" => {
                let rp = if jbody.get("rf_port").as_int(1) == 2 { 2 } else { 1 };
                let (ip, tok) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.tx_rf_port = rp;
                    save_config(&s.cfg);
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut ok = Json::object(); ok.set("ok", true); ok.set("rf_port", rp);
                    send_http_json(&mut client, &ok, 200);
                } else {
                    let mut b = Json::object();
                    b.set("rf_port", rp);
                    relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/tx/port", "POST", &b.dump(), 2000, &tok));
                }
            }
            "/proxy/rx/port" => {
                let rp = if jbody.get("rf_port").as_int(1) == 2 { 2 } else { 1 };
                let (ip, tok) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.rx_rf_port = rp;
                    save_config(&s.cfg);
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                if ip.is_empty() || !is_safe_host(&ip) {
                    let mut ok = Json::object(); ok.set("ok", true); ok.set("rf_port", rp);
                    send_http_json(&mut client, &ok, 200);
                } else {
                    let cur = sdr_http_request(&ip, 8088, "/api/status", "GET", "", 1500, &tok);
                    let mut b = Json::object();
                    b.set("rf_port", rp);
                    if cur.status == 200 {
                        if let Some(cj) = Json::parse(&cur.body) {
                            let fh = cj.get("freq_hz").as_num(0.0);
                            let fm = fh / 1e6;
                            if fh > 0.0 { b.set("freq_mhz", fm); }
                            let bw_auto = if cj.has("bw_auto") { cj.get("bw_auto").as_bool(true) } else { true };
                            b.set("bw_auto", bw_auto);
                            if bw_auto {
                                // Start cleanly at the band's primary wideband BW instead of locking onto a mid-scan narrowband tier
                                b.set("bw_mhz", if fm >= 900.0 { 6 } else { 2 });
                            } else {
                                let bw_cur = cj.get("bw_mhz").as_num(0.0);
                                if bw_cur >= 0.2 && bw_cur <= 16.0 {
                                    b.set("bw_mhz", bw_cur);
                                } else {
                                    b.set("bw_mhz", if cj.get("fpga").get("decim3").as_bool(false) { 2 } else { 6 });
                                }
                            }
                            let pt = cj.get("pilot_smooth").as_int(0);
                            if pt > 0 { b.set("pilot_smooth", pt); }
                            let fr = cj.get("fec_rate").as_str("");
                            if !fr.is_empty() { b.set("fec_rate", fr); }
                            let gm = cj.get("gain_mode").as_str("");
                            if !gm.is_empty() { b.set("gain_mode", gm); }
                            b.set("gain_db", cj.get("gain_db").as_int(50));
                        }
                    }
                    relay_resp(&mut client, sdr_http_request(&ip, 8088, "/api/config", "POST", &b.dump(), 2000, &tok));
                }
            }
            "/proxy/cam/claim" => {
                let (ip, tok) = { let s = engine.state.lock().unwrap(); (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone()) };
                if ip.is_empty() {
                    let mut ok = Json::object(); ok.set("ok", true);
                    send_http_json(&mut client, &ok, 200);
                } else {
                    let mut b = Json::object(); b.set("id", jbody.get("id").as_str(""));
                    relay_resp(&mut client, sdr_http_request(&ip, 8089, "/api/cam/claim", "POST", &b.dump(), 1500, &tok));
                }
            }
            "/api/shutdown" => {
                engine.log_event("SHUTDOWN", &format!("reason={}", jbody.get("reason").as_str("exit")));
                engine.stop();
                let (vdev, ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.video_dev.clone(), s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                let want_sleep = !jbody.has("sleep_cam") || jbody.get("sleep_cam").as_bool(false);
                if !want_sleep {
                    G_SKIP_EXIT_SLEEP.store(true, Ordering::Release);
                } else if jbody.get("sleep_cam").as_bool(false) {
                    cam_ctrl::sleep_if_obsbot(&vdev);
                }
                let want_mute = !jbody.has("mute_sdr") || jbody.get("mute_sdr").as_bool(true);
                if !want_mute {
                    G_SKIP_EXIT_MUTE.store(true, Ordering::Release);
                } else if !ip.is_empty() && is_safe_host(&ip) {
                    sdr_http_request(&ip, 8089, "/api/tx/stop", "POST", "{}", 1500, &tok);
                }
                let mut ok = Json::object(); ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
                stop_flag.store(true, Ordering::Relaxed);
                wake_http_server();
            }
            _ => send_http_bytes(&mut client, 404, "text/plain", b"Not Found"),
        }
        return;
    }

    send_http_bytes(&mut client, 405, "text/plain", b"Method Not Allowed");
}

fn relay_resp(client: &mut TcpStream, r: HttpResp) {
    if r.status > 0 {
        send_http_bytes(client, r.status, "application/json", r.body.as_bytes());
    } else {
        let mut e = Json::object();
        e.set("ok", false);
        e.set("error", r.err);
        send_http_json(client, &e, 502);
    }
}

struct PoolInner {
    queue: VecDeque<TcpStream>,
    idle: usize,
    total: usize,
    shutting_down: bool,
}

pub fn run_http_server(
    engine: Arc<CamEngine>,
    port: u16,
    web_dir: String,
    stop_flag: &'static AtomicBool,
    ready_flag: &AtomicBool,
) -> i32 {
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    let listener = match TcpListener::bind(addr) {
        Ok(l) => l,
        Err(_) => return 2,
    };

    #[cfg(unix)]
    let mut wake_fds = [-1i32; 2];
    #[cfg(unix)]
    unsafe {
        if pipe(wake_fds.as_mut_ptr()) == 0 {
            const F_SETFL: i32 = 4;
            #[cfg(target_os = "macos")]
            const O_NONBLOCK: i32 = 0x0004;
            #[cfg(not(target_os = "macos"))]
            const O_NONBLOCK: i32 = 0o4000;
            fcntl(wake_fds[0], F_SETFL, O_NONBLOCK);
            fcntl(wake_fds[1], F_SETFL, O_NONBLOCK);
            G_WAKE_WR.store(wake_fds[1], Ordering::Release);
        }
    }
    #[cfg(windows)]
    G_WAKE_PORT.store(port, Ordering::Release);
    G_SERVER_PORT.store(port, Ordering::Release);
    G_SKIP_EXIT_MUTE.store(false, Ordering::Release);
    G_SKIP_EXIT_SLEEP.store(false, Ordering::Release);

    ready_flag.store(true, Ordering::Release);

    const MAX_WORKERS: usize = 16;
    let pool = Arc::new((
        Mutex::new(PoolInner {
            queue: VecDeque::new(),
            idle: 0,
            total: 0,
            shutting_down: false,
        }),
        Condvar::new(),
    ));
    let web_dir_arc = Arc::new(web_dir);
    let mut workers: Vec<thread::JoinHandle<()>> = Vec::with_capacity(MAX_WORKERS);

    #[cfg(unix)]
    let fd = listener.as_raw_fd();
    while !stop_flag.load(Ordering::Relaxed) {
        #[cfg(unix)]
        {
            if wake_fds[0] >= 0 {
                let mut pfds = [
                    PollFd { fd, events: 1 /* POLLIN */, revents: 0 },
                    PollFd { fd: wake_fds[0], events: 1 /* POLLIN */, revents: 0 },
                ];
                let rc = unsafe { poll(pfds.as_mut_ptr(), 2, -1) }; // True zero-wakeup idle block
                if rc <= 0 {
                    continue;
                }
                if (pfds[1].revents & 1) != 0 {
                    let mut drain = [0u8; 32];
                    unsafe {
                        while read(wake_fds[0], drain.as_mut_ptr() as *mut std::ffi::c_void, drain.len()) > 0 {}
                    }
                    if stop_flag.load(Ordering::Relaxed) {
                        break;
                    }
                }
                if (pfds[0].revents & 1) == 0 {
                    continue;
                }
            } else {
                let mut pfd = PollFd { fd, events: 1, revents: 0 };
                let rc = unsafe { poll(&mut pfd as *mut PollFd, 1, 250) };
                if rc <= 0 {
                    continue;
                }
            }
        }

        if let Ok((stream, _)) = listener.accept() {
            if stop_flag.load(Ordering::Relaxed) {
                break;
            }
            let (mu, cv) = &*pool;
            let mut st = mu.lock().unwrap();
            st.queue.push_back(stream);
            if st.idle == 0 && st.total < MAX_WORKERS {
                st.total += 1;
                let p_clone = Arc::clone(&pool);
                let eng_clone = Arc::clone(&engine);
                let wd_clone = Arc::clone(&web_dir_arc);
                workers.push(thread::spawn(move || loop {
                    let conn = {
                        let (m, c) = &*p_clone;
                        let mut g = m.lock().unwrap();
                        g.idle += 1;
                        while !g.shutting_down && g.queue.is_empty() {
                            g = c.wait(g).unwrap();
                        }
                        g.idle -= 1;
                        if g.shutting_down && g.queue.is_empty() {
                            return;
                        }
                        g.queue.pop_front()
                    };
                    if let Some(s) = conn {
                        handle_client(s, &eng_clone, &wd_clone, stop_flag);
                    }
                }));
            }
            drop(st);
            cv.notify_one();
        }
    }

    {
        let (mu, cv) = &*pool;
        let mut st = mu.lock().unwrap();
        st.shutting_down = true;
        st.queue.clear();
        cv.notify_all();
    }
    for h in workers {
        let _ = h.join();
    }

    #[cfg(unix)]
    {
        G_WAKE_WR.store(-1, Ordering::Release);
        unsafe {
            if wake_fds[0] >= 0 { close(wake_fds[0]); }
            if wake_fds[1] >= 0 { close(wake_fds[1]); }
        }
    }
    #[cfg(windows)]
    G_WAKE_PORT.store(0, Ordering::Release);
    0
}

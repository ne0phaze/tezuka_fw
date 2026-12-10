use crate::cam_ctrl;
use crate::engine::{
    browse_folder, is_safe_host, normalize_bw_mhz, normalize_fec_rate, normalize_gi_sel,
    normalize_modulation, presets_to_json, reconcile_devices, sanitize_presets_json, save_config,
    scan_slideshow_dir, scan_slideshow_summary, CamEngine,
};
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

#[cfg(unix)]
static G_WAKE_WR: AtomicI32 = AtomicI32::new(-1);
#[cfg(windows)]
static G_WAKE_PORT: AtomicU16 = AtomicU16::new(0);
static G_SERVER_PORT: AtomicU16 = AtomicU16::new(8090);
static G_SKIP_EXIT_MUTE: AtomicBool = AtomicBool::new(false);

pub fn skip_exit_mute() -> bool {
    G_SKIP_EXIT_MUTE.load(Ordering::Acquire)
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

#[cfg(unix)]
extern "C" {
    fn poll(fds: *mut PollFd, nfds: u64, timeout: i32) -> i32;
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
        _ => "Error",
    };
    let hdr = format!(
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nX-Content-Type-Options: nosniff\r\nX-Frame-Options: SAMEORIGIN\r\nReferrer-Policy: no-referrer\r\n{}Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        code, reason, ctype, data.len(), extra_hdr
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

fn recv_http_request(s: &mut TcpStream) -> Option<(String, String, BTreeMap<String, String>, Vec<u8>)> {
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
    let path = raw_path.split('?').next().unwrap_or(raw_path).to_string();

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
    if content_len > 4194304 {
        return None;
    }
    while body.len() < content_len {
        let want = (content_len - body.len()).min(tmp.len());
        let n = match s.read(&mut tmp[..want]) {
            Ok(0) | Err(_) => break,
            Ok(n) => n,
        };
        body.extend_from_slice(&tmp[..n]);
    }
    body.truncate(content_len);
    Some((method, path, headers, body))
}

fn handle_screen_keepalive(
    mut client: TcpStream,
    engine: Arc<CamEngine>,
    web_dir: String,
    stop_flag: &'static AtomicBool,
) {
    let ok_ka = b"HTTP/1.1 204 No Content\r\nContent-Length: 0\r\nCache-Control: no-store\r\nConnection: keep-alive\r\n\r\n";
    while !stop_flag.load(Ordering::Relaxed) {
        let (method, path, hdrs, body) = match recv_http_request(&mut client) {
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
            handle_parsed_request(client, method, path, hdrs, body, &engine, &web_dir, stop_flag);
            break;
        }
    }
}

fn proxy_rx_stream(client: &mut TcpStream, sdr_ip: &str, sdr_tok: &str, stop_flag: &AtomicBool) {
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
    let mut req = format!("GET /stream.ts HTTP/1.1\r\nHost: {}:8088\r\nConnection: close\r\n", sdr_ip);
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

    let hdr = b"HTTP/1.1 200 OK\r\nContent-Type: video/mp2t\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
    if client.write_all(hdr).is_err() { return; }
    if !leftover.is_empty() && client.write_all(leftover).is_err() { return; }

    let _ = up.set_read_timeout(Some(Duration::from_millis(500)));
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

fn stream_mjpeg(mut client: TcpStream, engine: Arc<CamEngine>, stop_flag: &'static AtomicBool) {
    let hdr = b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
    #[cfg(unix)]
    let fd = client.as_raw_fd();
    if client.write_all(hdr).is_ok() {
        let mut last_seq = 0u64;
        let mut pkt = Vec::with_capacity(131072);
        while !stop_flag.load(Ordering::Relaxed) {
            if let Some((jpg, seq)) = engine.get_latest_jpeg(last_seq, 1000) {
                if seq != last_seq {
                    last_seq = seq;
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
    let (method, path, headers, body) = match recv_http_request(&mut client) {
        Some(v) => v,
        None => return,
    };
    handle_parsed_request(client, method, path, headers, body, engine, web_dir, stop_flag);
}

fn handle_parsed_request(
    mut client: TcpStream,
    method: String,
    path: String,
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
            "/api/status" => {
                engine.touch_client();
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
                let mut synced_sdr = false;
                if !ip.is_empty() && is_safe_host(&ip) {
                    let r = sdr_http_request(&ip, 8089, "/api/presets", "GET", "", 1500, &tok);
                    if r.status == 200 {
                        if let Some(j) = Json::parse(&r.body) {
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
            "/favicon.ico" => {
                send_http_bytes(&mut client, 204, "image/x-icon", b"");
            }
            "/preview.mjpg" => {
                // Detach long-lived stream so API worker returns to pool immediately
                let eng = Arc::clone(engine);
                thread::spawn(move || stream_mjpeg(client, eng, stop_flag));
                return;
            }
            "/proxy/sdr/status" => {
                let (ip, mut tok, user, pass, failed_key) = {
                    let s = engine.state.lock().unwrap();
                    (
                        s.cfg.sdr_ip.clone(),
                        s.cfg.sdr_token.clone(),
                        s.cfg.sdr_user.clone(),
                        s.cfg.sdr_pass.clone(),
                        s.auto_login_failed_key.clone(),
                    )
                };
                let mut out = Json::object();
                out.set("ok", false);
                out.set("auth_required", false);
                out.set("auth_user", user.as_str());
                out.set("rx", Json::Null);
                out.set("tx", Json::Null);
                if !ip.is_empty() && is_safe_host(&ip) {
                    let mut rt = sdr_http_request(&ip, 8089, "/api/tx/status", "GET", "", 1200, &tok);
                    let mut rr = if rt.status == 0 {
                        HttpResp { status: 0, body: String::new(), err: rt.err.clone() }
                    } else {
                        sdr_http_request(&ip, 8088, "/api/status", "GET", "", 1200, &tok)
                    };
                    // If the SDR rebooted (wiping ramfs /tmp/dvbt_sessions.txt) or the 7-day token expired,
                    // seamlessly re-authenticate once using the saved Remember-login credentials.
                    if (rt.status == 401 || rr.status == 401) && !user.is_empty() && !pass.is_empty() {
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
                    if rt.status == 401 { out.set("auth_required", true); }
                    else if rt.status == 200 {
                        if let Some(j) = Json::parse(&rt.body) { out.set("tx", j); out.set("ok", true); }
                    }
                    if rr.status == 401 { out.set("auth_required", true); }
                    else if rr.status == 200 {
                        if let Some(j) = Json::parse(&rr.body) { out.set("rx", j); out.set("ok", true); }
                    }
                }
                send_http_json(&mut client, &out, 200);
            }
            "/proxy/rx/stream.ts" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                thread::spawn(move || proxy_rx_stream(&mut client, &ip, &tok, stop_flag));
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
                let (ip, tok) = {
                    let mut s = engine.state.lock().unwrap();
                    let prev = (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone());
                    s.cfg.sdr_token.clear();
                    s.cfg.sdr_user.clear();
                    s.cfg.sdr_pass.clear();
                    s.auto_login_failed_key.clear();
                    save_config(&s.cfg);
                    prev
                };
                if !ip.is_empty() && !tok.is_empty() && is_safe_host(&ip) {
                    let _ = sdr_http_request(&ip, 8089, "/api/auth/logout", "POST", "{}", 1500, &tok);
                }
                let mut ok = Json::object();
                ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
            }
            "/api/browse_dir" => {
                let init = jbody.get("initial").as_str("");
                let mut out = Json::object();
                if let Some(p) = browse_folder(&init) {
                    out.set("ok", true);
                    out.set("path", p.as_str());
                } else {
                    out.set("ok", false);
                    out.set("cancelled", true);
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
                let (want_arm, ip, tok, bw, fec, gi, mod_s, freq, tx_port, tr, ss_blocked) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.merge_from(&jbody, false);
                    save_config(&s.cfg);
                    let ss_blocked = s.cfg.input_mode == "slideshow"
                        && (s.cfg.slideshow_dir.is_empty()
                            || scan_slideshow_dir(&s.cfg.slideshow_dir).is_empty());
                    (
                        s.cfg.arm_sdr_tx,
                        s.cfg.sdr_ip.clone(),
                        s.cfg.sdr_token.clone(),
                        s.cfg.bw_mhz,
                        s.cfg.fec_rate.clone(),
                        s.cfg.gi_sel,
                        s.cfg.modulation.clone(),
                        s.cfg.tx_freq_mhz,
                        s.cfg.tx_rf_port,
                        if s.cfg.transport == "tcp" { "tcp" } else { "udp" }.to_string(),
                        ss_blocked,
                    )
                };
                let mut arm_err = String::new();
                if want_arm && !ss_blocked && (freq < 70.0 || freq > 6000.0) {
                    let msg = "Enter a valid TX frequency (70–6000 MHz) or select a saved preset pill first.";
                    engine.state.lock().unwrap().last_error = msg.to_string();
                    let mut err = engine.status_json();
                    err.set("ok", false);
                    err.set("error", msg);
                    send_http_json(&mut client, &err, 400);
                    return;
                }
                if want_arm && !ss_blocked && !ip.is_empty() && is_safe_host(&ip) {
                    engine.stop();
                    let mut arm = Json::object();
                    arm.set("freq_mhz", freq);
                    arm.set("bw_mhz", bw);
                    arm.set("fec_rate", fec);
                    arm.set("gi_sel", gi);
                    arm.set("modulation", mod_s);
                    arm.set("source", tr);
                    arm.set("auto_key", true);
                    arm.set("require_heartbeat", true);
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
                    }
                }
                if !arm_err.is_empty() {
                    engine.state.lock().unwrap().last_error = arm_err;
                    send_http_json(&mut client, &engine.status_json(), 400);
                } else {
                    let ok = engine.start_stream(Some(&jbody), false);
                    if ok {
                        engine.notify_heartbeat();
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
                let mute = jbody.get("mute_sdr").as_bool(false)
                    || (arm_tx && (!jbody.has("mute_sdr") || jbody.get("mute_sdr").as_bool(false)));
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
                let mut out = Json::object();
                out.set("ok", true);
                out.set("sent_ms", engine.trigger_ping());
                send_http_json(&mut client, &out, 200);
            }
            "/api/latency/result" => {
                engine.add_ping_result(&jbody);
                let mut ok = Json::object(); ok.set("ok", true);
                send_http_json(&mut client, &ok, 200);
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
                    let res = cam_ctrl::apply_camera_action(&vdev, &vc, &jbody.get("action").as_str(""), jbody.get("value"));
                    let ok = res.get("ok").as_bool(false);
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
            "/api/debug/save" => {
                let (ip, tok) = {
                    let s = engine.state.lock().unwrap();
                    (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
                };
                let mut stx = Json::Null;
                let mut srx = Json::Null;
                if !ip.is_empty() && is_safe_host(&ip) {
                    let rt = sdr_http_request(&ip, 8089, "/api/tx/status", "GET", "", 1500, &tok);
                    if let Some(j) = Json::parse(&rt.body) { stx = j; }
                    let rr = sdr_http_request(&ip, 8088, "/api/status", "GET", "", 1500, &tok);
                    if let Some(j) = Json::parse(&rr.body) { srx = j; }
                }
                let out = engine.save_debug_log(&jbody, &stx, &srx, &jbody.get("save_dir").as_str(""));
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
                let f = jbody.get("freq_mhz").as_num(0.0);
                if !f.is_finite() || f < 70.0 || f > 6000.0 {
                    let mut err = Json::object();
                    err.set("ok", false);
                    err.set("error", "Enter a valid TX frequency (70–6000 MHz).");
                    send_http_json(&mut client, &err, 400);
                    return;
                }
                let (ip, tok, bw, fec, gi, mod_s, tx_port, src, is_streaming) = {
                    let mut s = engine.state.lock().unwrap();
                    s.cfg.tx_freq_mhz = f;
                    if jbody.has("bw_mhz") { s.cfg.bw_mhz = normalize_bw_mhz(jbody.get("bw_mhz").as_num(2.0)); }
                    if jbody.has("fec_rate") { s.cfg.fec_rate = normalize_fec_rate(&jbody.get("fec_rate").as_str("2/3")); }
                    if jbody.has("gi_sel") { s.cfg.gi_sel = normalize_gi_sel(jbody.get("gi_sel").as_int(0) as i32); }
                    if jbody.has("modulation") { s.cfg.modulation = normalize_modulation(&jbody.get("modulation").as_str("QPSK")); }
                    if jbody.has("rf_port") { s.cfg.tx_rf_port = if jbody.get("rf_port").as_int(1) == 2 { 2 } else { 1 }; }
                    if jbody.has("tx_rf_port") { s.cfg.tx_rf_port = if jbody.get("tx_rf_port").as_int(1) == 2 { 2 } else { 1 }; }
                    save_config(&s.cfg);
                    (
                        s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone(), s.cfg.bw_mhz,
                        s.cfg.fec_rate.clone(), s.cfg.gi_sel, s.cfg.modulation.clone(),
                        s.cfg.tx_rf_port, if s.cfg.transport == "tcp" { "tcp" } else { "udp" }.to_string(),
                        s.mode == "streaming",
                    )
                };
                if ip.is_empty() {
                    let mut ok = Json::object(); ok.set("ok", true); ok.set("freq_mhz", f);
                    send_http_json(&mut client, &ok, 200);
                } else {
                    let mut b = Json::object();
                    b.set("freq_mhz", f); b.set("bw_mhz", bw); b.set("fec_rate", fec);
                    b.set("gi_sel", gi); b.set("modulation", mod_s); b.set("source", src);
                    b.set("auto_key", true); b.set("require_heartbeat", is_streaming);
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
                            if fh > 0.0 { b.set("freq_mhz", fh / 1e6); }
                            b.set("bw_mhz", if cj.get("fpga").get("decim3").as_bool(false) { 2 } else { 6 });
                            let fr = cj.get("fec_rate").as_str("");
                            if !fr.is_empty() { b.set("fec_rate", fr); }
                            b.set("gi_sel", cj.get("gi_sel").as_int(0));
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
                if jbody.get("sleep_cam").as_bool(false) {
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

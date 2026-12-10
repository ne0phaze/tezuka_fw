#[cfg(unix)]
use crate::cam_ctrl::{
    self, c_str_from_bytes, ioctl, ViscaCfg, V4L2_CAP_DEVICE_CAPS, V4L2_CAP_VIDEO_CAPTURE,
    V4L2_PIX_FMT_MJPEG, VIDIOC_ENUM_FMT, VIDIOC_QUERYCAP,
};
#[cfg(windows)]
use crate::cam_ctrl::{self, ViscaCfg};
use crate::json::Json;
#[cfg(windows)]
use std::collections::BTreeSet;
use std::collections::VecDeque;
use std::env;
use std::fs::{self, OpenOptions};
use std::io::{Read, Write};
#[cfg(unix)]
use std::os::unix::fs::OpenOptionsExt;
#[cfg(unix)]
use std::os::unix::io::AsRawFd;
#[cfg(windows)]
use std::os::windows::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const VALID_BWS: [f64; 9] = [1.0, 1.7, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];

#[cfg(unix)]
extern "C" {
    fn kill(pid: i32, sig: i32) -> i32;
    fn localtime_r(timep: *const i64, result: *mut Tm) -> *mut Tm;
}

#[cfg(windows)]
#[repr(C)]
#[derive(Default)]
struct SystemTimeWin {
    w_year: u16,
    w_month: u16,
    w_day_of_week: u16,
    w_day: u16,
    w_hour: u16,
    w_minute: u16,
    w_second: u16,
    w_milliseconds: u16,
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn GetLocalTime(lp_system_time: *mut SystemTimeWin);
}

#[repr(C)]
#[derive(Default)]
struct Tm {
    tm_sec: i32,
    tm_min: i32,
    tm_hour: i32,
    tm_mday: i32,
    tm_mon: i32,
    tm_year: i32,
    tm_wday: i32,
    tm_yday: i32,
    tm_isdst: i32,
    tm_gmtoff: i64,
    tm_zone: *const u8,
}

fn hide_console(cmd: &mut Command) -> &mut Command {
    #[cfg(windows)]
    {
        cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
    }
    cmd
}

fn local_tm_ms() -> (Tm, u32) {
    #[cfg(unix)]
    {
        let dur = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
        let secs = dur.as_secs() as i64;
        let ms = dur.subsec_millis();
        let mut tm = Tm::default();
        unsafe {
            localtime_r(&secs, &mut tm);
        }
        (tm, ms)
    }
    #[cfg(windows)]
    {
        let mut st = SystemTimeWin::default();
        unsafe { GetLocalTime(&mut st); }
        let tm = Tm {
            tm_sec: st.w_second as i32,
            tm_min: st.w_minute as i32,
            tm_hour: st.w_hour as i32,
            tm_mday: st.w_day as i32,
            tm_mon: (st.w_month as i32).saturating_sub(1),
            tm_year: (st.w_year as i32) - 1900,
            ..Default::default()
        };
        (tm, st.w_milliseconds as u32)
    }
}

pub fn now_hms() -> String {
    let (tm, _) = local_tm_ms();
    format!("{:02}:{:02}:{:02}", tm.tm_hour, tm.tm_min, tm.tm_sec)
}

pub fn now_ymd_hms_ms() -> String {
    let (tm, ms) = local_tm_ms();
    format!(
        "{:04}-{:02}-{:02} {:02}:{:02}:{:02}.{:03}",
        tm.tm_year + 1900,
        tm.tm_mon + 1,
        tm.tm_mday,
        tm.tm_hour,
        tm.tm_min,
        tm.tm_sec,
        ms
    )
}

fn now_stamp() -> String {
    let (tm, _) = local_tm_ms();
    format!(
        "{:04}{:02}{:02}_{:02}{:02}{:02}",
        tm.tm_year + 1900,
        tm.tm_mon + 1,
        tm.tm_mday,
        tm.tm_hour,
        tm.tm_min,
        tm.tm_sec
    )
}

fn unix_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as i64
}

fn encode_optical_bar() -> String {
    let t10 = ((unix_ms() / 10) as u32) & 0x3FFF;
    let chk = ((t10 ^ (t10 >> 4) ^ (t10 >> 8) ^ (t10 >> 12)) ^ 0x5) & 0xF;
    let bits18 = (t10 << 4) | chk;
    let mut out = String::with_capacity(18);
    for i in 0..18 {
        if ((bits18 >> (17 - i)) & 1) != 0 {
            out.push('1');
        } else {
            out.push('0');
        }
    }
    out
}

fn ensure_barcode_font(path: &str) {
    let bytes = crate::barcode_font::BARCODE_TTF;
    if let Ok(existing) = fs::read(path) {
        if existing.as_slice() == bytes.as_slice() {
            return;
        }
    }
    let tmp = format!("{}.tmp", path);
    if fs::write(&tmp, bytes).is_ok() {
        if fs::rename(&tmp, path).is_err() {
            let _ = fs::write(path, bytes);
            let _ = fs::remove_file(&tmp);
        }
    } else {
        let _ = fs::write(path, bytes);
    }
}

fn ff_filter_path(p: &str) -> String {
    p.replace('\\', "/").replace(':', "\\:").replace('\'', "\\'")
}

fn is_safe_dir_path(p: &str) -> bool {
    let t = p.trim();
    if t.is_empty() { return false; }
    let path = Path::new(t);
    for comp in path.components() {
        if matches!(comp, std::path::Component::ParentDir) {
            return false;
        }
    }
    path.is_dir()
}

fn resolve_save_dir(requested: &str) -> PathBuf {
    let req = requested.trim();
    if is_safe_dir_path(req) {
        if let Ok(c) = fs::canonicalize(req) {
            return c;
        }
        return PathBuf::from(req);
    }
    let home_env = if cfg!(windows) { "USERPROFILE" } else { "HOME" };
    env::var(home_env)
        .ok()
        .map(|h| PathBuf::from(h).join("Downloads"))
        .filter(|p| p.is_dir())
        .unwrap_or_else(env::temp_dir)
}

fn scrub_private_text(mut s: String, sdr_ip: &str, visca_host: &str, sdr_user: &str) -> String {
    if sdr_ip.len() >= 4 {
        s = s.replace(sdr_ip, "<sdr-ip>");
    }
    if visca_host.len() >= 4 {
        s = s.replace(visca_host, "<visca-host>");
    }
    if sdr_user.len() >= 3 {
        s = s.replace(sdr_user, "<user>");
    }
    let home_env = if cfg!(windows) { "USERPROFILE" } else { "HOME" };
    if let Ok(home) = env::var(home_env) {
        if home.len() >= 4 {
            s = s.replace(&home, "<home>");
            let home_fwd = home.replace('\\', "/");
            if home_fwd != home {
                s = s.replace(&home_fwd, "<home>");
            }
            let home_esc = home.replace('\\', "\\\\");
            if home_esc != home {
                s = s.replace(&home_esc, "<home>");
            }
        }
    }
    s
}

pub fn is_safe_host(h: &str) -> bool {
    if h.is_empty() || h.len() > 128 {
        return false;
    }
    h.bytes()
        .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'-' | b':'))
}

pub fn normalize_bw_mhz(bw: f64) -> f64 {
    if !bw.is_finite() || bw <= 0.0 {
        return 2.0;
    }
    let mut best = VALID_BWS[0];
    let mut dist = (bw - best).abs();
    for &c in &VALID_BWS[1..] {
        let d = (bw - c).abs();
        if d < dist {
            best = c;
            dist = d;
        }
    }
    best
}

pub fn normalize_fec_rate(fec: &str) -> String {
    match fec.trim() {
        "1/2" | "2/3" | "3/4" | "5/6" | "7/8" => fec.trim().to_string(),
        _ => "2/3".to_string(),
    }
}

pub fn normalize_gi_sel(gi: i32) -> i32 {
    if (0..=3).contains(&gi) { gi } else { 0 }
}

pub fn normalize_modulation(mod_s: &str) -> String {
    let s: String = mod_s
        .chars()
        .filter(|&c| c != '-' && c != ' ' && c != '\t')
        .map(|c| c.to_ascii_uppercase())
        .collect();
    match s.as_str() {
        "16QAM" | "1" => "16QAM".to_string(),
        "64QAM" | "2" => "64QAM".to_string(),
        _ => "QPSK".to_string(),
    }
}

pub fn dvbt_muxrate_bps(bw_mhz: f64, fec: &str, gi_sel: i32, mod_s: &str) -> i32 {
    let bw = normalize_bw_mhz(bw_mhz);
    let fr = normalize_fec_rate(fec);
    let (num, den) = match fr.as_str() {
        "1/2" => (1.0, 2.0),
        "2/3" => (2.0, 3.0),
        "3/4" => (3.0, 4.0),
        "5/6" => (5.0, 6.0),
        "7/8" => (7.0, 8.0),
        _ => (2.0, 3.0),
    };
    let gi_dens = [32.0, 16.0, 8.0, 4.0];
    let gden = gi_dens[normalize_gi_sel(gi_sel) as usize];
    let m = normalize_modulation(mod_s);
    let bits = match m.as_str() {
        "64QAM" => 6.0,
        "16QAM" => 4.0,
        _ => 2.0,
    };
    let fs_nom = bw * (8000000.0 / 7.0);
    let sym_s = (2048.0 + 2048.0 / gden) / fs_nom;
    ((1512.0 * bits / sym_s) * (num / den) * (188.0 / 204.0)).round() as i32
}

#[derive(Clone, Debug)]
pub struct VideoDev {
    pub id: String,
    pub label: String,
    pub mjpeg: bool,
    pub v4l2_formats: Vec<String>,
    pub v4l2_limited: bool,
    pub v4l2_bt709: bool,
    pub v4l2_cs: u32,
    pub v4l2_ycbcr: u32,
    pub v4l2_quant: u32,
}

#[derive(Clone, Debug)]
pub struct AudioDev {
    pub id: String,
    pub label: String,
}

#[derive(Clone, Debug)]
pub struct DeviceList {
    pub os_name: String,
    pub backend: String,
    pub videos: Vec<VideoDev>,
    pub audios: Vec<AudioDev>,
}

impl DeviceList {
    pub fn to_json(&self) -> Json {
        let mut j = Json::object();
        j.set("os", self.os_name.as_str());
        j.set("backend", self.backend.as_str());
        let mut vs = Json::array();
        for v in &self.videos {
            let mut o = Json::object();
            o.set("id", v.id.as_str());
            o.set("label", v.label.as_str());
            o.set("mjpeg", v.mjpeg);
            vs.push(o);
        }
        let mut a_arr = Json::array();
        for a in &self.audios {
            let mut o = Json::object();
            o.set("id", a.id.as_str());
            o.set("label", a.label.as_str());
            a_arr.push(o);
        }
        j.set("videos", vs);
        j.set("audios", a_arr);
        j
    }
}

#[derive(Clone, Debug)]
pub struct TxPreset {
    pub label: String,
    pub freq_mhz: f64,
    pub bw_mhz: f64,
    pub fec_rate: String,
    pub gi_sel: i32,
    pub modulation: String,
}

impl TxPreset {
    pub fn from_json(j: &Json) -> Option<Self> {
        if !j.is_obj() { return None; }
        let freq = j.get("freq_mhz").as_num(0.0);
        if !freq.is_finite() || freq < 70.0 || freq > 6000.0 { return None; }
        let freq_r = (freq * 1000.0).round() / 1000.0;
        let bw = normalize_bw_mhz(j.get("bw_mhz").as_num(2.0));
        let fec = normalize_fec_rate(&j.get("fec_rate").as_str("2/3"));
        let gi = normalize_gi_sel(j.get("gi_sel").as_int(0) as i32);
        let modulation = normalize_modulation(&j.get("modulation").as_str("QPSK"));
        let raw_lbl = j.get("label").as_str("");
        let trimmed = raw_lbl.trim();
        let label: String = if trimmed.is_empty() {
            format!("{:.2} MHz", freq_r)
        } else {
            trimmed.chars().take(47).collect()
        };
        Some(Self { label, freq_mhz: freq_r, bw_mhz: bw, fec_rate: fec, gi_sel: gi, modulation })
    }

    pub fn to_json(&self) -> Json {
        let mut o = Json::object();
        o.set("label", self.label.as_str());
        o.set("freq_mhz", self.freq_mhz);
        o.set("bw_mhz", self.bw_mhz);
        o.set("fec_rate", self.fec_rate.as_str());
        o.set("gi_sel", self.gi_sel);
        o.set("modulation", self.modulation.as_str());
        o
    }
}

pub fn sanitize_presets_json(arr: &Json) -> Vec<TxPreset> {
    let mut out = Vec::new();
    if let Json::Arr(items) = arr {
        for item in items {
            if let Some(p) = TxPreset::from_json(item) {
                out.push(p);
                if out.len() >= 24 { break; }
            }
        }
    }
    out
}

pub fn presets_to_json(list: &[TxPreset]) -> Json {
    let mut a = Json::array();
    for p in list {
        a.push(p.to_json());
    }
    a
}

#[derive(Clone, Debug)]
pub struct AppConfig {
    pub sdr_ip: String,
    pub sdr_token: String,
    pub sdr_user: String,
    pub sdr_pass: String,
    pub video_dev: String,
    pub audio_dev: String,
    pub width: i32,
    pub height: i32,
    pub fps: String,
    pub profile: String,
    pub encoder: String,
    pub bw_mhz: f64,
    pub fec_rate: String,
    pub gi_sel: i32,
    pub modulation: String,
    pub tx_freq_mhz: f64,
    pub tx_rf_port: i32,
    pub rx_rf_port: i32,
    pub transport: String,
    pub vbitrate_kbps: i32,
    pub abitrate_kbps: i32,
    pub audio_codec: String,
    pub audio_denoise: bool,
    pub audio_dynrange: bool,
    pub arm_sdr_tx: bool,
    pub preview_pct: i32,
    pub latency_overlay: bool,
    pub debug_log: bool,
    pub debug_log_dir: String,
    pub input_mode: String,
    pub slideshow_dir: String,
    pub slideshow_sec: i32,
    pub slideshow_clip_full: bool,
    pub pip_mode: String,
    pub pip_size_pct: i32,
    pub pip_swap: bool,
    pub tx_presets: Vec<TxPreset>,
    pub visca: ViscaCfg,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            sdr_ip: String::new(),
            sdr_token: String::new(),
            sdr_user: String::new(),
            sdr_pass: String::new(),
            video_dev: String::new(),
            audio_dev: String::new(),
            width: 1920,
            height: 1080,
            fps: "30".to_string(),
            profile: "high_quality".to_string(),
            encoder: "auto".to_string(),
            bw_mhz: 2.0,
            fec_rate: "2/3".to_string(),
            gi_sel: 0,
            modulation: "QPSK".to_string(),
            tx_freq_mhz: 0.0,
            tx_rf_port: 1,
            rx_rf_port: 1,
            transport: "udp".to_string(),
            vbitrate_kbps: 1350,
            abitrate_kbps: 192,
            audio_codec: "aac".to_string(),
            audio_denoise: false,
            audio_dynrange: false,
            arm_sdr_tx: true,
            preview_pct: 0,
            latency_overlay: false,
            debug_log: false,
            debug_log_dir: String::new(),
            input_mode: "camera".to_string(),
            slideshow_dir: String::new(),
            slideshow_sec: 5,
            slideshow_clip_full: true,
            pip_mode: "bottom_right".to_string(),
            pip_size_pct: 28,
            pip_swap: false,
            tx_presets: Vec::new(),
            visca: ViscaCfg::default(),
        }
    }
}

impl AppConfig {
    pub fn normalize(&mut self) {
        self.bw_mhz = normalize_bw_mhz(self.bw_mhz);
        self.fec_rate = normalize_fec_rate(&self.fec_rate);
        self.gi_sel = normalize_gi_sel(self.gi_sel);
        self.modulation = normalize_modulation(&self.modulation);
        if self.width < 160 || self.width > 3840 { self.width = 1920; }
        if self.height < 120 || self.height > 2160 { self.height = 1080; }
        self.fps = match self.fps.trim() {
            "15" | "24" | "25" | "29.97" | "30" | "60" => self.fps.trim().to_string(),
            _ => "30".to_string(),
        };
        if self.profile != "low_latency" { self.profile = "high_quality".to_string(); }
        if self.encoder.is_empty() { self.encoder = "auto".to_string(); }
        if self.transport != "tcp" { self.transport = "udp".to_string(); }
        if !self.tx_freq_mhz.is_finite() || self.tx_freq_mhz < 70.0 || self.tx_freq_mhz > 6000.0 {
            self.tx_freq_mhz = 0.0;
        }
        if !self.sdr_token.bytes().all(|b| b >= 0x21 && b <= 0x7E) || self.sdr_token.len() > 256 {
            self.sdr_token.clear();
        }
        if self.tx_rf_port != 2 { self.tx_rf_port = 1; }
        if self.rx_rf_port != 2 { self.rx_rf_port = 1; }
        if self.vbitrate_kbps < 250 || self.vbitrate_kbps > 24000 { self.vbitrate_kbps = 1350; }
        if self.abitrate_kbps < 32 || self.abitrate_kbps > 320 { self.abitrate_kbps = 192; }
        let ac = self.audio_codec.trim().to_ascii_lowercase();
        self.audio_codec = if ac == "mp2" || ac == "mpeg2" { "mp2".to_string() } else { "aac".to_string() };
        if self.preview_pct != 0 && (self.preview_pct < 15 || self.preview_pct > 72) { self.preview_pct = 0; }
        if self.input_mode != "slideshow" && self.input_mode != "screen" && self.input_mode != "testcard" {
            self.input_mode = "camera".to_string();
        }
        if self.slideshow_sec < 1 || self.slideshow_sec > 600 { self.slideshow_sec = 5; }
        match self.pip_mode.as_str() {
            "off" | "top_left" | "top_right" | "bottom_left" | "bottom_right" | "center" => {}
            _ => self.pip_mode = "bottom_right".to_string(),
        }
        self.pip_size_pct = self.pip_size_pct.clamp(15, 50);
        if self.visca.proto != "tcp" { self.visca.proto = "udp".to_string(); }
        if self.visca.port <= 0 || self.visca.port > 65535 {
            self.visca.port = if self.visca.proto == "tcp" { 5678 } else { 52381 };
        }
    }

    pub fn merge_from(&mut self, j: &Json, allow_auth: bool) {
        if !j.is_obj() { return; }
        if j.has("sdr_ip") { self.sdr_ip = j.get("sdr_ip").as_str("").trim().to_string(); }
        if allow_auth && j.has("sdr_token") { self.sdr_token = j.get("sdr_token").as_str(""); }
        if allow_auth && j.has("sdr_user") { self.sdr_user = j.get("sdr_user").as_str(""); }
        if allow_auth && j.has("sdr_pass") { self.sdr_pass = j.get("sdr_pass").as_str(""); }
        if j.has("video_dev") { self.video_dev = j.get("video_dev").as_str(""); }
        if j.has("audio_dev") { self.audio_dev = j.get("audio_dev").as_str(""); }
        if j.has("width") { self.width = j.get("width").as_int(self.width as i64) as i32; }
        if j.has("height") { self.height = j.get("height").as_int(self.height as i64) as i32; }
        if j.has("fps") { self.fps = j.get("fps").as_str(&self.fps); }
        if j.has("profile") { self.profile = j.get("profile").as_str(&self.profile); }
        if j.has("encoder") { self.encoder = j.get("encoder").as_str(&self.encoder); }
        if j.has("bw_mhz") { self.bw_mhz = j.get("bw_mhz").as_num(self.bw_mhz); }
        if j.has("fec_rate") { self.fec_rate = j.get("fec_rate").as_str(&self.fec_rate); }
        if j.has("gi_sel") { self.gi_sel = j.get("gi_sel").as_int(self.gi_sel as i64) as i32; }
        if j.has("modulation") { self.modulation = j.get("modulation").as_str(&self.modulation); }
        if j.has("tx_freq_mhz") { self.tx_freq_mhz = j.get("tx_freq_mhz").as_num(self.tx_freq_mhz); }
        if j.has("tx_rf_port") { self.tx_rf_port = j.get("tx_rf_port").as_int(self.tx_rf_port as i64) as i32; }
        if j.has("rx_rf_port") { self.rx_rf_port = j.get("rx_rf_port").as_int(self.rx_rf_port as i64) as i32; }
        if j.has("transport") { self.transport = j.get("transport").as_str(&self.transport); }
        if j.has("vbitrate_kbps") { self.vbitrate_kbps = j.get("vbitrate_kbps").as_int(self.vbitrate_kbps as i64) as i32; }
        if j.has("abitrate_kbps") { self.abitrate_kbps = j.get("abitrate_kbps").as_int(self.abitrate_kbps as i64) as i32; }
        if j.has("audio_codec") { self.audio_codec = j.get("audio_codec").as_str(&self.audio_codec); }
        if j.has("audio_denoise") { self.audio_denoise = j.get("audio_denoise").as_bool(self.audio_denoise); }
        if j.has("audio_dynrange") { self.audio_dynrange = j.get("audio_dynrange").as_bool(self.audio_dynrange); }
        if j.has("arm_sdr_tx") { self.arm_sdr_tx = j.get("arm_sdr_tx").as_bool(self.arm_sdr_tx); }
        if j.has("preview_pct") { self.preview_pct = j.get("preview_pct").as_int(self.preview_pct as i64) as i32; }
        if j.has("latency_overlay") { self.latency_overlay = j.get("latency_overlay").as_bool(self.latency_overlay); }
        if j.has("debug_log") { self.debug_log = j.get("debug_log").as_bool(self.debug_log); }
        if j.has("debug_log_dir") { self.debug_log_dir = j.get("debug_log_dir").as_str("").trim().to_string(); }
        if j.has("input_mode") { self.input_mode = j.get("input_mode").as_str(&self.input_mode); }
        if j.has("slideshow_dir") { self.slideshow_dir = j.get("slideshow_dir").as_str("").trim().to_string(); }
        if j.has("slideshow_sec") { self.slideshow_sec = j.get("slideshow_sec").as_int(self.slideshow_sec as i64) as i32; }
        if j.has("slideshow_clip_full") { self.slideshow_clip_full = j.get("slideshow_clip_full").as_bool(self.slideshow_clip_full); }
        if j.has("pip_mode") { self.pip_mode = j.get("pip_mode").as_str(&self.pip_mode); }
        if j.has("pip_size_pct") { self.pip_size_pct = j.get("pip_size_pct").as_int(self.pip_size_pct as i64) as i32; }
        if j.has("pip_swap") { self.pip_swap = j.get("pip_swap").as_bool(self.pip_swap); }
        if j.has("tx_presets") { self.tx_presets = sanitize_presets_json(j.get("tx_presets")); }
        if j.has("visca") && j.get("visca").is_obj() {
            let vj = j.get("visca");
            if vj.has("enabled") { self.visca.enabled = vj.get("enabled").as_bool(self.visca.enabled); }
            if vj.has("host") { self.visca.host = vj.get("host").as_str("").trim().to_string(); }
            if vj.has("port") { self.visca.port = vj.get("port").as_int(self.visca.port as i64) as i32; }
            if vj.has("proto") { self.visca.proto = vj.get("proto").as_str(&self.visca.proto); }
        }
        self.normalize();
    }

    pub fn to_json(&self, include_token: bool) -> Json {
        let mut j = Json::object();
        j.set("sdr_ip", self.sdr_ip.as_str());
        if include_token {
            j.set("sdr_token", self.sdr_token.as_str());
            if !self.sdr_pass.is_empty() {
                j.set("sdr_pass", self.sdr_pass.as_str());
            }
        }
        j.set("has_sdr_token", !self.sdr_token.is_empty());
        j.set("has_saved_auth", !self.sdr_pass.is_empty());
        j.set("sdr_user", self.sdr_user.as_str());
        j.set("video_dev", self.video_dev.as_str());
        j.set("audio_dev", self.audio_dev.as_str());
        j.set("width", self.width);
        j.set("height", self.height);
        j.set("fps", self.fps.as_str());
        j.set("profile", self.profile.as_str());
        j.set("encoder", self.encoder.as_str());
        j.set("bw_mhz", self.bw_mhz);
        j.set("fec_rate", self.fec_rate.as_str());
        j.set("gi_sel", self.gi_sel);
        j.set("modulation", self.modulation.as_str());
        j.set("tx_freq_mhz", self.tx_freq_mhz);
        j.set("tx_rf_port", self.tx_rf_port);
        j.set("rx_rf_port", self.rx_rf_port);
        j.set("transport", self.transport.as_str());
        j.set("vbitrate_kbps", self.vbitrate_kbps);
        j.set("abitrate_kbps", self.abitrate_kbps);
        j.set("audio_codec", self.audio_codec.as_str());
        j.set("audio_denoise", self.audio_denoise);
        j.set("audio_dynrange", self.audio_dynrange);
        j.set("arm_sdr_tx", self.arm_sdr_tx);
        j.set("preview_pct", self.preview_pct);
        j.set("latency_overlay", self.latency_overlay);
        j.set("debug_log", self.debug_log);
        j.set("debug_log_dir", self.debug_log_dir.as_str());
        j.set("input_mode", self.input_mode.as_str());
        j.set("slideshow_dir", self.slideshow_dir.as_str());
        j.set("slideshow_sec", self.slideshow_sec);
        j.set("slideshow_clip_full", self.slideshow_clip_full);
        j.set("pip_mode", self.pip_mode.as_str());
        j.set("pip_size_pct", self.pip_size_pct);
        j.set("pip_swap", self.pip_swap);
        j.set("tx_presets", presets_to_json(&self.tx_presets));
        let mut vj = Json::object();
        vj.set("enabled", self.visca.enabled);
        vj.set("host", self.visca.host.as_str());
        vj.set("port", self.visca.port);
        vj.set("proto", self.visca.proto.as_str());
        j.set("visca", vj);
        j
    }
}

fn config_path() -> PathBuf {
    #[cfg(windows)]
    {
        if let Ok(ad) = env::var("APPDATA") {
            if !ad.is_empty() {
                return PathBuf::from(ad).join("dvbt_cam.json");
            }
        }
        let base = env::var("USERPROFILE").unwrap_or_else(|_| ".".to_string());
        PathBuf::from(base).join(".config").join("dvbt_cam.json")
    }
    #[cfg(unix)]
    {
        if let Ok(xdg) = env::var("XDG_CONFIG_HOME") {
            if !xdg.is_empty() {
                return PathBuf::from(xdg).join("dvbt_cam.json");
            }
        }
        let base = env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
        PathBuf::from(base).join(".config").join("dvbt_cam.json")
    }
}

pub fn load_saved_config() -> AppConfig {
    let mut cfg = AppConfig::default();
    let p = config_path();
    let raw = fs::read_to_string(&p).ok().or_else(|| {
        #[cfg(unix)]
        {
            let h = env::var("HOME").unwrap_or_default();
            if !h.is_empty() {
                let legacy = PathBuf::from(h).join(".config").join("dvbt_cam.json");
                if legacy != p {
                    return fs::read_to_string(legacy).ok();
                }
            }
        }
        None
    });
    if let Some(s) = raw {
        if let Some(j) = Json::parse(&s) {
            cfg.merge_from(&j, true);
        }
    }
    cfg.normalize();
    cfg
}

fn write_private_file(path: &Path, data: &[u8]) -> std::io::Result<()> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        let mut f = OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(true)
            .mode(0o600)
            .open(path)?;
        f.write_all(data)?;
        let _ = f.sync_all();
        Ok(())
    }
    #[cfg(not(unix))]
    {
        fs::write(path, data)
    }
}

pub fn save_config(cfg: &AppConfig) {
    let p = config_path();
    if let Some(par) = p.parent() {
        let _ = fs::create_dir_all(par);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let _ = fs::set_permissions(par, fs::Permissions::from_mode(0o700));
        }
    }
    let data = format!("{}\n", cfg.to_json(true).dump_pretty(2));
    let mut tmp = p.clone();
    tmp.set_extension("json.tmp");
    if write_private_file(&tmp, data.as_bytes()).is_ok() {
        if fs::rename(&tmp, &p).is_err() {
            let _ = write_private_file(&p, data.as_bytes());
            let _ = fs::remove_file(&tmp);
        }
    }
}

pub fn which_exe(name: &str) -> Option<PathBuf> {
    let candidates: Vec<String> = if cfg!(windows) && !name.to_ascii_lowercase().ends_with(".exe") {
        vec![format!("{}.exe", name), name.to_string()]
    } else {
        vec![name.to_string()]
    };
    // Check alongside our own executable first (lets Windows users drop ffmpeg.exe next to dvbt-cam-rs-win-x64.exe)
    if let Ok(exe) = env::current_exe() {
        if let Some(dir) = exe.parent() {
            for c in &candidates {
                let p = dir.join(c);
                if p.is_file() {
                    return Some(p);
                }
            }
        }
    }
    let path_env = env::var_os("PATH")?;
    for dir in env::split_paths(&path_env) {
        for c in &candidates {
            let cand = dir.join(c);
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    None
}

fn resolve_cmd_exe(name: &str) -> String {
    which_exe(name)
        .map(|p| p.to_string_lossy().to_string())
        .unwrap_or_else(|| name.to_string())
}

fn run_cmd_capture(argv: &[&str], timeout_ms: u64) -> (i32, String, String) {
    if argv.is_empty() {
        return (-1, String::new(), String::new());
    }
    let exe = resolve_cmd_exe(argv[0]);
    let mut cmd = Command::new(&exe);
    hide_console(&mut cmd);
    let mut child = match cmd
        .args(&argv[1..])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
    {
        Ok(c) => c,
        Err(_) => return (-1, String::new(), String::new()),
    };
    let mut out_pipe = child.stdout.take();
    let mut err_pipe = child.stderr.take();
    let t_out = thread::spawn(move || {
        let mut s = String::new();
        if let Some(ref mut p) = out_pipe {
            let _ = p.read_to_string(&mut s);
        }
        s
    });
    let t_err = thread::spawn(move || {
        let mut s = String::new();
        if let Some(ref mut p) = err_pipe {
            let _ = p.read_to_string(&mut s);
        }
        s
    });
    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    let rc = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st.code().unwrap_or(1),
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    break 1;
                }
                thread::sleep(Duration::from_millis(15));
            }
            Err(_) => break 1,
        }
    };
    let out = t_out.join().unwrap_or_default();
    let err = t_err.join().unwrap_or_default();
    (rc, out, err)
}

#[cfg(unix)]
fn parse_alsa_line(line: &str) -> Option<(String, String, String, String)> {
    // card N: SHORT [NAME], device M: SHORT [DNAME]
    let rest = line.strip_prefix("card ")?;
    let colon = rest.find(':')?;
    let cnum = rest[..colon].trim().to_string();
    let after_c = &rest[colon + 1..];
    let lb1 = after_c.find('[')?;
    let rb1 = after_c[lb1 + 1..].find(']')? + lb1 + 1;
    let cname = after_c[lb1 + 1..rb1].trim().to_string();
    let after_b1 = &after_c[rb1 + 1..];
    let dev_idx = after_b1.find("device ")?;
    let drest = &after_b1[dev_idx + 7..];
    let dcolon = drest.find(':')?;
    let dnum = drest[..dcolon].trim().to_string();
    let after_d = &drest[dcolon + 1..];
    let lb2 = after_d.find('[')?;
    let rb2 = after_d[lb2 + 1..].find(']')? + lb2 + 1;
    let dname = after_d[lb2 + 1..rb2].trim().to_string();
    Some((cnum, cname, dnum, dname))
}

#[cfg(unix)]
pub fn detect_devices() -> DeviceList {
    let mut dl = DeviceList {
        os_name: "Linux".to_string(),
        backend: "Linux V4L2 + Pulse/ALSA".to_string(),
        videos: Vec::new(),
        audios: vec![AudioDev {
            id: "none".to_string(),
            label: "No Audio (Silent AAC Track)".to_string(),
        }],
    };
    for i in 0..16 {
        let dev = format!("/dev/video{}", i);
        let f = match OpenOptions::new().read(true).write(true).custom_flags(0o4000).open(&dev) {
            Ok(f) => f,
            Err(_) => continue,
        };
        let mut cap = [0u8; 104];
        if unsafe { ioctl(f.as_raw_fd(), VIDIOC_QUERYCAP, cap.as_mut_ptr()) } == 0 {
            let caps = u32::from_le_bytes([cap[84], cap[85], cap[86], cap[87]]);
            let dev_caps = u32::from_le_bytes([cap[88], cap[89], cap[90], cap[91]]);
            let dc = if (caps & V4L2_CAP_DEVICE_CAPS) != 0 { dev_caps } else { caps };
            if (dc & V4L2_CAP_VIDEO_CAPTURE) != 0 {
                let mut has_mjpg = false;
                let mut fmts = Vec::new();
                for idx in 0u32..32 {
                    let mut fdsc = [0u8; 64];
                    fdsc[0..4].copy_from_slice(&idx.to_le_bytes());
                    fdsc[4..8].copy_from_slice(&1u32.to_le_bytes());
                    if unsafe { ioctl(f.as_raw_fd(), VIDIOC_ENUM_FMT, fdsc.as_mut_ptr()) } != 0 {
                        break;
                    }
                    let pf = u32::from_le_bytes([fdsc[44], fdsc[45], fdsc[46], fdsc[47]]);
                    let fourcc: String = fdsc[44..48]
                        .iter()
                        .map(|&b| if b.is_ascii_graphic() { b as char } else { '?' })
                        .collect();
                    if !fmts.contains(&fourcc) {
                        fmts.push(fourcc);
                    }
                    if pf == V4L2_PIX_FMT_MJPEG {
                        has_mjpg = true;
                    }
                }
                let mut card = c_str_from_bytes(&cap[16..48]);
                if card.is_empty() {
                    card = format!("Camera {}", dev);
                }
                // Non-destructive V4L2 colorimetry probe (VIDIOC_TRY_FMT / VIDIOC_G_FMT)
                const VIDIOC_G_FMT: u64 = 0xc0d05604;
                const VIDIOC_TRY_FMT: u64 = 0xc0d05640;
                let mut fmt = [0u8; 208];
                fmt[0..4].copy_from_slice(&1u32.to_le_bytes()); // V4L2_BUF_TYPE_VIDEO_CAPTURE
                let got_fmt = if has_mjpg {
                    fmt[8..12].copy_from_slice(&1280u32.to_le_bytes());
                    fmt[12..16].copy_from_slice(&720u32.to_le_bytes());
                    fmt[16..20].copy_from_slice(&V4L2_PIX_FMT_MJPEG.to_le_bytes());
                    unsafe { ioctl(f.as_raw_fd(), VIDIOC_TRY_FMT, fmt.as_mut_ptr()) == 0 }
                } else {
                    unsafe { ioctl(f.as_raw_fd(), VIDIOC_G_FMT, fmt.as_mut_ptr()) == 0 }
                };
                let (v4l2_cs, v4l2_ycbcr, v4l2_quant) = if got_fmt {
                    (
                        u32::from_le_bytes([fmt[32], fmt[33], fmt[34], fmt[35]]),
                        u32::from_le_bytes([fmt[44], fmt[45], fmt[46], fmt[47]]),
                        u32::from_le_bytes([fmt[48], fmt[49], fmt[50], fmt[51]]),
                    )
                } else {
                    (0, 0, 0)
                };
                // Exact Linux kernel V4L2_MAP_QUANTIZATION_DEFAULT(is_rgb=false, cs, ycbcr):
                // For YCbCr (MJPEG/YUYV), only V4L2_COLORSPACE_JPEG (7) or explicit FULL_RANGE (1) is full-range;
                // SRGB (8), REC709 (3), SMPTE170M (1), etc. all default to LIMITED RANGE (16-235)!
                let v4l2_limited = match v4l2_quant {
                    1 => false, // V4L2_QUANTIZATION_FULL_RANGE
                    2 => true,  // V4L2_QUANTIZATION_LIM_RANGE
                    _ => v4l2_cs != 7 && v4l2_cs != 0,
                };
                let v4l2_bt709 = v4l2_ycbcr == 2 || (v4l2_ycbcr == 0 && v4l2_cs == 3);
                dl.videos.push(VideoDev {
                    label: format!("{} ({})", card, dev),
                    id: dev,
                    mjpeg: has_mjpg,
                    v4l2_formats: fmts,
                    v4l2_limited,
                    v4l2_bt709,
                    v4l2_cs,
                    v4l2_ycbcr,
                    v4l2_quant,
                });
            }
        }
    }

    let mut has_pulse_default = false;
    if which_exe("pactl").is_some() {
        let (rc, out, _) = run_cmd_capture(&["pactl", "list", "sources"], 2000);
        if rc == 0 && !out.trim().is_empty() {
            has_pulse_default = true;
            dl.audios.push(AudioDev {
                id: "pulse:default".to_string(),
                label: "System Default Microphone (Pulse/PipeWire)".to_string(),
            });
            let mut cur_name = String::new();
            let mut cur_desc = String::new();
            let flush = |name: &str, desc: &str, audios: &mut Vec<AudioDev>| {
                if !name.is_empty() && !name.contains(".monitor") {
                    audios.push(AudioDev {
                        id: format!("pulse:{}", name),
                        label: format!("Mic: {}", if desc.is_empty() { name } else { desc }),
                    });
                }
            };
            for raw in out.lines() {
                let s = raw.trim();
                if s.starts_with("Source #") {
                    flush(&cur_name, &cur_desc, &mut dl.audios);
                    cur_name.clear();
                    cur_desc.clear();
                } else if let Some(rest) = s.strip_prefix("Name:") {
                    cur_name = rest.trim().to_string();
                } else if let Some(rest) = s.strip_prefix("Description:") {
                    cur_desc = rest.trim().to_string();
                }
            }
            flush(&cur_name, &cur_desc, &mut dl.audios);
        }
    }
    if !has_pulse_default {
        // PipeWire / PulseAudio minimal installs without pulseaudio-utils (pactl):
        if let Ok(rt) = env::var("XDG_RUNTIME_DIR") {
            let p_sock = Path::new(&rt).join("pulse").join("native");
            let pw_sock = Path::new(&rt).join("pipewire-0");
            if p_sock.exists() || pw_sock.exists() {
                dl.audios.push(AudioDev {
                    id: "pulse:default".to_string(),
                    label: "System Default Microphone (Pulse/PipeWire)".to_string(),
                });
            }
        }
    }

    let mut alsa_found = false;
    if which_exe("arecord").is_some() {
        let (rc, out, _) = run_cmd_capture(&["arecord", "-l"], 2000);
        if rc == 0 {
            for line in out.lines() {
                if let Some((cnum, cname, dnum, dname)) = parse_alsa_line(line.trim()) {
                    alsa_found = true;
                    dl.audios.push(AudioDev {
                        id: format!("alsa:plughw:{},{}", cnum, dnum),
                        label: format!("ALSA: {} — {} (hw:{},{})", cname, dname, cnum, dnum),
                    });
                }
            }
        }
    }
    if !alsa_found {
        // Pure-Rust fallback via /proc/asound/pcm when alsa-utils (arecord) is not installed
        if let Ok(pcm) = fs::read_to_string("/proc/asound/pcm") {
            for line in pcm.lines() {
                if !line.contains("capture") { continue; }
                let mut parts = line.split(':');
                let id_part = parts.next().unwrap_or("").trim();
                let name_part = parts.next().unwrap_or("").trim();
                if let Some((cs, ds)) = id_part.split_once('-') {
                    if let (Ok(cnum), Ok(dnum)) = (cs.trim().parse::<u32>(), ds.trim().parse::<u32>()) {
                        let lbl = if name_part.is_empty() { format!("hw:{},{}", cnum, dnum) } else { name_part.to_string() };
                        dl.audios.push(AudioDev {
                            id: format!("alsa:plughw:{},{}", cnum, dnum),
                            label: format!("ALSA: {} (hw:{},{})", lbl, cnum, dnum),
                        });
                    }
                }
            }
        }
    }
    dl
}

#[cfg(windows)]
pub fn detect_devices() -> DeviceList {
    let mut dl = DeviceList {
        os_name: "Windows".to_string(),
        backend: "Windows DirectShow".to_string(),
        videos: Vec::new(),
        audios: vec![AudioDev {
            id: "none".to_string(),
            label: "No Audio (Silent AAC Track)".to_string(),
        }],
    };
    if which_exe("ffmpeg").is_some() {
        let (_, _, err) = run_cmd_capture(
            &["ffmpeg", "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
            8000,
        );
        let mut section = String::new();
        let mut seen_v = BTreeSet::new();
        let mut seen_a = BTreeSet::new();
        for line in err.lines() {
            if line.contains("Alternative name") {
                continue;
            }
            if line.contains("DirectShow video devices") {
                section = "video".to_string();
                continue;
            }
            if line.contains("DirectShow audio devices") {
                section = "audio".to_string();
                continue;
            }
            let Some(q1) = line.find('"') else { continue };
            let Some(q2_rel) = line[q1 + 1..].find('"') else { continue };
            if q2_rel == 0 { continue; }
            let q2 = q1 + 1 + q2_rel;
            let name = line[q1 + 1..q2].to_string();
            let mut kinds: Vec<&str> = Vec::new();
            if let Some(lp_rel) = line[q2 + 1..].find('(') {
                let lp = q2 + 1 + lp_rel;
                if let Some(rp_rel) = line[lp + 1..].find(')') {
                    let tags = line[lp + 1..lp + 1 + rp_rel].to_ascii_lowercase();
                    if tags.contains("video") { kinds.push("video"); }
                    if tags.contains("audio") { kinds.push("audio"); }
                }
            }
            if kinds.is_empty() && (section == "video" || section == "audio") {
                kinds.push(if section == "video" { "video" } else { "audio" });
            }
            for k in kinds {
                if k == "video" && seen_v.insert(name.clone()) {
                    let varg = format!("video={}", name);
                    let (_, _, perr) = run_cmd_capture(
                        &["ffmpeg", "-hide_banner", "-list_options", "true", "-f", "dshow", "-i", &varg],
                        4000,
                    );
                    let mjpg = perr.to_ascii_lowercase().contains("vcodec=mjpeg");
                    dl.videos.push(VideoDev {
                        id: name.clone(),
                        label: name.clone(),
                        mjpeg: mjpg,
                        v4l2_formats: if mjpg { vec!["MJPG".to_string()] } else { Vec::new() },
                        v4l2_limited: false,
                        v4l2_bt709: false,
                        v4l2_cs: 0,
                        v4l2_ycbcr: 0,
                        v4l2_quant: 0,
                    });
                } else if k == "audio" && seen_a.insert(name.clone()) {
                    dl.audios.push(AudioDev {
                        id: format!("dshow:{}", name),
                        label: name.clone(),
                    });
                }
            }
        }
        let is_virt = |s: &str| {
            let sl = s.to_ascii_lowercase();
            ["droidcam", "virtual", "snap camera", "manycam", "ndi ", "screen"]
                .iter()
                .any(|k| sl.contains(k))
        };
        dl.videos.sort_by(|a, b| {
            let va = is_virt(&a.label);
            let vb = is_virt(&b.label);
            if va != vb {
                return va.cmp(&vb);
            }
            let oa = a.label.to_ascii_lowercase().contains("obsbot");
            let ob = b.label.to_ascii_lowercase().contains("obsbot");
            ob.cmp(&oa)
        });
    }
    dl
}

#[derive(Clone, Debug)]
pub struct SlideItem {
    pub path: PathBuf,
    pub name: String,
    pub is_video: bool,
}

fn nat_cmp(a: &str, b: &str) -> std::cmp::Ordering {
    let ab: Vec<char> = a.to_ascii_lowercase().chars().collect();
    let bb: Vec<char> = b.to_ascii_lowercase().chars().collect();
    let (mut i, mut j) = (0usize, 0usize);
    while i < ab.len() && j < bb.len() {
        if ab[i].is_ascii_digit() && bb[j].is_ascii_digit() {
            let i0 = i;
            while i < ab.len() && ab[i].is_ascii_digit() { i += 1; }
            let j0 = j;
            while j < bb.len() && bb[j].is_ascii_digit() { j += 1; }
            let na: u64 = ab[i0..i].iter().collect::<String>().parse().unwrap_or(0);
            let nb: u64 = bb[j0..j].iter().collect::<String>().parse().unwrap_or(0);
            if na != nb { return na.cmp(&nb); }
        } else {
            if ab[i] != bb[j] { return ab[i].cmp(&bb[j]); }
            i += 1;
            j += 1;
        }
    }
    ab.len().cmp(&bb.len())
}

pub fn scan_slideshow_dir(dir: &str) -> Vec<SlideItem> {
    let mut items = Vec::new();
    let d = dir.trim();
    if d.is_empty() { return items; }
    let rd = match fs::read_dir(d) {
        Ok(r) => r,
        Err(_) => return items,
    };
    const IMG_EXTS: &[&str] = &["jpg", "jpeg", "png", "bmp", "webp", "gif", "tif", "tiff"];
    const VID_EXTS: &[&str] = &["mp4", "mkv", "mov", "avi", "webm", "ts", "m4v", "mpg", "mpeg", "wmv", "flv"];
    for ent in rd.flatten() {
        let p = ent.path();
        if !p.is_file() { continue; }
        let name = ent.file_name().to_string_lossy().to_string();
        if name.starts_with('.') { continue; }
        let ext = p.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        if IMG_EXTS.contains(&ext.as_str()) {
            items.push(SlideItem { path: p, name, is_video: false });
        } else if VID_EXTS.contains(&ext.as_str()) {
            items.push(SlideItem { path: p, name, is_video: true });
        }
    }
    items.sort_by(|a, b| nat_cmp(&a.name, &b.name));
    items
}

pub fn scan_slideshow_summary(dir: &str) -> Json {
    let mut out = Json::object();
    let d = dir.trim();
    if d.is_empty() || !Path::new(d).is_dir() {
        out.set("ok", false);
        out.set("error", if d.is_empty() { "No folder selected" } else { "Folder does not exist" });
        out.set("total", 0i64);
        out.set("images", 0i64);
        out.set("videos", 0i64);
        return out;
    }
    let items = scan_slideshow_dir(d);
    let mut imgs = 0i64;
    let mut vids = 0i64;
    let mut names = Json::array();
    for (i, it) in items.iter().enumerate() {
        if it.is_video { vids += 1; } else { imgs += 1; }
        if i < 40 {
            names.push(it.name.as_str());
        }
    }
    out.set("ok", true);
    out.set("dir", d);
    out.set("total", items.len() as i64);
    out.set("images", imgs);
    out.set("videos", vids);
    out.set("files", names);
    out
}

pub fn browse_folder(initial: &str) -> Option<String> {
    let init = initial.trim();
    #[cfg(unix)]
    {
        if which_exe("zenity").is_some() {
            let mut cmd = Command::new("zenity");
            cmd.args(["--file-selection", "--directory", "--title=Select Slideshow Media Folder"]);
            if !init.is_empty() && Path::new(init).is_dir() {
                let mut f = init.to_string();
                if !f.ends_with('/') { f.push('/'); }
                cmd.arg(format!("--filename={}", f));
            }
            if let Ok(out) = cmd.output() {
                if out.status.success() {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    if !s.is_empty() { return Some(s); }
                }
            }
            return None;
        }
        if which_exe("kdialog").is_some() {
            let start = if !init.is_empty() && Path::new(init).is_dir() {
                fs::canonicalize(init).map(|p| p.to_string_lossy().to_string()).unwrap_or_else(|_| ".".to_string())
            } else {
                ".".to_string()
            };
            if let Ok(out) = Command::new("kdialog")
                .args(["--title", "Select Slideshow Media Folder", "--getexistingdirectory", &start])
                .output()
            {
                if out.status.success() {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    if !s.is_empty() { return Some(s); }
                }
            }
        }
        None
    }
    #[cfg(windows)]
    {
        let script = r#"Add-Type -AssemblyName System.Windows.Forms
$d = New-Object System.Windows.Forms.FolderBrowserDialog
$d.Description = 'Select Slideshow Media Folder (Images / Video Clips)'
$d.ShowNewFolderButton = $false
if ($env:DVBT_INIT_DIR -and (Test-Path -LiteralPath $env:DVBT_INIT_DIR)) { $d.SelectedPath = $env:DVBT_INIT_DIR }
if ($d.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) { Write-Output $d.SelectedPath }"#;
        let mut cmd = Command::new("powershell");
        hide_console(&mut cmd);
        cmd.args(["-NoProfile", "-NonInteractive", "-STA", "-Command", script]);
        if !init.is_empty() {
            cmd.env("DVBT_INIT_DIR", init);
        }
        if let Ok(out) = cmd.output() {
            if out.status.success() {
                let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                if !s.is_empty() { return Some(s); }
            }
        }
        None
    }
}

struct SlideshowFeedSpec {
    dir: String,
    w: i32,
    h: i32,
    fps_num: u64,
    fps_den: u64,
    slide_sec: i32,
    clip_full: bool,
}

fn read_exact_or_stop(rdr: &mut dyn Read, buf: &mut [u8], stop: &AtomicBool) -> bool {
    let mut off = 0usize;
    while off < buf.len() {
        if stop.load(Ordering::Relaxed) { return false; }
        match rdr.read(&mut buf[off..]) {
            Ok(0) | Err(_) => return false,
            Ok(n) => off += n,
        }
    }
    true
}

fn make_tv_black_yuv420(w: usize, h: usize) -> Vec<u8> {
    let y_len = w * h;
    let uv_len = (w * h) / 2;
    let mut v = vec![16u8; y_len + uv_len];
    for b in &mut v[y_len..] {
        *b = 128u8;
    }
    v
}

fn decode_image_yuv420(path: &Path, w: i32, h: i32, stop: &AtomicBool) -> Option<Vec<u8>> {
    let exe = resolve_cmd_exe("ffmpeg");
    let vf = format!(
        "scale={}:{}:force_original_aspect_ratio=decrease,pad={}:{}:(ow-iw)/2:(oh-ih)/2:black,setsar=1,scale=in_range=auto:out_range=tv:out_color_matrix=bt709,format=yuv420p",
        w, h, w, h
    );
    let mut cmd = Command::new(&exe);
    hide_console(&mut cmd);
    cmd.args([
        "-hide_banner", "-loglevel", "error", "-threads", "2",
        "-i", &path.to_string_lossy(),
        "-vf", &vf,
        "-frames:v", "1",
        "-f", "rawvideo", "-pix_fmt", "yuv420p", "pipe:1",
    ])
    .stdin(Stdio::null())
    .stdout(Stdio::piped())
    .stderr(Stdio::null());
    let mut ch = cmd.spawn().ok()?;
    let frame_bytes = (w as usize) * (h as usize) * 3 / 2;
    let mut buf = vec![0u8; frame_bytes];
    let ok = if let Some(mut out) = ch.stdout.take() {
        read_exact_or_stop(&mut out, &mut buf, stop)
    } else {
        false
    };
    let _ = ch.kill();
    let _ = ch.wait();
    if ok { Some(buf) } else { None }
}

fn run_slideshow_feeder(
    mut stdin: ChildStdin,
    stop: Arc<AtomicBool>,
    nav: Arc<AtomicI32>,
    now_lbl: Arc<Mutex<String>>,
    spec: SlideshowFeedSpec,
) {
    let w = (spec.w.max(160) & !1) as usize;
    let h = (spec.h.max(90) & !1) as usize;
    let frame_bytes = w * h * 3 / 2;
    let black = make_tv_black_yuv420(w, h);
    let fps_f = (spec.fps_num as f64) / (spec.fps_den as f64);
    let frames_per_slide = ((spec.slide_sec.max(1) as f64) * fps_f).round().max(1.0) as u64;

    let mut t0 = Instant::now();
    let mut f_idx: u64 = 0;

    let pace_and_write = |stdin: &mut ChildStdin, buf: &[u8], t0: &mut Instant, f_idx: &mut u64| -> bool {
        let target_ns = ((*f_idx as u128) * 1_000_000_000u128 * (spec.fps_den as u128)) / (spec.fps_num as u128);
        let target = *t0 + Duration::from_nanos(target_ns as u64);
        loop {
            if stop.load(Ordering::Relaxed) { return false; }
            let now = Instant::now();
            if now >= target {
                if now.duration_since(target) > Duration::from_millis(500) {
                    *t0 = now;
                    *f_idx = 0;
                }
                break;
            }
            let rem = target.duration_since(now);
            thread::sleep(rem.min(Duration::from_millis(15)));
        }
        if stdin.write_all(buf).is_err() {
            return false;
        }
        *f_idx += 1;
        true
    };

    let mut items = scan_slideshow_dir(&spec.dir);
    let mut idx: usize = 0;

    while !stop.load(Ordering::Relaxed) {
        if items.is_empty() {
            if let Ok(mut l) = now_lbl.lock() {
                *l = "No media in folder".to_string();
            }
            for _ in 0..30 {
                if !pace_and_write(&mut stdin, &black, &mut t0, &mut f_idx) {
                    return;
                }
            }
            items = scan_slideshow_dir(&spec.dir);
            idx = 0;
            continue;
        }
        if idx >= items.len() {
            items = scan_slideshow_dir(&spec.dir);
            idx = 0;
            if items.is_empty() { continue; }
        }
        let item = items[idx].clone();
        let total = items.len();
        if let Ok(mut l) = now_lbl.lock() {
            *l = format!("{}/{} · {}", idx + 1, total, item.name);
        }

        let mut nav_delta: i32 = 0;
        if !item.is_video {
            if let Some(frame) = decode_image_yuv420(&item.path, w as i32, h as i32, &stop) {
                for _ in 0..frames_per_slide {
                    let d = nav.swap(0, Ordering::Relaxed);
                    if d != 0 {
                        nav_delta = d;
                        break;
                    }
                    if !pace_and_write(&mut stdin, &frame, &mut t0, &mut f_idx) {
                        return;
                    }
                }
            } else if stop.load(Ordering::Relaxed) {
                return;
            }
        } else {
            let exe = resolve_cmd_exe("ffmpeg");
            let vf = format!(
                "fps={}/{},scale={}:{}:force_original_aspect_ratio=decrease,pad={}:{}:(ow-iw)/2:(oh-ih)/2:black,setsar=1,scale=in_range=auto:out_range=tv:out_color_matrix=bt709,format=yuv420p",
                spec.fps_num, spec.fps_den, w, h, w, h
            );
            let mut cmd = Command::new(&exe);
            hide_console(&mut cmd);
            cmd.args([
                "-hide_banner", "-loglevel", "error", "-threads", "2",
                "-i", &item.path.to_string_lossy(),
                "-an", "-sn", "-dn",
                "-vf", &vf,
                "-f", "rawvideo", "-pix_fmt", "yuv420p", "pipe:1",
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null());
            if let Ok(mut ch) = cmd.spawn() {
                let mut fbuf = vec![0u8; frame_bytes];
                let mut clip_frames: u64 = 0;
                if let Some(mut out) = ch.stdout.take() {
                    while !stop.load(Ordering::Relaxed) {
                        let d = nav.swap(0, Ordering::Relaxed);
                        if d != 0 {
                            nav_delta = d;
                            break;
                        }
                        if !spec.clip_full && clip_frames >= frames_per_slide {
                            break;
                        }
                        if !read_exact_or_stop(&mut out, &mut fbuf, &stop) {
                            break;
                        }
                        if !pace_and_write(&mut stdin, &fbuf, &mut t0, &mut f_idx) {
                            let _ = ch.kill();
                            let _ = ch.wait();
                            return;
                        }
                        clip_frames += 1;
                    }
                }
                let _ = ch.kill();
                let _ = ch.wait();
            }
        }

        if nav_delta < 0 {
            idx = if idx == 0 { items.len().saturating_sub(1) } else { idx - 1 };
        } else {
            idx += 1;
        }
    }
    if let Ok(mut l) = now_lbl.lock() {
        l.clear();
    }
}

enum FeederSpec {
    Slideshow(SlideshowFeedSpec),
    Screen {
        w: i32,
        h: i32,
        fps_num: u64,
        fps_den: u64,
    },
    TestCard {
        w: i32,
        h: i32,
        fps_num: u64,
        fps_den: u64,
    },
}

fn decode_testcard_bytes_yuv420(bytes: &[u8], w: i32, h: i32, stop: &AtomicBool) -> Option<Vec<u8>> {
    let tmp_path = env::temp_dir().join(format!("dvbt_cam_tc_{}.img", std::process::id()));
    fs::write(&tmp_path, bytes).ok()?;
    let exe = resolve_cmd_exe("ffmpeg");
    let vf = format!(
        "scale={w}:{h}:force_original_aspect_ratio=decrease:flags=lanczos,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2:black,setsar=1,scale=out_range=tv:out_color_matrix=bt709,format=yuv420p",
        w = w, h = h
    );
    let mut cmd = Command::new(&exe);
    hide_console(&mut cmd);
    cmd.args([
        "-hide_banner", "-loglevel", "error", "-threads", "2",
        "-i", &tmp_path.to_string_lossy(),
        "-vf", &vf,
        "-frames:v", "1",
        "-f", "rawvideo", "-pix_fmt", "yuv420p", "pipe:1",
    ])
    .stdin(Stdio::null())
    .stdout(Stdio::piped())
    .stderr(Stdio::null());
    let mut ch = cmd.spawn().ok()?;
    let frame_bytes = (w as usize) * (h as usize) * 3 / 2;
    let mut buf = vec![0u8; frame_bytes];
    let ok = if let Some(mut out) = ch.stdout.take() {
        read_exact_or_stop(&mut out, &mut buf, stop)
    } else {
        false
    };
    let _ = ch.kill();
    let _ = ch.wait();
    let _ = fs::remove_file(&tmp_path);
    if ok { Some(buf) } else { None }
}

fn run_testcard_feeder(
    mut stdin: ChildStdin,
    stop: Arc<AtomicBool>,
    tc_img: Arc<Mutex<(u64, Option<Arc<Vec<u8>>>)>>,
    w: i32,
    h: i32,
    fps_num: u64,
    fps_den: u64,
) {
    let wu = (w.max(160) & !1) as usize;
    let hu = (h.max(90) & !1) as usize;
    let mut cur_frame = make_tv_black_yuv420(wu, hu);
    let mut last_seq: u64 = 0;
    let mut t0 = Instant::now();
    let mut f_idx: u64 = 0;
    while !stop.load(Ordering::Relaxed) {
        let maybe_new = tc_img.lock().ok().and_then(|g| {
            if g.0 != last_seq {
                g.1.clone().map(|b| (g.0, b))
            } else {
                None
            }
        });
        if let Some((seq, bytes)) = maybe_new {
            if let Some(decoded) = decode_testcard_bytes_yuv420(&bytes, wu as i32, hu as i32, &stop) {
                cur_frame = decoded;
            }
            last_seq = seq;
        }
        let target_ns = ((f_idx as u128) * 1_000_000_000u128 * (fps_den as u128)) / (fps_num as u128);
        let target = t0 + Duration::from_nanos(target_ns as u64);
        loop {
            if stop.load(Ordering::Relaxed) { return; }
            let now = Instant::now();
            if now >= target {
                if now.duration_since(target) > Duration::from_millis(500) {
                    t0 = now;
                    f_idx = 0;
                }
                break;
            }
            let rem = target.duration_since(now);
            thread::sleep(rem.min(Duration::from_millis(12)));
        }
        if stdin.write_all(&cur_frame).is_err() {
            return;
        }
        f_idx += 1;
    }
}

fn make_black_jpeg(w: i32, h: i32) -> Vec<u8> {
    let exe = resolve_cmd_exe("ffmpeg");
    let mut cmd = Command::new(&exe);
    hide_console(&mut cmd);
    cmd.args([
        "-hide_banner", "-loglevel", "error",
        "-f", "lavfi", "-i", &format!("color=c=black:s={}x{}:d=1", w, h),
        "-frames:v", "1", "-c:v", "mjpeg", "-q:v", "8", "-f", "mjpeg", "pipe:1",
    ])
    .stdin(Stdio::null())
    .stdout(Stdio::piped())
    .stderr(Stdio::null());
    if let Ok(out) = cmd.output() {
        if out.status.success() && out.stdout.len() > 2 && out.stdout[0] == 0xFF && out.stdout[1] == 0xD8 {
            return out.stdout;
        }
    }
    Vec::new()
}

fn run_screen_feeder(
    mut stdin: ChildStdin,
    stop: Arc<AtomicBool>,
    screen_jpeg: Arc<Mutex<Option<Arc<Vec<u8>>>>>,
    w: i32,
    h: i32,
    fps_num: u64,
    fps_den: u64,
) {
    let black = make_black_jpeg(w.max(160) & !1, h.max(90) & !1);
    let mut t0 = Instant::now();
    let mut f_idx: u64 = 0;
    while !stop.load(Ordering::Relaxed) {
        let target_ns = ((f_idx as u128) * 1_000_000_000u128 * (fps_den as u128)) / (fps_num as u128);
        let target = t0 + Duration::from_nanos(target_ns as u64);
        loop {
            if stop.load(Ordering::Relaxed) { return; }
            let now = Instant::now();
            if now >= target {
                if now.duration_since(target) > Duration::from_millis(500) {
                    t0 = now;
                    f_idx = 0;
                }
                break;
            }
            let rem = target.duration_since(now);
            thread::sleep(rem.min(Duration::from_millis(12)));
        }
        let cur = screen_jpeg.lock().ok().and_then(|g| g.clone());
        let data: &[u8] = match cur.as_deref() {
            Some(v) if v.len() > 2 => v,
            _ => &black,
        };
        if data.is_empty() {
            thread::sleep(Duration::from_millis(20));
            continue;
        }
        if stdin.write_all(data).is_err() {
            return;
        }
        f_idx += 1;
    }
}

pub struct ManagedProc {
    pub pid: i32,
    stdin: Mutex<Option<ChildStdin>>,
    child: Mutex<Child>,
    pub exited: AtomicBool,
    pub feeder_stop: Arc<AtomicBool>,
}

impl ManagedProc {
    fn stop_graceful(&self, wait_ms: u64) {
        self.feeder_stop.store(true, Ordering::Relaxed);
        if self.exited.load(Ordering::Relaxed) {
            return;
        }
        if let Ok(mut guard) = self.stdin.lock() {
            if let Some(mut s) = guard.take() {
                let _ = s.write_all(b"q\n");
                let _ = s.flush();
            }
        }
        let deadline = Instant::now() + Duration::from_millis(wait_ms);
        while Instant::now() < deadline {
            if self.exited.load(Ordering::Relaxed) {
                return;
            }
            if let Ok(mut ch) = self.child.try_lock() {
                if let Ok(Some(_)) = ch.try_wait() {
                    self.exited.store(true, Ordering::Relaxed);
                    return;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        if self.exited.load(Ordering::Relaxed) {
            return;
        }
        #[cfg(unix)]
        {
            unsafe { kill(self.pid, 15); } // SIGTERM
            let d2 = Instant::now() + Duration::from_millis(700);
            while Instant::now() < d2 {
                if self.exited.load(Ordering::Relaxed) {
                    return;
                }
                if let Ok(mut ch) = self.child.try_lock() {
                    if let Ok(Some(_)) = ch.try_wait() {
                        self.exited.store(true, Ordering::Relaxed);
                        return;
                    }
                }
                thread::sleep(Duration::from_millis(25));
            }
            if !self.exited.load(Ordering::Relaxed) {
                unsafe { kill(self.pid, 9); } // SIGKILL
                if let Ok(mut ch) = self.child.lock() {
                    let _ = ch.wait();
                }
                self.exited.store(true, Ordering::Relaxed);
            }
        }
        #[cfg(windows)]
        {
            if let Ok(mut ch) = self.child.lock() {
                let _ = ch.kill();
                let _ = ch.wait();
            }
            self.exited.store(true, Ordering::Relaxed);
        }
    }

    fn wait_exit(&self) -> i32 {
        if let Ok(mut ch) = self.child.lock() {
            let rc = ch.wait().ok().and_then(|s| s.code()).unwrap_or(1);
            self.exited.store(true, Ordering::Relaxed);
            rc
        } else {
            1
        }
    }
}

pub struct EngineState {
    pub cfg: AppConfig,
    pub devices: DeviceList,
    pub last_error: String,
    pub mode: String,
    pub proc: Option<Arc<ManagedProc>>,
    pub started_at: Instant,
    pub last_client_seen: Option<Instant>,
    pub stats_line: String,
    pub cmd_str: String,
    pub stderr_log: VecDeque<String>,
    pub last_stats_log: Option<Instant>,
    pub stream_used_nvenc: bool,
    pub stream_fallback_tried: bool,
    pub stream_got_frames: i32,
    pub active_encoder: String,
    pub ping_until: Option<Instant>,
    pub last_ping_sent_ms: i64,
    pub ping_history: VecDeque<Json>,
    pub auto_login_failed_key: String,
}

struct LogState {
    log_to_disk: bool,
    logs_dir: String,
    live_log: VecDeque<String>,
}

struct FrameState {
    latest_jpeg: Option<Arc<Vec<u8>>>,
    frame_seq: u64,
}

pub struct CamEngine {
    pub state: Mutex<EngineState>,
    log_state: Mutex<LogState>,
    frame: (Mutex<FrameState>, Condvar),
    overlay_wake: (Mutex<()>, Condvar),
    hb_wake: (Mutex<u64>, Condvar),
    pub boot_id: String,
    runtime_tmp_dir: PathBuf,
    clock_file: String,
    bar_file: String,
    bar_font_file: String,
    ping_file: String,
    pub ffmpeg_ok: bool,
    input_tqs_ok: bool,
    pub nvenc_ok: bool,
    vt_ok: bool,
    gpu_name: String,
    nvenc_probe_err: String,
    nvenc_extra: Vec<String>,
    stop_bg: AtomicBool,
    slideshow_nav: Arc<AtomicI32>,
    slideshow_now: Arc<Mutex<String>>,
    screen_jpeg: Arc<Mutex<Option<Arc<Vec<u8>>>>>,
    testcard_img: Arc<Mutex<(u64, Option<Arc<Vec<u8>>>)>>,
}

impl CamEngine {
    pub fn new(initial_cfg: AppConfig, logs_dir: &str) -> Arc<Self> {
        let base_td = env::var("XDG_RUNTIME_DIR")
            .ok()
            .filter(|s| !s.is_empty() && Path::new(s).is_dir())
            .map(PathBuf::from)
            .unwrap_or_else(env::temp_dir);
        let runtime_tmp_dir = base_td.join(format!("dvbt-cam-{}", std::process::id()));
        let _ = fs::create_dir_all(&runtime_tmp_dir);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let _ = fs::set_permissions(&runtime_tmp_dir, fs::Permissions::from_mode(0o700));
        }
        let clock_file = runtime_tmp_dir.join("clock.txt").to_string_lossy().to_string();
        let bar_file = runtime_tmp_dir.join("bar.txt").to_string_lossy().to_string();
        let bar_font_file = runtime_tmp_dir.join("barcode.ttf").to_string_lossy().to_string();
        let ping_file = runtime_tmp_dir.join("ping.txt").to_string_lossy().to_string();
        ensure_barcode_font(&bar_font_file);

        let boot_id = unix_ms().to_string();
        let ffmpeg_ok = which_exe("ffmpeg").is_some();

        // Run independent startup probes concurrently (~2x faster cold-start)
        let (devices, input_tqs_ok, (gpu_name, nvenc_ok, nvenc_extra, nvenc_probe_err)) =
            thread::scope(|s| {
                let h_dev = s.spawn(detect_devices);
                let h_tqs = s.spawn(|| {
                    if !ffmpeg_ok {
                        return false;
                    }
                    let (rc, _, _) = run_cmd_capture(
                        &[
                            "ffmpeg", "-hide_banner", "-loglevel", "error",
                            "-thread_queue_size", "64", "-f", "lavfi", "-i", "color=c=black:s=64x64:d=0.01",
                            "-f", "null", "-",
                        ],
                        4000,
                    );
                    rc == 0
                });
                let h_gpu = s.spawn(|| {
                    let mut gpu = String::new();
                    if which_exe("nvidia-smi").is_some() {
                        let (rc, out, _) = run_cmd_capture(
                            &["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"],
                            3000,
                        );
                        if rc == 0 {
                            if let Some(first) = out.lines().next() {
                                gpu = first.trim().to_string();
                            }
                        }
                    }
                    let mut ok = false;
                    let mut extra_ok = Vec::new();
                    let mut probe_err = String::new();
                    if ffmpeg_ok {
                        let cands: [&[&str]; 4] = [
                            &["-cbr", "true", "-strict_gop", "1"],
                            &["-cbr", "true"],
                            &["-strict_gop", "1"],
                            &[],
                        ];
                        for extra in cands {
                            let mut cmd: Vec<&str> = vec![
                                "ffmpeg", "-hide_banner", "-loglevel", "error",
                                "-f", "lavfi", "-i", "color=c=black:s=1920x1080:r=30:d=0.1",
                                "-c:v", "h264_nvenc", "-profile:v", "baseline", "-level:v", "4.0",
                                "-preset", "p1", "-tune", "ull", "-rc", "cbr",
                            ];
                            cmd.extend_from_slice(extra);
                            cmd.extend_from_slice(&[
                                "-zerolatency", "1", "-delay", "0", "-bf", "0", "-no-scenecut", "1", "-aud", "1",
                                "-b:v", "1350k", "-minrate", "1350k", "-maxrate", "1350k", "-bufsize", "270k",
                                "-f", "null", "-",
                            ]);
                            let (rc, _, err_out) = run_cmd_capture(&cmd, 6000);
                            if rc == 0 {
                                ok = true;
                                extra_ok = extra.iter().map(|x| x.to_string()).collect();
                                probe_err.clear();
                                break;
                            }
                            probe_err = err_out.trim().to_string();
                        }
                    }
                    (gpu, ok, extra_ok, probe_err)
                });
                (h_dev.join().unwrap(), h_tqs.join().unwrap(), h_gpu.join().unwrap())
            });

        let init_logs_dir = if initial_cfg.debug_log_dir.is_empty() {
            logs_dir.to_string()
        } else {
            initial_cfg.debug_log_dir.clone()
        };
        let log_to_disk = initial_cfg.debug_log;

        let mut st = EngineState {
            cfg: initial_cfg,
            devices,
            last_error: String::new(),
            mode: "idle".to_string(),
            proc: None,
            started_at: Instant::now(),
            last_client_seen: None,
            stats_line: String::new(),
            cmd_str: String::new(),
            stderr_log: VecDeque::new(),
            last_stats_log: None,
            stream_used_nvenc: false,
            stream_fallback_tried: false,
            stream_got_frames: 0,
            active_encoder: String::new(),
            ping_until: None,
            last_ping_sent_ms: 0,
            ping_history: VecDeque::new(),
            auto_login_failed_key: String::new(),
        };
        reconcile_devices(&mut st);

        let eng = Arc::new(Self {
            state: Mutex::new(st),
            log_state: Mutex::new(LogState {
                log_to_disk,
                logs_dir: init_logs_dir,
                live_log: VecDeque::new(),
            }),
            frame: (
                Mutex::new(FrameState {
                    latest_jpeg: None,
                    frame_seq: 0,
                }),
                Condvar::new(),
            ),
            overlay_wake: (Mutex::new(()), Condvar::new()),
            hb_wake: (Mutex::new(0), Condvar::new()),
            boot_id,
            runtime_tmp_dir,
            clock_file,
            bar_file,
            bar_font_file,
            ping_file,
            ffmpeg_ok,
            input_tqs_ok,
            nvenc_ok,
            vt_ok: false,
            gpu_name,
            nvenc_probe_err,
            nvenc_extra,
            stop_bg: AtomicBool::new(false),
            slideshow_nav: Arc::new(AtomicI32::new(0)),
            slideshow_now: Arc::new(Mutex::new(String::new())),
            screen_jpeg: Arc::new(Mutex::new(None)),
            testcard_img: Arc::new(Mutex::new((0, None))),
        });

        atomic_write(&eng.clock_file, "TX 0000-00-00 00:00:00.000", 26);
        atomic_write(&eng.bar_file, &encode_optical_bar(), 18);
        atomic_write(&eng.ping_file, "", 0);

        let bg = Arc::clone(&eng);
        thread::spawn(move || bg.overlay_clock_loop());
        let bg_hb = Arc::clone(&eng);
        thread::spawn(move || bg_hb.tx_heartbeat_loop());

        {
            let s = eng.state.lock().unwrap();
            let na = s.devices.audios.len().saturating_sub(1);
            let cam0_info = s
                .devices
                .videos
                .first()
                .map(|v| format!(" cam0_v4l2=(cs={} q={} lim={} bt709={})", v.v4l2_cs, v.v4l2_quant, v.v4l2_limited, v.v4l2_bt709))
                .unwrap_or_default();
            eng.log_event(
                "INIT",
                &format!(
                    "native_rust=true os={} gpu={} nvenc_ok={} input_tqs={} videos={} audios={}{}",
                    s.devices.os_name,
                    if eng.gpu_name.is_empty() { "none" } else { &eng.gpu_name },
                    eng.nvenc_ok,
                    eng.input_tqs_ok,
                    s.devices.videos.len(),
                    na,
                    cam0_info
                ),
            );
        }
        eng
    }

    pub fn notify_overlay(&self) {
        let _g = self.overlay_wake.0.lock().unwrap();
        self.overlay_wake.1.notify_all();
    }

    pub fn notify_heartbeat(&self) {
        let mut g = self.hb_wake.0.lock().unwrap();
        *g = g.wrapping_add(1);
        self.hb_wake.1.notify_all();
    }

    pub fn shutdown_bg(&self) {
        self.stop_bg.store(true, Ordering::Relaxed);
        self.notify_overlay();
        self.notify_heartbeat();
        self.stop();
        let _ = fs::remove_dir_all(&self.runtime_tmp_dir);
    }

    fn tx_heartbeat_loop(&self) {
        // Native Rust deadman heartbeat thread: immune to Chromium background-tab/window throttling
        // and zero-wakeup when idle. Fires immediately on stream start and every 1.5 s while streaming.
        while !self.stop_bg.load(Ordering::Relaxed) {
            let gen_before = *self.hb_wake.0.lock().unwrap();
            let active = {
                let s = self.state.lock().unwrap();
                if s.mode == "streaming" && !s.cfg.sdr_ip.is_empty() && is_safe_host(&s.cfg.sdr_ip) {
                    Some((s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone()))
                } else {
                    None
                }
            };
            if let Some((ip, tok)) = active {
                let _ = crate::server::sdr_http_request(&ip, 8089, "/api/tx/heartbeat", "POST", "{}", 1500, &tok);
                let g = self.hb_wake.0.lock().unwrap();
                if *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                    drop(self.hb_wake.1.wait_timeout(g, Duration::from_millis(1500)));
                }
            } else {
                let mut g = self.hb_wake.0.lock().unwrap();
                while *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                    g = self.hb_wake.1.wait(g).unwrap();
                }
            }
        }
    }

    pub fn refresh_devices(&self) -> DeviceList {
        let d = detect_devices();
        let mut s = self.state.lock().unwrap();
        s.devices = d;
        reconcile_devices(&mut s);
        s.devices.clone()
    }

    fn overlay_clock_loop(&self) {
        let mut prev_ping = false;
        while !self.stop_bg.load(Ordering::Relaxed) {
            let (need, ping_on) = {
                let s = self.state.lock().unwrap();
                let need = s.mode == "streaming" && s.cfg.latency_overlay;
                let ping_on = s.ping_until.map(|u| Instant::now() < u).unwrap_or(false);
                (need, ping_on)
            };
            if need {
                atomic_write(&self.clock_file, &format!("TX {}", now_ymd_hms_ms()), 26);
                atomic_write(&self.bar_file, &encode_optical_bar(), 18);
                if ping_on != prev_ping {
                    atomic_write(&self.ping_file, if ping_on { "PING" } else { "" }, 0);
                    prev_ping = ping_on;
                }
                let g = self.overlay_wake.0.lock().unwrap();
                drop(self.overlay_wake.1.wait_timeout(g, Duration::from_millis(30)));
            } else {
                if prev_ping {
                    atomic_write(&self.ping_file, "", 0);
                    prev_ping = false;
                }
                // True event-driven sleep: 0 wakeups/sec when idle or overlay disabled
                let g = self.overlay_wake.0.lock().unwrap();
                drop(self.overlay_wake.1.wait(g));
            }
        }
    }

    pub fn trigger_ping(&self) -> i64 {
        let ms = unix_ms();
        {
            let mut s = self.state.lock().unwrap();
            s.last_ping_sent_ms = ms;
            s.ping_until = Some(Instant::now() + Duration::from_millis(550));
        }
        atomic_write(&self.ping_file, "PING", 4);
        self.notify_overlay();
        ms
    }

    pub fn add_ping_result(&self, body: &Json) {
        let mut s = self.state.lock().unwrap();
        let mut entry = Json::object();
        entry.set("time", now_hms());
        entry.set("total_ms", body.get("total_ms").clone());
        entry.set("rx_buf_ms", body.get("rx_buf_ms").clone());
        entry.set("rf_chain_ms", body.get("rf_chain_ms").clone());
        s.ping_history.push_back(entry);
        while s.ping_history.len() > 30 {
            s.ping_history.pop_front();
        }
    }

    pub fn sync_log_config(&self, enabled: bool, dir: &str) {
        let mut ls = self.log_state.lock().unwrap();
        ls.log_to_disk = enabled;
        ls.logs_dir = dir.trim().to_string();
    }

    pub fn log_event(&self, cat: &str, msg: &str) {
        let line = format!("[{}] [{}] {}", now_ymd_hms_ms(), cat, msg);
        let mut ls = self.log_state.lock().unwrap();
        ls.live_log.push_back(line.clone());
        while ls.live_log.len() > 250 {
            ls.live_log.pop_front();
        }
        if ls.log_to_disk && is_safe_dir_path(&ls.logs_dir) {
            let lp = Path::new(&ls.logs_dir).join("dvbt_cam_live.log");
            if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(lp) {
                let _ = writeln!(f, "{}", line);
            }
        }
    }

    pub fn clear_live_log(&self) {
        self.log_state.lock().unwrap().live_log.clear();
    }

    pub fn nav_slideshow(&self, dir: i32) {
        if dir != 0 {
            self.slideshow_nav.store(if dir > 0 { 1 } else { -1 }, Ordering::Relaxed);
        }
    }

    pub fn push_screen_jpeg(&self, data: Vec<u8>) {
        if data.len() > 2 && data[0] == 0xFF && data[1] == 0xD8 {
            if let Ok(mut g) = self.screen_jpeg.lock() {
                *g = Some(Arc::new(data));
            }
        }
    }

    pub fn clear_screen_jpeg(&self) {
        if let Ok(mut g) = self.screen_jpeg.lock() {
            *g = None;
        }
    }

    pub fn set_testcard_image(&self, data: Vec<u8>) -> bool {
        let is_png = data.len() > 8 && &data[..4] == b"\x89PNG";
        let is_jpg = data.len() > 2 && data[0] == 0xFF && data[1] == 0xD8;
        if !is_png && !is_jpg {
            return false;
        }
        if let Ok(mut g) = self.testcard_img.lock() {
            g.0 = g.0.wrapping_add(1).max(1);
            g.1 = Some(Arc::new(data));
            return true;
        }
        false
    }

    pub fn stop(&self) {
        let old = {
            let mut s = self.state.lock().unwrap();
            s.stats_line.clear();
            s.last_error.clear();
            s.mode = "idle".to_string();
            s.proc.take()
        };
        if let Ok(mut l) = self.slideshow_now.lock() {
            l.clear();
        }
        if let Some(p) = old {
            p.stop_graceful(1500);
        }
    }

    fn append_webcam_input(&self, args: &mut Vec<String>, s: &EngineState, cap_w: i32, cap_h: i32, cap_fps: &str) {
        let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
        let use_mjpeg = vdev_info.map(|v| v.mjpeg).unwrap_or(true);
        let v4l2_lim = vdev_info.map(|v| v.v4l2_limited).unwrap_or(false);
        if self.input_tqs_ok {
            args.push("-thread_queue_size".to_string());
            args.push("64".to_string());
        }
        args.push("-threads".to_string());
        args.push("2".to_string());
        #[cfg(unix)]
        {
            if v4l2_lim {
                args.push("-color_range".to_string());
                args.push("tv".to_string());
            }
            args.push("-f".to_string());
            args.push("v4l2".to_string());
            if use_mjpeg {
                args.push("-input_format".to_string());
                args.push("mjpeg".to_string());
            }
            args.extend([
                "-video_size".to_string(),
                format!("{}x{}", cap_w, cap_h),
                "-framerate".to_string(),
                cap_fps.to_string(),
                "-i".to_string(),
                s.cfg.video_dev.clone(),
            ]);
        }
        #[cfg(windows)]
        {
            let _ = v4l2_lim;
            args.push("-f".to_string());
            args.push("dshow".to_string());
            if use_mjpeg {
                args.push("-vcodec".to_string());
                args.push("mjpeg".to_string());
            }
            args.extend([
                "-video_size".to_string(),
                format!("{}x{}", cap_w, cap_h),
                "-framerate".to_string(),
                cap_fps.to_string(),
                "-rtbufsize".to_string(),
                "100M".to_string(),
                "-i".to_string(),
                format!("video={}", s.cfg.video_dev),
            ]);
        }
    }

    fn append_audio_input(&self, args: &mut Vec<String>, s: &EngineState) {
        let add_tqs = |a: &mut Vec<String>, ok: bool, sz: &str| {
            if ok {
                a.push("-thread_queue_size".to_string());
                a.push(sz.to_string());
            }
        };
        #[cfg(unix)]
        {
            if let Some(rest) = s.cfg.audio_dev.strip_prefix("pulse:") {
                add_tqs(args, self.input_tqs_ok, "256");
                args.extend(["-f", "pulse", "-ar", "48000", "-ac", "2", "-i", rest].iter().map(|x| x.to_string()));
            } else if let Some(rest) = s.cfg.audio_dev.strip_prefix("alsa:") {
                add_tqs(args, self.input_tqs_ok, "256");
                args.extend(["-f", "alsa", "-ar", "48000", "-ac", "2", "-i", rest].iter().map(|x| x.to_string()));
            } else {
                args.extend(
                    ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
                        .iter()
                        .map(|x| x.to_string()),
                );
            }
        }
        #[cfg(windows)]
        {
            if let Some(rest) = s.cfg.audio_dev.strip_prefix("dshow:") {
                add_tqs(args, self.input_tqs_ok, "256");
                args.extend([
                    "-f".to_string(),
                    "dshow".to_string(),
                    "-audio_buffer_size".to_string(),
                    "20".to_string(),
                    "-i".to_string(),
                    format!("audio={}", rest),
                ]);
            } else {
                args.extend(
                    ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
                        .iter()
                        .map(|x| x.to_string()),
                );
            }
        }
    }

    fn pip_geometry(cfg: &AppConfig) -> (i32, i32, String, String) {
        let w = (cfg.width.clamp(160, 3840)) & !1;
        let h = (cfg.height.clamp(120, 2160)) & !1;
        let pct = cfg.pip_size_pct.clamp(15, 50);
        let pip_w = (((w * pct) / 100).max(160)) & !1;
        let pip_h = (((h * pct) / 100).max(90)) & !1;
        let m = ((h * 3) / 100).max(16);
        let (ox, oy) = match cfg.pip_mode.as_str() {
            "top_left" => (format!("{}", m), format!("{}", m)),
            "top_right" => (format!("W-w-{}", m), format!("{}", m)),
            "bottom_left" => (format!("{}", m), format!("H-h-{}", m)),
            "center" => ("(W-w)/2".to_string(), "(H-h)/2".to_string()),
            _ => (format!("W-w-{}", m), format!("H-h-{}", m)),
        };
        (pip_w, pip_h, ox, oy)
    }

    fn parse_out_fps(fps: &str) -> (String, u64, u64) {
        if fps == "30" || fps == "29.97" {
            ("30000/1001".to_string(), 30000, 1001)
        } else {
            let n = fps.parse::<u64>().unwrap_or(30).clamp(5, 60);
            (n.to_string(), n, 1)
        }
    }

    fn build_slideshow_inputs(
        &self,
        s: &EngineState,
        with_audio: bool,
    ) -> (Vec<String>, FeederSpec, bool, String) {
        let w = (s.cfg.width.clamp(160, 3840)) & !1;
        let h = (s.cfg.height.clamp(120, 2160)) & !1;
        let (out_fps, fps_num, fps_den) = Self::parse_out_fps(&s.cfg.fps);
        let has_pip = s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
        let (pip_w, pip_h, _, _) = Self::pip_geometry(&s.cfg);
        let (ss_w, ss_h) = if has_pip && s.cfg.pip_swap { (pip_w, pip_h) } else { (w, h) };

        let mut args: Vec<String> = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning", "-stats",
            "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
            "-err_detect", "ignore_err",
            "-filter_threads", "2",
            "-filter_complex_threads", "2",
        ]
        .iter()
        .map(|x| x.to_string())
        .collect();
        if self.input_tqs_ok {
            args.push("-thread_queue_size".to_string());
            args.push("64".to_string());
        }
        args.extend([
            "-f".to_string(), "rawvideo".to_string(),
            "-pix_fmt".to_string(), "yuv420p".to_string(),
            "-video_size".to_string(), format!("{}x{}", ss_w, ss_h),
            "-framerate".to_string(), out_fps,
            "-i".to_string(), "pipe:0".to_string(),
        ]);
        if has_pip {
            let cap_fps = if s.cfg.fps == "29.97" || s.cfg.fps == "30" { "30" } else { s.cfg.fps.as_str() };
            let (cw, ch) = if s.cfg.pip_swap {
                if w > 1280 || h > 720 { (1920, 1080) } else { (1280, 720) }
            } else {
                (1280, 720)
            };
            self.append_webcam_input(&mut args, s, cw, ch, cap_fps);
        }
        if with_audio {
            self.append_audio_input(&mut args, s);
        }
        let audio_map = if has_pip { "2:a:0".to_string() } else { "1:a:0".to_string() };
        let spec = SlideshowFeedSpec {
            dir: s.cfg.slideshow_dir.clone(),
            w: ss_w,
            h: ss_h,
            fps_num,
            fps_den,
            slide_sec: s.cfg.slideshow_sec,
            clip_full: s.cfg.slideshow_clip_full,
        };
        (args, FeederSpec::Slideshow(spec), has_pip, audio_map)
    }

    fn build_screen_inputs(
        &self,
        s: &EngineState,
        with_audio: bool,
    ) -> (Vec<String>, FeederSpec, bool, String) {
        let w = (s.cfg.width.clamp(160, 3840)) & !1;
        let h = (s.cfg.height.clamp(120, 2160)) & !1;
        let (out_fps, fps_num, fps_den) = Self::parse_out_fps(&s.cfg.fps);
        let has_pip = s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
        let (pip_w, pip_h, _, _) = Self::pip_geometry(&s.cfg);
        let (ss_w, ss_h) = if has_pip && s.cfg.pip_swap { (pip_w, pip_h) } else { (w, h) };

        let mut args: Vec<String> = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning", "-stats",
            "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
            "-err_detect", "ignore_err",
            "-probesize", "65536", "-analyzeduration", "100000",
            "-filter_threads", "2",
            "-filter_complex_threads", "2",
        ]
        .iter()
        .map(|x| x.to_string())
        .collect();
        if self.input_tqs_ok {
            args.push("-thread_queue_size".to_string());
            args.push("64".to_string());
        }
        args.extend([
            "-threads".to_string(), "2".to_string(),
            "-f".to_string(), "image2pipe".to_string(),
            "-vcodec".to_string(), "mjpeg".to_string(),
            "-framerate".to_string(), out_fps,
            "-i".to_string(), "pipe:0".to_string(),
        ]);
        if has_pip {
            let cap_fps = if s.cfg.fps == "29.97" || s.cfg.fps == "30" { "30" } else { s.cfg.fps.as_str() };
            let (cw, ch) = if s.cfg.pip_swap {
                if w > 1280 || h > 720 { (1920, 1080) } else { (1280, 720) }
            } else {
                (1280, 720)
            };
            self.append_webcam_input(&mut args, s, cw, ch, cap_fps);
        }
        if with_audio {
            self.append_audio_input(&mut args, s);
        }
        let audio_map = if has_pip { "2:a:0".to_string() } else { "1:a:0".to_string() };
        let spec = FeederSpec::Screen {
            w: ss_w,
            h: ss_h,
            fps_num,
            fps_den,
        };
        (args, spec, has_pip, audio_map)
    }

    fn build_testcard_inputs(
        &self,
        s: &EngineState,
        with_audio: bool,
    ) -> (Vec<String>, FeederSpec, bool, String) {
        let w = (s.cfg.width.clamp(160, 3840)) & !1;
        let h = (s.cfg.height.clamp(120, 2160)) & !1;
        let (out_fps, fps_num, fps_den) = Self::parse_out_fps(&s.cfg.fps);
        let mut args: Vec<String> = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning", "-stats",
            "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
            "-err_detect", "ignore_err",
            "-filter_threads", "2",
            "-filter_complex_threads", "2",
        ]
        .iter()
        .map(|x| x.to_string())
        .collect();
        if self.input_tqs_ok {
            args.push("-thread_queue_size".to_string());
            args.push("64".to_string());
        }
        args.extend([
            "-f".to_string(), "rawvideo".to_string(),
            "-pix_fmt".to_string(), "yuv420p".to_string(),
            "-video_size".to_string(), format!("{}x{}", w, h),
            "-framerate".to_string(), out_fps,
            "-i".to_string(), "pipe:0".to_string(),
        ]);
        if with_audio {
            self.append_audio_input(&mut args, s);
        }
        let spec = FeederSpec::TestCard {
            w,
            h,
            fps_num,
            fps_den,
        };
        (args, spec, false, "1:a:0".to_string())
    }

    fn build_capture_inputs(&self, s: &EngineState, with_audio: bool, _preview_only: bool) -> (Vec<String>, String) {
        let w = s.cfg.width.clamp(160, 3840);
        let h = s.cfg.height.clamp(120, 2160);
        let cap_fps = if s.cfg.fps == "29.97" || s.cfg.fps == "30" {
            "30".to_string()
        } else {
            s.cfg.fps.clone()
        };
        let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
        let use_mjpeg = vdev_info.map(|v| v.mjpeg).unwrap_or(true);
        let v4l2_lim = vdev_info.map(|v| v.v4l2_limited).unwrap_or(false);
        let (cap_w, cap_h) = if use_mjpeg && !((w == 1920 && h == 1080) || (w == 1280 && h == 720)) {
            if w > 1280 || h > 720 { (1920, 1080) } else { (1280, 720) }
        } else {
            (w, h)
        };
        let mut args: Vec<String> = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning", "-stats",
            "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
            "-err_detect", "ignore_err",
            "-probesize", "1M", "-analyzeduration", "150000",
            "-filter_threads", "2",
            "-filter_complex_threads", "2",
        ]
        .iter()
        .map(|x| x.to_string())
        .collect();
        let add_tqs = |a: &mut Vec<String>, ok: bool, sz: &str| {
            if ok {
                a.push("-thread_queue_size".to_string());
                a.push(sz.to_string());
            }
        };
        add_tqs(&mut args, self.input_tqs_ok, "64");
        // Cap MJPEG decoder to 2 threads (avoids 24-thread frame buffering & 180MB RSS on high-core CPUs)
        args.push("-threads".to_string());
        args.push("2".to_string());
        #[cfg(unix)]
        {
            if v4l2_lim {
                // Tell FFmpeg's mjpeg/v4l2 decoder the camera sends TV-range (16-235) YUV so
                // preview expands cleanly to 0-255 and TX never double-squashes to 28-218!
                args.push("-color_range".to_string());
                args.push("tv".to_string());
            }
            args.push("-f".to_string());
            args.push("v4l2".to_string());
            if use_mjpeg {
                args.push("-input_format".to_string());
                args.push("mjpeg".to_string());
            }
            args.extend([
                "-video_size".to_string(),
                format!("{}x{}", cap_w, cap_h),
                "-framerate".to_string(),
                cap_fps,
                "-i".to_string(),
                s.cfg.video_dev.clone(),
            ]);
            if with_audio {
                if let Some(rest) = s.cfg.audio_dev.strip_prefix("pulse:") {
                    add_tqs(&mut args, self.input_tqs_ok, "256");
                    args.extend(["-f", "pulse", "-ar", "48000", "-ac", "2", "-i", rest].iter().map(|x| x.to_string()));
                } else if let Some(rest) = s.cfg.audio_dev.strip_prefix("alsa:") {
                    add_tqs(&mut args, self.input_tqs_ok, "256");
                    args.extend(["-f", "alsa", "-ar", "48000", "-ac", "2", "-i", rest].iter().map(|x| x.to_string()));
                } else {
                    args.extend(
                        ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
                            .iter()
                            .map(|x| x.to_string()),
                    );
                }
            }
        }
        #[cfg(windows)]
        {
            let _ = v4l2_lim;
            args.push("-f".to_string());
            args.push("dshow".to_string());
            if use_mjpeg {
                args.push("-vcodec".to_string());
                args.push("mjpeg".to_string());
            }
            args.extend([
                "-video_size".to_string(),
                format!("{}x{}", cap_w, cap_h),
                "-framerate".to_string(),
                cap_fps,
                "-rtbufsize".to_string(),
                "100M".to_string(),
                "-i".to_string(),
                format!("video={}", s.cfg.video_dev),
            ]);
            if with_audio {
                if let Some(rest) = s.cfg.audio_dev.strip_prefix("dshow:") {
                    add_tqs(&mut args, self.input_tqs_ok, "256");
                    args.extend([
                        "-f".to_string(),
                        "dshow".to_string(),
                        "-audio_buffer_size".to_string(),
                        "20".to_string(),
                        "-i".to_string(),
                        format!("audio={}", rest),
                    ]);
                } else {
                    args.extend(
                        ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
                            .iter()
                            .map(|x| x.to_string()),
                    );
                }
            }
        }
        (args, "1:a:0".to_string())
    }

    pub fn start_preview(self: &Arc<Self>, override_cfg: Option<&Json>) -> bool {
        let (old, vdev, is_ss, is_scr, is_tc, has_pip) = {
            let mut s = self.state.lock().unwrap();
            if let Some(ov) = override_cfg {
                if ov.get("auto").as_bool(false)
                    && (s.mode == "streaming" || s.mode == "preview")
                    && s.proc.as_ref().map(|p| !p.exited.load(Ordering::Relaxed)).unwrap_or(false)
                {
                    return true;
                }
                s.cfg.merge_from(ov, false);
                reconcile_devices(&mut s);
                save_config(&s.cfg);
            }
            let is_ss = s.cfg.input_mode == "slideshow";
            let is_scr = s.cfg.input_mode == "screen";
            let is_tc = s.cfg.input_mode == "testcard";
            let has_pip = (is_ss || is_scr) && s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
            if is_ss {
                if s.cfg.slideshow_dir.is_empty() || !Path::new(&s.cfg.slideshow_dir).is_dir() {
                    s.last_error = "Select a valid Slideshow folder first.".to_string();
                    return false;
                }
                if scan_slideshow_dir(&s.cfg.slideshow_dir).is_empty() {
                    s.last_error = "No supported images or video clips found in slideshow folder.".to_string();
                    return false;
                }
            } else if !is_scr && !is_tc && s.cfg.video_dev.is_empty() {
                s.last_error = "No USB webcam selected or detected.".to_string();
                return false;
            }
            s.last_error.clear();
            s.active_encoder.clear();
            s.mode = "idle".to_string();
            (s.proc.take(), s.cfg.video_dev.clone(), is_ss, is_scr, is_tc, has_pip)
        };
        let is_pipe = is_ss || is_scr || is_tc;
        if let Some(p) = old {
            p.stop_graceful(1200);
            thread::sleep(Duration::from_millis(80));
        }
        if !is_pipe || has_pip {
            cam_ctrl::ensure_awake(&vdev);
        }
        let (cmd, feed_spec) = {
            let s = self.state.lock().unwrap();
            if is_pipe {
                let (mut c, spec, pip_on, _) = if is_tc {
                    self.build_testcard_inputs(&s, false)
                } else if is_scr {
                    self.build_screen_inputs(&s, false)
                } else {
                    self.build_slideshow_inputs(&s, false)
                };
                let (out_fps, _, _) = Self::parse_out_fps(&s.cfg.fps);
                let w = (s.cfg.width.clamp(160, 3840)) & !1;
                let h = (s.cfg.height.clamp(120, 2160)) & !1;
                let (pip_w, pip_h, ox, oy) = Self::pip_geometry(&s.cfg);
                let (ss_w, ss_h) = if pip_on && s.cfg.pip_swap { (pip_w, pip_h) } else { (w, h) };
                let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
                let in_r = if vdev_info.map(|v| v.v4l2_limited).unwrap_or(false) { "tv" } else { "auto" };
                let in_m = if vdev_info.map(|v| v.v4l2_bt709).unwrap_or(false) { "bt709" } else { "auto" };
                let s0_pre = if is_scr {
                    format!(
                        "fps={fps},setpts=PTS-STARTPTS,scale={sw}:{sh}:force_original_aspect_ratio=decrease:in_range=full:out_range=tv:in_color_matrix=bt601:out_color_matrix=bt709:flags=fast_bilinear,pad={sw}:{sh}:(ow-iw)/2:(oh-ih)/2:black,setsar=1,format=yuv420p",
                        fps = out_fps, sw = ss_w, sh = ss_h
                    )
                } else {
                    format!("fps={},setpts=PTS-STARTPTS", out_fps)
                };
                let fc = if !pip_on {
                    format!(
                        "[0:v]{pre},scale=960:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        pre = s0_pre
                    )
                } else if !s.cfg.pip_swap {
                    format!(
                        "[0:v]{pre}[base];\
                         [1:v]fps={fps},setpts=PTS-STARTPTS,scale={pw}:{ph}:in_range={ir}:out_range=tv:in_color_matrix={im}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p,pad=iw+8:ih+8:4:4:color=0x22262e[pip];\
                         [base][pip]overlay=x={ox}:y={oy}:shortest=0:eof_action=repeat,scale=960:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        pre = s0_pre, fps = out_fps, pw = pip_w, ph = pip_h, ir = in_r, im = in_m, ox = ox, oy = oy
                    )
                } else {
                    format!(
                        "[1:v]fps={fps},setpts=PTS-STARTPTS,scale={w}:{h}:in_range={ir}:out_range=tv:in_color_matrix={im}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p[base];\
                         [0:v]{pre},pad=iw+8:ih+8:4:4:color=0x22262e[pip];\
                         [base][pip]overlay=x={ox}:y={oy}:shortest=0:eof_action=repeat,scale=960:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        fps = out_fps, w = w, h = h, ir = in_r, im = in_m, pre = s0_pre, ox = ox, oy = oy
                    )
                };
                c.extend([
                    "-filter_complex".to_string(), fc,
                    "-map".to_string(), "[vprev]".to_string(),
                    "-threads".to_string(), "2".to_string(),
                    "-c:v".to_string(), "mjpeg".to_string(),
                    "-q:v".to_string(), "4".to_string(),
                    "-flush_packets".to_string(), "1".to_string(),
                    "-f".to_string(), "image2pipe".to_string(), "pipe:1".to_string(),
                ]);
                (c, Some(spec))
            } else {
                let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
                let use_mjpeg = vdev_info.map(|v| v.mjpeg).unwrap_or(true);
                let v4l2_lim = vdev_info.map(|v| v.v4l2_limited).unwrap_or(false);
                let v4l2_709 = vdev_info.map(|v| v.v4l2_bt709).unwrap_or(false);
                let (mut c, _) = self.build_capture_inputs(&s, false, true);
                if use_mjpeg && !v4l2_lim {
                    // Zero-copy 720p30 hardware MJPEG passthrough: 0% FFmpeg encode/decode CPU, -56% WebKit decode CPU
                    c.extend(
                        ["-c:v", "copy", "-flush_packets", "1", "-f", "image2pipe", "pipe:1"]
                            .iter()
                            .map(|x| x.to_string()),
                    );
                } else {
                    // Expand limited-range (16-235) or raw YUYV/NV12 into crisp full-range (0-255) JPEG
                    let in_r = if v4l2_lim { "tv" } else { "auto" };
                    let in_m = if v4l2_709 { "bt709" } else { "auto" };
                    let vf = format!(
                        "scale=960:-2:in_range={}:out_range=full:in_color_matrix={}:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p",
                        in_r, in_m
                    );
                    c.extend(
                        [
                            "-vf", vf.as_str(),
                            "-fps_mode", "passthrough", "-threads", "2",
                            "-c:v", "mjpeg", "-q:v", "4", "-flush_packets", "1",
                            "-f", "image2pipe", "pipe:1",
                        ]
                        .iter()
                        .map(|x| x.to_string()),
                    );
                }
                (c, None)
            }
        };
        self.spawn_ffmpeg(cmd, "preview", feed_spec)
    }

    pub fn start_stream(self: &Arc<Self>, override_cfg: Option<&Json>, force_sw: bool) -> bool {
        let (old, vdev, is_ss, is_scr, is_tc, has_pip) = {
            let mut s = self.state.lock().unwrap();
            if let Some(ov) = override_cfg {
                s.cfg.merge_from(ov, false);
                reconcile_devices(&mut s);
                save_config(&s.cfg);
            }
            if s.cfg.sdr_ip.is_empty() || !is_safe_host(&s.cfg.sdr_ip) {
                s.last_error = "Enter a valid LibreSDR IP address first.".to_string();
                return false;
            }
            let is_ss = s.cfg.input_mode == "slideshow";
            let is_scr = s.cfg.input_mode == "screen";
            let is_tc = s.cfg.input_mode == "testcard";
            let has_pip = (is_ss || is_scr) && s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
            if is_ss {
                if s.cfg.slideshow_dir.is_empty() || !Path::new(&s.cfg.slideshow_dir).is_dir() {
                    s.last_error = "Select a valid Slideshow folder first.".to_string();
                    return false;
                }
                if scan_slideshow_dir(&s.cfg.slideshow_dir).is_empty() {
                    s.last_error = "No supported images or video clips found in slideshow folder.".to_string();
                    return false;
                }
            } else if !is_scr && !is_tc && s.cfg.video_dev.is_empty() {
                s.last_error = "No USB webcam selected or detected.".to_string();
                return false;
            }
            s.last_error.clear();
            s.active_encoder.clear();
            s.mode = "idle".to_string();
            (s.proc.take(), s.cfg.video_dev.clone(), is_ss, is_scr, is_tc, has_pip)
        };
        let is_pipe = is_ss || is_scr || is_tc;
        if let Some(p) = old {
            p.stop_graceful(1200);
            thread::sleep(Duration::from_millis(80));
        }
        if !is_pipe || has_pip {
            cam_ctrl::ensure_awake(&vdev);
        }

        let (cmd, feed_spec) = {
            let mut s = self.state.lock().unwrap();
            let muxrate = dvbt_muxrate_bps(s.cfg.bw_mhz, &s.cfg.fec_rate, s.cfg.gi_sel, &s.cfg.modulation);
            let vb = s.cfg.vbitrate_kbps.clamp(250, 24000);
            let ab = s.cfg.abitrate_kbps.clamp(32, 320);
            let h264_lvl = if vb > 14000 { "4.1" } else { "4.0" };
            let is_ntsc30 = s.cfg.fps == "30" || s.cfg.fps == "29.97";
            let fps_val = if is_ntsc30 {
                30000.0 / 1001.0
            } else {
                s.cfg.fps.parse::<f64>().unwrap_or(30.0).max(5.0)
            };
            let gop = (fps_val.round() as i32).max(12);
            let is_low_lat = s.cfg.profile == "low_latency";
            let use_nvenc = !force_sw && (s.cfg.encoder == "nvenc" || (s.cfg.encoder == "auto" && self.nvenc_ok));
            s.stream_used_nvenc = use_nvenc;
            if !force_sw {
                s.stream_fallback_tried = false;
            }
            s.stream_got_frames = 0;

            let buf_kbps = ((vb as f64) * if is_low_lat { 0.25 } else { 0.40 }).round() as i32;
            let buf_kbps = buf_kbps.max(250);

            let vcodec_args: Vec<String> = if use_nvenc {
                let nv_preset = if is_low_lat { "p1" } else { "p4" };
                s.active_encoder = format!(
                    "NVENC ({} · {})",
                    if self.gpu_name.is_empty() { "GPU" } else { &self.gpu_name },
                    nv_preset
                );
                let mut v: Vec<String> = [
                    "-c:v", "h264_nvenc", "-profile:v", "baseline", "-level:v", h264_lvl,
                    "-preset", nv_preset, "-tune", "ull", "-rc", "cbr",
                ]
                .iter()
                .map(|x| x.to_string())
                .collect();
                v.extend(self.nvenc_extra.iter().cloned());
                v.extend([
                    "-zerolatency".to_string(), "1".to_string(), "-delay".to_string(), "0".to_string(),
                    "-bf".to_string(), "0".to_string(), "-g".to_string(), gop.to_string(),
                    "-no-scenecut".to_string(), "1".to_string(), "-aud".to_string(), "1".to_string(),
                    "-b:v".to_string(), format!("{}k", vb), "-minrate".to_string(), format!("{}k", vb),
                    "-maxrate".to_string(), format!("{}k", vb), "-bufsize".to_string(), format!("{}k", buf_kbps),
                ]);
                v
            } else {
                let preset = if is_low_lat { "ultrafast" } else { "veryfast" };
                let ncpu = thread::available_parallelism().map(|n| n.get() as i32).unwrap_or(4).max(2);
                // Keep x264 frame-level thread count tight: with sliced-threads=0 (single-slice IRD rule),
                // every extra frame thread adds 1 full frame (33.3 ms) of encoder latency!
                let threads = if is_low_lat { ncpu.min(2) } else { ncpu.min(3) };
                let lookahead = if is_low_lat { 0 } else { 2 };
                s.active_encoder = format!("x264 (CPU · {} · {}T)", preset, threads);
                let x264p = format!(
                    "nal-hrd=cbr:force-cfr=1:pic-struct=1:aud=1:slices=1:sliced-threads=0:\
                     threads={}:sync-lookahead=0:bframes=0:rc-lookahead={}:\
                     keyint={}:min-keyint={}:scenecut=0:vbv-maxrate={}:vbv-bufsize={}:repeat-headers=1",
                    threads, lookahead, gop, gop, vb, buf_kbps
                );
                vec![
                    "-c:v".to_string(), "libx264".to_string(), "-profile:v".to_string(), "baseline".to_string(),
                    "-level:v".to_string(), h264_lvl.to_string(), "-preset".to_string(), preset.to_string(),
                    "-threads".to_string(), threads.to_string(),
                    "-b:v".to_string(), format!("{}k", vb), "-minrate".to_string(), format!("{}k", vb),
                    "-maxrate".to_string(), format!("{}k", vb), "-bufsize".to_string(), format!("{}k", buf_kbps),
                    "-x264-params".to_string(), x264p,
                ]
            };

            let out_fps = if is_ntsc30 { "30000/1001".to_string() } else { s.cfg.fps.clone() };
            let bsf_v = if is_ntsc30 {
                "h264_metadata=tick_rate=60000/1001:fixed_frame_rate_flag=1"
            } else {
                "h264_metadata=fixed_frame_rate_flag=1"
            };
            let dest_url = if s.cfg.transport == "tcp" {
                format!("tcp://{}:9002", s.cfg.sdr_ip)
            } else {
                format!("udp://{}:5000?pkt_size=1316&buffer_size=524288&overrun_nonfatal=1", s.cfg.sdr_ip)
            };

            let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
            let in_r = if vdev_info.map(|v| v.v4l2_limited).unwrap_or(false) { "tv" } else { "auto" };
            let in_m = if vdev_info.map(|v| v.v4l2_bt709).unwrap_or(false) { "bt709" } else { "auto" };

            let (mut c, audio_map, feed_spec, pip_on) = if is_tc {
                let (args, spec, po, amap) = self.build_testcard_inputs(&s, true);
                (args, amap, Some(spec), po)
            } else if is_scr {
                let (args, spec, po, amap) = self.build_screen_inputs(&s, true);
                (args, amap, Some(spec), po)
            } else if is_ss {
                let (args, spec, po, amap) = self.build_slideshow_inputs(&s, true);
                (args, amap, Some(spec), po)
            } else {
                let (args, amap) = self.build_capture_inputs(&s, true, false);
                (args, amap, None, false)
            };

            let mut overlay_chain = String::new();
            if s.cfg.latency_overlay {
                ensure_barcode_font(&self.bar_font_file);
                let mut font_arg = "font=Monospace:".to_string();
                for fp in [
                    "/usr/share/fonts/TTF/DejaVuSansMono-Bold.ttf",
                    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
                    "/usr/share/fonts/dejavu-sans-mono-fonts/DejaVuSansMono-Bold.ttf",
                    "/usr/share/fonts/noto/NotoSansMono-Bold.ttf",
                    "/usr/share/fonts/truetype/noto/NotoSansMono-Bold.ttf",
                    "/usr/share/fonts/liberation/LiberationMono-Bold.ttf",
                    "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
                    "/usr/share/fonts/truetype/ubuntu/UbuntuMono-B.ttf",
                    "C:/Windows/Fonts/consolab.ttf",
                    "C:/Windows/Fonts/lucon.ttf",
                ] {
                    if Path::new(fp).exists() {
                        font_arg = format!("fontfile='{}':", ff_filter_path(fp));
                        break;
                    }
                }
                let bar_font_arg = format!("fontfile='{}':", ff_filter_path(&self.bar_font_file));
                let tx_fs = ((s.cfg.height as f64) * 0.032).round() as i32;
                let tx_fs = tx_fs.max(16);
                let tx_pad = (((s.cfg.height as f64) * 0.011).round() as i32).max(6);
                let tx_y = ((s.cfg.height as f64) * 0.066).round() as i32;
                // Multiple of 8 so embedded barcode.ttf advance (5/8 em) yields exact integer cell_w
                let bar_fs = ((((s.cfg.height as f64) * 0.024 / 8.0).round() as i32) * 8).max(16);
                let bar_y = tx_y + tx_fs + tx_pad * 2 + 2;
                let cell_w = (bar_fs * 5) / 8;
                let bar_px_w = 18 * cell_w;
                let bar_h = bar_fs;
                let mag_x = s.cfg.width - cell_w;
                let txt_x = mag_x - bar_px_w;
                let cyn_x = (txt_x - cell_w).max(0);
                overlay_chain = format!(
                    ",drawtext={fa}textfile='{cf}':reload=1:x=w-tw-{tp}:y={ty}:fontsize={tf}:fontcolor=0xEBEBEB@0.96:box=1:boxcolor=black@0.50:boxborderw={tp}\
                     ,drawbox=x={cx}:y={by}:w={bw}:h={bh}:color=black@1.0:t=fill\
                     ,drawtext={bfa}textfile='{bf}':reload=1:x={tx}:y={by}:fontsize={bf_s}:fontcolor=white@1.0:box=0\
                     ,drawbox=x={cx}:y={by}:w={cw}:h={bh}:color=0x00FFFF@1.0:t=fill\
                     ,drawbox=x={mx}:y={by}:w={cw}:h={bh}:color=0xFF00FF@1.0:t=fill\
                     ,drawtext={fa}textfile='{pf}':reload=1:x=w-tw-12:y={py}:fontsize={tf}:fontcolor=0x00FF00:box=1:boxcolor=0x00FF00@1.0:boxborderw=8",
                    fa = font_arg,
                    bfa = bar_font_arg,
                    cf = ff_filter_path(&self.clock_file),
                    tp = tx_pad, ty = tx_y, tf = tx_fs,
                    cx = cyn_x, by = bar_y, bw = s.cfg.width - cyn_x, bh = bar_h,
                    bf = ff_filter_path(&self.bar_file),
                    tx = txt_x, bf_s = bar_fs, cw = cell_w, mx = mag_x,
                    pf = ff_filter_path(&self.ping_file),
                    py = bar_y + bar_h + 6,
                );
            }

            // Split BEFORE TV-range conversion so [vtx] gets accurate BT.709 TV-range H.264
            // while [vprev] preserves full-range (0-255) color at native cadence (no 24fps judder)
            let fc = if is_pipe {
                let w = (s.cfg.width.clamp(160, 3840)) & !1;
                let h = (s.cfg.height.clamp(120, 2160)) & !1;
                let (pip_w, pip_h, ox, oy) = Self::pip_geometry(&s.cfg);
                let (ss_w, ss_h) = if pip_on && s.cfg.pip_swap { (pip_w, pip_h) } else { (w, h) };
                let s0_pre = if is_scr {
                    format!(
                        "fps={fps},setpts=PTS-STARTPTS,scale={sw}:{sh}:force_original_aspect_ratio=decrease:in_range=full:out_range=tv:in_color_matrix=bt601:out_color_matrix=bt709:flags=fast_bilinear,pad={sw}:{sh}:(ow-iw)/2:(oh-ih)/2:black,setsar=1,format=yuv420p",
                        fps = out_fps, sw = ss_w, sh = ss_h
                    )
                } else {
                    format!("fps={},setpts=PTS-STARTPTS", out_fps)
                };
                if !pip_on {
                    format!(
                        "[0:v]{pre},split=2[vtx0][vp0];\
                         [vtx0]format=yuv420p{ovl}[vtx];\
                         [vp0]scale=960:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        pre = s0_pre, ovl = overlay_chain
                    )
                } else if !s.cfg.pip_swap {
                    format!(
                        "[0:v]{pre}[base];\
                         [1:v]fps={fps},setpts=PTS-STARTPTS,scale={pw}:{ph}:in_range={ir}:out_range=tv:in_color_matrix={im}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p,pad=iw+8:ih+8:4:4:color=0x22262e[pip];\
                         [base][pip]overlay=x={ox}:y={oy}:shortest=0:eof_action=repeat,split=2[vtx0][vp0];\
                         [vtx0]format=yuv420p{ovl}[vtx];\
                         [vp0]scale=960:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        pre = s0_pre, fps = out_fps, pw = pip_w, ph = pip_h, ir = in_r, im = in_m, ox = ox, oy = oy, ovl = overlay_chain
                    )
                } else {
                    format!(
                        "[1:v]fps={fps},setpts=PTS-STARTPTS,scale={w}:{h}:in_range={ir}:out_range=tv:in_color_matrix={im}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p[base];\
                         [0:v]{pre},pad=iw+8:ih+8:4:4:color=0x22262e[pip];\
                         [base][pip]overlay=x={ox}:y={oy}:shortest=0:eof_action=repeat,split=2[vtx0][vp0];\
                         [vtx0]format=yuv420p{ovl}[vtx];\
                         [vp0]scale=960:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        fps = out_fps, w = w, h = h, ir = in_r, im = in_m, pre = s0_pre, ox = ox, oy = oy, ovl = overlay_chain
                    )
                }
            } else {
                format!(
                    "[0:v]fps={},split=2[vtx0][vp0];\
                     [vtx0]scale={}:{}:in_range={}:out_range=tv:in_color_matrix={}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p{}[vtx];\
                     [vp0]scale=960:-2:in_range={}:out_range=full:in_color_matrix={}:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                    out_fps, s.cfg.width, s.cfg.height, in_r, in_m, overlay_chain, in_r, in_m
                )
            };
            c.extend(["-filter_complex".to_string(), fc, "-map".to_string(), "[vtx]".to_string(), "-map".to_string(), audio_map]);
            c.extend(vcodec_args);
            c.extend([
                "-color_primaries".to_string(), "bt709".to_string(),
                "-color_trc".to_string(), "bt709".to_string(),
                "-colorspace".to_string(), "bt709".to_string(),
                "-color_range".to_string(), "tv".to_string(),
                "-bsf:v".to_string(), bsf_v.to_string(),
            ]);
            if s.cfg.audio_dev != "none" && (s.cfg.audio_denoise || s.cfg.audio_dynrange) {
                let mut af = Vec::new();
                if s.cfg.audio_denoise {
                    af.push("highpass=f=80,afftdn=nf=-25:tn=1");
                }
                if s.cfg.audio_dynrange {
                    af.push("acompressor=threshold=-18dB:ratio=3:attack=5:release=120:makeup=4dB,alimiter=limit=-1.5dB:attack=5:release=50:level=false");
                }
                c.push("-af".to_string());
                c.push(af.join(","));
            }
            let acodec = if s.cfg.audio_codec == "mp2" { "mp2" } else { "aac" };
            c.extend([
                "-c:a".to_string(), acodec.to_string(), "-b:a".to_string(), format!("{}k", ab),
                "-ar".to_string(), "48000".to_string(), "-ac".to_string(), "2".to_string(),
                "-flush_packets".to_string(), "1".to_string(),
                "-muxdelay".to_string(), "0.25".to_string(), "-muxpreload".to_string(), "0.25".to_string(),
                "-max_interleave_delta".to_string(), "50000".to_string(),
                "-f".to_string(), "mpegts".to_string(), "-mpegts_flags".to_string(), "+resend_headers".to_string(),
                "-mpegts_transport_stream_id".to_string(), "435".to_string(),
                "-mpegts_original_network_id".to_string(), "435".to_string(),
                "-mpegts_service_id".to_string(), "435".to_string(),
                "-mpegts_pmt_start_pid".to_string(), "0x0640".to_string(),
                "-mpegts_start_pid".to_string(), "0x0641".to_string(),
                "-muxrate".to_string(), muxrate.to_string(),
                "-pcr_period".to_string(), "20".to_string(), "-pat_period".to_string(), "0.08".to_string(),
                "-sdt_period".to_string(), "0.20".to_string(),
                dest_url,
                "-map".to_string(), "[vprev]".to_string(), "-threads".to_string(), "2".to_string(),
                "-c:v".to_string(), "mjpeg".to_string(),
                "-q:v".to_string(), "4".to_string(), "-flush_packets".to_string(), "1".to_string(),
                "-f".to_string(), "image2pipe".to_string(), "pipe:1".to_string(),
            ]);
            (c, feed_spec)
        };
        self.spawn_ffmpeg(cmd, "streaming", feed_spec)
    }

    fn spawn_ffmpeg(self: &Arc<Self>, cmd: Vec<String>, new_mode: &str, feed_spec: Option<FeederSpec>) -> bool {
        let cmd_str = cmd.join(" ");
        let enc_label = {
            let mut s = self.state.lock().unwrap();
            s.cmd_str = cmd_str.clone();
            if s.active_encoder.is_empty() { "mjpeg".to_string() } else { s.active_encoder.clone() }
        };
        self.log_event("SPAWN", &format!("mode={} enc={} cmd={}", new_mode, enc_label, cmd_str));

        let exe = resolve_cmd_exe(&cmd[0]);
        let mut proc_cmd = Command::new(&exe);
        hide_console(&mut proc_cmd);
        let mut child = match proc_cmd
            .args(&cmd[1..])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
        {
            Ok(c) => c,
            Err(_) => {
                let mut s = self.state.lock().unwrap();
                s.last_error = "Failed to launch ffmpeg (is ffmpeg on PATH?)".to_string();
                s.mode = "idle".to_string();
                let msg = s.last_error.clone();
                drop(s);
                self.log_event("ERR", &msg);
                return false;
            }
        };
        let pid = child.id() as i32;
        let mut stdin = child.stdin.take();
        let stdout = child.stdout.take();
        let stderr = child.stderr.take();
        let feeder_stop = Arc::new(AtomicBool::new(false));
        let feeder_stdin = if feed_spec.is_some() { stdin.take() } else { None };

        let mp = Arc::new(ManagedProc {
            pid,
            stdin: Mutex::new(stdin),
            child: Mutex::new(child),
            exited: AtomicBool::new(false),
            feeder_stop: Arc::clone(&feeder_stop),
        });
        {
            let mut s = self.state.lock().unwrap();
            s.proc = Some(Arc::clone(&mp));
            s.mode = new_mode.to_string();
            s.started_at = Instant::now();
        }
        self.notify_overlay();
        if new_mode == "streaming" {
            self.notify_heartbeat();
        }

        if let (Some(spec), Some(fs_in)) = (feed_spec, feeder_stdin) {
            let f_stop = Arc::clone(&feeder_stop);
            match spec {
                FeederSpec::Slideshow(ss) => {
                    self.slideshow_nav.store(0, Ordering::Relaxed);
                    let f_nav = Arc::clone(&self.slideshow_nav);
                    let f_lbl = Arc::clone(&self.slideshow_now);
                    thread::spawn(move || run_slideshow_feeder(fs_in, f_stop, f_nav, f_lbl, ss));
                }
                FeederSpec::Screen { w, h, fps_num, fps_den } => {
                    let s_jpg = Arc::clone(&self.screen_jpeg);
                    thread::spawn(move || run_screen_feeder(fs_in, f_stop, s_jpg, w, h, fps_num, fps_den));
                }
                FeederSpec::TestCard { w, h, fps_num, fps_den } => {
                    let tc = Arc::clone(&self.testcard_img);
                    thread::spawn(move || run_testcard_feeder(fs_in, f_stop, tc, w, h, fps_num, fps_den));
                }
            }
        }

        if let Some(mut out) = stdout {
            let eng = Arc::clone(self);
            thread::spawn(move || {
                let mut buf = Vec::with_capacity(262144);
                let mut chunk = [0u8; 32768];
                loop {
                    let n = match out.read(&mut chunk) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    };
                    buf.extend_from_slice(&chunk[..n]);
                    loop {
                        match extract_next_jpeg(&mut buf) {
                            Some(frame_bytes) => {
                                let frame = Arc::new(frame_bytes);
                                let (mu, cv) = &eng.frame;
                                let mut fs = mu.lock().unwrap();
                                fs.latest_jpeg = Some(frame);
                                fs.frame_seq += 1;
                                cv.notify_all();
                            }
                            None => break,
                        }
                    }
                    if buf.len() > 2 * 1024 * 1024 {
                        buf.clear();
                    }
                }
            });
        }

        if let Some(mut errp) = stderr {
            let eng = Arc::clone(self);
            let proc_ref = Arc::clone(&mp);
            thread::spawn(move || {
                let mut buf = Vec::new();
                let mut chunk = [0u8; 256];
                let mut last_stderr_err = String::new();
                let err_kws = ["error", "invalid", "failed", "cannot", "busy", "refused", "permission", "denied"];
                loop {
                    let n = match errp.read(&mut chunk) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    };
                    buf.extend_from_slice(&chunk[..n]);
                    while let Some(pos) = buf.iter().position(|&b| b == b'\r' || b == b'\n') {
                        let line = String::from_utf8_lossy(&buf[..pos]).trim().to_string();
                        buf.drain(..=pos);
                        if line.is_empty() { continue; }
                        let mut s = eng.state.lock().unwrap();
                        let same = s.proc.as_ref().map(|p| Arc::ptr_eq(p, &proc_ref)).unwrap_or(false);
                        if !same { continue; }
                        s.stderr_log.push_back(format!("[{}] {}", now_hms(), line));
                        while s.stderr_log.len() > 120 { s.stderr_log.pop_front(); }
                        if line.starts_with("frame=") || line.starts_with("size=") {
                            s.stats_line = line.clone();
                            let log_stat = s.last_stats_log.map(|t| t.elapsed() >= Duration::from_secs(3)).unwrap_or(true);
                            if log_stat {
                                s.last_stats_log = Some(Instant::now());
                                eng.log_event("STAT", &line);
                            }
                            if let Some(rest) = line.strip_prefix("frame=") {
                                if let Some(tok) = rest.trim_start().split_whitespace().next() {
                                    if let Ok(fr) = tok.parse::<i32>() {
                                        s.stream_got_frames = fr;
                                        if fr >= 5 { s.last_error.clear(); }
                                    }
                                }
                            }
                        } else {
                            eng.log_event("FFMPEG", &line);
                            let lo = line.to_ascii_lowercase();
                            if err_kws.iter().any(|kw| lo.contains(kw))
                                && !line.contains("Error submitting packet to decoder")
                            {
                                last_stderr_err = line;
                            }
                        }
                    }
                }
                proc_ref.feeder_stop.store(true, Ordering::Relaxed);
                let rc = proc_ref.wait_exit();
                let mut do_sw_fallback = false;
                {
                    let mut s = eng.state.lock().unwrap();
                    let same = s.proc.as_ref().map(|p| Arc::ptr_eq(p, &proc_ref)).unwrap_or(false);
                    if same {
                        let up = s.started_at.elapsed().as_secs_f64();
                        eng.log_event("EXIT", &format!("mode={} rc={} last_err={}", s.mode, rc, last_stderr_err));
                        if rc != 0 && s.mode == "streaming" && s.cfg.encoder == "auto"
                            && s.stream_used_nvenc && !s.stream_fallback_tried && (up < 5.0 || s.stream_got_frames < 5)
                        {
                            s.stream_fallback_tried = true;
                            do_sw_fallback = true;
                            s.last_error.clear();
                            eng.log_event("FALLBACK", "NVENC failed at startup — retrying with x264 CPU");
                        } else if rc != 0 {
                            s.last_error = if !last_stderr_err.is_empty() {
                                last_stderr_err
                            } else {
                                format!("ffmpeg exited (code {})", rc)
                            };
                        }
                        s.proc = None;
                        s.mode = "idle".to_string();
                        if let Ok(mut l) = eng.slideshow_now.lock() {
                            l.clear();
                        }
                    }
                }
                if do_sw_fallback {
                    let eng2 = Arc::clone(&eng);
                    thread::spawn(move || { eng2.start_stream(None, true); });
                }
            });
        }
        true
    }

    pub fn touch_client(&self) {
        self.state.lock().unwrap().last_client_seen = Some(Instant::now());
    }

    pub fn get_latest_jpeg(&self, wait_after_seq: u64, timeout_ms: u64) -> Option<(Arc<Vec<u8>>, u64)> {
        let (mu, cv) = &self.frame;
        let mut fs = mu.lock().unwrap();
        if fs.latest_jpeg.is_none() || (wait_after_seq != 0 && fs.frame_seq == wait_after_seq) {
            let (guard, _) = cv
                .wait_timeout_while(fs, Duration::from_millis(timeout_ms), |f| {
                    f.latest_jpeg.is_none() || (wait_after_seq != 0 && f.frame_seq == wait_after_seq)
                })
                .unwrap();
            fs = guard;
        }
        fs.latest_jpeg.as_ref().map(|j| (Arc::clone(j), fs.frame_seq))
    }

    pub fn status_json(&self) -> Json {
        let s = self.state.lock().unwrap();
        let up = if s.proc.is_some() && s.mode != "idle" {
            (s.started_at.elapsed().as_secs_f64() * 10.0).round() / 10.0
        } else {
            0.0
        };
        let c_active = s
            .last_client_seen
            .map(|t| t.elapsed().as_secs_f64() < 6.0)
            .unwrap_or(false);
        let seq = self.frame.0.lock().unwrap().frame_seq;

        let mut j = Json::object();
        j.set("ok", true);
        j.set("native_app", true);
        j.set("boot_id", self.boot_id.as_str());
        j.set("client_active", c_active);
        j.set("mode", s.mode.as_str());
        j.set("frame_seq", seq);
        j.set("uptime_s", up);
        j.set("stats", s.stats_line.as_str());
        j.set("error", s.last_error.as_str());
        j.set("cfg", s.cfg.to_json(false));
        j.set("devices", s.devices.to_json());
        j.set("ffmpeg_ok", self.ffmpeg_ok);
        j.set("nvenc_ok", self.nvenc_ok);
        j.set("vt_ok", self.vt_ok);
        j.set("gpu_name", self.gpu_name.as_str());
        j.set("active_encoder", s.active_encoder.as_str());
        let ss_now = self.slideshow_now.lock().map(|l| l.clone()).unwrap_or_default();
        j.set("slideshow_now", ss_now.as_str());

        let mut ph = Json::array();
        let pstart = s.ping_history.len().saturating_sub(10);
        for e in s.ping_history.iter().skip(pstart) {
            ph.push(e.clone());
        }
        j.set("ping_history", ph);

        let mut ll = Json::array();
        {
            let ls = self.log_state.lock().unwrap();
            let lstart = ls.live_log.len().saturating_sub(40);
            for line in ls.live_log.iter().skip(lstart) {
                ll.push(line.as_str());
            }
        }
        j.set("live_log", ll);
        j
    }

    pub fn save_debug_log(&self, client_info: &Json, sdr_tx: &Json, sdr_rx: &Json, save_dir: &str) -> Json {
        let fname = format!("dvbt_cam_debug_{}.json", now_stamp());
        let mut rep = Json::object();
        let ffmpeg_pid: Option<i32>;
        {
            let s = self.state.lock().unwrap();
            ffmpeg_pid = s.proc.as_ref().map(|p| p.pid);
            rep.set("timestamp", now_ymd_hms_ms());
            rep.set("native_app", "dvbt-cam Rust (Chromium --app)");
            rep.set("os", s.devices.os_name.as_str());
            rep.set("cpu_count", thread::available_parallelism().map(|n| n.get()).unwrap_or(1));
            rep.set("mode", s.mode.as_str());
            let mut safe_cfg = s.cfg.to_json(false);
            if !s.cfg.sdr_ip.is_empty() {
                safe_cfg.set("sdr_ip", "<sdr-ip>");
            }
            rep.set("cfg", safe_cfg);
            let mut ep = Json::object();
            ep.set("nvenc_ok", self.nvenc_ok);
            ep.set("vt_ok", self.vt_ok);
            ep.set("input_tqs_ok", self.input_tqs_ok);
            ep.set("gpu_name", self.gpu_name.as_str());
            ep.set("active_encoder", s.active_encoder.as_str());
            ep.set("nvenc_probe_err", self.nvenc_probe_err.as_str());
            rep.set("encoder_probe", ep);
            rep.set("devices", s.devices.to_json());

            let mut vdet = Json::array();
            for v in &s.devices.videos {
                let mut o = Json::object();
                o.set("id", v.id.as_str());
                o.set("label", v.label.as_str());
                o.set("mjpeg", v.mjpeg);
                let mut fa = Json::array();
                for f in &v.v4l2_formats {
                    fa.push(f.as_str());
                }
                o.set("formats", fa);
                o.set("v4l2_cs", v.v4l2_cs as i64);
                o.set("v4l2_ycbcr", v.v4l2_ycbcr as i64);
                o.set("v4l2_quant", v.v4l2_quant as i64);
                o.set("v4l2_limited", v.v4l2_limited);
                o.set("v4l2_bt709", v.v4l2_bt709);
                vdet.push(o);
            }
            rep.set("v4l2_details", vdet);

            let safe_cmd = if s.cfg.sdr_ip.len() >= 4 {
                s.cmd_str.replace(&s.cfg.sdr_ip, "<sdr-ip>")
            } else {
                s.cmd_str.clone()
            };
            rep.set("ffmpeg_cmd", safe_cmd);
            rep.set("ffmpeg_stats", s.stats_line.as_str());
            rep.set("last_error", s.last_error.as_str());
            let mut tail = Json::array();
            for l in &s.stderr_log {
                tail.push(l.as_str());
            }
            rep.set("ffmpeg_stderr_tail", tail);
        }

        // Live event log
        let mut llog = Json::array();
        {
            let ls = self.log_state.lock().unwrap();
            for l in &ls.live_log {
                llog.push(l.as_str());
            }
        }
        rep.set("live_log", llog);

        // Process CPU/RSS metrics for dvbt-cam-rs and active ffmpeg child
        let mut pm = Json::object();
        pm.set("app", read_proc_metrics("self"));
        if let Some(pid) = ffmpeg_pid {
            pm.set("ffmpeg", read_proc_metrics(&pid.to_string()));
        }
        if let Ok(la) = fs::read_to_string("/proc/loadavg") {
            pm.set("loadavg", la.trim());
        }
        rep.set("process_metrics", pm);

        // Raw JPEG Y-plane luma histogram from live preview frame (detects 16-235 vs 0-255 range!)
        if let Some((jpg, seq)) = self.get_latest_jpeg(0, 50) {
            rep.set("preview_luma_stats", probe_jpeg_luma(&jpg, seq));
        } else {
            rep.set("preview_luma_stats", Json::Null);
        }

        rep.set("sdr_tx_status", sdr_tx.clone());
        rep.set("sdr_rx_status", sdr_rx.clone());

        // Separate visual color comparison snapshots + probe repeater RX stream VUI color tags
        let mut bm = client_info.clone();
        let mut cmp = Json::object();
        if let Json::Obj(ref mut map) = bm {
            if let Some(cs) = map.remove("cam_snap") {
                cmp.set("preview_snap", cs);
            }
            if let Some(rs) = map.remove("rx_snap") {
                cmp.set("rx_snap", rs);
            }
        }
        let (sdr_ip, sdr_tok) = {
            let s = self.state.lock().unwrap();
            (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
        };
        let rx_locked = {
            let fpga = sdr_rx.get("fpga");
            if fpga.get("present").as_bool(false) {
                fpga.get("gi_locked").as_bool(false) && sdr_rx.get("ts_locked").as_bool(false)
            } else {
                sdr_rx.get("ts_locked").as_bool(false)
                    || sdr_rx.get("sync_lock").as_bool(false)
                    || sdr_rx.get("locked").as_bool(false)
            }
        };
        if !rx_locked {
            let mut fp = Json::object();
            fp.set("skipped", "rx_unlocked");
            cmp.set("rx_stream_ffprobe", fp);
        } else if !sdr_ip.is_empty() && is_safe_host(&sdr_ip) && which_exe("ffprobe").is_some() {
            let url = format!("http://{}:8088/stream.ts", sdr_ip);
            let mut argv: Vec<String> = vec![
                "ffprobe".to_string(),
                "-v".to_string(), "error".to_string(),
                "-probesize".to_string(), "2500000".to_string(),
                "-analyzeduration".to_string(), "2500000".to_string(),
            ];
            if !sdr_tok.is_empty() {
                argv.push("-headers".to_string());
                argv.push(format!("Authorization: Bearer {}\r\n", sdr_tok));
            }
            argv.extend([
                "-select_streams".to_string(), "v:0".to_string(),
                "-show_entries".to_string(),
                "stream=codec_name,profile,width,height,pix_fmt,color_range,color_space,color_primaries,color_transfer,r_frame_rate,avg_frame_rate".to_string(),
                "-of".to_string(), "default=noprint_wrappers=1".to_string(),
                url.clone(),
            ]);
            let refs: Vec<&str> = argv.iter().map(|s| s.as_str()).collect();
            let (rc, out_s, err_s) = run_cmd_capture(&refs, 4500);
            let mut fp = Json::object();
            fp.set("rc", rc as i64);
            for line in out_s.lines() {
                if let Some((k, v)) = line.split_once('=') {
                    fp.set(k.trim(), v.trim());
                }
            }
            if rc != 0 && !err_s.trim().is_empty() {
                fp.set("err", err_s.trim());
            }
            cmp.set("rx_stream_ffprobe", fp);

            // Also capture 1 real decoded frame directly from :8088/stream.ts (works even when RX is popped out!)
            if self.ffmpeg_ok {
                if let Some(rx_srv) = capture_rx_server_snap(&url, &sdr_tok) {
                    cmp.set("rx_server_snap", rx_srv);
                }
            }
        }
        rep.set("color_compare", cmp);
        rep.set("browser_metrics", bm);

        let (visca_host, sdr_user) = {
            let s = self.state.lock().unwrap();
            (s.cfg.visca.host.clone(), s.cfg.sdr_user.clone())
        };
        let scrubbed_text = format!(
            "{}\n",
            scrub_private_text(rep.dump_pretty(2), &sdr_ip, &visca_host, &sdr_user)
        );
        let scrubbed_rep = Json::parse(&scrubbed_text).unwrap_or(rep);

        let mut written_path = String::new();
        let dir = resolve_save_dir(save_dir);
        let fp = dir.join(&fname);
        if fs::write(&fp, &scrubbed_text).is_ok() {
            written_path = fp.to_string_lossy().to_string();
        }
        let mut out = Json::object();
        out.set("ok", true);
        out.set("filename", fname);
        out.set("path", written_path);
        out.set("report", scrubbed_rep);
        out
    }

    pub fn capture_rx_calibration(&self, target: &str) -> Json {
        let tgt = match target.trim().to_ascii_lowercase().as_str() {
            "upper" => "upper",
            "lower" => "lower",
            _ => "upper",
        };
        let (sdr_ip, sdr_tok) = {
            let s = self.state.lock().unwrap();
            (s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone())
        };
        let err_out = |msg: &str| {
            let mut e = Json::object();
            e.set("ok", false);
            e.set("error", msg);
            e
        };
        if !self.ffmpeg_ok {
            return err_out("ffmpeg is not available.");
        }
        if sdr_ip.is_empty() || !is_safe_host(&sdr_ip) {
            return err_out("Enter a valid LibreSDR IP address first.");
        }
        let url = format!("http://{}:8088/stream.ts", sdr_ip);

        let exe = resolve_cmd_exe("ffmpeg");
        let mut cmd = Command::new(&exe);
        hide_console(&mut cmd);
        cmd.args([
            "-hide_banner", "-loglevel", "error",
            "-fflags", "+nobuffer+discardcorrupt",
            "-probesize", "350000", "-analyzeduration", "900000",
            "-rw_timeout", "4500000",
        ]);
        if !sdr_tok.is_empty() {
            cmd.args(["-headers", &format!("Authorization: Bearer {}\r\n", sdr_tok)]);
        }
        cmd.args([
            "-i", &url,
            "-frames:v", "1",
            "-vf", "scale=1600:900:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt709:flags=bilinear,format=rgb24",
            "-f", "rawvideo", "-pix_fmt", "rgb24", "pipe:1",
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null());

        let mut ch = match cmd.spawn() {
            Ok(c) => c,
            Err(_) => return err_out("Failed to launch ffmpeg for RX calibration capture."),
        };
        const W: usize = 1600;
        const H: usize = 900;
        const NEED: usize = W * H * 3;
        let mut out_pipe = match ch.stdout.take() {
            Some(p) => p,
            None => {
                let _ = ch.kill();
                let _ = ch.wait();
                return err_out("Failed to open ffmpeg stdout for RX calibration capture.");
            }
        };
        let reader = thread::spawn(move || {
            let mut buf = vec![0u8; NEED];
            let mut got = 0usize;
            while got < NEED {
                match out_pipe.read(&mut buf[got..]) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => got += n,
                }
            }
            (buf, got)
        });
        let deadline = Instant::now() + Duration::from_millis(6000);
        loop {
            if let Ok(Some(_)) = ch.try_wait() {
                break;
            }
            if Instant::now() >= deadline {
                let _ = ch.kill();
                let _ = ch.wait();
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        let _ = ch.kill();
        let _ = ch.wait();
        let (rgb, got) = match reader.join() {
            Ok(v) => v,
            Err(_) => return err_out("RX calibration reader thread failed."),
        };
        if got < NEED {
            return err_out("Could not capture a decoded frame from SDR RX :8088/stream.ts (check RX lock).");
        }

        // Trimmed-median RGB sampler on the inner core of a patch rectangle (immune to H.264 edges & labels)
        let sample_rect = |x0: f64, y0: f64, rw: f64, rh: f64| -> (f64, f64, f64) {
            let ix0 = ((x0 + rw * 0.25).round() as usize).min(W - 1);
            let ix1 = ((x0 + rw * 0.75).round() as usize).clamp(ix0 + 1, W);
            let iy0 = ((y0 + rh * 0.25).round() as usize).min(H - 1);
            let iy1 = ((y0 + rh * 0.75).round() as usize).clamp(iy0 + 1, H);
            let mut rs: Vec<u8> = Vec::with_capacity(512);
            let mut gs: Vec<u8> = Vec::with_capacity(512);
            let mut bs: Vec<u8> = Vec::with_capacity(512);
            let step_y = ((iy1 - iy0) / 20).max(1);
            let step_x = ((ix1 - ix0) / 20).max(1);
            let mut y = iy0;
            while y < iy1 {
                let row_off = y * W * 3;
                let mut x = ix0;
                while x < ix1 {
                    let o = row_off + x * 3;
                    rs.push(rgb[o]);
                    gs.push(rgb[o + 1]);
                    bs.push(rgb[o + 2]);
                    x += step_x;
                }
                y += step_y;
            }
            let trim_mean = |v: &mut Vec<u8>| -> f64 {
                if v.is_empty() { return 0.0; }
                v.sort_unstable();
                let n = v.len();
                let lo = n / 5;
                let hi = (n - lo).max(lo + 1);
                let sum: u64 = v[lo..hi].iter().map(|&b| b as u64).sum();
                ((sum as f64) / ((hi - lo) as f64) * 100.0).round() / 100.0
            };
            (trim_mean(&mut rs), trim_mean(&mut gs), trim_mean(&mut bs))
        };

        let mut patches = Json::array();
        let mut add_patch = |id: &str, group: &str, er: u8, eg: u8, eb: u8, x: f64, y: f64, rw: f64, rh: f64| -> (f64, f64, f64) {
            let (mr, mg, mb) = sample_rect(x, y, rw, rh);
            let mut pj = Json::object();
            pj.set("id", id);
            pj.set("group", group);
            let mut exp = Json::array();
            exp.push(er as i64); exp.push(eg as i64); exp.push(eb as i64);
            let mut meas = Json::array();
            meas.push(mr); meas.push(mg); meas.push(mb);
            pj.set("expected_rgb", exp);
            pj.set("measured_rgb", meas);
            patches.push(pj);
            (mr, mg, mb)
        };

        // Row 1: 100% & 75% Primaries / Secondaries (strictly inside overlay-free safe zone y=108..206)
        let pw1 = 744.0 / 7.0;
        let p100: [(&str, u8, u8, u8); 7] = [
            ("100_W", 255, 255, 255), ("100_Y", 255, 255, 0), ("100_C", 0, 255, 255),
            ("100_G", 0, 255, 0), ("100_M", 255, 0, 255), ("100_R", 255, 0, 0), ("100_B", 0, 0, 255),
        ];
        let p75: [(&str, u8, u8, u8); 7] = [
            ("75_W", 191, 191, 191), ("75_Y", 191, 191, 0), ("75_C", 0, 191, 191),
            ("75_G", 0, 191, 0), ("75_M", 191, 0, 191), ("75_R", 191, 0, 0), ("75_B", 0, 0, 191),
        ];
        let mut m100_y = (0.0, 0.0, 0.0);
        let mut m100_c = (0.0, 0.0, 0.0);
        let mut m100_g = (0.0, 0.0, 0.0);
        let mut m100_m = (0.0, 0.0, 0.0);
        let mut m100_r = (0.0, 0.0, 0.0);
        let mut m100_b = (0.0, 0.0, 0.0);
        let mut color_err_sum = 0.0f64;
        let mut color_err_n = 0usize;
        for (i, &(id, er, eg, eb)) in p100.iter().enumerate() {
            let m = add_patch(id, "primary_100", er, eg, eb, 44.0 + (i as f64) * pw1, 108.0, pw1, 98.0);
            match id {
                "100_Y" => m100_y = m,
                "100_C" => m100_c = m,
                "100_G" => m100_g = m,
                "100_M" => m100_m = m,
                "100_R" => m100_r = m,
                "100_B" => m100_b = m,
                _ => {}
            }
        }
        for (i, &(id, er, eg, eb)) in p75.iter().enumerate() {
            let (mr, mg, mb) = add_patch(id, "primary_75", er, eg, eb, 812.0 + (i as f64) * pw1, 108.0, pw1, 98.0);
            color_err_sum += ((mr - er as f64).abs() + (mg - eg as f64).abs() + (mb - eb as f64).abs()) / 3.0;
            color_err_n += 1;
        }

        // Row 2: 24-Patch Standard sRGB ColorChecker (y=232..412)
        let cc24: [(u8, u8, u8); 24] = [
            (0x73, 0x52, 0x44), (0xc2, 0x96, 0x82), (0x62, 0x7a, 0x9d), (0x57, 0x6c, 0x43),
            (0x85, 0x80, 0xb1), (0x67, 0xbd, 0xaa), (0xd6, 0x7e, 0x2c), (0x50, 0x5b, 0xa6),
            (0xc1, 0x5a, 0x63), (0x5e, 0x3c, 0x6c), (0x9d, 0xbc, 0x40), (0xe0, 0xa3, 0x2e),
            (0x38, 0x3d, 0x96), (0x46, 0x94, 0x49), (0xaf, 0x36, 0x3c), (0xe7, 0xc7, 0x1f),
            (0xbb, 0x56, 0x95), (0x08, 0x85, 0xa1), (0xf3, 0xf3, 0xf2), (0xc8, 0xc8, 0xc8),
            (0xa0, 0xa0, 0xa0), (0x7a, 0x7a, 0x79), (0x55, 0x55, 0x55), (0x34, 0x34, 0x34),
        ];
        let cc_w = (1512.0 - 56.0) / 8.0;
        let cc_h = 54.0;
        for (idx, &(er, eg, eb)) in cc24.iter().enumerate() {
            let r = idx / 8;
            let c = idx % 8;
            let id = format!("cc_{:02}", idx + 1);
            let (mr, mg, mb) = add_patch(&id, "colorchecker", er, eg, eb, 44.0 + (c as f64) * (cc_w + 8.0), 232.0 + (r as f64) * (cc_h + 9.0), cc_w, cc_h);
            color_err_sum += ((mr - er as f64).abs() + (mg - eg as f64).abs() + (mb - eb as f64).abs()) / 3.0;
            color_err_n += 1;
        }

        // Row 3: 11-step neutral greyscale wedge (sample upper core y=432..486 to avoid bottom % label)
        let gw = 1512.0 / 11.0;
        let mut m_blk = (0.0, 0.0, 0.0);
        let mut m_mid = (0.0, 0.0, 0.0);
        let mut m_wht = (0.0, 0.0, 0.0);
        let mut neut_err_sum = 0.0f64;
        for i in 0..=10usize {
            let v = ((i * 255 + 5) / 10) as u8;
            let id = format!("grey_{:03}", i * 10);
            let (mr, mg, mb) = add_patch(&id, "greyscale", v, v, v, 44.0 + (i as f64) * gw, 432.0, gw, 54.0);
            if i == 0 { m_blk = (mr, mg, mb); }
            if i == 5 { m_mid = (mr, mg, mb); }
            if i == 10 { m_wht = (mr, mg, mb); }
            neut_err_sum += ((mr - v as f64).abs() + (mg - v as f64).abs() + (mb - v as f64).abs()) / 3.0;
        }

        // Row 4: Near-black PLUGE (0..18%) & Near-white clip strip (82..100%) (y=532..608)
        let ps_w = 720.0 / 8.0;
        let blk_steps: [usize; 8] = [0, 2, 4, 6, 8, 10, 14, 18];
        for (i, &pct) in blk_steps.iter().enumerate() {
            let v = ((pct * 255 + 50) / 100) as u8;
            let id = format!("pluge_{:02}", pct);
            add_patch(&id, "pluge_black", v, v, v, 56.0 + (i as f64) * ps_w, 532.0, ps_w - 8.0, 76.0);
        }
        let wht_steps: [usize; 8] = [82, 86, 90, 92, 94, 96, 98, 100];
        for (i, &pct) in wht_steps.iter().enumerate() {
            let v = ((pct * 255 + 50) / 100) as u8;
            let id = format!("clip_{:03}", pct);
            add_patch(&id, "clip_white", v, v, v, 824.0 + (i as f64) * ps_w, 532.0, ps_w - 8.0, 76.0);
        }

        // Auto-Calibrate optical input tag (strictly inside overlay-free safe zone x=1234..1382, y=654..746)
        // Lower input: top=Cyan (0,255,255), bottom=Red (255,0,0)
        // Upper input: top=Magenta (255,0,255), bottom=Green (0,255,0)
        let tag_top = sample_rect(1234.0, 654.0, 148.0, 44.0);
        let tag_bot = sample_rect(1234.0, 702.0, 148.0, 44.0);
        let is_lower_tag = (tag_top.1 > tag_top.0 + 35.0 && tag_top.2 > tag_top.0 + 35.0)
            && (tag_bot.0 > tag_bot.1 + 35.0 && tag_bot.0 > tag_bot.2 + 35.0);
        let is_upper_tag = (tag_top.0 > tag_top.1 + 35.0 && tag_top.2 > tag_top.1 + 35.0)
            && (tag_bot.1 > tag_bot.0 + 35.0 && tag_bot.1 > tag_bot.2 + 35.0);
        let detected_tag = if is_lower_tag {
            "lower"
        } else if is_upper_tag {
            "upper"
        } else {
            "none"
        };

        let blk_y = (m_blk.0 + m_blk.1 + m_blk.2) / 3.0;
        let mid_y = (m_mid.0 + m_mid.1 + m_mid.2) / 3.0;
        let wht_y = (m_wht.0 + m_wht.1 + m_wht.2) / 3.0;
        let card_detected = (wht_y - blk_y) >= 75.0
            && (wht_y > mid_y + 18.0 && mid_y > blk_y + 18.0)
            && (m100_r.0 > m100_r.1 + 25.0 && m100_r.0 > m100_r.2 + 25.0)
            && (m100_g.1 > m100_g.0 + 25.0 && m100_g.1 > m100_g.2 + 25.0)
            && (m100_b.2 > m100_b.0 + 25.0 && m100_b.2 > m100_b.1 + 25.0)
            && (m100_y.0 > m100_y.2 + 25.0 && m100_y.1 > m100_y.2 + 25.0)
            && (m100_c.1 > m100_c.0 + 25.0 && m100_c.2 > m100_c.0 + 25.0)
            && (m100_m.0 > m100_m.1 + 25.0 && m100_m.2 > m100_m.1 + 25.0);

        let neut_mae = ((neut_err_sum / 11.0) * 100.0).round() / 100.0;
        let color_mae = ((color_err_sum / (color_err_n.max(1) as f64)) * 100.0).round() / 100.0;

        let cur_freq = {
            let s = self.state.lock().unwrap();
            if s.cfg.tx_freq_mhz >= 70.0 && s.cfg.tx_freq_mhz <= 6000.0 { s.cfg.tx_freq_mhz } else { 0.0 }
        };
        let mut meta = Json::object();
        meta.set("target_key", tgt);
        if tgt == "upper" {
            let lbl = if cur_freq > 0.0 {
                format!("Upper HDMI Capture · {:.3} MHz (MS2109)", cur_freq)
            } else {
                "Upper HDMI Capture (MS2109)".to_string()
            };
            meta.set("label", lbl);
            meta.set("rf_freq_mhz", cur_freq);
            meta.set("obs_match_regex", "(?i)upper");
            meta.set("usb_vid_pid", "vid_534d&pid_2109");
            meta.set("filter_name", "DVB-T Upper MS2109 Color LUT");
            meta.set("lut_filename", "dvbt_upper_ms2109.cube");
        } else {
            let lbl = if cur_freq > 0.0 {
                format!("Lower HDMI Capture · {:.3} MHz (MS2130)", cur_freq)
            } else {
                "Lower HDMI Capture (MS2130)".to_string()
            };
            meta.set("label", lbl);
            meta.set("rf_freq_mhz", cur_freq);
            meta.set("obs_match_regex", "(?i)lower");
            meta.set("usb_vid_pid", "vid_345f&pid_2130");
            meta.set("filter_name", "DVB-T Lower MS2130 Color LUT");
            meta.set("lut_filename", "dvbt_lower_ms2130.cube");
        }

        let mut diag = Json::object();
        diag.set("card_detected", card_detected);
        diag.set("detected_tag", detected_tag);
        let mut b_arr = Json::array();
        b_arr.push(m_blk.0); b_arr.push(m_blk.1); b_arr.push(m_blk.2);
        let mut w_arr = Json::array();
        w_arr.push(m_wht.0); w_arr.push(m_wht.1); w_arr.push(m_wht.2);
        diag.set("black_floor_rgb", b_arr);
        diag.set("white_ceil_rgb", w_arr);
        diag.set("black_floor_y", (blk_y * 10.0).round() / 10.0);
        diag.set("white_ceil_y", (wht_y * 10.0).round() / 10.0);
        diag.set("neutral_mae_rgb", neut_mae);
        diag.set("color_mae_rgb", color_mae);

        let mut entry = Json::object();
        entry.set("captured_at", now_stamp());
        entry.set("target", meta);
        entry.set("diagnostics", diag);
        entry.set("patches", patches);

        let mut out = Json::object();
        out.set("ok", true);
        out.set("target_key", tgt);
        out.set("card_detected", card_detected);
        out.set("detected_tag", detected_tag);
        out.set("capture", entry);
        out
    }

    pub fn save_calibration_json(&self, cal_doc: &Json, save_dir: &str) -> Json {
        const PS1_SCRIPT: &[u8] = include_bytes!("../../../tools/obs_color_calibrate.ps1");
        let stamp = now_stamp();
        let json_fname = format!("repeater_color_cal_{}.json", stamp);
        let zip_fname = format!("repeater_color_cal_{}.zip", stamp);
        let json_bytes = format!("{}\n", cal_doc.dump_pretty(2)).into_bytes();

        let bat_dryrun = "@echo off\r\npowershell -NoProfile -ExecutionPolicy Bypass -File \"%~dp0obs_color_calibrate.ps1\" -DryRun\r\npause\r\n";
        let bat_apply = "@echo off\r\npowershell -NoProfile -ExecutionPolicy Bypass -File \"%~dp0obs_color_calibrate.ps1\" -RestartOBS\r\npause\r\n";
        let bat_fresh = "@echo off\r\npowershell -NoProfile -ExecutionPolicy Bypass -File \"%~dp0obs_color_calibrate.ps1\" -Fresh -RestartOBS\r\npause\r\n";
        let bat_revert = "@echo off\r\npowershell -NoProfile -ExecutionPolicy Bypass -File \"%~dp0obs_color_calibrate.ps1\" -Revert\r\npause\r\n";
        let readme = concat!(
            "Tezuka DVB-T Repeater Color & Contrast Calibration Bundle\r\n",
            "===================================================\r\n\r\n",
            "Extract this ZIP on the Windows repeater PC, then:\r\n",
            "  1. Preview accuracy (no changes):  double-click Run_Calibrate_DryRun.bat\r\n",
            "  2. Apply & restart OBS:            double-click Run_Calibrate_Apply.bat\r\n",
            "  3. Fresh apply (if LUT was off):   double-click Run_Calibrate_Fresh.bat\r\n",
            "  4. Rollback prior OBS & LUTs:      double-click Run_Revert.bat\r\n\r\n",
            "Or run from PowerShell (auto-detects the calibration JSON in this folder):\r\n",
            "  powershell -ExecutionPolicy Bypass -File .\\obs_color_calibrate.ps1 -DryRun\r\n",
            "  powershell -ExecutionPolicy Bypass -File .\\obs_color_calibrate.ps1 -RestartOBS\r\n"
        );

        let zip_bytes = build_zip_store(&[
            (&json_fname, &json_bytes),
            ("obs_color_calibrate.ps1", PS1_SCRIPT),
            ("Run_Calibrate_DryRun.bat", bat_dryrun.as_bytes()),
            ("Run_Calibrate_Apply.bat", bat_apply.as_bytes()),
            ("Run_Calibrate_Fresh.bat", bat_fresh.as_bytes()),
            ("Run_Revert.bat", bat_revert.as_bytes()),
            ("README.txt", readme.as_bytes()),
        ]);

        let mut written_path = String::new();
        let dir = resolve_save_dir(save_dir);
        let fp = dir.join(&zip_fname);
        if fs::write(&fp, &zip_bytes).is_ok() {
            written_path = fp.to_string_lossy().to_string();
        }
        let mut out = Json::object();
        out.set("ok", !written_path.is_empty());
        out.set("filename", zip_fname);
        out.set("json_filename", json_fname);
        out.set("path", written_path);
        out
    }
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

fn build_zip_store(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut cd = Vec::new();
    let count = entries.len() as u16;
    for &(name, data) in entries {
        let name_b = name.as_bytes();
        let crc = crc32_ieee(data);
        let len = data.len() as u32;
        let nlen = name_b.len() as u16;
        let loc_off = out.len() as u32;

        // Local file header
        out.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0u16.to_le_bytes());  // flags
        out.extend_from_slice(&0u16.to_le_bytes());  // method = STORE
        out.extend_from_slice(&0u16.to_le_bytes());  // mod time
        out.extend_from_slice(&0x5421u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(&nlen.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());  // extra len
        out.extend_from_slice(name_b);
        out.extend_from_slice(data);

        // Central directory header
        cd.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        cd.extend_from_slice(&20u16.to_le_bytes()); // version made by
        cd.extend_from_slice(&20u16.to_le_bytes()); // version needed
        cd.extend_from_slice(&0u16.to_le_bytes());  // flags
        cd.extend_from_slice(&0u16.to_le_bytes());  // method = STORE
        cd.extend_from_slice(&0u16.to_le_bytes());  // mod time
        cd.extend_from_slice(&0x5421u16.to_le_bytes()); // mod date
        cd.extend_from_slice(&crc.to_le_bytes());
        cd.extend_from_slice(&len.to_le_bytes());
        cd.extend_from_slice(&len.to_le_bytes());
        cd.extend_from_slice(&nlen.to_le_bytes());
        cd.extend_from_slice(&0u16.to_le_bytes());  // extra len
        cd.extend_from_slice(&0u16.to_le_bytes());  // comment len
        cd.extend_from_slice(&0u16.to_le_bytes());  // disk start
        cd.extend_from_slice(&0u16.to_le_bytes());  // internal attrs
        cd.extend_from_slice(&0u32.to_le_bytes());  // external attrs
        cd.extend_from_slice(&loc_off.to_le_bytes());
        cd.extend_from_slice(name_b);
    }
    let cd_off = out.len() as u32;
    let cd_size = cd.len() as u32;
    out.extend_from_slice(&cd);
    // End of central directory record
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // disk number
    out.extend_from_slice(&0u16.to_le_bytes()); // cd start disk
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_off.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment len
    out
}

pub fn reconcile_devices(s: &mut EngineState) {
    if !s.devices.videos.iter().any(|v| v.id == s.cfg.video_dev) {
        s.cfg.video_dev = s.devices.videos.first().map(|v| v.id.clone()).unwrap_or_default();
    }
    if !s.devices.audios.iter().any(|a| a.id == s.cfg.audio_dev) {
        s.cfg.audio_dev = if s.devices.audios.len() > 1 {
            s.devices.audios[1].id.clone()
        } else {
            "none".to_string()
        };
    }
}

fn read_proc_metrics(pid: &str) -> Json {
    let mut j = Json::object();
    if let Ok(st) = fs::read_to_string(format!("/proc/{}/status", pid)) {
        for line in st.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                if let Some(kb) = rest.split_whitespace().next().and_then(|v| v.parse::<f64>().ok()) {
                    j.set("rss_mib", (kb / 1024.0 * 100.0).round() / 100.0);
                }
            } else if let Some(rest) = line.strip_prefix("Threads:") {
                if let Some(t) = rest.trim().parse::<i64>().ok() {
                    j.set("threads", t);
                }
            }
        }
    }
    if let Ok(stat) = fs::read_to_string(format!("/proc/{}/stat", pid)) {
        if let Some(rp) = stat.rfind(')') {
            let fields: Vec<&str> = stat[rp + 2..].split_whitespace().collect();
            if fields.len() > 12 {
                let ut = fields[11].parse::<u64>().unwrap_or(0);
                let st = fields[12].parse::<u64>().unwrap_or(0);
                j.set("cpu_user_ticks", ut as i64);
                j.set("cpu_sys_ticks", st as i64);
                j.set("cpu_total_s", (((ut + st) as f64) / 100.0 * 100.0).round() / 100.0);
            }
        }
    }
    j
}

fn probe_jpeg_luma(jpg: &[u8], frame_seq: u64) -> Json {
    let mut j = Json::object();
    j.set("frame_seq", frame_seq as i64);
    j.set("jpeg_bytes", jpg.len() as i64);
    // Decode JPEG raw Y plane without range scaling (extracts true encoded Y values 0-255)
    let ff = resolve_cmd_exe("ffmpeg");
    let mut pcmd = Command::new(&ff);
    hide_console(&mut pcmd);
    let mut child = match pcmd
        .args([
            "-hide_banner", "-loglevel", "error",
            "-f", "mjpeg", "-i", "pipe:0",
            "-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "gray", "pipe:1",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
    {
        Ok(c) => c,
        Err(_) => return j,
    };
    if let Some(mut sin) = child.stdin.take() {
        let _ = sin.write_all(jpg);
    }
    let out = match child.wait_with_output() {
        Ok(o) if o.status.success() && !o.stdout.is_empty() => o.stdout,
        _ => return j,
    };
    let mut hist = [0u64; 256];
    let mut y_min = 255u8;
    let mut y_max = 0u8;
    for &b in &out {
        hist[b as usize] += 1;
        if b < y_min { y_min = b; }
        if b > y_max { y_max = b; }
    }
    let total = out.len() as u64;
    let pct = |p: f64| -> i64 {
        let target = ((total as f64) * p) as u64;
        let mut acc = 0u64;
        for (v, &c) in hist.iter().enumerate() {
            acc += c;
            if acc >= target {
                return v as i64;
            }
        }
        255
    };
    let below_16: u64 = hist[..16].iter().sum();
    let above_235: u64 = hist[236..].iter().sum();
    j.set("pixels", total as i64);
    j.set("y_min", y_min as i64);
    j.set("y_p01", pct(0.01));
    j.set("y_p05", pct(0.05));
    j.set("y_p50", pct(0.50));
    j.set("y_p95", pct(0.95));
    j.set("y_p99", pct(0.99));
    j.set("y_max", y_max as i64);
    j.set("pct_below_16", (((below_16 as f64) * 100.0 / (total as f64)) * 100.0).round() / 100.0);
    j.set("pct_above_235", (((above_235 as f64) * 100.0 / (total as f64)) * 100.0).round() / 100.0);
    j
}

fn atomic_write(path: &str, text: &str, fixed_bytes: usize) {
    let mut out = text.as_bytes().to_vec();
    if fixed_bytes > 0 {
        if out.len() < fixed_bytes {
            out.resize(fixed_bytes, b' ');
        } else if out.len() > fixed_bytes {
            out.truncate(fixed_bytes);
        }
    }
    let tmp = format!("{}.tmp", path);
    if fs::write(&tmp, &out).is_ok() {
        let _ = fs::rename(&tmp, path);
    }
}

// Standard ISO/IEC 10918-1 Annex K Huffman tables (420 bytes) injected automatically for
// UVC MJPEG webcams that omit DHT segments so <img>/WebKit2GTK always decodes cleanly.
static STD_JPEG_DHT: [u8; 420] = [
    0xFF, 0xC4, 0x01, 0xA2,
    // Luminance DC (0x00)
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    // Luminance AC (0x10)
    0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7D,
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
    // Chrominance DC (0x01)
    0x01, 0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    // Chrominance AC (0x11)
    0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0x77,
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0,
    0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26,
    0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5,
    0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3,
    0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
];

/// Marker-aware JPEG frame extractor (immune to embedded EXIF thumbnails and auto-injects
/// ISO Annex-K DHT tables when a UVC camera omits them).
pub fn extract_next_jpeg(buf: &mut Vec<u8>) -> Option<Vec<u8>> {
    let soi = match buf.windows(2).position(|w| w == [0xFF, 0xD8]) {
        Some(i) => i,
        None => {
            if buf.len() > 262144 {
                buf.clear();
            }
            return None;
        }
    };
    if soi > 0 {
        buf.drain(..soi);
    }

    let mut pos = 2usize;
    let mut has_dht = false;
    let mut sos_off: Option<usize> = None;

    // Walk header markers cleanly (skipping segment payloads like APP1/EXIF) until SOS (0xFF 0xDA)
    while pos + 1 < buf.len() {
        if buf[pos] != 0xFF {
            // Corrupt header — discard this SOI so we resync on the next valid frame
            buf.drain(..2);
            return None;
        }
        let seg_start = pos;
        while pos < buf.len() && buf[pos] == 0xFF {
            pos += 1;
        }
        if pos >= buf.len() {
            return None;
        }
        let m = buf[pos];
        pos += 1;
        if m == 0x00 || m == 0x01 || (0xD0..=0xD7).contains(&m) || m == 0xD8 {
            continue;
        }
        if m == 0xD9 {
            // Empty/truncated frame
            buf.drain(..pos);
            return None;
        }
        if pos + 2 > buf.len() {
            return None;
        }
        let seg_len = u16::from_be_bytes([buf[pos], buf[pos + 1]]) as usize;
        if seg_len < 2 {
            buf.drain(..2);
            return None;
        }
        if pos + seg_len > buf.len() {
            return None;
        }
        if m == 0xC4 {
            has_dht = true;
        }
        if m == 0xDA {
            sos_off = Some(seg_start);
            pos += seg_len;
            break;
        }
        pos += seg_len;
    }

    let sos = sos_off?;
    // Scan entropy-coded data after SOS for EOI (0xFF 0xD9)
    let eoi_rel = buf[pos..].windows(2).position(|w| w == [0xFF, 0xD9])?;
    let end = pos + eoi_rel + 2;

    let frame = if has_dht {
        buf[..end].to_vec()
    } else {
        let mut out = Vec::with_capacity(end + STD_JPEG_DHT.len());
        out.extend_from_slice(&buf[..sos]);
        out.extend_from_slice(&STD_JPEG_DHT);
        out.extend_from_slice(&buf[sos..end]);
        out
    };
    buf.drain(..end);
    Some(frame)
}

fn b64_encode(data: &[u8]) -> String {
    const TBL: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(((data.len() + 2) / 3) * 4);
    for c in data.chunks(3) {
        let b0 = c[0] as u32;
        let b1 = if c.len() > 1 { c[1] as u32 } else { 0 };
        let b2 = if c.len() > 2 { c[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TBL[((n >> 18) & 63) as usize] as char);
        out.push(TBL[((n >> 12) & 63) as usize] as char);
        out.push(if c.len() > 1 { TBL[((n >> 6) & 63) as usize] as char } else { '=' });
        out.push(if c.len() > 2 { TBL[(n & 63) as usize] as char } else { '=' });
    }
    out
}

fn capture_rx_server_snap(url: &str, tok: &str) -> Option<Json> {
    let ff = resolve_cmd_exe("ffmpeg");
    let mut cmd = Command::new(&ff);
    hide_console(&mut cmd);
    cmd.args([
        "-hide_banner", "-loglevel", "error",
        "-probesize", "2500000", "-analyzeduration", "2500000",
    ]);
    if !tok.is_empty() {
        cmd.args(["-headers", &format!("Authorization: Bearer {}\r\n", tok)]);
    }
    cmd.args([
        "-i", url,
        "-frames:v", "1",
        "-vf", "scale=640:360:flags=fast_bilinear,format=rgb24",
        "-f", "rawvideo", "pipe:1",
    ]);
    cmd.stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::null());
    let mut child = cmd.spawn().ok()?;
    let mut out_pipe = child.stdout.take()?;
    let th = thread::spawn(move || {
        let mut buf = Vec::with_capacity(640 * 360 * 3);
        let _ = out_pipe.read_to_end(&mut buf);
        buf
    });
    let deadline = Instant::now() + Duration::from_millis(4500);
    loop {
        if let Ok(Some(_)) = child.try_wait() {
            break;
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            break;
        }
        thread::sleep(Duration::from_millis(25));
    }
    let rgb = th.join().ok()?;
    if rgb.len() < 640 * 360 * 3 {
        return None;
    }
    let rgb = &rgb[..640 * 360 * 3];
    let mut hist = [0u64; 256];
    let mut sr: u64 = 0;
    let mut sg: u64 = 0;
    let mut sb: u64 = 0;
    let mut y_min = 255u8;
    let mut y_max = 0u8;
    let mut b16: u64 = 0;
    let mut a235: u64 = 0;
    let n = (640 * 360) as u64;
    for px in rgb.chunks_exact(3) {
        let r = px[0] as u64;
        let g = px[1] as u64;
        let b = px[2] as u64;
        sr += r; sg += g; sb += b;
        let y = ((77 * r + 150 * g + 29 * b) >> 8) as u8;
        hist[y as usize] += 1;
        if y < y_min { y_min = y; }
        if y > y_max { y_max = y; }
        if y < 16 { b16 += 1; }
        if y > 235 { a235 += 1; }
    }
    let pct = |p: f64| -> i64 {
        let tgt = ((n as f64) * p) as u64;
        let mut acc = 0u64;
        for (v, &c) in hist.iter().enumerate() {
            acc += c;
            if acc >= tgt { return v as i64; }
        }
        255
    };
    let mr = (sr as f64) / (n as f64);
    let mg = (sg as f64) / (n as f64);
    let mb = (sb as f64) / (n as f64);

    // Encode crisp 640x360 JPEG from the same RGB24 frame
    let mut jpg_b64 = String::new();
    let mut jcmd = Command::new(&ff);
    hide_console(&mut jcmd);
    if let Ok(mut jc) = jcmd
        .args([
            "-hide_banner", "-loglevel", "error",
            "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "640x360", "-i", "pipe:0",
            "-frames:v", "1", "-c:v", "mjpeg", "-q:v", "4", "-f", "image2pipe", "pipe:1",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
    {
        if let Some(mut sin) = jc.stdin.take() {
            let _ = sin.write_all(rgb);
        }
        if let Some(mut sout) = jc.stdout.take() {
            let mut jpg = Vec::new();
            let _ = sout.read_to_end(&mut jpg);
            if jpg.len() > 200 {
                jpg_b64 = b64_encode(&jpg);
            }
        }
        let _ = jc.wait();
    }

    let mut j = Json::object();
    j.set("snap_width", 640);
    j.set("snap_height", 360);
    j.set("mean_r", (mr * 10.0).round() / 10.0);
    j.set("mean_g", (mg * 10.0).round() / 10.0);
    j.set("mean_b", (mb * 10.0).round() / 10.0);
    if mg > 1.0 {
        j.set("rg_ratio", ((mr / mg) * 10000.0).round() / 10000.0);
        j.set("bg_ratio", ((mb / mg) * 10000.0).round() / 10000.0);
    }
    j.set("y_min", y_min as i64);
    j.set("y_p05", pct(0.05));
    j.set("y_p50", pct(0.50));
    j.set("y_p95", pct(0.95));
    j.set("y_max", y_max as i64);
    j.set("pct_below_16", (((b16 as f64) * 10000.0) / (n as f64)).round() / 100.0);
    j.set("pct_above_235", (((a235 as f64) * 10000.0) / (n as f64)).round() / 100.0);
    j.set("jpeg_b64", jpg_b64);
    Some(j)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jpeg_extractor_handles_exif_and_missing_dht() {
        // Fake JPEG with APP1 containing an embedded SOI/EOI thumbnail AND missing DHT
        let mut fake = vec![0xFF, 0xD8];
        // APP1 segment: length=10 (2 len + 8 payload containing FF D8 ... FF D9)
        fake.extend_from_slice(&[0xFF, 0xE1, 0x00, 0x0A, 0x45, 0x78, 0xFF, 0xD8, 0x01, 0x02, 0xFF, 0xD9]);
        // SOS segment: length=6 + entropy + EOI
        fake.extend_from_slice(&[0xFF, 0xDA, 0x00, 0x06, 0x01, 0x01, 0x00, 0x00, 0x12, 0x34, 0xFF, 0xD9]);
        let mut buf = fake.clone();
        let out = extract_next_jpeg(&mut buf).expect("should extract full frame");
        assert!(buf.is_empty());
        assert_eq!(out.len(), fake.len() + STD_JPEG_DHT.len());
        assert_eq!(&out[..2], &[0xFF, 0xD8]);
        assert_eq!(&out[out.len() - 2..], &[0xFF, 0xD9]);
        assert!(out.windows(2).any(|w| w == [0xFF, 0xC4]));
    }
}

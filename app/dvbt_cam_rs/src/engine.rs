#[cfg(target_os = "linux")]
use crate::cam_ctrl::{
    self, c_str_from_bytes, ioctl, ViscaCfg, V4L2_CAP_DEVICE_CAPS, V4L2_CAP_VIDEO_CAPTURE,
    V4L2_PIX_FMT_MJPEG, VIDIOC_ENUM_FMT, VIDIOC_QUERYCAP,
};
#[cfg(not(target_os = "linux"))]
use crate::cam_ctrl::{self, ViscaCfg};
use crate::json::Json;
#[cfg(windows)]
use std::collections::BTreeSet;
use std::collections::VecDeque;
use std::env;
use std::fs::{self, OpenOptions};
#[cfg(windows)]
use std::io::Seek;
#[cfg(windows)]
use std::io::SeekFrom;
use std::io::{Read, Write};
#[cfg(target_os = "linux")]
use std::os::unix::fs::OpenOptionsExt;
#[cfg(windows)]
use std::os::windows::fs::OpenOptionsExt;
#[cfg(target_os = "linux")]
use std::os::unix::io::AsRawFd;
#[cfg(windows)]
use std::os::windows::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const VALID_BWS: [f64; 13] = [0.25, 0.333, 0.5, 0.75, 1.0, 1.7, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];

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

pub fn hide_console(cmd: &mut Command) -> &mut Command {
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

fn decode_optical_bar_rgb24(rgb: &[u8], w: usize, h: usize) -> Option<i64> {
    if rgb.len() < w * h * 3 || w < 64 || h < 48 {
        return None;
    }
    let is_cyan = |r: i32, g: i32, b: i32| g > 110 && b > 110 && (g - r) > 42 && (b - r) > 42;
    let is_mag = |r: i32, g: i32, b: i32| r > 110 && b > 110 && (r - g) > 42 && (b - g) > 42;

    // Pass 1: Row-by-row anchor-pair scan so stray cyan/magenta objects elsewhere in the frame
    // (shirts, LEDs, monitors, repeater OSDs) can never corrupt the barcode bounding box.
    #[derive(Clone, Copy)]
    struct RowPair {
        y: usize,
        x_l: usize,
        x_r: usize,
    }
    let mut row_pairs: Vec<RowPair> = Vec::new();
    for y in 0..h {
        let row = y * w * 3;
        let mut c_runs: Vec<(usize, usize)> = Vec::new();
        let mut m_runs: Vec<(usize, usize)> = Vec::new();
        let mut x = 0usize;
        while x < w {
            let i = row + x * 3;
            let (r, g, b) = (rgb[i] as i32, rgb[i + 1] as i32, rgb[i + 2] as i32);
            if is_cyan(r, g, b) {
                let x0 = x;
                while x + 1 < w {
                    let j = row + (x + 1) * 3;
                    if is_cyan(rgb[j] as i32, rgb[j + 1] as i32, rgb[j + 2] as i32) { x += 1; } else { break; }
                }
                if x >= x0 + 1 { c_runs.push((x0, x)); }
            } else if is_mag(r, g, b) {
                let x0 = x;
                while x + 1 < w {
                    let j = row + (x + 1) * 3;
                    if is_mag(rgb[j] as i32, rgb[j + 1] as i32, rgb[j + 2] as i32) { x += 1; } else { break; }
                }
                if x >= x0 + 1 { m_runs.push((x0, x)); }
            }
            x += 1;
        }
        if c_runs.is_empty() || m_runs.is_empty() {
            continue;
        }
        let mut best: Option<(usize, usize, i64)> = None;
        for &(c0, c1) in &c_runs {
            let c_len = (c1 - c0 + 1) as i64;
            for &(m0, m1) in &m_runs {
                if m0 <= c1 + 24 { continue; }
                let m_len = (m1 - m0 + 1) as i64;
                let span = (m0 - c1 - 1) as i64;
                let min_len = c_len.min(m_len).max(2);
                let max_len = c_len.max(m_len);
                if span < min_len * 8 || span > max_len * 32 { continue; }
                // Prefer pairs near expected 18x cell ratio and closer to the right edge
                let avg_len = (c_len + m_len) as f64 * 0.5;
                let ratio_err = ((span as f64) / avg_len - 18.0).abs();
                let score = (m1 as i64) * 4 - (ratio_err * 25.0) as i64;
                if best.map(|b| score > b.2).unwrap_or(true) {
                    best = Some((c1 + 1, m0 - 1, score));
                }
            }
        }
        if let Some((x_l, x_r, _)) = best {
            row_pairs.push(RowPair { y, x_l, x_r });
        }
    }
    if row_pairs.is_empty() {
        return None;
    }

    // Group contiguous/nearby matching rows with consistent x_l/x_r into vertical bands
    let mut bands: Vec<Vec<RowPair>> = Vec::new();
    for rp in row_pairs {
        let mut placed = false;
        for b in &mut bands {
            if let Some(last) = b.last() {
                if rp.y <= last.y + 3
                    && (rp.x_l as isize - last.x_l as isize).abs() <= 6
                    && (rp.x_r as isize - last.x_r as isize).abs() <= 6
                {
                    b.push(rp);
                    placed = true;
                    break;
                }
            }
        }
        if !placed {
            bands.push(vec![rp]);
        }
    }
    // Try thickest / rightmost bands first
    bands.sort_by(|a, b| {
        b.len().cmp(&a.len()).then_with(|| {
            let ax = a[a.len() / 2].x_r;
            let bx = b[b.len() / 2].x_r;
            bx.cmp(&ax)
        })
    });

    let now10 = ((unix_ms() / 10) as u32) & 0x3FFF;
    let try_decode = |mid_y: isize, x_l: usize, x_r: usize| -> Option<i64> {
        if x_r <= x_l || (x_r - x_l) < 24 { return None; }
        let span = (x_r - x_l) as f64;
        let mut lumas = [0.0f64; 18];
        let mut lo = 255.0f64;
        let mut hi = 0.0f64;
        for b_idx in 0..18 {
            let bx = ((x_l as f64) + (((b_idx as f64) + 0.5) / 18.0) * span).round() as isize;
            let mut sum = 0.0f64;
            let mut n = 0usize;
            for dy in -1..=1 {
                let py = mid_y + dy;
                if py < 0 || (py as usize) >= h { continue; }
                for dx in -1..=1 {
                    let px = bx + dx;
                    if px < 0 || (px as usize) >= w { continue; }
                    let i = ((py as usize) * w + (px as usize)) * 3;
                    sum += 0.299 * (rgb[i] as f64) + 0.587 * (rgb[i + 1] as f64) + 0.114 * (rgb[i + 2] as f64);
                    n += 1;
                }
            }
            let l = if n > 0 { sum / (n as f64) } else { 0.0 };
            lumas[b_idx] = l;
            if l < lo { lo = l; }
            if l > hi { hi = l; }
        }
        if (hi - lo) < 34.0 {
            return None;
        }
        for &alpha in &[0.50f64, 0.45, 0.55] {
            let thr = lo + (hi - lo) * alpha;
            let mut bits18: u32 = 0;
            for &l in &lumas {
                bits18 = (bits18 << 1) | if l >= thr { 1 } else { 0 };
            }
            let t10 = (bits18 >> 4) & 0x3FFF;
            let chk = bits18 & 0xF;
            let exp = ((t10 ^ (t10 >> 4) ^ (t10 >> 8) ^ (t10 >> 12)) ^ 0x5) & 0xF;
            if chk == exp {
                let delta_ms = (((now10 + 0x4000 - t10) & 0x3FFF) as i64) * 10;
                if (20..=60000).contains(&delta_ms) {
                    return Some(delta_ms);
                }
            }
        }
        None
    };

    for band in &bands {
        let mid = band[band.len() / 2];
        let mut xs_l: Vec<usize> = band.iter().map(|p| p.x_l).collect();
        let mut xs_r: Vec<usize> = band.iter().map(|p| p.x_r).collect();
        xs_l.sort_unstable();
        xs_r.sort_unstable();
        let xl = xs_l[xs_l.len() / 2];
        let xr = xs_r[xs_r.len() / 2];
        if let Some(ms) = try_decode(mid.y as isize, xl, xr) {
            return Some(ms);
        }
        for rp in band {
            if let Some(ms) = try_decode(rp.y as isize, rp.x_l, rp.x_r) {
                return Some(ms);
            }
        }
    }
    None
}

fn count_green_ping_rgb24(rgb: &[u8], w: usize, h: usize) -> i32 {
    if rgb.len() < w * h * 3 || w < 64 || h < 48 {
        return 0;
    }
    let x0 = (w * 46) / 100;
    let y0 = (h * 22) / 100;
    let mut hits = 0i32;
    for y in y0..h {
        let row = y * w * 3;
        for x in x0..w {
            let i = row + x * 3;
            let r = rgb[i] as i32;
            let g = rgb[i + 1] as i32;
            let b = rgb[i + 2] as i32;
            if g > 165 && (g - r) > 65 && (g - b) > 65 {
                hits += 1;
            }
        }
    }
    hits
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

pub fn default_pair_device_name() -> String {
    #[allow(unused_mut)]
    let mut raw = env::var("COMPUTERNAME")
        .or_else(|_| env::var("HOSTNAME"))
        .ok()
        .or_else(|| fs::read_to_string("/etc/hostname").ok())
        .unwrap_or_default();
    #[cfg(target_os = "macos")]
    if raw.trim().is_empty() {
        if let Ok(out) = Command::new("scutil").args(["--get", "ComputerName"]).output() {
            if out.status.success() {
                raw = String::from_utf8_lossy(&out.stdout).trim().to_string();
            }
        }
        if raw.trim().is_empty() {
            if let Ok(out) = Command::new("hostname").arg("-s").output() {
                if out.status.success() {
                    raw = String::from_utf8_lossy(&out.stdout).trim().to_string();
                }
            }
        }
    }
    let host: String = raw
        .trim()
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '-' || *c == '_' || *c == '.' || *c == ' ')
        .take(28)
        .collect::<String>()
        .trim()
        .to_string();
    if host.is_empty() {
        "dvbt-cam".to_string()
    } else {
        format!("dvbt-cam ({})", host)
    }
}

pub fn sanitize_pair_name(raw: &str) -> String {
    let clean: String = raw
        .trim()
        .chars()
        .filter(|c| *c >= ' ' && *c <= '~')
        .take(48)
        .collect();
    if clean.is_empty() {
        default_pair_device_name()
    } else {
        clean
    }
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
        "1/2" | "3/5" | "2/3" | "3/4" | "4/5" | "5/6" | "7/8" => fec.trim().to_string(),
        _ => "2/3".to_string(),
    }
}

pub fn normalize_gi_sel(gi: i32) -> i32 {
    if (0..=6).contains(&gi) { gi } else { 0 }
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
        "256QAM" | "3" => "256QAM".to_string(),
        _ => "QPSK".to_string(),
    }
}

pub fn normalize_tx_standard(std_s: &str) -> String {
    let s = std_s.trim();
    if s.eq_ignore_ascii_case("dvbt2") {
        "dvbt2".to_string()
    } else if s.eq_ignore_ascii_case("ntsc_am") || s.eq_ignore_ascii_case("ntsc-am") || s.eq_ignore_ascii_case("ntsc") {
        "ntsc_am".to_string()
    } else if s.eq_ignore_ascii_case("ntsc_fm") || s.eq_ignore_ascii_case("ntsc-fm") {
        "ntsc_fm".to_string()
    } else {
        "dvbt".to_string()
    }
}

pub fn dvbt2_muxrate_bps(bw_mhz: f64, fec: &str, gi_sel: i32, mod_s: &str, pp: i32) -> i32 {
    let bw = normalize_bw_mhz(bw_mhz);
    let fr = normalize_fec_rate(fec);
    let k_bch: f64 = match fr.as_str() {
        "1/2" => 7032.0,
        "3/5" => 9552.0,
        "2/3" => 10632.0,
        "3/4" => 11712.0,
        "4/5" => 12432.0,
        "5/6" => 13152.0,
        _ => 10632.0,
    };
    let m = normalize_modulation(mod_s);
    let bps: f64 = match m.as_str() {
        "256QAM" => 8.0,
        "64QAM" => 6.0,
        "16QAM" => 4.0,
        _ => 2.0,
    };
    let gi = normalize_gi_sel(gi_sel) as usize;
    let gi_samps = [64, 128, 256, 512, 16, 152, 304][gi];
    let auto_pp = [7, 4, 2, 1, 7, 4, 2][gi];
    let use_pp = if (1..=7).contains(&pp) { pp as usize } else { auto_pp };
    let pp_tbl: [(i32, i32, i32, bool); 8] = [
        (0, 0, 0, false),
        (4, 1522, 1136, true),
        (2, 1532, 1420, true),
        (4, 1596, 1420, true),
        (2, 1602, 1562, true),
        (4, 1632, 1562, true),
        (2, 1668, 1668, false),
        (4, 1646, 1632, true),
    ];
    let (dy, cd, fc, has_fc) = pp_tbl[use_pp];
    let fs = bw * (8000000.0 / 7.0);
    let n_cells_fec = (16200.0 / bps) as i32;
    let sym_sec = (2048.0 + gi_samps as f64) / fs;
    let target_l = ((0.085 / sym_sec).round() as i32 - 8).clamp(32, 200);
    let mut best_l = target_l;
    let mut best_n = 2;
    let mut best_score = -1.0e9_f64;
    let mut l = 28;
    while l <= 216 {
        let dc = if has_fc { (l - 1) * cd + fc } else { l * cd };
        let tot = 6352 + dc;
        let nf = tot / n_cells_fec;
        if (2..=128).contains(&nf) {
            let score = (nf * n_cells_fec) as f64 / (tot as f64) - 0.00015 * ((l - target_l).abs() as f64);
            if score > best_score {
                best_score = score;
                best_l = l;
                best_n = nf;
            }
        }
        l += dy;
    }
    let frame_sec = (2048.0 + ((8 + best_l) * (2048 + gi_samps)) as f64) / fs;
    (((best_n as f64) * (k_bch - 80.0)) / frame_sec).round() as i32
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
    let gden = gi_dens[(normalize_gi_sel(gi_sel) & 3) as usize];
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
    pub supports_1080p: bool,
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
    pub standard: String,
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
        let standard = if j.has("standard") {
            normalize_tx_standard(&j.get("standard").as_str("dvbt"))
        } else if j.has("tx_standard") {
            normalize_tx_standard(&j.get("tx_standard").as_str("dvbt"))
        } else if modulation == "256QAM" || fec == "3/5" || fec == "4/5" || gi > 3 {
            "dvbt2".to_string()
        } else {
            "dvbt".to_string()
        };
        let raw_lbl = j.get("label").as_str("");
        let trimmed = raw_lbl.trim();
        let label: String = if trimmed.is_empty() {
            format!("{:.2} MHz", freq_r)
        } else {
            trimmed.chars().take(47).collect()
        };
        Some(Self { label, freq_mhz: freq_r, bw_mhz: bw, fec_rate: fec, gi_sel: gi, modulation, standard })
    }

    pub fn to_json(&self) -> Json {
        let mut o = Json::object();
        o.set("label", self.label.as_str());
        o.set("freq_mhz", self.freq_mhz);
        o.set("bw_mhz", self.bw_mhz);
        o.set("fec_rate", self.fec_rate.as_str());
        o.set("gi_sel", self.gi_sel);
        o.set("modulation", self.modulation.as_str());
        o.set("standard", self.standard.as_str());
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
    pub sdr_auth_mode: String,
    pub sdr_pair_name: String,
    pub video_dev: String,
    pub audio_dev: String,
    pub width: i32,
    pub height: i32,
    pub fps: String,
    pub res_manual: bool,
    pub profile: String,
    pub encoder: String,
    pub bw_mhz: f64,
    pub fec_rate: String,
    pub gi_sel: i32,
    pub modulation: String,
    pub tx_standard: String,
    pub t2_pp: i32,
    pub tx_freq_mhz: f64,
    pub tx_rf_port: i32,
    pub rx_rf_port: i32,
    pub transport: String,
    pub vbitrate_kbps: i32,
    pub abitrate_kbps: i32,
    pub audio_codec: String,
    pub video_codec: String,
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
    pub fx_active: bool,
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
            sdr_auth_mode: String::new(),
            sdr_pair_name: default_pair_device_name(),
            video_dev: String::new(),
            audio_dev: String::new(),
            width: 1920,
            height: 1080,
            fps: "30".to_string(),
            res_manual: false,
            profile: "high_quality".to_string(),
            encoder: "auto".to_string(),
            bw_mhz: 2.0,
            fec_rate: "2/3".to_string(),
            gi_sel: 0,
            modulation: "QPSK".to_string(),
            tx_standard: "dvbt".to_string(),
            t2_pp: 0,
            tx_freq_mhz: 434.0,
            tx_rf_port: 1,
            rx_rf_port: 1,
            transport: "udp".to_string(),
            vbitrate_kbps: 1350,
            abitrate_kbps: 192,
            audio_codec: "aac".to_string(),
            video_codec: "h264".to_string(),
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
            fx_active: false,
            tx_presets: Vec::new(),
            visca: ViscaCfg::default(),
        }
    }
}

impl AppConfig {
    pub fn normalize(&mut self) {
        self.bw_mhz = normalize_bw_mhz(self.bw_mhz);
        self.tx_standard = normalize_tx_standard(&self.tx_standard);
        self.t2_pp = if (0..=7).contains(&self.t2_pp) { self.t2_pp } else { 0 };
        self.fec_rate = normalize_fec_rate(&self.fec_rate);
        self.gi_sel = normalize_gi_sel(self.gi_sel);
        self.modulation = normalize_modulation(&self.modulation);
        if self.tx_standard == "dvbt" {
            if self.modulation == "256QAM" { self.modulation = "64QAM".to_string(); }
            if self.fec_rate == "3/5" || self.fec_rate == "4/5" { self.fec_rate = "2/3".to_string(); }
            if self.gi_sel > 3 { self.gi_sel = 0; }
        } else if self.fec_rate == "7/8" {
            self.fec_rate = "5/6".to_string();
        }
        if self.width < 160 || self.width > 3840 { self.width = 1920; }
        if self.height < 120 || self.height > 2160 { self.height = 1080; }
        self.fps = match self.fps.trim() {
            "10" | "15" | "20" | "24" | "25" | "29.97" | "30" | "60" => self.fps.trim().to_string(),
            _ => "30".to_string(),
        };
        if self.profile != "low_latency" { self.profile = "high_quality".to_string(); }
        if self.encoder.is_empty() { self.encoder = "auto".to_string(); }
        if self.transport != "tcp" { self.transport = "udp".to_string(); }
        if !self.tx_freq_mhz.is_finite() || self.tx_freq_mhz < 70.0 || self.tx_freq_mhz > 6000.0 {
            self.tx_freq_mhz = 434.0;
        }
        if !self.sdr_token.bytes().all(|b| b >= 0x21 && b <= 0x7E) || self.sdr_token.len() > 256 {
            self.sdr_token.clear();
        }
        self.sdr_auth_mode = match self.sdr_auth_mode.trim() {
            "paired" => if self.sdr_token.is_empty() { String::new() } else { "paired".to_string() },
            "session" => "session".to_string(),
            _ => String::new(),
        };
        self.sdr_pair_name = sanitize_pair_name(&self.sdr_pair_name);
        if self.tx_rf_port != 2 { self.tx_rf_port = 1; }
        if self.rx_rf_port != 2 { self.rx_rf_port = 1; }
        if self.vbitrate_kbps < 64 || self.vbitrate_kbps > 24000 { self.vbitrate_kbps = 1350; }
        if self.abitrate_kbps < 32 || self.abitrate_kbps > 320 { self.abitrate_kbps = 192; }
        let ac = self.audio_codec.trim().to_ascii_lowercase();
        self.audio_codec = if ac == "mp2" || ac == "mpeg2" { "mp2".to_string() } else { "aac".to_string() };
        let vc = self.video_codec.trim().to_ascii_lowercase();
        self.video_codec = if vc == "h265" || vc == "hevc" { "h265".to_string() } else { "h264".to_string() };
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
        if allow_auth && j.has("sdr_auth_mode") { self.sdr_auth_mode = j.get("sdr_auth_mode").as_str(""); }
        if j.has("sdr_pair_name") { self.sdr_pair_name = j.get("sdr_pair_name").as_str(""); }
        if j.has("video_dev") { self.video_dev = j.get("video_dev").as_str(""); }
        if j.has("audio_dev") { self.audio_dev = j.get("audio_dev").as_str(""); }
        if j.has("width") { self.width = j.get("width").as_int(self.width as i64) as i32; }
        if j.has("height") { self.height = j.get("height").as_int(self.height as i64) as i32; }
        if j.has("fps") { self.fps = j.get("fps").as_str(&self.fps); }
        if j.has("res_manual") { self.res_manual = j.get("res_manual").as_bool(self.res_manual); }
        if j.has("profile") { self.profile = j.get("profile").as_str(&self.profile); }
        if j.has("encoder") { self.encoder = j.get("encoder").as_str(&self.encoder); }
        if j.has("bw_mhz") { self.bw_mhz = j.get("bw_mhz").as_num(self.bw_mhz); }
        if j.has("fec_rate") { self.fec_rate = j.get("fec_rate").as_str(&self.fec_rate); }
        if j.has("gi_sel") { self.gi_sel = j.get("gi_sel").as_int(self.gi_sel as i64) as i32; }
        if j.has("modulation") { self.modulation = j.get("modulation").as_str(&self.modulation); }
        if j.has("tx_standard") { self.tx_standard = j.get("tx_standard").as_str(&self.tx_standard); }
        if j.has("standard") { self.tx_standard = j.get("standard").as_str(&self.tx_standard); }
        if j.has("t2_pp") { self.t2_pp = j.get("t2_pp").as_int(self.t2_pp as i64) as i32; }
        if j.has("tx_freq_mhz") { self.tx_freq_mhz = j.get("tx_freq_mhz").as_num(self.tx_freq_mhz); }
        if j.has("tx_rf_port") { self.tx_rf_port = j.get("tx_rf_port").as_int(self.tx_rf_port as i64) as i32; }
        if j.has("rx_rf_port") { self.rx_rf_port = j.get("rx_rf_port").as_int(self.rx_rf_port as i64) as i32; }
        if j.has("transport") { self.transport = j.get("transport").as_str(&self.transport); }
        if j.has("vbitrate_kbps") { self.vbitrate_kbps = j.get("vbitrate_kbps").as_int(self.vbitrate_kbps as i64) as i32; }
        if j.has("abitrate_kbps") { self.abitrate_kbps = j.get("abitrate_kbps").as_int(self.abitrate_kbps as i64) as i32; }
        if j.has("audio_codec") { self.audio_codec = j.get("audio_codec").as_str(&self.audio_codec); }
        if j.has("video_codec") { self.video_codec = j.get("video_codec").as_str(&self.video_codec); }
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
        if j.has("fx_active") { self.fx_active = j.get("fx_active").as_bool(self.fx_active); }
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
        j.set("sdr_auth_mode", self.sdr_auth_mode.as_str());
        j.set("sdr_pair_name", self.sdr_pair_name.as_str());
        j.set("video_dev", self.video_dev.as_str());
        j.set("audio_dev", self.audio_dev.as_str());
        j.set("width", self.width);
        j.set("height", self.height);
        j.set("fps", self.fps.as_str());
        j.set("res_manual", self.res_manual);
        j.set("profile", self.profile.as_str());
        j.set("encoder", self.encoder.as_str());
        j.set("bw_mhz", self.bw_mhz);
        j.set("fec_rate", self.fec_rate.as_str());
        j.set("gi_sel", self.gi_sel);
        j.set("modulation", self.modulation.as_str());
        j.set("tx_standard", self.tx_standard.as_str());
        j.set("t2_pp", self.t2_pp);
        j.set("tx_freq_mhz", self.tx_freq_mhz);
        j.set("tx_rf_port", self.tx_rf_port);
        j.set("rx_rf_port", self.rx_rf_port);
        j.set("transport", self.transport.as_str());
        j.set("vbitrate_kbps", self.vbitrate_kbps);
        j.set("abitrate_kbps", self.abitrate_kbps);
        j.set("audio_codec", self.audio_codec.as_str());
        j.set("video_codec", self.video_codec.as_str());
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
        j.set("fx_active", self.fx_active);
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
    #[cfg(target_os = "macos")]
    {
        let base = env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
        PathBuf::from(base)
            .join("Library")
            .join("Application Support")
            .join("dvbt-cam")
            .join("dvbt_cam.json")
    }
    #[cfg(all(unix, not(target_os = "macos")))]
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
    if let Some(path_env) = env::var_os("PATH") {
        for dir in env::split_paths(&path_env) {
            for c in &candidates {
                let cand = dir.join(c);
                if cand.is_file() {
                    return Some(cand);
                }
            }
        }
    }
    // macOS GUI apps launched from Finder do not inherit Homebrew's shell PATH.
    #[cfg(target_os = "macos")]
    for dir in ["/opt/homebrew/bin", "/usr/local/bin", "/opt/local/bin"] {
        for c in &candidates {
            let cand = Path::new(dir).join(c);
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    None
}

pub fn resolve_cmd_exe(name: &str) -> String {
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

#[cfg(target_os = "linux")]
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

#[cfg(target_os = "linux")]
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
                    supports_1080p: true,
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

#[cfg(target_os = "macos")]
pub fn detect_devices() -> DeviceList {
    let mut dl = DeviceList {
        os_name: "macOS".to_string(),
        backend: "macOS AVFoundation".to_string(),
        videos: Vec::new(),
        audios: vec![AudioDev {
            id: "none".to_string(),
            label: "No Audio (Silent AAC Track)".to_string(),
        }],
    };
    if which_exe("ffmpeg").is_some() {
        let (_, _, err) = run_cmd_capture(
            &["ffmpeg", "-hide_banner", "-list_devices", "true", "-f", "avfoundation", "-i", ""],
            8000,
        );
        let mut section = "";
        let mut cams: Vec<VideoDev> = Vec::new();
        let mut screens: Vec<VideoDev> = Vec::new();
        for line in err.lines() {
            if line.contains("AVFoundation video devices:") {
                section = "video";
                continue;
            }
            if line.contains("AVFoundation audio devices:") {
                section = "audio";
                continue;
            }
            if section.is_empty() {
                continue;
            }
            // Format: [AVFoundation indev @ 0x...] [0] FaceTime HD Camera
            let after_hdr = match line.find(']') {
                Some(i) => &line[i + 1..],
                None => continue,
            };
            let lb = match after_hdr.find('[') {
                Some(i) => i,
                None => continue,
            };
            let rest = &after_hdr[lb + 1..];
            let rb = match rest.find(']') {
                Some(i) => i,
                None => continue,
            };
            let idx = rest[..rb].trim();
            if idx.is_empty() || !idx.chars().all(|c| c.is_ascii_digit()) {
                continue;
            }
            let raw_name = rest[rb + 1..].trim();
            if raw_name.is_empty() {
                continue;
            }
            // Martin Riedl / FFmpeg 7+ appends "  [uid:0x...] [serial:...]" to AVFoundation device names.
            // Strip bracketed metadata so labels stay clean, getUserMedia matches 1:1, and FFmpeg can
            // address devices by stable localizedName instead of shifting numeric indices!
            let clean_name = raw_name
                .split("  [")
                .next()
                .unwrap_or(raw_name)
                .trim();
            if clean_name.is_empty() {
                continue;
            }
            if section == "video" {
                let lo = clean_name.to_ascii_lowercase();
                let dup = cams.iter().any(|c| c.id == clean_name) || screens.iter().any(|c| c.id == clean_name);
                let use_name_id = !dup && !clean_name.contains(':') && !lo.contains("capture screen");
                let dev_id = if use_name_id { clean_name.to_string() } else { idx.to_string() };
                let entry = VideoDev {
                    id: dev_id,
                    label: clean_name.to_string(),
                    mjpeg: false,
                    supports_1080p: false,
                    v4l2_formats: vec!["NV12".to_string()],
                    v4l2_limited: false,
                    v4l2_bt709: false,
                    v4l2_cs: 0,
                    v4l2_ycbcr: 0,
                    v4l2_quant: 0,
                };
                if lo.contains("capture screen") {
                    screens.push(entry);
                } else {
                    cams.push(entry);
                }
            } else if section == "audio" {
                let aid = if !clean_name.contains(':') {
                    format!("avf:{}", clean_name)
                } else {
                    format!("avf:{}", idx)
                };
                dl.audios.push(AudioDev {
                    id: aid,
                    label: clean_name.to_string(),
                });
            }
        }
        cams.sort_by_key(|v| {
            let lo = v.label.to_ascii_lowercase();
            let is_virt = lo.contains("virtual") || lo.contains("obs ") || lo.contains("ndi ") || lo.contains("iphone") || lo.contains("continuity");
            let is_obsbot = lo.contains("obsbot");
            (if is_virt { 1 } else { 0 }, if is_obsbot { 0 } else { 1 })
        });
        // Rank real microphones ahead of optical S/PDIF (Built-in Digital Input) & virtual loopback drivers
        // so fresh macOS installs don't default to an unclocked optical port that fails AVFoundation open.
        if dl.audios.len() > 2 {
            dl.audios[1..].sort_by_key(|a| {
                let lo = a.label.to_ascii_lowercase();
                let is_bad = lo.contains("digital input")
                    || lo.contains("zoomaudiodevice")
                    || lo.contains("teams audio")
                    || lo.contains("blackhole")
                    || lo.contains("soundflower")
                    || lo.contains("loopback")
                    || lo.contains("virtual");
                let is_mic = lo.contains("microphone")
                    || lo.contains("mic")
                    || lo.contains("obsbot")
                    || lo.contains("logitech")
                    || lo.contains("usb")
                    || lo.contains("webcam");
                (if is_bad { 2 } else if is_mic { 0 } else { 1 }, a.label.clone())
            });
        }
        dl.videos.extend(cams);
        dl.videos.extend(screens);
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
                    let perr_lc = perr.to_ascii_lowercase();
                    let mjpg = perr_lc.contains("vcodec=mjpeg");
                    let sup_1080p = perr_lc.contains("1920x1080") || !perr_lc.contains("1280x720");
                    dl.videos.push(VideoDev {
                        id: name.clone(),
                        label: name.clone(),
                        mjpeg: mjpg,
                        supports_1080p: sup_1080p,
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
    const IMG_EXTS: &[&str] = &["jpg", "jpeg", "png", "bmp", "webp", "gif", "tif", "tiff", "heic", "heif"];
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
    // Check read permission explicitly instead of silently reporting 0 files on macOS TCC PermissionDenied
    if let Err(e) = fs::read_dir(d) {
        out.set("ok", false);
        let msg = if e.kind() == std::io::ErrorKind::PermissionDenied {
            "Permission denied reading folder (allow folder access in System Settings -> Privacy & Security)"
                .to_string()
        } else {
            format!("Cannot read folder: {}", e)
        };
        out.set("error", msg.as_str());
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

#[cfg(target_os = "macos")]
extern "C" {
    fn dvbt_macos_browse_folder(
        initial: *const std::ffi::c_char,
        title: *const std::ffi::c_char,
        out_buf: *mut std::ffi::c_char,
        out_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_list_photo_albums(
        out_json: *mut std::ffi::c_char,
        out_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_export_photo_album(
        album_id: *const std::ffi::c_char,
        dest_dir: *const std::ffi::c_char,
        max_items: std::ffi::c_int,
        err_buf: *mut std::ffi::c_char,
        err_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_list_screen_sources(
        out_json: *mut std::ffi::c_char,
        out_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_start_screen_capture(
        source_id: *const std::ffi::c_char,
        max_w: std::ffi::c_int,
        max_h: std::ffi::c_int,
        cb: extern "C" fn(*const u8, std::ffi::c_int),
        err_buf: *mut std::ffi::c_char,
        err_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_stop_screen_capture();
    fn dvbt_macos_person_mask(
        rgba_in: *const u8,
        w: std::ffi::c_int,
        h: std::ffi::c_int,
        mask_out: *mut u8,
        out_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_vision_diag(buf: *mut std::ffi::c_char, cap: std::ffi::c_int) -> std::ffi::c_int;
    fn dvbt_macos_start_fx_cam(
        dev_name: *const std::ffi::c_char,
        max_w: std::ffi::c_int,
        max_h: std::ffi::c_int,
        cb: extern "C" fn(*const u8, std::ffi::c_int),
        err_buf: *mut std::ffi::c_char,
        err_cap: std::ffi::c_int,
    ) -> std::ffi::c_int;
    fn dvbt_macos_stop_fx_cam();
    fn dvbt_macos_fxcam_diag(buf: *mut std::ffi::c_char, cap: std::ffi::c_int);
}

pub fn fx_vision_native() -> bool {
    cfg!(target_os = "macos")
}

pub fn fx_person_mask(rgba: &[u8], w: i32, h: i32) -> Option<Vec<u8>> {
    if w < 32 || h < 32 || w > 512 || h > 512 {
        return None;
    }
    let need_in = (w as usize) * (h as usize) * 4;
    if rgba.len() < need_in {
        return None;
    }
    #[cfg(target_os = "macos")]
    {
        let need_out = (w as usize) * (h as usize);
        let mut out = vec![0u8; need_out];
        let rc = unsafe {
            dvbt_macos_person_mask(
                rgba.as_ptr(),
                w as std::ffi::c_int,
                h as std::ffi::c_int,
                out.as_mut_ptr(),
                out.len() as std::ffi::c_int,
            )
        };
        if rc == need_out as std::ffi::c_int {
            return Some(out);
        }
        None
    }
    #[cfg(not(target_os = "macos"))]
    {
        let _ = (rgba, w, h);
        None
    }
}

pub fn fx_vision_diag_update() -> Option<String> {
    #[cfg(target_os = "macos")]
    {
        static LAST_VER: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(0);
        let mut buf = [0u8; 256];
        let ver = unsafe {
            dvbt_macos_vision_diag(buf.as_mut_ptr() as *mut std::ffi::c_char, buf.len() as std::ffi::c_int)
        };
        if ver > 0 && LAST_VER.swap(ver, Ordering::Relaxed) != ver {
            let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            let s = String::from_utf8_lossy(&buf[..end]).trim().to_string();
            if !s.is_empty() {
                return Some(s);
            }
        }
        None
    }
    #[cfg(not(target_os = "macos"))]
    {
        None
    }
}

pub fn fx_cam_diag_once() -> Option<String> {
    #[cfg(target_os = "macos")]
    {
        let mut buf = [0u8; 256];
        unsafe {
            dvbt_macos_fxcam_diag(buf.as_mut_ptr() as *mut std::ffi::c_char, buf.len() as std::ffi::c_int);
        }
        let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
        let s = String::from_utf8_lossy(&buf[..end]).trim().to_string();
        if !s.is_empty() {
            return Some(s);
        }
        None
    }
    #[cfg(not(target_os = "macos"))]
    {
        None
    }
}

fn fx_assets_root() -> PathBuf {
    let base = config_path()
        .parent()
        .map(|p| p.to_path_buf())
        .unwrap_or_else(|| PathBuf::from("."));
    base.join("dvbt_cam_fx")
}

mod fx_bundle {
    include!(concat!(env!("OUT_DIR"), "/fx_bundle.rs"));
}

pub enum FxModelBytes {
    Static(&'static [u8]),
    Owned(Vec<u8>),
}

impl FxModelBytes {
    pub fn as_slice(&self) -> &[u8] {
        match self {
            FxModelBytes::Static(s) => s,
            FxModelBytes::Owned(v) => v.as_slice(),
        }
    }
}

#[derive(Clone, Default)]
struct FxModelDlState {
    downloading: bool,
    model: String,
    label: String,
    stage: String,
    bytes_done: u64,
    bytes_total: u64,
    pct: u32,
    error: String,
}

fn fx_dl_state() -> &'static Mutex<FxModelDlState> {
    static ST: std::sync::OnceLock<Mutex<FxModelDlState>> = std::sync::OnceLock::new();
    ST.get_or_init(|| Mutex::new(FxModelDlState::default()))
}

fn fx_external_resources_dir() -> Option<PathBuf> {
    let exe = env::current_exe().ok()?;
    let exe_dir = exe.parent()?;
    // macOS .app bundle: Contents/MacOS/dvbt-cam-rs -> Contents/Resources/fx_models/
    if let Some(contents) = exe_dir.parent() {
        let res = contents.join("Resources").join("fx_models");
        if res.is_dir() {
            return Some(res);
        }
    }
    let beside = exe_dir.join("fx_models");
    if beside.is_dir() {
        return Some(beside);
    }
    None
}

pub fn fx_models_bundled() -> bool {
    if fx_bundle::FX_MODELS_EMBEDDED {
        return true;
    }
    if let Some(dir) = fx_external_resources_dir() {
        return dir.join("selfie_multiclass_256x256.tflite.gz").is_file()
            && dir.join("vision_wasm_internal.wasm.gz").is_file();
    }
    false
}

fn fx_asset_spec(name: &str) -> Option<(&'static str, &'static str, u64)> {
    // (mime, fallback_url, expected_bytes)
    match name {
        "vision_bundle.cjs" => Some((
            "application/javascript; charset=utf-8",
            "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/vision_bundle.cjs",
            134_000,
        )),
        "vision_wasm_internal.js" => Some((
            "application/javascript; charset=utf-8",
            "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/wasm/vision_wasm_internal.js",
            210_000,
        )),
        "vision_wasm_internal.wasm" => Some((
            "application/wasm",
            "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/wasm/vision_wasm_internal.wasm",
            9_424_000,
        )),
        "selfie_multiclass_256x256.tflite" => Some((
            "application/octet-stream",
            "https://storage.googleapis.com/mediapipe-models/image_segmenter/selfie_multiclass_256x256/float32/latest/selfie_multiclass_256x256.tflite",
            16_372_000,
        )),
        _ => None,
    }
}

fn fx_disk_cache_path(name: &str) -> PathBuf {
    fx_assets_root().join("models").join(name)
}

fn fx_asset_available_locally(name: &str) -> bool {
    if fx_bundle::fx_bundled_asset_gz(name).is_some() {
        return true;
    }
    if let Some(dir) = fx_external_resources_dir() {
        if dir.join(format!("{}.gz", name)).is_file() {
            return true;
        }
    }
    let p = fx_disk_cache_path(name);
    fs::metadata(&p).map(|m| m.is_file() && m.len() >= 10_000).unwrap_or(false)
}

fn fx_download_direct_asset(name: &str, url: &str) -> Result<(), String> {
    let dir = fx_assets_root().join("models");
    let _ = fs::create_dir_all(&dir);
    let dst = dir.join(name);
    let tmp = dir.join(format!("{}.tmp", name));
    let _ = fs::remove_file(&tmp);
    let curl_bin = if cfg!(windows) { "curl.exe" } else { "curl" };
    let mut cmd = Command::new(curl_bin);
    cmd.args(["-fsSL", "--connect-timeout", "15", "--max-time", "120", "-o"]);
    cmd.arg(&tmp);
    cmd.arg(url);
    hide_console(&mut cmd);
    let ok = cmd.status().map(|s| s.success()).unwrap_or(false)
        && fs::metadata(&tmp).map(|m| m.is_file() && m.len() >= 10_000).unwrap_or(false);
    if !ok {
        let _ = fs::remove_file(&tmp);
        return Err(format!("Failed downloading {}", name));
    }
    fs::rename(&tmp, &dst)
        .or_else(|_| fs::copy(&tmp, &dst).map(|_| ()))
        .map_err(|e| format!("Failed saving {}: {}", name, e))?;
    let _ = fs::remove_file(&tmp);
    Ok(())
}

fn fx_required_assets_for_model(model: &str) -> (&'static str, &'static [&'static str]) {
    match model {
        "multiclass" => (
            "Accurate AI",
            &[
                "vision_bundle.cjs",
                "vision_wasm_internal.js",
                "vision_wasm_internal.wasm",
                "selfie_multiclass_256x256.tflite",
            ],
        ),
        _ => ("AI Model", &[]),
    }
}

pub fn fx_model_status_json() -> Json {
    let st = fx_dl_state().lock().unwrap_or_else(|e| e.into_inner()).clone();
    let mut out = Json::object();
    out.set("ok", true);
    out.set("bundled", fx_models_bundled());
    out.set("downloading", st.downloading);
    out.set("model", st.model.as_str());
    out.set("label", st.label.as_str());
    out.set("stage", st.stage.as_str());
    out.set("bytes_done", st.bytes_done as i64);
    out.set("bytes_total", st.bytes_total as i64);
    out.set("pct", st.pct as i64);
    out.set("error", st.error.as_str());
    let mut cached = Json::object();
    for m in ["multiclass"] {
        let (_, reqs) = fx_required_assets_for_model(m);
        cached.set(m, reqs.iter().all(|a| fx_asset_available_locally(a)));
    }
    out.set("cached", cached);
    out
}

pub fn fx_prepare_model(model: &str) -> Json {
    let (label, reqs) = fx_required_assets_for_model(model);
    let all_ready = reqs.iter().all(|a| fx_asset_available_locally(a));
    let mut out = Json::object();
    out.set("ok", true);
    out.set("bundled", fx_models_bundled());
    out.set("ready", all_ready);
    out.set("model", model);
    out.set("label", label);
    if all_ready || reqs.is_empty() {
        return out;
    }

    let mut st = fx_dl_state().lock().unwrap_or_else(|e| e.into_inner());
    if st.downloading && st.model == model {
        out.set("downloading", true);
        return out;
    }
    let total_bytes: u64 = reqs
        .iter()
        .filter(|a| !fx_asset_available_locally(a))
        .filter_map(|a| fx_asset_spec(a).map(|s| s.2))
        .sum();
    st.downloading = true;
    st.model = model.to_string();
    st.label = label.to_string();
    st.stage = format!("Downloading {} model...", label);
    st.bytes_done = 0;
    st.bytes_total = total_bytes.max(1);
    st.pct = 2;
    st.error.clear();
    drop(st);

    let model_owned = model.to_string();
    thread::spawn(move || {
        static DL_MUTEX: std::sync::OnceLock<Mutex<()>> = std::sync::OnceLock::new();
        let _dl_guard = DL_MUTEX.get_or_init(|| Mutex::new(())).lock().unwrap_or_else(|e| e.into_inner());
        let (lbl, list) = fx_required_assets_for_model(&model_owned);
        let mut done: u64 = 0;
        let total: u64 = list
            .iter()
            .filter(|a| !fx_asset_available_locally(a))
            .filter_map(|a| fx_asset_spec(a).map(|s| s.2))
            .sum::<u64>()
            .max(1);
        let mut err_msg = String::new();
        for &asset in list {
            if fx_asset_available_locally(asset) {
                continue;
            }
            let est = fx_asset_spec(asset).map(|s| s.2).unwrap_or(500_000);
            {
                let mut s = fx_dl_state().lock().unwrap_or_else(|e| e.into_inner());
                s.stage = format!("Downloading {} ({})...", lbl, asset);
                s.bytes_done = done;
                s.bytes_total = total;
                s.pct = (((done * 100) / total) as u32).clamp(2, 95);
            }
            let res = if let Some((_, url, _)) = fx_asset_spec(asset) {
                fx_download_direct_asset(asset, url)
            } else {
                Err(format!("Unknown asset {}", asset))
            };
            if let Err(e) = res {
                err_msg = e;
                break;
            }
            done = done.saturating_add(est);
        }
        let mut s = fx_dl_state().lock().unwrap_or_else(|e| e.into_inner());
        s.downloading = false;
        if err_msg.is_empty() {
            s.bytes_done = total;
            s.bytes_total = total;
            s.pct = 100;
            s.stage = format!("{} downloaded", lbl);
            s.error.clear();
        } else {
            s.error = err_msg;
            s.stage = "Download failed".to_string();
        }
    });

    out.set("downloading", true);
    out
}

pub fn fx_read_model_asset(name: &str) -> Result<(FxModelBytes, &'static str, bool), String> {
    let (mime, url, _) = fx_asset_spec(name).ok_or_else(|| format!("Unsupported FX model asset: {}", name))?;

    // 1. Embedded inside the binary (Linux & Windows release builds) — zero heap allocation!
    if let Some(gz) = fx_bundle::fx_bundled_asset_gz(name) {
        return Ok((FxModelBytes::Static(gz), mime, true));
    }

    // 2. Bundled inside macOS .app Contents/Resources/fx_models/ (or sidecar fx_models/)
    if let Some(res_dir) = fx_external_resources_dir() {
        let gz_p = res_dir.join(format!("{}.gz", name));
        if gz_p.is_file() {
            let data = fs::read(&gz_p).map_err(|e| format!("Failed reading bundled {}: {}", name, e))?;
            return Ok((FxModelBytes::Owned(data), mime, true));
        }
    }

    // 3. Fallback on-demand disk cache for unbundled local dev builds
    static CACHE_LOCK: std::sync::OnceLock<Mutex<()>> = std::sync::OnceLock::new();
    let _guard = CACHE_LOCK.get_or_init(|| Mutex::new(())).lock().unwrap_or_else(|e| e.into_inner());
    let cache_p = fx_disk_cache_path(name);
    if !fs::metadata(&cache_p).map(|m| m.is_file() && m.len() >= 10_000).unwrap_or(false) {
        if !url.is_empty() {
            fx_download_direct_asset(name, url)?;
        } else {
            return Err(format!("Asset {} unavailable", name));
        }
    }
    let data = fs::read(&cache_p).map_err(|e| format!("Failed reading cached {}: {}", name, e))?;
    Ok((FxModelBytes::Owned(data), mime, false))
}

fn fx_kind_dir(kind: &str) -> Option<&'static str> {
    match kind {
        "overlay" | "overlays" => Some("overlays"),
        "background" | "backgrounds" => Some("backgrounds"),
        _ => None,
    }
}

fn fx_mime_for_ext(ext: &str) -> Option<&'static str> {
    match ext {
        "png" => Some("image/png"),
        "jpg" | "jpeg" => Some("image/jpeg"),
        "webp" => Some("image/webp"),
        "svg" => Some("image/svg+xml"),
        "gif" => Some("image/gif"),
        _ => None,
    }
}

fn sanitize_fx_filename(raw: &str) -> Option<(String, &'static str)> {
    let base = raw.rsplit(|c| c == '/' || c == '\\').next().unwrap_or("").trim();
    if base.is_empty() || base.starts_with('.') {
        return None;
    }
    let (stem_raw, ext_raw) = base.rsplit_once('.')?;
    let ext = ext_raw.to_ascii_lowercase();
    let mime = fx_mime_for_ext(&ext)?;
    let mut stem: String = stem_raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else if c.is_whitespace() || c == '.' {
                '_'
            } else {
                '_'
            }
        })
        .collect();
    while stem.contains("__") {
        stem = stem.replace("__", "_");
    }
    let stem = stem.trim_matches('_').chars().take(64).collect::<String>();
    if stem.is_empty() {
        return None;
    }
    Some((format!("{}.{}", stem, ext), mime))
}

pub fn fx_list_assets() -> Json {
    let root = fx_assets_root();
    let mut out = Json::object();
    out.set("ok", true);
    out.set("vision_native", fx_vision_native());
    for (dir_name, key) in [("overlays", "overlays"), ("backgrounds", "backgrounds")] {
        let mut arr = Json::array();
        let dir = root.join(dir_name);
        if let Ok(rd) = fs::read_dir(&dir) {
            let mut entries: Vec<(String, u64)> = Vec::new();
            for ent in rd.flatten() {
                let name = ent.file_name().to_string_lossy().to_string();
                if let Some((clean, _)) = sanitize_fx_filename(&name) {
                    if clean == name {
                        let sz = ent.metadata().map(|m| m.len()).unwrap_or(0);
                        entries.push((name, sz));
                    }
                }
            }
            entries.sort_by(|a, b| a.0.to_ascii_lowercase().cmp(&b.0.to_ascii_lowercase()));
            for (name, sz) in entries {
                let mut item = Json::object();
                let url = format!("/api/fx/asset/{}/{}", dir_name, name);
                item.set("name", name.as_str());
                item.set("url", url.as_str());
                item.set("bytes", sz as i64);
                arr.push(item);
            }
        }
        out.set(key, arr);
    }
    out
}

pub fn fx_save_asset(kind: &str, raw_name: &str, data: &[u8]) -> Json {
    let mut out = Json::object();
    let dir_name = match fx_kind_dir(kind) {
        Some(d) => d,
        None => {
            out.set("ok", false);
            out.set("error", "Invalid asset kind (expected overlay or background)");
            return out;
        }
    };
    if data.is_empty() || data.len() > 15 * 1024 * 1024 {
        out.set("ok", false);
        out.set("error", "Image must be between 1 byte and 15 MB");
        return out;
    }
    let (clean, _) = match sanitize_fx_filename(raw_name) {
        Some(v) => v,
        None => {
            out.set("ok", false);
            out.set("error", "Unsupported file type (use PNG, JPG, WebP, SVG, or GIF)");
            return out;
        }
    };
    let dir = fx_assets_root().join(dir_name);
    if let Err(e) = fs::create_dir_all(&dir) {
        out.set("ok", false);
        out.set("error", format!("Failed to create asset folder: {}", e));
        return out;
    }
    let dst = dir.join(&clean);
    if let Err(e) = fs::write(&dst, data) {
        out.set("ok", false);
        out.set("error", format!("Failed to save image: {}", e));
        return out;
    }
    let url = format!("/api/fx/asset/{}/{}", dir_name, clean);
    out.set("ok", true);
    out.set("kind", dir_name);
    out.set("name", clean.as_str());
    out.set("url", url.as_str());
    out.set("bytes", data.len() as i64);
    out
}

pub fn fx_read_asset(kind: &str, raw_name: &str) -> Option<(Vec<u8>, &'static str)> {
    let dir_name = fx_kind_dir(kind)?;
    let (clean, mime) = sanitize_fx_filename(raw_name)?;
    if clean != raw_name {
        return None;
    }
    let p = fx_assets_root().join(dir_name).join(&clean);
    let data = fs::read(&p).ok()?;
    Some((data, mime))
}

pub fn fx_delete_asset(kind: &str, raw_name: &str) -> Json {
    let mut out = Json::object();
    let dir_name = match fx_kind_dir(kind) {
        Some(d) => d,
        None => {
            out.set("ok", false);
            out.set("error", "Invalid asset kind");
            return out;
        }
    };
    let (clean, _) = match sanitize_fx_filename(raw_name) {
        Some(v) if v.0 == raw_name => v,
        _ => {
            out.set("ok", false);
            out.set("error", "Invalid filename");
            return out;
        }
    };
    let p = fx_assets_root().join(dir_name).join(&clean);
    let _ = fs::remove_file(&p);
    out.set("ok", true);
    out
}

#[cfg(target_os = "macos")]
static MACOS_FXCAM_SINK: std::sync::OnceLock<Mutex<Option<Arc<(Mutex<FrameState>, Condvar)>>>> =
    std::sync::OnceLock::new();

#[cfg(target_os = "macos")]
extern "C" fn macos_fx_cam_frame_cb(ptr: *const u8, len: std::ffi::c_int) {
    if ptr.is_null() || len <= 2 {
        return;
    }
    let slice = unsafe { std::slice::from_raw_parts(ptr, len as usize) };
    if slice[0] != 0xFF || slice[1] != 0xD8 {
        return;
    }
    if let Some(lock) = MACOS_FXCAM_SINK.get() {
        if let Ok(guard) = lock.lock() {
            if let Some(ref sink) = *guard {
                let (mu, cv) = &**sink;
                if let Ok(mut fs) = mu.lock() {
                    fs.latest_jpeg = Some(Arc::new(slice.to_vec()));
                    fs.frame_seq = fs.frame_seq.wrapping_add(1).max(1);
                    cv.notify_all();
                }
            }
        }
    }
}

#[cfg(target_os = "macos")]
static MACOS_SCREEN_SINK: std::sync::OnceLock<Mutex<Option<Arc<Mutex<Option<Arc<Vec<u8>>>>>>>> =
    std::sync::OnceLock::new();

#[cfg(target_os = "macos")]
extern "C" fn macos_screen_frame_cb(ptr: *const u8, len: std::ffi::c_int) {
    if ptr.is_null() || len <= 2 {
        return;
    }
    let slice = unsafe { std::slice::from_raw_parts(ptr, len as usize) };
    if slice[0] != 0xFF || slice[1] != 0xD8 {
        return;
    }
    if let Some(lock) = MACOS_SCREEN_SINK.get() {
        if let Ok(guard) = lock.lock() {
            if let Some(ref sink) = *guard {
                if let Ok(mut g) = sink.lock() {
                    *g = Some(Arc::new(slice.to_vec()));
                }
            }
        }
    }
}

pub enum BrowseResult {
    Selected { path: String, backend: &'static str },
    Cancelled { backend: &'static str },
    Unavailable { reason: String },
}

pub fn browse_folder(initial: &str, title: &str) -> BrowseResult {
    let init = initial.trim();
    let clean_title: String = title
        .chars()
        .filter(|c| !c.is_control() && *c != '"' && *c != '\\' && *c != '\'')
        .take(80)
        .collect();
    let prompt = if clean_title.trim().is_empty() {
        "Select Folder"
    } else {
        clean_title.trim()
    };
    #[cfg(target_os = "macos")]
    {
        if let (Ok(c_init), Ok(c_title)) = (std::ffi::CString::new(init), std::ffi::CString::new(prompt)) {
            let mut buf = vec![0u8; 4096];
            let rc = unsafe {
                dvbt_macos_browse_folder(
                    c_init.as_ptr(),
                    c_title.as_ptr(),
                    buf.as_mut_ptr() as *mut std::ffi::c_char,
                    buf.len() as std::ffi::c_int,
                )
            };
            if rc == 1 {
                let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
                let s = String::from_utf8_lossy(&buf[..end]).trim().to_string();
                if !s.is_empty() {
                    return BrowseResult::Selected { path: s, backend: "nsopenpanel" };
                }
                return BrowseResult::Cancelled { backend: "nsopenpanel" };
            } else if rc == 0 {
                // User cancelled native NSOpenPanel
                return BrowseResult::Cancelled { backend: "nsopenpanel" };
            }
        }
        // Fallback for CLI / --no-browser mode
        let script = if !init.is_empty() && Path::new(init).is_dir() {
            format!(
                "POSIX path of (choose folder with prompt \"{}\" default location (POSIX file \"{}\"))",
                prompt,
                init.replace('\\', "\\\\").replace('"', "\\\"")
            )
        } else {
            format!("POSIX path of (choose folder with prompt \"{}\")", prompt)
        };
        if let Ok(out) = Command::new("osascript").args(["-e", &script]).output() {
            if out.status.success() {
                let s = String::from_utf8_lossy(&out.stdout).trim().trim_end_matches('/').to_string();
                if !s.is_empty() {
                    return BrowseResult::Selected { path: s, backend: "osascript" };
                }
            }
            return BrowseResult::Cancelled { backend: "osascript" };
        }
        return BrowseResult::Unavailable {
            reason: "macOS folder picker unavailable".to_string(),
        };
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        let mut errs: Vec<String> = Vec::new();
        let is_fatal_stderr = |err: &str| -> bool {
            let l = err.to_ascii_lowercase();
            l.contains("cannot open display")
                || l.contains("could not connect to display")
                || l.contains("no such file")
                || l.contains("error while loading shared")
                || l.contains("unknown option")
                || l.contains("segmentation fault")
                || l.contains("core dumped")
                || l.contains("failed to open display")
        };

        // 1. zenity (GTK3/GTK4 — standard on Mint/Ubuntu/GNOME)
        if which_exe("zenity").is_some() {
            let mut cmd = Command::new("zenity");
            cmd.args(["--file-selection", "--directory", &format!("--title={}", prompt)]);
            if !init.is_empty() && Path::new(init).is_dir() {
                let mut f = init.to_string();
                if !f.ends_with('/') { f.push('/'); }
                cmd.arg(format!("--filename={}", f));
            }
            match cmd.output() {
                Ok(out) => {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                    let code = out.status.code().unwrap_or(-1);
                    if out.status.success() && !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "zenity" };
                    }
                    if (code == 1 || code == 5) && !is_fatal_stderr(&e) {
                        return BrowseResult::Cancelled { backend: "zenity" };
                    }
                    errs.push(format!("zenity(rc={}): {}", code, e.lines().next().unwrap_or("")));
                }
                Err(e) => errs.push(format!("zenity: {}", e)),
            }
        }

        // 2. yad (GTK3 — common on Arch/CachyOS/XFCE/Cinnamon)
        if which_exe("yad").is_some() {
            let mut cmd = Command::new("yad");
            cmd.args(["--file", "--directory", "--center", "--on-top", &format!("--title={}", prompt)]);
            if !init.is_empty() && Path::new(init).is_dir() {
                let mut f = init.to_string();
                if !f.ends_with('/') { f.push('/'); }
                cmd.arg(format!("--filename={}", f));
            }
            match cmd.output() {
                Ok(out) => {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                    let code = out.status.code().unwrap_or(-1);
                    if out.status.success() && !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "yad" };
                    }
                    if (code == 1 || code == 252) && !is_fatal_stderr(&e) {
                        return BrowseResult::Cancelled { backend: "yad" };
                    }
                    errs.push(format!("yad(rc={}): {}", code, e.lines().next().unwrap_or("")));
                }
                Err(e) => errs.push(format!("yad: {}", e)),
            }
        }

        // 3. kdialog (KDE Plasma / Qt)
        if which_exe("kdialog").is_some() {
            let start = if !init.is_empty() && Path::new(init).is_dir() {
                fs::canonicalize(init).map(|p| p.to_string_lossy().to_string()).unwrap_or_else(|_| ".".to_string())
            } else {
                env::var("HOME").unwrap_or_else(|_| ".".to_string())
            };
            match Command::new("kdialog")
                .args(["--title", prompt, "--getexistingdirectory", &start])
                .output()
            {
                Ok(out) => {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                    let code = out.status.code().unwrap_or(-1);
                    if out.status.success() && !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "kdialog" };
                    }
                    if code == 1 && !is_fatal_stderr(&e) {
                        return BrowseResult::Cancelled { backend: "kdialog" };
                    }
                    errs.push(format!("kdialog(rc={}): {}", code, e.lines().next().unwrap_or("")));
                }
                Err(e) => errs.push(format!("kdialog: {}", e)),
            }
        }

        // 4. qarma (Qt zenity clone on Arch/CachyOS)
        if which_exe("qarma").is_some() {
            let mut cmd = Command::new("qarma");
            cmd.args(["--file-selection", "--directory", &format!("--title={}", prompt)]);
            if !init.is_empty() && Path::new(init).is_dir() {
                cmd.arg(format!("--filename={}", init));
            }
            match cmd.output() {
                Ok(out) => {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                    let code = out.status.code().unwrap_or(-1);
                    if out.status.success() && !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "qarma" };
                    }
                    if code == 1 && !is_fatal_stderr(&e) {
                        return BrowseResult::Cancelled { backend: "qarma" };
                    }
                    errs.push(format!("qarma(rc={}): {}", code, e.lines().next().unwrap_or("")));
                }
                Err(e) => errs.push(format!("qarma: {}", e)),
            }
        }

        // 5. Python3 + PyGObject GTK3 (always present on Cinnamon/Mint/GNOME/XFCE even without zenity!)
        if which_exe("python3").is_some() {
            let py_gtk = r#"import os, sys
try:
    import gi
    gi.require_version('Gtk', '3.0')
    from gi.repository import Gtk
except Exception as e:
    sys.stderr.write(str(e) + '\n')
    sys.exit(2)
title = os.environ.get('DVBT_BROWSE_TITLE') or 'Select Folder'
init = os.environ.get('DVBT_INIT_DIR') or ''
dlg = Gtk.FileChooserDialog(title=title, action=Gtk.FileChooserAction.SELECT_FOLDER)
dlg.add_buttons(Gtk.STOCK_CANCEL, Gtk.ResponseType.CANCEL, Gtk.STOCK_OPEN, Gtk.ResponseType.OK)
dlg.set_keep_above(True)
dlg.set_position(Gtk.WindowPosition.CENTER)
if init and os.path.isdir(init):
    dlg.set_current_folder(init)
dlg.present()
resp = dlg.run()
path = dlg.get_filename() if resp == Gtk.ResponseType.OK else ''
dlg.destroy()
while Gtk.events_pending():
    Gtk.main_iteration_do(False)
if resp == Gtk.ResponseType.OK and path:
    print(path)
    sys.exit(0)
sys.exit(1)
"#;
            let mut cmd = Command::new("python3");
            cmd.args(["-c", py_gtk]).env("DVBT_BROWSE_TITLE", prompt);
            if !init.is_empty() { cmd.env("DVBT_INIT_DIR", init); }
            match cmd.output() {
                Ok(out) => {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    let code = out.status.code().unwrap_or(-1);
                    if code == 0 && !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "python3-gtk3" };
                    }
                    if code == 1 {
                        return BrowseResult::Cancelled { backend: "python3-gtk3" };
                    }
                    let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                    errs.push(format!("python3-gtk3(rc={}): {}", code, e.lines().next().unwrap_or("")));
                }
                Err(e) => errs.push(format!("python3-gtk3: {}", e)),
            }

            // 6. Python3 + Tkinter final GUI fallback
            let py_tk = r#"import os, sys
try:
    import tkinter as tk
    from tkinter import filedialog
except Exception as e:
    sys.stderr.write(str(e) + '\n')
    sys.exit(2)
root = tk.Tk()
root.withdraw()
try:
    root.attributes('-topmost', True)
except Exception:
    pass
title = os.environ.get('DVBT_BROWSE_TITLE') or 'Select Folder'
init = os.environ.get('DVBT_INIT_DIR') or ''
kw = {'title': title, 'mustexist': True}
if init and os.path.isdir(init):
    kw['initialdir'] = init
p = filedialog.askdirectory(**kw)
root.destroy()
if p:
    print(p)
    sys.exit(0)
sys.exit(1)
"#;
            let mut cmd = Command::new("python3");
            cmd.args(["-c", py_tk]).env("DVBT_BROWSE_TITLE", prompt);
            if !init.is_empty() { cmd.env("DVBT_INIT_DIR", init); }
            match cmd.output() {
                Ok(out) => {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    let code = out.status.code().unwrap_or(-1);
                    if code == 0 && !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "python3-tk" };
                    }
                    if code == 1 {
                        return BrowseResult::Cancelled { backend: "python3-tk" };
                    }
                    let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                    errs.push(format!("python3-tk(rc={}): {}", code, e.lines().next().unwrap_or("")));
                }
                Err(e) => errs.push(format!("python3-tk: {}", e)),
            }
        }

        let detail = if errs.is_empty() {
            "No folder picker found (install zenity, yad, kdialog, or python-gobject)".to_string()
        } else {
            format!("Folder picker unavailable ({})", errs.join("; "))
        };
        BrowseResult::Unavailable { reason: detail }
    }
    #[cfg(windows)]
    {
        // Use a hidden TopMost owner Form + SetForegroundWindow so the folder dialog
        // ALWAYS opens in front of Chrome/Edge instead of hiding behind the app window.
        let script = r#"Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public static class DvbtFgWin {
    [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr hWnd);
    [DllImport("user32.dll")] public static extern bool BringWindowToTop(IntPtr hWnd);
}
"@
$owner = New-Object System.Windows.Forms.Form
$owner.FormBorderStyle = [System.Windows.Forms.FormBorderStyle]::None
$owner.Size = New-Object System.Drawing.Size(1, 1)
$owner.StartPosition = [System.Windows.Forms.FormStartPosition]::CenterScreen
$owner.ShowInTaskbar = $false
$owner.TopMost = $true
$owner.Opacity = 0.0
$owner.Show()
[DvbtFgWin]::BringWindowToTop($owner.Handle) | Out-Null
[DvbtFgWin]::SetForegroundWindow($owner.Handle) | Out-Null
$owner.Activate()
$d = New-Object System.Windows.Forms.FolderBrowserDialog
$d.Description = if ($env:DVBT_BROWSE_TITLE) { $env:DVBT_BROWSE_TITLE } else { 'Select Folder' }
$d.UseDescriptionForTitle = $true
$d.ShowNewFolderButton = $true
if ($env:DVBT_INIT_DIR -and (Test-Path -LiteralPath $env:DVBT_INIT_DIR)) { $d.SelectedPath = $env:DVBT_INIT_DIR }
$res = $d.ShowDialog($owner)
$owner.Close()
$owner.Dispose()
if ($res -eq [System.Windows.Forms.DialogResult]::OK) { Write-Output $d.SelectedPath }"#;
        let mut cmd = Command::new("powershell");
        hide_console(&mut cmd);
        cmd.args(["-NoProfile", "-NonInteractive", "-STA", "-Command", script]);
        cmd.env("DVBT_BROWSE_TITLE", prompt);
        if !init.is_empty() {
            cmd.env("DVBT_INIT_DIR", init);
        }
        match cmd.output() {
            Ok(out) => {
                if out.status.success() {
                    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    if !s.is_empty() {
                        return BrowseResult::Selected { path: s, backend: "winforms-topmost" };
                    }
                    return BrowseResult::Cancelled { backend: "winforms-topmost" };
                }
                let e = String::from_utf8_lossy(&out.stderr).trim().to_string();
                BrowseResult::Unavailable {
                    reason: format!("Windows folder picker failed: {}", e.lines().next().unwrap_or("unknown")),
                }
            }
            Err(e) => BrowseResult::Unavailable {
                reason: format!("Could not launch Windows folder picker: {}", e),
            },
        }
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
    let mut consec_fail: usize = 0;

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
            consec_fail = 0;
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
        let mut produced = false;
        if !item.is_video {
            if let Some(frame) = decode_image_yuv420(&item.path, w as i32, h as i32, &stop) {
                produced = true;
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
                        produced = true;
                    }
                }
                let _ = ch.kill();
                let _ = ch.wait();
            }
        }

        if produced {
            consec_fail = 0;
        } else {
            // Prevent a 100% CPU ffmpeg fork-bomb if files are unreadable/unsupported (e.g. HEIC without libheif)
            consec_fail += 1;
            let hold_frames = if consec_fail >= total { 30 } else { 5 };
            for _ in 0..hold_frames {
                if stop.load(Ordering::Relaxed) { return; }
                if !pace_and_write(&mut stdin, &black, &mut t0, &mut f_idx) {
                    return;
                }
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

static G_TC_SEQ: AtomicU64 = AtomicU64::new(0);

fn decode_testcard_bytes_yuv420(tmp_dir: &Path, bytes: &[u8], w: i32, h: i32, stop: &AtomicBool) -> Option<Vec<u8>> {
    let seq = G_TC_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_path = tmp_dir.join(format!("tc_{}.img", seq));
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
    tmp_dir: PathBuf,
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
            if let Some(decoded) = decode_testcard_bytes_yuv420(&tmp_dir, &bytes, wu as i32, hu as i32, &stop) {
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
        let mut had_stdin = false;
        if let Ok(mut guard) = self.stdin.lock() {
            if let Some(mut s) = guard.take() {
                had_stdin = true;
                let _ = s.write_all(b"q\n");
                let _ = s.flush();
            }
        }
        // In pipe modes (stdin handed to feeder), anullsrc or PiP inputs ignore pipe:0 EOF;
        // cap graceful wait to 250 ms before escalating to SIGTERM/kill instead of hanging 1.5 s.
        let eff_wait = if had_stdin { wait_ms } else { wait_ms.min(250) };
        let deadline = Instant::now() + Duration::from_millis(eff_wait);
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
            thread::sleep(Duration::from_millis(20));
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
                thread::sleep(Duration::from_millis(20));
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
        // Poll try_wait() with short locks so stop_graceful() on Windows can never deadlock on self.child
        loop {
            match self.child.lock() {
                Ok(mut ch) => match ch.try_wait() {
                    Ok(Some(st)) => {
                        self.exited.store(true, Ordering::Relaxed);
                        return st.code().unwrap_or(1);
                    }
                    Ok(None) => {}
                    Err(_) => {
                        self.exited.store(true, Ordering::Relaxed);
                        return 1;
                    }
                },
                Err(_) => return 1,
            }
            thread::sleep(Duration::from_millis(20));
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
    pub stats_line: String,
    pub cmd_str: String,
    pub stderr_log: VecDeque<String>,
    pub last_stats_log: Option<Instant>,
    pub stream_used_nvenc: bool,
    pub stream_fallback_tried: bool,
    pub stream_audio_retry: u8,
    pub stream_force_silent_audio: bool,
    pub stream_got_frames: i32,
    pub active_encoder: String,
    pub ping_until: Option<Instant>,
    pub ping_sent_instant: Option<Instant>,
    pub ping_detected_for_sent: bool,
    pub last_ping_sent_ms: i64,
    pub ping_history: VecDeque<Json>,
    pub optical_watch_req: bool,
    pub optical_active: bool,
    pub optical_chain_ms: Option<i64>,
    pub optical_updated_ms: i64,
    pub optical_frames: u64,
    pub optical_ping_seq: u64,
    pub optical_ping_chain_ms: Option<i64>,
    pub optical_ping_max_green: i32,
    pub optical_last_err: String,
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
    lifecycle_mtx: Mutex<()>,
    lifecycle_gen: AtomicU64,
    log_state: Mutex<LogState>,
    frame: (Mutex<FrameState>, Condvar),
    fx_cam_frame: Arc<(Mutex<FrameState>, Condvar)>,
    overlay_wake: (Mutex<u64>, Condvar),
    hb_wake: (Mutex<u64>, Condvar),
    opt_wake: (Mutex<u64>, Condvar),
    opt_child: Mutex<Option<Child>>,
    pub boot_id: String,
    runtime_tmp_dir: PathBuf,
    clock_file: String,
    bar_file: String,
    bar_font_file: String,
    ping_file: String,
    pub ffmpeg_ok: bool,
    input_tqs_ok: bool,
    pub nvenc_ok: bool,
    hevc_nvenc_ok: bool,
    vt_ok: bool,
    hevc_vt_ok: bool,
    gpu_name: String,
    nvenc_probe_err: String,
    nvenc_extra: Vec<String>,
    stop_bg: AtomicBool,
    #[allow(dead_code)]
    photos_seq: AtomicU64,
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
        let (devices, input_tqs_ok, (gpu_name, nvenc_ok, hevc_nvenc_ok, vt_ok, hevc_vt_ok, nvenc_extra, nvenc_probe_err)) =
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
                    #[allow(unused_mut)]
                    let mut ok = false;
                    #[allow(unused_mut)]
                    let mut hevc_nv = false;
                    #[allow(unused_mut)]
                    let mut vt = false;
                    #[allow(unused_mut)]
                    let mut hevc_vt = false;
                    #[allow(unused_mut)]
                    let mut extra_ok = Vec::new();
                    let mut probe_err = String::new();
                    #[cfg(target_os = "macos")]
                    {
                        if ffmpeg_ok {
                            let (rc, _, err_out) = run_cmd_capture(
                                &[
                                    "ffmpeg", "-hide_banner", "-loglevel", "error",
                                    "-f", "lavfi", "-i", "color=c=black:s=256x144:r=30:d=0.1",
                                    "-c:v", "h264_videotoolbox", "-f", "null", "-",
                                ],
                                6000,
                            );
                            if rc == 0 {
                                vt = true;
                                gpu = "Apple VideoToolbox".to_string();
                                let (rc2, _, _) = run_cmd_capture(
                                    &[
                                        "ffmpeg", "-hide_banner", "-loglevel", "error",
                                        "-f", "lavfi", "-i", "color=c=black:s=256x144:r=30:d=0.1",
                                        "-c:v", "hevc_videotoolbox", "-f", "null", "-",
                                    ],
                                    6000,
                                );
                                hevc_vt = rc2 == 0;
                            } else {
                                probe_err = err_out.trim().to_string();
                            }
                        }
                    }
                    #[cfg(not(target_os = "macos"))]
                    {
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
                        if ffmpeg_ok {
                            // Probe h264_nvenc across strict ULL -> LL -> legacy preset flags
                            // so Pascal (GTX 10xx) and varying NVIDIA driver / FFmpeg combos succeed reliably.
                            let h264_cands: [&[&str]; 5] = [
                                &["-preset", "p1", "-tune", "ull", "-rc", "cbr", "-cbr", "true", "-strict_gop", "1", "-zerolatency", "1", "-delay", "0"],
                                &["-preset", "p1", "-tune", "ull", "-rc", "cbr", "-cbr", "true", "-zerolatency", "1", "-delay", "0"],
                                &["-preset", "p1", "-tune", "ll", "-rc", "cbr", "-zerolatency", "1"],
                                &["-preset", "p1", "-rc", "cbr", "-zerolatency", "1"],
                                &["-preset", "fast", "-rc", "cbr"],
                            ];
                            for extra in h264_cands {
                                let mut cmd: Vec<&str> = vec![
                                    "ffmpeg", "-hide_banner", "-loglevel", "error",
                                    "-f", "lavfi", "-i", "color=c=black:s=640x360:r=30:d=0.1",
                                    "-c:v", "h264_nvenc", "-profile:v", "baseline", "-level:v", "4.0",
                                ];
                                cmd.extend_from_slice(extra);
                                cmd.extend_from_slice(&[
                                    "-bf", "0", "-no-scenecut", "1", "-aud", "1",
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
                            // Probe hevc_nvenc independently (even if h264_nvenc baseline profile failed)
                            let hevc_cands: [&[&str]; 3] = [
                                &["-preset", "p1", "-tune", "ll", "-rc", "cbr", "-zerolatency", "1"],
                                &["-preset", "p1", "-rc", "cbr"],
                                &["-preset", "fast", "-rc", "cbr"],
                            ];
                            for hextra in hevc_cands {
                                let mut cmd2: Vec<&str> = vec![
                                    "ffmpeg", "-hide_banner", "-loglevel", "error",
                                    "-f", "lavfi", "-i", "color=c=black:s=256x144:r=30:d=0.1",
                                    "-c:v", "hevc_nvenc", "-profile:v", "main",
                                ];
                                cmd2.extend_from_slice(hextra);
                                cmd2.extend_from_slice(&["-forced-idr", "1", "-f", "null", "-"]);
                                let (rc2, _, err2) = run_cmd_capture(&cmd2, 6000);
                                if rc2 == 0 {
                                    hevc_nv = true;
                                    if !ok && extra_ok.is_empty() {
                                        extra_ok = hextra.iter().map(|x| x.to_string()).collect();
                                    }
                                    break;
                                } else if probe_err.is_empty() {
                                    probe_err = err2.trim().to_string();
                                }
                            }
                        }
                    }
                    (gpu, ok, hevc_nv, vt, hevc_vt, extra_ok, probe_err)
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
            stats_line: String::new(),
            cmd_str: String::new(),
            stderr_log: VecDeque::new(),
            last_stats_log: None,
            stream_used_nvenc: false,
            stream_fallback_tried: false,
            stream_audio_retry: 0,
            stream_force_silent_audio: false,
            stream_got_frames: 0,
            active_encoder: String::new(),
            ping_until: None,
            ping_sent_instant: None,
            ping_detected_for_sent: false,
            last_ping_sent_ms: 0,
            ping_history: VecDeque::new(),
            optical_watch_req: cfg!(target_os = "macos"),
            optical_active: false,
            optical_chain_ms: None,
            optical_updated_ms: 0,
            optical_frames: 0,
            optical_ping_seq: 0,
            optical_ping_chain_ms: None,
            optical_ping_max_green: 0,
            optical_last_err: String::new(),
            auto_login_failed_key: String::new(),
        };
        reconcile_devices(&mut st);

        let eng = Arc::new(Self {
            state: Mutex::new(st),
            lifecycle_mtx: Mutex::new(()),
            lifecycle_gen: AtomicU64::new(0),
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
            fx_cam_frame: Arc::new((
                Mutex::new(FrameState {
                    latest_jpeg: None,
                    frame_seq: 0,
                }),
                Condvar::new(),
            )),
            overlay_wake: (Mutex::new(0), Condvar::new()),
            hb_wake: (Mutex::new(0), Condvar::new()),
            opt_wake: (Mutex::new(0), Condvar::new()),
            opt_child: Mutex::new(None),
            boot_id,
            runtime_tmp_dir,
            clock_file,
            bar_file,
            bar_font_file,
            ping_file,
            ffmpeg_ok,
            input_tqs_ok,
            nvenc_ok,
            hevc_nvenc_ok,
            vt_ok,
            hevc_vt_ok,
            gpu_name,
            nvenc_probe_err,
            nvenc_extra,
            stop_bg: AtomicBool::new(false),
            photos_seq: AtomicU64::new(0),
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
        let bg_opt = Arc::clone(&eng);
        thread::spawn(move || bg_opt.rx_optical_watch_loop());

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

    pub fn lifecycle_gen(&self) -> u64 {
        self.lifecycle_gen.load(Ordering::Acquire)
    }

    pub fn notify_overlay(&self) {
        let mut g = self.overlay_wake.0.lock().unwrap();
        *g = g.wrapping_add(1);
        self.overlay_wake.1.notify_all();
    }

    pub fn notify_heartbeat(&self) {
        let mut g = self.hb_wake.0.lock().unwrap();
        *g = g.wrapping_add(1);
        self.hb_wake.1.notify_all();
    }

    pub fn notify_optical(&self) {
        let mut g = self.opt_wake.0.lock().unwrap();
        *g = g.wrapping_add(1);
        self.opt_wake.1.notify_all();
    }

    fn kill_optical_child(&self) {
        if let Ok(mut oc) = self.opt_child.lock() {
            if let Some(ref mut ch) = *oc {
                let _ = ch.kill();
            }
        }
    }

    pub fn set_optical_watch(&self, enable: bool) {
        {
            let mut s = self.state.lock().unwrap();
            s.optical_watch_req = enable || cfg!(target_os = "macos");
        }
        if !enable && !cfg!(target_os = "macos") {
            self.kill_optical_child();
        }
        self.notify_optical();
    }

    pub fn shutdown_bg(&self) {
        self.stop_bg.store(true, Ordering::Relaxed);
        self.stop_native_screen();
        self.stop_native_fx_cam();
        self.kill_optical_child();
        self.notify_overlay();
        self.notify_heartbeat();
        self.notify_optical();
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
            let gen_before = *self.overlay_wake.0.lock().unwrap();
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
                if *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                    drop(self.overlay_wake.1.wait_timeout(g, Duration::from_millis(30)));
                }
            } else {
                if prev_ping {
                    atomic_write(&self.ping_file, "", 0);
                    prev_ping = false;
                }
                // True event-driven sleep: 0 wakeups/sec when idle or overlay disabled (generation-guarded against lost wakeups)
                let mut g = self.overlay_wake.0.lock().unwrap();
                while *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                    g = self.overlay_wake.1.wait(g).unwrap();
                }
            }
        }
    }

    fn rx_optical_watch_loop(&self) {
        const W: usize = 480;
        const H: usize = 160;
        const FRAME_BYTES: usize = W * H * 3;
        while !self.stop_bg.load(Ordering::Relaxed) {
            let gen_before = *self.opt_wake.0.lock().unwrap();
            let target = {
                let s = self.state.lock().unwrap();
                if self.ffmpeg_ok
                    && s.mode == "streaming"
                    && s.cfg.latency_overlay
                    && s.optical_watch_req
                    && !s.cfg.sdr_ip.is_empty()
                    && is_safe_host(&s.cfg.sdr_ip)
                {
                    Some((s.cfg.sdr_ip.clone(), s.cfg.sdr_token.clone()))
                } else {
                    None
                }
            };
            let (sdr_ip, sdr_tok) = match target {
                Some(t) => t,
                None => {
                    {
                        let mut s = self.state.lock().unwrap();
                        s.optical_active = false;
                    }
                    let mut g = self.opt_wake.0.lock().unwrap();
                    while *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                        g = self.opt_wake.1.wait(g).unwrap();
                    }
                    continue;
                }
            };

            let url = format!("http://{}:8088/stream.ts", sdr_ip);
            let exe = resolve_cmd_exe("ffmpeg");
            let mut cmd = Command::new(&exe);
            hide_console(&mut cmd);
            cmd.args([
                "-hide_banner", "-loglevel", "error",
                "-fflags", "+nobuffer+discardcorrupt",
                "-flags", "low_delay",
                "-probesize", "350000", "-analyzeduration", "900000",
                "-rw_timeout", "5000000",
            ]);
            if !sdr_tok.is_empty() {
                cmd.args(["-headers", &format!("Authorization: Bearer {}\r\n", sdr_tok)]);
            }
            cmd.args([
                "-i", &url,
                "-vf", "crop=iw*0.80:ih*0.36:iw*0.20:ih*0.02,scale=480:160:flags=fast_bilinear,format=rgb24",
                "-f", "rawvideo", "-pix_fmt", "rgb24", "pipe:1",
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null());

            let mut ch = match cmd.spawn() {
                Ok(c) => c,
                Err(_) => {
                    if let Ok(mut s) = self.state.lock() {
                        s.optical_active = false;
                        s.optical_last_err = "spawn_failed".to_string();
                    }
                    let g = self.opt_wake.0.lock().unwrap();
                    if *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                        drop(self.opt_wake.1.wait_timeout(g, Duration::from_millis(1200)));
                    }
                    continue;
                }
            };
            let mut out_pipe = match ch.stdout.take() {
                Some(p) => p,
                None => {
                    let _ = ch.kill();
                    let _ = ch.wait();
                    continue;
                }
            };
            {
                let mut oc = self.opt_child.lock().unwrap();
                *oc = Some(ch);
            }
            {
                let mut s = self.state.lock().unwrap();
                s.optical_active = true;
                s.optical_last_err.clear();
            }

            let mut frame = vec![0u8; FRAME_BYTES];
            let mut med_win: VecDeque<i64> = VecDeque::with_capacity(5);
            let mut last_bar_scan = Instant::now() - Duration::from_secs(1);

            loop {
                if self.stop_bg.load(Ordering::Relaxed) {
                    break;
                }
                let still_want = {
                    let s = self.state.lock().unwrap();
                    s.mode == "streaming" && s.cfg.latency_overlay && s.optical_watch_req && s.cfg.sdr_ip == sdr_ip
                };
                if !still_want {
                    break;
                }
                let mut got = 0usize;
                let mut eof = false;
                while got < FRAME_BYTES {
                    match out_pipe.read(&mut frame[got..]) {
                        Ok(0) | Err(_) => {
                            eof = true;
                            break;
                        }
                        Ok(n) => got += n,
                    }
                }
                if eof || got < FRAME_BYTES {
                    break;
                }

                let now_inst = Instant::now();
                let do_bar = now_inst.duration_since(last_bar_scan) >= Duration::from_millis(240);
                let bar_ms = if do_bar {
                    last_bar_scan = now_inst;
                    decode_optical_bar_rgb24(&frame, W, H)
                } else {
                    None
                };

                let (want_ping, ping_elapsed_ms) = {
                    let s = self.state.lock().unwrap();
                    if let Some(sent_at) = s.ping_sent_instant {
                        let el = sent_at.elapsed().as_millis() as i64;
                        (!s.ping_detected_for_sent && el <= 15000, el)
                    } else {
                        (false, 0)
                    }
                };
                let green_hits = if want_ping {
                    count_green_ping_rgb24(&frame, W, H)
                } else {
                    0
                };

                let mut ping_log: Option<(i64, i32)> = None;
                {
                    let mut s = self.state.lock().unwrap();
                    s.optical_frames = s.optical_frames.wrapping_add(1);
                    if let Some(dms) = bar_ms {
                        med_win.push_back(dms);
                        while med_win.len() > 5 {
                            med_win.pop_front();
                        }
                        let mut sorted: Vec<i64> = med_win.iter().copied().collect();
                        sorted.sort_unstable();
                        s.optical_chain_ms = Some(sorted[sorted.len() / 2]);
                        s.optical_updated_ms = unix_ms();
                    }
                    if want_ping {
                        if green_hits > s.optical_ping_max_green {
                            s.optical_ping_max_green = green_hits;
                        }
                        if green_hits >= 120 && ping_elapsed_ms >= 200 {
                            s.ping_detected_for_sent = true;
                            s.optical_ping_chain_ms = Some(ping_elapsed_ms);
                            s.optical_ping_seq = s.optical_ping_seq.wrapping_add(1);
                            ping_log = Some((ping_elapsed_ms, green_hits));
                        }
                    }
                }
                if let Some((ems, hits)) = ping_log {
                    self.log_event("PING", &format!("server_rx detected green PING chain={}ms hits={}", ems, hits));
                }
            }

            {
                let mut oc = self.opt_child.lock().unwrap();
                if let Some(mut c) = oc.take() {
                    let _ = c.kill();
                    let _ = c.wait();
                }
            }
            {
                let mut s = self.state.lock().unwrap();
                s.optical_active = false;
            }
            // Brief backoff before reconnecting when RX isn't locked yet
            let g = self.opt_wake.0.lock().unwrap();
            if *g == gen_before && !self.stop_bg.load(Ordering::Relaxed) {
                drop(self.opt_wake.1.wait_timeout(g, Duration::from_millis(900)));
            }
        }
    }

    pub fn trigger_ping_opts(&self, enable_server_watch: bool) -> i64 {
        let ms = unix_ms();
        {
            let mut s = self.state.lock().unwrap();
            s.last_ping_sent_ms = ms;
            s.ping_until = Some(Instant::now() + Duration::from_millis(550));
            s.ping_sent_instant = Some(Instant::now());
            s.ping_detected_for_sent = false;
            s.optical_ping_max_green = 0;
            if enable_server_watch {
                s.optical_watch_req = true;
            }
        }
        atomic_write(&self.ping_file, "PING", 4);
        self.notify_overlay();
        self.notify_optical();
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

    pub fn log_fx_event(&self, msg: &str, save_dir: &str) {
        let clean: String = msg.chars().take(400).collect();
        let line = format!("[{}] [FX] {}", now_ymd_hms_ms(), clean);
        self.log_event("FX", &clean);
        let dir_trim = save_dir.trim();
        if !dir_trim.is_empty() && is_safe_dir_path(dir_trim) {
            let p = Path::new(dir_trim);
            if p.is_dir() {
                let lp = p.join("dvbt_cam_fx_live.log");
                let trunc = fs::metadata(&lp).map(|m| m.len() > 512 * 1024).unwrap_or(false);
                if let Ok(mut f) = OpenOptions::new().create(true).write(true).append(!trunc).truncate(trunc).open(&lp) {
                    let _ = writeln!(f, "{}", line);
                }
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

    pub fn list_photo_albums(&self) -> Json {
        #[cfg(target_os = "macos")]
        {
            let mut buf = vec![0u8; 262_144];
            unsafe {
                dvbt_macos_list_photo_albums(
                    buf.as_mut_ptr() as *mut std::ffi::c_char,
                    buf.len() as std::ffi::c_int,
                );
            }
            let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            let txt = String::from_utf8_lossy(&buf[..end]);
            if let Some(j) = Json::parse(&txt) {
                return j;
            }
            let mut e = Json::object();
            e.set("ok", false);
            e.set("supported", true);
            e.set("error", "Failed to read Apple Photos library.");
            e
        }
        #[cfg(not(target_os = "macos"))]
        {
            let mut e = Json::object();
            e.set("ok", false);
            e.set("supported", false);
            e.set("error", "Apple Photos library integration is only available on macOS.");
            e
        }
    }

    pub fn select_photo_album(&self, album_id: &str) -> Json {
        #[cfg(target_os = "macos")]
        {
            let aid = album_id.trim();
            if aid.is_empty() {
                let mut e = Json::object();
                e.set("ok", false);
                e.set("error", "Select a Photos album first.");
                return e;
            }
            let seq = self.photos_seq.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
            let dest = self.runtime_tmp_dir.join(format!("photos_album_{}", seq));
            let dest_s = dest.to_string_lossy().to_string();
            let c_aid = match std::ffi::CString::new(aid) {
                Ok(c) => c,
                Err(_) => {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Invalid album identifier.");
                    return e;
                }
            };
            let c_dest = match std::ffi::CString::new(dest_s.as_str()) {
                Ok(c) => c,
                Err(_) => {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Invalid cache directory path.");
                    return e;
                }
            };
            let mut err_buf = vec![0u8; 512];
            let count = unsafe {
                dvbt_macos_export_photo_album(
                    c_aid.as_ptr(),
                    c_dest.as_ptr(),
                    120,
                    err_buf.as_mut_ptr() as *mut std::ffi::c_char,
                    err_buf.len() as std::ffi::c_int,
                )
            };
            if count < 0 {
                let end = err_buf.iter().position(|&b| b == 0).unwrap_or(err_buf.len());
                let msg = String::from_utf8_lossy(&err_buf[..end]).trim().to_string();
                let mut e = Json::object();
                e.set("ok", false);
                e.set("error", if msg.is_empty() { "Failed to load Photos album." } else { msg.as_str() });
                return e;
            }
            scan_slideshow_summary(&dest_s)
        }
        #[cfg(not(target_os = "macos"))]
        {
            let _ = album_id;
            let mut e = Json::object();
            e.set("ok", false);
            e.set("error", "Apple Photos library integration is only available on macOS.");
            e
        }
    }

    pub fn list_screen_sources(&self) -> Json {
        #[cfg(target_os = "macos")]
        {
            let mut buf = vec![0u8; 262_144];
            unsafe {
                dvbt_macos_list_screen_sources(
                    buf.as_mut_ptr() as *mut std::ffi::c_char,
                    buf.len() as std::ffi::c_int,
                );
            }
            let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            let txt = String::from_utf8_lossy(&buf[..end]);
            if let Some(j) = Json::parse(&txt) {
                return j;
            }
            let mut e = Json::object();
            e.set("ok", false);
            e.set("supported", true);
            e.set("error", "Failed to enumerate macOS displays and windows.");
            e
        }
        #[cfg(not(target_os = "macos"))]
        {
            let mut e = Json::object();
            e.set("ok", false);
            e.set("supported", false);
            e.set("error", "Native screen picker is only needed on macOS.");
            e
        }
    }

    pub fn start_native_screen(&self, source_id: &str) -> Json {
        #[cfg(target_os = "macos")]
        {
            let sid = source_id.trim();
            if sid.is_empty() {
                let mut e = Json::object();
                e.set("ok", false);
                e.set("error", "Select a display or window first.");
                return e;
            }
            let (max_w, max_h) = {
                let s = self.state.lock().unwrap();
                (s.cfg.width.clamp(320, 1920), s.cfg.height.clamp(180, 1080))
            };
            let sink_lock = MACOS_SCREEN_SINK.get_or_init(|| Mutex::new(None));
            if let Ok(mut g) = sink_lock.lock() {
                *g = Some(Arc::clone(&self.screen_jpeg));
            }
            let c_sid = match std::ffi::CString::new(sid) {
                Ok(c) => c,
                Err(_) => {
                    let mut e = Json::object();
                    e.set("ok", false);
                    e.set("error", "Invalid screen source identifier.");
                    return e;
                }
            };
            let mut err_buf = vec![0u8; 512];
            let ok = unsafe {
                dvbt_macos_start_screen_capture(
                    c_sid.as_ptr(),
                    max_w as std::ffi::c_int,
                    max_h as std::ffi::c_int,
                    macos_screen_frame_cb,
                    err_buf.as_mut_ptr() as *mut std::ffi::c_char,
                    err_buf.len() as std::ffi::c_int,
                )
            };
            if ok == 1 {
                let mut r = Json::object();
                r.set("ok", true);
                r.set("source_id", sid);
                r
            } else {
                let end = err_buf.iter().position(|&b| b == 0).unwrap_or(err_buf.len());
                let msg = String::from_utf8_lossy(&err_buf[..end]).trim().to_string();
                let mut e = Json::object();
                e.set("ok", false);
                e.set("error", if msg.is_empty() { "Failed to start ScreenCaptureKit capture." } else { msg.as_str() });
                e
            }
        }
        #[cfg(not(target_os = "macos"))]
        {
            let _ = source_id;
            let mut e = Json::object();
            e.set("ok", false);
            e.set("error", "Native ScreenCaptureKit is only available on macOS.");
            e
        }
    }

    pub fn stop_native_screen(&self) {
        #[cfg(target_os = "macos")]
        {
            unsafe {
                dvbt_macos_stop_screen_capture();
            }
            if let Some(lock) = MACOS_SCREEN_SINK.get() {
                if let Ok(mut g) = lock.lock() {
                    *g = None;
                }
            }
        }
    }

    pub fn start_native_fx_cam(&self, dev_name: &str) -> Json {
        #[cfg(target_os = "macos")]
        {
            let dev = if dev_name.trim().is_empty() {
                self.state.lock().unwrap().cfg.video_dev.clone()
            } else {
                dev_name.trim().to_string()
            };
            let sink_lock = MACOS_FXCAM_SINK.get_or_init(|| Mutex::new(None));
            if let Ok(mut g) = sink_lock.lock() {
                *g = Some(Arc::clone(&self.fx_cam_frame));
            }
            if let Ok(mut fs) = self.fx_cam_frame.0.lock() {
                fs.latest_jpeg = None;
            }
            let c_dev = std::ffi::CString::new(dev.as_str()).unwrap_or_else(|_| std::ffi::CString::new("").unwrap());
            let mut err_buf = vec![0u8; 512];
            let ok = unsafe {
                dvbt_macos_start_fx_cam(
                    c_dev.as_ptr(),
                    1280,
                    720,
                    macos_fx_cam_frame_cb,
                    err_buf.as_mut_ptr() as *mut std::ffi::c_char,
                    err_buf.len() as std::ffi::c_int,
                )
            };
            if ok == 1 {
                self.log_event("FXCAM", &format!("started native AVFoundation YUV->CPU capture dev={}", dev));
                let mut r = Json::object();
                r.set("ok", true);
                r.set("video_dev", dev);
                r
            } else {
                let end = err_buf.iter().position(|&b| b == 0).unwrap_or(err_buf.len());
                let msg = String::from_utf8_lossy(&err_buf[..end]).trim().to_string();
                self.log_event("FXCAM", &format!("start failed dev={} err={}", dev, msg));
                let mut e = Json::object();
                e.set("ok", false);
                e.set("error", if msg.is_empty() { "Failed to start native macOS FX camera." } else { msg.as_str() });
                e
            }
        }
        #[cfg(not(target_os = "macos"))]
        {
            let _ = dev_name;
            let mut e = Json::object();
            e.set("ok", false);
            e.set("error", "Native FX camera capture is only used on macOS.");
            e
        }
    }

    pub fn stop_native_fx_cam(&self) {
        #[cfg(target_os = "macos")]
        {
            unsafe {
                dvbt_macos_stop_fx_cam();
            }
            if let Some(lock) = MACOS_FXCAM_SINK.get() {
                if let Ok(mut g) = lock.lock() {
                    *g = None;
                }
            }
        }
        if let Ok(mut fs) = self.fx_cam_frame.0.lock() {
            fs.latest_jpeg = None;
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
        self.stop_native_screen();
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

    pub fn start_ntsc_card(&self, std_s: &str) -> bool {
        let mut s = self.state.lock().unwrap();
        s.last_error.clear();
        s.mode = "streaming".to_string();
        s.stats_line = if std_s == "ntsc_fm" {
            "NTSC FM-ATV SMPTE Color Bars + 6.0 MHz FM Audio (Onboard SDR TX)".to_string()
        } else {
            "NTSC AM-VSB SMPTE Color Bars + 4.5 MHz FM Audio (Onboard SDR TX)".to_string()
        };
        true
    }

    pub fn stop(&self) {
        self.lifecycle_gen.fetch_add(1, Ordering::AcqRel);
        let old = {
            let mut s = self.state.lock().unwrap();
            s.stats_line.clear();
            s.last_error.clear();
            s.mode = "idle".to_string();
            s.stream_audio_retry = 0;
            s.stream_force_silent_audio = false;
            s.optical_active = false;
            s.optical_chain_ms = None;
            s.ping_sent_instant = None;
            s.ping_detected_for_sent = false;
            s.proc.take()
        };
        if let Ok(mut fs) = self.frame.0.lock() {
            fs.latest_jpeg = None;
        }
        self.kill_optical_child();
        self.notify_optical();
        self.notify_overlay();
        self.notify_heartbeat();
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
        #[cfg(target_os = "linux")]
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
        #[cfg(target_os = "macos")]
        {
            let _ = (use_mjpeg, v4l2_lim);
            args.extend([
                "-f".to_string(),
                "avfoundation".to_string(),
                "-pixel_format".to_string(),
                "nv12".to_string(),
                "-video_size".to_string(),
                format!("{}x{}", cap_w, cap_h),
                "-framerate".to_string(),
                cap_fps.to_string(),
                "-i".to_string(),
                format!("{}:none", s.cfg.video_dev),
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
        if s.stream_force_silent_audio {
            args.extend(
                ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
                    .iter()
                    .map(|x| x.to_string()),
            );
            return;
        }
        let add_tqs = |a: &mut Vec<String>, ok: bool, sz: &str| {
            if ok {
                a.push("-thread_queue_size".to_string());
                a.push(sz.to_string());
            }
        };
        #[cfg(target_os = "linux")]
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
        #[cfg(target_os = "macos")]
        {
            if let Some(rest) = s.cfg.audio_dev.strip_prefix("avf:") {
                add_tqs(args, self.input_tqs_ok, "256");
                args.extend([
                    "-f".to_string(),
                    "avfoundation".to_string(),
                    "-i".to_string(),
                    format!(":{}", rest),
                ]);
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
        let has_pip = s.cfg.input_mode == "slideshow" && s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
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
            let cap_fps = if s.cfg.fps.parse::<f64>().unwrap_or(30.0) <= 30.0 { "30" } else { s.cfg.fps.as_str() };
            let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
            let pip_1080 = vdev_info.map(|v| v.mjpeg && v.supports_1080p).unwrap_or(false);
            let (cw, ch) = if pip_1080 || (s.cfg.pip_swap && (w > 1280 || h > 720)) {
                (1920, 1080)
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
        let has_pip = s.cfg.input_mode == "slideshow" && s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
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
            let cap_fps = if s.cfg.fps.parse::<f64>().unwrap_or(30.0) <= 30.0 { "30" } else { s.cfg.fps.as_str() };
            let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
            let pip_1080 = vdev_info.map(|v| v.mjpeg && v.supports_1080p).unwrap_or(false);
            let (cw, ch) = if pip_1080 || (s.cfg.pip_swap && (w > 1280 || h > 720)) {
                (1920, 1080)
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

    fn build_capture_inputs(&self, s: &EngineState, with_audio: bool) -> (Vec<String>, String) {
        let w = s.cfg.width.clamp(160, 3840);
        let h = s.cfg.height.clamp(120, 2160);
        let req_fps = s.cfg.fps.parse::<f64>().unwrap_or(30.0);
        let cap_fps = if req_fps <= 30.0 {
            "30".to_string()
        } else {
            s.cfg.fps.clone()
        };
        let vdev_info = s.devices.videos.iter().find(|v| v.id == s.cfg.video_dev);
        let use_mjpeg = vdev_info.map(|v| v.mjpeg).unwrap_or(true);
        let sup_1080p = vdev_info.map(|v| v.supports_1080p).unwrap_or(true);
        let v4l2_lim = vdev_info.map(|v| v.v4l2_limited).unwrap_or(false);
        let (cap_w, cap_h) = if use_mjpeg && w <= 1920 && h <= 1080 {
            // Capture webcams (e.g. OBSBOT Tiny) in native 1080p MJPEG @ 30fps (or 720p on 720p-only cams)
            // and downscale in FFmpeg so lower encode resolutions never force slow uncompressed YUY2 UVC modes.
            if sup_1080p { (1920, 1080) } else if w <= 1280 && h <= 720 { (1280, 720) } else { (w, h) }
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
        #[allow(unused_mut)]
        let mut audio_map = "1:a:0".to_string();
        #[cfg(target_os = "linux")]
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
                self.append_audio_input(&mut args, s);
            }
        }
        #[cfg(target_os = "macos")]
        {
            let _ = (use_mjpeg, v4l2_lim);
            // Open video and audio as TWO separate AVFoundation inputs ("<cam>:none" + ":<audio>").
            // Combining both in a single "-i <cam>:<audio>" AVCaptureSession frequently causes FFmpeg's
            // avfoundation get_audio_config() to fail with "audio format is not supported" (EIO) while
            // VDCAssistant negotiates 1080p NV12 on camera switches!
            args.extend([
                "-f".to_string(),
                "avfoundation".to_string(),
                "-pixel_format".to_string(),
                "nv12".to_string(),
                "-video_size".to_string(),
                format!("{}x{}", cap_w, cap_h),
                "-framerate".to_string(),
                cap_fps,
                "-i".to_string(),
                format!("{}:none", s.cfg.video_dev),
            ]);
            if with_audio {
                self.append_audio_input(&mut args, s);
                audio_map = "1:a:0".to_string();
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
                self.append_audio_input(&mut args, s);
            }
        }
        (args, audio_map)
    }

    pub fn start_preview(self: &Arc<Self>, override_cfg: Option<&Json>) -> bool {
        let _lc = self.lifecycle_mtx.lock().unwrap();
        let my_gen = self.lifecycle_gen.fetch_add(1, Ordering::AcqRel).wrapping_add(1);
        let (cfg_to_save, ss_dir_check, is_ss, is_scr, is_tc, has_pip, vdev) = {
            let mut s = self.state.lock().unwrap();
            let mut cfg_save = None;
            if let Some(ov) = override_cfg {
                if ov.get("auto").as_bool(false)
                    && (s.mode == "streaming" || s.mode == "preview")
                    && s.proc.as_ref().map(|p| !p.exited.load(Ordering::Relaxed)).unwrap_or(false)
                {
                    return true;
                }
                s.cfg.merge_from(ov, false);
                reconcile_devices(&mut s);
                cfg_save = Some(s.cfg.clone());
            }
            let is_ss = s.cfg.input_mode == "slideshow";
            let is_scr = s.cfg.input_mode == "screen" || (s.cfg.input_mode == "camera" && s.cfg.fx_active);
            let is_tc = s.cfg.input_mode == "testcard";
            let has_pip = (is_ss || s.cfg.input_mode == "screen") && s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
            let ss_dir = if is_ss { Some(s.cfg.slideshow_dir.clone()) } else { None };
            if !is_ss && !is_scr && !is_tc && s.cfg.video_dev.is_empty() {
                s.last_error = "No USB webcam selected or detected.".to_string();
                drop(s);
                if let Some(c) = cfg_save { save_config(&c); }
                return false;
            }
            (cfg_save, ss_dir, is_ss, is_scr, is_tc, has_pip, s.cfg.video_dev.clone())
        };
        if let Some(c) = cfg_to_save { save_config(&c); }
        if let Some(ref d) = ss_dir_check {
            if d.is_empty() || !Path::new(d).is_dir() {
                self.state.lock().unwrap().last_error = "Select a valid Slideshow folder first.".to_string();
                return false;
            }
            if scan_slideshow_dir(d).is_empty() {
                self.state.lock().unwrap().last_error = "No supported images or video clips found in slideshow folder.".to_string();
                return false;
            }
        }
        let old = {
            let mut s = self.state.lock().unwrap();
            s.last_error.clear();
            s.active_encoder.clear();
            s.mode = "idle".to_string();
            s.proc.take()
        };
        let is_pipe = is_ss || is_scr || is_tc;
        if let Some(p) = old {
            p.stop_graceful(1200);
            thread::sleep(Duration::from_millis(if cfg!(target_os = "macos") { 350 } else { 80 }));
        }
        if !is_pipe || has_pip {
            self.stop_native_fx_cam();
            cam_ctrl::ensure_awake(&vdev);
        }
        if self.lifecycle_gen.load(Ordering::Acquire) != my_gen || self.stop_bg.load(Ordering::Relaxed) {
            return false;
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
                let (mut c, _) = self.build_capture_inputs(&s, false);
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
        self.spawn_ffmpeg(cmd, "preview", feed_spec, my_gen)
    }

    pub fn start_stream(self: &Arc<Self>, override_cfg: Option<&Json>, force_sw: bool) -> bool {
        self.start_stream_inner(override_cfg, force_sw, false, None)
    }

    fn start_stream_inner(
        self: &Arc<Self>,
        override_cfg: Option<&Json>,
        force_sw: bool,
        keep_retry_state: bool,
        expected_gen: Option<u64>,
    ) -> bool {
        let _lc = self.lifecycle_mtx.lock().unwrap();
        if self.stop_bg.load(Ordering::Relaxed) {
            return false;
        }
        if let Some(eg) = expected_gen {
            if self.lifecycle_gen.load(Ordering::Acquire) != eg {
                return false;
            }
        }
        let my_gen = self.lifecycle_gen.fetch_add(1, Ordering::AcqRel).wrapping_add(1);
        let (cfg_to_save, ss_dir_check, is_ss, is_scr, is_tc, has_pip, vdev) = {
            let mut s = self.state.lock().unwrap();
            let mut cfg_save = None;
            if let Some(ov) = override_cfg {
                s.cfg.merge_from(ov, false);
                reconcile_devices(&mut s);
                cfg_save = Some(s.cfg.clone());
            }
            if !keep_retry_state {
                s.stream_audio_retry = 0;
                s.stream_force_silent_audio = false;
            }
            if s.cfg.sdr_ip.is_empty() || !is_safe_host(&s.cfg.sdr_ip) {
                s.last_error = "Enter a valid LibreSDR IP address first.".to_string();
                drop(s);
                if let Some(c) = cfg_save { save_config(&c); }
                return false;
            }
            let is_ss = s.cfg.input_mode == "slideshow";
            let is_scr = s.cfg.input_mode == "screen" || (s.cfg.input_mode == "camera" && s.cfg.fx_active);
            let is_tc = s.cfg.input_mode == "testcard";
            let has_pip = (is_ss || s.cfg.input_mode == "screen") && s.cfg.pip_mode != "off" && !s.cfg.video_dev.is_empty();
            let ss_dir = if is_ss { Some(s.cfg.slideshow_dir.clone()) } else { None };
            if !is_ss && !is_scr && !is_tc && s.cfg.video_dev.is_empty() {
                s.last_error = "No USB webcam selected or detected.".to_string();
                drop(s);
                if let Some(c) = cfg_save { save_config(&c); }
                return false;
            }
            (cfg_save, ss_dir, is_ss, is_scr, is_tc, has_pip, s.cfg.video_dev.clone())
        };
        if let Some(c) = cfg_to_save { save_config(&c); }
        if let Some(ref d) = ss_dir_check {
            if d.is_empty() || !Path::new(d).is_dir() {
                self.state.lock().unwrap().last_error = "Select a valid Slideshow folder first.".to_string();
                return false;
            }
            if scan_slideshow_dir(d).is_empty() {
                self.state.lock().unwrap().last_error = "No supported images or video clips found in slideshow folder.".to_string();
                return false;
            }
        }
        let old = {
            let mut s = self.state.lock().unwrap();
            if !keep_retry_state {
                s.last_error.clear();
            }
            s.active_encoder.clear();
            s.mode = "idle".to_string();
            s.proc.take()
        };
        let is_pipe = is_ss || is_scr || is_tc;
        if let Some(p) = old {
            p.stop_graceful(1200);
            thread::sleep(Duration::from_millis(if cfg!(target_os = "macos") { 350 } else { 80 }));
        }
        if !is_pipe || has_pip {
            self.stop_native_fx_cam();
            cam_ctrl::ensure_awake(&vdev);
        }
        if self.lifecycle_gen.load(Ordering::Acquire) != my_gen || self.stop_bg.load(Ordering::Relaxed) {
            return false;
        }
        ensure_barcode_font(&self.bar_font_file);

        let (cmd, feed_spec, warn_msg) = {
            let mut s = self.state.lock().unwrap();
            let muxrate = if s.cfg.tx_standard == "dvbt2" {
                dvbt2_muxrate_bps(s.cfg.bw_mhz, &s.cfg.fec_rate, s.cfg.gi_sel, &s.cfg.modulation, s.cfg.t2_pp)
            } else {
                dvbt_muxrate_bps(s.cfg.bw_mhz, &s.cfg.fec_rate, s.cfg.gi_sel, &s.cfg.modulation)
            };
            // Hard-enforce RF channel bandwidth budget (<= 86% of net MPEG-TS muxrate for V+A,
            // reserving >= 14% for 188B TS headers, PAT/PMT/SDT/PCR, and CBR VBV headroom).
            let max_total_kbps = ((muxrate as f64 / 1000.0) * 0.86).floor() as i32;
            let max_ab = (max_total_kbps * 35 / 100).clamp(32, 320);
            let ab = s.cfg.abitrate_kbps.clamp(32, max_ab);
            let step = if max_total_kbps < 500 { 10 } else { 50 };
            let max_vb = (((max_total_kbps - ab) / step) * step).clamp(64, 24000);
            let vb = s.cfg.vbitrate_kbps.clamp(64, max_vb);
            if vb < s.cfg.vbitrate_kbps || ab < s.cfg.abitrate_kbps {
                eprintln!(
                    "[tx] Clamped bitrate to RF budget ({:.3} Mbps mux): video {}->{}k, audio {}->{}k",
                    muxrate as f64 / 1e6, s.cfg.vbitrate_kbps, vb, s.cfg.abitrate_kbps, ab
                );
            }
            let h264_lvl = if vb > 14000 { "4.1" } else { "4.0" };
            let is_ntsc30 = s.cfg.fps == "30" || s.cfg.fps == "29.97";
            let fps_val = if is_ntsc30 {
                30000.0 / 1001.0
            } else {
                s.cfg.fps.parse::<f64>().unwrap_or(30.0).max(5.0)
            };
            let gop = (fps_val.round() as i32).max(12);
            let is_low_lat = s.cfg.profile == "low_latency";
            // Never force h264_nvenc when the startup probe failed (e.g. FFmpeg built against a newer NVENC
            // API than the installed NVIDIA driver provides): FFmpeg would exit instantly and drop TX.
            let use_hevc = s.cfg.video_codec == "h265";
            let nvenc_wanted = s.cfg.encoder == "nvenc" || s.cfg.encoder == "auto";
            let use_nvenc = !force_sw && nvenc_wanted && if use_hevc { self.hevc_nvenc_ok } else { self.nvenc_ok };
            let vt_wanted = s.cfg.encoder == "videotoolbox" || (s.cfg.encoder == "auto" && !use_nvenc);
            let use_vt = !force_sw && vt_wanted && if use_hevc { self.hevc_vt_ok } else { self.vt_ok };
            let mut warn_msg: Option<&'static str> = None;
            if !force_sw && s.cfg.encoder == "nvenc" && !use_nvenc {
                warn_msg = Some(if use_hevc {
                    "HEVC NVENC selected but unavailable (startup probe failed) - using x265 CPU"
                } else {
                    "NVENC selected but unavailable (startup probe failed) - using x264 CPU"
                });
            }
            s.stream_used_nvenc = use_nvenc || use_vt;
            if !force_sw {
                s.stream_fallback_tried = false;
            }
            s.stream_got_frames = 0;

            let buf_kbps = if use_hevc {
                // HEVC IDR frames need slightly more VBV headroom (especially on Pascal GTX 10xx NVENC
                // and x265 strict-cbr) so I-frames never starve and introduce reference artifacts.
                ((vb as f64) * if is_low_lat { 0.45 } else { 0.55 }).round() as i32
            } else {
                ((vb as f64) * if is_low_lat { 0.25 } else { 0.40 }).round() as i32
            };
            let buf_kbps = buf_kbps.max(if use_hevc { 350 } else { 250 });

            let vcodec_args: Vec<String> = if use_hevc {
                if use_nvenc {
                    let nv_preset = if is_low_lat { "p1" } else { "p4" };
                    s.active_encoder = format!(
                        "HEVC NVENC ({} · {})",
                        if self.gpu_name.is_empty() { "GPU" } else { &self.gpu_name },
                        nv_preset
                    );
                    let mut v: Vec<String> = vec!["-c:v".to_string(), "hevc_nvenc".to_string(), "-profile:v".to_string(), "main".to_string()];
                    if self.nvenc_extra.iter().any(|x| x == "-preset") {
                        // Use exact probed flags, swapping -tune ull -> ll for HEVC IDR stability
                        let mut skip_next = false;
                        for (idx, tok) in self.nvenc_extra.iter().enumerate() {
                            if skip_next { skip_next = false; continue; }
                            if tok == "-tune" && self.nvenc_extra.get(idx + 1).map(|s| s.as_str()) == Some("ull") {
                                v.push("-tune".to_string());
                                v.push("ll".to_string());
                                skip_next = true;
                            } else {
                                v.push(tok.clone());
                            }
                        }
                    } else {
                        v.extend(["-preset", nv_preset, "-tune", "ll", "-rc", "cbr", "-zerolatency", "1"].iter().map(|x| x.to_string()));
                        v.extend(self.nvenc_extra.iter().cloned());
                    }
                    v.extend([
                        "-bf".to_string(), "0".to_string(),
                        "-g".to_string(), gop.to_string(), "-forced-idr".to_string(), "1".to_string(),
                        "-no-scenecut".to_string(), "1".to_string(),
                        "-aud".to_string(), "1".to_string(),
                        "-b:v".to_string(), format!("{}k", vb), "-minrate".to_string(), format!("{}k", vb),
                        "-maxrate".to_string(), format!("{}k", vb), "-bufsize".to_string(), format!("{}k", buf_kbps),
                    ]);
                    v
                } else if use_vt {
                    s.active_encoder = "HEVC Apple VideoToolbox (macOS GPU)".to_string();
                    vec![
                        "-c:v".to_string(), "hevc_videotoolbox".to_string(),
                        "-profile:v".to_string(), "main".to_string(),
                        "-realtime".to_string(), "true".to_string(),
                        "-allow_sw".to_string(), "true".to_string(),
                        "-bf".to_string(), "0".to_string(),
                        "-g".to_string(), gop.to_string(),
                        "-b:v".to_string(), format!("{}k", vb),
                        "-maxrate".to_string(), format!("{}k", vb),
                        "-bufsize".to_string(), format!("{}k", buf_kbps),
                    ]
                } else {
                    // Always use ultrafast + zerolatency + closed-GOP IDR (open-gop=0) + strict-cbr:
                    // x265 defaults to open-gop=1 (CRA frames + RASL refs) and cutree/lookahead buffering,
                    // which causes grey/white artifact frames on live MSE seeking and +300-600ms extra latency.
                    let ncpu = thread::available_parallelism().map(|n| n.get() as i32).unwrap_or(4).max(2);
                    let threads = if is_low_lat { ncpu.min(3) } else { ncpu.min(4) };
                    s.active_encoder = format!("HEVC x265 (CPU · ultrafast · {}T)", threads);
                    let x265p = format!(
                        "pools={}:frame-threads=1:open-gop=0:repeat-headers=1:aud=1:bframes=0:b-adapt=0:ref=1:rc-lookahead=0:cutree=0:no-sao=1:early-skip=1:fast-intra=1:no-strong-intra-smoothing=1:ctu=32:max-tu-size=16:strict-cbr=1:keyint={}:min-keyint={}:scenecut=0:vbv-maxrate={}:vbv-bufsize={}:log-level=error",
                        threads, gop, gop, vb, buf_kbps
                    );
                    vec![
                        "-c:v".to_string(), "libx265".to_string(),
                        "-preset".to_string(), "ultrafast".to_string(),
                        "-tune".to_string(), "zerolatency".to_string(),
                        "-threads".to_string(), threads.to_string(),
                        "-b:v".to_string(), format!("{}k", vb), "-minrate".to_string(), format!("{}k", vb),
                        "-maxrate".to_string(), format!("{}k", vb), "-bufsize".to_string(), format!("{}k", buf_kbps),
                        "-x265-params".to_string(), x265p,
                    ]
                }
            } else if use_nvenc {
                let nv_preset = if is_low_lat { "p1" } else { "p4" };
                s.active_encoder = format!(
                    "NVENC ({} · {})",
                    if self.gpu_name.is_empty() { "GPU" } else { &self.gpu_name },
                    nv_preset
                );
                let mut v: Vec<String> = vec![
                    "-c:v".to_string(), "h264_nvenc".to_string(),
                    "-profile:v".to_string(), "baseline".to_string(),
                    "-level:v".to_string(), h264_lvl.to_string(),
                ];
                if self.nvenc_extra.iter().any(|x| x == "-preset") {
                    v.extend(self.nvenc_extra.iter().cloned());
                } else {
                    v.extend(["-preset", nv_preset, "-tune", "ull", "-rc", "cbr", "-zerolatency", "1", "-delay", "0"].iter().map(|x| x.to_string()));
                    v.extend(self.nvenc_extra.iter().cloned());
                }
                v.extend([
                    "-bf".to_string(), "0".to_string(), "-g".to_string(), gop.to_string(),
                    "-no-scenecut".to_string(), "1".to_string(), "-aud".to_string(), "1".to_string(),
                    "-b:v".to_string(), format!("{}k", vb), "-minrate".to_string(), format!("{}k", vb),
                    "-maxrate".to_string(), format!("{}k", vb), "-bufsize".to_string(), format!("{}k", buf_kbps),
                ]);
                v
            } else if use_vt {
                s.active_encoder = "Apple VideoToolbox (macOS GPU)".to_string();
                vec![
                    "-c:v".to_string(), "h264_videotoolbox".to_string(),
                    "-profile:v".to_string(), "baseline".to_string(),
                    "-level:v".to_string(), h264_lvl.to_string(),
                    "-realtime".to_string(), "true".to_string(),
                    "-allow_sw".to_string(), "true".to_string(),
                    "-bf".to_string(), "0".to_string(),
                    "-g".to_string(), gop.to_string(),
                    "-b:v".to_string(), format!("{}k", vb),
                    "-maxrate".to_string(), format!("{}k", vb),
                    "-bufsize".to_string(), format!("{}k", buf_kbps),
                ]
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
            let bsf_v = if use_hevc {
                ""
            } else if is_ntsc30 {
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
                let (args, amap) = self.build_capture_inputs(&s, true);
                (args, amap, None, false)
            };

            let mut overlay_chain = String::new();
            if s.cfg.latency_overlay {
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
                    "/System/Library/Fonts/Menlo.ttc",
                    "/System/Library/Fonts/Supplemental/Courier New Bold.ttf",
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
                // Multiple of 16 so embedded barcode.ttf advance (5/8 em) yields exact EVEN integer cell_w
                // (16 -> 10px, 32 -> 20px), keeping 4:2:0 H.264/H.265 Cyan/Magenta anchors 100% aligned.
                let bar_fs = ((((s.cfg.height as f64) * 0.024 / 16.0).round() as i32) * 16).max(16);
                let bar_y = (tx_y + tx_fs + tx_pad * 2 + 4) & !1;
                let cell_w = (bar_fs * 5) / 8;
                let bar_px_w = 18 * cell_w;
                let bar_h = bar_fs & !1;
                let mag_x = (s.cfg.width - cell_w) & !1;
                let txt_x = (mag_x - bar_px_w).max(0) & !1;
                let cyn_x = (txt_x - cell_w).max(0) & !1;
                let halo_x = (cyn_x - 2).max(0) & !1;
                let halo_y = (bar_y - 2).max(0) & !1;
                let halo_w = (s.cfg.width - halo_x).max(0);
                let halo_h = bar_h + 4;
                overlay_chain = format!(
                    ",drawtext={fa}textfile='{cf}':reload=1:x=w-tw-{tp}:y={ty}:fontsize={tf}:fontcolor=0xEBEBEB@0.96:box=1:boxcolor=black@0.50:boxborderw={tp}\
                     ,drawbox=x={hx}:y={hy}:w={hw}:h={hh}:color=black@1.0:t=fill\
                     ,drawtext={bfa}textfile='{bf}':reload=1:x={tx}:y={by}:fontsize={bf_s}:fontcolor=white@1.0:box=0\
                     ,drawbox=x={cx}:y={by}:w={cw}:h={bh}:color=0x00FFFF@1.0:t=fill\
                     ,drawbox=x={mx}:y={by}:w={cw}:h={bh}:color=0xFF00FF@1.0:t=fill\
                     ,drawtext={fa}textfile='{pf}':reload=1:x=w-tw-12:y={py}:fontsize={tf}:fontcolor=0x00FF00:box=1:boxcolor=0x00FF00@1.0:boxborderw=8",
                    fa = font_arg,
                    bfa = bar_font_arg,
                    cf = ff_filter_path(&self.clock_file),
                    tp = tx_pad, ty = tx_y, tf = tx_fs,
                    hx = halo_x, hy = halo_y, hw = halo_w, hh = halo_h,
                    cx = cyn_x, by = bar_y, bh = bar_h,
                    bf = ff_filter_path(&self.bar_file),
                    tx = txt_x, bf_s = bar_fs, cw = cell_w, mx = mag_x,
                    pf = ff_filter_path(&self.ping_file),
                    py = bar_y + bar_h + 6,
                );
            }

            // In Camera + Studio FX mode the browser already renders #fx-cvs directly, so skip
            // re-encoding a redundant 960x540 MJPEG preview pipe on pipe:1 (saves ~15-25% CPU).
            let skip_prev = s.cfg.input_mode == "camera" && s.cfg.fx_active;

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
                if !pip_on && skip_prev {
                    format!("[0:v]{pre},format=yuv420p{ovl}[vtx]", pre = s0_pre, ovl = overlay_chain)
                } else if !pip_on {
                    format!(
                        "[0:v]{pre},split=2[vtx0][vp0];\
                         [vtx0]format=yuv420p{ovl}[vtx];\
                         [vp0]fps=15,scale=640:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        pre = s0_pre, ovl = overlay_chain
                    )
                } else if !s.cfg.pip_swap {
                    format!(
                        "[0:v]{pre}[base];\
                         [1:v]fps={fps},setpts=PTS-STARTPTS,scale={pw}:{ph}:in_range={ir}:out_range=tv:in_color_matrix={im}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p,pad=iw+8:ih+8:4:4:color=0x22262e[pip];\
                         [base][pip]overlay=x={ox}:y={oy}:shortest=0:eof_action=repeat,split=2[vtx0][vp0];\
                         [vtx0]format=yuv420p{ovl}[vtx];\
                         [vp0]fps=15,scale=640:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        pre = s0_pre, fps = out_fps, pw = pip_w, ph = pip_h, ir = in_r, im = in_m, ox = ox, oy = oy, ovl = overlay_chain
                    )
                } else {
                    format!(
                        "[1:v]fps={fps},setpts=PTS-STARTPTS,scale={w}:{h}:in_range={ir}:out_range=tv:in_color_matrix={im}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p[base];\
                         [0:v]{pre},pad=iw+8:ih+8:4:4:color=0x22262e[pip];\
                         [base][pip]overlay=x={ox}:y={oy}:shortest=0:eof_action=repeat,split=2[vtx0][vp0];\
                         [vtx0]format=yuv420p{ovl}[vtx];\
                         [vp0]fps=15,scale=640:-2:in_range=tv:out_range=full:in_color_matrix=bt709:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
                        fps = out_fps, w = w, h = h, ir = in_r, im = in_m, pre = s0_pre, ox = ox, oy = oy, ovl = overlay_chain
                    )
                }
            } else {
                format!(
                    "[0:v]fps={},split=2[vtx0][vp0];\
                     [vtx0]scale={}:{}:in_range={}:out_range=tv:in_color_matrix={}:out_color_matrix=bt709:flags=fast_bilinear,format=yuv420p{}[vtx];\
                     [vp0]fps=15,scale=640:-2:in_range={}:out_range=full:in_color_matrix={}:out_color_matrix=bt601:flags=fast_bilinear,format=yuvj420p[vprev]",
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
            ]);
            if !bsf_v.is_empty() {
                c.push("-bsf:v".to_string());
                c.push(bsf_v.to_string());
            }
            if s.cfg.audio_dev != "none" && !s.stream_force_silent_audio && (s.cfg.audio_denoise || s.cfg.audio_dynrange) {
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
            ]);
            if !skip_prev || pip_on {
                c.extend([
                    "-map".to_string(), "[vprev]".to_string(), "-threads".to_string(), "1".to_string(),
                    "-c:v".to_string(), "mjpeg".to_string(),
                    "-q:v".to_string(), "6".to_string(), "-flush_packets".to_string(), "1".to_string(),
                    "-f".to_string(), "image2pipe".to_string(), "pipe:1".to_string(),
                ]);
            }
            (c, feed_spec, warn_msg)
        };
        if let Some(wmsg) = warn_msg {
            self.log_event("WARN", wmsg);
        }
        self.spawn_ffmpeg(cmd, "streaming", feed_spec, my_gen)
    }

    fn spawn_ffmpeg(
        self: &Arc<Self>,
        cmd: Vec<String>,
        new_mode: &str,
        feed_spec: Option<FeederSpec>,
        expected_gen: u64,
    ) -> bool {
        if self.lifecycle_gen.load(Ordering::Acquire) != expected_gen || self.stop_bg.load(Ordering::Relaxed) {
            return false;
        }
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
        let (cancelled, replaced_old) = {
            let mut s = self.state.lock().unwrap();
            if self.lifecycle_gen.load(Ordering::Acquire) != expected_gen || self.stop_bg.load(Ordering::Relaxed) {
                (true, None)
            } else {
                let prev = s.proc.replace(Arc::clone(&mp));
                s.mode = new_mode.to_string();
                s.started_at = Instant::now();
                (false, prev)
            }
        };
        if let Some(prev) = replaced_old {
            prev.stop_graceful(500);
        }
        if cancelled {
            drop(feeder_stdin);
            mp.stop_graceful(300);
            return false;
        }
        self.notify_overlay();
        if new_mode == "streaming" {
            self.notify_heartbeat();
            self.notify_optical();
        } else {
            self.kill_optical_child();
            self.notify_optical();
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
                    let td = self.runtime_tmp_dir.clone();
                    thread::spawn(move || run_testcard_feeder(fs_in, f_stop, tc, td, w, h, fps_num, fps_den));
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
                        let mut log_to_emit: Option<(&'static str, String)> = None;
                        {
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
                                    log_to_emit = Some(("STAT", line.clone()));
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
                                log_to_emit = Some(("FFMPEG", line.clone()));
                                let lo = line.to_ascii_lowercase();
                                if err_kws.iter().any(|kw| lo.contains(kw))
                                    && !line.contains("Error submitting packet to decoder")
                                {
                                    last_stderr_err = line;
                                }
                            }
                        }
                        if let Some((cat, msg)) = log_to_emit {
                            eng.log_event(cat, &msg);
                        }
                    }
                }
                proc_ref.feeder_stop.store(true, Ordering::Relaxed);
                let rc = proc_ref.wait_exit();
                let mut do_sw_fallback = false;
                let mut do_input_retry: Option<(bool, u64)> = None;
                let mut exit_logs: Vec<(&'static str, String)> = Vec::new();
                {
                    let mut s = eng.state.lock().unwrap();
                    let same = s.proc.as_ref().map(|p| Arc::ptr_eq(p, &proc_ref)).unwrap_or(false);
                    if same {
                        let up = s.started_at.elapsed().as_secs_f64();
                        exit_logs.push(("EXIT", format!("mode={} rc={} last_err={}", s.mode, rc, last_stderr_err)));
                        let err_lo = last_stderr_err.to_ascii_lowercase();
                        let is_audio_unsup = err_lo.contains("audio format is not supported");
                        let is_open_race = is_audio_unsup
                            || err_lo.contains("input/output error")
                            || err_lo.contains("error opening input")
                            || err_lo.contains("busy");
                        if rc != 0 && s.mode == "streaming"
                            && (s.cfg.encoder == "auto" || s.cfg.encoder == "nvenc" || s.cfg.encoder == "videotoolbox")
                            && s.stream_used_nvenc && !s.stream_fallback_tried && (up < 5.0 || s.stream_got_frames < 5)
                        {
                            s.stream_fallback_tried = true;
                            do_sw_fallback = true;
                            s.last_error.clear();
                            exit_logs.push(("FALLBACK", "HW encoder failed at startup — retrying with CPU software encoder".to_string()));
                        } else if rc != 0 && s.mode == "streaming" && is_open_race && (up < 6.0 || s.stream_got_frames < 5)
                            && (cfg!(target_os = "macos") || is_audio_unsup)
                        {
                            if s.stream_audio_retry == 0 {
                                s.stream_audio_retry = 1;
                                s.last_error.clear();
                                do_input_retry = Some((s.stream_fallback_tried, 450));
                                exit_logs.push(("RETRY", "AVFoundation/input open failed at startup — retrying after 450ms settle".to_string()));
                            } else if s.stream_audio_retry == 1 && !s.stream_force_silent_audio && s.cfg.audio_dev != "none" {
                                s.stream_audio_retry = 2;
                                s.stream_force_silent_audio = true;
                                s.last_error = format!(
                                    "Audio input '{}' failed ({}) — continuing TX with silent audio. Pick another Microphone in Stream Settings.",
                                    s.cfg.audio_dev.strip_prefix("avf:").unwrap_or(&s.cfg.audio_dev),
                                    if is_audio_unsup { "unsupported format" } else { "I/O error" }
                                );
                                do_input_retry = Some((s.stream_fallback_tried, 300));
                                exit_logs.push(("FALLBACK", "Audio input failed twice — continuing TX with silent anullsrc track".to_string()));
                            } else {
                                s.last_error = if !last_stderr_err.is_empty() {
                                    last_stderr_err
                                } else {
                                    format!("ffmpeg exited (code {})", rc)
                                };
                            }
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
                for (cat, msg) in exit_logs {
                    eng.log_event(cat, &msg);
                }
                if do_sw_fallback {
                    let eng2 = Arc::clone(&eng);
                    thread::spawn(move || { eng2.start_stream_inner(None, true, true, Some(expected_gen)); });
                } else if let Some((fsw, delay_ms)) = do_input_retry {
                    let eng2 = Arc::clone(&eng);
                    thread::spawn(move || {
                        thread::sleep(Duration::from_millis(delay_ms));
                        eng2.start_stream_inner(None, fsw, true, Some(expected_gen));
                    });
                } else {
                    eng.kill_optical_child();
                    eng.notify_optical();
                }
            });
        }
        true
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

    pub fn get_latest_fx_cam_jpeg(&self, wait_after_seq: u64, timeout_ms: u64) -> Option<(Arc<Vec<u8>>, u64)> {
        let (mu, cv) = &*self.fx_cam_frame;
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
        let seq = self.frame.0.lock().unwrap().frame_seq;

        let mut j = Json::object();
        j.set("ok", true);
        j.set("native_app", true);
        j.set("boot_id", self.boot_id.as_str());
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
        j.set("photos_supported", cfg!(target_os = "macos"));
        j.set("native_screen_supported", cfg!(target_os = "macos"));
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

        let mut opt = Json::object();
        opt.set("active", s.optical_active);
        opt.set("watch_req", s.optical_watch_req);
        if let Some(cms) = s.optical_chain_ms {
            let age = (unix_ms() - s.optical_updated_ms).max(0);
            if age <= 6000 {
                opt.set("chain_ms", cms);
                opt.set("age_ms", age);
            }
        }
        opt.set("frames", s.optical_frames as i64);
        opt.set("ping_seq", s.optical_ping_seq as i64);
        if let Some(pms) = s.optical_ping_chain_ms {
            opt.set("ping_chain_ms", pms);
        }
        opt.set("ping_max_green", s.optical_ping_max_green as i64);
        if !s.optical_last_err.is_empty() {
            opt.set("err", s.optical_last_err.as_str());
        }
        j.set("optical", opt);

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

    pub fn save_debug_log(&self, client_info: &Json, sdr_tx: &Json, sdr_rx: &Json, sdr_perf: &Json, save_dir: &str) -> Json {
        let fname = format!("dvbt_cam_debug_{}.json", now_stamp());
        let mut rep = Json::object();
        let ffmpeg_pid: Option<i32>;
        {
            let s = self.state.lock().unwrap();
            ffmpeg_pid = s.proc.as_ref().map(|p| p.pid);
            rep.set("timestamp", now_ymd_hms_ms());
            rep.set(
                "native_app",
                if cfg!(target_os = "macos") {
                    "dvbt-cam Rust (macOS WKWebView)"
                } else {
                    "dvbt-cam Rust (Chromium --app)"
                },
            );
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
        rep.set("sdr_perf", sdr_perf.clone());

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
            "DVB-T Repeater Color & Contrast Calibration Bundle\r\n",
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
    let writer = child.stdin.take().map(|mut sin| {
        let data = jpg.to_vec();
        thread::spawn(move || { let _ = sin.write_all(&data); })
    });
    let out = match child.wait_with_output() {
        Ok(o) if o.status.success() && !o.stdout.is_empty() => o.stdout,
        _ => {
            if let Some(w) = writer { let _ = w.join(); }
            return j;
        }
    };
    if let Some(w) = writer { let _ = w.join(); }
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
    #[cfg(windows)]
    {
        // Windows NTFS: NEVER rename/replace files that FFmpeg drawtext=reload=1 opens 30x/sec!
        // MoveFileExW(REPLACE_EXISTING) briefly marks the target STATUS_DELETE_PENDING, which
        // causes FFmpeg's concurrent open() to fail with EACCES (Permission denied, rc=-13)
        // and fatally kills the stream. Instead, overwrite in-place with full sharing
        // (FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE = 7) and no truncation for
        // fixed-size files (clock.txt = 26 B, bar.txt = 18 B).
        if let Ok(mut f) = OpenOptions::new()
            .write(true)
            .create(true)
            .share_mode(0x7)
            .open(path)
        {
            if f.seek(SeekFrom::Start(0)).is_ok() {
                let _ = f.write_all(&out);
                if fixed_bytes == 0 {
                    let _ = f.set_len(out.len() as u64);
                }
            }
        }
    }
    #[cfg(not(windows))]
    {
        let tmp = format!("{}.tmp", path);
        if fs::write(&tmp, &out).is_ok() {
            let _ = fs::rename(&tmp, path);
        }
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
        let writer = jc.stdin.take().map(|mut sin| {
            let data = rgb.to_vec();
            thread::spawn(move || { let _ = sin.write_all(&data); })
        });
        if let Some(mut sout) = jc.stdout.take() {
            let mut jpg = Vec::new();
            let _ = sout.read_to_end(&mut jpg);
            if jpg.len() > 200 {
                jpg_b64 = b64_encode(&jpg);
            }
        }
        if let Some(w) = writer { let _ = w.join(); }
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

    #[test]
    fn optical_barcode_and_ping_decoder_roundtrip() {
        const W: usize = 320;
        const H: usize = 136;
        let mut rgb = vec![16u8; W * H * 3];
        let set_rect = |buf: &mut [u8], x0: usize, y0: usize, x1: usize, y1: usize, c: [u8; 3]| {
            for y in y0..y1.min(H) {
                for x in x0..x1.min(W) {
                    let i = (y * W + x) * 3;
                    buf[i] = c[0];
                    buf[i + 1] = c[1];
                    buf[i + 2] = c[2];
                }
            }
        };
        // Simulate a 2340 ms latency optical barcode at exact 1920x1080 -> 320x136 crop position
        let target_delta_ms: i64 = 2340;
        let now10 = ((unix_ms() / 10) as u32) & 0x3FFF;
        let t10 = (now10 + 0x4000 - (target_delta_ms / 10) as u32) & 0x3FFF;
        let chk = ((t10 ^ (t10 >> 4) ^ (t10 >> 8) ^ (t10 >> 12)) ^ 0x5) & 0xF;
        let bits18 = (t10 << 4) | chk;
        // Black strip + Cyan anchor (x=181..188) + 18 cells (7px each -> 188..314) + Magenta anchor (314..320)
        set_rect(&mut rgb, 181, 36, 320, 48, [0, 0, 0]);
        set_rect(&mut rgb, 181, 36, 188, 48, [0, 240, 240]);
        set_rect(&mut rgb, 314, 36, 320, 48, [240, 0, 240]);
        for b in 0..18 {
            let bit = (bits18 >> (17 - b)) & 1;
            let x0 = 188 + b * 7;
            if bit != 0 {
                set_rect(&mut rgb, x0, 36, x0 + 7, 48, [245, 245, 245]);
            }
        }
        // Also inject bright cyan & magenta distractor patches elsewhere in the ROI to verify immunity
        set_rect(&mut rgb, 20, 10, 80, 26, [0, 250, 250]);
        set_rect(&mut rgb, 100, 90, 150, 110, [250, 0, 250]);
        let decoded = decode_optical_bar_rgb24(&rgb, W, H).expect("should decode optical barcode despite distractors");
        assert!((decoded - target_delta_ms).abs() <= 30, "decoded={} expected={}", decoded, target_delta_ms);

        // No green PING yet
        assert_eq!(count_green_ping_rgb24(&rgb, W, H), 0);
        // Draw green PING box at right side below barcode
        set_rect(&mut rgb, 260, 52, 314, 74, [0, 245, 0]);
        let hits = count_green_ping_rgb24(&rgb, W, H);
        assert!(hits >= 1000, "expected >=1000 green hits, got {}", hits);
    }
}

use crate::json::Json;
use std::env;
#[cfg(target_os = "macos")]
use std::ffi::{c_char, c_int, c_void, CString};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

#[cfg(all(unix, not(target_os = "macos")))]
fn find_chromium_binary() -> Option<PathBuf> {
    let candidates = [
        "google-chrome",
        "google-chrome-stable",
        "chromium",
        "chromium-browser",
        "brave-browser",
        "microsoft-edge",
        "microsoft-edge-stable",
        "vivaldi",
        "vivaldi-stable",
    ];
    let path_env = env::var("PATH").unwrap_or_default();
    for name in candidates {
        for dir in path_env.split(':') {
            if dir.is_empty() {
                continue;
            }
            let p = Path::new(dir).join(name);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    for extra in [
        "/snap/bin/chromium",
        "/usr/bin/google-chrome",
        "/usr/bin/chromium",
        "/usr/bin/chromium-browser",
        "/usr/bin/brave-browser",
    ] {
        let p = Path::new(extra);
        if p.is_file() {
            return Some(p.to_path_buf());
        }
    }
    None
}

#[cfg(target_os = "macos")]
fn find_chromium_binary() -> Option<PathBuf> {
    let rels = [
        "Google Chrome.app/Contents/MacOS/Google Chrome",
        "Chromium.app/Contents/MacOS/Chromium",
        "Brave Browser.app/Contents/MacOS/Brave Browser",
        "Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
        "Vivaldi.app/Contents/MacOS/Vivaldi",
    ];
    let mut bases = vec![PathBuf::from("/Applications")];
    if let Ok(home) = env::var("HOME") {
        if !home.is_empty() {
            bases.push(PathBuf::from(home).join("Applications"));
        }
    }
    for base in bases {
        for rel in rels {
            let p = base.join(rel);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    None
}

#[cfg(windows)]
fn find_chromium_binary() -> Option<PathBuf> {
    let pf = env::var("ProgramFiles").unwrap_or_else(|_| r"C:\Program Files".to_string());
    let pf86 = env::var("ProgramFiles(x86)").unwrap_or_else(|_| r"C:\Program Files (x86)".to_string());
    let lad = env::var("LOCALAPPDATA").unwrap_or_default();
    let rels = [
        r"Google\Chrome\Application\chrome.exe",
        r"Microsoft\Edge\Application\msedge.exe",
        r"BraveSoftware\Brave-Browser\Application\brave.exe",
    ];
    for base in [&pf, &pf86, &lad] {
        if base.is_empty() {
            continue;
        }
        for rel in rels {
            let p = Path::new(base).join(rel);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    None
}

#[cfg(all(unix, not(target_os = "macos")))]
fn find_flatpak_chromium() -> Option<&'static str> {
    let apps = [
        "com.google.Chrome",
        "org.chromium.Chromium",
        "com.brave.Browser",
        "com.microsoft.Edge",
    ];
    let out = Command::new("flatpak")
        .args(["list", "--app", "--columns=application"])
        .stdin(Stdio::null())
        .stderr(Stdio::null())
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&out.stdout);
    for app in apps {
        if text.lines().any(|l| l.trim() == app) {
            return Some(app);
        }
    }
    None
}

#[cfg(any(windows, target_os = "macos"))]
fn find_flatpak_chromium() -> Option<&'static str> {
    None
}

fn app_profile_dir() -> PathBuf {
    #[cfg(windows)]
    {
        env::var("LOCALAPPDATA")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(env::temp_dir)
            .join("dvbt-cam-app")
    }
    #[cfg(target_os = "macos")]
    {
        let h = env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
        PathBuf::from(h).join("Library").join("Caches").join("dvbt-cam-app")
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        env::var("XDG_CACHE_HOME")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                let h = env::var("HOME").unwrap_or_else(|_| "/tmp".to_string());
                PathBuf::from(h).join(".cache")
            })
            .join("dvbt-cam-app")
    }
}

/// Pre-grant camera permission for the local loopback origin in Chromium's Preferences JSON
/// so we never need the unsupported `--use-fake-ui-for-media-stream` flag (which triggers a yellow warning bar).
fn ensure_camera_permission_pref(profile_dir: &Path, url: &str) {
    let origin = url.trim_end_matches('/');
    if !origin.starts_with("http://127.0.0.1:") && !origin.starts_with("http://localhost:") {
        return;
    }
    let def_dir = profile_dir.join("Default");
    let _ = fs::create_dir_all(&def_dir);
    let pref_path = def_dir.join("Preferences");
    let mut root = fs::read_to_string(&pref_path)
        .ok()
        .and_then(|s| Json::parse(&s))
        .filter(|j| j.is_obj())
        .unwrap_or_else(Json::object);

    let key = format!("{},*", origin);
    let mut entry = Json::object();
    entry.set("setting", 1);

    let mut prof = if root.get("profile").is_obj() { root.get("profile").clone() } else { Json::object() };
    let mut cs = if prof.get("content_settings").is_obj() { prof.get("content_settings").clone() } else { Json::object() };
    let mut ex = if cs.get("exceptions").is_obj() { cs.get("exceptions").clone() } else { Json::object() };
    let mut msc = if ex.get("media_stream_camera").is_obj() { ex.get("media_stream_camera").clone() } else { Json::object() };
    if msc.get(&key).get("setting").as_int(0) == 1 {
        return;
    }
    msc.set(&key, entry);
    ex.set("media_stream_camera", msc);
    cs.set("exceptions", ex);
    prof.set("content_settings", cs);
    root.set("profile", prof);
    let _ = fs::write(&pref_path, root.dump());
}

#[cfg(target_os = "macos")]
extern "C" {
    fn dvbt_macos_run_webview(
        url_cstr: *const c_char,
        width: c_int,
        height: c_int,
        stop_fn: extern "C" fn(*mut c_void) -> bool,
        stop_ctx: *mut c_void,
    ) -> bool;
}

#[cfg(target_os = "macos")]
extern "C" fn macos_stop_check(ctx: *mut c_void) -> bool {
    if ctx.is_null() {
        return true;
    }
    let flag = unsafe { &*(ctx as *const AtomicBool) };
    flag.load(Ordering::Relaxed)
}

/// Launch the desktop app window.
/// - macOS: native Cocoa `NSWindow` + `WKWebView` wrapper (no external browser needed;
///   set `DVBT_CAM_USE_CHROME=1` to force Chromium `--app=` instead).
/// - Linux / Windows: frameless GPU-accelerated Chromium/Chrome/Brave/Edge `--app=` window
///   with an isolated cache profile so closing the window triggers full hardware teardown.
pub fn run_native_window(url: &str, width: i32, height: i32, stop_flag: &AtomicBool) -> bool {
    #[cfg(target_os = "macos")]
    {
        let force_chrome = env::var("DVBT_CAM_USE_CHROME")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        if !force_chrome {
            if let Ok(c_url) = CString::new(url) {
                println!("[dvbt-cam-rs] Opening native macOS WKWebView app window");
                let ctx = (stop_flag as *const AtomicBool) as *mut c_void;
                return unsafe { dvbt_macos_run_webview(c_url.as_ptr(), width, height, macos_stop_check, ctx) };
            }
        }
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        let has_disp = env::var("DISPLAY").map(|s| !s.is_empty()).unwrap_or(false)
            || env::var("WAYLAND_DISPLAY").map(|s| !s.is_empty()).unwrap_or(false);
        if !has_disp {
            return false;
        }
    }

    let profile_dir = app_profile_dir();
    let _ = fs::create_dir_all(&profile_dir);
    ensure_camera_permission_pref(&profile_dir, url);

    let app_args = [
        format!("--app={}", url),
        format!("--user-data-dir={}", profile_dir.display()),
        format!("--window-size={},{}", width, height),
        "--autoplay-policy=no-user-gesture-required".to_string(),
        "--no-first-run".to_string(),
        "--no-default-browser-check".to_string(),
        "--disable-features=TranslateUI".to_string(),
        "--class=dvbt-cam".to_string(),
    ];

    let mut child = if let Some(exe) = find_chromium_binary() {
        println!("[dvbt-cam-rs] Opening GPU-accelerated app window via {}", exe.display());
        match Command::new(&exe)
            .args(&app_args)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
        {
            Ok(c) => c,
            Err(_) => return false,
        }
    } else if let Some(app_id) = find_flatpak_chromium() {
        println!("[dvbt-cam-rs] Opening GPU-accelerated app window via Flatpak {}", app_id);
        match Command::new("flatpak")
            .arg("run")
            .arg(app_id)
            .args(&app_args)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
        {
            Ok(c) => c,
            Err(_) => return false,
        }
    } else {
        println!("[dvbt-cam-rs] No Chromium-based browser found for --app window; falling back to default browser.");
        return false;
    };

    loop {
        if stop_flag.load(Ordering::Relaxed) {
            let _ = child.kill();
            let _ = child.wait();
            break;
        }
        match child.try_wait() {
            Ok(Some(_)) | Err(_) => break,
            Ok(None) => thread::sleep(Duration::from_millis(150)),
        }
    }
    true
}

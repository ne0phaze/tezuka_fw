#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod barcode_font;
mod cam_ctrl;
mod engine;
mod json;
mod native_window;
mod server;
mod simd_ops;
mod tiny_gunzip;

use engine::{is_safe_host, load_saved_config, save_config, CamEngine};
use server::{run_http_server, sdr_http_request, skip_exit_mute, skip_exit_sleep, wake_http_server};
use std::env;
use std::process::{Command, ExitCode};
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

static G_STOP: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" {
    fn signal(sig: i32, handler: usize) -> usize;
}

#[cfg(unix)]
extern "C" fn on_signal(_sig: i32) {
    G_STOP.store(true, Ordering::Relaxed);
    wake_http_server();
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn AttachConsole(dw_process_id: u32) -> i32;
}

fn main() -> ExitCode {
    #[cfg(unix)]
    unsafe {
        signal(2, on_signal as *const () as usize);  // SIGINT
        signal(15, on_signal as *const () as usize); // SIGTERM
        signal(13, 1);                               // SIGPIPE -> SIG_IGN
    }
    #[cfg(windows)]
    {
        // Attach to parent console only if launched from cmd/PowerShell (never opens a console when double-clicked!)
        unsafe { let _ = AttachConsole(0xFFFF_FFFF); }
    }

    let mut cli_sdr_ip = String::new();
    let mut port: u16 = 8090;
    let mut no_browser = false;
    let mut use_browser = false;
    let mut self_test = false;

    let args: Vec<String> = env::args().skip(1).collect();
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        if a == "--help" || a == "-h" {
            println!("LibreSDR DVB-T Native Webcam App (Rust, self-contained)");
            println!("Usage: dvbt-cam-rs [sdr-ip] [--port 8090] [--browser] [--no-browser] [--self-test]");
            println!("  (default: opens a GPU-accelerated frameless desktop app window via Chrome/Chromium/Brave)");
            return ExitCode::SUCCESS;
        } else if a == "--no-browser" || a == "--headless" {
            no_browser = true;
        } else if a == "--browser" || a == "--no-window" {
            use_browser = true;
        } else if a == "--app" || a == "--chromium" {
            // Default mode — kept as a no-op alias for backwards compatibility
        } else if a == "--self-test" {
            self_test = true;
        } else if a == "--port" && i + 1 < args.len() {
            i += 1;
            if let Ok(p) = args[i].parse::<u16>() {
                if p >= 1024 { port = p; }
            }
        } else if !a.is_empty() && !a.starts_with('-') {
            cli_sdr_ip = a.clone();
        }
        i += 1;
    }

    if !self_test {
        let st = sdr_http_request("127.0.0.1", port, "/api/status", "GET", "", 400, "");
        if st.status == 200 {
            println!("[dvbt-cam-rs] Replacing existing instance on 127.0.0.1:{}...", port);
            sdr_http_request(
                "127.0.0.1",
                port,
                "/api/shutdown",
                "POST",
                "{\"mute_sdr\":false,\"sleep_cam\":false,\"reason\":\"replace\"}",
                1200,
                "",
            );
            thread::sleep(Duration::from_millis(350));
        }
    }

    let mut cfg = load_saved_config();
    if !cli_sdr_ip.is_empty() && is_safe_host(&cli_sdr_ip) {
        cfg.sdr_ip = cli_sdr_ip;
        save_config(&cfg);
    }

    // Always serve embedded assets compiled into the binary unless explicitly overridden for dev
    let web_dir = env::var("DVBT_CAM_WEB_DIR").unwrap_or_default();
    let engine = CamEngine::new(cfg, "");

    if self_test {
        let s = engine.status_json();
        let (os_name, nv, na, cam0) = {
            let st = engine.state.lock().unwrap();
            let c0 = st.devices.videos.first().map(|v| (v.id.clone(), v.label.clone(), st.cfg.visca.clone()));
            (
                st.devices.os_name.clone(),
                st.devices.videos.len(),
                st.devices.audios.len().saturating_sub(1),
                c0,
            )
        };
        println!(
            "[dvbt-cam-rs] self-test OK | os={} | videos={} | audios={} | nvenc={} | ffmpeg={}",
            os_name,
            nv,
            na,
            if s.get("nvenc_ok").as_bool(false) { "yes" } else { "no" },
            if s.get("ffmpeg_ok").as_bool(false) { "yes" } else { "no" }
        );
        if let Some((cid, clbl, vc)) = cam0 {
            let cs = cam_ctrl::get_camera_state(&cid, &vc);
            println!(
                "[dvbt-cam-rs] cam0={} | ctrl_tag={} | is_obsbot={} | has_ptz={}",
                clbl,
                cs.get("ctrl_tag").as_str(""),
                if cs.get("is_obsbot").as_bool(false) { "yes" } else { "no" },
                if cs.get("has_ptz").as_bool(false) { "yes" } else { "no" }
            );
        }
        engine.shutdown_bg();
        return ExitCode::SUCCESS;
    }

    let url = format!("http://127.0.0.1:{}/", port);
    let startup_wake_dev = {
        let st = engine.state.lock().unwrap();
        println!("[dvbt-cam-rs] Native Rust DVB-T Webcam running at {}", url);
        println!(
            "[dvbt-cam-rs] Detected {} camera(s) and {} audio input(s)",
            st.devices.videos.len(),
            st.devices.audios.len().saturating_sub(1)
        );
        if st.cfg.input_mode == "camera" && cam_ctrl::is_obsbot_device(&st.cfg.video_dev) {
            Some(st.cfg.video_dev.clone())
        } else {
            None
        }
    };
    // Wake sleeping OBSBOT cameras immediately while Chromium is opening, so direct
    // getUserMedia preview receives live frames without waiting for Start Streaming.
    if let Some(vdev) = startup_wake_dev {
        thread::spawn(move || {
            cam_ctrl::ensure_awake(&vdev);
        });
    }

    let srv_rc = Arc::new(AtomicI32::new(0));
    let srv_ready = Arc::new(AtomicBool::new(false));
    let srv_thread = {
        let eng = Arc::clone(&engine);
        let wd = web_dir.clone();
        let rc_ref = Arc::clone(&srv_rc);
        let rdy = Arc::clone(&srv_ready);
        thread::spawn(move || {
            let rc = run_http_server(eng, port, wd, &G_STOP, &rdy);
            rc_ref.store(rc, Ordering::Relaxed);
            if rc != 0 {
                G_STOP.store(true, Ordering::Relaxed);
            }
        })
    };

    for _ in 0..200 {
        if srv_ready.load(Ordering::Acquire) || G_STOP.load(Ordering::Relaxed) {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }

    let mut ran_window = false;
    if !no_browser && !use_browser && !G_STOP.load(Ordering::Relaxed) {
        ran_window = native_window::run_native_window(&url, 1440, 920, &G_STOP);
    }
    if ran_window {
        G_STOP.store(true, Ordering::Relaxed);
        wake_http_server();
    } else if !G_STOP.load(Ordering::Relaxed) {
        if !no_browser {
            #[cfg(windows)]
            {
                use std::os::windows::process::CommandExt;
                let _ = Command::new("cmd")
                    .args(["/C", "start", "", &url])
                    .creation_flags(0x0800_0000)
                    .spawn();
            }
            #[cfg(target_os = "macos")]
            {
                let _ = Command::new("open").arg(&url).spawn();
            }
            #[cfg(all(unix, not(target_os = "macos")))]
            {
                let _ = Command::new("xdg-open").arg(&url).spawn();
            }
        }
        // Zero-wakeup wait: srv_thread blocks in poll(-1) until signal or /api/shutdown
    }

    // If running headless/browser-only, wait for server thread to exit on signal or /api/shutdown.
    // If native window just exited, stop FFmpeg and mute SDR TX FIRST so a stuck browse dialog
    // in a server worker can never prevent RF TX mute on exit!
    let mut srv_handle = Some(srv_thread);
    if !ran_window {
        if let Some(h) = srv_handle.take() {
            let _ = h.join();
        }
    }

    let (was_streaming, arm_tx, sdr_ip, sdr_tok, vdev) = {
        let s = engine.state.lock().unwrap();
        (
            s.mode == "streaming",
            s.cfg.arm_sdr_tx,
            s.cfg.sdr_ip.clone(),
            s.cfg.sdr_token.clone(),
            s.cfg.video_dev.clone(),
        )
    };
    engine.shutdown_bg();
    if !skip_exit_mute() && (was_streaming || arm_tx) && !sdr_ip.is_empty() && is_safe_host(&sdr_ip) {
        sdr_http_request(&sdr_ip, 8089, "/api/tx/stop", "POST", "{}", 1500, &sdr_tok);
    }
    if ran_window && !skip_exit_sleep() {
        cam_ctrl::sleep_if_obsbot(&vdev);
    }
    if let Some(h) = srv_handle.take() {
        // Give HTTP workers a brief grace window to finish cleanly without hanging on open OS dialogs
        let (tx, rx) = std::sync::mpsc::channel();
        thread::spawn(move || {
            let _ = h.join();
            let _ = tx.send(());
        });
        let _ = rx.recv_timeout(Duration::from_millis(800));
    }

    let rc = srv_rc.load(Ordering::Relaxed);
    if rc != 0 {
        eprintln!("[dvbt-cam-rs] Could not bind 127.0.0.1:{} (rc={})", port, rc);
        return ExitCode::from((rc & 0xFF) as u8);
    }
    println!("[dvbt-cam-rs] Stopped cleanly.");
    ExitCode::SUCCESS
}

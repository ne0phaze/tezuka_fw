#!/usr/bin/env python3
"""
Tezuka LibreSDR Low-Latency USB Webcam Studio (`sw/dvbt_cam.py`)

A lightweight, zero-dependency (Python 3 stdlib + ffmpeg) local web app that:
  - Auto-detects connected USB webcams & microphones (Linux V4L2/ALSA/Pulse, Windows DirectShow, macOS AVFoundation)
  - Shows a live local USB Webcam preview (left) side-by-side with the live DVB-T Repeater Output RX video (right)
  - Streams repeater-compliant, ultra-low-latency H.264 CBR MPEG-TS directly to the LibreSDR's
    lowest-latency inputs: Direct UDP (:5000, pkt_size=1316) or Clock-Locked TCP (:9002),
    completely bypassing RTMP (:1935) and onboard remuxing!
  - Pre-selects 1080p and 720p, flexible frame rates (default 29.97 fps), Low Latency & High Quality
    pre-defaults, and AAC 192 Kbps suggested (with other bitrates supported).

Usage:
  python3 sw/dvbt_cam.py [sdr-ip] [--port 8090] [--no-browser]
"""

import argparse
import base64
import hashlib
import http.client
import http.server
import json
import os
import platform
import re
import select
import shutil
import signal
import socket
import socketserver
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import webbrowser

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import obsbot_ctrl

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB_DIR = os.path.join(ROOT_DIR, "web")
CONFIG_PATH = os.path.join(os.path.expanduser("~"), ".config", "dvbt_cam.json")
CLOCK_FILE = os.path.join(tempfile.gettempdir(), "dvbt_cam_clock.txt")
BAR_FILE = os.path.join(tempfile.gettempdir(), "dvbt_cam_bar.txt")
PING_FILE = os.path.join(tempfile.gettempdir(), "dvbt_cam_ping.txt")


def encode_optical_bar(now_sec: float) -> str:
    """Encode 10ms wall-clock (14 bits) + 4-bit XOR checksum as 18 monospace block chars."""
    t10 = int(now_sec * 100.0) & 0x3FFF
    chk = ((t10 ^ (t10 >> 4) ^ (t10 >> 8) ^ (t10 >> 12)) ^ 0x5) & 0xF
    bits18 = (t10 << 4) | chk
    return "".join("\u2588" if ((bits18 >> (17 - i)) & 1) else " " for i in range(18))


def ff_filter_path(path: str) -> str:
    """Escape a filesystem path for single-quoted FFmpeg filter options (2-pass graphparser + av_opt)."""
    return path.replace("\\", "/").replace(":", "\\:")


_WIN_SUBPROC_KW = (
    {"creationflags": subprocess.CREATE_NO_WINDOW}
    if (platform.system() == "Windows" and hasattr(subprocess, "CREATE_NO_WINDOW"))
    else {}
)

DEFAULT_CFG = {
    "sdr_ip": "",
    "sdr_token": "",
    "sdr_user": "",
    "video_dev": "",
    "audio_dev": "",
    "width": 1920,
    "height": 1080,
    "fps": "30",
    "profile": "high_quality",  # "high_quality" | "low_latency"
    "encoder": "auto",          # "auto" | "nvenc" | "x264"
    "channel": "2m_23",         # legacy key (migrated to bw_mhz/fec_rate/gi_sel)
    "bw_mhz": 2.0,              # 1, 1.7, 2, 3, 4, 5, 6, 7, 8 MHz
    "fec_rate": "2/3",          # "1/2" | "2/3" | "3/4" | "5/6" | "7/8"
    "gi_sel": 0,                # 0=1/32, 1=1/16, 2=1/8, 3=1/4
    "modulation": "QPSK",       # "QPSK" (FPGA v4/v5) | "16QAM" | "64QAM" (FPGA v5)
    "tx_freq_mhz": 0.0,         # Unset until user enters a frequency or picks a preset pill
    "tx_presets": [],           # User-saved TX preset pills (synced with SDR /api/presets)
    "tx_rf_port": 1,            # 1=TX1 | 2=TX2 (FPGA RF port select)
    "rx_rf_port": 1,            # 1=RX1 | 2=RX2 (FPGA RF port select)
    "transport": "udp",         # "udp" (:5000 lowest latency) | "tcp" (:9002 zero-drop clock-locked)
    "vbitrate_kbps": 1350,
    "abitrate_kbps": 192,
    "audio_denoise": False,
    "audio_dynrange": False,
    "arm_sdr_tx": True,
    "preview_pct": 0,
    "latency_overlay": False,   # Burn live HH:MM:SS.mmm clock + neon-green auto-ping marker onto video
    "rx_low_latency": False,    # Experimental zero-buffer WebCodecs H.264 RX player (video-only)
    "debug_log": False,         # Opt-in continuous event/error log to user-selected debug_log_dir
    "debug_log_dir": "",        # User-chosen local directory (stored in browser config; empty = RAM-only)
}

VALID_BWS = (1.0, 1.7, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0)
FEC_RATIOS = {"1/2": (1, 2), "2/3": (2, 3), "3/4": (3, 4), "5/6": (5, 6), "7/8": (7, 8)}
GI_DENS = (32, 16, 8, 4)
GI_STR_TO_SEL = {"1/32": 0, "1/16": 1, "1/8": 2, "1/4": 3}
MOD_BITS = {"QPSK": 2, "16QAM": 4, "64QAM": 6}

CHANNEL_PRESETS = {
    "2m_23": {"label": "2 MHz · FEC 2/3 (2.011 Mbps mux)", "bw": 2.0, "fec": "2/3", "gi_sel": 0, "muxrate": 2010695, "def_vb": 1350, "def_ab": 192},
    "2m_12": {"label": "2 MHz · FEC 1/2 (1.508 Mbps mux)", "bw": 2.0, "fec": "1/2", "gi_sel": 0, "muxrate": 1508021, "def_vb": 1150, "def_ab": 128},
}


def normalize_bw_mhz(bw) -> float:
    try:
        v = float(bw)
    except Exception:
        return 2.0
    best = min(VALID_BWS, key=lambda x: abs(x - v))
    return best


def normalize_fec_rate(fec) -> str:
    s = str(fec or "2/3").strip()
    return s if s in FEC_RATIOS else "2/3"


def normalize_gi_sel(gi) -> int:
    if isinstance(gi, str):
        s = gi.strip()
        if s in GI_STR_TO_SEL:
            return GI_STR_TO_SEL[s]
        try:
            gi = int(s)
        except Exception:
            return 0
    try:
        v = int(gi)
    except Exception:
        return 0
    return v if 0 <= v <= 3 else 0


def normalize_modulation(mod) -> str:
    s = str(mod or "QPSK").strip().upper().replace("-", "")
    if s in ("16QAM", "1"):
        return "16QAM"
    if s in ("64QAM", "2"):
        return "64QAM"
    return "QPSK"


def dvbt_muxrate_bps(bw_mhz: float, fec_rate: str, gi_sel: int, modulation: str = "QPSK") -> int:
    """Exact ETSI EN 300 744 net MPEG-TS bitrate (2K QPSK/16-QAM/64-QAM, 1512 data carriers)."""
    bw = normalize_bw_mhz(bw_mhz)
    num, den = FEC_RATIOS[normalize_fec_rate(fec_rate)]
    gi_den = GI_DENS[normalize_gi_sel(gi_sel)]
    bits_per_carrier = MOD_BITS[normalize_modulation(modulation)]
    fs_nom = bw * (8000000.0 / 7.0)
    sym_s = (2048.0 + (2048.0 / gi_den)) / fs_nom
    return int(round((1512.0 * bits_per_carrier / sym_s) * (num / den) * (188.0 / 204.0)))

SAFE_HOST_RE = re.compile(r"^[A-Za-z0-9.\-:]+$")


def load_saved_cfg():
    cfg = dict(DEFAULT_CFG)
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
            if isinstance(data, dict):
                cfg.update({k: v for k, v in data.items() if k in DEFAULT_CFG})
                # Smoothly migrate legacy saved configs that only had "channel"
                if "bw_mhz" not in data and "fec_rate" not in data and data.get("channel") in CHANNEL_PRESETS:
                    ch = CHANNEL_PRESETS[data["channel"]]
                    cfg["bw_mhz"] = ch["bw"]
                    cfg["fec_rate"] = ch["fec"]
                    cfg["gi_sel"] = ch["gi_sel"]
    except Exception:
        pass
    cfg["bw_mhz"] = normalize_bw_mhz(cfg.get("bw_mhz", 2.0))
    cfg["fec_rate"] = normalize_fec_rate(cfg.get("fec_rate", "2/3"))
    cfg["gi_sel"] = normalize_gi_sel(cfg.get("gi_sel", 0))
    cfg["modulation"] = normalize_modulation(cfg.get("modulation", "QPSK"))
    return cfg


def save_cfg(cfg):
    try:
        os.makedirs(os.path.dirname(CONFIG_PATH), exist_ok=True)
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
    except Exception:
        pass


def detect_devices():
    """Detect connected USB webcams/capture devices and microphones across Linux/Windows/macOS."""
    sysname = platform.system()
    videos = []
    audios = [{"id": "none", "label": "No Audio (Silent AAC Track)"}]

    if sysname == "Linux":
        # 1. Enumerate V4L2 video capture devices (skip metadata-only nodes!)
        name_map = {}
        if shutil.which("v4l2-ctl"):
            try:
                out = subprocess.run(["v4l2-ctl", "--list-devices"], capture_output=True, text=True, timeout=3).stdout
                cur_name = ""
                for line in out.splitlines():
                    if line and not line.startswith("\t") and not line.startswith(" "):
                        cur_name = line.rstrip(":").strip()
                    elif line.strip().startswith("/dev/video"):
                        name_map[line.strip()] = cur_name
            except Exception:
                pass
        for idx in range(16):
            dev = f"/dev/video{idx}"
            if not os.path.exists(dev):
                continue
            is_cap = True
            has_mjpg = False
            if shutil.which("v4l2-ctl"):
                try:
                    info = subprocess.run(["v4l2-ctl", "-d", dev, "--all"], capture_output=True, text=True, timeout=2).stdout
                    m = re.search(r"Device Caps\s*:\s*0x[0-9a-fA-F]+\n((?:\t\t.+\n)+)", info)
                    if m and "Video Capture" not in m.group(1):
                        is_cap = False
                    fmts = subprocess.run(["v4l2-ctl", "-d", dev, "--list-formats"], capture_output=True, text=True, timeout=2).stdout
                    if "MJPG" in fmts:
                        has_mjpg = True
                except Exception:
                    pass
            if is_cap:
                base_lbl = name_map.get(dev, f"Camera {dev}")
                videos.append({"id": dev, "label": f"{base_lbl} ({dev})", "mjpeg": has_mjpg})

        # 2. Enumerate PulseAudio / PipeWire sources first (with human-readable Descriptions), then ALSA capture cards
        if shutil.which("pactl"):
            try:
                p_full = subprocess.run(["pactl", "list", "sources"], capture_output=True, text=True, timeout=2)
                if p_full.returncode == 0 and p_full.stdout.strip():
                    audios.append({"id": "pulse:default", "label": "System Default Microphone (Pulse/PipeWire)"})
                    cur_name, cur_desc = None, None
                    def _flush_pa(n, d):
                        if n and ".monitor" not in n:
                            lbl = d.strip() if d else n
                            audios.append({"id": f"pulse:{n}", "label": f"Mic: {lbl}"})
                    for line in p_full.stdout.splitlines():
                        s = line.strip()
                        if s.startswith("Source #"):
                            _flush_pa(cur_name, cur_desc)
                            cur_name, cur_desc = None, None
                        elif s.startswith("Name:"):
                            cur_name = s.split(":", 1)[1].strip()
                        elif s.startswith("Description:"):
                            cur_desc = s.split(":", 1)[1].strip()
                    _flush_pa(cur_name, cur_desc)
                else:
                    p = subprocess.run(["pactl", "list", "short", "sources"], capture_output=True, text=True, timeout=2)
                    if p.returncode == 0:
                        audios.append({"id": "pulse:default", "label": "System Default Microphone (Pulse/PipeWire)"})
                        for line in p.stdout.splitlines():
                            parts = line.split("\t")
                            if len(parts) >= 2 and ".monitor" not in parts[1]:
                                audios.append({"id": f"pulse:{parts[1]}", "label": f"Mic: {parts[1]}"})
            except Exception:
                pass
        if shutil.which("arecord"):
            try:
                out = subprocess.run(["arecord", "-l"], capture_output=True, text=True, timeout=2).stdout
                for line in out.splitlines():
                    m = re.match(r"^card\s+(\d+):\s+([^\[]+)\[([^\]]+)\],\s+device\s+(\d+):\s+([^\[]+)\[([^\]]+)\]", line)
                    if m:
                        cnum, _, cname, dnum, _, dname = m.groups()
                        audios.append({
                            "id": f"alsa:plughw:{cnum},{dnum}",
                            "label": f"ALSA: {cname.strip()} — {dname.strip()} (hw:{cnum},{dnum})",
                        })
            except Exception:
                pass

    elif sysname == "Windows":
        if shutil.which("ffmpeg"):
            try:
                p = subprocess.run(
                    ["ffmpeg", "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
                    capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=8,
                    **_WIN_SUBPROC_KW,
                )
                section = None
                seen_v, seen_a = set(), set()
                for line in (p.stderr or "").splitlines():
                    if "Alternative name" in line:
                        continue
                    if "DirectShow video devices" in line:
                        section = "video"
                        continue
                    if "DirectShow audio devices" in line:
                        section = "audio"
                        continue
                    # FFmpeg 6/7/8 format: "Device Name" (video|audio|video, audio|audio, video)
                    m = re.search(r'"([^"]+)"\s+\(([^)]+)\)', line)
                    if m:
                        name = m.group(1)
                        tags = [t.strip().lower() for t in m.group(2).split(",")]
                        kinds = [t for t in tags if t in ("video", "audio")]
                        if not kinds:
                            continue
                    else:
                        # Older FFmpeg 4/5 format under section headers
                        m2 = re.search(r'"([^"]+)"', line)
                        if not m2 or section not in ("video", "audio"):
                            continue
                        name, kinds = m2.group(1), [section]
                    if "video" in kinds and name not in seen_v:
                        seen_v.add(name)
                        has_mjpg = False
                        try:
                            po = subprocess.run(
                                ["ffmpeg", "-hide_banner", "-list_options", "true", "-f", "dshow", "-i", f"video={name}"],
                                capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=4,
                                **_WIN_SUBPROC_KW,
                            )
                            has_mjpg = ("vcodec=mjpeg" in (po.stderr or "").lower())
                        except Exception:
                            has_mjpg = False
                        videos.append({"id": name, "label": name, "mjpeg": has_mjpg})
                    if "audio" in kinds and name not in seen_a:
                        seen_a.add(name)
                        audios.append({"id": f"dshow:{name}", "label": name})
                # Put physical webcams ahead of virtual cameras (DroidCam, OBS Virtual, etc.)
                _virt_kw = ("droidcam", "virtual", "snap camera", "manycam", "ndi ", "screen")
                videos.sort(key=lambda d: (1 if any(k in d["label"].lower() for k in _virt_kw) else 0, 0 if "obsbot" in d["label"].lower() else 1))
            except Exception:
                pass

    elif sysname == "Darwin":
        if shutil.which("ffmpeg"):
            try:
                p = subprocess.run(
                    ["ffmpeg", "-hide_banner", "-list_devices", "true", "-f", "avfoundation", "-i", ""],
                    capture_output=True, text=True, timeout=5,
                )
                mode = None
                cams, screens = [], []
                for line in p.stderr.splitlines():
                    if "AVFoundation video devices" in line:
                        mode = "video"
                    elif "AVFoundation audio devices" in line:
                        mode = "audio"
                    else:
                        m = re.search(r"\[(\d+)\]\s+(.+)$", line)
                        if m and mode == "video":
                            idx_s, label = m.group(1), m.group(2).strip()
                            entry = {"id": idx_s, "label": label, "mjpeg": False}
                            if "capture screen" in label.lower():
                                screens.append(entry)
                            else:
                                cams.append(entry)
                        elif m and mode == "audio":
                            audios.append({"id": f"avf:{m.group(1)}", "label": m.group(2).strip()})
                # Put physical webcams ahead of "Capture screen" entries
                videos.extend(cams + screens)
            except Exception:
                pass

    backend = {"Linux": "Linux V4L2", "Windows": "Windows DirectShow", "Darwin": "macOS AVFoundation"}.get(sysname, sysname)
    return {"os": sysname, "backend": backend, "videos": videos, "audios": audios}


def probe_hw_encoders():
    """Check whether NVIDIA h264_nvenc or macOS h264_videotoolbox actually initializes on this host."""
    if not shutil.which("ffmpeg"):
        return False, False, "", "ffmpeg not found", []
    gpu_name = ""
    if shutil.which("nvidia-smi"):
        try:
            out = subprocess.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"],
                                 capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=3,
                                 **_WIN_SUBPROC_KW).stdout.strip()
            if out:
                gpu_name = out.splitlines()[0].strip()
        except Exception:
            pass
    nvenc_ok = False
    vt_ok = False
    nvenc_err = ""
    nvenc_extra = []
    if platform.system() == "Darwin":
        try:
            r = subprocess.run(
                ["ffmpeg", "-hide_banner", "-loglevel", "error",
                 "-f", "lavfi", "-i", "color=c=black:s=256x144:r=30:d=0.1",
                 "-c:v", "h264_videotoolbox", "-f", "null", "-"],
                capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=5,
            )
            vt_ok = (r.returncode == 0)
            if vt_ok and not gpu_name:
                gpu_name = "Apple VideoToolbox"
        except Exception:
            pass
    else:
        # Probe strictest NVENC CBR flags first (-cbr true -strict_gop 1 on FFmpeg 6/7),
        # falling back cleanly if a newer FFmpeg build drops -cbr.
        candidates = (
            ["-cbr", "true", "-strict_gop", "1"],
            ["-cbr", "true"],
            ["-strict_gop", "1"],
            [],
        )
        for extra in candidates:
            try:
                r = subprocess.run(
                    ["ffmpeg", "-hide_banner", "-loglevel", "error",
                     "-f", "lavfi", "-i", "color=c=black:s=1920x1080:r=30:d=0.1",
                     "-c:v", "h264_nvenc", "-profile:v", "baseline", "-level:v", "4.0",
                     "-preset", "p1", "-tune", "ull",
                     "-rc", "cbr", *extra, "-zerolatency", "1", "-delay", "0",
                     "-bf", "0", "-no-scenecut", "1", "-aud", "1",
                     "-b:v", "1350k", "-minrate", "1350k", "-maxrate", "1350k", "-bufsize", "270k",
                     "-f", "null", "-"],
                    capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=6,
                    **_WIN_SUBPROC_KW,
                )
                if r.returncode == 0:
                    nvenc_ok = True
                    nvenc_extra = list(extra)
                    nvenc_err = ""
                    break
                nvenc_err = (r.stderr or "").strip()
            except Exception as e:
                nvenc_err = str(e)
    return nvenc_ok, vt_ok, gpu_name, nvenc_err, nvenc_extra


def probe_ffmpeg_input_tqs():
    """Return True if this ffmpeg build accepts -thread_queue_size as an input option (removed in FFmpeg 8.1+)."""
    if not shutil.which("ffmpeg"):
        return False
    try:
        r = subprocess.run(
            ["ffmpeg", "-hide_banner", "-loglevel", "error",
             "-thread_queue_size", "64", "-f", "lavfi", "-i", "color=c=black:s=64x64:d=0.01",
             "-f", "null", "-"],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=4,
            **_WIN_SUBPROC_KW,
        )
        return r.returncode == 0
    except Exception:
        return False


class CamEngine:
    """Manages a single ffmpeg process for either preview-only or live SDR streaming + preview."""

    def __init__(self, initial_cfg):
        self.lock = threading.Lock()
        self.cfg = dict(initial_cfg)
        self.devices = detect_devices()
        self.input_tqs_ok = probe_ffmpeg_input_tqs()
        self.nvenc_ok, self.vt_ok, self.gpu_name, self.nvenc_probe_err, self.nvenc_extra = probe_hw_encoders()
        self.active_encoder = ""
        self._reconcile_devices_locked()

        self.proc = None
        self.mode = "idle"      # "idle" | "preview" | "streaming"
        self.started_at = 0.0
        self.last_error = ""
        self.stats_line = ""
        self.cmd_str = ""
        self.stderr_log = []
        self.latest_jpeg = None
        self.frame_cond = threading.Condition()
        self.frame_seq = 0
        self.ping_until = 0.0
        self.last_ping_sent_ms = 0
        self.ping_history = []
        self.live_log = []
        self._live_log_lock = threading.Lock()
        self._last_stats_log_ts = 0.0
        self._stream_used_nvenc = False
        self._stream_fallback_tried = False
        self._stream_got_frames = 0
        self.boot_id = f"{os.getpid()}_{int(time.time() * 1000)}"
        self.last_client_seen = 0.0
        self._init_overlay_files()
        self.log_event(
            "INIT",
            f"os={platform.platform()} cpu={os.cpu_count()} gpu={self.gpu_name or 'none'} "
            f"nvenc_ok={self.nvenc_ok} nvenc_extra={' '.join(self.nvenc_extra) or 'none'} "
            f"input_tqs={self.input_tqs_ok} "
            f"videos={len(self.devices.get('videos', []))} "
            f"audios={max(0, len(self.devices.get('audios', [])) - 1)}",
        )
        if self.nvenc_probe_err and self.gpu_name:
            self.log_event("NVENC", self.nvenc_probe_err.replace("\n", " | "))
        self._hb_wake = threading.Event()
        threading.Thread(target=self._overlay_clock_loop, daemon=True).start()
        threading.Thread(target=self._tx_heartbeat_loop, daemon=True).start()

    def log_event(self, cat: str, msg: str):
        now = time.time()
        lt = time.localtime(now)
        ms = int((now - int(now)) * 1000)
        sdr_ip = str(self.cfg.get("sdr_ip", "")).strip()
        clean = str(msg or "").replace("\r", " ").replace("\n", " | ").strip()
        if sdr_ip and len(sdr_ip) >= 4:
            clean = clean.replace(sdr_ip, "<sdr-ip>")
        line = f"[{lt.tm_year:04d}-{lt.tm_mon:02d}-{lt.tm_mday:02d} {lt.tm_hour:02d}:{lt.tm_min:02d}:{lt.tm_sec:02d}.{ms:03d}] [{cat}] {clean}"
        with self._live_log_lock:
            self.live_log.append(line)
            if len(self.live_log) > 100:
                del self.live_log[:-100]
            log_dir = str(self.cfg.get("debug_log_dir") or "").strip()
            if self.cfg.get("debug_log", False) and log_dir:
                try:
                    os.makedirs(log_dir, exist_ok=True)
                    live_p = os.path.join(log_dir, "dvbt_cam_live.log")
                    if os.path.exists(live_p) and os.path.getsize(live_p) > 5 * 1024 * 1024:
                        old_p = live_p + ".old"
                        try:
                            if os.path.exists(old_p):
                                os.remove(old_p)
                            os.replace(live_p, old_p)
                        except Exception:
                            pass
                    with open(live_p, "a", encoding="utf-8") as f:
                        f.write(line + "\n")
                        f.flush()
                except Exception:
                    pass

    def clear_live_log(self):
        with self._live_log_lock:
            self.live_log.clear()
        self.log_event("DEBUG", "Live log cleared by user")

    def _reconcile_devices_locked(self):
        vids = [d["id"] for d in self.devices.get("videos", [])]
        auds = [d["id"] for d in self.devices.get("audios", [])]
        if (not self.cfg.get("video_dev") or self.cfg["video_dev"] not in vids) and vids:
            self.cfg["video_dev"] = vids[0]
        if not self.cfg.get("audio_dev") or self.cfg["audio_dev"] not in auds:
            self.cfg["audio_dev"] = auds[1] if len(auds) > 1 else "none"

    def _atomic_write(self, path, text, fixed_bytes=0):
        bdata = text.encode("utf-8")
        if fixed_bytes > 0 and len(bdata) < fixed_bytes:
            bdata = bdata + b" " * (fixed_bytes - len(bdata))
        if platform.system() == "Windows":
            # On Windows, os.replace() requires DELETE access which conflicts with FFmpeg's
            # av_file_map (FILE_SHARE_READ|FILE_SHARE_WRITE, no FILE_SHARE_DELETE) -> EACCES!
            # In-place r+b overwrite of fixed-size files uses FILE_SHARE_READ|WRITE and never locks out FFmpeg.
            try:
                if os.path.exists(path):
                    with open(path, "r+b") as f:
                        f.seek(0)
                        f.write(bdata)
                        if fixed_bytes <= 0:
                            f.truncate()
                        f.flush()
                    return
                with open(path, "wb") as f:
                    f.write(bdata)
                    f.flush()
            except Exception:
                pass
            return
        tmp = path + ".tmp"
        try:
            with open(tmp, "wb") as f:
                f.write(bdata)
            os.replace(tmp, path)
        except Exception:
            pass

    def _init_overlay_files(self):
        self._atomic_write(CLOCK_FILE, "TX 0000-00-00 00:00:00.000", fixed_bytes=26)
        self._atomic_write(BAR_FILE, encode_optical_bar(time.time()), fixed_bytes=54)
        self._atomic_write(PING_FILE, " ", fixed_bytes=0)

    def _overlay_clock_loop(self):
        last_ping_txt = " "
        while True:
            now = time.time()
            if self.mode == "streaming" and self.cfg.get("latency_overlay"):
                lt = time.localtime(now)
                ms = int((now - int(now)) * 1000)
                self._atomic_write(
                    CLOCK_FILE,
                    f"TX {lt.tm_year:04d}-{lt.tm_mon:02d}-{lt.tm_mday:02d} {lt.tm_hour:02d}:{lt.tm_min:02d}:{lt.tm_sec:02d}.{ms:03d}",
                    fixed_bytes=26,
                )
                self._atomic_write(BAR_FILE, encode_optical_bar(now), fixed_bytes=54)
                ping_txt = "PING" if now < self.ping_until else " "
                if ping_txt != last_ping_txt:
                    self._atomic_write(PING_FILE, ping_txt, fixed_bytes=0)
                    last_ping_txt = ping_txt
                time.sleep(0.033)
            else:
                time.sleep(0.15)

    def _tx_heartbeat_loop(self):
        while True:
            with self.lock:
                streaming = (self.mode == "streaming")
                sdr_ip = str(self.cfg.get("sdr_ip", "")).strip()
                sdr_tok = str(self.cfg.get("sdr_token", "")).strip()
            if streaming and sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                try:
                    sdr_request(sdr_ip, 8089, "/api/tx/heartbeat", method="POST", body={}, timeout=1.5, token=sdr_tok)
                except Exception:
                    pass
                self._hb_wake.wait(1.5)
                self._hb_wake.clear()
            else:
                self._hb_wake.wait(0.5)
                self._hb_wake.clear()

    def trigger_ping(self):
        now = time.time()
        sent_ms = int(round(now * 1000.0))
        with self.lock:
            self.last_ping_sent_ms = sent_ms
            self.ping_until = now + 0.55
        self._atomic_write(PING_FILE, "PING", fixed_bytes=0)
        return sent_ms

    def refresh_devices(self):
        devs = detect_devices()
        with self.lock:
            self.devices = devs
            self._reconcile_devices_locked()
        return devs

    def _stop_proc_locked(self):
        proc = self.proc
        self.proc = None
        self.mode = "idle"
        self.started_at = 0.0
        if proc and proc.poll() is None:
            # Ask ffmpeg to quit gracefully via stdin 'q' first so Windows DirectShow
            # (dshow) tears down its capture filter graph and releases the camera cleanly!
            try:
                if proc.stdin:
                    proc.stdin.write(b"q\n")
                    proc.stdin.flush()
                    proc.stdin.close()
            except Exception:
                pass
            try:
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.terminate()
                    proc.wait(timeout=1.0)
                except Exception:
                    try:
                        proc.kill()
                        proc.wait(timeout=0.5)
                    except Exception:
                        pass
        if proc:
            for stream in (proc.stdin, proc.stdout, proc.stderr):
                if stream:
                    try:
                        stream.close()
                    except Exception:
                        pass

    def stop(self):
        with self.lock:
            self._stop_proc_locked()
            self.stats_line = ""

    def _build_capture_inputs(self, cfg, with_audio):
        sysname = platform.system()
        w = max(160, min(3840, int(cfg["width"])))
        h = max(120, min(2160, int(cfg["height"])))
        raw_fps = str(cfg.get("fps", "30"))
        # Always capture at integer 30 on hardware (universal webcam support) when "30" or "29.97" selected
        cap_fps = "30" if raw_fps in ("30", "29.97") else raw_fps
        vdev = str(cfg["video_dev"])
        adev = str(cfg["audio_dev"])

        # Determine if V4L2 device supports MJPEG (required for 720p/1080p on almost all USB webcams)
        use_mjpeg = True
        for d in self.devices.get("videos", []):
            if d["id"] == vdev:
                use_mjpeg = d.get("mjpeg", True)
                break

        # USB MJPEG webcams (Linux V4L2 & Windows DirectShow) typically only advertise 1920x1080
        # and 1280x720 in MJPEG (never 854x480 or arbitrary custom sizes); capture at a native
        # 16:9 HD mode and let FFmpeg's filter graph scale down cleanly to the requested WxH.
        cap_w, cap_h = w, h
        if use_mjpeg and (cap_w, cap_h) not in ((1920, 1080), (1280, 720)):
            cap_w, cap_h = (1920, 1080) if (w > 1280 or h > 720) else (1280, 720)

        args = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning", "-stats",
            "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
            "-err_detect", "ignore_err",
            "-probesize", "1M", "-analyzeduration", "150000",
        ]

        tqs = ["-thread_queue_size", "64"] if self.input_tqs_ok else []
        audio_map = "1:a:0"
        if sysname == "Linux":
            args += [*tqs, "-f", "v4l2"]
            if use_mjpeg:
                args += ["-input_format", "mjpeg"]
            args += ["-video_size", f"{cap_w}x{cap_h}", "-framerate", cap_fps, "-i", vdev]
            if with_audio:
                if adev.startswith("pulse:"):
                    args += [*tqs, "-f", "pulse", "-ar", "48000", "-ac", "2", "-i", adev[6:]]
                elif adev.startswith("alsa:"):
                    args += [*tqs, "-f", "alsa", "-ar", "48000", "-ac", "2", "-i", adev[5:]]
                else:
                    args += ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
        elif sysname == "Windows":
            args += [*tqs, "-f", "dshow"]
            if use_mjpeg:
                args += ["-vcodec", "mjpeg"]
            args += ["-video_size", f"{cap_w}x{cap_h}", "-framerate", cap_fps, "-rtbufsize", "100M",
                     "-i", f"video={vdev}"]
            if with_audio:
                if adev.startswith("dshow:"):
                    # DirectShow defaults to 500 ms audio buffer! 20 ms keeps latency low and prevents burst/dts<pcr drops.
                    # Open mic in native DirectShow format; output AAC encoder resamples to 48 kHz stereo cleanly.
                    args += [*tqs, "-f", "dshow", "-audio_buffer_size", "20", "-i", f"audio={adev[6:]}"]
                else:
                    args += ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
        elif sysname == "Darwin":
            av_a = adev[4:] if (with_audio and adev.startswith("avf:")) else "none"
            args += [*tqs, "-f", "avfoundation", "-pixel_format", "nv12",
                     "-video_size", f"{cap_w}x{cap_h}", "-framerate", cap_fps, "-i", f"{vdev}:{av_a}"]
            if with_audio:
                if av_a != "none":
                    audio_map = "0:a:0"
                else:
                    args += ["-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]

        return args, audio_map

    def start_preview(self, cfg_override=None):
        with self.lock:
            is_auto = bool(cfg_override and cfg_override.get("auto"))
            if is_auto and self.mode in ("streaming", "preview") and self.proc and self.proc.poll() is None:
                return True
            if cfg_override:
                clean_ov = {k: v for k, v in cfg_override.items() if k in DEFAULT_CFG}
                if clean_ov:
                    self.cfg.update(clean_ov)
                    save_cfg(self.cfg)
            if not self.cfg.get("video_dev"):
                self.last_error = "No USB webcam selected or detected."
                return False
            self._stop_proc_locked()
            self.last_error = ""
            obsbot_ctrl.ensure_awake(str(self.cfg.get("video_dev", "")))
            cmd, _ = self._build_capture_inputs(self.cfg, with_audio=False)
            cmd += [
                "-vf", "scale=640:-2",
                "-r", "20",
                "-c:v", "mjpeg", "-q:v", "7", "-flush_packets", "1",
                "-f", "image2pipe", "pipe:1",
            ]
            return self._spawn_locked(cmd, "preview")

    def start_stream(self, cfg_override=None, force_sw=False):
        with self.lock:
            if cfg_override:
                self.cfg.update(cfg_override)
                save_cfg(self.cfg)
            sdr_ip = str(self.cfg.get("sdr_ip", "")).strip()
            if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
                self.last_error = "Enter a valid LibreSDR IP address first."
                return False
            if not self.cfg.get("video_dev"):
                self.last_error = "No USB webcam selected or detected."
                return False

            bw_mhz = normalize_bw_mhz(self.cfg.get("bw_mhz", 2.0))
            fec_rate = normalize_fec_rate(self.cfg.get("fec_rate", "2/3"))
            gi_sel = normalize_gi_sel(self.cfg.get("gi_sel", 0))
            modulation = normalize_modulation(self.cfg.get("modulation", "QPSK"))
            self.cfg["bw_mhz"] = bw_mhz
            self.cfg["fec_rate"] = fec_rate
            self.cfg["gi_sel"] = gi_sel
            self.cfg["modulation"] = modulation
            muxrate = dvbt_muxrate_bps(bw_mhz, fec_rate, gi_sel, modulation)
            vb = max(250, min(24000, int(self.cfg.get("vbitrate_kbps", 1350))))
            ab = max(32, min(320, int(self.cfg.get("abitrate_kbps", 192))))
            h264_lvl = "4.1" if vb > 14000 else "4.0"
            fps_str = str(self.cfg.get("fps", "30"))
            is_ntsc30 = fps_str in ("30", "29.97")
            fps_val = (30000.0 / 1001.0) if is_ntsc30 else float(fps_str)
            gop = max(12, int(round(fps_val)))  # 1-second keyframe interval
            is_low_lat = (self.cfg.get("profile", "high_quality") == "low_latency")
            transport = self.cfg.get("transport", "udp")

            # Strict repeater-compliant single-slice H.264 CBR encoding.
            # Prefer NVIDIA NVENC hardware ASIC when available (<4 ms encode, 0 frame queue!);
            # otherwise fall back cleanly to libx264 with pinned low-latency threads.
            enc_choice = self.cfg.get("encoder", "auto")
            use_nvenc = (not force_sw) and ((enc_choice == "nvenc") or (enc_choice == "auto" and self.nvenc_ok))
            use_vt = (not force_sw) and ((enc_choice == "videotoolbox") or (enc_choice == "auto" and not use_nvenc and self.vt_ok))
            self._stream_used_nvenc = bool(use_nvenc)
            if not force_sw:
                self._stream_fallback_tried = False
            self._stream_got_frames = 0
            # Tight VBV buffer caps IDR keyframe spikes so muxed CBR MPEG-TS never bursts above -muxrate
            buf_kbps = max(250, int(round(vb * (0.25 if is_low_lat else 0.40))))
            if use_nvenc:
                nv_preset = "p1" if is_low_lat else "p4"
                self.active_encoder = f"NVENC ({self.gpu_name or 'GPU'} · {nv_preset})"
                vcodec_args = [
                    "-c:v", "h264_nvenc", "-profile:v", "baseline", "-level:v", h264_lvl,
                    "-preset", nv_preset, "-tune", "ull",
                    "-rc", "cbr", *self.nvenc_extra, "-zerolatency", "1", "-delay", "0",
                    "-bf", "0", "-g", str(gop), "-no-scenecut", "1", "-aud", "1",
                    "-b:v", f"{vb}k", "-minrate", f"{vb}k", "-maxrate", f"{vb}k", "-bufsize", f"{buf_kbps}k",
                ]
            elif use_vt:
                self.active_encoder = "Apple VideoToolbox (macOS GPU)"
                vcodec_args = [
                    "-c:v", "h264_videotoolbox", "-profile:v", "baseline", "-level:v", h264_lvl,
                    "-realtime", "true", "-allow_sw", "true", "-bf", "0", "-g", str(gop),
                    "-b:v", f"{vb}k", "-maxrate", f"{vb}k", "-bufsize", f"{buf_kbps}k",
                ]
            else:
                preset = "ultrafast" if is_low_lat else "veryfast"
                ncpu = os.cpu_count() or 4
                x264_threads = min(6, max(2, ncpu // 4)) if is_low_lat else min(8, max(4, ncpu // 3))
                lookahead = 0 if is_low_lat else 6
                self.active_encoder = f"x264 (CPU · {preset} · {x264_threads}T)"
                x264_params = (
                    f"nal-hrd=cbr:force-cfr=1:pic-struct=1:aud=1:slices=1:sliced-threads=0:"
                    f"threads={x264_threads}:sync-lookahead=0:bframes=0:rc-lookahead={lookahead}:"
                    f"keyint={gop}:min-keyint={gop}:scenecut=0:"
                    f"vbv-maxrate={vb}:vbv-bufsize={buf_kbps}:repeat-headers=1"
                )
                vcodec_args = [
                    "-c:v", "libx264", "-profile:v", "baseline", "-level:v", h264_lvl,
                    "-preset", preset, "-threads", str(x264_threads),
                    "-b:v", f"{vb}k", "-minrate", f"{vb}k", "-maxrate", f"{vb}k", "-bufsize", f"{buf_kbps}k",
                    "-x264-params", x264_params,
                ]

            # UI displays friendly "30" fps; under the hood emit exact broadcast NTSC 30000/1001 CFR
            out_fps = "30000/1001" if is_ntsc30 else fps_str
            bsf_v = "h264_metadata=tick_rate=60000/1001:fixed_frame_rate_flag=1" if is_ntsc30 else "h264_metadata=fixed_frame_rate_flag=1"

            if transport == "tcp":
                dest_url = f"tcp://{sdr_ip}:9002"
            else:
                # Direct UDP :5000 (7x188 = 1316 B/datagram) with 512 KB send buffer so high-bitrate
                # 16-QAM / 64-QAM IDR keyframe bursts never overflow the kernel UDP socket buffer!
                dest_url = f"udp://{sdr_ip}:5000?pkt_size=1316&buffer_size=524288&overrun_nonfatal=1"

            self._stop_proc_locked()
            self.last_error = ""
            obsbot_ctrl.ensure_awake(str(self.cfg.get("video_dev", "")))
            cmd, audio_map = self._build_capture_inputs(self.cfg, with_audio=True)

            # Single capture -> optional Latency Test clock+ping overlay -> split into [vtx] + [vprev]
            w = max(160, min(3840, int(self.cfg["width"])))
            h = max(120, min(2160, int(self.cfg["height"])))
            overlay_chain = ""
            if self.cfg.get("latency_overlay"):
                font_arg = ""
                chosen_font = ""
                windir = os.environ.get("WINDIR", "C:/Windows").replace("\\", "/")
                for fp in (
                    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
                    "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
                    f"{windir}/Fonts/consolab.ttf",
                    f"{windir}/Fonts/lucon.ttf",
                    "/System/Library/Fonts/Menlo.ttc",
                    "/System/Library/Fonts/Supplemental/Courier New Bold.ttf",
                ):
                    if os.path.exists(fp):
                        chosen_font = fp
                        font_arg = f"fontfile='{ff_filter_path(fp)}':"
                        break
                # Flush top-right TX clock matching the Repeater RX overlay style (black@0.50,
                # right underneath the repeater's 0..6.2% top-right bar) + 20-cell optical timestamp
                # barcode (Cyan anchor | 14-bit 10ms clock + 4-bit checksum | Magenta anchor)
                cf_esc = ff_filter_path(CLOCK_FILE)
                bf_esc = ff_filter_path(BAR_FILE)
                pf_esc = ff_filter_path(PING_FILE)
                tx_fs = max(16, int(round(h * 0.032)))
                tx_pad = max(6, int(round(h * 0.011)))
                tx_y = int(round(h * 0.066))
                bar_fs = max(14, int(round(h * 0.024)))
                bar_y = tx_y + tx_fs + tx_pad * 2 + 2
                # Match actual monospace glyph advance width (Consolas = 0.550, DejaVu/Lucida = 0.602)
                # so the 18 optical barcode cells align flush between the Cyan and Magenta anchors!
                adv = 0.550 if "consola" in chosen_font.lower() else 0.602
                cell_w = max(8, int(round(bar_fs * adv)))
                bar_px_w = int(round(18 * bar_fs * adv))
                bar_h = max(12, bar_fs)
                mag_x = w - cell_w
                txt_x = mag_x - bar_px_w
                cyn_x = max(0, txt_x - cell_w)
                overlay_chain = (
                    f",drawtext={font_arg}textfile='{cf_esc}':reload=1:x=w-tw-{tx_pad}:y={tx_y}:fontsize={tx_fs}:"
                    f"fontcolor=0xEBEBEB@0.96:box=1:boxcolor=black@0.50:boxborderw={tx_pad}"
                    f",drawbox=x={cyn_x}:y={bar_y}:w={w - cyn_x}:h={bar_h}:color=black@1.0:t=fill"
                    f",drawtext={font_arg}textfile='{bf_esc}':reload=1:x={txt_x}:y={bar_y}:fontsize={bar_fs}:"
                    f"fontcolor=white@1.0:box=0"
                    f",drawbox=x={cyn_x}:y={bar_y}:w={cell_w}:h={bar_h}:color=0x00FFFF@1.0:t=fill"
                    f",drawbox=x={mag_x}:y={bar_y}:w={cell_w}:h={bar_h}:color=0xFF00FF@1.0:t=fill"
                    f",drawtext={font_arg}textfile='{pf_esc}':reload=1:x=w-tw-12:y={bar_y + bar_h + 6}:fontsize={tx_fs}:"
                    f"fontcolor=0x00FF00:box=1:boxcolor=0x00FF00@1.0:boxborderw=8"
                )
            fc = f"[0:v]fps={out_fps},scale={w}:{h},format=yuv420p{overlay_chain},split=2[vtx][vp0];[vp0]fps=15,scale=640:-2[vprev]"

            af_parts = []
            if str(self.cfg.get("audio_dev", "none")) != "none":
                if self.cfg.get("audio_denoise"):
                    af_parts.append("highpass=f=80,afftdn=nf=-25:tn=1")
                if self.cfg.get("audio_dynrange"):
                    af_parts.append("acompressor=threshold=-18dB:ratio=3:attack=5:release=120:makeup=4dB,alimiter=limit=-1.5dB:attack=5:release=50:level=false")
            af_args = ["-af", ",".join(af_parts)] if af_parts else []

            cmd += [
                "-filter_complex", fc,
                # Output 1: Direct ultra-low-latency broadcast CBR MPEG-TS to LibreSDR
                "-map", "[vtx]", "-map", audio_map,
                *vcodec_args,
                "-bsf:v", bsf_v,
                *af_args,
                "-c:a", "aac", "-b:a", f"{ab}k", "-ar", "48000", "-ac", "2",
                "-flush_packets", "1",
                "-muxdelay", "0.25", "-muxpreload", "0.25", "-max_interleave_delta", "50000",
                "-f", "mpegts",
                "-mpegts_flags", "+resend_headers",
                "-mpegts_transport_stream_id", "435",
                "-mpegts_original_network_id", "435",
                "-mpegts_service_id", "435",
                "-mpegts_pmt_start_pid", "0x0640",
                "-mpegts_start_pid", "0x0641",
                "-muxrate", str(muxrate),
                "-pcr_period", "20", "-pat_period", "0.08", "-sdt_period", "0.20",
                dest_url,
                # Output 2: Zero-impact local MJPEG preview pipe to browser
                "-map", "[vprev]",
                "-c:v", "mjpeg", "-q:v", "8", "-flush_packets", "1",
                "-f", "image2pipe", "pipe:1",
            ]
            return self._spawn_locked(cmd, "streaming")

    def _spawn_locked(self, cmd, mode):
        self.cmd_str = " ".join(cmd)
        self.log_event("SPAWN", f"mode={mode} enc={self.active_encoder or 'mjpeg'} cmd={self.cmd_str}")
        try:
            proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
                **_WIN_SUBPROC_KW,
            )
        except Exception as e:
            self.last_error = f"Failed to launch ffmpeg: {e}"
            self.mode = "idle"
            self.log_event("ERR", self.last_error)
            return False

        self.proc = proc
        self.mode = mode
        self.started_at = time.time()
        threading.Thread(target=self._read_mjpeg_loop, args=(proc,), daemon=True).start()
        threading.Thread(target=self._read_stderr_loop, args=(proc,), daemon=True).start()
        return True

    def _read_mjpeg_loop(self, proc):
        buf = bytearray()
        try:
            while True:
                chunk = proc.stdout.read(16384)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    soi = buf.find(b"\xff\xd8")
                    if soi < 0:
                        if len(buf) > 131072:
                            buf.clear()
                        break
                    eoi = buf.find(b"\xff\xd9", soi + 2)
                    if eoi < 0:
                        if soi > 0:
                            del buf[:soi]
                        break
                    jpg = bytes(buf[soi:eoi + 2])
                    del buf[:eoi + 2]
                    with self.frame_cond:
                        self.latest_jpeg = jpg
                        self.frame_seq += 1
                        self.frame_cond.notify_all()
        except Exception:
            pass

    def _read_stderr_loop(self, proc):
        try:
            buf = ""
            while True:
                ch = proc.stderr.read(256)
                if not ch:
                    break
                text = ch.decode("utf-8", errors="replace")
                buf += text
                while "\r" in buf or "\n" in buf:
                    idx = min([i for i in (buf.find("\r"), buf.find("\n")) if i >= 0])
                    line = buf[:idx].strip()
                    buf = buf[idx + 1:]
                    if not line:
                        continue
                    with self.lock:
                        if self.proc is proc:
                            self.stderr_log.append(f"[{time.strftime('%H:%M:%S')}] {line}")
                            if len(self.stderr_log) > 120:
                                del self.stderr_log[:-120]
                            if line.startswith("frame="):
                                self.stats_line = line
                                now_s = time.time()
                                if now_s - self._last_stats_log_ts >= 3.0:
                                    self._last_stats_log_ts = now_s
                                    self.log_event("STAT", line)
                                # Clear transient first-frame USB MJPEG init warnings once frames are flowing
                                m_fr = re.search(r"frame=\s*(\d+)", line)
                                if m_fr:
                                    n_fr = int(m_fr.group(1))
                                    self._stream_got_frames = n_fr
                                    if n_fr >= 5:
                                        self.last_error = ""
                            else:
                                self.log_event("FFMPEG", line)
                                if any(k in line.lower() for k in ("error", "invalid", "failed", "cannot", "busy", "refused", "permission", "denied")):
                                    if "Error submitting packet to decoder" not in line:
                                        self.last_error = line
        except Exception:
            pass
        rc = proc.wait()
        do_sw_fallback = False
        with self.lock:
            if self.proc is proc:
                up = (time.time() - self.started_at) if self.started_at else 0.0
                self.log_event("EXIT", f"mode={self.mode} rc={rc} uptime={up:.1f}s last_err={self.last_error}")
                if (
                    rc != 0
                    and self.mode == "streaming"
                    and self.cfg.get("encoder", "auto") == "auto"
                    and self._stream_used_nvenc
                    and not self._stream_fallback_tried
                    and (up < 5.0 or self._stream_got_frames < 5)
                ):
                    self._stream_fallback_tried = True
                    do_sw_fallback = True
                    self.log_event("FALLBACK", f"NVENC failed at startup (rc={rc}, frames={self._stream_got_frames}) — retrying with x264 CPU")
                if rc != 0 and not self.last_error:
                    self.last_error = f"ffmpeg exited (code {rc})"
                self.proc = None
                self.mode = "idle"
                self.started_at = 0.0
        if do_sw_fallback:
            threading.Thread(target=self.start_stream, kwargs={"force_sw": True}, daemon=True).start()

    def status(self):
        with self.lock:
            uptime = (time.time() - self.started_at) if (self.proc and self.started_at) else 0.0
            safe_cfg = {k: v for k, v in self.cfg.items() if k != "sdr_token"}
            safe_cfg["has_sdr_token"] = bool(self.cfg.get("sdr_token"))
            with self._live_log_lock:
                recent_log = list(self.live_log[-40:])
            return {
                "ok": True,
                "boot_id": self.boot_id,
                "client_active": (time.time() - self.last_client_seen) < 6.0,
                "mode": self.mode,
                "started_at": self.started_at,
                "frame_seq": self.frame_seq,
                "uptime_s": round(uptime, 1),
                "stats": self.stats_line,
                "error": self.last_error,
                "cfg": safe_cfg,
                "devices": self.devices,
                "channels": CHANNEL_PRESETS,
                "ffmpeg_ok": bool(shutil.which("ffmpeg")),
                "nvenc_ok": self.nvenc_ok,
                "vt_ok": self.vt_ok,
                "gpu_name": self.gpu_name,
                "active_encoder": self.active_encoder,
                "ping_history": list(self.ping_history[-10:]),
                "live_log": recent_log,
            }

    def save_debug_log(self, client_info=None):
        ts = time.strftime("%Y%m%d_%H%M%S")
        fname = f"dvbt_cam_debug_{ts}.json"
        save_dir = str((client_info or {}).get("save_dir") or "").strip()

        sdr_ip = self.cfg.get("sdr_ip", "").strip()
        sdr_tok = self.cfg.get("sdr_token", "").strip()
        sdr_tx, sdr_rx = None, None
        if sdr_ip and SAFE_HOST_RE.match(sdr_ip):
            try:
                sdr_tx = json.loads(sdr_request(sdr_ip, 8089, "/api/tx/status", timeout=1.5, token=sdr_tok).decode())
            except Exception as e:
                sdr_tx = {"error": str(e)}
            try:
                sdr_rx = json.loads(sdr_request(sdr_ip, 8088, "/api/status", timeout=1.5, token=sdr_tok).decode())
            except Exception as e:
                sdr_rx = {"error": str(e)}

        with self.lock:
            report = {
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "os": platform.platform(),
                "cpu_count": os.cpu_count(),
                "mode": self.mode,
                "uptime_s": round((time.time() - self.started_at) if (self.proc and self.started_at) else 0.0, 2),
                "frame_seq": self.frame_seq,
                "cfg": {k: ("<sdr-ip>" if k == "sdr_ip" and v else ("<redacted>" if k == "sdr_token" and v else v)) for k, v in self.cfg.items()},
                "encoder_probe": {
                    "nvenc_ok": self.nvenc_ok,
                    "vt_ok": self.vt_ok,
                    "gpu_name": self.gpu_name,
                    "active_encoder": self.active_encoder,
                    "nvenc_probe_err": self.nvenc_probe_err,
                },
                "devices": self.devices,
                "ffmpeg_cmd": self.cmd_str.replace(sdr_ip, "<sdr-ip>") if sdr_ip else self.cmd_str,
                "ffmpeg_stats": self.stats_line,
                "last_error": self.last_error,
                "ffmpeg_stderr_tail": list(self.stderr_log[-80:]),
                "sdr_tx_status": sdr_tx,
                "sdr_rx_status": sdr_rx,
                "ping_history": list(self.ping_history[-20:]),
                "browser_metrics": client_info or {},
            }
        written = ""
        if save_dir:
            os.makedirs(save_dir, exist_ok=True)
            fpath = os.path.join(save_dir, fname)
            with open(fpath, "w", encoding="utf-8") as f:
                json.dump(report, f, indent=2)
            written = fpath
        return {"ok": True, "filename": fname, "path": written, "report": report}


def ws_send_frame(sock, opcode: int, payload: bytes) -> None:
    """Send one unmasked RFC 6455 WebSocket frame (server -> client)."""
    n = len(payload)
    b0 = 0x80 | (opcode & 0x0F)
    if n < 126:
        hdr = bytes((b0, n))
    elif n < 65536:
        hdr = struct.pack(">BBH", b0, 126, n)
    else:
        hdr = struct.pack(">BBQ", b0, 127, n)
    sock.sendall(hdr + payload)


class TsH264Demuxer:
    """Zero-dependency streaming MPEG-TS -> H.264 Annex-B Access Unit demuxer for WebCodecs."""

    def __init__(self):
        self.buf = bytearray()
        self.pmt_pid = None
        self.video_pid = None
        self.pes_buf = bytearray()
        self.pes_pts_us = 0
        self.pes_active = False
        self.sps = None
        self.pps = None
        self.last_avcc = b""
        self.got_key = False

    @staticmethod
    def _build_avcc(sps: bytes, pps: bytes) -> bytes:
        """Build ISO/IEC 14496-15 AVCDecoderConfigurationRecord for WebCodecs VideoDecoder.description."""
        return (
            bytes((1, sps[1], sps[2], sps[3], 0xFF, 0xE1))
            + struct.pack(">H", len(sps)) + sps
            + bytes((1,))
            + struct.pack(">H", len(pps)) + pps
        )

    @staticmethod
    def _iter_nals(data: bytes):
        """Yield nal_bytes (without start code) for each Annex-B NAL unit."""
        n = len(data)
        starts = []
        i = 0
        while i + 3 < n:
            idx = data.find(b"\x00\x00\x01", i)
            if idx < 0:
                break
            if idx > 0 and data[idx - 1] == 0:
                starts.append((idx - 1, 4))
            else:
                starts.append((idx, 3))
            i = idx + 3
        for k, (pos, sclen) in enumerate(starts):
            end = starts[k + 1][0] if (k + 1 < len(starts)) else n
            nal = data[pos + sclen:end]
            if nal:
                yield nal

    def _emit_single_au(self, nals, pts_us, events):
        if not nals:
            return
        is_key = False
        slice_nals = []
        for nal in nals:
            ntype = nal[0] & 0x1F
            if ntype == 7:
                self.sps = bytes(nal)
            elif ntype == 8:
                self.pps = bytes(nal)
            elif ntype == 5:
                is_key = True
                slice_nals.append(nal)
            elif ntype == 1:
                slice_nals.append(nal)

        if self.sps and self.pps and len(self.sps) >= 4:
            avcc = self._build_avcc(self.sps, self.pps)
            if avcc != self.last_avcc:
                self.last_avcc = avcc
                codec = f"avc1.{self.sps[1]:02x}{self.sps[2]:02x}{self.sps[3]:02x}"
                events.append(("config", codec, base64.b64encode(avcc).decode("ascii")))
                self.got_key = False

        if not slice_nals or not self.last_avcc:
            return
        if not is_key and not self.got_key:
            return
        if is_key:
            self.got_key = True

        # Pack as 4-byte big-endian length-prefixed AVCC (native WebCodecs format with description=avcC)
        out = bytearray()
        for nal in slice_nals:
            out.extend(struct.pack(">I", len(nal)))
            out.extend(nal)
        events.append(("chunk", is_key, pts_us, bytes(out)))

    def _flush_pes(self, events):
        if not self.pes_active or not self.pes_buf:
            self.pes_buf.clear()
            self.pes_active = False
            return
        raw = bytes(self.pes_buf)
        pts_us = self.pes_pts_us
        self.pes_buf.clear()
        self.pes_active = False

        # Split on AUD (NAL type 9) if multiple frames share one PES packet
        cur_nals = []
        cur_has_slice = False
        for nal in self._iter_nals(raw):
            ntype = nal[0] & 0x1F
            if ntype == 9 and cur_has_slice:
                self._emit_single_au(cur_nals, pts_us, events)
                cur_nals = [nal]
                cur_has_slice = False
            else:
                cur_nals.append(nal)
                if ntype in (1, 5):
                    cur_has_slice = True
        if cur_nals:
            self._emit_single_au(cur_nals, pts_us, events)

    def _parse_pat(self, payload: bytes, pusi: int):
        off = 0
        if pusi:
            if not payload:
                return
            off = 1 + payload[0]
        if off + 8 > len(payload) or payload[off] != 0x00:
            return
        slen = ((payload[off + 1] & 0x0F) << 8) | payload[off + 2]
        end = min(len(payload), off + 3 + slen - 4)
        p = off + 8
        while p + 4 <= end:
            prog = (payload[p] << 8) | payload[p + 1]
            pid = ((payload[p + 2] & 0x1F) << 8) | payload[p + 3]
            if prog != 0 and pid != 0:
                self.pmt_pid = pid
                return
            p += 4

    def _parse_pmt(self, payload: bytes, pusi: int):
        off = 0
        if pusi:
            if not payload:
                return
            off = 1 + payload[0]
        if off + 12 > len(payload) or payload[off] != 0x02:
            return
        slen = ((payload[off + 1] & 0x0F) << 8) | payload[off + 2]
        end = min(len(payload), off + 3 + slen - 4)
        pinfo_len = ((payload[off + 10] & 0x0F) << 8) | payload[off + 11]
        p = off + 12 + pinfo_len
        while p + 5 <= end:
            stype = payload[p]
            epid = ((payload[p + 1] & 0x1F) << 8) | payload[p + 2]
            es_len = ((payload[p + 3] & 0x0F) << 8) | payload[p + 4]
            if stype == 0x1B:  # ITU-T H.264 / AVC
                if self.video_pid != epid:
                    self.video_pid = epid
                    self.pes_buf.clear()
                    self.pes_active = False
                    self.got_key = False
                return
            p += 5 + es_len

    def feed(self, chunk: bytes):
        events = []
        self.buf.extend(chunk)
        mv = self.buf
        pos = 0
        n = len(mv)
        while pos + 188 <= n:
            if mv[pos] != 0x47:
                nxt = mv.find(b"\x47", pos + 1)
                if nxt < 0:
                    pos = n
                    break
                pos = nxt
                continue
            if pos + 376 <= n and mv[pos + 188] != 0x47:
                pos += 1
                continue
            pkt = mv[pos:pos + 188]
            pos += 188

            if pkt[1] & 0x80:  # transport_error_indicator
                continue
            pusi = 1 if (pkt[1] & 0x40) else 0
            pid = ((pkt[1] & 0x1F) << 8) | pkt[2]
            afc = (pkt[3] >> 4) & 0x03
            if afc == 0 or afc == 2:
                continue
            off = 4
            if afc == 3:
                af_len = pkt[4]
                off = 5 + af_len
                if off >= 188:
                    continue
            payload = bytes(pkt[off:])

            if pid == 0x0000:
                self._parse_pat(payload, pusi)
            elif self.pmt_pid is not None and pid == self.pmt_pid:
                self._parse_pmt(payload, pusi)
            elif self.video_pid is not None and pid == self.video_pid:
                if pusi:
                    self._flush_pes(events)
                    if len(payload) >= 9 and payload[0] == 0 and payload[1] == 0 and payload[2] == 1:
                        flags = payload[7]
                        hdr_len = payload[8]
                        pts_us = self.pes_pts_us
                        if (flags & 0x80) and len(payload) >= 14:
                            p0, p1, p2, p3, p4 = payload[9], payload[10], payload[11], payload[12], payload[13]
                            pts90 = (
                                ((p0 & 0x0E) << 29)
                                | (p1 << 22)
                                | ((p2 & 0xFE) << 14)
                                | (p3 << 7)
                                | (p4 >> 1)
                            )
                            pts_us = (pts90 * 1000) // 90
                        data_off = 9 + hdr_len
                        if data_off <= len(payload):
                            self.pes_buf.extend(payload[data_off:])
                            self.pes_pts_us = pts_us
                            self.pes_active = True
                elif self.pes_active:
                    if len(self.pes_buf) < 1024 * 1024:
                        self.pes_buf.extend(payload)

        if pos > 0:
            del self.buf[:pos]
        return events


def sdr_request(sdr_ip, port, path, method="GET", body=None, timeout=2.5, token=""):
    if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
        raise ValueError("Invalid SDR IP")
    url = f"http://{sdr_ip}:{port}{path}"
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {}
    if data is not None:
        headers["Content-Type"] = "application/json"
    if token:
        headers["Authorization"] = f"Bearer {token}"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read()


def make_handler(engine, shutdown_cb=None):
    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass  # keep terminal clean

        def _send_bytes(self, code, ctype, data):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _send_json(self, obj, code=200):
            self._send_bytes(code, "application/json; charset=utf-8", json.dumps(obj).encode("utf-8"))

        def _read_json(self):
            cl = int(self.headers.get("Content-Length", "0") or "0")
            raw = self.rfile.read(cl) if cl > 0 else b"{}"
            try:
                return json.loads(raw.decode("utf-8"))
            except Exception:
                return {}

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if path in ("/", "/index.html", "/webcam.html"):
                engine.last_client_seen = time.time()
                with open(os.path.join(WEB_DIR, "webcam.html"), "rb") as f:
                    self._send_bytes(200, "text/html; charset=utf-8", f.read())
                return
            if path == "/mpegts.js":
                with open(os.path.join(WEB_DIR, "mpegts.js"), "rb") as f:
                    self._send_bytes(200, "application/javascript; charset=utf-8", f.read())
                return
            if path == "/api/status":
                if "probe=1" not in query:
                    engine.last_client_seen = time.time()
                self._send_json(engine.status())
                return
            if path == "/api/devices":
                self._send_json({"ok": True, "devices": engine.refresh_devices()})
                return
            if path == "/api/camctrl/state":
                vdev = engine.cfg.get("video_dev", "")
                self._send_json(obsbot_ctrl.get_camera_state(vdev))
                return
            if path == "/preview.jpg":
                with engine.frame_cond:
                    if engine.latest_jpeg is None:
                        engine.frame_cond.wait(timeout=0.5)
                    jpg = engine.latest_jpeg
                if jpg:
                    self._send_bytes(200, "image/jpeg", jpg)
                else:
                    self._send_bytes(204, "image/jpeg", b"")
                return
            if path == "/preview.mjpg":
                self.close_connection = True
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                last_seq = -1
                try:
                    while True:
                        with engine.frame_cond:
                            if engine.frame_seq == last_seq:
                                engine.frame_cond.wait(timeout=1.0)
                            seq = engine.frame_seq
                            jpg = engine.latest_jpeg
                        if jpg and seq != last_seq:
                            last_seq = seq
                            hdr = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            )
                            self.wfile.write(hdr + jpg + b"\r\n")
                            self.wfile.flush()
                except Exception:
                    pass
                return
            if path == "/proxy/sdr/status":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                out = {"ok": False, "auth_required": False, "auth_user": engine.cfg.get("sdr_user", ""), "rx": None, "tx": None}
                if sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                    try:
                        out["tx"] = json.loads(sdr_request(sdr_ip, 8089, "/api/tx/status", timeout=1.5, token=sdr_tok).decode())
                        out["ok"] = True
                    except urllib.error.HTTPError as he:
                        if he.code == 401:
                            out["auth_required"] = True
                    except Exception:
                        pass
                    try:
                        out["rx"] = json.loads(sdr_request(sdr_ip, 8088, "/api/status", timeout=1.5, token=sdr_tok).decode())
                        out["ok"] = True
                    except urllib.error.HTTPError as he:
                        if he.code == 401:
                            out["auth_required"] = True
                    except Exception:
                        pass
                self._send_json(out)
                return
            if path == "/proxy/rx/stream.ts":
                self.close_connection = True
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
                    self._send_bytes(400, "text/plain", b"No SDR IP configured")
                    return
                conn = None
                headers_sent = False
                try:
                    hdrs = {"Authorization": f"Bearer {sdr_tok}"} if sdr_tok else {}
                    conn = http.client.HTTPConnection(sdr_ip, 8088, timeout=5.0)
                    conn.request("GET", "/stream.ts", headers=hdrs)
                    resp = conn.getresponse()
                    if resp.status != 200:
                        msg = resp.read()
                        self._send_bytes(resp.status, "text/plain", msg or b"Upstream error")
                        return
                    # Use 0.5 s read timeout so idle repeater periods stay open while closed browser tabs are reaped promptly
                    if conn.sock:
                        conn.sock.settimeout(0.5)
                        try:
                            conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        except Exception:
                            pass
                    try:
                        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    except Exception:
                        pass
                    self.send_response(200)
                    self.send_header("Content-Type", "video/mp2t")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    headers_sent = True
                    use_r1 = hasattr(resp, "read1")
                    while True:
                        try:
                            chunk = resp.read1(188 * 14) if use_r1 else resp.read(188 * 7)
                        except socket.timeout:
                            rlist, _, _ = select.select([self.connection], [], [], 0)
                            if rlist:
                                if not self.connection.recv(64):
                                    break
                            continue
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except Exception as e:
                    if not headers_sent:
                        try:
                            self._send_bytes(502, "text/plain", f"RX proxy error: {e}".encode("utf-8"))
                        except Exception:
                            pass
                finally:
                    if conn:
                        try:
                            conn.close()
                        except Exception:
                            pass
                return

            if path == "/ws/rx/h264":
                self.close_connection = True
                ws_key = self.headers.get("Sec-WebSocket-Key", "").strip()
                if not ws_key or self.headers.get("Upgrade", "").lower() != "websocket":
                    self._send_bytes(400, "text/plain", b"WebSocket upgrade required")
                    return
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
                    self._send_bytes(400, "text/plain", b"No SDR IP configured")
                    return
                accept = base64.b64encode(
                    hashlib.sha1((ws_key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode("ascii")).digest()
                ).decode("ascii")
                hs = (
                    "HTTP/1.1 101 Switching Protocols\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
                ).encode("ascii")
                try:
                    self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except Exception:
                    pass
                self.connection.sendall(hs)

                conn = None
                try:
                    hdrs = {"Authorization": f"Bearer {sdr_tok}"} if sdr_tok else {}
                    conn = http.client.HTTPConnection(sdr_ip, 8088, timeout=5.0)
                    conn.request("GET", "/stream.ts", headers=hdrs)
                    resp = conn.getresponse()
                    if resp.status != 200:
                        ws_send_frame(self.connection, 0x1, json.dumps({"type": "error", "error": f"SDR HTTP {resp.status}"}).encode("utf-8"))
                        return
                    if conn.sock:
                        conn.sock.settimeout(0.5)
                        try:
                            conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        except Exception:
                            pass
                    demux = TsH264Demuxer()
                    use_r1 = hasattr(resp, "read1")
                    while True:
                        try:
                            chunk = resp.read1(188 * 14) if use_r1 else resp.read(188 * 7)
                        except socket.timeout:
                            rlist, _, _ = select.select([self.connection], [], [], 0)
                            if rlist:
                                data_c = self.connection.recv(64)
                                if not data_c or (data_c[0] & 0x0F) == 0x08:
                                    break
                            continue
                        if not chunk:
                            break
                        # Drain/check client close frames without blocking
                        rlist, _, _ = select.select([self.connection], [], [], 0)
                        if rlist:
                            data_c = self.connection.recv(128)
                            if not data_c or (data_c[0] & 0x0F) == 0x08:
                                break
                        for ev in demux.feed(chunk):
                            if ev[0] == "config":
                                ws_send_frame(
                                    self.connection, 0x1,
                                    json.dumps({"type": "config", "codec": ev[1], "avcc_b64": ev[2]}).encode("utf-8"),
                                )
                            elif ev[0] == "chunk":
                                _, is_key, pts_us, au = ev
                                pkt_bin = struct.pack(">BQ", 1 if is_key else 0, pts_us & 0xFFFFFFFFFFFFFFFF) + au
                                ws_send_frame(self.connection, 0x2, pkt_bin)
                except Exception:
                    pass
                finally:
                    if conn:
                        try:
                            conn.close()
                        except Exception:
                            pass
                return

            if path == "/api/presets":
                with engine.lock:
                    sdr_ip = str(engine.cfg.get("sdr_ip", "")).strip()
                    sdr_tok = str(engine.cfg.get("sdr_token", "")).strip()
                    local_p = list(engine.cfg.get("tx_presets") or [])
                final_p = local_p
                synced = False
                if sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                    try:
                        raw = sdr_request(sdr_ip, 8089, "/api/presets", method="GET", timeout=1.5, token=sdr_tok)
                        j = json.loads(raw.decode("utf-8", errors="replace"))
                        if j.get("ok") and isinstance(j.get("tx"), list):
                            if j["tx"]:
                                final_p = j["tx"][:24]
                                with engine.lock:
                                    engine.cfg["tx_presets"] = final_p
                                    save_cfg(engine.cfg)
                                synced = True
                            elif local_p:
                                sdr_request(sdr_ip, 8089, "/api/presets", method="POST", body={"tx": local_p}, timeout=1.5, token=sdr_tok)
                                synced = True
                            else:
                                synced = True
                    except Exception:
                        pass
                self._send_json({"ok": True, "tx": final_p, "synced_sdr": synced})
                return

            self._send_bytes(404, "text/plain", b"Not Found")

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            body = self._read_json()

            if path == "/api/presets":
                raw_tx = body.get("tx") if isinstance(body.get("tx"), list) else []
                clean = []
                for p in raw_tx:
                    if not isinstance(p, dict):
                        continue
                    try:
                        f = float(p.get("freq_mhz", 0))
                    except Exception:
                        continue
                    if not (70.0 <= f <= 6000.0):
                        continue
                    clean.append({
                        "label": (str(p.get("label", "")).strip()[:47] or f"{f:.2f} MHz"),
                        "freq_mhz": round(f, 3),
                        "bw_mhz": normalize_bw_mhz(p.get("bw_mhz", 2.0)),
                        "fec_rate": normalize_fec_rate(p.get("fec_rate", "2/3")),
                        "gi_sel": normalize_gi_sel(p.get("gi_sel", 0)),
                        "modulation": normalize_modulation(p.get("modulation", "QPSK")),
                    })
                    if len(clean) >= 24:
                        break
                with engine.lock:
                    engine.cfg["tx_presets"] = clean
                    save_cfg(engine.cfg)
                    sdr_ip = str(engine.cfg.get("sdr_ip", "")).strip()
                    sdr_tok = str(engine.cfg.get("sdr_token", "")).strip()
                synced = False
                if sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                    try:
                        sdr_request(sdr_ip, 8089, "/api/presets", method="POST", body={"tx": clean}, timeout=2.0, token=sdr_tok)
                        synced = True
                    except Exception:
                        pass
                self._send_json({"ok": True, "tx": clean, "synced_sdr": synced})
                return

            if path == "/api/config":
                with engine.lock:
                    for k in DEFAULT_CFG:
                        if k in body and k not in ("sdr_token", "sdr_user"):
                            engine.cfg[k] = body[k]
                    save_cfg(engine.cfg)
                self._send_json(engine.status())
                return

            if path == "/api/sdr/login":
                sdr_ip = str(body.get("sdr_ip") or engine.cfg.get("sdr_ip", "")).strip()
                username = str(body.get("username", "")).strip()
                password = str(body.get("password", ""))
                if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
                    self._send_json({"ok": False, "error": "Enter a valid LibreSDR IP address first."}, 400)
                    return
                try:
                    raw = sdr_request(sdr_ip, 8089, "/api/auth/login", method="POST",
                                      body={"username": username, "password": password, "remember": True}, timeout=3.0)
                    j = json.loads(raw.decode("utf-8", errors="replace"))
                    if j.get("ok"):
                        with engine.lock:
                            engine.cfg["sdr_ip"] = sdr_ip
                            engine.cfg["sdr_token"] = str(j.get("token", ""))
                            engine.cfg["sdr_user"] = str(j.get("username") or username)
                            save_cfg(engine.cfg)
                        self._send_json({"ok": True, "username": engine.cfg["sdr_user"], "role": j.get("role", "")})
                    else:
                        self._send_json({"ok": False, "error": j.get("error", "Sign in failed")}, 401)
                except urllib.error.HTTPError as he:
                    msg = f"HTTP {he.code}"
                    try:
                        ej = json.loads(he.read().decode("utf-8", errors="replace"))
                        if ej.get("error"):
                            msg = ej["error"]
                    except Exception:
                        pass
                    self._send_json({"ok": False, "error": msg}, he.code)
                except Exception as e:
                    self._send_json({"ok": False, "error": f"Cannot reach SDR: {e}"}, 502)
                return

            if path == "/api/sdr/logout":
                with engine.lock:
                    engine.cfg["sdr_token"] = ""
                    engine.cfg["sdr_user"] = ""
                    save_cfg(engine.cfg)
                self._send_json({"ok": True})
                return

            if path == "/api/preview/start":
                ok = engine.start_preview(body)
                self._send_json(engine.status(), 200 if ok else 400)
                return

            if path == "/api/stream/start":
                # Update config and arm/reconfigure SDR TX BEFORE spawning ffmpeg so the
                # SDR switches modulation/FEC/BW and clears its ring before packets arrive.
                arm_err = ""
                with engine.lock:
                    if body:
                        engine.cfg.update(body)
                    engine.cfg["bw_mhz"] = normalize_bw_mhz(engine.cfg.get("bw_mhz", 2.0))
                    engine.cfg["fec_rate"] = normalize_fec_rate(engine.cfg.get("fec_rate", "2/3"))
                    engine.cfg["gi_sel"] = normalize_gi_sel(engine.cfg.get("gi_sel", 0))
                    engine.cfg["modulation"] = normalize_modulation(engine.cfg.get("modulation", "QPSK"))
                    save_cfg(engine.cfg)
                    want_arm = bool(engine.cfg.get("arm_sdr_tx"))
                    bw_mhz = engine.cfg["bw_mhz"]
                    fec_rate = engine.cfg["fec_rate"]
                    gi_sel = engine.cfg["gi_sel"]
                    modulation = engine.cfg["modulation"]
                    sdr_ip = str(engine.cfg.get("sdr_ip", "")).strip()
                    sdr_tok = str(engine.cfg.get("sdr_token", "")).strip()
                    tx_freq = float(engine.cfg.get("tx_freq_mhz") or 0.0)
                    tx_port = 2 if int(engine.cfg.get("tx_rf_port", 1)) == 2 else 1
                    engine.cfg["tx_rf_port"] = tx_port
                    tr_src = "tcp" if engine.cfg.get("transport") == "tcp" else "udp"
                if want_arm and not (70.0 <= tx_freq <= 6000.0):
                    msg = "Enter a valid TX frequency (70–6000 MHz) or select a saved preset pill first."
                    with engine.lock:
                        engine.last_error = msg
                    st = engine.status()
                    st["ok"] = False
                    st["error"] = msg
                    self._send_json(st, 400)
                    return
                if want_arm and sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                    engine.stop()
                    try:
                        sdr_request(sdr_ip, 8089, "/api/tx/start", method="POST", body={
                            "freq_mhz": tx_freq,
                            "bw_mhz": bw_mhz,
                            "fec_rate": fec_rate,
                            "gi_sel": gi_sel,
                            "modulation": modulation,
                            "rf_port": tx_port,
                            "source": tr_src,
                            "auto_key": True,
                            "require_heartbeat": True,
                        }, timeout=2.5, token=sdr_tok)
                    except urllib.error.HTTPError as he:
                        arm_err = f"SDR TX arm failed (HTTP {he.code})"
                        try:
                            ej = json.loads(he.read().decode("utf-8", errors="replace"))
                            if ej.get("error"):
                                arm_err = f"SDR TX arm rejected: {ej['error']}"
                        except Exception:
                            pass
                        if he.code == 401:
                            arm_err = "LibreSDR requires sign-in before TX can be armed — sign in below and click Start Streaming again."
                    except Exception as e:
                        arm_err = f"Could not arm SDR TX: {e}"
                ok = engine.start_stream(body)
                if ok:
                    engine._hb_wake.set()
                if arm_err:
                    with engine.lock:
                        engine.last_error = arm_err
                self._send_json(engine.status(), 200 if ok else 400)
                return

            if path == "/api/stop":
                engine.log_event("STOP", f"mute_sdr={body.get('mute_sdr')} sleep_cam={body.get('sleep_cam')} reason={body.get('reason', 'ui')}")
                engine.stop()
                if body.get("sleep_cam"):
                    obsbot_ctrl.sleep_if_obsbot(str(engine.cfg.get("video_dev", "")))
                if body.get("mute_sdr") or (engine.cfg.get("arm_sdr_tx") and body.get("mute_sdr") is not False):
                    sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                    sdr_tok = engine.cfg.get("sdr_token", "").strip()
                    if sdr_ip:
                        try:
                            sdr_request(sdr_ip, 8089, "/api/tx/stop", method="POST", body={}, timeout=2.0, token=sdr_tok)
                        except Exception:
                            pass
                self._send_json(engine.status())
                return

            if path == "/api/debug/event":
                cat = str(body.get("cat", "UI"))[:16]
                msg = str(body.get("msg", ""))[:400]
                if msg:
                    engine.log_event(cat, msg)
                self._send_json({"ok": True})
                return

            if path == "/api/debug/clear":
                engine.clear_live_log()
                self._send_json({"ok": True})
                return

            if path == "/api/latency/ping":
                sent_ms = engine.trigger_ping()
                self._send_json({"ok": True, "sent_ms": sent_ms})
                return

            if path == "/api/latency/result":
                with engine.lock:
                    engine.ping_history.append({
                        "time": time.strftime("%H:%M:%S"),
                        "total_ms": body.get("total_ms"),
                        "rx_buf_ms": body.get("rx_buf_ms"),
                        "rf_chain_ms": body.get("rf_chain_ms"),
                    })
                    if len(engine.ping_history) > 30:
                        del engine.ping_history[:-30]
                self._send_json({"ok": True, "ping_history": engine.ping_history[-10:]})
                return

            if path == "/api/camctrl/action":
                vdev = str(body.get("video_dev") or engine.cfg.get("video_dev", ""))
                res = obsbot_ctrl.apply_camera_action(vdev, str(body.get("action", "")), body.get("value"))
                self._send_json(res, 200 if res.get("ok") else 400)
                return

            if path == "/api/debug/save":
                out = engine.save_debug_log(body)
                self._send_json(out)
                return

            if path == "/proxy/tx/stop":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                try:
                    raw = sdr_request(sdr_ip, 8089, "/api/tx/stop", method="POST", body={}, timeout=2.0, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/proxy/tx/heartbeat":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
                    self._send_json({"ok": True})
                    return
                try:
                    raw = sdr_request(sdr_ip, 8089, "/api/tx/heartbeat", method="POST", body={}, timeout=1.5, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/proxy/tx/freq":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                try:
                    freq_mhz = float(body.get("freq_mhz") or 0.0)
                    if not (70.0 <= freq_mhz <= 6000.0):
                        self._send_json({"ok": False, "error": "Enter a valid TX frequency (70–6000 MHz)."}, 400)
                        return
                    with engine.lock:
                        engine.cfg["tx_freq_mhz"] = freq_mhz
                        if "bw_mhz" in body:
                            engine.cfg["bw_mhz"] = normalize_bw_mhz(body["bw_mhz"])
                        if "fec_rate" in body:
                            engine.cfg["fec_rate"] = normalize_fec_rate(body["fec_rate"])
                        if "gi_sel" in body:
                            engine.cfg["gi_sel"] = normalize_gi_sel(body["gi_sel"])
                        if "modulation" in body:
                            engine.cfg["modulation"] = normalize_modulation(body["modulation"])
                        if "rf_port" in body:
                            engine.cfg["tx_rf_port"] = 2 if int(body["rf_port"]) == 2 else 1
                        if "tx_rf_port" in body:
                            engine.cfg["tx_rf_port"] = 2 if int(body["tx_rf_port"]) == 2 else 1
                        save_cfg(engine.cfg)
                        bw_mhz = normalize_bw_mhz(engine.cfg.get("bw_mhz", 2.0))
                        fec_rate = normalize_fec_rate(engine.cfg.get("fec_rate", "2/3"))
                        gi_sel = normalize_gi_sel(engine.cfg.get("gi_sel", 0))
                        modulation = normalize_modulation(engine.cfg.get("modulation", "QPSK"))
                        tx_port = 2 if int(engine.cfg.get("tx_rf_port", 1)) == 2 else 1
                        src = "tcp" if engine.cfg.get("transport") == "tcp" else "udp"
                        is_streaming = (engine.mode == "streaming")
                    if not sdr_ip:
                        self._send_json({"ok": True, "freq_mhz": freq_mhz})
                        return
                    raw = sdr_request(sdr_ip, 8089, "/api/tx/start", method="POST", body={
                        "freq_mhz": freq_mhz,
                        "bw_mhz": bw_mhz,
                        "fec_rate": fec_rate,
                        "gi_sel": gi_sel,
                        "modulation": modulation,
                        "rf_port": tx_port,
                        "source": src,
                        "auto_key": True,
                        "require_heartbeat": is_streaming,
                    }, timeout=2.5, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except urllib.error.HTTPError as he:
                    msg = f"HTTP {he.code}"
                    try:
                        ej = json.loads(he.read().decode("utf-8", errors="replace"))
                        if ej.get("error"):
                            msg = ej["error"]
                    except Exception:
                        pass
                    self._send_json({"ok": False, "error": msg}, he.code)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/proxy/rx/port":
                rp = 2 if int(body.get("rf_port", 1)) == 2 else 1
                with engine.lock:
                    engine.cfg["rx_rf_port"] = rp
                    save_cfg(engine.cfg)
                    sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                    sdr_tok = engine.cfg.get("sdr_token", "").strip()
                if not sdr_ip or not SAFE_HOST_RE.match(sdr_ip):
                    self._send_json({"ok": True, "rf_port": rp})
                    return
                try:
                    cur = json.loads(sdr_request(sdr_ip, 8088, "/api/status", method="GET", timeout=1.5, token=sdr_tok).decode("utf-8", errors="replace"))
                    req_b = {"rf_port": rp}
                    if float(cur.get("freq_hz", 0)) > 0:
                        req_b["freq_mhz"] = float(cur["freq_hz"]) / 1e6
                    req_b["bw_mhz"] = 2 if (cur.get("fpga") or {}).get("decim3") else 6
                    if cur.get("fec_rate"):
                        req_b["fec_rate"] = cur["fec_rate"]
                    req_b["gi_sel"] = int(cur.get("gi_sel", 0))
                    if cur.get("gain_mode"):
                        req_b["gain_mode"] = cur["gain_mode"]
                    req_b["gain_db"] = int(round(float(cur.get("gain_db", 50))))
                    raw = sdr_request(sdr_ip, 8088, "/api/config", method="POST", body=req_b, timeout=2.0, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/proxy/cam/claim":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                if not sdr_ip:
                    self._send_json({"ok": True})
                    return
                try:
                    raw = sdr_request(sdr_ip, 8089, "/api/cam/claim", method="POST",
                                      body={"id": str(body.get("id", ""))}, timeout=1.5, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/proxy/tx/atten":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                try:
                    raw = sdr_request(sdr_ip, 8089, "/api/tx/atten", method="POST",
                                      body={"atten_db": float(body.get("atten_db", -5.0))}, timeout=2.0, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except urllib.error.HTTPError as he:
                    raw_err = he.read()
                    if raw_err:
                        self._send_bytes(he.code, "application/json", raw_err)
                    else:
                        self._send_json({"ok": False, "error": f"HTTP {he.code}"}, he.code)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/api/shutdown":
                reason = str(body.get("reason", "exit_button"))
                engine.log_event("SHUTDOWN", f"reason={reason} mute_sdr={body.get('mute_sdr', True)} sleep_cam={body.get('sleep_cam', False)}")
                engine.stop()
                if body.get("sleep_cam"):
                    obsbot_ctrl.sleep_if_obsbot(str(engine.cfg.get("video_dev", "")))
                if body.get("mute_sdr", True):
                    sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                    sdr_tok = engine.cfg.get("sdr_token", "").strip()
                    if sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                        try:
                            sdr_request(sdr_ip, 8089, "/api/tx/stop", method="POST", body={}, timeout=1.5, token=sdr_tok)
                        except Exception:
                            pass
                self._send_json({"ok": True, "closing": True})
                if shutdown_cb:
                    threading.Timer(0.15, shutdown_cb).start()
                return

            if path == "/proxy/tx/iq_gain":
                sdr_ip = engine.cfg.get("sdr_ip", "").strip()
                sdr_tok = engine.cfg.get("sdr_token", "").strip()
                try:
                    raw = sdr_request(sdr_ip, 8089, "/api/tx/iq_gain", method="POST",
                                      body={"iq_gain_db": float(body.get("iq_gain_db", 0.0))}, timeout=2.0, token=sdr_tok)
                    self._send_bytes(200, "application/json", raw)
                except urllib.error.HTTPError as he:
                    raw_err = he.read()
                    if raw_err:
                        self._send_bytes(he.code, "application/json", raw_err)
                    else:
                        self._send_json({"ok": False, "error": f"HTTP {he.code}"}, he.code)
                except Exception as e:
                    self._send_json({"ok": False, "error": str(e)}, 502)
                return

            if path == "/api/presets":
                with engine.lock:
                    sdr_ip = str(engine.cfg.get("sdr_ip", "")).strip()
                    sdr_tok = str(engine.cfg.get("sdr_token", "")).strip()
                    local_p = list(engine.cfg.get("tx_presets") or [])
                final_p = local_p
                synced = False
                if sdr_ip and SAFE_HOST_RE.match(sdr_ip):
                    try:
                        raw = sdr_request(sdr_ip, 8089, "/api/presets", method="GET", timeout=1.5, token=sdr_tok)
                        j = json.loads(raw.decode("utf-8", errors="replace"))
                        if j.get("ok") and isinstance(j.get("tx"), list):
                            if j["tx"]:
                                final_p = j["tx"][:24]
                                with engine.lock:
                                    engine.cfg["tx_presets"] = final_p
                                    save_cfg(engine.cfg)
                                synced = True
                            elif local_p:
                                sdr_request(sdr_ip, 8089, "/api/presets", method="POST", body={"tx": local_p}, timeout=1.5, token=sdr_tok)
                                synced = True
                            else:
                                synced = True
                    except Exception:
                        pass
                self._send_json({"ok": True, "tx": final_p, "synced_sdr": synced})
                return

            self._send_bytes(404, "text/plain", b"Not Found")

    return Handler


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    ap = argparse.ArgumentParser(description="LibreSDR DVB-T USB Webcam Transmitter")
    ap.add_argument("sdr_ip", nargs="?", default="", help="LibreSDR IP address (optional; remembered across runs)")
    ap.add_argument("--port", type=int, default=8090, help="Local UI HTTP port (default: 8090)")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open the web browser")
    args = ap.parse_args()

    cfg = load_saved_cfg()
    if args.sdr_ip:
        cfg["sdr_ip"] = args.sdr_ip.strip()
        save_cfg(cfg)

    if not shutil.which("ffmpeg"):
        print("[dvbt_cam] WARNING: 'ffmpeg' was not found on PATH!")
        if platform.system() == "Windows":
            print("[dvbt_cam] Install it in PowerShell with: winget install Gyan.FFmpeg  (then restart terminal)")

    engine = CamEngine(cfg)
    srv_holder = [None]

    def do_shutdown():
        engine.stop()
        if srv_holder[0] is not None:
            threading.Thread(target=srv_holder[0].shutdown, daemon=True).start()

    try:
        srv = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(engine, shutdown_cb=do_shutdown))
        srv_holder[0] = srv
    except OSError as e:
        print(f"[dvbt_cam] ERROR: Could not bind http://127.0.0.1:{args.port}/ ({e})")
        print(f"[dvbt_cam] Click 'Exit App' in the existing browser tab (or close the old terminal) or pass --port {args.port + 1}")
        sys.exit(1)

    def on_sig(signum, frame):
        do_shutdown()

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    url = f"http://127.0.0.1:{args.port}/"
    enc_lbl = f"NVENC ({engine.gpu_name or 'GPU'})" if engine.nvenc_ok else ("VideoToolbox" if engine.vt_ok else "x264 (CPU)")
    print(f"[dvbt_cam] DVB-T USB Webcam UI running at {url}")
    print(f"[dvbt_cam] Encoder: {enc_lbl} | Detected {len(engine.devices['videos'])} camera(s) and {max(0, len(engine.devices['audios'])-1)} audio input(s)")
    if engine.nvenc_probe_err and engine.gpu_name:
        print(f"[dvbt_cam] Note: NVENC probe failed on {engine.gpu_name}: {engine.nvenc_probe_err}")
    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        srv.serve_forever()
    finally:
        engine.stop()
        srv.server_close()


if __name__ == "__main__":
    main()

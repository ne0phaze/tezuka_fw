#!/usr/bin/env python3
"""
Tezuka DVB-T Local CPU, Thread & Thermal Live Harness
========================================================
Zero-dependency Linux process/thread/thermal profiler built to diagnose CPU
utilization and fan noise while streaming with the browser webcam UI
(Chrome/Chromium/Firefox/Brave/Edge) OR the local Rust desktop app (dvbt-cam
+ ffmpeg).

Live Monitoring Harness:
  - By default, writes live real-time snapshots every tick to:
      <live-dir>/cpu_watch_live.json   (atomic latest tick + 30s rolling + session summary)
      <live-dir>/cpu_watch_live.jsonl  (rolling JSONL time-series, capped to 1800 ticks)
    Default <live-dir> is the directory containing this script (e.g. NAS folder),
    so running `python3 cpu_watch.py` from a shared NAS folder immediately feeds
    live telemetry to remote agents/terminals without opening firewall ports!
  - Optional HTTP JSON endpoint (`--serve 8765`):
      GET  /live     -> latest tick + rolling 30s summary
      GET  /summary  -> full session summary
      GET  /history  -> last 60 ticks
      POST /tag      -> set active test phase label (plain text or {"tag":"..."})
  - Inspector mode (`--inspect <path-or-url>`):
      Reads a live feed file (or HTTP URL) and prints a concise bottleneck
      diagnosis (single-core boost pinning, top browser/Rust/ffmpeg threads,
      GPU vs CPU load, temps & fan RPM).

Usage:
  python3 cpu_watch.py                             # Live UI + writes cpu_watch_live.json alongside script
  python3 cpu_watch.py --serve 8765                # Live UI + NAS file feed + HTTP JSON on :8765
  python3 cpu_watch.py --tag "h265-1080p-2mhz"     # Label the live session
  python3 cpu_watch.py -d 15 --json                # 15s timed capture -> JSON summary
  python3 cpu_watch.py --inspect cpu_watch_live.json  # Inspect live feed snapshot
"""

import argparse
import collections
import datetime
import glob
import http.server
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from collections import defaultdict

CLK_TCK = os.sysconf(os.sysconf_names["SC_CLK_TCK"])

BROWSER_NAMES = {
    "chrome", "chromium", "chromium-browse", "google-chrome",
    "brave", "msedge", "firefox", "firefox-bin", "firefox-esr",
    "web content", "isolated web co", "rdd process", "gpu process",
}
STUDIO_NAMES = {
    "dvbt-cam", "dvbt_cam", "dvbt_cam_rs", "ffmpeg", "ffplay", "ffprobe",
}
MEDIA_NAMES = {
    "pipewire", "pipewire-pulse", "wireplumber", "pulseaudio", "obs",
}


def utc_iso():
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def read_text(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def parse_proc_stat_line(txt):
    """Parse /proc/<pid>/stat or /proc/<pid>/task/<tid>/stat -> (comm, utime, stime, cpu_id)."""
    if not txt:
        return None
    lpar = txt.find("(")
    rpar = txt.rfind(")")
    if lpar < 0 or rpar < 0 or rpar <= lpar:
        return None
    comm = txt[lpar + 1 : rpar]
    rest = txt[rpar + 2 :].split()
    if len(rest) < 37:
        return None
    try:
        utime = int(rest[11])
        stime = int(rest[12])
        cpu_id = int(rest[36])
        return comm, utime, stime, cpu_id
    except (ValueError, IndexError):
        return None


def read_cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            raw = f.read()
        if not raw:
            return []
        return [p.decode("utf-8", "replace") for p in raw.split(b"\x00") if p]
    except OSError:
        return []


def read_rss_mb(pid):
    txt = read_text(f"/proc/{pid}/status")
    for line in txt.splitlines():
        if line.startswith("VmRSS:"):
            parts = line.split()
            if len(parts) >= 2:
                try:
                    return round(int(parts[1]) / 1024.0, 1)
                except ValueError:
                    return 0.0
    return 0.0


def classify_process(comm, cmdline):
    """Return (group, role, short_cmd) or None if not watched."""
    cl = comm.lower()
    exe = os.path.basename(cmdline[0]).lower() if cmdline else cl
    joined = " ".join(cmdline)

    is_studio = (
        cl in STUDIO_NAMES
        or exe in STUDIO_NAMES
        or "dvbt-cam" in joined
        or "dvbt_cam" in joined
    )
    if is_studio:
        if "ffmpeg" in exe or cl == "ffmpeg":
            role = "ffmpeg"
            interesting = []
            for idx, arg in enumerate(cmdline):
                if arg in (
                    "-c:v", "-vcodec", "-preset", "-tune", "-s", "-r",
                    "-b:v", "-vf", "-hwaccel", "-f", "-threads", "-pix_fmt",
                ) and idx + 1 < len(cmdline):
                    interesting.append(f"{arg} {cmdline[idx + 1]}")
            short = " ".join(interesting[:10]) if interesting else exe
            return "studio", role, short
        return "studio", "dvbt-cam", exe

    is_browser = (
        cl in BROWSER_NAMES
        or exe in BROWSER_NAMES
        or "chrome" in exe
        or "chromium" in exe
        or "firefox" in exe
        or "brave" in exe
        or "msedge" in exe
    )
    if is_browser:
        ptype = "browser"
        sub = ""
        for arg in cmdline:
            if arg.startswith("--type="):
                ptype = arg.split("=", 1)[1]
            elif arg.startswith("--utility-sub-type="):
                sub = arg.split("=", 1)[1].split(".")[-1]
        if ptype == "utility" and sub:
            role = f"utility:{sub}"
        elif "firefox" in exe and "-contentproc" in cmdline:
            role = "firefox-content"
        else:
            role = ptype
        return "browser", role, f"{exe}:{role}"

    if cl in MEDIA_NAMES or exe in MEDIA_NAMES:
        return "media", cl, exe

    return None


def sample_cpu_cores():
    """Read /proc/stat per-core jiffies -> {cpu_name: (total, idle)}."""
    out = {}
    for line in read_text("/proc/stat").splitlines():
        if not line.startswith("cpu"):
            continue
        parts = line.split()
        name = parts[0]
        if name == "cpu" or name[3:].isdigit():
            vals = [int(x) for x in parts[1:11]]
            idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
            total = sum(vals)
            out[name] = (total, idle)
    return out


def sample_processes(include_media=True):
    """Snapshot all watched processes and their threads."""
    procs = {}
    for entry in os.scandir("/proc"):
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        st = parse_proc_stat_line(read_text(f"/proc/{pid}/stat"))
        if not st:
            continue
        comm, ut, stime, cpu_id = st
        cmdline = read_cmdline(pid)
        cls = classify_process(comm, cmdline)
        if not cls:
            continue
        group, role, short = cls
        if group == "media" and not include_media:
            continue

        threads = {}
        task_dir = f"/proc/{pid}/task"
        try:
            for te in os.scandir(task_dir):
                if not te.name.isdigit():
                    continue
                tid = int(te.name)
                tst = parse_proc_stat_line(read_text(f"{task_dir}/{tid}/stat"))
                if tst:
                    tcomm, tut, tst_t, tcpu = tst
                    threads[tid] = (tcomm, tut + tst_t, tcpu)
        except OSError:
            pass

        procs[pid] = {
            "pid": pid,
            "comm": comm,
            "group": group,
            "role": role,
            "short": short,
            "jiffies": ut + stime,
            "cpu_id": cpu_id,
            "rss_mb": read_rss_mb(pid),
            "threads": threads,
        }
    return procs


def read_cpu_freqs_mhz():
    freqs = []
    for p in glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq"):
        v = read_text(p).strip()
        if v.isdigit():
            freqs.append(int(v) / 1000.0)
    if not freqs:
        return None
    return {
        "min_mhz": round(min(freqs)),
        "avg_mhz": round(sum(freqs) / len(freqs)),
        "max_mhz": round(max(freqs)),
    }


def read_hwmon():
    temps = []
    fans = []
    for hw in sorted(glob.glob("/sys/class/hwmon/hwmon*")):
        name = read_text(f"{hw}/name").strip() or os.path.basename(hw)
        for tp in sorted(glob.glob(f"{hw}/temp*_input")):
            raw = read_text(tp).strip()
            if not raw.lstrip("-").isdigit():
                continue
            c = int(raw) / 1000.0
            if c <= 0 or c > 130:
                continue
            lbl_path = tp.replace("_input", "_label")
            lbl = read_text(lbl_path).strip() or os.path.basename(tp).replace("_input", "")
            temps.append((f"{name}:{lbl}", round(c, 1)))
        for fp in sorted(glob.glob(f"{hw}/fan*_input")):
            raw = read_text(fp).strip()
            if raw.isdigit() and int(raw) > 0:
                lbl_path = fp.replace("_input", "_label")
                lbl = read_text(lbl_path).strip() or os.path.basename(fp).replace("_input", "")
                fans.append((f"{name}:{lbl}", int(raw)))
    cpu_temps = [
        t for t in temps
        if any(k in t[0].lower() for k in ("k10temp", "coretemp", "zenpower", "tctl", "tdie", "package", "cpu"))
    ]
    pick_temps = cpu_temps[:4] if cpu_temps else temps[:4]
    return {
        "temps_c": dict(pick_temps),
        "max_temp_c": max((v for _, v in pick_temps), default=None),
        "fans_rpm": dict(fans[:4]),
        "max_fan_rpm": max((v for _, v in fans), default=None),
    }


def read_gpu_stats():
    if shutil.which("nvidia-smi"):
        try:
            out = subprocess.check_output(
                [
                    "nvidia-smi",
                    "--query-gpu=name,utilization.gpu,utilization.encoder,utilization.decoder,temperature.gpu,fan.speed,power.draw",
                    "--format=csv,noheader,nounits",
                ],
                stderr=subprocess.DEVNULL,
                timeout=1.0,
                text=True,
            ).strip()
            if out:
                parts = [p.strip() for p in out.splitlines()[0].split(",")]
                if len(parts) >= 6:
                    def fnum(s):
                        try:
                            return float(s)
                        except ValueError:
                            return None
                    return {
                        "vendor": "nvidia",
                        "name": parts[0],
                        "gpu_pct": fnum(parts[1]),
                        "enc_pct": fnum(parts[2]),
                        "dec_pct": fnum(parts[3]),
                        "temp_c": fnum(parts[4]),
                        "fan_pct": fnum(parts[5]),
                        "power_w": fnum(parts[6]) if len(parts) > 6 else None,
                    }
        except Exception:
            pass
    for busy_p in sorted(glob.glob("/sys/class/drm/card*/device/gpu_busy_percent")):
        v = read_text(busy_p).strip()
        if v.isdigit():
            return {"vendor": "drm", "gpu_pct": float(v)}
    return None


def compute_delta(prev_cores, cur_cores, prev_procs, cur_procs, dt_sec):
    sys_pct = 0.0
    core_pcts = {}
    for k, (tot2, idl2) in cur_cores.items():
        if k not in prev_cores:
            continue
        tot1, idl1 = prev_cores[k]
        dt = tot2 - tot1
        di = idl2 - idl1
        pct = max(0.0, min(100.0, 100.0 * (dt - di) / dt)) if dt > 0 else 0.0
        if k == "cpu":
            sys_pct = pct
        else:
            core_pcts[k] = pct

    hottest_core = max(core_pcts.items(), key=lambda kv: kv[1]) if core_pcts else ("cpu0", 0.0)
    busy_cores = sum(1 for v in core_pcts.values() if v >= 50.0)

    proc_rows = []
    hot_threads = []
    group_totals = defaultdict(float)
    role_totals = defaultdict(float)

    denom = max(1e-6, dt_sec * CLK_TCK)

    for pid, p2 in cur_procs.items():
        p1 = prev_procs.get(pid)
        if not p1:
            continue
        dj = max(0, p2["jiffies"] - p1["jiffies"])
        cpu_pct = 100.0 * dj / denom  # 100% = 1 full core
        group_totals[p2["group"]] += cpu_pct
        role_totals[f"{p2['group']}:{p2['role']}"] += cpu_pct

        t1_map = p1["threads"]
        t_rows = []
        for tid, (tcomm, tj2, tcpu) in p2["threads"].items():
            if tid not in t1_map:
                continue
            _, tj1, _ = t1_map[tid]
            tdj = max(0, tj2 - tj1)
            tpct = 100.0 * tdj / denom
            if tpct >= 1.5:
                t_entry = {
                    "pid": pid,
                    "tid": tid,
                    "group": p2["group"],
                    "role": p2["role"],
                    "thread": tcomm,
                    "cpu_pct": round(tpct, 1),
                    "core": tcpu,
                }
                t_rows.append(t_entry)
                hot_threads.append(t_entry)
        t_rows.sort(key=lambda x: x["cpu_pct"], reverse=True)

        if cpu_pct >= 0.5 or p2["group"] == "studio":
            proc_rows.append({
                "pid": pid,
                "group": p2["group"],
                "role": p2["role"],
                "comm": p2["comm"],
                "short": p2["short"],
                "cpu_pct": round(cpu_pct, 1),
                "rss_mb": p2["rss_mb"],
                "threads_cnt": len(p2["threads"]),
                "top_threads": t_rows[:4],
            })

    proc_rows.sort(key=lambda x: x["cpu_pct"], reverse=True)
    hot_threads.sort(key=lambda x: x["cpu_pct"], reverse=True)

    return {
        "sys_cpu_pct": round(sys_pct, 1),
        "num_cores": len(core_pcts) or os.cpu_count() or 1,
        "hottest_core": {"core": hottest_core[0], "pct": round(hottest_core[1], 1)},
        "cores_over_50pct": busy_cores,
        "group_cpu_pct": {k: round(v, 1) for k, v in sorted(group_totals.items())},
        "role_cpu_pct": {k: round(v, 1) for k, v in sorted(role_totals.items(), key=lambda kv: -kv[1]) if v >= 0.5},
        "processes": proc_rows,
        "hot_threads": hot_threads[:15],
    }


def build_summary(history):
    if not history:
        return {"error": "no samples collected"}
    n = len(history)
    role_sum = defaultdict(float)
    role_max = defaultdict(float)
    thread_sum = defaultdict(float)
    thread_max = defaultdict(float)
    group_sum = defaultdict(float)
    group_max = defaultdict(float)
    studio_cmds = set()

    max_core_peak = 0.0
    sys_sum = 0.0
    sys_max = 0.0
    max_temp = None
    max_fan = None
    max_mhz = None
    gpu_last = None

    for h in history:
        s = h["sample"]
        sys_sum += s["sys_cpu_pct"]
        sys_max = max(sys_max, s["sys_cpu_pct"])
        max_core_peak = max(max_core_peak, s["hottest_core"]["pct"])
        for k, v in s["group_cpu_pct"].items():
            group_sum[k] += v
            group_max[k] = max(group_max[k], v)
        for k, v in s["role_cpu_pct"].items():
            role_sum[k] += v
            role_max[k] = max(role_max[k], v)
        for p in s["processes"]:
            if p["group"] == "studio" and p["short"]:
                studio_cmds.add(f"{p['role']}: {p['short']}")
        per_tick = defaultdict(float)
        for t in s["hot_threads"]:
            key = f"{t['group']}:{t['role']}:{t['thread']}"
            per_tick[key] += t["cpu_pct"]
        for k, v in per_tick.items():
            thread_sum[k] += v
            thread_max[k] = max(thread_max[k], v)
        if h["hwmon"]["max_temp_c"] is not None:
            max_temp = max(max_temp, h["hwmon"]["max_temp_c"]) if max_temp is not None else h["hwmon"]["max_temp_c"]
        if h["hwmon"]["max_fan_rpm"] is not None:
            max_fan = max(max_fan, h["hwmon"]["max_fan_rpm"]) if max_fan is not None else h["hwmon"]["max_fan_rpm"]
        if h["freqs"]:
            max_mhz = max(max_mhz, h["freqs"]["max_mhz"]) if max_mhz is not None else h["freqs"]["max_mhz"]
        if h["gpu"]:
            gpu_last = h["gpu"]

    top_roles = [
        {"role": k, "avg_cpu_pct": round(role_sum[k] / n, 1), "peak_cpu_pct": round(role_max[k], 1)}
        for k in sorted(role_sum, key=lambda x: -role_sum[x])[:12]
    ]
    top_threads = [
        {"thread": k, "avg_cpu_pct": round(thread_sum[k] / n, 1), "peak_cpu_pct": round(thread_max[k], 1)}
        for k in sorted(thread_sum, key=lambda x: -thread_sum[x])[:15]
    ]
    return {
        "samples": n,
        "num_cores": history[-1]["sample"]["num_cores"],
        "sys_cpu_avg_pct": round(sys_sum / n, 1),
        "sys_cpu_peak_pct": round(sys_max, 1),
        "single_core_peak_pct": round(max_core_peak, 1),
        "peak_cpu_mhz": max_mhz,
        "peak_temp_c": max_temp,
        "peak_fan_rpm": max_fan,
        "gpu": gpu_last,
        "group_avg_cpu_pct": {k: round(group_sum[k] / n, 1) for k in sorted(group_sum)},
        "group_peak_cpu_pct": {k: round(group_max[k], 1) for k in sorted(group_max)},
        "top_roles": top_roles,
        "top_threads": top_threads,
        "studio_commands": sorted(studio_cmds),
    }


class LiveFeedSink:
    """Writes atomic live JSON snapshot + capped JSONL stream to a shared directory (e.g. NAS)."""

    def __init__(self, live_dir, max_jsonl_lines=1800):
        self.live_dir = os.path.abspath(live_dir)
        os.makedirs(self.live_dir, exist_ok=True)
        self.snap_path = os.path.join(self.live_dir, "cpu_watch_live.json")
        self.jsonl_path = os.path.join(self.live_dir, "cpu_watch_live.jsonl")
        self.max_jsonl_lines = max_jsonl_lines
        self._line_count = 0
        # Start a fresh JSONL ring on launch
        try:
            with open(self.jsonl_path, "w", encoding="utf-8") as f:
                f.write("")
        except OSError:
            pass

    def write_tick(self, payload, compact_tick):
        # Atomic snapshot replace (safe for SMB/NFS readers)
        tmp = self.snap_path + f".tmp.{os.getpid()}"
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2)
            os.replace(tmp, self.snap_path)
        except OSError:
            try:
                if os.path.exists(tmp):
                    os.unlink(tmp)
            except OSError:
                pass
        # Append compact tick to JSONL (rotate if over cap)
        try:
            if self._line_count >= self.max_jsonl_lines:
                with open(self.jsonl_path, "r", encoding="utf-8", errors="replace") as f:
                    lines = f.readlines()[-(self.max_jsonl_lines // 2) :]
                with open(self.jsonl_path, "w", encoding="utf-8") as f:
                    f.writelines(lines)
                self._line_count = len(lines)
            with open(self.jsonl_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(compact_tick, separators=(",", ":")) + "\n")
            self._line_count += 1
        except OSError:
            pass


def start_http_server(port, state_lock, state_ref):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, _fmt, *_args):
            return

        def _send_json(self, obj, code=200):
            body = json.dumps(obj, indent=2).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            with state_lock:
                if path in ("/", "/live"):
                    self._send_json(state_ref["payload"])
                elif path == "/summary":
                    self._send_json(state_ref["payload"].get("session", {}))
                elif path == "/history":
                    self._send_json(list(state_ref["ticks"]))
                else:
                    self._send_json({"error": "not found", "endpoints": ["/live", "/summary", "/history"]}, 404)

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path == "/tag":
                ln = int(self.headers.get("Content-Length") or "0")
                raw = self.rfile.read(min(ln, 4096)).decode("utf-8", "replace").strip()
                new_tag = raw
                if raw.startswith("{"):
                    try:
                        new_tag = str(json.loads(raw).get("tag", ""))
                    except Exception:
                        pass
                with state_lock:
                    state_ref["tag"] = new_tag[:80]
                self._send_json({"ok": True, "tag": state_ref["tag"]})
            else:
                self._send_json({"error": "not found"}, 404)

    srv = http.server.ThreadingHTTPServer(("0.0.0.0", port), Handler)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    return srv


def render_live(sample, freqs, hwmon, gpu, elapsed, live_info, tag):
    if sys.stdout.isatty():
        os.system("clear")
    tag_s = f"  |  Tag: {tag}" if tag else ""
    hdr = (
        f"Tezuka Live CPU/Thread Watcher  |  t={elapsed:5.1f}s  |  "
        f"Sys: {sample['sys_cpu_pct']:4.1f}% ({sample['num_cores']} cores)  |  "
        f"MaxCore: {sample['hottest_core']['core']}={sample['hottest_core']['pct']:5.1f}% "
        f"(>=50%: {sample['cores_over_50pct']}){tag_s}"
    )
    print(hdr)
    parts = []
    if freqs:
        parts.append(f"Freq: avg {freqs['avg_mhz']} / max {freqs['max_mhz']} MHz")
    if hwmon["temps_c"]:
        tstr = ", ".join(f"{k.split(':')[-1]}={v}°C" for k, v in list(hwmon["temps_c"].items())[:3])
        parts.append(f"Temp: {tstr}")
    if hwmon["fans_rpm"]:
        fstr = ", ".join(f"{k.split(':')[-1]}={v}rpm" for k, v in list(hwmon["fans_rpm"].items())[:3])
        parts.append(f"Fans: {fstr}")
    if gpu:
        if gpu["vendor"] == "nvidia":
            parts.append(
                f"GPU({gpu['name']}): {gpu['gpu_pct']}% enc={gpu['enc_pct']}% dec={gpu['dec_pct']}% "
                f"{gpu['temp_c']}°C fan={gpu['fan_pct']}% {gpu['power_w']}W"
            )
        else:
            parts.append(f"GPU: {gpu['gpu_pct']}%")
    if parts:
        print("  " + "  |  ".join(parts))

    g = sample["group_cpu_pct"]
    print(
        f"  Totals (100% = 1 core):  "
        f"Browser={g.get('browser', 0.0):5.1f}%   "
        f"Studio(dvbt-cam/ffmpeg)={g.get('studio', 0.0):5.1f}%   "
        f"Audio/Media={g.get('media', 0.0):5.1f}%"
    )
    if live_info:
        print(f"  Live Feed: {live_info}")
    print("-" * 108)
    print(f"{'GRP':<7} {'PID':>7} {'CPU%':>6} {'RSS':>7} {'THR':>4}  {'ROLE / COMMAND':<34}  {'HOTTEST THREADS'}")
    print("-" * 108)
    for p in sample["processes"][:14]:
        tstr = ", ".join(f"{t['thread']}({t['cpu_pct']:.0f}%@c{t['core']})" for t in p["top_threads"][:3])
        role_s = f"{p['role']} ({p['short']})" if p["group"] == "studio" else p["role"]
        print(
            f"{p['group']:<7} {p['pid']:>7} {p['cpu_pct']:>5.1f}% {p['rss_mb']:>6.0f}M {p['threads_cnt']:>4}  "
            f"{role_s[:34]:<34}  {tstr[:46]}"
        )
    print("-" * 108)
    print("Top Threads Across Browser + Studio:")
    for t in sample["hot_threads"][:8]:
        print(
            f"  {t['cpu_pct']:5.1f}%  core={t['core']:>2}  [{t['group']}:{t['role']}]  "
            f"pid={t['pid']} tid={t['tid']}  thread={t['thread']}"
        )
    print("\n(Press Ctrl+C to stop and print session summary)")


def inspect_feed(src):
    if src.startswith("http://") or src.startswith("https://"):
        with urllib.request.urlopen(src, timeout=3.0) as r:
            data = json.loads(r.read().decode("utf-8"))
    else:
        with open(src, "r", encoding="utf-8") as f:
            data = json.load(f)
    lat = data.get("latest", {})
    s = lat.get("sample", {})
    r30 = data.get("rolling_30s", {})
    age_s = max(0.0, time.time() - float(data.get("epoch", 0)))
    print(f"Host: {data.get('host')}  |  Updated: {data.get('ts')} ({age_s:.1f}s ago)  |  Tag: {data.get('tag') or '-'}")
    print(
        f"Latest: Sys={s.get('sys_cpu_pct')}%  MaxCore={s.get('hottest_core', {}).get('core')}="
        f"{s.get('hottest_core', {}).get('pct')}%  >=50%Cores={s.get('cores_over_50pct')}  "
        f"Groups={s.get('group_cpu_pct')}"
    )
    print(
        f"30s Rolling: SysAvg={r30.get('sys_cpu_avg_pct')}%  SingleCorePeak={r30.get('single_core_peak_pct')}%  "
        f"PeakMHz={r30.get('peak_cpu_mhz')}  PeakTemp={r30.get('peak_temp_c')}°C  PeakFan={r30.get('peak_fan_rpm')}rpm"
    )
    if r30.get("gpu"):
        print(f"GPU: {r30['gpu']}")
    print("Top Roles (30s avg / peak):")
    for r in r30.get("top_roles", [])[:8]:
        print(f"  {r['role']:<32} avg={r['avg_cpu_pct']:5.1f}%  peak={r['peak_cpu_pct']:5.1f}%")
    print("Top Threads (30s avg / peak):")
    for t in r30.get("top_threads", [])[:10]:
        print(f"  {t['thread']:<46} avg={t['avg_cpu_pct']:5.1f}%  peak={t['peak_cpu_pct']:5.1f}%")
    if r30.get("studio_commands"):
        print("Studio Commands:")
        for c in r30["studio_commands"]:
            print(f"  {c}")


def main():
    ap = argparse.ArgumentParser(description="Tezuka live CPU, thread & thermal watcher for Browser + Rust dvbt-cam")
    ap.add_argument("-i", "--interval", type=float, default=1.0, help="Sample interval in seconds (default: 1.0)")
    ap.add_argument("-d", "--duration", type=float, default=0.0, help="Stop after N seconds (0 = continuous until Ctrl+C)")
    ap.add_argument("--json", action="store_true", help="Quiet capture -> print JSON summary to stdout")
    ap.add_argument("-o", "--out", type=str, default="", help="Write final JSON summary to file")
    ap.add_argument("--live-dir", type=str, default="", help="Directory for cpu_watch_live.json + .jsonl (default: script dir)")
    ap.add_argument("--no-live-file", action="store_true", help="Disable writing cpu_watch_live.json/.jsonl")
    ap.add_argument("--serve", type=int, default=0, help="Also serve live HTTP JSON on PORT (e.g. 8765)")
    ap.add_argument("--tag", type=str, default="", help="Label for current test run (e.g. 'h265-1080p-2mhz')")
    ap.add_argument("--no-media", action="store_true", help="Exclude pipewire/pulseaudio daemons")
    ap.add_argument("--inspect", type=str, default="", help="Inspect an existing cpu_watch_live.json path or http://.../live URL")
    args = ap.parse_args()

    if args.inspect:
        inspect_feed(args.inspect)
        return

    stop = False
    def on_sig(_signum, _frame):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    script_dir = os.path.dirname(os.path.abspath(__file__))
    live_sink = None
    if not args.no_live_file:
        target_dir = args.live_dir or script_dir
        try:
            live_sink = LiveFeedSink(target_dir)
        except OSError:
            live_sink = None

    state_lock = threading.Lock()
    state_ref = {"payload": {}, "ticks": collections.deque(maxlen=60), "tag": args.tag}
    http_srv = None
    if args.serve > 0:
        http_srv = start_http_server(args.serve, state_lock, state_ref)

    live_parts = []
    if live_sink:
        live_parts.append(live_sink.snap_path)
    if http_srv:
        live_parts.append(f"http://0.0.0.0:{args.serve}/live")
    live_info = "  |  ".join(live_parts)

    host = socket.gethostname()
    t0 = time.monotonic()
    prev_t = t0
    prev_cores = sample_cpu_cores()
    prev_procs = sample_processes(include_media=not args.no_media)
    history = []
    rolling = collections.deque(maxlen=max(5, int(round(30.0 / max(0.2, args.interval)))))

    if args.json and not args.duration:
        args.duration = 10.0

    while not stop:
        time.sleep(max(0.2, args.interval))
        now = time.monotonic()
        dt = now - prev_t
        cur_cores = sample_cpu_cores()
        cur_procs = sample_processes(include_media=not args.no_media)
        sample = compute_delta(prev_cores, cur_cores, prev_procs, cur_procs, dt)
        freqs = read_cpu_freqs_mhz()
        hwmon = read_hwmon()
        gpu = read_gpu_stats()
        rec = {"t": round(now - t0, 2), "sample": sample, "freqs": freqs, "hwmon": hwmon, "gpu": gpu}
        history.append(rec)
        rolling.append(rec)

        with state_lock:
            cur_tag = state_ref["tag"]

        compact_tick = {
            "ts": utc_iso(),
            "t": rec["t"],
            "tag": cur_tag,
            "sys": sample["sys_cpu_pct"],
            "max_core": sample["hottest_core"],
            "cores50": sample["cores_over_50pct"],
            "groups": sample["group_cpu_pct"],
            "mhz": freqs["max_mhz"] if freqs else None,
            "temp": hwmon["max_temp_c"],
            "fan": hwmon["max_fan_rpm"],
            "gpu_pct": gpu["gpu_pct"] if gpu else None,
            "top_threads": sample["hot_threads"][:6],
        }
        payload = {
            "ts": compact_tick["ts"],
            "epoch": round(time.time(), 3),
            "host": host,
            "elapsed_s": rec["t"],
            "interval_s": args.interval,
            "tag": cur_tag,
            "latest": rec,
            "rolling_30s": build_summary(list(rolling)),
            "session": build_summary(history),
        }
        with state_lock:
            state_ref["payload"] = payload
            state_ref["ticks"].append(compact_tick)

        if live_sink:
            live_sink.write_tick(payload, compact_tick)

        if not args.json:
            render_live(sample, freqs, hwmon, gpu, now - t0, live_info, cur_tag)

        prev_t = now
        prev_cores = cur_cores
        prev_procs = cur_procs
        if args.duration > 0 and (now - t0) >= args.duration:
            break

    summary = build_summary(history)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)
        if not args.json:
            print(f"\nSaved JSON report to {args.out}")
    if args.json or not args.out:
        print("\n=== SUMMARY JSON ===")
        print(json.dumps(summary, indent=2))
    if http_srv:
        http_srv.shutdown()


if __name__ == "__main__":
    main()

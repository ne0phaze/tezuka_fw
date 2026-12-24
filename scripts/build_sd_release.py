#!/usr/bin/env python3
"""
Build a drop-onto-SD-card Tezuka-style release archive (`tezuka-libre-dvbt-v1.0.zip`)
matching F5OEO/tezuka_fw's exact directory structure (bom/, flash/, sdimg/, LICENSE, README.md).

How it works (lossless, no root required):
  1. Reads upstream `sdimg/uramdisk.image.xz` (64-byte U-Boot legacy header + XZ CRC32 CPIO).
  2. Losslessly parses the `newc` CPIO entries in Python (preserving every original uid/gid,
     mode, symlink, setuid bit, and /dev/* device node bit-for-bit).
  3. Replaces `/root/index.html` with our Tezuka DVB-T Dashboard, disables unused DVB-S2
     background scripts (`S96plutostream`, `S97datv`), and injects:
       - /usr/bin/dvbt_rx_daemon   (hardened static ARM NEON RX daemon)
       - /usr/bin/dvbt_tx_daemon   (hardened static ARM TX daemon)
       - /usr/bin/ffmpeg_remux     (minimal static ARM CBR RTMP remuxer)
       - /root/dvbt-web/* and /root/DVB-T/* (Tezuka-themed RX/TX web UI + mpegts.js)
       - /etc/init.d/S99dvbt       (native Buildroot init script — boots automatically on a
                                    brand-new blank SD card with zero /mnt/jffs2 setup!)
  4. Recompresses with `xz --check=crc32` (required by Linux kernel unxz) and prepends a
     valid 64-byte U-Boot legacy uImage RAMDisk header (0x27051956 + exact header/data CRC32).
  5. Replaces `sdimg/system_top.bin` & `sdimg/tezuka_top.bin` with our FPGA v3 RX+TX bitstream
     and adds `sdimg/dvbt/` (3 SD test cards + default tx_callsign.txt, mounted at /boot/dvbt/).
  6. Packages bom/, flash/, sdimg/, LICENSE, CREDITS.md, and README.md into a single .zip.

Usage:
  python3 scripts/build_sd_release.py <upstream_tezuka_dir> [output.zip]

Ramdisk-only refresh (update an SD card that already boots this firmware):
  python3 scripts/build_sd_release.py --ramdisk <src uramdisk.image.xz> <dst uramdisk.image.xz>

  Takes an existing uramdisk.image.xz (for example the one on the card, from
  /boot/uramdisk.image.xz) and replaces the same overlay as a full release, using
  the current sw/*_arm builds and web/ pages from this checkout. The FPGA bitstream
  and the other sdimg/ files are not touched. Copy the result back to /boot on the
  card (keep a backup of the old one) and reboot.
"""

import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zipfile
import zlib

UIMAGE_MAGIC = 0x27051956

NOOP_DVBS2_STUB = """#!/bin/sh
# Disabled in Tezuka DVB-T firmware (FPGA contains DVB-T RX/TX instead of DVB-S2)
exit 0
"""

S99DVBT_SCRIPT = """#!/bin/sh
# Tezuka Standalone Full-Duplex FPGA DVB-T RX (:8088/:8488) + TX (:8089/:8489, RTMP :1935)
# Native Buildroot init script — works out-of-the-box on a blank FAT32 SD card!

start() {
  # RF Safety: mute both TX ports immediately before any boot delay (critical for always-on PA boards)
  _SYS=/sys/bus/iio/devices/iio:device0
  if [ -d "$_SYS" ]; then
    echo -89 > "$_SYS/out_voltage0_hardwaregain" 2>/dev/null || true
    echo -89 > "$_SYS/out_voltage1_hardwaregain" 2>/dev/null || true
    echo 1   > "$_SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
  fi
  (
    # If an existing board has a legacy /mnt/jffs2/autorun.sh LIBRESDR-DVBT hook,
    # let it finish first so we never race or spawn duplicate daemons.
    if grep -q "BEGIN LIBRESDR-DVBT" /mnt/jffs2/autorun.sh 2>/dev/null; then
      sleep 10
      if pidof dvbt_rx_daemon >/dev/null 2>&1; then
        exit 0
      fi
    else
      sleep 3
    fi

    killall -q zynqrx classifier pluto_stream pluto_mqtt_ctrl mqtt_pubd mosquitto mosquitto_sub api_controller.sh mqtt_longmynd.sh mqtt_obs_ctrl.sh bitrate_strategy.sh watchconsolefreq.sh iio_readdev dvbt_rx_daemon dvbt_tx_daemon dvbt_ssdpd ffmpeg_remux socat 2>/dev/null || true
    sleep 1

    # Allow optional SD-card overrides under /boot/dvbt/ if present
    [ -f /boot/dvbt/dvbt_rx_daemon ] && cp -f /boot/dvbt/dvbt_rx_daemon /usr/bin/dvbt_rx_daemon && chmod 755 /usr/bin/dvbt_rx_daemon
    [ -f /boot/dvbt/dvbt_tx_daemon ] && cp -f /boot/dvbt/dvbt_tx_daemon /usr/bin/dvbt_tx_daemon && chmod 755 /usr/bin/dvbt_tx_daemon
    [ -f /boot/dvbt/dvbt_ssdpd ]     && cp -f /boot/dvbt/dvbt_ssdpd /usr/bin/dvbt_ssdpd && chmod 755 /usr/bin/dvbt_ssdpd
    [ -f /boot/dvbt/ffmpeg_remux ]   && cp -f /boot/dvbt/ffmpeg_remux /usr/bin/ffmpeg_remux && chmod 755 /usr/bin/ffmpeg_remux
    [ -f /boot/dvbt/tezuka_index.html ] && cp -f /boot/dvbt/tezuka_index.html /root/index.html
    if [ -d /boot/dvbt/web ]; then
      mkdir -p /root/dvbt-web /root/DVB-T
      cp -f /boot/dvbt/web/* /root/dvbt-web/ 2>/dev/null || true
      cp -f /root/dvbt-web/tx_standalone.html /root/dvbt-web/tx.html 2>/dev/null || true
      cp -f /root/dvbt-web/webcam_browser.html /root/dvbt-web/webcam.html 2>/dev/null || true
      cp -f /root/dvbt-web/* /root/DVB-T/ 2>/dev/null || true
    fi

    SYS=/sys/bus/iio/devices/iio:device0
    if [ -d "$SYS" ]; then
      # RF Safety: ALWAYS boot with TX1 & TX2 muted until explicitly keyed
      echo 1   > "$SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
      echo -89 > "$SYS/out_voltage0_hardwaregain" 2>/dev/null || true
      echo -89 > "$SYS/out_voltage1_hardwaregain" 2>/dev/null || true
      # Fixed 6.857143 MSPS full-duplex clock (RX: 1x=6MHz / 3x FIR=2MHz; TX: 3x 67.6dB FIR=2MHz)
      echo fdd > "$SYS/ensm_mode" 2>/dev/null || true
      echo 0   > "$SYS/out_voltage_filter_fir_en" 2>/dev/null || true
      echo 6857143    > "$SYS/in_voltage_sampling_frequency" 2>/dev/null || true
      echo 6500000    > "$SYS/in_voltage_rf_bandwidth" 2>/dev/null || true
      echo 1255000000 > "$SYS/out_altvoltage0_RX_LO_frequency" 2>/dev/null || true
      echo slow_attack > "$SYS/in_voltage0_gain_control_mode" 2>/dev/null || true
    fi

    # HTTPS TLS wrappers (:8488 -> :8088 RX, :8489 -> :8089 TX) using Tezuka SSL cert
    # Prioritize NEON-friendly ChaCha20-Poly1305 (TLS 1.3 + TLS 1.2) on Cortex-A9 + TCP_NODELAY on both legs
    if [ -f /mnt/jffs2/maia-httpd.crt ] && [ -f /mnt/jffs2/maia-httpd.key ]; then
      cat > /tmp/dvbt_openssl.cnf << "SSLEOF"
openssl_conf = openssl_init
[openssl_init]
ssl_conf = ssl_sect
[ssl_sect]
system_default = system_default_sect
[system_default_sect]
Ciphersuites = TLS_CHACHA20_POLY1305_SHA256:TLS_AES_128_GCM_SHA256
CipherString = ECDHE-ECDSA-CHACHA20-POLY1305:ECDHE-RSA-CHACHA20-POLY1305:ECDHE-ECDSA-AES128-GCM-SHA256:ECDHE-RSA-AES128-GCM-SHA256
SSLEOF
      OPENSSL_CONF=/tmp/dvbt_openssl.cnf socat OPENSSL-LISTEN:8488,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8088,bind=127.0.0.2,nodelay >/dev/null 2>&1 </dev/null &
      OPENSSL_CONF=/tmp/dvbt_openssl.cnf socat OPENSSL-LISTEN:8489,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay >/dev/null 2>&1 </dev/null &
    fi

    if [ -x /usr/bin/dvbt_ssdpd ] && ! pidof dvbt_ssdpd >/dev/null 2>&1; then
      /usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null &
    fi

    TX_MAGIC=$(devmem 0x43C40004 2>/dev/null)
    if [ "$TX_MAGIC" = "0x44565458" ] && [ -x /usr/bin/dvbt_tx_daemon ]; then
      /usr/bin/dvbt_tx_daemon -p 8089 -f 0x43C40000 -H /root/dvbt-web/tx_standalone.html -t /boot/dvbt/test_pattern.ts >/tmp/dvbt_tx.log 2>&1 </dev/null &
    fi

    # On Maia-free cores (e.g. Hybrid DVB-T / T2 Core v1.0), maia-httpd is not running on :80/:443.
    # Proxy :80 (HTTP) and :443 (HTTPS) -> 127.0.0.1:8089 so local LAN access always works.
    if ! pidof maia-httpd >/dev/null 2>&1; then
      sh -c 'echo $$ > /tmp/dvbt_web80.pid; exec socat TCP-LISTEN:80,reuseaddr,fork,nodelay TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay' >/dev/null 2>&1 </dev/null &
      if [ -f /mnt/jffs2/maia-httpd.crt ] && [ -f /mnt/jffs2/maia-httpd.key ]; then
        sh -c 'echo $$ > /tmp/dvbt_web443.pid; OPENSSL_CONF=/tmp/dvbt_openssl.cnf exec socat OPENSSL-LISTEN:443,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay' >/dev/null 2>&1 </dev/null &
      fi
    fi

    case "$(tr -d "\\000" < /proc/device-tree/model 2>/dev/null)" in *PlutoSky*) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null) ;; *Pluto*) RX_MAGIC=none ;; *) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null) ;; esac
    if [ "$RX_MAGIC" = "0x44564254" ] && [ -x /usr/bin/dvbt_rx_daemon ]; then
      exec nice -n -10 /usr/bin/dvbt_rx_daemon -D -f 0x43C30000 -g 0 -r 1/2 -w 8088 -W /root/dvbt-web \\
        >/tmp/dvbt_rx.log 2>&1
    fi
  ) </dev/null >/dev/null 2>&1 &
}

stop() {
  rm -f /tmp/dvbt_web80.pid /tmp/dvbt_web443.pid
  killall -q dvbt_tx_daemon ffmpeg_remux iio_writedev dvbt_rx_daemon iio_readdev dvbt_ssdpd socat 2>/dev/null || true
  SYS=/sys/bus/iio/devices/iio:device0
  if [ -d "$SYS" ]; then
    echo -89 > "$SYS/out_voltage0_hardwaregain" 2>/dev/null || true
    echo -89 > "$SYS/out_voltage1_hardwaregain" 2>/dev/null || true
    echo 1   > "$SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
  fi
}

case "$1" in
  start) start ;;
  stop) stop ;;
  restart) stop; sleep 1; start ;;
  *) echo "Usage: $0 {start|stop|restart}"; exit 1 ;;
esac
exit 0
"""

FLASH_README = """LibreSDR SD Card Boot Note
==========================

The LibreSDR Zynq-7020 boots this Tezuka DVB-T firmware directly from a FAT32
microSD card using the files inside `sdimg/` (because the full-duplex DVB-T
FPGA bitstream + rootfs exceeds the onboard 32 MB QSPI flash).

To install on a fresh microSD card:
  1. Format a microSD card as FAT32.
  2. Copy ALL files and folders inside `sdimg/` directly to the root of the microSD card.
  3. Insert the microSD card into the LibreSDR and power on.
  4. Browse to http://<sdr-ip>/ (or https://<sdr-ip>/) — DVB-T Receiver and
     DVB-T Transmitter are ready immediately under Application in the sidebar!

The `jtag/` and `boot.*` files in this folder are preserved from upstream
F5OEO/tezuka_fw for JTAG/DFU bootloader recovery if ever needed.
"""


def align4(n: int) -> int:
    return (n + 3) & ~3


def parse_newc_cpio(raw: bytes):
    """Yield (name_str, raw_entry_bytes) for every entry before TRAILER!!!"""
    pos = 0
    total = len(raw)
    max_ino = 1
    while pos + 110 <= total:
        magic = raw[pos:pos + 6]
        if magic not in (b"070701", b"070702"):
            raise ValueError(f"Bad CPIO magic {magic!r} at offset {pos}")
        ino = int(raw[pos + 6:pos + 14], 16)
        if ino > max_ino:
            max_ino = ino
        filesize = int(raw[pos + 54:pos + 62], 16)
        namesize = int(raw[pos + 94:pos + 102], 16)
        name_start = pos + 110
        name_end = name_start + namesize
        name = raw[name_start:name_end].rstrip(b"\x00").decode("utf-8", errors="surrogateescape")
        data_start = align4(name_end)
        next_pos = align4(data_start + filesize)
        if name == "TRAILER!!!":
            break
        yield name, raw[pos:next_pos]
        pos = next_pos
    return max_ino


def make_newc_entry(name: str, mode: int, data: bytes, ino: int, mtime: int) -> bytes:
    name_b = name.encode("utf-8") + b"\x00"
    nlink = 2 if (mode & 0o170000) == 0o040000 else 1
    hdr = (
        f"070701"
        f"{ino:08x}"
        f"{mode:08x}"
        f"{0:08x}"          # uid=0 (root)
        f"{0:08x}"          # gid=0 (root)
        f"{nlink:08x}"
        f"{mtime:08x}"
        f"{len(data):08x}"
        f"{0:08x}{0:08x}"   # devmajor, devminor
        f"{0:08x}{0:08x}"   # rdevmajor, rdevminor
        f"{len(name_b):08x}"
        f"{0:08x}"          # check
    ).encode("ascii")
    out = bytearray(hdr)
    out.extend(name_b)
    while len(out) & 3:
        out.append(0)
    out.extend(data)
    while len(out) & 3:
        out.append(0)
    return bytes(out)


def wrap_uimage_ramdisk(payload: bytes, orig_hdr: bytes) -> bytes:
    magic, _, _, _, load, ep, _, os_, arch, typ, comp, name = struct.unpack(">IIIIIIIBBBB32s", orig_hdr)
    assert magic == UIMAGE_MAGIC, f"Unexpected uImage magic {hex(magic)}"
    ts = int(time.time())
    dcrc = zlib.crc32(payload) & 0xFFFFFFFF
    hdr0 = struct.pack(">IIIIIIIBBBB32s", magic, 0, ts, len(payload), load, ep, dcrc, os_, arch, typ, comp, name)
    hcrc = zlib.crc32(hdr0) & 0xFFFFFFFF
    hdr = struct.pack(">IIIIIIIBBBB32s", magic, hcrc, ts, len(payload), load, ep, dcrc, os_, arch, typ, comp, name)
    return hdr + payload


def patch_uramdisk(src_uramdisk: str, dst_uramdisk: str, overlay_files: list) -> None:
    print(f"[1/4] Reading upstream {src_uramdisk} ...")
    with open(src_uramdisk, "rb") as f:
        orig_hdr = f.read(64)
        xz_data = f.read()

    print("[2/4] Decompressing upstream XZ CPIO rootfs ...")
    p = subprocess.run(["xz", "-dc"], input=xz_data, capture_output=True, check=True)
    orig_cpio = p.stdout
    print(f"      Original CPIO size: {len(orig_cpio)/1024/1024:.2f} MiB")

    replace_paths = {path.lstrip("/") for path, _, _ in overlay_files}
    kept_chunks = []
    skipped = []
    existing_dirs = set()
    max_ino = 100000

    # Parse entries losslessly
    pos = 0
    total = len(orig_cpio)
    count = 0
    while pos + 110 <= total:
        magic = orig_cpio[pos:pos + 6]
        if magic not in (b"070701", b"070702"):
            raise ValueError(f"Bad CPIO magic {magic!r} at {pos}")
        ino = int(orig_cpio[pos + 6:pos + 14], 16)
        mode = int(orig_cpio[pos + 14:pos + 22], 16)
        filesize = int(orig_cpio[pos + 54:pos + 62], 16)
        namesize = int(orig_cpio[pos + 94:pos + 102], 16)
        if ino > max_ino:
            max_ino = ino
        name_start = pos + 110
        name_end = name_start + namesize
        name = orig_cpio[name_start:name_end].rstrip(b"\x00").decode("utf-8", errors="surrogateescape")
        norm = name.lstrip("./")
        data_start = align4(name_end)
        next_pos = align4(data_start + filesize)
        if name == "TRAILER!!!":
            break
        if (mode & 0o170000) == 0o040000:
            existing_dirs.add(norm)
        # Keep an existing directory entry (its files still need it, and the overlay
        # only re-adds directories that are missing); replace everything else.
        if norm in replace_paths and (mode & 0o170000) != 0o040000:
            skipped.append(norm)
        else:
            kept_chunks.append(orig_cpio[pos:next_pos])
            count += 1
        pos = next_pos

    print(f"      Preserved {count} upstream CPIO entries; replacing {skipped}")

    now = int(time.time())
    next_ino = max_ino + 10
    added = 0
    for rel_path, mode, data in overlay_files:
        norm = rel_path.lstrip("/")
        if (mode & 0o170000) == 0o040000 and norm in existing_dirs:
            continue
        kept_chunks.append(make_newc_entry(norm, mode, data, next_ino, now))
        next_ino += 1
        added += 1

    # Add standard CPIO TRAILER!!! padded to 512-byte boundary
    trailer = make_newc_entry("TRAILER!!!", 0, b"", 0, 0)
    kept_chunks.append(trailer)
    new_cpio = b"".join(kept_chunks)
    rem = len(new_cpio) % 512
    if rem:
        new_cpio += b"\x00" * (512 - rem)

    print(f"      Added {added} Tezuka DVB-T entries; new CPIO size: {len(new_cpio)/1024/1024:.2f} MiB")
    print("[3/4] Compressing new rootfs with xz --check=crc32 (Linux kernel compatible) ...")
    p2 = subprocess.run(["xz", "-T0", "--check=crc32", "-6", "-c"], input=new_cpio, capture_output=True, check=True)
    new_xz = p2.stdout
    print(f"      Compressed XZ size: {len(new_xz)/1024/1024:.2f} MiB")

    uimg = wrap_uimage_ramdisk(new_xz, orig_hdr)
    with open(dst_uramdisk, "wb") as f:
        f.write(uimg)
    print(f"      Wrote {dst_uramdisk} ({len(uimg)/1024/1024:.2f} MiB)")


def build_overlay(root_dir: str, bin_dir: str) -> list:
    """Files baked into the ramdisk. ARM binaries come from bin_dir (<name>_arm)."""
    def rd(p):
        return open(p, "rb").read()

    overlay = [
        ("usr/bin/dvbt_rx_daemon",      0o100755, rd(os.path.join(bin_dir, "dvbt_rx_daemon_arm"))),
        ("usr/bin/dvbt_tx_daemon",      0o100755, rd(os.path.join(bin_dir, "dvbt_tx_daemon_arm"))),
        ("usr/bin/dvbt_ssdpd",          0o100755, rd(os.path.join(bin_dir, "dvbt_ssdpd_arm"))),
        ("usr/bin/ffmpeg_remux",        0o100755, rd(os.path.join(bin_dir, "ffmpeg_remux_arm"))),
        ("etc/init.d/S96plutostream",   0o100755, NOOP_DVBS2_STUB.encode("utf-8")),
        ("etc/init.d/S97datv",          0o100755, NOOP_DVBS2_STUB.encode("utf-8")),
        ("etc/init.d/S99dvbt",          0o100755, S99DVBT_SCRIPT.encode("utf-8")),
        ("root/index.html",             0o100644, rd(os.path.join(root_dir, "web", "tezuka_index.html"))),
        ("root/dvbt-web",               0o040755, b""),
        ("root/dvbt-web/index.html",    0o100644, rd(os.path.join(root_dir, "web", "index.html"))),
        ("root/dvbt-web/tx_standalone.html", 0o100644, rd(os.path.join(root_dir, "web", "tx_standalone.html"))),
        ("root/dvbt-web/tx.html",       0o100644, rd(os.path.join(root_dir, "web", "tx_standalone.html"))),
        ("root/dvbt-web/webcam.html",   0o100644, rd(os.path.join(root_dir, "web", "webcam_browser.html"))),
        ("root/dvbt-web/mpegts.js",     0o100644, rd(os.path.join(root_dir, "web", "mpegts.js"))),
        ("root/dvbt-web/h264_1slice_worker.js", 0o100644, rd(os.path.join(root_dir, "web", "h264_1slice_worker.js"))),
        ("root/dvbt-web/h264_1slice.js",        0o100644, rd(os.path.join(root_dir, "web", "h264_1slice.js"))),
        ("root/dvbt-web/h264_1slice.wasm",      0o100644, rd(os.path.join(root_dir, "web", "h264_1slice.wasm"))),
        ("root/dvbt-web/hevc_enc_worker.js",    0o100644, rd(os.path.join(root_dir, "web", "hevc_enc_worker.js"))),
        ("root/dvbt-web/hevc_enc.wasm",         0o100644, rd(os.path.join(root_dir, "web", "hevc_enc.wasm"))),
        ("root/dvbt-web/hevc_dec_worker.js",    0o100644, rd(os.path.join(root_dir, "web", "hevc_dec_worker.js"))),
        ("root/dvbt-web/hevc_dec.wasm",         0o100644, rd(os.path.join(root_dir, "web", "hevc_dec.wasm"))),
        ("root/dvbt-web/hevc_rx_player.js",     0o100644, rd(os.path.join(root_dir, "web", "hevc_rx_player.js"))),
        ("root/dvbt-web/mp2_enc.wasm",          0o100644, rd(os.path.join(root_dir, "web", "mp2_enc.wasm"))),
        ("root/DVB-T",                  0o040755, b""),
        ("root/DVB-T/index.html",       0o100644, rd(os.path.join(root_dir, "web", "index.html"))),
        ("root/DVB-T/tx_standalone.html", 0o100644, rd(os.path.join(root_dir, "web", "tx_standalone.html"))),
        ("root/DVB-T/tx.html",          0o100644, rd(os.path.join(root_dir, "web", "tx_standalone.html"))),
        ("root/DVB-T/webcam.html",      0o100644, rd(os.path.join(root_dir, "web", "webcam_browser.html"))),
        ("root/DVB-T/mpegts.js",        0o100644, rd(os.path.join(root_dir, "web", "mpegts.js"))),
        ("root/DVB-T/h264_1slice_worker.js", 0o100644, rd(os.path.join(root_dir, "web", "h264_1slice_worker.js"))),
        ("root/DVB-T/h264_1slice.js",        0o100644, rd(os.path.join(root_dir, "web", "h264_1slice.js"))),
        ("root/DVB-T/h264_1slice.wasm",      0o100644, rd(os.path.join(root_dir, "web", "h264_1slice.wasm"))),
        ("root/DVB-T/hevc_enc_worker.js",    0o100644, rd(os.path.join(root_dir, "web", "hevc_enc_worker.js"))),
        ("root/DVB-T/hevc_enc.wasm",         0o100644, rd(os.path.join(root_dir, "web", "hevc_enc.wasm"))),
        ("root/DVB-T/hevc_dec_worker.js",    0o100644, rd(os.path.join(root_dir, "web", "hevc_dec_worker.js"))),
        ("root/DVB-T/hevc_dec.wasm",         0o100644, rd(os.path.join(root_dir, "web", "hevc_dec.wasm"))),
        ("root/DVB-T/hevc_rx_player.js",     0o100644, rd(os.path.join(root_dir, "web", "hevc_rx_player.js"))),
        ("root/DVB-T/mp2_enc.wasm",          0o100644, rd(os.path.join(root_dir, "web", "mp2_enc.wasm"))),
    ]
    return overlay


def ramdisk_only(src: str, dst: str) -> int:
    root_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    bin_dir = os.path.join(root_dir, "sw")
    for n in ("dvbt_rx_daemon_arm", "dvbt_tx_daemon_arm", "dvbt_ssdpd_arm", "ffmpeg_remux_arm"):
        if not os.path.exists(os.path.join(bin_dir, n)):
            print(f"Error: missing sw/{n} (run: make arm)", file=sys.stderr)
            return 1
    patch_uramdisk(src, dst, build_overlay(root_dir, bin_dir))
    print(f"DONE: {dst}")
    return 0


def main() -> int:
    if len(sys.argv) >= 2 and sys.argv[1] == "--ramdisk":
        if len(sys.argv) != 4:
            print(f"Usage: {sys.argv[0]} --ramdisk <src uramdisk.image.xz> <dst uramdisk.image.xz>", file=sys.stderr)
            return 1
        return ramdisk_only(os.path.abspath(sys.argv[2]), os.path.abspath(sys.argv[3]))
    board = "libre"
    presets_file = None
    argv = sys.argv[1:]
    while len(argv) >= 2 and argv[0] in ("--board", "--presets"):
        if argv[0] == "--board":
            board = argv[1].lower()
        elif argv[0] == "--presets":
            presets_file = os.path.abspath(argv[1])
        argv = argv[2:]
    if board not in ("libre", "plutoskyr2"):
        print(f"Error: Unsupported --board '{board}' (expected: libre or plutoskyr2)", file=sys.stderr)
        return 1
    if presets_file and not os.path.isfile(presets_file):
        print(f"Error: Missing --presets file: {presets_file}", file=sys.stderr)
        return 1
    if len(argv) < 1:
        print(f"Usage: {sys.argv[0]} [--board libre|plutoskyr2] [--presets presets.json] <upstream_tezuka_dir> [output.zip]", file=sys.stderr)
        return 1

    root_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    upstream_dir = os.path.abspath(argv[0])
    default_zip = f"tezuka-{board}-dvbt.zip"
    out_zip = os.path.abspath(argv[1]) if len(argv) >= 2 else os.path.join(root_dir, default_zip)
    rel_dir = os.path.join(root_dir, "firmware")

    bitstream_name = "system_top_v9_1_plutoskyr2.bin" if board == "plutoskyr2" else "system_top_v9_1.bin"
    fpga_util_name = "fpga_util_v9_1_plutoskyr2.json" if board == "plutoskyr2" else "fpga_util.json"

    for req in [
        os.path.join(upstream_dir, "sdimg", "uramdisk.image.xz"),
        os.path.join(rel_dir, bitstream_name),
        os.path.join(rel_dir, "bin", "dvbt_rx_daemon_arm"),
        os.path.join(rel_dir, "bin", "dvbt_tx_daemon_arm"),
        os.path.join(rel_dir, "bin", "dvbt_ssdpd_arm"),
        os.path.join(rel_dir, "bin", "ffmpeg_remux_arm"),
        os.path.join(root_dir, "web", "tezuka_index.html"),
    ]:
        if not os.path.exists(req):
            print(f"Error: Missing required file: {req}", file=sys.stderr)
            return 1

    stage = tempfile.mkdtemp(prefix=f"tezuka_{board}_dvbt_sdimg_")
    try:
        return _build_sd_zip(root_dir, upstream_dir, out_zip, rel_dir, stage, bitstream_name, fpga_util_name, presets_file)
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def _build_sd_zip(root_dir: str, upstream_dir: str, out_zip: str, rel_dir: str, stage: str,
                  bitstream_name: str = "system_top_v9_1.bin", fpga_util_name: str = "fpga_util.json",
                  presets_file: str = None) -> int:
    pkg_name = os.path.splitext(os.path.basename(out_zip))[0]
    pkg_root = os.path.join(stage, pkg_name)
    os.makedirs(pkg_root)

    # Copy bom/ and sdimg/ base from upstream Tezuka release
    if os.path.isdir(os.path.join(upstream_dir, "bom")):
        shutil.copytree(os.path.join(upstream_dir, "bom"), os.path.join(pkg_root, "bom"))
    shutil.copytree(os.path.join(upstream_dir, "sdimg"), os.path.join(pkg_root, "sdimg"))

    # Copy flash/ recovery tools (omit stale DVB-S2 pluto.frm/pluto.dfu to prevent accidental downgrade)
    os.makedirs(os.path.join(pkg_root, "flash"), exist_ok=True)
    if os.path.isdir(os.path.join(upstream_dir, "flash", "jtag")):
        shutil.copytree(os.path.join(upstream_dir, "flash", "jtag"), os.path.join(pkg_root, "flash", "jtag"))
    for bf in ("boot.frm", "boot.dfu"):
        src_bf = os.path.join(upstream_dir, "flash", bf)
        if os.path.exists(src_bf):
            shutil.copy2(src_bf, os.path.join(pkg_root, "flash", bf))
    with open(os.path.join(pkg_root, "flash", "README.txt"), "w", encoding="utf-8") as f:
        f.write(FLASH_README)

    # Top-level docs & license
    for doc in ("LICENSE", "CREDITS.md", "README.md", "CHANGELOG.md"):
        shutil.copy2(os.path.join(root_dir, doc), os.path.join(pkg_root, doc))
    if os.path.exists(os.path.join(root_dir, "docs", "API.md")):
        shutil.copy2(os.path.join(root_dir, "docs", "API.md"), os.path.join(pkg_root, "API.md"))

    # Replace FPGA bitstreams in sdimg/ with our board-specific FPGA v7 RX+TX bitstream
    bitstream_path = os.path.join(rel_dir, bitstream_name)
    shutil.copy2(bitstream_path, os.path.join(pkg_root, "sdimg", "system_top.bin"))
    shutil.copy2(bitstream_path, os.path.join(pkg_root, "sdimg", "tezuka_top.bin"))

    # Add SD test cards and FPGA utilization metadata under sdimg/dvbt/ (mounted at /boot/dvbt/ at runtime).
    # Intentionally omit operator.json / tx_callsign.txt / tx_rf.json so first boot triggers
    # the Initial Station Setup wizard asking for the club member's callsign and generates a unique random CSPRNG OBS RTMP stream key!
    sd_dvbt = os.path.join(pkg_root, "sdimg", "dvbt")
    os.makedirs(sd_dvbt, exist_ok=True)
    for tc in ("test_pattern.ts", "test_smpte.ts", "test_motion.ts", "test_hevc.ts"):
        tc_src = os.path.join(rel_dir, "test_cards", tc)
        if os.path.exists(tc_src):
            shutil.copy2(tc_src, os.path.join(sd_dvbt, tc))
    fpga_util = os.path.join(rel_dir, fpga_util_name)
    if os.path.exists(fpga_util):
        shutil.copy2(fpga_util, os.path.join(sd_dvbt, "fpga_util.json"))
    # Pre-seed Hybrid DVB-T / DVB-T2 Core v1.0 plugin under sdimg/dvbt/cores/ for 1-click hot-swap
    hyb_bin_name = "system_top_v9_1_dvbt2_plutoskyr2.bin" if "plutoskyr2" in bitstream_name else "system_top_v9_1_dvbt2.bin"
    hyb_util_name = "fpga_util_v9_1_dvbt2_plutoskyr2.json" if "plutoskyr2" in bitstream_name else "fpga_util_v9_1_dvbt2.json"
    hyb_bin = os.path.join(rel_dir, hyb_bin_name)
    if os.path.exists(hyb_bin):
        sd_cores = os.path.join(sd_dvbt, "cores")
        os.makedirs(sd_cores, exist_ok=True)
        shutil.copy2(hyb_bin, os.path.join(sd_cores, "tezuka_dvbt2.bin"))
        hyb_util = os.path.join(rel_dir, hyb_util_name)
        if os.path.exists(hyb_util):
            shutil.copy2(hyb_util, os.path.join(sd_cores, "tezuka_dvbt2_util.json"))
        with open(os.path.join(sd_cores, "tezuka_dvbt2.json"), "w", encoding="utf-8") as cf:
            cf.write(
                '{\n'
                '  "id": "tezuka_dvbt2",\n'
                '  "name": "Tezuka Hybrid DVB-T / DVB-T2 Core v1.0",\n'
                '  "version": "1.0",\n'
                '  "hybrid": true,\n'
                '  "description": "Hybrid Combined DVB-T + DVB-T2 (2K Short LDPC, P1 Auto-Detect, H.264 / H.265 HEVC, 7 GIs, Analog NTSC) — Maia-Free",\n'
                '  "bin": "/boot/dvbt/cores/tezuka_dvbt2.bin",\n'
                '  "util": "/boot/dvbt/cores/tezuka_dvbt2_util.json",\n'
                '  "rx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],\n'
                '  "tx_modes": ["dvbt", "dvbt2"],\n'
                '  "maia": false,\n'
                '  "dvbt_rx_axi": true,\n'
                '  "dvbt_tx_axi": true\n'
                '}\n'
            )
    hw_t2_bin_name = "system_top_v10_dvbt2_hwfec_plutoskyr2.bin" if "plutoskyr2" in bitstream_name else "system_top_v10_dvbt2_hwfec.bin"
    hw_t2_util_name = "fpga_util_v10_dvbt2_hwfec_plutoskyr2.json" if "plutoskyr2" in bitstream_name else "fpga_util_v10_dvbt2_hwfec.json"
    hw_t2_bin = os.path.join(rel_dir, hw_t2_bin_name)
    if os.path.exists(hw_t2_bin):
        sd_cores = os.path.join(sd_dvbt, "cores")
        os.makedirs(sd_cores, exist_ok=True)
        shutil.copy2(hw_t2_bin, os.path.join(sd_cores, "tezuka_dvbt2_hw.bin"))
        hw_t2_util = os.path.join(rel_dir, hw_t2_util_name)
        if os.path.exists(hw_t2_util):
            shutil.copy2(hw_t2_util, os.path.join(sd_cores, "tezuka_dvbt2_hw_util.json"))
        with open(os.path.join(sd_cores, "tezuka_dvbt2_hw.json"), "w", encoding="utf-8") as cf:
            cf.write(
                '{\n'
                '  "id": "tezuka_dvbt2_hw",\n'
                '  "name": "Tezuka Dedicated HW-FEC DVB-T2 Core v1.0",\n'
                '  "version": "1.0",\n'
                '  "hybrid": false,\n'
                '  "description": "100% FPGA Hardware-FEC DVB-T2 2K TX & RX (QPSK/16/64/256-QAM, 1-6 MHz, P=30 QC-LDPC + GF(2^14) BCH, <5% ARM CPU) — Maia-Free",\n'
                '  "bin": "/boot/dvbt/cores/tezuka_dvbt2_hw.bin",\n'
                '  "util": "/boot/dvbt/cores/tezuka_dvbt2_hw_util.json",\n'
                '  "rx_modes": ["dvbt2", "ntsc_am", "ntsc_fm"],\n'
                '  "tx_modes": ["dvbt2", "dvbt"],\n'
                '  "maia": false,\n'
                '  "dvbt_rx_axi": true,\n'
                '  "dvbt_tx_axi": true\n'
                '}\n'
            )
    hyb2_bin_name = "system_top_v2_hybrid_plutoskyr2.bin" if "plutoskyr2" in bitstream_name else "system_top_v2_hybrid.bin"
    hyb2_util_name = "fpga_util_v2_hybrid_plutoskyr2.json" if "plutoskyr2" in bitstream_name else "fpga_util_v2_hybrid.json"
    hyb2_bin = os.path.join(rel_dir, hyb2_bin_name)
    if os.path.exists(hyb2_bin):
        sd_cores = os.path.join(sd_dvbt, "cores")
        os.makedirs(sd_cores, exist_ok=True)
        shutil.copy2(hyb2_bin, os.path.join(sd_cores, "tezuka_hybrid_v2.bin"))
        hyb2_util = os.path.join(rel_dir, hyb2_util_name)
        if os.path.exists(hyb2_util):
            shutil.copy2(hyb2_util, os.path.join(sd_cores, "tezuka_hybrid_v2_util.json"))
        with open(os.path.join(sd_cores, "tezuka_hybrid_v2.json"), "w", encoding="utf-8") as cf:
            cf.write(
                '{\n'
                '  "id": "tezuka_hybrid_v2",\n'
                '  "name": "Tezuka Hybrid DVB-T / DVB-T2 Core v2.0 (HW-FEC RX)",\n'
                '  "version": "2.0",\n'
                '  "hybrid": true,\n'
                '  "description": "All-in-one core: 100% HW-FEC DVB-T + DVB-T2 RX (1-6 MHz, P1 auto-switch) + Analog NTSC RX + 100% HW-FEC DVB-T TX (1-8 MHz) & Hybrid DVB-T2 TX",\n'
                '  "bin": "/boot/dvbt/cores/tezuka_hybrid_v2.bin",\n'
                '  "util": "/boot/dvbt/cores/tezuka_hybrid_v2_util.json",\n'
                '  "rx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],\n'
                '  "tx_modes": ["dvbt", "dvbt2"],\n'
                '  "maia": false,\n'
                '  "dvbt_rx_axi": true,\n'
                '  "dvbt_tx_axi": true\n'
                '}\n'
            )
    uni_bin_name = "system_top_v1_unified_plutoskyr2.bin" if "plutoskyr2" in bitstream_name else "system_top_v1_unified.bin"
    uni_util_name = "fpga_util_v1_unified_plutoskyr2.json" if "plutoskyr2" in bitstream_name else "fpga_util_v1_unified.json"
    uni_bin = os.path.join(rel_dir, uni_bin_name)
    if os.path.exists(uni_bin):
        sd_cores = os.path.join(sd_dvbt, "cores")
        os.makedirs(sd_cores, exist_ok=True)
        shutil.copy2(uni_bin, os.path.join(sd_cores, "tezuka_unified.bin"))
        uni_util = os.path.join(rel_dir, uni_util_name)
        if os.path.exists(uni_util):
            shutil.copy2(uni_util, os.path.join(sd_cores, "tezuka_unified_util.json"))
        with open(os.path.join(sd_cores, "tezuka_unified.json"), "w", encoding="utf-8") as cf:
            cf.write(
                '{\n'
                '  "id": "tezuka_unified",\n'
                '  "name": "Unified 100% HW-FEC DVB-T + DVB-T2 Core v1.0",\n'
                '  "version": "1.0",\n'
                '  "hybrid": true,\n'
                '  "description": "100% FPGA HW-FEC DVB-T TX/RX + 100% FPGA HW-FEC DVB-T2 TX/RX (QPSK/16/64/256-QAM, P=30 QC-LDPC + BCH, P1 auto-switch) + Analog NTSC TX/RX + 10 MHz GPSDO — Maia-Free",\n'
                '  "bin": "/boot/dvbt/cores/tezuka_unified.bin",\n'
                '  "util": "/boot/dvbt/cores/tezuka_unified_util.json",\n'
                '  "rx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],\n'
                '  "tx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],\n'
                '  "maia": false,\n'
                '  "dvbt_rx_axi": true,\n'
                '  "dvbt_tx_axi": true\n'
                '}\n'
            )
    if presets_file:
        import json
        with open(presets_file, "r", encoding="utf-8") as pf:
            pdata = json.load(pf)
        if not isinstance(pdata, dict) or not (isinstance(pdata.get("rx", []), list) and isinstance(pdata.get("tx", []), list)):
            raise ValueError("presets.json must be a JSON object with 'rx' and/or 'tx' arrays")
        shutil.copy2(presets_file, os.path.join(sd_dvbt, "presets.json"))

    # Build CPIO overlay baked directly into sdimg/uramdisk.image.xz
    overlay = build_overlay(root_dir, os.path.join(rel_dir, "bin"))
    patch_uramdisk(
        os.path.join(upstream_dir, "sdimg", "uramdisk.image.xz"),
        os.path.join(pkg_root, "sdimg", "uramdisk.image.xz"),
        overlay,
    )

    # Zip cleanly matching F5OEO/tezuka_fw release format
    print(f"[4/4] Creating {out_zip} ...")
    if os.path.exists(out_zip):
        os.remove(out_zip)
    with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for dirpath, dirnames, filenames in os.walk(pkg_root):
            dirnames.sort()
            filenames.sort()
            for fn in filenames:
                full = os.path.join(dirpath, fn)
                arc = os.path.relpath(full, stage)
                zf.write(full, arc)

    print(f"DONE: {out_zip} ({os.path.getsize(out_zip)/1024/1024:.2f} MiB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

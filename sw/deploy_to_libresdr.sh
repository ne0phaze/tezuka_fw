#!/usr/bin/env bash
# Deploy DVB-T ARM NEON daemons + Web UI (and optional system_top.bin)
# to LibreSDR in a SINGLE SSH connection (only ONE password prompt!) and restart live.
set -euo pipefail

HOST="${1:-192.168.2.1}"
BITSTREAM="${2:-}"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SSH_OPTS="-o ConnectTimeout=25 -o ServerAliveInterval=5 -o ServerAliveCountMax=6 -o StrictHostKeyChecking=no"

pick_arm_bin() {
    local name="$1"
    local a="${ROOT_DIR}/sw/${name}"
    local b="${ROOT_DIR}/firmware/bin/${name}"
    if [ -f "${a}" ] && [ -f "${b}" ]; then
        if [ "${b}" -nt "${a}" ]; then echo "${b}"; else echo "${a}"; fi
    elif [ -f "${a}" ]; then
        echo "${a}"
    elif [ -f "${b}" ]; then
        echo "${b}"
    fi
}

RX_BIN="$(pick_arm_bin dvbt_rx_daemon_arm)"
TX_BIN="$(pick_arm_bin dvbt_tx_daemon_arm)"
SSDP_BIN="$(pick_arm_bin dvbt_ssdpd_arm)"
FF_BIN="$(pick_arm_bin ffmpeg_remux_arm)"

if [ -z "${RX_BIN}" ] || [ -z "${TX_BIN}" ]; then
    echo "ERROR: ARM binaries missing. Run 'make build' first." >&2
    exit 1
fi

STAGE="$(mktemp -d)"
trap 'rm -rf "${STAGE}"' EXIT

mkdir -p "${STAGE}/web"
cp -f "${RX_BIN}" "${STAGE}/dvbt_rx_daemon"
cp -f "${TX_BIN}" "${STAGE}/dvbt_tx_daemon"
if [ -n "${SSDP_BIN}" ]; then cp -f "${SSDP_BIN}" "${STAGE}/dvbt_ssdpd"; fi
if [ -n "${FF_BIN}" ]; then cp -f "${FF_BIN}" "${STAGE}/ffmpeg_remux"; fi

for f in index.html tx_standalone.html webcam_browser.html mpegts.js h264_1slice_worker.js h264_1slice.js h264_1slice.wasm hevc_enc_worker.js hevc_enc.wasm hevc_dec_worker.js hevc_dec.wasm hevc_rx_player.js mp2_enc.wasm; do
    if [ -f "${ROOT_DIR}/web/${f}" ]; then cp -f "${ROOT_DIR}/web/${f}" "${STAGE}/web/${f}"; fi
done
if [ -f "${ROOT_DIR}/web/tezuka_index.html" ]; then cp -f "${ROOT_DIR}/web/tezuka_index.html" "${STAGE}/tezuka_index.html"; fi
if [ -f "${ROOT_DIR}/firmware/fpga_util.json" ]; then cp -f "${ROOT_DIR}/firmware/fpga_util.json" "${STAGE}/fpga_util.json"; fi
if [ -f "${ROOT_DIR}/firmware/test_cards/test_hevc.ts" ]; then cp -f "${ROOT_DIR}/firmware/test_cards/test_hevc.ts" "${STAGE}/test_hevc.ts"; fi
if [ -f "${ROOT_DIR}/firmware/system_top_v9_1_dvbt2.bin" ]; then
    cp -f "${ROOT_DIR}/firmware/system_top_v9_1_dvbt2.bin" "${STAGE}/tezuka_dvbt2.bin"
    if [ -f "${ROOT_DIR}/firmware/fpga_util_v9_1_dvbt2.json" ]; then
        cp -f "${ROOT_DIR}/firmware/fpga_util_v9_1_dvbt2.json" "${STAGE}/tezuka_dvbt2_util.json"
    fi
fi
if [ -f "${ROOT_DIR}/firmware/system_top_v10_dvbt2_hwfec.bin" ]; then
    cp -f "${ROOT_DIR}/firmware/system_top_v10_dvbt2_hwfec.bin" "${STAGE}/tezuka_dvbt2_hw.bin"
    if [ -f "${ROOT_DIR}/firmware/fpga_util_v10_dvbt2_hwfec.json" ]; then
        cp -f "${ROOT_DIR}/firmware/fpga_util_v10_dvbt2_hwfec.json" "${STAGE}/tezuka_dvbt2_hw_util.json"
    fi
fi
if [ -f "${ROOT_DIR}/firmware/system_top_v2_hybrid.bin" ]; then
    cp -f "${ROOT_DIR}/firmware/system_top_v2_hybrid.bin" "${STAGE}/tezuka_hybrid_v2.bin"
    if [ -f "${ROOT_DIR}/firmware/fpga_util_v2_hybrid.json" ]; then
        cp -f "${ROOT_DIR}/firmware/fpga_util_v2_hybrid.json" "${STAGE}/tezuka_hybrid_v2_util.json"
    fi
fi
if [ -f "${ROOT_DIR}/firmware/system_top_v1_unified.bin" ]; then
    cp -f "${ROOT_DIR}/firmware/system_top_v1_unified.bin" "${STAGE}/tezuka_unified.bin"
    if [ -f "${ROOT_DIR}/firmware/fpga_util_v1_unified.json" ]; then
        cp -f "${ROOT_DIR}/firmware/fpga_util_v1_unified.json" "${STAGE}/tezuka_unified_util.json"
    fi
fi
if [ -n "${BITSTREAM}" ]; then
    if [ ! -f "${BITSTREAM}" ]; then
        echo "ERROR: Bitstream file not found: ${BITSTREAM}" >&2
        exit 1
    fi
    cp -f "${BITSTREAM}" "${STAGE}/system_top.bin"
fi

# Put the remote installer script inside the tarball so the Dropbear SSH exec
# command stays tiny (<150 bytes, never hitting Dropbear's 8 KB MAX_CMD_LEN!).
cat > "${STAGE}/install_remote.sh" << 'REMOTE_SCRIPT'
#!/bin/sh
set -e
ST=/tmp/dvbt_deploy_stage

if ! grep -q " /boot " /proc/mounts 2>/dev/null; then
    echo "ERROR: /boot microSD is not mounted!" >&2
    exit 1
fi
mount -o remount,rw /boot 2>/dev/null || true
mkdir -p /root/dvbt-web /boot/dvbt/web /boot/dvbt/cores

# Safely mute RF and stop running daemons BEFORE replacing binaries (prevents FAT32/BusyBox ETXTBSY / "File exists")
SYS=/sys/bus/iio/devices/iio:device0
if [ -d "$SYS" ]; then
    [ -w "$SYS/out_voltage0_hardwaregain" ] && echo -89 > "$SYS/out_voltage0_hardwaregain" 2>/dev/null || true
    [ -w "$SYS/out_voltage1_hardwaregain" ] && echo -89 > "$SYS/out_voltage1_hardwaregain" 2>/dev/null || true
    [ -w "$SYS/out_altvoltage1_TX_LO_powerdown" ] && echo 1 > "$SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
fi
killall -q dvbt_tx_daemon ffmpeg_remux iio_writedev dvbt_rx_daemon iio_readdev dvbt_ssdpd socat iiod 2>/dev/null || true
sleep 1
killall -9 -q dvbt_tx_daemon ffmpeg_remux iio_writedev dvbt_rx_daemon iio_readdev dvbt_ssdpd socat iiod 2>/dev/null || true

put_file() {
    rm -f "$2.new"
    cp "$1" "$2.new"
    mv -f "$2.new" "$2"
}

# Persist on SD card (atomic .new -> mv avoids BusyBox FAT32 "File exists" errors)
put_file "$ST/dvbt_rx_daemon" /boot/dvbt/dvbt_rx_daemon
put_file "$ST/dvbt_tx_daemon" /boot/dvbt/dvbt_tx_daemon
if [ -f "$ST/dvbt_ssdpd" ]; then put_file "$ST/dvbt_ssdpd" /boot/dvbt/dvbt_ssdpd; fi
if [ -f "$ST/ffmpeg_remux" ]; then put_file "$ST/ffmpeg_remux" /boot/dvbt/ffmpeg_remux; fi
for wf in "$ST/web/"*; do
    [ -f "$wf" ] && put_file "$wf" "/boot/dvbt/web/$(basename "$wf")"
done
if [ -f "$ST/tezuka_index.html" ]; then put_file "$ST/tezuka_index.html" /boot/dvbt/tezuka_index.html; fi
if [ -f "$ST/fpga_util.json" ]; then
    # Only overwrite /boot/dvbt/fpga_util.json when live PL is not v9.1 (or util doesn't exist yet)
    _RXCAP=$(devmem 0x43C30020 2>/dev/null || echo "")
    _TXCAP=$(devmem 0x43C40024 2>/dev/null || echo "")
    case "$_RXCAP" in
        0x000B03FF|0x000b03ff)
            case "$_TXCAP" in
                0x000B037F|0x000b037f)
                    if [ -f "$ST/tezuka_unified_util.json" ]; then put_file "$ST/tezuka_unified_util.json" /boot/dvbt/fpga_util.json; fi
                    ;;
                *)
                    if [ -f "$ST/tezuka_hybrid_v2_util.json" ]; then put_file "$ST/tezuka_hybrid_v2_util.json" /boot/dvbt/fpga_util.json; fi
                    ;;
            esac
            ;;
        0x000A01FF|0x000a01ff)
            if [ -f "$ST/tezuka_dvbt2_hw_util.json" ]; then put_file "$ST/tezuka_dvbt2_hw_util.json" /boot/dvbt/fpga_util.json; fi
            ;;
        0x000900FF|0x000900ff)
            if [ -f "$ST/tezuka_dvbt2_util.json" ]; then put_file "$ST/tezuka_dvbt2_util.json" /boot/dvbt/fpga_util.json; fi
            ;;
        *)
            put_file "$ST/fpga_util.json" /boot/dvbt/fpga_util.json
            ;;
    esac
fi

# Install into live ramfs (/usr/bin, /root, /root/dvbt-web, /root/DVB-T)
put_file /boot/dvbt/dvbt_rx_daemon /usr/bin/dvbt_rx_daemon && chmod 755 /usr/bin/dvbt_rx_daemon
put_file /boot/dvbt/dvbt_tx_daemon /usr/bin/dvbt_tx_daemon && chmod 755 /usr/bin/dvbt_tx_daemon
if [ -f /boot/dvbt/dvbt_ssdpd ]; then
    put_file /boot/dvbt/dvbt_ssdpd /usr/bin/dvbt_ssdpd && chmod 755 /usr/bin/dvbt_ssdpd
fi
if [ -f /boot/dvbt/ffmpeg_remux ]; then
    put_file /boot/dvbt/ffmpeg_remux /usr/bin/ffmpeg_remux && chmod 755 /usr/bin/ffmpeg_remux
fi
rm -f /root/dvbt-web/* && cp /boot/dvbt/web/* /root/dvbt-web/
put_file /root/dvbt-web/tx_standalone.html /root/dvbt-web/tx.html 2>/dev/null || true
put_file /root/dvbt-web/webcam_browser.html /root/dvbt-web/webcam.html 2>/dev/null || true
rm -rf /root/DVB-T && mkdir -p /root/DVB-T && cp /root/dvbt-web/* /root/DVB-T/
if [ -f /boot/dvbt/tezuka_index.html ]; then put_file /boot/dvbt/tezuka_index.html /root/index.html; fi

# Configure boot startup (use native S99dvbt on TEZUKA SD images; autorun.sh on stock Tezuka)
if [ -x /etc/init.d/S99dvbt ]; then
    sed -i "/# BEGIN LIBRESDR-DVBT/,/# END LIBRESDR-DVBT/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
else
    sed -i "/# BEGIN LIBRESDR-DVBT/,/# END LIBRESDR-DVBT/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    printf "\n" >> /mnt/jffs2/autorun.sh
    cat >> /mnt/jffs2/autorun.sh << "EOF"
# BEGIN LIBRESDR-DVBT
(
  _SYS=/sys/bus/iio/devices/iio:device0
  if [ -d "$_SYS" ]; then
    echo -89 > "$_SYS/out_voltage0_hardwaregain" 2>/dev/null || true
    echo -89 > "$_SYS/out_voltage1_hardwaregain" 2>/dev/null || true
    echo 1   > "$_SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
  fi
  sleep 8
  killall -q zynqrx classifier pluto_stream pluto_mqtt_ctrl mqtt_pubd mosquitto mosquitto_sub api_controller.sh mqtt_longmynd.sh mqtt_obs_ctrl.sh bitrate_strategy.sh watchconsolefreq.sh iio_readdev dvbt_rx_daemon dvbt_tx_daemon ffmpeg_remux socat 2>/dev/null || true
  sleep 1
  killall -9 -q iio_readdev dvbt_rx_daemon dvbt_tx_daemon ffmpeg_remux socat 2>/dev/null || true
  sleep 1
  cp -f /boot/dvbt/dvbt_rx_daemon /usr/bin/dvbt_rx_daemon && chmod 755 /usr/bin/dvbt_rx_daemon
  [ -f /boot/dvbt/dvbt_tx_daemon ] && cp -f /boot/dvbt/dvbt_tx_daemon /usr/bin/dvbt_tx_daemon && chmod 755 /usr/bin/dvbt_tx_daemon
  [ -f /boot/dvbt/ffmpeg_remux ] && cp -f /boot/dvbt/ffmpeg_remux /usr/bin/ffmpeg_remux && chmod 755 /usr/bin/ffmpeg_remux
  mkdir -p /root/dvbt-web
  cp -f /boot/dvbt/web/* /root/dvbt-web/ 2>/dev/null || true
  [ -f /root/dvbt-web/mpegts.js ] || cp -f /root/vendor/mpegts/mpegts.js /root/dvbt-web/mpegts.js 2>/dev/null || true
  cp -f /root/dvbt-web/tx_standalone.html /root/dvbt-web/tx.html 2>/dev/null || true
  cp -f /root/dvbt-web/webcam_browser.html /root/dvbt-web/webcam.html 2>/dev/null || true
  rm -rf /root/DVB-T && mkdir -p /root/DVB-T && cp -f /root/dvbt-web/* /root/DVB-T/
  [ -f /boot/dvbt/tezuka_index.html ] && cp -f /boot/dvbt/tezuka_index.html /root/index.html
  SYS=/sys/bus/iio/devices/iio:device0
  if [ -d "$SYS" ]; then
    echo 1   > "$SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
    echo -89 > "$SYS/out_voltage0_hardwaregain" 2>/dev/null || true
    echo -89 > "$SYS/out_voltage1_hardwaregain" 2>/dev/null || true
    echo fdd > "$SYS/ensm_mode" 2>/dev/null || true
    echo 0   > "$SYS/out_voltage_filter_fir_en" 2>/dev/null || true
    echo 6857143    > "$SYS/in_voltage_sampling_frequency" 2>/dev/null || true
    echo 6500000    > "$SYS/in_voltage_rf_bandwidth" 2>/dev/null || true
    echo 1255000000 > "$SYS/out_altvoltage0_RX_LO_frequency" 2>/dev/null || true
    echo slow_attack > "$SYS/in_voltage0_gain_control_mode" 2>/dev/null || true
  fi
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
  TX_MAGIC=$(devmem 0x43C40004 2>/dev/null)
  if [ "$TX_MAGIC" = "0x44565458" ] && [ -x /usr/bin/dvbt_tx_daemon ]; then
    /usr/bin/dvbt_tx_daemon -p 8089 -f 0x43C40000 -H /root/dvbt-web/tx_standalone.html -t /boot/dvbt/test_pattern.ts >/tmp/dvbt_tx.log 2>&1 </dev/null &
  fi
  if ! pidof maia-httpd >/dev/null 2>&1; then
    sh -c 'echo $$ > /tmp/dvbt_web80.pid; exec socat TCP-LISTEN:80,reuseaddr,fork,nodelay TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay' >/dev/null 2>&1 </dev/null &
    if [ -f /mnt/jffs2/maia-httpd.crt ] && [ -f /mnt/jffs2/maia-httpd.key ]; then
      sh -c 'echo $$ > /tmp/dvbt_web443.pid; OPENSSL_CONF=/tmp/dvbt_openssl.cnf exec socat OPENSSL-LISTEN:443,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay' >/dev/null 2>&1 </dev/null &
    fi
  fi
  case "$(tr -d "\000" < /proc/device-tree/model 2>/dev/null)" in *PlutoSky*) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null) ;; *Pluto*) RX_MAGIC=none ;; *) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null) ;; esac
  if [ "$RX_MAGIC" = "0x44564254" ]; then
    exec nice -n -10 /usr/bin/dvbt_rx_daemon -D -f 0x43C30000 -g 0 -r 1/2 -w 8088 -W /root/dvbt-web \
      >/tmp/dvbt_rx.log 2>&1
  fi
) </dev/null >/dev/null 2>&1 &
# END LIBRESDR-DVBT
EOF
    chmod 755 /mnt/jffs2/autorun.sh
fi

if [ -f "$ST/test_hevc.ts" ]; then
    put_file "$ST/test_hevc.ts" /boot/dvbt/test_hevc.ts
fi
if [ -f "$ST/tezuka_dvbt2.bin" ]; then
    mkdir -p /boot/dvbt/cores
    put_file "$ST/tezuka_dvbt2.bin" /boot/dvbt/cores/tezuka_dvbt2.bin
    if [ -f "$ST/tezuka_dvbt2_util.json" ]; then
        put_file "$ST/tezuka_dvbt2_util.json" /boot/dvbt/cores/tezuka_dvbt2_util.json
    fi
    cat > /boot/dvbt/cores/tezuka_dvbt2.json << 'T2JSON'
{
  "id": "tezuka_dvbt2",
  "name": "Tezuka Hybrid DVB-T / DVB-T2 Core v1.0",
  "version": "1.0",
  "hybrid": true,
  "description": "Hybrid Combined DVB-T + DVB-T2 (2K Short LDPC, P1 Auto-Detect, H.264 / H.265 HEVC, 7 GIs, Analog NTSC) — Maia-Free",
  "bin": "/boot/dvbt/cores/tezuka_dvbt2.bin",
  "util": "/boot/dvbt/cores/tezuka_dvbt2_util.json",
  "rx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],
  "tx_modes": ["dvbt", "dvbt2"],
  "maia": false,
  "dvbt_rx_axi": true,
  "dvbt_tx_axi": true
}
T2JSON
fi
if [ -f "$ST/tezuka_dvbt2_hw.bin" ]; then
    mkdir -p /boot/dvbt/cores
    put_file "$ST/tezuka_dvbt2_hw.bin" /boot/dvbt/cores/tezuka_dvbt2_hw.bin
    if [ -f "$ST/tezuka_dvbt2_hw_util.json" ]; then
        put_file "$ST/tezuka_dvbt2_hw_util.json" /boot/dvbt/cores/tezuka_dvbt2_hw_util.json
    fi
    cat > /boot/dvbt/cores/tezuka_dvbt2_hw.json << 'T2HWJSON'
{
  "id": "tezuka_dvbt2_hw",
  "name": "Tezuka Dedicated HW-FEC DVB-T2 Core v1.0",
  "version": "1.0",
  "hybrid": false,
  "description": "100% FPGA Hardware-FEC DVB-T2 2K TX & RX (QPSK/16/64/256-QAM, 1-6 MHz, P=30 QC-LDPC + GF(2^14) BCH, <5% ARM CPU) — Maia-Free",
  "bin": "/boot/dvbt/cores/tezuka_dvbt2_hw.bin",
  "util": "/boot/dvbt/cores/tezuka_dvbt2_hw_util.json",
  "rx_modes": ["dvbt2", "ntsc_am", "ntsc_fm"],
  "tx_modes": ["dvbt2", "dvbt"],
  "maia": false,
  "dvbt_rx_axi": true,
  "dvbt_tx_axi": true
}
T2HWJSON
fi
if [ -f "$ST/tezuka_hybrid_v2.bin" ]; then
    mkdir -p /boot/dvbt/cores
    put_file "$ST/tezuka_hybrid_v2.bin" /boot/dvbt/cores/tezuka_hybrid_v2.bin
    if [ -f "$ST/tezuka_hybrid_v2_util.json" ]; then
        put_file "$ST/tezuka_hybrid_v2_util.json" /boot/dvbt/cores/tezuka_hybrid_v2_util.json
    fi
    cat > /boot/dvbt/cores/tezuka_hybrid_v2.json << 'HYBV2JSON'
{
  "id": "tezuka_hybrid_v2",
  "name": "Tezuka Hybrid DVB-T / DVB-T2 Core v2.0 (HW-FEC RX)",
  "version": "2.0",
  "hybrid": true,
  "description": "All-in-one core: 100% HW-FEC DVB-T + DVB-T2 RX (1-6 MHz, P1 auto-switch) + Analog NTSC RX + 100% HW-FEC DVB-T TX (1-8 MHz) & Hybrid DVB-T2 TX",
  "bin": "/boot/dvbt/cores/tezuka_hybrid_v2.bin",
  "util": "/boot/dvbt/cores/tezuka_hybrid_v2_util.json",
  "rx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],
  "tx_modes": ["dvbt", "dvbt2"],
  "maia": false,
  "dvbt_rx_axi": true,
  "dvbt_tx_axi": true
}
HYBV2JSON
fi
if [ -f "$ST/tezuka_unified.bin" ]; then
    mkdir -p /boot/dvbt/cores
    put_file "$ST/tezuka_unified.bin" /boot/dvbt/cores/tezuka_unified.bin
    if [ -f "$ST/tezuka_unified_util.json" ]; then
        put_file "$ST/tezuka_unified_util.json" /boot/dvbt/cores/tezuka_unified_util.json
    fi
    cat > /boot/dvbt/cores/tezuka_unified.json << 'UNIJSON'
{
  "id": "tezuka_unified",
  "name": "Unified 100% HW-FEC DVB-T + DVB-T2 Core v1.0",
  "version": "1.0",
  "hybrid": true,
  "description": "100% FPGA HW-FEC DVB-T TX/RX + 100% FPGA HW-FEC DVB-T2 TX/RX (QPSK/16/64/256-QAM, P=30 QC-LDPC + BCH, P1 auto-switch) + Analog NTSC TX/RX + 10 MHz GPSDO — Maia-Free",
  "bin": "/boot/dvbt/cores/tezuka_unified.bin",
  "util": "/boot/dvbt/cores/tezuka_unified_util.json",
  "rx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],
  "tx_modes": ["dvbt", "dvbt2", "ntsc_am", "ntsc_fm"],
  "maia": false,
  "dvbt_rx_axi": true,
  "dvbt_tx_axi": true
}
UNIJSON
fi

if [ -f "$ST/system_top.bin" ]; then
    echo "=== Backing up /boot/system_top.bin and flashing new bitstream ==="
    [ -f /boot/system_top.bin.orig ] || cp /boot/system_top.bin /boot/system_top.bin.orig 2>/dev/null || true
    put_file "$ST/system_top.bin" /boot/system_top.bin
    put_file "$ST/system_top.bin" /boot/tezuka_top.bin 2>/dev/null || true
    rm -rf "$ST"
    sync
    echo "=== Rebooting LibreSDR to load new FPGA bitstream... ==="
    reboot
    exit 0
fi

rm -rf "$ST"
sync

# Restart RX + TX daemons live (already safely muted & stopped above)
echo "=== Starting updated DVB-T/T2 RX & TX daemons live ==="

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

if [ -x /usr/sbin/iiod ]; then
    /usr/sbin/iiod -D -n 1 >/dev/null 2>&1 </dev/null &
fi
if [ -x /usr/bin/dvbt_ssdpd ]; then
    /usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null &
fi
TX_MAGIC=$(devmem 0x43C40004 2>/dev/null || true)
if [ "$TX_MAGIC" = "0x44565458" ] && [ -x /usr/bin/dvbt_tx_daemon ]; then
    /usr/bin/dvbt_tx_daemon -p 8089 -f 0x43C40000 -H /root/dvbt-web/tx_standalone.html -t /boot/dvbt/test_pattern.ts >/tmp/dvbt_tx.log 2>&1 </dev/null &
fi
if ! pidof maia-httpd >/dev/null 2>&1; then
    sh -c 'echo $$ > /tmp/dvbt_web80.pid; exec socat TCP-LISTEN:80,reuseaddr,fork,nodelay TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay' >/dev/null 2>&1 </dev/null &
    if [ -f /mnt/jffs2/maia-httpd.crt ] && [ -f /mnt/jffs2/maia-httpd.key ]; then
        sh -c 'echo $$ > /tmp/dvbt_web443.pid; OPENSSL_CONF=/tmp/dvbt_openssl.cnf exec socat OPENSSL-LISTEN:443,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay' >/dev/null 2>&1 </dev/null &
    fi
fi
case "$(tr -d "\000" < /proc/device-tree/model 2>/dev/null)" in *PlutoSky*) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null || true) ;; *Pluto*) RX_MAGIC=none ;; *) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null || true) ;; esac
if [ "$RX_MAGIC" = "0x44564254" ] && [ -x /usr/bin/dvbt_rx_daemon ]; then
    nice -n -10 /usr/bin/dvbt_rx_daemon -D -f 0x43C30000 -g 0 -r 1/2 -w 8088 -W /root/dvbt-web \
      >/tmp/dvbt_rx.log 2>&1 </dev/null &
fi
sleep 1
echo "=== Active daemons ==="
ps | grep -E "dvbt_rx_daemon|dvbt_tx_daemon|dvbt_ssdpd|ffmpeg_remux" | grep -v grep || true
echo "=== Done! Reload your browser tab (Ctrl+Shift+R) ==="
REMOTE_SCRIPT
chmod 755 "${STAGE}/install_remote.sh"

echo "=== Deploying LibreSDR DVB-T RX + TX to root@${HOST} (single SSH prompt) ==="
tar -czf - -C "${STAGE}" . | ssh ${SSH_OPTS} "root@${HOST}" 'ST=/tmp/dvbt_deploy_stage; rm -rf "$ST" && mkdir -p "$ST" && gzip -dc | tar -xf - -C "$ST" && sh "$ST/install_remote.sh"'

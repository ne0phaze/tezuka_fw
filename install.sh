#!/usr/bin/env bash
# ============================================================================
# Interactive One-Command Installer for ne0phaze/tezuka_fw (DVB-T, FPGA v8)
# ============================================================================
# Prompts for LibreSDR IP, SSH credentials, optional callsign, and installs
# the prebuilt FPGA v8 bitstream (4-bit HW RX FEC, circular cp_backoff,
# 20-DSP TX FIR, 1x full-rate 64-QAM 7/8), fpga_util.json, hardened ARM
# daemons, Web UI (/DVB-T/ + Tezuka Dashboard + Local 1-Slice WASM), SD test
# cards, and boot startup.
#
# Usage:
#   ./install.sh
# ============================================================================
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REL_DIR="${ROOT_DIR}/firmware"
BITSTREAM="${REL_DIR}/system_top_v8.bin"

if [ ! -d "${REL_DIR}" ] || [ ! -f "${BITSTREAM}" ]; then
    echo "Error: Release directory or system_top_v8.bin not found in ${REL_DIR}" >&2
    exit 1
fi

echo "============================================================"
echo "  Tezuka FW — DVB-T Installer (FPGA v8)"
echo "============================================================"
echo ""
echo "Prerequisite: LibreSDR booted from microSD (/boot mounted) with SSH."
echo ""

# 1. Interactive prompts
read -r -p "LibreSDR IP address [192.168.2.1]: " SDR_IP
SDR_IP="${SDR_IP:-192.168.2.1}"

read -r -p "SSH username [root]: " SDR_USER
SDR_USER="${SDR_USER:-root}"

read -r -s -p "SSH password (leave blank to use SSH keys): " SDR_PASS
echo ""

read -r -p "Station Callsign / Service Name for SDT (leave blank to keep existing): " CALLSIGN
CALLSIGN="$(printf '%s' "${CALLSIGN}" | tr -cd 'A-Za-z0-9_ -' | tr 'a-z' 'A-Z' | cut -c1-31)"

# Temporary askpass helper (auto-deleted on exit/interrupt)
ASKPASS=""
STAGE=""
cleanup() {
    [ -n "${ASKPASS}" ] && rm -f "${ASKPASS}"
    [ -n "${STAGE}" ]   && rm -rf "${STAGE}"
}
trap cleanup EXIT INT TERM

SSH_OPTS=(-o ConnectTimeout=20 -o StrictHostKeyChecking=no)
run_ssh() {
    if [ -n "${ASKPASS}" ]; then
        DISPLAY=:0 SSH_ASKPASS="${ASKPASS}" SSH_ASKPASS_REQUIRE=force ssh "${SSH_OPTS[@]}" "$@"
    else
        ssh "${SSH_OPTS[@]}" "$@"
    fi
}

if [ -n "${SDR_PASS}" ]; then
    ASKPASS="$(mktemp "${TMPDIR:-/tmp}/.tezuka_askpass.XXXXXX")"
    chmod 700 "${ASKPASS}"
    printf '#!/bin/sh\nprintf "%%s\\n" %q\n' "${SDR_PASS}" > "${ASKPASS}"
fi
unset SDR_PASS

echo ""
echo "=== 1/4 Verifying release package checksums ==="
(cd "${REL_DIR}" && sha256sum -c SHA256SUMS.txt)

echo ""
echo "=== 2/4 Connecting to ${SDR_USER}@${SDR_IP} ==="
BOARD_INFO="$(run_ssh -n "${SDR_USER}@${SDR_IP}" '
    if ! grep -q " /boot " /proc/mounts 2>/dev/null; then
        echo "NO_SD_BOOT"
        exit 0
    fi
    # Pluto+ (xc7z010): the Pluto TX-only image has no RX core at 0x43C30000
    # (unmapped). The PlutoSky R2 (xc7z020) gets its own RX + TX bitstream.
    BOARD=libre
    case "$(tr -d "\000" < /proc/device-tree/model 2>/dev/null)" in *PlutoSky*) BOARD=plutoskyr2 ;; *Pluto*) echo "PLUTO"; exit 0 ;; esac
    RX_M=$(devmem 0x43C30004 2>/dev/null || echo 0x0)
    TX_M=$(devmem 0x43C40004 2>/dev/null || echo 0x0)
    RX_V=$(devmem 0x43C30020 2>/dev/null || echo 0x0)
    TX_V=$(devmem 0x43C40024 2>/dev/null || echo 0x0)
    HAS_S99=0
    [ -x /etc/init.d/S99dvbt ] && HAS_S99=1
    echo "OK ${RX_M} ${TX_M} ${RX_V} ${TX_V} ${HAS_S99} ${BOARD}"
')" || {
    echo "Error: Could not connect to ${SDR_USER}@${SDR_IP} (check IP, power, and SSH credentials)." >&2
    exit 1
}

if [ "${BOARD_INFO}" = "PLUTO" ]; then
    echo "ERROR: ${SDR_IP} is a Pluto/Pluto+. This installer is for the LibreSDR (xc7z020) only." >&2
    echo "       Build the Pluto+ TX-only image with BOARD=plutoplus scripts/build_bitstream.sh and" >&2
    echo "       flash it with sw/deploy_to_libresdr.sh ${SDR_IP} build/bitstream-plutoplus/system_top.bin" >&2
    exit 1
fi

if [ "${BOARD_INFO}" = "NO_SD_BOOT" ]; then
    echo "ERROR: /boot is NOT a mounted microSD partition on ${SDR_IP}!" >&2
    echo "       Reseat the microSD card and reboot so we never write into ramfs or onboard QSPI flash." >&2
    exit 1
fi

RX_MAGIC="$(echo "${BOARD_INFO}" | awk '{print $2}')"
TX_MAGIC="$(echo "${BOARD_INFO}" | awk '{print $3}')"
RX_CAP="$(echo "${BOARD_INFO}"   | awk '{print $4}')"
TX_CAP="$(echo "${BOARD_INFO}"   | awk '{print $5}')"
HAS_S99="$(echo "${BOARD_INFO}"  | awk '{print $6}')"
BOARD="$(echo "${BOARD_INFO}"    | awk '{print $7}')"

# Both LibreSDR and PlutoSky R2 use FPGA v8 bitstreams (RX=0x0008000F, TX=0x0008007F).
FPGA_UTIL="${REL_DIR}/fpga_util.json"
ALLSTAR_BITSTREAM="${REL_DIR}/allstar_fm.bin"
ALLSTAR_UTIL="${REL_DIR}/fpga_util_allstar.json"
EXP_RX_CAP="0x0008000F"
EXP_TX_CAP="0x0008007F"
FPGA_VER_LBL="v8"
if [ "${BOARD}" = "plutoskyr2" ]; then
    BITSTREAM="${REL_DIR}/system_top_v8_plutoskyr2.bin"
    FPGA_UTIL="${REL_DIR}/fpga_util_plutoskyr2.json"
    ALLSTAR_BITSTREAM="${REL_DIR}/allstar_fm_plutoskyr2.bin"
    ALLSTAR_UTIL="${REL_DIR}/fpga_util_allstar_plutoskyr2.json"
    echo "Detected PlutoSky R2: installing its FPGA v8 bitstream ($(basename "${BITSTREAM}")) + AllStar core."
    echo "NOTE: on boards with the always-on PA, bench-test into a dummy load or attenuator."
    [ -f "${BITSTREAM}" ] || { echo "Error: ${BITSTREAM} not found" >&2; exit 1; }
fi

if [ "${RX_MAGIC}" = "0x44564254" ] && [ "${TX_MAGIC}" = "0x44565458" ] && [ "${TX_CAP}" = "${EXP_TX_CAP}" ] && [ "${RX_CAP}" = "${EXP_RX_CAP}" ]; then
    echo "Detected existing FPGA ${FPGA_VER_LBL} bitstream (RX=${RX_CAP}, TX=${TX_CAP})."
    read -r -p "Re-flash FPGA ${FPGA_VER_LBL} bitstream ($(basename "${BITSTREAM}"))? [y/N]: " FLASH_ANS
    FLASH_FPGA=0
    case "${FLASH_ANS}" in [yY]|[yY][eE][sS]) FLASH_FPGA=1 ;; esac
elif [ "${RX_MAGIC}" = "0x44564254" ] && [ "${TX_MAGIC}" = "0x44565458" ]; then
    echo "Detected older FPGA bitstream (RX=${RX_CAP}, TX=${TX_CAP})."
    read -r -p "Upgrade to FPGA ${FPGA_VER_LBL} bitstream ($(basename "${BITSTREAM}"))? [Y/n]: " FLASH_ANS
    FLASH_FPGA=1
    case "${FLASH_ANS}" in [nN]|[nN][oO]) FLASH_FPGA=0 ;; esac
else
    echo "DVB-T FPGA cores not yet installed (RX=${RX_MAGIC}, TX=${TX_MAGIC})."
    read -r -p "Flash DVB-T FPGA ${FPGA_VER_LBL} bitstream (backs up stock to system_top.bin.orig)? [Y/n]: " FLASH_ANS
    FLASH_FPGA=1
    case "${FLASH_ANS}" in [nN]|[nN][oO]) FLASH_FPGA=0 ;; esac
fi

if [ "${FLASH_FPGA}" -eq 1 ]; then
    read -r -p "Reboot LibreSDR automatically to load FPGA ${FPGA_VER_LBL}? [Y/n]: " REBOOT_ANS
    DO_REBOOT=1
    case "${REBOOT_ANS}" in [nN]|[nN][oO]) DO_REBOOT=0 ;; esac
else
    read -r -p "Reboot LibreSDR after install (N = live-restart daemons without reboot)? [y/N]: " REBOOT_ANS
    DO_REBOOT=0
    case "${REBOOT_ANS}" in [yY]|[yY][eE][sS]) DO_REBOOT=1 ;; esac
fi

echo ""
echo "=== 3/4 Staging & uploading ARM binaries, Web UI, test cards$([ "${FLASH_FPGA}" -eq 1 ] && echo ", and FPGA ${FPGA_VER_LBL}") ==="
STAGE="$(mktemp -d "${TMPDIR:-/tmp}/.tezuka_stage.XXXXXX")"
mkdir -p "${STAGE}/web" "${STAGE}/test_cards"
cp -f "${REL_DIR}/bin/dvbt_rx_daemon_arm" "${STAGE}/dvbt_rx_daemon"
cp -f "${REL_DIR}/bin/dvbt_tx_daemon_arm" "${STAGE}/dvbt_tx_daemon"
cp -f "${REL_DIR}/bin/dvbt_ssdpd_arm"     "${STAGE}/dvbt_ssdpd"
cp -f "${REL_DIR}/bin/ffmpeg_remux_arm"   "${STAGE}/ffmpeg_remux"
[ -f "${REL_DIR}/bin/allstar_daemon_arm" ] && cp -f "${REL_DIR}/bin/allstar_daemon_arm" "${STAGE}/allstar_daemon"
[ -f "${ALLSTAR_BITSTREAM}" ] && cp -f "${ALLSTAR_BITSTREAM}" "${STAGE}/allstar_fm.bin"
[ -f "${ALLSTAR_UTIL}" ] && cp -f "${ALLSTAR_UTIL}" "${STAGE}/allstar_fm_util.json"
[ -f "${FPGA_UTIL}" ] && cp -f "${FPGA_UTIL}" "${STAGE}/fpga_util.json"
cp -f "${REL_DIR}/test_cards/"test_*.ts   "${STAGE}/test_cards/"
for f in index.html tx_standalone.html webcam_browser.html mpegts.js h264_1slice_worker.js h264_1slice.js h264_1slice.wasm mp2_enc.wasm; do
    [ -f "${ROOT_DIR}/web/${f}" ] && cp -f "${ROOT_DIR}/web/${f}" "${STAGE}/web/${f}"
done
[ -f "${ROOT_DIR}/web/tezuka_index.html" ] && cp -f "${ROOT_DIR}/web/tezuka_index.html" "${STAGE}/tezuka_index.html"
if [ "${FLASH_FPGA}" -eq 1 ]; then
    cp -f "${BITSTREAM}" "${STAGE}/system_top.bin"
fi
if [ -n "${CALLSIGN}" ]; then
    printf '%s\n' "${CALLSIGN}" > "${STAGE}/new_callsign.txt"
fi

echo "=== 4/4 Installing onto microSD (/boot/dvbt/) & configuring startup ==="
# The board-side script travels inside the tarball and runs from there: passed as
# the SSH command it would exceed Dropbear's MAX_CMD_LEN (9000 bytes), and
# Dropbear then drops the connection ("Connection reset by peer").
cat > "${STAGE}/remote_install.sh" << 'REMOTE'
set -e
if ! grep -q " /boot " /proc/mounts 2>/dev/null; then
    echo "ERROR: /boot SD card is not mounted!" >&2
    exit 1
fi
ST=/tmp/dvbt_install_stage
mkdir -p /root/dvbt-web /root/DVB-T /boot/dvbt/web /boot/dvbt/cores

# Persist on microSD card (/boot/dvbt/) — preserves existing auth/users/operator/tx_rf JSON configs!
cp -f "$ST/dvbt_rx_daemon" /boot/dvbt/dvbt_rx_daemon
cp -f "$ST/dvbt_tx_daemon" /boot/dvbt/dvbt_tx_daemon
cp -f "$ST/dvbt_ssdpd"     /boot/dvbt/dvbt_ssdpd
cp -f "$ST/ffmpeg_remux"   /boot/dvbt/ffmpeg_remux
[ -f "$ST/allstar_daemon" ] && cp -f "$ST/allstar_daemon" /boot/dvbt/allstar_daemon
[ -f "$ST/allstar_fm.bin" ] && cp -f "$ST/allstar_fm.bin" /boot/dvbt/cores/allstar_fm.bin
[ -f "$ST/allstar_fm_util.json" ] && cp -f "$ST/allstar_fm_util.json" /boot/dvbt/cores/allstar_fm_util.json
[ -f "$ST/fpga_util.json" ] && cp -f "$ST/fpga_util.json" /boot/dvbt/fpga_util.json
cp -f "$ST/test_cards/"test_*.ts /boot/dvbt/
cp -f "$ST/web/"* /boot/dvbt/web/
[ -f "$ST/tezuka_index.html" ] && cp -f "$ST/tezuka_index.html" /boot/dvbt/tezuka_index.html
if [ -f "$ST/new_callsign.txt" ]; then
    cp -f "$ST/new_callsign.txt" /boot/dvbt/tx_callsign.txt
fi

# Install into live ramfs (/usr/bin, /root/dvbt-web, /root/DVB-T, /root/index.html)
cp -f /boot/dvbt/dvbt_rx_daemon /usr/bin/dvbt_rx_daemon.new && chmod 755 /usr/bin/dvbt_rx_daemon.new && mv -f /usr/bin/dvbt_rx_daemon.new /usr/bin/dvbt_rx_daemon
cp -f /boot/dvbt/dvbt_tx_daemon /usr/bin/dvbt_tx_daemon.new && chmod 755 /usr/bin/dvbt_tx_daemon.new && mv -f /usr/bin/dvbt_tx_daemon.new /usr/bin/dvbt_tx_daemon
cp -f /boot/dvbt/dvbt_ssdpd     /usr/bin/dvbt_ssdpd.new     && chmod 755 /usr/bin/dvbt_ssdpd.new     && mv -f /usr/bin/dvbt_ssdpd.new     /usr/bin/dvbt_ssdpd
cp -f /boot/dvbt/ffmpeg_remux   /usr/bin/ffmpeg_remux.new   && chmod 755 /usr/bin/ffmpeg_remux.new   && mv -f /usr/bin/ffmpeg_remux.new   /usr/bin/ffmpeg_remux
[ -f /boot/dvbt/allstar_daemon ] && cp -f /boot/dvbt/allstar_daemon /usr/bin/allstar_daemon.new && chmod 755 /usr/bin/allstar_daemon.new && mv -f /usr/bin/allstar_daemon.new /usr/bin/allstar_daemon
cp -f /boot/dvbt/web/* /root/dvbt-web/
cp -f /root/dvbt-web/tx_standalone.html /root/dvbt-web/tx.html 2>/dev/null || true
cp -f /root/dvbt-web/webcam_browser.html /root/dvbt-web/webcam.html 2>/dev/null || true
rm -rf /root/DVB-T && mkdir -p /root/DVB-T && cp -f /root/dvbt-web/* /root/DVB-T/
[ -f /boot/dvbt/tezuka_index.html ] && cp -f /boot/dvbt/tezuka_index.html /root/index.html

# Startup hook: if native SD-image S99dvbt exists, keep onboard QSPI /mnt/jffs2 clean!
if [ -x /etc/init.d/S99dvbt ]; then
    echo "Detected native SD-image /etc/init.d/S99dvbt — keeping onboard QSPI /mnt/jffs2/autorun.sh clean."
    sed -i "/# BEGIN LIBRESDR-DVBT/,/# END LIBRESDR-DVBT/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    sed -i "/# BEGIN LIBRESDR-SSDP/,/# END LIBRESDR-SSDP/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    if ! grep -q "dvbt_ssdpd" /etc/init.d/S99dvbt 2>/dev/null; then
        # Older SD-image S99dvbt does not launch dvbt_ssdpd yet; add minimal boot hook.
        touch /mnt/jffs2/autorun.sh
        cat >> /mnt/jffs2/autorun.sh << "HOOK"
# BEGIN LIBRESDR-SSDP
[ -f /boot/dvbt/dvbt_ssdpd ] && ( sleep 15; cp -f /boot/dvbt/dvbt_ssdpd /usr/bin/dvbt_ssdpd && chmod 755 /usr/bin/dvbt_ssdpd && exec /usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null ) </dev/null >/dev/null 2>&1 &
# END LIBRESDR-SSDP
HOOK
        chmod 755 /mnt/jffs2/autorun.sh
    fi
else
    touch /mnt/jffs2/autorun.sh
    sed -i "/# BEGIN LIBRESDR-DVBT/,/# END LIBRESDR-DVBT/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    sed -i "/# BEGIN LIBRESDR-SSDP/,/# END LIBRESDR-SSDP/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    sed -i "/# LibreSDR Standalone Full-Duplex FPGA/,/) <\/dev\/null/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    sed -i "/# Restore LibreSDR DVB-T/,/^fi$/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    sed -i "/^[[:space:]]*$/d" /mnt/jffs2/autorun.sh 2>/dev/null || true
    printf "\n" >> /mnt/jffs2/autorun.sh
    cat >> /mnt/jffs2/autorun.sh << "EOF"
# BEGIN LIBRESDR-DVBT
if [ -f /var/run/dvbt_autorun.pid ]; then
  OLD_PID=$(cat /var/run/dvbt_autorun.pid 2>/dev/null)
  [ -n "$OLD_PID" ] && kill "$OLD_PID" 2>/dev/null || true
fi
for _ in 1 2 3 4 5; do
  grep -q " /boot " /proc/mounts 2>/dev/null && break
  sleep 1
done
if grep -q " /boot " /proc/mounts 2>/dev/null && [ -d /boot/dvbt ]; then
  mkdir -p /root/dvbt-web /root/DVB-T
  cp -f /boot/dvbt/web/* /root/dvbt-web/ 2>/dev/null || true
  [ -f /root/dvbt-web/mpegts.js ] || cp -f /root/vendor/mpegts/mpegts.js /root/dvbt-web/mpegts.js 2>/dev/null || true
  cp -f /root/dvbt-web/tx_standalone.html /root/dvbt-web/tx.html 2>/dev/null || true
  cp -f /root/dvbt-web/webcam_browser.html /root/dvbt-web/webcam.html 2>/dev/null || true
  cp -f /root/dvbt-web/* /root/DVB-T/ 2>/dev/null || true
  [ -f /boot/dvbt/tezuka_index.html ] && cp -f /boot/dvbt/tezuka_index.html /root/index.html
  # Mute both TX ports right away: until the TX daemon starts, the AD9361 sits at
  # its boot defaults (TX LO on, -10 dB), which an always-on PA (PlutoSky) amplifies.
  _SYS=/sys/bus/iio/devices/iio:device0
  if [ -d "$_SYS" ]; then
    echo -89 > "$_SYS/out_voltage0_hardwaregain" 2>/dev/null || true
    echo -89 > "$_SYS/out_voltage1_hardwaregain" 2>/dev/null || true
    echo 1   > "$_SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
  fi
  (
    echo $$ > /var/run/dvbt_autorun.pid
    sleep 8
    killall -q zynqrx classifier pluto_stream pluto_mqtt_ctrl mqtt_pubd mosquitto mosquitto_sub api_controller.sh mqtt_longmynd.sh mqtt_obs_ctrl.sh bitrate_strategy.sh watchconsolefreq.sh iio_readdev dvbt_rx_daemon dvbt_tx_daemon dvbt_ssdpd ffmpeg_remux socat 2>/dev/null || true
    sleep 1
    killall -9 -q iio_readdev dvbt_rx_daemon dvbt_tx_daemon dvbt_ssdpd ffmpeg_remux socat 2>/dev/null || true
    sleep 1

    cp -f /boot/dvbt/dvbt_rx_daemon /usr/bin/dvbt_rx_daemon && chmod 755 /usr/bin/dvbt_rx_daemon
    [ -f /boot/dvbt/dvbt_tx_daemon ] && cp -f /boot/dvbt/dvbt_tx_daemon /usr/bin/dvbt_tx_daemon && chmod 755 /usr/bin/dvbt_tx_daemon
    [ -f /boot/dvbt/dvbt_ssdpd ]     && cp -f /boot/dvbt/dvbt_ssdpd /usr/bin/dvbt_ssdpd && chmod 755 /usr/bin/dvbt_ssdpd
    [ -f /boot/dvbt/ffmpeg_remux ]   && cp -f /boot/dvbt/ffmpeg_remux /usr/bin/ffmpeg_remux && chmod 755 /usr/bin/ffmpeg_remux
    mkdir -p /root/dvbt-web /root/DVB-T
    cp -f /boot/dvbt/web/* /root/dvbt-web/ 2>/dev/null || true
    [ -f /root/dvbt-web/mpegts.js ] || cp -f /root/vendor/mpegts/mpegts.js /root/dvbt-web/mpegts.js 2>/dev/null || true
    cp -f /root/dvbt-web/tx_standalone.html /root/dvbt-web/tx.html 2>/dev/null || true
    cp -f /root/dvbt-web/webcam_browser.html /root/dvbt-web/webcam.html 2>/dev/null || true
    cp -f /root/dvbt-web/* /root/DVB-T/ 2>/dev/null || true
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
      OPENSSL_CONF=/tmp/dvbt_openssl.cnf socat OPENSSL-LISTEN:8488,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8088,nodelay >/dev/null 2>&1 </dev/null &
      OPENSSL_CONF=/tmp/dvbt_openssl.cnf socat OPENSSL-LISTEN:8489,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8089,nodelay >/dev/null 2>&1 </dev/null &
    fi

    if [ -x /usr/bin/dvbt_ssdpd ]; then
      /usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null &
    fi

    TX_MAGIC=$(devmem 0x43C40004 2>/dev/null)
    if [ "$TX_MAGIC" = "0x44565458" ] && [ -x /usr/bin/dvbt_tx_daemon ]; then
      /usr/bin/dvbt_tx_daemon -p 8089 -f 0x43C40000 -H /root/dvbt-web/tx_standalone.html -t /boot/dvbt/test_pattern.ts >/tmp/dvbt_tx.log 2>&1 </dev/null &
    fi

    case "$(tr -d "\000" < /proc/device-tree/model 2>/dev/null)" in *PlutoSky*) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null) ;; *Pluto*) RX_MAGIC=none ;; *) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null) ;; esac
    if [ "$RX_MAGIC" = "0x44564254" ]; then
      exec nice -n -10 /usr/bin/dvbt_rx_daemon -D -f 0x43C30000 -g 0 -r 1/2 -w 8088 -W /root/dvbt-web \
        >/tmp/dvbt_rx.log 2>&1
    fi
  ) </dev/null >/dev/null 2>&1 &
fi
# END LIBRESDR-DVBT
EOF
    chmod 755 /mnt/jffs2/autorun.sh
fi

if [ -f "$ST/system_top.bin" ]; then
    echo "Backing up original bitstreams & flashing FPGA v7 (/boot/system_top.bin + /boot/tezuka_top.bin)..."
    cp -n /boot/system_top.bin /boot/system_top.bin.orig 2>/dev/null || true
    cp -n /boot/tezuka_top.bin /boot/tezuka_top.bin.orig 2>/dev/null || true
    cp -f "$ST/system_top.bin" /boot/system_top.bin
    cp -f "$ST/system_top.bin" /boot/tezuka_top.bin 2>/dev/null || true
fi

rm -rf "$ST"
sync
REMOTE
tar -cf - -C "${STAGE}" . | run_ssh "${SDR_USER}@${SDR_IP}" \
    'ST=/tmp/dvbt_install_stage; rm -rf "$ST" && mkdir -p "$ST" && tar -xf - -C "$ST" && sh "$ST/remote_install.sh"'

if [ "${DO_REBOOT}" -eq 1 ]; then
    echo ""
    echo "Rebooting LibreSDR ${SDR_IP} (TX will boot safely muted at -89 dB in Auto-Key Standby)..."
    run_ssh "${SDR_USER}@${SDR_IP}" "sync && reboot" || true
    echo "Waiting ~25 seconds for LibreSDR to come back online..."
    sleep 20
else
    echo ""
    echo "Restarting DVB-T daemons live (TX safely muted at -89 dB)..."
    run_ssh "${SDR_USER}@${SDR_IP}" '
        SYS=/sys/bus/iio/devices/iio:device0
        if [ -d "$SYS" ]; then
            echo -89 > "$SYS/out_voltage0_hardwaregain" 2>/dev/null || true
            echo -89 > "$SYS/out_voltage1_hardwaregain" 2>/dev/null || true
            echo 1   > "$SYS/out_altvoltage1_TX_LO_powerdown" 2>/dev/null || true
        fi
        killall -q dvbt_tx_daemon ffmpeg_remux iio_writedev dvbt_rx_daemon iio_readdev dvbt_ssdpd socat 2>/dev/null || true
        sleep 1
        killall -9 -q dvbt_tx_daemon ffmpeg_remux iio_writedev dvbt_rx_daemon iio_readdev dvbt_ssdpd socat 2>/dev/null || true
        sleep 1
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
            OPENSSL_CONF=/tmp/dvbt_openssl.cnf socat OPENSSL-LISTEN:8488,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8088,nodelay >/dev/null 2>&1 </dev/null &
            OPENSSL_CONF=/tmp/dvbt_openssl.cnf socat OPENSSL-LISTEN:8489,reuseaddr,fork,nodelay,cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 TCP:127.0.0.1:8089,nodelay >/dev/null 2>&1 </dev/null &
        fi
        if [ -x /usr/bin/dvbt_ssdpd ]; then
            /usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null &
        fi
        TX_MAGIC=$(devmem 0x43C40004 2>/dev/null || true)
        if [ "$TX_MAGIC" = "0x44565458" ] && [ -x /usr/bin/dvbt_tx_daemon ]; then
            /usr/bin/dvbt_tx_daemon -p 8089 -f 0x43C40000 -H /root/dvbt-web/tx_standalone.html -t /boot/dvbt/test_pattern.ts >/tmp/dvbt_tx.log 2>&1 </dev/null &
        fi
        case "$(tr -d "\000" < /proc/device-tree/model 2>/dev/null)" in *PlutoSky*) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null || true) ;; *Pluto*) RX_MAGIC=none ;; *) RX_MAGIC=$(devmem 0x43C30004 2>/dev/null || true) ;; esac
        if [ "$RX_MAGIC" = "0x44564254" ] && [ -x /usr/bin/dvbt_rx_daemon ]; then
            nice -n -10 /usr/bin/dvbt_rx_daemon -D -f 0x43C30000 -g 0 -r 1/2 -w 8088 -W /root/dvbt-web \
              >/tmp/dvbt_rx.log 2>&1 </dev/null &
        fi
    ' || true
    sleep 3
fi

for _ in 1 2 3 4 5 6 7 8 9 10; do
    if curl -sf --max-time 2 "http://${SDR_IP}:8088/api/status" >/dev/null 2>&1; then
        break
    fi
    sleep 3
done

if [ "${DO_REBOOT}" -eq 1 ]; then
    POST_CAPS="$(run_ssh "${SDR_USER}@${SDR_IP}" 'echo "RX=$(devmem 0x43C30004 2>/dev/null)/$(devmem 0x43C30020 2>/dev/null) TX=$(devmem 0x43C40004 2>/dev/null)/$(devmem 0x43C40024 2>/dev/null)"' 2>/dev/null || true)"
    [ -n "${POST_CAPS}" ] && echo "Verified FPGA registers: ${POST_CAPS}"
fi

echo ""
echo "============================================================"
echo "  Install Complete! (Reload browser with Ctrl+Shift+R)"
echo "============================================================"
echo "  Tezuka Dashboard : http://${SDR_IP}/  (or https://${SDR_IP}/)"
echo "  DVB-T Receiver   : http://${SDR_IP}/DVB-T/"
echo "  DVB-T Transmitter: http://${SDR_IP}/DVB-T/tx.html"
echo "  DVB-T Webcam     : https://${SDR_IP}/DVB-T/webcam.html"
echo "  OBS RTMP Ingest  : rtmp://${SDR_IP}:1935/live  (Key: obs)"
echo "  LAN Discovery    : http://${SDR_IP}:8087/device.json  (SSDP / DNS-SD)"
echo "============================================================"

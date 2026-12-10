#!/usr/bin/env bash
# One-command installer for ne0phaze/tezuka_fw (DVB-T) onto a LibreSDR running F5OEO/tezuka_fw.
# Usage: ./install_release.sh <sdr-ip> [--no-fpga]
set -euo pipefail

HOST="${1:-192.168.2.1}"
OPT="${2:-}"
REL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${REL_DIR}/.." && pwd)"
SSH_OPTS="-o ConnectTimeout=25 -o StrictHostKeyChecking=no"

echo "=== Verifying release checksums ==="
(cd "${REL_DIR}" && sha256sum -c SHA256SUMS.txt)

echo "=== Staging prebuilt ARM binaries & SD test cards ==="
cp -f "${REL_DIR}/bin/dvbt_rx_daemon_arm" "${ROOT_DIR}/sw/dvbt_rx_daemon_arm"
cp -f "${REL_DIR}/bin/dvbt_tx_daemon_arm" "${ROOT_DIR}/sw/dvbt_tx_daemon_arm"
cp -f "${REL_DIR}/bin/ffmpeg_remux_arm"   "${ROOT_DIR}/sw/ffmpeg_remux_arm"

ssh ${SSH_OPTS} "root@${HOST}" "mkdir -p /boot/dvbt"
scp -O ${SSH_OPTS} "${REL_DIR}/test_cards/"test_*.ts "root@${HOST}:/boot/dvbt/"
if [ -f "${REL_DIR}/fpga_util.json" ]; then
    scp -O ${SSH_OPTS} "${REL_DIR}/fpga_util.json" "root@${HOST}:/boot/dvbt/fpga_util.json"
fi

if [ "${OPT}" = "--no-fpga" ]; then
    "${ROOT_DIR}/sw/deploy_to_libresdr.sh" "${HOST}"
    echo "=== Software & Web UI updated and daemons restarted live! ==="
else
    "${ROOT_DIR}/sw/deploy_to_libresdr.sh" "${HOST}" "${REL_DIR}/system_top_v8.bin"
fi

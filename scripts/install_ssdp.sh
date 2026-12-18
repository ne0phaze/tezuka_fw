#!/usr/bin/env bash
# Install the SSDP / DNS-SD discovery daemon on a LibreSDR running the TEZUKA
# DVB-T firmware, next to the firmware's own S99dvbt boot script.
#
#   scripts/install_ssdp.sh <sdr-ip> [path/to/dvbt_ssdpd_arm]
#
# Copies the daemon to /boot/dvbt/dvbt_ssdpd and adds a LIBRESDR-SSDP block to
# /mnt/jffs2/autorun.sh that starts it at boot. The block uses its own marker,
# so install.sh (which only manages LIBRESDR-DVBT blocks) and S99dvbt leave it
# alone. The board then shows up in Windows "Network", avahi-browse and
# tools/dvbt_discover.py.
set -euo pipefail
HOST="${1:?usage: $0 <sdr-ip> [dvbt_ssdpd_arm]}"
BIN="${2:-$(cd "$(dirname "$0")/.." && pwd)/sw/dvbt_ssdpd_arm}"
SDR="${SDR_USER:-root}@${HOST}"
[ -f "$BIN" ] || { echo "ERROR: $BIN not found (run: make sw/dvbt_ssdpd_arm)" >&2; exit 1; }
SSH_OPTS=(-o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new)

scp -O "${SSH_OPTS[@]}" "$BIN" "${SDR}:/boot/dvbt/dvbt_ssdpd.new"
ssh "${SSH_OPTS[@]}" "$SDR" 'set -e
mv -f /boot/dvbt/dvbt_ssdpd.new /boot/dvbt/dvbt_ssdpd
chmod 755 /boot/dvbt/dvbt_ssdpd
touch /mnt/jffs2/autorun.sh
sed -i "/# BEGIN LIBRESDR-SSDP/,/# END LIBRESDR-SSDP/d" /mnt/jffs2/autorun.sh
cat >> /mnt/jffs2/autorun.sh << "HOOK"
# BEGIN LIBRESDR-SSDP
[ -x /boot/dvbt/dvbt_ssdpd ] && ( sleep 15; pidof dvbt_ssdpd >/dev/null && exit 0; cp -f /boot/dvbt/dvbt_ssdpd /usr/bin/dvbt_ssdpd; exec /usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null ) </dev/null >/dev/null 2>&1 &
# END LIBRESDR-SSDP
HOOK
chmod 755 /mnt/jffs2/autorun.sh
sh -n /mnt/jffs2/autorun.sh
sync
# (re)start it now as well
killall -q dvbt_ssdpd 2>/dev/null || true
cp -f /boot/dvbt/dvbt_ssdpd /usr/bin/dvbt_ssdpd
/usr/bin/dvbt_ssdpd -c /boot/dvbt >/tmp/dvbt_ssdpd.log 2>&1 </dev/null &
sleep 1
pidof dvbt_ssdpd >/dev/null && echo "dvbt_ssdpd running (starts at every boot)"'

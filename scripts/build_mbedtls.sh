#!/usr/bin/env bash
# Build static mbedTLS 3.6 LTS libraries for host (x86_64) and ARM (Cortex-A9 NEON)
# into build/mbedtls/{host,arm}/ so dvbt_rx_daemon and dvbt_tx_daemon can serve HTTPS/WSS
# directly in-process without forked socat proxies.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VER="${MBEDTLS_VER:-3.6.3}"
BASE="${ROOT_DIR}/build/mbedtls"
TARBALL="${BASE}/mbedtls-${VER}.tar.bz2"
SRC="${BASE}/mbedtls-${VER}"

mkdir -p "${BASE}"
if [ ! -f "${TARBALL}" ]; then
    echo "[mbedtls] Downloading mbedtls-${VER}.tar.bz2 ..."
    curl -fsSL -o "${TARBALL}" "https://github.com/Mbed-TLS/mbedtls/releases/download/mbedtls-${VER}/mbedtls-${VER}.tar.bz2"
fi

if [ ! -d "${SRC}/library" ]; then
    echo "[mbedtls] Extracting ${TARBALL} ..."
    tar -xjf "${TARBALL}" -C "${BASE}"
fi

# Enable pthread threading + TLS 1.3 + ChaCha20-Poly1305 + session tickets in mbedtls_config.h
CFG="${SRC}/include/mbedtls/mbedtls_config.h"
python3 - "${CFG}" << 'PY'
import sys, re
p = sys.argv[1]
txt = open(p, "r", encoding="utf-8").read()
for sym in (
    "MBEDTLS_THREADING_C",
    "MBEDTLS_THREADING_PTHREAD",
    "MBEDTLS_SSL_PROTO_TLS1_3",
    "MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_EPHEMERAL_ENABLED",
    "MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_PSK_ENABLED",
    "MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_PSK_EPHEMERAL_ENABLED",
    "MBEDTLS_SSL_SESSION_TICKETS",
    "MBEDTLS_CHACHA20_C",
    "MBEDTLS_POLY1305_C",
    "MBEDTLS_CHACHAPOLY_C",
):
    txt = re.sub(rf"^//#define {sym}\b", f"#define {sym}", txt, flags=re.M)
open(p, "w", encoding="utf-8").write(txt)
PY

NPROC="$(nproc 2>/dev/null || echo 4)"

build_one() {
    local target="$1"
    local cc="$2"
    local ar="$3"
    local cflags="$4"
    local out="${BASE}/${target}"
    local work="${BASE}/work_${target}"
    echo "[mbedtls] Building ${target} (${cc}) ..."
    rm -rf "${work}" "${out}"
    mkdir -p "${work}" "${out}/lib" "${out}/include"
    cp -a "${SRC}/include/." "${out}/include/"
    cp -a "${SRC}/." "${work}/"
    touch "${work}/library/"*.c
    make -C "${work}/library" -j"${NPROC}" \
        CC="${cc}" AR="${ar}" \
        CFLAGS="${cflags} -I${work}/include -I${work}/library -I${work}/3rdparty/everest/include -I${work}/3rdparty/p256-m" \
        libmbedcrypto.a libmbedx509.a libmbedtls.a
    cp -f "${work}/library/libmbedcrypto.a" "${work}/library/libmbedx509.a" "${work}/library/libmbedtls.a" "${out}/lib/"
    rm -rf "${work}"
    ls -lh "${out}/lib/"
}

build_one "host" "${CC:-gcc}" "${AR:-ar}" "-O3 -ffunction-sections -fdata-sections -fPIC"

if command -v "${ARM_CC:-arm-linux-gnueabihf-gcc}" >/dev/null 2>&1; then
    build_one "arm" "${ARM_CC:-arm-linux-gnueabihf-gcc}" "${ARM_AR:-arm-linux-gnueabihf-ar}" \
        "-O3 -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -ffunction-sections -fdata-sections"
else
    echo "[mbedtls] ARM cross-compiler not found; skipped ARM build."
fi
echo "[mbedtls] Done."

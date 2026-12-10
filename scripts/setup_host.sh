#!/usr/bin/env bash
# ============================================================================
# Repeatable Host Dependency Installer & Builder for LibreSDR DVB-T RX/TX
# Tested on Ubuntu 22.04 / 24.04, Linux Mint 21 / 22, and Debian 12.
#
# Usage:
#   ./scripts/setup_host.sh              # Install apt packages, build binaries, verify
#   ./scripts/setup_host.sh --check      # Audit installed dependencies (no sudo / no changes)
#   ./scripts/setup_host.sh --with-rtl   # Also install Verilator & Icarus Verilog for RTL sim
# ============================================================================
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CHECK_ONLY=0
WITH_RTL=0

for arg in "$@"; do
    case "$arg" in
        --check)    CHECK_ONLY=1 ;;
        --with-rtl) WITH_RTL=1 ;;
        -h|--help)
            echo "Usage: $0 [--check] [--with-rtl]"
            exit 0
            ;;
        *)
            echo "Unknown option: $arg" >&2
            exit 1
            ;;
    esac
done

APT_PKGS=(
    build-essential
    gcc-arm-linux-gnueabihf
    libfftw3-dev
    libiio-utils
    gnuradio
    ffmpeg
    python3
    python3-numpy
    netcat-openbsd
    socat
    curl
    git
)

if [ "${WITH_RTL}" -eq 1 ]; then
    APT_PKGS+=(verilator iverilog)
fi

check_tool() {
    local name="$1"
    local hint="$2"
    if command -v "${name}" >/dev/null 2>&1; then
        printf "  [OK]      %-24s (%s)\n" "${name}" "$(command -v "${name}")"
        return 0
    else
        printf "  [MISSING] %-24s (package: %s)\n" "${name}" "${hint}"
        return 1
    fi
}

audit_env() {
    local missing=0
    echo "=== Auditing Host Toolchain & Dependencies ==="
    check_tool gcc                      build-essential          || missing=1
    check_tool g++                      build-essential          || missing=1
    check_tool make                     build-essential          || missing=1
    check_tool arm-linux-gnueabihf-gcc  gcc-arm-linux-gnueabihf  || missing=1
    check_tool iio_attr                 libiio-utils             || missing=1
    check_tool iio_readdev              libiio-utils             || missing=1
    check_tool iio_writedev             libiio-utils             || missing=1
    check_tool ffmpeg                   ffmpeg                   || missing=1
    check_tool ffprobe                  ffmpeg                   || missing=1
    check_tool nc                       netcat-openbsd           || missing=1
    check_tool socat                    socat                    || missing=1
    check_tool python3                  python3                  || missing=1

    if pkg-config --exists fftw3f 2>/dev/null || [ -f /usr/include/fftw3.h ]; then
        printf "  [OK]      %-24s\n" "libfftw3f (headers)"
    else
        printf "  [MISSING] %-24s (package: libfftw3-dev)\n" "libfftw3f (headers)"
        missing=1
    fi

    if python3 -c "from gnuradio import dtv, gr, blocks, digital, filter; import numpy" 2>/dev/null; then
        printf "  [OK]      %-24s\n" "gnuradio gr-dtv + numpy"
    else
        printf "  [MISSING] %-24s (package: gnuradio python3-numpy)\n" "gnuradio gr-dtv + numpy"
        missing=1
    fi

    local protos
    protos="$(ffmpeg -hide_banner -protocols 2>/dev/null || true)"
    for proto in rtmp srt rtp udp; do
        if echo "${protos}" | grep -qw "${proto}"; then
            printf "  [OK]      ffmpeg protocol: %s\n" "${proto}"
        else
            printf "  [WARN]    ffmpeg protocol missing: %s\n" "${proto}"
        fi
    done

    if [ "${WITH_RTL}" -eq 1 ]; then
        check_tool verilator verilator || missing=1
    fi
    return "${missing}"
}

if [ "${CHECK_ONLY}" -eq 1 ]; then
    if audit_env; then
        echo "=== All required dependencies are installed! ==="
        exit 0
    else
        echo "=== Missing dependencies found. Run ./scripts/setup_host.sh to install. ==="
        exit 1
    fi
fi

if ! command -v apt-get >/dev/null 2>&1; then
    echo "Error: apt-get not found. Please install equivalents of: ${APT_PKGS[*]}" >&2
    exit 1
fi

echo "=== Installing dependencies via apt-get ==="
sudo apt-get update
sudo apt-get install -y "${APT_PKGS[@]}"

audit_env

echo "=== Building host & ARM binaries ==="
make -C "${ROOT_DIR}" build

echo "=== Running end-to-end verification ==="
make -C "${ROOT_DIR}" verify

echo ""
echo "Setup complete! Next steps:"
echo "  1. Deploy firmware/web UI to SDR:   ./sw/deploy_to_libresdr.sh <sdr-ip>"
echo "  2. Build native desktop app:        make -C app/dvbt_cam_rs linux windows"
echo "  3. Build bootable SD image:         python3 scripts/build_sd_release.py <tezuka-dir> <out.zip>"

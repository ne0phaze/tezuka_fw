#!/usr/bin/env bash
# Assemble self-contained macOS Universal .app bundle (arm64 + x86_64) with
# native Cocoa/WKWebView wrapper and bundled Universal static ffmpeg/ffprobe.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${1:-../../build/dvbt-cam}"
BIN_PATH="${OUT_DIR}/dvbt-cam-macos-universal"
APP_NAME="Tezuka DVB-T Webcam.app"
APP_DIR="${OUT_DIR}/${APP_NAME}"
ZIP_PATH="${OUT_DIR}/Tezuka-DVB-T-Webcam-macOS.zip"
WORK_DIR="$(mktemp -d)"
trap 'rm -rf "${WORK_DIR}"' EXIT

if [ ! -f "${BIN_PATH}" ]; then
    echo "ERROR: ${BIN_PATH} not found. Run 'make macos-universal' first." >&2
    exit 1
fi

fetch_static_tool() {
    local tool="$1" arch="$2" out_bin="$3"
    local url1="https://ffmpeg.martin-riedl.de/redirect/latest/macos/${arch}/release/${tool}.zip"
    local zf="${WORK_DIR}/${tool}_${arch}.zip"
    local ex="${WORK_DIR}/${tool}_${arch}"
    mkdir -p "${ex}"
    echo "Downloading static ${tool} (${arch}) from ${url1} ..."
    if ! curl -fsSL --retry 3 --connect-timeout 20 -o "${zf}" "${url1}"; then
        if [ "${arch}" = "amd64" ]; then
            local url2="https://evermeet.cx/ffmpeg/getrelease/${tool}/zip"
            echo "Fallback: downloading ${tool} (${arch}) from ${url2} ..."
            curl -fsSL --retry 3 --connect-timeout 20 -o "${zf}" "${url2}"
        else
            return 1
        fi
    fi
    unzip -q -o "${zf}" -d "${ex}"
    local found
    found="$(find "${ex}" -type f -name "${tool}" | head -n 1)"
    if [ -z "${found}" ]; then
        echo "ERROR: ${tool} binary not found in archive ${zf}" >&2
        return 1
    fi
    cp -f "${found}" "${out_bin}"
    chmod +x "${out_bin}"
    if otool -L "${out_bin}" | grep -E "/opt/homebrew|/usr/local|/opt/local" >/dev/null; then
        echo "ERROR: ${tool} (${arch}) links non-system dylibs:" >&2
        otool -L "${out_bin}" >&2
        return 1
    fi
}

echo "=== Building Universal static ffmpeg (arm64 + x86_64) ==="
fetch_static_tool ffmpeg arm64 "${WORK_DIR}/ffmpeg-arm64"
fetch_static_tool ffmpeg amd64 "${WORK_DIR}/ffmpeg-x86_64"
lipo -create -output "${WORK_DIR}/ffmpeg-universal" "${WORK_DIR}/ffmpeg-arm64" "${WORK_DIR}/ffmpeg-x86_64"
chmod +x "${WORK_DIR}/ffmpeg-universal"

HAVE_FFPROBE=0
if fetch_static_tool ffprobe arm64 "${WORK_DIR}/ffprobe-arm64" && \
   fetch_static_tool ffprobe amd64 "${WORK_DIR}/ffprobe-x86_64"; then
    lipo -create -output "${WORK_DIR}/ffprobe-universal" "${WORK_DIR}/ffprobe-arm64" "${WORK_DIR}/ffprobe-x86_64"
    chmod +x "${WORK_DIR}/ffprobe-universal"
    HAVE_FFPROBE=1
fi

echo "=== Assembling ${APP_NAME} ==="
rm -rf "${APP_DIR}" "${ZIP_PATH}"
mkdir -p "${APP_DIR}/Contents/MacOS" "${APP_DIR}/Contents/Resources"
cp -f "${SCRIPT_DIR}/Info.plist" "${APP_DIR}/Contents/Info.plist"
cp -f "${BIN_PATH}" "${APP_DIR}/Contents/MacOS/dvbt-cam-rs"
cp -f "${WORK_DIR}/ffmpeg-universal" "${APP_DIR}/Contents/MacOS/ffmpeg"
chmod +x "${APP_DIR}/Contents/MacOS/dvbt-cam-rs" "${APP_DIR}/Contents/MacOS/ffmpeg"
if [ "${HAVE_FFPROBE}" = "1" ]; then
    cp -f "${WORK_DIR}/ffprobe-universal" "${APP_DIR}/Contents/MacOS/ffprobe"
    chmod +x "${APP_DIR}/Contents/MacOS/ffprobe"
fi
# macOS uses native Apple Vision.framework (Neural Engine / Metal GPU) instead of MediaPipe WASM SIMD.

echo "=== Verifying bundle binaries (zero Homebrew/external dylibs) ==="
file "${APP_DIR}/Contents/MacOS/dvbt-cam-rs" "${APP_DIR}/Contents/MacOS/ffmpeg"
otool -L "${APP_DIR}/Contents/MacOS/dvbt-cam-rs"
"${APP_DIR}/Contents/MacOS/ffmpeg" -hide_banner -version | head -n 2
"${APP_DIR}/Contents/MacOS/ffmpeg" -hide_banner -encoders | grep -E "h264_videotoolbox|libx264| mp2 " | head -n 8

echo "=== Ad-hoc codesigning ${APP_NAME} ==="
codesign --force --deep --sign - "${APP_DIR}"
codesign --verify --deep --strict "${APP_DIR}"

echo "=== Self-testing bundled app with empty Homebrew PATH ==="
PATH="/usr/bin:/bin" "${APP_DIR}/Contents/MacOS/dvbt-cam-rs" --self-test | tee "${WORK_DIR}/selftest.txt"
grep -q "ffmpeg=yes" "${WORK_DIR}/selftest.txt"

echo "=== Packaging ${ZIP_PATH} ==="
ditto -c -k --sequesterRsrc --keepParent "${APP_DIR}" "${ZIP_PATH}"
ls -lh "${ZIP_PATH}"

#!/usr/bin/env bash
# Build web/hevc_enc.wasm (zero-dependency pure-Rust ITU-T H.265 / HEVC Main Profile WASM encoder)
# Compiled with WASM SIMD128 (supported by all modern Chrome/Firefox/Edge/Safari since 2021) for high-FPS 1080p/1440p!
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${DIR}/../.." && pwd)"
CARGO="${CARGO:-$(command -v cargo 2>/dev/null || echo "${HOME}/.cargo/bin/cargo")}"

RUSTFLAGS="-C target-feature=+simd128" "${CARGO}" build --manifest-path "${DIR}/Cargo.toml" --release --target wasm32-unknown-unknown
cp -f "${DIR}/target/wasm32-unknown-unknown/release/wasm_hevc.wasm" "${ROOT}/web/hevc_enc.wasm"
if command -v wasm-opt >/dev/null 2>&1; then
  wasm-opt -O3 --enable-simd "${ROOT}/web/hevc_enc.wasm" -o "${ROOT}/web/hevc_enc.wasm"
fi
ls -lh "${ROOT}/web/hevc_enc.wasm"

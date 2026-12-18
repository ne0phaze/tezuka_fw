#!/usr/bin/env bash
# Build web/hevc_enc.wasm (zero-dependency pure-Rust ITU-T H.265 / HEVC Main Profile WASM encoder)
# Compiled as universal scalar wasm32 (no SIMD128 requirement -> works on 100% of browsers at ~100 fps @ 720p)
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${DIR}/../.." && pwd)"
CARGO="${CARGO:-$(command -v cargo 2>/dev/null || echo "${HOME}/.cargo/bin/cargo")}"

"${CARGO}" build --manifest-path "${DIR}/Cargo.toml" --release --target wasm32-unknown-unknown
cp -f "${DIR}/target/wasm32-unknown-unknown/release/wasm_hevc.wasm" "${ROOT}/web/hevc_enc.wasm"
ls -lh "${ROOT}/web/hevc_enc.wasm"

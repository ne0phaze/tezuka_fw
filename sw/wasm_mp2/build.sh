#!/usr/bin/env bash
# Build web/mp2_enc.wasm (zero-dependency pure-Rust MPEG-1 Layer II 48 kHz stereo encoder)
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${DIR}/../.." && pwd)"
CARGO="${CARGO:-$(command -v cargo 2>/dev/null || echo "${HOME}/.cargo/bin/cargo")}"

"${CARGO}" build --manifest-path "${DIR}/Cargo.toml" --release --target wasm32-unknown-unknown
cp -f "${DIR}/target/wasm32-unknown-unknown/release/wasm_mp2.wasm" "${ROOT}/web/mp2_enc.wasm"
ls -lh "${ROOT}/web/mp2_enc.wasm"

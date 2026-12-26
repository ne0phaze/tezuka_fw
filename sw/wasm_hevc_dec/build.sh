#!/usr/bin/env bash
# Build web/hevc_dec.wasm (universal scalar wasm32 libde265 H.265/HEVC decoder)
# Uses wasi-sdk clang++ + upstream strukturag/libde265 (LGPLv3) in /tmp/hevc_dec_build
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${DIR}/../.." && pwd)"
BUILD_ROOT="${HEVC_DEC_BUILD_ROOT:-/tmp/hevc_dec_build}"
WASI_SDK="${WASI_SDK_PATH:-${BUILD_ROOT}/wasi-sdk-25.0-x86_64-linux}"
LIBDE265="${LIBDE265_SRC:-${BUILD_ROOT}/libde265-1.0.15}"
OUT_WASM="${ROOT}/web/hevc_dec.wasm"
OBJ_DIR="${BUILD_ROOT}/obj"

mkdir -p "${OBJ_DIR}"

CXX="${WASI_SDK}/bin/clang++"
CXXFLAGS=(
  --target=wasm32-wasi
  --sysroot="${WASI_SDK}/share/wasi-sysroot"
  -O3
  -msimd128
  -fno-exceptions
  -fno-rtti
  -DNDEBUG
  -DHAVE_CONFIG_H
  -DLIBDE265_EXPORTS
  -DDISABLE_LOGGING=1
  -D_WASI_EMULATED_SIGNAL
  -I"${DIR}/shim"
  -I"${LIBDE265}"
  -I"${LIBDE265}/libde265"
  -Wno-deprecated-declarations
  -Wno-unused-variable
  -Wno-sign-compare
)

SRCS=(
  alloc_pool.cc
  bitstream.cc
  cabac.cc
  contextmodel.cc
  de265.cc
  deblock.cc
  decctx.cc
  dpb.cc
  fallback-dct.cc
  fallback-motion.cc
  fallback.cc
  image.cc
  intrapred.cc
  md5.cc
  motion.cc
  nal-parser.cc
  nal.cc
  pps.cc
  refpic.cc
  sao.cc
  scan.cc
  sei.cc
  slice.cc
  sps.cc
  threads.cc
  transform.cc
  util.cc
  vps.cc
  vui.cc
)

OBJS=()
for s in "${SRCS[@]}"; do
  o="${OBJ_DIR}/${s%.cc}.o"
  "${CXX}" "${CXXFLAGS[@]}" -c "${LIBDE265}/libde265/${s}" -o "${o}" &
  OBJS+=("${o}")
done
"${CXX}" "${CXXFLAGS[@]}" -c "${DIR}/hevc_dec_wasm.cc" -o "${OBJ_DIR}/hevc_dec_wasm.o" &
OBJS+=("${OBJ_DIR}/hevc_dec_wasm.o")
wait

"${CXX}" \
  --target=wasm32-wasi \
  --sysroot="${WASI_SDK}/share/wasi-sysroot" \
  -mexec-model=reactor \
  -O3 \
  -fno-exceptions \
  -fno-rtti \
  -Wl,--strip-all \
  -Wl,--gc-sections \
  -Wl,-z,stack-size=2097152 \
  -Wl,--initial-memory=16777216 \
  -Wl,--max-memory=134217728 \
  "${OBJS[@]}" \
  -lwasi-emulated-signal \
  -o "${OUT_WASM}"

if command -v wasm-opt >/dev/null 2>&1; then
  wasm-opt -O3 --enable-simd "${OUT_WASM}" -o "${OUT_WASM}"
fi

ls -lh "${OUT_WASM}"

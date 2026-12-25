#!/usr/bin/env bash
# Build and run the TX rate testbench (Verilator). Run from the repo root (Linux / WSL).
set -e
R="$(cd "$(dirname "$0")/.." && pwd)"
O="${TMPDIR:-/tmp}/obj_tx_rate"
if [ "${REBUILD:-1}" = 1 ]; then
  rm -rf "$O"
  verilator --cc --exe --build -j 0 -O3 -Wno-fatal -Wno-lint -Wno-style -I"$R/rtl" -CFLAGS "-O2 -I$R/sw" --Mdir "$O" \
    --top-module dvbt_tx_axi "$R/rtl/dvbt_tx_axi.v" "$R/rtl/dvbt_tx_core.v" "$R/rtl/dvbt_tx_fec.v" "$R/rtl/dvbt_tx_tps.v" "$R/rtl/interp3_fir.v" "$R/rtl/nb_interp_hb.v" \
    "$R/sim/tb_tx_rate.cpp" -o tb_tx_rate >/dev/null
fi
rc=0
for args in "$@"; do "$O/tb_tx_rate" $args || rc=1; done
exit $rc

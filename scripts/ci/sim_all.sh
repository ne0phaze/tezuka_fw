#!/usr/bin/env bash
# Every bench-free regression, in the order CI runs them (Linux / WSL: gcc, g++, libfftw3-dev, verilator 5,
# python3 + numpy, ffmpeg; arm-linux-gnueabihf-gcc optional). Run from anywhere:
#   scripts/ci/sim_all.sh            # all suites
#   scripts/ci/sim_all.sh tx mux     # some: build verify qam rx tx mux
set -u
R="$(cd "$(dirname "$0")/../.." && pwd)"; cd "$R"
export TMPDIR="${TMPDIR:-/tmp}"; mkdir -p "$TMPDIR"
suites="${*:-build verify qam rx tx mux}"
fail=0; summary=""
run() {  # name, command...
  local n="$1"; shift
  echo; echo "################ $n ################"
  if "$@"; then summary="$summary\nPASS  $n"; else summary="$summary\nFAIL  $n"; fail=1; fi
}
rs204() {
  verilator --cc --exe --build -j 0 -Wall -Irtl --Mdir "$TMPDIR/obj_rs204" rtl/dvbt_rx_rs204.v \
    "$R/sim/tb_dvbt_rx_rs204.cpp" -o Vdvbt_rx_rs204 >/dev/null && "$TMPDIR/obj_rs204/Vdvbt_rx_rs204"
}
arm() { if command -v arm-linux-gnueabihf-gcc >/dev/null 2>&1; then make arm; else echo "no ARM cross-gcc, skipped"; fi; }
for s in $suites; do
  case $s in
    build)  run "host build (-Werror)" make host; run "ARM build (-Werror)" arm ;;
    verify) run "make verify (py syntax, pairing auth, 3x TX -> RX FEC 2/3 loopback, RTL lint)" make verify ;;
    pair)   run "TEZUKA device pairing & auth suite" make verify-pairing ;;
    qam)    run "make verify-qam (HW TX FEC bit-exact, QPSK/16/64-QAM)" make verify-qam ;;
    rx)     run "RX RS(204,188) torture (Verilator)" rs204 ;;
    tx)     run "TX RTL verify (HW FEC on/off, 6 MHz rate matrix, decode)" bash sim/run_tx_verify.sh ;;
    mux)    run "repeater mux offline (TR 101 290)" bash scripts/ci/sim_mux.sh ;;
    *) echo "unknown suite $s"; fail=1 ;;
  esac
done
echo; echo "================ SUMMARY ================"; printf "$summary\n"
exit $fail

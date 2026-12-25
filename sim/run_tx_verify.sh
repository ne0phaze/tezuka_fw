#!/usr/bin/env bash
# TX RTL regression (Linux / WSL with Verilator 5): functional testbenches, an end-to-end decode of
# the core's output at 3x (2 MHz) and 1x (6 MHz) rate, and the continuous-rate underrun matrix.
# Runs the AXI-level checks twice: ENABLE_HW_FEC=1 (LibreSDR, v6) and ENABLE_HW_FEC=0 (Pluto+).
set -uo pipefail
R="$(cd "$(dirname "$0")/.." && pwd)"; T="${TMPDIR:-/tmp}/tx_verify"; mkdir -p "$T"; cd "$R"
V="verilator --cc --exe --build -j 0 -O3 -Wno-fatal -Wno-lint -Wno-style -Irtl -CFLAGS -O2 -CFLAGS -I$R/sw"
TX="rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v"
fail=0; ok() { echo "PASS  $1"; }; bad() { echo "FAIL  $1"; fail=1; }

verilator --lint-only -Wall -Irtl $TX && ok "lint TX (HW FEC on)" || bad "lint TX (HW FEC on)"
verilator --lint-only -Wall -Irtl -GENABLE_HW_FEC=0 $TX && ok "lint TX (HW FEC off)" || bad "lint TX (HW FEC off)"
verilator --lint-only -Wall -Irtl rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/dvbt2_p1_sync.v rtl/nb_decim_hb.v rtl/decim3_fir.v rtl/gi_sync.v rtl/pilot_eq.v \
  rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v rtl/dvbt_rx_fec.v rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v \
  rtl/dvbt_rx_rs204.v rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v && ok "lint RX" || bad "lint RX"

$V --Mdir "$T/core" --top-module dvbt_tx_core rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v \
  "$R/sim/tb_tx_core.cpp" -o tb >/dev/null || bad "build tb_tx_core"
$V --Mdir "$T/fec" --top-module dvbt_tx_fec rtl/dvbt_tx_fec.v "$R/sim/tb_dvbt_tx_fec.cpp" -o tb >/dev/null || bad "build tb_dvbt_tx_fec"
"$T/fec/tb" > "$T/fec.log" 2>&1 && ok "tb_dvbt_tx_fec (HW TX FEC bit-exact)" || { bad "tb_dvbt_tx_fec"; tail -3 "$T/fec.log"; }

for fec in 1 0; do
  G="-GENABLE_HW_FEC=$fec"
  $V $G --Mdir "$T/axi$fec" --top-module dvbt_tx_axi $TX "$R/sim/tb_dvbt_tx_axi.cpp" -o tb >/dev/null || bad "build tb_dvbt_tx_axi hwfec=$fec"
  "$T/axi$fec/tb" | tail -1 | grep -q PASS && ok "tb_dvbt_tx_axi TX1 hwfec=$fec" || bad "tb_dvbt_tx_axi TX1 hwfec=$fec"
  "$T/axi$fec/tb" chan2 | tail -1 | grep -q PASS && ok "tb_dvbt_tx_axi TX2 hwfec=$fec" || bad "tb_dvbt_tx_axi TX2 hwfec=$fec"
  $V $G --Mdir "$T/rate$fec" --top-module dvbt_tx_axi $TX "$R/sim/tb_tx_rate.cpp" -o tb >/dev/null || bad "build tb_tx_rate hwfec=$fec"
  r=0
  for a in "1 0 2700 60" "0 0 2200 120" "0 0 2700 120" "0 1 2700 60" "0 2 2700 60" "0 3 2700 60"; do
    "$T/rate$fec/tb" $a | sed "s/^/  hwfec=$fec /" || r=1
  done
  [ $r = 0 ] && ok "rate matrix hwfec=$fec: no underruns" || bad "rate matrix hwfec=$fec"
done
$V --Mdir "$T/qam" --top-module dvbt_tx_axi $TX "$R/sim/tb_dvbt_tx_qam.cpp" -o tb >/dev/null || bad "build tb_dvbt_tx_qam"
"$T/qam/tb" > "$T/qam.log" 2>&1 && ok "tb_dvbt_tx_qam (v6 QAM + HW FEC)" || { bad "tb_dvbt_tx_qam"; tail -3 "$T/qam.log"; }

# End to end: core output -> host demodulator -> FEC decoder; count good TS packets
for mode in "1 3" "0 1"; do
  set -- $mode; i3=$1; d=$2
  "$T/core/tb" "$T/c_$i3.cs16" $i3 1 600 > "$T/core_$i3.log" 2>&1 || bad "tb_tx_core interp3=$i3 (sym count)"
  tail -1 "$T/core_$i3.log"
  ./sw/pl_demod_live -i "$T/c_$i3.cs16" -d $d 2>/dev/null | ./sim/dvbt_rx_daemon -i - -r 2/3 > "$T/rx_$i3.log" 2>&1
  tail -2 "$T/rx_$i3.log"
  grep -q "OK     : 548 pkts | UNCORR: 0" "$T/rx_$i3.log" && ok "decode interp3=$i3: 548/548 packets" || bad "decode interp3=$i3"
done
[ $fail = 0 ] && echo "=== TX VERIFY: ALL PASSED ===" || echo "=== TX VERIFY: FAILURES ==="
exit $fail

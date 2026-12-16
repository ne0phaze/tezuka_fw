#!/usr/bin/env bash
# QAM reception, phase 0 (fpga/dvbt/docs/qam_rx_port_plan.md): the gr-dtv reference chain, the
# Python soft-bit reference and the golden vectors. Linux/WSL with GNU Radio 3.10 (gr-dtv),
# Verilator 5 and python3 + numpy. Nothing here touches a board.
#
#   1. gr-dtv TX -> gr-dtv RX, every constellation and code rate (and a few guard intervals)
#   2. dvbt_qam_softbits_ref.py on the same gr-dtv IQ: every LLR sign equals the gr-dtv TX's
#      coded bits and the gr-dtv RX's bit deinterleaver output
#   3. our TX core (tb_tx_core, modulation argument) -> gr-dtv RX, same matrix; and the soft
#      reference on our TX's IQ against gr-dtv RX's deinterleaver output
#   4. gr-dtv TX -> our RX (tb_dvbt_rx_axi, HW FEC): every constellation and code rate with noise;
#      TPS read, ts_locked, 0 bad packets
#   5. golden vectors for the RTL benches (make_qam_vectors.py) in $T/vectors
#
#   fpga/dvbt/sim/grdtv/run_phase0.sh [quick]     (work files in ${TMPDIR:-/tmp}/dvbt_qam_phase0)
# "quick" runs code rate 2/3 only.
set -uo pipefail
G="$(cd "$(dirname "$0")" && pwd)"               # fpga/dvbt/sim/grdtv
D="$(cd "$G/../.." && pwd)"                       # fpga/dvbt
TOP="$(cd "$D/../.." && pwd)"
T="${TMPDIR:-/tmp}/dvbt_qam_phase0"; mkdir -p "$T/res" "$T/vectors"; rm -f "$T"/res/*
JOBS="${JOBS:-8}"
export PYTHONWARNINGS=ignore

V="verilator --cc --exe --build -j 0 -O3 -Wno-fatal -Wno-lint -Wno-style -Irtl -CFLAGS -O2 -CFLAGS -I$TOP/app/dvbt/src"
# Verilator 5.020 now and then aborts with "Internal Error: attempted to destroy locked Thread
# Pool" on a build that passes when run again: retry a failed build once.
vb() { $V "$@" || $V "$@"; }
RX="rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/decim3_fir.v rtl/gi_sync.v rtl/pilot_eq.v rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v \
    rtl/dvbt_rx_fec.v rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v \
    rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v"
cd "$D"
vb --Mdir "$T/txcore" --top-module dvbt_tx_core rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v \
  rtl/interp3_fir.v "$D/sim/tb_tx_core.cpp" -o tb >"$T/txcore_build.log" 2>&1 || { echo "FAIL  build tb_tx_core"; exit 1; }
vb --Mdir "$T/rxaxi" --top-module dvbt_rx_axi $RX "$D/sim/tb_dvbt_rx_axi.cpp" -o tb >"$T/rxaxi_build.log" 2>&1 \
  || { echo "FAIL  build tb_dvbt_rx_axi"; exit 1; }

MODS=(qpsk 16qam 64qam); RATES=(1/2 2/3 3/4 5/6 7/8); GIS=(1/32 1/16 1/8 1/4)
idx() { local x=$1; shift; local i=0; for y in "$@"; do [ "$x" = "$y" ] && { echo $i; return; }; i=$((i+1)); done; }
pkts() { case $1 in qpsk) echo 1500;; 16qam) echo 2000;; *) echo 3000;; esac; }
rec() { echo "$1  $2" >>"$T/res/$3"; }      # PASS|FAIL text case

# one mode: both transmitters through gr-dtv RX and the soft reference
case_mode() {   # mod rate gi
  local m=$1 r=$2 g=$3 tag="$1_r${2/\//}_g${3/\//}" mi ri gi
  mi=$(idx "$m" "${MODS[@]}"); ri=$(idx "$r" "${RATES[@]}"); gi=$(idx "$g" "${GIS[@]}")
  local P="$T/$tag"
  python3 "$G/grdtv_tx.py" "$P.g.cs16" --mod "$m" --rate "$r" --gi "$g" --packets "$(pkts "$m")" --coded "$P.g.coded" \
    >"$P.g.tx.log" 2>&1 || { rec FAIL "gr-dtv TX $m $r GI $g" "$tag"; return; }
  python3 "$G/grdtv_rx.py" "$P.g.cs16" "$P.g.ts" --mod "$m" --rate "$r" --gi "$g" --bits "$P.g.bits" >"$P.g.rx.log" 2>&1 \
    && rec PASS "gr-dtv TX -> gr-dtv RX  $m $r GI $g: $(grep -o '[0-9]* good, [0-9]* bad' "$P.g.rx.log")" "$tag" \
    || rec FAIL "gr-dtv TX -> gr-dtv RX  $m $r GI $g: $(grep grdtv_rx "$P.g.rx.log")" "$tag"
  python3 "$D/sim/dvbt_qam_softbits_ref.py" "$P.g.cs16" --mod "$m" --gi "$g" --nsym 400 \
    --check-coded "$P.g.coded" --check-grdtv "$P.g.bits" >"$P.g.ref.log" 2>&1 \
    && rec PASS "soft ref on gr-dtv IQ    $m $r GI $g: $(grep -c PASS "$P.g.ref.log") checks, 0 sign errors, $(grep -o 'MER [0-9.]* dB' "$P.g.ref.log")" "$tag" \
    || rec FAIL "soft ref on gr-dtv IQ    $m $r GI $g: $(grep -h 'FAIL\|no ' "$P.g.ref.log" | head -2)" "$tag"
  "$T/txcore/tb" "$P.o.cs16" 0 "$ri" "$(pkts "$m")" 0 0 4096 "$gi" "$mi" >"$P.o.tx.log" 2>&1 \
    || { rec FAIL "tb_tx_core $m $r GI $g" "$tag"; return; }
  python3 "$G/grdtv_rx.py" "$P.o.cs16" "$P.o.ts" --mod "$m" --rate "$r" --gi "$g" --bits "$P.o.bits" >"$P.o.rx.log" 2>&1 \
    && rec PASS "our TX  -> gr-dtv RX    $m $r GI $g: $(grep -o '[0-9]* good, [0-9]* bad' "$P.o.rx.log")" "$tag" \
    || rec FAIL "our TX  -> gr-dtv RX    $m $r GI $g: $(grep grdtv_rx "$P.o.rx.log")" "$tag"
  python3 "$D/sim/dvbt_qam_softbits_ref.py" "$P.o.cs16" --mod "$m" --gi "$g" --nsym 400 \
    --check-grdtv "$P.o.bits" >"$P.o.ref.log" 2>&1 \
    && rec PASS "soft ref on our TX IQ    $m $r GI $g: $(grep -c PASS "$P.o.ref.log") checks, 0 sign errors, $(grep -o 'MER [0-9.]* dB' "$P.o.ref.log")" "$tag" \
    || rec FAIL "soft ref on our TX IQ    $m $r GI $g: $(grep -h 'FAIL\|no ' "$P.o.ref.log" | head -2)" "$tag"
  # keep the 2/3 files for the vectors and the RX check below
  [ "$r" = 2/3 ] && [ "$g" = 1/32 ] || rm -f "$P".*.cs16 "$P".*.coded
}

cases=()
if [ "${1:-}" = quick ]; then rates=(2/3); else rates=("${RATES[@]}"); fi
for m in "${MODS[@]}"; do for r in "${rates[@]}"; do cases+=("$m $r 1/32"); done; done
cases+=("qpsk 1/2 1/16" "16qam 3/4 1/8" "64qam 2/3 1/4")
for c in "${cases[@]}"; do
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n; done
  case_mode $c &
done
wait

# 4. gr-dtv TX into our receiver (tb_dvbt_rx_axi, HW FEC, rate and constellation as from TPS),
#    with white noise: QPSK at 20 dB, 16-QAM at 23 dB, 64-QAM at 28 dB (FEC clock 5x the sample
#    clock: 64-QAM 7/8 needs 7938 Viterbi steps per symbol, 7.3x in hardware)
ourrx() {   # mod rate
  local m=$1 r=$2 mi ri snr txt P
  mi=$(idx "$m" "${MODS[@]}"); ri=$(idx "$r" "${RATES[@]}")
  snr=$(echo "20 23 28" | cut -d' ' -f$((mi + 1))); txt=$(echo "QPSK 16-QAM 64-QAM" | cut -d' ' -f$((mi + 1)))
  P="$T/grx_${m}_r${r/\//}"
  python3 "$G/grdtv_tx.py" "$P.cs16" --mod "$m" --rate "$r" --packets "$(pkts "$m")" >/dev/null 2>&1
  python3 "$D/sim/addnoise.py" "$P.cs16" "$P" "$snr" >/dev/null 2>&1
  "$T/rxaxi/tb" "${P}_${snr}dB.cs16" 0 0 "$ri" 0 5 600000 "$mi" >"$P.log" 2>&1
  local l1 l2 okp
  l1=$(grep '\[axi\]\[HW_FEC\] ts_locked=' "$P.log"); l2=$(grep '\[axi\]\[TPS\]' "$P.log")
  okp=$(echo "$l1" | sed -n 's/.* ok_pkts=\([0-9]*\) .*/\1/p')
  if echo "$l1" | grep -q 'ts_locked=1 .* bad_pkts=0 ' && [ "${okp:-0}" -gt 50 ] && echo "$l2" | grep -q "PASS" \
     && echo "$l2" | grep -q "$txt rate $r GI 1/32"; then
    rec PASS "gr-dtv TX -> our RX      $m $r GI 1/32 at $snr dB: $okp packets, 0 bad, TPS $txt rate $r" "zz_ourrx_$m"
  else rec FAIL "gr-dtv TX -> our RX      $m $r GI 1/32 at $snr dB: $l1 | $l2" "zz_ourrx_$m"; fi
  rm -f "$P.cs16" "${P}_${snr}dB.cs16"
}
for m in "${MODS[@]}"; do for r in "${rates[@]}"; do
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n; done
  ourrx "$m" "$r" &
done; done
wait

# 5. golden vectors: one TPS frame (68 symbols) each, from symbol 1
vec() {   # name iq mod source snr
  python3 "$G/make_qam_vectors.py" "$2" "$T/vectors/$1" --mod "$3" --rate 2/3 --gi 1/32 --source "$4" --snr "$5" \
    >"$T/vectors/$1.log" 2>&1 && rec PASS "vectors $1 ($(grep -o "MER [0-9.]* dB" "$T/vectors/$1.log" | head -1))" "zz_vec" \
    || rec FAIL "vectors $1" "zz_vec"
}
for m in "${MODS[@]}"; do
  vec "${m}_r23_grdtv" "$T/${m}_r23_g132.g.cs16" "$m" grdtv-tx none
  vec "${m}_r23_ourtx" "$T/${m}_r23_g132.o.cs16" "$m" tb_tx_core none
done
python3 "$D/sim/addnoise.py" "$T/16qam_r23_g132.o.cs16" "$T/16qam_r23_g132.o" 20 >/dev/null
python3 "$D/sim/addnoise.py" "$T/64qam_r23_g132.o.cs16" "$T/64qam_r23_g132.o" 25 >/dev/null
vec 16qam_r23_ourtx_20dB "$T/16qam_r23_g132.o_20dB.cs16" 16qam tb_tx_core 20
vec 64qam_r23_ourtx_25dB "$T/64qam_r23_g132.o_25dB.cs16" 64qam tb_tx_core 25

cat "$T"/res/* | sort -k1,1 -s > "$T/summary.txt"
cat "$T/summary.txt"
if grep -q '^FAIL' "$T/summary.txt"; then echo "SOME CHECKS FAILED (logs in $T)"; exit 1; fi
echo "ALL PASS ($(grep -c '^PASS' "$T/summary.txt") checks; vectors in $T/vectors)"

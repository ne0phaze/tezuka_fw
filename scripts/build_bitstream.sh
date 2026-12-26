#!/usr/bin/env bash
# Build the LibreSDR (xc7z020) Tezuka bitstream with the Tezuka DVB-T RX + TX
# cores spliced in, and convert it to /boot/system_top.bin format.
#
# Works on Linux and on Windows under MSYS2 bash. Target toolchain: Vivado
# 2023.2 (the version the maia-sdr/ADI HDL checkout requires).
#
# Usage:
#   scripts/build_bitstream.sh [MAIA_DIR]
#
# Environment overrides:
#   MAIA_DIR      maia-sdr checkout (default: ../maia-sdr next to this repo)
#   MAIA_REF      git ref of F5OEO/maia-sdr to build   (default: refactor)
#   VIVADO_BIN    Vivado bin dir prepended to PATH. Default: the first of
#                 C:/Xilinx/Vivado/2023.2/bin, /tools/Xilinx/Vivado/2023.2/bin,
#                 /opt/Xilinx/Vivado/2023.2/bin that exists, else 'vivado' on PATH
#   REQUIRED_VIVADO_VERSION  expected version (default 2023.2); any other
#                 version still builds, with ADI_IGNORE_VERSION_CHECK=1 and a warning
#   (python3 on PATH must provide amaranth>=0.5,<0.6, numpy, scipy -- e.g.
#    activate a venv first; maia-hdl generates its IP cores with Amaranth)
#   BOARD         libre (default; DVB-T RX + TX), plutoskyr2 (PlutoSky R2,
#                 xc7z020; DVB-T RX + TX) or plutoplus (xc7z010; TX only)
#   DISABLE_MAIA  1 = strip maia_sdr waterfall IP (~29 BRAM36, 3.4k LUT, 18 DSP freed)
#                 and wire ADC/DAC DMA directly to HP1/HP2 (Core 1 Maia-free mode).
#                 0 (default) = include maia_sdr waterfall.
#   OUT_DIR       where system_top.bin is written (default: build/bitstream,
#                 build/bitstream-<BOARD> for the other boards)
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -n "${1:-}" ]; then
    MAIA_DIR="$1"
elif [ -n "${MAIA_DIR:-}" ]; then
    MAIA_DIR="$MAIA_DIR"
elif [ -d "$REPO/maia-sdr" ]; then
    MAIA_DIR="$REPO/maia-sdr"
else
    MAIA_DIR="$REPO/../maia-sdr"
fi
MAIA_REF="${MAIA_REF:-refactor}"
# Board (tezuka project name). libre, plutoskyr2 (both xc7z020): DVB-T RX + TX.
# plutoplus (xc7z010): DVB-T TX only -- the RX core alone (~20k LUT) is larger
# than the 7010.
BOARD="${BOARD:-libre}"
case "$BOARD" in
    libre)     OUT_DIR="${OUT_DIR:-$REPO/build/bitstream}" ;;
    plutoplus|plutoskyr2) OUT_DIR="${OUT_DIR:-$REPO/build/bitstream-$BOARD}" ;;
    *) echo "ERROR: BOARD must be libre, plutoskyr2 or plutoplus (got '$BOARD')" >&2; exit 1 ;;
esac
PROJECT_NAME="$BOARD"

REQUIRED_VIVADO_VERSION="${REQUIRED_VIVADO_VERSION:-2023.2}"
if [ -z "${VIVADO_BIN:-}" ] && ! command -v vivado >/dev/null 2>&1; then
    for d in /c/Xilinx/Vivado/$REQUIRED_VIVADO_VERSION/bin \
             /tools/Xilinx/Vivado/$REQUIRED_VIVADO_VERSION/bin \
             /opt/Xilinx/Vivado/$REQUIRED_VIVADO_VERSION/bin; do
        [ -d "$d" ] && { VIVADO_BIN="$d"; break; }
    done
fi
[ -n "${VIVADO_BIN:-}" ] && export PATH="$VIVADO_BIN:$PATH"

# Vivado on Windows needs native (C:/...) paths inside Tcl.
native_path() { if command -v cygpath >/dev/null 2>&1; then cygpath -m "$1"; else echo "$1"; fi; }

for tool in vivado bootgen make git; do
    command -v "$tool" >/dev/null 2>&1 || { echo "ERROR: '$tool' not found in PATH" >&2; exit 1; }
done

# Only bypass ADI's version check when we are not on the required version.
# Take it from the install path (.../Vivado/<ver>/bin/vivado): on Windows,
# `vivado -version` prints nothing useful through MSYS2, so that is only a fallback.
VIVADO_VERSION="$(basename "$(dirname "$(dirname "$(command -v vivado)")")")"
case "$VIVADO_VERSION" in
    20[0-9][0-9].[0-9]) ;;
    *) VIVADO_VERSION="$(vivado -version 2>/dev/null | sed -n 's/^vivado v\([0-9][0-9]*\.[0-9]\).*/\1/ip' | head -n1)" ;;
esac
if [ "$VIVADO_VERSION" = "$REQUIRED_VIVADO_VERSION" ]; then
    unset ADI_IGNORE_VERSION_CHECK
    echo "Vivado $VIVADO_VERSION ($(command -v vivado))"
else
    echo "WARNING: Vivado '${VIVADO_VERSION:-unknown}' != required $REQUIRED_VIVADO_VERSION; setting ADI_IGNORE_VERSION_CHECK=1 (unsupported by ADI)" >&2
    export ADI_IGNORE_VERSION_CHECK=1
fi

python3 -c 'import amaranth, numpy, scipy' 2>/dev/null || {
    echo "ERROR: python3 needs amaranth>=0.5,<0.6, numpy and scipy" >&2; exit 1; }

# 1. maia-sdr checkout
if [ ! -d "$MAIA_DIR/.git" ]; then
    git clone https://github.com/F5OEO/maia-sdr.git "$MAIA_DIR"
fi
git -C "$MAIA_DIR" checkout --quiet "$MAIA_REF" 2>/dev/null || {
    git -C "$MAIA_DIR" fetch --quiet origin
    git -C "$MAIA_DIR" checkout --quiet "$MAIA_REF"
}
git -C "$MAIA_DIR" submodule update --init --recursive --quiet

MAIA_DIR="$(cd "$MAIA_DIR" && pwd)"
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"
PROJ="$MAIA_DIR/maia-hdl/projects/tezuka"
BD="$PROJ/system_bd.tcl"
REPO_TCL="$(native_path "$REPO")"

# Native-Windows Python ignores the Unix-style PYTHONPATH the IP Makefiles set,
# so maia_hdl must be importable directly (pip install -e maia-hdl).
( cd / && python3 -c 'import maia_hdl' 2>/dev/null ) || {
    echo "ERROR: maia_hdl not importable; run: python3 -m pip install --no-deps -e $MAIA_DIR/maia-hdl" >&2; exit 1; }
# ...and it must be THIS checkout's maia_hdl, not one from an older build dir.
MAIA_HDL_PY="$( cd / && python3 -c 'import maia_hdl, os; print(os.path.dirname(os.path.dirname(os.path.abspath(maia_hdl.__file__))))' | tr '\\' '/' | tr -d '\r' )"
case "$(echo "$MAIA_HDL_PY" | tr 'A-Z' 'a-z')" in
    "$(native_path "$MAIA_DIR/maia-hdl" | tr 'A-Z' 'a-z')") ;;
    *) echo "ERROR: python3 imports maia_hdl from $MAIA_HDL_PY, not $(native_path "$MAIA_DIR/maia-hdl");" \
            "run: python3 -m pip install --no-deps -e $MAIA_DIR/maia-hdl" >&2; exit 1 ;;
esac

# 2. Patch system_bd.tcl (idempotent across machines/paths via LIBRESDR_DVBT_REPO env var)
git -C "$MAIA_DIR" checkout -- "maia-hdl/projects/tezuka/system_bd.tcl"

# DVB-S2 modulator off for the RX + TX boards (libre, plutoskyr2): frees ~9k LUT /
# 60 DSP for DVB-T RX+TX. Idempotent: a commented-out line no longer matches.
for b in libre plutoskyr2; do
    sed -i '/"'"$b"'" {/,/^    }/ s/^\(\s*\)set dvb "dvb"/\1# set dvb "dvb" ;# Tezuka DVB-T: disabled/' "$BD"
    if sed -n '/"'"$b"'" {/,/^    }/p' "$BD" | grep -q '^\s*set dvb "dvb"'; then
        echo "ERROR: failed to disable DVB-S2 for $b" >&2; exit 1
    fi
done

DVBT_T2_UNIFIED="${DVBT_T2_UNIFIED:-0}"
DVBT2_REPEATER="${DVBT2_REPEATER:-0}"
DVBT2_HWFEC="${DVBT2_HWFEC:-0}"
if [ "$DVBT_T2_UNIFIED" = "1" ]; then
    DVBT2_REPEATER=1
    DVBT2_HWFEC=1
    DISABLE_MAIA=1
elif [ "$DVBT2_REPEATER" = "1" ] || [ "$DVBT2_HWFEC" = "1" ]; then
    DISABLE_MAIA=1
fi
export DVBT_T2_UNIFIED DVBT2_REPEATER DVBT2_HWFEC
DISABLE_MAIA="${DISABLE_MAIA:-0}"
if [ "$DVBT_T2_UNIFIED" = "1" ] || [ "$DVBT2_REPEATER" = "1" ]; then
    echo ">>> Unified/Hybrid v2 area optimization: stripping unused txfir/xo_corrector/dac_dds (keeping vctcxo_lock!) <<<"
    for b in libre plutoskyr2; do
        sed -i '/"'"$b"'" {/,/^    }/ s/^\(\s*\)set txfir "txfir"/\1# set txfir "txfir" ;# Tezuka: unused (DVB-T\/T2 has own 3x FIR)/' "$BD"
        sed -i '/"'"$b"'" {/,/^    }/ s/^\(\s*\)set xo_corrector "xo_corrector"/\1# set xo_corrector "xo_corrector" ;# Tezuka: freed for Unified HW-FEC (vctcxo_lock kept)/' "$BD"
        sed -i '/"'"$b"'" {/,/^    }/ s/^\(\s*\)set dac_dds "dac_dds"/\1# set dac_dds "dac_dds" ;# Tezuka: unused ADI FPGA DDS/' "$BD"
    done
fi
if [ "$DISABLE_MAIA" = "1" ]; then
    echo ">>> DISABLE_MAIA=1: stripping maia_sdr + maia_sdr_clk + sweeper + cs12_8mux (shared HP2 DMA crossbar) <<<"
    python3 - "$BD" <<'PY'
import re, sys
path = sys.argv[1]
txt = open(path, "r", encoding="utf-8").read()
txt = re.sub(
    r'source \$::tezuka_hdl_dir/common/maia\.tcl\s*'
    r'if \{\[info exists fftraw\]\} \{\s*'
    r'source \$::tezuka_hdl_dir/common/maiaffttoiq\.tcl\s*'
    r'\} else \{\s*'
    r'source \$::tezuka_hdl_dir/common/maiafirtoiq\.tcl\s*'
    r'\}',
    '# Tezuka DISABLE_MAIA=1: keep both ADC & DAC DMAs on S_AXI_HP2 (matches v9.0 HP2 + NUM_SI=2 AXI crossbar)\n'
    'ad_ip_parameter sys_ps7 CONFIG.PCW_USE_S_AXI_HP1 0\n'
    'ad_mem_hp2_interconnect sys_cpu_clk sys_ps7/S_AXI_HP2\n'
    'ad_mem_hp2_interconnect sys_cpu_clk axi_ad9361_adc_dma/m_dest_axi\n'
    'ad_mem_hp2_interconnect sys_cpu_clk axi_ad9361_dac_dma/m_src_axi',
    txt, flags=re.S
)
txt = txt.replace('source $::tezuka_hdl_dir/common/sweeper.tcl', '# source $::tezuka_hdl_dir/common/sweeper.tcl ;# Tezuka DISABLE_MAIA=1')
txt = txt.replace('source $::tezuka_hdl_dir/common/cs12_cs8.tcl', '# source $::tezuka_hdl_dir/common/cs12_cs8.tcl ;# Tezuka DISABLE_MAIA=1')
# Replace LibreSDR xo_corrector.tcl with Maia-free direct util_ad9361_adc_fifo -> iq_xo_corrector -> util_ad9361_adc_pack wiring
xo_nomaia = """if {[info exists xo_corrector]} {
    proc xo_disconnect_sink {pin_name} {
        set pin [get_bd_pins -quiet $pin_name]
        if {$pin eq ""} { error "XO corrector: pin '$pin_name' not found" }
        set net [get_bd_nets -quiet -of_objects $pin]
        if {$net ne ""} { disconnect_bd_net $net $pin }
    }
    create_bd_cell -type module -reference iq_xo_corrector iq_xo_corrector
    ad_connect util_ad9361_divclk/clk_out iq_xo_corrector/clk
    ad_connect util_ad9361_divclk_reset/peripheral_aresetn iq_xo_corrector/rst_n
    ad_connect vctcxo_lock/NCO_RX_FTW iq_xo_corrector/cfg_rx_ftw
    ad_connect vctcxo_lock/NCO_TX_FTW iq_xo_corrector/cfg_tx_ftw
    ad_connect vctcxo_lock/NCO_CONTROL iq_xo_corrector/cfg_control

    # RX ch0 + ch1 direct through iq_xo_corrector -> util_ad9361_adc_pack
    xo_disconnect_sink util_ad9361_adc_pack/fifo_wr_data_0
    xo_disconnect_sink util_ad9361_adc_pack/fifo_wr_data_1
    xo_disconnect_sink util_ad9361_adc_pack/fifo_wr_data_2
    xo_disconnect_sink util_ad9361_adc_pack/fifo_wr_data_3
    xo_disconnect_sink util_ad9361_adc_pack/fifo_wr_en
    ad_connect util_ad9361_adc_fifo/dout_data_0 iq_xo_corrector/rx_i0_in
    ad_connect util_ad9361_adc_fifo/dout_data_1 iq_xo_corrector/rx_q0_in
    ad_connect util_ad9361_adc_fifo/dout_data_2 iq_xo_corrector/rx_i1_in
    ad_connect util_ad9361_adc_fifo/dout_data_3 iq_xo_corrector/rx_q1_in
    ad_connect util_ad9361_adc_fifo/dout_valid_0 iq_xo_corrector/rx_valid_in
    ad_connect iq_xo_corrector/rx_i0_out util_ad9361_adc_pack/fifo_wr_data_0
    ad_connect iq_xo_corrector/rx_q0_out util_ad9361_adc_pack/fifo_wr_data_1
    ad_connect iq_xo_corrector/rx_i1_out util_ad9361_adc_pack/fifo_wr_data_2
    ad_connect iq_xo_corrector/rx_q1_out util_ad9361_adc_pack/fifo_wr_data_3
    ad_connect iq_xo_corrector/rx_valid_out util_ad9361_adc_pack/fifo_wr_en

    # TX ch0 + ch1 identical to upstream xo_corrector.tcl
    xo_disconnect_sink axi_ad9361_dac_fifo/din_data_0
    xo_disconnect_sink axi_ad9361_dac_fifo/din_data_1
    xo_disconnect_sink axi_ad9361_dac_fifo/din_data_2
    xo_disconnect_sink axi_ad9361_dac_fifo/din_data_3
    ad_connect tx_fir_interpolator/data_out_0 iq_xo_corrector/tx_i0_in
    ad_connect tx_fir_interpolator/data_out_1 iq_xo_corrector/tx_q0_in
    ad_connect util_ad9361_dac_upack/fifo_rd_data_2 iq_xo_corrector/tx_i1_in
    ad_connect util_ad9361_dac_upack/fifo_rd_data_3 iq_xo_corrector/tx_q1_in
    ad_connect iq_xo_corrector/tx_i0_out axi_ad9361_dac_fifo/din_data_0
    ad_connect iq_xo_corrector/tx_q0_out axi_ad9361_dac_fifo/din_data_1
    ad_connect iq_xo_corrector/tx_i1_out axi_ad9361_dac_fifo/din_data_2
    ad_connect iq_xo_corrector/tx_q1_out axi_ad9361_dac_fifo/din_data_3
    xo_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_0
    xo_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_1
    xo_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_2
    xo_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_3
    ad_connect dac_fifo_valid_or/Res iq_xo_corrector/tx_valid0_in
    ad_connect util_ad9361_dac_upack/fifo_rd_valid iq_xo_corrector/tx_valid1_in
    ad_connect iq_xo_corrector/tx_valid0_out axi_ad9361_dac_fifo/din_valid_in_0
    ad_connect iq_xo_corrector/tx_valid0_out axi_ad9361_dac_fifo/din_valid_in_1
    ad_connect iq_xo_corrector/tx_valid1_out axi_ad9361_dac_fifo/din_valid_in_2
    ad_connect iq_xo_corrector/tx_valid1_out axi_ad9361_dac_fifo/din_valid_in_3
    rename xo_disconnect_sink {}
}"""
txt = txt.replace('if {[info exists xo_corrector]} { source $::tezuka_hdl_dir/boards/$project_name/xo_corrector.tcl }', xo_nomaia)
if 'ad_mem_hp2_interconnect' not in txt:
    raise SystemExit("ERROR: failed to patch system_bd.tcl for DISABLE_MAIA=1")
open(path, "w", encoding="utf-8", newline="\n").write(txt)
PY
fi

# Strip any previous TEZUKA hook block (old absolute-path or marked block) and rewrite cleanly
python3 - "$BD" <<'PY'
import re, sys
path = sys.argv[1]
txt = open(path, "r", encoding="utf-8").read()
txt = re.sub(
    r"\n?# ---- Tezuka DVB-T RX/TX hooks.*?# ---- END Tezuka DVB-T RX/TX hooks\n?",
    "\n", txt, flags=re.S,
)
txt = re.sub(
    r"\n?# ---- Tezuka DVB-T RX/TX hooks \(added by [^\n]*\)\n(?:source [^\n]*\n)*if \{\$project_name eq \"libre\"\} \{.*?\n\}[ \t]*(?:\n|$)",
    "\n", txt, flags=re.S,
)
hook = """
# ---- Tezuka DVB-T RX/TX hooks (portable via LIBRESDR_DVBT_REPO)
if {$project_name eq "libre" || $project_name eq "plutoskyr2" || $project_name eq "plutoplus"} {
    if {![info exists ::env(LIBRESDR_DVBT_REPO)] || $::env(LIBRESDR_DVBT_REPO) eq ""} {
        error "LIBRESDR_DVBT_REPO environment variable is not set"
    }
    set dvbt_repo $::env(LIBRESDR_DVBT_REPO)
    source "$dvbt_repo/vivado/integrate_dvbt_rx.tcl"
    source "$dvbt_repo/vivado/integrate_dvbt_tx.tcl"
    if {$project_name eq "libre" || $project_name eq "plutoskyr2"} {
        if {([info exists ::env(DVBT_T2_UNIFIED)] && $::env(DVBT_T2_UNIFIED) eq "1") || ([info exists ::env(DVBT2_REPEATER)] && $::env(DVBT2_REPEATER) eq "1")} {
            # AD9363A/AD9361 does its own RF quadrature & DC tracking; disabling unused ADI FPGA
            # IQ/DC correction multipliers frees ~10% LUT & ~13% DSP for 100% HW-FEC DVB-T + DVB-T2.
            set_property -dict [list CONFIG.ADC_IQCORRECTION_DISABLE {1} \\
                CONFIG.DAC_IQCORRECTION_DISABLE {1} CONFIG.ADC_DCFILTER_DISABLE {1} \\
                CONFIG.TDD_DISABLE {1} CONFIG.ADC_USERPORTS_DISABLE {1} CONFIG.DAC_USERPORTS_DISABLE {1}] [get_bd_cells axi_ad9361]
        }
        add_dvbt_rx_to_tezuka_bd "$dvbt_repo/rtl"
        add_dvbt_tx_to_tezuka_bd "$dvbt_repo/rtl"
    } elseif {$project_name eq "plutoplus"} {
        # xc7z010 has 80 DSP48: the DVB-T TX (59) + maia (18) leave no room for
        # the ADI core's FPGA IQ-correction / DC-filter multipliers (20 DSP in
        # 2R2T). The AD9363 does its own quadrature and DC tracking.
        set_property -dict [list CONFIG.ADC_IQCORRECTION_DISABLE {1} \\
            CONFIG.DAC_IQCORRECTION_DISABLE {1} CONFIG.ADC_DCFILTER_DISABLE {1}] [get_bd_cells axi_ad9361]
        add_dvbt_tx_to_tezuka_bd "$dvbt_repo/rtl"
        # No room for the v6 HW TX FEC on the 7010 (DSP 96 %, BRAM 91 %): the daemon keeps
        # its software FEC (TX CAP_VER 0x0005002F: v5 + 1x full rate).
        set_property CONFIG.ENABLE_HW_FEC {0} [get_bd_cells dvbt_tx_0]
    }
}
# ---- END Tezuka DVB-T RX/TX hooks
"""
open(path, "w", encoding="utf-8", newline="\n").write(txt.rstrip() + "\n" + hook)
PY
export LIBRESDR_DVBT_REPO="$REPO_TCL"

# Per-run synth options for the DVB-T cores (runs exist only after adi_project).
PRJ_TCL="$PROJ/system_project.tcl"
if ! grep -q 'set_dvbt_rx_synth_options' "$PRJ_TCL"; then
    sed -i 's/^adi_project_run \$project_name/if {[llength [info procs set_dvbt_rx_synth_options]]} { set_dvbt_rx_synth_options }\n&/' "$PRJ_TCL"
fi
grep -q 'set_dvbt_rx_synth_options' "$PRJ_TCL" || { echo "ERROR: failed to patch system_project.tcl" >&2; exit 1; }

# Evict stale dvbt_rx_0 / dvbt_tx_0 OOC IP cache entries so submodule RTL edits are never skipped
if [ -d "$MAIA_DIR/maia-hdl/adi-hdl/ipcache" ]; then
    find "$MAIA_DIR/maia-hdl/adi-hdl/ipcache" -maxdepth 3 \( -name "system_dvbt_rx_0_0.dcp" -o -name "system_dvbt_tx_0_0.dcp" \) -exec dirname {} \; 2>/dev/null | xargs -r rm -rf
fi

# 3. Build (skip the upstream 'install' target: it copies to a hard-coded path)
# PROJECT_NAME must come from the environment: ADI's project-xilinx.mk moves
# the project into a renamed subdirectory for make command-line variables.
# The .xsa target depends on ip_cores (Amaranth IP) and the ADI libraries.
cd "$PROJ"
PROJECT_NAME="$PROJECT_NAME" make -W system_bd.tcl "$PROJECT_NAME.sdk/system_top.xsa"

XSA="$PROJ/$PROJECT_NAME.sdk/system_top.xsa"
[ -f "$XSA" ] || { echo "ERROR: $XSA not produced; see $PROJ/${PROJECT_NAME}_vivado.log" >&2; exit 1; }

# 4. XSA -> .bit -> system_top.bin
mkdir -p "$OUT_DIR"
python3 - "$(native_path "$XSA")" "$(native_path "$OUT_DIR")" <<'PY'
import sys, zipfile
with zipfile.ZipFile(sys.argv[1]) as z:
    open(sys.argv[2] + "/system_top.bit", "wb").write(z.read("system_top.bit"))
PY
echo "img : {system_top.bit}" > "$OUT_DIR/system.bif"
( cd "$OUT_DIR" && rm -f system_top.bit.bin && bootgen -image system.bif -arch zynq -process_bitstream bin -w >/dev/null )
mv -f "$OUT_DIR/system_top.bit.bin" "$OUT_DIR/system_top.bin"
cp -f "$PROJ/timing_impl.log" "$OUT_DIR/" 2>/dev/null || true

ls -l "$OUT_DIR/system_top.bin"
sha256sum "$OUT_DIR/system_top.bin" 2>/dev/null || true

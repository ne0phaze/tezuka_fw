# FPGA AllStar & EchoLink Hotspot Node (`feat/allstar-node`)

This branch adds a **SHARI-like standalone AllStarLink + EchoLink RF hotspot personality** to `ne0phaze/tezuka_fw` for **LibreSDR Rev.5 (`XC7Z020` / AD9363A)** and **PlutoSky R2 (`XC7Z020` / AD9361 + ADF4001 10 MHz refclk)**, with **zero-reboot live FPGA hot-swapping** alongside the existing `tezuka_fw` DVB-T transceiver.

## Architecture Overview

### 1. Full-DSP Zynq-7020 FPGA Transceiver (`rtl/allstar_*.v` @ `0x43C50000`, `MAGIC = "ASLF"`)
Operates at **`Fs = 1.536 MSPS`** (exact `32 × 48 kSPS = 192 × 8 kSPS`) while keeping **Maia-SDR waterfall** available:
- **`rtl/allstar_cic_decim.v`**: 3-stage CIC decimator (`1.536 MSPS → 48 kSPS`) + selectable 2-pole `25 kHz` / `12.5 kHz` NBFM channel LPF.
- **`rtl/allstar_fm_demod.v`**: Serial 14-step CORDIC `atan2` discriminator + carrier RSSI + HF noise squelch with hysteresis + `750 µs` de-emphasis + `300 Hz` CTCSS washout HPF + `6:1` decimator to `8 kSPS` + calibrated peak deviation meter.
- **`rtl/allstar_ctcss_dcs.v`**: Hardware Goertzel CTCSS decoder (all 50 EIA PL tones `67.0–254.1 Hz`, `N = 800` / 100 ms window + band-dominance rejection) & hardware `134.4 bps` DCS Golay(23,12) decoder with zero-crossing CDR and turn-off burst unkey.
- **`rtl/allstar_dtmf_hw.v`**: Hardware 8-tone ITU-T Q.24 Goertzel DTMF decoder (`N = 205` @ `8 kSPS`, 1 shared DSP48) with twist/harmonic/broadband voice rejection, 16-entry hardware DTMF FIFO, and RF-to-network DTMF audio muting gate.
- **`rtl/allstar_tone_cw_gen.v`**: Hardware CTCSS TX DDS (with `180°` reverse-burst squelch-tail elimination), DCS TX Golay(23,12) encoder, programmable courtesy tone DDS, and hardware Morse CW ID generator (32-char ASCII buffer, raised-ramp envelope).
- **`rtl/allstar_fm_mod.v`**: `8 kSPS → 48 kSPS → 1.536 MSPS` NBFM modulator with `3 kHz` splatter LPF, `750 µs` pre-emphasis, deviation limiter, and hard zero-leakage PTT mute (`I = 0, Q = 0` when unkeyed).
- **`rtl/allstar_fm_axi.v`**: Top-level AXI4-Lite slave (`0x43C50000`) with dual-clock Gray-pointer 512-deep RX/TX audio FIFOs and RX1/RX2 + TX1/TX2 inline AD9363A splice.

### 2. Standalone Native AllStar (IAX2) & EchoLink Daemon (`sw/allstar_daemon.c`)
Zero-Asterisk static ARM Cortex-A9 NEON daemon (`sw/allstar_daemon_arm`, ~646 KB) with pure-UDP RFC 1035 DNS (zero glibc NSS runtime dependency):
- **AllStarLink IAX2 (UDP `:4569`)**: MD5 challenge-response registration (`register.allstarlink.org`), `<node>.nodes.allstarlink.org` resolution, G.711 µ-law `8 kSPS` voice frames, transceive & monitor-only links, multi-node conference mixing.
- **EchoLink (UDP `:5198` RTP / `:5199` RTCP + TCP `:5200`)**: Directory login & `*33xxxxxx` dialing convention.
- **Encrypted Credential Vault (`sw/allstar_config.h`)**: AllStar password, EchoLink password, and optional RF DTMF PIN are encrypted at rest (`enc:v1:<iv>:<ct>`, SHA-256 CTR with device-bound 256-bit key in `/boot/dvbt/allstar/.vault_key`, mode `0600`) and **never returned** in GET API responses.
- **SHARI-Style DTMF & Macros**: Supports `*1<node>`, `*2<node>`, `*3<node>`, `*33<6-digit EchoLink>`, `*55` (Local RF Audio Parrot), `*70` (Status), `*73` (Disconnect All), `*80` (CW ID), `*81` (Time), plus up to 24 user-editable custom DTMF macros (`*51`..`*99`).
- **RF Safety**: Validates TX frequencies against `2m (144–148 MHz)`, `1.25m (222–225 MHz)`, `70cm (420–450 MHz)`, and `33cm (902–928 MHz)` amateur allocations, enforces TX Time-Out Timer (TOT), TX Inhibit, and hard AD9363A mute on unkey/exit.

### 3. Zero-Reboot FPGA Hot-Swap & Strict UI Mode Separation
- **`sw/dvbt_fpga_cores.h`**: MiSTer-style core registry scanning `/boot/dvbt/cores/<id>.json` + `.bin` and hot-swapping via Linux `fpga_manager` (`/sys/class/fpga_manager/fpga0/firmware`) in ~2 seconds with clean AD9361/DMAC/Maia driver unbind/rebind and automatic daemon handoff (`dvbt_rx_daemon` ⇄ `allstar_daemon`).
- **Tezuka Web Dashboard (`web/dashboard/allstar.jsx`, `app.jsx`, `pages2.jsx`)**:
  - In **AllStar Mode**: Topbar displays **`ALLSTAR MODE`**; all DVB-T navigation items and DVB-T Operator panels (OBS stream key, DVB-T presets, DVB-T disarm/arm, net-time RX lock) are **hidden**; AllStar Node, RF & Audio, AllStar & EchoLink, and DTMF Controls are shown.
  - In **DVB-T Mode**: All AllStar tabs and panels are **hidden**, keeping the DVB-T experience clean.
  - **Operator → FPGA Core Hot-Swap** lets admins switch live between DVB-T and AllStar modes with zero reboot.

## Synthesized Bitstreams (Vivado 2023.2 + Maia-SDR Waterfall)

| Board | Bitstream | Size | SHA-256 | Timing (WNS / WHS / WPWS) | Full Util (LUT / FF / BRAM / DSP) |
|---|---|---:|---|---|---|
| **LibreSDR Rev.5** (`xc7z020clg400-2`) | `firmware/allstar_fm.bin` | `4,045,568` B | `73fc0c17eeffadc80125268d3b3217816f241f6a88ea09236c7b80041542c3dc` | `+0.466 ns` / `+0.042 ns` / `+0.264 ns` (`0 / 73,095` failing) | `47.0%` / `26.8%` / `26.4%` / `55.0%` |
| **PlutoSky R2** (`xc7z020clg400-2`) | `firmware/allstar_fm_plutoskyr2.bin` | `2,724,864` B | `3d259b6c970df4b2fb387758ae143a4078a1530ba9cb03f1742ac39dde5842f1` | `+0.100 ns` / `+0.016 ns` / `+0.264 ns` (`0 / 66,807` failing) | `40.9%` / `24.3%` / `26.4%` / `49.5%` |

- **`allstar_fm_0` Core Footprint**: `~6,214` LUTs (`11.7%`), `3,388` FFs (`3.2%`), `0` BRAMs (`0.0%`), `43` DSPs (`19.5%`)
- **PlutoSky R2 Notes**: Preserves the upstream ADF4001 10 MHz reference clock supervisor (re-applied automatically via `/etc/init.d/S22refclk` after zero-reboot hot-swap) and mutes both `TX1` & `TX2` at `-89.75 dB` when idle for always-on PA boards.

## Building & Verification

```bash
# 1. Build host & static ARM Cortex-A9 NEON daemons (includes allstar_daemon_arm)
make build

# 2. Run closed-loop Verilator Full-DSP FPGA verification (NBFM, CTCSS, DCS, HW DTMF, CW ID)
make verify-allstar

# 3. Rebuild AllStar FPGA bitstreams (Vivado 2023.2 + Maia waterfall)
CORE=allstar BOARD=libre      ./scripts/build_bitstream.sh ../maia-sdr
CORE=allstar BOARD=plutoskyr2 ./scripts/build_bitstream.sh ../maia-sdr
# Outputs:
#   build/bitstream-allstar/system_top.bin            -> firmware/allstar_fm.bin
#   build/bitstream-allstar-plutoskyr2/system_top.bin -> firmware/allstar_fm_plutoskyr2.bin

# 4. Package SD card release zip (pre-seeds both DVB-T and AllStar hot-swap cores)
python3 scripts/build_sd_release.py --board libre      <upstream_tezuka_libre_dir>      build/sdimg/tezuka-libre-allstar.zip
python3 scripts/build_sd_release.py --board plutoskyr2 <upstream_tezuka_plutoskyr2_dir> build/sdimg/tezuka-plutoskyr2-allstar.zip

# 5. Rebuild bundled Tezuka Web Dashboard
python3 web/dashboard/bundle.py web/tezuka_index.html
```

## Portable Wi-Fi Note
The LibreSDR has no onboard Wi-Fi chip, and the single-LO AD9363A cannot simultaneously tune 2.4 GHz Wi-Fi and 2m/70cm FM. Stock `tezuka_fw` already ships `wpa_supplicant` and Linux USB Wi-Fi drivers (`rt2800usb`, `rtl8192cu`, `rtl8xxxu`, `rtl8187`), so plug a supported nano USB Wi-Fi dongle into the USB-OTG port and configure it under **AllStar & EchoLink → USB Wi-Fi Dongle** (or use a mini Ethernet travel router on `eth0`).

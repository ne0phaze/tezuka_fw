# FPGA AllStar & EchoLink Hotspot Node (`feat/allstar-node`)

This branch adds a **SHARI-like standalone AllStarLink + EchoLink RF hotspot personality** to `ne0phaze/tezuka_fw` for **LibreSDR Rev.5 (`XC7Z020` / AD9363A)** and **PlutoSky R2 (`XC7Z020` / AD9361 + ADF4001 10 MHz refclk)**, with **zero-reboot live FPGA hot-swapping** alongside the existing `tezuka_fw` DVB-T transceiver.

## Architecture Overview

### 1. Full-DSP Zynq-7020 FPGA Transceiver (`rtl/allstar_*.v` @ `0x43C50000`, `MAGIC = "ASLF"`)
Operates at **`Fs = 1.536 MSPS`** (exact `32 × 48 kSPS = 192 × 8 kSPS`) while keeping **Maia-SDR waterfall** available:
- **`rtl/allstar_cic_decim.v`**: 3-stage CIC decimator (`1.536 MSPS → 48 kSPS`) + selectable 2-pole `25 kHz` (`±7.7 kHz`, `15.4 kHz` IF BW) / `12.5 kHz` (`±5.1 kHz`, `10.2 kHz` IF BW) NBFM channel LPF.
- **`rtl/allstar_fm_demod.v`**: Serial 14-step CORDIC `atan2` discriminator + carrier RSSI + HF noise squelch with hysteresis + `750 µs` de-emphasis + `300 Hz` CTCSS washout HPF + `6:1` decimator to `8 kSPS` + calibrated peak deviation meter.
- **`rtl/allstar_ctcss_dcs.v`**: Hardware Goertzel CTCSS decoder (all 50 EIA PL tones `67.0–254.1 Hz`, `N = 800` / 100 ms window + band-dominance rejection) & hardware `134.4 bps` DCS Golay(23,12) decoder with zero-crossing CDR and turn-off burst unkey.
- **`rtl/allstar_dtmf_hw.v`**: Hardware 8-tone ITU-T Q.24 Goertzel DTMF decoder (`N = 205` @ `8 kSPS`, 1 shared DSP48) with twist/harmonic/broadband voice rejection, 16-entry hardware DTMF FIFO, and RF-to-network DTMF audio muting gate.
- **`rtl/allstar_tone_cw_gen.v`**: Hardware CTCSS TX DDS (with `180°` reverse-burst squelch-tail elimination), DCS TX Golay(23,12) encoder, programmable courtesy tone DDS, and hardware Morse CW ID generator (32-char ASCII buffer, raised-ramp envelope).
- **`rtl/allstar_fm_mod.v`**: `8 kSPS → 48 kSPS → 1.536 MSPS` NBFM modulator with `3.5 kHz` splatter LPF (flat within `1.1 dB` across `1–3 kHz` voice), `750 µs` pre-emphasis, deviation limiter, **16-bit linearly interpolated sin/cos FM NCO** (`-82 dB` SFDR), and hard zero-leakage PTT mute (`I = 0, Q = 0` when unkeyed).
- **`rtl/allstar_fm_axi.v`**: Top-level AXI4-Lite slave (`0x43C50000`) with dual-clock Gray-pointer 512-deep RX/TX audio FIFOs and RX1/RX2 + TX1/TX2 inline AD9363A splice.
- **`sw/allstar_audio_dsp.h`**: 8 kSPS biquad audio DSP chain calibrated to AllStar broadcast levels (`Avg -22 dBFS / Peak -7 dBFS`): 4th-order `275 Hz` Butterworth RX CTCSS washout HPF (`-50 dB` @ `67 Hz` while preserving `300–500 Hz` voice warmth), exact matched `750 µs` de-emphasis & pre-emphasis (`a = 0.8465`), `3.0 kHz` voice LPF, and zero-THD linear peak-envelope limiters.

### 2. Standalone Native AllStar (IAX2) & EchoLink Daemon (`sw/allstar_daemon.c`)
Zero-Asterisk static ARM Cortex-A9 NEON daemon (`sw/allstar_daemon_arm`, ~646 KB) with pure-UDP RFC 1035 DNS (zero glibc NSS runtime dependency):
- **AllStarLink IAX2 (UDP `:4569` + DNS `SRV` custom port discovery)**: MD5 challenge-response registration (`register.allstarlink.org`), `_iax._udp.<node>.nodes.allstarlink.org` `SRV` resolution, RFC 5456 `CALLTOKEN` (`IE 0x36`), Asterisk `app_rpt` `L T/R<node>` link signaling & `AST_CONTROL_RADIO_KEY`/`RADIO_UNKEY` PTT control, G.711 µ-law `8 kSPS` voice frames (Full Voice + Mini-Frame), transceive & monitor-only links, multi-node conference mixing, and independent RX/TX CTCSS PL tone ON/OFF controls.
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
| **LibreSDR Rev.5** (`xc7z020clg400-2`) | `firmware/allstar_fm.bin` | `2,728,896` B | `242bee88df67e347f55d341521c19979f022812d5a93c2c998a604180fece2ce` | `+0.299 ns` / `+0.037 ns` / `+0.264 ns` (`0 / 73,104` failing) | `47.6%` / `26.8%` / `26.4%` / `55.5%` |
| **PlutoSky R2** (`xc7z020clg400-2`) | `firmware/allstar_fm_plutoskyr2.bin` | `2,751,552` B | `87ef539ac163b783c62c388f4a361ffc95f360ebfc4923186aabee5cfa7f66dc` | `+0.100 ns` / `+0.026 ns` / `+0.264 ns` (`0 / 66,812` failing) | `41.4%` / `24.3%` / `26.4%` / `50.0%` |

- **`allstar_fm_0` Core Footprint**: `12.2%` LUTs, `3.2%` FFs, `0.0%` BRAMs, `20.0%` DSPs
- **PlutoSky R2 Notes**: Preserves the upstream ADF4001 10 MHz reference clock supervisor (re-applied automatically via `/etc/init.d/S22refclk` after zero-reboot hot-swap) and mutes both `TX1` & `TX2` at `-89.75 dB` when idle for always-on PA boards.

## Verification & RF QA Benchmarks

The closed-loop Verilator testbench (`make verify-allstar`, 8/8 passing) and live RF / AllStarLink tests validate:
1. **Zero-Leakage PTT Mute & High-Slew NBFM Loopback**: `53.0 dB` 1 kHz RTL SNR and `62.7 dB` 2.5 kHz high-slew (`amp=10000`) TX 6× interpolator SINAD; live AllStarLink Parrot audio report verified **"perfect"** (`Peak -7 dB`, `Average -25 dB`, `PL -52 dB`).
2. **Hardware CTCSS, DCS & DTMF**: EIA PL lock + wrong-tone reject, Golay(23,12) DCS lock, `*3501#` 6/6 hardware DTMF over live RF, and Morse CW ID (`"N0"`).
3. **FM Selectivity & Strong-RF Desense Benchmark (`[7/8]`)**:
   - Wide (`25 kHz`): `±12.5 kHz: -8.7 dB`, `±25.0 kHz: -21.6 dB`, `±50.0 kHz: -69.5 dB` RTL (`-46.4 dB` silicon thermal floor), `0.0 dB` IQ image symmetry; `+18 dB` strong off-channel blocker at `+50 kHz` preserves `49.3 dB` desired SINAD (vs `51.0 dB` clean).
   - Narrow (`12.5 kHz`): `±12.5 kHz: -12.4 dB`, `±25.0 kHz: -26.2 dB`, `±50.0 kHz: -69.5 dB` RTL.
4. **SDR Aliasing & Strong-Blocker Foldback QA (`[8/8]`)**:
   - Probed across all `1.536 MSPS → 48 kSPS` CIC foldback bands (`±43 / ±49 / 91 / 193 / 385 / ±763 kHz`) plus real AD9363A `+1.536 MHz` (`Fs`) and `+3.072 MHz` (`2·Fs`/FIR) alias zones under `+20 dB` strong-blocker stress: **`-57.0 to -70.1 dB`** RTL (`-40 to -67.5 dB` silicon), **zero false squelch opens**, and `50.7 dB` active SINAD with a `+18 dB` blocker directly on the `49 kHz → +1 kHz` foldback zone.

## Building & Verification

```bash
# 1. Build host & static ARM Cortex-A9 NEON daemons (includes allstar_daemon_arm)
make build

# 2. Run 8-test closed-loop Verilator FPGA QA (NBFM, CTCSS, DCS, DTMF, CW ID, FM Selectivity/Desense, SDR Aliasing)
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

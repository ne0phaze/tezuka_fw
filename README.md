![tezuka banner](/doc/tezuka.png)

# tezuka_fw — DVB-T Fork (`ne0phaze/tezuka_fw`)

> **DVB-T–Focused Fork of [`F5OEO/tezuka_fw`](https://github.com/F5OEO/tezuka_fw)**
>
> This repository is a **DVB-T–focused fork** of Evariste Courjaud's (**`F5OEO`**) **[tezuka_fw](https://github.com/F5OEO/tezuka_fw)** project, adding standalone full-duplex 2K **DVB-T** (**QPSK / 16-QAM / 64-QAM**) FPGA RX/TX cores, hardware RX/TX FEC, ARM NEON daemons, a DVB-T web UI, and the cross-platform `dvbt-cam` desktop webcam transmitter.
>
> **Important — No Native DVB-S / DVB-S2 Support in This Fork:**
> The custom FPGA bitstreams, boot scripts, and daemons introduced in this fork **replace the upstream DVB-S / DVB-S2 FPGA modulator** with dedicated DVB-T RX and TX cores and disable the stock DVB-S2 streaming services so DVB-T receive and transmit run natively on the board without GNU Radio. **The DVB-T firmware differences in this fork do not natively support DVB-S or DVB-S2.** If you want native DVB-S / DVB-S2 DATV operation, please use upstream **[F5OEO/tezuka_fw](https://github.com/F5OEO/tezuka_fw)** (or use this fork's Admin **SDR Disarm / Raw I/Q Bypass** mode to drive the SDR over `iiod` from external PC software).

- **LibreSDR Rev.5 (`XC7Z020` / AD9363A) & PlutoSky R2 (`XC7Z020` / AD9361):** Full-duplex standalone DVB-T **RX + TX** with **RX1/RX2** and **TX1/TX2** RF port select and full hardware RX + TX FEC in the FPGA.
- **Pluto+ (`XC7Z010` / AD9363):** Standalone on-board DVB-T **transmit** (same TX daemon, web UI, OBS/RTMP/UDP/TCP ingest, auto-key, and TX1/TX2 port select), with receive available via a host SDR app such as OnAir over `iiod` (`xc7z010` has no room for the on-board RX demodulator alongside TX). See [Pluto+ (Standalone TX)](#pluto-transmit-only).

See **[CREDITS.md](CREDITS.md)** (full attribution to original `F5OEO/tezuka_fw` and DVB-T fork contributors), **[LICENSE](LICENSE)** (GPL-3.0), **[CHANGELOG.md](CHANGELOG.md)**, and **[docs/API.md](docs/API.md)**.

---

# Part 1 — Setup Guide

## 1. Prepare the microSD Card (No CLI Required)

1. Download the latest **`tezuka-libre-v*-dvbt.zip`** (or **`tezuka-plutoskyr2-v*-dvbt.zip`**) SD image from the **[Releases](https://github.com/ne0phaze/tezuka_fw/releases/latest)** page and unzip it.
2. Format a microSD card as **FAT32** and copy **all files and folders inside `sdimg/`** to the root of the card.
3. Insert into your **LibreSDR Rev.5 (`XC7Z020` / AD9363A)**, connect Ethernet + power, and wait ~20–30 s for boot.

*(Updating an existing Tezuka SD card over SSH? See [Updating an Existing Tezuka Install](#updating-an-existing-tezuka-install).)*

## 2. Optional Static Ethernet IP (via USB)

By default, Ethernet (`eth0`) uses **DHCP** (and USB uses `192.168.2.1`). To set a static IP:
1. Plug the **booted** LibreSDR's USB data port into your PC and open `config.txt` on the mounted virtual USB drive.
2. Under **`[USB_ETHERNET]`**, set `ipaddr_eth`, `netmask_eth`, and `gateway_eth` *(leave `[NETWORK]` at `192.168.2.1` for USB)*.
3. Save and **Safely Eject** — the board persists the settings and reboots onto the static IP.

## 3. First-Time Web Setup

1. Open **`http://<sdr-ip>/`** (or `http://192.168.2.1/` over USB).
2. Enter your **Callsign** (and optional Name / Grid) on the first-boot screen.
3. *(Optional)* Add your **RX** and **TX / Webcam** frequency preset pills right on the setup screen (or click **Import Browser Presets to This SDR** if re-flashing a card). Presets are stored on both the SDR (`/boot/dvbt/presets.json`) and your browser/app.
4. Click **Save & Launch Dashboard** (or **Skip** for receive-only). Station identity and presets can be updated anytime via **Operator** at the bottom-left of the sidebar.

## 4. Receiving (RX)

Open **Application → DVB-T Receiver** *(or `http://<sdr-ip>/DVB-T/`)*.
- Starts with no hardcoded default frequencies — enter any frequency (`70–6000 MHz`), bandwidth (`2 / 4 / 6 / 7 / 8 MHz`), FEC (`1/2` or `2/3`), guard interval (`1/32`–`1/4`), and **RX1 / RX2** RF port.
- Click **`+ Add Preset`** to save one-click RX preset pills (persisted in both your browser and `/boot/dvbt/presets.json` on the SDR) with live browser playback.

## 5. Transmitting (TX)

TX always boots safely muted (`-89 dB` on both TX1 & TX2, TX LO powered down), requires a valid frequency (`70–6000 MHz`) before keying, and includes an admin-configurable **Control-Link Deadman's Switch** (default **`15 s`** — drops & disarms TX regardless if the browser/app session drops) plus a **Max TX Time-Out Timer** (default **`3 min`**, presets for `1/2/3/5/10 min` or custom `10–3600 s`).

### Option A: Native Desktop Webcam App (Recommended — Rust, Zero External Dependencies)
Download **`dvbt-cam-linux-x64`** (Linux, ~878 KB) or **`dvbt-cam-win-x64.exe`** (Windows, ~820 KB) from **[Releases](https://github.com/ne0phaze/tezuka_fw/releases/latest)** and double-click to run (requires `ffmpeg` on `PATH` or next to the `.exe`):
- Lightweight pure-Rust daemon (`~4 MiB` RAM) opening a standalone GPU-accelerated frameless app window via Chrome/Chromium/Edge/Brave with direct `1920×1080 @ 30 fps` GPU webcam preview (`0%` FFmpeg CPU while idle) and pre-granted local camera permission.
- **User-Saved TX Preset Pills**: Enter any frequency (`70–6000 MHz`) and click **`+ Add Pill`**; presets are retained locally (`~/.config/dvbt_cam.json` / `%APPDATA%\dvbt_cam.json`) and synced automatically with `/boot/dvbt/presets.json` on your SDR.
- **Multi-source TX**: **USB Webcam**, **Slideshow Folder** (mixed images & video clips, `2/5/7/10s` or full clips), **Screen / Window Share** with **Webcam PiP** (5 positions, 3 sizes, Swap), and live-switchable **Broadcast Test Cards** (USA SMPTE, USA 1950s Off-Air, UK BBC Test Card F, UK IBA, PM5544, Studio Dark) via 1-click **Pause / Release Cam**.
- **Automated Repeater Color & Contrast Calibration**: Overlay-safe 65-patch BT.709 calibration card with user-configurable Lower/Upper frequencies, 1-click **Auto Calibrate (Lower → Upper)**, and **Export Cal Bundle (.zip)** packaging the measured JSON, `obs_color_calibrate.ps1` (`65×65×65` GPU `.cube` LUT solver with `-DryRun`, `-Fresh`, and `-Revert`), and Windows `.bat` launchers.
- Hardware GPU encoding (**NVIDIA NVENC** / `x264` fallback), direct lowest-latency **UDP `:5000`** or **TCP `:9002`** ingest, **TX1/TX2 & RX1/RX2** port selectors, lock-gated RX Live Monitor (with **Pop Out** & **Fullscreen**), **SSDP LAN discovery**, and 1-click **Export Debug** + **Log Dir**.
- Built-in **OBSBOT UVC XU** (V4L2 on Linux, pure-COM `IKsControl`/`DirectShow` on Windows), universal **USB UVC PTZ**, and **VISCA-over-IP** camera controls.
- *(Python fallback from source: `python3 sw/dvbt_cam.py <sdr-ip>`.)*

### Option B: Built-In Browser DVB-T Webcam
Open **Application → DVB-T Webcam** in the dashboard — streams directly from the browser via WebCodecs (`H.264` + `AAC`) over `/ws/tx` with no PC install. Includes a built-in **Local 1-Slice H.264 WASM SIMD128 Web Worker** (`118 KB` `.wasm`, zero COOP/COEP headers) that auto-detects multi-slice browser software encoders (e.g. Chrome/Chromium on Linux OpenH264) via a silent 1-frame pre-probe and automatically encodes clean 1-slice H.264 locally (`~70 fps` at 1080p, `< 2 s` latency), plus a movable **Pop Out** RX Monitor window.

### Option C: OBS Studio (RTMP) or Direct MPEG-TS
- **RTMP**: Server `rtmp://<sdr-ip>:1935/live`, Stream Key `obs`
  - Video: `1920x1080`, `29.97 fps`, `x264`, **CBR `1350 Kbps`** (on 2 MHz QPSK; higher bitrates supported on 6 MHz / 16-QAM / 64-QAM), Keyframe `1 s`, Profile `baseline`, x264 Options: `nal-hrd=cbr pic-struct=1 aud=1 slices=1 sliced-threads=0`, Audio `192 Kbps` AAC `48 kHz`.
- **Direct MPEG-TS**: `udp://<sdr-ip>:5000?pkt_size=1316` or `tcp://<sdr-ip>:9002`.
- **Going On Air**: Open **Application → DVB-T Transmitter**, select frequency/mode/port (**TX1** or **TX2**), and click **Arm Stream Auto-Key** (stays muted until stream arrives, auto-mutes 2 s after stop). Use **Stop & Mute** or **TX INHIBIT** anytime.

## 6. Remote Access, Security & External SDR Bypass (Optional)

- **Access Control & Reverse Proxy**: In **Operator → Access Control & Account Review**, enable password protection and point a Cloudflare Tunnel (or reverse proxy) with an empty path to `HTTP <sdr-ip>:8089`. Port `8089` serves the login gate, RBAC roles (`viewer`, `maia`, `operator`, `operator_maia`, `admin`), callsign lock, net-time RX lock, NTP config, and access log over HTTPS. Keep `:1935`, `:5000`, `:9002`, and `:22` private on LAN/VPN.
- **External SDR Hardware Mode (Admin Arm / Disarm)**: Under **Operator → SDR Hardware Mode**, admins can disarm DVB-T RX/TX and put both FPGA cores into raw I/Q bypass (`0x43C30000 = 0`, `0x43C40000 = 0`) so external SDR apps can connect directly over `iiod`, then re-arm to restore `6.857143 MSPS` full-duplex DVB-T operation cleanly.

## User-Saved Frequency Preset Pills

Fresh builds ship with **no hardcoded regional or repeater frequencies** — add your own RX and TX / Webcam frequency pills (`70–6000 MHz`, up to 24 RX + 24 TX):
- **Where to add/remove pills:** Initial Station Setup wizard, **Operator**, **DVB-T Receiver**, **DVB-T Transmitter**, **Browser Webcam**, or the desktop **`dvbt-cam`** app.
- **Dual persistence:** Pills are stored both on the SDR (`/boot/dvbt/presets.json` via `GET`/`POST /api/presets`) and locally in your browser (`localStorage`) / desktop app (`dvbt_cam.json`), syncing automatically across devices and surviving SD card reflashes.
- **Optional SD build pre-seeding:** For personal SD builds, pass `--presets my_presets.json` to `scripts/build_sd_release.py` to bake `sdimg/dvbt/presets.json` directly onto the card.

*(FPGA v8 executes **4-bit Hardware RX FEC and 1-clock SDP Hardware TX FEC in the XC7Z020 PL** — freeing the Cortex-A9 cores to sustain **32 simultaneous viewers / 144.6 Mbps LAN HTTP & 139.2 Mbps Cloudflare TLS 1.3** — and adds circular `cp_backoff` across GI `1/32`–`1/4`, **selectable in-line RX scattered-pilot smoothing (`Off / 3 / 5 / 7 taps`)**, **20-DSP folded TX FIR**, **1× full-rate 3–8 MHz 64-QAM 7/8 TX**, variable **0.5–16 MHz RX BW**, FEC `1/2`–`7/8`, and **QPSK / 16-QAM / 64-QAM** TX.)*

## Updating an Existing Tezuka Install

For a LibreSDR or PlutoSky R2 already running upstream Tezuka from microSD with SSH enabled (uses prebuilt binaries in [`firmware/`](firmware/)):

```bash
git clone https://github.com/ne0phaze/tezuka_fw.git
cd tezuka_fw
./install.sh
```

Backs up `/boot/system_top.bin.orig`, verifies SHA-256 checksums, flashes the board's FPGA v8 bitstream (`system_top_v8.bin` or `system_top_v8_plutoskyr2.bin`), installs `fpga_util*.json`, daemons, web UIs, and WASM H.264/MP2 workers, and reboots with TX muted.

## Pluto+ (Transmit Only)

A **Pluto+ (Zynq-7010 / AD9363)** running Tezuka from microSD supports DVB-T **TX only** (same TX daemon, web UI, OBS/RTMP/UDP/TCP ingest, auto-key, TX1/TX2 select, and SSDP discovery). `install.sh` refuses Pluto+ boards; deploy with:

```bash
BOARD=plutoplus ./scripts/build_bitstream.sh ../maia-sdr
make arm
./sw/deploy_to_libresdr.sh <pluto-ip> build/bitstream-plutoplus/system_top.bin
./scripts/install_ssdp.sh <pluto-ip>
```

## PlutoSky R2 (Receive + Transmit)

A **PlutoSky R2 (Zynq-7020 / AD9361)** running Tezuka from microSD gets the same **FPGA v8** DVB-T **RX + TX** cores as the LibreSDR (the upstream DVB-S2 modulator is disabled to make room) and the full DVB-T feature set. `./install.sh` detects the board and installs its own bitstream (`firmware/system_top_v8_plutoskyr2.bin`, with `fpga_util_plutoskyr2.json`) together with the same daemons, dashboard, SSDP, and test cards as on the LibreSDR. The upstream 10 MHz reference controller (ADF4001) keeps working.

To rebuild the bitstream: `BOARD=plutoskyr2 ./scripts/build_bitstream.sh ../maia-sdr` (output in `build/bitstream-plutoskyr2/`).

On boards fitted with the always-on PA, the boot hook mutes both TX ports (`-89 dB`, TX LO powered down) as soon as it runs, and the TX daemon keeps them muted whenever it is unkeyed. Before the hook runs, the AD9361 sits at its boot defaults (TX LO on, `-10 dB`): power up into a dummy load or attenuator. Expect much more output than a bare AD9361 for the same attenuation setting: start bench tests at high TX attenuation.

---

# Part 2 — DVB-T Source Code & Developer Guide

## Repository Layout

| Path | Description |
|---|---|
| `rtl/` | FPGA v8 2K DVB-T RX (`0x43C30000`, RX1/RX2 + **4-bit HW RX FEC** + circular `cp_backoff` + selectable pilot smoothing) and TX (`0x43C40000`, QPSK/16-QAM/64-QAM, TX1/TX2 + **1-clock SDP HW TX FEC** + 20-DSP TX FIR + 1× full-rate 3–8 MHz TX) Verilog RTL |
| `vivado/` | Block-design Tcl hooks (`integrate_dvbt_rx.tcl`, `integrate_dvbt_tx.tcl`), CDC (`dvbt_cdc.xdc`), and multicycle timing (`dvbt_timing.xdc`) |
| `sw/` | Static ARM NEON daemons (`dvbt_rx_daemon.c`, `dvbt_tx_daemon.c`, `dvbt_ssdpd.c`), repeater MPTS mux (`dvbt_mux.h`, `dvbt_si.h`), WASM 1-slice H.264 (`sw/wasm_h264/`) & WASM MP2 (`sw/wasm_mp2/`) sources, `dvbt_cam.py`, and `deploy_to_libresdr.sh` |
| `app/dvbt_cam_rs/` | Official pure-Rust standalone desktop webcam app (Linux x64 & Windows x64, zero external crates, GPU Chrome/Edge `--app=`, V4L2/DirectShow + OBSBOT XU) |
| `web/` | On-board DVB-T RX/TX/Webcam UIs (`index.html`, `tx_standalone.html`, `webcam_browser.html`, `h264_1slice_worker.js`, `h264_1slice.wasm`, `mp2_enc.wasm`, `webcam.html`) and DVB-T Tezuka Dashboard (`web/dashboard/`) |
| `scripts/` | Host setup, Vivado bitstream builder (`build_bitstream.sh`), PL utilization JSON generator (`fpga_util_json.py`), CI/bench tooling (`scripts/ci/`), and SD card zip packager (`build_sd_release.py`) |
| `firmware/` | Prebuilt LibreSDR & PlutoSky R2 deployment artifacts (`system_top_v8.bin`, `system_top_v8_plutoskyr2.bin`, `fpga_util*.json`, ARM daemons, SD test cards, `SHA256SUMS.txt`) used by `install.sh` & `build_sd_release.py` |
| `sim/` | Verilator RX/TX/FEC/QAM testbenches (`tb_dvbt_rx_axi.cpp`, `tb_dvbt_rx_fec.cpp`, `tb_dvbt_rx_rs204.cpp`, `tb_dvbt_tx_fec.cpp`, `tb_dvbt_tx_qam.cpp`, `tb_mux.c`) and multi-viewer load simulator (`load_sim.py`) |
| `tools/` | On-board hardware tester (`board_test.py`), link/latency/IQ/SI measurement tools, repeater color calibration scripts, SSDP discovery (`dvbt_discover.py`), plus upstream Tezuka utilities |
| `docs/` | [API Reference](docs/API.md), [Repeater Mux](docs/mux.md), [CI & Bench](docs/ci.md), [Perf Baseline](docs/perf_baseline.md), [Vivado Build Guide](docs/vivado_integration.md), [HDL Map](docs/tezuka_hdl_map.md), [Architecture](docs/ARCHITECTURE.md) |
| `board/`, `configs/`, `package/`, `patches/`, `Dashboard/`, `build.sh` | Upstream `F5OEO/tezuka_fw` Buildroot firmware distribution tree preserved as the base OS |

## Build Commands

```bash
# Host tools & static ARM Cortex-A9 NEON daemons + full Verilator verification
./scripts/setup_host.sh
make build && make verify && make verify-rx-fec && make verify-qam

# Official Rust desktop webcam app (Linux x64 + Windows x64 cross-compile; CI builds in .github/workflows/build_dvbt_cam.yml)
make -C app/dvbt_cam_rs linux windows

# Rebuild DVB-T Tezuka web dashboard bundle (requires Node.js + Python 3)
python3 web/dashboard/bundle.py > web/tezuka_index.html

# Rebuild FPGA bitstream (Vivado 2023.1/2023.2; set BOARD=plutoplus or BOARD=plutoskyr2)
./scripts/build_bitstream.sh ../maia-sdr

# Package bootable SD card release zip from an extracted upstream Tezuka release dir
# (supports --board libre|plutoskyr2 and optional --presets presets.json)
python3 scripts/build_sd_release.py --board libre <upstream-tezuka-libre-dir> tezuka-libre-v0.3.24-dvbt.zip

# On-board hardware verification (requires dummy loads for tx/loopback; add --rf-port 2 for TX2/RX2)
python3 tools/board_test.py <sdr-ip> health|tx|loopback --dummy-loads
```

## Receiver Settings

`dvbt_rx_daemon` (also settable in `/api/config`): `-A <n>` adaptive soft-bit gain ahead of the Viterbi
(default 140, `0` = off), `-V 3|4` Viterbi soft-decision bits (default 4), and `-P 1|3|5|7` pilot
channel-estimate smoothing (default 5; needs a bitstream with it, ignored otherwise). `/api/status`
reports the live pre-Viterbi BER (`pre_vit_ber`) and the matching SNR estimate (`snr_est_db`).

## On-Air Notes (ATV Repeaters)

- Every source into the repeater must use PMT `0x0640`, video and PCR `0x0641`, audio `0x0642` (the HiDes
  SI table). A stream with FFmpeg's defaults (PMT `0x1000`, PIDs `0x100`/`0x101`) moves the repeater's
  receiver to those PIDs, and every standard stream after it shows a grey picture.
- Keep the stream at about 75–80% of the channel or less (`/api/tx/status` `latency.payload_pct`): near
  100% the queue in the board grows with every encoder burst.

## Rebuilding the FPGA Bitstream (`system_top.bin`)

Requires **Vivado 2023.1/2023.2** and the upstream Tezuka HDL project. `./scripts/build_bitstream.sh [path/to/maia-sdr]` automates the build and the `bootgen` conversion to `build/bitstream/system_top.bin`. `BOARD=plutoplus` builds the Pluto+ TX-only image into `build/bitstream-plutoplus/system_top.bin` (77/80 DSP; the AD9363 interface's FPGA IQ correction and DC filter are disabled on that board to fit). See **[docs/vivado_integration.md](docs/vivado_integration.md)** (build, Windows setup, timing closure) and **[docs/tezuka_hdl_map.md](docs/tezuka_hdl_map.md)**.

**On-board tests:** `python3 tools/board_test.py <sdr-ip> health|tx|loopback|quality --dummy-loads` checks a flashed board (TX into dummy loads, RX loopback, safety mutes). The saved TX channel, port and attenuation are put back afterwards.

**Network discovery:** `make sw/dvbt_ssdpd_arm && ./scripts/install_ssdp.sh <sdr-ip>` adds SSDP / DNS-SD, so the board appears in Windows *Network* and in `python3 tools/dvbt_discover.py`.

## Measuring Latency and Link Quality

The tools below measure a board pair end to end; the bench results, the method and the history of
the reference results are in **[docs/perf_baseline.md](docs/perf_baseline.md)**. All of them key a transmitter: use dummy loads
or a deliberately tiny antenna link, on a frequency you are licensed for (`--freq`), and they put
the boards' saved settings back afterwards.

| Tool | Measures |
|---|---|
| `tools/board_test.py <tx> quality --rx-host <rx>` | Pass/fail gate: decode errors and lock at a fixed TX level, then median latency, key-up and unkey through the link |
| `tools/latency_probe.py` | TS latency with one clock (`--transport tcp\|udp\|rtmp`, `--burst-s` for an OBS-like start-up burst) |
| `tools/link_bench.py` | The link threshold: lowers the TX level until the receiver's own counters show errors |
| `tools/pilot_ab.py` | Paired A/B of a receiver setting at a fixed TX level (pilot smoothing, soft-bit gain, RX tuning offset) |
| `tools/iq_analyze.py` | Raw IQ capture and offline MER / CFO / clock / phase / spectrum analysis |

Example, Pluto+ TX2 → LibreSDR RX2 over small antennas:

```bash
python3 tools/board_test.py <pluto-ip> quality --dummy-loads --rf-port 2 --freq 906 --rx-host <libre-ip> --callsign <CALL>
```

---

# Part 3 — Upstream Tezuka Buildroot Base (`F5OEO/tezuka_fw`)

The upstream Buildroot firmware builder (`build.sh`, `getbuildroot.sh`, `board/`, `configs/`, `package/`, `patches/`) from **[F5OEO/tezuka_fw](https://github.com/F5OEO/tezuka_fw)** is preserved in this repository. To build a stock base Buildroot image from source (Debian/Ubuntu):

```bash
sudo apt install pkg-config libssl-dev libclang-dev jq
./getbuildroot.sh
./build.sh libre
```

See upstream **[F5OEO/tezuka_fw](https://github.com/F5OEO/tezuka_fw)** for full Buildroot documentation, board matrix, and native DVB-S / DVB-S2 support.

---

# Acknowledgments & Credits

Full attribution is listed in **[CREDITS.md](CREDITS.md)**:

- **Original Tezuka Firmware (`F5OEO/tezuka_fw`)**: Created by **Evariste Courjaud (`F5OEO`)** with contributions from `xwings`, `gretel`, `Tom Hensel`, `Mario Behn`, `Alexander Voronov`, `Dawid SQ6EMM`, `DO2THX`, `Leonardo`, `pa3gsb`, `sv1eia`, `F4HSL-Yves`, `Vasyl Samoilov`, `Wouter van Gulik`, `Johan`, `dead9ixels`, and the broader open-source SDR community (including Daniel Estévez / Maia-SDR, Gwenhael Goavec-Merou, LamaBleu, and `hz12opensource/libresdr`).
  - Please consider supporting upstream Tezuka development: [Sponsor F5OEO on GitHub](https://github.com/sponsors/F5OEO) · [Donate via PayPal](https://paypal.me/f5oeodev)
- **DVB-T Fork (`ne0phaze/tezuka_fw`)**:
  - **`ne0phaze` (`W7ITL`)** — creator and maintainer of this DVB-T fork: FPGA 2K DVB-T RX/TX cores & hardware FEC, ARM NEON daemons, web UI & Dashboard DVB-T integration, 1-slice H.264 WASM encoder, pure-Rust `dvbt-cam` desktop app, RBAC/Cloudflare gateway, Admin SDR Arm/Disarm mode, and repeater color calibration.
  - **`cpicoto`** — multi-QAM/dual-port/Pluto+ & PlutoSky R2 FPGA targets, RX pilot smoothing, 1× full-rate 3–8 MHz TX, `/api/perf` telemetry, repeater MPTS multiplexer, SSDP/DNS-SD discovery, CI simulation workflows, and OTA bench test matrix.

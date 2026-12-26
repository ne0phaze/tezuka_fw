# LibreSDR Zynq-7020 DVB-T Receiver & Transmitter Makefile
SDR_IP ?= 192.168.2.1
CC     ?= gcc
CXX    ?= g++
ARM_CC    ?= arm-linux-gnueabihf-gcc
ARM_STRIP ?= arm-linux-gnueabihf-strip
TMPDIR    ?= /tmp

HOST_CFLAGS  := -O3 -Wall -Wextra -Werror
HOST_SAN_CFLAGS := -O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=all -Wall -Wextra -Werror
HOST_CXXFLAG := -O3 -march=native -Wall -Wextra -Werror
ARM_CFLAGS   := -O3 -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -fno-math-errno -fno-trapping-math -ffunction-sections -fdata-sections -Wl,--gc-sections -static -Wall -Wextra -Werror

# Optional in-process mbedTLS 3.6 LTS (built via ./scripts/build_mbedtls.sh)
ifneq ($(wildcard build/mbedtls/host/lib/libmbedtls.a),)
HOST_TLS_CFLAGS := -DDVBT_WITH_MBEDTLS -Ibuild/mbedtls/host/include
HOST_TLS_LIBS   := build/mbedtls/host/lib/libmbedtls.a build/mbedtls/host/lib/libmbedx509.a build/mbedtls/host/lib/libmbedcrypto.a
endif
ifneq ($(wildcard build/mbedtls/arm/lib/libmbedtls.a),)
ARM_TLS_CFLAGS  := -DDVBT_WITH_MBEDTLS -Ibuild/mbedtls/arm/include
ARM_TLS_LIBS    := build/mbedtls/arm/lib/libmbedtls.a build/mbedtls/arm/lib/libmbedx509.a build/mbedtls/arm/lib/libmbedcrypto.a
endif

.PHONY: all build host arm verify verify-pairing verify-sanitize verify-qam verify-rx-fec verify-dvbt2 verify-dvbt2-hw verify-phase3 start stop deploy vivado-pkg clean help

all: build

help:
	@echo "LibreSDR DVB-T RX/TX Targets:"
	@echo "  make build                     Build host RX/FEC binaries + ARM NEON binary (if cross-gcc installed)"
	@echo "  make host                      Build workstation binaries only (sw/pl_demod_live, sim/dvbt_rx_daemon)"
	@echo "  make arm                       Cross-compile static ARM Cortex-A9 NEON binary (sw/dvbt_rx_daemon_arm)"
	@echo "  make verify                    Run syntax checks + pairing tests + 3x duplex TX->RX FEC 2/3 loopback"
	@echo "  make verify-pairing            Run offline TEZUKA device pairing & auth regression suite"
	@echo "  make verify-sanitize           Run ASan/UBSan parser fuzz + pairing suites on host daemons"
	@echo "  make verify-qam                Run Verilator FPGA v5 TX simulation (QPSK, 16-QAM, 64-QAM + TPS BCH)"
	@echo "  make verify-rx-fec             Run Verilator Phase 2 FPGA RX HW FEC verification (RS 0..9 + R1/2 + R2/3 + AXI)"
	@echo "  make start [SDR_IP=...]        Start RX bridge (:8088) and TX control panel (:8089)"
	@echo "  make stop                      Stop local RX bridge and TX control panel"
	@echo "  make deploy [SDR_IP=...]       Deploy & persist ARM daemon, Web UI, and boot autostart to LibreSDR"
	@echo "  make vivado-pkg                Rebuild vivado/libresdr_dvbt_vivado_pkg.tar.gz handoff archive"
	@echo "  make clean                     Remove compiled binaries (keeps source and captures)"

build: host
	@if command -v $(ARM_CC) >/dev/null 2>&1; then \
		$(MAKE) arm; \
	else \
		echo "[make] $(ARM_CC) not found — skipped ARM cross-compile (run ./scripts/setup_host.sh to install)."; \
	fi

host: sw/pl_demod_live sim/dvbt_rx_daemon sim/dvbt_tx_daemon sim/dvbt_ssdpd

arm: sw/dvbt_rx_daemon_arm sw/dvbt_tx_daemon_arm sw/dvbt_ssdpd_arm sw/ntsc_tx_arm

sw/pl_demod_live: sw/pl_demod_live.cpp
	$(CXX) $(HOST_CXXFLAG) $< -lfftw3f -lm -pthread -o $@

sim/dvbt_rx_daemon: sw/dvbt_rx_daemon.c sw/dvbt_auth.h sw/dvbt_tls.h sw/dvbt_tps.h sw/dvbt_devname.h sw/dvbt_pts_probe.h sw/dvbt_ts_probe.h sw/ntsc_demod.h sw/dvbt2_tables.h sw/dvbt2_tx.h sw/dvbt2_rx.h sw/iio_dma.h sw/ad9361_fir.h
	$(CC) $(HOST_CFLAGS) $(HOST_TLS_CFLAGS) $< $(HOST_TLS_LIBS) -lm -pthread -o $@

sw/dvbt_rx_daemon_arm: sw/dvbt_rx_daemon.c sw/dvbt_auth.h sw/dvbt_tls.h sw/dvbt_tps.h sw/dvbt_devname.h sw/dvbt_pts_probe.h sw/dvbt_ts_probe.h sw/ntsc_demod.h sw/dvbt2_tables.h sw/dvbt2_tx.h sw/dvbt2_rx.h sw/iio_dma.h sw/ad9361_fir.h
	$(ARM_CC) $(ARM_CFLAGS) $(ARM_TLS_CFLAGS) $< $(ARM_TLS_LIBS) -lm -pthread -o $@
	$(ARM_STRIP) -s $@

sim/dvbt_tx_daemon: sw/dvbt_tx_daemon.c sw/dvbt_tx_fec.h sw/dvbt2_tables.h sw/dvbt2_tx.h sw/dvbt_auth.h sw/dvbt_tls.h sw/dvbt_devname.h sw/dvbt_stream_key.h sw/iio_dma.h sw/dvbt_perf.h sw/dvbt_mux.h sw/dvbt_ws_pacer.h sw/dvbt_si.h sw/dvbt_fpga_cores.h sw/dvbt_core_arbiter.h sw/ad9361_fir.h
	$(CC) $(HOST_CFLAGS) $(HOST_TLS_CFLAGS) $< $(HOST_TLS_LIBS) -lm -pthread -o $@

sw/dvbt_tx_daemon_arm: sw/dvbt_tx_daemon.c sw/dvbt_tx_fec.h sw/dvbt2_tables.h sw/dvbt2_tx.h sw/dvbt_auth.h sw/dvbt_tls.h sw/dvbt_devname.h sw/dvbt_stream_key.h sw/iio_dma.h sw/dvbt_perf.h sw/dvbt_mux.h sw/dvbt_ws_pacer.h sw/dvbt_si.h sw/dvbt_fpga_cores.h sw/dvbt_core_arbiter.h sw/ad9361_fir.h
	$(ARM_CC) $(ARM_CFLAGS) $(ARM_TLS_CFLAGS) $< $(ARM_TLS_LIBS) -lm -pthread -o $@
	$(ARM_STRIP) -s $@

# SSDP / DNS-SD discovery daemon (installed with scripts/install_ssdp.sh)
sim/dvbt_ssdpd: sw/dvbt_ssdpd.c sw/dvbt_devname.h
	$(CC) $(HOST_CFLAGS) $< -o $@

sw/dvbt_ssdpd_arm: sw/dvbt_ssdpd.c sw/dvbt_devname.h
	$(ARM_CC) $(ARM_CFLAGS) $< -o $@
	$(ARM_STRIP) -s $@

sw/ntsc_tx_arm: sw/ntsc_tx.c sw/ntsc_demod.h sw/iio_dma.h
	$(ARM_CC) $(ARM_CFLAGS) $< -lm -o $@
	$(ARM_STRIP) -s $@

verify-pairing: host
	@echo "=== Running Device Pairing & Auth Regression Suite ==="
	python3 sim/test_pairing.py

verify-sanitize:
	@echo "=== 1. Compiling ASan+UBSan Host Daemons & C Parser Harness ==="
	$(CC) $(HOST_SAN_CFLAGS) $(HOST_TLS_CFLAGS) sw/dvbt_rx_daemon.c $(HOST_TLS_LIBS) -lm -pthread -o "$(TMPDIR)/dvbt_rx_daemon_san"
	$(CC) $(HOST_SAN_CFLAGS) $(HOST_TLS_CFLAGS) sw/dvbt_tx_daemon.c $(HOST_TLS_LIBS) -lm -pthread -o "$(TMPDIR)/dvbt_tx_daemon_san"
	$(CC) $(HOST_SAN_CFLAGS) sw/dvbt_ssdpd.c -o "$(TMPDIR)/dvbt_ssdpd_san"
	$(CC) $(HOST_SAN_CFLAGS) sim/test_parsers_san.c -lm -pthread -o "$(TMPDIR)/test_parsers_san"
	@echo "=== 2. Running ASan+UBSan C Parser Unit & Fuzz Corpus ==="
	ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 "$(TMPDIR)/test_parsers_san"
	@echo "=== 3. Running Device Pairing Suite Under ASan+UBSan ==="
	ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
		python3 sim/test_pairing.py --txd "$(TMPDIR)/dvbt_tx_daemon_san" --rxd "$(TMPDIR)/dvbt_rx_daemon_san" --ssdpd "$(TMPDIR)/dvbt_ssdpd_san"
	@echo "=== 4. Running Live HTTP / JSON / WebSocket /ws/tx Fuzz Suite Under ASan+UBSan ==="
	python3 sim/test_parser_fuzz.py --txd "$(TMPDIR)/dvbt_tx_daemon_san" --rxd "$(TMPDIR)/dvbt_rx_daemon_san"
	@rm -f "$(TMPDIR)/dvbt_rx_daemon_san" "$(TMPDIR)/dvbt_tx_daemon_san" "$(TMPDIR)/dvbt_ssdpd_san" "$(TMPDIR)/test_parsers_san"
	@echo "=== ALL SANITIZER CHECKS PASSED ==="

verify: host
	@echo "=== 1. Checking Python syntax ==="
	python3 -m py_compile sw/dvbt_tx.py sim/analyze_dvbt_tps.py sim/test_pairing.py sim/test_ssdp.py
	@echo "=== 1b. Running Device Pairing & Auth Regression Suite ==="
	python3 sim/test_pairing.py
	@echo "=== 1c. Running Analog NTSC (AM-VSB + FM-ATV) Encoder/Demodulator & HEVC TS Probe Suite ==="
	$(CC) $(HOST_CFLAGS) sim/test_ntsc_hevc.c -lm -o "$(TMPDIR)/test_ntsc_hevc"
	"$(TMPDIR)/test_ntsc_hevc"
	$(CC) $(HOST_CFLAGS) sw/ntsc_tx.c -lm -o "$(TMPDIR)/ntsc_tx_sim"
	"$(TMPDIR)/ntsc_tx_sim" --sim-test --sim-jpg "$(TMPDIR)/ntsc_tx_sim.jpg"
	@rm -f "$(TMPDIR)/test_ntsc_hevc" "$(TMPDIR)/ntsc_tx_sim" "$(TMPDIR)/ntsc_tx_sim.jpg" /tmp/test_ntsc_am.jpg /tmp/test_ntsc_fm.jpg
	@echo "=== 1d. Running Cognitive RX Signal-Classifier & Auto-Core Arbiter Suite ==="
	$(CC) $(HOST_CFLAGS) sim/test_core_arbiter.c -lm -o "$(TMPDIR)/test_core_arbiter"
	"$(TMPDIR)/test_core_arbiter"
	@rm -f "$(TMPDIR)/test_core_arbiter"
	@echo "=== 1e. Running DVB-T2 2K Short-FECFRAME End-to-End Modem Suite (QPSK..256-QAM, 1/2..5/6, PP1..PP7) ==="
	$(CC) $(HOST_CFLAGS) -Isw sim/test_dvbt2_modem.c -lm -o "$(TMPDIR)/test_dvbt2_modem"
	"$(TMPDIR)/test_dvbt2_modem"
	@rm -f "$(TMPDIR)/test_dvbt2_modem"
	@echo "=== 2. Running 3x Full-Duplex TX -> 3x RX FIR Decimator -> FEC 2/3 Loopback ==="
	@rm -f "$(TMPDIR)/dvbt_make_verify.cs16"
	HOME="$(TMPDIR)" python3 sw/dvbt_tx.py --clock-mode duplex6m --source motion --duration 1.5 --dry-run "$(TMPDIR)/dvbt_make_verify.cs16" 2>/dev/null
	./sw/pl_demod_live -i "$(TMPDIR)/dvbt_make_verify.cs16" -d 3 | ./sim/dvbt_rx_daemon -i - -r 2/3
	@rm -f "$(TMPDIR)/dvbt_make_verify.cs16"
	@if command -v verilator >/dev/null 2>&1; then \
		echo "=== 3. Verilator RTL Lint (RX + HW FEC + QAM/MER/TPS + T2 P1/OFDM + TX + HW FEC) ==="; \
		verilator --lint-only -Wall -Irtl rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/ntsc_rx_dsp.v rtl/dvbt2_p1_sync.v rtl/nb_decim_hb.v rtl/decim3_fir.v rtl/gi_sync.v rtl/pilot_eq.v rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v rtl/dvbt_rx_fec.v rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v; \
		verilator --lint-only -Wall -Irtl rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v rtl/tx_dpd_lut.v; \
	fi
	@echo "=== ALL CHECKS PASSED ==="

verify-qam:
	@echo "=== 1. Verilator dvbt_tx_fec Bit-Exact Check (15 Modes: QPSK/16/64-QAM x 1/2..7/8) ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl -CFLAGS "-I$(CURDIR)/sw" --Mdir "$(TMPDIR)/obj_dvbt_tx_fec" \
		rtl/dvbt_tx_fec.v $(CURDIR)/sim/tb_dvbt_tx_fec.cpp -o Vdvbt_tx_fec
	"$(TMPDIR)/obj_dvbt_tx_fec/Vdvbt_tx_fec"
	@echo "=== 2. Verilator FPGA v6 TX QAM + HW FEC Verification (QPSK / 16-QAM / 64-QAM) ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl -CFLAGS "-I$(CURDIR)/sw" --Mdir "$(TMPDIR)/obj_dvbt_tx_qam" \
		rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v rtl/tx_dpd_lut.v \
		$(CURDIR)/sim/tb_dvbt_tx_qam.cpp -o Vdvbt_tx_qam
	"$(TMPDIR)/obj_dvbt_tx_qam/Vdvbt_tx_qam"
	@echo "=== 3. Verilator Radial Soft-Knee OFDM CFR Verification (PAPR / MER / ACLR) ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl -CFLAGS "-I$(CURDIR)/sw" --Mdir "$(TMPDIR)/obj_tx_cfr" \
		rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v rtl/tx_dpd_lut.v \
		$(CURDIR)/sim/tb_tx_cfr.cpp -o Vtx_cfr
	"$(TMPDIR)/obj_tx_cfr/Vtx_cfr"
	@echo "=== 4. Verilator Narrowband 2x/4x/8x HB Decim/Interp Verification (6x/12x/24x 64-QAM HW-FEC + ACLR) ==="
	verilator --cc --exe --build -j 0 -O3 -CFLAGS -O2 -Wall -Irtl --Mdir "$(TMPDIR)/obj_nb_hb" \
		sim/dvbt2_top_sim.v \
		rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v rtl/tx_dpd_lut.v \
		rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/ntsc_rx_dsp.v rtl/dvbt2_p1_sync.v rtl/nb_decim_hb.v rtl/decim3_fir.v rtl/gi_sync.v \
		rtl/pilot_eq.v rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v rtl/dvbt_rx_fec.v \
		rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v \
		rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v \
		$(CURDIR)/sim/tb_nb_hb.cpp -o Vnb_hb
	"$(TMPDIR)/obj_nb_hb/Vnb_hb"
	@rm -rf "$(TMPDIR)/obj_dvbt_tx_fec" "$(TMPDIR)/obj_dvbt_tx_qam" "$(TMPDIR)/obj_tx_cfr" "$(TMPDIR)/obj_nb_hb"

verify-rx-fec: host
	@echo "=== 1. Verilator RS(204,188) 0..9 Error Torture & PRBS Verification ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl --Mdir "$(TMPDIR)/obj_rs204" \
		rtl/dvbt_rx_rs204.v $(CURDIR)/sim/tb_dvbt_rx_rs204.cpp -o Vdvbt_rx_rs204
	"$(TMPDIR)/obj_rs204/Vdvbt_rx_rs204"
	@echo "=== 2. Verilator dvbt_rx_fec Real Rate-1/2 & Rate-2/3 Bit-Exact Verification ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl --Mdir "$(TMPDIR)/obj_rx_fec" \
		rtl/dvbt_rx_fec.v rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v \
		$(CURDIR)/sim/tb_dvbt_rx_fec.cpp -o Vdvbt_rx_fec
	"$(TMPDIR)/obj_rx_fec/Vdvbt_rx_fec" sim/pl_softbits.s8 "$(TMPDIR)/hw_r12.ts" 0 0 0
	"$(TMPDIR)/obj_rx_fec/Vdvbt_rx_fec" sim/pl_softbits.s8 "$(TMPDIR)/hw_r12_auto.ts" 1 1 0
	@echo "=== 3. Verilator Full PL dvbt_rx_axi (IQ -> RX1/RX2 + HW FEC + MER + TPS -> 188B TS) ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl -CFLAGS "-I$(CURDIR)/sw" --Mdir "$(TMPDIR)/obj_rx_axi" \
		rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/ntsc_rx_dsp.v rtl/dvbt2_p1_sync.v rtl/nb_decim_hb.v rtl/decim3_fir.v rtl/gi_sync.v rtl/pilot_eq.v rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v \
		rtl/dvbt_rx_fec.v rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v \
		$(CURDIR)/sim/tb_dvbt_rx_axi.cpp -o Vdvbt_rx_axi
	"$(TMPDIR)/obj_rx_axi/Vdvbt_rx_axi" captures/repeater_6m_qpsk.cs16
	@rm -rf "$(TMPDIR)/obj_rs204" "$(TMPDIR)/obj_rx_fec" "$(TMPDIR)/obj_rx_axi" "$(TMPDIR)/hw_r12.ts" "$(TMPDIR)/hw_r12_auto.ts"

verify-dvbt2:
	@echo "=== 1. DVB-T2 2K Short-FECFRAME End-to-End Modem Suite (TX -> AWGN + Timing/Phase -> RX) ==="
	$(CC) $(HOST_CFLAGS) -Isw sim/test_dvbt2_modem.c -lm -o "$(TMPDIR)/test_dvbt2_modem"
	"$(TMPDIR)/test_dvbt2_modem"
	@rm -f "$(TMPDIR)/test_dvbt2_modem"
	@echo "=== 2. Verilator DVB-T2 2K TX -> RX Hardware Loopback (6 MHz 1x + GI 19/256 + 2 MHz 3x FIR) ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl --Mdir "$(TMPDIR)/obj_t2_loop" \
		sim/dvbt2_top_sim.v \
		rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v rtl/tx_dpd_lut.v \
		rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/ntsc_rx_dsp.v rtl/dvbt2_p1_sync.v rtl/nb_decim_hb.v rtl/decim3_fir.v rtl/gi_sync.v \
		rtl/pilot_eq.v rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v rtl/dvbt_rx_fec.v \
		rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v \
		rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v \
		$(CURDIR)/sim/tb_dvbt2_loopback.cpp -o Vdvbt2_top_sim
	"$(TMPDIR)/obj_t2_loop/Vdvbt2_top_sim"
	@rm -rf "$(TMPDIR)/obj_t2_loop"

verify-dvbt2-hw:
	@echo "=== 1. Verilator HW-FEC DVB-T2 TX Bit-Exact Suite (BBFramer + BCH + LDPC + Frame) ==="
	verilator --cc --exe --build -j 0 -Wall -Irtl -CFLAGS "-I$(CURDIR)/sw" --Mdir "$(TMPDIR)/obj_t2_hw_tx" \
		rtl/dvbt2_tx_top.v rtl/dvbt2_tx_bbframer.v rtl/dvbt2_tx_fec.v rtl/dvbt2_tx_frame.v \
		$(CURDIR)/sim/tb_dvbt2_tx_full.cpp -o Vdvbt2_tx_full
	"$(TMPDIR)/obj_t2_hw_tx/Vdvbt2_tx_full"
	@echo "=== 2. Verilator HW-FEC DVB-T2 Full RTL-to-RTL Loopback (QPSK..256-QAM, 1/2..5/6, AWGN + STO + Phase) ==="
	verilator --cc --build -j 0 -Wall -Irtl --Mdir "$(TMPDIR)/obj_t2_hw_rx" \
		rtl/dvbt2_rx_top.v rtl/dvbt2_rx_demod.v rtl/dvbt2_rx_ldpc.v rtl/dvbt2_rx_bch.v
	$(CXX) -O2 -I$(CURDIR)/sw -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
		-I"$(TMPDIR)/obj_t2_hw_tx" -I"$(TMPDIR)/obj_t2_hw_rx" \
		$(CURDIR)/sim/tb_dvbt2_hw_loopback.cpp \
		"$(TMPDIR)/obj_t2_hw_tx/Vdvbt2_tx_top__ALL.a" \
		"$(TMPDIR)/obj_t2_hw_rx/Vdvbt2_rx_top__ALL.a" \
		"$(TMPDIR)/obj_t2_hw_tx/verilated.o" \
		"$(TMPDIR)/obj_t2_hw_tx/verilated_threads.o" \
		-lm -pthread -latomic -o "$(TMPDIR)/Vdvbt2_hw_loopback"
	"$(TMPDIR)/Vdvbt2_hw_loopback"
	@rm -rf "$(TMPDIR)/obj_t2_hw_tx" "$(TMPDIR)/obj_t2_hw_rx" "$(TMPDIR)/Vdvbt2_hw_loopback"

verify-phase3:
	@echo "=== Verilator Phase 3 Suite (3A FPGA NTSC AM/FM + 3B TX PA DPD LUT + 3C 54-bin ChTap) ==="
	verilator --cc --build -j 0 -O3 -Wall -Irtl --Mdir "$(TMPDIR)/obj_p3_tx" \
		rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_fec.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v rtl/nb_interp_hb.v rtl/tx_dpd_lut.v rtl/dvbt_async_fifo.v
	verilator --cc --build -j 0 -O3 -Wall -Irtl --Mdir "$(TMPDIR)/obj_p3_rx" \
		rtl/dvbt_rx_axi.v rtl/dvbt_rx_core.v rtl/ntsc_rx_dsp.v rtl/dvbt2_p1_sync.v rtl/nb_decim_hb.v rtl/decim3_fir.v rtl/gi_sync.v rtl/pilot_eq.v rtl/dvbt_qam_demap.v rtl/sym_deinterleaver.v \
		rtl/dvbt_rx_fec.v rtl/dvbt_rx_depunc.v rtl/dvbt_rx_viterbi.v rtl/dvbt_rx_sync_forney.v rtl/dvbt_rx_rs204.v rtl/dvbt_async_fifo.v rtl/dvbt_cdc_bus.v
	$(CXX) -O2 -I$(CURDIR)/sw -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
		-I"$(TMPDIR)/obj_p3_tx" -I"$(TMPDIR)/obj_p3_rx" \
		$(CURDIR)/sim/tb_phase3_rtl.cpp \
		"$(TMPDIR)/obj_p3_tx/Vdvbt_tx_axi__ALL.a" \
		"$(TMPDIR)/obj_p3_rx/Vdvbt_rx_axi__ALL.a" \
		"$(TMPDIR)/obj_p3_tx/verilated.o" \
		"$(TMPDIR)/obj_p3_tx/verilated_threads.o" \
		-lm -pthread -latomic -o "$(TMPDIR)/Vphase3_rtl"
	"$(TMPDIR)/Vphase3_rtl"
	@rm -rf "$(TMPDIR)/obj_p3_tx" "$(TMPDIR)/obj_p3_rx" "$(TMPDIR)/Vphase3_rtl"

deploy: arm
	./sw/deploy_to_libresdr.sh "$(SDR_IP)"

vivado-pkg:
	tar -czf vivado/libresdr_dvbt_vivado_pkg.tar.gz rtl/ vivado/integrate_dvbt_rx.tcl vivado/integrate_dvbt_tx.tcl vivado/dvbt_cdc.xdc vivado/dvbt_timing.xdc docs/vivado_integration.md docs/tezuka_hdl_map.md
	ls -lh vivado/libresdr_dvbt_vivado_pkg.tar.gz

clean:
	rm -f sw/pl_demod_live sim/dvbt_rx_daemon sw/dvbt_rx_daemon_arm sim/dvbt_tx_daemon sw/dvbt_tx_daemon_arm sim/dvbt_ssdpd sw/dvbt_ssdpd_arm

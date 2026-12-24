# Official LibreSDR DVB-T Native Desktop Webcam App (Rust, zero external crates, Linux + Windows x64)
CARGO ?= $(shell which cargo 2>/dev/null || echo $(HOME)/.cargo/bin/cargo)
OUT_DIR ?= ../../build/dvbt-cam

.PHONY: all linux windows windows-msvc macos-arm64 macos-x64 macos-universal assets clean

all: linux

assets: assets/webcam.html.gz assets/mpegts.js.gz assets/fx_worker.js.gz assets/hevc_rx_player.js.gz assets/hevc_dec_worker.js.gz assets/hevc_dec.wasm.gz

assets/webcam.html.gz: ../../web/webcam.html
	@mkdir -p assets
	gzip -9 -n -c ../../web/webcam.html > assets/webcam.html.gz

assets/mpegts.js.gz: ../../web/mpegts.js
	@mkdir -p assets
	gzip -9 -n -c ../../web/mpegts.js > assets/mpegts.js.gz

assets/fx_worker.js.gz: ../../web/fx_worker.js
	@mkdir -p assets
	gzip -9 -n -c ../../web/fx_worker.js > assets/fx_worker.js.gz

assets/hevc_rx_player.js.gz: ../../web/hevc_rx_player.js
	@mkdir -p assets
	gzip -9 -n -c ../../web/hevc_rx_player.js > assets/hevc_rx_player.js.gz

assets/hevc_dec_worker.js.gz: ../../web/hevc_dec_worker.js
	@mkdir -p assets
	gzip -9 -n -c ../../web/hevc_dec_worker.js > assets/hevc_dec_worker.js.gz

assets/hevc_dec.wasm.gz: ../../web/hevc_dec.wasm
	@mkdir -p assets
	gzip -9 -n -c ../../web/hevc_dec.wasm > assets/hevc_dec.wasm.gz

linux: assets
	@mkdir -p $(OUT_DIR)
	$(CARGO) build --release
	cp -f target/release/dvbt-cam-rs $(OUT_DIR)/dvbt-cam-linux-x64
	ls -lh $(OUT_DIR)/dvbt-cam-linux-x64

windows: assets
	@mkdir -p $(OUT_DIR)
	$(CARGO) build --release --target x86_64-pc-windows-gnu
	cp -f target/x86_64-pc-windows-gnu/release/dvbt-cam-rs.exe $(OUT_DIR)/dvbt-cam-win-x64.exe
	ls -lh $(OUT_DIR)/dvbt-cam-win-x64.exe

windows-msvc: assets
	@mkdir -p $(OUT_DIR)
	$(CARGO) build --release --target x86_64-pc-windows-msvc
	cp -f target/x86_64-pc-windows-msvc/release/dvbt-cam-rs.exe $(OUT_DIR)/dvbt-cam-win-x64.exe
	ls -lh $(OUT_DIR)/dvbt-cam-win-x64.exe

macos-arm64: assets
	@mkdir -p $(OUT_DIR)
	MACOSX_DEPLOYMENT_TARGET=12.3 $(CARGO) build --release --target aarch64-apple-darwin
	cp -f target/aarch64-apple-darwin/release/dvbt-cam-rs $(OUT_DIR)/dvbt-cam-macos-arm64
	ls -lh $(OUT_DIR)/dvbt-cam-macos-arm64

macos-x64: assets
	@mkdir -p $(OUT_DIR)
	MACOSX_DEPLOYMENT_TARGET=12.3 $(CARGO) build --release --target x86_64-apple-darwin
	cp -f target/x86_64-apple-darwin/release/dvbt-cam-rs $(OUT_DIR)/dvbt-cam-macos-x64
	ls -lh $(OUT_DIR)/dvbt-cam-macos-x64

macos-universal: macos-arm64 macos-x64
	lipo -create -output $(OUT_DIR)/dvbt-cam-macos-universal $(OUT_DIR)/dvbt-cam-macos-arm64 $(OUT_DIR)/dvbt-cam-macos-x64
	ls -lh $(OUT_DIR)/dvbt-cam-macos-universal

clean:
	rm -rf assets target $(OUT_DIR)/dvbt-cam-linux-x64 $(OUT_DIR)/dvbt-cam-win-x64.exe $(OUT_DIR)/dvbt-cam-macos-*

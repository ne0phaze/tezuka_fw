// ============================================================================
// LibreSDR H.265 / HEVC Main Profile WebAssembly Encoder Worker
// ============================================================================
// Encodes raw camera frames (I420 / NV12 / RGBA / BGRA) locally in the browser
// to closed-GOP Annex-B H.265/HEVC (VPS+SPS+PPS+IDR_N_LP / TRAIL_R) via a
// zero-dependency pure-Rust SIMD128 WebAssembly module (hevc_enc.wasm).
// Enables live H.265/HEVC TX in Chrome & Firefox even without WebCodecs HEVC.
// ============================================================================

let exportsObj = null;
let modPromise = null;
let cfg = null;
let emaEncodeMs = 0;

async function loadModule(wasmUrl) {
  if (exportsObj) return exportsObj;
  if (!modPromise) {
    modPromise = (async () => {
      const resp = await fetch(wasmUrl, { credentials: 'same-origin' });
      if (!resp.ok) throw new Error(`HTTP ${resp.status} loading ${wasmUrl}`);
      const buf = await resp.arrayBuffer();
      const { instance } = await WebAssembly.instantiate(buf, {});
      return instance.exports;
    })();
  }
  exportsObj = await modPromise;
  return exportsObj;
}

self.onmessage = async (ev) => {
  const msg = ev.data;
  if (!msg || !msg.type) return;

  if (msg.type === 'init') {
    try {
      const e = await loadModule(msg.wasmUrl || 'hevc_enc.wasm');
      const w = msg.width & ~1;
      const h = msg.height & ~1;
      const fps = Math.max(1, Math.min(60, Math.round(msg.fps || 30)));
      const bitrateBps = Math.max(48000, Math.round(msg.bitrateBps || 1000000));
      const gop = Math.max(1, Math.round(msg.gop || fps));
      const speed = (typeof msg.speed === 'number') ? msg.speed : 6;

      const rc = e.enc_create(w, h, fps, bitrateBps, gop, speed);
      if (rc !== 0) {
        self.postMessage({ type: 'error', message: `WASM H.265 init failed (rc=${rc}) for ${w}x${h}` });
        return;
      }
      cfg = {
        w,
        h,
        fps,
        bitrateBps,
        desiredFrameBytes: Math.max(512, Math.round(bitrateBps / 8 / fps)),
        speed,
        budgetMs: 1000 / fps,
      };
      emaEncodeMs = 0;
      self.postMessage({ type: 'ready', ok: true, width: w, height: h, speed });
    } catch (err) {
      self.postMessage({ type: 'error', message: 'WASM H.265 load error: ' + (err && err.message ? err.message : String(err)) });
    }
    return;
  }

  if (msg.type === 'setBitrate') {
    if (exportsObj && cfg) {
      cfg.bitrateBps = Math.max(48000, Math.round(msg.bitrateBps || cfg.bitrateBps));
      cfg.desiredFrameBytes = Math.max(512, Math.round(cfg.bitrateBps / 8 / cfg.fps));
      exportsObj.enc_set_vbv(cfg.bitrateBps);
    }
    return;
  }

  if (msg.type === 'encode') {
    const inBuf = msg.buffer;
    if (!exportsObj || !cfg) {
      if (inBuf) self.postMessage({ type: 'drop', tsUs: msg.tsUs || 0, recycleBuf: inBuf }, [inBuf]);
      else self.postMessage({ type: 'drop', tsUs: msg.tsUs || 0 });
      return;
    }
    const t0 = performance.now();
    try {
      const e = exportsObj;
      const src = new Uint8Array(inBuf);
      const stPtr = e.enc_get_staging_ptr();
      const stLen = e.enc_get_staging_len();
      if (!stPtr || src.byteLength > stLen) {
        self.postMessage({ type: 'drop', tsUs: msg.tsUs || 0, recycleBuf: inBuf }, [inBuf]);
        return;
      }
      new Uint8Array(e.memory.buffer, stPtr, src.byteLength).set(src);

      if (msg.format === 'I420') {
        const p = msg.planes;
        e.enc_copy_i420_from_staging(p[0].offset, p[0].stride, p[1].offset, p[1].stride, p[2].offset, p[2].stride);
      } else if (msg.format === 'NV12') {
        const p = msg.planes;
        e.enc_nv12_from_staging(p[0].offset, p[0].stride, p[1].offset, p[1].stride);
      } else {
        e.enc_rgba_from_staging(msg.format === 'BGRA' ? 1 : 0);
      }

      const outLen = e.enc_encode_frame(msg.forceKey ? 1 : 0, cfg.desiredFrameBytes, cfg.speed);
      const dtMs = performance.now() - t0;
      emaEncodeMs = emaEncodeMs ? (emaEncodeMs * 0.85 + dtMs * 0.15) : dtMs;

      // Auto-step encode speed upward if CPU approaches frame budget
      if (emaEncodeMs > cfg.budgetMs * 0.80 && cfg.speed < 10) {
        cfg.speed = Math.min(10, cfg.speed + 1);
      }

      if (outLen <= 0) {
        self.postMessage({ type: 'drop', tsUs: msg.tsUs || 0, rc: outLen, recycleBuf: inBuf }, [inBuf]);
        return;
      }

      const outPtr = e.enc_get_out_ptr();
      const isKey = e.enc_get_is_key() !== 0;
      const outCopy = new Uint8Array(outLen);
      outCopy.set(new Uint8Array(e.memory.buffer, outPtr, outLen));
      self.postMessage(
        { type: 'chunk', data: outCopy, isKey, tsUs: msg.tsUs || 0, encodeMs: dtMs, speed: cfg.speed, recycleBuf: inBuf },
        [outCopy.buffer, inBuf]
      );
    } catch (err) {
      if (inBuf) self.postMessage({ type: 'error', message: 'WASM H.265 encode error: ' + (err && err.message ? err.message : String(err)), recycleBuf: inBuf }, [inBuf]);
      else self.postMessage({ type: 'error', message: 'WASM H.265 encode error: ' + (err && err.message ? err.message : String(err)) });
    }
    return;
  }

  if (msg.type === 'close') {
    if (exportsObj) {
      try { exportsObj.enc_destroy(); } catch (err) {}
    }
    cfg = null;
  }
};

/*
 * HevcWasmRxPlayer: Universal browser live H.265/HEVC MPEG-TS player.
 * Fetches /stream.ts, demuxes + decodes HEVC in a dedicated Web Worker
 * (web/hevc_dec_worker.js + web/hevc_dec.wasm), renders YUV420p on <canvas>
 * via a zero-CPU WebGL BT.709 shader (with 2D fallback), and plays audio
 * (MP2 / ADTS AAC) via WebAudio API.
 */
(function (global) {
  'use strict';

  function YuvCanvasRenderer(canvas) {
    this.canvas = canvas;
    this.gl = null;
    this.ctx2d = null;
    this.imgData = null;
    this.texY = null;
    this.texU = null;
    this.texV = null;
    this.w = 0;
    this.h = 0;
    this._initGl();
  }

  YuvCanvasRenderer.prototype._initGl = function () {
    const gl = this.canvas.getContext('webgl2', { alpha: false, antialias: false, preserveDrawingBuffer: false, powerPreference: 'low-power' })
            || this.canvas.getContext('webgl', { alpha: false, antialias: false, preserveDrawingBuffer: false, powerPreference: 'low-power' });
    if (!gl) {
      this.ctx2d = this.canvas.getContext('2d', { alpha: false });
      return;
    }
    const isGl2 = (typeof WebGL2RenderingContext !== 'undefined' && gl instanceof WebGL2RenderingContext);
    this.isGl2 = isGl2;
    const vsSrc =
      'attribute vec2 a_pos; attribute vec2 a_uv; varying vec2 v_uv;' +
      'void main(){ gl_Position=vec4(a_pos,0.0,1.0); v_uv=a_uv; }';
    const fsSrc =
      'precision mediump float; varying vec2 v_uv;' +
      'uniform sampler2D u_y; uniform sampler2D u_u; uniform sampler2D u_v;' +
      'void main(){' +
      '  float y = (texture2D(u_y, v_uv).r - 0.0627451) * 1.16438356;' +
      '  float u = texture2D(u_u, v_uv).r - 0.50196078;' +
      '  float v = texture2D(u_v, v_uv).r - 0.50196078;' +
      '  float r = y + 1.792741 * v;' +
      '  float g = y - 0.213249 * u - 0.532909 * v;' +
      '  float b = y + 2.112402 * u;' +
      '  gl_FragColor = vec4(clamp(vec3(r,g,b), 0.0, 1.0), 1.0);' +
      '}';

    function compile(type, src) {
      const sh = gl.createShader(type);
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) return null;
      return sh;
    }
    const vs = compile(gl.VERTEX_SHADER, vsSrc);
    const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
    if (!vs || !fs) { this.ctx2d = this.canvas.getContext('2d', { alpha: false }); return; }
    const prog = gl.createProgram();
    gl.attachShader(prog, vs);
    gl.attachShader(prog, fs);
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      this.ctx2d = this.canvas.getContext('2d', { alpha: false });
      return;
    }
    gl.useProgram(prog);

    const quad = new Float32Array([
      -1, -1, 0, 1,
       1, -1, 1, 1,
      -1,  1, 0, 0,
       1,  1, 1, 0,
    ]);
    const vb = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vb);
    gl.bufferData(gl.ARRAY_BUFFER, quad, gl.STATIC_DRAW);
    const aPos = gl.getAttribLocation(prog, 'a_pos');
    const aUv = gl.getAttribLocation(prog, 'a_uv');
    gl.enableVertexAttribArray(aPos);
    gl.vertexAttribPointer(aPos, 2, gl.FLOAT, false, 16, 0);
    gl.enableVertexAttribArray(aUv);
    gl.vertexAttribPointer(aUv, 2, gl.FLOAT, false, 16, 8);

    const makeTex = (unit, uniformName) => {
      const t = gl.createTexture();
      gl.activeTexture(gl.TEXTURE0 + unit);
      gl.bindTexture(gl.TEXTURE_2D, t);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.uniform1i(gl.getUniformLocation(prog, uniformName), unit);
      return t;
    };
    this.texY = makeTex(0, 'u_y');
    this.texU = makeTex(1, 'u_u');
    this.texV = makeTex(2, 'u_v');
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    this.gl = gl;
  };

  YuvCanvasRenderer.prototype.draw = function (w, h, yuvBytes) {
    const cw = w >> 1, ch = h >> 1;
    const ySize = w * h, uvSize = cw * ch;
    const yPlane = yuvBytes.subarray(0, ySize);
    const uPlane = yuvBytes.subarray(ySize, ySize + uvSize);
    const vPlane = yuvBytes.subarray(ySize + uvSize, ySize + 2 * uvSize);

    if (this.gl) {
      const gl = this.gl;
      const resized = (this.w !== w || this.h !== h);
      if (resized) {
        this.canvas.width = w;
        this.canvas.height = h;
        gl.viewport(0, 0, w, h);
        this.w = w;
        this.h = h;
      }
      const intFmt = this.isGl2 ? gl.R8 : gl.LUMINANCE;
      const fmt = this.isGl2 ? gl.RED : gl.LUMINANCE;
      const upload = (unit, tex, pw, ph, data) => {
        gl.activeTexture(gl.TEXTURE0 + unit);
        gl.bindTexture(gl.TEXTURE_2D, tex);
        if (resized) gl.texImage2D(gl.TEXTURE_2D, 0, intFmt, pw, ph, 0, fmt, gl.UNSIGNED_BYTE, data);
        else gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, pw, ph, fmt, gl.UNSIGNED_BYTE, data);
      };
      upload(0, this.texY, w, h, yPlane);
      upload(1, this.texU, cw, ch, uPlane);
      upload(2, this.texV, cw, ch, vPlane);
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      return;
    }

    if (this.ctx2d) {
      if (this.w !== w || this.h !== h) {
        this.canvas.width = w;
        this.canvas.height = h;
        this.imgData = this.ctx2d.createImageData(w, h);
        this.w = w; this.h = h;
      }
      const d = this.imgData.data;
      for (let y = 0; y < h; y++) {
        const yOff = y * w, uvOff = (y >> 1) * cw;
        let p = yOff * 4;
        for (let x = 0; x < w; x++) {
          const c = yPlane[yOff + x] - 16;
          const u = uPlane[uvOff + (x >> 1)] - 128;
          const v = vPlane[uvOff + (x >> 1)] - 128;
          const c298 = 298 * c;
          let r = (c298 + 459 * v + 128) >> 8;
          let g = (c298 - 55 * u - 136 * v + 128) >> 8;
          let b = (c298 + 541 * u + 128) >> 8;
          d[p++] = r < 0 ? 0 : (r > 255 ? 255 : r);
          d[p++] = g < 0 ? 0 : (g > 255 ? 255 : g);
          d[p++] = b < 0 ? 0 : (b > 255 ? 255 : b);
          d[p++] = 255;
        }
      }
      this.ctx2d.putImageData(this.imgData, 0, 0);
    }
  };

  function HevcWasmRxPlayer(opts) {
    this.canvas = opts.canvas;
    this.url = opts.url;
    this.headers = opts.headers || {};
    this.credentials = opts.credentials || 'same-origin';
    this.wasmUrl = opts.wasmUrl || 'hevc_dec.wasm';
    this.workerUrl = opts.workerUrl || 'hevc_dec_worker.js';
    this.muted = opts.muted !== undefined ? Boolean(opts.muted) : true;
    this.volume = opts.volume !== undefined ? opts.volume : 1.0;
    this.onInfo = opts.onInfo || null;
    this.onStats = opts.onStats || null;
    this.onError = opts.onError || null;

    this.renderer = new YuvCanvasRenderer(this.canvas);
    this.worker = null;
    this.abort = null;
    this.destroyed = false;
    this.startedInfo = false;
    this.audioCtx = null;
    this.gainNode = null;
    this.nextAudioT = 0;
    this.bytesIn = 0;
    this.lastStatT = 0;
    this.lastStatBytes = 0;
    this.frames = 0;
    this.width = 0;
    this.height = 0;
    this._wantOpticalRoi = false;
    this.lastOpticalRoi = null;
  }

  HevcWasmRxPlayer.prototype.requestOpticalRoi = function () {
    this._wantOpticalRoi = true;
    return this.lastOpticalRoi;
  };

  HevcWasmRxPlayer.prototype._extractOpticalRoi = function (w, h, yuv) {
    const sx = Math.floor(w * 0.20);
    const sy = Math.floor(h * 0.02);
    const sw = Math.max(1, w - sx);
    const sh = Math.max(36, Math.min(h - sy, Math.floor(h * 0.36)));
    const dw = Math.min(480, sw);
    const dh = Math.min(160, sh);
    const out = new Uint8ClampedArray(dw * dh * 4);
    const cw = w >> 1, ch = h >> 1;
    const ySize = w * h, uvSize = cw * ch;
    const uBase = ySize, vBase = ySize + uvSize;
    for (let dy = 0; dy < dh; dy++) {
      const yy = sy + Math.floor((dy * sh) / dh);
      const yRow = yy * w;
      const uvRow = (yy >> 1) * cw;
      const dRow = dy * dw * 4;
      for (let dx = 0; dx < dw; dx++) {
        const xx = sx + Math.floor((dx * sw) / dw);
        const y = (yuv[yRow + xx] - 16) * 1.16438356;
        const u = yuv[uBase + uvRow + (xx >> 1)] - 128;
        const v = yuv[vBase + uvRow + (xx >> 1)] - 128;
        const r = Math.round(y + 1.792741 * v);
        const g = Math.round(y - 0.213249 * u - 0.532909 * v);
        const b = Math.round(y + 2.112402 * u);
        const p = dRow + (dx << 2);
        out[p]     = r < 0 ? 0 : (r > 255 ? 255 : r);
        out[p + 1] = g < 0 ? 0 : (g > 255 ? 255 : g);
        out[p + 2] = b < 0 ? 0 : (b > 255 ? 255 : b);
        out[p + 3] = 255;
      }
    }
    this.lastOpticalRoi = { w: dw, h: dh, data: out, ts: performance.now(), wallMs: Date.now() };
  };

  HevcWasmRxPlayer.prototype._ensureAudio = function () {
    if (this.muted || this.destroyed) return false;
    const AC = global.AudioContext || global.webkitAudioContext;
    if (!AC) return false;
    if (!this.audioCtx) {
      try {
        this.audioCtx = new AC();
        this.gainNode = this.audioCtx.createGain();
        this.gainNode.gain.value = this.muted ? 0 : this.volume;
        this.gainNode.connect(this.audioCtx.destination);
      } catch { return false; }
    }
    if (this.audioCtx.state === 'suspended') {
      this.audioCtx.resume().catch(() => {});
    }
    return this.audioCtx.state === 'running';
  };

  HevcWasmRxPlayer.prototype.setMuted = function (m) {
    this.muted = Boolean(m);
    if (this.gainNode && this.audioCtx) {
      this.gainNode.gain.setValueAtTime(this.muted ? 0 : this.volume, this.audioCtx.currentTime);
    }
    if (!this.muted) this._ensureAudio();
  };

  HevcWasmRxPlayer.prototype.setVolume = function (v) {
    this.volume = Math.max(0, Math.min(1, Number(v) || 0));
    if (this.gainNode && this.audioCtx) {
      this.gainNode.gain.setValueAtTime(this.muted ? 0 : this.volume, this.audioCtx.currentTime);
    }
  };

  HevcWasmRxPlayer.prototype._playAudioChunk = function (buf) {
    if (!this._ensureAudio() || !this.audioCtx) return;
    const ctx = this.audioCtx;
    const self = this;
    ctx.decodeAudioData(buf).then((abuf) => {
      if (self.destroyed || !self.audioCtx || self.muted) return;
      const now = ctx.currentTime;
      if (self.nextAudioT < now + 0.02 || self.nextAudioT > now + 0.45) {
        self.nextAudioT = now + 0.06;
      }
      const src = ctx.createBufferSource();
      src.buffer = abuf;
      src.connect(self.gainNode);
      src.start(self.nextAudioT);
      self.nextAudioT += abuf.duration;
    }).catch(() => {});
  };

  HevcWasmRxPlayer.prototype.start = function () {
    const self = this;
    if (this.destroyed) return;
    const ac = new AbortController();
    this.abort = ac;

    const w = new Worker(this.workerUrl);
    this.worker = w;
    w.onerror = (ev) => {
      if (!self.destroyed && self.onError) self.onError(ev.message || 'HEVC WASM worker error');
    };
    w.onmessage = (ev) => {
      if (self.destroyed) return;
      const m = ev.data;
      if (!m) return;
      if (m.type === 'ready') {
        self._startFetch(ac);
      } else if (m.type === 'frame') {
        const yuv = new Uint8Array(m.yuv);
        if (self._wantOpticalRoi) {
          self._wantOpticalRoi = false;
          self._extractOpticalRoi(m.w, m.h, yuv);
        }
        self.renderer.draw(m.w, m.h, yuv);
        w.postMessage({ type: 'recycle', buf: m.yuv }, [m.yuv]);
        self.frames = m.frames;
        if (!self.startedInfo || self.width !== m.w || self.height !== m.h) {
          self.startedInfo = true;
          self.width = m.w;
          self.height = m.h;
          if (self.onInfo) self.onInfo({ width: m.w, height: m.h, fps: m.fps, decMs: m.decMs, wasm: true });
        }
        const now = performance.now();
        if (self.onStats && now - self.lastStatT >= 1000) {
          const dt = Math.max(0.1, (now - (self.lastStatT || now - 1000)) / 1000);
          const kbps = ((self.bytesIn - self.lastStatBytes) / 1024) / dt;
          self.lastStatT = now;
          self.lastStatBytes = self.bytesIn;
          self.onStats({ speed: kbps, fps: m.fps, decMs: m.decMs, frames: m.frames, width: m.w, height: m.h });
        }
      } else if (m.type === 'audio') {
        if (!self.muted && m.data) self._playAudioChunk(m.data);
      } else if (m.type === 'error') {
        if (self.onError) self.onError(m.message || 'HEVC WASM decode error');
      }
    };
    w.postMessage({ type: 'init', wasmUrl: this.wasmUrl });
  };

  HevcWasmRxPlayer.prototype._startFetch = async function (ac) {
    try {
      const resp = await fetch(this.url, {
        signal: ac.signal,
        credentials: this.credentials,
        headers: this.headers,
      });
      if (!resp.ok || !resp.body) throw new Error('HTTP ' + resp.status);
      const rdr = resp.body.getReader();
      while (!this.destroyed && !ac.signal.aborted) {
        const { value, done } = await rdr.read();
        if (done) break;
        if (value && value.length && this.worker) {
          this.bytesIn += value.length;
          const copy = value.slice();
          this.worker.postMessage({ type: 'feed', buf: copy.buffer }, [copy.buffer]);
        }
      }
      if (!this.destroyed && !ac.signal.aborted && this.onError) {
        this.onError('Stream ended');
      }
    } catch (e) {
      if (!this.destroyed && !ac.signal.aborted && this.onError) {
        this.onError(String(e && e.message ? e.message : e));
      }
    }
  };

  HevcWasmRxPlayer.prototype.destroy = function () {
    this.destroyed = true;
    if (this.abort) { try { this.abort.abort(); } catch {} this.abort = null; }
    if (this.worker) {
      try { this.worker.postMessage({ type: 'close' }); } catch {}
      try { this.worker.terminate(); } catch {}
      this.worker = null;
    }
    if (this.audioCtx) {
      try { this.audioCtx.close(); } catch {}
      this.audioCtx = null;
      this.gainNode = null;
    }
  };

  global.HevcWasmRxPlayer = HevcWasmRxPlayer;
})(typeof window !== 'undefined' ? window : self);

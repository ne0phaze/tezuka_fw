/*
 * Web Worker: MPEG-TS demuxer + libde265 WebAssembly H.265/HEVC decoder.
 * Decodes live H.265/HEVC MPEG-TS streams (/stream.ts) in any browser
 * lacking native HEVC MSE playback (Linux Chrome, Linux Firefox, etc.).
 */
'use strict';

let wasmInst = null;
let wasmExp = null;
let decCtx = 0;
let inPtr = 0;
let inCap = 0;

/* MPEG-TS / PES demuxer state (pre-allocated flat arenas -> ZERO per-TS-packet allocations!) */
let tsWorkBuf = new Uint8Array(65536);
let tsCarryLen = 0;
let pmtPid = -1;
let videoPid = -1;
let audioPid = -1;
let audioCodec = '';
let vPesBuf = new Uint8Array(262144);
let vPesLen = 0;
let vPesPtsMs = 0;
let aPesBuf = new Uint8Array(16384);
let aPesLen = 0;
let aPesPtsMs = 0;
let aBatchBuf = new Uint8Array(8192);
let aBatchLen = 0;
let aBatchPtsMs = 0;
let aBatchLastPost = 0;

function ensureCap(buf, need) {
  if (buf.length >= need) return buf;
  let next = buf.length;
  while (next < need) next <<= 1;
  const grown = new Uint8Array(next);
  grown.set(buf);
  return grown;
}

/* Frame accounting & zero-GC buffer recycling */
let framesOut = 0;
let inFlight = 0;
let recycledBufs = [];
let lastFpsT = 0;
let fpsFrames = 0;
let curFps = 0;
let gotKeyOrSps = false;
let lastSpsKey = '';
let pesWithoutFrame = 0;

const CRC32_MPEG = (() => {
  const t = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i << 24;
    for (let j = 0; j < 8; j++) c = (c & 0x80000000) ? (((c << 1) ^ 0x04C11DB7) >>> 0) : ((c << 1) >>> 0);
    t[i] = c >>> 0;
  }
  return t;
})();

function checkMpegCrc(buf, start, end) {
  if (end - start < 4 || end > buf.length) return false;
  let c = 0xFFFFFFFF;
  for (let i = start; i < end; i++) c = ((c << 8) ^ CRC32_MPEG[((c >>> 24) ^ buf[i]) & 0xFF]) >>> 0;
  return (c >>> 0) === 0;
}

function parsePtsMs(buf, off) {
  if (off + 5 > buf.length) return 0;
  const b0 = buf[off], b1 = buf[off + 1], b2 = buf[off + 2], b3 = buf[off + 3], b4 = buf[off + 4];
  const pts = ((b0 & 0x0e) * 536870912) +
              (b1 * 4194304) +
              ((b2 & 0xfe) * 16384) +
              (b3 * 128) +
              ((b4 & 0xfe) >> 1);
  return Math.round(pts / 90);
}

function concatChunks(chunks, totalLen) {
  if (chunks.length === 1 && chunks[0].length === totalLen) return chunks[0];
  const out = new Uint8Array(totalLen);
  let pos = 0;
  for (let i = 0; i < chunks.length; i++) {
    out.set(chunks[i], pos);
    pos += chunks[i].length;
  }
  return out;
}

function parsePat(payload, pusi) {
  if (!pusi) return;
  let off = 0;
  if (payload.length < 1) return;
  off = 1 + payload[0];
  if (off + 8 > payload.length || payload[off] !== 0x00) return;
  if ((payload[off + 1] & 0x80) === 0) return;
  const secLen = ((payload[off + 1] & 0x0f) << 8) | payload[off + 2];
  const secEnd = off + 3 + secLen;
  if (secLen < 9 || secEnd > payload.length) return;
  if (!checkMpegCrc(payload, off, secEnd)) return;
  const end = secEnd - 4;
  for (let p = off + 8; p + 4 <= end; p += 4) {
    const progNum = (payload[p] << 8) | payload[p + 1];
    const pid = ((payload[p + 2] & 0x1f) << 8) | payload[p + 3];
    if (progNum !== 0 && pid >= 0x0020 && pid < 0x1fff) {
      pmtPid = pid;
      return;
    }
  }
}

function parsePmt(payload, pusi) {
  if (!pusi) return;
  let off = 0;
  if (payload.length < 1) return;
  off = 1 + payload[0];
  if (off + 12 > payload.length || payload[off] !== 0x02) return;
  if ((payload[off + 1] & 0x80) === 0) return;
  const secLen = ((payload[off + 1] & 0x0f) << 8) | payload[off + 2];
  const secEnd = off + 3 + secLen;
  if (secLen < 13 || secEnd > payload.length) return;
  if (!checkMpegCrc(payload, off, secEnd)) return;
  const progInfoLen = ((payload[off + 10] & 0x0f) << 8) | payload[off + 11];
  const end = secEnd - 4;
  let p = off + 12 + progInfoLen;
  let foundV = -1, foundA = -1, foundACodec = '';
  while (p + 5 <= end) {
    const st = payload[p];
    const esPid = ((payload[p + 1] & 0x1f) << 8) | payload[p + 2];
    const esInfoLen = ((payload[p + 3] & 0x0f) << 8) | payload[p + 4];
    if (st === 0x24 && foundV < 0 && esPid >= 0x0020 && esPid < 0x1fff) {
      foundV = esPid;
    } else if ((st === 0x03 || st === 0x04) && foundA < 0 && esPid >= 0x0020 && esPid < 0x1fff) {
      foundA = esPid;
      foundACodec = 'mp2';
    } else if (st === 0x0f && foundA < 0 && esPid >= 0x0020 && esPid < 0x1fff) {
      foundA = esPid;
      foundACodec = 'aac';
    }
    p += 5 + esInfoLen;
  }
  if (foundV >= 0) videoPid = foundV;
  if (foundA >= 0) { audioPid = foundA; audioCodec = foundACodec; }
}

function flushAudioPes() {
  const len = aPesLen;
  aPesLen = 0;
  if (len < 10) return;
  const pes = aPesBuf;
  if (pes[0] !== 0 || pes[1] !== 0 || pes[2] !== 1) return;
  const hdrLen = 9 + (pes[8] || 0);
  if (hdrLen >= len) return;
  let ptsMs = aPesPtsMs;
  if ((pes[7] & 0x80) && len >= 14) ptsMs = parsePtsMs(pes, 9);
  const esLen = len - hdrLen;
  if (esLen <= 0) return;
  if (aBatchLen === 0) aBatchPtsMs = ptsMs;
  if (aBatchLen + esLen > aBatchBuf.length) aBatchBuf = ensureCap(aBatchBuf, aBatchLen + esLen);
  aBatchBuf.set(pes.subarray(hdrLen, len), aBatchLen);
  aBatchLen += esLen;
  const now = performance.now();
  /* Batch ~96 ms or >= 2.5 KB of elementary audio for clean WebAudio decodeAudioData */
  if (aBatchLen >= 2560 || (aBatchLastPost > 0 && now - aBatchLastPost >= 95)) {
    const batch = aBatchBuf.slice(0, aBatchLen);
    aBatchLen = 0;
    aBatchLastPost = now;
    self.postMessage({ type: 'audio', codec: audioCodec, ptsMs: aBatchPtsMs, data: batch.buffer }, [batch.buffer]);
  } else if (aBatchLastPost === 0) {
    aBatchLastPost = now;
  }
}

function flushVideoPes() {
  const len = vPesLen;
  vPesLen = 0;
  if (!wasmExp || !decCtx || len < 10) return;
  const pes = vPesBuf;
  if (pes[0] !== 0 || pes[1] !== 0 || pes[2] !== 1) return;
  const hdrLen = 9 + (pes[8] || 0);
  if (hdrLen >= len) return;
  let ptsMs = vPesPtsMs;
  if ((pes[7] & 0x80) && len >= 14) ptsMs = parsePtsMs(pes, 9);
  const es = pes.subarray(hdrLen, len);
  if (!es.length) return;

  /* Inspect HEVC NAL units: require VPS/SPS on initial join, and cleanly reset libde265 on SPS resolution/profile change */
  let hasVpsOrSps = false;
  let spsKey = '';
  for (let i = 0; i + 4 < es.length; i++) {
    if (es[i] === 0 && es[i + 1] === 0 && es[i + 2] === 1) {
      const nt = (es[i + 3] >> 1) & 0x3f;
      if (nt === 32) {
        hasVpsOrSps = true;
      } else if (nt === 33) {
        hasVpsOrSps = true;
        let e = i + 3;
        const lim = Math.min(es.length, i + 96);
        while (e + 3 < lim && !(es[e] === 0 && es[e + 1] === 0 && (es[e + 2] === 1 || (es[e + 2] === 0 && es[e + 3] === 1)))) e++;
        let k = '';
        for (let b = i + 3; b < e; b++) k += (es[b] < 16 ? '0' : '') + es[b].toString(16);
        spsKey = k;
      }
      i += 2;
    }
  }
  if (!gotKeyOrSps) {
    if (!hasVpsOrSps) return;
    gotKeyOrSps = true;
    if (spsKey) lastSpsKey = spsKey;
  } else if (spsKey && lastSpsKey && spsKey !== lastSpsKey) {
    /* Resolution / parameter-set change (e.g. 250k -> 333k or 1.7M -> 2.0M): reset DPB cleanly */
    wasmExp.dec_reset(decCtx);
    lastSpsKey = spsKey;
    pesWithoutFrame = 0;
  } else if (spsKey && !lastSpsKey) {
    lastSpsKey = spsKey;
  }

  const t0 = performance.now();
  let decodedThisPes = 0;
  /* Feed in chunks <= inCap */
  for (let off = 0; off < es.length; off += inCap) {
    const n = Math.min(inCap, es.length - off);
    new Uint8Array(wasmExp.memory.buffer, inPtr, n).set(es.subarray(off, off + n));
    wasmExp.dec_push_data(decCtx, n, ptsMs >>> 0, 0);

    let stepGuard = 0;
    while (stepGuard++ < 16 && wasmExp.dec_step(decCtx) === 1) {
      const w = wasmExp.dec_get_width(decCtx);
      const h = wasmExp.dec_get_height(decCtx);
      if (w <= 0 || h <= 0) continue;

      decodedThisPes++;
      framesOut++;
      fpsFrames++;
      const now = performance.now();
      if (!lastFpsT) lastFpsT = now;
      if (now - lastFpsT >= 1000) {
        curFps = Math.round((fpsFrames * 1000) / (now - lastFpsT));
        fpsFrames = 0;
        lastFpsT = now;
      }

      /* Always decode to keep DPB references intact, but drop display copy only if main thread is truly backed up */
      if (inFlight >= 4) continue;

      const cw = w >> 1;
      const ch = h >> 1;
      const ySize = w * h;
      const uvSize = cw * ch;
      const totalBytes = ySize + 2 * uvSize;

      let outArr = null;
      while (recycledBufs.length) {
        const cand = recycledBufs.pop();
        if (cand && cand.byteLength === totalBytes) { outArr = new Uint8Array(cand); break; }
      }
      if (!outArr) outArr = new Uint8Array(totalBytes);

      const mem = new Uint8Array(wasmExp.memory.buffer);
      const yp = wasmExp.dec_get_y_ptr(decCtx);
      const up = wasmExp.dec_get_u_ptr(decCtx);
      const vp = wasmExp.dec_get_v_ptr(decCtx);
      const ys = wasmExp.dec_get_y_stride(decCtx);
      const uvs = wasmExp.dec_get_uv_stride(decCtx);

      if (ys === w) {
        outArr.set(mem.subarray(yp, yp + ySize), 0);
      } else {
        for (let r = 0; r < h; r++) outArr.set(mem.subarray(yp + r * ys, yp + r * ys + w), r * w);
      }
      if (uvs === cw) {
        outArr.set(mem.subarray(up, up + uvSize), ySize);
        outArr.set(mem.subarray(vp, vp + uvSize), ySize + uvSize);
      } else {
        for (let r = 0; r < ch; r++) {
          outArr.set(mem.subarray(up + r * uvs, up + r * uvs + cw), ySize + r * cw);
          outArr.set(mem.subarray(vp + r * uvs, vp + r * uvs + cw), ySize + uvSize + r * cw);
        }
      }

      const decMs = performance.now() - t0;
      const fPts = wasmExp.dec_get_pts_lo(decCtx);
      inFlight++;
      self.postMessage(
        { type: 'frame', w, h, yuv: outArr.buffer, ptsMs: fPts, decMs, fps: curFps, frames: framesOut },
        [outArr.buffer]
      );
    }
  }
  if (decodedThisPes > 0) {
    pesWithoutFrame = 0;
  } else if (++pesWithoutFrame >= 20) {
    /* Self-heal if RF corruption wedged libde265: reset decoder and resync cleanly on next VPS/SPS */
    wasmExp.dec_reset(decCtx);
    gotKeyOrSps = false;
    lastSpsKey = '';
    pesWithoutFrame = 0;
  }
}

function feedTsBytes(chunk) {
  let buf, len;
  if (tsCarryLen > 0) {
    const need = tsCarryLen + chunk.length;
    if (need > tsWorkBuf.length) tsWorkBuf = ensureCap(tsWorkBuf, need);
    tsWorkBuf.set(chunk, tsCarryLen);
    buf = tsWorkBuf;
    len = need;
    tsCarryLen = 0;
  } else {
    buf = chunk;
    len = chunk.length;
  }

  let i = 0;
  while (i + 188 <= len) {
    if (buf[i] !== 0x47) {
      i++;
      continue;
    }
    if (i + 376 <= len && buf[i + 188] !== 0x47) {
      i++;
      continue;
    }
    const tei = buf[i + 1] & 0x80;
    const pusi = (buf[i + 1] & 0x40) !== 0;
    const pid = ((buf[i + 1] & 0x1f) << 8) | buf[i + 2];
    const afc = (buf[i + 3] >> 4) & 0x03;

    if (!tei && (afc & 1)) {
      let off = i + 4;
      if (afc & 2) {
        const afLen = buf[off];
        off += 1 + afLen;
      }
      if (off < i + 188) {
        const plen = (i + 188) - off;
        if (pid === 0) {
          parsePat(buf.subarray(off, i + 188), pusi);
        } else if (pid === pmtPid) {
          parsePmt(buf.subarray(off, i + 188), pusi);
        } else if (pid === videoPid) {
          if (pusi && vPesLen > 0) flushVideoPes();
          if (pusi || vPesLen > 0) {
            if (vPesLen + plen > 1572864) {
              vPesLen = 0;
            } else {
              if (vPesLen + plen > vPesBuf.length) vPesBuf = ensureCap(vPesBuf, vPesLen + plen);
              vPesBuf.set(buf.subarray(off, i + 188), vPesLen);
              vPesLen += plen;
            }
          }
        } else if (pid === audioPid) {
          if (pusi && aPesLen > 0) flushAudioPes();
          if (pusi || aPesLen > 0) {
            if (aPesLen + plen > 65536) {
              aPesLen = 0;
            } else {
              if (aPesLen + plen > aPesBuf.length) aPesBuf = ensureCap(aPesBuf, aPesLen + plen);
              aPesBuf.set(buf.subarray(off, i + 188), aPesLen);
              aPesLen += plen;
            }
          }
        }
      }
    }
    i += 188;
  }

  if (i < len) {
    const rem = len - i;
    if (rem > tsWorkBuf.length) tsWorkBuf = ensureCap(tsWorkBuf, rem);
    tsWorkBuf.set(buf.subarray(i, len), 0);
    tsCarryLen = rem;
  }
}

function resetState() {
  tsCarryLen = 0;
  pmtPid = -1;
  videoPid = -1;
  audioPid = -1;
  audioCodec = '';
  vPesLen = 0;
  aPesLen = 0;
  aBatchLen = 0;
  gotKeyOrSps = false;
  lastSpsKey = '';
  pesWithoutFrame = 0;
  framesOut = 0;
  if (wasmExp && decCtx) wasmExp.dec_reset(decCtx);
}

async function initWasm(wasmUrl) {
  const resp = await fetch(wasmUrl);
  if (!resp.ok) throw new Error('HTTP ' + resp.status + ' loading ' + wasmUrl);
  const bytes = await resp.arrayBuffer();
  const imports = {
    wasi_snapshot_preview1: {
      fd_close: () => 0,
      fd_fdstat_get: () => 8,
      fd_prestat_get: () => 8,
      fd_prestat_dir_name: () => 8,
      fd_seek: () => 0,
      fd_write: (fd, iovs, iovs_len, nwritten) => {
        if (wasmExp && wasmExp.memory) {
          const dv = new DataView(wasmExp.memory.buffer);
          let tot = 0;
          for (let k = 0; k < iovs_len; k++) tot += dv.getUint32(iovs + k * 8 + 4, true);
          dv.setUint32(nwritten, tot, true);
        }
        return 0;
      },
      proc_exit: (c) => { throw new Error('hevc_dec_wasm proc_exit ' + c); },
    },
  };
  const { instance } = await WebAssembly.instantiate(bytes, imports);
  wasmInst = instance;
  wasmExp = instance.exports;
  if (typeof wasmExp._initialize === 'function') wasmExp._initialize();
  decCtx = wasmExp.dec_create();
  if (!decCtx) throw new Error('dec_create failed');
  inPtr = wasmExp.dec_get_in_ptr(decCtx);
  inCap = wasmExp.dec_get_in_cap(decCtx);
  self.postMessage({ type: 'ready' });
}

self.onmessage = (ev) => {
  const m = ev.data;
  if (!m) return;
  if (m.type === 'init') {
    initWasm(m.wasmUrl).catch((e) => {
      self.postMessage({ type: 'error', message: String(e && e.message ? e.message : e) });
    });
  } else if (m.type === 'feed') {
    if (m.buf) feedTsBytes(new Uint8Array(m.buf));
  } else if (m.type === 'recycle') {
    if (inFlight > 0) inFlight--;
    if (m.buf && recycledBufs.length < 4) recycledBufs.push(m.buf);
  } else if (m.type === 'reset') {
    resetState();
  } else if (m.type === 'close') {
    if (wasmExp && decCtx) {
      try { wasmExp.dec_destroy(decCtx); } catch {}
      decCtx = 0;
    }
    self.close();
  }
};

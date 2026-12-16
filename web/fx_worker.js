// Dedicated Background Web Worker for Tezuka DVB-T Studio FX AI Matting.
// Runs Accurate AI (MediaPipe 6-Class Multiclass) 100% off the main UI thread:
// - Feeds native 256x144 (8x smaller WebGL readback vs dual 512x288) for locked 30 fps
// - Bilinearly upsamples to 512x288 + clamped Fast Edge-Aware Guided Filter (r=2, eps=0.012)
// - Tight smoothstep opacity ramp + morphological interior hole-fill & halo despeckle
// All runtimes & weights are bundled offline and served from /api/fx/mp/.

'use strict';

const FX_MASK_W = 512;
const FX_MASK_H = 288;
const FX_MASK_N = FX_MASK_W * FX_MASK_H;

// MediaPipe Multiclass runs internally at 256x256: feeding 256x144 matches horizontal width 1:1
// while shrinking GPU->CPU gl.readPixels traffic 4x (8x total with single-mask readback).
const MP_IN_W = 256;
const MP_IN_H = 144;
const mpInRgba = new Uint8ClampedArray(MP_IN_W * MP_IN_H * 4);
const mpInImgData = new ImageData(mpInRgba, MP_IN_W, MP_IN_H);

// Half-res (256x144) scratch buffers for Kaiming He Fast Guided Filter (~2.5 ms/frame, zero GC)
const GF_W = 256;
const GF_H = 144;
const GF_N = GF_W * GF_H;
const gfGuideHi = new Float32Array(FX_MASK_N);
const gfPHi = new Float32Array(FX_MASK_N);
const gfGuideLo = new Float32Array(GF_N);
const gfPLo = new Float32Array(GF_N);
const gfTmpLo = new Float32Array(GF_N);
const gfMeanI = new Float32Array(GF_N);
const gfMeanP = new Float32Array(GF_N);
const gfCorrI = new Float32Array(GF_N);
const gfCorrIp = new Float32Array(GF_N);
const gfALo = new Float32Array(GF_N);
const gfBLo = new Float32Array(GF_N);
const gfMeanA = new Float32Array(GF_N);
const gfMeanB = new Float32Array(GF_N);
const gfQHi = new Float32Array(FX_MASK_N);
const cleanSrc = new Uint8Array(FX_MASK_N);

let mpLoaded = false;
let mpExports = null;
let mpVisionFileset = null;

let mpMultiSeg = null;
let mpMultiBackend = '';
let mpMultiForceCpu = false;
let mpMultiBadFrames = 0;
let mpMultiHadGoodFrame = false;
let mpMultiLastTs = 0;

let busy = false;
let initInFlight = {};
let glChecked = false;
let workerHasGl = false;
let frameCount = 0;

function wlog(msg) {
  try { self.postMessage({ type: 'log', msg: String(msg || '').slice(0, 320) }); } catch {}
}

function checkWorkerGl() {
  if (glChecked) return workerHasGl;
  glChecked = true;
  try {
    if (typeof OffscreenCanvas !== 'undefined') {
      const c = new OffscreenCanvas(2, 2);
      const gl = c.getContext('webgl2') || c.getContext('webgl');
      workerHasGl = !!gl;
      wlog(`worker:gl hasGl=${workerHasGl} ver=${gl ? (gl.getParameter(gl.VERSION) || '') : 'none'}`);
    } else {
      wlog('worker:gl OffscreenCanvas=undefined');
    }
  } catch (e) {
    workerHasGl = false;
    wlog(`worker:gl err=${e && e.message ? e.message : e}`);
  }
  return workerHasGl;
}

function postStatus(model, phase, text, pct, extra) {
  self.postMessage(Object.assign({
    type: 'status',
    model,
    phase,
    text: text || '',
    pct: typeof pct === 'number' ? pct : -1,
  }, extra || {}));
}

function downsampleRgba2x(srcU8) {
  const rowBytes = FX_MASK_W * 4;
  let dst = 0;
  for (let y = 0; y < MP_IN_H; y++) {
    let p0 = (y * 2) * rowBytes;
    let p1 = p0 + rowBytes;
    for (let x = 0; x < MP_IN_W; x++) {
      mpInRgba[dst]     = (srcU8[p0]     + srcU8[p0 + 4] + srcU8[p1]     + srcU8[p1 + 4] + 2) >> 2;
      mpInRgba[dst + 1] = (srcU8[p0 + 1] + srcU8[p0 + 5] + srcU8[p1 + 1] + srcU8[p1 + 5] + 2) >> 2;
      mpInRgba[dst + 2] = (srcU8[p0 + 2] + srcU8[p0 + 6] + srcU8[p1 + 2] + srcU8[p1 + 6] + 2) >> 2;
      mpInRgba[dst + 3] = 255;
      p0 += 8;
      p1 += 8;
      dst += 4;
    }
  }
}

function boxBlurLo(src, dst, r) {
  const win = 2 * r + 1;
  const inv = 1 / win;
  for (let y = 0; y < GF_H; y++) {
    const row = y * GF_W;
    let acc = src[row] * (r + 1);
    for (let k = 1; k <= r; k++) acc += src[row + k];
    for (let x = 0; x < GF_W; x++) {
      gfTmpLo[row + x] = acc * inv;
      const addX = x + r + 1 < GF_W ? x + r + 1 : GF_W - 1;
      const subX = x - r > 0 ? x - r : 0;
      acc += src[row + addX] - src[row + subX];
    }
  }
  for (let x = 0; x < GF_W; x++) {
    let acc = gfTmpLo[x] * (r + 1);
    for (let k = 1; k <= r; k++) acc += gfTmpLo[k * GF_W + x];
    for (let y = 0; y < GF_H; y++) {
      dst[y * GF_W + x] = acc * inv;
      const addY = y + r + 1 < GF_H ? y + r + 1 : GF_H - 1;
      const subY = y - r > 0 ? y - r : 0;
      acc += gfTmpLo[addY * GF_W + x] - gfTmpLo[subY * GF_W + x];
    }
  }
}

// Stabilized, Clamped Fast Edge-Aware Guided Filter (Kaiming He et al.):
// Computes local linear coefficients at 256x144 (r=2, eps=0.012) and applies them to the
// full 512x288 camera luminance with clamped deviation (|q - raw| <= 0.18) so hair/shoulders
// snap cleanly to sharp contours without ever punching holes in motion-blurred waving hands.
function runFastGuidedRefine(u8Rgba, r, eps) {
  const inv255 = 1 / 255;
  for (let i = 0; i < FX_MASK_N; i++) {
    const j = i * 4;
    gfGuideHi[i] = (0.299 * u8Rgba[j] + 0.587 * u8Rgba[j + 1] + 0.114 * u8Rgba[j + 2]) * inv255;
  }
  for (let y = 0; y < GF_H; y++) {
    const r0 = (y * 2) * FX_MASK_W;
    const r1 = r0 + FX_MASK_W;
    const lo = y * GF_W;
    for (let x = 0; x < GF_W; x++) {
      const x2 = x * 2;
      gfGuideLo[lo + x] = 0.25 * (gfGuideHi[r0 + x2] + gfGuideHi[r0 + x2 + 1] + gfGuideHi[r1 + x2] + gfGuideHi[r1 + x2 + 1]);
      gfPLo[lo + x] = 0.25 * (gfPHi[r0 + x2] + gfPHi[r0 + x2 + 1] + gfPHi[r1 + x2] + gfPHi[r1 + x2 + 1]);
    }
  }
  boxBlurLo(gfGuideLo, gfMeanI, r);
  boxBlurLo(gfPLo, gfMeanP, r);
  for (let i = 0; i < GF_N; i++) {
    gfCorrI[i] = gfGuideLo[i] * gfGuideLo[i];
    gfCorrIp[i] = gfGuideLo[i] * gfPLo[i];
  }
  boxBlurLo(gfCorrI, gfALo, r);
  boxBlurLo(gfCorrIp, gfBLo, r);
  for (let i = 0; i < GF_N; i++) {
    const varI = gfALo[i] - gfMeanI[i] * gfMeanI[i];
    const covIp = gfBLo[i] - gfMeanI[i] * gfMeanP[i];
    const a = covIp / (varI + eps);
    gfALo[i] = a;
    gfBLo[i] = gfMeanP[i] - a * gfMeanI[i];
  }
  boxBlurLo(gfALo, gfMeanA, r);
  boxBlurLo(gfBLo, gfMeanB, r);

  for (let y = 0; y < FX_MASK_H; y++) {
    const fy = (y + 0.5) * 0.5 - 0.5;
    const y0 = fy < 0 ? 0 : (fy | 0);
    const y1 = y0 + 1 < GF_H ? y0 + 1 : GF_H - 1;
    const wy = fy < 0 ? 0 : (fy - y0);
    const wy0 = 1 - wy;
    const r0 = y0 * GF_W;
    const r1 = y1 * GF_W;
    const dst = y * FX_MASK_W;
    for (let x = 0; x < FX_MASK_W; x++) {
      const raw = gfPHi[dst + x];
      if (raw >= 0.90 || raw <= 0.06) {
        gfQHi[dst + x] = raw;
        continue;
      }
      const fx = (x + 0.5) * 0.5 - 0.5;
      const x0 = fx < 0 ? 0 : (fx | 0);
      const x1 = x0 + 1 < GF_W ? x0 + 1 : GF_W - 1;
      const wx = fx < 0 ? 0 : (fx - x0);
      const wx0 = 1 - wx;
      const ma = (gfMeanA[r0 + x0] * wx0 + gfMeanA[r0 + x1] * wx) * wy0
               + (gfMeanA[r1 + x0] * wx0 + gfMeanA[r1 + x1] * wx) * wy;
      const mb = (gfMeanB[r0 + x0] * wx0 + gfMeanB[r0 + x1] * wx) * wy0
               + (gfMeanB[r1 + x0] * wx0 + gfMeanB[r1 + x1] * wx) * wy;
      let q = ma * gfGuideHi[dst + x] + mb;
      if (q < 0) q = 0; else if (q > 1) q = 1;
      let delta = q - raw;
      if (delta > 0.18) delta = 0.18;
      else if (delta < -0.18) delta = -0.18;
      const edgeW = Math.min(0.65, Math.min(raw - 0.06, 0.90 - raw) * 6);
      gfQHi[dst + x] = raw + delta * edgeW;
    }
  }
}

// Close interior bleed-through holes (e.g. waving palms/fingers) and suppress isolated
// floating background halos in < 0.2 ms without blurring real silhouette boundaries.
function cleanMaskArtifacts(outU8) {
  cleanSrc.set(outU8);
  const W = FX_MASK_W, H = FX_MASK_H;
  const W2 = W * 2;
  for (let y = 2; y < H - 2; y++) {
    const row = y * W;
    for (let x = 2; x < W - 2; x++) {
      const idx = row + x;
      const a = cleanSrc[idx];
      if (a <= 10 || a >= 246) continue;
      const l = cleanSrc[idx - 2];
      const r = cleanSrc[idx + 2];
      const u = cleanSrc[idx - W2];
      const d = cleanSrc[idx + W2];
      const fgN = (l >= 200 ? 1 : 0) + (r >= 200 ? 1 : 0) + (u >= 200 ? 1 : 0) + (d >= 200 ? 1 : 0);
      if (fgN >= 3 || (l >= 200 && r >= 200) || (u >= 200 && d >= 200)) {
        outU8[idx] = Math.min(255, Math.round(a + (255 - a) * 0.85));
      } else if (l <= 24 && r <= 24 && u <= 24 && d <= 24) {
        outU8[idx] = Math.round(a * 0.15);
      }
    }
  }
}

function finalizeSmoothAlpha(cutoff, outU8, rawU8) {
  // Tight 0.16 smoothstep ramp keeps edges anti-aliased while locking moving hands solid opaque
  const lo = Math.max(0.02, cutoff - 0.075);
  const hi = Math.min(0.98, cutoff + 0.085);
  const invSpan = 1 / Math.max(0.05, hi - lo);
  for (let i = 0; i < FX_MASK_N; i++) {
    const p = gfQHi[i];
    rawU8[i] = p <= 0 ? 0 : (p >= 1 ? 255 : Math.round(p * 255));
    const t = (p - lo) * invSpan;
    if (t <= 0) {
      outU8[i] = 0;
    } else if (t >= 1) {
      outU8[i] = 255;
    } else {
      const s = t * t * (3 - 2 * t);
      outU8[i] = Math.round(s * 255);
    }
  }
  cleanMaskArtifacts(outU8);
}

function ensureMpBundle() {
  if (mpLoaded && mpExports) return mpExports;
  const prevMod = self.module;
  const prevExp = self.exports;
  self.module = { exports: {} };
  self.exports = self.module.exports;
  importScripts('/api/fx/mp/vision_bundle.cjs');
  mpExports = self.module.exports;
  self.module = prevMod;
  self.exports = prevExp;
  if (!mpExports || !mpExports.ImageSegmenter) {
    throw new Error('MediaPipe vision_bundle failed to export ImageSegmenter');
  }
  mpVisionFileset = {
    wasmLoaderPath: '/api/fx/mp/vision_wasm_internal.js',
    wasmBinaryPath: '/api/fx/mp/vision_wasm_internal.wasm',
  };
  mpLoaded = true;
  return mpExports;
}

function makeMpCanvas() {
  return (typeof OffscreenCanvas !== 'undefined') ? new OffscreenCanvas(MP_IN_W, MP_IN_H) : undefined;
}

async function createMpSegmenter(modelUrl, forceCpu) {
  const MP = ensureMpBundle();
  const canvas = makeMpCanvas();
  if (!forceCpu) {
    try {
      const seg = await MP.ImageSegmenter.createFromOptions(mpVisionFileset, {
        canvas,
        baseOptions: { modelAssetPath: modelUrl, delegate: 'GPU' },
        runningMode: 'VIDEO',
        outputCategoryMask: false,
        outputConfidenceMasks: true,
      });
      return { seg, backend: 'WebGL' };
    } catch {
      // Fall through cleanly to WASM SIMD CPU delegate
    }
  }
  const seg = await MP.ImageSegmenter.createFromOptions(mpVisionFileset, {
    canvas: makeMpCanvas(),
    baseOptions: { modelAssetPath: modelUrl, delegate: 'CPU' },
    runningMode: 'VIDEO',
    outputCategoryMask: false,
    outputConfidenceMasks: true,
  });
  return { seg, backend: 'CPU (WASM)' };
}

async function ensureModel(model, isMac, forceCpu) {
  if (model !== 'multiclass') return false;
  if (initInFlight[model]) return initInFlight[model];
  if (mpMultiSeg) return true;
  if (!checkWorkerGl()) {
    postStatus('multiclass', 'worker_no_gl', 'Switching Accurate AI to compatibility mode...', 20);
    return false;
  }
  initInFlight[model] = (async () => {
    const t0 = performance.now();
    try {
      postStatus('multiclass', 'loading', 'Starting Accurate AI (bundled offline)...', 35);
      ensureMpBundle();
      // On macOS WKWebView, MediaPipe GPU delegate hits WebKit's gl.readPixels(RED, FLOAT)
      // bug (returns all-zero masks on desktop macOS). WASM SIMD CPU in this background
      // worker avoids WebGL2 float FBOs completely and keeps the UI 100% responsive.
      const useCpu = !!isMac || !!forceCpu || mpMultiForceCpu;
      postStatus('multiclass', 'compiling', useCpu ? 'Warming up Accurate AI (WASM SIMD · offline)...' : 'Warming up Accurate AI (WebGL GPU · offline)...', 75);
      const res = await createMpSegmenter('/api/fx/mp/selfie_multiclass_256x256.tflite', useCpu);
      mpMultiSeg = res.seg;
      mpMultiBackend = res.backend;
      mpMultiBadFrames = 0;
      mpMultiHadGoodFrame = false;
      frameCount = 0;
      wlog(`accurate:ready backend=${mpMultiBackend} in=${MP_IN_W}x${MP_IN_H} out=${FX_MASK_W}x${FX_MASK_H} init=${Math.round(performance.now() - t0)}ms`);
      postStatus('multiclass', 'ready', `Accurate AI ready (${mpMultiBackend})`, 100, { backend: mpMultiBackend });
      return true;
    } catch (e) {
      const msg = (e && e.message) ? String(e.message).slice(0, 120) : 'Initialization failed';
      wlog(`accurate:init ERR ${msg}`);
      postStatus('multiclass', 'error', msg, 0, { error: msg });
      return false;
    } finally {
      delete initInFlight[model];
    }
  })();
  return initInFlight[model];
}

function releaseModel() {
  if (mpMultiSeg) {
    try { if (typeof mpMultiSeg.close === 'function') mpMultiSeg.close(); } catch {}
    mpMultiSeg = null;
  }
}

function frameIsNonBlack(u8) {
  let sum = 0, cnt = 0;
  for (let i = 0; i < u8.length; i += 368) {
    sum += u8[i] + u8[i + 1] + u8[i + 2];
    cnt++;
  }
  return cnt > 0 && (sum / (cnt * 3)) > 8;
}

async function processMulticlassFrame(msg) {
  const { gen, seq, ts, thresh, diag, buf, isMac } = msg;
  if (!mpMultiSeg) {
    const ok = await ensureModel('multiclass', isMac, false);
    if (!ok || !mpMultiSeg) return;
  }
  const u8 = new Uint8ClampedArray(buf);
  const mpTs = Math.max(Math.round(ts), mpMultiLastTs + 1);
  mpMultiLastTs = mpTs;
  const fNum = ++frameCount;
  const t0 = performance.now();
  let res = null;
  try {
    // 2x box-downsample 512x288 -> 256x144 for MediaPipe inference (8x less WebGL readback!)
    downsampleRgba2x(u8);
    res = mpMultiSeg.segmentForVideo(mpInImgData, mpTs);
    if (!res || !res.confidenceMasks || res.confidenceMasks.length < 5) {
      throw new Error('Empty Accurate AI mask output');
    }
    const bgCm = res.confidenceMasks[0];
    const mw = bgCm.width, mh = bgCm.height;
    // Read ONLY background class during normal operation (1 single WebGL readPixels!)
    const bgF32 = bgCm.getAsFloat32Array();
    const hairF32 = diag ? res.confidenceMasks[1].getAsFloat32Array() : null;
    const bodyF32 = diag ? res.confidenceMasks[2].getAsFloat32Array() : null;
    const faceF32 = diag ? res.confidenceMasks[3].getAsFloat32Array() : null;
    const clothesF32 = diag ? res.confidenceMasks[4].getAsFloat32Array() : null;
    const otherF32 = (diag && res.confidenceMasks.length >= 6) ? res.confidenceMasks[5].getAsFloat32Array() : null;

    if (!mpMultiHadGoodFrame && mpMultiBackend === 'WebGL' && frameIsNonBlack(u8)) {
      let bMin = 1, bMax = 0;
      for (let i = 0; i < bgF32.length; i += 17) {
        const v = bgF32[i];
        if (v < bMin) bMin = v;
        if (v > bMax) bMax = v;
      }
      if (!Number.isFinite(bMin) || !Number.isFinite(bMax) || bMax < 0.01) {
        mpMultiBadFrames++;
        wlog(`accurate:f#${fNum} broken webgl bgMax=${bMax} bad=${mpMultiBadFrames}`);
        if (mpMultiBadFrames >= 3) {
          mpMultiForceCpu = true;
          releaseModel();
          await ensureModel('multiclass', true, true);
        }
        return;
      }
      mpMultiHadGoodFrame = true;
      mpMultiBadFrames = 0;
    }

    // Bilinearly upsample 256x144 neural foreground confidence (1 - bg) onto 512x288 grid
    if (mw === FX_MASK_W && mh === FX_MASK_H) {
      for (let i = 0; i < FX_MASK_N; i++) {
        const p = 1.0 - bgF32[i];
        gfPHi[i] = p < 0 ? 0 : (p > 1 ? 1 : p);
      }
    } else {
      const scaleX = mw / FX_MASK_W;
      const scaleY = mh / FX_MASK_H;
      for (let y = 0; y < FX_MASK_H; y++) {
        const fy = (y + 0.5) * scaleY - 0.5;
        const y0 = fy < 0 ? 0 : (fy >= mh - 1 ? mh - 1 : (fy | 0));
        const y1 = y0 + 1 < mh ? y0 + 1 : mh - 1;
        const wy = fy < 0 ? 0 : (fy >= mh - 1 ? 0 : (fy - y0));
        const wy0 = 1 - wy;
        const s0 = y0 * mw;
        const s1 = y1 * mw;
        const dRow = y * FX_MASK_W;
        for (let x = 0; x < FX_MASK_W; x++) {
          const fx = (x + 0.5) * scaleX - 0.5;
          const x0 = fx < 0 ? 0 : (fx >= mw - 1 ? mw - 1 : (fx | 0));
          const x1 = x0 + 1 < mw ? x0 + 1 : mw - 1;
          const wx = fx < 0 ? 0 : (fx >= mw - 1 ? 0 : (fx - x0));
          const wx0 = 1 - wx;
          const bg = (bgF32[s0 + x0] * wx0 + bgF32[s0 + x1] * wx) * wy0
                   + (bgF32[s1 + x0] * wx0 + bgF32[s1 + x1] * wx) * wy;
          const p = 1.0 - bg;
          gfPHi[dRow + x] = p < 0 ? 0 : (p > 1 ? 1 : p);
        }
      }
    }

    // Stabilized, clamped camera-guided edge refinement at full 512x288
    runFastGuidedRefine(u8, 2, 0.012);

    const out = new Uint8Array(FX_MASK_N);
    const rawConf = new Uint8Array(FX_MASK_N);
    const thr = Math.max(15, Math.min(85, thresh || 50));
    const cutoff = 0.70 - ((thr - 15) / 70) * 0.50;
    finalizeSmoothAlpha(cutoff, out, rawConf);

    let classes = null;
    if (hairF32) {
      const mN = mw * mh;
      let sumHair = 0, sumBody = 0, sumFace = 0, sumClothes = 0, sumAcc = 0, cnt = 0;
      for (let i = 0; i < mN; i += 2) {
        sumHair += hairF32[i];
        sumBody += bodyF32[i];
        sumFace += faceF32[i];
        sumClothes += clothesF32[i];
        if (otherF32) sumAcc += otherF32[i];
        cnt++;
      }
      if (cnt > 0) {
        classes = {
          hair: (100 * sumHair) / cnt,
          body: (100 * sumBody) / cnt,
          face: (100 * sumFace) / cnt,
          clothes: (100 * sumClothes) / cnt,
          acc: (100 * sumAcc) / cnt,
        };
      }
    }

    const dt = performance.now() - t0;
    if (fNum <= 3) wlog(`accurate:f#${fNum} ok dt=${dt.toFixed(1)}ms src=${mw}x${mh}->${FX_MASK_W}x${FX_MASK_H} backend=${mpMultiBackend}`);

    self.postMessage({
      type: 'mask',
      model: 'multiclass',
      gen,
      seq,
      engine: `Accurate AI (${mpMultiBackend} · 512p GF)`,
      backend: mpMultiBackend,
      maskMs: dt,
      cutoff,
      maskCount: res.confidenceMasks.length,
      maskIdx: 0,
      inverted: true,
      classes,
      smooth: 0.74,
      alphaBuf: out.buffer,
      rawBuf: rawConf.buffer,
    }, [out.buffer, rawConf.buffer]);
  } catch (e) {
    if (mpMultiBackend === 'WebGL') {
      mpMultiForceCpu = true;
      releaseModel();
      await ensureModel('multiclass', true, true);
    } else {
      const em = (e && e.message) ? String(e.message).slice(0, 100) : 'Inference failed';
      wlog(`accurate:f#${fNum} ERR ${em}`);
      postStatus('multiclass', 'error', em, 0, { error: em });
    }
  } finally {
    if (res && typeof res.close === 'function') {
      try { res.close(); } catch {}
    }
  }
}

self.onmessage = async (ev) => {
  const msg = ev.data;
  if (!msg || typeof msg !== 'object') return;
  if (msg.type === 'init') {
    await ensureModel(msg.model, !!msg.isMac, !!msg.forceCpu);
    return;
  }
  if (msg.type === 'release') {
    releaseModel();
    return;
  }
  if (msg.type === 'frame') {
    if (busy) {
      self.postMessage({ type: 'busy_drop', gen: msg.gen });
      return;
    }
    busy = true;
    try {
      if (msg.model === 'multiclass') {
        await processMulticlassFrame(msg);
      }
    } finally {
      busy = false;
      self.postMessage({ type: 'frame_done', gen: msg.gen });
    }
  }
};

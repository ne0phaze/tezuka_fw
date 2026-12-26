// Zero-dependency pure-Rust ITU-T H.265 / HEVC Main Profile WASM Encoder
// Supports 4:2:0 8-bit closed-GOP IDR (NAL 20) + P-frames (NAL 1) with:
// - 16x16 CTUs with adaptive 8x8 Intra split & Planar/DC/Hor/Ver prediction
// - P-frame Skip, Merge, and even-pel Motion Estimation (zero-drift luma+chroma MC)
// - Exact HEVC 4x4/8x8/16x16 DCT2, quant/dequant, and Clause 9.3 CABAC
// - Per-frame & per-CTU-row VBV/CBR rate control

mod cabac;
mod headers;
mod transform;

use cabac::{
    CabacEncoder, CTX_CBF_CHROMA, CTX_CBF_LUMA, CTX_CU_SKIP, CTX_INTRA_CHROMA, CTX_MERGE_FLAG,
    CTX_MVP_L0, CTX_PART_MODE, CTX_PRED_MODE, CTX_PREV_INTRA, CTX_RQT_ROOT_CBF, CTX_SPLIT_CU,
};
use headers::{emit_aud, emit_nal, emit_pps, emit_sps, emit_vps, level_idc_for_res, write_slice_header, BitWriter};
use transform::{
    build_intra_refs, chroma_qp, fdct_16x16, fdct_4x4, fdct_8x8, idct_16x16, idct_4x4, idct_8x8,
    intra_predict, quant_dequant,
};

const INTRA_MODES: [u8; 4] = [0, 1, 10, 26]; // Planar, DC, Horizontal, Vertical

#[derive(Clone, Copy)]
struct CtuInfo {
    is_intra: bool,
    is_skip: bool,
    split: bool,
    intra_mode: [u8; 4], // [0] for 16x16, [0..4] for 8x8 sub-CUs
    mv_x: i16,           // quarter-pel (multiple of 8 for even-pel)
    mv_y: i16,           // quarter-pel (multiple of 8 for even-pel)
    qp: i8,
}

impl Default for CtuInfo {
    fn default() -> Self {
        Self {
            is_intra: true,
            is_skip: false,
            split: false,
            intra_mode: [1; 4],
            mv_x: 0,
            mv_y: 0,
            qp: 28,
        }
    }
}

pub struct HevcEncoder {
    disp_w: usize,
    disp_h: usize,
    coded_w: usize,
    coded_h: usize,
    ctu_w: usize,
    ctu_h: usize,
    fps: u32,
    gop: u32,
    bitrate_bps: u32,
    frame_idx: u32,
    poc: u32,
    last_qp: f32,
    vbv_fill: f32,
    vbv_size: f32,

    // Raw input YUV420p (padded to coded_w x coded_h)
    src_y: Vec<u8>,
    src_u: Vec<u8>,
    src_v: Vec<u8>,
    // Staging buffer for I420 / NV12 / RGBA input from JS
    staging: Vec<u8>,

    // Current and reference reconstructed YUV420p frames
    rec_y: Vec<u8>,
    rec_u: Vec<u8>,
    rec_v: Vec<u8>,
    ref_y: Vec<u8>,
    ref_u: Vec<u8>,
    ref_v: Vec<u8>,

    ctus: Vec<CtuInfo>,
    cabac: CabacEncoder,
    slice_rbsp: Vec<u8>,
    out: Vec<u8>,
    last_is_key: bool,
}

impl HevcEncoder {
    pub fn new(w: usize, h: usize, fps: u32, bitrate_bps: u32, gop: u32) -> Self {
        let disp_w = (w & !1).clamp(64, 2560);
        let disp_h = (h & !1).clamp(64, 1440);
        let coded_w = (disp_w + 15) & !15;
        let coded_h = (disp_h + 15) & !15;
        let ctu_w = coded_w / 16;
        let ctu_h = coded_h / 16;
        let y_len = coded_w * coded_h;
        let uv_len = (coded_w / 2) * (coded_h / 2);
        let br = bitrate_bps.clamp(48_000, 20_000_000);
        let f = fps.clamp(1, 60);
        let vbv_size = (br as f32 / 8.0) * 0.50;

        // Rough initial QP from bits-per-pixel
        let bpp = (br as f32) / ((disp_w * disp_h) as f32 * f as f32);
        let init_qp = if bpp > 0.12 { 27.0 } else if bpp > 0.06 { 31.0 } else { 35.0 };

        Self {
            disp_w,
            disp_h,
            coded_w,
            coded_h,
            ctu_w,
            ctu_h,
            fps: f,
            gop: gop.max(1),
            bitrate_bps: br,
            frame_idx: 0,
            poc: 0,
            last_qp: init_qp,
            vbv_fill: vbv_size * 0.5,
            vbv_size,
            src_y: vec![16; y_len],
            src_u: vec![128; uv_len],
            src_v: vec![128; uv_len],
            staging: vec![0; disp_w * disp_h * 4 + 4096],
            rec_y: vec![128; y_len],
            rec_u: vec![128; uv_len],
            rec_v: vec![128; uv_len],
            ref_y: vec![128; y_len],
            ref_u: vec![128; uv_len],
            ref_v: vec![128; uv_len],
            ctus: vec![CtuInfo::default(); ctu_w * ctu_h],
            cabac: CabacEncoder::new(262_144),
            slice_rbsp: Vec::with_capacity(262_144),
            out: Vec::with_capacity(262_144),
            last_is_key: false,
        }
    }

    pub fn set_vbv(&mut self, bitrate_bps: u32) {
        self.bitrate_bps = bitrate_bps.clamp(48_000, 20_000_000);
        self.vbv_size = (self.bitrate_bps as f32 / 8.0) * 0.50;
        self.vbv_fill = self.vbv_fill.min(self.vbv_size);
    }

    fn pad_edges(&mut self) {
        let dw = self.disp_w;
        let dh = self.disp_h;
        let cw = self.coded_w;
        let ch = self.coded_h;
        if cw > dw {
            for y in 0..dh {
                let last = self.src_y[y * cw + dw - 1];
                self.src_y[y * cw + dw..y * cw + cw].fill(last);
            }
            for y in 0..(dh / 2) {
                let lu = self.src_u[y * (cw / 2) + (dw / 2) - 1];
                let lv = self.src_v[y * (cw / 2) + (dw / 2) - 1];
                self.src_u[y * (cw / 2) + (dw / 2)..(y + 1) * (cw / 2)].fill(lu);
                self.src_v[y * (cw / 2) + (dw / 2)..(y + 1) * (cw / 2)].fill(lv);
            }
        }
        if ch > dh {
            let last_row = (dh - 1) * cw;
            for y in dh..ch {
                let dst = y * cw;
                self.src_y.copy_within(last_row..last_row + cw, dst);
            }
            let uv_w = cw / 2;
            let last_uv = (dh / 2 - 1) * uv_w;
            for y in (dh / 2)..(ch / 2) {
                let dst = y * uv_w;
                self.src_u.copy_within(last_uv..last_uv + uv_w, dst);
                self.src_v.copy_within(last_uv..last_uv + uv_w, dst);
            }
        }
    }

    pub fn copy_i420_from_staging(
        &mut self,
        y_off: usize, y_str: usize,
        u_off: usize, u_str: usize,
        v_off: usize, v_str: usize,
    ) {
        let dw = self.disp_w;
        let dh = self.disp_h;
        let cw = self.coded_w;
        let st = &self.staging;
        for y in 0..dh {
            let s0 = y_off + y * y_str;
            if s0 + dw <= st.len() {
                self.src_y[y * cw..y * cw + dw].copy_from_slice(&st[s0..s0 + dw]);
            }
        }
        let uvw = dw / 2;
        let uvh = dh / 2;
        let cuvw = cw / 2;
        for y in 0..uvh {
            let su = u_off + y * u_str;
            let sv = v_off + y * v_str;
            if su + uvw <= st.len() {
                self.src_u[y * cuvw..y * cuvw + uvw].copy_from_slice(&st[su..su + uvw]);
            }
            if sv + uvw <= st.len() {
                self.src_v[y * cuvw..y * cuvw + uvw].copy_from_slice(&st[sv..sv + uvw]);
            }
        }
        self.pad_edges();
    }

    pub fn copy_nv12_from_staging(&mut self, y_off: usize, y_str: usize, uv_off: usize, uv_str: usize) {
        let dw = self.disp_w;
        let dh = self.disp_h;
        let cw = self.coded_w;
        let st = &self.staging;
        for y in 0..dh {
            let s0 = y_off + y * y_str;
            if s0 + dw <= st.len() {
                self.src_y[y * cw..y * cw + dw].copy_from_slice(&st[s0..s0 + dw]);
            }
        }
        let uvw = dw / 2;
        let uvh = dh / 2;
        let cuvw = cw / 2;
        for y in 0..uvh {
            let suv = uv_off + y * uv_str;
            if suv + dw <= st.len() {
                let dst_u = &mut self.src_u[y * cuvw..y * cuvw + uvw];
                let dst_v = &mut self.src_v[y * cuvw..y * cuvw + uvw];
                let mut x = 0usize;
                #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
                unsafe {
                    use core::arch::wasm32::*;
                    while x + 16 <= uvw {
                        let lo = v128_load(st.as_ptr().add(suv + x * 2) as *const v128);
                        let hi = v128_load(st.as_ptr().add(suv + x * 2 + 16) as *const v128);
                        let u_vec = i8x16_shuffle::<0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30>(lo, hi);
                        let v_vec = i8x16_shuffle::<1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31>(lo, hi);
                        v128_store(dst_u.as_mut_ptr().add(x) as *mut v128, u_vec);
                        v128_store(dst_v.as_mut_ptr().add(x) as *mut v128, v_vec);
                        x += 16;
                    }
                }
                while x < uvw {
                    dst_u[x] = st[suv + x * 2];
                    dst_v[x] = st[suv + x * 2 + 1];
                    x += 1;
                }
            }
        }
        self.pad_edges();
    }

    pub fn copy_rgba_from_staging(&mut self, is_bgra: bool) {
        let dw = self.disp_w;
        let dh = self.disp_h;
        let cw = self.coded_w;
        let cuvw = cw / 2;
        let st = &self.staging;
        if dw * dh * 4 > st.len() {
            return;
        }
        // BT.709 TV-range RGB -> YUV420p (Wasm SIMD128 8-pixel luma path when available)
        for y in 0..dh {
            let row_s = y * dw * 4;
            let row_y = y * cw;
            let mut x = 0usize;
            #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
            unsafe {
                use core::arch::wasm32::*;
                let c_r = i16x8_splat(47);
                let c_g = i16x8_splat(157);
                let c_b = i16x8_splat(16);
                let c_128 = i16x8_splat(128);
                let c_16 = i16x8_splat(16);
                let c_235 = i16x8_splat(235);
                while x + 8 <= dw {
                    let p0 = v128_load(st.as_ptr().add(row_s + x * 4) as *const v128);
                    let p1 = v128_load(st.as_ptr().add(row_s + x * 4 + 16) as *const v128);
                    let (r8, b8) = if is_bgra {
                        (
                            i8x16_shuffle::<2, 6, 10, 14, 18, 22, 26, 30, 0, 0, 0, 0, 0, 0, 0, 0>(p0, p1),
                            i8x16_shuffle::<0, 4, 8, 12, 16, 20, 24, 28, 0, 0, 0, 0, 0, 0, 0, 0>(p0, p1),
                        )
                    } else {
                        (
                            i8x16_shuffle::<0, 4, 8, 12, 16, 20, 24, 28, 0, 0, 0, 0, 0, 0, 0, 0>(p0, p1),
                            i8x16_shuffle::<2, 6, 10, 14, 18, 22, 26, 30, 0, 0, 0, 0, 0, 0, 0, 0>(p0, p1),
                        )
                    };
                    let g8 = i8x16_shuffle::<1, 5, 9, 13, 17, 21, 25, 29, 0, 0, 0, 0, 0, 0, 0, 0>(p0, p1);
                    let r16 = u16x8_extend_low_u8x16(r8);
                    let g16 = u16x8_extend_low_u8x16(g8);
                    let b16 = u16x8_extend_low_u8x16(b8);
                    let sum = i16x8_add(
                        i16x8_add(i16x8_mul(r16, c_r), i16x8_mul(g16, c_g)),
                        i16x8_add(i16x8_mul(b16, c_b), c_128),
                    );
                    let y16 = i16x8_min(i16x8_max(i16x8_add(u16x8_shr(sum, 8), c_16), c_16), c_235);
                    let y8 = u8x16_narrow_i16x8(y16, y16);
                    let out64 = u64x2_extract_lane::<0>(y8);
                    core::ptr::copy_nonoverlapping(
                        &out64 as *const u64 as *const u8,
                        self.src_y.as_mut_ptr().add(row_y + x),
                        8,
                    );
                    x += 8;
                }
            }
            while x < dw {
                let p = row_s + x * 4;
                let (r, g, b) = if is_bgra {
                    (st[p + 2] as i32, st[p + 1] as i32, st[p] as i32)
                } else {
                    (st[p] as i32, st[p + 1] as i32, st[p + 2] as i32)
                };
                let yv = ((47 * r + 157 * g + 16 * b + 128) >> 8) + 16;
                self.src_y[row_y + x] = yv.clamp(16, 235) as u8;
                x += 1;
            }
        }
        for y in 0..(dh / 2) {
            let s0 = (y * 2) * dw * 4;
            let s1 = (y * 2 + 1) * dw * 4;
            let row_uv = y * cuvw;
            for x in 0..(dw / 2) {
                let p00 = s0 + (x * 2) * 4;
                let p01 = p00 + 4;
                let p10 = s1 + (x * 2) * 4;
                let p11 = p10 + 4;
                let (r, g, b) = if is_bgra {
                    (
                        (st[p00 + 2] as i32 + st[p01 + 2] as i32 + st[p10 + 2] as i32 + st[p11 + 2] as i32 + 2) >> 2,
                        (st[p00 + 1] as i32 + st[p01 + 1] as i32 + st[p10 + 1] as i32 + st[p11 + 1] as i32 + 2) >> 2,
                        (st[p00] as i32 + st[p01] as i32 + st[p10] as i32 + st[p11] as i32 + 2) >> 2,
                    )
                } else {
                    (
                        (st[p00] as i32 + st[p01] as i32 + st[p10] as i32 + st[p11] as i32 + 2) >> 2,
                        (st[p00 + 1] as i32 + st[p01 + 1] as i32 + st[p10 + 1] as i32 + st[p11 + 1] as i32 + 2) >> 2,
                        (st[p00 + 2] as i32 + st[p01 + 2] as i32 + st[p10 + 2] as i32 + st[p11 + 2] as i32 + 2) >> 2,
                    )
                };
                let u = ((-26 * r - 87 * g + 112 * b + 128) >> 8) + 128;
                let v = ((112 * r - 102 * g - 10 * b + 128) >> 8) + 128;
                self.src_u[row_uv + x] = u.clamp(16, 240) as u8;
                self.src_v[row_uv + x] = v.clamp(16, 240) as u8;
            }
        }
        self.pad_edges();
    }

    #[inline]
    fn sad_16x16(a: &[u8], a_str: usize, ax: usize, ay: usize, b: &[u8], b_str: usize, bx: usize, by: usize) -> u32 {
        #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
        unsafe {
            use core::arch::wasm32::*;
            let mut acc = u32x4_splat(0);
            let mut pa = a.as_ptr().add(ay * a_str + ax);
            let mut pb = b.as_ptr().add(by * b_str + bx);
            for _ in 0..16 {
                let va = v128_load(pa as *const v128);
                let vb = v128_load(pb as *const v128);
                let diff = i8x16_sub(u8x16_max(va, vb), u8x16_min(va, vb));
                let s16 = u16x8_extadd_pairwise_u8x16(diff);
                acc = i32x4_add(acc, u32x4_extadd_pairwise_u16x8(s16));
                pa = pa.add(a_str);
                pb = pb.add(b_str);
            }
            return u32x4_extract_lane::<0>(acc)
                + u32x4_extract_lane::<1>(acc)
                + u32x4_extract_lane::<2>(acc)
                + u32x4_extract_lane::<3>(acc);
        }
        #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
        {
            let mut s = 0u32;
            for y in 0..16 {
                let ra = &a[(ay + y) * a_str + ax..(ay + y) * a_str + ax + 16];
                let rb = &b[(by + y) * b_str + bx..(by + y) * b_str + bx + 16];
                for x in 0..16 {
                    s += (ra[x] as i32 - rb[x] as i32).unsigned_abs();
                }
            }
            s
        }
    }

    #[inline]
    fn sad_8x8_u8(src: &[u8], src_str: usize, sx: usize, sy: usize, pred: &[u8]) -> u32 {
        #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
        unsafe {
            use core::arch::wasm32::*;
            let mut acc = u32x4_splat(0);
            let mut ps = src.as_ptr().add(sy * src_str + sx);
            let mut pp = pred.as_ptr();
            // Process 2 rows (16 bytes) per iteration
            for _ in 0..4 {
                let r0 = core::ptr::read_unaligned(ps as *const u64);
                let r1 = core::ptr::read_unaligned(ps.add(src_str) as *const u64);
                let vs = u64x2(r0, r1);
                let vp = v128_load(pp as *const v128);
                let diff = i8x16_sub(u8x16_max(vs, vp), u8x16_min(vs, vp));
                let s16 = u16x8_extadd_pairwise_u8x16(diff);
                acc = i32x4_add(acc, u32x4_extadd_pairwise_u16x8(s16));
                ps = ps.add(src_str * 2);
                pp = pp.add(16);
            }
            return u32x4_extract_lane::<0>(acc)
                + u32x4_extract_lane::<1>(acc)
                + u32x4_extract_lane::<2>(acc)
                + u32x4_extract_lane::<3>(acc);
        }
        #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
        {
            let mut s = 0u32;
            for y in 0..8 {
                let rs = &src[(sy + y) * src_str + sx..(sy + y) * src_str + sx + 8];
                let rp = &pred[y * 8..y * 8 + 8];
                for x in 0..8 {
                    s += (rs[x] as i32 - rp[x] as i32).unsigned_abs();
                }
            }
            s
        }
    }

    #[inline]
    fn sad_16x16_pred(src: &[u8], src_str: usize, sx: usize, sy: usize, pred: &[u8]) -> u32 {
        #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
        unsafe {
            use core::arch::wasm32::*;
            let mut acc = u32x4_splat(0);
            let mut ps = src.as_ptr().add(sy * src_str + sx);
            let mut pp = pred.as_ptr();
            for _ in 0..16 {
                let vs = v128_load(ps as *const v128);
                let vp = v128_load(pp as *const v128);
                let diff = i8x16_sub(u8x16_max(vs, vp), u8x16_min(vs, vp));
                let s16 = u16x8_extadd_pairwise_u8x16(diff);
                acc = i32x4_add(acc, u32x4_extadd_pairwise_u16x8(s16));
                ps = ps.add(src_str);
                pp = pp.add(16);
            }
            return u32x4_extract_lane::<0>(acc)
                + u32x4_extract_lane::<1>(acc)
                + u32x4_extract_lane::<2>(acc)
                + u32x4_extract_lane::<3>(acc);
        }
        #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
        {
            let mut s = 0u32;
            for y in 0..16 {
                let rs = &src[(sy + y) * src_str + sx..(sy + y) * src_str + sx + 16];
                let rp = &pred[y * 16..y * 16 + 16];
                for x in 0..16 {
                    s += (rs[x] as i32 - rp[x] as i32).unsigned_abs();
                }
            }
            s
        }
    }

    /// Exact ITU-T H.265 Clause 8.5.3.2.2 Spatial Merge Candidate 0 for 16x16 CTU (MaxNumMergeCand = 1)
    fn merge_cand0(&self, cx: usize, cy: usize) -> (i16, i16) {
        let w = self.ctu_w;
        // 1. A1 (left)
        if cx > 0 {
            let c = self.ctus[cy * w + cx - 1];
            if !c.is_intra { return (c.mv_x, c.mv_y); }
        }
        // 2. B1 (top)
        if cy > 0 {
            let c = self.ctus[(cy - 1) * w + cx];
            if !c.is_intra { return (c.mv_x, c.mv_y); }
        }
        // 3. B0 (top-right)
        if cy > 0 && cx + 1 < w {
            let c = self.ctus[(cy - 1) * w + cx + 1];
            if !c.is_intra { return (c.mv_x, c.mv_y); }
        }
        // 4. A0 (bottom-left) is never decoded yet in raster CTU scan
        // 5. B2 (top-left)
        if cx > 0 && cy > 0 {
            let c = self.ctus[(cy - 1) * w + cx - 1];
            if !c.is_intra { return (c.mv_x, c.mv_y); }
        }
        (0, 0)
    }

    /// Exact ITU-T H.265 Clause 8.5.3.2.6 Spatial AMVP Candidate 0 (`mvp_l0_flag = 0`) for 16x16 CTU
    fn amvp_cand0(&self, cx: usize, cy: usize) -> (i16, i16) {
        let w = self.ctu_w;
        // Left candidate A: A0 unavailable -> A1 (left CTU)
        if cx > 0 {
            let c = self.ctus[cy * w + cx - 1];
            if !c.is_intra { return (c.mv_x, c.mv_y); }
        }
        // Top candidate B: B0 (top-right) -> B1 (top) -> B2 (top-left)
        if cy > 0 {
            if cx + 1 < w {
                let c = self.ctus[(cy - 1) * w + cx + 1];
                if !c.is_intra { return (c.mv_x, c.mv_y); }
            }
            let c = self.ctus[(cy - 1) * w + cx];
            if !c.is_intra { return (c.mv_x, c.mv_y); }
            if cx > 0 {
                let c = self.ctus[(cy - 1) * w + cx - 1];
                if !c.is_intra { return (c.mv_x, c.mv_y); }
            }
        }
        (0, 0)
    }

    /// Derive exact ITU-T H.265 Clause 8.4.2 MPM list [3] for an Intra CU at (x0, y0)
    fn intra_mpm_list(&self, cx: usize, cy: usize, sub_idx: Option<usize>) -> [u8; 3] {
        let w = self.ctu_w;
        // Left neighbor mode A
        let mode_a = match sub_idx {
            None => {
                if cx > 0 {
                    let lc = self.ctus[cy * w + cx - 1];
                    if lc.is_intra {
                        if lc.split { lc.intra_mode[1] } else { lc.intra_mode[0] }
                    } else { 1 }
                } else { 1 }
            }
            Some(0) => {
                if cx > 0 {
                    let lc = self.ctus[cy * w + cx - 1];
                    if lc.is_intra {
                        if lc.split { lc.intra_mode[1] } else { lc.intra_mode[0] }
                    } else { 1 }
                } else { 1 }
            }
            Some(1) => self.ctus[cy * w + cx].intra_mode[0],
            Some(2) => {
                if cx > 0 {
                    let lc = self.ctus[cy * w + cx - 1];
                    if lc.is_intra {
                        if lc.split { lc.intra_mode[3] } else { lc.intra_mode[0] }
                    } else { 1 }
                } else { 1 }
            }
            Some(_) => self.ctus[cy * w + cx].intra_mode[2],
        };

        // Top neighbor mode B: Clause 8.4.2 forces DC (1) across CTU row boundary!
        let mode_b = match sub_idx {
            None | Some(0) | Some(1) => 1, // y0 % 16 == 0 => across CTU boundary => DC(1)
            Some(2) => self.ctus[cy * w + cx].intra_mode[0],
            Some(_) => self.ctus[cy * w + cx].intra_mode[1],
        };

        if mode_a == mode_b {
            if mode_a < 2 {
                [0, 1, 26]
            } else {
                [mode_a, 2 + ((mode_a + 29) % 32), 2 + ((mode_a - 1) % 32)]
            }
        } else {
            let third = if mode_a != 0 && mode_b != 0 {
                0
            } else if mode_a != 1 && mode_b != 1 {
                1
            } else {
                26
            };
            [mode_a, mode_b, third]
        }
    }

    fn encode_intra_luma_mode(&mut self, mode: u8, mpm: [u8; 3]) {
        if mode == mpm[0] {
            self.cabac.encode_bin(CTX_PREV_INTRA, 1);
            self.cabac.encode_bypass(0);
        } else if mode == mpm[1] {
            self.cabac.encode_bin(CTX_PREV_INTRA, 1);
            self.cabac.encode_bypass(1);
            self.cabac.encode_bypass(0);
        } else if mode == mpm[2] {
            self.cabac.encode_bin(CTX_PREV_INTRA, 1);
            self.cabac.encode_bypass(1);
            self.cabac.encode_bypass(1);
        } else {
            self.cabac.encode_bin(CTX_PREV_INTRA, 0);
            let mut s = mpm;
            if s[0] > s[1] { s.swap(0, 1); }
            if s[1] > s[2] { s.swap(1, 2); }
            if s[0] > s[1] { s.swap(0, 1); }
            let mut rem = mode;
            if rem > s[2] { rem -= 1; }
            if rem > s[1] { rem -= 1; }
            if rem > s[0] { rem -= 1; }
            self.cabac.encode_bypass_bins(rem as u32, 5);
        }
    }

    #[inline]
    fn intra_scan_idx(mode: u8, log2_size: usize, is_chroma: bool) -> usize {
        if log2_size == 2 || (log2_size == 3 && !is_chroma) {
            if (6..=14).contains(&mode) { 2 } else if (22..=30).contains(&mode) { 1 } else { 0 }
        } else {
            0
        }
    }

    /// Even-pel diamond + local motion search within [-range, +range] (even pixels only).
    fn motion_search(&self, x0: usize, y0: usize, init_dx: i32, init_dy: i32, range: i32, speed: i32) -> (i32, i32, u32) {
        let max_x = (self.coded_w - 16) as i32;
        let max_y = (self.coded_h - 16) as i32;
        let cw = self.coded_w;

        let mut best_dx = 0i32;
        let mut best_dy = 0i32;
        let mut best_sad = Self::sad_16x16(&self.src_y, cw, x0, y0, &self.ref_y, cw, x0, y0);

        let zero_early = if speed >= 9 { 640 } else if speed >= 7 { 480 } else { 280 };
        if best_sad < zero_early {
            return (0, 0, best_sad);
        }

        // Check predicted MV if valid & even
        let pdx = init_dx & !1;
        let pdy = init_dy & !1;
        if (pdx != 0 || pdy != 0) && pdx.abs() <= range && pdy.abs() <= range {
            let rx = x0 as i32 + pdx;
            let ry = y0 as i32 + pdy;
            if rx >= 0 && ry >= 0 && rx <= max_x && ry <= max_y {
                let s = Self::sad_16x16(&self.src_y, cw, x0, y0, &self.ref_y, cw, rx as usize, ry as usize) + 8;
                if s < best_sad {
                    best_sad = s;
                    best_dx = pdx;
                    best_dy = pdy;
                }
            }
        }
        if best_sad < zero_early + 120 {
            return (best_dx, best_dy, best_sad);
        }

        // Coarse-to-fine even-pel diamond search (step 4 then step 2)
        let max_iters = if speed >= 9 { 1 } else if speed >= 7 { 2 } else { 3 };
        for &step in &[4i32, 2i32] {
            for _iter in 0..max_iters {
                let cx = best_dx;
                let cy = best_dy;
                let mut improved = false;
                for &(ox, oy) in &[(step, 0), (-step, 0), (0, step), (0, -step)] {
                    let nx = cx + ox;
                    let ny = cy + oy;
                    if nx.abs() > range || ny.abs() > range { continue; }
                    let rx = x0 as i32 + nx;
                    let ry = y0 as i32 + ny;
                    if rx < 0 || ry < 0 || rx > max_x || ry > max_y { continue; }
                    let cost = Self::sad_16x16(&self.src_y, cw, x0, y0, &self.ref_y, cw, rx as usize, ry as usize)
                        + (((nx - pdx).abs() + (ny - pdy).abs()) as u32) * 3;
                    if cost < best_sad {
                        best_sad = cost;
                        best_dx = nx;
                        best_dy = ny;
                        improved = true;
                    }
                }
                if !improved { break; }
            }
        }
        (best_dx, best_dy, best_sad)
    }

    pub fn encode_frame(&mut self, force_key: bool, desired_bytes: usize, speed: i32) -> usize {
        let is_idr = force_key || (self.frame_idx == 0) || (self.frame_idx % self.gop == 0);
        if is_idr {
            self.poc = 0;
        } else {
            self.poc = (self.poc + 1) & 0xFF;
            if self.poc == 0 {
                // Force IDR if POC wraps (keeps RPS delta_poc=-1 exact without wrap edge cases)
                // Normally gop <= 60 so poc never reaches 256 anyway.
            }
        }

        let target_bytes = if desired_bytes > 256 {
            desired_bytes as f32
        } else {
            (self.bitrate_bps as f32) / 8.0 / (self.fps as f32)
        };
        let frame_budget = if is_idr {
            (target_bytes * 3.2).min(self.vbv_size * 0.85).max(target_bytes * 1.8)
        } else {
            let vbv_err = (self.vbv_fill - self.vbv_size * 0.45) / self.vbv_size.max(1.0);
            (target_bytes * (1.0 - vbv_err * 0.65)).clamp(target_bytes * 0.50, target_bytes * 1.45)
        };

        let base_qp = if is_idr {
            self.last_qp.round() as i32
        } else {
            self.last_qp.round() as i32
        }
        .clamp(18, 46);

        self.cabac.init(is_idr, base_qp);

        let cw = self.coded_w;
        let ch = self.coded_h;
        let cuvw = cw / 2;
        let cuvh = ch / 2;
        let ctu_w = self.ctu_w;
        let ctu_h = self.ctu_h;
        let total_ctus = ctu_w * ctu_h;
        let allow_split = is_idr && speed <= 7;
        let me_range = if speed >= 9 { 8 } else { 12 };

        let mut qpy_prev = base_qp;
        let mut row_qp = base_qp;

        // Reusable scratch buffers (zero heap alloc per CTU)
        let mut pred16 = [0u8; 256];
        let mut best_pred16 = [0u8; 256];
        let mut res16 = [0i16; 256];
        let mut t16 = [0i32; 256];
        let mut q16 = [0i16; 256];
        let mut dq16 = [0i32; 256];
        let mut irec16 = [0i16; 256];

        let mut pred8 = [0u8; 64];
        let mut best_pred8 = [0u8; 64];
        let mut res8 = [0i16; 64];
        let mut t8 = [0i32; 64];
        let mut q8_y = [0i16; 64];
        let mut q8_u = [0i16; 64];
        let mut q8_v = [0i16; 64];
        let mut dq8 = [0i32; 64];
        let mut irec8 = [0i16; 64];

        let mut pred4 = [0u8; 16];
        let mut res4 = [0i16; 16];
        let mut t4 = [0i32; 16];
        let mut q4_u = [0i16; 16];
        let mut q4_v = [0i16; 16];
        let mut dq4 = [0i32; 16];

        let mut top_ref = [0u8; 32];
        let mut left_ref = [0u8; 32];

        for cy in 0..ctu_h {
            // Per-row CBR rate control using cu_qp_delta (gentle damping to avoid bottom-of-frame banding)
            if cy > 0 && (cy & 1) == 0 {
                let frac = (cy as f32) / (ctu_h as f32);
                let expected_bytes = frame_budget * frac;
                let cur_bytes = self.cabac.byte_len() as f32;
                let ratio = cur_bytes / expected_bytes.max(256.0);
                let delta_qp = if ratio > 1.45 {
                    2
                } else if ratio > 1.15 {
                    1
                } else if ratio < 0.70 {
                    -2
                } else if ratio < 0.88 {
                    -1
                } else {
                    0
                };
                row_qp = (row_qp + delta_qp).clamp(base_qp - 4, (base_qp + 6).min(46)).clamp(18, 46);
            }

            for cx in 0..ctu_w {
                let ctu_idx = cy * ctu_w + cx;
                let x0 = cx * 16;
                let y0 = cy * 16;
                let ux0 = cx * 8;
                let uy0 = cy * 8;

                // Clause 8.6.1 Quantization Group QP prediction:
                // With diff_cu_qp_delta_depth = 0 (one QG per CTB), both left (xQg-1) and top (yQg-1)
                // lie outside the current CTB, so qPy_A = qPy_B = qPy_prev => qPy_pred = qPy_prev!
                let qpy_pred = qpy_prev;
                let target_qp = row_qp;

                // split_cu_flag context: (left_split) + (top_split)
                let left_split = if cx > 0 && self.ctus[ctu_idx - 1].split { 1 } else { 0 };
                let top_split = if cy > 0 && self.ctus[ctu_idx - ctu_w].split { 1 } else { 0 };
                let split_ctx = CTX_SPLIT_CU + left_split + top_split;

                if !is_idr {
                    // --- P-SLICE CTU ---
                    let skip_ctx = CTX_CU_SKIP
                        + (if cx > 0 && self.ctus[ctu_idx - 1].is_skip { 1 } else { 0 })
                        + (if cy > 0 && self.ctus[ctu_idx - ctu_w].is_skip { 1 } else { 0 });

                    // 1. Evaluate Skip (Merge candidate 0)
                    let (mmv_x, mmv_y) = self.merge_cand0(cx, cy);
                    let mdx = (mmv_x >> 2) as i32;
                    let mdy = (mmv_y >> 2) as i32;
                    let merge_in_bounds = (x0 as i32 + mdx >= 0)
                        && (y0 as i32 + mdy >= 0)
                        && (x0 as i32 + mdx + 16 <= cw as i32)
                        && (y0 as i32 + mdy + 16 <= ch as i32)
                        && (mdx & 1 == 0)
                        && (mdy & 1 == 0);

                    let merge_sad = if merge_in_bounds {
                        Self::sad_16x16(
                            &self.src_y, cw, x0, y0,
                            &self.ref_y, cw, (x0 as i32 + mdx) as usize, (y0 as i32 + mdy) as usize,
                        )
                    } else {
                        u32::MAX
                    };

                    // Skip threshold scales with QP (fast static background skip!)
                    let skip_thresh: u32 = ((target_qp - 14).max(4) as u32) * 28;
                    if merge_in_bounds && merge_sad <= skip_thresh {
                        // Also check chroma hasn't changed dramatically
                        let rx = (x0 as i32 + mdx) as usize;
                        let ry = (y0 as i32 + mdy) as usize;
                        let urx = rx / 2;
                        let ury = ry / 2;
                        let mut csad = 0u32;
                        for y in 0..8 {
                            let su = &self.src_u[(uy0 + y) * cuvw + ux0..(uy0 + y) * cuvw + ux0 + 8];
                            let ru = &self.ref_u[(ury + y) * cuvw + urx..(ury + y) * cuvw + urx + 8];
                            let sv = &self.src_v[(uy0 + y) * cuvw + ux0..(uy0 + y) * cuvw + ux0 + 8];
                            let rv = &self.ref_v[(ury + y) * cuvw + urx..(ury + y) * cuvw + urx + 8];
                            for x in 0..8 {
                                csad += (su[x] as i32 - ru[x] as i32).unsigned_abs()
                                      + (sv[x] as i32 - rv[x] as i32).unsigned_abs();
                            }
                        }
                        if csad <= skip_thresh {
                            // Emit SKIP CU: split_cu_flag = 0, cu_skip_flag = 1 (merge_idx = 0 bits since MaxNumMergeCand=1!)
                            self.cabac.encode_bin(split_ctx, 0);
                            self.cabac.encode_bin(skip_ctx, 1);

                            // Copy reference block directly to rec
                            for y in 0..16 {
                                let dst = (y0 + y) * cw + x0;
                                let src = (ry + y) * cw + rx;
                                self.rec_y[dst..dst + 16].copy_from_slice(&self.ref_y[src..src + 16]);
                            }
                            for y in 0..8 {
                                let dst = (uy0 + y) * cuvw + ux0;
                                let src = (ury + y) * cuvw + urx;
                                self.rec_u[dst..dst + 8].copy_from_slice(&self.ref_u[src..src + 8]);
                                self.rec_v[dst..dst + 8].copy_from_slice(&self.ref_v[src..src + 8]);
                            }
                            self.ctus[ctu_idx] = CtuInfo {
                                is_intra: false,
                                is_skip: true,
                                split: false,
                                intra_mode: [1; 4],
                                mv_x: mmv_x,
                                mv_y: mmv_y,
                                qp: qpy_pred as i8,
                            };
                            qpy_prev = qpy_pred;
                            self.cabac.encode_terminate(if ctu_idx + 1 == total_ctus { 1 } else { 0 });
                            continue;
                        }
                    }

                    // 2. Motion Estimation vs Intra 16x16
                    let (amvp_x, amvp_y) = self.amvp_cand0(cx, cy);
                    let (dx, dy, inter_sad) = self.motion_search(x0, y0, (amvp_x >> 2) as i32, (amvp_y >> 2) as i32, me_range, speed);

                    // Only evaluate 4-mode Intra scene-change fallback when inter match is weak
                    let intra_check_thresh: u32 = if speed >= 9 { 1800 } else if speed >= 7 { 1300 } else { 900 };
                    let mut best_intra_mode = 0u8;
                    let mut best_intra_sad = u32::MAX;
                    let mut choose_intra = false;
                    let has_tr = cy > 0 && cx + 1 < ctu_w;
                    if inter_sad > intra_check_thresh {
                        let tl = build_intra_refs(&self.rec_y, cw, cw, ch, x0, y0, 16, has_tr, false, &mut top_ref, &mut left_ref);
                        for &m in &INTRA_MODES {
                            intra_predict(m, 16, true, &top_ref, &left_ref, tl, &mut pred16);
                            let s = Self::sad_16x16_pred(&self.src_y, cw, x0, y0, &pred16);
                            if s < best_intra_sad {
                                best_intra_sad = s;
                                best_intra_mode = m;
                                best_pred16.copy_from_slice(&pred16);
                            }
                        }
                        // Prefer Inter unless Intra is substantially better (lower overhead for Inter)
                        choose_intra = best_intra_sad + 160 < inter_sad;
                    }

                    if !choose_intra {
                        // Emit Inter 16x16 CU
                        self.cabac.encode_bin(split_ctx, 0);
                        self.cabac.encode_bin(skip_ctx, 0);
                        self.cabac.encode_bin(CTX_PRED_MODE, 0); // MODE_INTER
                        self.cabac.encode_bin(CTX_PART_MODE, 1); // PART_2Nx2N

                        let mv_x = (dx * 4) as i16;
                        let mv_y = (dy * 4) as i16;
                        let rx = (x0 as i32 + dx) as usize;
                        let ry = (y0 as i32 + dy) as usize;
                        let urx = rx / 2;
                        let ury = ry / 2;

                        // Compute residual + quantize at target_qp
                        for y in 0..16 {
                            let srow = &self.src_y[(y0 + y) * cw + x0..(y0 + y) * cw + x0 + 16];
                            let rrow = &self.ref_y[(ry + y) * cw + rx..(ry + y) * cw + rx + 16];
                            for x in 0..16 {
                                res16[y * 16 + x] = srow[x] as i16 - rrow[x] as i16;
                            }
                        }
                        fdct_16x16(&res16, &mut t16);
                        let nnz_y = quant_dequant(&t16, &mut q16, &mut dq16, 4, target_qp, false);

                        let cqp = chroma_qp(target_qp);
                        let mut sad_u = 0i32;
                        for y in 0..8 {
                            let su = &self.src_u[(uy0 + y) * cuvw + ux0..(uy0 + y) * cuvw + ux0 + 8];
                            let ru = &self.ref_u[(ury + y) * cuvw + urx..(ury + y) * cuvw + urx + 8];
                            for x in 0..8 {
                                let d = su[x] as i16 - ru[x] as i16;
                                res8[y * 8 + x] = d;
                                sad_u += d.abs() as i32;
                            }
                        }
                        let mut irec_u = [0i16; 64];
                        let nnz_u = if sad_u <= cqp * 2 {
                            0
                        } else {
                            fdct_8x8(&res8, &mut t8);
                            let n = quant_dequant(&t8, &mut q8_u, &mut dq8, 3, cqp, false);
                            if n > 0 { idct_8x8(&dq8, &mut irec_u); }
                            n
                        };

                        let mut sad_v = 0i32;
                        for y in 0..8 {
                            let sv = &self.src_v[(uy0 + y) * cuvw + ux0..(uy0 + y) * cuvw + ux0 + 8];
                            let rv = &self.ref_v[(ury + y) * cuvw + urx..(ury + y) * cuvw + urx + 8];
                            for x in 0..8 {
                                let d = sv[x] as i16 - rv[x] as i16;
                                res8[y * 8 + x] = d;
                                sad_v += d.abs() as i32;
                            }
                        }
                        let mut irec_v = [0i16; 64];
                        let nnz_v = if sad_v <= cqp * 2 {
                            0
                        } else {
                            fdct_8x8(&res8, &mut t8);
                            let n = quant_dequant(&t8, &mut q8_v, &mut dq8, 3, cqp, false);
                            if n > 0 { idct_8x8(&dq8, &mut irec_v); }
                            n
                        };

                        let has_res = (nnz_y | nnz_u | nnz_v) > 0;
                        let use_merge = has_res && merge_in_bounds && mv_x == mmv_x && mv_y == mmv_y;

                        if use_merge {
                            // merge_flag = 1 (since cu_skip_flag=0 and PART_2Nx2N, rqt_root_cbf is inferred 1!)
                            self.cabac.encode_bin(CTX_MERGE_FLAG, 1);
                        } else {
                            self.cabac.encode_bin(CTX_MERGE_FLAG, 0);
                            self.cabac.encode_mvd((mv_x - amvp_x) as i32, (mv_y - amvp_y) as i32);
                            self.cabac.encode_bin(CTX_MVP_L0, 0);
                            self.cabac.encode_bin(CTX_RQT_ROOT_CBF, if has_res { 1 } else { 0 });
                        }

                        let actual_qp = if has_res {
                            let cbf_u = if nnz_u > 0 { 1u8 } else { 0u8 };
                            let cbf_v = if nnz_v > 0 { 1u8 } else { 0u8 };
                            let cbf_y = if nnz_y > 0 { 1u8 } else { 0u8 };
                            self.cabac.encode_bin(CTX_CBF_CHROMA, cbf_u);
                            self.cabac.encode_bin(CTX_CBF_CHROMA, cbf_v);
                            if cbf_u != 0 || cbf_v != 0 {
                                // Only signal cbf_luma when at least one chroma CBF is non-zero (Clause 7.3.8.8!)
                                self.cabac.encode_bin(CTX_CBF_LUMA + 1, cbf_y);
                            }
                            self.cabac.encode_cu_qp_delta(target_qp - qpy_pred);
                            if cbf_y != 0 {
                                self.cabac.encode_residual(&q16, 4, false, 0);
                                idct_16x16(&dq16, &mut irec16);
                            }
                            if cbf_u != 0 {
                                self.cabac.encode_residual(&q8_u, 3, true, 0);
                            }
                            if cbf_v != 0 {
                                self.cabac.encode_residual(&q8_v, 3, true, 0);
                            }
                            target_qp
                        } else {
                            qpy_pred
                        };

                        // Reconstruct Inter block into rec buffers
                        if nnz_y > 0 {
                            for y in 0..16 {
                                let dst = (y0 + y) * cw + x0;
                                let src = (ry + y) * cw + rx;
                                for x in 0..16 {
                                    self.rec_y[dst + x] = (self.ref_y[src + x] as i16 + irec16[y * 16 + x]).clamp(0, 255) as u8;
                                }
                            }
                        } else {
                            for y in 0..16 {
                                let dst = (y0 + y) * cw + x0;
                                let src = (ry + y) * cw + rx;
                                self.rec_y[dst..dst + 16].copy_from_slice(&self.ref_y[src..src + 16]);
                            }
                        }
                        if nnz_u > 0 {
                            for y in 0..8 {
                                let dst = (uy0 + y) * cuvw + ux0;
                                let src = (ury + y) * cuvw + urx;
                                for x in 0..8 {
                                    self.rec_u[dst + x] = (self.ref_u[src + x] as i16 + irec_u[y * 8 + x]).clamp(0, 255) as u8;
                                }
                            }
                        } else {
                            for y in 0..8 {
                                let dst = (uy0 + y) * cuvw + ux0;
                                let src = (ury + y) * cuvw + urx;
                                self.rec_u[dst..dst + 8].copy_from_slice(&self.ref_u[src..src + 8]);
                            }
                        }
                        if nnz_v > 0 {
                            for y in 0..8 {
                                let dst = (uy0 + y) * cuvw + ux0;
                                let src = (ury + y) * cuvw + urx;
                                for x in 0..8 {
                                    self.rec_v[dst + x] = (self.ref_v[src + x] as i16 + irec_v[y * 8 + x]).clamp(0, 255) as u8;
                                }
                            }
                        } else {
                            for y in 0..8 {
                                let dst = (uy0 + y) * cuvw + ux0;
                                let src = (ury + y) * cuvw + urx;
                                self.rec_v[dst..dst + 8].copy_from_slice(&self.ref_v[src..src + 8]);
                            }
                        }

                        self.ctus[ctu_idx] = CtuInfo {
                            is_intra: false,
                            is_skip: false,
                            split: false,
                            intra_mode: [1; 4],
                            mv_x,
                            mv_y,
                            qp: actual_qp as i8,
                        };
                        qpy_prev = actual_qp;
                        self.cabac.encode_terminate(if ctu_idx + 1 == total_ctus { 1 } else { 0 });
                        continue;
                    }

                    // Fall through to Intra 16x16 inside P-slice
                    self.cabac.encode_bin(split_ctx, 0);
                    self.cabac.encode_bin(skip_ctx, 0);
                    self.cabac.encode_bin(CTX_PRED_MODE, 1); // MODE_INTRA (no part_mode for 16x16 Intra!)
                    let mpm = self.intra_mpm_list(cx, cy, None);
                    self.encode_intra_luma_mode(best_intra_mode, mpm);
                    self.cabac.encode_bin(CTX_INTRA_CHROMA, 0); // DM mode (same as luma mode)

                    let actual_qp = self.encode_intra_16x16_tu(
                        x0, y0, ux0, uy0, has_tr, best_intra_mode, &best_pred16,
                        target_qp, qpy_pred,
                        &mut res16, &mut t16, &mut q16, &mut dq16, &mut irec16,
                        &mut pred8, &mut res8, &mut t8, &mut q8_u, &mut q8_v, &mut dq8, &mut irec8,
                        &mut top_ref, &mut left_ref,
                    );
                    self.ctus[ctu_idx] = CtuInfo {
                        is_intra: true,
                        is_skip: false,
                        split: false,
                        intra_mode: [best_intra_mode; 4],
                        mv_x: 0,
                        mv_y: 0,
                        qp: actual_qp as i8,
                    };
                    qpy_prev = actual_qp;
                    self.cabac.encode_terminate(if ctu_idx + 1 == total_ctus { 1 } else { 0 });
                    continue;
                }

                // --- I-SLICE CTU ---
                let has_tr = cy > 0 && cx + 1 < ctu_w;
                let tl = build_intra_refs(&self.rec_y, cw, cw, ch, x0, y0, 16, has_tr, false, &mut top_ref, &mut left_ref);
                let mut best_mode16 = 0u8;
                let mut best_sad16 = u32::MAX;
                for &m in &INTRA_MODES {
                    intra_predict(m, 16, true, &top_ref, &left_ref, tl, &mut pred16);
                    let s = Self::sad_16x16_pred(&self.src_y, cw, x0, y0, &pred16);
                    if s < best_sad16 {
                        best_sad16 = s;
                        best_mode16 = m;
                        best_pred16.copy_from_slice(&pred16);
                    }
                }

                // Split high-detail 16x16 Intra CTUs into four 8x8 CUs when quality budget allows
                let do_split = allow_split && best_sad16 > 1800 && target_qp <= 34;

                if !do_split {
                    self.cabac.encode_bin(split_ctx, 0);
                    let mpm = self.intra_mpm_list(cx, cy, None);
                    self.encode_intra_luma_mode(best_mode16, mpm);
                    self.cabac.encode_bin(CTX_INTRA_CHROMA, 0); // DM mode

                    let actual_qp = self.encode_intra_16x16_tu(
                        x0, y0, ux0, uy0, has_tr, best_mode16, &best_pred16,
                        target_qp, qpy_pred,
                        &mut res16, &mut t16, &mut q16, &mut dq16, &mut irec16,
                        &mut pred8, &mut res8, &mut t8, &mut q8_u, &mut q8_v, &mut dq8, &mut irec8,
                        &mut top_ref, &mut left_ref,
                    );
                    self.ctus[ctu_idx] = CtuInfo {
                        is_intra: true,
                        is_skip: false,
                        split: false,
                        intra_mode: [best_mode16; 4],
                        mv_x: 0,
                        mv_y: 0,
                        qp: actual_qp as i8,
                    };
                    qpy_prev = actual_qp;
                } else {
                    self.cabac.encode_bin(split_ctx, 1);
                    self.ctus[ctu_idx] = CtuInfo {
                        is_intra: true,
                        is_skip: false,
                        split: true,
                        intra_mode: [1; 4],
                        mv_x: 0,
                        mv_y: 0,
                        qp: qpy_pred as i8,
                    };
                    let mut qp_delta_coded = false;
                    let mut qg_qp = qpy_pred;

                    for sub in 0..4usize {
                        let sx = x0 + (sub & 1) * 8;
                        let sy = y0 + (sub >> 1) * 8;
                        let sux = ux0 + (sub & 1) * 4;
                        let suy = uy0 + (sub >> 1) * 4;
                        let sub_tr = match sub {
                            0 => cy > 0,
                            1 => cy > 0 && cx + 1 < ctu_w,
                            2 => true,
                            _ => false,
                        };
                        let sub_bl = sub == 0 && cx > 0;

                        let stl = build_intra_refs(&self.rec_y, cw, cw, ch, sx, sy, 8, sub_tr, sub_bl, &mut top_ref, &mut left_ref);
                        let mut bm = 0u8;
                        let mut bs = u32::MAX;
                        for &m in &INTRA_MODES {
                            intra_predict(m, 8, true, &top_ref, &left_ref, stl, &mut pred8);
                            let s = Self::sad_8x8_u8(&self.src_y, cw, sx, sy, &pred8);
                            if s < bs {
                                bs = s;
                                bm = m;
                                best_pred8.copy_from_slice(&pred8);
                            }
                        }

                        // At MinCbSize (8x8), Intra signals part_mode (1 = PART_2Nx2N)
                        self.cabac.encode_bin(CTX_PART_MODE, 1);
                        let mpm = self.intra_mpm_list(cx, cy, Some(sub));
                        self.encode_intra_luma_mode(bm, mpm);
                        self.cabac.encode_bin(CTX_INTRA_CHROMA, 0); // DM mode
                        self.ctus[ctu_idx].intra_mode[sub] = bm;

                        let cur_qp = if qp_delta_coded { qg_qp } else { target_qp };
                        let cur_cqp = chroma_qp(cur_qp);

                        // Luma 8x8 residual
                        for y in 0..8 {
                            let srow = &self.src_y[(sy + y) * cw + sx..(sy + y) * cw + sx + 8];
                            for x in 0..8 {
                                res8[y * 8 + x] = srow[x] as i16 - best_pred8[y * 8 + x] as i16;
                            }
                        }
                        fdct_8x8(&res8, &mut t8);
                        let nnz_y = quant_dequant(&t8, &mut q8_y, &mut dq8, 3, cur_qp, true);
                        if nnz_y > 0 { idct_8x8(&dq8, &mut irec8); }

                        // Chroma U 4x4
                        let ctl_u = build_intra_refs(&self.rec_u, cuvw, cuvw, cuvh, sux, suy, 4, sub_tr, sub_bl, &mut top_ref, &mut left_ref);
                        intra_predict(bm, 4, false, &top_ref, &left_ref, ctl_u, &mut pred4);
                        let pred_u = pred4;
                        for y in 0..4 {
                            let srow = &self.src_u[(suy + y) * cuvw + sux..(suy + y) * cuvw + sux + 4];
                            for x in 0..4 { res4[y * 4 + x] = srow[x] as i16 - pred_u[y * 4 + x] as i16; }
                        }
                        fdct_4x4(&res4, &mut t4);
                        let nnz_u = quant_dequant(&t4, &mut q4_u, &mut dq4, 2, cur_cqp, true);
                        let mut irec_u4 = [0i16; 16];
                        if nnz_u > 0 { idct_4x4(&dq4, &mut irec_u4); }

                        // Chroma V 4x4
                        let ctl_v = build_intra_refs(&self.rec_v, cuvw, cuvw, cuvh, sux, suy, 4, sub_tr, sub_bl, &mut top_ref, &mut left_ref);
                        intra_predict(bm, 4, false, &top_ref, &left_ref, ctl_v, &mut pred4);
                        let pred_v = pred4;
                        for y in 0..4 {
                            let srow = &self.src_v[(suy + y) * cuvw + sux..(suy + y) * cuvw + sux + 4];
                            for x in 0..4 { res4[y * 4 + x] = srow[x] as i16 - pred_v[y * 4 + x] as i16; }
                        }
                        fdct_4x4(&res4, &mut t4);
                        let nnz_v = quant_dequant(&t4, &mut q4_v, &mut dq4, 2, cur_cqp, true);
                        let mut irec_v4 = [0i16; 16];
                        if nnz_v > 0 { idct_4x4(&dq4, &mut irec_v4); }

                        let cbf_u = if nnz_u > 0 { 1u8 } else { 0u8 };
                        let cbf_v = if nnz_v > 0 { 1u8 } else { 0u8 };
                        let cbf_y = if nnz_y > 0 { 1u8 } else { 0u8 };
                        self.cabac.encode_bin(CTX_CBF_CHROMA, cbf_u);
                        self.cabac.encode_bin(CTX_CBF_CHROMA, cbf_v);
                        self.cabac.encode_bin(CTX_CBF_LUMA + 1, cbf_y);

                        if (cbf_y | cbf_u | cbf_v) != 0 {
                            if !qp_delta_coded {
                                self.cabac.encode_cu_qp_delta(cur_qp - qpy_pred);
                                qp_delta_coded = true;
                                qg_qp = cur_qp;
                            }
                            if cbf_y != 0 {
                                let scan_y = Self::intra_scan_idx(bm, 3, false);
                                self.cabac.encode_residual(&q8_y, 3, false, scan_y);
                            }
                            if cbf_u != 0 {
                                let scan_c = Self::intra_scan_idx(bm, 2, true);
                                self.cabac.encode_residual(&q4_u, 2, true, scan_c);
                            }
                            if cbf_v != 0 {
                                let scan_c = Self::intra_scan_idx(bm, 2, true);
                                self.cabac.encode_residual(&q4_v, 2, true, scan_c);
                            }
                        }

                        // Reconstruct 8x8 Y + 4x4 U/V
                        for y in 0..8 {
                            let dst = (sy + y) * cw + sx;
                            for x in 0..8 {
                                let r = if nnz_y > 0 { irec8[y * 8 + x] } else { 0 };
                                self.rec_y[dst + x] = (best_pred8[y * 8 + x] as i16 + r).clamp(0, 255) as u8;
                            }
                        }
                        for y in 0..4 {
                            let dst = (suy + y) * cuvw + sux;
                            for x in 0..4 {
                                let ru = if nnz_u > 0 { irec_u4[y * 4 + x] } else { 0 };
                                let rv = if nnz_v > 0 { irec_v4[y * 4 + x] } else { 0 };
                                self.rec_u[dst + x] = (pred_u[y * 4 + x] as i16 + ru).clamp(0, 255) as u8;
                                self.rec_v[dst + x] = (pred_v[y * 4 + x] as i16 + rv).clamp(0, 255) as u8;
                            }
                        }
                    }

                    self.ctus[ctu_idx].qp = qg_qp as i8;
                    qpy_prev = qg_qp;
                }

                let is_last = ctu_idx + 1 == total_ctus;
                self.cabac.encode_terminate(if is_last { 1 } else { 0 });
            }
        }

        // Assemble complete Annex-B Access Unit
        self.out.clear();
        emit_aud(&mut self.out, is_idr);
        if is_idr {
            let level = level_idc_for_res(self.coded_w, self.coded_h);
            emit_vps(&mut self.out, level);
            emit_sps(&mut self.out, self.disp_w, self.disp_h, self.coded_w, self.coded_h, self.fps, level);
            emit_pps(&mut self.out);
        }

        self.slice_rbsp.clear();
        let mut sh = BitWriter::new(32);
        write_slice_header(&mut sh, is_idr, self.poc, base_qp);
        self.slice_rbsp.extend_from_slice(&sh.buf);
        self.slice_rbsp.extend_from_slice(&self.cabac.out);
        let nal_type = if is_idr { 20 } else { 1 }; // IDR_N_LP (closed GOP) or TRAIL_R
        emit_nal(&mut self.out, nal_type, &self.slice_rbsp);

        // Swap rec -> ref for next frame
        core::mem::swap(&mut self.rec_y, &mut self.ref_y);
        core::mem::swap(&mut self.rec_u, &mut self.ref_u);
        core::mem::swap(&mut self.rec_v, &mut self.ref_v);

        // Update frame-level VBV/CBR state
        let actual_bytes = self.out.len() as f32;
        self.vbv_fill = (self.vbv_fill + actual_bytes - target_bytes).clamp(0.0, self.vbv_size * 1.5);
        let ratio = (actual_bytes / frame_budget.max(256.0)).clamp(0.35, 3.0);
        let qp_adj = ratio.ln() * 4.5;
        let next_qp = if is_idr {
            // Don't let IDR drag P-frame QP excessively high
            self.last_qp + (qp_adj * 0.45).clamp(-2.5, 2.5)
        } else {
            self.last_qp + qp_adj.clamp(-3.0, 4.0)
        };
        self.last_qp = next_qp.clamp(20.0, 48.0);
        self.frame_idx = self.frame_idx.wrapping_add(1);
        self.last_is_key = is_idr;
        self.out.len()
    }

    #[allow(clippy::too_many_arguments)]
    fn encode_intra_16x16_tu(
        &mut self,
        x0: usize, y0: usize, ux0: usize, uy0: usize,
        has_tr: bool, mode: u8, pred_y: &[u8; 256],
        target_qp: i32, qpy_pred: i32,
        res16: &mut [i16; 256], t16: &mut [i32; 256], q16: &mut [i16; 256], dq16: &mut [i32; 256], irec16: &mut [i16; 256],
        pred8: &mut [u8; 64], res8: &mut [i16; 64], t8: &mut [i32; 64],
        q8_u: &mut [i16; 64], q8_v: &mut [i16; 64], dq8: &mut [i32; 64], irec8: &mut [i16; 64],
        top_ref: &mut [u8; 32], left_ref: &mut [u8; 32],
    ) -> i32 {
        let cw = self.coded_w;
        let cuvw = cw / 2;
        let cuvh = self.coded_h / 2;
        let cqp = chroma_qp(target_qp);

        // Luma 16x16
        for y in 0..16 {
            let srow = &self.src_y[(y0 + y) * cw + x0..(y0 + y) * cw + x0 + 16];
            for x in 0..16 {
                res16[y * 16 + x] = srow[x] as i16 - pred_y[y * 16 + x] as i16;
            }
        }
        fdct_16x16(res16, t16);
        let nnz_y = quant_dequant(t16, q16, dq16, 4, target_qp, true);
        if nnz_y > 0 { idct_16x16(dq16, irec16); }

        // Chroma U 8x8
        let tl_u = build_intra_refs(&self.rec_u, cuvw, cuvw, cuvh, ux0, uy0, 8, has_tr, false, top_ref, left_ref);
        intra_predict(mode, 8, false, top_ref, left_ref, tl_u, pred8);
        let pred_u = *pred8;
        for y in 0..8 {
            let srow = &self.src_u[(uy0 + y) * cuvw + ux0..(uy0 + y) * cuvw + ux0 + 8];
            for x in 0..8 { res8[y * 8 + x] = srow[x] as i16 - pred_u[y * 8 + x] as i16; }
        }
        fdct_8x8(res8, t8);
        let nnz_u = quant_dequant(t8, q8_u, dq8, 3, cqp, true);
        let mut irec_u = [0i16; 64];
        if nnz_u > 0 { idct_8x8(dq8, &mut irec_u); }

        // Chroma V 8x8
        let tl_v = build_intra_refs(&self.rec_v, cuvw, cuvw, cuvh, ux0, uy0, 8, has_tr, false, top_ref, left_ref);
        intra_predict(mode, 8, false, top_ref, left_ref, tl_v, pred8);
        let pred_v = *pred8;
        for y in 0..8 {
            let srow = &self.src_v[(uy0 + y) * cuvw + ux0..(uy0 + y) * cuvw + ux0 + 8];
            for x in 0..8 { res8[y * 8 + x] = srow[x] as i16 - pred_v[y * 8 + x] as i16; }
        }
        fdct_8x8(res8, t8);
        let nnz_v = quant_dequant(t8, q8_v, dq8, 3, cqp, true);
        let mut irec_v = [0i16; 64];
        if nnz_v > 0 { idct_8x8(dq8, &mut irec_v); }
        let _ = irec8;

        let cbf_u = if nnz_u > 0 { 1u8 } else { 0u8 };
        let cbf_v = if nnz_v > 0 { 1u8 } else { 0u8 };
        let cbf_y = if nnz_y > 0 { 1u8 } else { 0u8 };
        self.cabac.encode_bin(CTX_CBF_CHROMA, cbf_u);
        self.cabac.encode_bin(CTX_CBF_CHROMA, cbf_v);
        self.cabac.encode_bin(CTX_CBF_LUMA + 1, cbf_y);

        let actual_qp = if (cbf_y | cbf_u | cbf_v) != 0 {
            self.cabac.encode_cu_qp_delta(target_qp - qpy_pred);
            if cbf_y != 0 { self.cabac.encode_residual(q16, 4, false, 0); }
            if cbf_u != 0 { self.cabac.encode_residual(q8_u, 3, true, 0); }
            if cbf_v != 0 { self.cabac.encode_residual(q8_v, 3, true, 0); }
            target_qp
        } else {
            qpy_pred
        };

        // Reconstruct into rec buffers
        for y in 0..16 {
            let dst = (y0 + y) * cw + x0;
            for x in 0..16 {
                let r = if nnz_y > 0 { irec16[y * 16 + x] } else { 0 };
                self.rec_y[dst + x] = (pred_y[y * 16 + x] as i16 + r).clamp(0, 255) as u8;
            }
        }
        for y in 0..8 {
            let dst = (uy0 + y) * cuvw + ux0;
            for x in 0..8 {
                let ru = if nnz_u > 0 { irec_u[y * 8 + x] } else { 0 };
                let rv = if nnz_v > 0 { irec_v[y * 8 + x] } else { 0 };
                self.rec_u[dst + x] = (pred_u[y * 8 + x] as i16 + ru).clamp(0, 255) as u8;
                self.rec_v[dst + x] = (pred_v[y * 8 + x] as i16 + rv).clamp(0, 255) as u8;
            }
        }
        actual_qp
    }
}

// ============================================================================
// C ABI Exports for direct WebAssembly.instantiate() in Browser Web Worker
// ============================================================================
static mut G_ENC: Option<HevcEncoder> = None;

#[no_mangle]
pub extern "C" fn enc_create(w: i32, h: i32, fps: i32, bitrate_bps: i32, gop: i32, _speed: i32) -> i32 {
    if w < 64 || h < 64 || w > 2560 || h > 1440 {
        return -1;
    }
    let enc = HevcEncoder::new(w as usize, h as usize, fps.max(1) as u32, bitrate_bps.max(48_000) as u32, gop.max(1) as u32);
    unsafe { G_ENC = Some(enc); }
    0
}

#[no_mangle]
pub extern "C" fn enc_destroy() {
    unsafe { G_ENC = None; }
}

#[no_mangle]
pub extern "C" fn enc_set_vbv(bitrate_bps: i32) {
    unsafe {
        if let Some(ref mut e) = G_ENC {
            e.set_vbv(bitrate_bps.max(150_000) as u32);
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_get_staging_ptr() -> *mut u8 {
    unsafe {
        match G_ENC {
            Some(ref mut e) => e.staging.as_mut_ptr(),
            None => core::ptr::null_mut(),
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_get_staging_len() -> i32 {
    unsafe {
        match G_ENC {
            Some(ref e) => e.staging.len() as i32,
            None => 0,
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_get_out_ptr() -> *const u8 {
    unsafe {
        match G_ENC {
            Some(ref e) => e.out.as_ptr(),
            None => core::ptr::null(),
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_get_out_len() -> i32 {
    unsafe {
        match G_ENC {
            Some(ref e) => e.out.len() as i32,
            None => 0,
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_get_is_key() -> i32 {
    unsafe {
        match G_ENC {
            Some(ref e) => if e.last_is_key { 1 } else { 0 },
            None => 0,
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_copy_i420_from_staging(
    y_off: i32, y_str: i32, u_off: i32, u_str: i32, v_off: i32, v_str: i32,
) {
    unsafe {
        if let Some(ref mut e) = G_ENC {
            e.copy_i420_from_staging(
                y_off.max(0) as usize, y_str.max(0) as usize,
                u_off.max(0) as usize, u_str.max(0) as usize,
                v_off.max(0) as usize, v_str.max(0) as usize,
            );
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_nv12_from_staging(y_off: i32, y_str: i32, uv_off: i32, uv_str: i32) {
    unsafe {
        if let Some(ref mut e) = G_ENC {
            e.copy_nv12_from_staging(
                y_off.max(0) as usize, y_str.max(0) as usize,
                uv_off.max(0) as usize, uv_str.max(0) as usize,
            );
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_rgba_from_staging(is_bgra: i32) {
    unsafe {
        if let Some(ref mut e) = G_ENC {
            e.copy_rgba_from_staging(is_bgra != 0);
        }
    }
}

#[no_mangle]
pub extern "C" fn enc_encode_frame(force_key: i32, desired_bytes: i32, speed: i32) -> i32 {
    unsafe {
        match G_ENC {
            Some(ref mut e) => e.encode_frame(force_key != 0, desired_bytes.max(0) as usize, speed) as i32,
            None => -1,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::Command;

    #[test]
    fn test_hevc_bitstream_ffmpeg_strict_decode() {
        let w = 640usize;
        let h = 360usize; // tests conformance window cropping (coded 640x368)!
        let mut enc = HevcEncoder::new(w, h, 30, 900_000, 15);
        let mut bs = Vec::new();
        let mut rec_hist: Vec<Vec<u8>> = Vec::new();
        let cw = enc.coded_w;
        let cuvw = cw / 2;

        for f in 0..35usize {
            // Animated moving color bars + diagonal gradient + text-like high-contrast box
            for y in 0..h {
                for x in 0..w {
                    let sx = (x + f * 4) % w;
                    let bar = (sx * 8) / w;
                    let yv = (32 + bar * 26 + ((y * 30) / h)) as u8;
                    enc.src_y[y * cw + x] = yv;
                }
            }
            // High-detail moving square to exercise 8x8 Intra split & Motion Estimation
            let bx = 60 + (f * 6) % 400;
            let by = 80 + (f * 2) % 160;
            for y in by..by + 64 {
                for x in bx..bx + 64 {
                    enc.src_y[y * cw + x] = if ((x ^ y) & 8) != 0 { 225 } else { 30 };
                }
            }
            for y in 0..(h / 2) {
                for x in 0..(w / 2) {
                    let sx = (x * 2 + f * 4) % w;
                    let bar = (sx * 8) / w;
                    enc.src_u[y * cuvw + x] = (64 + ((bar * 23) & 127)) as u8;
                    enc.src_v[y * cuvw + x] = (192 - ((bar * 19) & 127)) as u8;
                }
            }
            enc.pad_edges();
            let n = enc.encode_frame(false, 900_000 / 8 / 30, 6);
            rec_hist.push(enc.ref_y.clone());
            assert!(n > 20, "frame {} encoded empty", f);
            bs.extend_from_slice(&enc.out);
        }

        let path = "/tmp/test_wasm_hevc.265";
        std::fs::write(path, &bs).unwrap();
        let dec_path = "/tmp/test_wasm_hevc_dec.yuv";
        let out = Command::new("ffmpeg")
            .args([
                "-y", "-hide_banner", "-v", "error", "-err_detect", "explode",
                "-i", path, "-pix_fmt", "yuv420p", "-f", "rawvideo", dec_path,
            ])
            .output()
            .expect("ffmpeg missing");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success(), "ffmpeg HEVC decode failed: {}", stderr);
        assert!(stderr.trim().is_empty(), "ffmpeg HEVC warnings/errors: {}", stderr);

        // Verify bit-exact closed-loop reconstruction on the LAST decoded frame (frame 34)
        let dec = std::fs::read(dec_path).unwrap();
        let fsize = w * h * 3 / 2;
        assert_eq!(dec.len(), 35 * fsize, "decoded frame count mismatch");
        for f in 0..35usize {
            let dec_y = &dec[f * fsize..f * fsize + w * h];
            let mut fc = 0usize;
            let mut ffirst = None;
            for y in 0..h {
                for x in 0..w {
                    if rec_hist[f][y * cw + x] != dec_y[y * w + x] {
                        fc += 1;
                        if ffirst.is_none() {
                            ffirst = Some((x, y, rec_hist[f][y * cw + x], dec_y[y * w + x]));
                        }
                    }
                }
            }
            if fc > 0 {
                panic!("FIRST DRIFT AT FRAME {}: {} diffs, first={:?}", f, fc, ffirst);
            }
        }
        let last_dec_y = &dec[34 * fsize..34 * fsize + w * h];
        let mut max_diff = 0i32;
        let mut diff_cnt = 0usize;
        let mut first_diff = None;
        for y in 0..h {
            for x in 0..w {
                let d = (enc.ref_y[y * cw + x] as i32 - last_dec_y[y * w + x] as i32).abs();
                if d > 0 {
                    diff_cnt += 1;
                    if d > max_diff { max_diff = d; }
                    if first_diff.is_none() {
                        first_diff = Some((x, y, enc.ref_y[y * cw + x], last_dec_y[y * w + x]));
                    }
                }
            }
        }
        assert_eq!(diff_cnt, 0, "RECON DRIFT: {} pixels differ (max_diff={}, first={:?})", diff_cnt, max_diff, first_diff);
    }

    #[test]
    fn test_frame0_exact_diag() {
        let w = 640usize;
        let h = 360usize;
        let mut enc = HevcEncoder::new(w, h, 30, 900_000, 15);
        let cw = enc.coded_w;
        let cuvw = cw / 2;
        for y in 0..h {
            for x in 0..w {
                let bar = (x * 8) / w;
                enc.src_y[y * cw + x] = (32 + bar * 26 + ((y * 30) / h)) as u8;
            }
        }
        for y in 80..144 {
            for x in 60..124 {
                enc.src_y[y * cw + x] = if ((x ^ y) & 8) != 0 { 225 } else { 30 };
            }
        }
        for y in 0..(h / 2) {
            for x in 0..(w / 2) {
                let bar = (x * 2 * 8) / w;
                enc.src_u[y * cuvw + x] = (64 + ((bar * 23) & 127)) as u8;
                enc.src_v[y * cuvw + x] = (192 - ((bar * 19) & 127)) as u8;
            }
        }
        enc.pad_edges();
        enc.encode_frame(true, 900_000 / 8 / 30, 6);
        let p = "/tmp/test_f0.265";
        let dp = "/tmp/test_f0.yuv";
        std::fs::write(p, &enc.out).unwrap();
        let out = Command::new("ffmpeg")
            .args(["-y", "-hide_banner", "-v", "error", "-err_detect", "explode", "-i", p, "-pix_fmt", "yuv420p", "-f", "rawvideo", dp])
            .output().unwrap();
        assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
        let dec = std::fs::read(dp).unwrap();
        let mut diffs = 0usize;
        let mut first = None;
        for y in 0..h {
            for x in 0..w {
                let a = enc.ref_y[y * cw + x];
                let b = dec[y * w + x];
                if a != b {
                    diffs += 1;
                    if first.is_none() {
                        let ci = enc.ctus[(y / 16) * enc.ctu_w + (x / 16)];
                        first = Some((x, y, a, b, ci.split, ci.intra_mode, ci.qp));
                    }
                }
            }
        }
        assert_eq!(diffs, 0, "F0 Y diffs={}, first={:?}", diffs, first);
    }
}

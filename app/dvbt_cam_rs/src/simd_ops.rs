// Portable runtime-dispatched SIMD kernels, CPU topology detection, and reusable
// zero-allocation frame buffer pools (zero external crates, baseline x86-64 safe).
//
// Never requires `-C target-cpu=native`: selects AVX2 / SSE4.2 at runtime via
// `is_x86_feature_detected!` with clean SSE2/scalar fallbacks for legacy CPUs
// and Intel 12th-14th Gen CPUs lacking AVX-512.

#[cfg(target_os = "linux")]
use std::collections::BTreeSet;
use std::sync::Mutex;
use std::thread;

#[derive(Clone, Copy, Debug)]
pub struct CpuTopology {
    pub logical_cores: i32,
    pub physical_cores: i32,
    pub single_node_phys_cores: i32,
    pub simd_label: &'static str,
}

pub fn detect_simd_label() -> &'static str {
    #[cfg(target_arch = "x86_64")]
    {
        if std::arch::is_x86_feature_detected!("avx512f") {
            return "AVX-512";
        }
        if std::arch::is_x86_feature_detected!("avx2") {
            return "AVX2";
        }
        if std::arch::is_x86_feature_detected!("sse4.2") {
            return "SSE4.2";
        }
        "SSE2"
    }
    #[cfg(target_arch = "aarch64")]
    {
        "NEON"
    }
    #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
    {
        "Scalar"
    }
}

/// Detect physical core count and single-NUMA/L3-cache physical cores to prevent
/// x264/x265 thread over-allocation (1.5x logical default) and cross-CCX/NUMA thrashing.
pub fn detect_cpu_topology() -> CpuTopology {
    let logical = thread::available_parallelism()
        .map(|n| n.get() as i32)
        .unwrap_or(4)
        .max(1);

    #[cfg(target_os = "linux")]
    let (phys, single_node) = {
        let mut all_phys: BTreeSet<(i32, i32)> = BTreeSet::new();
        let mut node0_phys: BTreeSet<(i32, i32)> = BTreeSet::new();
        if let Ok(rd) = std::fs::read_dir("/sys/devices/system/cpu") {
            for ent in rd.flatten() {
                let name = ent.file_name();
                let s = name.to_string_lossy();
                if !s.starts_with("cpu") || !s[3..].chars().all(|c| c.is_ascii_digit()) {
                    continue;
                }
                let topo = ent.path().join("topology");
                let pkg = std::fs::read_to_string(topo.join("physical_package_id"))
                    .ok()
                    .and_then(|v| v.trim().parse::<i32>().ok())
                    .unwrap_or(0);
                let core = match std::fs::read_to_string(topo.join("core_id"))
                    .ok()
                    .and_then(|v| v.trim().parse::<i32>().ok())
                {
                    Some(c) => c,
                    None => continue,
                };
                all_phys.insert((pkg, core));
                // Check NUMA node0 or package 0 (and L3 cache domain 0 when exposed)
                let on_node0 = pkg == 0
                    && (ent.path().join("node0").exists() || !ent.path().join("node1").exists());
                if on_node0 {
                    node0_phys.insert((pkg, core));
                }
            }
        }
        let p = if !all_phys.is_empty() {
            all_phys.len() as i32
        } else if logical >= 4 {
            (logical / 2).max(2)
        } else {
            logical
        };
        let sn = if !node0_phys.is_empty() {
            node0_phys.len() as i32
        } else {
            p
        };
        (p.max(1), sn.max(1))
    };

    #[cfg(not(target_os = "linux"))]
    let (phys, single_node) = {
        let p = if logical >= 4 { (logical / 2).max(2) } else { logical };
        (p.max(1), p.max(1))
    };

    CpuTopology {
        logical_cores: logical,
        physical_cores: phys,
        single_node_phys_cores: single_node,
        simd_label: detect_simd_label(),
    }
}

/// Reusable bounded frame/packet buffer pool to avoid per-frame allocator churn.
#[allow(dead_code)]
pub struct FrameBufPool {
    max_slots: usize,
    bufs: Mutex<Vec<Vec<u8>>>,
}

#[allow(dead_code)]
impl FrameBufPool {
    pub fn new(max_slots: usize) -> Self {
        Self {
            max_slots: max_slots.max(1),
            bufs: Mutex::new(Vec::with_capacity(max_slots.max(1))),
        }
    }

    /// Acquire a buffer of `len` bytes without redundant zero-filling when recycling
    /// an already-initialized slot (safe for frame/packet overwrite paths).
    pub fn acquire(&self, len: usize) -> Vec<u8> {
        if let Ok(mut g) = self.bufs.lock() {
            if let Some(pos) = g.iter().position(|b| b.len() >= len) {
                let mut v = g.swap_remove(pos);
                v.truncate(len);
                return v;
            }
            if let Some(pos) = g.iter().position(|b| b.capacity() >= len) {
                let mut v = g.swap_remove(pos);
                v.resize(len, 0);
                return v;
            }
        }
        vec![0u8; len]
    }

    pub fn release(&self, buf: Vec<u8>) {
        if buf.capacity() == 0 {
            return;
        }
        // Keep initialized length intact so the next acquire(len) avoids a multi-MB memset!
        if let Ok(mut g) = self.bufs.lock() {
            if g.len() < self.max_slots {
                g.push(buf);
            }
        }
    }
}

/// Portable runtime-dispatched NV12 interleaved UV -> planar I420 U/V de-interleave.
#[allow(dead_code)]
pub fn nv12_deinterleave_uv(uv_src: &[u8], u_dst: &mut [u8], v_dst: &mut [u8]) {
    let pairs = (uv_src.len() / 2).min(u_dst.len()).min(v_dst.len());
    #[cfg(target_arch = "x86_64")]
    {
        if pairs >= 16 && std::arch::is_x86_feature_detected!("avx2") {
            unsafe {
                nv12_deinterleave_uv_avx2(uv_src, u_dst, v_dst, pairs);
            }
            return;
        }
        if pairs >= 8 && std::arch::is_x86_feature_detected!("ssse3") {
            unsafe {
                nv12_deinterleave_uv_ssse3(uv_src, u_dst, v_dst, pairs);
            }
            return;
        }
    }
    nv12_deinterleave_uv_scalar(uv_src, u_dst, v_dst, pairs);
}

#[inline]
fn nv12_deinterleave_uv_scalar(uv_src: &[u8], u_dst: &mut [u8], v_dst: &mut [u8], pairs: usize) {
    for i in 0..pairs {
        u_dst[i] = uv_src[i * 2];
        v_dst[i] = uv_src[i * 2 + 1];
    }
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "ssse3")]
unsafe fn nv12_deinterleave_uv_ssse3(uv_src: &[u8], u_dst: &mut [u8], v_dst: &mut [u8], pairs: usize) {
    use std::arch::x86_64::*;
    let mask = _mm_setr_epi8(
        0, 2, 4, 6, 8, 10, 12, 14, // U bytes in low 8
        1, 3, 5, 7, 9, 11, 13, 15, // V bytes in high 8
    );
    let mut i = 0usize;
    while i + 8 <= pairs {
        let v = _mm_loadu_si128(uv_src.as_ptr().add(i * 2) as *const __m128i);
        let shuf = _mm_shuffle_epi8(v, mask);
        let lo = _mm_cvtsi128_si64(shuf) as u64;
        let hi = _mm_cvtsi128_si64(_mm_srli_si128(shuf, 8)) as u64;
        std::ptr::copy_nonoverlapping(&lo as *const u64 as *const u8, u_dst.as_mut_ptr().add(i), 8);
        std::ptr::copy_nonoverlapping(&hi as *const u64 as *const u8, v_dst.as_mut_ptr().add(i), 8);
        i += 8;
    }
    if i < pairs {
        nv12_deinterleave_uv_scalar(&uv_src[i * 2..], &mut u_dst[i..], &mut v_dst[i..], pairs - i);
    }
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
unsafe fn nv12_deinterleave_uv_avx2(uv_src: &[u8], u_dst: &mut [u8], v_dst: &mut [u8], pairs: usize) {
    use std::arch::x86_64::*;
    let mask = _mm256_setr_epi8(
        0, 2, 4, 6, 8, 10, 12, 14, 1, 3, 5, 7, 9, 11, 13, 15,
        0, 2, 4, 6, 8, 10, 12, 14, 1, 3, 5, 7, 9, 11, 13, 15,
    );
    let mut i = 0usize;
    while i + 16 <= pairs {
        let v = _mm256_loadu_si256(uv_src.as_ptr().add(i * 2) as *const __m256i);
        let shuf = _mm256_shuffle_epi8(v, mask);
        // Permute 64-bit lanes: [U0, V0, U1, V1] -> [U0, U1, V0, V1]
        let perm = _mm256_permute4x64_epi64(shuf, 0b11_01_10_00);
        let u128 = _mm256_castsi256_si128(perm);
        let v128 = _mm256_extracti128_si256(perm, 1);
        _mm_storeu_si128(u_dst.as_mut_ptr().add(i) as *mut __m128i, u128);
        _mm_storeu_si128(v_dst.as_mut_ptr().add(i) as *mut __m128i, v128);
        i += 16;
    }
    if i < pairs {
        nv12_deinterleave_uv_scalar(&uv_src[i * 2..], &mut u_dst[i..], &mut v_dst[i..], pairs - i);
    }
}

/// Portable runtime-dispatched BT.709 TV-range RGBA/BGRA -> YUV420p conversion.
#[allow(dead_code)]
pub fn rgba_to_yuv420_bt709(
    rgba: &[u8],
    w: usize,
    h: usize,
    y_out: &mut [u8],
    u_out: &mut [u8],
    v_out: &mut [u8],
    is_bgra: bool,
) {
    let cw = w / 2;
    let ch = h / 2;
    if rgba.len() < w * h * 4 || y_out.len() < w * h || u_out.len() < cw * ch || v_out.len() < cw * ch {
        return;
    }
    #[cfg(target_arch = "x86_64")]
    {
        if w >= 8 && std::arch::is_x86_feature_detected!("avx2") {
            unsafe {
                rgba_to_y_bt709_avx2(rgba, w, h, y_out, is_bgra);
            }
            rgba_to_uv_bt709_scalar(rgba, w, h, u_out, v_out, is_bgra);
            return;
        }
    }
    rgba_to_y_bt709_scalar(rgba, w, h, y_out, is_bgra);
    rgba_to_uv_bt709_scalar(rgba, w, h, u_out, v_out, is_bgra);
}

#[inline]
fn rgba_to_y_bt709_scalar(rgba: &[u8], w: usize, h: usize, y_out: &mut [u8], is_bgra: bool) {
    for y in 0..h {
        let row_s = y * w * 4;
        let row_y = y * w;
        for x in 0..w {
            let p = row_s + x * 4;
            let (r, g, b) = if is_bgra {
                (rgba[p + 2] as i32, rgba[p + 1] as i32, rgba[p] as i32)
            } else {
                (rgba[p] as i32, rgba[p + 1] as i32, rgba[p + 2] as i32)
            };
            let yv = ((47 * r + 157 * g + 16 * b + 128) >> 8) + 16;
            y_out[row_y + x] = yv.clamp(16, 235) as u8;
        }
    }
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
unsafe fn rgba_to_y_bt709_avx2(rgba: &[u8], w: usize, h: usize, y_out: &mut [u8], is_bgra: bool) {
    use std::arch::x86_64::*;
    // 8 pixels per iteration via unsigned u8->i16 widen + _mm256_madd_epi16 (157 fits cleanly in i16!)
    let coeffs = if is_bgra {
        _mm256_setr_epi16(16, 157, 47, 0, 16, 157, 47, 0, 16, 157, 47, 0, 16, 157, 47, 0)
    } else {
        _mm256_setr_epi16(47, 157, 16, 0, 47, 157, 16, 0, 47, 157, 16, 0, 47, 157, 16, 0)
    };
    let round128 = _mm256_set1_epi32(128);
    let bias16 = _mm256_set1_epi32(16);
    let lo16 = _mm256_set1_epi32(16);
    let hi235 = _mm256_set1_epi32(235);

    for y in 0..h {
        let row_s = y * w * 4;
        let row_y = y * w;
        let mut x = 0usize;
        while x + 8 <= w {
            // Pixels 0..3 and 4..7 (each 16 bytes -> 16 x i16)
            let p0 = _mm256_cvtepu8_epi16(_mm_loadu_si128(rgba.as_ptr().add(row_s + x * 4) as *const __m128i));
            let p1 = _mm256_cvtepu8_epi16(_mm_loadu_si128(rgba.as_ptr().add(row_s + x * 4 + 16) as *const __m128i));
            let m0 = _mm256_madd_epi16(p0, coeffs); // [RG0, BA0, RG1, BA1 | RG2, BA2, RG3, BA3]
            let m1 = _mm256_madd_epi16(p1, coeffs); // [RG4, BA4, RG5, BA5 | RG6, BA6, RG7, BA7]
            // hadd gives [s0, s1, s4, s5 | s2, s3, s6, s7] -> permute 64-bit lanes (0, 2, 1, 3) -> [s0..s7]
            let sum32 = _mm256_permute4x64_epi64(_mm256_hadd_epi32(m0, m1), 0b11_01_10_00);
            let y32 = _mm256_add_epi32(_mm256_srli_epi32(_mm256_add_epi32(sum32, round128), 8), bias16);
            let clamped = _mm256_min_epi32(_mm256_max_epi32(y32, lo16), hi235);
            let lo = _mm256_castsi256_si128(clamped);
            let hi = _mm256_extracti128_si256(clamped, 1);
            let p16 = _mm_packus_epi32(lo, hi);
            let p8 = _mm_packus_epi16(p16, p16);
            let out64 = _mm_cvtsi128_si64(p8) as u64;
            std::ptr::copy_nonoverlapping(&out64 as *const u64 as *const u8, y_out.as_mut_ptr().add(row_y + x), 8);
            x += 8;
        }
        while x < w {
            let p = row_s + x * 4;
            let (r, g, b) = if is_bgra {
                (rgba[p + 2] as i32, rgba[p + 1] as i32, rgba[p] as i32)
            } else {
                (rgba[p] as i32, rgba[p + 1] as i32, rgba[p + 2] as i32)
            };
            let yv = ((47 * r + 157 * g + 16 * b + 128) >> 8) + 16;
            y_out[row_y + x] = yv.clamp(16, 235) as u8;
            x += 1;
        }
    }
}

#[inline]
fn rgba_to_uv_bt709_scalar(rgba: &[u8], w: usize, h: usize, u_out: &mut [u8], v_out: &mut [u8], is_bgra: bool) {
    let cw = w / 2;
    for y in 0..(h / 2) {
        let s0 = (y * 2) * w * 4;
        let s1 = (y * 2 + 1) * w * 4;
        let row_uv = y * cw;
        for x in 0..cw {
            let p00 = s0 + (x * 2) * 4;
            let p01 = p00 + 4;
            let p10 = s1 + (x * 2) * 4;
            let p11 = p10 + 4;
            let (r, g, b) = if is_bgra {
                (
                    (rgba[p00 + 2] as i32 + rgba[p01 + 2] as i32 + rgba[p10 + 2] as i32 + rgba[p11 + 2] as i32 + 2) >> 2,
                    (rgba[p00 + 1] as i32 + rgba[p01 + 1] as i32 + rgba[p10 + 1] as i32 + rgba[p11 + 1] as i32 + 2) >> 2,
                    (rgba[p00] as i32 + rgba[p01] as i32 + rgba[p10] as i32 + rgba[p11] as i32 + 2) >> 2,
                )
            } else {
                (
                    (rgba[p00] as i32 + rgba[p01] as i32 + rgba[p10] as i32 + rgba[p11] as i32 + 2) >> 2,
                    (rgba[p00 + 1] as i32 + rgba[p01 + 1] as i32 + rgba[p10 + 1] as i32 + rgba[p11 + 1] as i32 + 2) >> 2,
                    (rgba[p00 + 2] as i32 + rgba[p01 + 2] as i32 + rgba[p10 + 2] as i32 + rgba[p11 + 2] as i32 + 2) >> 2,
                )
            };
            let u = ((-26 * r - 87 * g + 112 * b + 128) >> 8) + 128;
            let v = ((112 * r - 102 * g - 10 * b + 128) >> 8) + 128;
            u_out[row_uv + x] = u.clamp(16, 240) as u8;
            v_out[row_uv + x] = v.clamp(16, 240) as u8;
        }
    }
}

/// Fast runtime-dispatched green-ping ROI detector over RGB24 frames (AVX2 / SSE2 / scalar).
pub fn count_green_ping_rgb24_fast(rgb: &[u8], w: usize, h: usize) -> i32 {
    if rgb.len() < w * h * 3 || w < 64 || h < 48 {
        return 0;
    }
    let x0 = (w * 46) / 100;
    let y0 = (h * 22) / 100;
    #[cfg(target_arch = "x86_64")]
    {
        if std::arch::is_x86_feature_detected!("avx2") {
            return unsafe { count_green_ping_rgb24_avx2(rgb, w, h, x0, y0) };
        }
    }
    count_green_ping_rgb24_scalar(rgb, w, h, x0, y0)
}

#[inline]
fn count_green_ping_rgb24_scalar(rgb: &[u8], w: usize, h: usize, x0: usize, y0: usize) -> i32 {
    let mut hits = 0i32;
    for y in y0..h {
        let row = y * w * 3;
        for x in x0..w {
            let i = row + x * 3;
            let r = rgb[i] as i32;
            let g = rgb[i + 1] as i32;
            let b = rgb[i + 2] as i32;
            if g > 165 && (g - r) > 65 && (g - b) > 65 {
                hits += 1;
            }
        }
    }
    hits
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
unsafe fn count_green_ping_rgb24_avx2(rgb: &[u8], w: usize, h: usize, x0: usize, y0: usize) -> i32 {
    use std::arch::x86_64::*;
    let mut hits = 0i32;
    let v165 = _mm256_set1_epi16(165);
    let v65 = _mm256_set1_epi16(65);
    let mut r_tmp = [0i16; 16];
    let mut g_tmp = [0i16; 16];
    let mut b_tmp = [0i16; 16];

    for y in y0..h {
        let row = y * w * 3;
        let mut x = x0;
        while x + 16 <= w {
            let base = rgb.as_ptr().add(row + x * 3);
            for k in 0..16 {
                r_tmp[k] = *base.add(k * 3) as i16;
                g_tmp[k] = *base.add(k * 3 + 1) as i16;
                b_tmp[k] = *base.add(k * 3 + 2) as i16;
            }
            let vr = _mm256_loadu_si256(r_tmp.as_ptr() as *const __m256i);
            let vg = _mm256_loadu_si256(g_tmp.as_ptr() as *const __m256i);
            let vb = _mm256_loadu_si256(b_tmp.as_ptr() as *const __m256i);
            let c1 = _mm256_cmpgt_epi16(vg, v165);
            let c2 = _mm256_cmpgt_epi16(_mm256_sub_epi16(vg, vr), v65);
            let c3 = _mm256_cmpgt_epi16(_mm256_sub_epi16(vg, vb), v65);
            let mask = _mm256_movemask_epi8(_mm256_and_si256(c1, _mm256_and_si256(c2, c3))) as u32;
            hits += (mask.count_ones() >> 1) as i32;
            x += 16;
        }
        while x < w {
            let i = row + x * 3;
            let r = rgb[i] as i32;
            let g = rgb[i + 1] as i32;
            let b = rgb[i + 2] as i32;
            if g > 165 && (g - r) > 65 && (g - b) > 65 {
                hits += 1;
            }
            x += 1;
        }
    }
    hits
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_nv12_deinterleave_matches_scalar() {
        let mut src = vec![0u8; 258];
        for (i, b) in src.iter_mut().enumerate() {
            *b = ((i * 37 + 13) & 0xFF) as u8;
        }
        let mut u_fast = vec![0u8; 129];
        let mut v_fast = vec![0u8; 129];
        let mut u_ref = vec![0u8; 129];
        let mut v_ref = vec![0u8; 129];
        nv12_deinterleave_uv(&src, &mut u_fast, &mut v_fast);
        nv12_deinterleave_uv_scalar(&src, &mut u_ref, &mut v_ref, 129);
        assert_eq!(u_fast, u_ref);
        assert_eq!(v_fast, v_ref);
    }

    #[test]
    fn test_rgba_to_yuv_matches_scalar() {
        let (w, h) = (34usize, 16usize);
        let mut rgba = vec![0u8; w * h * 4];
        for (i, b) in rgba.iter_mut().enumerate() {
            *b = ((i * 53 + 7) & 0xFF) as u8;
        }
        for &is_bgra in &[false, true] {
            let (mut yf, mut uf, mut vf) = (vec![0u8; w * h], vec![0u8; (w / 2) * (h / 2)], vec![0u8; (w / 2) * (h / 2)]);
            let (mut yr, mut ur, mut vr) = (vec![0u8; w * h], vec![0u8; (w / 2) * (h / 2)], vec![0u8; (w / 2) * (h / 2)]);
            rgba_to_yuv420_bt709(&rgba, w, h, &mut yf, &mut uf, &mut vf, is_bgra);
            rgba_to_y_bt709_scalar(&rgba, w, h, &mut yr, is_bgra);
            rgba_to_uv_bt709_scalar(&rgba, w, h, &mut ur, &mut vr, is_bgra);
            assert_eq!(yf, yr);
            assert_eq!(uf, ur);
            assert_eq!(vf, vr);
        }
    }

    #[test]
    fn test_green_ping_matches_scalar() {
        let (w, h) = (96usize, 64usize);
        let mut rgb = vec![30u8; w * h * 3];
        for y in 20..50 {
            for x in 50..85 {
                let i = (y * w + x) * 3;
                rgb[i] = 20;
                rgb[i + 1] = 220;
                rgb[i + 2] = 40;
            }
        }
        let fast = count_green_ping_rgb24_fast(&rgb, w, h);
        let ref_v = count_green_ping_rgb24_scalar(&rgb, w, h, (w * 46) / 100, (h * 22) / 100);
        assert_eq!(fast, ref_v);
        assert!(fast > 500);
    }

    #[test]
    fn test_frame_buf_pool_reuse() {
        let pool = FrameBufPool::new(2);
        let b1 = pool.acquire(1024);
        let ptr1 = b1.as_ptr();
        pool.release(b1);
        let b2 = pool.acquire(1024);
        assert_eq!(b2.as_ptr(), ptr1);
    }
}

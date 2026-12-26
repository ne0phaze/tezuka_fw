// ITU-T H.265 / HEVC Exact Integer DCT2 (4x4, 8x8, 16x16), Quantization/Dequantization,
// and Intra Prediction (Planar=0, DC=1, Horizontal=10, Vertical=26)
// Accelerated with explicit Wasm SIMD128 (4-wide i32x4 DCT/IDCT & quant_dequant) on wasm32.

#[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
#[inline(always)]
unsafe fn wasm_transpose_4x4(
    r0: core::arch::wasm32::v128,
    r1: core::arch::wasm32::v128,
    r2: core::arch::wasm32::v128,
    r3: core::arch::wasm32::v128,
) -> (
    core::arch::wasm32::v128,
    core::arch::wasm32::v128,
    core::arch::wasm32::v128,
    core::arch::wasm32::v128,
) {
    use core::arch::wasm32::*;
    let t0 = i32x4_shuffle::<0, 1, 4, 5>(r0, r1);
    let t1 = i32x4_shuffle::<2, 3, 6, 7>(r0, r1);
    let t2 = i32x4_shuffle::<0, 1, 4, 5>(r2, r3);
    let t3 = i32x4_shuffle::<2, 3, 6, 7>(r2, r3);
    (
        i32x4_shuffle::<0, 2, 4, 6>(t0, t2),
        i32x4_shuffle::<1, 3, 5, 7>(t0, t2),
        i32x4_shuffle::<0, 2, 4, 6>(t1, t3),
        i32x4_shuffle::<1, 3, 5, 7>(t1, t3),
    )
}

#[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
#[inline(always)]
unsafe fn wasm_fdct8_4wide(a: [core::arch::wasm32::v128; 8], add: i32, shift: u32) -> [core::arch::wasm32::v128; 8] {
    use core::arch::wasm32::*;
    let e0 = i32x4_add(a[0], a[7]); let o0 = i32x4_sub(a[0], a[7]);
    let e1 = i32x4_add(a[1], a[6]); let o1 = i32x4_sub(a[1], a[6]);
    let e2 = i32x4_add(a[2], a[5]); let o2 = i32x4_sub(a[2], a[5]);
    let e3 = i32x4_add(a[3], a[4]); let o3 = i32x4_sub(a[3], a[4]);

    let ee0 = i32x4_add(e0, e3); let eo0 = i32x4_sub(e0, e3);
    let ee1 = i32x4_add(e1, e2); let eo1 = i32x4_sub(e1, e2);

    let vadd = i32x4_splat(add);
    let c64 = i32x4_splat(64); let c83 = i32x4_splat(83); let c36 = i32x4_splat(36);
    let c89 = i32x4_splat(89); let c75 = i32x4_splat(75); let c50 = i32x4_splat(50); let c18 = i32x4_splat(18);

    let y0 = i32x4_shr(i32x4_add(i32x4_mul(c64, i32x4_add(ee0, ee1)), vadd), shift);
    let y4 = i32x4_shr(i32x4_add(i32x4_mul(c64, i32x4_sub(ee0, ee1)), vadd), shift);
    let y2 = i32x4_shr(i32x4_add(i32x4_add(i32x4_mul(c83, eo0), i32x4_mul(c36, eo1)), vadd), shift);
    let y6 = i32x4_shr(i32x4_add(i32x4_sub(i32x4_mul(c36, eo0), i32x4_mul(c83, eo1)), vadd), shift);

    let y1 = i32x4_shr(i32x4_add(i32x4_add(i32x4_add(i32x4_mul(c89, o0), i32x4_mul(c75, o1)), i32x4_add(i32x4_mul(c50, o2), i32x4_mul(c18, o3))), vadd), shift);
    let y3 = i32x4_shr(i32x4_add(i32x4_sub(i32x4_sub(i32x4_mul(c75, o0), i32x4_mul(c18, o1)), i32x4_add(i32x4_mul(c89, o2), i32x4_mul(c50, o3))), vadd), shift);
    let y5 = i32x4_shr(i32x4_add(i32x4_add(i32x4_sub(i32x4_mul(c50, o0), i32x4_mul(c89, o1)), i32x4_add(i32x4_mul(c18, o2), i32x4_mul(c75, o3))), vadd), shift);
    let y7 = i32x4_shr(i32x4_add(i32x4_sub(i32x4_sub(i32x4_mul(c18, o0), i32x4_mul(c50, o1)), i32x4_sub(i32x4_mul(c89, o3), i32x4_mul(c75, o2))), vadd), shift);

    [y0, y1, y2, y3, y4, y5, y6, y7]
}

#[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
#[inline(always)]
unsafe fn wasm_idct8_4wide(c: [core::arch::wasm32::v128; 8], add: i32, shift: u32) -> [core::arch::wasm32::v128; 8] {
    use core::arch::wasm32::*;
    let vadd = i32x4_splat(add);
    let vmin = i32x4_splat(-32768);
    let vmax = i32x4_splat(32767);
    let c64 = i32x4_splat(64); let c83 = i32x4_splat(83); let c36 = i32x4_splat(36);
    let c89 = i32x4_splat(89); let c75 = i32x4_splat(75); let c50 = i32x4_splat(50); let c18 = i32x4_splat(18);

    let t0 = i32x4_mul(c64, c[0]); let t4 = i32x4_mul(c64, c[4]);
    let ee0 = i32x4_add(t0, t4); let ee1 = i32x4_sub(t0, t4);
    let eo0 = i32x4_add(i32x4_mul(c83, c[2]), i32x4_mul(c36, c[6]));
    let eo1 = i32x4_sub(i32x4_mul(c36, c[2]), i32x4_mul(c83, c[6]));
    let e0 = i32x4_add(ee0, eo0); let e1 = i32x4_add(ee1, eo1);
    let e2 = i32x4_sub(ee1, eo1); let e3 = i32x4_sub(ee0, eo0);

    let o0 = i32x4_add(i32x4_add(i32x4_mul(c89, c[1]), i32x4_mul(c75, c[3])), i32x4_add(i32x4_mul(c50, c[5]), i32x4_mul(c18, c[7])));
    let o1 = i32x4_sub(i32x4_sub(i32x4_mul(c75, c[1]), i32x4_mul(c18, c[3])), i32x4_add(i32x4_mul(c89, c[5]), i32x4_mul(c50, c[7])));
    let o2 = i32x4_add(i32x4_sub(i32x4_mul(c50, c[1]), i32x4_mul(c89, c[3])), i32x4_add(i32x4_mul(c18, c[5]), i32x4_mul(c75, c[7])));
    let o3 = i32x4_sub(i32x4_sub(i32x4_mul(c18, c[1]), i32x4_mul(c50, c[3])), i32x4_sub(i32x4_mul(c89, c[7]), i32x4_mul(c75, c[5])));

    let clamp = |v: v128| i32x4_min(i32x4_max(i32x4_shr(i32x4_add(v, vadd), shift), vmin), vmax);
    [
        clamp(i32x4_add(e0, o0)), clamp(i32x4_add(e1, o1)),
        clamp(i32x4_add(e2, o2)), clamp(i32x4_add(e3, o3)),
        clamp(i32x4_sub(e3, o3)), clamp(i32x4_sub(e2, o2)),
        clamp(i32x4_sub(e1, o1)), clamp(i32x4_sub(e0, o0)),
    ]
}

#[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
#[inline(always)]
unsafe fn wasm_fdct16_4wide(a: &[core::arch::wasm32::v128; 16], add: i32, shift: u32) -> [core::arch::wasm32::v128; 16] {
    use core::arch::wasm32::*;
    let mut e = [i32x4_splat(0); 8];
    let mut o = [i32x4_splat(0); 8];
    for i in 0..8 {
        e[i] = i32x4_add(a[i], a[15 - i]);
        o[i] = i32x4_sub(a[i], a[15 - i]);
    }
    let ev = wasm_fdct8_4wide(e, add, shift);
    let vadd = i32x4_splat(add);
    let mut out = [i32x4_splat(0); 16];
    for k in 0..8 {
        out[2 * k] = ev[k];
    }
    for k in 0..8 {
        let row = &T16[2 * k + 1];
        let mut s = i32x4_mul(i32x4_splat(row[0]), o[0]);
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[1]), o[1]));
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[2]), o[2]));
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[3]), o[3]));
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[4]), o[4]));
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[5]), o[5]));
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[6]), o[6]));
        s = i32x4_add(s, i32x4_mul(i32x4_splat(row[7]), o[7]));
        out[2 * k + 1] = i32x4_shr(i32x4_add(s, vadd), shift);
    }
    out
}

#[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
#[inline(always)]
unsafe fn wasm_idct16_4wide(c: &[core::arch::wasm32::v128; 16], add: i32, shift: u32) -> [core::arch::wasm32::v128; 16] {
    use core::arch::wasm32::*;
    let vadd = i32x4_splat(add);
    let vmin = i32x4_splat(-32768);
    let vmax = i32x4_splat(32767);
    let c64 = i32x4_splat(64); let c83 = i32x4_splat(83); let c36 = i32x4_splat(36);
    let c89 = i32x4_splat(89); let c75 = i32x4_splat(75); let c50 = i32x4_splat(50); let c18 = i32x4_splat(18);

    let t0 = i32x4_mul(c64, c[0]); let t8 = i32x4_mul(c64, c[8]);
    let eee0 = i32x4_add(t0, t8); let eee1 = i32x4_sub(t0, t8);
    let eeo0 = i32x4_add(i32x4_mul(c83, c[4]), i32x4_mul(c36, c[12]));
    let eeo1 = i32x4_sub(i32x4_mul(c36, c[4]), i32x4_mul(c83, c[12]));
    let ee = [i32x4_add(eee0, eeo0), i32x4_add(eee1, eeo1), i32x4_sub(eee1, eeo1), i32x4_sub(eee0, eeo0)];
    let eo = [
        i32x4_add(i32x4_add(i32x4_mul(c89, c[2]), i32x4_mul(c75, c[6])), i32x4_add(i32x4_mul(c50, c[10]), i32x4_mul(c18, c[14]))),
        i32x4_sub(i32x4_sub(i32x4_mul(c75, c[2]), i32x4_mul(c18, c[6])), i32x4_add(i32x4_mul(c89, c[10]), i32x4_mul(c50, c[14]))),
        i32x4_add(i32x4_sub(i32x4_mul(c50, c[2]), i32x4_mul(c89, c[6])), i32x4_add(i32x4_mul(c18, c[10]), i32x4_mul(c75, c[14]))),
        i32x4_sub(i32x4_sub(i32x4_mul(c18, c[2]), i32x4_mul(c50, c[6])), i32x4_sub(i32x4_mul(c89, c[14]), i32x4_mul(c75, c[10]))),
    ];
    let mut e = [i32x4_splat(0); 8];
    for i in 0..4 {
        e[i] = i32x4_add(ee[i], eo[i]);
        e[7 - i] = i32x4_sub(ee[i], eo[i]);
    }
    let mut out = [i32x4_splat(0); 16];
    for i in 0..8 {
        let mut oi = i32x4_mul(i32x4_splat(T16[1][i]), c[1]);
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[3][i]), c[3]));
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[5][i]), c[5]));
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[7][i]), c[7]));
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[9][i]), c[9]));
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[11][i]), c[11]));
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[13][i]), c[13]));
        oi = i32x4_add(oi, i32x4_mul(i32x4_splat(T16[15][i]), c[15]));
        out[i] = i32x4_min(i32x4_max(i32x4_shr(i32x4_add(i32x4_add(e[i], oi), vadd), shift), vmin), vmax);
        out[15 - i] = i32x4_min(i32x4_max(i32x4_shr(i32x4_add(i32x4_sub(e[i], oi), vadd), shift), vmin), vmax);
    }
    out
}

// Standard HEVC 16x16 & 8x8 DCT2 matrices

#[allow(dead_code)]
const T8: [[i32; 8]; 8] = [
    [ 64,  64,  64,  64,  64,  64,  64,  64],
    [ 89,  75,  50,  18, -18, -50, -75, -89],
    [ 83,  36, -36, -83, -83, -36,  36,  83],
    [ 75, -18, -89, -50,  50,  89,  18, -75],
    [ 64, -64, -64,  64,  64, -64, -64,  64],
    [ 50, -89,  18,  75, -75, -18,  89, -50],
    [ 36, -83,  83, -36, -36,  83, -83,  36],
    [ 18, -50,  75, -89,  89, -75,  50, -18],
];

const T16: [[i32; 16]; 16] = [
    [ 64,  64,  64,  64,  64,  64,  64,  64,  64,  64,  64,  64,  64,  64,  64,  64],
    [ 90,  87,  80,  70,  57,  43,  25,   9,  -9, -25, -43, -57, -70, -80, -87, -90],
    [ 89,  75,  50,  18, -18, -50, -75, -89, -89, -75, -50, -18,  18,  50,  75,  89],
    [ 87,  57,   9, -43, -80, -90, -70, -25,  25,  70,  90,  80,  43,  -9, -57, -87],
    [ 83,  36, -36, -83, -83, -36,  36,  83,  83,  36, -36, -83, -83, -36,  36,  83],
    [ 80,   9, -70, -87, -25,  57,  90,  43, -43, -90, -57,  25,  87,  70,  -9, -80],
    [ 75, -18, -89, -50,  50,  89,  18, -75, -75,  18,  89,  50, -50, -89, -18,  75],
    [ 70, -43, -87,   9,  90,  25, -80, -57,  57,  80, -25, -90,  -9,  87,  43, -70],
    [ 64, -64, -64,  64,  64, -64, -64,  64,  64, -64, -64,  64,  64, -64, -64,  64],
    [ 57, -80, -25,  90,  -9, -87,  43,  70, -70, -43,  87,   9, -90,  25,  80, -57],
    [ 50, -89,  18,  75, -75, -18,  89, -50, -50,  89, -18, -75,  75,  18, -89,  50],
    [ 43, -90,  57,  25, -87,  70,   9, -80,  80,  -9, -70,  87, -25, -57,  90, -43],
    [ 36, -83,  83, -36, -36,  83, -83,  36,  36, -83,  83, -36, -36,  83, -83,  36],
    [ 25, -70,  90, -80,  43,   9, -57,  87, -87,  57,  -9, -43,  80, -90,  70, -25],
    [ 18, -50,  75, -89,  89, -75,  50, -18, -18,  50, -75,  89, -89,  75, -50,  18],
    [  9, -25,  43, -57,  70, -80,  87, -90,  90, -87,  80, -70,  57, -43,  25,  -9],
];

// Quantization / Dequantization scale tables (Clause 8.6.3)
const QUANT_SCALES: [i32; 6] = [26214, 23302, 20560, 18396, 16384, 14564];
const DEQUANT_SCALES: [i32; 6] = [40, 45, 51, 57, 64, 72];

// HEVC Chroma QP mapping table (Table 8-10) for qp = 30..43
pub fn chroma_qp(luma_qp: i32) -> i32 {
    let q = luma_qp.clamp(0, 51);
    if q < 30 {
        q
    } else if q >= 43 {
        q - 6
    } else {
        const TAB: [i32; 14] = [29, 30, 31, 32, 33, 33, 34, 34, 35, 35, 36, 36, 37, 37];
        TAB[(q - 30) as usize]
    }
}

pub fn fdct_4x4(res: &[i16; 16], out: &mut [i32; 16]) {
    let mut tmp = [0i32; 16];
    // Horizontal pass (shift1 = log2(4) + 8 - 9 = 1)
    for y in 0..4 {
        let r = y * 4;
        let a0 = res[r] as i32; let a1 = res[r + 1] as i32;
        let a2 = res[r + 2] as i32; let a3 = res[r + 3] as i32;
        let e0 = a0 + a3; let e1 = a1 + a2;
        let o0 = a0 - a3; let o1 = a1 - a2;
        tmp[r]     = (64 * (e0 + e1) + 1) >> 1;
        tmp[r + 1] = (83 * o0 + 36 * o1 + 1) >> 1;
        tmp[r + 2] = (64 * (e0 - e1) + 1) >> 1;
        tmp[r + 3] = (36 * o0 - 83 * o1 + 1) >> 1;
    }
    // Vertical pass (shift2 = log2(4) + 6 = 8)
    for x in 0..4 {
        let a0 = tmp[x]; let a1 = tmp[x + 4];
        let a2 = tmp[x + 8]; let a3 = tmp[x + 12];
        let e0 = a0 + a3; let e1 = a1 + a2;
        let o0 = a0 - a3; let o1 = a1 - a2;
        out[x]      = (64 * (e0 + e1) + 128) >> 8;
        out[x + 4]  = (83 * o0 + 36 * o1 + 128) >> 8;
        out[x + 8]  = (64 * (e0 - e1) + 128) >> 8;
        out[x + 12] = (36 * o0 - 83 * o1 + 128) >> 8;
    }
}

pub fn idct_4x4(deq: &[i32; 16], out: &mut [i16; 16]) {
    let mut tmp = [0i32; 16];
    // Vertical pass first (ITU-T H.265 Clause 8.6.4.2: shift = 7)
    for x in 0..4 {
        let c0 = deq[x]; let c1 = deq[x + 4];
        let c2 = deq[x + 8]; let c3 = deq[x + 12];
        let e0 = 64 * c0 + 64 * c2;
        let e1 = 64 * c0 - 64 * c2;
        let o0 = 83 * c1 + 36 * c3;
        let o1 = 36 * c1 - 83 * c3;
        tmp[x]      = ((e0 + o0 + 64) >> 7).clamp(-32768, 32767);
        tmp[x + 4]  = ((e1 + o1 + 64) >> 7).clamp(-32768, 32767);
        tmp[x + 8]  = ((e1 - o1 + 64) >> 7).clamp(-32768, 32767);
        tmp[x + 12] = ((e0 - o0 + 64) >> 7).clamp(-32768, 32767);
    }
    // Horizontal pass (shift = 12)
    for y in 0..4 {
        let r = y * 4;
        let c0 = tmp[r]; let c1 = tmp[r + 1];
        let c2 = tmp[r + 2]; let c3 = tmp[r + 3];
        let e0 = 64 * c0 + 64 * c2;
        let e1 = 64 * c0 - 64 * c2;
        let o0 = 83 * c1 + 36 * c3;
        let o1 = 36 * c1 - 83 * c3;
        out[r]     = ((e0 + o0 + 2048) >> 12).clamp(-32768, 32767) as i16;
        out[r + 1] = ((e1 + o1 + 2048) >> 12).clamp(-32768, 32767) as i16;
        out[r + 2] = ((e1 - o1 + 2048) >> 12).clamp(-32768, 32767) as i16;
        out[r + 3] = ((e0 - o0 + 2048) >> 12).clamp(-32768, 32767) as i16;
    }
}

pub fn fdct_8x8(res: &[i16; 64], out: &mut [i32; 64]) {
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let mut tmp = [0i32; 64];
        // Horizontal pass: process 4 rows at a time via 4x4 transpose (shift1 = 2)
        for rg in 0..2 {
            let b = rg * 4;
            let mut r_lo = [i32x4_splat(0); 4];
            let mut r_hi = [i32x4_splat(0); 4];
            for y in 0..4 {
                let v16 = v128_load(res.as_ptr().add((b + y) * 8) as *const v128);
                r_lo[y] = i32x4_extend_low_i16x8(v16);
                r_hi[y] = i32x4_extend_high_i16x8(v16);
            }
            let (c0, c1, c2, c3) = wasm_transpose_4x4(r_lo[0], r_lo[1], r_lo[2], r_lo[3]);
            let (c4, c5, c6, c7) = wasm_transpose_4x4(r_hi[0], r_hi[1], r_hi[2], r_hi[3]);
            let t = wasm_fdct8_4wide([c0, c1, c2, c3, c4, c5, c6, c7], 2, 2);
            let (o0, o1, o2, o3) = wasm_transpose_4x4(t[0], t[1], t[2], t[3]);
            let (o4, o5, o6, o7) = wasm_transpose_4x4(t[4], t[5], t[6], t[7]);
            v128_store(tmp.as_mut_ptr().add((b + 0) * 8) as *mut v128, o0);
            v128_store(tmp.as_mut_ptr().add((b + 0) * 8 + 4) as *mut v128, o4);
            v128_store(tmp.as_mut_ptr().add((b + 1) * 8) as *mut v128, o1);
            v128_store(tmp.as_mut_ptr().add((b + 1) * 8 + 4) as *mut v128, o5);
            v128_store(tmp.as_mut_ptr().add((b + 2) * 8) as *mut v128, o2);
            v128_store(tmp.as_mut_ptr().add((b + 2) * 8 + 4) as *mut v128, o6);
            v128_store(tmp.as_mut_ptr().add((b + 3) * 8) as *mut v128, o3);
            v128_store(tmp.as_mut_ptr().add((b + 3) * 8 + 4) as *mut v128, o7);
        }
        // Vertical pass: 4 columns at a time (shift2 = 9)
        for cg in 0..2 {
            let x = cg * 4;
            let mut cols = [i32x4_splat(0); 8];
            for y in 0..8 {
                cols[y] = v128_load(tmp.as_ptr().add(y * 8 + x) as *const v128);
            }
            let res_c = wasm_fdct8_4wide(cols, 256, 9);
            for y in 0..8 {
                v128_store(out.as_mut_ptr().add(y * 8 + x) as *mut v128, res_c[y]);
            }
        }
        return;
    }
    #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
    {
    let mut tmp = [0i32; 64];
    // Horizontal pass (shift1 = log2(8) + 8 - 9 = 2)
    for y in 0..8 {
        let r = y * 8;
        let mut e = [0i32; 4];
        let mut o = [0i32; 4];
        for i in 0..4 {
            let a = res[r + i] as i32;
            let b = res[r + 7 - i] as i32;
            e[i] = a + b;
            o[i] = a - b;
        }
        let ee0 = e[0] + e[3]; let ee1 = e[1] + e[2];
        let eo0 = e[0] - e[3]; let eo1 = e[1] - e[2];
        tmp[r]     = (64 * (ee0 + ee1) + 2) >> 2;
        tmp[r + 4] = (64 * (ee0 - ee1) + 2) >> 2;
        tmp[r + 2] = (83 * eo0 + 36 * eo1 + 2) >> 2;
        tmp[r + 6] = (36 * eo0 - 83 * eo1 + 2) >> 2;
        for k in 0..4 {
            let row = &T8[2 * k + 1];
            let s = row[0] * o[0] + row[1] * o[1] + row[2] * o[2] + row[3] * o[3];
            tmp[r + 2 * k + 1] = (s + 2) >> 2;
        }
    }
    // Vertical pass (shift2 = log2(8) + 6 = 9)
    for x in 0..8 {
        let mut e = [0i32; 4];
        let mut o = [0i32; 4];
        for i in 0..4 {
            let a = tmp[i * 8 + x];
            let b = tmp[(7 - i) * 8 + x];
            e[i] = a + b;
            o[i] = a - b;
        }
        let ee0 = e[0] + e[3]; let ee1 = e[1] + e[2];
        let eo0 = e[0] - e[3]; let eo1 = e[1] - e[2];
        out[x]          = (64 * (ee0 + ee1) + 256) >> 9;
        out[4 * 8 + x]  = (64 * (ee0 - ee1) + 256) >> 9;
        out[2 * 8 + x]  = (83 * eo0 + 36 * eo1 + 256) >> 9;
        out[6 * 8 + x]  = (36 * eo0 - 83 * eo1 + 256) >> 9;
        for k in 0..4 {
            let row = &T8[2 * k + 1];
            let s = row[0] * o[0] + row[1] * o[1] + row[2] * o[2] + row[3] * o[3];
            out[(2 * k + 1) * 8 + x] = (s + 256) >> 9;
        }
    }
    }
}

pub fn idct_8x8(deq: &[i32; 64], out: &mut [i16; 64]) {
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let mut tmp = [0i32; 64];
        // Vertical pass: 4 columns at a time (shift = 7)
        for cg in 0..2 {
            let x = cg * 4;
            let mut cols = [i32x4_splat(0); 8];
            for y in 0..8 {
                cols[y] = v128_load(deq.as_ptr().add(y * 8 + x) as *const v128);
            }
            let res_c = wasm_idct8_4wide(cols, 64, 7);
            for y in 0..8 {
                v128_store(tmp.as_mut_ptr().add(y * 8 + x) as *mut v128, res_c[y]);
            }
        }
        // Horizontal pass: 4 rows at a time via 4x4 transpose (shift = 12)
        for rg in 0..2 {
            let b = rg * 4;
            let (c0, c1, c2, c3) = wasm_transpose_4x4(
                v128_load(tmp.as_ptr().add((b + 0) * 8) as *const v128),
                v128_load(tmp.as_ptr().add((b + 1) * 8) as *const v128),
                v128_load(tmp.as_ptr().add((b + 2) * 8) as *const v128),
                v128_load(tmp.as_ptr().add((b + 3) * 8) as *const v128),
            );
            let (c4, c5, c6, c7) = wasm_transpose_4x4(
                v128_load(tmp.as_ptr().add((b + 0) * 8 + 4) as *const v128),
                v128_load(tmp.as_ptr().add((b + 1) * 8 + 4) as *const v128),
                v128_load(tmp.as_ptr().add((b + 2) * 8 + 4) as *const v128),
                v128_load(tmp.as_ptr().add((b + 3) * 8 + 4) as *const v128),
            );
            let t = wasm_idct8_4wide([c0, c1, c2, c3, c4, c5, c6, c7], 2048, 12);
            let (o0, o1, o2, o3) = wasm_transpose_4x4(t[0], t[1], t[2], t[3]);
            let (o4, o5, o6, o7) = wasm_transpose_4x4(t[4], t[5], t[6], t[7]);
            v128_store(out.as_mut_ptr().add((b + 0) * 8) as *mut v128, i16x8_narrow_i32x4(o0, o4));
            v128_store(out.as_mut_ptr().add((b + 1) * 8) as *mut v128, i16x8_narrow_i32x4(o1, o5));
            v128_store(out.as_mut_ptr().add((b + 2) * 8) as *mut v128, i16x8_narrow_i32x4(o2, o6));
            v128_store(out.as_mut_ptr().add((b + 3) * 8) as *mut v128, i16x8_narrow_i32x4(o3, o7));
        }
        return;
    }
    #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
    {
    let mut tmp = [0i32; 64];
    // Vertical pass (shift = 7)
    for x in 0..8 {
        let c0 = deq[x]; let c2 = deq[16 + x]; let c4 = deq[32 + x]; let c6 = deq[48 + x];
        let c1 = deq[8 + x]; let c3 = deq[24 + x]; let c5 = deq[40 + x]; let c7 = deq[56 + x];
        let ee0 = 64 * c0 + 64 * c4;
        let ee1 = 64 * c0 - 64 * c4;
        let eo0 = 83 * c2 + 36 * c6;
        let eo1 = 36 * c2 - 83 * c6;
        let e = [ee0 + eo0, ee1 + eo1, ee1 - eo1, ee0 - eo0];
        let o = [
            89 * c1 + 75 * c3 + 50 * c5 + 18 * c7,
            75 * c1 - 18 * c3 - 89 * c5 - 50 * c7,
            50 * c1 - 89 * c3 + 18 * c5 + 75 * c7,
            18 * c1 - 50 * c3 + 75 * c5 - 89 * c7,
        ];
        for i in 0..4 {
            tmp[i * 8 + x] = ((e[i] + o[i] + 64) >> 7).clamp(-32768, 32767);
            tmp[(7 - i) * 8 + x] = ((e[i] - o[i] + 64) >> 7).clamp(-32768, 32767);
        }
    }
    // Horizontal pass (shift = 12)
    for y in 0..8 {
        let r = y * 8;
        let c0 = tmp[r]; let c2 = tmp[r + 2]; let c4 = tmp[r + 4]; let c6 = tmp[r + 6];
        let c1 = tmp[r + 1]; let c3 = tmp[r + 3]; let c5 = tmp[r + 5]; let c7 = tmp[r + 7];
        let ee0 = 64 * c0 + 64 * c4;
        let ee1 = 64 * c0 - 64 * c4;
        let eo0 = 83 * c2 + 36 * c6;
        let eo1 = 36 * c2 - 83 * c6;
        let e = [ee0 + eo0, ee1 + eo1, ee1 - eo1, ee0 - eo0];
        let o = [
            89 * c1 + 75 * c3 + 50 * c5 + 18 * c7,
            75 * c1 - 18 * c3 - 89 * c5 - 50 * c7,
            50 * c1 - 89 * c3 + 18 * c5 + 75 * c7,
            18 * c1 - 50 * c3 + 75 * c5 - 89 * c7,
        ];
        for i in 0..4 {
            out[r + i] = ((e[i] + o[i] + 2048) >> 12).clamp(-32768, 32767) as i16;
            out[r + 7 - i] = ((e[i] - o[i] + 2048) >> 12).clamp(-32768, 32767) as i16;
        }
    }
    }
}

pub fn fdct_16x16(res: &[i16; 256], out: &mut [i32; 256]) {
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let mut tmp = [0i32; 256];
        // Horizontal pass: 4 rows at a time via 4x4 transposes (shift1 = 3)
        for rg in 0..4 {
            let b = rg * 4;
            let mut cols = [i32x4_splat(0); 16];
            for cg in 0..4 {
                let x = cg * 4;
                let mut rows = [i32x4_splat(0); 4];
                for y in 0..4 {
                    let v64 = core::ptr::read_unaligned(res.as_ptr().add((b + y) * 16 + x) as *const u64);
                    rows[y] = i32x4_extend_low_i16x8(u64x2(v64, 0));
                }
                let (c0, c1, c2, c3) = wasm_transpose_4x4(rows[0], rows[1], rows[2], rows[3]);
                cols[x] = c0; cols[x + 1] = c1; cols[x + 2] = c2; cols[x + 3] = c3;
            }
            let t = wasm_fdct16_4wide(&cols, 4, 3);
            for cg in 0..4 {
                let x = cg * 4;
                let (o0, o1, o2, o3) = wasm_transpose_4x4(t[x], t[x + 1], t[x + 2], t[x + 3]);
                v128_store(tmp.as_mut_ptr().add((b + 0) * 16 + x) as *mut v128, o0);
                v128_store(tmp.as_mut_ptr().add((b + 1) * 16 + x) as *mut v128, o1);
                v128_store(tmp.as_mut_ptr().add((b + 2) * 16 + x) as *mut v128, o2);
                v128_store(tmp.as_mut_ptr().add((b + 3) * 16 + x) as *mut v128, o3);
            }
        }
        // Vertical pass: 4 columns at a time (shift2 = 10)
        for cg in 0..4 {
            let x = cg * 4;
            let mut cols = [i32x4_splat(0); 16];
            for y in 0..16 {
                cols[y] = v128_load(tmp.as_ptr().add(y * 16 + x) as *const v128);
            }
            let res_c = wasm_fdct16_4wide(&cols, 512, 10);
            for y in 0..16 {
                v128_store(out.as_mut_ptr().add(y * 16 + x) as *mut v128, res_c[y]);
            }
        }
        return;
    }
    #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
    {
    let mut tmp = [0i32; 256];
    // Horizontal pass (shift1 = log2(16) + 8 - 9 = 3)
    for y in 0..16 {
        let r = y * 16;
        let mut e = [0i32; 8];
        let mut o = [0i32; 8];
        for i in 0..8 {
            let a = res[r + i] as i32;
            let b = res[r + 15 - i] as i32;
            e[i] = a + b;
            o[i] = a - b;
        }
        // Even frequencies via 8-point symmetry
        let mut ee = [0i32; 4];
        let mut eo = [0i32; 4];
        for i in 0..4 {
            ee[i] = e[i] + e[7 - i];
            eo[i] = e[i] - e[7 - i];
        }
        let eee0 = ee[0] + ee[3]; let eee1 = ee[1] + ee[2];
        let eeo0 = ee[0] - ee[3]; let eeo1 = ee[1] - ee[2];
        tmp[r]      = (64 * (eee0 + eee1) + 4) >> 3;
        tmp[r + 8]  = (64 * (eee0 - eee1) + 4) >> 3;
        tmp[r + 4]  = (83 * eeo0 + 36 * eeo1 + 4) >> 3;
        tmp[r + 12] = (36 * eeo0 - 83 * eeo1 + 4) >> 3;
        for k in 0..4 {
            let row = &T8[2 * k + 1];
            let s = row[0] * eo[0] + row[1] * eo[1] + row[2] * eo[2] + row[3] * eo[3];
            tmp[r + 4 * k + 2] = (s + 4) >> 3;
        }
        // Odd frequencies
        for k in 0..8 {
            let row = &T16[2 * k + 1];
            let s = row[0] * o[0] + row[1] * o[1] + row[2] * o[2] + row[3] * o[3]
                  + row[4] * o[4] + row[5] * o[5] + row[6] * o[6] + row[7] * o[7];
            tmp[r + 2 * k + 1] = (s + 4) >> 3;
        }
    }
    // Vertical pass (shift2 = log2(16) + 6 = 10)
    for x in 0..16 {
        let mut e = [0i32; 8];
        let mut o = [0i32; 8];
        for i in 0..8 {
            let a = tmp[i * 16 + x];
            let b = tmp[(15 - i) * 16 + x];
            e[i] = a + b;
            o[i] = a - b;
        }
        let mut ee = [0i32; 4];
        let mut eo = [0i32; 4];
        for i in 0..4 {
            ee[i] = e[i] + e[7 - i];
            eo[i] = e[i] - e[7 - i];
        }
        let eee0 = ee[0] + ee[3]; let eee1 = ee[1] + ee[2];
        let eeo0 = ee[0] - ee[3]; let eeo1 = ee[1] - ee[2];
        out[x]           = (64 * (eee0 + eee1) + 512) >> 10;
        out[8 * 16 + x]  = (64 * (eee0 - eee1) + 512) >> 10;
        out[4 * 16 + x]  = (83 * eeo0 + 36 * eeo1 + 512) >> 10;
        out[12 * 16 + x] = (36 * eeo0 - 83 * eeo1 + 512) >> 10;
        for k in 0..4 {
            let row = &T8[2 * k + 1];
            let s = row[0] * eo[0] + row[1] * eo[1] + row[2] * eo[2] + row[3] * eo[3];
            out[(4 * k + 2) * 16 + x] = (s + 512) >> 10;
        }
        for k in 0..8 {
            let row = &T16[2 * k + 1];
            let s = row[0] * o[0] + row[1] * o[1] + row[2] * o[2] + row[3] * o[3]
                  + row[4] * o[4] + row[5] * o[5] + row[6] * o[6] + row[7] * o[7];
            out[(2 * k + 1) * 16 + x] = (s + 512) >> 10;
        }
    }
    }
}

pub fn idct_16x16(deq: &[i32; 256], out: &mut [i16; 256]) {
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let mut tmp = [0i32; 256];
        // Vertical pass: 4 columns at a time with all-zero column-group early skip (shift = 7)
        for cg in 0..4 {
            let x = cg * 4;
            let mut cols = [i32x4_splat(0); 16];
            let mut nz = i32x4_splat(0);
            for y in 0..16 {
                let v = v128_load(deq.as_ptr().add(y * 16 + x) as *const v128);
                cols[y] = v;
                nz = v128_or(nz, v);
            }
            if !v128_any_true(nz) {
                continue;
            }
            let res_c = wasm_idct16_4wide(&cols, 64, 7);
            for y in 0..16 {
                v128_store(tmp.as_mut_ptr().add(y * 16 + x) as *mut v128, res_c[y]);
            }
        }
        // Horizontal pass: 4 rows at a time via 4x4 transposes (shift = 12)
        for rg in 0..4 {
            let b = rg * 4;
            let mut cols = [i32x4_splat(0); 16];
            for cg in 0..4 {
                let x = cg * 4;
                let (c0, c1, c2, c3) = wasm_transpose_4x4(
                    v128_load(tmp.as_ptr().add((b + 0) * 16 + x) as *const v128),
                    v128_load(tmp.as_ptr().add((b + 1) * 16 + x) as *const v128),
                    v128_load(tmp.as_ptr().add((b + 2) * 16 + x) as *const v128),
                    v128_load(tmp.as_ptr().add((b + 3) * 16 + x) as *const v128),
                );
                cols[x] = c0; cols[x + 1] = c1; cols[x + 2] = c2; cols[x + 3] = c3;
            }
            let t = wasm_idct16_4wide(&cols, 2048, 12);
            for cg in 0..2 {
                let x = cg * 8;
                let (l0, l1, l2, l3) = wasm_transpose_4x4(t[x], t[x + 1], t[x + 2], t[x + 3]);
                let (h0, h1, h2, h3) = wasm_transpose_4x4(t[x + 4], t[x + 5], t[x + 6], t[x + 7]);
                v128_store(out.as_mut_ptr().add((b + 0) * 16 + x) as *mut v128, i16x8_narrow_i32x4(l0, h0));
                v128_store(out.as_mut_ptr().add((b + 1) * 16 + x) as *mut v128, i16x8_narrow_i32x4(l1, h1));
                v128_store(out.as_mut_ptr().add((b + 2) * 16 + x) as *mut v128, i16x8_narrow_i32x4(l2, h2));
                v128_store(out.as_mut_ptr().add((b + 3) * 16 + x) as *mut v128, i16x8_narrow_i32x4(l3, h3));
            }
        }
        return;
    }
    #[cfg(not(all(target_arch = "wasm32", target_feature = "simd128")))]
    {
    let mut tmp = [0i32; 256];
    // Vertical pass (shift = 7) — skip all-zero high-frequency columns
    for x in 0..16 {
        let mut c = [0i32; 16];
        let mut nz = 0i32;
        for i in 0..16 {
            let v = deq[i * 16 + x];
            c[i] = v;
            nz |= v;
        }
        if nz == 0 {
            continue;
        }
        let eee0 = 64 * c[0] + 64 * c[8];
        let eee1 = 64 * c[0] - 64 * c[8];
        let eeo0 = 83 * c[4] + 36 * c[12];
        let eeo1 = 36 * c[4] - 83 * c[12];
        let ee = [eee0 + eeo0, eee1 + eeo1, eee1 - eeo1, eee0 - eeo0];
        let eo = [
            89 * c[2] + 75 * c[6] + 50 * c[10] + 18 * c[14],
            75 * c[2] - 18 * c[6] - 89 * c[10] - 50 * c[14],
            50 * c[2] - 89 * c[6] + 18 * c[10] + 75 * c[14],
            18 * c[2] - 50 * c[6] + 75 * c[10] - 89 * c[14],
        ];
        let mut e = [0i32; 8];
        for i in 0..4 {
            e[i] = ee[i] + eo[i];
            e[7 - i] = ee[i] - eo[i];
        }
        let mut o = [0i32; 8];
        for i in 0..8 {
            o[i] = T16[1][i] * c[1] + T16[3][i] * c[3] + T16[5][i] * c[5] + T16[7][i] * c[7]
                 + T16[9][i] * c[9] + T16[11][i] * c[11] + T16[13][i] * c[13] + T16[15][i] * c[15];
        }
        for i in 0..8 {
            tmp[i * 16 + x] = ((e[i] + o[i] + 64) >> 7).clamp(-32768, 32767);
            tmp[(15 - i) * 16 + x] = ((e[i] - o[i] + 64) >> 7).clamp(-32768, 32767);
        }
    }
    // Horizontal pass (shift = 12)
    for y in 0..16 {
        let r = y * 16;
        let c = &tmp[r..r + 16];
        let eee0 = 64 * c[0] + 64 * c[8];
        let eee1 = 64 * c[0] - 64 * c[8];
        let eeo0 = 83 * c[4] + 36 * c[12];
        let eeo1 = 36 * c[4] - 83 * c[12];
        let ee = [eee0 + eeo0, eee1 + eeo1, eee1 - eeo1, eee0 - eeo0];
        let eo = [
            89 * c[2] + 75 * c[6] + 50 * c[10] + 18 * c[14],
            75 * c[2] - 18 * c[6] - 89 * c[10] - 50 * c[14],
            50 * c[2] - 89 * c[6] + 18 * c[10] + 75 * c[14],
            18 * c[2] - 50 * c[6] + 75 * c[10] - 89 * c[14],
        ];
        let mut e = [0i32; 8];
        for i in 0..4 {
            e[i] = ee[i] + eo[i];
            e[7 - i] = ee[i] - eo[i];
        }
        let mut o = [0i32; 8];
        for i in 0..8 {
            o[i] = T16[1][i] * c[1] + T16[3][i] * c[3] + T16[5][i] * c[5] + T16[7][i] * c[7]
                 + T16[9][i] * c[9] + T16[11][i] * c[11] + T16[13][i] * c[13] + T16[15][i] * c[15];
        }
        for i in 0..8 {
            out[r + i] = ((e[i] + o[i] + 2048) >> 12).clamp(-32768, 32767) as i16;
            out[r + 15 - i] = ((e[i] - o[i] + 2048) >> 12).clamp(-32768, 32767) as i16;
        }
    }
    }
}

/// Quantize + Dequantize a transform block. Returns number of non-zero quantized coefficients.
pub fn quant_dequant(
    tcoeff: &[i32],
    qcoeff: &mut [i16],
    deq: &mut [i32],
    log2_size: usize,
    qp: i32,
    is_intra: bool,
) -> usize {
    let q = qp.clamp(0, 51);
    let q_per = (q / 6) as u32;
    let q_rem = (q % 6) as usize;
    let q_scale = QUANT_SCALES[q_rem];
    let dq_scale = DEQUANT_SCALES[q_rem];

    // Forward quant shift = 29 - log2_size - 8 + q_per = 21 - log2_size + q_per
    let q_bits = (21 - log2_size as u32) + q_per;
    let add = (if is_intra { 171i32 } else { 85i32 }) << (q_bits - 9);

    // Inverse quant shift (Clause 8.6.3 with default flat scaling list m[x][y] = 16):
    let dq_shift = (log2_size as u32) - 1;
    let dq_add = 1i32 << (dq_shift - 1);

    let mut nnz = 0usize;
    let mut i = 0usize;
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let vq = i32x4_splat(q_scale);
        let vadd = i32x4_splat(add);
        let vdq = i32x4_splat(dq_scale);
        let vdq_add = i32x4_splat(dq_add);
        let vzero = i32x4_splat(0);
        let vmin = i32x4_splat(-32768);
        let vmax = i32x4_splat(32767);
        while i + 4 <= tcoeff.len() {
            let c = v128_load(tcoeff.as_ptr().add(i) as *const v128);
            let ac = i32x4_abs(c);
            let lvl = u32x4_shr(i32x4_add(i32x4_mul(ac, vq), vadd), q_bits);
            if !v128_any_true(lvl) {
                core::ptr::write_unaligned(qcoeff.as_mut_ptr().add(i) as *mut u64, 0u64);
                v128_store(deq.as_mut_ptr().add(i) as *mut v128, vzero);
                i += 4;
                continue;
            }
            let neg_mask = i32x4_lt(c, vzero);
            let signed_l = v128_bitselect(i32x4_neg(lvl), lvl, neg_mask);
            let l = i32x4_min(i32x4_max(signed_l, vmin), vmax);
            let nz_mask = i32x4_bitmask(i32x4_ne(lvl, vzero));
            nnz += nz_mask.count_ones() as usize;
            let q16 = i16x8_narrow_i32x4(l, vzero);
            let q64 = u64x2_extract_lane::<0>(q16);
            core::ptr::write_unaligned(qcoeff.as_mut_ptr().add(i) as *mut u64, q64);
            let dq = i32x4_min(
                i32x4_max(i32x4_shr(i32x4_add(i32x4_shl(i32x4_mul(l, vdq), q_per), vdq_add), dq_shift), vmin),
                vmax,
            );
            v128_store(deq.as_mut_ptr().add(i) as *mut v128, dq);
            i += 4;
        }
    }
    while i < tcoeff.len() {
        let c = tcoeff[i];
        let sign = if c < 0 { -1i32 } else { 1i32 };
        let level = (((c.abs() as i64) * (q_scale as i64) + (add as i64)) >> q_bits) as i32;
        if level != 0 {
            let l = (sign * level).clamp(-32768, 32767);
            qcoeff[i] = l as i16;
            deq[i] = ((((l * dq_scale) << q_per) + dq_add) >> dq_shift).clamp(-32768, 32767);
            nnz += 1;
        } else {
            qcoeff[i] = 0;
            deq[i] = 0;
        }
        i += 1;
    }
    nnz
}

/// Build ITU-T H.265 Clause 8.4.4.2.2 reference samples for an NxN block (N = 4, 8, or 16).
/// Returns:
/// - `top[0..2*N]`: p[0..-1] .. p[2*N-1..-1]
/// - `left[0..2*N]`: p[-1..0] .. p[-1..2*N-1]
/// - `tl`: p[-1..-1]
/// Note: `rec` has stride `stride` and dimensions `pic_w x pic_h`.
pub fn build_intra_refs(
    rec: &[u8],
    stride: usize,
    pic_w: usize,
    pic_h: usize,
    x0: usize,
    y0: usize,
    n: usize,
    has_tr: bool,
    has_bl: bool,
    top: &mut [u8; 32],
    left: &mut [u8; 32],
) -> u8 {
    let n2 = n * 2;
    let has_left = x0 > 0;
    let has_top = y0 > 0;

    // Fill raw availability mask (order: bl->l->tl->t->tr, total 4*N + 1 samples)
    // Index 0..2N = left from bottom (y=2N-1) to top (y=0)
    // Index 2N = top-left (-1, -1)
    // Index 2N+1..4N+1 = top from left (x=0) to right (x=2N-1)
    let mut vals = [128u8; 65];
    let mut avail = [false; 65];

    if has_left {
        for y in 0..n {
            if y0 + y < pic_h {
                vals[n2 - 1 - y] = rec[(y0 + y) * stride + (x0 - 1)];
                avail[n2 - 1 - y] = true;
            }
        }
        if has_bl {
            for y in n..n2 {
                if y0 + y < pic_h {
                    vals[n2 - 1 - y] = rec[(y0 + y) * stride + (x0 - 1)];
                    avail[n2 - 1 - y] = true;
                }
            }
        }
    }
    if has_left && has_top {
        vals[n2] = rec[(y0 - 1) * stride + (x0 - 1)];
        avail[n2] = true;
    }
    if has_top {
        for x in 0..n {
            if x0 + x < pic_w {
                vals[n2 + 1 + x] = rec[(y0 - 1) * stride + (x0 + x)];
                avail[n2 + 1 + x] = true;
            }
        }
        if has_tr {
            for x in n..n2 {
                if x0 + x < pic_w {
                    vals[n2 + 1 + x] = rec[(y0 - 1) * stride + (x0 + x)];
                    avail[n2 + 1 + x] = true;
                }
            }
        }
    }

    // Clause 8.4.4.2.2 reference sample substitution
    let total = 4 * n + 1;
    let mut first_avail = None;
    for i in 0..total {
        if avail[i] {
            first_avail = Some(i);
            break;
        }
    }
    if let Some(fa) = first_avail {
        let v = vals[fa];
        for i in 0..fa {
            vals[i] = v;
        }
        for i in (fa + 1)..total {
            if !avail[i] {
                vals[i] = vals[i - 1];
            }
        }
    } else {
        for i in 0..total {
            vals[i] = 128;
        }
    }

    for y in 0..n2 {
        left[y] = vals[n2 - 1 - y];
    }
    let tl = vals[n2];
    for x in 0..n2 {
        top[x] = vals[n2 + 1 + x];
    }
    tl
}

/// Apply HEVC Clause 8.4.4.2.3 reference sample smoothing filter for Luma (cIdx == 0)
/// when `mode` is Planar (0) on N>=8 (since strong_intra_smoothing_enabled_flag = 0, always 1-2-1 filter!).
/// Note: DC (1), Horizontal (10), and Vertical (26) NEVER filter reference samples for any N!
pub fn filter_intra_refs_planar(top: &mut [u8; 32], left: &mut [u8; 32], tl: u8, n: usize) -> u8 {
    if n < 8 {
        return tl;
    }
    let n2 = n * 2;
    let mut ft = [0u8; 32];
    let mut fl = [0u8; 32];

    fl[n2 - 1] = left[n2 - 1];
    for y in (1..n2 - 1).rev() {
        fl[y] = ((left[y + 1] as u16 + 2 * left[y] as u16 + left[y - 1] as u16 + 2) >> 2) as u8;
    }
    fl[0] = ((left[1] as u16 + 2 * left[0] as u16 + tl as u16 + 2) >> 2) as u8;
    let ftl = ((left[0] as u16 + 2 * tl as u16 + top[0] as u16 + 2) >> 2) as u8;
    ft[0] = ((tl as u16 + 2 * top[0] as u16 + top[1] as u16 + 2) >> 2) as u8;
    for x in 1..n2 - 1 {
        ft[x] = ((top[x - 1] as u16 + 2 * top[x] as u16 + top[x + 1] as u16 + 2) >> 2) as u8;
    }
    ft[n2 - 1] = top[n2 - 1];

    for i in 0..n2 {
        top[i] = ft[i];
        left[i] = fl[i];
    }
    ftl
}

/// Exact HEVC Intra Prediction for modes: 0 (Planar), 1 (DC), 10 (Horizontal), 26 (Vertical).
pub fn intra_predict(
    mode: u8,
    n: usize,
    is_luma: bool,
    top_raw: &[u8; 32],
    left_raw: &[u8; 32],
    tl_raw: u8,
    pred: &mut [u8],
) {
    match mode {
        0 => {
            // Planar (Clause 8.4.4.2.4)
            let mut top = *top_raw;
            let mut left = *left_raw;
            if is_luma && n >= 8 {
                filter_intra_refs_planar(&mut top, &mut left, tl_raw, n);
            }
            let log2_n = match n { 4 => 2, 8 => 3, _ => 4 };
            let tr = top[n] as i32;
            let bl = left[n] as i32;
            let shift = log2_n + 1;
            let n_i = n as i32;
            for y in 0..n {
                let ly = left[y] as i32;
                let y1 = (y + 1) as i32;
                let ny = n_i - 1 - y as i32;
                let row = y * n;
                for x in 0..n {
                    let tx = top[x] as i32;
                    let x1 = (x + 1) as i32;
                    let nx = n_i - 1 - x as i32;
                    let v = (nx * ly + x1 * tr + ny * tx + y1 * bl + n_i) >> shift;
                    pred[row + x] = v as u8;
                }
            }
        }
        1 => {
            // DC (Clause 8.4.4.2.5)
            let log2_n = match n { 4 => 2, 8 => 3, _ => 4 };
            let mut sum = n as i32;
            for i in 0..n {
                sum += top_raw[i] as i32 + left_raw[i] as i32;
            }
            let dc = (sum >> (log2_n + 1)) as u8;
            pred[..n * n].fill(dc);
            if is_luma && n < 32 {
                pred[0] = ((left_raw[0] as u16 + 2 * dc as u16 + top_raw[0] as u16 + 2) >> 2) as u8;
                for x in 1..n {
                    pred[x] = ((top_raw[x] as u16 + 3 * dc as u16 + 2) >> 2) as u8;
                }
                for y in 1..n {
                    pred[y * n] = ((left_raw[y] as u16 + 3 * dc as u16 + 2) >> 2) as u8;
                }
            }
        }
        10 => {
            // Horizontal (Clause 8.4.4.2.6, mode 10)
            for y in 0..n {
                let row = y * n;
                pred[row..row + n].fill(left_raw[y]);
            }
            if is_luma && n < 32 {
                let l0 = left_raw[0] as i32;
                let tl = tl_raw as i32;
                for x in 0..n {
                    let v = l0 + ((top_raw[x] as i32 - tl) >> 1);
                    pred[x] = v.clamp(0, 255) as u8;
                }
            }
        }
        26 => {
            // Vertical (Clause 8.4.4.2.6, mode 26)
            for y in 0..n {
                let row = y * n;
                pred[row..row + n].copy_from_slice(&top_raw[..n]);
            }
            if is_luma && n < 32 {
                let t0 = top_raw[0] as i32;
                let tl = tl_raw as i32;
                for y in 0..n {
                    let v = t0 + ((left_raw[y] as i32 - tl) >> 1);
                    pred[y * n] = v.clamp(0, 255) as u8;
                }
            }
        }
        _ => {
            pred[..n * n].fill(128);
        }
    }
}

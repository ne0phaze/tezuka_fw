// ITU-T H.265 / HEVC CABAC Arithmetic Encoder & Residual Coder (Clause 9.3)

// LPS range lookup table (Table 9-40)
const RANGE_TAB_LPS: [[u8; 4]; 64] = [
    [128, 176, 208, 240], [128, 167, 197, 227], [128, 158, 187, 216], [123, 150, 178, 205],
    [116, 142, 169, 195], [111, 135, 160, 185], [105, 128, 152, 175], [100, 122, 144, 166],
    [ 95, 116, 137, 158], [ 90, 110, 130, 150], [ 85, 104, 123, 142], [ 81,  99, 117, 135],
    [ 77,  94, 111, 128], [ 73,  89, 105, 122], [ 69,  85, 100, 116], [ 66,  80,  95, 110],
    [ 62,  76,  90, 104], [ 59,  72,  86,  99], [ 56,  69,  81,  94], [ 53,  65,  77,  89],
    [ 51,  62,  73,  85], [ 48,  59,  69,  80], [ 46,  56,  66,  76], [ 43,  53,  63,  72],
    [ 41,  50,  59,  69], [ 39,  48,  56,  65], [ 37,  45,  54,  62], [ 35,  43,  51,  59],
    [ 33,  41,  48,  56], [ 32,  39,  46,  53], [ 30,  37,  43,  50], [ 29,  35,  41,  48],
    [ 27,  33,  39,  45], [ 26,  31,  37,  43], [ 24,  30,  35,  41], [ 23,  28,  33,  39],
    [ 22,  27,  32,  37], [ 21,  26,  30,  35], [ 20,  24,  29,  33], [ 19,  23,  27,  31],
    [ 18,  22,  26,  30], [ 17,  21,  25,  28], [ 16,  20,  23,  27], [ 15,  19,  22,  25],
    [ 14,  18,  21,  24], [ 14,  17,  20,  23], [ 13,  16,  19,  22], [ 12,  15,  18,  21],
    [ 12,  14,  17,  20], [ 11,  14,  16,  19], [ 11,  13,  15,  18], [ 10,  12,  15,  17],
    [ 10,  12,  14,  16], [  9,  11,  13,  15], [  9,  11,  12,  14], [  8,  10,  12,  14],
    [  8,   9,  11,  13], [  7,   9,  11,  12], [  7,   9,  10,  12], [  7,   8,  10,  11],
    [  6,   8,   9,  11], [  6,   7,   9,  10], [  6,   7,   8,   9], [  2,   2,   2,   2],
];

// State transition on LPS (Table 9-41)
const TRANS_IDX_LPS: [u8; 64] = [
     0,  0,  1,  2,  2,  4,  4,  5,  6,  7,  8,  9,  9, 11, 11, 12,
    13, 13, 15, 15, 16, 16, 18, 18, 19, 19, 21, 21, 22, 22, 23, 24,
    24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30, 31, 32, 32, 33,
    33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37, 38, 38, 63,
];

// State transition on MPS (Table 9-41)
const TRANS_IDX_MPS: [u8; 64] = [
     1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15, 16,
    17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32,
    33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48,
    49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 62, 63,
];

// Context indices in our flat ctx[135] array
pub const CTX_SPLIT_CU: usize = 0;       // 3
pub const CTX_CU_SKIP: usize = 3;        // 3
pub const CTX_PRED_MODE: usize = 6;      // 1
pub const CTX_PART_MODE: usize = 7;      // 4
pub const CTX_PREV_INTRA: usize = 11;    // 1
pub const CTX_INTRA_CHROMA: usize = 12;  // 1
pub const CTX_MERGE_FLAG: usize = 13;    // 1
pub const CTX_MVD_GT0: usize = 14;       // 1
pub const CTX_MVD_GT1: usize = 15;       // 1
pub const CTX_MVP_L0: usize = 16;        // 1
pub const CTX_RQT_ROOT_CBF: usize = 17;  // 1
pub const CTX_CBF_LUMA: usize = 18;      // 2
pub const CTX_CBF_CHROMA: usize = 20;    // 4
pub const CTX_QP_DELTA: usize = 24;      // 2
pub const CTX_LAST_X: usize = 26;        // 18
pub const CTX_LAST_Y: usize = 44;        // 18
pub const CTX_CSBF: usize = 62;          // 4
pub const CTX_SIG_COEFF: usize = 66;     // 42
pub const CTX_GT1: usize = 108;          // 24
pub const CTX_GT2: usize = 132;          // 6
pub const NUM_CTX: usize = 138;

// Init values for I-slice (initType = 0)
const INIT_I: [u8; NUM_CTX] = [
    // split_cu (3)
    139, 141, 157,
    // cu_skip (3, unused in I)
    154, 154, 154,
    // pred_mode (1, unused in I)
    154,
    // part_mode (4)
    184, 154, 154, 154,
    // prev_intra_luma_pred_flag (1)
    184,
    // intra_chroma_pred_mode (1)
    63,
    // merge_flag (1), mvd_gt0 (1), mvd_gt1 (1), mvp_l0 (1), rqt_root_cbf (1)
    154, 154, 154, 154, 154,
    // cbf_luma (2)
    111, 141,
    // cbf_chroma (4)
    94, 138, 182, 154,
    // cu_qp_delta_abs (2)
    154, 154,
    // last_sig_coeff_x_prefix (18)
    110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111, 79, 108, 123, 63,
    // last_sig_coeff_y_prefix (18)
    110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111, 79, 108, 123, 63,
    // coded_sub_block_flag (4)
    91, 171, 134, 141,
    // sig_coeff_flag (42)
    111, 111, 125, 110, 110, 94, 124, 108, 124, 107, 125, 141, 179, 153, 125, 107, 125, 141, 179, 153, 125,
    107, 125, 141, 179, 153, 125, 140, 139, 182, 182, 152, 136, 152, 136, 153, 136, 139, 111, 136, 139, 111,
    // coeff_abs_level_greater1_flag (24)
    140, 92, 137, 138, 140, 152, 138, 139, 153, 74, 149, 92, 139, 107, 122, 152,
    140, 179, 166, 182, 140, 227, 122, 197,
    // coeff_abs_level_greater2_flag (6)
    138, 153, 136, 167, 152, 152,
];

// Init values for P-slice (initType = 1, cabac_init_flag = 0)
const INIT_P: [u8; NUM_CTX] = [
    // split_cu (3)
    107, 139, 126,
    // cu_skip (3)
    197, 185, 201,
    // pred_mode (1)
    149,
    // part_mode (4)
    154, 139, 154, 154,
    // prev_intra_luma_pred_flag (1)
    154,
    // intra_chroma_pred_mode (1)
    152,
    // merge_flag (1), mvd_gt0 (1), mvd_gt1 (1), mvp_l0 (1), rqt_root_cbf (1)
    110, 140, 198, 168, 79,
    // cbf_luma (2)
    153, 111,
    // cbf_chroma (4)
    149, 107, 167, 154,
    // cu_qp_delta_abs (2)
    154, 154,
    // last_sig_coeff_x_prefix (18)
    125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95, 94, 108, 123, 108,
    // last_sig_coeff_y_prefix (18)
    125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95, 94, 108, 123, 108,
    // coded_sub_block_flag (4)
    121, 140, 61, 154,
    // sig_coeff_flag (42)
    155, 154, 139, 153, 139, 123, 123, 63, 153, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154,
    166, 183, 140, 136, 153, 154, 170, 153, 123, 123, 107, 121, 107, 121, 167, 151, 183, 140, 151, 183, 140,
    // coeff_abs_level_greater1_flag (24)
    154, 196, 196, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136, 137,
    169, 194, 166, 167, 154, 167, 137, 182,
    // coeff_abs_level_greater2_flag (6)
    107, 167, 91, 122, 107, 167,
];

// 4x4 scan tables: [scan_idx][pos] = (x, y)
// 0 = up-right diagonal, 1 = horizontal, 2 = vertical
pub const SCAN_4X4: [[(u8, u8); 16]; 3] = [
    // Diagonal (up-right)
    [
        (0,0), (0,1), (1,0), (0,2), (1,1), (2,0), (0,3), (1,2),
        (2,1), (3,0), (1,3), (2,2), (3,1), (2,3), (3,2), (3,3),
    ],
    // Horizontal
    [
        (0,0), (1,0), (2,0), (3,0), (0,1), (1,1), (2,1), (3,1),
        (0,2), (1,2), (2,2), (3,2), (0,3), (1,3), (2,3), (3,3),
    ],
    // Vertical
    [
        (0,0), (0,1), (0,2), (0,3), (1,0), (1,1), (1,2), (1,3),
        (2,0), (2,1), (2,2), (2,3), (3,0), (3,1), (3,2), (3,3),
    ],
];

// 2x2 sub-block scan (for 8x8 TU)
pub const SCAN_2X2: [[(u8, u8); 4]; 3] = [
    [(0,0), (0,1), (1,0), (1,1)], // diagonal
    [(0,0), (1,0), (0,1), (1,1)], // horizontal
    [(0,0), (0,1), (1,0), (1,1)], // vertical
];

const CTX_IDX_MAP_4X4: [u8; 16] = [
    0, 1, 4, 5,
    2, 3, 4, 5,
    6, 6, 8, 8,
    7, 7, 8, 8,
];

// Last-sig-coeff prefix table for 0..15 (ITU-T H.265 Table 9-36)
const GROUP_IDX: [u8; 16] = [0, 1, 2, 3, 4, 4, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7];
const MIN_IN_GROUP: [u8; 8] = [0, 1, 2, 3, 4, 6, 8, 12];

pub struct CabacEncoder {
    pub out: Vec<u8>,
    low: u32,
    range: u32,
    bits_left: i32,
    num_buffered_bytes: u32,
    buffered_byte: u8,
    // Each context packed as (state << 1) | mps
    ctx: [u8; NUM_CTX],
}

impl CabacEncoder {
    pub fn new(cap: usize) -> Self {
        Self {
            out: Vec::with_capacity(cap),
            low: 0,
            range: 510,
            bits_left: 23,
            num_buffered_bytes: 0,
            buffered_byte: 0xFF,
            ctx: [0; NUM_CTX],
        }
    }

    pub fn init(&mut self, is_idr: bool, slice_qp: i32) {
        self.out.clear();
        self.low = 0;
        self.range = 510;
        self.bits_left = 23;
        self.num_buffered_bytes = 0;
        self.buffered_byte = 0xFF;

        let qp = slice_qp.clamp(0, 51);
        let init_tab = if is_idr { &INIT_I } else { &INIT_P };
        for i in 0..NUM_CTX {
            let iv = init_tab[i] as i32;
            let slope = (iv >> 4) * 5 - 45;
            let offset = ((iv & 15) << 3) - 16;
            let pre = (((slope * qp) >> 4) + offset).clamp(1, 126);
            let (state, mps) = if pre <= 63 {
                ((63 - pre) as u8, 0u8)
            } else {
                ((pre - 64) as u8, 1u8)
            };
            self.ctx[i] = (state << 1) | mps;
        }
    }

    #[inline]
    pub fn byte_len(&self) -> usize {
        self.out.len() + self.num_buffered_bytes as usize
    }

    #[inline]
    fn write_out(&mut self) {
        let lead_byte = (self.low >> (24 - self.bits_left)) as i32;
        self.bits_left += 8;
        self.low &= 0xFFFF_FFFFu32 >> self.bits_left;

        if lead_byte == 0xFF {
            self.num_buffered_bytes += 1;
        } else {
            if self.num_buffered_bytes > 0 {
                let carry = (lead_byte >> 8) as u8;
                let byte = self.buffered_byte.wrapping_add(carry);
                self.out.push(byte);
                let fill = (0xFFu8).wrapping_add(carry);
                for _ in 1..self.num_buffered_bytes {
                    self.out.push(fill);
                }
            }
            self.num_buffered_bytes = 1;
            self.buffered_byte = (lead_byte & 0xFF) as u8;
        }
    }

    #[inline]
    pub fn encode_bin(&mut self, ctx_idx: usize, bin: u8) {
        let c = self.ctx[ctx_idx];
        let state = (c >> 1) as usize;
        let mps = c & 1;
        let lps_range = RANGE_TAB_LPS[state][((self.range >> 6) & 3) as usize] as u32;
        self.range -= lps_range;

        if bin != mps {
            let num_bits = (lps_range.leading_zeros() as i32) - 23; // 9 - bitlen
            self.low += self.range;
            self.range = lps_range << num_bits;
            self.low <<= num_bits;
            self.bits_left -= num_bits;
            let next_mps = if state == 0 { mps ^ 1 } else { mps };
            let next_state = TRANS_IDX_LPS[state];
            self.ctx[ctx_idx] = (next_state << 1) | next_mps;
            if self.bits_left < 12 {
                self.write_out();
            }
        } else {
            let next_state = TRANS_IDX_MPS[state];
            self.ctx[ctx_idx] = (next_state << 1) | mps;
            if self.range < 256 {
                self.range <<= 1;
                self.low <<= 1;
                self.bits_left -= 1;
                if self.bits_left < 12 {
                    self.write_out();
                }
            }
        }
    }

    #[inline]
    pub fn encode_bypass(&mut self, bin: u32) {
        self.low <<= 1;
        if (bin & 1) != 0 {
            self.low += self.range;
        }
        self.bits_left -= 1;
        if self.bits_left < 12 {
            self.write_out();
        }
    }

    #[inline]
    pub fn encode_bypass_bins(&mut self, val: u32, mut num_bins: i32) {
        while num_bins > 8 {
            num_bins -= 8;
            let pattern = (val >> num_bins) & 0xFF;
            self.low <<= 8;
            self.low += self.range * pattern;
            self.bits_left -= 8;
            if self.bits_left < 12 {
                self.write_out();
            }
        }
        if num_bins > 0 {
            let pattern = val & ((1u32 << num_bins) - 1);
            self.low <<= num_bins;
            self.low += self.range * pattern;
            self.bits_left -= num_bins;
            if self.bits_left < 12 {
                self.write_out();
            }
        }
    }

    pub fn encode_terminate(&mut self, bin: u8) {
        self.range -= 2;
        if bin != 0 {
            self.low += self.range;
            self.low <<= 7;
            self.range = 2 << 7;
            self.bits_left -= 7;
            if self.bits_left < 12 {
                self.write_out();
            }
            self.finish();
        } else if self.range < 256 {
            self.range <<= 1;
            self.low <<= 1;
            self.bits_left -= 1;
            if self.bits_left < 12 {
                self.write_out();
            }
        }
    }

    fn finish(&mut self) {
        if (self.low >> (32 - self.bits_left)) != 0 {
            self.out.push(self.buffered_byte.wrapping_add(1));
            for _ in 1..self.num_buffered_bytes {
                self.out.push(0x00);
            }
            self.low -= 1u32 << (32 - self.bits_left);
        } else if self.num_buffered_bytes > 0 {
            self.out.push(self.buffered_byte);
            for _ in 1..self.num_buffered_bytes {
                self.out.push(0xFF);
            }
        }
        let mut total_bits = 24 - self.bits_left; // exact number of remaining CABAC bits
        let mut shifted = (self.low >> 8) & ((1u32 << total_bits) - 1);
        // Append rbsp_stop_one_bit (1)
        shifted = (shifted << 1) | 1;
        total_bits += 1;
        // Pad to byte boundary with zeros
        let pad = (8 - (total_bits & 7)) & 7;
        shifted <<= pad;
        total_bits += pad;
        while total_bits > 0 {
            total_bits -= 8;
            self.out.push(((shifted >> total_bits) & 0xFF) as u8);
        }
    }

    pub fn encode_eg_bypass(&mut self, val: u32, mut k: u32) {
        let mut v = val;
        let mut prefix_ones = 0u32;
        while v >= (1u32 << k) {
            v -= 1u32 << k;
            k += 1;
            prefix_ones += 1;
        }
        if prefix_ones > 0 {
            self.encode_bypass_bins((1u32 << prefix_ones) - 1, prefix_ones as i32);
        }
        self.encode_bypass(0);
        if k > 0 {
            self.encode_bypass_bins(v, k as i32);
        }
    }

    pub fn encode_mvd(&mut self, dx: i32, dy: i32) {
        let ax = dx.unsigned_abs();
        let ay = dy.unsigned_abs();
        self.encode_bin(CTX_MVD_GT0, if ax > 0 { 1 } else { 0 });
        self.encode_bin(CTX_MVD_GT0, if ay > 0 { 1 } else { 0 });
        if ax > 0 {
            self.encode_bin(CTX_MVD_GT1, if ax > 1 { 1 } else { 0 });
        }
        if ay > 0 {
            self.encode_bin(CTX_MVD_GT1, if ay > 1 { 1 } else { 0 });
        }
        if ax > 0 {
            if ax > 1 {
                self.encode_eg_bypass(ax - 2, 1);
            }
            self.encode_bypass(if dx < 0 { 1 } else { 0 });
        }
        if ay > 0 {
            if ay > 1 {
                self.encode_eg_bypass(ay - 2, 1);
            }
            self.encode_bypass(if dy < 0 { 1 } else { 0 });
        }
    }

    pub fn encode_cu_qp_delta(&mut self, delta: i32) {
        let abs_d = delta.unsigned_abs();
        let prefix = abs_d.min(5);
        for i in 0..prefix {
            self.encode_bin(if i == 0 { CTX_QP_DELTA } else { CTX_QP_DELTA + 1 }, 1);
        }
        if prefix < 5 {
            self.encode_bin(if prefix == 0 { CTX_QP_DELTA } else { CTX_QP_DELTA + 1 }, 0);
        } else {
            self.encode_eg_bypass(abs_d - 5, 0);
        }
        if abs_d > 0 {
            self.encode_bypass(if delta < 0 { 1 } else { 0 });
        }
    }

    fn encode_last_sig_xy(&mut self, last_x: usize, last_y: usize, log2_size: usize, is_chroma: bool) {
        let max_prefix = ((log2_size << 1) - 1) as usize;
        let gx = GROUP_IDX[last_x] as usize;
        let gy = GROUP_IDX[last_y] as usize;

        let (ctx_off, ctx_shift) = if !is_chroma {
            (3 * (log2_size - 2) + ((log2_size - 1) >> 2), (log2_size + 1) >> 2)
        } else {
            (15, log2_size - 2)
        };

        // last_sig_coeff_x_prefix (truncated unary up to max_prefix)
        for b in 0..gx {
            self.encode_bin(CTX_LAST_X + ctx_off + (b >> ctx_shift), 1);
        }
        if gx < max_prefix {
            self.encode_bin(CTX_LAST_X + ctx_off + (gx >> ctx_shift), 0);
        }

        // last_sig_coeff_y_prefix
        for b in 0..gy {
            self.encode_bin(CTX_LAST_Y + ctx_off + (b >> ctx_shift), 1);
        }
        if gy < max_prefix {
            self.encode_bin(CTX_LAST_Y + ctx_off + (gy >> ctx_shift), 0);
        }

        // Suffixes (fixed-length bypass)
        if gx > 3 {
            let nbits = ((gx - 2) >> 1) as i32;
            let suf = (last_x - MIN_IN_GROUP[gx] as usize) as u32;
            self.encode_bypass_bins(suf, nbits);
        }
        if gy > 3 {
            let nbits = ((gy - 2) >> 1) as i32;
            let suf = (last_y - MIN_IN_GROUP[gy] as usize) as u32;
            self.encode_bypass_bins(suf, nbits);
        }
    }

    /// Encode a non-zero residual transform block (`log2_size` = 2, 3, or 4 -> 4x4, 8x8, 16x16).
    /// `coeffs` is row-major `size * size`.
    /// `scan_idx`: 0 = diagonal, 1 = horizontal, 2 = vertical.
    pub fn encode_residual(&mut self, coeffs: &[i16], log2_size: usize, is_chroma: bool, scan_idx: usize) {
        let size = 1usize << log2_size;
        let sb_dim = size >> 2; // 1, 2, or 4
        let num_sb = sb_dim * sb_dim;

        // Sub-block scan coordinates (xs, ys) for each sub-block index
        let sb_scan: &[(u8, u8)] = match log2_size {
            2 => &[(0, 0)],
            3 => &SCAN_2X2[scan_idx],
            _ => &SCAN_4X4[scan_idx], // 16x16 always uses scan_idx = 0 (diagonal)
        };
        let coeff_scan = &SCAN_4X4[scan_idx];

        // Find last non-zero coefficient in scan order & record coded sub-blocks
        let mut last_sb_idx: usize = 0;
        let mut last_pos_in_sb: usize = 0;
        let mut last_x: usize = 0;
        let mut last_y: usize = 0;
        let mut csbf = [0u8; 16]; // indexed by ys * 4 + xs
        let mut found_last = false;

        for sb_i in (0..num_sb).rev() {
            let (xs, ys) = (sb_scan[sb_i].0 as usize, sb_scan[sb_i].1 as usize);
            for pos in (0..16).rev() {
                let (cx, cy) = (coeff_scan[pos].0 as usize, coeff_scan[pos].1 as usize);
                let x = (xs << 2) + cx;
                let y = (ys << 2) + cy;
                if coeffs[y * size + x] != 0 {
                    csbf[(ys << 2) + xs] = 1;
                    if !found_last {
                        found_last = true;
                        last_sb_idx = sb_i;
                        last_pos_in_sb = pos;
                        last_x = x;
                        last_y = y;
                    }
                    break;
                }
            }
        }
        if !found_last {
            return;
        }

        // 1. last_sig_coeff_x / y (ITU-T H.265 Clause 7.3.8.11: swap X and Y when scanIdx == 2!)
        if scan_idx == 2 {
            self.encode_last_sig_xy(last_y, last_x, log2_size, is_chroma);
        } else {
            self.encode_last_sig_xy(last_x, last_y, log2_size, is_chroma);
        }

        // Track coded sub-blocks as decoder sees them (reverse scan order)
        let mut dec_csbf = [0u8; 16];
        let mut last_gt1_ctx: usize = 1;

        for sb_i in (0..=last_sb_idx).rev() {
            let (xs, ys) = (sb_scan[sb_i].0 as usize, sb_scan[sb_i].1 as usize);
            let is_last_sb = sb_i == last_sb_idx;
            let is_dc_sb = sb_i == 0;

            let right_csbf = if xs + 1 < sb_dim { dec_csbf[(ys << 2) + xs + 1] } else { 0 };
            let bot_csbf = if ys + 1 < sb_dim { dec_csbf[((ys + 1) << 2) + xs] } else { 0 };

            let coded = if is_last_sb || is_dc_sb {
                if is_last_sb {
                    dec_csbf[(ys << 2) + xs] = 1;
                }
                true
            } else {
                let c = csbf[(ys << 2) + xs];
                let csbf_ctx = (if is_chroma { 2 } else { 0 }) + ((right_csbf | bot_csbf) as usize);
                self.encode_bin(CTX_CSBF + csbf_ctx, c);
                if c != 0 {
                    dec_csbf[(ys << 2) + xs] = 1;
                }
                c != 0
            };

            if !coded {
                continue;
            }

            let infer_sb_dc = !is_last_sb && !is_dc_sb;
            let start_pos = if is_last_sb { last_pos_in_sb } else { 15 };
            let prev_csbf = right_csbf + (bot_csbf << 1);

            // Collect non-zero coefficients in this sub-block (in reverse scan order)
            let mut nz_levels = [0i16; 16];
            let mut nz_count: usize = 0;

            for pos in (0..=start_pos).rev() {
                let (cx, cy) = (coeff_scan[pos].0 as usize, coeff_scan[pos].1 as usize);
                let x = (xs << 2) + cx;
                let y = (ys << 2) + cy;
                let cval = coeffs[y * size + x];
                let sig = if cval != 0 { 1u8 } else { 0u8 };

                let is_last_pos = is_last_sb && pos == last_pos_in_sb;
                let is_inferred_dc = infer_sb_dc && pos == 0 && nz_count == 0;

                if !is_last_pos && !is_inferred_dc {
                    let sig_ctx = if log2_size == 2 {
                        let base = CTX_IDX_MAP_4X4[(y << 2) + x] as usize;
                        if is_chroma { 27 + base } else { base }
                    } else if x == 0 && y == 0 {
                        if is_chroma { 27 } else { 0 }
                    } else {
                        let mut sc: usize = match prev_csbf {
                            0 => if cx + cy == 0 { 2 } else if cx + cy < 3 { 1 } else { 0 },
                            1 => if cy == 0 { 2 } else if cy == 1 { 1 } else { 0 },
                            2 => if cx == 0 { 2 } else if cx == 1 { 1 } else { 0 },
                            _ => 2,
                        };
                        if !is_chroma {
                            if xs + ys > 0 { sc += 3; }
                            if log2_size == 3 {
                                sc += if scan_idx == 0 { 9 } else { 15 };
                            } else {
                                sc += 21;
                            }
                            sc
                        } else {
                            sc += if log2_size == 3 { 9 } else { 12 };
                            27 + sc
                        }
                    };
                    self.encode_bin(CTX_SIG_COEFF + sig_ctx, sig);
                }

                if sig != 0 {
                    nz_levels[nz_count] = cval;
                    nz_count += 1;
                }
            }

            if nz_count == 0 {
                continue;
            }

            // Compute ctxSet for gt1 / gt2 (Clause 9.3.4.2.6)
            let mut ctx_set: usize = if sb_i > 0 && !is_chroma { 2 } else { 0 };
            if last_gt1_ctx == 0 {
                ctx_set += 1;
            }

            // 2. coeff_abs_level_greater1_flag (up to first 8 non-zero coeffs)
            let num_gt1 = nz_count.min(8);
            let mut gt1_ctx: usize = 1;
            let mut first_gt1_idx: Option<usize> = None;

            for i in 0..num_gt1 {
                let abs_c = nz_levels[i].unsigned_abs();
                let gt1 = if abs_c > 1 { 1u8 } else { 0u8 };
                let ctx_inc = (if is_chroma { 16 } else { 0 }) + ctx_set * 4 + gt1_ctx;
                self.encode_bin(CTX_GT1 + ctx_inc, gt1);
                if gt1 != 0 {
                    gt1_ctx = 0;
                    if first_gt1_idx.is_none() {
                        first_gt1_idx = Some(i);
                    }
                } else if gt1_ctx > 0 && gt1_ctx < 3 {
                    gt1_ctx += 1;
                }
            }
            last_gt1_ctx = gt1_ctx;

            // 3. coeff_abs_level_greater2_flag (only for first coeff > 1)
            if let Some(fi) = first_gt1_idx {
                let abs_c = nz_levels[fi].unsigned_abs();
                let gt2 = if abs_c > 2 { 1u8 } else { 0u8 };
                let ctx_inc = (if is_chroma { 4 } else { 0 }) + ctx_set;
                self.encode_bin(CTX_GT2 + ctx_inc, gt2);
            }

            // 4. coeff_sign_flag (bypass; sign_data_hiding_enabled_flag = 0)
            for i in 0..nz_count {
                self.encode_bypass(if nz_levels[i] < 0 { 1 } else { 0 });
            }

            // 5. coeff_abs_level_remaining (Golomb-Rice + Exp-Golomb bypass, Clause 9.3.3.11)
            let mut c_rice_param: u32 = 0;
            for i in 0..nz_count {
                let abs_c = nz_levels[i].unsigned_abs() as u32;
                let base_level: u32 = if i < 8 {
                    if Some(i) == first_gt1_idx {
                        3
                    } else if abs_c > 1 {
                        2
                    } else {
                        1
                    }
                } else {
                    1
                };
                if abs_c >= base_level {
                    // Only emit remaining when base_level reached:
                    // - For i == first_gt1_idx: emitted if abs_c > 2 (base_level = 3)
                    // - For other i < 8: emitted if abs_c > 1 (base_level = 2)
                    // - For i >= 8: always emitted (base_level = 1)
                    let emit_rem = if Some(i) == first_gt1_idx {
                        abs_c >= 3
                    } else if i < 8 {
                        abs_c >= 2
                    } else {
                        true
                    };
                    if emit_rem {
                        let rem = abs_c - base_level;
                        self.encode_coeff_remaining(rem, c_rice_param);
                        if abs_c > (3u32 << c_rice_param) {
                            c_rice_param = (c_rice_param + 1).min(4);
                        }
                    }
                }
            }
        }
    }

    fn encode_coeff_remaining(&mut self, rem: u32, r_param: u32) {
        let thresh = 3u32 << r_param;
        if rem < thresh {
            let prefix = rem >> r_param;
            for _ in 0..prefix {
                self.encode_bypass(1);
            }
            self.encode_bypass(0);
            if r_param > 0 {
                self.encode_bypass_bins(rem & ((1u32 << r_param) - 1), r_param as i32);
            }
        } else {
            // Prefix = 3 + floor(log2((rem >> r_param) - 3 + 1)) -> ITU-T H.265 Clause 9.3.3.11
            let mut val = (rem >> r_param) - 3;
            let mut eg_len = 0u32;
            while val >= (1u32 << eg_len) {
                val -= 1u32 << eg_len;
                eg_len += 1;
            }
            let prefix_ones = 3 + eg_len;
            self.encode_bypass_bins((1u32 << prefix_ones) - 1, prefix_ones as i32);
            self.encode_bypass(0);
            let suf_bits = eg_len + r_param;
            if suf_bits > 0 {
                let suf = (val << r_param) | (rem & ((1u32 << r_param) - 1));
                self.encode_bypass_bins(suf, suf_bits as i32);
            }
        }
    }
}

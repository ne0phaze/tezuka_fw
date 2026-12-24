// Zero-dependency pure-Rust MPEG-1 Layer II (MP2) 48 kHz Stereo/Mono WASM Encoder
// Conforms to ISO/IEC 11172-3 (Tables B.2a for 128/192 kbps stereo, B.2c for 64/96 kbps stereo & 32/48 kbps mono).
// Exports a tiny zero-allocation C ABI for direct WebAssembly.instantiate() in browser workers.

use core::f32::consts::PI;

const SBLIMIT_MAX: usize = 27;
const N_SAMPLES: usize = 1152;
const MAX_FRAME_BYTES: usize = 576;

// Quantizer descriptor: (steps, bits_per_group_or_sample, grouped)
// If grouped == true, 3 consecutive samples are packed into `bits` bits: c = s0 + steps*(s1 + steps*s2).
// If grouped == false, each sample uses `bits` bits directly (3 * bits per granule).
#[derive(Clone, Copy)]
struct QuantSpec {
    steps: u32,
    bits: u8,
    grouped: bool,
    snr_db: f32,
}

const Q_NONE: QuantSpec = QuantSpec { steps: 0, bits: 0, grouped: false, snr_db: 0.0 };
const Q_3: QuantSpec    = QuantSpec { steps: 3, bits: 5, grouped: true,  snr_db: 7.0 };
const Q_5: QuantSpec    = QuantSpec { steps: 5, bits: 7, grouped: true,  snr_db: 11.0 };
const Q_7: QuantSpec    = QuantSpec { steps: 7, bits: 3, grouped: false, snr_db: 16.0 };
const Q_9: QuantSpec    = QuantSpec { steps: 9, bits: 10, grouped: true, snr_db: 20.8 };
const Q_15: QuantSpec   = QuantSpec { steps: 15, bits: 4, grouped: false, snr_db: 25.3 };
const Q_31: QuantSpec   = QuantSpec { steps: 31, bits: 5, grouped: false, snr_db: 31.6 };
const Q_63: QuantSpec   = QuantSpec { steps: 63, bits: 6, grouped: false, snr_db: 37.8 };
const Q_127: QuantSpec  = QuantSpec { steps: 127, bits: 7, grouped: false, snr_db: 43.9 };
const Q_255: QuantSpec  = QuantSpec { steps: 255, bits: 8, grouped: false, snr_db: 50.0 };
const Q_511: QuantSpec  = QuantSpec { steps: 511, bits: 9, grouped: false, snr_db: 56.0 };
const Q_1023: QuantSpec = QuantSpec { steps: 1023, bits: 10, grouped: false, snr_db: 62.1 };
const Q_2047: QuantSpec = QuantSpec { steps: 2047, bits: 11, grouped: false, snr_db: 68.1 };
const Q_4095: QuantSpec = QuantSpec { steps: 4095, bits: 12, grouped: false, snr_db: 74.1 };
const Q_8191: QuantSpec = QuantSpec { steps: 8191, bits: 13, grouped: false, snr_db: 80.2 };
const Q_16383: QuantSpec = QuantSpec { steps: 16383, bits: 14, grouped: false, snr_db: 86.2 };
const Q_32767: QuantSpec = QuantSpec { steps: 32767, bits: 15, grouped: false, snr_db: 92.2 };
const Q_65535: QuantSpec = QuantSpec { steps: 65535, bits: 16, grouped: false, snr_db: 98.2 };

// ISO/IEC 11172-3 Table B.2a (48 kHz, >= 56 kbps/ch -> 128k / 192k stereo, sblimit = 27)
const T2A_0_2: [QuantSpec; 16] = [
    Q_NONE, Q_3, Q_7, Q_15, Q_31, Q_63, Q_127, Q_255,
    Q_511, Q_1023, Q_2047, Q_4095, Q_8191, Q_16383, Q_32767, Q_65535,
];
const T2A_3_10: [QuantSpec; 16] = [
    Q_NONE, Q_3, Q_5, Q_7, Q_9, Q_15, Q_31, Q_63,
    Q_127, Q_255, Q_511, Q_1023, Q_2047, Q_4095, Q_8191, Q_65535,
];
const T2A_11_22: [QuantSpec; 8] = [
    Q_NONE, Q_3, Q_5, Q_7, Q_9, Q_15, Q_31, Q_65535,
];
const T2A_23_26: [QuantSpec; 4] = [
    Q_NONE, Q_3, Q_5, Q_65535,
];

// ISO/IEC 11172-3 Table B.2c (48 kHz, 32..48 kbps/ch -> 64k / 96k stereo, sblimit = 8)
const T2C_0_1: [QuantSpec; 16] = [
    Q_NONE, Q_3, Q_5, Q_9, Q_15, Q_31, Q_63, Q_127,
    Q_255, Q_511, Q_1023, Q_2047, Q_4095, Q_8191, Q_16383, Q_32767,
];
const T2C_2_7: [QuantSpec; 8] = [
    Q_NONE, Q_3, Q_5, Q_9, Q_15, Q_31, Q_63, Q_127,
];

// Rough perceptual hearing threshold offset (dB) per subband at 48 kHz (750 Hz/subband)
// so greedy bit allocation prioritizes vocal/midrange clarity over ultrasonic tails.
const ATH_OFFSET_DB: [f32; 27] = [
    0.0, 0.0, -2.0, -4.0, -5.0, -5.0, -4.0, -2.0,
    0.0, 1.5, 3.0, 4.5, 6.0, 8.0, 10.0, 12.0,
    14.0, 16.0, 18.0, 20.0, 23.0, 26.0, 29.0, 32.0,
    35.0, 38.0, 42.0,
];

fn quant_table(use_2c: bool, sb: usize) -> (&'static [QuantSpec], u8) {
    if use_2c {
        if sb < 2 { (&T2C_0_1, 4) } else { (&T2C_2_7, 3) }
    } else if sb < 3 {
        (&T2A_0_2, 4)
    } else if sb < 11 {
        (&T2A_3_10, 4)
    } else if sb < 23 {
        (&T2A_11_22, 3)
    } else {
        (&T2A_23_26, 2)
    }
}

fn bits_per_frame_for_q(q: QuantSpec) -> i32 {
    if q.steps == 0 {
        0
    } else if q.grouped {
        12 * (q.bits as i32)
    } else {
        36 * (q.bits as i32)
    }
}

const PROTO_HALF: [f32; 257] = [
    0.000000000e+00f32, -5.842877662e-07f32, -7.126326350e-07f32, -7.233493550e-07f32, -1.087140481e-06f32, -7.548486630e-07f32,
    -9.014078653e-07f32, -1.346740890e-06f32, 0.000000000e+00f32, -1.389316773e-06f32, -1.081254630e-06f32, -1.095152127e-06f32,
    -1.045390828e-06f32, -5.253566633e-07f32, -9.767016203e-07f32, -6.805294035e-06f32, -8.728051413e-06f32, -7.764729522e-06f32,
    -4.404599920e-06f32, -2.010939927e-06f32, -3.139309837e-06f32, -3.900367209e-06f32, -4.698472089e-06f32, -6.035015860e-06f32,
    -6.381437084e-06f32, -6.147041134e-06f32, -8.144967389e-06f32, -7.876065993e-06f32, -9.535441633e-06f32, -9.875583214e-06f32,
    -1.195538693e-05f32, -1.353750957e-05f32, -1.348718155e-05f32, -1.431930227e-05f32, -1.514096834e-05f32, -1.860431060e-05f32,
    -1.974102285e-05f32, -2.178045145e-05f32, -2.426812925e-05f32, -2.492030130e-05f32, -2.743910512e-05f32, -2.912473759e-05f32,
    -3.221248099e-05f32, -3.468180528e-05f32, -3.785937054e-05f32, -4.016897157e-05f32, -4.167163134e-05f32, -4.836478098e-05f32,
    -5.131790653e-05f32, -5.220252293e-05f32, -5.442586498e-05f32, -5.841053600e-05f32, -6.384567643e-05f32, -6.641176767e-05f32,
    -6.952947211e-05f32, -7.409732954e-05f32, -7.739572028e-05f32, -8.067873251e-05f32, -8.435786720e-05f32, -8.700791813e-05f32,
    -8.939955481e-05f32, -9.312454665e-05f32, -9.599421422e-05f32, -9.977534136e-05f32, -1.011538616e-04f32, -1.031676127e-04f32,
    -1.068502868e-04f32, -1.069239148e-04f32, -1.095575786e-04f32, -1.091135083e-04f32, -1.090302056e-04f32, -1.078665247e-04f32,
    -1.069619711e-04f32, -1.053916530e-04f32, -1.024342831e-04f32, -9.894311369e-05f32, -9.548471501e-05f32, -8.903573086e-05f32,
    -8.433897429e-05f32, -7.784439985e-05f32, -6.998124391e-05f32, -6.140408454e-05f32, -5.247246174e-05f32, -4.016897157e-05f32,
    -2.649507914e-05f32, -1.345049668e-05f32, 1.773584662e-06f32, 1.721359144e-05f32, 3.506659530e-05f32, 5.302970442e-05f32,
    7.320859689e-05f32, 9.523738450e-05f32, 1.156995588e-04f32, 1.402087511e-04f32, 1.658047197e-04f32, 1.906182668e-04f32,
    2.191667002e-04f32, 2.469604250e-04f32, 2.776525349e-04f32, 3.080162383e-04f32, 3.389443369e-04f32, 3.721493854e-04f32,
    4.044646869e-04f32, 4.376131401e-04f32, 4.725179440e-04f32, 5.066865465e-04f32, 5.425589716e-04f32, 5.773093370e-04f32,
    6.116152256e-04f32, 6.469837387e-04f32, 6.796144355e-04f32, 7.155845127e-04f32, 7.512587963e-04f32, 7.813444022e-04f32,
    8.080762378e-04f32, 8.388101766e-04f32, 8.659184215e-04f32, 8.919239592e-04f32, 9.148919514e-04f32, 9.358122579e-04f32,
    9.539094312e-04f32, 9.697056475e-04f32, 9.817175920e-04f32, 9.895069942e-04f32, 9.938577038e-04f32, 9.958261666e-04f32,
    9.916293908e-04f32, 9.836676360e-04f32, 9.710770718e-04f32, 9.538991737e-04f32, 9.300019952e-04f32, 9.027016200e-04f32,
    8.692928430e-04f32, 8.289565170e-04f32, 7.834743457e-04f32, 7.317511744e-04f32, 6.742577614e-04f32, 6.104935425e-04f32,
    5.398674415e-04f32, 4.615095441e-04f32, 3.789135266e-04f32, 2.893552321e-04f32, 1.912373010e-04f32, 8.896947473e-05f32,
    -2.417663361e-05f32, -1.407259829e-04f32, -2.579195236e-04f32, -3.880942206e-04f32, -5.222368662e-04f32, -6.623276919e-04f32,
    -8.065052608e-04f32, -9.563540491e-04f32, -1.110828017e-03f32, -1.270358966e-03f32, -1.432496924e-03f32, -1.598698536e-03f32,
    -1.766200772e-03f32, -1.937169632e-03f32, -2.110560170e-03f32, -2.283635324e-03f32, -2.457364479e-03f32, -2.630371090e-03f32,
    -2.802950818e-03f32, -2.973541994e-03f32, -3.142452558e-03f32, -3.306940290e-03f32, -3.467037810e-03f32, -3.622531640e-03f32,
    -3.771697586e-03f32, -3.915875031e-03f32, -4.048816849e-03f32, -4.174570221e-03f32, -4.290748771e-03f32, -4.397442054e-03f32,
    -4.489097373e-03f32, -4.568000367e-03f32, -4.632517405e-03f32, -4.686449461e-03f32, -4.729877073e-03f32, -4.749419021e-03f32,
    -4.752279271e-03f32, -4.736879569e-03f32, -4.704408049e-03f32, -4.649375742e-03f32, -4.572942723e-03f32, -4.477338216e-03f32,
    -4.358103438e-03f32, -4.216235444e-03f32, -4.048734007e-03f32, -3.859530178e-03f32, -3.643752235e-03f32, -3.401693609e-03f32,
    -3.134420993e-03f32, -2.841908368e-03f32, -2.521797604e-03f32, -2.175150064e-03f32, -1.800787156e-03f32, -1.399605763e-03f32,
    -9.712322933e-04f32, -5.149358416e-04f32, -3.382054220e-05f32, 4.758182663e-04f32, 1.011762752e-03f32, 1.573499051e-03f32,
    2.161703597e-03f32, 2.775115323e-03f32, 3.410826204e-03f32, 4.071468276e-03f32, 4.755434868e-03f32, 5.461519187e-03f32,
    6.189129132e-03f32, 6.937606206e-03f32, 7.704182548e-03f32, 8.486645805e-03f32, 9.289139133e-03f32, 1.010359501e-02f32,
    1.093397946e-02f32, 1.177598996e-02f32, 1.262719926e-02f32, 1.348967588e-02f32, 1.435917457e-02f32, 1.523408507e-02f32,
    1.611350204e-02f32, 1.699554801e-02f32, 1.787658479e-02f32, 1.875755893e-02f32, 1.963491462e-02f32, 2.050758201e-02f32,
    2.137271518e-02f32, 2.222956994e-02f32, 2.307399683e-02f32, 2.390782666e-02f32, 2.472470301e-02f32, 2.552792799e-02f32,
    2.631260088e-02f32, 2.707515097e-02f32, 2.781588147e-02f32, 2.853293591e-02f32, 2.922650167e-02f32, 2.989474578e-02f32,
    3.052926199e-02f32, 3.113342767e-02f32, 3.170912025e-02f32, 3.224944739e-02f32, 3.275613399e-02f32, 3.322702692e-02f32,
    3.366133686e-02f32, 3.405506915e-02f32, 3.441323959e-02f32, 3.473143371e-02f32, 3.500849242e-02f32, 3.524359444e-02f32,
    3.543630394e-02f32, 3.558720131e-02f32, 3.569517239e-02f32, 3.575912236e-02f32, 3.578284138e-02f32,
];

struct Mp2Enc {
    inited: bool,
    bitrate_kbps: i32,
    br_idx: u32,
    frame_bytes: usize,
    use_2c: bool,
    sblimit: usize,
    nch: usize,
    // Polyphase analysis state per channel
    fifo: [[f32; 512]; 2],
    fifo_off: [usize; 2],
    // Precomputed analysis filterbank tables
    win: [f32; 512],
    cos_m: [[f32; 64]; 32],
    // 63 ISO scale factors: sf[i] = 2^(1 - i/3)
    sf_tab: [f32; 63],
    sf_db: [f32; 63],
}

impl Mp2Enc {
    const fn new() -> Self {
        Self {
            inited: false,
            bitrate_kbps: 192,
            br_idx: 10,
            frame_bytes: 576,
            use_2c: false,
            sblimit: 27,
            nch: 2,
            fifo: [[0.0; 512]; 2],
            fifo_off: [0; 2],
            win: [0.0; 512],
            cos_m: [[0.0; 64]; 32],
            sf_tab: [0.0; 63],
            sf_db: [0.0; 63],
        }
    }

    fn init(&mut self, bitrate_kbps: i32) -> i32 {
        let (br, idx, use_2c, sblim, nch) = match bitrate_kbps {
            ..=40 => (32, 1, true, 8, 1),     // ISO 11172-3 mono 32 kbps (Table B.2c, 96 B/frame)
            41..=56 => (48, 2, true, 8, 1),   // ISO 11172-3 mono 48 kbps (Table B.2c, 144 B/frame)
            57..=80 => (64, 4, true, 8, 2),   // ISO 11172-3 stereo 64 kbps (Table B.2c, 192 B/frame)
            81..=112 => (96, 6, true, 8, 2),  // ISO 11172-3 stereo 96 kbps (Table B.2c, 288 B/frame)
            113..=160 => (128, 8, false, 27, 2),
            _ => (192, 10, false, 27, 2),
        };
        self.bitrate_kbps = br;
        self.br_idx = idx;
        self.frame_bytes = (144 * (br as usize) * 1000) / 48000;
        self.use_2c = use_2c;
        self.sblimit = sblim;
        self.nch = nch;
        self.fifo = [[0.0; 512]; 2];
        self.fifo_off = [0; 2];

        if !self.inited {
            // 512-tap equiripple QMF prototype (-90 dB stopband, centered at n = 256)
            // with ISO 11172-3 polyphase sign flip (-1)^floor(n/64).
            for n in 0..512 {
                let h = if n <= 256 { PROTO_HALF[n] } else { PROTO_HALF[512 - n] };
                let sign = if ((n / 64) & 1) != 0 { -1.0 } else { 1.0 };
                self.win[n] = h * sign;
            }
            for i in 0..32 {
                for k in 0..64 {
                    let ang = ((2 * i + 1) as f32) * ((k as i32 - 16) as f32) * (PI / 64.0);
                    self.cos_m[i][k] = ang.cos();
                }
            }
            for i in 0..63 {
                let sf = 2.0f32.powf(1.0 - (i as f32) / 3.0);
                self.sf_tab[i] = sf;
                self.sf_db[i] = 20.0 * sf.log10();
            }
            self.inited = true;
        }
        self.frame_bytes as i32
    }

    fn filter_subband(&mut self, ch: usize, pcm32: &[f32; 32], out_sb: &mut [f32; SBLIMIT_MAX]) {
        // Insert 32 new samples into ring buffer (newest at offset 0 in logical order)
        let off = (self.fifo_off[ch] + 512 - 32) & 511;
        self.fifo_off[ch] = off;
        for i in 0..32 {
            self.fifo[ch][(off + 31 - i) & 511] = pcm32[i];
        }
        // Window & fold 512 -> 64
        let mut y = [0.0f32; 64];
        for j in 0..64 {
            let mut acc = 0.0f32;
            for k in 0..8 {
                let idx = j + k * 64;
                acc += self.win[idx] * self.fifo[ch][(off + idx) & 511];
            }
            y[j] = acc;
        }
        // 32-band cosine matrix (only compute active sblimit bands)
        for sb in 0..self.sblimit {
            let mut s = 0.0f32;
            let row = &self.cos_m[sb];
            for k in 0..64 {
                s += row[k] * y[k];
            }
            out_sb[sb] = s;
        }
    }

    fn find_sf_idx(&self, peak: f32) -> usize {
        if peak <= self.sf_tab[62] {
            return 62;
        }
        // sf_tab is descending from 2.0 (idx 0) to ~1.26e-6 (idx 62)
        let mut lo = 0usize;
        let mut hi = 62usize;
        while lo < hi {
            let mid = (lo + hi + 1) >> 1;
            if self.sf_tab[mid] >= peak {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        lo
    }

    fn encode_frame(&mut self, in_l: &[f32; N_SAMPLES], in_r: &[f32; N_SAMPLES], out: &mut [u8; MAX_FRAME_BYTES]) -> i32 {
        if !self.inited {
            self.init(192);
        }
        let sblim = self.sblimit;
        let nch = self.nch;
        // 1. Subband analysis: 36 time slots x 32 samples = 1152 samples per channel
        let mut sb_samps = [[[0.0f32; 36]; SBLIMIT_MAX]; 2];
        let mut tmp_sb = [0.0f32; SBLIMIT_MAX];
        for t in 0..36 {
            let base = t * 32;
            let mut blk_l = [0.0f32; 32];
            if nch == 1 {
                for i in 0..32 {
                    blk_l[i] = 0.5 * (in_l[base + i] + in_r[base + i]);
                }
                self.filter_subband(0, &blk_l, &mut tmp_sb);
                for sb in 0..sblim {
                    sb_samps[0][sb][t] = tmp_sb[sb];
                }
            } else {
                let mut blk_r = [0.0f32; 32];
                blk_l.copy_from_slice(&in_l[base..base + 32]);
                blk_r.copy_from_slice(&in_r[base..base + 32]);
                self.filter_subband(0, &blk_l, &mut tmp_sb);
                for sb in 0..sblim {
                    sb_samps[0][sb][t] = tmp_sb[sb];
                }
                self.filter_subband(1, &blk_r, &mut tmp_sb);
                for sb in 0..sblim {
                    sb_samps[1][sb][t] = tmp_sb[sb];
                }
            }
        }

        // 2. Scale factors (3 groups of 12 subband samples) + SCFSI selection
        let mut scf = [[[62usize; 3]; SBLIMIT_MAX]; 2];
        let mut scfsi = [[2u8; SBLIMIT_MAX]; 2];
        let mut sf_bits = [[6i32; SBLIMIT_MAX]; 2];
        let mut sig_db = [[-120.0f32; SBLIMIT_MAX]; 2];

        for ch in 0..nch {
            for sb in 0..sblim {
                let mut max_all = 0.0f32;
                for g in 0..3 {
                    let mut pk = 0.0f32;
                    for j in 0..12 {
                        let a = sb_samps[ch][sb][g * 12 + j].abs();
                        if a > pk { pk = a; }
                    }
                    if pk > max_all { max_all = pk; }
                    scf[ch][sb][g] = self.find_sf_idx(pk);
                }
                let s0 = scf[ch][sb][0];
                let s1 = scf[ch][sb][1];
                let s2 = scf[ch][sb][2];
                // Merge scale factors when difference <= 2 dB (<= 1 index) using larger scale (smaller index)
                let d01 = s0.abs_diff(s1);
                let d12 = s1.abs_diff(s2);
                let d02 = s0.abs_diff(s2);
                if d01 <= 1 && d12 <= 1 && d02 <= 1 {
                    let m = s0.min(s1).min(s2);
                    scf[ch][sb] = [m, m, m];
                    scfsi[ch][sb] = 2; // 1 scale factor transmitted (6 bits)
                    sf_bits[ch][sb] = 6;
                } else if d01 <= 1 {
                    let m = s0.min(s1);
                    scf[ch][sb][0] = m;
                    scf[ch][sb][1] = m;
                    scfsi[ch][sb] = 3; // 2 scale factors: [0&1], [2] (12 bits)
                    sf_bits[ch][sb] = 12;
                } else if d12 <= 1 {
                    let m = s1.min(s2);
                    scf[ch][sb][1] = m;
                    scf[ch][sb][2] = m;
                    scfsi[ch][sb] = 1; // 2 scale factors: [0], [1&2] (12 bits)
                    sf_bits[ch][sb] = 12;
                } else {
                    scfsi[ch][sb] = 0; // 3 scale factors (18 bits)
                    sf_bits[ch][sb] = 18;
                }
                if max_all > 1e-7 {
                    sig_db[ch][sb] = 20.0 * max_all.log10() - ATH_OFFSET_DB[sb];
                } else {
                    sig_db[ch][sb] = -140.0;
                }
            }
        }

        // 3. Bit budget & greedy SNR-maximizing bit allocation
        let total_bits = (self.frame_bytes as i32) * 8;
        let mut header_and_alloc_bits = 32i32;
        for sb in 0..sblim {
            let (_, nbal) = quant_table(self.use_2c, sb);
            header_and_alloc_bits += (nch as i32) * (nbal as i32);
        }
        let mut rem_bits = total_bits - header_and_alloc_bits;
        let mut alloc = [[0usize; SBLIMIT_MAX]; 2];

        loop {
            let mut best_gain = -1e9f32;
            let mut best_ch = 0usize;
            let mut best_sb = 0usize;
            let mut best_next_idx = 0usize;
            let mut best_cost = 0i32;
            let mut found = false;

            for ch in 0..nch {
                for sb in 0..sblim {
                    let (qtab, _) = quant_table(self.use_2c, sb);
                    let cur = alloc[ch][sb];
                    if cur + 1 >= qtab.len() {
                        continue;
                    }
                    let next = cur + 1;
                    let cur_q = qtab[cur];
                    let nxt_q = qtab[next];
                    let extra_scfsi_sf = if cur == 0 { 2 + sf_bits[ch][sb] } else { 0 };
                    let cost = extra_scfsi_sf + bits_per_frame_for_q(nxt_q) - bits_per_frame_for_q(cur_q);
                    if cost > rem_bits {
                        continue;
                    }
                    // Priority = perceived signal above current quantization noise floor
                    let mnr = sig_db[ch][sb] - cur_q.snr_db;
                    if mnr > best_gain {
                        best_gain = mnr;
                        best_ch = ch;
                        best_sb = sb;
                        best_next_idx = next;
                        best_cost = cost;
                        found = true;
                    }
                }
            }
            if !found || best_gain < -78.0 {
                break;
            }
            alloc[best_ch][best_sb] = best_next_idx;
            rem_bits -= best_cost;
        }

        // 4. Bitstream packing (MSB-first)
        for b in &mut out[..self.frame_bytes] {
            *b = 0;
        }
        let mut bw = BitWriter { buf: out, bit_pos: 0 };
        let mode_bits = if nch == 1 { 0xC0u32 } else { 0x00u32 };
        let hdr = 0xFFFD_0404u32 | (self.br_idx << 12) | mode_bits;
        bw.put(hdr, 32);

        // 4a. Bit allocation table
        for sb in 0..sblim {
            let (_, nbal) = quant_table(self.use_2c, sb);
            for ch in 0..nch {
                bw.put(alloc[ch][sb] as u32, nbal);
            }
        }
        // 4b. SCFSI for allocated subbands
        for sb in 0..sblim {
            for ch in 0..nch {
                if alloc[ch][sb] != 0 {
                    bw.put(scfsi[ch][sb] as u32, 2);
                }
            }
        }
        // 4c. Scale factors
        for sb in 0..sblim {
            for ch in 0..nch {
                if alloc[ch][sb] != 0 {
                    match scfsi[ch][sb] {
                        0 => {
                            bw.put(scf[ch][sb][0] as u32, 6);
                            bw.put(scf[ch][sb][1] as u32, 6);
                            bw.put(scf[ch][sb][2] as u32, 6);
                        }
                        1 => {
                            bw.put(scf[ch][sb][0] as u32, 6);
                            bw.put(scf[ch][sb][2] as u32, 6);
                        }
                        2 => {
                            bw.put(scf[ch][sb][0] as u32, 6);
                        }
                        _ => {
                            bw.put(scf[ch][sb][0] as u32, 6);
                            bw.put(scf[ch][sb][2] as u32, 6);
                        }
                    }
                }
            }
        }
        // 4d. 12 granules x active subbands x nch channels
        for g in 0..12 {
            let sf_grp = g / 4;
            let t0 = g * 3;
            for sb in 0..sblim {
                let (qtab, _) = quant_table(self.use_2c, sb);
                for ch in 0..nch {
                    let a = alloc[ch][sb];
                    if a == 0 {
                        continue;
                    }
                    let q = qtab[a];
                    let inv_sf = 1.0 / self.sf_tab[scf[ch][sb][sf_grp]];
                    let half = ((q.steps - 1) as f32) * 0.5;
                    let scale = (q.steps as f32) * 0.5;
                    let max_c = (q.steps - 1) as i32;
                    let mut qv = [0u32; 3];
                    for k in 0..3 {
                        let xn = (sb_samps[ch][sb][t0 + k] * inv_sf).clamp(-1.0, 1.0);
                        let qi = (xn * scale + half + 0.5).floor() as i32;
                        qv[k] = qi.clamp(0, max_c) as u32;
                    }
                    if q.grouped {
                        let c = qv[0] + q.steps * (qv[1] + q.steps * qv[2]);
                        bw.put(c, q.bits);
                    } else {
                        bw.put(qv[0], q.bits);
                        bw.put(qv[1], q.bits);
                        bw.put(qv[2], q.bits);
                    }
                }
            }
        }

        self.frame_bytes as i32
    }
}

struct BitWriter<'a> {
    buf: &'a mut [u8],
    bit_pos: usize,
}

impl<'a> BitWriter<'a> {
    #[inline]
    fn put(&mut self, val: u32, nbits: u8) {
        for i in (0..nbits).rev() {
            if ((val >> i) & 1) != 0 {
                let byte_i = self.bit_pos >> 3;
                let bit_i = 7 - (self.bit_pos & 7);
                if byte_i < self.buf.len() {
                    self.buf[byte_i] |= 1u8 << bit_i;
                }
            }
            self.bit_pos += 1;
        }
    }
}

struct SyncCell<T>(core::cell::UnsafeCell<T>);
unsafe impl<T> Sync for SyncCell<T> {}
impl<T> SyncCell<T> {
    const fn new(v: T) -> Self { Self(core::cell::UnsafeCell::new(v)) }
    #[inline]
    fn get(&self) -> *mut T { self.0.get() }
}

static ENC: SyncCell<Mp2Enc> = SyncCell::new(Mp2Enc::new());
static IN_L: SyncCell<[f32; N_SAMPLES]> = SyncCell::new([0.0; N_SAMPLES]);
static IN_R: SyncCell<[f32; N_SAMPLES]> = SyncCell::new([0.0; N_SAMPLES]);
static OUT_BUF: SyncCell<[u8; MAX_FRAME_BYTES]> = SyncCell::new([0; MAX_FRAME_BYTES]);

#[no_mangle]
pub extern "C" fn mp2_init(bitrate_kbps: i32) -> i32 {
    unsafe { (*ENC.get()).init(bitrate_kbps) }
}

#[no_mangle]
pub extern "C" fn mp2_in_l_ptr() -> *mut f32 {
    unsafe { (*IN_L.get()).as_mut_ptr() }
}

#[no_mangle]
pub extern "C" fn mp2_in_r_ptr() -> *mut f32 {
    unsafe { (*IN_R.get()).as_mut_ptr() }
}

#[no_mangle]
pub extern "C" fn mp2_out_ptr() -> *const u8 {
    unsafe { (*OUT_BUF.get()).as_ptr() }
}

#[no_mangle]
pub extern "C" fn mp2_encode_frame() -> i32 {
    unsafe { (*ENC.get()).encode_frame(&*IN_L.get(), &*IN_R.get(), &mut *OUT_BUF.get()) }
}

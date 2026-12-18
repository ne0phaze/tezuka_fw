#!/usr/bin/env python3
"""
Golden DVB-T 2K soft-bit reference for QPSK, 16-QAM and 64-QAM (non-hierarchical).

From baseband IQ (cs16 or cf32, 48/7 MS/s for 6 MHz) to the Viterbi input, the way the FPGA
receiver is to do it (fpga/dvbt/docs/qam_rx_port_plan.md):
  1. symbol timing from the guard-interval correlation, 2K FFT, integer CFO from the
     continual pilots, scattered-pilot phase l0 (as dvbt_softbits_ref.py)
  2. single-symbol channel estimate H at the scattered pilots, H = Y * w_k (the 4/3 pilot
     boost left in, as pilot_eq.v), linear interpolation in frequency
  3. matched filter Z = Y * conj(H) and hh = |H|^2 per data carrier: no divider
  4. per-axis max-log LLRs (positive = bit 0), with u = (3/4) hh / sqrt(10 or 42), the
     constellation's unit step in Z (the 3/4 undoes the pilot boost in H):
       QPSK    y0 = Zr, y1 = Zi
       16-QAM  y0 = Zr, y1 = Zi, y2 = |Zr| - 2u, y3 = |Zi| - 2u
       64-QAM  y0 = Zr, y1 = Zi, y2 = |Zr| - 4u, y3 = |Zi| - 4u,
               y4 = ||Zr| - 4u| - 2u, y5 = ||Zi| - 4u| - 2u
  5. symbol deinterleaver (even/odd H(q), as dvbt_softbits_ref.py)
  6. bit deinterleaver, per 126-carrier block, as a gather:
       b_e[j] = y_e[(j + G_e) mod 126], G = {0, 63, 21, 84, 105, 42}
     (the inverse of the transmit offsets {0, 63, 105, 42, 21, 84})
  7. demux back to the coded order: x[v j + k] = b_{P[k]}[j],
       P = b0 b1 (QPSK), b0 b2 b1 b3 (16-QAM), b0 b2 b4 b1 b3 b5 (64-QAM)

Integer model (the one the RTL demapper is to match, and the one in the golden vectors):
Z and hh are scaled per symbol to integers (mean hh over the symbol = 2^HH_LOG2) and
  T = 2u by shifts and adds (rtl/dvbt_qam_demap.v, no multiplier):
      16-QAM T = hh/2 - hh/32 + hh/256,   64-QAM T = hh/4 - hh/64 - hh/256   (floor shifts)
  16-QAM: y2 = |Zr| - T                    64-QAM: y2 = |Zr| - 2T, y4 = ||Zr| - 2T| - T
  (likewise y3, y5 from Zi)

  dvbt_qam_softbits_ref.py in.cs16 --mod 64qam --gi 1/32 [--out-s8 soft.s8] [--out-npz ref.npz]
                           [--check-coded coded.u8] [--check-grdtv bits.u8] [--nsym N]

--check-coded: gr-dtv transmitter's inner coder output (grdtv/grdtv_tx.py --coded), aligned on
symbol 0. --check-grdtv: gr-dtv receiver's bit deinterleaver output (grdtv/grdtv_rx.py --bits),
aligned by search. Both are one byte per carrier holding v bits, first coded bit in the MSB.
The check passes when every LLR sign equals the reference bit (LLR exactly 0 counts as an error).
"""

import argparse
import json
import sys

import numpy as np

from dvbt_softbits_ref import (BASE_BIN, CONTINUAL_PILOTS_2K, K_MAX, N_DATA, N_FFT, TPS_CARRIERS_2K,
                               build_symbol_interleaver_2k, dvbt_prbs_2k)

MODS = {"qpsk": 2, "16qam": 4, "64qam": 6}
GIS = ["1/32", "1/16", "1/8", "1/4"]
GATHER = [0, 63, 21, 84, 105, 42]
DEMUX = {2: [0, 1], 4: [0, 2, 1, 3], 6: [0, 2, 4, 1, 3, 5]}
HH_LOG2 = 12


def read_iq(path):
    if path.endswith(".cs16"):
        r = np.fromfile(path, dtype=np.int16).astype(np.float64)
        return r[0::2] + 1j * r[1::2]
    return np.fromfile(path, dtype=np.complex64).astype(np.complex128)


def cp_timing(z, cp):
    """Symbol start (0 .. L-1) from the guard-interval correlation, averaged over the file."""
    L = N_FFT + cp
    n = (z.size - N_FFT) // L - 1
    best, arg = -1.0, 0
    prod = z[N_FFT:] * np.conj(z[:-N_FFT])
    cs = np.concatenate([[0], np.cumsum(prod)])
    for o in range(L):
        st = o + L * np.arange(n)
        c = np.abs(np.sum(cs[st + cp] - cs[st]))
        if c > best:
            best, arg = c, o
    return arg


def demap_float(zr, zi, hh, v):
    """Per-axis max-log LLRs, shape (..., v), positive = bit 0."""
    if v == 2:
        return np.stack([zr, zi], axis=-1)
    u = 0.75 * hh / np.sqrt(10.0 if v == 4 else 42.0)
    ar, ai = np.abs(zr), np.abs(zi)
    if v == 4:
        return np.stack([zr, zi, ar - 2 * u, ai - 2 * u], axis=-1)
    return np.stack([zr, zi, ar - 4 * u, ai - 4 * u,
                     np.abs(ar - 4 * u) - 2 * u, np.abs(ai - 4 * u) - 2 * u], axis=-1)


def demap_t(hh, v):
    """T = 2u from hh by shifts and adds, as rtl/dvbt_qam_demap.v (hh >= 0)."""
    if v == 4:
        return (hh >> 1) - (hh >> 5) + (hh >> 8)    # 0.47266 hh (exact 2 * 0.75 / sqrt(10) = 0.47434)
    return (hh >> 2) - (hh >> 6) - (hh >> 8)        # 0.23047 hh (exact 2 * 0.75 / sqrt(42) = 0.23146)


def demap_int(zr, zi, hh, v):
    """Integer demapper (int64 arrays in, int64 LLRs out): rtl/dvbt_qam_demap.v's arithmetic."""
    if v == 2:
        return np.stack([zr, zi], axis=-1)
    t = demap_t(hh, v)
    ar, ai = np.abs(zr), np.abs(zi)
    if v == 4:
        return np.stack([zr, zi, ar - t, ai - t], axis=-1)
    return np.stack([zr, zi, ar - 2 * t, ai - 2 * t,
                     np.abs(ar - 2 * t) - t, np.abs(ai - 2 * t) - t], axis=-1)


def deinterleave_perm(v, odd, H):
    """Index map: serial[i] = llr_flat[perm[i]], with llr_flat = llr[q, e] flattened (q*v + e),
    q the data carrier in pilot_eq's output order. Symbol + bit deinterleaver + demux."""
    # symbol deinterleaver: carrier slot y'_q (interleaver input order) read from output carrier
    #   even: TX y[H[q]] = y'[q]   -> y'[q] = y[H[q]]
    #   odd:  TX y[q] = y'[H[q]]   -> y'[H[q]] = y[q]
    src_q = np.empty(N_DATA, dtype=np.int64)
    if not odd:
        src_q[:] = H
    else:
        src_q[H] = np.arange(N_DATA)
    perm = np.empty(N_DATA * v, dtype=np.int64)
    P = DEMUX[v]
    for blk in range(N_DATA // 126):
        for j in range(126):
            for k in range(v):
                e = P[k]
                w = blk * 126 + (j + GATHER[e]) % 126       # bit-interleaver input slot
                perm[(blk * 126 + j) * v + k] = src_q[w] * v + e
    return perm


def unpack_bits(byts, v):
    """One byte per carrier, v bits, first coded bit in the MSB -> bit array."""
    b = byts.astype(np.uint8)[:, None]
    sh = np.arange(v - 1, -1, -1, dtype=np.uint8)[None, :]
    return ((b >> sh) & 1).reshape(-1)


def run(args):
    v = MODS[args.mod]
    gi = GIS.index(args.gi)
    cp = 64 << gi
    L = N_FFT + cp
    z = read_iq(args.inp)
    t0 = cp_timing(z, cp) if args.start is None else args.start
    n_sym = (z.size - t0) // L
    if args.nsym:
        n_sym = min(n_sym, args.nsym)
    idx = t0 + cp + np.arange(n_sym)[:, None] * L + np.arange(N_FFT)[None, :]
    syms = z[idx]
    Y = np.fft.fftshift(np.fft.fft(syms, axis=1), axes=1)

    nc = min(60, n_sym)
    norm_coh = np.abs(np.mean(Y[1:nc] * np.conj(Y[:nc - 1]), axis=0)) / (np.mean(np.abs(Y[:nc]) ** 2, axis=0) + 1e-12)
    best_dk = max(range(-60, 61), key=lambda dk: float(np.mean(norm_coh[BASE_BIN + CONTINUAL_PILOTS_2K + dk])))
    Ya = Y[:, BASE_BIN + best_dk: BASE_BIN + best_dk + K_MAX + 1]
    l0 = max(range(4), key=lambda l: sum(np.mean(np.abs(Ya[s, np.arange(3 * ((s + l) % 4), K_MAX + 1, 12)]) ** 2)
                                         for s in range(min(32, n_sym))))

    w = dvbt_prbs_2k()
    H = build_symbol_interleaver_2k()
    excl = set(CONTINUAL_PILOTS_2K.tolist()) | set(TPS_CARRIERS_2K.tolist())
    k_all = np.arange(K_MAX + 1)
    sp_by, d_by = [], []
    for lm in range(4):
        sp = np.arange(3 * lm, K_MAX + 1, 12)
        ss = set(sp.tolist())
        d = np.array([k for k in k_all if k not in ss and k not in excl])
        assert d.size == N_DATA
        sp_by.append(sp)
        d_by.append(d)
    # constant linear phase (residual timing) removed before interpolation, as dvbt_softbits_ref.py
    h0 = Ya[0, sp_by[l0 % 4]] * w[sp_by[l0 % 4]]
    slope = float(np.angle(np.mean(h0[1:] * np.conj(h0[:-1]))) / 12.0)
    derot = np.exp(-1j * slope * k_all)

    C = np.zeros((n_sym, N_DATA), dtype=np.complex128)   # Z in pilot_eq output order
    HH = np.zeros((n_sym, N_DATA))
    odd = np.zeros(n_sym, dtype=bool)
    for s in range(n_sym):
        lm = (s + l0) % 4
        Ys = Ya[s] * derot
        sp, d = sp_by[lm], d_by[lm]
        hs = Ys[sp] * w[sp]
        He = np.interp(k_all, sp, hs.real) + 1j * np.interp(k_all, sp, hs.imag)
        C[s] = Ys[d] * np.conj(He[d])
        HH[s] = np.abs(He[d]) ** 2
        odd[s] = bool(lm & 1)

    # per-symbol integer scaling: mean hh = 2^HH_LOG2
    scale = (2.0 ** HH_LOG2) / np.mean(HH, axis=1, keepdims=True)
    zr_i = np.round(C.real * scale).astype(np.int64)
    zi_i = np.round(C.imag * scale).astype(np.int64)
    hh_i = np.round(HH * scale).astype(np.int64)

    llr_f = demap_float(C.real * scale, C.imag * scale, HH * scale, v)       # (n_sym, 1512, v)
    llr_i = demap_int(zr_i, zi_i, hh_i, v)
    perms = [deinterleave_perm(v, False, H), deinterleave_perm(v, True, H)]
    ser_f = np.stack([llr_f[s].reshape(-1)[perms[int(odd[s])]] for s in range(n_sym)])
    ser_i = np.stack([llr_i[s].reshape(-1)[perms[int(odd[s])]] for s in range(n_sym)])

    # hard-decision MER (zero-forcing, normalized constellation) for information; the first
    # symbol is left out (gr-dtv's transmitter puts out an invalid one, see main())
    m = int(np.sqrt(2 ** v))
    lv = (2 * np.arange(m) - (m - 1)).astype(np.float64)
    lv /= np.sqrt(np.mean(lv ** 2) * 2)
    zf = C[1:] / (0.75 * HH[1:])
    dec = lv[np.argmin(np.abs(zf.real[..., None] - lv), axis=-1)] + 1j * lv[np.argmin(np.abs(zf.imag[..., None] - lv), axis=-1)]
    mer = 10 * np.log10(np.sum(np.abs(dec) ** 2) / (np.sum(np.abs(zf - dec) ** 2) + 1e-30))
    print(f"[qamref] {args.mod} GI {args.gi}: start {t0}, {n_sym} symbols, ICFO {best_dk:+d}, l0 {l0}, "
          f"MER {mer:.1f} dB")
    return dict(v=v, t0=t0, l0=l0, odd=odd, zr=zr_i, zi=zi_i, hh=hh_i, llr_f=llr_f, llr_i=llr_i,
                ser_f=ser_f, ser_i=ser_i, perms=perms, mer=mer, n_sym=n_sym)


def check_against(name, ser, ref_bits_sym, v, align, first=0):
    """ser: (n_sym, 1512 v) LLRs. ref_bits_sym: (n_ref, 1512 v) 0/1. align: symbol offset
    (ref index = ours + off) or None to search. first: our first symbol compared.
    Returns (ok, off, n, errors)."""
    hard = (ser <= 0).astype(np.uint8)       # LLR 0 has no sign: counted against us
    n_ours, n_ref = hard.shape[0], ref_bits_sym.shape[0]
    if align is None:
        # the reference's symbol 0 is somewhere among ours (gr-dtv RX drops its first symbols)
        cands = [o for o in range(n_ours) if np.mean(hard[o] == ref_bits_sym[0]) > 0.99]
        if not cands:
            print(f"[qamref] {name}: no alignment found")
            return False, None, 0, -1
        off = -cands[0]
    else:
        off = align
    lo = max(first, -off)
    hi = min(n_ours, n_ref - off)
    if hi <= lo:
        print(f"[qamref] {name}: no overlap")
        return False, off, 0, -1
    err = int(np.sum(hard[lo:hi] != ref_bits_sym[lo + off:hi + off]))
    nbits = (hi - lo) * hard.shape[1]
    ok = err == 0
    print(f"[qamref] {name}: symbols {lo}..{hi - 1} (ref offset {off:+d}), {nbits} bits, "
          f"{err} sign errors -> {'PASS' if ok else 'FAIL'}")
    return ok, off, hi - lo, err


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inp")
    ap.add_argument("--mod", choices=list(MODS), required=True)
    ap.add_argument("--gi", choices=GIS, default="1/32")
    ap.add_argument("--start", type=int, help="first symbol's start sample (default: GI correlation)")
    ap.add_argument("--nsym", type=int, default=0)
    ap.add_argument("--out-s8", help="serial LLRs, int8 (RMS scaled to 32, clipped), Viterbi order")
    ap.add_argument("--out-npz", help="everything, for the golden vectors")
    ap.add_argument("--check-coded", help="gr-dtv TX inner coder output, aligned on symbol 0")
    ap.add_argument("--check-grdtv", help="gr-dtv RX bit deinterleaver output, aligned by search")
    ap.add_argument("--json", help="write the check results here")
    a = ap.parse_args()

    r = run(a)
    v = r["v"]
    ok = True
    res = dict(mod=a.mod, gi=a.gi, n_sym=r["n_sym"], mer_db=round(float(r["mer"]), 2))
    # gr-dtv's transmitter puts out an invalid first symbol (its data cells are off the grid;
    # gr-dtv's own receiver never decodes it), so the coded-bit check starts at symbol 1.
    for name, path, align, first in (("vs gr-dtv TX coded bits", a.check_coded, 0, 1),
                                     ("vs gr-dtv RX deinterleaver bits", a.check_grdtv, None, 0)):
        if not path:
            continue
        b = np.fromfile(path, dtype=np.uint8)
        b = b[:(b.size // N_DATA) * N_DATA]
        ref = unpack_bits(b, v).reshape(-1, N_DATA * v)
        for which, ser in (("float", r["ser_f"]), ("int", r["ser_i"])):
            o, off, n, e = check_against(f"{name} ({which})", ser, ref, v, align, first)
            ok &= o
            res[f"{name} ({which})"] = dict(ok=bool(o), offset=off, symbols=n, errors=e)
    if a.out_s8:
        sf = r["ser_f"]
        s8 = np.clip(np.round(sf * 32.0 / np.sqrt(np.mean(sf ** 2))), -127, 127).astype(np.int8)
        s8.tofile(a.out_s8)
    if a.out_npz:
        np.savez_compressed(a.out_npz, **{k: r[k] for k in ("zr", "zi", "hh", "llr_i", "ser_i", "odd")},
                            perm_even=r["perms"][0], perm_odd=r["perms"][1], v=v, t0=r["t0"], l0=r["l0"])
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(res, fh, indent=1)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Golden vectors for the QAM demapper and deinterleaver RTL benches, from an IQ file.

  make_qam_vectors.py in.cs16 outdir --mod 64qam --gi 1/32 [--first 1] [--nsym 68]
                      [--rate 2/3] [--source grdtv-tx]

Runs dvbt_qam_softbits_ref.py's model and writes, for symbols first .. first+nsym-1 (little
endian, no headers; q = data carrier in pilot_eq output order, e = bit y_e of the carrier):
  carriers.i32   [nsym][1512][3]   zr, zi, hh: the demapper input (Z = Y conj(H), hh = |H|^2,
                                   integer, scaled per symbol so that mean hh = 2^12)
  sym_odd.u8     [nsym]            1 = odd symbol in the frame (symbol deinterleaver direction)
  llr.i32        [nsym][1512][v]   demapper output, integer model (see the ref's docstring)
  serial.i32     [nsym][1512 v]    deinterleaver + demux output: the Viterbi input order
  perm_even.i32, perm_odd.i32  [1512 v]   serial[i] = llr_flat[perm[i]], llr_flat[q v + e]
  meta.json      mode, sizes, the demapper constant, sha256 of every file
Signs of serial.i32 are the coded bits (positive = 0); run_phase0.sh checks the model against
gr-dtv on the same files before it writes vectors from them.
"""
import argparse
import hashlib
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import dvbt_qam_softbits_ref as ref  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inp")
    ap.add_argument("outdir")
    ap.add_argument("--mod", choices=list(ref.MODS), required=True)
    ap.add_argument("--gi", choices=ref.GIS, default="1/32")
    ap.add_argument("--rate", default="", help="for meta.json only")
    ap.add_argument("--source", default="", help="for meta.json only (grdtv-tx, tb_tx_core, ...)")
    ap.add_argument("--snr", default="", help="for meta.json only")
    ap.add_argument("--first", type=int, default=1)
    ap.add_argument("--nsym", type=int, default=68)
    a = ap.parse_args()

    class A:
        pass
    ra = A()
    ra.inp, ra.mod, ra.gi, ra.start, ra.nsym = a.inp, a.mod, a.gi, None, a.first + a.nsym
    r = ref.run(ra)
    v = r["v"]
    s0, s1 = a.first, a.first + a.nsym
    if s1 > r["n_sym"]:
        print(f"[vectors] only {r['n_sym']} symbols in {a.inp}")
        return 1
    os.makedirs(a.outdir, exist_ok=True)
    files = {
        "carriers.i32": np.stack([r["zr"], r["zi"], r["hh"]], axis=-1)[s0:s1].astype("<i4"),
        "sym_odd.u8": r["odd"][s0:s1].astype(np.uint8),
        "llr.i32": r["llr_i"][s0:s1].astype("<i4"),
        "serial.i32": r["ser_i"][s0:s1].astype("<i4"),
        "perm_even.i32": r["perms"][0].astype("<i4"),
        "perm_odd.i32": r["perms"][1].astype("<i4"),
    }
    for k, x in files.items():
        if k.endswith(".i32"):
            assert np.all(np.abs(x.astype(np.int64)) < 2 ** 31)
    meta = dict(mod=a.mod, v=v, rate=a.rate, gi=a.gi, source=a.source, snr_db=a.snr, input=os.path.basename(a.inp),
                first_symbol=s0, nsym=a.nsym, l_mod4_first=int((s0 + r["l0"]) % 4), hh_mean_log2=ref.HH_LOG2,
                demap="rtl/dvbt_qam_demap.v shift-add T", mer_db=round(float(r["mer"]), 2), sha256={})
    for k, x in files.items():
        p = os.path.join(a.outdir, k)
        x.tofile(p)
        with open(p, "rb") as fh:
            meta["sha256"][k] = hashlib.sha256(fh.read()).hexdigest()
    with open(os.path.join(a.outdir, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    print(f"[vectors] {a.outdir}: {a.mod} symbols {s0}..{s1 - 1}, MER {meta['mer_db']} dB")
    return 0


if __name__ == "__main__":
    sys.exit(main())

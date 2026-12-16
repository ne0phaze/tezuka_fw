#!/usr/bin/env python3
"""gr-dtv DVB-T 2K transmitter (no GUI): TS in, baseband IQ out.

The chain of gr-dtv's own dvbt_tx_2k.grc example: energy dispersal, RS(204,188), outer
interleaver, inner coder, bit interleaver, symbol interleaver, mapper, pilots/TPS + IFFT,
cyclic prefix. Non-hierarchical, no cell id. At 48/7 MS/s the signal is a 6 MHz channel,
the rate of our receiver; the sample rate is only a label, nothing here depends on it.

  grdtv_tx.py out.cs16 --mod 64qam --rate 2/3 --gi 1/32 [--packets 3000] [--ts in.ts]
              [--rms 2000] [--coded coded.u8]

Without --ts the input is tb_tx_core's test pattern (grdtv_common.test_ts). --coded writes
the inner coder's output (one byte per carrier, v bits each, before the bit interleaver):
the coded bits a receiver must reproduce. Output is cs16 (scaled to --rms over the whole
file) or cf32 (gr-dtv's own scale), by extension. Run with GNU Radio 3.10 python3 (WSL) or
conda run -n gnuradio python (Windows).
"""
import argparse
import os
import sys
import tempfile

import numpy as np
from gnuradio import blocks, digital, dtv, gr

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grdtv_common import GIS, MODS, RATES, test_ts, write_iq  # noqa: E402

GR_MOD = [dtv.MOD_QPSK, dtv.MOD_16QAM, dtv.MOD_64QAM]
GR_RATE = [dtv.C1_2, dtv.C2_3, dtv.C3_4, dtv.C5_6, dtv.C7_8]
GR_GI = [dtv.GI_1_32, dtv.GI_1_16, dtv.GI_1_8, dtv.GI_1_4]


def run_tx(ts_path, out_cf32, mod, rate, gi, coded_path=None):
    tb = gr.top_block()
    m, r, g = GR_MOD[mod], GR_RATE[rate], GR_GI[gi]
    src = blocks.file_source(gr.sizeof_char, ts_path, False)
    ed = dtv.dvbt_energy_dispersal(1)
    rs = dtv.dvbt_reed_solomon_enc(2, 8, 0x11d, 255, 239, 8, 51, 8)
    oi = dtv.dvbt_convolutional_interleaver(136, 12, 17)
    ic = dtv.dvbt_inner_coder(1, 1512, m, dtv.NH, r)
    bi = dtv.dvbt_bit_inner_interleaver(1512, m, dtv.NH, dtv.T2k)
    si = dtv.dvbt_symbol_inner_interleaver(1512, dtv.T2k, 1)
    mp = dtv.dvbt_map(1512, m, dtv.NH, dtv.T2k, 1)
    rf = dtv.dvbt_reference_signals(gr.sizeof_gr_complex, 1512, 2048, m, dtv.NH, r, r, g, dtv.T2k, 0, 0)
    cp = digital.ofdm_cyclic_prefixer(2048, 2048 + (64 << gi), 0, "")
    snk = blocks.file_sink(gr.sizeof_gr_complex, out_cf32, False)
    snk.set_unbuffered(False)
    tb.connect(src, ed, rs, oi, ic, bi, si, mp, rf, cp, snk)
    if coded_path:
        csnk = blocks.file_sink(gr.sizeof_char * 1512, coded_path, False)
        tb.connect(ic, csnk)
    tb.run()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", help="output IQ, .cs16 or .cf32")
    ap.add_argument("--mod", choices=list(MODS), default="qpsk")
    ap.add_argument("--rate", choices=RATES, default="2/3")
    ap.add_argument("--gi", choices=GIS, default="1/32")
    ap.add_argument("--packets", type=int, default=3000, help="test pattern packets (without --ts)")
    ap.add_argument("--ts", help="input TS file instead of the test pattern")
    ap.add_argument("--rms", type=float, default=2000.0, help="cs16 RMS in LSB")
    ap.add_argument("--coded", help="also write the inner coder output (u8, v bits per byte)")
    a = ap.parse_args()

    mod, rate, gi = MODS[a.mod], RATES.index(a.rate), GIS.index(a.gi)
    with tempfile.TemporaryDirectory() as td:
        ts_path = a.ts
        if not ts_path:
            ts_path = os.path.join(td, "in.ts")
            test_ts(a.packets).tofile(ts_path)
        tmp = os.path.join(td, "out.cf32")
        run_tx(ts_path, tmp, mod, rate, gi, a.coded)
        z = np.fromfile(tmp, dtype=np.complex64)
    sym_len = 2048 + (64 << gi)
    write_iq(a.out, z, rms=a.rms)
    print(f"[grdtv_tx] {a.mod} {a.rate} GI {a.gi}: {z.size // sym_len} symbols, {z.size} samples -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

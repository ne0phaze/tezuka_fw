#!/usr/bin/env python3
"""gr-dtv DVB-T 2K receiver (no GUI): baseband IQ in, TS out.

The chain of gr-dtv's dvbt_rx_8k.grc example, in 2K: symbol acquisition, FFT, pilot/TPS
equalizer (zero-forcing), hard demapper, symbol deinterleaver, bit deinterleaver, Viterbi
(hard), outer deinterleaver, RS, descrambler. gr-dtv does not take its parameters from TPS,
so the mode is given on the command line.

  grdtv_rx.py in.cs16 out.ts --mod 64qam --rate 2/3 --gi 1/32 [--bits b.u8] [--carriers c.cf32]

--bits writes the bit deinterleaver output (one byte per carrier, v hard bits, in coded order:
the Viterbi input); --carriers the equalized data carriers of each symbol (complex64, 1512 per
symbol, carrier order, before the symbol deinterleaver). Prints the packet check of
grdtv_common.check_ts (tb_tx_core's test pattern); exit status 0 if at least --min-good
packets decode and none is bad.
"""
import argparse
import os
import sys
import tempfile

import numpy as np
from gnuradio import blocks, dtv, fft, gr
from gnuradio.fft import window

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grdtv_common import GIS, MODS, RATES, check_ts, read_iq  # noqa: E402

GR_MOD = [dtv.MOD_QPSK, dtv.MOD_16QAM, dtv.MOD_64QAM]
GR_RATE = [dtv.C1_2, dtv.C2_3, dtv.C3_4, dtv.C5_6, dtv.C7_8]
GR_GI = [dtv.GI_1_32, dtv.GI_1_16, dtv.GI_1_8, dtv.GI_1_4]


def run_rx(in_cf32, out_ts, mod, rate, gi, bits_path=None, carriers_path=None, snr=30.0):
    tb = gr.top_block()
    m, r, g = GR_MOD[mod], GR_RATE[rate], GR_GI[gi]
    src = blocks.file_source(gr.sizeof_gr_complex, in_cf32, False)
    acq = dtv.dvbt_ofdm_sym_acquisition(1, 2048, 1705, 64 << gi, snr)
    f = fft.fft_vcc(2048, True, window.rectangular(2048), True, 1)
    eq = dtv.dvbt_demod_reference_signals(gr.sizeof_gr_complex, 2048, 1512, m, dtv.NH, r, r, g, dtv.T2k, 0, 0)
    dm = dtv.dvbt_demap(1512, m, dtv.NH, dtv.T2k, 1)
    sd = dtv.dvbt_symbol_inner_interleaver(1512, dtv.T2k, 0)
    bd = dtv.dvbt_bit_inner_deinterleaver(1512, m, dtv.NH, dtv.T2k)
    v2s = blocks.vector_to_stream(gr.sizeof_char, 1512)
    vit = dtv.dvbt_viterbi_decoder(m, dtv.NH, r, 768)
    od = dtv.dvbt_convolutional_deinterleaver(136, 12, 17)
    rs = dtv.dvbt_reed_solomon_dec(2, 8, 0x11d, 255, 239, 8, 51, 8)
    ds = dtv.dvbt_energy_descramble(8)
    snk = blocks.file_sink(gr.sizeof_char, out_ts, False)
    snk.set_unbuffered(False)
    tb.connect(src, acq, f, eq, dm, sd, bd, v2s, vit, od, rs, ds, snk)
    if bits_path:
        tb.connect(bd, blocks.file_sink(gr.sizeof_char * 1512, bits_path, False))
    if carriers_path:
        tb.connect(eq, blocks.file_sink(gr.sizeof_gr_complex * 1512, carriers_path, False))
    tb.run()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inp", help="input IQ, .cs16 or .cf32")
    ap.add_argument("out", help="output TS")
    ap.add_argument("--mod", choices=list(MODS), default="qpsk")
    ap.add_argument("--rate", choices=RATES, default="2/3")
    ap.add_argument("--gi", choices=GIS, default="1/32")
    ap.add_argument("--bits", help="write the bit deinterleaver output (u8, v hard bits per byte)")
    ap.add_argument("--carriers", help="write the equalized data carriers (cf32, 1512 per symbol)")
    ap.add_argument("--min-good", type=int, default=50)
    a = ap.parse_args()

    z = read_iq(a.inp)
    act = np.abs(z) > 0
    z = z / np.sqrt(np.mean(np.abs(z[act]) ** 2)) * 0.21   # gr-dtv TX own level (cf32)
    with tempfile.TemporaryDirectory() as td:
        tmp = os.path.join(td, "in.cf32")
        z.astype(np.complex64).tofile(tmp)
        run_rx(tmp, a.out, MODS[a.mod], RATES.index(a.rate), GIS.index(a.gi), a.bits, a.carriers)
    with open(a.out, "rb") as fh:
        res = check_ts(fh.read())
    ok = res["good"] >= a.min_good and res["bad"] == 0
    print(f"[grdtv_rx] {a.mod} {a.rate} GI {a.gi}: {res['packets']} packets, {res['good']} good, "
          f"{res['bad']} bad, in order {res['in_order']} -> {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

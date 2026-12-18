"""Shared helpers for the gr-dtv DVB-T reference scripts (no GNU Radio import here).

The test transport stream is the one tb_tx_core.cpp generates, so a TS decoded from either
transmitter can be checked packet by packet without carrying the original file around:
  pkt[0..3] = 47 01 00 (10 | p & 0x0F), pkt[b] = (p * 37 + b * 13) & 0xFF for b = 4..187.
37 is odd, so byte 4 identifies p mod 256 and a decoded packet can be checked on its own.
"""
import numpy as np

MODS = {"qpsk": 0, "16qam": 1, "64qam": 2}
RATES = ["1/2", "2/3", "3/4", "5/6", "7/8"]
GIS = ["1/32", "1/16", "1/8", "1/4"]
FS_6MHZ = 48e6 / 7.0


def test_packet(p):
    pkt = np.empty(188, dtype=np.uint8)
    pkt[0:4] = [0x47, 0x01, 0x00, 0x10 | (p & 0x0F)]
    b = np.arange(4, 188)
    pkt[4:] = (p * 37 + b * 13) & 0xFF
    return pkt


def test_ts(n_pkts):
    return np.concatenate([test_packet(p) for p in range(n_pkts)])


_INV37 = pow(37, -1, 256)


def check_ts(data):
    """Count good packets of the tb_tx_core test pattern in a decoded TS byte string.
    Returns dict(sync_offset, packets, good, bad, first_p, in_order)."""
    d = np.frombuffer(bytes(data), dtype=np.uint8)
    off = None
    for o in range(min(188, d.size)):
        idx = np.arange(o, d.size, 188)
        if idx.size >= 4 and np.mean(d[idx] == 0x47) > 0.9:
            off = o
            break
    if off is None:
        return dict(sync_offset=None, packets=0, good=0, bad=0, first_p=None, in_order=False)
    n = (d.size - off) // 188
    pk = d[off:off + n * 188].reshape(n, 188)
    good = 0
    ps = []
    for row in pk:
        p = ((int(row[4]) - 52) * _INV37) & 0xFF
        ps.append(p)
        if np.array_equal(row, test_packet(p)):
            good += 1
    in_order = all(((ps[i + 1] - ps[i]) & 0xFF) == 1 for i in range(len(ps) - 1))
    return dict(sync_offset=off, packets=n, good=good, bad=n - good,
                first_p=ps[0] if ps else None, in_order=in_order)


def read_iq(path, fmt=None):
    """cs16 (interleaved int16) or cf32 (complex64) by extension or fmt."""
    fmt = fmt or ("cs16" if path.endswith(".cs16") else "cf32")
    if fmt == "cs16":
        r = np.fromfile(path, dtype=np.int16).astype(np.float32)
        return (r[0::2] + 1j * r[1::2]).astype(np.complex64)
    return np.fromfile(path, dtype=np.complex64)


def write_iq(path, z, fmt=None, rms=None):
    fmt = fmt or ("cs16" if path.endswith(".cs16") else "cf32")
    z = np.asarray(z, dtype=np.complex64)
    if fmt == "cs16":
        if rms:
            act = np.abs(z) > 0
            z = z * (rms / np.sqrt(np.mean(np.abs(z[act]) ** 2)))
        out = np.empty(2 * z.size, dtype=np.int16)
        out[0::2] = np.clip(np.round(z.real), -32768, 32767)
        out[1::2] = np.clip(np.round(z.imag), -32768, 32767)
        out.tofile(path)
    else:
        z.tofile(path)

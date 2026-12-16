#!/usr/bin/env python3
"""Turn a Vivado placed-utilisation report into /boot/dvbt/fpga_util.json for the board's /api/perf "fpga.util".

usage: fpga_util_json.py <system_top_utilization_placed.rpt> <system_top.bin> [out.json] [--hier <hier.rpt>]

The JSON carries the bitstream's size; the TX daemon reports the utilisation only while /boot/system_top.bin
still has that size, so after a reflash the numbers disappear until this file is regenerated for the new image.
Copy the output to /boot/dvbt/fpga_util.json on the board together with the bitstream.

--hier adds "blocks": each main PL block's share of the device (for /api/perf "fpga.blocks"), from
`report_utilization -hierarchical` on the routed checkpoint (scripts/fpga_util_hier.tcl).
"""
import hashlib
import json
import os
import re
import sys

ROWS = {"lut_pct": "Slice LUTs", "ff_pct": "Slice Registers", "bram_pct": "Block RAM Tile", "dsp_pct": "DSPs"}

# /api/perf block name -> instance-path patterns (regex on the path below system_i) that make it up.
# A block's children that belong to another block (the HW FEC inside the DVB-T cores) are subtracted.
BLOCKS = [
    ("dvbt_mod",   [r"^dvbt_tx_0$"]),
    ("tx_fec",     [r"^dvbt_tx_0/.*u_dvbt_tx_fec$"]),
    ("tx_ifft",    [r"^xfft_dvbt_tx"]),
    ("dvbt_demod", [r"^dvbt_rx_0$"]),
    ("rx_fec",     [r"^dvbt_rx_0/.*u_(dvbt_rx_)?fec$"]),
    ("rx_fft",     [r"^xfft_dvbt_rx", r"^xfft_dvbt_2k$"]),
    ("allstar_fm", [r"^allstar_fm_0$"]),
    ("tx_fir",     [r"^tx_fir_interpolator$"]),
    ("xo_corrector", [r"^iq_xo_corrector$", r"^vctcxo_lock$"]),
    ("TX DMA",     [r"^axi_ad9361_dac_dma$"]),
    ("RX DMA",     [r"^axi_ad9361_adc_dma$"]),
    ("ad9361_if",  [r"^axi_ad9361$", r"^util_ad9361_(adc|dac)_(fifo|pack|upack|cpack)", r"^axi_ad9361_(adc|dac)_fifo"]),
    ("maia_sdr",   [r"^maia_sdr"]),
]
SUBTRACT = {"dvbt_mod": ["tx_fec"], "dvbt_demod": ["rx_fec"]}


def parse(rpt_text):
    out = {}
    for key, label in ROWS.items():
        # | Slice LUTs                 | 44088 |     0 |          0 |     53200 | 82.87 |
        m = re.search(r"^\|\s*" + re.escape(label) + r"\s*\|([^\n]*)$", rpt_text, re.M)
        if not m:
            continue
        cells = [c.strip() for c in m.group(1).split("|") if c.strip()]
        try:
            out[key] = round(float(cells[-1]), 1)
        except (ValueError, IndexError):
            pass
    return out


def available(rpt_text):
    """Device totals from the flat report's 'Available' column: LUT, FF, BRAM tiles, DSP."""
    tot = {}
    for key, label in ROWS.items():
        m = re.search(r"^\|\s*" + re.escape(label) + r"\s*\|([^\n]*)$", rpt_text, re.M)
        if m:
            cells = [c.strip() for c in m.group(1).split("|") if c.strip()]
            try:
                tot[key] = float(cells[-2])
            except (ValueError, IndexError):
                pass
    return tot


def parse_hier(text):
    """{path below system_i: {lut, ff, bram, dsp}} from a hierarchical utilisation table."""
    hdr = None
    rows = {}
    stack = []
    for line in text.splitlines():
        if not line.startswith("|"):
            continue
        cells = line.split("|")[1:-1]
        if hdr is None:
            if cells and cells[0].strip() == "Instance":
                hdr = [c.strip() for c in cells]
            continue
        if len(cells) != len(hdr):
            continue
        inst = cells[0]
        depth = (len(inst) - len(inst.lstrip(" "))) // 2
        name = inst.strip()
        stack = stack[:depth] + [name]
        v = {h: c.strip() for h, c in zip(hdr, cells)}
        try:
            lut = float(v.get("Total LUTs", 0) or 0)
            ff = float(v.get("FFs", 0) or 0)
            bram = float(v.get("RAMB36", 0) or 0) + 0.5 * float(v.get("RAMB18", 0) or 0)
            dsp = float(v.get("DSP Blocks", v.get("DSP48 Blocks", 0)) or 0)
        except ValueError:
            continue
        if "system_i" in stack:
            path = "/".join(stack[stack.index("system_i") + 1:])
            if path:
                rows[path] = {"lut_pct": lut, "ff_pct": ff, "bram_pct": bram, "dsp_pct": dsp}
    return rows


def blocks_from_hier(hier_rows, totals):
    raw = {}
    for name, pats in BLOCKS:
        acc = {k: 0.0 for k in ROWS}
        hit = False
        for path, v in hier_rows.items():
            if any(re.search(p, path) for p in pats):
                # don't count a path twice if its parent already matched this block
                parent = path.rsplit("/", 1)[0] if "/" in path else None
                if parent and any(re.search(p, parent) for p in pats):
                    continue
                hit = True
                for k in ROWS:
                    acc[k] += v[k]
        if hit:
            raw[name] = acc
    for parent, kids in SUBTRACT.items():
        for kid in kids:
            if parent in raw and kid in raw:
                for k in ROWS:
                    raw[parent][k] = max(0.0, raw[parent][k] - raw[kid][k])
    out = []
    for name, _ in BLOCKS:
        if name not in raw:
            continue
        b = {"name": name}
        for k in ROWS:
            if totals.get(k):
                b[k] = round(100.0 * raw[name][k] / totals[k], 1)
        out.append(b)
    return out


def main():
    args = sys.argv[1:]
    hier = None
    if "--hier" in args:
        i = args.index("--hier")
        hier = args[i + 1]
        del args[i:i + 2]
    if len(args) < 2:
        sys.exit(__doc__)
    rpt, bit = args[0], args[1]
    text = open(rpt, encoding="utf-8", errors="replace").read()
    util = parse(text)
    if len(util) != len(ROWS):
        sys.exit(f"could not find all of {list(ROWS.values())} in {rpt}: got {util}")
    data = open(bit, "rb").read()
    doc = {"bitstream_bytes": len(data), "bitstream_sha256": hashlib.sha256(data).hexdigest()[:16], **util,
           "source": os.path.basename(rpt)}
    if hier:
        rows = parse_hier(open(hier, encoding="utf-8", errors="replace").read())
        blocks = blocks_from_hier(rows, available(text))
        if not blocks:
            sys.exit(f"no known blocks found in {hier}")
        doc["blocks"] = blocks
    text_out = json.dumps(doc, separators=(",", ":")) + "\n"   # compact: the board parses it in C
    if len(args) > 2:
        open(args[2], "w").write(text_out)
    print(text_out, end="")


if __name__ == "__main__":
    main()

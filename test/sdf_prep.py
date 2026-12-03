"""Rewrite a signoff SDF into a form Icarus Verilog can annotate onto the shadow netlist.

Usage: python sdf_prep.py IN.sdf OUT.sdf

Three changes, everything else is copied unchanged:

- The top cell type becomes `tt_um_skwuwu_protocol_emu_gl`, the name of the
  renamed netlist in the testbench. Icarus skips a CELL whose type does not
  match, and the top cell holds every INTERCONNECT delay.
- Each SRAM macro cell gets a single `IOPATH A_CLK A_DOUT` with the largest
  rise and fall delay over the 64 output bits (the spread is under 0.2 ns).
  Icarus cannot parse a bit-select in an IOPATH port and stops reading the
  file at the first one.
- The SRAM TIMINGCHECK entries are dropped. They use bit-selects too, and the
  functional SRAM model has no timing checks to annotate.
"""
import re
import sys

TOP = "tt_um_skwuwu_protocol_emu"
SRAM = "RM_IHPSG13_1P_256x64_c2_bm_bist"
TRIPLE = r"\(([\d.]+):([\d.]+):([\d.]+)\)"
DOUT = re.compile(r"\(IOPATH A_CLK A_DOUT\[\d+\] " + TRIPLE + " " + TRIPLE + r"\)")


def cells(text):
    """Split the body into (start, end) spans of top-level CELL blocks."""
    depth, start = 0, None
    i = 0
    while i < len(text):
        c = text[i]
        if c == "(":
            depth += 1
            if depth == 2 and text.startswith("(CELL", i) and not text.startswith("(CELLTYPE", i):
                start = i
        elif c == ")":
            if depth == 2 and start is not None:
                yield start, i + 1
                start = None
            depth -= 1
        i += 1


def sram_cell(block):
    inst = re.search(r"\(INSTANCE ([^)]*)\)", block).group(1)
    paths = [tuple(map(float, m.groups())) for m in DOUT.finditer(block)]
    assert len(paths) == 64, f"{inst}: expected 64 A_DOUT paths, found {len(paths)}"
    rise = [max(p[k] for p in paths) for k in range(3)]
    fall = [max(p[k + 3] for p in paths) for k in range(3)]
    t = lambda v: "(" + ":".join(f"{x:.3f}" for x in v) + ")"
    return (f'(CELL\n  (CELLTYPE "{SRAM}")\n  (INSTANCE {inst})\n  (DELAY\n   (ABSOLUTE\n'
            f"    (IOPATH A_CLK A_DOUT {t(rise)} {t(fall)})\n   )\n  )\n )")


def main(src, dst):
    text = open(src).read()
    out, pos, top_done, srams = [], 0, False, 0
    for s, e in cells(text):
        block = text[s:e]
        if not top_done and f'(CELLTYPE "{TOP}")' in block:
            block = block.replace(f'(CELLTYPE "{TOP}")', f'(CELLTYPE "{TOP}_gl")', 1)
            top_done = True
        elif f'(CELLTYPE "{SRAM}")' in block:
            block = sram_cell(block)
            srams += 1
        out.append(text[pos:s])
        out.append(block)
        pos = e
    out.append(text[pos:])
    assert top_done and srams == 2, (top_done, srams)
    open(dst, "w").write("".join(out))


if __name__ == "__main__":
    main(*sys.argv[1:])

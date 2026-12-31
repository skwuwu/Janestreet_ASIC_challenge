"""Wide shifts: 2 or 4 pins per row (docs/arch/isa.md section 8.4)."""

import random

import pytest

from sw.asm.asm import AsmError, assemble
from sw.tests.harness import Board, HostDrain, HostFeeder

IN = """
.pin A 4 ui0
.pin B 5 ui1
.pin C 6 ui2
.pin D 7 ui3
.pin GO 0 ui4
.shift in={order} ibits={bits}
.wide {n}
        WIDE on
l:      WAIT edge(GO), SHI A -> l if !ISRL
        WAIT !RXF, PUSH -> l
"""
OUT = """
.pin A 0 uio0
.pin B 1 uio1
.pin C 2 uio2
.pin D 3 uio3
.pin CK 4 uo0
.shift out={order} obits={bits} fill=1
.wide {n}
        WIDE on
l:      WAIT !TXE, PULL
b:      A.out=S, CK.out=1
        SHO, CK.out=0 -> b if !OSRL
        -> l if OSRE
        FLAG set 0
        WAIT FALSE
"""


def symbols(word, bits, n, order):
    """The groups of n bits in transmission order, bit i for pin i."""
    k = [word >> s & (1 << n) - 1 for s in range(0, bits, n)]
    return k[::-1] if order == "msb" else k


CASES = [(n, bits, order) for n, widths in ((2, (2, 8, 10, 16)), (4, (4, 8, 12, 16)))
         for bits in widths for order in ("msb", "lsb")]


@pytest.mark.parametrize("n,bits,order", CASES)
def test_in(n, bits, order):
    b = Board([assemble(IN.format(n=n, bits=bits, order=order))])
    got = b.add(HostDrain(0)).words
    b.sys.start()
    b.run(10)
    rng = random.Random(bits)
    words = [rng.getrandbits(bits) for _ in range(6)]
    go = 0
    for w in words:
        for sym in symbols(w, bits, n, order):
            go ^= 1
            b.drive.update({f"ui{i}": sym >> i & 1 for i in range(n)})
            b.drive["ui4"] = go
            b.run(5)
    b.run(20)
    assert got == words


@pytest.mark.parametrize("n,bits,order", CASES)
def test_out(n, bits, order):
    b = Board([assemble(OUT.format(n=n, bits=bits, order=order))])
    rng = random.Random(bits + 1)
    words = [rng.getrandbits(bits) for _ in range(6)]
    b.add(HostFeeder(0, words))
    b.sys.start()
    seen, last = [], 0
    for _ in range(600):
        b.cycle()
        ck = b.sys.uo_out() & 1
        if ck and not last:
            seen.append(b.sys.uio()[0] & (1 << n) - 1)
        last = ck
    assert seen == [s for w in words for s in symbols(w, bits, n, order)]
    assert not b.sys.flags(0) & 1       # OSRL and OSRE agree


def test_group_and_single_pin_actions():
    """In a wide row the first pin action takes the group, the second one pin."""
    b = Board([assemble(""".pin P1 1 uio1
.pin P2 2 uio2
.pin P5 5 uio5
.shift obits=8
.wide 4
        MOV OSR, #0x60
        WIDE on
        P2.oe=1, P5.oe=1
        P1.out=S, P5.out=1
        P2.out=~, P1.out=S
        P1.oe=0, P2.oe=1
        WIDE off
        P1.oe=1
        WAIT FALSE""")])
    for v, phys in enumerate(["uio0", "uio1", "uio2", "uio3", "uio4", "uio5"]):
        b.sys.outmap[phys] = (0, v, False)
    b.sys.start()
    b.run(4)
    assert b.sys.uio()[1] == 0b101111
    b.run(1)
    assert b.sys.uio()[0] == 0b100110
    b.run(1)
    assert b.sys.uio()[0] == 0b100000   # toggled P2; S is one bit, bit 7 of the OSR
    b.run(1)
    assert b.sys.uio()[1] == 0b100100
    b.run(2)
    assert b.sys.uio()[1] == 0b100110


def test_restart_leaves_wide_mode_and_crc_is_not_fed():
    b = Board([assemble(".pin X 0 ui0\n.wide 2\n.crc width=8 poly=7\n.rl len=2\nACC on\nWIDE on\nSHI X\nSHI X\nWAIT FALSE")])
    b.drive["ui0"] = 1
    b.sys.start()
    b.run(12)
    e = b.sys.engines[0]
    assert e.wide and e.ic == 4 and e.isr == 0b0101 and e.crc == 0 and e.rl == 0
    b.sys.start()
    assert not e.wide


@pytest.mark.parametrize("bad", ["WIDE on", ".wide 3", ".wide 4\n.shift obits=6", ".wide 2\n.shift ibits=5",
                                 ".wide 2\nWIDE up"])
def test_errors(bad):
    with pytest.raises(AsmError):
        assemble(bad + "\nWAIT FALSE")

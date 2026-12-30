"""FIFO extension and SEEK (docs/arch/isa.md section 8.2) on the golden model."""

import pytest

from sw.asm import isa
from sw.asm.asm import AsmError, assemble
from sw.tests.harness import Board

ECHO = """
.shift out=msb obits=16 in=msb ibits=16
.buffer tx rx
        WAIT !TXE, PULL
        MOV ISR, OSR
        PUSH -> 0
""".replace("-> 0", "-> top").replace("        WAIT", "top:    WAIT")


def push(b, words, e=0):
    for w in words:
        assert b.sys.push(e, w)
        b.run(4)                                # a host push takes the memory port


def drain(b, e=0):
    out = []
    while (w := b.sys.pop(e)) is not None:
        out.append(w)
        b.run(6)
    return out


def test_ring_order_and_wrap():
    b = Board([assemble(ECHO)])
    b.sys.start()
    for k in range(6):                          # 600 words: both rings wrap twice
        sent = [(k << 8 | i) for i in range(100)]
        push(b, sent)
        b.run(1000)
        assert drain(b) == sent


def test_full_ring_drops_the_push():
    b = Board([assemble(ECHO)])
    b.sys.start()
    b.sys.stop()
    push(b, range(259))                         # 4 in the engine FIFO, 255 in the ring
    assert not b.sys.push(0, 0xDEAD)
    assert b.sys.flags(0) == 0x40
    b.sys.engines[0].enabled = True
    b.run(3000)
    assert b.sys.buf.rx_level(0) == 255 and len(b.sys.engines[0].rxf) == 4
    assert drain(b) == list(range(259))


def test_seek_selects_a_prepared_message():
    b = Board([assemble("""
.shift out=msb obits=16 in=msb ibits=16
.pin A 0 ui0
.buffer tx
        WAIT rise(A), SEEK #40
        PULL                            ; the FIFO is empty right after SEEK
        WAIT !TXE, PULL, T=cap
        MOV ISR, OSR
        PUSH
        MOV R1, #7
        SEEK R1
        WAIT !TXE, PULL
        MOV ISR, OSR
        PUSH
        WAIT FALSE
""")])
    b.level["ui0"] = 0
    b.sys.start()
    push(b, range(100, 200))
    b.run(50)
    b.level["ui0"] = 1
    b.run(60)
    assert [b.sys.pop(0), b.sys.pop(0)] == [140, 107]
    assert b.sys.flags(0) == 0x10               # the PULL on the flushed FIFO


def test_seek_latency():
    """SEEK to TXE false: 5 cycles with the memory free."""
    b = Board([assemble("""
.buffer tx
        WAIT !RXF
        SEEK #0
spin:   WAIT !TXE -> spin if TXE
        WAIT FALSE
""")])
    b.sys.start()
    push(b, range(3))
    b.sys.start()                               # restart empties the ring
    push(b, range(3))
    e = b.sys.engines[0]
    b.sys.engines[0].pc, e.fetching = 1, True
    b.run(1)
    b.run(until=lambda: e.pc == 2, limit=10)
    b.run(20)
    e.pc = 1
    b.cycle()
    n = 1
    while not e.txf:
        b.cycle()
        n += 1
    assert n == 5


def test_two_engines_share_the_memory():
    b = Board([assemble(ECHO), assemble(ECHO)])
    b.sys.start()
    for i in range(200):
        b.sys.push(0, i)
        b.sys.push(1, 0x1000 | i)
        b.run(1)
    b.run(4000)
    assert drain(b, 0) == list(range(200))
    assert drain(b, 1) == [0x1000 | i for i in range(200)]


def test_seek_encoding():
    w = assemble("SEEK #5\nSEEK R3").words
    f = [isa.decode(x) for x in w]
    assert (f[0]["dp_op"], f[0]["dp_a"], f[0]["is"], f[0]["imm"]) == (15, 3, 1, 5)
    assert (f[1]["dp_a"], f[1]["is"], f[1]["dp_b"]) == (3, 0, 3)
    with pytest.raises(AsmError):
        assemble("SEEK #256")
    with pytest.raises(AsmError):
        assemble(".buffer both\nPULL")
    with pytest.raises(isa.EncodingError):
        isa.validate(isa.OP_CTL << 21 | 1 << 18 | 1 << 57)      # immediate on TRAP on

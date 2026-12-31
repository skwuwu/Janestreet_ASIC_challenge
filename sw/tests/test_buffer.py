"""FIFO extension, SEEK (docs/arch/isa.md section 8.2) and CRC banks on the golden model."""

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


# Shifts three words out LSB first: the first with bank 1 (CRC5), the other two
# with bank 0 (CRC16), and pushes the CRC register after each part. The last
# word pushed says whether both parts met their residue.
CRC_BANKS = """
.shift out=lsb obits=16 in=msb ibits=16
.crc width=16 poly=0x8005 residue=0x800D src=out
.set P1 0x05
.set Q1 0x0C
.crc bank=1 width=5 poly=P1 residue=Q1
        ACC bank1
        ACC set
        ACC on
        WAIT !TXE, PULL
tok:    SHO -> tok if !OSRL
        -> bad if !CRCM
        ACC bank0
        ACC set
        MOV R1, #2
word:   WAIT !TXE, PULL
dat:    SHO -> dat if !OSRL
        DEC R1
        -> word if !Z
        -> bad if !CRCM
        MOV ISR, #1
        PUSH
        ACC bank1
        ACC set                         ; 5 ones: A is 1 for five shifts, then 0
        ACC off
        MOV ISR, #0
        MOV R2, #0
cnt:    -> done if !ACC
        ACC shift
        XOR R2, #1 -> cnt
done:   MOV ISR, R2
        PUSH
bad:    WAIT FALSE
"""


def _crc_wire(bits, width, poly):
    """USB style: preset to ones, inverted, sent high bit first."""
    crc = (1 << width) - 1
    for x in bits:
        fb = x ^ crc >> (width - 1)
        crc = crc << 1 & (1 << width) - 1
        crc ^= poly if fb else 0
    return [1 - (crc >> i & 1) for i in range(width - 1, -1, -1)]


def _words(bits):
    return [sum(b << i for i, b in enumerate(bits[k:k + 16])) for k in range(0, len(bits), 16)]


_TOKEN = [int(c) for c in "10100110010"]
_DATA = [int(c) for c in "1100101000111101"]


def _residue(width, poly):
    """CRC register after a message and its inverted CRC. It does not depend on the
    message, so take the one whose CRC is 0: its inverted CRC is all ones."""
    crc = 0
    for _ in range(width):
        fb = 1 ^ crc >> (width - 1)
        crc = (crc << 1 & (1 << width) - 1) ^ (poly if fb else 0)
    return crc


# The USB polynomials agree in their low five bits, so USB numbers alone would
# not notice bank 1 using the polynomial of bank 0; 0x09 (CRC-5/EPC) does.
CRC5_POLYS = (0x05, 0x09)


def crc_banks(poly1):
    """The program and its TX words for one CRC5 polynomial."""
    tx = _words(_TOKEN + _crc_wire(_TOKEN, 5, poly1)) + _words(_DATA + _crc_wire(_DATA, 16, 0x8005))
    return assemble(CRC_BANKS, {"P1": poly1, "Q1": _residue(5, poly1)}), tx


CRC_BANKS_RX = [1, 1, 0]                # both residues met; five ones; FIFO empty


@pytest.mark.parametrize("poly1", CRC5_POLYS)
def test_crc_banks(poly1):
    prog, tx = crc_banks(poly1)
    b = Board([prog])
    b.sys.start()
    push(b, tx)
    b.run(200)
    assert [b.sys.pop(0), b.sys.pop(0), b.sys.pop(0)] == [1, 1, None]
    for word in range(3):                       # one flipped bit in either part is caught
        bad = list(tx)
        bad[word] ^= 0x10
        b = Board([prog])
        b.sys.start()
        for w in bad:
            b.sys.push(0, w)
            b.run(100)
        assert b.sys.pop(0) is None


def test_crc_bank_directive():
    assert _residue(5, 0x05) == 0x0C and _residue(16, 0x8005) == 0x800D
    c = assemble(CRC_BANKS).config
    assert (c.crc_width, c.crc_poly, c.crc_residue) == (16, 0x8005, 0x800D)
    assert (c.crc1_width, c.crc1_poly, c.crc1_residue) == (5, 5, 0x0C)
    with pytest.raises(AsmError):
        assemble(".crc bank=1 src=in\nPULL")

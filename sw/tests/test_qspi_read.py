"""Quad SPI flash read (programs/qspi_read.s)."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, QspiFlashPeer, program


def flash(**kw):
    return QspiFlashPeer([(i * 73 + (i >> 8) * 5 + 11) & 0xFF for i in range(4096)], **kw)


def read(addr, n, mode=0):
    return [n, 0xEB, addr >> 16, addr >> 8 & 0xFF, addr & 0xFF, mode]


@pytest.mark.parametrize("half,tv", [(4, 0), (5, 1), (6, 2), (15, 5)])
def test_read(half, tv):
    b = Board([program("qspi_read.s", HALF=half)])
    f = b.add(flash(tv=tv))
    b.sys.start()
    got = b.add(HostDrain(0)).words
    b.add(HostFeeder(0, read(0x012345, 40) + read(0xFFFFFE, 1, 0x5A) + read(0x000100, 3)))
    b.run(until=lambda: len(got) >= 44, limit=100_000)
    b.run(20 * half)
    n = len(f.mem)
    want = [f.mem[(a + i) % n] for a, k in ((0x012345, 40), (0xFFFFFE, 1), (0x100, 3)) for i in range(k)]
    assert got == want
    assert [(c, a, m) for c, a, m, _ in f.log] == [(0xEB, 0x012345, 0), (0xEB, 0xFFFFFE, 0x5A), (0xEB, 0x100, 0)]
    assert f.min_high >= half and f.min_low >= half


def test_longest_read():
    b = Board([program("qspi_read.s")])
    f = b.add(flash())
    b.sys.start()
    got = b.add(HostDrain(0)).words
    b.add(HostFeeder(0, read(0, 255) + read(7, 1)))
    b.run(until=lambda: len(got) >= 256, limit=100_000)
    b.run(200)
    assert got == f.mem[:255] + [f.mem[7]] and len(f.log) == 2


def test_speed():
    """Data phase at two clocks per byte: 30 Mbit/s with HALF=4 at 60 MHz."""
    b = Board([program("qspi_read.s")])
    b.add(flash())
    b.sys.start()
    drain = b.add(HostDrain(0))
    b.add(HostFeeder(0, read(0, 200)))
    b.run(until=lambda: len(drain.words) >= 50, limit=100_000)
    t = b.t
    b.run(until=lambda: len(drain.words) >= 150, limit=100_000)
    assert abs((b.t - t) / 100 - 16) < 0.5

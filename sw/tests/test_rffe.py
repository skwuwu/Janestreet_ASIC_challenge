"""MIPI RFFE controller (programs/rffe_ctrl.s)."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, RffeDevice, program

DONE = 0xFFFF


def seq(sa, c, frames=(), nread=0):
    return [(sa << 8 | c) << 4, len(frames), nread] + [f << 8 for f in frames]


def reg0(sa, v):
    return seq(sa, 0x80 | v)


def wr(sa, a, v):
    return seq(sa, 0x40 | a, [v])


def rd(sa, a):
    return seq(sa, 0x60 | a, nread=1)


def ext_wr(sa, a, data):
    return seq(sa, len(data) - 1, [a, *data])


def ext_rd(sa, a, n):
    return seq(sa, 0x20 | n - 1, [a], n)


def long_wr(sa, a, data):
    return seq(sa, 0x30 | len(data) - 1, [a >> 8, a & 0xFF, *data])


def long_rd(sa, a, n):
    return seq(sa, 0x38 | n - 1, [a >> 8, a & 0xFF], n)


class Devices:
    """Several devices on one SDATA."""

    def __init__(self, *d):
        self.d = d

    def tick(self):
        for x in self.d:
            x.board = self.board
            x.tick()


def setup(*d, **defs):
    b = Board([program("rffe_ctrl.s", **defs)])
    b.pulls = {"uio0": 0}
    b.add(Devices(*d))
    b.sys.start()
    f, r = b.add(HostFeeder(0, [])), b.add(HostDrain(0)).words

    def do(words, n=1):
        f.words += words
        b.run(until=lambda: r.count(DONE) >= n, limit=100_000)
        out = list(r)
        r.clear()
        return out
    return b, do


@pytest.mark.parametrize("half,tv", [(6, 0), (6, 2), (8, 3), (31, 8)])
def test_all_register_commands(half, tv):
    d, e = RffeDevice(0xA, tv), RffeDevice(0x3, tv)
    b, do = setup(d, e, HALF=half)
    assert do(reg0(0xA, 0x55)) == [DONE] and d.mem[0] == 0x55 and 0 not in e.mem
    assert do(wr(3, 0x1F, 0xC4)) == [DONE] and e.mem[0x1F] == 0xC4
    assert do(rd(3, 0x1F)) == [0xC4, DONE]
    data = [0, 0xFF, 1, 0x80, *range(40, 52)]
    assert do(ext_wr(0xA, 0xE0, data)) == [DONE]
    assert do(ext_rd(0xA, 0xE0, 16)) == [*data, DONE]
    assert do(long_wr(0xA, 0x1234, data[:8])) == [DONE]
    assert do(long_rd(0xA, 0x1233, 8)) == [(0x1233 * 7 + 3) & 0xFF, *data[:7], DONE]
    assert do(wr(0, 0x1C, 0x38)) == [DONE] and d.mem[0x1C] == e.mem[0x1C] == 0x38       # broadcast
    assert not d.errors and not e.errors
    for x in (d, e):
        assert x.min_half >= half and x.ssc_width == x.ssc_low == 2 * half
        assert min(x.idle[1:]) >= 3 * half


def test_back_to_back():
    d = RffeDevice(5)
    b, do = setup(d)
    w = sum((wr(5, i, i * 9) for i in range(8)), []) + ext_rd(5, 0, 8)
    assert do(w, 9) == [DONE] * 8 + [i * 9 for i in range(8)] + [DONE]
    assert not d.errors


def test_slow_host():
    """Every word of a sequence comes late, and the results are read late."""
    d = RffeDevice(5)
    b = Board([program("rffe_ctrl.s")])
    b.pulls = {"uio0": 0}
    b.add(d)
    b.sys.start()
    f = b.add(HostFeeder(0, []))
    for w in ext_wr(5, 0, [7, 9]) + ext_rd(5, 0, 2):
        f.words.append(w)
        b.run(700)
    f.words += ext_rd(5, 0, 16) * 20
    b.run(60_000)
    want = [7, 9] + [i * 7 + 3 & 0xFF for i in range(2, 16)] + [DONE]
    r = b.add(HostDrain(0)).words
    b.run(until=lambda: r.count(DONE) >= 22, limit=100_000)
    assert r == [DONE, 7, 9, DONE] + want * 20 and not d.errors and not b.sys.flags(0)


def test_late_reader_of_writes():
    d = RffeDevice(5)
    b, do = setup(d)
    r = b.peers.pop()
    b.add(HostFeeder(0, sum((reg0(5, i & 127) for i in range(270)), [])))
    b.run(150_000)
    assert len(d.log) < 270             # waits for the reader
    b.add(r)
    b.run(until=lambda: len(d.log) == 270, limit=50_000)
    b.run(500)
    assert r.words == [DONE] * 270 and not b.sys.flags(0) & 0x3F


def test_no_device_and_bad_parity():
    d = RffeDevice(5)
    b, do = setup(d)
    assert do(ext_rd(9, 0, 2)) == [0x100, 0x100, DONE]
    d.corrupt = True
    assert do(ext_rd(5, 0, 2)) == [0x103, 0x10A, DONE]
    d.corrupt = False
    assert do(rd(5, 1)) == [0x0A, DONE] and not d.errors


def test_bus_idle_low():
    """SDATA is driven low between sequences, SCLK stays low."""
    d = RffeDevice(5)
    b, do = setup(d)
    do(rd(5, 1))
    b.record("uo0", "uio0")
    b.run(500)
    assert not any(b.traces["uo0"]) and not any(b.traces["uio0"]) and b.sys.uio()[1] & 1


def test_host_dies():
    d = RffeDevice(5)
    b, do = setup(d, TIMEOUT=2560)
    b.run(20_000)
    assert b.sys.flags(0) == 0          # waiting for work is no hang
    b.add(HostFeeder(0, ext_wr(5, 0, [1, 2, 3])[:5]))
    b.run(2000)
    assert b.sys.uio()[1] & 1
    b.run(6000)
    assert b.sys.flags(0) == 0x80 and not b.sys.uio()[1] & 1 and not b.level["uo0"]
    assert not d.mem


def test_device_checks_parity():
    d = RffeDevice(5)
    d.expect(8, lambda v: None)
    for x in (0, 0, 0, 0, 0, 0, 0, 1, 1):
        d.fall(x)
    assert d.errors == ["parity"]

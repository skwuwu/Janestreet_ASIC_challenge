"""Serial NOR flash controller, single and quad (programs/qspi_flash.s)."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, NorFlashPeer, program

WRITE, READ, DUMMY, POLL = 0, 1, 2, 3
BUSY = 0x01


def seg(kind, n, quad=False, last=False):
    assert 0 < n < 4096
    return kind << 14 | quad << 13 | last << 12 | n


def put(data, quad=False, last=False):
    """Write segment: header and the packed bytes."""
    data = list(data)
    pad = data + [0] * (len(data) % 2)
    return [seg(WRITE, len(data) * (2 if quad else 8), quad, last)] + [
        pad[i] << 8 | pad[i + 1] for i in range(0, len(pad), 2)]


def get(n, quad=False, last=True):
    return [seg(READ, n * (2 if quad else 8), quad, last)]


def addr(a):
    return [a >> 16 & 0xFF, a >> 8 & 0xFF, a & 0xFF]


def cmd(c, *data, last=True, quad=False):
    return put([c, *data], quad, last)


def wait_ready(limit=10, quad=False):
    return cmd(0x05, last=False, quad=quad) + [seg(POLL, BUSY, quad, True), limit]


def quad_read(a, n):            # 1-4-4: address, mode byte, four dummy clocks
    return cmd(0xEB, last=False) + put(addr(a) + [0], True) + [seg(DUMMY, 4, True)] + get(n, True)


def quad_out_read(a, n):        # 1-1-4
    return cmd(0x6B, *addr(a), last=False) + [seg(DUMMY, 8, True)] + get(n, True)


def read(a, n):
    return cmd(0x03, *addr(a), last=False) + get(n)


def erase(a, limit=10):
    return cmd(0x06) + cmd(0x20, *addr(a)) + wait_ready(limit)


def quad_program(a, data):
    return cmd(0x06) + cmd(0x32, *addr(a), last=False) + put(data, True, True) + wait_ready()


def page_program(a, data):
    return cmd(0x06) + cmd(0x02, *addr(a), *data) + wait_ready()


def unpack(words, n):
    """Bytes of an n-byte read; returns (bytes, words used)."""
    k = (n + 1) // 2
    out = []
    for i in range(k):
        out += [words[i]] if n % 2 and i == k - 1 else [words[i] >> 8, words[i] & 0xFF]
    return out, k


def setup(words, tv=0, limit=400_000, want=None, **kw):
    half = kw.pop("half", 4)
    defs = {k: kw.pop(k) for k in ("UNIT",) if k in kw}
    b = Board([program("qspi_flash.s", HALF=half, **defs)])
    b.pulls = {"uio2": 1, "uio3": 1}
    f = b.add(NorFlashPeer(tv=tv, **kw))
    b.sys.start()
    d = b.add(HostDrain(0))
    h = b.add(HostFeeder(0, words))
    if want is not None:
        b.run(until=lambda: len(d.words) >= want and not h.words and b.level["uo1"], limit=limit)
        b.run(20 * half)
        assert len(d.words) == want and not f.errors
    return b, f, d.words


DATA = [(i * 73 + 11) & 0xFF for i in range(256)]


@pytest.mark.parametrize("half,tv", [(4, 0), (4, 1), (5, 2), (8, 4), (15, 9)])
def test_erase_program_read(half, tv):
    """Erase, quad program, and the same data back in all three read formats."""
    n = 31
    b, f, got = setup(erase(0x1000) + quad_program(0x1000, DATA) + read(0x1000, n)
                      + quad_out_read(0x1010, n) + quad_read(0x10FF, 1) + quad_read(0x1000, 256),
                      half=half, tv=tv, want=2 + 16 + 16 + 1 + 128)
    assert got[0] & BUSY == 0 and got[1] & BUSY == 0
    assert unpack(got[2:], n)[0] == DATA[:n]
    assert unpack(got[18:], n)[0] == DATA[0x10:0x10 + n]
    assert got[34] == DATA[255]
    assert unpack(got[35:], 256)[0] == DATA
    assert not f.ignored
    assert f.min_high >= half and f.min_low >= half and f.min_cs >= 2 * half


def test_id_status_wel():
    b, f, got = setup(cmd(0x9F, last=False) + get(3) + cmd(0x06) + cmd(0x05, last=False) + get(1)
                      + cmd(0x04) + cmd(0x05, last=False) + get(1), want=4)
    assert got == [0xEF40, 0x18, 2, 0]


def test_program_semantics():
    """Single-lane program, page wrap, bits only go to 0, and no WEL: nothing happens."""
    b, f, got = setup(page_program(0x20FE, [1, 2, 3, 4]) + page_program(0x20FE, [0xF0])
                      + cmd(0x02, *addr(0x3000), 0) + read(0x20FE, 2) + read(0x2000, 2) + read(0x3000, 1),
                      want=5)
    assert got[2:] == [0x0002, 0x0304, 0xFF]
    assert f.ignored == [0x02]


def test_poll_waits():
    """The next transaction waits for the flash; without the poll the flash ignores it."""
    w = cmd(0x06) + cmd(0x20, *addr(0))
    b, f, got = setup(w + wait_ready() + read(0, 1), want=2, busy=20_000)
    assert got[1] == 0xFF and not f.ignored and b.t > 20_000
    b, f, got = setup(w + read(0, 1), want=1, busy=20_000)
    assert f.ignored == [0x03]


def test_poll_timeout():
    """A flash that stays busy: flag, status to the host, CS# high, queued writes not sent."""
    b, f, got = setup(erase(0, limit=3) + quad_program(0, [0]), stuck=True, UNIT=2560)
    b.run(until=lambda: got, limit=40_000)
    t = b.t
    assert 3 * 2560 < t < 3 * 2560 + 3000
    b.run(20_000)

    assert got == [0x0101] and b.level["uo1"] and b.sys.flags(0) & 1 and not b.sys.flags(0) & 0x80
    assert [c for c, *_ in f.log] == [0x06, 0x20, 0x05] and not f.ignored
    assert not any(b.sys.uio()[1] >> i & 1 for i in range(4))


def test_poll_long_busy():
    """Busy for many timeout units inside the limit: no watchdog stop."""
    b, f, got = setup(erase(0, limit=20) + read(0, 1), want=2, busy=30_000, UNIT=2560)
    assert got[1] == 0xFF and b.sys.flags(0) == 0


def test_qpi():
    """4-4-4: command, address and status on four lanes, with no dummy before the status."""
    w = (cmd(0x38) + cmd(0x06, quad=True) + put([0x02, *addr(0x40), *DATA[:9]], True, True)
         + wait_ready(quad=True)
         + put([0xEB, *addr(0x40), 0], True) + [seg(DUMMY, 4, True)] + get(9, True)
         + cmd(0xFF, quad=True) + read(0x40, 2))
    b, f, got = setup(w, want=1 + 5 + 1)
    assert got[0] & BUSY == 0 and unpack(got[1:], 9)[0] == DATA[:9]
    assert got[6] == DATA[0] << 8 | DATA[1]


def test_qpi_status_read():
    """The pins are released on the falling edge the flash starts to drive on."""
    b, f, got = setup(cmd(0x38) + cmd(0x06, quad=True) + cmd(0x05, last=False, quad=True) + get(1, True), want=1)
    assert got == [2]


def test_poll_mask():
    """Only the masked bits count: WEL is set, BUSY is not."""
    b, f, got = setup(cmd(0x06) + wait_ready(), want=1, limit=5000)
    assert got == [0x0202]


def test_poll_limit_starts_with_the_poll():
    w = cmd(0x06) + cmd(0x20, *addr(0)) + cmd(0x05, last=False) + [seg(POLL, BUSY, last=True)]
    b, f, got = setup(w, stuck=True, UNIT=2560)
    b.run(4500)                         # the host is late with the limit word
    b.sys.push(0, 2)
    t = b.t
    b.run(until=lambda: got, limit=20_000)
    assert 2 * 2560 <= b.t - t < 2 * 2560 + 400


def test_segments_kick():
    """Long segments in a row are progress too."""
    b, f, got = setup([seg(DUMMY, 3000)] * 3 + [seg(DUMMY, 1, last=True)], UNIT=20_480)
    b.run(75_000)
    assert b.level["uo1"] and b.sys.flags(0) == 0


def test_slow_host():
    """FIFO empty and full in the middle of transfers only pause SCK."""
    w = quad_program(0x500, DATA[:64]) + quad_read(0x500, 600)
    b = Board([program("qspi_flash.s")])
    b.pulls = {"uio2": 1, "uio3": 1}
    f = b.add(NorFlashPeer())
    b.sys.start()
    for x in w:
        while not b.sys.push(0, x):
            b.cycle()
        b.run(97)
    b.run(30_000)                       # 300 words wait behind a ring of 255
    assert not b.level["uo1"]
    got = []
    while len(got) < 301:
        x = b.sys.pop(0)
        if x is not None:
            got.append(x)
        b.run(23)
    b.run(100)
    assert unpack(got[1:], 600)[0] == DATA[:64] + [0xFF] * 536
    assert b.level["uo1"] and not f.errors and b.sys.flags(0) == 0


def test_long_read():
    """Several read segments in one transaction: more than one segment can count.
    Transfers of many timeout units that make progress do not trip the watchdog."""
    w = cmd(0x03, *addr(0), last=False) + [seg(READ, 4080), seg(READ, 4080), seg(READ, 16, last=True)]
    b, f, got = setup(page_program(0, DATA) + w, want=1 + 511, limit=600_000, UNIT=2560)
    assert unpack(got[1:], 1022)[0] == DATA + [0xFF] * 766 and b.sys.flags(0) == 0
    assert f.log[-1][0] == 3


def test_host_dies():
    """A transaction the host never finishes: the watchdog stops the engine, CS# rises."""
    b, f, got = setup(cmd(0x06) + cmd(0x32, *addr(0), last=False) + put(DATA[:8], True, True)[:3], UNIT=2560)
    b.run(2000)
    assert not b.level["uo1"]
    b.run(2 * 2560 + 600)
    assert b.level["uo1"] and b.sys.flags(0) == 0x80
    assert not any(b.sys.uio()[1] >> i & 1 for i in range(4))


def test_idle_is_not_a_hang():
    b, f, got = setup(cmd(0x06), UNIT=2560)
    b.run(20_000)
    assert b.sys.flags(0) == 0 and f.wel


def test_speed():
    """Quad data at two clocks per byte: 30 Mbit/s with HALF=4 at 60 MHz."""
    b, f, got = setup(quad_read(0, 400))
    b.run(until=lambda: len(got) >= 20, limit=100_000)
    t = b.t
    b.run(until=lambda: len(got) >= 120, limit=100_000)
    assert abs((b.t - t) / 200 - 16) < 0.5

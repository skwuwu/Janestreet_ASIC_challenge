"""SD card host on the native bus, one and four data lines (programs/sd_cmd.s, sd_dat.s)."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, SdNativeCard, crc7, program, sd_block_lanes

NONE, SHORT, LONG = 0, 1 << 14, 2 << 14
READ, WRITE, BUSY = 0, 1 << 14, 2 << 14
PULLS = {p: 1 for p in ("uio0", "uio4", "uio5", "uio6", "uio7")}


def cmd(i, arg=0, kind=SHORT):
    return [kind | 0x40 | i, arg >> 16, arg & 0xFFFF]


def job(kind, lanes=1):
    return kind | (lanes == 4) << 13 | (0 if kind == BUSY else {1: 257, 4: 260}[lanes])


def block_words(data, lanes):
    """The block as the host sends and receives it: data, then the CRC16 of each line."""
    v = sd_block_lanes(data, lanes)
    k = 16 // lanes
    return [sum(x << lanes * (k - 1 - j) for j, x in enumerate(v[i:i + k])) for i in range(0, len(v), k)]


def data_of(words):
    return [b for w in words[:256] for b in (w >> 8, w & 0xFF)]


def block(seed):
    return [(i * 73 + (i >> 3) * 5 + seed) & 0xFF for i in range(512)]


class Host:
    def __init__(self, half=4, card=None, **defs):
        self.b = Board([program("sd_cmd.s", HALF=half), program("sd_dat.s", **defs)])
        self.b.pulls = PULLS
        self.card = self.b.add(card or SdNativeCard())
        self.b.sys.start()
        self.feed = [self.b.add(HostFeeder(e, [])) for e in (0, 1)]
        self.drain = [self.b.add(HostDrain(e)) for e in (0, 1)]

    def get(self, e, n, limit=200_000):
        d = self.drain[e].words
        self.b.run(until=lambda: len(d) >= n, limit=limit)
        r = d[:n]
        del d[:n]
        return r

    def do(self, i, arg=0):
        """A command with a 48-bit response: checks index and CRC, returns the 32 bits."""
        self.feed[0].words += cmd(i, arg)
        r = self.get(0, 4)
        assert r[0] >> 8 == i and r[3] == 1, r
        return (r[0] & 0xFF) << 24 | r[1] << 8 | r[2] >> 8

    def init(self, lanes):
        self.b.run(100 * 2 * (self.b.sys.engines[0].r[0] + 1))
        self.feed[0].words += cmd(0, 0, NONE)
        assert self.do(8, 0x1AA) == 0x1AA
        for n in range(2):
            self.do(55)
            self.feed[0].words += cmd(41, 0x40300000)
            r = self.get(0, 4)
            assert r[0] >> 8 == 0x3F and (r[0] >> 7 & 1) == n
        self.feed[0].words += cmd(2, 0, LONG)
        r = self.get(0, 10)
        cid = [r[0] & 0xFF] + [b for w in r[1:8] for b in (w >> 8, w & 0xFF)]
        assert r[0] >> 8 == 0x3F and bytes(cid) == SdNativeCard.CID
        assert r[8] == crc7(cid) << 1 | 1 and r[9] == 1
        rca = self.do(3) >> 16
        assert rca == SdNativeCard.RCA
        self.do(7, rca << 16)
        self.feed[1].words.append(job(BUSY))
        assert self.get(1, 1) == [1] and not self.card.dq
        if lanes == 4:
            self.do(55, rca << 16)
            self.do(6, 2)
        return self

    def read(self, addr, lanes):
        self.feed[1].words.append(job(READ, lanes))
        self.do(17, addr)
        return self.get(1, {1: 258, 4: 261}[lanes])

    def write(self, addr, words, lanes):
        self.do(24, addr)
        self.feed[1].words += [job(WRITE, lanes)] + words
        return self.get(1, 1)

    def clean(self):
        assert not self.card.errors and all(ok for *_, ok in self.card.log)
        assert not any(f.words for f in self.feed) and not any(d.words for d in self.drain)
        assert not (self.b.sys.flags(0) | self.b.sys.flags(1)) & ~0x40     # 0x40: HostFeeder retries


def test_crc16_reference():
    """The example of the SD specification, and the line order on four lines."""
    assert sd_block_lanes([0xFF] * 512, 1)[-16:] == [0x7FA1 >> i & 1 for i in reversed(range(16))]
    assert sd_block_lanes([0x12] + [0] * 511, 4)[:2] == [1, 2]


@pytest.mark.parametrize("lanes", [1, 4])
@pytest.mark.parametrize("half,ncr,nac,tv", [(4, 2, 2, 0), (4, 64, 70, 1), (5, 2, 30, 1), (9, 5, 50, 4)])
def test_write_read(lanes, half, ncr, nac, tv):
    """Identification, one block out and back. Read data may overlap the response."""
    h = Host(half, SdNativeCard(ncr=ncr, nac=nac, tv=tv)).init(lanes)
    d = block(lanes)
    assert h.write(0x1234, block_words(d, lanes), lanes) == [5]
    assert h.card.mem == {0x1234: d}
    r = h.read(0x1234, lanes)
    assert r == block_words(d, lanes) + [1 if lanes == 1 else 2]
    assert data_of(r) == d
    assert h.do(13, SdNativeCard.RCA << 16) >> 9 & 15 == 4
    h.clean()
    c = h.card
    assert c.min_gap >= 8 and c.min_high >= half and c.min_low >= half
    assert c.min_setup >= 2 and c.min_hold >= 2


@pytest.mark.parametrize("lanes", [1, 4])
def test_multiple_blocks(lanes):
    """CMD25 and CMD18 with CMD12: blocks back to back, two clocks apart."""
    h = Host(4, SdNativeCard(nac=3)).init(lanes)
    ds = [block(i) for i in range(3)]
    h.do(25, 0x40)
    for d in ds:
        h.feed[1].words += [job(WRITE, lanes)] + block_words(d, lanes)
    assert h.get(1, 3) == [5, 5, 5]
    h.do(12)
    h.feed[1].words.append(job(BUSY))
    assert h.get(1, 1) == [1]
    assert h.card.mem == {0x40 + i: d for i, d in enumerate(ds)}
    h.feed[1].words += [job(READ, lanes)] * 3
    h.do(18, 0x40)
    n = {1: 258, 4: 261}[lanes]
    r = h.get(1, 3 * n)
    h.do(12)
    for i, d in enumerate(ds):
        assert r[i * n:(i + 1) * n] == block_words(d, lanes) + [1 if lanes == 1 else 2]
    h.clean()


@pytest.mark.parametrize("lanes", [1, 4])
def test_slow_host(lanes):
    """The clock pauses while the host is slow in either direction; no bit is lost."""
    h = Host(4).init(lanes)
    d, words = block(9), block_words(block(9), lanes)
    h.do(24, 5)
    h.feed[1].words.append(job(WRITE, lanes))
    for w in words:
        h.b.run(37 if len(words) % 2 else 211)
        h.feed[1].words.append(w)
    assert h.get(1, 1) == [5] and h.card.mem[5] == d
    h.b.peers.remove(h.drain[1])
    h.feed[1].words += [job(READ, lanes)] * 2
    h.do(18, 5)
    n = len(words) + 1
    h.b.run(60_000)                     # 259 words fit, the rest waits in the card
    got = []
    while len(got) < 2 * n:
        x = h.b.sys.pop(1)
        if x is not None:
            got.append(x)
        h.b.run(29)
    st = 1 if lanes == 1 else 2
    assert got == words + [st] + block_words([0xFF] * 512, lanes) + [st]
    assert h.b.sys.flags(1) == 0 and not h.card.errors


@pytest.mark.parametrize("lanes", [1, 4])
def test_write_crc_error(lanes):
    h = Host(4).init(lanes)
    w = block_words(block(1), lanes)
    w[77] ^= 0x10
    assert h.write(7, w, lanes) == [0xB]
    assert h.card.mem == {} and h.card.writes == [(7, False)]
    w[77] ^= 0x10
    assert h.write(7, w, lanes) == [5]


def test_read_errors():
    """A wrong bit: status 0 on one line, visible to the host on four. No end bit: 4."""
    h = Host(4).init(1)
    h.card.mem[3] = block(3)
    h.card.bad_data = 1234
    assert h.read(3, 1)[-1] == 0
    h.card.bad_data = 4096 + 16 - 1 + 1 - 1
    assert h.read(3, 1)[-1] == 0
    h.card.bad_data = None
    assert h.read(3, 1)[-1] == 1
    h = Host(4).init(4)
    h.card.mem[3] = block(3)
    h.card.bad_data = 500
    r = h.read(3, 4)
    assert r[-1] == 2 and block_words(data_of(r), 4) != r[:-1]
    h = Host(4).init(4)                 # one word less: a data bit stands where the end bit should
    h.card.mem[3] = [0] * 512
    h.feed[1].words.append(job(READ, 4) - 8)
    h.do(17, 3)
    assert h.get(1, 253)[-1] == 4


def test_response_errors():
    h = Host(4).init(1)
    h.card.bad_crc = True
    h.feed[0].words += cmd(13, SdNativeCard.RCA << 16)
    assert h.get(0, 4)[3] == 0
    h.card.bad_crc, h.card.bad_end = False, True
    h.feed[0].words += cmd(13, SdNativeCard.RCA << 16)
    assert h.get(0, 4)[3] == 0
    h.card.bad_end, h.card.mute = False, True
    h.feed[0].words += cmd(13, SdNativeCard.RCA << 16)
    t = h.b.t
    assert h.get(0, 1) == [0xFFFF]
    assert (48 + 64) * 8 <= h.b.t - t < 130 * 8
    h.feed[0].words += cmd(2, 0, LONG)
    assert h.get(0, 1) == [0xFFFF]
    h.card.mute = False                 # a short response after a long one that never came
    h.do(13, SdNativeCard.RCA << 16)
    h.clean()


def test_long_response_crc():
    h = Host(4)
    h.b.run(800)
    h.card.state, h.card.bad_crc = "ready", True
    h.feed[0].words += cmd(2, 0, LONG)
    assert h.get(0, 10)[9] == 0


def test_timeouts():
    """No read data, no CRC status, endless busy: 8, and the next job works."""
    u = 25_600
    h = Host(4, UNIT=u).init(4)
    h.feed[1].words.append(job(READ, 4))
    t = h.b.t
    assert h.get(1, 1) == [8] and u <= h.b.t - t < u + 300
    h.feed[1].words += [job(WRITE, 4)] + block_words(block(0), 4)   # the card expects nothing
    t = h.b.t
    assert h.get(1, 1) == [8] and u <= h.b.t - t < u + 10_000
    h.card.stuck = True
    t = h.b.t
    assert h.write(1, block_words(block(0), 4), 4) == [8]
    assert 2 * u <= h.b.t - t < 2 * u + 12_000
    h.card.dq = [0] * 100_000           # the limit starts with the job, not before
    h.b.run(2 * u)
    h.feed[1].words.append(job(BUSY))
    t = h.b.t
    assert h.get(1, 1) == [8] and 2 * u <= h.b.t - t < 2 * u + 300
    h.card.stuck, h.card.dq = False, []
    h.card.mem[2] = block(2)
    assert data_of(h.read(2, 4)) == block(2)


def test_busy_longer_than_one_unit():
    h = Host(4, card=SdNativeCard(busy=4500), UNIT=25_600).init(1)
    assert h.write(1, block_words(block(0), 1), 1) == [5]


def test_clock_change():
    """400 kHz for identification, then 7.5 MHz by a write to R0."""
    h = Host(75).init(4)
    assert h.card.min_high >= 75 and h.card.min_low >= 75
    h.b.sys.set_reg(0, 0, 3)
    h.card.mem[9] = block(9)
    t = h.b.t
    assert data_of(h.read(9, 4)) == block(9)
    assert h.b.t - t < 14_000
    h.clean()


def test_queued_busy_wait():
    """A busy wait queued behind a read: the clock runs again."""
    h = Host(4).init(4)
    h.feed[1].words += [job(READ, 4), job(BUSY)]
    h.do(17, 0)
    assert h.get(1, 262, limit=30_000)[-2:] == [2, 1]


def test_speed():
    """Four lines at 7.5 MHz: 30 Mbit/s inside a block."""
    h = Host(4).init(4)
    h.feed[1].words += [job(READ, 4)]
    h.do(17, 0)
    d = h.drain[1].words
    h.b.run(until=lambda: len(d) >= 50, limit=100_000)
    t, n = h.b.t, len(d)
    h.b.run(until=lambda: len(d) >= n + 100, limit=100_000)
    assert abs((h.b.t - t) / 100 - 32) < 0.5

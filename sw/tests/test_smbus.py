"""SMBus controller and target firmware: transfers, PEC, timeouts, recovery."""

import random
import re

import pytest

from sw.asm.asm import assemble
from sw.tests.harness import (PROGRAMS, Board, GenPeer, HostDrain, HostFeeder, I2cControllerPeer, SmbusHost,
                              SmbusTargetPeer, WiredAnd, edges, program, smbus_pec)
from sw.tests.test_i2c import SPEC

SDA, SCL = "uio0", "uio1"
START, READ, PEC, COUNT, STOP, BUSRESET = 0x80, 0x40, 0x20, 0x10, 0x08, 0x04
OK, NACK, BADPEC, LOST, TIMEOUT, STUCK = range(6)
TIMING = {100: dict(T_LOW_HALF=149, T_HIGH=297, T_FREE=3000), 400: dict(T_LOW_HALF=39, T_HIGH=66, T_FREE=600)}
LIMIT = 20480                                   # scaled timeout, a multiple of 256
A = 0x50


def w(data, flags=0):
    return data << 8 | flags


def write(data, pec=True, addr=A):
    """Host words: the bytes after the address, then the PEC."""
    ws = [w(addr << 1, START)] + [w(d) for d in data]
    if pec:
        ws.append(w(0, PEC))
    ws[-1] |= STOP
    return ws


def read(cmd, n, pec=True, addr=A, block=False):
    ws = [w(addr << 1, START), w(cmd), w(addr << 1 | 1, START)]
    ws += [w(0, READ | COUNT)] if block else [w(0, READ)] * n
    if pec:
        ws.append(w(0, READ | PEC))
    ws[-1] |= STOP
    return ws


def reply(cmd, data, addr=A):
    """What a target sends for a read command, PEC included."""
    return list(data) + [smbus_pec([addr << 1, cmd, addr << 1 | 1, *data])]


def got(data):
    return [0x100 | d for d in data]


class Ctrl:
    def __init__(self, *peers, khz=400, limit=LIMIT):
        self.b = Board([program("smbus_ctrl.s", TIMEOUT=limit, **TIMING[khz])], open_drain=(SDA, SCL), rise=3)
        self.b.record(SDA, SCL)
        for p in peers:
            self.b.add(p)
        self.b.sys.start()
        self.feed = self.b.add(HostFeeder(0, []))
        self.rx = self.b.add(HostDrain(0)).words

    def do(self, words, results=1, limit=400_000):
        """Runs until `results` result words (and their host words) have arrived."""
        self.rx.clear()
        self.feed.words += words

        def done():
            n, i = 0, 0
            while i < len(self.rx):
                if self.rx[i] < 0x100:
                    n += 1
                    i += self.rx[i] != 0
                i += 1
            return n >= results and i == len(self.rx)
        self.b.run(until=done, limit=limit)
        return list(self.rx)


def check_bus_timing(b, khz):
    spec, sda, scl = SPEC[khz], b.traces[SDA], b.traces[SCL]
    se = edges(scl)
    assert min(y - x for x, y in zip(se, se[1:]) if not scl[x]) >= spec["tlow"]
    assert min(y - x for x, y in zip(se, se[1:]) if scl[x]) >= spec["thigh"]
    assert min(y - x for x, y in zip(se, se[2:]) if not scl[x]) >= spec["period"]
    stop = None
    for d in edges(sda):
        prev, nxt = max((x for x in se if x < d), default=None), min((x for x in se if x > d), default=None)
        if not scl[d]:
            assert nxt - d >= spec["tsu_dat"]
        elif sda[d]:
            assert d - prev >= spec["tsto"]
            stop = d
        else:
            assert nxt - d >= spec["tsta"]
            assert prev is None or stop is not None and prev < stop or d - prev >= spec["tsta"]
            assert stop is None or prev != max(x for x in se if x < stop) or d - stop >= spec["tlow"]


# ------------------------------------------------------------ controller


def test_default_timeout_is_in_the_smbus_window():
    for name in ("smbus_ctrl.s", "smbus_tgt.s"):
        c = program(name).config
        assert 25 <= c.timeout * 256 / 60000 <= 35 and c.watchdog


@pytest.mark.parametrize("khz", [100, 400])
def test_controller_transfers(khz):
    blk = [0x11, 0x22, 0x33]
    t = SmbusTargetPeer(A, reply(0x8B, [0x34, 0x12]) + reply(0x99, [3, *blk]) + [2, 0xAA, 0xBB])
    c = Ctrl(t, khz=khz)
    assert c.do(write([0x21, 0xCD, 0xAB])) == [OK]
    assert t.written == [0x21, 0xCD, 0xAB, smbus_pec([A << 1, 0x21, 0xCD, 0xAB])]
    assert c.do(read(0x8B, 2)) == got([0x34, 0x12]) + [OK]
    assert t.master_acks == [0, 0, 1]
    assert c.do(read(0x99, 0, block=True)) == got([3, *blk]) + [OK]
    t.master_acks.clear()
    assert c.do(read(0x99, 0, block=True, pec=False)) == got([2, 0xAA, 0xBB]) + [OK]
    assert t.master_acks == [0, 0, 1]
    c.b.run(1000)
    assert t.events[-1] == "stop" and c.b.traces[SDA][-1] and c.b.traces[SCL][-1]
    check_bus_timing(c.b, khz)


def test_controller_quick_command_and_empty_block():
    t = SmbusTargetPeer(A, [0])
    c = Ctrl(t)
    assert c.do([w(A << 1, START | STOP)]) == [OK]
    assert [e if isinstance(e, str) else e[0] for e in t.events] == ["start", "addr", "stop"]
    assert c.do(read(1, 0, block=True, pec=False)) == got([0]) + [OK]
    assert t.master_acks == [1]


@pytest.mark.parametrize("seed", range(4))
def test_controller_detects_every_single_bit_error(seed):
    rnd = random.Random(seed)
    data = [rnd.randrange(256) for _ in range(2)]
    good = reply(0x8B, data)
    for bit in rnd.sample(range(24), 6):
        bad = list(good)
        bad[bit // 8] ^= 0x80 >> bit % 8
        c = Ctrl(SmbusTargetPeer(A, bad + good))
        words = read(0x8B, 2)
        assert c.do(words) == got(bad[:2]) + [BADPEC, words[-1]]
        assert c.do(words) == got(data) + [OK]


@pytest.mark.parametrize("at", [0, 1, 3])
def test_controller_nack_stops_and_drops_the_rest(at):
    t = SmbusTargetPeer(A, nack_at=at)
    c = Ctrl(t)
    words = write([1, 2, 3])
    assert c.do(words + write([7])) == [NACK, words[at]]
    assert t.events[-1] == "stop"
    t.written.clear()
    assert c.do([]) == [OK] and t.written == [7, smbus_pec([A << 1, 7])]


def test_controller_waits_for_a_legal_stretch():
    t = SmbusTargetPeer(A, hang_at=1, hang=LIMIT - 1000)
    assert Ctrl(t).do(write([1, 2])) == [OK]


def test_controller_times_out_on_scl_low():
    t = SmbusTargetPeer(A, hang_at=1, hang=3 * LIMIT)
    c = Ctrl(t)
    words = write([1, 2])
    assert c.do(words) == [STUCK, words[1]]
    low = max(x for x in edges(c.b.traces[SCL]) if not c.b.traces[SCL][x])
    assert LIMIT - 300 < c.b.t - low < LIMIT + 300
    c.b.run(3 * LIMIT)
    t.state = "idle"
    t._sda(1)
    assert c.do(words) == [OK]                          # the bus works again


class StuckSda:
    """A target that lost its place in a read: SDA low until it has seen n clocks."""

    def __init__(self, n):
        self.n, self.prev, self.board = n, 1, None

    def tick(self):
        scl = self.board.level[SCL]
        self.n -= self.prev and not scl
        self.prev = scl
        self.board.drive[SDA] = 0 if self.n > 0 else None


@pytest.mark.parametrize("n", [1, 5, 9])
def test_controller_clears_a_stuck_sda(n):
    s = StuckSda(n)
    c = Ctrl(s)
    words = write([1])
    assert c.do(words) == [TIMEOUT, words[0]]
    c.b.peers.remove(s)
    c.b.run(200)
    assert c.b.traces[SDA][-1] and c.b.traces[SCL][-1]
    t = c.b.add(SmbusTargetPeer(A))
    assert c.do(words) == [OK] and t.written[0] == 1


def test_controller_reports_an_sda_it_cannot_clear():
    c = Ctrl(StuckSda(1000))
    words = write([1])
    assert c.do(words) == [STUCK, words[0]]
    scl = c.b.traces[SCL]
    assert sum(not scl[x] for x in edges(scl)) in (9, 10) and scl[-1]


def test_controller_host_stops_in_the_middle():
    t = SmbusTargetPeer(A)
    c = Ctrl(t)
    words = write([1, 2])
    assert c.do(words[:2]) == [TIMEOUT, words[1]]
    assert t.events[-1] == "stop"
    c.b.run(5 * LIMIT)                                  # still waiting for the STOP word, not hung
    assert c.b.sys.engines[0].enabled
    assert c.do(words[2:] + words) == [OK]


class Rival(I2cControllerPeer):
    """Second controller that starts in the same moment as the first."""

    def proc(self):
        self._rel(self.sda)
        self._rel(self.scl)
        yield lambda: self.lv(self.scl) and not self.lv(self.sda)
        for op in self.ops:
            if op[0] == "start":
                yield from self.start()
            elif op[0] == "stop":
                yield from self.stop()
            else:
                for i in range(8):
                    yield from self.clock(op[1] >> 7 - i & 1)
                self.results.append((yield from self.clock(1)))


@pytest.mark.parametrize("other", [[0x40 << 1, 0x01], [A << 1, 0x0F, 0x55], [A << 1, 0x10, 0x01]])
def test_controller_loses_arbitration(other):
    mine = write([0x10, 0x81])
    t, u = SmbusTargetPeer(A), SmbusTargetPeer(0x40)
    r = Rival([("start",)] + [("write", x) for x in other] + [("stop",)], tlow=90, thigh=70)
    c = Ctrl(WiredAnd(t, u, r))
    diff = next(i for i, (x, y) in enumerate(zip([A << 1, 0x10, 0x81], other)) if x != y)
    assert c.do(mine) == [LOST, mine[diff]]
    c.b.run(until=lambda: r.done)
    assert r.results == [0] * len(other)                # the winner's transfer is intact
    assert (u if other[0] != A << 1 else t).written == other[1:]
    t.written.clear()
    assert c.do(mine) == [OK] and t.written[:2] == [0x10, 0x81]


def test_controller_waits_while_the_bus_is_busy():
    t = SmbusTargetPeer(A)
    p = I2cControllerPeer([("start",), ("write", A << 1), ("write", 0xFF), ("write", 0xFF), ("stop",)],
                          tlow=300, thigh=280, lead=1)
    c = Ctrl(WiredAnd(t, p), khz=100)
    assert c.do(write([5])) == [OK]
    assert [e for e in t.events if isinstance(e, str)] == ["start", "stop"] * 2
    assert p.results == [("ack", 0)] * 3 and t.written[:3] == [0xFF, 0xFF, 5]


def test_controller_bus_reset_command():
    c = Ctrl(SmbusTargetPeer(A))
    assert c.do([w(0, BUSRESET | STOP)]) == [OK]
    e = edges(c.b.traces[SCL])
    assert len(e) == 2 and 2 * LIMIT <= e[1] - e[0] < 2 * LIMIT + 20
    assert c.do(write([1])) == [OK]


def small_fifo(name, **defines):
    """The program without its FIFO extension, so that few words fill the RX FIFO."""
    src = open(f"{PROGRAMS}/{name}").read()
    return assemble(re.sub(r"(?m)^\.buffer.*$", "", src), defines)


def test_controller_survives_a_host_that_does_not_read():
    b = Board([small_fifo("smbus_ctrl.s", TIMEOUT=LIMIT, **TIMING[400])], open_drain=(SDA, SCL), rise=3)
    t = b.add(SmbusTargetPeer(A))
    b.sys.start()
    b.add(HostFeeder(0, [w(A << 1, START | STOP)] * 6))
    b.run(6 * LIMIT)
    assert b.sys.engines[0].enabled and t.events.count("stop") == 5
    assert b.level[SDA] and b.level[SCL]
    d = b.add(HostDrain(0))
    b.run(5000)
    assert d.words == [OK] * 6


# ------------------------------------------------------------ target

ME = 0x42 << 1
WORD, BLOCK, QUIET = 0x80 | PEC | 2, 0x80 | PEC | 0x10, 0x80
COMMANDS = {0x21: WORD, 0x22: BLOCK, 0x23: 0x82, 0x8B: QUIET, 0x99: QUIET, 0xEE: 0xC0, 0x37: 0x82, 0x03: 0x80 | PEC}


def last(data, pec=()):
    """Host words of a read reply: data, then the PEC computed by the engine."""
    return [w(d) for d in data] + [w(0, PEC | 0x08)]


def seq(*parts):
    """('write', x) ops from ints, 'S' and 'P', and ('read', ack) tuples."""
    return [("start",) if p == "S" else ("stop",) if p == "P" else p if isinstance(p, tuple) else ("write", p)
            for p in parts]


def target(ops, reads=(), khz=100, limit=LIMIT, thd=0, **host):
    b = Board([program("smbus_tgt.s", TIMEOUT=limit)], open_drain=(SDA, SCL), rise=3)
    b.record(SDA, SCL)
    b.sys.start()
    b.run(20)
    h = b.add(SmbusHost(COMMANDS, reads, **host))
    t = {400: dict(tlow=80, thigh=40), 100: dict(tlow=300, thigh=250)}[khz]
    p = b.add(I2cControllerPeer(ops, thd=thd, **t))
    b.run(until=lambda: p.done, limit=1_000_000)
    b.run(400)
    assert not b.sys.engines[0].oe[0] and not b.sys.engines[0].oe[1]
    return b, h, p


def bits(p):
    return [r[1] for r in p.results]


def pec(*data):
    return smbus_pec(data)


@pytest.mark.parametrize("khz,thd,delay", [(100, 0, 0), (100, 20, 3000), (400, 0, 0), (400, 10, 500)])
def test_target_writes(khz, thd, delay):
    ops = seq("S", ME, 0x21, 0xCD, 0xAB, pec(ME, 0x21, 0xCD, 0xAB), "P",
              "S", ME, 0x22, 3, 1, 2, 3, pec(ME, 0x22, 3, 1, 2, 3), "P",
              "S", ME, 0x23, 9, 8, "P", "S", ME, 0x03, pec(ME, 3), "P", "S", ME, "P")
    b, h, p = target(ops, khz=khz, thd=thd, delay=delay)
    assert bits(p) == [0] * len(p.results)
    assert h.words == [0x100 | ME, 0x221, 0x2CD, 0x2AB, 0, 0x100 | ME, 0x222, 0x203, 0x201, 0x202, 0x203, 0,
                       0x100 | ME, 0x223, 0x209, 0x208, 0, 0x100 | ME, 0x203, 0, 0x100 | ME, 0]


@pytest.mark.parametrize("khz,delay", [(100, 0), (100, 3000), (400, 0), (400, 500)])
def test_target_reads(khz, delay):
    r = lambda n: [("read", 0)] * n + [("read", 1)]
    blk = [6, 1, 2, 3, 4, 5, 6]
    ops = seq("S", ME, 0x8B, "S", ME | 1, *r(2), "P", "S", ME, 0x99, "S", ME | 1, *r(7), "P",
              "S", ME, 0x37, 0x11, 0x22, "S", ME | 1, *r(2), "P", "S", ME | 1, *r(1), "P")
    b, h, p = target(ops, [last([0x34, 0x12]), last(blk), last([0x55, 0x66]), last([0x77])], khz=khz, delay=delay)
    data = [v for k, v in p.results if k == "data"]
    assert data == [0x34, 0x12, pec(ME, 0x8B, ME | 1, 0x34, 0x12), *blk, pec(ME, 0x99, ME | 1, *blk),
                    0x55, 0x66, pec(ME, 0x37, 0x11, 0x22, ME | 1, 0x55, 0x66), 0x77, pec(ME | 1, 0x77)]
    assert [x for x in h.words if x < 0x100] == [0] * 4


@pytest.mark.parametrize("bit", range(0, 32, 3))
def test_target_nacks_a_bad_pec(bit):
    msg = [0x21, 0xCD, 0xAB, pec(ME, 0x21, 0xCD, 0xAB)]
    msg[max(1, bit // 8)] ^= 0x80 >> bit % 8
    b, h, p = target(seq("S", ME, *msg, "P", "S", ME, 0x23, 9, 8, "P"))
    assert bits(p) == [0, 0, 0, 0, 1] + [0] * 4
    assert h.words[4] == 0x01 and h.words[-1] == 0


@pytest.mark.parametrize("ops,acks,result", [
    (seq("S", ME, 0x23, 1, 2, 3, "P"), [0, 0, 0, 0, 1], 0x02),              # a byte too many
    (seq("S", ME, 0x03, pec(ME, 3), 1, 2, "P"), [0, 0, 0, 1, 1], 0x02),     # ... after the PEC
    (seq("S", ME, 0x23, 1, "P"), [0, 0, 0], 0x04),
    (seq("S", ME, 0x21, 1, "P"), [0, 0, 0], 0x24),
    (seq("S", ME, 0x21, 1, 2, "P"), [0] * 4, 0x20),
    (seq("S", ME, 0x22, "P"), [0] * 2, 0x30),
    (seq("S", ME, 0x22, 3, 1, "P"), [0] * 4, 0x24),
    (seq("S", ME, 0xEE, 5, "P"), [0, 1, 1], 0x40),                          # refused by the host
    (seq("S", ME, ("bits", [1, 0, 1]), "P"), [0], 0x04),                    # not a quick command
    (seq("S", ME, 0x23, 1, 2, ("bits", [0]), "P"), [0] * 4, 0x04),
])
def test_target_reports_malformed_writes(ops, acks, result):
    b, h, p = target(ops + seq("S", ME, 0x23, 9, 8, "P"))
    assert bits(p) == acks + [0] * 4
    res = [x for x in h.words if x < 0x100]
    assert res == [result, 0]


def test_target_ignores_other_addresses():
    near = [x for i in range(1, 8) for x in ("S", ME ^ 1 << i, 0x21, "P")]
    b, h, p = target(seq(*near, "S", 0x91, ("read", 1), "P", "S", ME, 0x23, 9, 8, "P"))
    assert bits(p) == [1] * 15 + [0xFF, 0, 0, 0, 0]
    assert h.words == [0x100 | ME, 0x223, 0x209, 0x208, 0]


def test_target_controller_takes_less_or_more_than_offered():
    ops = seq("S", ME, 0x8B, "S", ME | 1, ("read", 1), "P", "S", ME, 0x8B, "S", ME | 1, *[("read", 0)] * 3,
              ("read", 1), "P", "S", ME, 0x8B, "S", ME | 1, ("read", 1), "P")
    b, h, p = target(ops, [last([1, 2, 3]), [w(0xA5, 0x08)], last([7])])
    assert [v for k, v in p.results if k == "data"] == [1, 0xA5, 0xFF, 0xFF, 0xFF, 7]


@pytest.mark.parametrize("ops", [seq("S", ME, ("bits", [0, 0, 1])), seq("S", ME, 0x21, 1),
                                 seq("S", ME, 0x8B, "S", ME | 1, ("bits", [1, 1, 1]))])
def test_target_lets_go_when_the_clock_stops(ops):
    b = Board([program("smbus_tgt.s", TIMEOUT=LIMIT)], open_drain=(SDA, SCL), rise=3)
    b.record(SDA)
    b.sys.start()
    h = b.add(SmbusHost(COMMANDS, [[w(0)], last([9])]))
    p = b.add(I2cControllerPeer(ops, tlow=300, thigh=250))
    b.run(until=lambda: p.done)                         # leaves SCL low
    t0 = b.t
    b.run(LIMIT + 600)
    e = b.sys.engines[0]
    assert h.words[-1] == 0x08 and e.oe[:2] == [0, 0] and e.enabled
    assert len(h.words) and b.t - t0 < 2 * LIMIT
    b.peers.remove(p)
    b.drive[SCL] = b.drive[SDA] = None
    b.run(4 * LIMIT)                                    # idle: no watchdog stop
    assert e.enabled and h.words.count(0x08) == 1
    p = b.add(I2cControllerPeer(seq("S", ME, 0x23, 9, 8, "P"), tlow=300, thigh=250))
    b.run(until=lambda: p.done)
    b.run(400)
    assert bits(p) == [0] * 4 and h.words[-1] == 0


@pytest.mark.parametrize("ops", [seq("S", ME, 0x21), seq("S", ME | 1)])
def test_target_silent_host_does_not_block_the_bus(ops):
    b, h, p = target(ops + seq("P"), mute=True)
    scl, se = b.traces[SCL], edges(b.traces[SCL])
    lows = [y - x for x, y in zip(se, se[1:]) if not scl[x]]
    assert LIMIT - 300 < max(lows) < LIMIT + 700
    assert 0x08 in h.words


def test_target_survives_a_host_that_does_not_read():
    b = Board([small_fifo("smbus_tgt.s", TIMEOUT=LIMIT)], open_drain=(SDA, SCL), rise=3)
    b.record(SCL)
    b.sys.start()
    p = b.add(I2cControllerPeer(seq(*["S", ME, "P"] * 2, "S", ME, "P"), tlow=300, thigh=250))
    b.run(until=lambda: p.done, limit=200_000)          # the third address does not fit
    b.run(6 * LIMIT)
    e, scl = b.sys.engines[0], b.traces[SCL]
    se = edges(scl)
    assert LIMIT - 300 < max(y - x for x, y in zip(se, se[1:]) if not scl[x]) < LIMIT + 700
    assert e.enabled and e.oe[:2] == [0, 0] and scl[-1]
    d = b.add(HostDrain(0))
    b.run(100)
    assert d.words == [0x100 | ME, 0, 0x100 | ME, 0, 8]
    p = b.add(I2cControllerPeer(seq("S", ME, "P"), tlow=300, thigh=250))
    b.run(until=lambda: p.done)
    b.run(400)
    assert d.words[-2:] == [0x100 | ME, 0]

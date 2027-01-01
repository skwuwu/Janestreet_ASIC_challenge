"""I3C SDR controller (programs/i3c_ctrl.s)."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, I3cBus, I3cTarget, program

STOP = 0
ACK, NACK, IBI, END, CUT, FREE, STUCK = range(0xFFFF, 0xFFF8, -1)
PULLS = {"uio0": 1, "uio1": 1}
W7E, R7E = 0xFC, 0xFD
ENTDAA, RSTDAA, GETPID, GETBCR, SETDASA, DISEC, ENEC = 0x07, 0x06, 0x8D, 0x8E, 0x87, 0x01, 0x00
PID_A, PID_B, PID_C = 0x04A200112233, 0x04A200112234, 0x03FF00000001


def hdr(a, r=0):
    return (a << 1 | r) << 8 | 1


def wr(*data):
    return [d << 8 | 2 for d in data]


def rd(n):
    return n << 3 | 3


def assign(a):
    return (a << 1 | ~bin(a).count("1") & 1) << 8 | 4


BROADCAST = W7E << 8 | 1


def ccc(code, *data):
    return [BROADCAST] + wr(code, *data) + [STOP]


def direct(code, a, *data):
    return [BROADCAST] + wr(code) + [hdr(a)] + wr(*data) + [STOP]


def get(code, a, n):
    return [BROADCAST] + wr(code) + [hdr(a, 1), rd(n), STOP]


def write(a, *data):
    return [BROADCAST, hdr(a)] + wr(*data) + [STOP]


def read(a, index, n):
    return [BROADCAST, hdr(a)] + wr(index) + [hdr(a, 1), rd(n), STOP]


def daa(*addrs):
    w = [BROADCAST] + wr(ENTDAA)
    for a in addrs:
        w += [R7E << 8 | 1, assign(a)]
    return w + [R7E << 8 | 1, STOP]


class Host:
    def __init__(self, *targets, **defs):
        self.b = Board([program("i3c_ctrl.s", **defs)])
        self.b.pulls = PULLS
        self.bus = self.b.add(I3cBus(*targets))
        self.b.sys.start()
        self.feed = self.b.add(HostFeeder(0, []))
        self.words = self.b.add(HostDrain(0)).words

    def until_free(self, n=1, limit=400_000):
        self.b.run(until=lambda: self.words.count(FREE) >= n, limit=limit)
        r = list(self.words)
        self.words.clear()
        return r

    def do(self, words):
        self.feed.words += words
        r = self.until_free()
        assert r[-1] == FREE
        assert all(t.phase == "idle" for t in self.bus.targets), "no STOP seen"
        return r[:-1]

    def clean(self):
        assert not any(t.errors for t in self.bus.targets)
        assert not self.b.sys.flags(0) & ~0x40 and not self.words


def target(a, **kw):
    return I3cTarget(kw.pop("pid", PID_A), dyn=a, **kw)


@pytest.mark.parametrize("half,od,tv", [(6, 15, 0), (6, 12, 2), (10, 20, 5), (30, 30, 10)])
def test_assign_write_read(half, od, tv):
    """ENTDAA for three targets in PID order, then private transfers with each."""
    ts = [I3cTarget(p, bcr=i, dcr=0xC0 + i, tv=tv) for i, p in enumerate((PID_A, PID_B, PID_C))]
    h = Host(*ts, HALF=half, ODLOW=od)
    r = h.do(daa(0x10, 0x12, 0x15))
    want = [ACK]
    for i in (2, 0, 1):
        want += [ACK, *ts[i].pid.to_bytes(6, "big"), i, 0xC0 + i, ACK]
    assert r == want + [NACK]
    assert [t.dyn for t in ts] == [0x12, 0x15, 0x10]
    for t in ts:
        data = [t.dyn, 0x00, 0xFF, 0x5A, 0x01]
        assert h.do(write(t.dyn, 0x20, *data)) == [ACK, ACK]
        assert t.mem[0x20:0x25] == data
        assert h.do(read(t.dyn, 0x1F, 7)) == [ACK, ACK, ACK, 0x1F, *data, 0x25, CUT]
    assert len(ts[0].writes) == 5
    h.clean()
    assert h.bus.min_high >= half and h.bus.min_low >= half and h.bus.min_header_low >= od


def test_read_ended_by_target():
    """T = 0 after the last byte; with exactly that many asked for the target still wins."""
    h = Host(target(0x21))
    assert h.do(read(0x21, 0xFD, 20)) == [ACK, ACK, ACK, 0xFD, 0xFE, 0xFF, END]
    assert h.do(read(0x21, 0xFD, 3)) == [ACK, ACK, ACK, 0xFD, 0xFE, 0xFF, END]
    assert h.do(read(0x21, 0xFF, 1)) == [ACK, ACK, ACK, 0xFF, END]
    assert h.do(read(0x21, 0, 1)) == [ACK, ACK, ACK, 0, CUT]
    h.clean()


def test_read_then_repeated_start():
    """After a read cut short the header follows the START already on the bus."""
    t, u = target(0x21), target(0x32, pid=PID_B)
    h = Host(t, u)
    w = [BROADCAST, hdr(0x21, 1), rd(2), hdr(0x32)] + wr(7, 0xEE) + [hdr(0x21, 1), rd(1), STOP]
    assert h.do(w) == [ACK, ACK, 0, 1, CUT, ACK, ACK, 0, CUT]
    assert u.mem[7] == 0xEE and not t.writes
    h.clean()


def test_ccc():
    """Broadcast and direct CCCs, set and get."""
    t = I3cTarget(PID_A, bcr=0x06, dcr=0x44, static=0x50)
    h = Host(t)
    assert h.do(direct(SETDASA, 0x50, 0x2B << 1)) == [ACK, ACK]
    assert t.dyn == 0x2B
    assert h.do(get(GETPID, 0x2B, 6)) == [ACK, ACK, *PID_A.to_bytes(6, "big"), END]
    assert h.do(get(GETBCR, 0x2B, 1)) == [ACK, ACK, 0x06, END]
    assert h.do(ccc(DISEC, 0x01)) == [ACK] and not t.enabled
    assert h.do(direct(ENEC | 0x80, 0x2B, 0x01)) == [ACK, ACK] and t.enabled
    assert h.do(ccc(RSTDAA)) == [ACK] and t.dyn is None
    h.clean()


def test_nack_drops_transaction():
    """A missing target: NACK, no byte of the rest reaches the bus, the next one works."""
    t = target(0x21)
    h = Host(t)
    h.feed.words += read(0x33, 8, 8) + write(0x21, 1, 2)
    assert h.until_free(2) == [ACK, NACK, FREE, ACK, ACK, FREE]
    assert t.writes == [(1, 2)]
    h.clean()


def test_daa_address_refused():
    t = I3cTarget(PID_A)
    t.nack_next = 1
    h = Host(t)
    ident = [*PID_A.to_bytes(6, "big"), 0, 0]
    assert h.do(daa(0x10, 0x12)) == [ACK, ACK, *ident, NACK]
    assert h.do(daa(0x10)) == [ACK, ACK, *ident, ACK, NACK] and t.dyn == 0x10


def test_interrupt_from_idle():
    """Odd address: payload follows; even: none."""
    t, u = target(0x21, bcr=6), target(0x32, pid=PID_B, bcr=2)
    h = Host(t, u, ODLOW=30)
    h.b.run(500)
    t.ibi = [[0xA1, 0xB2, 0xC3]]
    assert h.until_free() == [IBI, 0x43, 0xA1, 0xB2, 0xC3, END, FREE]
    u.ibi = [[]]
    assert h.until_free() == [IBI, 0x65, FREE]
    t.ibi, u.ibi = [[1]], [[]]          # both at once: the lower address goes first
    assert h.until_free(2) == [IBI, 0x43, 1, END, FREE, IBI, 0x65, FREE]
    assert t.served == [[0xA1, 0xB2, 0xC3], [1]] and u.served == [[], []]
    assert h.bus.min_header_low >= 30
    h.clean()


def test_interrupt_payload_limit():
    t = target(0x21, bcr=6)
    h = Host(t, IBIMAX=4)
    h.b.run(200)
    t.ibi = [list(range(9))]
    assert h.until_free() == [IBI, 0x43, 0, 1, 2, 3, CUT, FREE]
    assert h.do(write(0x21, 1, 2)) == [ACK, ACK]
    h.clean()


@pytest.mark.parametrize("bcr,a,pay,cut", [(6, 0x21, [7, 8], 16), (2, 0x32, [], 16), (6, 0x21, [7, 8, 9], 2)])
def test_interrupt_wins_arbitration(bcr, a, pay, cut):
    """The target joins our START and wins over 0x7E. Our header is sent again."""
    t = target(a, bcr=bcr)
    h = Host(t, IBIMAX=cut)
    h.do(write(a, 0, 1))
    t.ibi = [pay]                       # the bus is busy again before "bus available"
    r = h.do(write(a, 9, 0x77))
    body = [*pay[:cut], CUT if len(pay) > cut else END] if bcr & 4 else []
    assert r == [IBI, a << 1 | 1, *body, ACK, ACK]
    assert t.mem[9] == 0x77 and t.served == [pay]
    h.clean()


def test_interrupt_beats_nothing_lower():
    """A header lower than the interrupt's address goes through; the interrupt waits."""
    t, u = target(0x08), target(0x41, pid=PID_B, bcr=6)
    h = Host(t, u)
    h.do(ccc(ENEC, 1))
    u.ibi = [[5]]
    h.feed.words += [hdr(0x08)] + wr(3, 4) + [STOP]
    assert h.until_free(2) == [ACK, FREE, IBI, 0x83, 5, END, FREE]
    assert t.mem[3] == 4
    h.clean()


def test_hot_join_and_role_request():
    t, u = target(0x21), I3cTarget(PID_B)
    h = Host(t, u)
    h.b.run(200)
    u.hot_join = True
    assert h.until_free() == [IBI, 0x04, FREE]
    assert h.do(daa(0x30))[-2:] == [ACK, NACK] and u.dyn == 0x30
    t.request_role = True
    assert h.until_free() == [IBI, 0x42, FREE]
    assert t.refused == 1 and not u.refused
    h.clean()


def test_slow_host():
    """The controller waits with SCL low; nothing is lost in either direction."""
    t = target(0x21)
    h = Host(t)
    for w in write(0x21, 0x40, *range(1, 9)):
        h.feed.words.append(w)
        h.b.run(1500)
    assert t.mem[0x40:0x48] == list(range(1, 9))
    h.words.clear()
    h.b.peers.pop()                     # nobody reads
    h.feed.words += read(0x21, 0, 256) + read(0x21, 0, 30)
    h.b.run(60_000)
    got = []
    while got.count(FREE) < 2:
        x = h.b.sys.pop(0)
        if x is not None:
            got.append(x)
        h.b.run(40)
    assert got == [ACK, ACK, ACK, *t.mem, END, FREE, ACK, ACK, ACK, *t.mem[:30], CUT, FREE]
    assert not t.errors and not h.b.sys.flags(0) & ~0x40


class Stuck(I3cTarget):
    """Holds SDA low for some clocks after its address, as a target that lost count does."""

    left, holding = 0, False

    def step(self, t, sda, scl):
        fell = self.pscl and not scl
        super().step(t, sda, scl)
        if self.left and self.phase == "rx":
            self.holding = True
        if self.holding:
            self.left -= fell
            self.holding = self.left > 0
            self.sda = 0 if self.holding else None


def test_sda_stuck():
    """Nine clocks free SDA. Forever low: one event, then silence until the host asks."""
    t = Stuck(PID_A, dyn=0x21)
    h = Host(t)
    w = [hdr(0x21), STOP]
    t.left = 6
    assert h.do(w) == [ACK] and not t.left
    assert h.do(w) == [ACK]
    t.left = 100
    h.feed.words += w
    h.b.run(6000)
    assert h.words == [ACK, STUCK]
    h.b.record("uio1")
    h.b.run(3000)
    assert not any(h.b.traces["uio1"])
    t.left = 1
    h.words.clear()
    assert h.do([STOP]) == []
    assert h.do(write(0x21, 1, 2)) == [ACK, ACK] and t.mem[1] == 2


def test_sda_free_for_one_clock():
    """A target stuck in the middle of a read shows a one for a clock: the STOP comes at once."""
    class Reader(I3cTarget):
        clocks = None

        def step(self, t, sda, scl):
            fell, stop = self.pscl and not scl, scl and self.pscl and sda and not self.psda
            super().step(t, sda, scl)
            if stop:
                self.clocks = None
            elif self.clocks is not None:
                self.clocks += fell
                self.sda = None if self.clocks % 7 == 4 else 0
            elif self.phase == "rx" and self.get_stuck:
                self.clocks, self.get_stuck = 0, False
    t = Reader(PID_A, dyn=0x21)
    t.get_stuck = True
    h = Host(t)
    assert h.do([hdr(0x21), STOP]) == [ACK] and t.clocks is None
    assert h.do(write(0x21, 1, 2)) == [ACK, ACK]
    h.clean()


def test_glitch_on_idle_bus():
    """SDA low with nobody behind it: read as address 0x7F, and the bus is free again."""
    class Noise:
        phase, n, sda, errors = "idle", 0, None, []

        def step(self, *_):
            pass
    noise = Noise()
    h = Host(target(0x21), noise)
    h.b.run(100)
    noise.sda = 0
    h.b.run(12)
    noise.sda = None
    assert h.until_free() == [IBI, *[0xFF] * 17, CUT, FREE]
    assert h.do(write(0x21, 1, 2)) == [ACK, ACK]


def test_long_transfers_do_not_trip_the_watchdog():
    h = Host(target(0x21), TIMEOUT=2560)
    assert h.do(write(0x21, 0, *range(60))) == [ACK, ACK]
    assert h.do(read(0x21, 0, 60)) == [ACK, ACK, ACK, *range(60), CUT]
    h.clean()


def test_host_dies():
    t = target(0x21)
    b = Board([program("i3c_ctrl.s", TIMEOUT=2560)])
    b.pulls = PULLS
    b.add(I3cBus(t))
    b.sys.start()
    b.add(HostFeeder(0, [BROADCAST, hdr(0x21)] + wr(1)))
    b.run(2000)
    assert not b.level["uio1"]
    b.run(5000)
    assert b.sys.flags(0) == 0x80 and b.level["uio0"] and b.level["uio1"] and not b.sys.uio()[1] & 3


def test_parity_checked_by_target():
    """The model's parity check works: a wrong bit would show in every other test."""
    t = target(0x21)
    t.what, t.phase, t.n, t.sh = "private", "rx", 8, 0x01
    t.t = 0
    t.rise(1)
    assert t.errors == ["parity"]

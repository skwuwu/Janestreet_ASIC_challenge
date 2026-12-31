"""CAN node with fault confinement (programs/can_safe.s) against reference nodes."""

import random

import pytest

from sw.tests.harness import (Board, CanBus, CanRefNode, HostDrain, HostFeeder, can_ext_fields,
                              can_fields, can_safe_events, can_safe_words, can_stuff, program)

BIT = 60


class Bus(CanBus):
    """Adds disturbances: `force` maps a cycle to a level for the whole bus, and
    `chip_only` to a level only the chip's receiver sees."""

    def __init__(self, nodes, delay=6):
        super().__init__(nodes, delay=delay)
        self.force, self.chip_only = [], []

    @staticmethod
    def at(marks, t):
        return next((lv for a, n, lv in marks if a <= t < a + n), None)

    def tick(self):
        t = self.board.t
        bus = self.board.level[self.tx]
        for n in self.nodes:
            bus &= n.tx
        f = self.at(self.force, t)
        bus = bus if f is None else f
        self.trace.append(bus)
        c = self.at(self.chip_only, t)
        self.pipe.append(bus if c is None else c)
        self.board.drive[self.rx] = self.pipe.pop(0)
        for n in self.nodes:
            n.step(bus)


class Rig:
    def __init__(self, nodes, frames=(), delay=6):
        self.b = Board([program("can_safe.s", BIT=BIT)])
        self.bus = self.b.add(Bus(nodes, delay))
        self.b.record("uo0")
        self.b.sys.start()
        self.pos = 0
        self.feed = self.b.add(HostFeeder(0, []))
        self.drain = self.b.add(HostDrain(0))
        for f in frames:
            self.send(*f)

    def send(self, ident, data=()):
        w = can_safe_words(self.pos, ident, data)
        self.pos = (self.pos + len(w)) % 255
        self.feed.words.extend(w)

    def ev(self, kind=None):
        e = can_safe_events(self.drain.words)
        return e if kind is None else [x for x in e if x[0] == kind]

    def bits(self, n):
        self.b.run(n * BIT)

    def until(self, cond, bits=3000):
        self.b.run(until=cond, limit=bits * BIT)

    def counters(self):
        r = self.b.sys.engines[0].r
        return 255 - r[1], 255 - r[5]

    def sof(self, n=1):
        """Runs to the n-th next SOF: a dominant bit after 10 recessive ones."""
        for _ in range(n):
            self.until(lambda: len(self.bus.trace) > 10 * BIT and self.bus.trace[-1] == 0
                       and all(self.bus.trace[-10 * BIT:-1]))
        return self.b.t


def test_both_directions():
    data = [0xDE, 0xAD, 0x00, 0x00, 0xFF, 0xFF, 0x0F, 0xF0]
    peer = CanRefNode(BIT, [(0x123, [1, 2, 0xA5], False), (0x000, [0] * 8, False), (0x7FF, [], False)])
    r = Rig([peer], [(0x456, data), (0x7F0, [0xFF])])
    r.until(lambda: len(r.ev("sent")) == 2 and len(peer.sent) == 3)
    r.bits(20)
    assert r.ev("rx") == [("rx", *f) for f in peer.sent]
    assert peer.received == [(0x456, data, False), (0x7F0, [0xFF], False)]
    assert not r.ev("err") and not peer.errors and not peer.overloads


def test_extended_frames_are_received_and_acknowledged():
    frames = [(0x1ABCDE5F, [0x11, 0x22], True), (0x00000000, [], True), (0x1FFFFFFF, [0xFF] * 8, True)]
    peer = CanRefNode(BIT, frames)
    r = Rig([peer])
    r.until(lambda: len(peer.sent) == 3)
    r.bits(20)
    assert r.ev() == [("rx", *f) for f in frames] and not peer.errors


def test_lost_arbitration_receives_then_retries_without_the_host():
    peer = CanRefNode(BIT, [(0x100, [0x22], False), (0x101, [0x23], False)])
    r = Rig([peer], [(0x0F0, [9]), (0x10F, [0x33, 0x44])])
    r.until(lambda: len(r.ev("sent")) == 2 and len(peer.sent) == 2)
    r.bits(20)
    assert sorted(peer.received) == [(0x0F0, [9], False), (0x10F, [0x33, 0x44], False)]
    assert r.ev("rx") == [("rx", *f) for f in peer.sent]
    assert not r.ev("err") and not peer.errors
    assert r.b.sys.flags(0) == 0


def test_crc_error_gives_an_error_frame_and_the_sender_repeats():
    shadow = CanRefNode(BIT, mute=True)
    peer = CanRefNode(BIT, [(0x222, [0x5A], False)], spoil=2)
    r = Rig([peer, shadow])
    r.until(lambda: peer.sent)
    r.bits(20)
    e = r.ev("err")
    assert [x[1] for x in e] == [6, 6] and r.ev("rx") == [("rx", 0x222, [0x5A], False)]
    assert shadow.errors[:2] == ["crc", "crc"] and peer.tec == 15


@pytest.mark.parametrize("k", [3, 14, 25, 40])
def test_dominant_disturbance_while_sending(k):
    peer = CanRefNode(BIT)
    frame = (0x7FF, [0xFF, 0xF0, 0xFF])
    bits = can_stuff(can_fields(*frame))
    k = next(i for i in range(k, len(bits)) if bits[i] and i > 14 or bits[i] == 0 and i <= 14 and i > 0)
    r = Rig([peer], [frame])
    t = r.sof()
    r.bus.force.append((t + k * BIT + 4, BIT - 8, 1 - bits[k]))
    r.until(lambda: r.ev("sent"))
    r.bits(20)
    e = r.ev("err")
    assert len(e) == 1 and e[0][1] == 1 and e[0][2] == 8 and r.counters()[0] == 7
    assert peer.received == [(0x7FF, [0xFF, 0xF0, 0xFF], False)] and peer.errors


def flag_lengths(rig, start):
    """Lengths in bits of the dominant runs on the chip's TX pad after `start`."""
    tr, out, n = rig.b.traces["uo0"][start:], [], 0
    for v in tr:
        if v == 0:
            n += 1
        elif n:
            out.append(round(n / BIT))
            n = 0
    return out


def test_receiver_sends_a_six_bit_flag_on_a_stuff_error():
    peer = CanRefNode(BIT, [(0x555, [0xAA], False)])
    shadow = CanRefNode(BIT, mute=True)
    r = Rig([peer, shadow])
    t = r.sof()
    r.bus.chip_only.append((t + 6 * BIT, 5 * BIT, 1))       # only the chip sees it
    r.until(lambda: peer.sent)
    r.bits(20)
    assert flag_lengths(r, t)[0] == 6
    assert r.ev("err")[0][1] == 2 and peer.sent and peer.errors
    assert r.ev("rx") == [("rx", 0x555, [0xAA], False)]


def test_lone_node_becomes_passive_but_not_bus_off():
    r = Rig([], [(0x123, [1])])
    r.until(lambda: r.counters()[0] == 128, bits=4000)
    r.bits(400)
    assert r.counters() == (128, 0) and not r.ev("off")
    assert [x[1] for x in r.ev("err")] == [5] * 16
    r.bus.nodes.append(CanRefNode(BIT))                     # a node appears: it goes through
    r.until(lambda: r.ev("sent"))
    r.bits(20)
    assert r.counters()[0] == 127 and r.bus.nodes[0].received == [(0x123, [1], False)]


def test_bus_off_and_recovery():
    peer = CanRefNode(BIT)
    r = Rig([peer], [(0x123, [1])])
    r.bus.chip_only.append((0, 1 << 60, 1))                 # receiver open: every SOF is a bit error
    r.until(lambda: r.ev("off"), bits=6000)
    t = r.b.t
    assert r.b.sys.flags(0) & 1
    r.bus.chip_only.clear()
    r.until(lambda: r.ev("on"), bits=3000)
    assert (r.b.t - t) / BIT >= 128 * 11 - 1
    assert all(r.b.traces["uo0"][t + 5:])                   # silent while off
    r.until(lambda: r.ev("sent"))
    r.bits(20)
    assert peer.received == [(0x123, [1], False)] and r.counters() == (0, 0)


def test_stuck_dominant_bus_is_released():
    r = Rig([CanRefNode(BIT)], [(0x123, [1])])
    t = r.sof()
    r.bus.force.append((t + 20 * BIT, 40 * BIT, 0))
    r.bits(60)
    assert all(r.b.traces["uo0"][t + 33 * BIT:t + 60 * BIT])        # only its one flag
    assert r.counters()[0] >= 8 + 3 * 8
    r.until(lambda: r.ev("sent"))


def test_overload_frame():
    peer = CanRefNode(BIT, [(0x321, [7], False)])
    r = Rig([peer])
    n = len(can_stuff(can_fields(0x321, [7])))
    t = r.sof()
    r.bus.force.append((t + (n + 3 + 7) * BIT + 4, BIT - 8, 0))     # first intermission bit
    r.bits(n + 12)
    a = len(r.b.traces["uo0"])
    r.bits(40)
    assert 6 in flag_lengths(r, a - 3 * BIT) and not r.ev("err")
    assert r.ev("rx") == [("rx", 0x321, [7], False)] and r.counters() == (0, 0)


@pytest.mark.parametrize("seed", range(6))
def test_random_disturbances(seed):
    """Everything queued arrives in order and nobody hangs. A disturbed last EOF bit
    makes the sender repeat a frame the receiver has already accepted; CAN allows
    that, so immediate duplicates are dropped here."""
    rnd = random.Random(seed)
    mk = lambda hi, n: [(rnd.randrange(hi) & 0x7FE | (hi == 0x7FF), [rnd.choice([0, 0xFF, rnd.randrange(256)])
                         for _ in range(rnd.randrange(5))]) for _ in range(n)]
    mine, his = mk(0x7FF, 6), [(i & 0x7FE, d, False) for i, d in mk(0x700, 6)]
    peer = CanRefNode(BIT, his)
    r = Rig([peer], mine, delay=rnd.randrange(2, 12))
    t = 15 * BIT
    for _ in range(12):
        t += rnd.randrange(40, 160) * BIT + rnd.randrange(BIT)
        r.bus.force.append((t, rnd.randrange(BIT // 2, 3 * BIT), rnd.randrange(2)))
    r.until(lambda: len(r.ev("sent")) == 6 and len(peer.sent) == 6, bits=9000)
    r.b.run(until=lambda: r.b.t > t + 40 * BIT, limit=9000 * BIT)
    r.bits(20)
    once = lambda fs: [f for i, f in enumerate(fs) if i == 0 or f != fs[i - 1]]
    assert once([x[1:] for x in r.ev("rx")]) == once(his)
    assert once(peer.received) == once([(i, d, False) for i, d in mine])
    assert not r.ev("off")


def test_bits_on_the_wire_are_exact():
    """A transmitter must not resynchronize on its own edges."""
    r = Rig([CanRefNode(BIT)], [(0x555, [0x55, 0x00, 0xFF])], delay=15)     # 250 ns loop delay
    t = r.sof()
    r.bits(len(can_stuff(can_fields(0x555, [0x55, 0x00, 0xFF]))))
    tr = r.b.traces["uo0"]
    e = [i for i in range(t - 5, len(tr)) if tr[i] != tr[i - 1]]
    # rows that drive a bit run 0 to 2 cycles after its boundary; nothing accumulates
    assert len(e) > 30 and all((x - e[0]) % BIT <= 2 for x in e)


@pytest.mark.parametrize("skew", [0.985, 1.015])
def test_receives_from_a_node_with_another_clock(skew):
    """Bit time off by 1.5 %; the longest gap between resynchronizations is 10 bits."""
    f = [(0x0F0, [0x00, 0xFF, 0x00, 0xFF, 0x55, 0x1F, 0xE0, 0x00], False)]
    wave = can_stuff(can_fields(*f[0][:2])) + [1] * 12
    r = Rig([])

    class Skewed:
        tx, t = 1, 0

        def step(self, bus):
            self.t += 1
            i = int(max(0, self.t - 15 * BIT) / (BIT * skew))
            self.tx = wave[i] if self.t >= 15 * BIT and i < len(wave) else 1

    r.bus.nodes.append(Skewed())
    r.bits(15 + len(wave) + 15)
    assert r.ev() == [("rx", *f[0])]

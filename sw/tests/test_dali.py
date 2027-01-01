"""DALI application controller (programs/dali_ctrl.s)."""

import pytest

import os

from sw.tests.harness import PROGRAMS, Board, DaliBus, HostDrain, HostFeeder, assemble_file, program

TE = 100                                # cycles per half bit; 25000 on a real bus
NONE, BAD, FAULT, SENT = 0xFFFF, 0xFFFE, 0xFFFD, 0xFFFC
REPLY, TWICE = 0x80, 0x40


def msg(v, n=16, flags=0):
    return [flags | n, v] if n == 16 else [flags | n, v >> 8, (v & 0xFF) << 8]


def bits(v, n):
    return [v >> i & 1 for i in reversed(range(n))]


def setup(gear=None, te=TE, **kw):
    b = Board([program("dali_ctrl.s", TE=te, TIMEOUT=kw.pop("TIMEOUT", 12_800))])
    bus = b.add(DaliBus(te, gear, **kw))
    b.sys.start()
    f, r = b.add(HostFeeder(0, [])), b.add(HostDrain(0)).words

    def do(words, n, limit=100_000):
        f.words += words
        b.run(until=lambda: len(r) >= n, limit=limit)
        b.run(4 * te)
        out = list(r)
        r.clear()
        return out
    return b, bus, do


def test_forward_frames():
    b, bus, do = setup()
    vals = [(0xFF05, 16), (0x0000, 16), (0xFFFF, 16), (0xC1A55A, 24), (0x010203, 24)]
    for v, n in vals:
        assert do(msg(v, n), 1) == [SENT]
    assert bus.frames == [bits(v, n) for v, n in vals]


def test_settling_time():
    """Queued frames keep 13.5 ms (32.4 half bits) from the last edge to the next start."""
    b, bus, do = setup()
    do(msg(0x1234) + msg(0x5678) + msg(0xABCDEF, 24), 3)
    assert len(bus.frames) == 3 and all(32.4 <= g / TE < 45 for g in bus.gaps)


@pytest.mark.parametrize("delay", [3, 41, 77])
def test_bit_timing(delay):
    """Every edge in its place, whenever the host asks."""
    b, bus, do = setup()
    b.run(60 * TE + delay)
    b.record("uo0")
    assert do(msg(0x5A3C), 1) == [SENT]
    t = b.traces["uo0"]
    e = [i for i in range(1, len(t)) if t[i] != t[i - 1]]
    assert len(e) > 20 and all((x - e[0]) % TE == 0 for x in e)


@pytest.mark.parametrize("v", [0xAAAA, 0x5555])
def test_collision_in_every_half_bit(v):
    """Somebody pulls the bus low for 0.7 of a half bit that we leave high."""
    high = [k for k, x in enumerate([0, 1] + [y for x in bits(v, 16) for y in (1 - x, x)]) if x]
    b, bus, do = setup()
    for k in high + [34]:               # 34: the first half bit after the frame
        b.run(60 * TE)
        b.sys.push(0, 16)
        b.sys.push(0, v)
        b.run(until=lambda: bus.level == 0, limit=1000)
        bus.waves.append((b.t + k * TE + 0.3 * TE, [0], 0.7 * TE))
        b.run(50 * TE)
        assert do([], 1) == [FAULT], k


def test_collision_between_the_two_frames():
    b, bus, do = setup()
    b.add(HostFeeder(0, msg(0xA100, flags=TWICE)))
    b.run(until=lambda: bus.frames, limit=20_000)
    bus.send(b.t + 4 * TE, bits(0x12, 8))       # over before the second frame is due
    assert do([], 1)[0] == FAULT and bus.frames == [bits(0xA100, 16)]
    b.run(20 * TE)
    assert bus.frames[1:] == [bits(0x12, 8)]      # left alone


def test_host_words_one_by_one():
    b, bus, do = setup()
    b.run(60 * TE)
    for w in msg(0x8311C7, 24):
        do([w], 0)
        b.run(2000)
    assert do([], 1) == [SENT] and bus.frames == [bits(0x8311C7, 24)]


@pytest.mark.parametrize("kind", ["sent", "none", "reply", "bad", "fault"])
@pytest.mark.parametrize("before", [3, 4])
def test_late_reader(tmp_path, kind, before):
    """With a 4-word RX FIFO that is (almost) full the engine waits and loses nothing."""
    with open(os.path.join(PROGRAMS, "dali_ctrl.s"), encoding="utf-8") as f:
        src = f.read()
    (tmp_path / "d.s").write_text(src.replace(".buffer tx rx", ".buffer tx"), encoding="utf-8")
    b = Board([assemble_file(str(tmp_path / "d.s"), {"TE": TE, "TIMEOUT": 12_800})])
    gear = {"reply": [(1500, 0x5A)], "bad": [(1000, 0xFF), (1060, 0x3C, TE * 1.04)]}.get(kind)
    bus = b.add(DaliBus(TE, lambda f: gear if f == bits(0x01A0, 16) else None))
    b.sys.start()
    b.add(HostFeeder(0, msg(0x1122) * before + msg(0x01A0, flags=0 if kind == "sent" else REPLY)))
    b.run(until=lambda: len(bus.frames) == before, limit=100_000)
    if kind == "fault":
        b.run(until=lambda: bus.level == 0, limit=10_000)
        bus.dead = True
        b.run(5 * TE)
        bus.dead = False
    b.run(200 * TE)
    flags = b.sys.flags(0)
    d = b.add(HostDrain(0)).words
    b.run(200 * TE)
    want = {"sent": [SENT], "none": [NONE], "reply": [0x5A, 0xFF88], "bad": [BAD], "fault": [FAULT]}[kind]
    if kind == "bad":                   # what came before the first bad bit may be a byte
        assert d[:before] == [SENT] * before and d[-1] == BAD
    else:
        assert d == [SENT] * before + want
    assert not flags & 0x20


def test_send_twice():
    b, bus, do = setup()
    assert do(msg(0xA100, flags=TWICE) + msg(0xA500), 2) == [SENT, SENT]
    assert bus.frames == [bits(0xA100, 16)] * 2 + [bits(0xA500, 16)]
    assert all(32.4 <= g / TE < 45 for g in bus.gaps)


@pytest.mark.parametrize("delay,te", [(14, 1.0), (25, 1.0), (20, 0.9), (20, 1.1)])
def test_reply(delay, te):
    """Backward frames over the whole reply window, device clock off by 10 %."""
    vals = [0x00, 0xFF, 0x5A, 0x81]
    it = iter(vals)
    b, bus, do = setup(lambda f: [(int(delay * TE - 3.5 * TE), next(it), te * TE)] if f and len(f) == 16 else None)
    for v in vals:
        assert do(msg(0x01A0, flags=REPLY), 2) == [v, 0xFF88]


def test_no_reply():
    b, bus, do = setup()
    b.add(HostFeeder(0, msg(0x01A0, flags=REPLY)))
    b.run(until=lambda: bus.frames, limit=20_000)
    b.run(28 * TE)                      # a reply may start until 12.4 ms after the frame
    assert do([], 0) == []
    b.run(12 * TE)
    assert do([], 0) == [NONE]
    assert do(msg(0x01A0), 1) == [SENT]


def test_wrong_half_bits():
    """Each half bit of a frame inverted: what is no Manchester code is reported as bad."""
    b, bus, do = setup()
    good = [0, 1] + [y for x in bits(0x36C9, 16) for y in (1 - x, x)]
    n = 0
    for k in range(34):
        b.run(60 * TE)
        do([], 0)
        bus.frames.clear()
        bus.waves.append((b.t + 10, [x ^ (i == k) for i, x in enumerate(good)], TE))
        b.run(60 * TE)
        r = do([], 0)
        if None in bus.frames or len(bus.frames) > 1:
            assert BAD in r and 0xFF90 not in r, k
            n += 1
    assert n > 25


def test_start_bit_alone_and_short_break():
    b, bus, do = setup()
    b.run(300 * TE)
    bus.send(b.t + 10, [])
    b.run(20 * TE)
    assert do([], 0) == [BAD]
    b.run(300 * TE)                     # longer than the 50 ms limit for a low bus
    bus.waves.append((b.t + 10, [0], 10 * TE))
    b.run(60 * TE)
    assert do([], 0) == [BAD]


def test_two_replies_collide():
    """Two devices answer differently at once: 'bad frame', which means yes."""
    b, bus, do = setup(lambda f: [(800, 0xFF, TE), (860, 0x3C, TE * 1.04)] if f and len(f) == 16 else None)
    assert do(msg(0xFF90, flags=REPLY), 1) == [BAD]
    bus.gear = None
    assert do(msg(0xFF90, flags=REPLY), 1) == [NONE]


def test_event_from_another_device():
    """A 24-bit frame nobody asked for, while idle and right before we want to send."""
    b, bus, do = setup()
    b.run(40 * TE)
    bus.send(b.t + 10, bits(0x8311C7, 24))
    assert do([], 4) == [0x83, 0x11, 0xC7, 0xFF98]
    bus.send(b.t + 5 * TE, bits(0xFE80, 16))
    assert do(msg(0x1122), 4) == [0xFE, 0x80, 0xFF90, SENT]
    assert bus.frames[-2:] == [bits(0xFE80, 16), bits(0x1122, 16)]
    bus.send(b.t + 8 * TE, bits(0xFE81, 16))   # while we wait after our own frame
    assert do([], 3) == [0xFE, 0x81, 0xFF90]


def test_collision_while_sending():
    b, bus, do = setup()
    b.run(40 * TE)
    bus.send(b.t + 7 * TE, bits(0, 16))
    r = do(msg(0xFFFF), 1)
    assert r[0] == FAULT
    b.run(100 * TE)
    assert do(msg(0x1357), 1) == [SENT] and bus.frames[-1] == bits(0x1357, 16)


def test_bus_without_power():
    b, bus, do = setup(dead=True)
    assert do(msg(0x1357), 1) == [FAULT]
    b.run(30_000)
    bus.dead = False
    bus.send(b.t + 2 * TE, bits(0, 8))  # no second fault for a frame right after it
    assert do([], 1) == [SENT] and bus.frames[-1] == bits(0x1357, 16)


def test_odd_length_and_late_edges():
    b, bus, do = setup()
    b.run(40 * TE)
    bus.send(b.t + 10, bits(0x155, 9))
    assert do([], 2) == [0xAA, BAD]
    b.run(40 * TE)
    bus.send(b.t + 10, bits(0x55, 8), TE * 2)       # half the bit rate
    b.run(60 * TE)
    assert do([], 1) == [BAD]


def test_real_bit_rate():
    """One frame at the real 1200 bit/s."""
    b, bus, do = setup(te=25_000, TIMEOUT=3_000_000)
    assert do(msg(0xFE64), 1, limit=3_000_000) == [SENT]
    b.run(25_000)
    assert bus.frames == [bits(0xFE64, 16)]

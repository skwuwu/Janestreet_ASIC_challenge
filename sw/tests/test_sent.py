"""SENT receiver (programs/sent_rx.s)."""

import random

import pytest

from sw.tests.harness import Board, HostDrain, SentSensor, program, sent_crc

GOOD, CRC, PULSE, LOST = 0xFFFF, 0xFFFE, 0xFFFD, 0xFFFC


def setup(sensor, tick, drain=True, **kw):
    b = Board([program("sent_rx.s", TICK=tick, **kw)])
    b.add(sensor.wave())
    b.sys.start()
    d = b.add(HostDrain(0)).words
    return b, d


def frames(words, data=6):
    """(nibbles, result, tick) for each result word."""
    out, cur = [], []
    it = iter(words)
    for w in it:
        if w == LOST:
            out.append((cur, w, None))
            cur = []
        elif w >= PULSE:
            out.append((cur, w, next(it)))
            cur = []
        else:
            cur.append(w)
    return out


def test_crc_reference():
    """The table CRC of the harness against the polynomial: x^4+x^3+x^2+1, seed 5."""
    def poly(ns):
        c = 5
        for n in [*ns, 0]:
            for i in (3, 2, 1, 0):
                c = (c << 1 | n >> i & 1) ^ (0x1D if c & 8 else 0)
        return c
    rng = random.Random(1)
    for _ in range(50):
        ns = [rng.randrange(16) for _ in range(6)]
        assert sent_crc(ns) == poly(ns)


@pytest.mark.parametrize("nominal,actual,jitter,pause", [
    (180, 180, 0, 0), (180, 180 * 0.8, 10, 0), (180, 180 * 1.25, 12, 77), (180, 183.37, 15, 30), (60, 61.3, 0, 12)])
def test_frames(nominal, actual, jitter, pause):
    """Clock off by -20 % to +25 %, jitter, pause pulses. Every nibble value."""
    rng = random.Random(7)
    s = SentSensor(actual, jitter, rng)
    want = []
    for i in range(7):
        st, d = rng.randrange(16), [(i + 3 * k) % 16 for k in range(6)]
        want.append([st, *d, sent_crc(d)])
        s.frame(st, d, pause=pause)
    s.pulse(56)
    b, d = setup(s, nominal, PAUSE=int(pause > 0))
    b.run(int(s.falls[-1]) + 500)
    f = frames(d)
    assert [x[0] for x in f] == want and all(x[1] == GOOD for x in f)
    assert all(abs(x[2] - actual) <= 1.5 + jitter * 2 / 56 for x in f)


@pytest.mark.parametrize("data", [1, 3, 4])
def test_frame_lengths(data):
    s = SentSensor(60)
    ns = [list(range(k, k + data)) for k in (1, 5, 9)]
    for n in ns:
        s.frame(2, n)
    s.pulse(56)
    b, d = setup(s, 60, DATA=data)
    b.run(int(s.falls[-1]) + 200)
    assert frames(d) == [([2, *n, sent_crc(n)], GOOD, 60) for n in ns]


@pytest.mark.parametrize("pause", [12, 41, 45, 56, 70, 83, 90, 140, 300])
@pytest.mark.parametrize("first", [0, 3, 8])
def test_pause_like_a_calibration_pulse(pause, first):
    """The receiver starts in the middle of a frame. Pauses of 42 to 84 ticks look like a
    calibration pulse; the third whole frame at the latest is received, and all after it."""
    s = SentSensor(60)
    for k in range(first):
        s.pulse(15 + k)
    s.pulse(pause)
    d0 = [1, 2, 3, 4, 5, 6]
    for i in range(6):
        s.frame(i, d0, pause=pause)
    s.pulse(56)
    b, d = setup(s, 60, PAUSE=1)
    b.run(int(s.falls[-1]) + 200)
    good = [x[0] for x in frames(d) if x[1] == GOOD]
    assert good == [[i, *d0, sent_crc(d0)] for i in range(6 - len(good), 6)] and len(good) >= 4
    if not 42 <= pause <= 84:           # cannot be mistaken: no frame is lost
        assert len(good) == len(frames(d)) == 6


def test_bad_nibble_with_pauses():
    """An error in the middle of a frame costs that frame only."""
    d0 = [1, 2, 3, 4, 5, 6]
    s = SentSensor(60)
    s.frame(1, d0, pause=100)
    s.frame(2, [1, 20, 3, 4, 5, 6], crc=0, pause=100)
    s.frame(3, d0, pause=100)
    s.pulse(56)
    b, d = setup(s, 60, PAUSE=1)
    b.run(int(s.falls[-1]) + 200)
    assert [x[1] for x in frames(d)] == [GOOD, PULSE, GOOD]


def test_errors():
    """Wrong CRC, a lost nibble, a pulse of 11 and one of 28 ticks: the next good frame is
    received again, at the latest after one more."""
    d0 = [1, 2, 3, 4, 5, 6]
    s = SentSensor(60)
    s.frame(0, d0, crc=sent_crc(d0) ^ 1)
    s.frame(1, d0)
    for bad in (-1, 16, 300):
        s.frame(3, [1, 2, bad, 4, 5, 6], crc=0)
        s.frame(4, d0)
        s.frame(5, d0)
    s.frame(6, d0, skip=3)
    s.frame(7, d0)
    s.frame(8, d0)
    s.pulse(56)
    b, d = setup(s, 60)
    b.run(int(s.falls[-1]) + 200)
    f = frames(d)
    ok = [x[0][0] for x in f if x[1] == GOOD]
    assert all(x[0] == [x[0][0], *d0, sent_crc(d0)] for x in f if x[1] == GOOD)
    assert f[0][1] == CRC and [x[1] for x in f].count(PULSE) == 4 and [x[1] for x in f].count(CRC) == 1
    assert ok == [1, 4, 5, 4, 5, 4, 5, 8]


def test_every_single_nibble_error():
    """One wrong nibble never passes the CRC."""
    d0 = [7, 0, 15, 3, 9, 4]
    s = SentSensor(60)
    for i in range(6):
        for e in (1, 2, 4, 8, 15):
            s.frame(0, [*d0[:i], d0[i] ^ e, *d0[i + 1:]], crc=sent_crc(d0))
    s.pulse(56)
    b, d = setup(s, 60)
    b.run(int(s.falls[-1]) + 200)
    assert [x[1] for x in frames(d)] == [CRC] * 30


def test_no_signal():
    """Silence is reported once, then the frames after it are received."""
    s = SentSensor(60)
    s.falls = [60_000.0]
    for i in range(4):                  # longer than the timeout together
        s.frame(i, [1] * 6)
    s.pulse(20)                         # and it stops in the middle of a pulse
    b, d = setup(s, 60, TIMEOUT=25_600)
    b.run(59_000)
    assert d == [LOST]
    b.run(90_000)
    assert [x[1] for x in frames(d)] == [LOST] + [GOOD] * 4 + [LOST]


def test_slowest_tick():
    """90 us ticks: a calibration pulse of 302400 cycles."""
    s = SentSensor(5400)
    s.frame(9, [0xF, 0])
    s.pulse(56)
    b, d = setup(s, 5400, DATA=2)
    b.run(int(s.falls[-2]) + 2000)
    assert frames(d) == [([9, 15, 0, sent_crc([15, 0])], GOOD, 5400)]

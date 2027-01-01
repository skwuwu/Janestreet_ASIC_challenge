"""I2S controller and target (programs/i2s_ctrl.s, i2s_tgt.s)."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, I2sCodec, program

UNDER, OVER = 0x10, 0x20


def words(samples, slotw):
    return [x for s in samples for x in ([s] if slotw == 1 else [s >> 16, s & 0xFFFF])]


def value(bits):
    return int("".join(map(str, bits)), 2)


def samples(n, slotw, k=0x9E3779B1):
    return [(i + 1) * k >> (32 - 16 * slotw) & (1 << 16 * slotw) - 1 if slotw == 1 else (i + 1) * k & 0xFFFFFFFF
            for i in range(n)]


def setup(name, codec, slotw, **kw):
    b = Board([program(name, SLOTW=slotw, **kw)])
    b.add(codec)
    b.sys.start()
    return b


@pytest.mark.parametrize("slotw", [1, 2])
@pytest.mark.parametrize("low,high,tv", [(20, 19, 2), (9, 9, 0), (10, 9, 4)])
def test_controller(slotw, low, high, tv):
    tx, rx = samples(24, slotw), samples(40, slotw, 0x7F4A7C15)
    c = I2sCodec(rx, 16 * slotw, tv=tv)
    b = setup("i2s_ctrl.s", c, slotw, LOW=low, HIGH=high)
    b.add(HostFeeder(0, words(tx, slotw)))
    d = b.add(HostDrain(0)).words
    b.run(until=lambda: len(c.got) >= 24, limit=200_000)
    assert [(ch, value(x)) for ch, x in c.got] == [(i & 1, s) for i, s in enumerate(tx)]
    assert all(len(x) == 16 * slotw for _, x in c.got)
    n = 20 * slotw
    assert d[:n] == words(rx, slotw)[:n]
    assert (c.low, c.high, c.first_ws) == ({low}, {high}, 1) and not b.sys.flags(0) & OVER


@pytest.mark.parametrize("slotw,slot,half,tv,skew", [(1, 16, 19.53, 2, 0), (2, 32, 9.766, 1, 2), (1, 32, 9.766, 0, 0),
                                                     (2, 32, 30, 8, 9), (1, 24, 13, 3, 5)])
def test_target(slotw, slot, half, tv, skew):
    """Codec rates that are no whole number of cycles; slots longer than the sample."""
    pad = slot - 16 * slotw
    tx, rx = samples(24, slotw), samples(60, slotw, 0x7F4A7C15)
    c = I2sCodec([x << pad | pad & 5 for x in rx], slot, half, tv, skew)
    b = setup("i2s_tgt.s", c, slotw)
    b.add(HostFeeder(0, words(tx, slotw)))
    d = b.add(HostDrain(0)).words
    b.run(until=lambda: len(d) >= 24 * slotw, limit=200_000)
    got = [(ch, value(x)) for ch, x in c.got if value(x)][:20]
    assert got == [(i & 1, s << pad) for i, s in enumerate(tx)][:20]
    skip = words(rx, slotw).index(d[0])
    assert skip % (2 * slotw) == 0 and d[:20 * slotw] == words(rx, slotw)[skip:skip + 20 * slotw]
    assert not c.errors


@pytest.mark.parametrize("delay", range(0, 1300, 90))
def test_target_start(delay):
    """The first host word comes anywhere in a frame: the first word sent and the first
    received are a whole left sample."""
    tx, rx = samples(8, 1), samples(40, 1, 0x7F4A7C15)
    c = I2sCodec(rx, 16, 15)
    b = setup("i2s_tgt.s", c, 1)
    d = b.add(HostDrain(0)).words
    b.run(600 + delay)
    b.add(HostFeeder(0, tx))
    b.run(until=lambda: len(d) >= 8, limit=20_000)
    got = [(ch, value(x)) for ch, x in c.got if value(x)][:7]
    assert got == [(i & 1, s) for i, s in enumerate(tx)][:7]
    k = rx.index(d[0])
    assert k % 2 == 0 and d[:8] == rx[k:k + 8]


@pytest.mark.parametrize("name,kw,codec", [("i2s_ctrl.s", {"LOW": 10, "HIGH": 10}, {}),
                                           ("i2s_tgt.s", {}, {"half": 10})])
@pytest.mark.parametrize("slotw", [1, 2])
def test_missing_words_keep_the_channels(name, kw, codec, slotw):
    """The host runs dry in the middle of a frame, then stops reading: silence and dropped
    frames, but every word stays in its channel."""
    tx = samples(40, slotw)
    w = words(tx, slotw)
    rx = [int("".join(f"{(i * slotw + j + 1) * 31 & 0xFFFF:04x}" for j in range(slotw)), 16) for i in range(1200)]
    c = I2sCodec(rx, 16 * slotw, **codec)
    b = setup(name, c, slotw, **kw)
    cut = 4 * slotw * 2 + 1
    f = b.add(HostFeeder(0, w[:cut]))
    d = b.add(HostDrain(0))
    b.run(20 * 2 * 16 * slotw * 12 + 333)
    assert b.sys.flags(0) & UNDER
    f.words += w[cut:]
    b.run(20 * 2 * 16 * slotw * 30)
    chans = [[value(x) for ch, x in c.got if ch == k] for k in (0, 1)]
    if slotw == 1:
        for k in (0, 1):
            seen = [x for x in chans[k] if x]
            assert seen == tx[k::2][:len(seen)] and len(seen) >= 15
    else:                               # a split sample: its halves stay in their places
        for k in (0, 1):
            hi, lo = [x >> 16 for x in chans[k] if x >> 16], [x & 0xFFFF for x in chans[k] if x & 0xFFFF]
            assert hi == [x >> 16 for x in tx[k::2]][:len(hi)] and lo == [x & 0xFFFF for x in tx[k::2]][:len(lo)]
            assert len(hi) >= 12
    assert not b.sys.flags(0) & OVER
    b.peers.remove(d)
    b.run(20 * 2 * 16 * slotw * 330 // slotw)
    assert b.sys.flags(0) & OVER
    d.words.clear()
    b.add(d)
    b.run(20 * 2 * 16 * slotw * 20)
    pos = {x: i for i, x in enumerate(words(rx, slotw))}
    idx = [pos[x] for x in d.words]
    step = {j - i for i, j in zip(idx, idx[1:])}
    assert len(step) == 2 and all(s % (2 * slotw) == 1 % (2 * slotw) for s in step)

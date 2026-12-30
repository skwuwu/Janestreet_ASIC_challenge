"""PS/2 receiver (programs/ps2_rx.s) against a behavioral keyboard."""

import pytest

from sw.tests.harness import US, Board, HostDrain, Ps2DevicePeer, program, ps2_word


def run(frames, half=40 * US, rise=60, defines=None, **kw):
    b = Board([program("ps2_rx.s", **(defines or {}))], open_drain=("uio0", "uio1"), rise=rise)
    peer = b.add(Ps2DevicePeer(frames, half=half, **kw))
    b.sys.start()
    drain = b.add(HostDrain(0))
    b.run(until=lambda: peer.done, limit=3_000_000)
    b.run(300 * US)
    return b, drain.words


@pytest.mark.parametrize("half", [30 * US, 50 * US])    # 16.7 and 10 kHz
def test_bytes(half):
    data = [0x1C, 0xF0, 0x00, 0xFF]
    _, words = run(data, half=half)
    assert words == [ps2_word(d) for d in data]


@pytest.mark.parametrize("gap", range(1195, 1206))
def test_timeout_does_not_run_between_frames(gap):
    # A start bit on the very cycle the timeout would expire must not be lost.
    _, words = run([0x5A, 0xA5], half=300, rise=0, defines={"TIMEOUT": 1200}, gap=gap)
    assert words == [ps2_word(0x5A), ps2_word(0xA5)]


def test_partial_frame_is_dropped():
    _, words = run([(0x1C, 6), 0x32], gap=400 * US)     # clock stops after 6 bits
    assert words == [ps2_word(0x32)]


def test_clock_glitches_are_filtered():
    data = [0x76, 0xE0]
    _, words = run(data, rise=0, glitch=6)
    assert words == [ps2_word(d) for d in data]


def test_parity_error_reaches_the_host():
    _, words = run([("bad", 0x1C)])
    assert words == [ps2_word(0x1C) ^ 1 << 9]

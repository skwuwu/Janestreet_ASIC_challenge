"""WS2812B transmitter (programs/ws2812_tx.s) against the datasheet timing windows."""

from sw.tests.harness import US, Board, HostFeeder, program, ws2812_decode


def send(frames, gap=300 * US, tail=300 * US):
    b = Board([program("ws2812_tx.s")])
    b.record("uo0")
    b.sys.start()
    for f in frames:
        feeder = b.add(HostFeeder(0, f))
        b.run(len(f) * 8 * 80 + (gap if f is not frames[-1] else tail))
        assert not b.sys.engines[0].txf
        b.peers.remove(feeder)
    return ws2812_decode(b.traces["uo0"])


def test_one_frame():
    grb = [0xA5, 0x00, 0xFF, 0x3C, 0x81, 0x7E]
    assert send([grb]) == [grb]


def test_latch_between_frames():
    a, b = [0x10, 0x20, 0x30], [0xFF, 0x00, 0x01]
    assert send([a, b]) == [a, b]


def test_underrun_shorter_than_latch_continues_the_frame():
    a, b = [0x55, 0xAA, 0x0F], [0x01, 0x80, 0xF0]
    assert send([a, b], gap=100 * US) == [a + b]

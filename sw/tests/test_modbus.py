"""Modbus RTU link layer (programs/modbus_rtu.s): 8E1, CRC16, silent intervals."""

import pytest

from sw.tests.harness import (Board, GenPeer, HostDrain, even_parity, modbus_crc, modbus_wave,
                              program, uart_8e1)

BIT = 200
LAST = 1 << 8


class Line(GenPeer):
    def __init__(self, waves, bit, gap_bits=60, lead=60):
        super().__init__()
        self.waves, self.bit, self.gap, self.lead = waves, bit, gap_bits, lead

    def proc(self):
        self.set("ui0", 1)
        yield self.lead * int(self.bit)
        for w in self.waves:
            t = done = 0
            for lv, n in w:
                self.set("ui0", lv)
                t += n * self.bit
                yield round(t) - done
                done = round(t)
            self.set("ui0", 1)
            yield int(self.gap * self.bit)


def word(d, stop=1, flip=0):
    return stop << 9 | (even_parity(d) ^ flip) << 8 | d


def receive(waves, bit=BIT, **kw):
    b = Board([program("modbus_rtu.s", BIT=BIT)])
    line = b.add(Line(waves, bit, **kw))
    b.sys.start()
    drain = b.add(HostDrain(0))
    b.run(until=lambda: line.done, limit=3_000_000)
    return drain.words


REQ = [0x11, 0x03, 0x00, 0x6B, 0x00, 0x03]


@pytest.mark.parametrize("skew", [0.975, 1.0, 1.025])
def test_good_frames(skew):
    assert modbus_crc(REQ) == [0x76, 0x87]          # the example of the Modbus guide
    f = [word(d) for d in REQ + modbus_crc(REQ)] + [0xFFFF]
    assert receive([modbus_wave(REQ)] * 2, BIT * skew) == f * 2


def test_errors_are_reported():
    bad = list(REQ)
    bad[2] ^= 1
    crc = modbus_wave(bad + modbus_crc(REQ), crc=False)
    assert receive([crc])[-1] == 0xFFFE
    par = receive([modbus_wave(REQ, bad_parity=1), modbus_wave(REQ)])
    assert par[1] == word(REQ[1], flip=1) and par[8] == 0xFFFE and par[-1] == 0xFFFF
    stop = modbus_wave(REQ)
    stop[10] = (0, 1)
    assert receive([stop + [(1, 40)]])[-1] == 0xFFFE


def test_short_gap_does_not_end_a_frame():
    w = modbus_wave(REQ)
    cut = 11 * 3
    f = [word(d) for d in REQ + modbus_crc(REQ)] + [0xFFFF]
    assert receive([w[:cut] + [(1, 16)] + w[cut:]]) == f        # 1.5 characters


def test_transmit():
    b = Board([program("modbus_rtu.s", BIT=BIT)])
    b.level["ui0"] = 1
    b.drive["ui0"] = 1
    b.record("uo0", "uo1")
    b.sys.start()
    for w in REQ[:-1] + [REQ[-1] | LAST] + [0x01, 0xFE | LAST]:
        b.sys.push(0, w)
        b.run(4)
    b.run(BIT * 11 * 25)
    got = uart_8e1(b.traces["uo0"], BIT)
    f1, f2 = REQ + modbus_crc(REQ), [0x01, 0xFE] + modbus_crc([0x01, 0xFE])
    assert [g[0] for g in got] == f1 + f2 and all(g[1] and g[2] for g in got)
    starts = [g[3] for g in got]
    assert all(abs(y - x - 11 * BIT) <= 8 for x, y in zip(starts[:8], starts[1:8]))
    assert starts[8] - (starts[7] + 11 * BIT) >= 3.5 * 11 * BIT
    de = b.traces["uo1"]
    assert all(de[s - 5] and de[s + 11 * BIT - 5] for s in starts)
    assert not de[starts[7] + 12 * BIT] and not de[-1]


def test_waits_for_a_silent_bus():
    b = Board([program("modbus_rtu.s", BIT=BIT)])
    line = b.add(Line([modbus_wave(REQ)], BIT, lead=45))
    b.record("uo1")
    b.sys.start()
    drain = b.add(HostDrain(0))
    b.run(60 * BIT)
    b.sys.push(0, 0x55 | LAST)
    b.run(until=lambda: line.done)
    b.run(60 * BIT)
    assert drain.words[-1] == 0xFFFF
    on = b.traces["uo1"].index(1)
    assert on >= (45 + 88 + 38) * BIT

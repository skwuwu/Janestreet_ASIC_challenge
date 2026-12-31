"""Low-speed USB device firmware (programs/usb_dev.s) against a host controller model."""

import random
import re

import pytest

from sw.asm.asm import assemble
from sw.tests.harness import (PROGRAMS, USB_ACK, USB_CONFIG_DESC, USB_DATA0, USB_DATA1, USB_DEVICE_DESC, USB_IN, USB_NAK,
                              USB_OUT, USB_REPORT_DESC, USB_SETUP, USB_STALL, Board, UsbHostPeer, UsbMcu,
                              UsbModelPort, program, usb_data, usb_pid, usb_token)

BIT = 40


def get_desc(kind, n, rtype=0x80):
    return [rtype, 6, 0, kind, 0, 0, n & 0xFF, n >> 8]


def set_address(a):
    return [0, 5, a, 0, 0, 0, 0, 0]


SET_CONFIG = [0, 9, 1, 0, 0, 0, 0, 0]


class Dev:
    def __init__(self, script, bit=BIT, reports=(), delay=0, mcu=True, record=False):
        self.out = {}
        self.b = b = Board([program("usb_dev.s")])
        b.pulls = {"uio0": 0, "uio1": 1}
        if record:
            b.record("uio0", "uio1")
        b.sys.start()
        for _ in range(16):
            assert b.sys.push(0, 0)
            b.run(2)
        self.host = UsbHostPeer(bit, lambda h: script(h, self.out))
        self.mcu = UsbMcu(UsbModelPort(b), reports, delay)
        if mcu:
            b.add(self.mcu)
        b.add(self.host)

    def run(self, limit=3_000_000):
        self.b.run(until=lambda: self.host.done, limit=limit)
        self.b.run(200)
        h, e = self.host, self.b.sys.engines[0]
        assert h.errors == [] and e.enabled and not e.oe[0] and not e.oe[1]
        assert not h.answers or 2 <= min(h.answers) and max(h.answers) <= 6.5, h.answers
        assert not self.b.sys.engines[0].hw_flags["tx_underflow"]
        return self.out


def enumerate_(h, o, addr=0x35):
    yield from h.reset()
    o["dev8"] = yield from h.control(get_desc(1, 8))
    o["addr"] = yield from h.control(set_address(addr))
    yield from h.wait(3000)                             # 2 ms recovery time
    h.addr = addr
    o["dev"] = yield from h.control(get_desc(1, 64))
    o["cfg"] = yield from h.control(get_desc(2, 255))
    o["conf"] = yield from h.control(SET_CONFIG)
    o["rep"] = yield from h.control(get_desc(0x22, len(USB_REPORT_DESC), 0x81))


def check_enumerated(o):
    assert o["dev8"] == USB_DEVICE_DESC[:8] and o["addr"] == [] and o["dev"] == USB_DEVICE_DESC
    assert o["cfg"] == USB_CONFIG_DESC and o["conf"] == [] and o["rep"] == USB_REPORT_DESC


REPORTS = [[0, 1, 2], [1, 0xFF, 0xFF], [7, 0x7F, 0x81], [0, 0, 0]]


def poll(h, n, tries=60):
    got = []
    while len(got) < n and tries:
        _, d = yield from h.in_(1)
        if d is not None:
            got.append(d)
        tries -= 1
        yield from h.wait(30)
    return got


@pytest.mark.parametrize("bit", [BIT, BIT * 1.015, BIT * 0.985])
@pytest.mark.parametrize("delay", [0, 6000])
def test_enumeration_and_reports(bit, delay):
    def script(h, o):
        yield from enumerate_(h, o)
        o["reports"] = yield from poll(h, 4)
        o["idle"] = yield from h.in_(1)
    d = Dev(script, bit, REPORTS, delay)
    o = d.run()
    check_enumerated(o)
    assert o["reports"] == REPORTS and o["idle"] == (USB_NAK, None) and not d.host.log


def test_control_write_and_stall():
    data = [0xFF] * 8 + [1, 2, 3]

    def script(h, o):
        yield from h.reset()
        o["w"] = yield from h.control([0x21, 9, 0, 2, 0, 0, 11, 0], data)
        o["bad"] = yield from h.control(get_desc(0x55, 9))
        o["stall_out"] = yield from h.out([], 1)        # refused: OUT gets a STALL as well
        o["badw"] = yield from h.control([0x40, 0x77, 0, 0, 0, 0, 4, 0], [1, 2, 3, 4])
        o["dev"] = yield from h.control(get_desc(1, 18))        # a new SETUP clears it
    d = Dev(script)
    o = d.run()
    assert o == {"w": [], "bad": "stall", "stall_out": USB_STALL, "badw": "stall", "dev": USB_DEVICE_DESC}
    assert d.mcu.outs[:2] == [(0, 1, data[:8]), (0, 0, data[8:])]


def test_lost_acknowledge_in():
    """The host's ACK does not arrive: the same packet again, and the host drops it."""
    def script(h, o):
        yield from enumerate_(h, o)
        h.corrupt = {h.n_tx + 1: 2}                     # the ACK after the next token
        o["reports"] = yield from poll(h, 4)
    d = Dev(script, reports=REPORTS)
    o = d.run()
    assert o["reports"] == REPORTS and d.host.log == [("repeat", 1)]


def test_lost_acknowledge_endpoint_0():
    def script(h, o):
        yield from h.reset()
        h.corrupt = {h.n_tx + n: 2 for n in range(3, 60)}       # everything after the SETUP
        o["s"] = yield from h.out(get_desc(1, 18), 0, setup=True)
        h.corrupt = {}
        h.toggle_in[0] = 1
        yield from h.wait(20)
        h.corrupt = {h.n_tx + 1: 2}
        o["a"] = yield from h.in_()
        o["b"] = yield from h.in_()
        o["c"] = yield from h.in_()
    d = Dev(script)
    o = d.run()
    assert o["a"][1] == USB_DEVICE_DESC[:8] and o["b"] == (USB_DATA1, None)
    assert o["c"] == (USB_DATA0, USB_DEVICE_DESC[8:16]) and d.host.log == [("repeat", 0)]


def test_lost_acknowledge_out():
    """The device's ACK does not arrive: the packet comes twice, the MCU drops one."""
    def script(h, o):
        yield from h.reset()
        h.deaf = {h.n_txn, h.n_txn + 2}                 # the SETUP's ACK and the first OUT's
        o["w"] = yield from h.control([0x21, 9, 0, 2, 0, 0, 10, 0], list(range(10)))
    d = Dev(script)
    assert d.run() == {"w": []}
    assert d.mcu.outs == [(0, 1, list(range(8))), (0, 0, [8, 9])]
    assert len(d.mcu.setups) == 2 and d.mcu.words.count(0x151) == 2


@pytest.mark.parametrize("seed", range(6))
def test_every_corrupted_packet_is_ignored(seed):
    """One wrong bit anywhere after the SYNC: no answer, nothing for the MCU."""
    rnd = random.Random(seed)
    req = get_desc(1, 18)

    def script(h, o):
        yield from h.reset()
        for b in rnd.sample(range(24), 5):              # SETUP token
            h.corrupt = {h.n_tx: b}
            o["t", b] = yield from h.out(req, 0, setup=True)
        for b in rnd.sample(range(88), 7):              # data packet
            h.corrupt = {h.n_tx + 1: b}
            o["d", b] = yield from h.out(req, 0, setup=True)
        for b in rnd.sample(range(24), 5):
            h.corrupt = {h.n_tx: b}
            o["i", b] = (yield from h.in_())[0]
        h.corrupt = {}
        o["ok"] = yield from h.control(req)
    d = Dev(script)
    o = d.run()
    assert o.pop("ok") == USB_DEVICE_DESC
    assert set(o.values()) == {None}
    assert d.mcu.setups == [req] and d.mcu.outs == [(0, 1, [])]


def test_other_addresses_and_endpoints():
    req = get_desc(1, 18)

    def script(h, o):
        yield from enumerate_(h, o, 0x35)
        o["r"] = []
        for a in [0] + [0x35 ^ 1 << i for i in range(7)]:
            h.addr = a
            o["r"].append((yield from h.in_())[0])
            o["r"].append((yield from h.out(req, 0, setup=True)))
        h.addr = 0x35
        for ep in (2, 5, 8, 15):
            o["r"].append((yield from h.in_(ep))[0])
        o["setups"] = len(d.mcu.setups)
        o["again"] = yield from h.control(req)
    d = Dev(script)
    o = d.run()
    assert o["r"] == [None] * 20 and o["again"] == USB_DEVICE_DESC
    assert len(d.mcu.setups) == o["setups"] + 1


def test_new_setup_cancels_the_old_answer():
    """A SETUP while the MCU still works on the last one: the late answer is never sent."""
    def script(h, o):
        yield from h.reset()
        o["a"] = yield from h.out(get_desc(2, 34), 0, setup=True)
        yield from h.wait(60)                           # the MCU has not answered yet
        o["dev"] = yield from h.control(get_desc(1, 18))
        o["b"] = yield from h.out(get_desc(2, 34), 0, setup=True)
        yield from h.wait(400)                          # the answer lies in the mailbox
        o["dev2"] = yield from h.control(get_desc(1, 18))
    o = Dev(script, delay=8000).run()
    assert o == {"a": USB_ACK, "dev": USB_DEVICE_DESC, "b": USB_ACK, "dev2": USB_DEVICE_DESC}


def test_reset_returns_to_address_zero():
    def script(h, o):
        yield from enumerate_(h, o)
        o["r1"] = yield from poll(h, 1)
        yield from h.reset()
        h.addr = 0x35
        o["old"] = (yield from h.in_())[0]
        yield from enumerate_(h, o, 0x11)
        o["r2"] = yield from poll(h, 2)
    d = Dev(script, reports=REPORTS)
    o = d.run()
    check_enumerated(o)
    assert o["old"] is None and d.mcu.words.count(0x107) == 3
    assert o["r1"] == REPORTS[:1] and len(o["r2"]) == 2


def test_keep_alive_is_not_a_reset():
    def script(h, o):
        yield from enumerate_(h, o)
        for _ in range(5):
            yield from h.wait(3)
            h.hold = 2 * BIT                            # SE0 for two bits, once per frame
            yield lambda: not h.hold
            yield from h.wait(100)
        o["dev"] = yield from h.control(get_desc(1, 18))
    d = Dev(script)
    check_enumerated(d.run())
    assert d.mcu.words.count(0x107) == 1


def test_silent_mcu_gets_naks():
    """SETUP is always acknowledged, IN gets NAK; a full RX ring stops the ACKs, not the engine."""
    def script(h, o):
        yield from h.reset()
        o["r"] = []
        for _ in range(24):
            o["r"].append((yield from h.out(get_desc(1, 18), 0, setup=True)))
        o["in"] = (yield from h.in_())[0]
    d = Dev(script, mcu=False)
    o = d.run()
    n = o["r"].count(USB_ACK)
    assert n == (259 - 1) // 12 and o["r"] == [USB_ACK] * n + [None] * (24 - n) and o["in"] == USB_NAK
    d.b.run(100_000)
    assert d.b.sys.engines[0].enabled
    d.b.add(d.mcu)                                      # everything acknowledged is there
    d.b.run(5000)
    assert d.mcu.setups == [get_desc(1, 18)] * n


def test_out_endpoint_1():
    def script(h, o):
        yield from enumerate_(h, o)
        o["r"] = []
        for i in range(3):
            o["r"].append((yield from h.out([i, 0xFF], i & 1, ep=1)))
    d = Dev(script)
    assert d.run()["r"] == [USB_ACK] * 3
    assert d.mcu.outs[-3:] == [(1, i & 1, [i, 0xFF]) for i in range(3)]


def test_watchdog_lets_go_of_the_bus():
    """The firmware hangs while it drives the bus (here: a mailbox the MCU never filled)."""
    c = program("usb_dev.s").config
    assert c.watchdog and 2 * 256 * c.timeout <= 61_440         # about 1 ms
    b = Board([program("usb_dev.s")])
    b.pulls = {"uio0": 0, "uio1": 1}
    b.sys.start()                                       # no words in the TX ring
    b.add(UsbHostPeer(BIT, lambda h: h.in_()))
    b.run(70_000)
    e = b.sys.engines[0]
    assert not e.enabled and e.oe[:2] == [0, 0] and b.sys.flags(0) & 0x80


class Small:
    """The device without its RX ring, and no MCU: four words fill the RX FIFO."""

    def __init__(self, script):
        src = open(f"{PROGRAMS}/usb_dev.s").read()
        self.b = Board([assemble(re.sub(r"(?m)^\.buffer tx rx$", ".buffer tx", src))])
        self.b.pulls = {"uio0": 0, "uio1": 1}
        self.b.sys.start()
        for _ in range(16):
            self.b.sys.push(0, 0)
            self.b.run(2)
        self.out = {}
        self.host = self.b.add(UsbHostPeer(BIT, lambda h: script(h, self)))
        self.b.run(until=lambda: self.host.done, limit=500_000)
        self.b.run(200)

    def pop(self, n=99):
        return [w for w in (self.b.sys.pop(0) for _ in range(n)) if w is not None]


def test_packet_that_loses_bytes_is_not_acknowledged():
    """The RX FIFO runs full inside a packet, and the MCU makes room before its end."""
    def script(h, s):
        yield from h.send(usb_token(USB_SETUP, 0, 0))
        h.queue.append(usb_data(USB_DATA0, get_desc(1, 18)))
        yield lambda: h.tx is not None
        yield from h.wait(85)              # two of ten bytes are still to come
        s.out["head"] = s.pop()
        yield lambda: h.tx is None
        s.out["r"] = yield from h.answer()
    s = Small(script)
    assert len(s.out["head"]) == 4 and s.out["r"] is None
    assert not {0x142, 0x151} & set(s.pop())


def test_no_acknowledge_without_room_for_the_result():
    def script(h, s):
        s.out["a"] = yield from h.out([], 0)
        s.out["w"] = s.pop(3)
        s.out["b"] = yield from h.out([], 1)            # three words fit, the result does not
        s.out["x"] = s.pop()
        s.out["c"] = yield from h.out([], 1)
    s = Small(script)
    assert s.out["a"] == USB_ACK and s.out["b"] is None and s.out["c"] == USB_ACK
    assert s.out["w"][0] == 0x102 and s.out["x"][:2] == [0x142, 0x102] and len(s.out["x"]) == 4
    assert s.pop()[-1] == 0x151


def test_event_waits_for_room_without_a_watchdog_stop():
    def script(h, s):
        s.out["a"] = yield from h.out([], 0)            # fills the FIFO
        s.b.sys.buf.write_row(0, 1 << 48 | 0xC3 << 32)  # an empty DATA0 with tag 1
        yield from h.wait(2)
        s.out["b"] = yield from h.in_()
    s = Small(script)
    assert s.out == {"a": USB_ACK, "b": (USB_DATA0, [])}
    s.b.run(100_000)
    assert s.b.sys.engines[0].enabled
    assert s.pop()[-1] == 0x142
    s.b.run(20)
    assert s.pop() == [0x105]

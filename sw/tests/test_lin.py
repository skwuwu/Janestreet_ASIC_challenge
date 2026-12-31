"""LIN commander and responder (programs/lin_ctrl.s, lin_resp.s) on a wired-AND bus."""

import pytest

from sw.tests.harness import (Board, HostDrain, HostFeeder, LinBus, LinNode, lin_checksum, lin_pid,
                              program)

BIT = 400       # scaled down; test_ctrl_20k runs the real rate
BRK, RCV = 1 << 15, 1 << 8


def ctrl(words, node, bit=BIT, delay=0, short_at=None, cycles=60):
    b = Board([program("lin_ctrl.s", BIT=bit, TOUT=20 * bit)])
    bus = b.add(LinBus([node], delay=delay))
    b.sys.start()
    b.add(HostFeeder(0, words))
    drain = b.add(HostDrain(0))
    if short_at:
        b.run(int(short_at * bit))
        bus.short = 0
        b.run(3 * bit)
        bus.short = None
    b.run(cycles * bit)
    return b, bus, drain.words


@pytest.mark.parametrize("bit,delay", [(BIT, 0), (BIT, 100), (3000, 300)])
def test_ctrl_reads_a_response(bit, delay):
    pid, data = lin_pid(0x12), [0x55, 0x00, 0xFF]
    resp = data + [lin_checksum(data, pid)]
    node = LinNode(bit, {pid: resp})
    b, _, rx = ctrl([BRK | RCV | pid], node, bit, delay, cycles=110)
    assert node.frames[0][:2] == [(0x55, True), (pid, True)] and node.brk >= 13
    assert rx == [0x100 | d for d in resp] + [0xFFFF] and b.sys.flags(0) == 0


def test_ctrl_sends_a_response():
    pid, data = lin_pid(0x3C), [0x01, 0x80]
    out = data + [lin_checksum(data)]
    node = LinNode(BIT)
    _, _, rx = ctrl([BRK | pid] + out, node, cycles=90)
    assert node.frames == [[(0x55, True), (pid, True)] + [(d, True) for d in out]] and rx == []


def test_ctrl_reports_a_silent_bus():
    _, _, rx = ctrl([BRK | RCV | lin_pid(1)], LinNode(BIT), cycles=80)
    assert rx == [0xFFFF]


def test_ctrl_releases_a_shorted_bus():
    b, bus, rx = ctrl([BRK | 0xFF, 0xFF, 0xFF], LinNode(BIT), short_at=29)
    assert rx == [0xFFFF] and b.sys.flags(0) & 1
    assert all(bus.trace[-20 * BIT:])


def header(pid, bit_level=()):
    w = [(1, 5), (0, 13), (1, 1)]
    for d in (0x55, pid):
        w += [(0, 1)] + [(d >> i & 1, 1) for i in range(8)] + [(1, 1)]
    return w


def table(responses, receive=()):
    """Ring content for lin_resp.s."""
    words, body = [0] * 64, []
    for ident, data in responses.items():
        words[ident] = (64 + len(body)) << 8 | lin_pid(ident)
        body += data[:-1] + [data[-1] | 0x100]
    for ident in receive:
        words[ident] = lin_pid(ident)
    return words + body


def resp(script, tbl, node_bit=BIT, bits=120, delay=0):
    b = Board([program("lin_resp.s", BIT=BIT, TOUT=20 * BIT)])
    node = LinNode(node_bit, script=script, start=2000)
    b.add(LinBus([node], delay=delay))
    b.sys.start()
    for w in tbl:
        assert b.sys.push(0, w)
        b.run(4)
    drain = b.add(HostDrain(0))
    b.run(2000 + bits * BIT)
    return b, node, drain.words


@pytest.mark.parametrize("skew", [0.86, 1.0, 1.14])       # the bit time is measured per frame
@pytest.mark.parametrize("delay", [0, 60])
def test_resp_answers_with_the_measured_rate(skew, delay):
    pid = lin_pid(0x21)
    data = [0xA5, 0x00, 0xFF, 0x3C]
    data.append(lin_checksum(data, pid))
    _, node, rx = resp(header(pid), table({0x10: [1, 2], 0x21: data}), BIT * skew, delay=delay)
    assert node.frames == [[(0x55, True), (pid, True)] + [(d, True) for d in data]]
    assert rx == [0xFF00 | pid]


def test_resp_receives_and_ignores():
    pid = lin_pid(0x05)
    data = [0x11, 0xEE, lin_checksum([0x11, 0xEE], pid)]
    other = header(lin_pid(0x06)) + [(1, 25)]
    script = other + header(pid)
    for d in data:
        script += [(0, 1)] + [(d >> i & 1, 1) for i in range(8)] + [(1, 1.3)]
    _, _, rx = resp(script, table({}, [0x05]), bits=170)
    assert rx == [0xFF00 | pid] + [0x100 | d for d in data] + [0xFFFF]


def test_resp_ignores_bad_parity():
    pid = lin_pid(0x21)
    _, node, rx = resp(header(pid ^ 0x40), table({0x21: [1]}))
    assert rx == [] and len(node.frames[0]) == 2


def test_resp_survives_a_collision():
    pid = lin_pid(0x21)
    clash = header(pid) + [(1, 2), (0, 9), (1, 12)] + header(pid)
    b, node, rx = resp(clash, table({0x21: [0xFF, 0xFF, 0xFF]}), bits=140)
    assert b.sys.flags(0) & 1 and rx == [0xFF00 | pid] * 2
    assert node.frames[-1][1:] == [(pid, True)] + [(0xFF, True)] * 3

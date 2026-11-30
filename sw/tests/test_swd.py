"""Arm SWD host (programs/swd_host.s) against a behavioral SW-DP."""

from sw.tests.harness import JTAG_TO_SWD, Board, HostDrain, HostFeeder, SwdTargetPeer, parity, program

CONNECT = [0, 0xFFFF] * 4 + [0, JTAG_TO_SWD] + [0, 0xFFFF] * 4 + [0, 0x0000]


def request(ap, rnw, addr, data=None):
    a2, a3 = (addr >> 2) & 1, (addr >> 3) & 1
    req = 1 | ap << 1 | rnw << 2 | a2 << 3 | a3 << 4 | parity(ap + 2 * rnw + 4 * a2 + 8 * a3) << 5 | 1 << 7
    if rnw:
        return [req | 1 << 8]
    return [req | parity(data) << 9, data & 0xFFFF, data >> 16]


def decode_read(words):
    bits = words[0] | words[1] << 16 | words[2] << 32
    return bits & 7, (bits >> 3) & 0xFFFFFFFF, (bits >> 35) & 1


def run(peer, cmds, n_rx, half=2):
    b = Board([program("swd_host.s", HALF=half)])
    b.add(peer)
    b.sys.start()
    b.add(HostFeeder(0, cmds))
    drain = b.add(HostDrain(0))
    b.run(until=lambda: len(drain.words) == n_rx, limit=200_000)
    b.run(200)
    return drain.words


def test_read_dpidr():
    peer = SwdTargetPeer()
    words = run(peer, CONNECT + request(0, 1, 0x0), 3)
    ack, data, par = decode_read(words)
    assert (ack, data, par) == (0b001, 0x2BA01477, parity(0x2BA01477))
    assert peer.errors == []


def test_write_then_read():
    peer = SwdTargetPeer()
    cmds = CONNECT + request(0, 0, 0x8, 0x000000F0) + request(1, 0, 0x4, 0xDEADBEEF) + request(1, 1, 0x4)
    words = run(peer, cmds, 1 + 1 + 3)
    assert words[0] == 0b001 and words[1] == 0b001
    assert decode_read(words[2:]) == (0b001, 0xDEADBEEF, parity(0xDEADBEEF))
    assert peer.writes == [("dp", 0x8, 0xF0), ("ap", 0x4, 0xDEADBEEF)]
    assert peer.errors == []


def test_wait_ack_then_retry():
    peer = SwdTargetPeer(wait=1)
    words = run(peer, CONNECT + request(0, 1, 0x0) + request(0, 1, 0x0), 1 + 3)
    assert words[0] == 0b010
    assert decode_read(words[1:])[:2] == (0b001, 0x2BA01477)
    assert peer.acks == [0b010, 0b001]
    assert peer.errors == []


def test_no_answer_before_connect():
    peer = SwdTargetPeer()
    words = run(peer, request(0, 1, 0x0), 1)
    assert words == [0b111]          # nobody drives: the line keeps the park bit, as with a pull-up

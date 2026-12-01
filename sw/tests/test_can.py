"""CAN 2.0A node (programs/can_node.s) against reference nodes on a wired-AND bus."""

from sw.tests.harness import (Board, CanBus, CanNodePeer, HostDrain, HostFeeder, can_fields,
                              can_host_words, can_stuff, program)

BIT = 40
RX_OK = 0x8021
TX_OK, TX_LOST, TX_NAK, TX_BERR = 0x8001, 0x8002, 0x8003, 0x8004


def rx_words(ident, data=(), rtr=False):
    return [ident << 1 | int(rtr), len(data)] + ([] if rtr else list(data)) + [RX_OK]


def parked_pc(b):
    prog = program("can_node.s", BIT=BIT)
    return prog.labels["fail"] + 1


def board(nodes, tx_frames=(), delay=3):
    b = Board([program("can_node.s", BIT=BIT)])
    bus = b.add(CanBus(nodes, delay=delay))
    b.sys.start()
    words = [w for f in tx_frames for w in can_host_words(*f)]
    feeder = b.add(HostFeeder(0, words))
    drain = b.add(HostDrain(0))
    return b, bus, feeder, drain


def test_receive_and_acknowledge():
    peer = CanNodePeer(BIT, frames=[(0x123, [0x01, 0x02, 0xA5], False), (0x7FF, [], False)])
    b, _, _, drain = board([peer])
    b.run(until=lambda: len(peer.sent) == 2, limit=200_000)
    b.run(20 * BIT)
    assert drain.words == rx_words(0x123, [0x01, 0x02, 0xA5]) + rx_words(0x7FF)
    assert peer.sent == [(0x123, True), (0x7FF, True)]      # only the chip acknowledges


def test_transmit():
    peer = CanNodePeer(BIT)
    b, _, _, drain = board([peer], [(0x456, [0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0xFF, 0x0F, 0xF0])])
    b.run(until=lambda: drain.words, limit=200_000)
    b.run(20 * BIT)
    assert drain.words == [TX_OK]
    assert peer.received == [(0x456, 0, [0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0xFF, 0x0F, 0xF0], True)]


def test_remote_frame_both_ways():
    peer = CanNodePeer(BIT, frames=[(0x321, [], True)])
    b, _, _, drain = board([peer], [(0x0AA, [], True)])
    b.run(until=lambda: len(drain.words) >= 4 and peer.sent, limit=300_000)
    b.run(30 * BIT)
    assert peer.received == [(0x0AA, 1, [], True)]
    rx = [w for w in drain.words if w != TX_OK]
    assert rx == [0x321 << 1 | 1, 0, RX_OK] and TX_OK in drain.words


def test_arbitration_loss_and_retry():
    winner = CanNodePeer(BIT, frames=[(0x050, [0x11], False), (0x100, [0x22], False)])
    listener = CanNodePeer(BIT)
    b, _, feeder, drain = board([winner, listener], [(0x0F0, [0x33], False)])
    # the chip starts its frame together with the winner's second frame at the
    # end of the first frame's intermission
    b.run(until=lambda: TX_LOST in drain.words or TX_OK in drain.words, limit=300_000)
    if TX_LOST in drain.words:
        # the engine parked after the status word: restart it and queue again
        b.run(5 * BIT)
        assert b.sys.engines[0].pc == parked_pc(b)
        feeder.words = can_host_words(0x0F0, [0x33])
        b.sys.start(0)
    b.run(until=lambda: TX_OK in drain.words, limit=300_000)
    b.run(20 * BIT)
    got = [f[0] for f in listener.received]
    assert 0x0F0 in got and 0x050 in got
    assert all(f[3] for f in listener.received)


def test_no_acknowledge():
    peer = CanNodePeer(BIT, ack=False)
    b, _, _, drain = board([peer], [(0x001, [0x55])])
    b.run(until=lambda: drain.words, limit=200_000)
    b.run(20 * BIT)
    assert drain.words == [TX_NAK]
    assert peer.received == [(0x001, 0, [0x55], True)]


def test_arbitration_win():
    loser = CanNodePeer(BIT, frames=[(0x7F0, [0x44], False)])
    b, bus, _, drain = board([], [(0x00F, [0x55], False)])
    b.run(BIT // 4)                             # the loser's SOF lands in the chip's join window
    bus.nodes.append(loser)
    b.run(until=lambda: loser.sent, limit=300_000)
    b.run(20 * BIT)
    assert loser.lost == 1                       # both started together; 0x00F wins
    assert loser.received == [(0x00F, 0, [0x55], True)]
    assert drain.words == [TX_OK] + rx_words(0x7F0, [0x44])
    assert loser.sent == [(0x7F0, True)]


def test_receive_heavy_stuffing():
    data = [0x00, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xF8, 0x07]
    peer = CanNodePeer(BIT, frames=[(0x000, data, False), (0x7FF, [0xFF], False)])
    b, _, _, drain = board([peer])
    b.run(until=lambda: len(peer.sent) == 2, limit=300_000)
    b.run(20 * BIT)
    assert drain.words == rx_words(0x000, data) + rx_words(0x7FF, [0xFF])



class Glitch:
    """Forces the bus dominant from cycle `at` to `at + n` after it is added."""

    def __init__(self, at, n):
        self.at, self.n, self.cycle, self.tx = at, n, 0, 1

    def step(self, bus):
        self.cycle += 1
        self.tx = 0 if self.at <= self.cycle < self.at + self.n else 1


def test_bit_error_restart():
    peer = CanNodePeer(BIT)
    frame = (0x7FF, [0xFF, 0xF0], False)
    bits = can_stuff(can_fields(*frame))
    k = next(i for i in range(25, len(bits)) if bits[i])        # a recessive data bit
    b, bus, feeder, drain = board([peer], [frame])
    b.run(until=lambda: bus.trace and bus.trace[-1] == 0, limit=200_000)    # SOF on the bus
    bus.nodes.append(Glitch(k * BIT + 5, BIT - 10))
    b.run(until=lambda: drain.words, limit=200_000)
    assert drain.words == [TX_BERR]
    b.run(5 * BIT)
    assert b.sys.engines[0].pc == parked_pc(b) and b.level["uo0"] == 1     # parked, recessive
    # no error frames on this bus: the peer reads the rest of the broken frame
    # as recessive bits; restart once it is idle again
    b.run(until=lambda: peer.rx is None, limit=200_000)
    assert peer.received == [] or not peer.received[-1][3]
    feeder.words = can_host_words(*frame)
    b.sys.start(0)
    b.run(until=lambda: TX_OK in drain.words, limit=300_000)
    b.run(20 * BIT)
    assert drain.words == [TX_BERR, TX_OK]
    assert peer.received[-1] == (0x7FF, 0, [0xFF, 0xF0], True)

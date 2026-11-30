"""CAN 2.0A node (programs/can_node.s) against reference nodes on a wired-AND bus."""

from sw.tests.harness import Board, CanBus, CanNodePeer, HostDrain, HostFeeder, can_host_words, program

BIT = 40
RX_OK = 0x8021
TX_OK, TX_LOST, TX_NAK = 0x8001, 0x8002, 0x8003


def rx_words(ident, data=(), rtr=False):
    return [ident << 1 | int(rtr), len(data)] + ([] if rtr else list(data)) + [RX_OK]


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
        feeder.words += can_host_words(0x0F0, [0x33])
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
    b, _, _, drain = board([loser], [(0x00F, [0x55], False)])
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

"""Low-speed USB packet transceiver (programs/usb_ls.s) against a reference node."""

import pytest

from sw.tests.harness import (USB_ACK, USB_DATA0, USB_DATA1, USB_IN, USB_SETUP, Board, HostDrain,
                              HostFeeder, UsbLsPeer, program, usb_data, usb_host_words, usb_pid,
                              usb_token)

BIT = 40
TX_DONE, RX_OK, RX_BAD, RX_STUFF = 0x8080, 0x8001, 0x8000, 0x8002
SETUP = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]      # GET_DESCRIPTOR(device)


def board(peer, words=()):
    b = Board([program("usb_ls.s", BIT=BIT)])
    b.pulls = {"uio0": 0, "uio1": 1}            # idle J: D- pulled up (low-speed device)
    b.add(peer)
    b.sys.start()
    feeder = b.add(HostFeeder(0, words, delay=10 * BIT))
    drain = b.add(HostDrain(0))
    return b, feeder, drain


def send(*packets):
    """(packet, crc16) pairs -> what the peer must receive, and the host words."""
    words, expect = [], []
    for pkt, crc in packets:
        words += usb_host_words(pkt, crc)
        expect.append(usb_data(pkt[0] & 0xF, pkt[1:]) if crc else list(pkt))
    return words, expect


@pytest.mark.parametrize("packets", [
    [(usb_token(USB_SETUP, 0x15, 0xE), False)],
    [([usb_pid(USB_DATA0)] + SETUP, True)],
    [([usb_pid(USB_DATA1)], True)],                               # zero-length data
    [([usb_pid(USB_ACK)], False)],
    [([usb_pid(USB_DATA1)] + [0xFF] * 8, True)],                  # stuffing everywhere
    [([usb_pid(USB_DATA0), 0x7E, 0x3F, 0xFC], True),             # odd length, back to back
     (usb_token(USB_IN, 0x7F, 0xF), False)],
])
def test_transmit(packets):
    words, expect = send(*packets)
    peer = UsbLsPeer(BIT)
    b, _, drain = board(peer, words)
    b.run(until=lambda: drain.words.count(TX_DONE) == len(packets), limit=100_000)
    b.run(5 * BIT)
    assert peer.errors == []
    assert peer.received == expect
    assert peer.jitter == 0                     # every edge on the bit grid of the first
    assert b.sys.engines[0].hw_flags["tx_underflow"] == 0


def rev8(x):
    return int(f"{x:08b}"[::-1], 2)


def rx_words(pkt, status):
    return [rev8(x) for x in pkt] + [status]


@pytest.mark.parametrize("bit", [BIT, BIT * 1.015, BIT * 0.985])   # low-speed clock tolerance
def test_receive(bit):
    pkts = [usb_token(USB_IN, 0x3A, 0xA), usb_data(USB_DATA1, SETUP), [usb_pid(USB_ACK)],
            usb_data(USB_DATA0, [0xFF] * 8), usb_data(USB_DATA0, [])]
    peer = UsbLsPeer(bit, pkts)
    b, _, drain = board(peer)
    b.run(until=lambda: len(peer.sent) == len(pkts), limit=200_000)
    b.run(10 * BIT)
    assert drain.words == (rx_words(pkts[0], RX_BAD) + rx_words(pkts[1], RX_OK) +
                           rx_words(pkts[2], RX_BAD) + rx_words(pkts[3], RX_OK) +
                           rx_words(pkts[4], RX_OK))


def test_receive_bad_crc():
    pkt = usb_data(USB_DATA0, [1, 2, 3])
    pkt[2] ^= 0x10
    peer = UsbLsPeer(BIT, [pkt])
    b, _, drain = board(peer)
    b.run(until=lambda: peer.sent, limit=100_000)
    b.run(10 * BIT)
    assert drain.words == rx_words(pkt, RX_BAD)


def test_transmit_then_receive():
    """A host-driven IN transaction: token out, data packet back, ACK out."""
    reply = usb_data(USB_DATA1, [0x12, 0x01, 0x10, 0x01])
    peer = UsbLsPeer(BIT)
    words, _ = send((usb_token(USB_IN, 1, 0), False))
    b, feeder, drain = board(peer, words)
    b.run(until=lambda: TX_DONE in drain.words, limit=100_000)
    peer.queue.append(reply)
    b.run(until=lambda: peer.sent, limit=100_000)
    b.run(5 * BIT)
    feeder.words += usb_host_words([usb_pid(USB_ACK)])
    b.run(until=lambda: drain.words.count(TX_DONE) == 2, limit=100_000)
    b.run(5 * BIT)
    assert drain.words == [TX_DONE] + rx_words(reply, RX_OK) + [TX_DONE]
    assert peer.received == [usb_token(USB_IN, 1, 0), [usb_pid(USB_ACK)]]
    assert peer.errors == []


class KPulse:
    """Drives K on the bus for `n` cycles from cycle `at`: noise, not a SYNC."""

    def __init__(self, at, n):
        self.at, self.n, self.t, self.board = at, n, 0, None

    def tick(self):
        self.t += 1
        if self.t in (self.at, self.at + self.n):
            on = self.t == self.at
            self.board.drive["uio0"], self.board.drive["uio1"] = (1, 0) if on else (None, None)


@pytest.mark.parametrize("n", [BIT // 2, BIT, 3 * BIT])
def test_noise_then_packet(n):
    pkt = usb_data(USB_DATA0, [0xA5])
    peer = UsbLsPeer(BIT, [pkt], gap=20)
    b, _, drain = board(peer)
    b.add(KPulse(4 * BIT, n))
    b.run(until=lambda: peer.sent, limit=100_000)
    b.run(10 * BIT)
    good = rx_words(pkt, RX_OK)
    assert drain.words[-len(good):] == good
    noise = drain.words[:-len(good)]
    # three bits of K end like a SYNC; the idle J after it breaks the stuffing
    # rule, and the status word marks whatever was received as bad
    assert noise == [] if n < 2 * BIT else noise[-1] == RX_STUFF

"""SD card in SPI mode (programs/sd_spi.s): initialization, block write and read."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, SdCardPeer, crc7, program

RD, WR, LONG = 1 << 15, 1 << 14, 1 << 13


def cmd(i, arg=0, flags=0):
    return [flags | 0x40 | i, arg >> 16, arg & 0xFFFF]


class Host:
    def __init__(self, half=4, card=None, **defines):
        self.b = Board([program("sd_spi.s", HALF=half, **defines)])
        self.card = self.b.add(card or SdCardPeer())
        self.b.sys.start()
        self.feed = self.b.add(HostFeeder(0, []))
        self.drain = self.b.add(HostDrain(0))

    def do(self, words, n, limit=400_000):
        self.feed.words.extend(words)
        got = self.drain.words
        self.b.run(until=lambda: len(got) >= n, limit=limit)
        self.b.run(300)
        r = list(got)
        got.clear()
        return r

    def init(self):
        self.feed.words.append(0)
        assert self.do(cmd(0), 1) == [1]
        assert self.do(cmd(8, 0x1AA, LONG), 3) == [1, 0x0000, 0x01AA]
        for expect in (1, 0):
            assert self.do(cmd(55), 1)[0] in (0, 1)
            assert self.do(cmd(41, 0x40000000), 1) == [expect]
        assert self.do(cmd(58, 0, LONG), 3) == [0, 0xC0FF, 0x8000]


BLOCK = [(i * 40503 + 7) & 0xFFFF for i in range(256)]


def as_bytes(words):
    return [b for w in words for b in (w >> 8, w & 0xFF)]


def test_crc7_reference():
    assert crc7([0x40, 0, 0, 0, 0]) << 1 | 1 == 0x95 and crc7([0x48, 0, 0, 1, 0xAA]) << 1 | 1 == 0x87


@pytest.mark.parametrize("half,ncr", [(4, 1), (5, 8), (4, 0)])
def test_init_write_read(half, ncr):
    h = Host(half, SdCardPeer(ncr=ncr))
    h.init()
    assert h.do(cmd(24, 0x1234, WR) + BLOCK, 2) == [0, 5]
    assert h.card.mem[0x1234] == as_bytes(BLOCK)
    assert h.do(cmd(17, 0x1234, RD), 258) == [0] + BLOCK + [1]
    assert all(ok for _, _, ok in h.card.log)


def test_crc_error_on_read():
    h = Host()
    h.init()
    h.card.bad_read = 1
    r = h.do(cmd(17, 1, RD), 258)
    assert r[0] == 0 and r[-1] == 0
    h.card.bad_read = 0
    assert h.do(cmd(17, 1, RD), 258)[-1] == 1           # and the next one is good


def test_errors_and_timeouts():
    h = Host(LIMIT=1)
    h.init()
    assert h.do(cmd(50, 0, RD), 1) == [4]               # illegal command: no data phase
    h.card.mute = True
    assert h.do(cmd(17, 0, RD), 1) == [0xFF]            # no card
    h.card.mute = False
    h.card.nac = 10_000                                 # start token too late
    assert h.do(cmd(17, 0, RD), 2, limit=2_000_000) == [0, 2]
    h.card.nac, h.card.busy = 3, 10_000
    assert h.do(cmd(24, 0, WR) + BLOCK, 2, limit=2_000_000) == [0, 3]

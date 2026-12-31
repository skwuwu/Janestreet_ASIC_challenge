"""MDIO controller (programs/mdio_ctrl.s) against a Clause 22 PHY."""

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, MdioPhyPeer, program

READ, WRITE = 2, 1


def hdr(op, phy, reg):
    return 1 << 14 | op << 12 | phy << 7 | reg << 2 | 2


def run(words, phy, cycles=None, hold=None):
    b = Board([program("mdio_ctrl.s")])
    b.pulls = {"uio0": 1}
    b.add(phy)
    b.sys.start()
    drain = b.add(HostDrain(0))
    for w in words[:hold]:
        b.sys.push(0, w)
    b.run(cycles or 3000 * (len(words) + 1))
    if hold:
        for w in words[hold:]:
            b.sys.push(0, w)
        b.run(3000)
    return b, drain.words


@pytest.mark.parametrize("delay", [0, 18])          # 0 to 300 ns after the rise
def test_read_and_write(delay):
    phy = MdioPhyPeer(5, {2: 0x2000, 3: 0xA231}, delay=delay)
    b, rx = run([hdr(READ, 5, 2), hdr(WRITE, 5, 4), 0x01E1, hdr(READ, 5, 4)], phy)
    assert rx == [0x2000, 0x01E1] and phy.writes == [(4, 0x01E1)] and phy.errors == []
    assert b.sys.flags(0) == 0
    assert min(y - x for x, y in zip(phy.rises, phy.rises[1:])) >= 24       # 2.5 MHz


def test_missing_phy_is_flagged():
    phy = MdioPhyPeer(5)
    b, rx = run([hdr(READ, 9, 2)], phy)
    assert rx == [0xFFFF] and b.sys.flags(0) == 1


def test_late_write_data_pauses_the_clock():
    phy = MdioPhyPeer(5)
    _, rx = run([hdr(WRITE, 5, 0), 0x8000], phy, hold=1)
    assert phy.writes == [(0, 0x8000)] and phy.errors == [] and rx == []

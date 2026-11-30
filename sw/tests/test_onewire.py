"""1-Wire controller (programs/onewire_ctrl.s) against a behavioral device."""

from sw.tests.harness import US, Board, HostDrain, HostFeeder, OneWireDevicePeer, program

DQ = "uio0"
RESET = 1


def wr(byte):
    return byte << 1


def run(peer, cmds, rise=30):
    b = Board([program("onewire_ctrl.s")], open_drain=(DQ,), rise=rise)
    b.add(peer)
    b.sys.start()
    feeder = b.add(HostFeeder(0, cmds))
    drain = b.add(HostDrain(0))
    b.run(until=lambda: len(drain.words) == len(cmds), limit=3_000_000)
    b.run(200 * US)
    return b, drain.words


def test_read_rom():
    rom = [0x28, 0xA2, 0x5B, 0x13, 0x0B, 0x00, 0x00, 0x7C]
    peer = OneWireDevicePeer(read_data=rom, cmd_bytes=1)
    _, words = run(peer, [RESET, wr(0x33)] + [wr(0xFF)] * 8)
    assert words[0] == 0                    # presence
    assert words[1] == 0x33                 # write slot reads back what was sent
    assert words[2:] == rom
    assert peer.received == [[0x33]]
    assert peer.resets == 1
    assert peer.violations == []


def test_no_device():
    peer = OneWireDevicePeer(present=False)
    _, words = run(peer, [RESET])
    assert words == [1]


def test_two_transactions():
    peer = OneWireDevicePeer(read_data=[0x5A], cmd_bytes=2)
    _, words = run(peer, [RESET, wr(0xCC), wr(0x44), wr(0xFF), RESET, wr(0xCC), wr(0xBE), wr(0xFF)])
    assert words[0] == 0 and words[4] == 0
    assert words[3] == 0x5A and words[7] == 0x5A
    assert peer.received == [[0xCC, 0x44], [0xCC, 0xBE]]
    assert peer.violations == []

import pytest

from sw.tests.harness import Board, HostDrain, HostFeeder, SpiControllerPeer, SpiTargetPeer, edges, program

MODES = [0, 1, 2, 3]


def ctrl_board(mode, half_div, tx, peer_tx):
    b = Board([program(f"spi_ctrl_cpha{mode & 1}.s", CPOL=mode >> 1, HALF_DIV=half_div)])
    b.record("uo0", "uo2")
    peer = b.add(SpiTargetPeer(mode, peer_tx))
    b.sys.start()
    b.add(HostFeeder(0, tx))
    drain = b.add(HostDrain(0))
    return b, peer, drain


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("half_div", [3, 9])
def test_controller_all_modes(mode, half_div):
    tx, peer_tx = [0xA5, 0x3C, 0x7E, 0x01], [0xC3, 0x5A, 0x81, 0xFE]
    b, peer, drain = ctrl_board(mode, half_div, tx, peer_tx)
    b.run(2 * (half_div + 1) * 8 * 6 + 100)
    assert peer.rx == tx
    assert drain.words == peer_tx
    assert peer.frames == [tx]
    assert peer.sck_idle_violations == 0
    sck = b.traces["uo0"]
    assert sck[-1] == mode >> 1
    e = edges(sck)[1:]
    assert min(y - x for x, y in zip(e, e[1:])) == half_div + 1


@pytest.mark.parametrize("mode", [0, 3])
def test_controller_deasserts_cs_when_fifo_runs_dry(mode):
    b = Board([program(f"spi_ctrl_cpha{mode & 1}.s", CPOL=mode >> 1, HALF_DIV=3)])
    peer = b.add(SpiTargetPeer(mode, [0x11, 0x22]))
    b.sys.start()
    b.add(HostFeeder(0, [0x9A]))
    b.add(HostFeeder(0, [0xBC], delay=300))
    b.run(600)
    assert peer.frames == [[0x9A], [0xBC]]


def tgt_board(mode, frames, half, tx, abort=None):
    b = Board([program(f"spi_tgt_cpha{mode & 1}.s")])
    b.sys.start()
    b.run(5)
    b.add(HostFeeder(0, tx))
    drain = b.add(HostDrain(0))
    peer = b.add(SpiControllerPeer(mode, frames, half, abort_after_bits=abort))
    return b, peer, drain


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("half", [4, 12])
def test_target_all_modes(mode, half):
    frames = [[0xA5, 0x3C], [0x0F]]
    b, peer, drain = tgt_board(mode, frames, half, [0xC3, 0x5A, 0x99])
    b.run(until=lambda: peer.done, limit=20000)
    b.run(20)
    assert drain.words == [0xA5, 0x3C, 0x0F]
    assert peer.rx == [[0xC3, 0x5A], [0x99]]
    assert (b.sys.uio()[1] & 1) == 0  # MISO released while CS is high


def test_target_limit_is_f_clk_over_8():
    ok = tgt_board(0, [[0xA5]], 4, [0xC3])
    ok[0].run(until=lambda: ok[1].done, limit=5000)
    assert ok[1].rx == [[0xC3]]
    bad = tgt_board(0, [[0xA5]], 3, [0xC3])
    bad[0].run(until=lambda: bad[1].done, limit=5000)
    assert bad[1].rx != [[0xC3]]


@pytest.mark.parametrize("mode", [0, 1])
def test_target_cs_abort_mid_byte_resynchronizes(mode):
    frames = [[0xFF], [0x5A, 0xC3]]
    b, peer, drain = tgt_board(mode, frames, 6, [0x11, 0x22, 0x33], abort=[5, None])
    b.run(until=lambda: peer.done, limit=20000)
    b.run(20)
    assert drain.words == [0x5A, 0xC3]

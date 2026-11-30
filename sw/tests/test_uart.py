import pytest

from sw.asm.asm import assemble
from sw.tests.harness import PROGRAMS, Board, HostDrain, HostFeeder, UartSource, edges, program, uart_decode

DATA = [0x55, 0xA3, 0x00, 0xFF, 0x81, 0x7E]


def tx_board(bit_div, data):
    b = Board([program("uart_tx.s", BIT_DIV=bit_div)])
    b.record("uo0")
    b.sys.start()
    b.add(HostFeeder(0, data))
    return b


@pytest.mark.parametrize("bit_div", [19, 59])
def test_tx_bytes_and_exact_bit_period(bit_div):
    cpb = bit_div + 1
    b = tx_board(bit_div, DATA)
    b.run(cpb * 11 * (len(DATA) + 1))
    frames = uart_decode(b.traces["uo0"], cpb)
    assert [f[0] for f in frames] == DATA and all(f[1] for f in frames)
    tr = b.traces["uo0"]
    e = [x for x in edges(tr) if x > frames[0][2] - 1]
    gaps = [y - x for x, y in zip(e, e[1:])]
    assert all(g % cpb == 0 or g % cpb == 1 for g in gaps)
    assert tr[frames[0][2] + cpb] == (DATA[0] & 1)


def test_tx_115200_baud():
    b = tx_board(520, [0x4B])
    b.run(521 * 12)
    frames = uart_decode(b.traces["uo0"], 521)
    assert [f[0] for f in frames] == [0x4B]
    e = edges(b.traces["uo0"])
    assert e[2] - e[1] == 521  # start bit to first data transition (0x4B bit0 = 1)


def rx_board(bit_div, frames, cpb):
    b = Board([program("uart_rx.s", BIT_DIV=bit_div)])
    b.sys.start()
    drain = b.add(HostDrain(0))
    src = b.add(UartSource("ui0", cpb, frames))
    return b, drain, src


@pytest.mark.parametrize("ppm", [-25000, 0, 25000])
def test_rx_bytes_with_baud_error(ppm):
    cpb = 40 * (1 + ppm / 1e6)
    b, drain, src = rx_board(39, DATA, cpb)
    b.run(until=lambda: src.done, limit=100000)
    b.run(200)
    assert drain.words == [0x100 | d for d in DATA]
    assert b.sys.engines[0].flags[0] == 0


def test_rx_framing_error_is_reported_per_byte_and_flagged():
    bad = ("raw", [(0, 1)] + [((0x3C >> i) & 1, 1) for i in range(8)] + [(0, 1), (1, 3)])
    b, drain, src = rx_board(39, [0x11, bad, 0x22], 40)
    b.run(until=lambda: src.done, limit=100000)
    b.run(200)
    assert drain.words == [0x111, 0x03C, 0x122]
    assert b.sys.engines[0].flags[0] == 1


def test_rx_rejects_glitch_and_recovers_from_break():
    glitch = ("raw", [(0, 0.3), (1, 3)])
    brk = ("raw", [(0, 20), (1, 2)])
    b, drain, src = rx_board(39, [glitch, 0x5A, brk, 0xC3], 40)
    b.run(until=lambda: src.done, limit=100000)
    b.run(200)
    words = drain.words
    assert words[0] == 0x15A and words[-1] == 0x1C3
    assert all(w & 0x100 == 0 for w in words[1:-1])
    assert b.sys.engines[0].flags[0] == 1


def test_tx_to_rx_loopback_two_engines():
    with open(f"{PROGRAMS}/uart_rx.s") as fh:
        rx_src = fh.read().replace(".pin RX 0 ui0", ".pin RX 0 uo0 in")
    b = Board([program("uart_tx.s", BIT_DIV=29), assemble(rx_src, {"BIT_DIV": 29})])
    b.sys.start()
    b.add(HostFeeder(0, DATA))
    drain = b.add(HostDrain(1))
    b.run(30 * 11 * (len(DATA) + 2))
    assert drain.words == [0x100 | d for d in DATA]

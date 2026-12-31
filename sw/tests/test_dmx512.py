"""DMX512-A: programs/dmx512_tx.s, and uart_rx.s as the receiver."""

from sw.asm.asm import assemble
from sw.tests.harness import PROGRAMS, US, Board, HostDrain, HostFeeder, program, runs, uart_decode

BRK = 1 << 8


def test_two_packets_reach_a_uart_receiver():
    slots = [0x00, 0xFF, 0x01, 0x80]
    with open(f"{PROGRAMS}/uart_rx.s") as fh:
        rx = assemble(fh.read().replace(".pin RX 0 ui0", ".pin RX 0 uo0 in"), {"BIT_DIV": 239})
    b = Board([program("dmx512_tx.s"), rx])
    b.record("uo0", "uo1")
    b.sys.start()
    b.add(HostFeeder(0, [BRK | slots[0]] + slots[1:] + [BRK, 0x55]))
    drain = b.add(HostDrain(1))
    b.run(600 * US)
    tr = b.traces["uo0"]
    lows = [n for lv, n in runs(tr) if lv == 0]
    assert sum(n >= 92 * US for n in lows) == 2 and max(lows) < 176 * US
    i = next(k for k, (lv, n) in enumerate(runs(tr)) if lv == 0 and n >= 92 * US)
    assert 12 * US <= runs(tr)[i + 1][1] < 100 * US         # mark after break
    # after a break the receiver's first word is the framing error, then the slots
    assert drain.words == [0x000] + [0x100 | s for s in slots] + [0x000, 0x100, 0x155]
    frames = [f for f in uart_decode(tr, 240) if f[1]]
    assert [f[0] for f in frames] == slots + [0, 0x55]
    gaps = [y[2] - x[2] for x, y in zip(frames, frames[1:4])]
    assert all(0 <= g - 11 * 240 <= 5 for g in gaps)        # two stop bits and the row loop
    assert all(b.traces["uo1"][10:])

"""JTAG controller (programs/jtag_ctrl.s) against behavioral TAPs."""

import pytest

from sw.tests.harness import (JTAG_BYPASS, JTAG_USER, Board, HostDrain, HostFeeder, JtagChainPeer, JtagTap,
                              jtag_bits, jtag_tms, jtag_words, program)

ID0, ID1 = 0x4BA00477, 0x06413041
HALF = 5

RESET_TO_IDLE = jtag_tms("111110")
IDLE_TO_SHDR = jtag_tms("100")
IDLE_TO_SHIR = jtag_tms("1100")
EXIT1_TO_IDLE = jtag_tms("10")


def scan(n, bits=0, cap=True, exit=True):
    return jtag_words(n, bits, cap=cap, a=int(exit))


def ir_scan(n, bits, cap=False):
    return IDLE_TO_SHIR + scan(n, bits, cap) + EXIT1_TO_IDLE


def dr_scan(n, bits=0, cap=True):
    return IDLE_TO_SHDR + scan(n, bits, cap) + EXIT1_TO_IDLE


class SlowDrain(HostDrain):
    """Pops one word every `period` cycles: a host slower than the scan."""

    def __init__(self, engine, period):
        super().__init__(engine)
        self.period, self.t = period, 0

    def tick(self):
        self.t += 1
        if self.t % self.period == 0:
            super().tick()


def run(taps, words, n_rx, half=HALF, drain=None):
    b = Board([program("jtag_ctrl.s", HALF=half)])
    peer = b.add(JtagChainPeer(taps))
    b.sys.start()
    feeder = b.add(HostFeeder(0, words))
    drain = b.add(drain or HostDrain(0))
    b.run(until=lambda: len(drain.words) == n_rx and not feeder.words, limit=500_000)
    b.run(20 * half)
    assert peer.errors == []
    assert peer.max_high == half + 1                # TCK never stops high
    assert b.level["uo0"] == 0                      # and idles low
    assert b.sys.engines[0].hw_flags["rx_overflow"] == 0
    return drain.words, peer


@pytest.mark.parametrize("half", [3, HALF])
def test_idcode(half):
    tap = JtagTap(ID0)
    words, _ = run([tap], RESET_TO_IDLE + dr_scan(32), 2, half)
    assert jtag_bits(words, 32) == ID0
    assert tap.state == "idle"


def test_ir_capture_and_bypass():
    tap = JtagTap(ID0)
    pattern = 0xA5C3
    cmds = (RESET_TO_IDLE + ir_scan(4, JTAG_BYPASS, cap=True) +
            dr_scan(17, pattern))                   # 16 bits through the 1-bit bypass register
    words, _ = run([tap], cmds, 1 + 2)
    assert words[0] == 0b0001                       # IR capture value
    assert jtag_bits(words[1:], 17) == pattern << 1  # delayed by one bit, bypass captures 0
    assert tap.ir == JTAG_BYPASS


@pytest.mark.parametrize("n", [40, 33, 32])
def test_user_register_write_read(n):
    """Multi-word scans: data words fed during the scan, a partial last RX word."""
    tap = JtagTap(ID0)
    JtagTap.USER_LEN = n
    try:
        value = 0x9E_3779_B97F & ((1 << n) - 1)
        rx = (n + 15) // 16
        cmds = (RESET_TO_IDLE + ir_scan(4, JTAG_USER) + dr_scan(n, value, cap=False) +
                dr_scan(n))
        words, _ = run([tap], cmds, rx)
        assert jtag_bits(words, n) == value
        assert [u for u in tap.updates if u[0] == "dr"] == [("dr", JTAG_USER, value), ("dr", JTAG_USER, 0)]
    finally:
        JtagTap.USER_LEN = 40


def test_chain_of_two():
    """Two TAPs: both IDCODEs in one 64-bit scan, then one in BYPASS."""
    t0, t1 = JtagTap(ID0), JtagTap(ID1)
    cmds = (RESET_TO_IDLE + dr_scan(64) +
            ir_scan(8, JTAG_BYPASS << 4) +          # chip TDI -> t0 -> t1: the last 4 bits land in t0
            dr_scan(33))
    words, _ = run([t0, t1], cmds, 4 + 3)
    assert jtag_bits(words[:4], 64) == ID1 | ID0 << 32     # t1 is nearest TDO
    assert t0.ir == JTAG_BYPASS and t1.ir == 0b0000
    assert jtag_bits(words[4:], 33) == 0                # t1 runs an unknown instruction: bypass


def test_slow_host():
    """A 200-bit capture with a host that drains far slower than TCK: TCK stops
    low while the RX FIFO is full and no TDO bit is lost."""
    tap = JtagTap(ID0)
    JtagTap.USER_LEN = 200
    try:
        value = int("C3A5" * 13, 16) & ((1 << 200) - 1)
        cmds = (RESET_TO_IDLE + ir_scan(4, JTAG_USER) + dr_scan(200, value, cap=False) +
                dr_scan(200))
        words, peer = run([tap], cmds, 13, drain=SlowDrain(0, 2000))
        assert jtag_bits(words, 200) == value
    finally:
        JtagTap.USER_LEN = 40


def test_tck_rate():
    """TCK period is 2 * (R0 + 1) cycles while data flows."""
    tap = JtagTap(ID0)
    b = Board([program("jtag_ctrl.s", HALF=HALF)])
    peer = b.add(JtagChainPeer([tap]))
    b.record("uo0")
    b.sys.start()
    b.add(HostFeeder(0, RESET_TO_IDLE + IDLE_TO_SHDR + scan(32, cap=False)))
    b.run(3000)
    tr = b.traces["uo0"]
    rises = [i for i in range(1, len(tr)) if tr[i] and not tr[i - 1]]
    gaps = {rises[i + 1] - rises[i] for i in range(len(rises) - 1)}
    assert peer.rises == 6 + 3 + 32
    assert 2 * (HALF + 1) in gaps
    assert min(gaps) == 2 * (HALF + 1)

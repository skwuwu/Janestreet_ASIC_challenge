"""Timeout and watchdog (docs/arch/isa.md section 8.3)."""

import pytest

from sw.asm import isa
from sw.asm.asm import AsmError, assemble
from sw.tests.harness import Board, edges

# Drives uio0 low and hangs: firmware that would hold an open-drain bus forever.
HANG = """
.pin BUS 0 uio0
.pin UP  1 uo1
.timeout {timeout}
.irq wdog pin=uo6
.reg R0 40
        BUS.oe=1, UP.out=1, T=R0
        WAIT {wait}, UP.out=~
        WAIT FALSE
"""
# Clock-low timeout in the style of SMBus: every clock edge restarts it.
SMBUS = """
.pin SCL 0 uio0 in
.pin OUT 1 uo0
.timeout 1000
.trap TMO -> late
        TRAP on
loop:   WAIT fall(SCL), KICK
        WAIT rise(SCL), KICK -> loop
late:   OUT.out=~, KICK
        WAIT SCL, TRAP on -> loop
"""


def board(src, *rec, **kw):
    b = Board([assemble(src)], **kw)
    b.record(*rec)
    b.sys.start()
    return b


@pytest.mark.parametrize("units", [1, 2, 5])
def test_timeout_length(units):
    b = board(f".pin X 0 uo0\n.timeout {256 * units}\nX.out=1, KICK\nWAIT TMO, X.out=0\nWAIT FALSE", "uo0")
    b.run(256 * units + 50)
    up, down = edges(b.traces["uo0"])
    assert down - up == 256 * units + 1


def test_timeout_starts_at_restart_and_stays_set():
    b = board(".pin X 0 uo0\n.timeout 1\nWAIT TMO, X.out=1\nl: -> l if TMO\nX.out=0\nWAIT FALSE", "uo0")
    b.run(2000)
    e = edges(b.traces["uo0"])
    assert len(e) == 1 and 256 < e[0] < 262 and b.sys.engines[0].enabled


def test_kick_holds_it_off():
    b = board(".pin X 0 uo0\n.timeout 512\n.reg R0 499\nT=R0\nl: WAIT TICK, KICK -> l if TRUE", "uo0")
    for _ in range(5000):
        b.cycle()
        assert not b.sys.engines[0].tmo


def test_off_by_default():
    b = board(".pin X 0 uo0\nWAIT TMO, X.out=1\nWAIT FALSE", "uo0")
    b.run(70_000)
    assert not any(b.traces["uo0"])


def test_clock_low_timeout_traps_a_stalled_row():
    b = board(SMBUS, "uo0", open_drain=("uio0",))
    for level, n in [(1, 100), (0, 500), (1, 500), (0, 900), (1, 300)]:
        b.drive["uio0"] = level
        b.run(n)
    assert not any(b.traces["uo0"])             # slow, but inside the limit
    b.drive["uio0"] = 0
    b.run(1200)
    assert edges(b.traces["uo0"]) and b.traces["uo0"][-1]


def test_watchdog_releases_the_pins_and_stops():
    b = board(HANG.format(timeout="1000 watchdog", wait="FALSE"), "uo1", "uo6")
    e = b.sys.engines[0]
    b.run(2 * 1024 - 5)
    assert e.oe[0] and e.enabled and b.sys.flags(0) == 0
    b.run(15)
    assert e.oe == [0] * 8 and e.out == [0] * 8 and not e.enabled
    assert b.sys.flags(0) == 0x80 and b.traces["uo6"][-1]
    b.run(5000)
    assert not e.enabled and e.oe == [0] * 8
    e.control(run=1, restart=0)                 # a run command alone does not revive it
    b.run(100)
    assert not e.enabled and e.oe == [0] * 8
    e.control(run=1, restart=1)
    b.run(100)
    assert e.enabled and e.oe[0] and b.sys.flags(0) == 0
    b.run(5)
    assert not b.traces["uo6"][-1]


def test_no_watchdog_no_stop():
    b = board(HANG.format(timeout="1000", wait="FALSE"), "uo1")
    b.run(20_000)
    assert b.sys.engines[0].enabled and b.sys.engines[0].oe[0]


def test_watchdog_of_one_engine_leaves_the_other():
    progs = [assemble(HANG.format(timeout="256 watchdog", wait="FALSE").replace(".irq", ";")),
             assemble(".pin X 0 uo3\n.reg R0 9\nT=R0\nl: WAIT TICK, X.out=~ -> l")]
    b = Board(progs)
    b.record("uo3")
    b.sys.start()
    b.run(3000)
    assert not b.sys.engines[0].enabled and b.sys.engines[1].enabled
    e = edges(b.traces["uo3"])
    assert {y - x for x, y in zip(e, e[1:])} == {10} and e[-1] > 2980


@pytest.mark.parametrize("bad", [".timeout 0", ".timeout watchdog", ".timeout 16776961", ".timeout 100 dog"])
def test_directive_errors(bad):
    with pytest.raises(AsmError):
        assemble(bad + "\nWAIT FALSE")


def test_directive_rounds_up():
    c = assemble(".set MS 60000\n.timeout 35 * MS watchdog\nKICK").config
    assert c.timeout == -(-35 * 60000 // 256) and c.watchdog
    assert assemble(".timeout 16776960\nKICK").config.timeout == 0xFFFF
    assert isa.decode(assemble("KICK").words[0])["dp_a"] == isa.CTL_KICK

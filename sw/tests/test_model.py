"""Unit tests of the execution semantics in docs/arch/isa.md sections 5-8."""

import pytest

from sw.asm import isa
from sw.asm.asm import AsmError, assemble
from sw.asm.model import System
from sw.tests.harness import Board, edges


def run(src, cycles, setup=None, **defines):
    b = Board([assemble(src, defines)])
    b.record("uo0", "uo1")
    b.sys.start()
    if setup:
        setup(b)
    b.run(cycles)
    return b


def test_start_costs_one_fetch_cycle():
    s = System([assemble(".pin X 0 uo0\nX.out=1\nWAIT FALSE")])
    s.start()
    s.step()
    assert s.uo_out() & 1 == 0
    s.step()
    assert s.uo_out() & 1 == 1


def test_tick_period_is_n_plus_one():
    b = run(".pin X 0 uo0\n.reg R0 9\nT=R0\nl: WAIT TICK, X.out=~ -> l", 200)
    e = edges(b.traces["uo0"])
    assert {b2 - a for a, b2 in zip(e, e[1:])} == {10}


def test_half_load_then_full_periods():
    b = run(".pin X 0 uo0\n.reg R0 9\nT=R0\nT=half, X.out=1\nWAIT TICK, X.out=0\nWAIT TICK, X.out=1\nWAIT FALSE", 60)
    e = edges(b.traces["uo0"])
    assert e[1] - e[0] == 5 and e[2] - e[1] == 10


def test_predicates_read_pre_state():
    src = """
.pin X 0 uo0
        ACC set -> yes if ACC       ; own-row write is invisible: falls through
        X.out=0 -> done
yes:    X.out=1
done:   WAIT FALSE
"""
    b = run(src, 10)
    assert b.traces["uo0"][-1] == 0


def test_slot_b_wins():
    b = run(".pin X 0 uo0\nX.out=1, X.out=0\nWAIT FALSE", 10)
    assert b.traces["uo0"][-1] == 0


def test_stall_then_actions_in_release_cycle():
    src = ".pin X 0 uo0\n.pin IN 1 ui0\nWAIT IN, X.out=1\nWAIT FALSE"
    b = Board([assemble(src)])
    b.record("uo0")
    b.sys.start()
    b.drive["ui0"] = 0
    b.run(20)
    assert b.traces["uo0"][-1] == 0
    t0 = b.t
    b.drive["ui0"] = 1
    b.run(10)
    first = b.traces["uo0"].index(1)
    assert first - t0 == 3  # sync (2) + registered output (1)


def test_trap_preempts_and_suppresses_row():
    src = """
.pin X 0 uo0
.pin Y 1 uo1
.pin IN 2 ui0
.trap IN -> vec
        TRAP on
        WAIT IN, X.out=1                ; would execute in the trap cycle
        WAIT FALSE
vec:    Y.out=1
        WAIT FALSE
"""
    b = Board([assemble(src)])
    b.record("uo0", "uo1")
    b.sys.start()
    b.drive["ui0"] = 0
    b.run(10)
    b.drive["ui0"] = 1
    b.run(10)
    assert b.traces["uo0"][-1] == 0 and b.traces["uo1"][-1] == 1
    assert not b.sys.engines[0].trap_armed


def test_autopull_and_osr_fill():
    src = ".shift out=msb obits=4 fill=1 autopull\nWAIT FALSE"
    s = System([assemble(src)])
    s.start()
    s.step()
    e = s.engines[0]
    assert e.oc == 4 and e.s_bit() == 1
    s.push(0, 0x5)
    s.step()
    assert e.oc == 0 and e.osr == 0xFFF5 and e.s_bit() == 0


def test_lsb_first_osr_reaches_fill_after_width():
    src = ".shift out=lsb obits=3 fill=1\nPULL\nl: SHO -> l if !OSRE\nWAIT FALSE"
    s = System([assemble(src)])
    s.start()
    s.push(0, 0b010)
    seen = []
    for _ in range(8):
        seen.append(s.engines[0].s_bit())
        s.step()
    assert seen[2:7] == [0, 1, 0, 1, 1]


def _crc_program(width, poly, init_set=False):
    return assemble(f"""
.shift out=msb obits=8
.crc width={width} poly={poly} src=out
        ACC {'set' if init_set else 'clr'}
        ACC on
next:   WAIT !TXE, PULL
bit:    SHO -> bit if !OSRL
        -> next
""")


def _crc_of(data, width, poly):
    s = System([_crc_program(width, poly)])
    s.start()
    for b in data:
        while not s.push(0, b):
            s.step()
    for _ in range(40 * len(data) + 20):
        s.step()
    return s.engines[0].crc


def test_crc_check_values():
    msg = b"123456789"
    assert _crc_of(msg, 16, 0x8005) == 0xFEE8  # CRC-16/UMTS
    assert _crc_of(msg, 8, 0x07) == 0xF4       # CRC-8/SMBUS
    assert _crc_of(msg, 15, 0x4599) == 0x059E  # CRC-15/CAN


def _serial_crc(bits, width, poly, init):
    crc = init
    m = (1 << width) - 1
    for x in bits:
        fb = x ^ ((crc >> (width - 1)) & 1)
        crc = (crc << 1) & m
        if fb:
            crc ^= poly
    return crc


def test_usb_crc_residues_match_doc():
    data = [0xC3, 0x01, 0x02, 0x7F, 0x80]
    bits = [(b >> i) & 1 for b in data for i in range(8)]  # USB is LSB first on the wire
    for width, poly, residue in ((16, 0x8005, 0x800D), (5, 0x05, 0x0C)):
        crc = _serial_crc(bits, width, poly, (1 << width) - 1)
        sent = [((crc >> (width - 1 - i)) & 1) ^ 1 for i in range(width)]  # inverted, MSB first
        assert _serial_crc(bits + sent, width, poly, (1 << width) - 1) == residue


def _rows_executed(s, rows, cycles):
    """Pin X latch after every cycle in which one of `rows` executed."""
    out = []
    e = s.engines[0]
    for _ in range(cycles):
        pc0 = e.pc
        s.step()
        if pc0 in rows and e.last["executed"]:
            out.append(e.out[0])
    return out


def test_crc_transmit_with_acc_shift():
    p = assemble("""
.pin X 0 uo0
.shift out=msb obits=8
.crc width=8 poly=0x07 src=out
        ACC clr
        ACC on
        WAIT !TXE, PULL
b:      X.out=S, SHO -> b if !OSRL
        ACC off
c:      X.out=A, ACC shift
        X.out=A, ACC shift
        X.out=A, ACC shift
        X.out=A, ACC shift
        X.out=A, ACC shift
        X.out=A, ACC shift
        X.out=A, ACC shift
        X.out=A, ACC shift
        WAIT FALSE
""")
    s = System([p])
    s.start()
    s.push(0, 0x31)
    rows = {p.labels["b"]} | set(range(p.labels["c"], p.labels["c"] + 8))
    stream = _rows_executed(s, rows, 40)
    crc = _serial_crc([(0x31 >> (7 - i)) & 1 for i in range(8)], 8, 0x07, 0)
    assert stream == [(0x31 >> (7 - k)) & 1 for k in range(8)] + [(crc >> (7 - k)) & 1 for k in range(8)]
    assert s.engines[0].crc == 0


def test_run_length_and_stuff():
    p = assemble("""
.shift out=msb obits=16
.rl src=out mode=ones len=6
        WAIT !TXE, PULL
b:      SHO -> hit if RUN
        -> b if !OSRE
        WAIT FALSE
hit:    STUFF -> b
""")
    s = System([p])
    s.start()
    s.push(0, 0b1111110111111111)
    e = s.engines[0]
    hits = 0
    for _ in range(80):
        pc0 = e.pc
        s.step()
        if pc0 == p.labels["hit"] and e.last["executed"]:
            hits += 1
    assert hits == 2 and e.rl == 2


def test_run_length_equal_mode_and_stuff_flips_last():
    src = """
.shift in=msb ibits=8
.pin IN 0 ui0
.rl src=in mode=equal len=5
        WAIT FALSE
"""
    s = System([assemble(src)])
    e = s.engines[0]
    for x in (0, 0, 0, 0, 0):
        e._rl_feed(x, "in")
    assert e.rl == 5
    e.rl, e.rlb = 1, e.rlb ^ 1
    e._rl_feed(1, "in")
    assert e.rl == 2


def test_timer_capture_measures_pulse_width():
    src = """
.pin IN 0 ui0
.reg R0 0xFFFF
        WAIT rise(IN), T=R0
        WAIT fall(IN), T=cap
        WAIT FALSE
"""
    b = Board([assemble(src)])
    b.sys.start()
    b.drive["ui0"] = 0
    b.run(10)
    b.drive["ui0"] = 1
    b.run(37)
    b.drive["ui0"] = 0
    b.run(10)
    assert b.sys.engines[0].r[5] == 36


def test_resync_recenters_timer():
    src = """
.pin X 0 uo0
.pin IN 1 ui0
.reg R0 99
.resync edge(IN)
        T=R0
l:      WAIT TICK, X.out=~ -> l
"""
    b = Board([assemble(src)])
    b.record("uo0")
    b.sys.start()
    b.drive["ui0"] = 0
    b.run(130)
    b.drive["ui0"] = 1
    t_edge = b.t
    b.run(200)
    e = [x for x in edges(b.traces["uo0"]) if x > t_edge]
    assert e[0] - t_edge == 2 + 50 + 1  # sync, half period (49 + 1), registered output


def test_stability_filter_rejects_short_pulses():
    src = ".pin IN 0 ui0 filter=4\n.pin X 1 uo0\nl: WAIT rise(IN), X.out=~ -> l"
    b = Board([assemble(src)])
    b.record("uo0")
    b.sys.start()
    b.drive["ui0"] = 0
    b.run(20)
    for width in (1, 2, 3):
        b.drive["ui0"] = 1
        b.run(width)
        b.drive["ui0"] = 0
        b.run(10)
    assert 1 not in b.traces["uo0"]
    b.drive["ui0"] = 1
    b.run(12)
    assert b.traces["uo0"][-1] == 1


def test_sig_between_engines():
    a = assemble(".reg R0 20\nT=R0\nWAIT TICK, SIG set 2\nWAIT FALSE")
    c = assemble(".pin X 0 uo0\nWAIT SIG2, X.out=1\nWAIT FALSE")
    s = System([a, c])
    s.start()
    for _ in range(20):
        s.step()
    assert s.uo_out() & 1 == 0
    for _ in range(5):
        s.step()
    assert s.uo_out() & 1 == 1 and s.sig == 0b100


def test_lut_slot_combines_two_pins():
    src = """
.pin A 0 ui0
.pin B 1 ui1
.pin X 2 uo0
.lut C1 fall(A) B 0b1000
        WAIT C1, X.out=1
        WAIT FALSE
"""
    b = Board([assemble(src)])
    b.record("uo0")
    b.sys.start()
    b.drive["ui0"], b.drive["ui1"] = 1, 0
    b.run(10)
    b.drive["ui0"] = 0          # fall with B low: no match
    b.run(10)
    b.drive["ui0"], b.drive["ui1"] = 1, 1
    b.run(10)
    assert b.traces["uo0"][-1] == 0
    b.drive["ui0"] = 0          # fall with B high: match
    b.run(10)
    assert b.traces["uo0"][-1] == 1


def test_match_with_immediate_mask_and_dec_zero():
    src = """
.shift in=msb ibits=8
.reg R0 0x84
.reg R1 2
        MOV ISR, #0x85
        MATCH R0, #0xFE
        WAIT FALSE
"""
    s = System([assemble(src)])
    s.start()
    for _ in range(5):
        s.step()
    assert s.engines[0].z == 1
    s2 = System([assemble(".reg R1 2\nDEC R1\nDEC R1\nWAIT FALSE")])
    s2.start()
    for _ in range(4):
        s2.step()
    assert s2.engines[0].r[1] == 0 and s2.engines[0].z == 1


def test_pull_on_empty_sets_underflow_and_push_on_full_sets_overflow():
    s = System([assemble("PULL\nl: PUSH -> l")])
    s.start()
    for _ in range(10):
        s.step()
    e = s.engines[0]
    assert e.hw_flags["tx_underflow"] == 1
    assert len(e.rxf) == isa.FIFO_DEPTH and e.hw_flags["rx_overflow"] == 1


@pytest.mark.parametrize("start,n", [(5, 8), (250, 127), (3, -3), (3, -4), (0xFFFF, 1), (0, -128), (127, -127),
                                     (128, -128), (0, 0), (7, 0), (0xFF80, 127), (0xFF81, 127), (1, -1), (0xFFF8, 8)])
def test_add_signed_immediate(start, n):
    src = f".pin X 0 uo0\n.reg R2 {start}\nADD R2, #{n} -> z if Z\nl: WAIT Z, X.out=1\nz: WAIT FALSE"
    b = run(src, 10)
    want = (start + n) & 0xFFFF
    assert b.sys.engines[0].r[2] == want and b.traces["uo0"][-1] == (want == 0)


def test_add_range_and_operand_errors():
    for bad in ("ADD R0, #128", "ADD R0, #-129", "ADD R0, R1", "ADD R0"):
        with pytest.raises(AsmError):
            assemble(bad)

import pytest

from sw.tests.harness import (Board, HostDrain, HostFeeder, I2cControllerPeer, I2cTargetPeer, edges,
                              program)

SDA, SCL = "uio0", "uio1"
START, STOP = 1 << 10, 1 << 9

# Cycle counts at 60 MHz: tLOW, tHIGH, tSU;DAT, tSU/tHD;STA and tSU;STO minima, minimum period.
SPEC = {
    400: dict(tlow=78, thigh=36, tsu_dat=6, tsta=36, tsto=36, period=150),
    100: dict(tlow=282, thigh=240, tsu_dat=15, tsta=282, tsto=240, period=600),
}
CTRL_TIMING = {400: dict(T_LOW_HALF=39, T_HIGH=66), 100: dict(T_LOW_HALF=149, T_HIGH=297)}


def wr(byte, start=False):
    return (START if start else 0) | (byte << 1) | 1


def rd(nack):
    return (0xFF << 1) | nack


# ------------------------------------------------------------ chip as controller


def ctrl_board(khz, peer, cmds, rise=3):
    b = Board([program("i2c_ctrl.s", **CTRL_TIMING[khz])], open_drain=(SDA, SCL), rise=rise)
    b.record(SDA, SCL)
    b.add(peer)
    b.sys.start()
    feeder = b.add(HostFeeder(0, cmds))
    drain = b.add(HostDrain(0))
    return b, feeder, drain


def run_until_idle(b, feeder, limit=400000):
    e = b.sys.engines[0]
    b.run(until=lambda: not feeder.words and not e.txf and e.pc == 1, limit=limit)
    b.run(400)


def check_timing(b, khz):
    spec = SPEC[khz]
    sda, scl = b.traces[SDA], b.traces[SCL]
    se, de = edges(scl), edges(sda)
    lows = [y - x for x, y in zip(se, se[1:]) if scl[x] == 0]
    highs = [y - x for x, y in zip(se, se[1:]) if scl[x] == 1 and y - x < 5000]
    periods = [y - x for x, y in zip(se, se[2:]) if scl[x] == 0]
    assert min(lows) >= spec["tlow"], min(lows)
    assert min(highs) >= spec["thigh"], min(highs)
    assert min(periods) >= spec["period"], min(periods)
    rises = [x for x in se if scl[x] == 1]
    for d in de:
        if scl[d] == 0:
            nxt = next(r for r in rises if r > d)
            assert nxt - d >= spec["tsu_dat"], (d, nxt)
        else:
            earlier = [r for r in rises if r < d]
            if sda[d] == 0:  # START: SDA falls while SCL high
                fall = next(x for x in se if x > d)
                if earlier:
                    assert d - earlier[-1] >= spec["tsta"]
                assert fall - d >= spec["tsta"]
            else:  # STOP
                assert d - earlier[-1] >= spec["tsto"]


@pytest.mark.parametrize("khz", [400, 100])
def test_controller_write_then_repeated_start_read(khz):
    peer = I2cTargetPeer(0x50, read_data=[0x9C, 0x11])
    cmds = [wr(0xA0, start=True), wr(0x12), wr(0xA1, start=True), rd(0), rd(1), STOP]
    b, feeder, drain = ctrl_board(khz, peer, cmds)
    run_until_idle(b, feeder)
    assert drain.words == [0xA0 << 1, 0x12 << 1, 0xA1 << 1, (0x9C << 1) | 0, (0x11 << 1) | 1]
    assert peer.written == [0x12]
    assert peer.master_acks == [0, 1]
    assert [x if isinstance(x, str) else x[0] for x in peer.events] == ["start", "addr", "start", "addr", "stop"]
    check_timing(b, khz)


def test_controller_address_nack_is_reported():
    peer = I2cTargetPeer(0x50)
    b, feeder, drain = ctrl_board(400, peer, [wr(0x42 << 1, start=True), STOP])
    run_until_idle(b, feeder)
    assert drain.words == [((0x42 << 1) << 1) | 1]
    assert peer.events[-1] == "stop"


def test_controller_waits_for_clock_stretching():
    peer = I2cTargetPeer(0x50, stretch=400)
    cmds = [wr(0xA0, start=True), wr(0x01), wr(0x02), STOP]
    b, feeder, drain = ctrl_board(400, peer, cmds)
    run_until_idle(b, feeder)
    assert drain.words == [0xA0 << 1, 0x01 << 1, 0x02 << 1]
    assert peer.written == [0x01, 0x02]
    scl = b.traces[SCL]
    se = edges(scl)
    lows = [y - x for x, y in zip(se, se[1:]) if scl[x] == 0]
    assert max(lows) > 400
    check_timing(b, 400)


# ------------------------------------------------------------ chip as target


def tgt_board(ops, tx=(), khz=400, thd=0, rise=3, tx_delay=0):
    b = Board([program("i2c_tgt.s")], open_drain=(SDA, SCL), rise=rise)
    b.record(SCL)
    b.sys.start()
    b.run(20)
    b.add(HostFeeder(0, tx, delay=tx_delay))
    drain = b.add(HostDrain(0))
    t = {400: dict(tlow=80, thigh=70), 100: dict(tlow=300, thigh=300)}[khz]
    peer = b.add(I2cControllerPeer(ops, thd=thd, **t))
    return b, peer, drain


def finish(b, peer):
    b.run(until=lambda: peer.done, limit=400000)
    b.run(50)


ADDR = 0x42


@pytest.mark.parametrize("khz", [400, 100])
@pytest.mark.parametrize("thd", [0, 10])
def test_target_write_and_read(khz, thd):
    ops = [("start",), ("write", ADDR << 1), ("write", 0x3C), ("write", 0xF0),
           ("start",), ("write", (ADDR << 1) | 1), ("read", 0), ("read", 1), ("stop",)]
    b, peer, drain = tgt_board(ops, tx=[0x77, 0x88], khz=khz, thd=thd)
    finish(b, peer)
    assert peer.results == [("ack", 0)] * 4 + [("data", 0x77), ("data", 0x88)]
    assert drain.words == [ADDR << 1, 0x3C, 0xF0, (ADDR << 1) | 1]
    assert b.sys.engines[0].pc == 1  # parked after STOP


def test_target_ignores_other_addresses():
    ops = [("start",), ("write", 0x90), ("write", 0x55), ("stop",),
           ("start",), ("write", ADDR << 1), ("write", 0x66), ("stop",)]
    b, peer, drain = tgt_board(ops)
    finish(b, peer)
    assert peer.results == [("ack", 1), ("ack", 1), ("ack", 0), ("ack", 0)]
    assert drain.words == [ADDR << 1, 0x66]


def test_target_stop_mid_byte_then_new_transaction():
    ops = [("start",), ("write", ADDR << 1), ("bits", [1, 0, 1]), ("stop",),
           ("start",), ("write", ADDR << 1), ("write", 0x99), ("stop",)]
    b, peer, drain = tgt_board(ops)
    finish(b, peer)
    assert peer.results == [("ack", 0)] * 3
    assert drain.words == [ADDR << 1, ADDR << 1, 0x99]


def test_target_repeated_start_mid_byte():
    ops = [("start",), ("write", ADDR << 1), ("bits", [0, 1]), ("start",),
           ("write", ADDR << 1), ("write", 0x5A), ("stop",)]
    b, peer, drain = tgt_board(ops)
    finish(b, peer)
    assert peer.results == [("ack", 0)] * 3
    assert drain.words == [ADDR << 1, ADDR << 1, 0x5A]


def test_target_stretches_scl_until_host_supplies_read_data():
    ops = [("start",), ("write", (ADDR << 1) | 1), ("read", 1), ("stop",)]
    b, peer, drain = tgt_board(ops, tx=[0xA6], tx_delay=5000)
    finish(b, peer)
    assert peer.results == [("ack", 0), ("data", 0xA6)]
    scl = b.traces[SCL]
    se = edges(scl)
    assert max(y - x for x, y in zip(se, se[1:]) if scl[x] == 0) > 3000

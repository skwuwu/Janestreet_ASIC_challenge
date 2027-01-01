# SPDX-License-Identifier: Apache-2.0
"""Chip-level tests. In RTL simulation the golden model runs in lockstep and
every cycle's pad outputs must match it; at gate level only the end-to-end
protocol results are checked."""

import os
import random

import cocotb

from sw.asm.asm import assemble
from sw.tests.harness import (PROGRAMS, CanBus, CanNodePeer, I2cControllerPeer, I2cTargetPeer,
                              JTAG_USER, JtagChainPeer, JtagTap, jtag_bits,
                              OneWireDevicePeer, Ps2DevicePeer, can_host_words, ps2_word,
                              SpiControllerPeer, SpiTargetPeer, SwdTargetPeer, UartSource, program,
                              uart_decode, USB_DATA0, USB_DATA1, USB_IN, UsbLsPeer, usb_data,
                              usb_host_words, usb_pid, usb_token, ws2812_decode,
                              LinBus, LinNode, MdioPhyPeer, DaliBus, I2sCodec, RffeDevice, SentSensor, sent_crc, I3cBus, I3cTarget, NorFlashPeer, SdCardPeer, SdNativeCard, lin_checksum, lin_pid,
                              UsbHostPeer, UsbMcu, USB_DEVICE_DESC, USB_NAK, SmbusHost, SmbusTargetPeer, WiredAnd, smbus_pec,
                              CanRefNode, can_safe_events, can_safe_words, modbus_crc, modbus_wave, uart_8e1)
from sw.tests import test_can_safe, test_dali, test_i2s, test_i3c, test_rffe, test_sent, test_lin, test_mdio, test_modbus, test_qspi_flash, test_qspi_read, test_sd, test_sd_native, test_smbus, test_usb_dev
from sw.tests.test_swd import CONNECT, decode_read, request
from sw.tests.test_buffer import CRC5_POLYS, CRC_BANKS_RX, crc_banks
from sw.tests.test_usb import rx_words
from sw.tests.test_timeout import HANG
from sw.tests.test_jtag import RESET_TO_IDLE, dr_scan, ir_scan
from fuzz import HOST_PINS, HostChaos, PadNoise, check_state, fill_buffer, random_case
from sw.asm import isa
from tre_tb import SUITE_COVERAGE, Coverage, HostAgent, JitterSpiHost, ebase, make_board, read_regs, words_from, write_regs

GL = os.environ.get("GATES") == "yes"
DATA = [0x55, 0xA3, 0x00, 0xFF]


@cocotb.test()
async def test_host_registers(dut):
    b = await make_board(dut, [program("uart_tx.s")])
    rx = await b.host_do(read_regs(0x00, 1))
    assert words_from(rx, 2) == [0x5452]
    vals = [0x1234, 0x0F0F, 0xA55A]
    await b.host_do(write_regs(ebase(1) + 0x13, vals))
    rx = await b.host_do(read_regs(ebase(1) + 0x13, 3))
    assert words_from(rx, 2) == vals
    await b.host_do(write_regs(0x08, [0x35]))
    rx = await b.host_do(read_regs(0x08, 1))
    assert words_from(rx, 2) == [0x35]


@cocotb.test()
async def test_uart_tx(dut):
    b = await make_board(dut, [program("uart_tx.s", BIT_DIV=19)])
    await b.load_all()
    await b.start()
    b.record("uo0")
    agent = b.add(HostAgent(b.host))
    agent.feed(0, DATA)
    await b.run(until=lambda: not agent.pending, limit=200_000)
    await b.run(20 * 11 * 3)
    frames = uart_decode(b.traces["uo0"], 20)
    assert [f[0] for f in frames] == DATA and all(f[1] for f in frames)


@cocotb.test(skip=GL)
async def test_uart_rx(dut):
    b = await make_board(dut, [program("uart_rx.s", BIT_DIV=39)])
    await b.load_all()
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    src = b.add(UartSource("ui0", 40, DATA + [("raw", [(0, 1)] + [(0, 1)] * 8 + [(0, 1), (1, 3)])]))
    await b.run(until=lambda: src.done, limit=200_000)
    await b.run(1500)
    assert agent.drains[0] == [0x100 | d for d in DATA] + [0x000]


@cocotb.test(skip=GL)
async def test_spi_controller_modes(dut):
    tx, peer_tx = [0xA5, 0x3C, 0x7E], [0xC3, 0x5A, 0x81]
    for mode in range(4):
        b = await make_board(dut, [program(f"spi_ctrl_cpha{mode & 1}.s", CPOL=mode >> 1, HALF_DIV=5)])
        await b.load_all()
        peer = b.add(SpiTargetPeer(mode, peer_tx))
        # restart stopped, preload the TX FIFO, then run: one frame for all bytes
        await b.host_do([0x04, 0x00, 0x01])
        await b.host_do([0x10] + [v for w in tx for v in (0, w)])
        await b.host_do([0x04, 0x01, 0x00])
        agent = b.add(HostAgent(b.host))
        agent.drain(0)
        await b.run(until=lambda: len(agent.drains[0]) == len(tx), limit=200_000)
        assert peer.frames == [tx], (mode, peer.frames)
        assert agent.drains[0] == peer_tx, (mode, agent.drains[0])
        assert peer.sck_idle_violations == 0


@cocotb.test(skip=GL)
async def test_spi_target_modes(dut):
    for mode in (0, 3):
        b = await make_board(dut, [program(f"spi_tgt_cpha{mode & 1}.s")])
        await b.load_all()
        await b.start()
        await b.host_do([0x10] + [0x00, 0xC3, 0x00, 0x5A])
        agent = b.add(HostAgent(b.host))
        agent.drain(0)
        peer = b.add(SpiControllerPeer(mode, [[0xA5, 0x3C]], 8))
        await b.run(until=lambda: peer.done, limit=200_000)
        await b.run(until=lambda: len(agent.drains[0]) == 2, limit=50_000)
        assert agent.drains[0] == [0xA5, 0x3C]
        assert peer.rx == [[0xC3, 0x5A]]


START, STOP = 1 << 10, 1 << 9


@cocotb.test(skip=GL)
async def test_i2c_controller(dut):
    b = await make_board(dut, [program("i2c_ctrl.s")], open_drain=("uio0", "uio1"), rise=3)
    await b.load_all()
    peer = b.add(I2cTargetPeer(0x50, read_data=[0x9C]))
    await b.start()
    agent = b.add(HostAgent(b.host))
    cmds = [START | (0xA0 << 1) | 1, (0x12 << 1) | 1, START | (0xA1 << 1) | 1, (0xFF << 1) | 1, STOP]
    agent.feed(0, cmds)
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 4, limit=400_000)
    await b.run(800)
    assert agent.drains[0] == [0xA0 << 1, 0x12 << 1, 0xA1 << 1, (0x9C << 1) | 1]
    assert peer.written == [0x12]
    assert peer.events[-1] == "stop"


@cocotb.test(skip=GL)
async def test_i2c_target(dut):
    b = await make_board(dut, [program("i2c_tgt.s")], open_drain=("uio0", "uio1"), rise=3)
    await b.load_all()
    await b.start()
    await b.host_do([0x10, 0x00, 0x77])
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    ops = [("start",), ("write", 0x90), ("write", 0x55), ("stop",),
           ("start",), ("write", 0x42 << 1), ("write", 0x3C), ("bits", [1, 0]),
           ("start",), ("write", (0x42 << 1) | 1), ("read", 1), ("stop",)]
    peer = b.add(I2cControllerPeer(ops, tlow=80, thigh=70))
    await b.run(until=lambda: peer.done, limit=400_000)
    await b.run(until=lambda: len(agent.drains[0]) == 3, limit=50_000)
    assert peer.results == [("ack", 1), ("ack", 1), ("ack", 0), ("ack", 0), ("ack", 0), ("data", 0x77)]
    assert agent.drains[0] == [0x42 << 1, 0x3C, (0x42 << 1) | 1]


@cocotb.test(skip=GL)
async def test_smbus_controller(dut):
    """Block write and read with PEC, a wrong PEC, a NACK, and a target that holds the clock."""
    sm, A, limit = test_smbus, test_smbus.A, 20480
    b = await make_board(dut, [program("smbus_ctrl.s", TIMEOUT=limit, **sm.TIMING[400])],
                         open_drain=("uio0", "uio1"), rise=3)
    await b.load_all()
    good = sm.reply(0x99, [2, 0x5A, 0xC3])
    t = b.add(SmbusTargetPeer(A, good + good[:-1] + [good[-1] ^ 1]))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    rd, wr = sm.read(0x99, 0, block=True), sm.write([0x22, 1, 0xEE])
    other = sm.write([1], addr=0x21)
    agent.feed(0, wr + rd + rd + other)
    data = sm.got([2, 0x5A, 0xC3])
    want = [sm.OK] + data + [sm.OK] + data + [sm.BADPEC, rd[-1], sm.NACK, other[0]]
    await b.run(until=lambda: len(agent.drains[0]) >= len(want), limit=200_000)
    assert agent.drains[0] == want
    assert t.written[:4] == [0x22, 1, 0xEE, smbus_pec([A << 1, 0x22, 1, 0xEE])]
    t.count, t.hang_at, t.hang = 0, 1, 2 * limit
    agent.feed(0, wr)
    await b.run(until=lambda: len(agent.drains[0]) >= len(want) + 2, limit=100_000)
    assert agent.drains[0][-2:] == [sm.STUCK, wr[1]]


@cocotb.test(skip=GL)
async def test_smbus_arbitration(dut):
    sm, A = test_smbus, test_smbus.A
    b = await make_board(dut, [program("smbus_ctrl.s", **sm.TIMING[400])], open_drain=("uio0", "uio1"), rise=3)
    await b.load_all()
    t = SmbusTargetPeer(A)
    r = sm.Rival([("start",), ("write", A << 1), ("write", 0x0F), ("stop",)], tlow=90, thigh=70)
    b.add(WiredAnd(t, r))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    mine = sm.write([0x10])
    agent.feed(0, mine + mine)
    await b.run(until=lambda: len(agent.drains[0]) >= 3, limit=100_000)
    assert agent.drains[0] == [sm.LOST, mine[1], sm.OK]
    assert r.results == [0, 0] and t.written == [0x0F, 0x10, smbus_pec([A << 1, 0x10])]


class SmbusAgentHost(SmbusHost):
    """SmbusHost whose words travel through the SPI host interface."""

    class Port:
        def __init__(self, agent):
            self.agent, self.seen, self.sys = agent, 0, self

        def pop(self, e):
            got = self.agent.drains[e]
            self.seen += self.seen < len(got)
            return got[self.seen - 1] if self.seen > self.last else None

        def push(self, e, word):
            self.agent.feed(e, [word])
            return True

    def attach(self, agent):
        self.port = SmbusAgentHost.Port(agent)
        return self

    def tick(self):
        self.port.last = self.port.seen
        self.board = self.port
        super().tick()


@cocotb.test(skip=GL)
async def test_smbus_target(dut):
    """Write with a good and a bad PEC, read with PEC, then the clock stops mid-byte."""
    sm, ME, pec = test_smbus, test_smbus.ME, test_smbus.pec
    b = await make_board(dut, [program("smbus_tgt.s", TIMEOUT=20480)], open_drain=("uio0", "uio1"), rise=3)
    await b.load_all()
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    b.add(SmbusAgentHost(sm.COMMANDS, [sm.last([0x34, 0x12])]).attach(agent))
    good = pec(ME, 0x21, 0xCD, 0xAB)
    p = b.add(I2cControllerPeer(sm.seq(
        "S", ME, 0x21, 0xCD, 0xAB, good, "P", "S", ME, 0x21, 0xCD, 0xAB, good ^ 0x10, "P",
        "S", ME, 0x8B, "S", ME | 1, ("read", 0), ("read", 0), ("read", 1), "P",
        "S", ME, ("bits", [0, 0, 1])), tlow=150, thigh=100))
    n = 5 + 5 + 4 + 2
    await b.run(until=lambda: p.done and len(agent.drains[0]) >= n, limit=300_000)
    addr = 0x100 | ME
    assert agent.drains[0] == [addr, 0x221, 0x2CD, 0x2AB, 0, addr, 0x221, 0x2CD, 0x2AB, 1,
                               addr, 0x28B, addr | 1, 0, addr, 8]
    assert [v for _, v in p.results] == [0] * 5 + [0, 0, 0, 0, 1] + [0] * 3 + [
        0x34, 0x12, pec(ME, 0x8B, ME | 1, 0x34, 0x12)] + [0]


@cocotb.test(skip=GL)
async def test_two_engines_uart_loopback(dut):
    with open(f"{PROGRAMS}/uart_rx.s") as fh:
        rx_src = fh.read().replace(".pin RX 0 ui0", ".pin RX 0 uo0 in")
    b = await make_board(dut, [program("uart_tx.s", BIT_DIV=29), assemble(rx_src, {"BIT_DIV": 29})])
    await b.load_all()
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, DATA)
    agent.drain(1)
    await b.run(until=lambda: len(agent.drains[1]) == len(DATA), limit=400_000)
    assert agent.drains[1] == [0x100 | d for d in DATA]



@cocotb.test(skip=GL)
async def test_onewire(dut):
    us = 10  # time constants scaled down 6x to keep the simulation short
    rom = [0x28, 0xA2, 0x5B]
    b = await make_board(dut, [program("onewire_ctrl.s", US=us)], open_drain=("uio0",), rise=5)
    await b.load_all()
    peer = b.add(OneWireDevicePeer(read_data=rom, cmd_bytes=1, us=us))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, [1, 0x33 << 1] + [0xFF << 1] * 3)
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 5, limit=400_000)
    assert agent.drains[0] == [0, 0x33] + rom
    assert peer.received == [[0x33]] and peer.violations == []


@cocotb.test(skip=GL)
async def test_ws2812(dut):
    grb = [0xA5, 0x00, 0xFF]
    b = await make_board(dut, [program("ws2812_tx.s")])
    await b.load_all()
    await b.start()
    b.record("uo0")
    agent = b.add(HostAgent(b.host))
    agent.feed(0, grb)
    await b.run(until=lambda: not agent.pending, limit=200_000)
    await b.run(20_000)     # the queued bytes, then more than the 280 us latch time
    assert ws2812_decode(b.traces["uo0"]) == [grb]


@cocotb.test(skip=GL)
async def test_ps2_rx(dut):
    # Clock and timeout scaled down to keep the simulation short. The clock stops
    # inside the second frame, and the third must still arrive intact.
    b = await make_board(dut, [program("ps2_rx.s", TIMEOUT=1200)], open_drain=("uio0", "uio1"), rise=5)
    await b.load_all()
    peer = b.add(Ps2DevicePeer([0x1C, (0xF0, 6), 0x5A], half=300, gap=2400, glitch=2))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    await b.run(until=lambda: peer.done, limit=200_000)
    await b.run(until=lambda: len(agent.drains[0]) >= 2, limit=50_000)
    assert agent.drains[0] == [ps2_word(0x1C), ps2_word(0x5A)]



@cocotb.test(skip=GL)
async def test_can_confinement(dut):
    """Both directions, a CRC error, a disturbed frame that is repeated, an extended frame."""
    bit = test_can_safe.BIT
    b = await make_board(dut, [program("can_safe.s", BIT=bit)])
    await b.load_all()
    peer = CanRefNode(bit, spoil=1)
    bus = b.add(test_can_safe.Bus([peer]))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    ev = lambda k: [x for x in can_safe_events(agent.drains[0]) if x[0] == k]
    await b.run(15 * bit)                                   # the chip has joined the bus
    peer.queue += [(0x222, [0x5A], False), (0x1ABCDE5F, [0x11], True)]
    await b.run(until=lambda: len(ev("rx")) == 2, limit=200_000)
    bus.force.append((b.t + 100 * bit, 3 * bit, 1))
    bus.force.append((b.t + 40 * bit, 8 * bit, 0))
    agent.feed(0, can_safe_words(0, 0x7FF, [0xF0]))         # four words: one host transaction
    await b.run(until=lambda: ev("sent"), limit=200_000)
    await b.run(bit * 130)
    assert ev("rx") == [("rx", 0x222, [0x5A], False), ("rx", 0x1ABCDE5F, [0x11], True)]
    assert ev("err")[0][1] == 6 and peer.received == [(0x7FF, [0xF0], False)]


@cocotb.test(skip=GL)
async def test_mdio_ctrl(dut):
    b = await make_board(dut, [program("mdio_ctrl.s")])
    b.pulls = {"uio0": 1}
    await b.load_all()
    phy = b.add(MdioPhyPeer(5, {2: 0x2000}))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, [test_mdio.hdr(2, 5, 2), test_mdio.hdr(1, 5, 4), 0x01E1, test_mdio.hdr(2, 5, 4)])
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 2, limit=200_000)
    assert agent.drains[0] == [0x2000, 0x01E1] and phy.writes == [(4, 0x01E1)] and phy.errors == []


@cocotb.test(skip=GL)
async def test_lin_ctrl(dut):
    pid = lin_pid(0x12)
    resp = [0x55, 0x00, lin_checksum([0x55, 0x00], pid)]
    b = await make_board(dut, [program("lin_ctrl.s", BIT=200, TOUT=4000)])
    await b.load_all()
    node = LinNode(200, {pid: resp})
    b.add(LinBus([node], delay=30))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, [test_lin.BRK | test_lin.RCV | pid])
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 4, limit=200_000)
    assert agent.drains[0] == [0x100 | d for d in resp] + [0xFFFF]


@cocotb.test(skip=GL)
async def test_lin_resp(dut):
    pid = lin_pid(0x21)
    data = [0xA5, 0x00, lin_checksum([0xA5, 0x00], pid)]
    b = await make_board(dut, [program("lin_resp.s", BIT=200, TOUT=4000)])
    await b.load_all()
    node = LinNode(210, script=test_lin.header(pid), start=1 << 60)
    b.add(LinBus([node]))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, test_lin.table({0x10: [1, 2], 0x21: data}))
    agent.drain(0)
    await b.run(until=lambda: not agent.pending, limit=200_000)
    await b.run(1000)
    node.start = 0
    await b.run(210 * 85)
    assert node.frames == [[(0x55, True), (pid, True)] + [(d, True) for d in data]]
    assert agent.drains[0] == [0xFF00 | pid]


@cocotb.test(skip=GL)
async def test_dmx512(dut):
    slots = [0x00, 0xFF, 0x01]
    b = await make_board(dut, [program("dmx512_tx.s")])
    await b.load_all()
    await b.start()
    b.record("uo0")
    agent = b.add(HostAgent(b.host))
    agent.feed(0, [0x100 | slots[0]] + slots[1:])
    await b.run(5760 + 780 + 2645 * 4)
    assert [f[0] for f in uart_decode(b.traces["uo0"], 240) if f[1]] == slots


@cocotb.test(skip=GL)
async def test_modbus_rtu(dut):
    req, bit = test_modbus.REQ, 100
    b = await make_board(dut, [program("modbus_rtu.s", BIT=bit)])
    await b.load_all()
    bad = modbus_wave(req, bad_parity=2)
    line = b.add(test_modbus.Line([modbus_wave(req), bad], bit))
    await b.start()
    b.record("uo0")
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    await b.run(until=lambda: line.done, limit=200_000)
    agent.feed(0, [0x01, 0xFE | test_modbus.LAST])
    await b.run(bit * 11 * 10)
    good = [test_modbus.word(d) for d in req + modbus_crc(req)]
    flip = list(good)
    flip[2] ^= 1 << 8
    assert agent.drains[0] == good + [0xFFFF] + flip + [0xFFFE]
    assert [f[:3] for f in uart_8e1(b.traces["uo0"], bit)] == [
        (d, True, True) for d in [0x01, 0xFE] + modbus_crc([0x01, 0xFE])]


@cocotb.test(skip=GL)
async def test_sd_spi(dut):
    c, block = test_sd.cmd, test_sd.BLOCK
    b = await make_board(dut, [program("sd_spi.s", HALF=4)])
    await b.load_all()
    card = b.add(SdCardPeer(init=1))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, [0] + c(0) + c(8, 0x1AA, test_sd.LONG) + c(55) + c(41, 1 << 30)
               + c(24, 7, test_sd.WR) + block + c(17, 7, test_sd.RD))
    agent.drain(0)
    want = [1, 1, 0, 0x1AA, 1, 0, 0, 5, 0] + block + [1]
    await b.run(until=lambda: len(agent.drains[0]) == len(want), limit=1_000_000)
    assert agent.drains[0] == want and card.mem[7] == test_sd.as_bytes(block)


@cocotb.test(skip=GL)
async def test_swd(dut):
    b = await make_board(dut, [program("swd_host.s", HALF=2)])
    await b.load_all()
    peer = b.add(SwdTargetPeer(wait=1))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, CONNECT + request(0, 1, 0x0) + request(1, 0, 0x4, 0xDEADBEEF) + request(1, 1, 0x4))
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 5, limit=400_000)
    w = agent.drains[0]
    assert w[0] == 0b010 and w[1] == 0b001
    assert decode_read(w[2:]) == (0b001, 0xDEADBEEF, 0)
    assert peer.writes == [("ap", 0x4, 0xDEADBEEF)] and peer.errors == []



@cocotb.test(skip=GL)
async def test_can(dut):
    bit = 120   # 500 kbit/s at 60 MHz
    b = await make_board(dut, [program("can_node.s", BIT=bit)])
    await b.load_all()
    await b.start()
    await b.run(12 * bit)                       # the chip joins the bus first
    peer = CanNodePeer(bit, frames=[(0x123, [0xA5, 0x00], False)])
    b.add(CanBus([peer], delay=3))
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    await b.run(until=lambda: peer.sent, limit=400_000)
    agent.feed(0, can_host_words(0x456, [0xFF, 0x0F]))
    await b.run(until=lambda: 0x8001 in agent.drains[0], limit=400_000)
    await b.run(20 * bit)
    assert peer.sent == [(0x123, True)]
    assert agent.drains[0] == [0x123 << 1, 2, 0xA5, 0x00, 0x8021, 0x8001]
    assert peer.received == [(0x456, 0, [0xFF, 0x0F], True)]



@cocotb.test(skip=GL)
async def test_usb(dut):
    """Low-speed USB: an IN token and a data packet out, a data packet back."""
    bit = 40    # 1.5 Mbit/s at 60 MHz
    b = await make_board(dut, [program("usb_ls.s", BIT=bit)])
    b.pulls = {"uio0": 0, "uio1": 1}
    await b.load_all()
    await b.start()
    reply = usb_data(USB_DATA1, [0x12, 0x01, 0x10])
    peer = b.add(UsbLsPeer(bit))
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    agent.feed(0, usb_host_words(usb_token(USB_IN, 1, 0)) +
               usb_host_words([usb_pid(USB_DATA0), 0x80, 0x06, 0x00, 0x01, 0xFF], crc16=True))
    await b.run(until=lambda: agent.drains[0].count(0x8080) == 2, limit=100_000)
    peer.queue.append(reply)
    await b.run(until=lambda: 0x8001 in agent.drains[0], limit=100_000)
    await b.run(5 * bit)
    assert peer.errors == [] and peer.jitter == 0
    assert peer.received == [usb_token(USB_IN, 1, 0), usb_data(USB_DATA0, [0x80, 0x06, 0x00, 0x01, 0xFF])]
    assert agent.drains[0] == [0x8080, 0x8080] + rx_words(reply, 0x8001)



class UsbSpiPort:
    """UsbMcu port through the SPI host interface."""

    def __init__(self, agent):
        self.agent, self.seen = agent, 0

    def pop(self):
        got = self.agent.drains[0]
        if self.seen == len(got):
            return None
        self.seen += 1
        return got[self.seen - 1]

    def write_row(self, row, words):
        self.agent.host.submit([0x40, row] + [x for w in words for x in (w >> 8, w & 0xFF)])

    def set_address_reg(self, value):
        self.agent.host.submit(write_regs(ebase(0) + 0x16, [value]))


@cocotb.test(skip=GL)
async def test_usb_device(dut):
    """The engine answers a USB host by itself: a descriptor read, SET_ADDRESS, a corrupted
    packet, a lost ACK, and an interrupt report. The MCU works over SPI."""
    ud = test_usb_dev
    b = await make_board(dut, [program("usb_dev.s")])
    b.pulls = {"uio0": 0, "uio1": 1}
    await b.load_all()
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    agent.feed(0, [0] * 16)
    await b.run(until=lambda: not agent.pending, limit=50_000)
    out = {}

    def script(h):
        yield from h.reset(6)
        out["dev"] = yield from h.control(ud.get_desc(1, 18))
        out["addr"] = yield from h.control(ud.set_address(0x2B))
        yield from h.wait(60)
        h.addr = 0x2B
        out["conf"] = yield from h.control(ud.SET_CONFIG)
        h.corrupt = {h.n_tx: 9}
        out["bad"] = (yield from h.in_(1))[0]
        h.corrupt = {h.n_tx + 1: 2}
        out["rep"] = yield from ud.poll(h, 2)
        out["nak"] = (yield from h.in_(1))[0]
    mcu = b.add(UsbMcu(UsbSpiPort(agent), ud.REPORTS[1:3]))
    host = b.add(UsbHostPeer(40, script))
    await b.run(until=lambda: host.done, limit=600_000)
    await b.run(200)
    assert out == {"dev": USB_DEVICE_DESC, "addr": [], "conf": [], "bad": None, "rep": ud.REPORTS[1:3], "nak": USB_NAK}
    assert host.errors == [] and host.log == [("repeat", 1)] and len(mcu.setups) == 3
    assert 2 <= min(host.answers) and max(host.answers) <= 6.5


@cocotb.test()
async def test_jtag(dut):
    """JTAG: both IDCODEs of a two-TAP chain, then a 40-bit USER register
    written and read back through TAP 0 with TAP 1 in BYPASS."""
    t0, t1 = JtagTap(0x4BA00477), JtagTap(0x06413041)
    b = await make_board(dut, [program("jtag_ctrl.s", HALF=3)])
    await b.load_all()
    await b.start()
    peer = b.add(JtagChainPeer([t0, t1]))
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    value = 0x9E3779B97F
    agent.feed(0, RESET_TO_IDLE + dr_scan(64) +
               ir_scan(8, JTAG_USER << 4 | 0xF) +        # the first bits reach TAP 1: BYPASS; TAP 0: USER
               dr_scan(41, value << 1, cap=False) + dr_scan(41))
    await b.run(until=lambda: len(agent.drains[0]) == 4 + 3, limit=200_000)
    await b.run(50)
    words = agent.drains[0]
    assert peer.errors == [] and peer.max_high == 4
    assert jtag_bits(words[:4], 64) == 0x06413041 | 0x4BA00477 << 32
    assert t0.ir == JTAG_USER and ("dr", JTAG_USER, value) in t0.updates
    assert jtag_bits(words[4:], 41) == value << 1      # TAP 1's bypass bit comes out first


IRQ_ECHO = """
.shift out=msb obits=16 in=msb ibits=16
.irq rx f0 pin=uo6 inv
top:    WAIT !TXE, PULL
        MOV ISR, OSR
        PUSH
        FLAG set 0 -> top
"""


@cocotb.test()
async def test_irq(dut):
    """IRQ on uo6 (active low): RX FIFO not empty or F0, cleared by pop and W1C."""
    prog = assemble(IRQ_ECHO)
    b = await make_board(dut, [prog])
    await b.load_all()
    await b.start()
    await b.run(10)
    irq = lambda: not b.level["uo6"]
    assert not irq()
    status = await b.host_do(read_regs(0x01, 1))
    assert not words_from(status, 2)[0] & 0x200
    await b.host_do([0x10] + [0x12, 0x34])
    await b.run(until=irq, limit=200)
    status = await b.host_do(read_regs(0x01, 1))
    assert words_from(status, 2)[0] & 0x200
    rx = await b.host_do([0x20, 0, 0])
    assert words_from(rx, 1) == [0x1234]
    await b.run(10)
    assert irq()                                # F0 is still set
    await b.host_do(write_regs(ebase(0) + 0x02, [0x01]))
    await b.run(10)
    assert not irq()
    mask = await b.host_do(read_regs(ebase(0) + 0x1B, 1))
    assert words_from(mask, 2) == [0x081]


@cocotb.test()
async def test_watchdog(dut):
    """Firmware that hangs while it holds a bus: the chip lets go, flags it and
    raises the IRQ; only a restart revives the engine. The other engine runs on."""
    b = await make_board(dut, [assemble(HANG.format(timeout="500 watchdog", wait="TMO")),
                               assemble(".pin X 0 uo3\n.reg R0 9\nT=R0\nl: WAIT TICK, X.out=~ -> l")])
    await b.load_all()
    regs = await b.host_do(read_regs(0x17, 2))
    assert words_from(regs, 2) == [2, 0]
    b.record("uo1", "uo3")
    oe = lambda: b.sys.uio_oe & 1
    for _ in range(2):
        await b.start()
        t0 = b.t
        await b.run(until=oe, limit=200)
        assert not b.level["uo6"]
        await b.run(until=lambda: not oe(), limit=1200)
        assert 980 < b.t - t0 < 1060
        await b.run(5)
        assert b.level["uo6"] and not b.level["uo1"]
        ups = [i for i, v in enumerate(b.traces["uo1"]) if v]
        assert 500 < len(ups) % 1000 < 530      # TMO came first and the row after it ran
        await b.host_do([0x04, 3, 0])           # run without restart
        await b.run(50)
        st = words_from(await b.host_do(read_regs(ebase(0) + 0x01, 2)), 2)
        assert not oe() and not st[0] & 0x4000 and st[1] == 0x80
        b.traces["uo1"].clear()
    n = len(b.traces["uo3"])
    e = [i for i in range(1, n) if b.traces["uo3"][i] != b.traces["uo3"][i - 1]]
    assert e[-1] > n - 20
    await b.host_do(write_regs(ebase(0) + 0x02, [0x80]))
    await b.run(10)
    assert not b.level["uo6"]
    # with the flag cleared a plain run resumes the row it had reached, pins released
    pc = st[0] & 0xFF
    await b.host_do([0x04, 3, 0])
    st = words_from(await b.host_do(read_regs(ebase(0) + 0x01, 1)), 2)
    assert st[0] & 0x4000 and st[0] & 0xFF == pc and not oe()


ADD_SWEEP = """
.pin Z0 0 uo0
.shift ibits=16
.reg R0 {start}
.reg R1 9
l:      ADD R0, #{n}
        MOV ISR, R0 -> n if !Z          ; Z of the row before
z:      Z0.out=1
n:      WAIT !RXF, PUSH
        DEC R1
        -> l if !Z
        WAIT FALSE
"""


@cocotb.test()
async def test_add(dut):
    """ADD with signed immediates across zero and the sign bit, sums and Z."""
    for start, n in ((0xFFF0, 8), (300, -100), (0x7FC0, 127), (512, -128), (5, 0)):
        b = await make_board(dut, [assemble(ADD_SWEEP.format(start=start, n=n))])
        await b.load_all()
        b.record("uo0")
        await b.start()
        agent = b.add(HostAgent(b.host))
        agent.drain(0)
        await b.run(until=lambda: len(agent.drains[0]) == 9, limit=20_000)
        want = [(start + n * k) & 0xFFFF for k in range(1, 10)]
        assert agent.drains[0] == want
        assert any(b.traces["uo0"]) == (0 in want)


WIDE_LOOP = """
.pin D0 {base} uio0
.pin D1 3 uio1
.pin CK 7 uo0
.shift out={order} in={order} obits=8 ibits=8
.wide 2
l:      WAIT !TXE, PULL
        WIDE on
        D0.oe=1
b:      D0.out=S, CK.out=1
        CK.out=0
        CK.out=0
        CK.out=0
        SHX D1 -> b if !OSRL            ; the group of D1 is the group of D0
        WIDE off
        WAIT !RXF, PUSH -> l
"""


@cocotb.test()
async def test_wide(dut):
    """Two-pin shifts out and back in through the pads, both bit orders."""
    for order in ("msb", "lsb"):
        src = WIDE_LOOP.format(base=2, order=order)
        b = await make_board(dut, [assemble(src)])
        await b.load_all()
        assert words_from(await b.host_do(read_regs(ebase(0) + 0x05, 1)), 2) == [0]
        b.record("uo0", "uio0", "uio1")
        await b.start()
        agent = b.add(HostAgent(b.host))
        data = [0x1B, 0xE4, 0xA5]
        agent.feed(0, data)
        agent.drain(0)
        await b.run(until=lambda: len(agent.drains[0]) == 3, limit=20_000)
        assert agent.drains[0] == data
        ck, d0, d1 = (b.traces[p] for p in ("uo0", "uio0", "uio1"))
        pairs = [d1[i] << 1 | d0[i] for i in range(1, len(ck)) if ck[i] and not ck[i - 1]]
        shifts = (6, 4, 2, 0) if order == "msb" else (0, 2, 4, 6)
        assert pairs == [w >> s & 3 for w in data for s in shifts]


WIDE_ALL = """
{pins}
.shift out={order} in={order} obits=8 ibits=8 fill={fill}
.wide {n}
.crc width=8 poly=0x07 src=both
.rl src={rl} len=2
.reg R0 0x5A
        ACC on
        WIDE on
l:      WAIT !TXE, PULL
        P{a}.oe=1
        MOV R1, #{steps}
b:      P{a}.out=S
        SHX P{a}
        DEC R1
        -> b if !Z
        P{a}.oe=0                       ; the other pins keep what they had
        WIDE off
        P{c}.oe=1, P{c}.out=A
        P{c}.out=1 -> r if RUN
        P{c}.out=0
r:      MOV R2, #16
o:      P{c}.out=S, SHO                 ; the fill bits that came in
        DEC R2
        -> o if !Z
        P{c}.oe=0, WIDE on
        WAIT !RXF, PUSH -> l
"""


async def wide_groups(dut, n):
    """Both bit orders on every pin group with all eight virtual pins on pads:
    only the group moves, and the CRC, the run length, the fill bits and the
    data that came back are as in the golden model (lockstep)."""
    k = 0
    for order in ("msb", "lsb"):
        for a in range(0, 8, n):
            k += 1
            src = WIDE_ALL.format(pins="\n".join(f".pin P{i} {i} uio{i}" for i in range(8)), order=order,
                                  fill=k & 1, n=n, rl="in" if k & 2 else "out", a=a + 1, c=(a + n) % 8,
                                  steps=8 // n)
            b = await make_board(dut, [assemble(src)])
            b.pulls = {f"uio{i}": 0 for i in range(8)}
            await b.load_all()
            await b.start()
            agent = b.add(HostAgent(b.host))
            agent.feed(0, [0xC9, 0x1E, 0xFF])
            agent.drain(0)
            await b.run(until=lambda: len(agent.drains[0]) == 3, limit=20_000)


@cocotb.test(skip=GL)
async def test_wide_groups2(dut):
    await wide_groups(dut, 2)


@cocotb.test(skip=GL)
async def test_wide_groups4(dut):
    await wide_groups(dut, 4)


@cocotb.test()
async def test_qspi(dut):
    """Quad SPI flash read: one-pin command, four-pin address, turnaround, data."""
    b = await make_board(dut, [program("qspi_read.s")])
    await b.load_all()
    assert words_from(await b.host_do(read_regs(ebase(0) + 0x05, 1)), 2) == [0x100]
    flash = b.add(test_qspi_read.flash())
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, test_qspi_read.read(0x012345, 9) + test_qspi_read.read(0xFFFFFE, 3))
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 12, limit=100_000)
    m = flash.mem
    assert agent.drains[0] == [m[(0x012345 + i) % len(m)] for i in range(9)] + \
        [m[(0xFFFFFE + i) % len(m)] for i in range(3)]


@cocotb.test()
async def test_i2s_link(dut):
    """Both I2S programs at once on their own codecs would share pins, so one after the other:
    first the controller with 16-bit slots, then the target with 32-bit slots."""
    q = test_i2s
    for name, slotw, kw, ckw in (("i2s_ctrl.s", 1, {"LOW": 10, "HIGH": 9}, {}), ("i2s_tgt.s", 2, {}, {"half": 9.766})):
        b = await make_board(dut, [program(name, SLOTW=slotw, **kw)])
        await b.load_all()
        tx, rx = q.samples(10, slotw), q.samples(60, slotw, 0x7F4A7C15)
        c = b.add(I2sCodec(rx, 16 * slotw, **ckw))
        await b.start()
        agent = b.add(HostAgent(b.host))
        agent.feed(0, q.words(tx, slotw))
        agent.drain(0)
        got = agent.drains[0]
        await b.run(until=lambda: len(got) >= 14 * slotw, limit=60_000)
        out = [(ch, q.value(x)) for ch, x in c.got if q.value(x)]
        assert out == [(i & 1, s) for i, s in enumerate(tx)]
        w = q.words(rx, slotw)
        k = w.index(got[0])
        assert k % (2 * slotw) == 0 and got[:14 * slotw] == w[k:k + 14 * slotw]


@cocotb.test()
async def test_rffe_ctrl(dut):
    """RFFE: writes, reads, an extended long write, a missing device."""
    q = test_rffe
    b = await make_board(dut, [program("rffe_ctrl.s")])
    b.pulls = {"uio0": 0}
    await b.load_all()
    d = b.add(RffeDevice(5))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, q.reg0(5, 0x2A) + q.rd(5, 0) + q.long_wr(5, 0x1234, [1, 0xFF, 0x80])
               + q.long_rd(5, 0x1234, 4) + q.rd(9, 1))
    agent.drain(0)
    got = agent.drains[0]
    await b.run(until=lambda: got.count(q.DONE) == 5, limit=60_000)
    assert got == [q.DONE, 0x2A, q.DONE, q.DONE, 1, 0xFF, 0x80, (0x1237 * 7 + 3) & 0xFF, q.DONE, 0x100, q.DONE]
    assert not d.errors


@cocotb.test()
async def test_dali_ctrl(dut):
    """DALI with short bits: send twice, a reply, no reply, an event, a collision."""
    q = test_dali
    b = await make_board(dut, [program("dali_ctrl.s", TE=100, TIMEOUT=12_800)])
    await b.load_all()
    replies = iter([0xA5])

    def gear(f):
        r = next(replies, None) if f and f[:8] == [0, 0, 0, 0, 0, 0, 0, 1] else None
        return [(1500, r)] if r is not None else None
    bus = b.add(DaliBus(100, gear))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, q.msg(0xA100, flags=q.TWICE) + q.msg(0x01A0, flags=q.REPLY) + q.msg(0x01A1, flags=q.REPLY)
               + q.msg(0xC13307, 24))
    agent.drain(0)
    got = agent.drains[0]
    await b.run(until=lambda: len(got) >= 5, limit=100_000)
    assert got[:5] == [q.SENT, 0xA5, 0xFF88, q.NONE, q.SENT]
    assert bus.frames == [q.bits(0xA100, 16)] * 2 + [q.bits(0x01A0, 16), q.bits(0xA5, 8), q.bits(0x01A1, 16),
                                                    q.bits(0xC13307, 24)][:len(bus.frames) - 2]
    await b.run(5000)
    bus.send(b.t + 10, q.bits(0x8311C7, 24))
    await b.run(until=lambda: len(got) >= 9, limit=20_000)
    assert got[5:] == [0x83, 0x11, 0xC7, 0xFF98]
    await b.run(5000)
    agent.feed(0, q.msg(0xFFFF))
    await b.run(until=lambda: bus.level == 0, limit=5000)
    bus.send(b.t + 500, q.bits(0, 16))
    await b.run(until=lambda: len(got) >= 10, limit=20_000)
    assert got[9] == q.FAULT


@cocotb.test()
async def test_sent_rx(dut):
    """SENT: clock off by 7 %, pauses that look like a calibration pulse, a wrong CRC, a bad
    pulse, then silence."""
    q = test_sent
    b = await make_board(dut, [program("sent_rx.s", TICK=60, PAUSE=1, TIMEOUT=64_000)])
    await b.load_all()
    s = SentSensor(64.3)
    s.falls = [b.t + 2000.0]
    d0 = [1, 15, 0, 8, 7, 3]
    s.frame(9, d0, pause=40)
    s.frame(2, d0, crc=sent_crc(d0) ^ 4, pause=40)
    s.frame(3, [1, 20, 0, 8, 7, 3], crc=0, pause=40)
    s.frame(4, d0, pause=40)
    s.frame(5, d0, pause=40)
    s.pulse(56)
    b.add(s.wave())
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    got = agent.drains[0]
    await b.run(until=lambda: q.LOST in got, limit=230_000)
    f = q.frames(got)
    assert [x[1] for x in f] == [q.GOOD, q.CRC, q.PULSE, q.PULSE, q.GOOD, q.LOST]
    assert f[0][0] == [9, *d0, sent_crc(d0)] and f[4][0] == [5, *d0, sent_crc(d0)]
    assert all(abs(x[2] - 64.3) < 1.5 for x in f[:3] + f[4:5])


@cocotb.test()
async def test_i3c_ctrl(dut):
    """I3C: ENTDAA for two targets, transfers, an interrupt from idle and one that wins the
    header, a missing target, and a host that stops in the middle."""
    q = test_i3c
    a, c = I3cTarget(q.PID_A, bcr=6), I3cTarget(q.PID_C, bcr=2)
    b = await make_board(dut, [program("i3c_ctrl.s", TIMEOUT=4096)])
    b.pulls = q.PULLS
    await b.load_all()
    bus = b.add(I3cBus(a, c))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    got = agent.drains[0]

    async def do(words, n=1):
        agent.feed(0, words)
        await b.run(until=lambda: got.count(q.FREE) >= n, limit=200_000)
        r = list(got)
        got.clear()
        return r[:-1]
    r = await do(q.daa(0x10, 0x21))
    assert r == [q.ACK, q.ACK, *c.pid.to_bytes(6, "big"), 2, 0, q.ACK,
                 q.ACK, *a.pid.to_bytes(6, "big"), 6, 0, q.ACK, q.NACK]
    a.ibi = [[0xA5, 0x0F]]
    assert await do([]) == [q.IBI, 0x43, 0xA5, 0x0F, q.END]
    assert await do(q.write(0x10, 5, 0xC3, 0x01)) == [q.ACK, q.ACK] and c.mem[5:7] == [0xC3, 1]
    c.ibi = [[]]
    r = await do(q.read(0x21, 0xFE, 9) + q.write(0x33, 1), 3)
    assert r.count(q.IBI) == 1 and r[r.index(q.IBI) + 1] == 0x21
    assert [x for x in r if x not in (q.IBI, q.FREE, 0x21)] == [q.ACK] * 3 + [0xFE, 0xFF, q.END, q.ACK, q.NACK]
    agent.feed(0, [q.BROADCAST])
    await b.run(until=lambda: got == [q.ACK], limit=20_000)
    await b.run(9000)
    assert b.level["uio0"] and b.level["uio1"] and not any(t.errors for t in bus.targets)


async def sd_native(dut, lanes, **kw):
    sn = test_sd_native
    b = await make_board(dut, [program("sd_cmd.s", HALF=4), program("sd_dat.s", UNIT=12_800)])
    b.pulls = sn.PULLS
    await b.load_all()
    card = b.add(SdNativeCard(**kw))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.drain(0)
    agent.drain(1)

    async def get(e, n):
        await b.run(until=lambda: len(agent.drains[e]) >= n, limit=300_000)
        r = agent.drains[e][:n]
        del agent.drains[e][:n]
        return r

    async def do(i, arg=0):
        agent.feed(0, sn.cmd(i, arg))
        r = await get(0, 4)
        assert r[0] >> 8 == i and r[3] == 1, r
    return sn, b, card, agent, get, do


@cocotb.test()
async def test_sd_wide(dut):
    """Native SD bus: identification, then a block out and back on four lines, the read data
    overlapping the response, and a read that never starts."""
    sn, b, card, agent, get, do = await sd_native(dut, 4, nac=3, busy=8)
    await b.run(800)
    agent.feed(0, sn.cmd(0, 0, sn.NONE))
    await do(8, 0x1AA)
    for _ in range(2):
        await do(55)
        agent.feed(0, sn.cmd(41, 0x40300000))
        assert (await get(0, 4))[0] >> 8 == 0x3F
    agent.feed(0, sn.cmd(2, 0, sn.LONG))
    assert (await get(0, 10))[9] == 1
    await do(3)
    await do(7, card.RCA << 16)
    agent.feed(1, [sn.job(sn.BUSY)])
    assert await get(1, 1) == [1]
    await do(55, card.RCA << 16)
    await do(6, 2)
    d = sn.block(4)
    w = sn.block_words(d, 4)
    await do(24, 7)
    agent.feed(1, [sn.job(sn.WRITE, 4)] + w)
    assert await get(1, 1) == [5] and card.mem == {7: d}
    agent.feed(1, [sn.job(sn.READ, 4)])
    await b.run(until=lambda: not agent.pending, limit=10_000)
    await do(17, 7)
    assert await get(1, 261) == w + [2]
    agent.feed(1, [sn.job(sn.READ, 4)])
    assert await get(1, 1) == [8]
    assert not card.errors and all(ok for *_, ok in card.log)


@cocotb.test()
async def test_sd_single(dut):
    """One data line: a read with a good and a bad CRC16, a command without an answer."""
    sn, b, card, agent, get, do = await sd_native(dut, 1)
    await b.run(700)
    card.state, card.mem[9] = "tran", sn.block(9)
    for bad in (None, 700):
        card.bad_data = bad
        agent.feed(1, [sn.job(sn.READ)])
        await b.run(until=lambda: not agent.pending, limit=10_000)
        await do(17, 9)
        r = await get(1, 258)
        assert (r[-1], r[:-1] == sn.block_words(sn.block(9), 1)) == ((1, True) if bad is None else (0, False))
    card.mute = True
    agent.feed(0, sn.cmd(13))
    assert await get(0, 1) == [0xFFFF]


@cocotb.test()
async def test_flash_ctrl(dut):
    """Flash controller: erase, quad program with polling, and three read formats."""
    q = test_qspi_flash
    b = await make_board(dut, [program("qspi_flash.s")])
    b.pulls = {"uio2": 1, "uio3": 1}
    await b.load_all()
    f = b.add(NorFlashPeer())
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, q.erase(0x1000) + q.quad_program(0x1000, q.DATA[:32]) + q.read(0x1000, 5)
               + q.quad_out_read(0x1010, 6) + q.quad_read(0x1000, 33))
    agent.drain(0)
    await b.run(until=lambda: len(agent.drains[0]) == 2 + 3 + 3 + 17, limit=200_000)
    await b.run(200)
    got = agent.drains[0]
    assert not got[0] & 1 and not got[1] & 1
    assert q.unpack(got[2:], 5)[0] == q.DATA[:5] and q.unpack(got[5:], 6)[0] == q.DATA[16:22]
    assert q.unpack(got[8:], 33)[0] == q.DATA[:32] + [0xFF]
    assert not f.errors and not f.ignored and b.level["uo1"]


@cocotb.test()
async def test_flash_timeout(dut):
    """A flash that never gets ready: F0, CS# high and nothing more on the bus."""
    q = test_qspi_flash
    b = await make_board(dut, [program("qspi_flash.s", UNIT=2560)])
    b.pulls = {"uio2": 1, "uio3": 1}
    await b.load_all()
    f = b.add(NorFlashPeer(stuck=True))
    await b.start()
    agent = b.add(HostAgent(b.host))
    agent.feed(0, q.erase(0, limit=3) + q.cmd(0x06))
    agent.drain(0)
    await b.run(until=lambda: agent.drains[0], limit=40_000)
    await b.run(8000)
    assert agent.drains[0] == [0x0101] and b.level["uo1"]
    assert [c for c, *_ in f.log] == [0x06, 0x20, 0x05] and not f.ignored and not f.errors


@cocotb.test()
async def test_buffer_memory(dut):
    """Host writes and reads of the buffer memory while engine 0 transmits:
    bursts across rows, address wrap, and aborted writes that change nothing."""
    rng = random.Random(7)
    b = await make_board(dut, [program("uart_tx.s", BIT_DIV=19)])
    await b.load_all()
    await b.start()
    await b.host_do([0x10, 0, 0x55, 0, 0xA3])
    ref = {}

    async def write(row, n):
        data = [rng.randrange(256) for _ in range(8 * n)]
        await b.host_do([0x40, row] + data)
        for i in range(n):
            ref[(row + i) & 0xFF] = data[8 * i:8 * i + 8]

    async def check(row, n):
        rx = await b.host_do([0x41, row] + [0] * (8 * n))
        assert rx[2:] == sum((ref[(row + i) & 0xFF] for i in range(n)), []), f"rows {row}+{n}"

    await write(0, 4)
    await write(254, 3)                         # wraps to row 0
    await write(0x80, 2)                        # a read prefetches the next row
    await check(254, 5)
    await check(0x80, 1)
    await check(1, 2)
    await b.host_do([0x40, 0x80] + [0xEE] * 7)  # incomplete row: no write
    await b.host_do([0x42, 0x80] + [0xEE] * 8)  # unknown command: no write
    await b.host_do([0x32, 0x80] + [0xEE] * 8)
    await check(0x80, 1)
    await write(0x80, 1)
    await check(0x80, 1)


@cocotb.test()
async def test_crc_banks(dut):
    """One program checks a USB token (CRC5) and a data packet (CRC16)."""
    for poly1 in CRC5_POLYS:
        prog, tx = crc_banks(poly1)
        b = await make_board(dut, [prog])
        await b.load_all()
        await b.start(mask=1)
        for w in tx:
            await b.host_do([0x10, w >> 8, w & 0xFF])
            await b.run(100)
        got = words_from(await b.host_do([0x20] + [0] * 6), 1)
        assert got == CRC_BANKS_RX


# Engine 0 moves every TX word to the RX side while `go` is high. A word with
# bit 15 set makes it replay the ring from the address in the low byte, once.
ECHO = """
.shift out=msb obits=16 in=msb ibits=16
.pin GO 0 ui0
.buffer tx rx
.reg R1 1
next:   WAIT GO
        WAIT !TXE, PULL
        -> seek if S
        MOV ISR, OSR
        PUSH -> next
seek:   DEC R1
        -> next if !Z                   ; the second time: skip it
        MOV R0, OSR
        SEEK R0 -> next
"""


@cocotb.test()
async def test_fifo_extension(dut):
    """TX and RX rings: a full TX ring drops and flags the push, words come back
    in order across the ring wrap, SEEK replays, a restart empties both rings."""
    rng = random.Random(3)
    b = await make_board(dut, [assemble(ECHO)])
    b.level["ui0"] = 0
    await b.load_all()
    await b.start(mask=1)

    async def push(words):
        await b.host_do([0x10] + sum(([w >> 8, w & 0xFF] for w in words), []))

    async def pop(n):
        return words_from(await b.host_do([0x20] + [0] * (2 * n)), 1)

    async def levels():
        v = words_from(await b.host_do(read_regs(ebase(0) + 0x1D, 1)), 2)[0]
        return v & 0xFF, v >> 8

    # engine held: 4 words in its FIFO, 255 in the ring, the next is dropped
    sent = [rng.randrange(0x8000) for _ in range(259)]
    await push(sent)
    assert await levels() == (255, 0)
    assert words_from(await b.host_do(read_regs(ebase(0) + 2, 1)), 2) == [0]
    await push([0x7777])
    assert await levels() == (255, 0)
    assert words_from(await b.host_do(read_regs(ebase(0) + 2, 1)), 2) == [0x40]
    # released: everything moves to the RX side (255 in the ring, 4 in the FIFO)
    b.level["ui0"] = 1
    await b.run(6000)
    assert await levels() == (0, 255)
    assert await pop(259) == sent
    assert await pop(1) == [0] and await levels() == (0, 0)
    # the write pointer has wrapped to 3: 20 words, then back to the first of them
    more = [rng.randrange(0x8000) for _ in range(20)]
    await push(more + [0x8003])
    await b.run(2000)
    assert await levels() == (0, 40)
    assert await pop(40) == more * 2
    # restart: both rings empty, the ring starts at 0 again
    b.level["ui0"] = 0
    await b.run(10)
    await push(more)
    await b.start(mask=1)
    assert await levels() == (0, 0)
    b.level["ui0"] = 1
    await push(more[:3])
    await b.run(500)
    assert await pop(4) == more[:3] + [0]


# Every row writes a register or a flag, and every ~170 cycles the engine moves
# one word through each FIFO, so host writes, flag clears, pushes and pops land
# on the same cycle as the engine's own update.
COLLIDE = """
.shift out=msb obits=16 in=msb ibits=16
.pin P0 0 uo0
.reg R0 20
top:    DEC R1, P0.out=~, P0.oe=1
        MOV R2, R1
        XOR R3, R1
        FLAG set 0
        FLAG clear 0
        DEC R0
        FLAG set 1 -> io if Z
        FLAG clear 1 -> top
io:     PULL                            ; the FIFOs move at about the host's rate,
        MOV ISR, OSR                    ; so they sit part full and a host push or
        PUSH                            ; pop can meet the engine's on one cycle
        MOV R0, #20 -> top
"""
STRESS_TXNS = int(os.environ.get("STRESS_TXNS", "400"))


@cocotb.test(skip=GL)
async def test_host_stress(dut):
    """Asynchronous host stress, compared with the golden model every cycle:
    SPI with random SCK half periods and CSN timing, transactions aborted mid-byte,
    and host writes that collide with the engine's writes to the same register,
    flag or FIFO on the same cycle (the host wins a register, a clear wins a flag)."""
    rng = random.Random(7)
    b = await make_board(dut, [assemble(COLLIDE)])
    b.peers.remove(b.host)
    b.host = b.add(JitterSpiHost(rng))
    await b.load_all()
    hits = {"reg": 0, "flag": 0, "push_pull": 0, "pop_push": 0}
    events = b._events

    def probe():
        ev = events()
        if b.lockstep and b.compare:
            e0 = b.top.u_eng0
            ex = int(e0.executed.value)
            op = a = bb = 0
            if ex:
                op, a, bb = int(e0.f_op.value), int(e0.f_a.value), int(e0.f_b.value)
            if ev["reg"] & 1 and ex and op in (6, 7, 9) and a == ev["reg_idx"]:
                hits["reg"] += 1
            if ev["fclr"] & 0xF and ex and op == 13 and a == 1 and ev["fclr"] >> (bb & 3) & 1:
                hits["flag"] += 1
            # a host push or pop on the cycle of the engine's PULL or PUSH row
            # (whatever the FIFO level: a pop, an underflow, an overflow)
            hits["push_pull"] += bool(ev["push"] & 1 and ex and op == 4)
            hits["pop_push"] += bool(ev["pop"] & 1 and ex and op == 5)
        return ev
    b._events = probe
    await b.start(mask=1)
    eng = b.model.engines[0]
    e1 = ebase(1)
    await b.host_do(write_regs(e1 + 0x15, [0x1234]))
    for i in range(STRESS_TXNS):
        r = rng.random()
        if r < 0.3:
            tx = write_regs(ebase(0) + 0x15 + rng.choice((1, 2, 3)), [rng.randint(0, 0xFFFF)])
        elif r < 0.45:
            tx = write_regs(ebase(0) + 0x02, [rng.randrange(0x80)])
        elif r < 0.65:
            tx = [0x10] + [rng.randint(0, 0xFF) for _ in range(2 * rng.randint(1, 4))]
        elif r < 0.85:
            tx = [0x20] + [0] * (2 * rng.randint(1, 4))
        else:
            tx = read_regs(ebase(0) + 0x01, rng.randint(1, 3))
        t = b.host.submit(tx)
        if rng.random() < 0.15:
            t.abort = rng.randrange(1, 8 * len(tx))
        elif tx[0] in (0x10, 0x20) and rng.random() < 0.7:
            # time the strobe of the last byte (push) or of a byte that pops
            # against the engine's PULL and PUSH rows
            bit = 8 * len(tx) - 1 if tx[0] == 0x10 else rng.choice((7, 23))
            t.aim = (bit, lambda: eng.pc == 5 and eng.r[0] == 2, rng.randint(0, 9))
        await b.run(until=lambda: t.done, limit=10_000)
        # aborted writes to the stopped engine 1 must leave it untouched
        if i % 20 == 0:
            t = b.host.submit(write_regs(e1 + 0x15, [rng.randint(0, 0xFFFF)]))
            t.abort = rng.randrange(1, 32)
            p = b.host.submit([0x11, 0xAB, 0xCD])
            p.abort = rng.randrange(1, 24)
            await b.run(until=lambda: p.done, limit=10_000)
            r0 = words_from(await b.host_do(read_regs(e1 + 0x15, 1)), 2)[0]
            assert r0 == 0x1234, f"aborted write changed engine 1 R0: {r0:#06x}"
            st = await b.host_do(read_regs(e1 + 0x01, 1))
            assert words_from(st, 2)[0] >> 8 & 7 == 0, "aborted push reached engine 1"
    await b.host_do([0x04, 0x00, 0x00])
    await check_state(b)
    dut._log.info(f"host stress: {STRESS_TXNS} transactions, same-cycle collisions {hits}")
    assert all(v > 0 for v in hits.values()), hits


FUZZ_SEEDS = int(os.environ.get("FUZZ_SEEDS", "12"))
FUZZ_SEED0 = int(os.environ.get("FUZZ_SEED0", "1"))
FUZZ_CYCLES = int(os.environ.get("FUZZ_CYCLES", "8000"))


@cocotb.test(skip=GL)
async def test_fuzz_lockstep(dut):
    """Random programs, configuration, pad noise and host traffic, compared with
    the golden model every cycle; final engine state compared over the host."""
    cov = Coverage(2)
    for seed in range(FUZZ_SEED0, FUZZ_SEED0 + FUZZ_SEEDS):
        rng, progs = random_case(seed)
        b = await make_board(dut, progs)
        await b.load_all()
        fill_buffer(b, rng)
        driven = {p for prog in progs for p in prog.config.outputs if p.startswith("uio")}
        noise = [f"ui{i}" for i in range(8) if f"ui{i}" not in HOST_PINS] + \
                [f"uio{i}" for i in range(8) if f"uio{i}" not in driven]
        b.add(PadNoise(rng, noise))
        cov.new_case()

        irq = {"edges": 0, "last": 0}
        irq_pin = any(v == "irq" for p in progs for v, _ in p.config.outputs.values())

        def track():
            cov.track(b.model)
            irq["edges"] += b.model.irq != irq["last"]
            irq["last"] = b.model.irq
        b.on_step = track
        await b.start()
        cov.progress = [b.model.cycle] * 2
        host = b.add(HostChaos(b.host, rng, len(progs), len(progs[0].words), cov))
        await b.run(FUZZ_CYCLES)
        host.stop()
        await b.run(until=lambda: host.quiet and b.host.idle, limit=100_000)
        await b.host_do([0x04, 0x00, 0x00])
        await check_state(b)
        dut._log.info(f"seed {seed}: IRQ {'on a pin' if irq_pin else 'unrouted'}, "
                      f"{irq['edges']} IRQ edges")
        dut._log.info(f"seed {seed}: rows visited {[len(v) for v in cov.visited]}, "
                      f"{host.kicks} restarts")
    both = cov.preds_both()
    missing = [hex(p) for p in range(1, isa.P_LAST_DEFINED + 1) if p not in both]
    dut._log.info(f"coverage over {FUZZ_SEEDS} seeds: {len(cov.ops)}/16 datapath ops executed, "
                  f"{len(both)}/{isa.P_LAST_DEFINED} predicates decided both ways "
                  f"(missing {missing}), timer actions {sorted(cov.tmr)}, {cov.traps} traps taken")
    suite = SUITE_COVERAGE.preds_both()
    dut._log.info(f"coverage over all lockstep tests in this run: {len(SUITE_COVERAGE.ops)}/16 ops, "
                  f"{len(suite)}/{isa.P_LAST_DEFINED} predicates decided both ways (missing "
                  f"{[hex(p) for p in range(1, isa.P_LAST_DEFINED + 1) if p not in suite]})")

# SPDX-License-Identifier: Apache-2.0
"""cocotb board for the RTL: the sw/tests harness peers drive the real chip
through its pads, an SPI host peer drives the host interface, and the golden
model runs in lockstep (RTL simulation only) with every host action mirrored
into it on the cycle the RTL commits it."""

import os
from collections import deque

from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from sw.tests.harness import Board, GenPeer

PHYS_OUT = {**{f"uo{i}": i for i in range(7)}, **{f"uio{i}": 7 + i for i in range(8)}}
# Clock period in ps. The default keeps the existing tests fast; the SDF runs
# use the signoff period (CLK_PS=16660).
CLK_PS = int(os.environ.get("CLK_PS", "16000"))
FILTER_CODE = {0: 0, 2: 1, 4: 2, 8: 3}
SRC_CODE = {"in": 0, "out": 1, "both": 2}


def ebase(e):
    return 0x20 + 0x20 * e


def config_words(cfg):
    """Register image of an assembled EngineConfig, from offset 0x03 up to 0x1F (0x1D is read only)."""
    words = [
        cfg.out_bits | cfg.out_msb << 5 | cfg.fill << 6 | cfg.autopull << 7
        | cfg.in_bits << 8 | cfg.in_msb << 13 | cfg.autopush << 14,
        ((cfg.trap_pred or 0) | (cfg.trap_pred is not None) << 6 | cfg.trap_vec << 8),
        ((cfg.resync_pred or 0) | (cfg.resync_pred is not None) << 6 | cfg.watchdog << 7
         | (cfg.lanes == 4) << 8),
    ]
    words += [pa | pb << 6 | lut << 12 for pa, pb, lut in cfg.lut]
    for vp in cfg.vpins:
        en = vp.sel is not None
        words.append(((vp.sel or 0) | vp.inv << 5 | FILTER_CODE[vp.filt] << 6 | en << 8) if en else 0)
    words.append(cfg.crc_width | SRC_CODE[cfg.crc_src] << 5 | (cfg.rl_src == "out") << 7
                 | (cfg.rl_mode == "equal") << 8 | cfg.rl_len << 9)
    words += [cfg.crc_poly & 0xFFFF, cfg.crc_residue & 0xFFFF]
    words += [r & 0xFFFF for r in cfg.regs]
    words += [cfg.irq_mask, cfg.buf_tx | cfg.buf_rx << 1 | cfg.crc1_width << 8, 0,
              cfg.crc1_poly & 0xFFFF, cfg.crc1_residue & 0xFFFF]
    return words


def w16(words):
    out = []
    for w in words:
        out += [(w >> 8) & 0xFF, w & 0xFF]
    return out


def write_regs(addr, words):
    return [0x02, addr] + w16(words)


def read_regs(addr, n):
    return [0x03, addr] + [0] * (2 * n)


def words_from(rx, skip):
    b = rx[skip:]
    return [(b[i] << 8) | b[i + 1] for i in range(0, len(b) - 1, 2)]


class Txn:
    def __init__(self, tx):
        self.tx, self.rx, self.done = list(tx), [], False
        self.abort = None               # JitterSpiHost: raise CSN after this many bits
        self.aim = None                 # JitterSpiHost: (bit, cond, delay) to time one SCK rise


class SpiHost(GenPeer):
    """SPI mode 0 controller on ui7 (CSN), ui6 (SCK), ui5 (MOSI); MISO is uo7."""

    def __init__(self, half=6):
        super().__init__()
        self.half = half
        self.queue = deque()

    def submit(self, tx):
        t = Txn(tx)
        self.queue.append(t)
        return t

    @property
    def idle(self):
        return not self.queue and not getattr(self, "active", False)

    def proc(self):
        self.set("ui7", 1)
        self.set("ui6", 0)
        self.set("ui5", 0)
        while True:
            yield lambda: bool(self.queue)
            t = self.queue.popleft()
            self.active = True
            self.set("ui7", 0)
            yield self.half
            for byte in t.tx:
                v = 0
                for i in range(7, -1, -1):
                    self.set("ui5", (byte >> i) & 1)
                    yield self.half
                    v = (v << 1) | self.lv("uo7")
                    self.set("ui6", 1)
                    yield self.half
                    self.set("ui6", 0)
                t.rx.append(v)
            yield self.half
            self.set("ui7", 1)
            yield 2 * self.half
            t.done = True
            self.active = False


class JitterSpiHost(SpiHost):
    """SpiHost whose every SCK half period, CSN setup and CSN hold is drawn at
    random from [lo, hi] cycles, with random gaps between transactions. A Txn
    with `abort` set raises CSN after that many bits, in the middle of a byte or
    a word; one with `aim` = (bit, cond, delay) holds SCK low before that bit's
    rise until cond() holds, then `delay` more cycles, to put the byte's strobe
    on a chosen engine cycle. Sub-cycle phase is not modeled: the 2-FF synchronizer turns any
    phase into capture on one of two adjacent cycles, and the random whole-cycle
    lengths cover both."""

    def __init__(self, rng, lo=6, hi=9):
        super().__init__(half=lo)
        self.rng, self.lo, self.hi = rng, lo, hi

    def _h(self):
        return self.rng.randint(self.lo, self.hi)

    def proc(self):
        self.set("ui7", 1)
        self.set("ui6", 0)
        self.set("ui5", 0)
        while True:
            yield lambda: bool(self.queue)
            t = self.queue.popleft()
            self.active = True
            self.set("ui7", 0)
            yield self._h()
            bits = 0
            for byte in t.tx:
                v = 0
                for i in range(7, -1, -1):
                    if bits == t.abort:
                        break
                    self.set("ui5", (byte >> i) & 1)
                    yield self._h()
                    if t.aim and t.aim[0] == bits:
                        yield t.aim[1]
                        if t.aim[2]:
                            yield t.aim[2]
                    v = (v << 1) | self.lv("uo7")
                    self.set("ui6", 1)
                    yield self._h()
                    self.set("ui6", 0)
                    bits += 1
                else:
                    t.rx.append(v)
                    continue
                break
            yield self._h()
            self.set("ui7", 1)
            yield self.rng.randint(2 * self.lo, 4 * self.hi)
            t.done = True
            self.active = False


class HostAgent(GenPeer):
    """Feeds TX FIFOs when they have room and drains RX FIFOs, all over SPI."""

    def __init__(self, host, poll=40):
        super().__init__()
        self.host, self.poll = host, poll
        self.feeds = {}
        self.drains = {}

    def feed(self, e, words):
        self.feeds.setdefault(e, []).extend(words)

    def drain(self, e):
        self.drains.setdefault(e, [])

    @property
    def pending(self):
        return any(self.feeds.values())

    def txn(self, tx):
        t = self.host.submit(tx)
        yield lambda: t.done
        return t.rx

    def status(self, e):
        """(words in, words to pop); with a FIFO extension, at most 4 and 8 at a time."""
        cfg = self.board.programs[e].config
        if cfg.buf_tx or cfg.buf_rx:
            rx = yield from self.txn(read_regs(ebase(e) + 1, 1))
            s = words_from(rx, 2)[0]
            rx = yield from self.txn(read_regs(ebase(e) + 0x1D, 1))
            lv = words_from(rx, 2)[0]
            return (max(0, (lv & 0xFF) - 251) if cfg.buf_tx else s >> 8 & 7,
                    min(8, lv >> 8) if cfg.buf_rx else s >> 11 & 7)
        rx = yield from self.txn(read_regs(ebase(e) + 1, 1))
        s = words_from(rx, 2)[0]
        return (s >> 8) & 7, (s >> 11) & 7

    def proc(self):
        while True:
            busy = False
            for e, words in self.feeds.items():
                if words:
                    tx_n, _ = yield from self.status(e)
                    n = min(4 - tx_n, len(words))
                    if n > 0:
                        yield from self.txn([0x10 + e] + w16(words[:n]))
                        del words[:n]
                        busy = True
            for e, got in self.drains.items():
                _, rx_n = yield from self.status(e)
                if rx_n:
                    rx = yield from self.txn([0x20 + e] + [0] * (2 * rx_n))
                    got.extend(words_from(rx, 1))
                    busy = True
            if not busy:
                yield self.poll


class ChipPins:
    """What Board.resolve() reads as the chip: the RTL's sampled outputs."""

    def __init__(self):
        self.uo, self.uio_out, self.uio_oe = 0, 0, 0
        self.engines = []

    def uo_out(self):
        return self.uo

    def uio(self):
        return self.uio_out, self.uio_oe


class Coverage:
    """What the engines actually did, taken from the golden model each cycle
    (the RTL matches it cycle by cycle): every predicate value that decided a
    wait, a branch or a trap, every executed datapath op and timer action.
    `progress[e]` is the last cycle engine e reached a new row or a new
    predicate value; HostChaos restarts an engine that stops making progress."""

    def __init__(self, n_eng):
        self.decided = set()            # (role, predicate id, value)
        self.ops, self.tmr = set(), set()
        self.traps = 0
        self.progress = [0] * n_eng
        self.visited = [set() for _ in range(n_eng)]
        self.steps = [-1] * n_eng

    def track(self, model):
        for e, eng in enumerate(model.engines):
            last = getattr(eng, "last", None)
            if last is None or eng.cycles == self.steps[e]:
                continue                # not started, or stopped this cycle
            self.steps[e] = eng.cycles
            if eng.pc not in self.visited[e]:
                self.visited[e].add(eng.pc)
                self.progress[e] = model.cycle
            for d in last.get("decided", ()):
                if d not in self.decided:
                    self.decided.add(d)
                    self.progress[e] = model.cycle
            if last.get("op") is not None:
                self.ops.add(last["op"])
                self.tmr.add(last["tmr"])
            self.traps += last.get("trap", False)

    def new_case(self):
        self.visited = [set() for _ in self.visited]
        self.steps = [-1] * len(self.steps)

    def preds_both(self):
        """Predicate ids seen deciding with both values (P_TRUE is constant)."""
        vals = {}
        for _, p, v in self.decided:
            vals.setdefault(p, set()).add(v)
        return sorted(p for p, v in vals.items() if len(v) == 2)


# Union over every lockstep board in this run: the directed protocol tests and
# the fuzzer together.
SUITE_COVERAGE = Coverage(2)


class RtlBoard(Board):
    def __init__(self, dut, programs, open_drain=(), rise=0):
        super().__init__(programs, open_drain, rise)
        self.dut = dut
        self.model = self.sys
        self.sys = ChipPins()
        self.programs = programs
        self.top = dut.user_project
        self.lockstep = hasattr(self.top, "u_host") and hasattr(self.top, "u_eng0")
        self.on_step = None
        # SDF runs (test/Makefile, SDF=...): a timing-annotated netlist shadows
        # the RTL and must match its pads on every cycle
        self.shadow = hasattr(dut, "gl_uo_out")
        self.shadow_cycles = 0
        # the model starts fully configured; the chip only after load_all()
        self.compare = False
        SUITE_COVERAGE.new_case()
        self.host = self.add(SpiHost())
        self.level["ui7"] = 1
        dut._log.info(f"golden-model lockstep: {'on' if self.lockstep else 'off (gate level)'}")

    # ---- one clock ----------------------------------------------------------
    async def cycle(self):
        dut = self.dut
        await FallingEdge(dut.clk)
        s = self.sys
        if self.shadow:
            rtl = [str(dut.uo_out.value), str(dut.uio_out.value), str(dut.uio_oe.value)]
            gl = [str(dut.gl_uo_out.value), str(dut.gl_uio_out.value), str(dut.gl_uio_oe.value)]
            if rtl != gl:
                raise AssertionError(f"t={self.t}: netlist pads uo/uio_out/uio_oe={gl} "
                                     f"differ from RTL {rtl}")
            self.shadow_cycles += 1
        try:
            s.uo, s.uio_out, s.uio_oe = int(dut.uo_out.value), int(dut.uio_out.value), int(dut.uio_oe.value)
        except ValueError:
            dbg = ""
            if self.lockstep:
                e0 = self.top.u_eng0
                dbg = " ".join(f"{n}={getattr(e0, n).value}" for n in
                               ("enabled", "fetching", "pc", "row", "out", "oe", "osr", "oc", "tx_n"))
            raise AssertionError(f"t={self.t}: X on pads uo={dut.uo_out.value} "
                                 f"uio={dut.uio_out.value}/{dut.uio_oe.value} {dbg}") from None
        if self.lockstep and self.compare:
            m_uo = self.model.uo_out()
            m_out, m_oe = self.model.uio()
            if (s.uo & 0x7F, s.uio_out, s.uio_oe) != (m_uo, m_out, m_oe):
                raise AssertionError(
                    f"t={self.t}: RTL uo={s.uo & 0x7F:02x} uio={s.uio_out:02x}/{s.uio_oe:02x} "
                    f"model uo={m_uo:02x} uio={m_out:02x}/{m_oe:02x}")
        self.resolve()
        ui = sum(self.level[f"ui{i}"] << i for i in range(8))
        uio = sum(self.level[f"uio{i}"] << i for i in range(8))
        dut.ui_in.value = ui
        dut.uio_in.value = uio
        ev = self._events() if self.lockstep else None
        await RisingEdge(dut.clk)
        if self.lockstep:
            self.model.ui_in, self.model.uio_in = ui, uio
            self.model.buf.host_read = bool(ev["bre"])
            self.model.step()
            self._mirror(ev)
            if self.compare:
                SUITE_COVERAGE.track(self.model)
            if self.on_step:
                self.on_step()
        for p in self.peers:
            p.tick()
        for n, tr in self.traces.items():
            tr.append(self.level[n])
        self.t += 1

    def _events(self):
        h = self.top.u_host
        ev = {"ctrl": int(h.ctrl_we.value), "push": int(h.push.value), "pop": int(h.pop.value),
              "reg": int(h.reg_we.value), "fclr": int(h.flag_clr.value),
              "bwe": int(h.bmem_we.value), "bre": int(h.bmem_re.value)}
        if ev["bwe"]:
            ev["row"], ev["row_data"] = int(h.imem_waddr.value), int(h.imem_wdata.value)
        if ev["ctrl"]:
            ev["run"], ev["restart"] = int(h.ctrl_run.value), int(h.ctrl_restart.value)
        if ev["push"]:
            ev["push_data"] = int(h.push_data.value)
        if ev["pop"]:
            heads = str(h.rx_head.value)    # the other engine's half may still be X
            ev["heads"] = {e: int(heads[16 * (1 - e):16 * (2 - e)], 2) for e in range(2)
                           if ev["pop"] >> e & 1}
        if ev["reg"]:
            ev["reg_idx"], ev["reg_data"] = int(h.reg_idx.value), int(h.reg_wdata.value)
        return ev

    def _mirror(self, ev):
        m = self.model
        n = len(m.engines)
        if ev["bwe"]:
            m.buf.write_row(ev["row"], ev["row_data"])
        for e in range(n):
            bit = 1 << e
            if ev["push"] & bit:
                m.push(e, ev["push_data"])
            if ev["pop"] & bit:
                w = m.pop(e)
                if w != ev["heads"][e]:
                    raise AssertionError(f"t={self.t}: engine {e} pop RTL={ev['heads'][e]:#06x} model={w}")
            fclr = ev["fclr"] >> (8 * e) & 0xFF
            if fclr:
                m.clear_flags(e, fclr)
            if ev["reg"] & bit and ev["reg_idx"] < 6:
                m.set_reg(e, ev["reg_idx"], ev["reg_data"])
            if ev["ctrl"]:
                eng = m.engines[e]
                eng.control(ev["run"] & bit, ev["restart"] & bit)
                if ev["restart"] & bit:
                    m.buf.restart(e)

    async def run(self, cycles=None, until=None, limit=2_000_000):
        if cycles is not None:
            for _ in range(cycles):
                await self.cycle()
            return
        for _ in range(limit):
            if until():
                return
            await self.cycle()
        raise AssertionError("simulation limit reached")

    # ---- host helpers ---------------------------------------------------------
    async def host_do(self, tx):
        t = self.host.submit(tx)
        await self.run(until=lambda: t.done, limit=200_000)
        return t.rx

    async def load(self, e, prog):
        rows = []
        for w in prog.words:
            rows += [(w >> (8 * k)) & 0xFF for k in range(7, -1, -1)]
        await self.host_do([0x30 + e, 0] + rows)
        cfg = prog.config
        await self.host_do(write_regs(ebase(e), [cfg.entry]))
        await self.host_do(write_regs(ebase(e) + 0x03, config_words(cfg)))
        await self.host_do(write_regs(0x17 + e, [cfg.timeout]))
        for phys, (vpin, inv) in cfg.outputs.items():
            if vpin == "irq":
                sel = 1 | int(inv) << 1 | 1 << 7
            else:
                sel = 1 | int(inv) << 1 | e << 2 | vpin << 4
            await self.host_do(write_regs(0x08 + PHYS_OUT[phys], [sel]))

    async def load_all(self, settle=30):
        for e, p in enumerate(self.programs):
            await self.load(e, p)
        await self.run(settle)
        self.compare = True

    async def start(self, mask=None):
        if mask is None:
            mask = (1 << len(self.programs)) - 1
        await self.host_do([0x04, mask, mask])


async def make_board(dut, programs, open_drain=(), rise=0):
    Clock(dut.clk, CLK_PS, unit="ps").start()
    dut.ena.value = 1
    dut.ui_in.value = 0x80
    dut.uio_in.value = 0xFF if open_drain else 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    return RtlBoard(dut, programs, open_drain, rise)

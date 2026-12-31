# SPDX-License-Identifier: Apache-2.0
"""Random program generator and stimulus for the RTL-vs-golden-model fuzzer.

Each case is two engines with random valid rows and random configuration. The
pads see random input levels, the host pushes, pops and writes R0-R5 at random,
and RtlBoard compares every pad every cycle against the golden model. At the
end the engines are stopped and their architectural state is read back over
the host interface and compared as well.
"""

import random

from sw.asm import isa
from sw.asm.asm import EngineConfig, Program, VPinConfig
from sw.tests.harness import GenPeer
from tre_tb import Coverage, HostAgent, ebase, read_regs, w16, words_from, write_regs

HOST_PINS = ("ui5", "ui6", "ui7")

# Generator bias, tuned with model-only runs so that random programs keep
# moving instead of stalling on a wait that never comes true or spinning in a
# short loop. Branches mostly jump forward and the last row jumps back near the
# top, so each lap of the program passes most rows and evaluates most of their
# predicates; a stalled engine is restarted by the host (HostChaos).
P_WAIT_TRUE = 0.35
P_WAIT_LIVE = 0.4               # waits on a virtual pin that sees pad noise
P_BRANCH_CORE = 0.6             # branches on engine state rather than pins
P_BRANCH_NEVER = 0.15
# engine-state predicates: TICK..SIG3, LUTs, CRC match, run length
CORE_PREDS = list(range(isa.P_TICK, isa.P_LEVEL0)) + list(range(isa.P_LUT0, isa.P_LAST_DEFINED + 1))
P_BRANCH_BACK = 0.1
NOISY_PADS = list(range(5)) + list(range(8, 16))   # ui0-ui4 and uio0-uio7 (PHYS_IN order)


def live_preds(cfg, noisy):
    """Level, rise, fall and edge predicates of virtual pins fed by noisy pads."""
    out = []
    for v, vp in enumerate(cfg.vpins):
        if vp.sel is not None and vp.sel in noisy:
            out += [isa.P_LEVEL0 + v, isa.P_RISE0 + v, isa.P_FALL0 + v, isa.P_EDGE0 + v]
    return out


def random_row(rng, n_rows, pc, live=()):
    """One valid 64-bit row at address `pc`. The last row branches
    unconditionally so the PC never leaves the loaded rows."""
    last = pc == n_rows - 1
    while True:
        back = last or pc == n_rows - 2 or rng.random() < P_BRANCH_BACK
        r = rng.random()
        f = {
            "w_pred": isa.P_TRUE if r < P_WAIT_TRUE else
                      rng.choice(live) if live and r < P_WAIT_TRUE + P_WAIT_LIVE else
                      rng.choice(CORE_PREDS),
            "w_inv": rng.randint(0, 1),
            "pa_pin": rng.randint(0, 7), "pa_tgt": rng.randint(0, 1), "pa_src": rng.randint(0, 7),
            "pb_pin": rng.randint(0, 7), "pb_tgt": rng.randint(0, 1), "pb_src": rng.randint(0, 7),
            "tmr": rng.choice([0, 0, 0] + list(range(1, 8))),
            "dp_op": rng.randint(0, 15), "dp_a": rng.randint(0, 7), "dp_b": rng.randint(0, 7),
            "br_pred": rng.choice(CORE_PREDS) if rng.random() < P_BRANCH_CORE else
                       rng.randint(0, isa.P_LAST_DEFINED),
            "br_inv": rng.randint(0, 1),
            "tgt": rng.randrange(min(4, n_rows)) if last else
                   rng.randrange(n_rows) if back else rng.randrange(pc + 2, n_rows),
            "is": 0, "imm": 0, "rsvd": 0,
        }
        if f["w_pred"] == isa.P_TRUE:
            f["w_inv"] = 0  # a never-true wait only stalls the engine
        op = f["dp_op"]
        if op == isa.OP_ACC:
            f["dp_a"], f["dp_b"] = rng.randint(0, isa.ACC_BANK1), 0
        elif op == isa.OP_CTL:          # mostly arm the trap: it gets stalled engines moving
            r = rng.random()
            f["dp_a"] = isa.CTL_TRAP_ON if r < 0.5 else isa.CTL_WIDE_ON if r < 0.75 else rng.choice(isa.CTL_OPS)
        elif op in (isa.OP_FLAG, isa.OP_SIG):
            f["dp_a"], f["dp_b"] = rng.randint(0, 1), rng.randint(0, 3)
        elif op == isa.OP_MATCH:
            f["dp_a"] = rng.randrange(isa.NUM_REGS)
        if (op in isa.IMM_OPS or op == isa.OP_CTL and f["dp_a"] == isa.CTL_SEEK) and rng.random() < 0.4:
            f["is"], f["imm"] = 1, rng.randint(0, 255)
        if rng.random() < P_BRANCH_NEVER:
            f["br_pred"], f["br_inv"] = isa.P_TRUE, 1
        if last:
            f["br_pred"], f["br_inv"] = isa.P_TRUE, 0
        try:
            return isa.encode(**f)
        except isa.EncodingError:
            continue


def random_config(rng, n_rows):
    c = EngineConfig()
    c.entry = rng.randrange(n_rows)
    c.out_bits, c.in_bits = rng.randint(1, 16), rng.randint(1, 16)
    c.lanes = rng.choice([2, 4])
    if rng.random() < 0.7:              # mostly the widths the assembler accepts
        c.out_bits, c.in_bits = (max(1, b // c.lanes) * c.lanes for b in (c.out_bits, c.in_bits))
    c.out_msb, c.in_msb = rng.random() < 0.5, rng.random() < 0.5
    c.fill = rng.randint(0, 1)
    c.autopull, c.autopush = rng.random() < 0.5, rng.random() < 0.5
    if rng.random() < 0.6:
        c.trap_pred, c.trap_vec = rng.randint(0, isa.P_LAST_DEFINED), rng.randrange(n_rows)
    if rng.random() < 0.3:
        c.resync_pred = rng.randint(0, isa.P_LAST_DEFINED)
    c.lut = [(rng.randint(0, isa.P_LAST_LUT_INPUT), rng.randint(0, isa.P_LAST_LUT_INPUT), rng.randint(0, 15))
             for _ in range(4)]
    c.vpins = []
    for _ in range(isa.NUM_VPINS):
        if rng.random() < 0.15:
            c.vpins.append(VPinConfig())
        else:
            sel = rng.choice(NOISY_PADS) if rng.random() < 0.7 else rng.randint(0, 23)
            c.vpins.append(VPinConfig(sel=sel, inv=rng.random() < 0.3,
                                      filt=rng.choice(isa.FILTER_LENGTHS)))
    c.crc_width = rng.randint(1, 16)
    c.crc_poly = rng.randint(0, 0xFFFF)
    c.crc_residue = rng.randint(0, 0xFFFF)
    c.crc1_width = rng.randint(1, 16)
    c.crc1_poly, c.crc1_residue = rng.randint(0, 0xFFFF), rng.randint(0, 0xFFFF)
    c.crc_src = rng.choice(["in", "out", "both"])
    c.rl_src, c.rl_mode = rng.choice(["in", "out"]), rng.choice(["ones", "equal"])
    c.rl_len = rng.randint(1, 3) if rng.random() < 0.6 else rng.randint(1, 8)
    c.regs = [rng.randint(0, 0xFFFF) for _ in range(isa.NUM_REGS)]
    # short timer reloads keep TICK-driven rows busy within a short run
    for r in range(4):
        if rng.random() < 0.7:
            c.regs[r] = rng.randint(0, 20)
    c.outputs = {}
    # level sources (RX not empty, TX not full) and single flags toggle the
    # IRQ often; a random mask is usually stuck high on some sticky flag
    c.irq_mask = rng.choice([1 << 7, 1 << 8, 1 << rng.randrange(7), rng.randrange(1 << 10)])
    if rng.random() < 0.7:
        c.timeout, c.watchdog = rng.randint(1, 3), rng.random() < 0.3
        if c.watchdog and rng.random() < 0.5:
            c.irq_mask = 1 << 9
    c.buf_tx, c.buf_rx = rng.random() < 0.5, rng.random() < 0.5
    return c


def random_case(seed, n_rows=24, n_eng=2):
    rng = random.Random(seed)
    progs = [Program([], random_config(rng, n_rows), {}, []) for _ in range(n_eng)]
    for phys in isa.PHYS_OUT:
        if rng.random() < 0.7:
            e = rng.randrange(n_eng)
            progs[e].config.outputs[phys] = (rng.randrange(isa.NUM_VPINS), rng.random() < 0.3)
    if rng.random() < 0.85:         # the chip IRQ on one output, compared every cycle
        phys = rng.choice(list(isa.PHYS_OUT))
        for p in progs:
            p.config.outputs.pop(phys, None)
        progs[0].config.outputs[phys] = ("irq", rng.random() < 0.5)
        progs[1].config.irq_mask = 0    # one engine's sources, so the OR is not stuck high
    driven = {isa.PHYS_IN[p] for prog in progs for p in prog.config.outputs if p.startswith("uio")}
    noisy = set(NOISY_PADS) - driven
    for p in progs:
        live = live_preds(p.config, noisy)
        if live and p.config.trap_pred is not None and rng.random() < 0.7:
            p.config.trap_pred = rng.choice(live)
        p.words[:] = [random_row(rng, n_rows, i, live) for i in range(n_rows)]
    return rng, progs


class PadNoise(GenPeer):
    """Random levels on the input-only pins and on uio pins no engine drives."""

    def __init__(self, rng, pins, mean_hold=12):
        super().__init__()
        self.rng, self.pins, self.mean = rng, list(pins), mean_hold

    def proc(self):
        while True:
            for p in self.pins:
                if self.rng.random() < 0.5:
                    self.set(p, self.rng.randint(0, 1))
            yield self.rng.randint(1, 2 * self.mean)


class HostChaos(HostAgent):
    """HostAgent plus random R0-R5 writes, flag clears and restarts at a random entry row.
    `stop()` lets the current transaction finish, then the agent goes quiet."""

    STALL = 300                         # cycles without progress before a restart

    def __init__(self, host, rng, n_eng, n_rows, cov=None):
        super().__init__(host, poll=30)
        self.rng, self.n_eng, self.n_rows, self.cov = rng, n_eng, n_rows, cov
        self.quit, self.quiet = False, False
        self.kicks = 0

    def kick(self, e):
        """Stop engine e, give it a new entry row, restart it; the others keep running."""
        others = ((1 << self.n_eng) - 1) & ~(1 << e)
        yield from self.txn([0x04, others, 0x00])
        entry = self.rng.randrange(self.n_rows)
        yield from self.txn(write_regs(ebase(e), [entry]))
        # configuration is not mirrored by the board; it is used only at restart
        self.board.model.engines[e].cfg.entry = entry
        yield from self.txn([0x04, (1 << self.n_eng) - 1, 1 << e])
        self.kicks += 1

    def stop(self):
        self.quit = True

    def proc(self):
        while not self.quit:
            e = self.rng.randrange(self.n_eng)
            r = self.rng.random()
            now = self.board.model.cycle
            stalled = [i for i in range(self.n_eng)
                       if self.cov and now - self.cov.progress[i] > self.STALL]
            if stalled:
                self.cov.progress[stalled[0]] = now
                yield from self.kick(stalled[0])
            elif r < 0.35:
                tx_n, _ = yield from self.status(e)
                n = min(4 - tx_n, self.rng.randint(1, 3))
                if n > 0:
                    yield from self.txn([0x10 + e] + w16([self.rng.randint(0, 0xFFFF) for _ in range(n)]))
            elif r < 0.7:
                _, rx_n = yield from self.status(e)
                if rx_n:
                    yield from self.txn([0x20 + e] + [0] * (2 * self.rng.randint(1, rx_n)))
            elif r < 0.8:
                reg = self.rng.randrange(isa.NUM_REGS)
                yield from self.txn(write_regs(ebase(e) + 0x15 + reg, [self.rng.randint(0, 0xFFFF)]))
            elif r < 0.88:
                yield from self.txn(write_regs(ebase(e) + 0x02, [self.rng.randrange(0x100)]))
            elif r < 0.95:
                yield from self.kick(e)
            else:
                yield self.rng.randint(1, 200)
        self.quiet = True
        while True:
            yield 1000


def fill_buffer(board, rng):
    """Random words in the buffer memory of the chip and the model: a SEEK can
    reach words that no host wrote, and those are X in simulation."""
    mem = board.top.u_buf.i_sram.i_SRAM_1P_behavioral_bm_bist.memory
    words = board.model.buf.mem
    words[:] = [rng.randint(0, 0xFFFF) for _ in words]
    for row in range(256):
        mem[row].value = int("".join(f"{w:04x}" for w in words[4 * row:4 * row + 4]), 16)


async def check_state(board):
    """Read stopped-engine state over the host and compare it with the model."""
    m = board.model
    for e, eng in enumerate(m.engines):
        rx = await board.host_do(read_regs(ebase(e) + 0x01, 2))
        status, flags = words_from(rx, 2)
        rx = await board.host_do(read_regs(ebase(e) + 0x15, isa.NUM_REGS))
        regs = words_from(rx, 2)
        want_status = eng.pc | len(eng.txf) << 8 | len(eng.rxf) << 11 | int(eng.enabled) << 14
        want_flags = m.flags(e)
        rx = await board.host_do(read_regs(ebase(e) + 0x1D, 1))
        want_status |= (m.buf.tx_level(e) | m.buf.rx_level(e) << 8) << 16
        got = (status | words_from(rx, 2)[0] << 16, flags, regs)
        want = (want_status, want_flags, [r & 0xFFFF for r in eng.r])
        assert got == want, (f"engine {e} state: RTL levels/status={got[0]:#010x} flags={flags:#04x} "
                             f"regs={[hex(r) for r in regs]} / model status={want_status:#06x} "
                             f"flags={want_flags:#04x} regs={[hex(r) for r in want[2]]}")

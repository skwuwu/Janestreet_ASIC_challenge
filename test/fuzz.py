# SPDX-License-Identifier: Apache-2.0
"""Random program generator and stimulus for the RTL-vs-golden-model fuzzer.

Each case is two engines with random valid rows and random configuration. The
pads see random input levels, the host pushes, pops and writes R0-R5 at random,
and RtlBoard compares every pad every cycle against the golden model. At the
end the engines are stopped and their architectural state is read back over
the host interface and compared as well.
"""

import random
from collections import Counter

from sw.asm import isa
from sw.asm.asm import EngineConfig, Program, VPinConfig
from sw.tests.harness import GenPeer
from tre_tb import HostAgent, ebase, read_regs, w16, words_from, write_regs

HOST_PINS = ("ui5", "ui6", "ui7")

# Generator bias, tuned with model-only runs so that random programs keep
# moving instead of stalling on a wait that never comes true or spinning in a
# one-row loop.
P_WAIT_TRUE = 0.75
P_BRANCH_NEVER = 0.5


def random_row(rng, n_rows, last):
    """One valid 64-bit row. `last` forces an unconditional branch so the PC
    never leaves the loaded rows."""
    while True:
        f = {
            "w_pred": isa.P_TRUE if rng.random() < P_WAIT_TRUE else rng.randint(0, isa.P_LAST_DEFINED),
            "w_inv": rng.randint(0, 1),
            "pa_pin": rng.randint(0, 7), "pa_tgt": rng.randint(0, 1), "pa_src": rng.randint(0, 7),
            "pb_pin": rng.randint(0, 7), "pb_tgt": rng.randint(0, 1), "pb_src": rng.randint(0, 7),
            "tmr": rng.choice([0, 0, 0] + list(range(1, 8))),
            "dp_op": rng.randint(0, 15), "dp_a": rng.randint(0, 7), "dp_b": rng.randint(0, 7),
            "br_pred": rng.randint(0, isa.P_LAST_DEFINED), "br_inv": rng.randint(0, 1),
            "tgt": rng.randrange(n_rows), "is": 0, "imm": 0, "rsvd": 0,
        }
        if f["w_pred"] == isa.P_TRUE:
            f["w_inv"] = 0  # a never-true wait only stalls the engine
        op = f["dp_op"]
        if op == isa.OP_ACC:
            f["dp_a"], f["dp_b"] = rng.randint(0, isa.ACC_SHIFT), 0
        elif op == isa.OP_CTL:
            f["dp_a"] = rng.randint(0, isa.CTL_STUFF)
        elif op in (isa.OP_FLAG, isa.OP_SIG):
            f["dp_a"], f["dp_b"] = rng.randint(0, 1), rng.randint(0, 3)
        elif op == isa.OP_MATCH:
            f["dp_a"] = rng.randrange(isa.NUM_REGS)
        if op in isa.IMM_OPS and rng.random() < 0.4:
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
    c.out_msb, c.in_msb = rng.random() < 0.5, rng.random() < 0.5
    c.fill = rng.randint(0, 1)
    c.autopull, c.autopush = rng.random() < 0.5, rng.random() < 0.5
    if rng.random() < 0.3:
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
            c.vpins.append(VPinConfig(sel=rng.randint(0, 23), inv=rng.random() < 0.3,
                                      filt=rng.choice(isa.FILTER_LENGTHS)))
    c.crc_width = rng.randint(1, 16)
    c.crc_poly = rng.randint(0, 0xFFFF)
    c.crc_residue = rng.randint(0, 0xFFFF)
    c.crc_src = rng.choice(["in", "out", "both"])
    c.rl_src, c.rl_mode = rng.choice(["in", "out"]), rng.choice(["ones", "equal"])
    c.rl_len = rng.randint(1, 8)
    c.regs = [rng.randint(0, 0xFFFF) for _ in range(isa.NUM_REGS)]
    # short timer reloads keep TICK-driven rows busy within a short run
    for r in range(4):
        if rng.random() < 0.7:
            c.regs[r] = rng.randint(0, 20)
    c.outputs = {}
    # level sources (RX not empty, TX not full) and single flags toggle the
    # IRQ often; a random mask is usually stuck high on some sticky flag
    c.irq_mask = rng.choice([1 << 7, 1 << 8, 1 << rng.randrange(7), rng.randrange(1 << 9)])
    return c


def random_case(seed, n_rows=24, n_eng=2):
    rng = random.Random(seed)
    progs = []
    for _ in range(n_eng):
        words = [random_row(rng, n_rows, last=(i == n_rows - 1)) for i in range(n_rows)]
        progs.append(Program(words, random_config(rng, n_rows), {}, []))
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
    return rng, progs


def row_coverage(progs, visited):
    """Datapath ops, predicates and timer actions of the rows the engines visited."""
    cov = Counter()
    for e, p in enumerate(progs):
        for pc in visited[e]:
            f = isa.decode(p.words[pc])
            cov[("op", f["dp_op"])] += 1
            cov[("wait", f["w_pred"])] += 1
            cov[("br", f["br_pred"])] += 1
            cov[("tmr", f["tmr"])] += 1
    return cov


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

    def __init__(self, host, rng, n_eng, n_rows):
        super().__init__(host, poll=30)
        self.rng, self.n_eng, self.n_rows = rng, n_eng, n_rows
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
            if r < 0.35:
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
                yield from self.txn(write_regs(ebase(e) + 0x02, [self.rng.randrange(0x80)]))
            elif r < 0.95:
                yield from self.kick(e)
            else:
                yield self.rng.randint(1, 200)
        self.quiet = True
        while True:
            yield 1000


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
        got = (status, flags, regs)
        want = (want_status, want_flags, [r & 0xFFFF for r in eng.r])
        assert got == want, (f"engine {e} state: RTL status={status:#06x} flags={flags:#04x} "
                             f"regs={[hex(r) for r in regs]} / model status={want_status:#06x} "
                             f"flags={want_flags:#04x} regs={[hex(r) for r in want[2]]}")

"""Cycle-accurate golden model of the Transition-Row Engine (docs/arch/isa.md v0.2).

One call to System.step() is one clock cycle: every engine evaluates its current
row against registered (pre-state) values, then all registers update at the edge.
"""

from collections import deque

from . import isa


def _mask(bits):
    return (1 << bits) - 1


class Engine:
    def __init__(self, program, index=0):
        self.index = index
        self.cfg = program.config
        self.imem = list(program.words) + [0] * (isa.IMEM_ROWS - len(program.words))
        self.r = list(self.cfg.regs)
        self.enabled = False
        nv = isa.NUM_VPINS
        self.filt = [0] * nv
        self.fcnt = [0] * nv
        self.prev = [0] * nv
        self.hw_flags = {"tx_underflow": 0, "rx_overflow": 0}
        self.restart()

    def restart(self):
        c = self.cfg
        self.pc = c.entry
        self.fetching = True
        self.tc = 0
        self.psel = 0
        self.t_run = False
        self.osr = _mask(16) if c.fill else 0
        self.oc = c.out_bits
        self.isr = 0
        self.ic = 0
        self.crc = 0
        self.acc_on = False
        self.bank = 0
        self.rl = 0
        self.rlb = 0
        self.z = 0
        self.out = [0] * isa.NUM_VPINS
        self.oe = [0] * isa.NUM_VPINS
        self.flags = [0] * 4
        self.trap_armed = False
        self.wide = False               # shifts move cfg.lanes bits
        self.txf = deque()
        self.rxf = deque()
        self.hw_flags = {"tx_underflow": 0, "rx_overflow": 0}
        self.hfull = 0                  # host pushed into a full TX FIFO
        self.flushed = False            # SEEK executed in this cycle
        self.seek = None                # SEEK of the previous cycle: new TX ring position
        self.wt_pre, self.wt_cnt = isa.TIMEOUT_UNIT - 1, c.timeout
        self.tmo = 0
        self.wd_flag = 0                # stopped by the watchdog
        self.halt = False               # the watchdog stops the engine in the next cycle
        self.cycles = 0
        self.rows_executed = 0

    def control(self, run, restart):
        """Host control command: a watchdog stop holds until a restart."""
        if restart:
            self.restart()
        self.enabled = bool(run) and (self.halt or not self.wd_flag)

    def release(self):
        """Watchdog stop: no row runs, all pins released, refetch if ever resumed."""
        self.halt = False
        self.enabled = False
        self.fetching = True
        self.out = [0] * isa.NUM_VPINS
        self.oe = [0] * isa.NUM_VPINS

    # ---- helpers on pre-state ------------------------------------------
    def s_bit(self):
        c = self.cfg
        return (self.osr >> (c.out_bits - 1)) & 1 if c.out_msb else self.osr & 1

    def i_bit(self):
        c = self.cfg
        return self.isr & 1 if c.in_msb else (self.isr >> (c.in_bits - 1)) & 1

    def crc_params(self):
        """Width, polynomial and residue of the selected CRC bank."""
        c = self.cfg
        if self.bank:
            return c.crc1_width, c.crc1_poly, c.crc1_residue
        return c.crc_width, c.crc_poly, c.crc_residue

    def a_bit(self):
        return (self.crc >> (self.crc_params()[0] - 1)) & 1

    def levels(self, sync2):
        lv = [0] * isa.NUM_VPINS
        for v, vp in enumerate(self.cfg.vpins):
            if vp.sel is None:
                continue
            if vp.filt:
                lv[v] = self.filt[v]
            else:
                lv[v] = sync2[vp.sel] ^ int(vp.inv)
        return lv

    def update_inputs(self, sync2, lv):
        for v, vp in enumerate(self.cfg.vpins):
            self.prev[v] = lv[v]
            if vp.sel is None or not vp.filt:
                continue
            inp = sync2[vp.sel] ^ int(vp.inv)
            if inp != self.filt[v]:
                self.fcnt[v] += 1
                if self.fcnt[v] >= vp.filt:
                    self.filt[v] = inp
                    self.fcnt[v] = 0
            else:
                self.fcnt[v] = 0

    def make_pred(self, lv, sig):
        c = self.cfg
        tick = self.t_run and self.tc == 0
        n = c.lanes if self.wide else 1
        base = [
            1, int(tick), self.s_bit(), self.i_bit(),
            int(self.oc == c.out_bits), int(self.oc == (c.out_bits - n) & 31),
            int(self.ic == c.in_bits), int(self.ic == (c.in_bits - n) & 31),
            int(not self.txf), int(len(self.rxf) >= isa.FIFO_DEPTH),
            self.z, self.a_bit(),
            (sig >> 0) & 1, (sig >> 1) & 1, (sig >> 2) & 1, (sig >> 3) & 1,
        ]
        rise = [lv[v] & (1 - self.prev[v]) for v in range(8)]
        fall = [(1 - lv[v]) & self.prev[v] for v in range(8)]
        edge = [lv[v] ^ self.prev[v] for v in range(8)]
        table = base + lv + rise + fall + edge
        for pa, pb, lut in c.lut:
            table.append((lut >> ((table[pa] << 1) | table[pb])) & 1)
        w, _, residue = self.crc_params()
        table.append(int((self.crc & _mask(w)) == (residue & _mask(w))))
        table.append(int(self.rl >= c.rl_len))
        table.append(self.tmo)
        return table, tick

    # ---- bit stream side effects ----------------------------------------
    def _crc_feed(self, x, stream):
        c = self.cfg
        if not self.acc_on or (c.crc_src != "both" and c.crc_src != stream):
            return
        w, poly, _ = self.crc_params()
        fb = x ^ ((self.crc >> (w - 1)) & 1)
        self.crc = (self.crc << 1) & _mask(w)
        if fb:
            self.crc ^= poly & _mask(w)

    def _rl_feed(self, x, stream):
        c = self.cfg
        if c.rl_src != stream:
            return
        if c.rl_mode == "ones":
            self.rl = min(self.rl + 1, 15) if x else 0
        else:
            self.rl = min(self.rl + 1, 15) if x == self.rlb else 1
            self.rlb = x

    def _load_osr(self, value):
        c = self.cfg
        m = _mask(c.out_bits)
        self.osr = (value & m) | ((~m & 0xFFFF) if c.fill else 0)
        self.oc = 0

    def _reg(self, idx):
        if idx < isa.NUM_REGS:
            return self.r[idx]
        return self.isr if idx == isa.REG_ISR else self.osr

    def _write_reg(self, idx, value, reset_count):
        value &= isa.WORD_MASK
        if idx < isa.NUM_REGS:
            self.r[idx] = value
        elif idx == isa.REG_ISR:
            self.isr = value
            if reset_count:
                self.ic = 0
        elif reset_count:
            self._load_osr(value)
        else:
            self.osr = value

    # ---- one cycle -------------------------------------------------------
    def step(self, lv, sig):
        """Evaluate and commit one cycle. Returns (sig_set, sig_clr)."""
        c = self.cfg
        sig_set = sig_clr = 0
        self.cycles += 1
        self.out_pre = list(self.out)
        self.oe_pre = list(self.oe)
        P, tick = self.make_pred(lv, sig)
        wide, n = self.wide, c.lanes if self.wide else 1
        # the next n bits, bit i for pin i of the group
        lanes = ((self.osr << (16 - c.out_bits)) & 0xFFFF) >> (16 - n) if c.out_msb else self.osr & _mask(n)
        s_pre, a_pre = self.s_bit(), self.a_bit()
        r_pre = list(self.r)
        osre_pre = self.oc == c.out_bits
        isrf_pre = self.ic == c.in_bits
        tx_empty_pre = not self.txf
        rx_full_pre = len(self.rxf) >= isa.FIFO_DEPTH

        executed = False
        f = None
        next_pc = self.pc
        trap_taken = False
        decided = []                    # (role, predicate id, value) evaluated this cycle
        halted = self.halt
        if c.trap_pred is not None and self.trap_armed and not self.fetching and not halted:
            decided.append(("trap", c.trap_pred, P[c.trap_pred]))
        if halted:
            self.release()
        elif self.fetching:
            self.fetching = False
        elif self.trap_armed and c.trap_pred is not None and P[c.trap_pred]:
            trap_taken = True
            self.trap_armed = False
            next_pc = c.trap_vec
        else:
            f = isa.decode(self.imem[self.pc])
            decided.append(("wait", f["w_pred"], P[f["w_pred"]]))
            if P[f["w_pred"]] ^ f["w_inv"]:
                executed = True
                self.rows_executed += 1
                take = P[f["br_pred"]] ^ f["br_inv"]
                decided.append(("br", f["br_pred"], P[f["br_pred"]]))
                next_pc = f["tgt"] if take else (self.pc + 1) % isa.IMEM_ROWS

        autopull = c.autopull and osre_pre and not tx_empty_pre
        autopush = c.autopush and isrf_pre and not rx_full_pre

        # pins: slot B overrides slot A on the same pin and target
        if executed:
            for slot in ("pa", "pb"):
                src = f[f"{slot}_src"]
                if src == isa.SRC_NOP:
                    continue
                pin, tgt = f[f"{slot}_pin"], f[f"{slot}_tgt"]
                lat = self.out if tgt == isa.TGT_OUT else self.oe
                cur = (self.out_pre if tgt == isa.TGT_OUT else self.oe_pre)[pin]
                lat[pin] = {isa.SRC_0: 0, isa.SRC_1: 1, isa.SRC_TOGGLE: cur ^ 1, isa.SRC_S: s_pre,
                            isa.SRC_NS: s_pre ^ 1, isa.SRC_A: a_pre, isa.SRC_NA: a_pre ^ 1}[src]
                if wide and slot == "pa" and (src == isa.SRC_S if tgt == isa.TGT_OUT
                                              else src in (isa.SRC_0, isa.SRC_1)):
                    for i in range(n):
                        lat[pin // n * n + i] = lanes >> i & 1 if tgt == isa.TGT_OUT else int(src == isa.SRC_1)

        # timer
        tmr = f["tmr"] if executed else isa.TMR_NONE
        cap_value = None
        if tmr != isa.TMR_NONE:
            if isa.TMR_LOAD_R0 <= tmr <= isa.TMR_LOAD_R0 + 3:
                self.psel = tmr - isa.TMR_LOAD_R0
                self.tc = r_pre[self.psel]
                self.t_run = True
            elif tmr == isa.TMR_HALF:
                self.tc = r_pre[self.psel] >> 1
            elif tmr == isa.TMR_STOP:
                self.t_run = False
            elif tmr == isa.TMR_CAP:
                cap_value = (r_pre[self.psel] - self.tc) & isa.WORD_MASK
                self.tc = r_pre[self.psel]
        elif self.t_run and c.resync_pred is not None and P[c.resync_pred]:
            self.tc = r_pre[self.psel] >> 1
        elif self.t_run:
            self.tc = r_pre[self.psel] if self.tc == 0 else self.tc - 1
        if cap_value is not None:
            self.r[isa.CAPTURE_REG] = cap_value

        # datapath
        op = f["dp_op"] if executed else isa.OP_NOP
        a, b = (f["dp_a"], f["dp_b"]) if executed else (0, 0)
        bval = f["imm"] if executed and f["is"] else self._reg(b)
        if op in (isa.OP_SHO, isa.OP_SHX) and not autopull:
            if self.oc < c.out_bits:
                if not wide:            # a wide shift feeds neither CRC nor run length
                    self._crc_feed(s_pre, "out")
                    self._rl_feed(s_pre, "out")
                self.oc = (self.oc + n) & 31
            fill = _mask(n) * c.fill
            if c.out_msb:
                self.osr = ((self.osr << n) | fill) & 0xFFFF
            else:
                self.osr = (self.osr >> n) | (fill << (16 - n))
        if op in (isa.OP_SHI, isa.OP_SHX):
            x = sum(lv[a // n * n + i] << i for i in range(n))
            if isrf_pre:
                self.hw_flags["rx_overflow"] = 1
            else:
                if c.in_msb:
                    self.isr = ((self.isr << n) | x) & _mask(c.in_bits)
                else:
                    top = x << (c.in_bits - n) if c.in_bits >= n else 0
                    self.isr = ((self.isr >> n) | top) & _mask(c.in_bits)
                self.ic = (self.ic + n) & 31
                if not wide:
                    self._crc_feed(x, "in")
                    self._rl_feed(x, "in")
        if op == isa.OP_PULL and not autopull:
            if tx_empty_pre:
                self.hw_flags["tx_underflow"] = 1
            else:
                self._load_osr(self.txf.popleft())
        if autopull:
            self._load_osr(self.txf.popleft())
        if op == isa.OP_PUSH and not autopush:
            if rx_full_pre:
                self.hw_flags["rx_overflow"] = 1
            else:
                word = self.isr if c.in_msb else self.isr >> ((c.in_bits - self.ic) & 31)
                self.rxf.append(word)
            self.isr, self.ic = 0, 0
        if autopush:
            self.rxf.append(self.isr)
            self.isr, self.ic = 0, 0
        if op == isa.OP_MOV:
            self._write_reg(a, bval, reset_count=True)
        elif op in (isa.OP_XOR, isa.OP_AND):
            res = (self._reg(a) ^ bval) if op == isa.OP_XOR else (self._reg(a) & bval)
            self._write_reg(a, res, reset_count=False)
            self.z = int((res & isa.WORD_MASK) == 0)
        elif op == isa.OP_DEC:
            step = (f["imm"] ^ 0x80) - 0x80 if f["is"] else -1      # ADD: signed immediate
            res = (self._reg(a) + step) & isa.WORD_MASK
            self._write_reg(a, res, reset_count=False)
            self.z = int(res == 0)
        elif op == isa.OP_MATCH:
            self.z = int(((self.isr ^ self.r[a]) & bval) == 0)
        elif op == isa.OP_CLR:
            if a == isa.REG_OSR:
                self.osr = _mask(16) if c.fill else 0
                self.oc = c.out_bits
            else:
                self._write_reg(a, 0, reset_count=True)
        elif op == isa.OP_ACC:
            w = _mask(self.crc_params()[0])
            if a == isa.ACC_CLR:
                self.crc = 0
            elif a == isa.ACC_SET:
                self.crc = w
            elif a == isa.ACC_INV:
                self.crc ^= w
            elif a == isa.ACC_ON:
                self.acc_on = True
            elif a == isa.ACC_OFF:
                self.acc_on = False
            elif a == isa.ACC_SHIFT:
                self.crc = (self.crc << 1) & w
            else:
                self.bank = a - isa.ACC_BANK0
        elif op == isa.OP_FLAG:
            self.flags[b] = a
        elif op == isa.OP_SIG:
            if a:
                sig_set |= 1 << b
            else:
                sig_clr |= 1 << b
        elif op == isa.OP_CTL:
            if a == isa.CTL_TRAP_ON:
                self.trap_armed = True
            elif a == isa.CTL_TRAP_OFF:
                self.trap_armed = False
            elif a in (isa.CTL_WIDE_OFF, isa.CTL_WIDE_ON):
                self.wide = a == isa.CTL_WIDE_ON
            elif a == isa.CTL_STUFF:
                if c.rl_mode == "ones":
                    self.rl = 0
                else:
                    self.rl, self.rlb = 1, self.rlb ^ 1
            elif a == isa.CTL_SEEK:
                self.txf.clear()
                self.flushed = True
                self.seek = bval & 0xFF
        self._timeout(op == isa.OP_CTL and a == isa.CTL_KICK)

        self.pc = next_pc
        self.last = {"executed": executed, "trap": trap_taken, "decided": decided,
                     "op": f["dp_op"] if executed else None, "tmr": f["tmr"] if executed else None}
        return sig_set, sig_clr


    def _timeout(self, kick):
        c = self.cfg
        if kick:
            self.wt_pre, self.wt_cnt, self.tmo = isa.TIMEOUT_UNIT - 1, c.timeout, 0
        elif self.wt_pre:
            self.wt_pre -= 1
        else:
            self.wt_pre = isa.TIMEOUT_UNIT - 1
            self.wt_cnt = (self.wt_cnt - 1) & 0xFFFF
            if c.timeout and self.wt_cnt == 0:
                self.wt_cnt = c.timeout
                if self.tmo and c.watchdog:
                    self.halt = True
                    self.wd_flag = 1
                self.tmo = 1


class Buffer:
    """FIFO extension (docs/arch/isa.md section 8.2, src/tre_buf.v), cycle accurate:
    a TX and an RX ring per engine in one single-port memory of 1024 words, one
    access per cycle. Reads take three cycles: access, word select, delivery."""

    def __init__(self, engines):
        self.engines = engines
        self.mem = [0] * isa.BUF_WORDS
        n = len(engines)
        self.tx_wr, self.tx_rd, self.rx_wr, self.rx_rd = [0] * n, [0] * n, [0] * n, [0] * n
        self.hold = [deque() for _ in range(n)]     # first two words of the RX ring, for the host
        self.slot = None                # host write waiting for the port: (address, words)
        self.r1 = self.r2 = None        # reads in flight: (rx, engine, word)
        self.host_read = False          # a host row read takes the port in this cycle
        self.tx_full = [False] * n      # as of the start of the last cycle

    @staticmethod
    def base(e, rx):
        return (e * 2 + rx) * isa.RING_WORDS

    def tx_level(self, e):
        return (self.tx_wr[e] - self.tx_rd[e]) % isa.RING_WORDS

    def rx_level(self, e):
        return (self.rx_wr[e] - self.rx_rd[e]) % isa.RING_WORDS

    def restart(self, e):
        self.tx_wr[e] = self.tx_rd[e] = self.rx_wr[e] = self.rx_rd[e] = 0
        self.hold[e].clear()
        for r in ("r1", "r2"):
            if getattr(self, r) and getattr(self, r)[1] == e:
                setattr(self, r, None)

    # ---- host strobes, after the step of their cycle
    def push(self, e, word):
        if self.tx_full[e]:
            return False
        self.flush_slot()
        self.slot = (self.base(e, 0) + self.tx_wr[e], [word & isa.WORD_MASK])
        self.tx_wr[e] = (self.tx_wr[e] + 1) % isa.RING_WORDS
        self.tx_full[e] = self.tx_level(e) == isa.RING_WORDS - 1
        return True

    def pop(self, e):
        if not self.hold[e]:
            return None
        self.rx_rd[e] = (self.rx_rd[e] + 1) % isa.RING_WORDS
        return self.hold[e].popleft()

    def flush_slot(self):
        """Two host writes in one cycle: only behavioral test hosts do that."""
        if self.slot:
            addr, words = self.slot
            self.mem[addr:addr + len(words)] = words
            self.slot = None

    def write_row(self, row, value):
        self.flush_slot()
        self.slot = (4 * row, [value >> 16 * (3 - k) & isa.WORD_MASK for k in range(4)])

    # ---- one cycle
    def request(self):
        """The access of this cycle, from the state at its start: (kind, engine)."""
        if self.slot:
            return "slot", None
        if self.host_read:
            return "host", None
        n = range(len(self.engines))
        busy = [r[:2] for r in (self.r1, self.r2) if r]
        for e in n:
            if self.engines[e].cfg.buf_rx and self.engines[e].rxf \
                    and self.rx_level(e) < isa.RING_WORDS - 1:
                return "drain", e
        for e in n:
            if self.engines[e].cfg.buf_tx and len(self.engines[e].txf) < isa.FIFO_DEPTH \
                    and self.tx_level(e) and (0, e) not in busy:
                return "refill", e
        for e in n:
            if self.engines[e].cfg.buf_rx and self.rx_level(e) > len(self.hold[e]) < 2 \
                    and (1, e) not in busy:
                return "fetch", e
        return None, None

    def begin(self):
        """Before the engines step: everything decided on the state at the start."""
        self.req = self.request()
        self.seeks = [e.seek for e in self.engines]
        self.tx_full = [self.tx_level(e) == isa.RING_WORDS - 1 for e in range(len(self.engines))]

    def end(self):
        """After the engines step: move the words."""
        kind, e = self.req
        mod = isa.RING_WORDS
        if self.r2:                                 # delivery
            rx, re, w = self.r2
            if rx:
                self.hold[re].append(w)
            elif self.seeks[re] is None and not self.engines[re].flushed:
                self.engines[re].txf.append(w)
        self.r2, self.r1 = self.r1, None
        if kind == "slot":
            self.flush_slot()
        elif kind == "drain":
            self.mem[self.base(e, 1) + self.rx_wr[e]] = self.engines[e].rxf.popleft()
            self.rx_wr[e] = (self.rx_wr[e] + 1) % mod
        elif kind == "refill":
            self.r1 = (0, e, self.mem[self.base(e, 0) + self.tx_rd[e]])
            self.tx_rd[e] = (self.tx_rd[e] + 1) % mod
        elif kind == "fetch":
            self.r1 = (1, e, self.mem[self.base(e, 1) + (self.rx_rd[e] + len(self.hold[e])) % mod])
        for i, a in enumerate(self.seeks):
            if a is not None:                       # drop reads of the old position
                self.tx_rd[i] = a
                self.r1 = None if self.r1 and self.r1[:2] == (0, i) else self.r1
                self.r2 = None if self.r2 and self.r2[:2] == (0, i) else self.r2
        self.host_read = False


class System:
    """A chip: engines, input synchronizers, crossbars, host FIFO access."""

    def __init__(self, programs):
        if not 1 <= len(programs) <= isa.MAX_ENGINES:
            raise ValueError("1-4 engines")
        self.engines = [Engine(p, i) for i, p in enumerate(programs)]
        self.buf = Buffer(self.engines)
        self.sig = 0
        self.sync1 = [0] * 24
        self.sync2 = [0] * 24
        self.ui_in = 0
        self.uio_in = 0
        self.cycle = 0
        self.outmap = {}
        for e, p in enumerate(programs):
            for phys, (vpin, inv) in p.config.outputs.items():
                if phys in self.outmap:
                    raise ValueError(f"{phys} driven by two engines")
                self.outmap[phys] = (e, vpin, inv)
        self.host_flags = {"tx_full": 0}
        self.irq = self.irq_next = 0    # IRQ output, two registers after its sources

    # ---- host interface ---------------------------------------------------
    def start(self, *idx):
        for i in idx or range(len(self.engines)):
            e = self.engines[i]
            e.restart()
            self.buf.restart(i)
            e.enabled = True

    def stop(self, *idx):
        for i in idx or range(len(self.engines)):
            self.engines[i].enabled = False

    def push(self, e, word):
        if self.engines[e].cfg.buf_tx:
            ok = self.buf.push(e, word)
            self.engines[e].hfull |= not ok
            return ok
        if self.engines[e].flushed:     # arrives in the cycle of a SEEK
            return False
        f = self.engines[e].txf
        if len(f) >= isa.FIFO_DEPTH:
            self.host_flags["tx_full"] = 1
            self.engines[e].hfull = 1
            return False
        f.append(word & isa.WORD_MASK)
        return True

    def pop(self, e):
        if self.engines[e].cfg.buf_rx:
            return self.buf.pop(e)
        f = self.engines[e].rxf
        return f.popleft() if f else None

    def set_reg(self, e, r, value):
        self.engines[e].r[r] = value & isa.WORD_MASK

    def flags(self, e):
        """Engine flags register: F0-F3, TX underflow, RX overflow, host push to full,
        watchdog stop."""
        eng = self.engines[e]
        return (sum(f << i for i, f in enumerate(eng.flags)) | eng.hw_flags["tx_underflow"] << 4
                | eng.hw_flags["rx_overflow"] << 5 | eng.hfull << 6 | eng.wd_flag << 7)

    def clear_flags(self, e, mask):
        """Host write-1-to-clear of the flags register."""
        eng = self.engines[e]
        for i in range(4):
            if mask >> i & 1:
                eng.flags[i] = 0
        if mask & 0x10:
            eng.hw_flags["tx_underflow"] = 0
        if mask & 0x20:
            eng.hw_flags["rx_overflow"] = 0
        if mask & 0x40:
            eng.hfull = 0
        if mask & 0x80:
            eng.wd_flag = 0

    def irq_level(self):
        """OR over engines of masked flags, a word for the host, room for host words."""
        for e, eng in enumerate(self.engines):
            m = eng.cfg.irq_mask
            rx = self.buf.hold[e] if eng.cfg.buf_rx else eng.rxf
            tx = self.buf.tx_level(e) < isa.RING_WORDS // 2 if eng.cfg.buf_tx \
                else len(eng.txf) < isa.FIFO_DEPTH
            if self.flags(e) & m & 0x7F or m >> 7 & 1 and rx or m >> 8 & 1 and tx \
                    or m >> 9 & 1 and eng.wd_flag:
                return 1
        return 0

    # ---- pads ---------------------------------------------------------------
    def pin_out(self, phys):
        """(out, oe) driven on a physical output pin, or None if unmapped."""
        if phys not in self.outmap:
            return None
        e, v, inv = self.outmap[phys]
        if v == "irq":
            return self.irq ^ int(inv), 1
        eng = self.engines[e]
        return eng.out[v] ^ int(inv), eng.oe[v]

    def uo_out(self):
        val = 0
        for i in range(7):
            p = self.pin_out(f"uo{i}")
            if p:
                val |= p[0] << i
        return val

    def uio(self):
        out = oe = 0
        for i in range(8):
            p = self.pin_out(f"uio{i}")
            if p:
                out |= p[0] << i
                oe |= p[1] << i
        return out, oe

    # ---- clock --------------------------------------------------------------
    def step(self):
        irq = self.irq_level()
        self.buf.begin()
        for e in self.engines:
            e.flushed, e.seek = False, None
        sig_set = sig_clr = 0
        uo = self.uo_out()
        level_sets = [e.levels(self.sync2) for e in self.engines]
        for e, lv in zip(self.engines, level_sets):
            if e.enabled:
                s, c = e.step(lv, self.sig)
                sig_set |= s
                sig_clr |= c
            elif e.halt:
                e.release()
        for e, lv in zip(self.engines, level_sets):
            e.update_inputs(self.sync2, lv)
        self.buf.end()
        self.sig = (self.sig & ~sig_clr) | sig_set
        pads = [(self.ui_in >> i) & 1 for i in range(8)] + \
               [(self.uio_in >> i) & 1 for i in range(8)] + \
               [(uo >> i) & 1 for i in range(8)]
        self.sync2 = self.sync1
        self.sync1 = pads
        self.irq, self.irq_next = self.irq_next, irq
        self.cycle += 1

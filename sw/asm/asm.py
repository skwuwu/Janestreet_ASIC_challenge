"""Assembler for the Transition-Row Engine (docs/arch/isa.md, section 12 syntax).

Row syntax:
    label:  [WAIT cond,] action, action, ... [-> target [if cond]]

Directives (engine configuration, one per line):
    .pin NAME VPIN PHYS [in|out|inout] [filter=N] [inv] [oinv]
        Names virtual pin VPIN. PHYS is ui0-7, uo0-6 or uio0-7. Inputs select
        PHYS through the input crossbar; outputs route VPIN to PHYS through the
        output crossbar. Default direction: ui=in, uo=out, uio=inout.
        inv inverts the input path, oinv the output path (the pad level after
        reset or restart is then 1). filter is the stability filter length.
    .set NAME EXPR           constant, usable in expressions, immediates and pin sources;
                             a define passed to assemble() or -D overrides it
    .reg Rn EXPR             initial register value (host parameter)
    .shift [out=msb|lsb] [obits=N] [fill=0|1] [autopull] [in=msb|lsb] [ibits=N] [autopush]
    .trap COND -> LABEL      trap predicate (non-inverted) and vector
    .lut Cn PA PB TABLE      condition slot: Cn = TABLE[{PA, PB}]
    .crc [width=N] [poly=X] [residue=X] [src=in|out|both] [bank=0|1]
                             bank 1 is a second width, polynomial and residue (ACC bank0/bank1
                             select one); src belongs to both
    .rl [src=in|out] [mode=ones|equal] [len=N]
    .resync COND             timer resync predicate
    .irq [EVENT ...] [pin=PHYS] [inv]
                             IRQ sources of this engine: f0-f3, txu, rxo, hfull, rx (RX FIFO
                             not empty), tx (TX FIFO not full), wdog (watchdog stop); pin routes the chip IRQ to PHYS
    .buffer [tx] [rx]        extend this engine's TX and/or RX FIFO with a 255-word ring
    .timeout CYCLES [watchdog]
                             TMO becomes true CYCLES clock cycles (rounded up to a multiple of
                             256) after a restart or the last KICK; with watchdog, a second
                             period without KICK stops the engine and releases its pins
    .wide 2|4                pins of a wide shift. Between WIDE on and WIDE off, SHO/SHI/SHX move that
                             many bits, and the first pin action of a row acts on the whole pin group
                             if it is out=S or oe=0/1. A group starts at a vpin that is a multiple of it
    .entry LABEL
"""

import argparse
import ast
import json
import operator
import re
import sys
from dataclasses import dataclass, field

from . import isa


class AsmError(Exception):
    def __init__(self, msg, line=None):
        super().__init__(f"line {line}: {msg}" if line else msg)
        self.line = line


@dataclass
class VPinConfig:
    sel: int | None = None
    inv: bool = False
    filt: int = 0


@dataclass
class EngineConfig:
    entry: int = 0
    out_bits: int = 8
    out_msb: bool = True
    fill: int = 0
    autopull: bool = False
    in_bits: int = 8
    in_msb: bool = True
    autopush: bool = False
    trap_pred: int | None = None
    trap_vec: int = 0
    lut: list = field(default_factory=lambda: [(0, 0, 0)] * 4)
    vpins: list = field(default_factory=lambda: [VPinConfig() for _ in range(isa.NUM_VPINS)])
    outputs: dict = field(default_factory=dict)  # phys out name -> (vpin, inv)
    crc_width: int = 1
    crc_poly: int = 1
    crc_residue: int = 0
    crc_src: str = "both"
    crc1_width: int = 1                          # bank 1
    crc1_poly: int = 1
    crc1_residue: int = 0
    rl_src: str = "in"
    rl_mode: str = "ones"
    rl_len: int = 8
    resync_pred: int | None = None
    irq_mask: int = 0                            # flags [6:0], RX not empty [7], TX not full [8], watchdog [9]
    timeout: int = 0                             # units of 256 cycles, 0 = off
    watchdog: bool = False
    lanes: int = 2                               # pins of a wide shift, 2 or 4
    buf_tx: bool = False                         # TX / RX FIFO extension
    buf_rx: bool = False
    regs: list = field(default_factory=lambda: [0] * isa.NUM_REGS)

    def to_dict(self):
        d = dict(self.__dict__)
        d["vpins"] = [v.__dict__ for v in self.vpins]
        return d


@dataclass
class Program:
    words: list
    config: EngineConfig
    labels: dict
    lines: list  # source line number per row

    def hex(self):
        return "".join(f"{w:016x}\n" for w in self.words)


_BINOPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
           ast.FloorDiv: operator.floordiv, ast.LShift: operator.lshift, ast.RShift: operator.rshift,
           ast.BitAnd: operator.and_, ast.BitOr: operator.or_, ast.BitXor: operator.xor, ast.Mod: operator.mod}


def _eval(expr, consts, line):
    def ev(node):
        if isinstance(node, ast.Constant) and isinstance(node.value, int):
            return node.value
        if isinstance(node, ast.Name):
            if node.id not in consts:
                raise AsmError(f"unknown constant {node.id}", line)
            return consts[node.id]
        if isinstance(node, ast.BinOp) and type(node.op) in _BINOPS:
            return _BINOPS[type(node.op)](ev(node.left), ev(node.right))
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.Invert)):
            v = ev(node.operand)
            return -v if isinstance(node.op, ast.USub) else ~v
        raise AsmError(f"bad expression {expr!r}", line)
    try:
        tree = ast.parse(expr.strip(), mode="eval")
    except SyntaxError:
        raise AsmError(f"bad expression {expr!r}", line) from None
    return ev(tree.body)


_KEYWORDS = set(isa.PRED_NAMES) | {"FALSE", "T", "WAIT"} | set(isa.REG_NAMES)
_DP_TWO_OPERANDS = {"MOV", "XOR", "AND", "MATCH"}


class _Assembler:
    def __init__(self):
        self.consts = {}
        self.locked = set()
        self.pins = {}
        self.cfg = EngineConfig()
        self.rows = []  # (line, label, text)
        self.labels = {}
        self.pending_trap = None
        self.wide_set = False
        self.pending_entry = None

    # ---- conditions -------------------------------------------------------
    def pin_index(self, name, line):
        if name not in self.pins:
            raise AsmError(f"unknown pin {name}", line)
        return self.pins[name]

    def pred(self, text, line, allow_lut=True):
        text = text.strip()
        inv = 0
        while text.startswith("!"):
            inv ^= 1
            text = text[1:].strip()
        if text == "FALSE":
            return inv ^ 1, isa.P_TRUE
        m = re.fullmatch(r"(rise|fall|edge)\((\w+)\)", text)
        if m:
            return inv, isa.PIN_PRED_BASE[m.group(1)] + self.pin_index(m.group(2), line)
        if text in isa.PRED_NAMES:
            pid = isa.PRED_NAMES[text]
            if not allow_lut and pid > isa.P_LAST_LUT_INPUT:
                raise AsmError(f"{text} not allowed here (only ids 0x00-0x2f)", line)
            return inv, pid
        if text in self.pins:
            return inv, isa.P_LEVEL0 + self.pins[text]
        raise AsmError(f"unknown condition {text!r}", line)

    # ---- directives -------------------------------------------------------
    def kv(self, tokens, line):
        out = {}
        for t in tokens:
            if "=" in t:
                k, v = t.split("=", 1)
                out[k] = v
            else:
                out[t] = True
        return out

    def directive(self, text, line):
        tok = text.split()
        d = tok[0]
        args = tok[1:]
        cfg = self.cfg
        if d == ".set":
            if len(args) < 2:
                raise AsmError(".set NAME EXPR", line)
            if args[0] not in self.locked:
                self.consts[args[0]] = _eval(" ".join(args[1:]), self.consts, line)
        elif d == ".pin":
            if len(args) < 3:
                raise AsmError(".pin NAME VPIN PHYS ...", line)
            name, vpin, phys = args[0], int(args[1]), args[2]
            if name in _KEYWORDS:
                raise AsmError(f"pin name {name} is reserved", line)
            if not 0 <= vpin < isa.NUM_VPINS:
                raise AsmError("vpin must be 0-7", line)
            opts = self.kv(args[3:], line)
            direction = "in" if phys.startswith("ui") and not phys.startswith("uio") else \
                        "out" if phys.startswith("uo") else "inout"
            for k in ("in", "out", "inout"):
                if opts.get(k) is True:
                    direction = k
            vp = cfg.vpins[vpin]
            if direction in ("in", "inout"):
                if phys not in isa.PHYS_IN:
                    raise AsmError(f"{phys} is not an input", line)
                vp.sel = isa.PHYS_IN[phys]
                vp.inv = bool(opts.get("inv"))
                vp.filt = int(opts.get("filter", 0))
                if vp.filt not in isa.FILTER_LENGTHS:
                    raise AsmError(f"filter must be one of {isa.FILTER_LENGTHS}", line)
            if direction in ("out", "inout"):
                if phys not in isa.PHYS_OUT:
                    raise AsmError(f"{phys} is not an output", line)
                cfg.outputs[phys] = (vpin, bool(opts.get("oinv")))
            elif opts.get("oinv"):
                raise AsmError("oinv needs an output pin", line)
            self.pins[name] = vpin
        elif d == ".reg":
            r = isa.REG_NAMES.get(args[0])
            if r is None or r >= isa.NUM_REGS:
                raise AsmError(".reg R0-R5 EXPR", line)
            cfg.regs[r] = _eval(" ".join(args[1:]), self.consts, line) & isa.WORD_MASK
        elif d == ".shift":
            o = self.kv(args, line)
            for k, v in o.items():
                if k == "out":
                    cfg.out_msb = v == "msb"
                elif k == "in":
                    cfg.in_msb = v == "msb"
                elif k == "obits":
                    cfg.out_bits = _eval(v, self.consts, line)
                elif k == "ibits":
                    cfg.in_bits = _eval(v, self.consts, line)
                elif k == "fill":
                    cfg.fill = _eval(v, self.consts, line)
                elif k == "autopull":
                    cfg.autopull = True
                elif k == "autopush":
                    cfg.autopush = True
                else:
                    raise AsmError(f".shift: unknown key {k}", line)
            if not (1 <= cfg.out_bits <= 16 and 1 <= cfg.in_bits <= 16 and cfg.fill in (0, 1)):
                raise AsmError(".shift: bits must be 1-16, fill 0/1", line)
        elif d == ".trap":
            m = re.fullmatch(r"\.trap\s+(.+?)\s*->\s*(\w+)", text)
            if not m:
                raise AsmError(".trap COND -> LABEL", line)
            inv, pid = self.pred(m.group(1), line)
            if inv:
                raise AsmError(".trap condition cannot be inverted", line)
            cfg.trap_pred = pid
            self.pending_trap = (m.group(2), line)
        elif d == ".lut":
            if len(args) != 4 or args[0] not in ("C0", "C1", "C2", "C3"):
                raise AsmError(".lut Cn PA PB TABLE", line)
            ia, pa = self.pred(args[1], line, allow_lut=False)
            ib, pb = self.pred(args[2], line, allow_lut=False)
            if ia or ib:
                raise AsmError(".lut inputs cannot be inverted; encode inversion in TABLE", line)
            table = _eval(args[3], self.consts, line)
            if not 0 <= table < 16:
                raise AsmError(".lut TABLE must be 4 bits", line)
            cfg.lut[int(args[0][1])] = (pa, pb, table)
        elif d == ".crc":
            o = self.kv(args, line)
            bank = _eval(o.pop("bank", "0"), self.consts, line)
            if bank not in (0, 1) or bank and "src" in o:
                raise AsmError(".crc: bank 0 or 1, src only in bank 0", line)
            for k, v in o.items():
                if k in ("width", "poly", "residue"):
                    setattr(cfg, f"crc{bank or ''}_{k}", _eval(v, self.consts, line))
                elif k == "src":
                    cfg.crc_src = v
                else:
                    raise AsmError(f".crc: unknown key {k}", line)
            if not (1 <= cfg.crc_width <= 16 and 1 <= cfg.crc1_width <= 16) or cfg.crc_src not in ("in", "out", "both"):
                raise AsmError(".crc: width 1-16, src in|out|both", line)
        elif d == ".rl":
            o = self.kv(args, line)
            for k, v in o.items():
                if k == "src":
                    cfg.rl_src = v
                elif k == "mode":
                    cfg.rl_mode = v
                elif k == "len":
                    cfg.rl_len = _eval(v, self.consts, line)
                else:
                    raise AsmError(f".rl: unknown key {k}", line)
            if cfg.rl_src not in ("in", "out") or cfg.rl_mode not in ("ones", "equal") or not 1 <= cfg.rl_len <= 8:
                raise AsmError(".rl: src in|out, mode ones|equal, len 1-8", line)
        elif d == ".resync":
            inv, pid = self.pred(" ".join(args), line, allow_lut=False)
            if inv:
                raise AsmError(".resync condition cannot be inverted", line)
            cfg.resync_pred = pid
        elif d == ".irq":
            events = {"f0": 0, "f1": 1, "f2": 2, "f3": 3, "txu": 4, "rxo": 5, "hfull": 6,
                      "rx": 7, "tx": 8, "wdog": 9}
            o = self.kv(args, line)
            for k in o:
                if k in events:
                    cfg.irq_mask |= 1 << events[k]
                elif k not in ("pin", "inv"):
                    raise AsmError(f"unknown IRQ event {k}", line)
            if "pin" in o:
                phys = o["pin"]
                if phys not in isa.PHYS_OUT:
                    raise AsmError(f"{phys} is not an output", line)
                cfg.outputs[phys] = ("irq", bool(o.get("inv")))
            elif o.get("inv"):
                raise AsmError("inv needs pin=", line)
        elif d == ".buffer":
            if not args or set(args) - {"tx", "rx"}:
                raise AsmError(".buffer [tx] [rx]", line)
            cfg.buf_tx |= "tx" in args
            cfg.buf_rx |= "rx" in args
        elif d == ".timeout":
            cfg.watchdog = args[-1:] == ["watchdog"]
            cycles = _eval(" ".join(args[:-1] if cfg.watchdog else args) or "0", self.consts, line)
            cfg.timeout = -(-cycles // isa.TIMEOUT_UNIT)
            if not 1 <= cfg.timeout <= 0xFFFF:
                raise AsmError(".timeout: 1 to 16776960 cycles", line)
        elif d == ".wide":
            if args not in (["2"], ["4"]):
                raise AsmError(".wide 2|4", line)
            cfg.lanes, self.wide_set = int(args[0]), True
        elif d == ".entry":
            self.pending_entry = (args[0], line)
        else:
            raise AsmError(f"unknown directive {d}", line)

    # ---- rows -------------------------------------------------------------
    def split_items(self, body, line):
        raw = [p.strip() for p in body.split(",")]
        items = []
        i = 0
        while i < len(raw):
            item = raw[i]
            head = item.split()[0].upper() if item else ""
            if (head in _DP_TWO_OPERANDS or head == "ADD") and len(item.split()) == 2 and i + 1 < len(raw):
                item = f"{item}, {raw[i + 1]}"
                i += 1
            if item:
                items.append(item)
            i += 1
        return items

    def operand(self, text, line, allow_imm=False):
        text = text.strip()
        if text.startswith("#"):
            if not allow_imm:
                raise AsmError("immediate not allowed here", line)
            v = _eval(text[1:], self.consts, line)
            if not 0 <= v <= 0xFF:
                raise AsmError("immediate must be 0-255", line)
            return ("imm", v)
        if text in isa.REG_NAMES:
            return ("reg", isa.REG_NAMES[text])
        raise AsmError(f"bad register operand {text!r}", line)

    def dp(self, item, f, line):
        parts = item.replace(",", " ").split()
        mn = parts[0].upper()
        ops = parts[1:]

        def need(n):
            if len(ops) != n:
                raise AsmError(f"{mn} takes {n} operand(s)", line)

        if mn == "SHO":
            need(0)
            f["dp_op"] = isa.OP_SHO
        elif mn in ("SHI", "SHX"):
            need(1)
            f["dp_op"] = isa.OP_SHI if mn == "SHI" else isa.OP_SHX
            f["dp_a"] = self.pin_index(ops[0], line)
        elif mn == "PULL":
            need(0)
            f["dp_op"] = isa.OP_PULL
        elif mn == "PUSH":
            need(0)
            f["dp_op"] = isa.OP_PUSH
        elif mn in _DP_TWO_OPERANDS:
            need(2)
            f["dp_op"] = {"MOV": isa.OP_MOV, "XOR": isa.OP_XOR, "AND": isa.OP_AND, "MATCH": isa.OP_MATCH}[mn]
            kind, a = self.operand(ops[0], line)
            f["dp_a"] = a
            kind, b = self.operand(ops[1], line, allow_imm=True)
            if kind == "imm":
                f["is"], f["imm"] = 1, b
            else:
                f["dp_b"] = b
        elif mn in ("DEC", "CLR"):
            need(1)
            f["dp_op"] = isa.OP_DEC if mn == "DEC" else isa.OP_CLR
            f["dp_a"] = self.operand(ops[0], line)[1]
        elif mn == "ADD":
            need(2)
            f["dp_op"] = isa.OP_DEC
            f["dp_a"] = self.operand(ops[0], line)[1]
            if not ops[1].startswith("#"):
                raise AsmError("ADD Rn, #-128..127", line)
            v = _eval(ops[1][1:], self.consts, line)
            if not -128 <= v <= 127:
                raise AsmError("ADD Rn, #-128..127", line)
            f["is"], f["imm"] = 1, v & 0xFF
        elif mn == "ACC":
            need(1)
            sub = ops[0]
            if sub in isa.ACC_NAMES:
                f["dp_a"] = isa.ACC_NAMES[sub]
            else:
                f["dp_a"] = _eval(sub, self.consts, line)
            f["dp_op"] = isa.OP_ACC
        elif mn in ("FLAG", "SIG"):
            need(2)
            if ops[0] not in ("set", "clear"):
                raise AsmError(f"{mn} set|clear N", line)
            f["dp_op"] = isa.OP_FLAG if mn == "FLAG" else isa.OP_SIG
            f["dp_a"] = 1 if ops[0] == "set" else 0
            f["dp_b"] = _eval(ops[1], self.consts, line)
        elif mn == "TRAP":
            need(1)
            if ops[0] not in ("on", "off"):
                raise AsmError("TRAP on|off", line)
            f["dp_op"] = isa.OP_CTL
            f["dp_a"] = isa.CTL_TRAP_ON if ops[0] == "on" else isa.CTL_TRAP_OFF
        elif mn == "STUFF":
            need(0)
            f["dp_op"] = isa.OP_CTL
            f["dp_a"] = isa.CTL_STUFF
        elif mn == "WIDE":
            need(1)
            if ops[0] not in ("on", "off"):
                raise AsmError("WIDE on|off", line)
            if not self.wide_set:
                raise AsmError("WIDE needs a .wide directive before it", line)
            f["dp_op"] = isa.OP_CTL
            f["dp_a"] = isa.CTL_WIDE_ON if ops[0] == "on" else isa.CTL_WIDE_OFF
        elif mn == "KICK":
            need(0)
            f["dp_op"] = isa.OP_CTL
            f["dp_a"] = isa.CTL_KICK
        elif mn == "SEEK":
            need(1)
            f["dp_op"] = isa.OP_CTL
            f["dp_a"] = isa.CTL_SEEK
            kind, b = self.operand(ops[0], line, allow_imm=True)
            if kind == "imm":
                f["is"], f["imm"] = 1, b
            else:
                f["dp_b"] = b
        else:
            return False
        return True

    def row(self, text, line):
        f = {name: 0 for name in isa.FIELDS}
        f["br_inv"] = 1  # default: fall through
        target = None
        m = re.search(r"->\s*(\w+)(?:\s+if\s+(.+))?$", text)
        if m:
            target = m.group(1)
            if m.group(2):
                f["br_inv"], f["br_pred"] = self.pred(m.group(2), line)
            else:
                f["br_inv"], f["br_pred"] = 0, isa.P_TRUE
            text = text[:m.start()].strip().rstrip(",").strip()
        items = self.split_items(text, line) if text else []
        have = {"wait": False, "tmr": False, "dp": False}
        pins = []
        for idx, item in enumerate(items):
            if item.upper().startswith("WAIT "):
                if have["wait"]:
                    raise AsmError("two WAIT conditions", line)
                if idx != 0:
                    raise AsmError("WAIT must be the first item", line)
                f["w_inv"], f["w_pred"] = self.pred(item[5:], line)
                have["wait"] = True
                continue
            pm = re.fullmatch(r"(\w+)\.(out|oe)\s*=\s*(.+)", item)
            if pm:
                src = pm.group(3)
                if src in isa.PIN_SRC_NAMES:
                    code = isa.PIN_SRC_NAMES[src]
                else:
                    v = _eval(src, self.consts, line)
                    if v not in (0, 1):
                        raise AsmError(f"pin source {src} must be 0/1", line)
                    code = isa.SRC_1 if v else isa.SRC_0
                pins.append((self.pin_index(pm.group(1), line), isa.TGT_OUT if pm.group(2) == "out" else isa.TGT_OE, code))
                continue
            tm = re.fullmatch(r"T\s*=\s*(\w+)", item)
            if tm:
                if have["tmr"]:
                    raise AsmError("two timer actions", line)
                if tm.group(1) not in isa.TMR_NAMES:
                    raise AsmError(f"bad timer action {item}", line)
                f["tmr"] = isa.TMR_NAMES[tm.group(1)]
                have["tmr"] = True
                continue
            if have["dp"] and item.split()[0].upper() in (
                    "SHO", "SHI", "SHX", "PULL", "PUSH", "MOV", "XOR", "AND", "DEC", "ADD", "MATCH", "CLR",
                    "ACC", "FLAG", "SIG", "TRAP", "STUFF", "SEEK", "KICK", "WIDE"):
                raise AsmError("two datapath ops", line)
            if self.dp(item, f, line):
                have["dp"] = True
                continue
            raise AsmError(f"unknown item {item!r}", line)
        if len(pins) > 2:
            raise AsmError("more than two pin actions", line)
        for slot, (pin, tgt, src) in zip(("pa", "pb"), pins):
            f[f"{slot}_pin"], f[f"{slot}_tgt"], f[f"{slot}_src"] = pin, tgt, src
        return f, target

    # ---- driver -----------------------------------------------------------
    def run(self, source):
        pending_labels = []
        for lineno, raw in enumerate(source.splitlines(), 1):
            text = raw.split(";", 1)[0].strip()
            if not text:
                continue
            if text.startswith("."):
                self.directive(text, lineno)
                continue
            m = re.match(r"(\w+)\s*:(?!\S)", text)
            if m:
                label = m.group(1)
                if label in self.labels or label in [p for p, _ in pending_labels]:
                    raise AsmError(f"duplicate label {label}", lineno)
                pending_labels.append((label, lineno))
                text = text[m.end():].strip()
                if not text:
                    continue
            for label, _ in pending_labels:
                self.labels[label] = len(self.rows)
            pending_labels = []
            self.rows.append((lineno, text))
        if pending_labels:
            for label, _ in pending_labels:
                self.labels[label] = len(self.rows)
        if len(self.rows) > isa.IMEM_ROWS:
            raise AsmError(f"{len(self.rows)} rows exceed {isa.IMEM_ROWS}")
        words = []
        for lineno, text in self.rows:
            f, target = self.row(text, lineno)
            if target is not None:
                if target not in self.labels:
                    raise AsmError(f"unknown label {target}", lineno)
                f["tgt"] = self.labels[target]
            try:
                words.append(isa.encode(**f))
            except isa.EncodingError as e:
                raise AsmError(str(e), lineno) from None
        if self.wide_set and (self.cfg.out_bits % self.cfg.lanes or self.cfg.in_bits % self.cfg.lanes):
            raise AsmError(f".wide {self.cfg.lanes}: obits and ibits must be multiples of {self.cfg.lanes}")
        if self.pending_trap:
            label, line = self.pending_trap
            if label not in self.labels:
                raise AsmError(f"unknown trap vector {label}", line)
            self.cfg.trap_vec = self.labels[label]
        if self.pending_entry:
            label, line = self.pending_entry
            if label not in self.labels:
                raise AsmError(f"unknown entry {label}", line)
            self.cfg.entry = self.labels[label]
        return Program(words, self.cfg, dict(self.labels), [ln for ln, _ in self.rows])


def assemble(source, defines=None):
    a = _Assembler()
    if defines:
        a.consts.update(defines)
        a.locked = set(defines)
    return a.run(source)


def assemble_file(path, defines=None):
    with open(path) as fh:
        return assemble(fh.read(), defines)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Transition-Row Engine assembler")
    ap.add_argument("source")
    ap.add_argument("-o", "--output", help="hex output, one 64-bit row per line")
    ap.add_argument("-c", "--config", help="engine configuration as JSON")
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE")
    args = ap.parse_args(argv)
    defines = {}
    for d in args.D:
        k, v = d.split("=", 1)
        defines[k] = int(v, 0)
    try:
        prog = assemble_file(args.source, defines)
    except AsmError as e:
        print(f"{args.source}: {e}", file=sys.stderr)
        return 1
    if args.output:
        with open(args.output, "w") as fh:
            fh.write(prog.hex())
    else:
        sys.stdout.write(prog.hex())
    if args.config:
        with open(args.config, "w") as fh:
            json.dump(prog.config.to_dict(), fh, indent=2)
    print(f"{args.source}: {len(prog.words)} rows", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

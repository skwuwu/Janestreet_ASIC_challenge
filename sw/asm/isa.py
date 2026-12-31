"""Encoding tables for the Transition-Row Engine ISA v0.2 (docs/arch/isa.md)."""

ROW_BITS = 64
ROW_MASK = (1 << ROW_BITS) - 1
IMEM_ROWS = 256
MAX_ENGINES = 4
NUM_VPINS = 8
NUM_REGS = 6
FIFO_DEPTH = 4
BUF_WORDS = 1024                # buffer memory: 256 rows of four 16-bit words
RING_WORDS = 256                # per engine and direction; a ring holds at most 255 words
WORD_MASK = 0xFFFF

# name: (lsb, width)
FIELDS = {
    "tgt": (0, 8),
    "br_pred": (8, 6),
    "br_inv": (14, 1),
    "dp_b": (15, 3),
    "dp_a": (18, 3),
    "dp_op": (21, 4),
    "tmr": (25, 3),
    "pb_src": (28, 3),
    "pb_tgt": (31, 1),
    "pb_pin": (32, 3),
    "pa_src": (35, 3),
    "pa_tgt": (38, 1),
    "pa_pin": (39, 3),
    "w_pred": (42, 6),
    "w_inv": (48, 1),
    "imm": (49, 8),
    "is": (57, 1),
    "rsvd": (58, 6),
}

# Predicates
P_TRUE = 0x00
P_TICK = 0x01
P_S = 0x02
P_I = 0x03
P_OSRE = 0x04
P_OSRL = 0x05
P_ISRF = 0x06
P_ISRL = 0x07
P_TXE = 0x08
P_RXF = 0x09
P_Z = 0x0A
P_ACC = 0x0B
P_SIG0 = 0x0C
P_LEVEL0 = 0x10
P_RISE0 = 0x18
P_FALL0 = 0x20
P_EDGE0 = 0x28
P_LUT0 = 0x30
P_CRCM = 0x34
P_RUN = 0x35
P_TMO = 0x36
P_LAST_DEFINED = P_TMO
P_LAST_LUT_INPUT = 0x2F

PRED_NAMES = {
    "TRUE": P_TRUE,
    "TICK": P_TICK,
    "S": P_S,
    "I": P_I,
    "OSRE": P_OSRE,
    "OSRL": P_OSRL,
    "ISRF": P_ISRF,
    "ISRL": P_ISRL,
    "TXE": P_TXE,
    "RXF": P_RXF,
    "Z": P_Z,
    "ACC": P_ACC,
    "SIG0": P_SIG0,
    "SIG1": P_SIG0 + 1,
    "SIG2": P_SIG0 + 2,
    "SIG3": P_SIG0 + 3,
    "C0": P_LUT0,
    "C1": P_LUT0 + 1,
    "C2": P_LUT0 + 2,
    "C3": P_LUT0 + 3,
    "CRCM": P_CRCM,
    "RUN": P_RUN,
    "TMO": P_TMO,
}
PIN_PRED_BASE = {"level": P_LEVEL0, "rise": P_RISE0, "fall": P_FALL0, "edge": P_EDGE0}

# Pin slot sources (target: 0 = out, 1 = oe)
SRC_NOP, SRC_0, SRC_1, SRC_TOGGLE, SRC_S, SRC_NS, SRC_A, SRC_NA = range(8)
PIN_SRC_NAMES = {"0": SRC_0, "1": SRC_1, "~": SRC_TOGGLE, "S": SRC_S, "~S": SRC_NS, "A": SRC_A, "~A": SRC_NA}
TGT_OUT, TGT_OE = 0, 1

# Timer control
TMR_NONE = 0
TMR_LOAD_R0 = 1  # 1..4 -> R0..R3
TMR_HALF = 5
TMR_STOP = 6
TMR_CAP = 7
TMR_NAMES = {"R0": 1, "R1": 2, "R2": 3, "R3": 4, "half": TMR_HALF, "stop": TMR_STOP, "cap": TMR_CAP}
CAPTURE_REG = 5

# Datapath ops
(OP_NOP, OP_SHO, OP_SHI, OP_SHX, OP_PULL, OP_PUSH, OP_MOV, OP_XOR,
 OP_AND, OP_DEC, OP_MATCH, OP_CLR, OP_ACC, OP_FLAG, OP_SIG, OP_CTL) = range(16)
IMM_OPS = {OP_MOV, OP_XOR, OP_AND, OP_DEC, OP_MATCH}     # DEC with IS=1 is ADD, signed

ACC_CLR, ACC_SET, ACC_INV, ACC_ON, ACC_OFF, ACC_SHIFT, ACC_BANK0, ACC_BANK1 = range(8)
ACC_NAMES = {"clr": ACC_CLR, "set": ACC_SET, "inv": ACC_INV, "on": ACC_ON, "off": ACC_OFF, "shift": ACC_SHIFT,
             "bank0": ACC_BANK0, "bank1": ACC_BANK1}
CTL_TRAP_OFF, CTL_TRAP_ON, CTL_STUFF, CTL_SEEK = range(4)
CTL_WIDE_OFF, CTL_WIDE_ON, CTL_KICK = 4, 5, 6
CTL_OPS = (CTL_TRAP_OFF, CTL_TRAP_ON, CTL_STUFF, CTL_SEEK, CTL_WIDE_OFF, CTL_WIDE_ON, CTL_KICK)

TIMEOUT_UNIT = 256              # clock cycles per timeout count

# Register operand indices
REG_ISR = 6
REG_OSR = 7
REG_NAMES = {"R0": 0, "R1": 1, "R2": 2, "R3": 3, "R4": 4, "R5": 5, "ISR": REG_ISR, "OSR": REG_OSR}

# Physical input select codes and output pins
PHYS_IN = {**{f"ui{i}": i for i in range(8)}, **{f"uio{i}": 8 + i for i in range(8)},
           **{f"uo{i}": 16 + i for i in range(8)}}
PHYS_OUT = [f"uo{i}" for i in range(7)] + [f"uio{i}" for i in range(8)]

FILTER_LENGTHS = (0, 2, 4, 8)


class EncodingError(ValueError):
    pass


def get(word, name):
    lsb, width = FIELDS[name]
    return (word >> lsb) & ((1 << width) - 1)


def encode(**values):
    word = 0
    for name, value in values.items():
        lsb, width = FIELDS[name]
        if not 0 <= value < (1 << width):
            raise EncodingError(f"field {name}={value} out of range")
        word |= value << lsb
    validate(word)
    return word


def decode(word):
    return {name: get(word, name) for name in FIELDS}


def validate(word):
    f = decode(word)
    if f["rsvd"]:
        raise EncodingError("reserved bits [63:58] must be zero")
    if not f["is"] and f["imm"]:
        raise EncodingError("IMM8 must be zero when IS=0")
    if f["is"] and f["dp_op"] not in IMM_OPS and not (f["dp_op"] == OP_CTL and f["dp_a"] == CTL_SEEK):
        raise EncodingError("IS is allowed only with MOV, XOR, AND, ADD, MATCH, SEEK")
    if f["dp_op"] == OP_ACC and f["dp_b"]:
        raise EncodingError("ACC: b must be 0")
    if f["dp_op"] == OP_CTL and f["dp_a"] not in CTL_OPS:
        raise EncodingError("CTL: sub-op 7 reserved")
    for key in ("w_pred", "br_pred"):
        if f[key] > P_LAST_DEFINED:
            raise EncodingError(f"{key}: predicate 0x{f[key]:02x} reserved")
    if f["dp_op"] in (OP_FLAG, OP_SIG) and f["dp_a"] > 1:
        raise EncodingError("FLAG/SIG: a must be 0 (clear) or 1 (set)")
    if f["dp_op"] in (OP_FLAG, OP_SIG) and f["dp_b"] > 3:
        raise EncodingError("FLAG/SIG: index must be 0-3")
    if f["dp_op"] == OP_MATCH and f["dp_a"] >= NUM_REGS:
        raise EncodingError("MATCH: a must name R0-R5")
    return f

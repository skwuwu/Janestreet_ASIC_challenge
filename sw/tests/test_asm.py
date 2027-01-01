import os
import subprocess
import sys

import pytest

from sw.asm import isa
from sw.asm.asm import AsmError, assemble
from sw.tests.harness import PROGRAMS, program

ROWS = {
    "uart_tx.s": 5,
    "uart_rx.s": 6,
    "spi_ctrl_cpha0.s": 6,
    "spi_ctrl_cpha1.s": 5,
    "spi_tgt_cpha0.s": 5,
    "spi_tgt_cpha1.s": 5,
    "i2c_ctrl.s": 18,
    "i2c_tgt.s": 18,
    "onewire_ctrl.s": 20,
    "swd_host.s": 48,
    "can_node.s": 130,
    "can_safe.s": 255,
    "usb_dev.s": 197,
    "usb_ls.s": 94,
    "jtag_ctrl.s": 44,
    "ws2812_tx.s": 7,
    "ps2_rx.s": 4,
    "mdio_ctrl.s": 34,
    "lin_ctrl.s": 40,
    "lin_resp.s": 67,
    "dmx512_tx.s": 14,
    "modbus_rtu.s": 79,
    "qspi_flash.s": 59,
    "qspi_read.s": 26,
    "i3c_ctrl.s": 127,
    "sd_spi.s": 139,
    "i2s_ctrl.s": 21,
    "i2s_tgt.s": 25,
    "rffe_ctrl.s": 40,
    "dali_ctrl.s": 80,
    "sent_rx.s": 66,
    "sd_cmd.s": 62,
    "sd_dat.s": 72,
    "smbus_ctrl.s": 122,
    "smbus_tgt.s": 112,
}


@pytest.mark.parametrize("name,rows", ROWS.items())
def test_acceptance_program_row_counts(name, rows):
    assert len(program(name).words) == rows


def test_every_program_file_is_covered():
    assert sorted(f for f in os.listdir(PROGRAMS) if f.endswith(".s")) == sorted(ROWS)


def test_field_layout_round_trip():
    src = """
.pin A 2 uo0
.pin B 5 uio3
x:  WAIT !rise(B), A.out=~S, B.oe=1, T=half, MATCH R3, #0xA5 -> x if C2
"""
    f = isa.decode(assemble(src).words[0])
    assert (f["w_inv"], f["w_pred"]) == (1, isa.P_RISE0 + 5)
    assert (f["pa_pin"], f["pa_tgt"], f["pa_src"]) == (2, isa.TGT_OUT, isa.SRC_NS)
    assert (f["pb_pin"], f["pb_tgt"], f["pb_src"]) == (5, isa.TGT_OE, isa.SRC_1)
    assert f["tmr"] == isa.TMR_HALF
    assert (f["dp_op"], f["dp_a"], f["is"], f["imm"]) == (isa.OP_MATCH, 3, 1, 0xA5)
    assert (f["br_inv"], f["br_pred"], f["tgt"]) == (0, isa.P_LUT0 + 2, 0)
    assert f["rsvd"] == 0


def test_defaults_wait_true_and_fall_through():
    f = isa.decode(assemble("SHO").words[0])
    assert (f["w_inv"], f["w_pred"]) == (0, isa.P_TRUE)
    assert (f["br_inv"], f["br_pred"]) == (1, isa.P_TRUE)


def test_field_bit_positions():
    w = isa.encode(tgt=0xFF, br_inv=1, w_inv=1, imm=0x81, **{"is": 1}, dp_op=isa.OP_MOV)
    assert w & 0xFF == 0xFF
    assert (w >> 14) & 1 and (w >> 48) & 1
    assert (w >> 49) & 0xFF == 0x81 and (w >> 57) & 1


@pytest.mark.parametrize("src,msg", [
    ("SHO, PULL", "two datapath ops"),
    (".pin A 0 uo0\nA.out=1, A.oe=1, A.out=0", "more than two pin actions"),
    ("T=R0, T=half", "two timer actions"),
    ("-> nowhere", "unknown label"),
    ("DEC #1", "immediate not allowed"),
    ("MOV R0, #300", "immediate must be 0-255"),
    ("WAIT C9", "unknown condition"),
    (".pin S 0 uo0", "reserved"),
    ("FLAG set 4", "index must be 0-3"),
    ("ACC 8", "out of range"),
    (".lut C0 C1 TICK 0b1000", "not allowed here"),
    ("x: SHO\nx: SHO", "duplicate label"),
])
def test_errors(src, msg):
    with pytest.raises(AsmError, match=msg):
        assemble(src)


def test_too_many_rows():
    with pytest.raises(AsmError, match="exceed 256"):
        assemble("SHO\n" * 257)
    assert len(assemble("SHO\n" * 256).words) == 256


def test_reserved_bits_rejected():
    with pytest.raises(isa.EncodingError):
        isa.validate(1 << 60)
    with pytest.raises(isa.EncodingError):
        isa.validate(isa.encode(dp_op=isa.OP_SHO) | (1 << 57))
    with pytest.raises(isa.EncodingError):
        isa.validate(1 << 49)


def test_set_define_override_and_expressions():
    src = ".set K 3\n.reg R0 (K << 4) | 1\n.pin P 0 uo0\nP.out=K & 1"
    assert assemble(src).config.regs[0] == 0x31
    assert assemble(src, {"K": 2}).config.regs[0] == 0x21
    f = isa.decode(assemble(src, {"K": 2}).words[0])
    assert f["pa_src"] == isa.SRC_0


def test_config_directives():
    p = program("i2c_tgt.s")
    c = p.config
    assert c.trap_pred == isa.P_LUT0 and c.trap_vec == p.labels["evt"]
    assert c.lut[0] == (isa.P_EDGE0 + 0, isa.P_LEVEL0 + 1, 0b1000)
    assert c.vpins[0].sel == isa.PHYS_IN["uio0"] and c.vpins[0].filt == 4
    assert c.outputs == {"uio0": (0, False), "uio1": (1, False)}
    assert c.regs[0] == 0x84 and c.fill == 1


def test_cli(tmp_path):
    root = os.path.join(os.path.dirname(__file__), "..", "..")
    out = tmp_path / "p.hex"
    cfg = tmp_path / "p.json"
    r = subprocess.run([sys.executable, "-m", "sw.asm.asm", os.path.join(PROGRAMS, "uart_tx.s"),
                        "-o", str(out), "-c", str(cfg), "-D", "BIT_DIV=19"],
                       cwd=root, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    lines = out.read_text().split()
    assert len(lines) == 5 and all(len(x) == 16 for x in lines)
    assert '"regs": [\n    19' in cfg.read_text()

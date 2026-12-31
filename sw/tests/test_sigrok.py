"""The waveforms of the programs, read by the sigrok protocol decoders.

The peers in harness.py were written together with the firmware; these decoders
were not. Needs sigrok-cli (or its path in SIGROK_CLI), else the tests are skipped.
"""

import os
import shutil
import subprocess

import pytest

from sw.tests import test_can_safe, test_lin, test_mdio, test_modbus, test_sd
from sw.tests.harness import (Board, CanRefNode, HostDrain, HostFeeder, LinBus, LinNode, MdioPhyPeer,
                              lin_checksum, lin_pid, program)

CLI = os.environ.get("SIGROK_CLI") or shutil.which("sigrok-cli")
pytestmark = pytest.mark.skipif(not CLI, reason="sigrok-cli not found")


def decode(tmp_path, board, pins, decoders, show):
    """Annotation texts of the decoder `show`; pins become channels 0, 1, ..."""
    raw = tmp_path / "capture.bin"
    raw.write_bytes(bytes(sum(v << i for i, v in enumerate(vs))
                          for vs in zip(*(board.traces[p] for p in pins))))
    out = subprocess.run([CLI, "-i", str(raw), "-I", f"binary:numchannels={len(pins)}:samplerate=60000000",
                          "-P", decoders, "-A", show], capture_output=True, text=True, check=True).stdout
    return [ln.split(": ", 1)[1] for ln in out.splitlines() if ": " in ln]


def test_can_frames(tmp_path):
    # Our own frame, a standard and an extended one that we acknowledge.
    peer = CanRefNode(60, [(0x555, [0x12, 0x34], False), (0x1ABCDE5F, [0x99], True)])
    r = test_can_safe.Rig([peer], [(0x123, [0xDE, 0xAD])])
    r.b.record("ui0")
    r.until(lambda: len(peer.sent) == 2 and r.ev("sent"))
    r.bits(15)
    r.b.traces["ui0"][0] = 1             # before the bus model's first cycle
    a = decode(tmp_path, r.b, ["ui0"], "can:can_rx=0:nominal_bitrate=1000000:sample_point=50", "can")
    ids = [x for x in a if "ID" in x or "dentifier" in x]
    assert sum("ACK slot: ACK" == x for x in a) == 3, a
    assert not [x for x in a if "rror" in x or "NACK" in x], a
    for want in ("0x123", "0x555", "0x1abcde5f"):
        assert any(want in x.lower() for x in ids), ids


def test_mdio_frames(tmp_path):
    b = Board([program("mdio_ctrl.s")])
    b.pulls = {"uio0": 1}
    b.add(MdioPhyPeer(5, {2: 0x2000}))
    b.record("uo0", "uio0")
    b.sys.start()
    b.add(HostFeeder(0, [test_mdio.hdr(2, 5, 2), test_mdio.hdr(1, 5, 4), 0x01E1]))
    b.run(8000)
    a = decode(tmp_path, b, ["uo0", "uio0"], "mdio:mdc=0:mdio=1", "mdio")
    assert [x for x in a if x.startswith(("READ:", "WRITE:"))] == [
        "READ:  2000 PHYAD: 05 REGAD: 02", "WRITE: 01E1 PHYAD: 05 REGAD: 04"]


def test_lin_frame(tmp_path):
    pid = lin_pid(0x12)
    data = [0x55, 0x00, 0xFF]
    b = Board([program("lin_ctrl.s", BIT=400, TOUT=8000)])
    b.add(LinBus([LinNode(400, {pid: data + [lin_checksum(data, pid)]})]))
    b.record("ui0")
    b.sys.start()
    b.add(HostFeeder(0, [test_lin.BRK | test_lin.RCV | pid]))
    b.add(HostDrain(0))
    b.run(44_000)
    a = decode(tmp_path, b, ["ui0"], "uart:rx=0:baudrate=150000,lin", "lin")
    assert a == ["Break condition", "Sync", "ID: 12 Parity: 2 (ok)", "Data: 0x55", "Data: 0x00",
                 "Data: 0xFF", "Checksum: 0x18"]


def test_dmx512_packet(tmp_path):
    # One packet: the decoder looks for the next break only after 512 slots.
    b = Board([program("dmx512_tx.s")])
    b.record("uo0")
    b.sys.start()
    b.add(HostFeeder(0, [0x100, 0xFF, 0x01, 0x80]))
    b.run(5760 + 780 + 5 * 2645)
    a = decode(tmp_path, b, ["uo0"], "dmx512:dmx=0", "dmx512")
    assert [x for x in a if "/" in x] == ["0 / 0x0", "255 / 0xff", "1 / 0x1", "128 / 0x80"]
    assert "Break" in a and "MAB" in a and not [x for x in a if "Invalid" in x]


def test_modbus_request(tmp_path):
    b = Board([program("modbus_rtu.s", BIT=200)])
    b.drive["ui0"] = b.level["ui0"] = 1
    b.record("uo0")
    b.sys.start()
    b.add(HostFeeder(0, test_modbus.REQ[:-1] + [test_modbus.REQ[-1] | test_modbus.LAST]))
    b.run(200 * 11 * 14)
    a = decode(tmp_path, b, ["uo0"],
               "uart:rx=0:baudrate=300000:parity=even,modbus:scchannel=TX:cschannel=RX", "modbus")
    assert "Slave ID: 17" in a and "Function 3: Read Holding Registers" in a
    assert "CRC correct" in a, a


@pytest.mark.parametrize("write", [False, True])
def test_sd_commands(tmp_path, write):
    # One block per capture: the decoder does not reset its block state between them.
    h = test_sd.Host(4)
    h.b.record("uo0", "uo1", "uo2", "ui0")
    h.init()
    if write:
        assert h.do(test_sd.cmd(24, 0x1234, test_sd.WR) + test_sd.BLOCK, 2) == [0, 5]
        h.do(test_sd.cmd(58, 0, test_sd.LONG), 3)       # busy ended cleanly: this one decodes
    else:
        h.card.mem[0x99] = test_sd.as_bytes(test_sd.BLOCK)
        h.do(test_sd.cmd(17, 0x99, test_sd.RD), 258)
    a = decode(tmp_path, h.b, ["uo0", "uo1", "uo2", "ui0"],
               "spi:clk=0:mosi=1:cs=2:miso=3,sdcard_spi", "sdcard_spi")
    assert [x.split(" ")[1] for x in a if x.startswith("Command: ")] == [
        "CMD0", "CMD8", "CMD55", "ACMD41", "CMD55", "ACMD41", "CMD58"] + (
        ["CMD24", "CMD58"] if write else ["CMD17"])
    assert not write or "Data accepted" in a and "Card is busy" in a
    assert not [x for x in a if "failed" in x or "Illegal" in x]
    assert [x for x in a if x.startswith("Block data: ")] == [
        f"Block data: {test_sd.as_bytes(test_sd.BLOCK)}"]

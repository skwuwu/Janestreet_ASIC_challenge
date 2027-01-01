"""The waveforms of the programs, read by the sigrok protocol decoders.

The peers in harness.py were written together with the firmware; these decoders
were not. Needs sigrok-cli (or its path in SIGROK_CLI), else the tests are skipped.
"""

import os
import shutil
import subprocess

import pytest

from sw.tests import test_can_safe, test_dali, test_i2s, test_lin, test_mdio, test_modbus, test_qspi_flash, test_sd, test_sd_native, test_smbus, test_usb_dev
from sw.tests.harness import (DaliBus, I2sCodec, NorFlashPeer, Board, CanRefNode, HostDrain, HostFeeder, LinBus, LinNode, MdioPhyPeer,
                              SmbusTargetPeer, lin_checksum, lin_pid, program, smbus_pec)

CLI = os.environ.get("SIGROK_CLI") or shutil.which("sigrok-cli")
pytestmark = pytest.mark.skipif(not CLI, reason="sigrok-cli not found")


def decode(tmp_path, board, pins, decoders, show, rate=60_000_000):
    """Annotation texts of the decoder `show`; pins become channels 0, 1, ..."""
    raw = tmp_path / "capture.bin"
    raw.write_bytes(bytes(sum(v << i for i, v in enumerate(vs))
                          for vs in zip(*(board.traces[p] for p in pins))))
    out = subprocess.run([CLI, "-i", str(raw), "-I", f"binary:numchannels={len(pins)}:samplerate={rate}",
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


def i2c_bytes(a):
    """Transactions as lists of (byte, ack) from the I2C decoder's annotations."""
    out = []
    for x in a:
        if x == "Start":
            out.append([])
        elif x in ("ACK", "NACK"):
            out[-1][-1] = (out[-1][-1], x == "ACK")
        elif x.startswith(("Address ", "Data ")):
            out[-1].append(int(x.split(": ")[1], 16))
    return out


def test_smbus_controller(tmp_path):
    A, r = 0x50, test_smbus.reply(0x8B, [0x34, 0x12])
    c = test_smbus.Ctrl(SmbusTargetPeer(A, r), khz=100)
    c.do(test_smbus.write([0x21, 0xCD, 0xAB]) + test_smbus.read(0x8B, 2), results=2)
    c.b.run(500)
    a = decode(tmp_path, c.b, ["uio0", "uio1"], "i2c:sda=0:scl=1:address_format=unshifted", "i2c")
    assert a.count("Stop") == 2 and "Start repeat" in a, a
    got = i2c_bytes(["Start" if x == "Start repeat" else x for x in a])
    w = [A << 1, 0x21, 0xCD, 0xAB]
    assert [[b for b, _ in t] for t in got] == [w + [smbus_pec(w)], [A << 1, 0x8B], [A << 1 | 1, *r]]
    assert [k for t in got for _, k in t] == [True] * 10 + [False]


def test_smbus_target(tmp_path):
    ME, pec = test_smbus.ME, test_smbus.pec
    ops = test_smbus.seq("S", ME, 0x21, 1, 2, pec(ME, 0x21, 1, 2) ^ 4, "P",
                         "S", ME, 0x8B, "S", ME | 1, ("read", 0), ("read", 0), ("read", 1), "P")
    b, _, _ = test_smbus.target(ops, [test_smbus.last([0x34, 0x12])])
    a = decode(tmp_path, b, ["uio0", "uio1"], "i2c:sda=0:scl=1:address_format=unshifted", "i2c")
    got = i2c_bytes(["Start" if x == "Start repeat" else x for x in a])
    assert [k for _, k in got[0]] == [True] * 4 + [False]
    assert [x for x, _ in got[2]] == [ME | 1, 0x34, 0x12, pec(ME, 0x8B, ME | 1, 0x34, 0x12)]


def test_usb_device(tmp_path):
    """The start of an enumeration, then a request the device refuses."""
    ud = test_usb_dev

    def script(h, o):
        yield from h.reset()
        yield from h.control(ud.get_desc(1, 18))
        yield from h.control(ud.get_desc(0x55, 9))
    d = ud.Dev(script, record=True)
    d.run()
    pk = "usb_signalling:dp=0:dm=1:signalling=low-speed,usb_packet:signalling=low-speed"
    a = decode(tmp_path, d.b, ["uio0", "uio1"], pk, "usb_packet")
    assert not [x for x in a if "rror" in x or "nvalid" in x], a
    text = " ".join(a)
    for want in ("SETUP", "DATA0", "DATA1", "ACK", "STALL"):
        assert want in text, want
    r = decode(tmp_path, d.b, ["uio0", "uio1"], pk + ",usb_request", "usb_request")
    assert any("12 01 10 01 00 00 00 08 09 12 01 00 00 01 00 00 00 01" in x.upper() for x in r), r


def test_spi_flash(tmp_path):
    """The single-lane commands as the serial flash decoder sees them."""
    q = test_qspi_flash
    b = Board([program("qspi_flash.s")])
    b.pulls = {"uio2": 1, "uio3": 1}
    b.record("uo0", "uo1", "uio0", "uio1")
    b.add(NorFlashPeer(busy=300))
    b.sys.start()
    got = b.add(HostDrain(0)).words
    b.add(HostFeeder(0, q.cmd(0x9F, last=False) + q.get(3) + q.cmd(0x06) + q.cmd(0x20, *q.addr(0x1000))
                     + q.wait_ready() + q.page_program(0x1000, [0xA5, 0x3C, 0x0F]) + q.read(0x1000, 3)))
    b.run(until=lambda: len(got) == 6, limit=100_000)
    b.run(200)
    a = decode(tmp_path, b, ["uo0", "uo1", "uio0", "uio1"],
               "spi:clk=0:cs=1:mosi=2:miso=3,spiflash", "spiflash")
    for x in ("Manufacturer ID: 0xef", "Erase sector 4096 (0x001000)", "Write operation in progress.",
              "No write operation in progress.", "Page program (addr 0x001000, 3 bytes): a5 3c 0f",
              "Read data (addr 0x001000, 3 bytes): a5 3c 0f"):
        assert x in a
    assert a.count("Command: Write enable (WREN)") == 2


def test_sd_native_commands(tmp_path):
    """Identification on the CMD line as the SD card decoder sees it."""
    sn = test_sd_native
    h = sn.Host(4)
    h.b.record("uo0", "uio0")
    h.init(4)
    a = decode(tmp_path, h.b, ["uo0", "uio0"], "sdcard_sd:clk=0:cmd=1", "sdcard_sd")
    names = [x.split(" ")[0] for x in a if x.startswith(("CMD", "ACMD")) and "):" in x]
    assert names == ["CMD0", "CMD8", "CMD55", "ACMD41", "CMD55", "ACMD41", "CMD2", "CMD3", "CMD7", "CMD55", "ACMD6"]
    assert a.count("Transmission: host") == 11 and a.count("Transmission: card") == 10
    crc = [x for x in a if x.startswith("CRC: ")]
    assert crc[:2] == ["CRC: 0x4a", "CRC: 0x43"]      # the CRCs the SD specification prints


def test_i2s_samples(tmp_path):
    q = test_i2s
    b = Board([program("i2s_ctrl.s", LOW=10, HIGH=10, SLOTW=2)])
    tx = [x | 1 << 31 for x in q.samples(8, 2)]
    c = b.add(I2sCodec([], 32))
    b.sys.start()
    b.record("uo0", "uo1", "uo2")
    b.add(HostFeeder(0, q.words(tx, 2)))
    b.run(until=lambda: len(c.got) >= 10, limit=100_000)
    a = decode(tmp_path, b, ["uo0", "uo1", "uo2"], "i2s:sck=0:ws=1:sd=2", "i2s")
    assert a[:8] == [f"{('Left', 'Right')[i & 1]} channel: {x:08x}" for i, x in enumerate(tx)]


def test_dali_frames(tmp_path):
    q = test_dali
    b = Board([program("dali_ctrl.s", TE=250, TIMEOUT=32_000)])      # time scale 1:100
    b.add(DaliBus(250, lambda f: [(3000, 0x5A)] if f and len(f) == 16 else None))
    b.sys.start()
    b.record("ui0")
    d = b.add(HostDrain(0)).words
    b.add(HostFeeder(0, q.msg(0x0790, flags=q.REPLY)))
    b.run(until=lambda: len(d) >= 2, limit=100_000)
    b.run(2000)
    a = decode(tmp_path, b, ["ui0"], "dali:dali=0", "dali", rate=600_000)
    a = [x for x in a if x not in "01"]
    assert a[2:4] == ["Raw data: 07", "Raw data: 90"]
    assert "Short address: 3" in a and "Command: 144 (Query Status)" in a and "Reply: 5A" in a

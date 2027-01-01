"""Board-level harness: nets, open-drain resolution and behavioral peers."""

import os

from sw.asm.asm import assemble_file
from sw.asm.model import System

PROGRAMS = os.path.join(os.path.dirname(__file__), "..", "..", "programs")
PINS = [f"ui{i}" for i in range(8)] + [f"uo{i}" for i in range(8)] + [f"uio{i}" for i in range(8)]


def program(name, **defines):
    return assemble_file(os.path.join(PROGRAMS, name), defines)


class Board:
    """Resolves wires each cycle, steps the chip, then lets peers react.

    Per cycle: resolve nets from chip outputs and peer drives, clock the chip
    with the resolved levels, then call every peer's tick() so it can look at
    the same levels and change its drives for the next cycle.
    """

    def __init__(self, programs, open_drain=(), rise=0):
        self.sys = System(programs)
        self.peers = []
        self.od = set(open_drain)
        self.rise = rise
        self.pulls = {}                 # pin -> level when nothing drives it
        self.drive = {}
        self.level = {p: (1 if p in self.od else 0) for p in PINS}
        self._released = {p: 0 for p in self.od}
        self.t = 0
        self.traces = {}

    def add(self, peer):
        peer.board = self
        self.peers.append(peer)
        return peer

    def record(self, *names):
        for n in names:
            self.traces[n] = []

    def resolve(self):
        s = self.sys
        uo = s.uo_out()
        uio_out, uio_oe = s.uio()
        for i in range(8):
            self.level[f"uo{i}"] = (uo >> i) & 1
            d = self.drive.get(f"ui{i}")
            if d is not None:
                self.level[f"ui{i}"] = d
        for i in range(8):
            name = f"uio{i}"
            chip = ((uio_out >> i) & 1) if (uio_oe >> i) & 1 else None
            peer = self.drive.get(name)
            if name in self.od:
                if chip == 1:
                    raise AssertionError(f"t={self.t}: chip drives {name} high on an open-drain bus")
                low = chip == 0 or peer == 0
                if low:
                    self.level[name] = 0
                    self._released[name] = 0
                else:
                    self._released[name] += 1
                    if self._released[name] > self.rise:
                        self.level[name] = 1
            else:
                if chip is not None and peer is not None and chip != peer:
                    raise AssertionError(f"t={self.t}: contention on {name}")
                v = chip if chip is not None else peer
                if v is None:
                    v = self.pulls.get(name)
                if v is not None:
                    self.level[name] = v

    def cycle(self):
        self.resolve()
        s = self.sys
        s.ui_in = sum(self.level[f"ui{i}"] << i for i in range(8))
        s.uio_in = sum(self.level[f"uio{i}"] << i for i in range(8))
        s.step()
        for p in self.peers:
            p.tick()
        for n, tr in self.traces.items():
            tr.append(self.level[n])
        self.t += 1

    def run(self, cycles=None, until=None, limit=2_000_000):
        if cycles is not None:
            for _ in range(cycles):
                self.cycle()
            return
        for _ in range(limit):
            if until():
                return
            self.cycle()
        raise AssertionError("simulation limit reached")


class GenPeer:
    """Peer written as a generator: `yield n` waits n cycles, `yield cond` waits for cond()."""

    def __init__(self):
        self.board = None
        self.gen = None
        self.wait = 0
        self.cond = None
        self.done = False

    def lv(self, name):
        return self.board.level[name]

    def set(self, name, value):
        self.board.drive[name] = value

    def tick(self):
        if self.done:
            return
        if self.gen is None:
            self.gen = self.proc()
        if self.wait > 0:
            self.wait -= 1
            if self.wait > 0:
                return
        if self.cond is not None:
            if not self.cond():
                return
            self.cond = None
        while True:
            try:
                y = next(self.gen)
            except StopIteration:
                self.done = True
                return
            if callable(y):
                if y():
                    continue
                self.cond = y
                return
            if y > 0:
                self.wait = y
                return


# ---------------------------------------------------------------- UART


class UartSource(GenPeer):
    """Drives a UART line. frames: list of byte or ('raw', [(level, bits), ...])."""

    def __init__(self, pin, cycles_per_bit, frames, lead=50, gap_bits=1.0):
        super().__init__()
        self.pin, self.cpb, self.frames, self.lead, self.gap = pin, cycles_per_bit, frames, lead, gap_bits

    def proc(self):
        self.set(self.pin, 1)
        yield self.lead
        t = 0.0
        emitted = 0

        def hold(level, bits):
            nonlocal t, emitted
            self.set(self.pin, level)
            t += bits * self.cpb
            n = int(round(t)) - emitted
            emitted += n
            return n

        for fr in self.frames:
            if isinstance(fr, tuple):
                for level, bits in fr[1]:
                    yield hold(level, bits)
                continue
            yield hold(0, 1)
            for i in range(8):
                yield hold((fr >> i) & 1, 1)
            yield hold(1, 1 + self.gap)
        self.set(self.pin, 1)


def uart_decode(trace, cpb):
    """Decode 8N1 frames from a per-cycle trace. Returns [(byte, stop_ok, start)]."""
    out = []
    t = 1
    n = len(trace)
    while t < n:
        if trace[t - 1] == 1 and trace[t] == 0:
            start = t
            centers = [start + int((k + 0.5) * cpb) for k in range(10)]
            if centers[-1] >= n:
                break
            if trace[centers[0]] != 0:
                t += 1
                continue
            byte = sum(trace[centers[1 + i]] << i for i in range(8))
            out.append((byte, trace[centers[9]] == 1, start))
            t = centers[9]
            while t < n and trace[t] == 0:
                t += 1
        t += 1
    return out


def edges(trace):
    return [i for i in range(1, len(trace)) if trace[i] != trace[i - 1]]


def runs(trace, start=0, end=None):
    """(level, length) runs between edges, excluding the open first and last run."""
    e = [i for i in edges(trace) if start <= i <= (end if end is not None else len(trace))]
    return [(trace[a], b - a) for a, b in zip(e, e[1:])]


# ---------------------------------------------------------------- SPI


class SpiTargetPeer:
    """Behavioral SPI target for testing the chip as controller."""

    def __init__(self, mode, tx, sck="uo0", mosi="uo1", cs="uo2", miso="ui0"):
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.tx = list(tx)
        self.pins = (sck, mosi, cs, miso)
        self.rx = []
        self.frames = []
        self.prev = None
        self.board = None
        self.sck_idle_violations = 0
        self.frame = None

    def _drive_next(self):
        sck, mosi, cs, miso = self.pins
        if self.oi == 8:
            self.cur = self.tx.pop(0) if self.tx else 0xFF
            self.oi = 0
        self.board.drive[miso] = (self.cur >> (7 - self.oi)) & 1
        self.oi += 1

    def tick(self):
        sck, mosi, cs, miso = self.pins
        lv = self.board.level
        now = (lv[sck], lv[cs])
        if self.prev is None:
            self.prev = now
            return
        psck, pcs = self.prev
        self.prev = now
        if pcs == 1 and lv[cs] == 0:
            if lv[sck] != self.cpol:
                self.sck_idle_violations += 1
            self.oi, self.ii, self.sh = 8, 0, 0
            self.frame = []
            if self.cpha == 0:
                self._drive_next()
        elif pcs == 0 and lv[cs] == 1:
            if self.frame is not None:
                self.frames.append(self.frame)
            self.frame = None
            self.board.drive[miso] = 0
        elif lv[cs] == 0 and psck != lv[sck]:
            leading = psck == self.cpol
            sample = leading if self.cpha == 0 else not leading
            if sample:
                self.sh = (self.sh << 1) | lv[mosi]
                self.ii += 1
                if self.ii == 8:
                    self.rx.append(self.sh)
                    self.frame.append(self.sh)
                    self.ii, self.sh = 0, 0
            else:
                self._drive_next()


class SpiControllerPeer(GenPeer):
    """Behavioral SPI controller for testing the chip as target."""

    def __init__(self, mode, frames, half, sck="ui0", mosi="ui1", cs="ui2", miso="uio0",
                 lead=30, gap=20, abort_after_bits=None):
        super().__init__()
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.frames, self.half, self.lead, self.gap = frames, half, lead, gap
        self.pins = (sck, mosi, cs, miso)
        self.abort = abort_after_bits
        self.rx = []

    def proc(self):
        sck, mosi, cs, miso = self.pins
        self.set(cs, 1)
        self.set(sck, self.cpol)
        self.set(mosi, 0)
        yield self.lead
        for fi, frame in enumerate(self.frames):
            bits = [(b >> (7 - i)) & 1 for b in frame for i in range(8)]
            limit = self.abort[fi] if self.abort and self.abort[fi] is not None else len(bits)
            got = []
            self.set(cs, 0)
            if self.cpha == 0:
                self.set(mosi, bits[0])
            yield self.half
            for i in range(limit):
                self.set(sck, 1 - self.cpol)
                if self.cpha == 0:
                    got.append(self.lv(miso))
                else:
                    self.set(mosi, bits[i])
                yield self.half
                self.set(sck, self.cpol)
                if self.cpha == 0:
                    if i + 1 < len(bits):
                        self.set(mosi, bits[i + 1])
                else:
                    got.append(self.lv(miso))
                yield self.half
            self.set(cs, 1)
            self.rx.append([sum(got[k * 8 + j] << (7 - j) for j in range(8)) for k in range(len(got) // 8)])
            yield self.gap


# ---------------------------------------------------------------- I2C


class I2cTargetPeer:
    """Behavioral I2C target (address match, ACK, reads, clock stretching)."""

    def __init__(self, addr, read_data=(), stretch=0, sda="uio0", scl="uio1"):
        self.addr = addr
        self.read_data = list(read_data)
        self.stretch = stretch
        self.sda, self.scl = sda, scl
        self.written = []
        self.events = []
        self.master_acks = []
        self.state = "idle"
        self.prev = None
        self.board = None
        self.hold = 0

    def _sda(self, v):
        self.board.drive[self.sda] = None if v else 0

    def tick(self):
        lv = self.board.level
        sda, scl = lv[self.sda], lv[self.scl]
        if self.hold:
            self.hold -= 1
            if self.hold == 0:
                self.board.drive[self.scl] = None
        if self.prev is None:
            self.prev = (sda, scl)
            return
        psda, pscl = self.prev
        self.prev = (sda, scl)
        if scl and pscl and psda != sda:
            self.events.append("start" if sda == 0 else "stop")
            self._sda(1)
            if sda == 0:
                self.state, self.n, self.sh = "addr", 0, 0
            else:
                self.state = "idle"
            return
        if self.state == "idle":
            return
        rising = scl and not pscl
        falling = pscl and not scl
        if self.state in ("addr", "wdata"):
            if rising:
                self.sh = (self.sh << 1) | sda
                self.n += 1
            elif falling and self.n == 8:
                if self.state == "addr":
                    match = (self.sh >> 1) == self.addr
                    self.events.append(("addr", self.sh, match))
                    if not match:
                        self.state = "idle"
                        return
                    self.rw = self.sh & 1
                else:
                    self.written.append(self.sh)
                self._sda(0)
                self.state = "ack"
        elif self.state == "ack":
            if falling:
                if self.stretch:
                    self.board.drive[self.scl] = 0
                    self.hold = self.stretch
                if self.rw:
                    self.cur = self.read_data.pop(0) if self.read_data else 0xFF
                    self.n = 0
                    self._sda((self.cur >> 7) & 1)
                    self.n = 1
                    self.state = "rdata"
                else:
                    self._sda(1)
                    self.state, self.n, self.sh = "wdata", 0, 0
        elif self.state == "rdata":
            if falling:
                if self.n == 8:
                    self._sda(1)
                    self.state = "mack"
                else:
                    self._sda((self.cur >> (7 - self.n)) & 1)
                    self.n += 1
        elif self.state == "mack":
            if rising:
                self.master_acks.append(sda)
                self.nack = sda
            elif falling:
                if self.nack:
                    self.state = "idle"
                else:
                    self.cur = self.read_data.pop(0) if self.read_data else 0xFF
                    self._sda((self.cur >> 7) & 1)
                    self.n = 1
                    self.state = "rdata"


class I2cControllerPeer(GenPeer):
    """Behavioral I2C controller. ops: ('start',), ('stop',), ('write', b),
    ('read', ack), ('bits', [b...]) for a partial byte."""

    def __init__(self, ops, tlow, thigh, thd=0, tsu_sta=None, thd_sta=None, tsu_sto=None,
                 tbuf=None, sda="uio0", scl="uio1", lead=40):
        super().__init__()
        self.ops = ops
        self.tlow, self.thigh, self.thd = tlow, thigh, thd
        self.tsu_sta = tsu_sta or thigh
        self.thd_sta = thd_sta or thigh
        self.tsu_sto = tsu_sto or thigh
        self.tbuf = tbuf or tlow
        self.sda, self.scl, self.lead = sda, scl, lead
        self.results = []
        self.scl_low = False

    def _rel(self, name):
        self.set(name, None)

    def _low(self, name):
        self.set(name, 0)

    def clock(self, bit):
        if self.thd:
            yield self.thd
        self._rel(self.sda) if bit else self._low(self.sda)
        yield max(1, self.tlow - self.thd)
        self._rel(self.scl)
        yield lambda: self.lv(self.scl) == 1
        yield self.thigh
        got = self.lv(self.sda)
        self._low(self.scl)
        return got

    def start(self):
        if self.scl_low:
            if self.thd:
                yield self.thd
            self._rel(self.sda)
            yield self.tlow
            self._rel(self.scl)
            yield lambda: self.lv(self.scl) == 1
            yield self.tsu_sta
        self._low(self.sda)
        yield self.thd_sta
        self._low(self.scl)
        self.scl_low = True

    def stop(self):
        if self.thd:
            yield self.thd
        self._low(self.sda)
        yield self.tlow
        self._rel(self.scl)
        yield lambda: self.lv(self.scl) == 1
        yield self.tsu_sto
        self._rel(self.sda)
        yield self.tbuf
        self.scl_low = False

    def proc(self):
        self._rel(self.sda)
        self._rel(self.scl)
        yield self.lead
        for op in self.ops:
            kind = op[0]
            if kind == "start":
                yield from self.start()
            elif kind == "stop":
                yield from self.stop()
            elif kind == "write":
                for i in range(8):
                    yield from self.clock((op[1] >> (7 - i)) & 1)
                ack = yield from self.clock(1)
                self.results.append(("ack", ack))
            elif kind == "read":
                v = 0
                for _ in range(8):
                    v = (v << 1) | (yield from self.clock(1))
                yield from self.clock(op[1])
                self.results.append(("data", v))
            elif kind == "bits":
                for b in op[1]:
                    yield from self.clock(b)
            elif kind == "idle":
                yield op[1]


# ---------------------------------------------------------------- SMBus


def smbus_pec(data):
    """CRC-8 as polynomial division: message * x^8 mod x^8 + x^2 + x + 1."""
    v = int.from_bytes(bytes(data), "big") << 8
    while v.bit_length() > 8:
        v ^= 0x107 << (v.bit_length() - 9)
    return v


class SmbusTargetPeer(I2cTargetPeer):
    """I2C target that can misbehave: NACK byte `nack_at`, or hold SCL low for `hang`
    cycles after byte `hang_at` (bytes counted from 0 = first address byte)."""

    def __init__(self, addr, read_data=(), nack_at=None, hang_at=None, hang=0, **kw):
        super().__init__(addr, read_data, **kw)
        self.nack_at, self.hang_at, self.hang = nack_at, hang_at, hang
        self.count = 0

    def tick(self):
        before = self.state
        super().tick()
        if self.state == "ack" and before != "ack":
            if self.count == self.nack_at:
                self._sda(1)
                self.state = "idle"
            if self.count == self.hang_at:
                self.board.drive[self.scl] = 0
                self.hold = self.hang
            self.count += 1


class WiredAnd:
    """Several peers on the same open-drain pins: each keeps its own drive."""

    class View:
        def __init__(self, board):
            self.board, self.drive = board, {}

        def __getattr__(self, name):
            return getattr(self.board, name)

    def __init__(self, *peers):
        self.peers = peers
        self.views = None
        self.board = None

    def tick(self):
        if self.views is None:
            self.views = [WiredAnd.View(self.board) for _ in self.peers]
            for p, v in zip(self.peers, self.views):
                p.board = v
        for p in self.peers:
            p.tick()
        for pin in {k for v in self.views for k in v.drive}:
            self.board.drive[pin] = 0 if any(v.drive.get(pin) == 0 for v in self.views) else None


class SmbusHost:
    """Host software for programs/smbus_tgt.s. commands: {command: descriptor byte};
    reads: list of replies, each a list of host words, one per read address."""

    def __init__(self, commands, reads=(), delay=0, mute=False):
        self.commands, self.reads = commands, [list(r) for r in reads]
        self.delay, self.mute = delay, mute
        self.words, self.out, self.first, self.wait = [], [], False, 0
        self.board = None

    def tick(self):
        w = self.board.sys.pop(0)
        if w is not None:
            self.words.append(w)
            self.wait = self.delay
            if w >> 8 == 1:
                self.first = not w & 1
                self.out = list(self.reads.pop(0)) if w & 1 and self.reads else []
            elif w >> 8 == 2 and self.first:
                self.first = False
                self.out = [self.commands[w & 0xFF]]
            elif w < 0x100:
                self.out = []
        elif self.wait:
            self.wait -= 1
        elif self.out and not self.mute and self.board.sys.push(0, self.out[0]):
            self.out.pop(0)


# ---------------------------------------------------------------- 1-Wire

US = 60  # clock cycles per microsecond at 60 MHz


class OneWireDevicePeer:
    """Behavioral 1-Wire slave on an open-drain line (standard speed).

    Measures each low pulse: >= 480 us minus margin is a reset, answered with a
    presence pulse 30 us after release lasting 120 us. Otherwise a falling edge
    starts a slot, sampled 30 us later. After `cmd_bytes` bytes following a
    reset the device transmits `read_data` LSB first by holding the line low
    for 30 us on 0 bits. Checks the controller's slot timing against the
    datasheet limits and records violations.
    """

    def __init__(self, read_data=(), cmd_bytes=1, pin="uio0", present=True, us=US):
        self.pin, self.present, self.us = pin, present, us
        self.read_data, self.cmd_bytes = list(read_data), cmd_bytes
        self.board = None
        self.t = 0
        self.prev = 1
        self.fall_t = None
        self.rise_t = -10**9
        self.hold_until = -1
        self.pres_start = self.pres_end = -1
        self.sample_at = None
        self.bits, self.nbits = 0, 0
        self.received = []          # bytes written by the controller, per reset
        self.resets = 0
        self.tx_bits = []
        self.violations = []

    def _drive(self, low):
        self.board.drive[self.pin] = 0 if low else None

    def _start_tx(self):
        self.tx_bits = [(b >> i) & 1 for b in self.read_data for i in range(8)]

    def tick(self):
        t, lv = self.t, self.board.level[self.pin]
        if self.prev == 1 and lv == 0 and not (self.pres_start <= t < self.pres_end + 2):
            if t - self.rise_t < 1 * self.us:
                self.violations.append((t, "recovery < 1 us"))
            self.fall_t = t
            self.sample_at = t + 30 * self.us
            self.held = False
            if self.tx_bits and self.received_since_reset >= self.cmd_bytes:
                if self.tx_bits.pop(0) == 0:
                    self.hold_until = t + 30 * self.us
                    self.held = True
        if self.prev == 0 and lv == 1 and self.fall_t is not None:
            low = t - self.fall_t
            self.rise_t = t
            if low >= 450 * self.us:
                self.resets += 1
                self.received_since_reset = 0
                self.received.append([])
                self.bits = self.nbits = 0
                self.sample_at = None
                self.tx_bits = []
                if self.present:
                    self.pres_start, self.pres_end = t + 30 * self.us, t + 150 * self.us
            elif not self.held and not 60 * self.us <= low <= 120 * self.us and not 1 * self.us <= low <= 15 * self.us:
                self.violations.append((t, f"low pulse {low / self.us:.1f} us"))
            self.fall_t = None
        if self.sample_at is not None and t == self.sample_at:
            self.sample_at = None
            if self.resets:
                self.bits |= lv << self.nbits
                self.nbits += 1
                if self.nbits == 8:
                    if self.received_since_reset < self.cmd_bytes:
                        self.received[-1].append(self.bits)
                    self.received_since_reset += 1
                    if self.received_since_reset == self.cmd_bytes:
                        self._start_tx()
                    self.bits = self.nbits = 0
        self._drive(t < self.hold_until or self.pres_start <= t < self.pres_end)
        self.prev = lv
        self.t += 1

    received_since_reset = 0
    held = False


# ---------------------------------------------------------------- SWD

JTAG_TO_SWD = 0xE79E


def parity(x):
    return bin(x).count("1") & 1


class SwdTargetPeer:
    """Behavioral Arm SW-DP on SWCLK (input) and SWDIO (push-pull, turnaround).

    Requires a line reset, the JTAG-to-SWD sequence, a second line reset and
    idle cycles before it answers. Counts SWCLK rising edges per transfer:
    request on edges 1-8, turnaround 9, ACK driven after edges 9-11; reads
    drive data after edges 12-43 and parity after 44 and release at 45, with
    edge 46 the turnaround; writes sample data on edges 14-45 and parity on 46.
    `wait` answers that many transfers with WAIT first.
    """

    def __init__(self, regs=None, wait=0, clk="uo0", dio="uio0"):
        self.clk, self.dio = clk, dio
        self.regs = {("dp", 0x0): 0x2BA01477}
        self.regs.update(regs or {})
        self.wait = wait
        self.board = None
        self.prev_clk = 0
        self.state = "off"
        self.window = 0
        self.ones = self.zeros = 0
        self.req = []
        self.k = 0
        self.data = 0
        self.writes, self.reads, self.acks = [], [], []
        self.errors = []

    def _drive(self, v):
        self.board.drive[self.dio] = v

    def _line(self, bit):
        """Line reset and selection tracking on edges outside transfers."""
        self.window = ((self.window >> 1) | (bit << 15)) & 0xFFFF
        if bit:
            self.ones += 1
            self.zeros = 0
        else:
            self.zeros += 1
            if self.ones >= 50:
                self.state = {"off": "off", "switched": "reset"}.get(self.state, "reset")
            self.ones = 0
        if self.state == "off" and self.window == JTAG_TO_SWD:
            self.state = "switched"

    def tick(self):
        lv = self.board.level
        clk, bit = lv[self.clk], lv[self.dio]
        rising = clk and not self.prev_clk
        self.prev_clk = clk
        if not rising:
            return
        st = self.state
        if st in ("off", "switched", "reset", "ready"):
            if st == "ready" and bit == 1 and self.ones == 0:
                self.state, self.req = "req", [1]
                return
            self._line(bit)
            if self.state == "reset" and self.zeros >= 2:
                self.state = "ready"
            return
        if st == "req":
            self.req.append(bit)
            if len(self.req) < 8:
                return
            r = self.req
            start, apndp, rnw, a2, a3, par, stop, park = r
            if not (start == 1 and stop == 0 and park == 1 and par == parity(apndp + 2 * rnw + 4 * a2 + 8 * a3)):
                self.errors.append(("request", r))
                self.state, self.ones, self.zeros = "ready", 0, 0
                return
            self.port = "ap" if apndp else "dp"
            self.addr = (a2 << 2) | (a3 << 3)
            self.rnw = rnw
            if self.wait:
                self.wait -= 1
                self.ack = 0b010
            else:
                self.ack = 0b001
            self.acks.append(self.ack)
            self.state, self.k = "xfer", 8
            return
        # st == "xfer": self.k counts edges since the start of the request
        self.k += 1
        k = self.k
        if 9 <= k <= 11:
            self._drive((self.ack >> (k - 9)) & 1)
            return
        ok = self.ack == 0b001
        if not ok:
            if k == 12:
                self._drive(None)
            elif k == 13:
                self._end()
            return
        if self.rnw:
            value = self.regs.get((self.port, self.addr), 0)
            if 12 <= k <= 43:
                self._drive((value >> (k - 12)) & 1)
            elif k == 44:
                self._drive(parity(value))
            elif k == 45:
                self._drive(None)
                self.reads.append((self.port, self.addr, value))
            elif k == 46:
                self._end()
            return
        if k == 12:
            self._drive(None)
        elif 14 <= k <= 45:
            self.data |= bit << (k - 14)
        elif k == 46:
            if bit != parity(self.data):
                self.errors.append(("write parity", self.data))
            self.regs[(self.port, self.addr)] = self.data
            self.writes.append((self.port, self.addr, self.data))
            self.data = 0
            self._end()

    def _end(self):
        self.state, self.ones, self.zeros = "ready", 0, 0


# ---------------------------------------------------------------- JTAG

TAP_NEXT = {                    # state: (next with TMS=0, next with TMS=1)
    "reset": ("idle", "reset"), "idle": ("idle", "seldr"),
    "seldr": ("capdr", "selir"), "capdr": ("shdr", "ex1dr"), "shdr": ("shdr", "ex1dr"),
    "ex1dr": ("pausedr", "updr"), "pausedr": ("pausedr", "ex2dr"), "ex2dr": ("shdr", "updr"),
    "updr": ("idle", "seldr"),
    "selir": ("capir", "reset"), "capir": ("shir", "ex1ir"), "shir": ("shir", "ex1ir"),
    "ex1ir": ("pauseir", "upir"), "pauseir": ("pauseir", "ex2ir"), "ex2ir": ("shir", "upir"),
    "upir": ("idle", "seldr"),
}
JTAG_IDCODE, JTAG_USER, JTAG_BYPASS = 0b0001, 0b1000, 0b1111


class JtagTap:
    """One IEEE 1149.1 TAP: 4-bit IR, IDCODE, BYPASS and a 40-bit USER data
    register that captures what was last written to it."""

    IR_LEN, USER_LEN = 4, 40

    def __init__(self, idcode):
        self.idcode = idcode
        self.state = "reset"
        self.ir = JTAG_IDCODE
        self.user = 0
        self.sr, self.n = 0, 0          # active shift register and its length
        self.tdo = None
        self.updates = []

    def _dr(self):
        if self.ir == JTAG_IDCODE:
            return self.idcode, 32
        if self.ir == JTAG_USER:
            return self.user, self.USER_LEN
        return 0, 1                     # BYPASS and anything else

    def rise(self, tms, tdi):
        """Rising TCK edge: capture, shift or update in the current state, then move."""
        st = self.state
        if st == "capdr":
            self.sr, self.n = self._dr()
        elif st == "capir":
            self.sr, self.n = 0b0001, self.IR_LEN
        elif st in ("shdr", "shir"):
            self.sr = (self.sr >> 1) | (tdi << (self.n - 1))
        elif st == "updr":
            if self.ir == JTAG_USER:
                self.user = self.sr
            self.updates.append(("dr", self.ir, self.sr))
        elif st == "upir":
            self.ir = self.sr
            self.updates.append(("ir", self.sr))
        self.state = TAP_NEXT[st][tms]
        if self.state == "reset":
            self.ir = JTAG_IDCODE

    def fall(self):
        """Falling TCK edge: TDO is the shift register LSB in Shift-xR, else off."""
        self.tdo = self.sr & 1 if self.state in ("shdr", "shir") else None


class JtagChainPeer:
    """TAPs daisy-chained between the chip's TDI (into taps[0]) and TDO (out of
    taps[-1]). Checks that TMS and TDI are stable for a cycle before each
    rising edge."""

    def __init__(self, taps, tck="uo0", tms="uo1", tdi="uo2", tdo="ui0"):
        self.taps = taps
        self.pins = tck, tms, tdi, tdo
        self.board = None
        self.prev = (0, 0, 0)
        self.errors = []
        self.rises = 0
        self.high = self.max_high = 0

    def tick(self):
        tck, tms, tdi, tdo = self.pins
        lv = self.board.level
        now = (lv[tck], lv[tms], lv[tdi])
        prev, self.prev = self.prev, now
        if now[0]:
            self.high += 1
            self.max_high = max(self.max_high, self.high)
        else:
            self.high = 0
        if now[0] and not prev[0]:
            if now[1:] != prev[1:]:
                self.errors.append(("setup", self.rises))
            self.rises += 1
            bit = now[2]
            for t in self.taps:         # every TAP samples the TDO its neighbour drove before the edge
                out = t.tdo if t.tdo is not None else 1
                t.rise(now[1], bit)
                bit = out
        elif prev[0] and not now[0]:
            for t in self.taps:
                t.fall()
            out = self.taps[-1].tdo
            self.board.drive[tdo] = 1 if out is None else out     # pulled up when off


def jtag_words(n, bits, walk=False, cap=False, a=0):
    """Host words for one command: header, then the bits 16 per word, LSB first."""
    words = [n << 3 | a << 2 | cap << 1 | walk]
    for i in range(0, n, 16):
        words.append((bits >> i) & 0xFFFF)
    return words


def jtag_tms(seq, cap=False):
    """A TMS walk from a string of '0'/'1', first bit first."""
    return jtag_words(len(seq), int(seq[::-1], 2), walk=True, cap=cap)


def jtag_bits(words, n):
    """RX words of an n-bit capture -> integer, first bit at bit 0."""
    v = 0
    for i, w in enumerate(words):
        v |= w << (16 * i)
    return v & ((1 << n) - 1)


# ---------------------------------------------------------------- CAN

CAN_POLY = 0x4599


def can_crc15(bits):
    crc = 0
    for b in bits:
        fb = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if fb:
            crc ^= CAN_POLY
    return crc


def can_fields(ident, data=(), rtr=False, dlc=None):
    """Unstuffed bits from SOF to the end of the CRC sequence (standard frame)."""
    dlc = len(data) if dlc is None else dlc
    bits = [0] + [(ident >> i) & 1 for i in range(10, -1, -1)] + [int(rtr), 0, 0]
    bits += [(dlc >> i) & 1 for i in range(3, -1, -1)]
    if not rtr:
        for byte in data:
            bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
    crc = can_crc15(bits)
    return bits + [(crc >> i) & 1 for i in range(14, -1, -1)]


def can_stuff(bits):
    out, run, last = [], 0, None
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            run, last = 1, 1 - b
    return out


def can_host_words(ident, data=(), rtr=False):
    """TX FIFO words for programs/can_node.s: header, then ID..data MSB first."""
    f = can_fields(ident, data, rtr)[1:-15]
    words = [len(f) - 12]
    for i in range(0, len(f), 16):
        chunk = f[i:i + 16] + [0] * (16 - len(f[i:i + 16]))
        words.append(sum(b << (15 - j) for j, b in enumerate(chunk)))
    return words


class CanBus:
    """Wired-AND CAN bus: the chip's TX pad, plus peer nodes, drives the chip's RX
    pad after `delay` cycles (transceiver loop delay)."""

    def __init__(self, nodes, tx="uo0", rx="ui0", delay=3):
        self.nodes, self.tx, self.rx = list(nodes), tx, rx
        self.pipe = [1] * delay
        self.board = None
        self.trace = []

    def tick(self):
        bus = self.board.level[self.tx]
        for n in self.nodes:
            bus &= n.tx
        self.trace.append(bus)
        self.pipe.append(bus)
        self.board.drive[self.rx] = self.pipe.pop(0)
        for n in self.nodes:
            n.step(bus)


class CanNodePeer:
    """Reference CAN 2.0A node: hard sync on recessive-to-dominant edges, sample
    at the bit center, destuffing, CRC15 check, ACK, arbitration, bus-idle
    detection (11 recessive bits). No error frames."""

    def __init__(self, bit, frames=(), ack=True):
        self.bit, self.ack = bit, ack
        self.queue = list(frames)       # (ident, data, rtr)
        self.tx = 1
        self.cnt = 0
        self.prev = 1
        self.idle_bits = 0
        self.rx = None                  # receive state while a frame is on the bus
        self.sending = None             # stuffed bits being sent
        self.received, self.sent, self.lost = [], [], 0

    # -- decode ------------------------------------------------------------
    def _start_frame(self):
        self.rx = {"bits": [], "run": 0, "last": None, "stuff_next": False, "phase": "stuffed",
                   "tail": 0, "need": None}

    def _rx_bit(self, b):
        r = self.rx
        if r["phase"] == "stuffed":
            if r["stuff_next"]:
                r["stuff_next"], r["run"], r["last"] = False, 1, b
                return
            r["bits"].append(b)
            r["run"] = r["run"] + 1 if b == r["last"] else 1
            r["last"] = b
            if r["run"] == 5:
                r["stuff_next"] = True
            n = len(r["bits"])
            if n == 19:
                rtr, dlc = r["bits"][12], int("".join(map(str, r["bits"][15:19])), 2)
                r["need"] = 19 + (0 if rtr else 8 * min(dlc, 8)) + 15
            if r["need"] and n == r["need"]:
                r["phase"] = "delim_or_stuff"
            return
        if r["phase"] == "delim_or_stuff":
            if r["stuff_next"]:
                r["stuff_next"] = False
                return
            r["phase"] = "ack"
            return
        if r["phase"] == "ack":
            r["ack_bit"] = b
            r["phase"] = "tail"
            return
        r["tail"] += 1
        if r["tail"] == 8:              # ACK delimiter + EOF
            self._finish()

    def _finish(self):
        r, self.rx = self.rx, None
        bits = r["bits"]
        ident = int("".join(map(str, bits[1:12])), 2)
        rtr, dlc = bits[12], int("".join(map(str, bits[15:19])), 2)
        n = 0 if rtr else min(dlc, 8)
        data = [int("".join(map(str, bits[19 + 8 * i:27 + 8 * i])), 2) for i in range(n)]
        if self.sending is not None:
            self.sent.append((ident, r["ack_bit"] == 0))
            self.queue.pop(0)
            self.sending = None
        else:
            self.received.append((ident, rtr, data, can_crc15(bits) == 0))
        self.idle_bits, self.need_idle = 0, 3       # intermission after EOF

    def _ack_slot_now(self):
        r = self.rx
        return r is not None and r["phase"] == "ack" and self.sending is None and self.ack \
            and can_crc15(r["bits"]) == 0

    # -- per cycle -----------------------------------------------------------
    need_idle = 11
    integrated = False

    def step(self, bus):
        fall = self.prev == 1 and bus == 0
        self.prev = bus
        if fall and self.sending is None and (self.rx is not None or self.integrated):
            # transmitters do not resync; a node joins the bus after 11 recessive bits
            if self.rx is None:
                self._start_frame()                  # SOF
            self.cnt = 0
        else:
            self.cnt += 1
            if self.cnt == self.bit:
                self.cnt = 0
        if self.cnt == 0:
            self._boundary()
        if self.cnt == self.bit // 2:
            self._sample(bus)

    def _boundary(self):
        if self.sending is not None:
            self.tx = self.sending[self.tx_i] if self.tx_i < len(self.sending) else 1
            self.tx_i += 1
            return
        if self.rx is None and self.queue and self.idle_bits >= self.need_idle:
            ident, data, rtr = self.queue[0]
            self.sending = can_stuff(can_fields(ident, data, rtr)) + [1]   # + CRC delimiter
            self.tx_i = 1
            self.tx = self.sending[0]
            self._start_frame()
            return
        self.tx = 0 if self._ack_slot_now() else 1

    def _sample(self, bus):
        if self.rx is None:
            self.idle_bits = self.idle_bits + 1 if bus else 0
            self.integrated |= self.idle_bits >= 11
            return
        r = self.rx
        if self.sending is not None and self.tx == 1 and bus == 0 and r["phase"] == "stuffed" \
                and len(r["bits"]) <= 12:
            self.sending = None                      # lost arbitration: keep receiving
            self.lost += 1
        self._rx_bit(bus)


# ---------------------------------------------------------------- host


# ---------------------------------------------------------------- CAN with fault confinement


def can_ext_fields(ident, data=(), rtr=False):
    """SOF to CRC of an extended (29-bit) frame."""
    b = [0] + [ident >> (28 - i) & 1 for i in range(11)] + [1, 1]
    b += [ident >> (17 - i) & 1 for i in range(18)] + [int(rtr), 0, 0]
    b += [len(data) >> (3 - i) & 1 for i in range(4)]
    if not rtr:
        b += [d >> (7 - i) & 1 for d in data for i in range(8)]
    crc = can_crc15(b)
    return b + [crc >> (14 - i) & 1 for i in range(15)]


class CanRefNode:
    """Reference node with the fault confinement of ISO 11898-1, one step per bit.

    frames: (ident, data, extended). `spoil`: number of frames to send with a wrong
    CRC. `mute` never drives the bus (a shadow receiver for comparing counters).
    """

    def __init__(self, bit, frames=(), mute=False, spoil=0):
        self.bit, self.queue, self.mute, self.spoil = bit, list(frames), mute, spoil
        self.tx = self.nxt = self.prev = 1
        self.cnt = 0
        self.tec = self.rec = 0
        self.st, self.n = "join", 0
        self.received, self.sent, self.errors, self.overloads, self.lost = [], [], [], 0, 0
        self.off = False

    def passive(self):
        return self.tec > 127 or self.rec > 127

    def step(self, bus):
        if self.prev and not bus and self.tx == 1:      # resynchronize, but not on own edges
            self.cnt = 0
            if self.st in ("idle", "susp") and not self.bits_due():
                self.nxt = 1
        else:
            self.cnt = (self.cnt + 1) % self.bit
            if self.cnt == 0:
                self.tx = 1 if self.mute else self.nxt
        self.prev = bus
        if self.cnt == self.bit // 2:
            self.sample(bus)

    def bits_due(self):
        return False

    def begin(self, send):
        self.st, self.raw, self.run, self.last, self.need = "frame", [], 0, None, None
        self.phase, self.out, self.oi = "stuffed", None, 0
        if send:
            ident, data, ext = self.queue[0]
            f = can_ext_fields(ident, data) if ext else can_fields(ident, data)
            if self.spoil:
                self.spoil -= 1
                f[-1] ^= 1
            self.out = can_stuff(f)
            self.arb = 32 if ext else 12

    def error(self, kind):
        self.errors.append(kind)
        sender = self.out is not None
        was = self.passive()
        if sender:
            if not (kind == "ack" and was) and kind != "arbstuff":
                self.tec += 8
        else:
            self.rec += 1
        self.role = "tx" if sender else "rx"
        if self.tec > 255:
            self.st, self.n, self.occ, self.off, self.nxt = "off", 0, 0, True, 1
            return
        self.flag(was)

    def flag(self, passive):
        self.st, self.n, self.quiet, self.nxt = "flag", 0, passive, 1 if passive else 0

    def overload(self):
        self.overloads += 1
        self.role = "ovl"
        self.flag(False)

    def sample(self, bus):
        getattr(self, "s_" + self.st)(bus)

    def s_join(self, bus):
        self.n = self.n + 1 if bus else 0
        if self.n == 11:
            self.st = "idle"
            self.idle(bus)

    def s_off(self, bus):
        self.n = self.n + 1 if bus else 0
        if self.n == 11:
            self.n, self.occ = 0, self.occ + 1
            if self.occ == 128:
                self.tec = self.rec = 0
                self.off, self.st = False, "join"

    def idle(self, bus):
        """At the center of a recessive idle bit: may the next bit be our SOF?"""
        self.nxt = 0 if self.queue and self.may_send else 1

    may_send = True

    def s_idle(self, bus):
        if not bus:
            self.begin(self.nxt == 0 and self.queue)
            self.frame_bit(bus)
            return
        self.idle(bus)

    def s_susp(self, bus):
        if not bus:
            self.begin(False)
            self.frame_bit(bus)
            return
        self.n += 1
        if self.n == 8:
            self.st = "idle"
            self.idle(bus)

    def s_ifs(self, bus):
        self.n += 1
        if not bus:
            if self.n < 3:
                return self.overload()
            self.begin(self.queue and not (self.passive() and self.was_tx))
            return self.frame_bit(bus)
        if self.n == 3:
            if self.passive() and self.was_tx:
                self.st, self.n = "susp", 0
            else:
                self.st = "idle"
                self.idle(bus)

    def s_flag(self, bus):
        self.n += 1
        if not self.quiet and bus and not self.mute:
            self.errors.append("flagbit")
            if self.role == "tx":
                self.tec += 8
            else:
                self.rec += 8
        if self.n == 6:
            self.st, self.n, self.nxt = "wait", 0, 1

    def s_wait(self, bus):
        if bus:
            self.st, self.n = "delim", 1
            return
        self.n += 1
        if self.role == "rx" and self.n == 1 and not self.quiet or self.n % 8 == 0:
            if self.role == "tx":
                self.tec += 8
            else:
                self.rec += 8

    def s_delim(self, bus):
        self.n += 1
        if not bus:
            if self.n == 8:
                return self.overload()
            return self.error("form")
        if self.n == 8:
            self.st, self.n, self.was_tx = "ifs", 0, self.role == "tx"

    def s_frame(self, bus):
        self.frame_bit(bus)

    def frame_bit(self, bus):
        if self.phase == "stuffed":
            if self.out is not None:
                want = self.out[self.oi]
                self.oi += 1
                stuff = self.run == 5
                if want != bus:
                    if want and len(self.raw) <= self.arb and not (stuff and want):
                        self.out = None                 # lost arbitration
                        self.lost += 1
                    else:
                        return self.error("arbstuff" if stuff and want and len(self.raw) <= self.arb
                                          else "bit")
            if self.run == 5:
                if bus == self.last:
                    return self.error("stuff")
                self.run, self.last = 1, bus
            else:
                self.raw.append(bus)
                self.run = self.run + 1 if bus == self.last else 1
                self.last = bus
            b = self.raw
            ext = len(b) > 13 and b[13] and b[12]
            head = 39 if ext else 19
            if len(b) == head:
                dlc = int("".join(map(str, b[head - 4:head])), 2)
                self.need = head + (0 if b[32 if ext else 12] else 8 * min(dlc, 8)) + 15
            if self.need == len(b) and self.run != 5:
                self.phase, self.nxt = "crcdel", 1
            elif self.out is not None:
                self.nxt = self.out[self.oi]
            return
        self.nxt = 1
        if self.phase == "crcdel":
            if not bus:
                return self.error("form")
            self.good = can_crc15(self.raw) == 0
            self.phase = "ack"
            if self.out is None and self.good:
                self.nxt = 0
        elif self.phase == "ack":
            if self.out is not None and bus:
                return self.error("ack")
            self.phase, self.n = "tail", 0
        else:
            self.n += 1
            if self.n == 1 and self.out is None and not self.good:
                return self.error("crc")
            if not bus:
                if self.n == 8 and self.out is None:
                    return self.overload()
                return self.error("form")
            if self.n == 7 and self.out is None:
                self.received.append(self.raw_frame())
                self.rec = max(self.rec - 1, 0) if self.rec <= 127 else 119
            if self.n == 8:
                self.was_tx = self.out is not None
                if self.was_tx:
                    self.sent.append(self.queue.pop(0))
                    self.tec = max(self.tec - 1, 0)
                self.st, self.n = "ifs", 0

    def raw_frame(self):
        b = self.raw
        num = lambda x: int("".join(map(str, x)) or "0", 2)
        ext = bool(b[13] and b[12])
        head = 39 if ext else 19
        body = b[head:-15]
        return (num(b[1:12] + (b[14:32] if ext else [])),
                [num(body[i:i + 8]) for i in range(0, len(body), 8)], ext)


def can_safe_words(pos, ident, data=()):
    """Host words of one frame for programs/can_safe.s, first word at ring position pos."""
    w = can_host_words(ident, data)
    return [pos] + w


def can_safe_events(words):
    """Host view of can_safe.s: ('rx', ident, data, ext), ('sent',), ('err', code, tec, rec), ..."""
    ev, frame, i = [], [], 0
    while i < len(words):
        w = words[i]
        i += 1
        if w >= 0x40:
            frame.append(w)
        elif w == 0x20:
            ident, ctl, data = frame[0] >> 1 & 0x7FF, frame[1], frame[2:-1]
            ext = bool(ctl & 0x20 and frame[0] & 1)
            if ext:
                ident = ident << 18 | (ctl & 0x1F) << 13 | (data[0] & 0xFFF) << 1 | data[1] >> 7 & 1
                data = data[2:]
            ev.append(("rx", ident, [d & 0xFF for d in data], ext))
            frame = []
        elif w in (0x10, 0x30, 0x31):
            ev.append(({0x10: "sent", 0x30: "off", 0x31: "on"}[w],))
            frame = []
        else:
            if i + 2 > len(words):
                break
            ev.append(("err", w, 255 - words[i], 255 - words[i + 1]))
            i += 2
            frame = []
    return ev


# ---------------------------------------------------------------- low-speed USB
USB_ACK, USB_NAK, USB_IN, USB_OUT, USB_SETUP, USB_DATA0, USB_DATA1 = 0x2, 0xA, 0x9, 0x1, 0xD, 0x3, 0xB
USB_J, USB_K, USB_SE0 = (0, 1), (1, 0), (0, 0)    # (D+, D-) at low speed


def usb_pid(pid):
    return pid | ((~pid & 0xF) << 4)


def usb_crc5(value, nbits=11):
    """Reflected CRC5 of a token's address and endpoint, inverted."""
    crc = 0x1F
    for i in range(nbits):
        crc = (crc >> 1) ^ 0x14 if (crc ^ (value >> i)) & 1 else crc >> 1
    return crc ^ 0x1F


def usb_crc16(data):
    """Reflected CRC16 of a data payload, inverted; sent low byte first."""
    crc = 0xFFFF
    for byte in data:
        for i in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc ^ (byte >> i)) & 1 else crc >> 1
    return crc ^ 0xFFFF


def usb_token(pid, addr, endp):
    v = addr | endp << 7
    return [usb_pid(pid), v & 0xFF, (v >> 8) | usb_crc5(v) << 3]


def usb_data(pid, data):
    c = usb_crc16(data)
    return [usb_pid(pid)] + list(data) + [c & 0xFF, c >> 8]


def usb_host_words(packet, crc16=False):
    """TX FIFO words for programs/usb_ls.s. With crc16, `packet` is the PID and
    payload and the firmware appends the CRC16."""
    words = [(len(packet) - 1) * 8 | (0x80 if crc16 else 0)]
    for i in range(0, len(packet), 2):
        words.append(packet[i] | (packet[i + 1] << 8 if i + 1 < len(packet) else 0))
    return words


def usb_line(packet):
    """Line states for one packet: SYNC, NRZI with bit stuffing, EOP."""
    bits = [0] * 7 + [1]
    for byte in packet:
        bits += [(byte >> i) & 1 for i in range(8)]
    state, ones, out = USB_J, 0, []
    for b in bits:
        for x in ([b, 0] if b and ones == 5 else [b]):
            if not x:
                state = USB_K if state == USB_J else USB_J
            out.append(state)
        ones = 0 if not b or ones == 5 else ones + 1
    return out + [USB_SE0, USB_SE0, USB_J]


class UsbLsPeer:
    """Low-speed USB node on D+ (uio0) and D- (uio1), packet level.

    Sends queued packets with bit time `bit` (a float models clock offset)
    after the bus has been idle for `gap` bits. Receives by recovering the
    clock from transitions, decoding NRZI, removing stuff bits and checking
    the stuff rule, the SYNC byte and the EOP. Records every edge time of a
    received packet so tests can check the sender's bit timing.
    """

    def __init__(self, bit, packets=(), gap=4, dp="uio0", dm="uio1"):
        self.bit, self.gap, self.dp, self.dm = bit, gap, dp, dm
        self.queue = [list(p) for p in packets]
        self.board = None
        self.t = 0
        self.idle = 0                   # cycles of J seen
        self.tx = None                  # (start cycle, line states)
        self.rx = None
        self.received, self.errors, self.sent = [], [], []

    def _line(self):
        return self.board.level[self.dp], self.board.level[self.dm]

    def tick(self):
        self.t += 1
        brd = self.board
        if self.tx is not None:
            start, states = self.tx
            i = int((self.t - start) / self.bit)
            if i < len(states):
                brd.drive[self.dp], brd.drive[self.dm] = states[i]
                return
            brd.drive[self.dp] = brd.drive[self.dm] = None
            self.sent.append(self.tx_packet)
            self.tx = None
            self.idle = 0
            return
        line = self._line()
        if self.rx is None:
            if line == USB_J:
                self.idle += 1
                if self.queue and self.idle >= self.gap * self.bit:
                    self.tx_packet = self.queue.pop(0)
                    self.tx = (self.t, usb_line(self.tx_packet))
                    brd.drive[self.dp], brd.drive[self.dm] = USB_J
                return
            if line == USB_K and self.idle >= self.bit:
                self.rx = {"prev": USB_J, "last": line, "next": self.t + self.bit / 2,
                           "bits": [], "ones": 0, "edges": [self.t], "se0": 0}
            self.idle = 0
            return
        r = self.rx
        if line != r["last"]:
            r["edges"].append(self.t)
            r["last"] = line
            if line != USB_SE0:
                r["next"] = self.t + self.bit / 2
        if line == USB_J and self.t - r["edges"][-1] > 8 * self.bit:
            self.rx = None              # no transitions for 8 bits: noise, not a packet
            return
        if self.t < r["next"]:
            return
        r["next"] += self.bit
        if line == USB_SE0:
            r["se0"] += 1
            return
        if r["se0"]:
            self._finish(r, line)
            return
        b = int(line == r["prev"])
        r["prev"] = line
        if r["ones"] == 6:
            if b:
                self.errors.append(f"t={self.t}: missing stuff bit")
            r["ones"] = 0
            return
        r["ones"] = r["ones"] + 1 if b else 0
        r["bits"].append(b)

    def _finish(self, r, line):
        self.rx = None
        self.idle = 0
        bits = r["bits"]
        if r["se0"] != 2 or line != USB_J:
            self.errors.append(f"t={self.t}: EOP SE0 for {r['se0']} bits, then {line}")
        if len(bits) % 8 or bits[:8] != [0] * 7 + [1]:
            self.errors.append(f"t={self.t}: {len(bits)} bits, SYNC {bits[:8]}")
            return
        data = [sum(bits[i + j] << j for j in range(8)) for i in range(8, len(bits), 8)]
        self.received.append(data)
        e = r["edges"]
        late = [round((x - e[0]) - round((x - e[0]) / self.bit) * self.bit, 2) for x in e]
        self.jitter = max(abs(x) for x in late)


class UsbHostPeer(UsbLsPeer):
    """USB host controller: transactions with timeouts, retries and toggles.

    script(host) is a generator that uses `yield from host.control(...)` and so on.
    corrupt: {packet number: bit}, flips a bit of a sent packet (after the PID's CRC was
    made); deaf: numbers of transactions whose answer the host misses."""

    def __init__(self, bit, script=None, addr=0):
        super().__init__(bit, gap=2.5)
        self.script, self.addr = script, addr
        self.gen, self.cond, self.done = None, None, False
        self.toggle_in = {}
        self.answers = []               # turnaround of the device, in bits
        self.corrupt, self.deaf = {}, set()
        self.n_tx = self.n_txn = 0
        self.hold = 0                   # cycles of SE0 left
        self.log = []

    def tick(self):
        if self.hold:
            self.hold -= 1
            self.board.drive[self.dp] = self.board.drive[self.dm] = 0 if self.hold else None
            self.t += 1
            self.idle = 0
            return
        busy = self.rx is None
        super().tick()
        if busy and self.rx is not None and self.eop is not None:
            self.answers.append((self.t - self.eop) / self.bit)
            self.eop = None
        if self.done or self.script is None:
            return
        if self.gen is None:
            self.gen = self.script(self)
        while self.cond is None or self.cond():
            try:
                self.cond = next(self.gen)
            except StopIteration:
                self.done = True
                return

    eop = None

    def send(self, packet):
        packet = list(packet)
        if self.n_tx in self.corrupt:
            b = self.corrupt[self.n_tx]
            packet[b // 8] ^= 1 << b % 8
        self.n_tx += 1
        self.eop = None
        n = len(self.sent)
        self.queue.append(packet)
        yield lambda: len(self.sent) > n
        self.eop = self.t - self.bit            # SE0 -> J: the last bit of the packet

    def answer(self):
        """The device's packet, or None after 18 bit times."""
        n, t0 = len(self.received), self.t
        yield lambda: len(self.received) > n or self.rx is None and self.t - t0 > 18 * self.bit
        self.n_txn += 1
        got = self.received[-1] if len(self.received) > n else None
        return None if self.n_txn - 1 in self.deaf else got

    def wait(self, bits):
        t0 = self.t
        yield lambda: self.t - t0 > bits * self.bit

    def reset(self, us=20):
        self.hold = int(us * 1.5 * self.bit)
        self.addr = 0
        self.toggle_in.clear()
        yield lambda: not self.hold
        yield from self.wait(10)

    def out(self, data, toggle, ep=0, setup=False):
        """SETUP or OUT transaction; returns the handshake PID or None."""
        yield from self.send(usb_token(USB_SETUP if setup else USB_OUT, self.addr, ep))
        yield from self.send(usb_data(USB_DATA1 if toggle else USB_DATA0, data))
        a = yield from self.answer()
        return a[0] & 0xF if a else None

    def in_(self, ep=0):
        """IN transaction; returns (PID, new data or None). Repeated data is acknowledged
        and dropped, data with a wrong CRC is not acknowledged."""
        yield from self.send(usb_token(USB_IN, self.addr, ep))
        a = yield from self.answer()
        if a is None:
            return None, None
        pid = a[0] & 0xF
        if pid not in (USB_DATA0, USB_DATA1):
            return pid, None
        if a != usb_data(pid, a[1:-2]):
            self.errors.append(f"t={self.t}: bad data packet {a}")
            return None, None
        yield from self.send([usb_pid(USB_ACK)])
        want = self.toggle_in.get(ep, 0)
        if (pid == USB_DATA1) != want:
            self.log.append(("repeat", ep))
            return pid, None
        self.toggle_in[ep] = 1 - want
        return pid, a[1:-2]

    def control(self, req, data=None, tries=200):
        """Control transfer. data: payload of a control write. Returns the data stage of a
        read, b"" for a write, "stall" or "fail"."""
        for _ in range(3):
            if (yield from self.out(req, 0, setup=True)) == USB_ACK:
                break
        else:
            return "fail"
        self.toggle_in[0] = 1
        length = req[6] | req[7] << 8
        got, toggle = [], 1
        if req[0] & 0x80 and length:
            fails = 0
            while len(got) < length:
                pid, d = yield from self.in_()
                if pid == USB_STALL:
                    return "stall"
                fails += pid is None
                tries -= 1
                if fails > 3 or not tries:
                    return "fail"
                if d is None:
                    yield from self.wait(20)
                    continue
                got += d
                if len(d) < 8:
                    break
            for _ in range(20):
                r = yield from self.out([], 1)
                if r in (USB_ACK, USB_STALL):
                    return got if r == USB_ACK else "stall"
                yield from self.wait(20)
            return "fail"
        for i in range(0, len(data or []), 8):
            for _ in range(20):
                r = yield from self.out(data[i:i + 8], toggle)
                if r in (USB_ACK, USB_STALL):
                    break
                yield from self.wait(20)
            else:
                return "fail"
            if r == USB_STALL:
                return "stall"
            toggle ^= 1
        while tries:
            pid, d = yield from self.in_()
            if pid == USB_STALL:
                return "stall"
            if d is not None:
                return [] if d == [] else "fail"
            tries -= 1
            yield from self.wait(20)
        return "fail"


USB_STALL = 0xE
USB_DEVICE_DESC = [18, 1, 0x10, 1, 0, 0, 0, 8, 0x09, 0x12, 0x01, 0x00, 0, 1, 0, 0, 0, 1]
USB_REPORT_DESC = [0x05, 1, 0x09, 2, 0xA1, 1, 0x09, 1, 0xA1, 0, 0x05, 9, 0x19, 1, 0x29, 3, 0x15, 0, 0x25, 1, 0x95, 3,
                   0x75, 1, 0x81, 2, 0x95, 1, 0x75, 5, 0x81, 3, 0x05, 1, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25,
                   0x7F, 0x75, 8, 0x95, 2, 0x81, 6, 0xC0, 0xC0]        # a boot mouse, 50 bytes
USB_CONFIG_DESC = [9, 2, 34, 0, 1, 1, 0, 0xA0, 50, 9, 4, 0, 0, 1, 3, 1, 2, 0, 9, 0x21, 0x11, 1, 0, 1, 0x22,
                   len(USB_REPORT_DESC), 0, 7, 5, 0x81, 3, 4, 0, 10]


class UsbMcu:
    """Software of the MCU behind programs/usb_dev.s: a mouse. port offers pop(),
    write_row(row, four words) and set_address_reg(value); tick() handles one word."""

    def __init__(self, port, reports=(), delay=0):
        self.port, self.reports, self.delay = port, [list(r) for r in reports], delay
        self.tag0, self.tag1, self.tog1 = 1, 1, 0
        self.words, self.kind, self.buf = [], None, []
        self.ep0 = []                   # packets left for endpoint 0
        self.address = None
        self.config = 0
        self.outs, self.last_tog, self.write, self.setups = [], None, None, []
        self.busy1 = False
        self.pending = []
        self.wait = 0
        self.board = None

    def mailbox(self, row, tag, pid, data=()):
        d = list(data) + [0] * (8 - len(data))
        w = [d[i] | d[i + 1] << 8 for i in range(0, 8, 2)]
        self.port.write_row(row + 1, w[1:] + [0])
        self.port.write_row(row, [tag & 0xFFFF, pid, 8 * len(data), w[0]])

    def next0(self):
        if self.ep0:
            pid, d = self.ep0.pop(0)
            self.mailbox(0, self.tag0, pid, d)

    def next1(self):
        if self.reports and not self.busy1 and self.config:
            self.mailbox(2, self.tag1, 0x4B if self.tog1 else 0xC3, self.reports.pop(0))
            self.busy1 = True

    def request(self, r):
        self.setups.append(r)
        self.write = None
        n, kind = r[6] | r[7] << 8, tuple(r[:2])
        reply = None
        if kind == (0x80, 6):
            reply = {1: USB_DEVICE_DESC, 2: USB_CONFIG_DESC}.get(r[3])
        elif kind == (0x81, 6) and r[3] == 0x22:
            reply = USB_REPORT_DESC
        elif kind == (0, 5):
            self.address, reply = r[2], []
        elif kind == (0, 9):
            self.config, reply = r[2], []
            self.tog1 = 0
            self.busy1 = False
        elif kind == (0x21, 9):         # SET_REPORT: a control write
            self.write, reply = n, []
        if reply is None:
            self.ep0 = [(0x1E, [])]
        elif r[0] & 0x80:
            reply = reply[:n]
            parts = [reply[i:i + 8] for i in range(0, len(reply), 8)]
            if len(reply) < n and len(reply) % 8 == 0:
                parts.append([])
            self.ep0 = [(0xC3 if i % 2 else 0x4B, p) for i, p in enumerate(parts)]
        else:
            self.ep0 = [(0x4B, [])]
        if self.write is None:
            self.next0()

    def tick(self):
        w = self.port.pop()
        if w is not None:
            self.words.append(w)
            self.pending.append(w)
        if self.wait:
            self.wait -= 1
            return
        if not self.pending:
            return self.next1()
        w = self.pending.pop(0)
        if w < 0x100:
            self.buf.append(int(f"{w:08b}"[::-1], 2))
        elif w in (0x101, 0x102, 0x103):
            self.kind, self.buf = w, []
        elif w in (0x142, 0x151):
            data, tog, kind = self.buf[:-2], int(w == 0x151), self.kind
            self.kind, self.wait = None, self.delay
            if kind == 0x101:
                self.tag0 += 1
                self.last_tog = 0
                self.request(data)
            elif tog != self.last_tog:
                self.last_tog = tog
                self.outs.append((kind - 0x102, tog, data))
                if self.write:
                    self.write -= len(data)
                    if self.write <= 0:
                        self.next0()
        elif w == 0x105:
            self.tag0 += 1
            if self.address is not None:
                self.port.set_address_reg(int(f"{self.address:08b}"[::-1], 2))
                self.address, self.tag1 = None, 1
            self.next0()
        elif w == 0x106:
            self.tag1 ^= 1
            self.tog1 ^= 1
            self.busy1 = False
        elif w == 0x107:
            self.ep0, self.address, self.config, self.busy1 = [], None, 0, False
            self.tag1, self.kind = 1, None


class UsbModelPort:
    """UsbMcu port straight into the golden model."""

    def __init__(self, board):
        self.b = board

    def pop(self):
        return self.b.sys.pop(0)

    def write_row(self, row, words):
        self.b.sys.buf.write_row(row, sum(w << 16 * (3 - k) for k, w in enumerate(words)))

    def set_address_reg(self, value):
        self.b.sys.set_reg(0, 1, value)


class HostFeeder:
    """Pushes words into an engine TX FIFO whenever there is room, after `delay` cycles."""

    def __init__(self, engine, words, delay=0):
        self.e, self.words, self.delay = engine, list(words), delay
        self.board = None

    def tick(self):
        if self.delay:
            self.delay -= 1
            return
        if self.words and self.board.sys.push(self.e, self.words[0]):
            self.words.pop(0)


class HostDrain:
    """Pops an engine RX FIFO every cycle."""

    def __init__(self, engine):
        self.e = engine
        self.words = []
        self.board = None

    def tick(self):
        w = self.board.sys.pop(self.e)
        if w is not None:
            self.words.append(w)


# ---------------------------------------------------------------- WS2812B


def ws2812_decode(trace, ns_per_cycle=1000 / US):
    """Decode a WS2812B data line. Returns one byte list per latched LED frame.

    Asserts the WS2812B windows: 0 = 400 ns high, 1 = 800 ns high, low part
    850 / 450 ns, each +/- 150 ns. A low of 280 us or more latches the frame;
    one between bits that is longer than its window but far from the latch
    time (up to half of it) is an underrun that the LEDs tolerate.
    """
    frames, bits = [], []
    e = edges(trace)
    assert trace[0] == 0 and len(e) % 2 == 0, "line must start and end low"
    for k in range(0, len(e), 2):
        high = (e[k + 1] - e[k]) * ns_per_cycle
        low = ((e[k + 2] if k + 2 < len(e) else len(trace)) - e[k + 1]) * ns_per_cycle
        bit = int(high > 600)
        assert abs(high - (800 if bit else 400)) <= 150, f"high time {high:.0f} ns"
        assert low >= (450 if bit else 850) - 150, f"low time {low:.0f} ns"
        bits.append(bit)
        if low >= 280_000:
            assert len(bits) % 8 == 0, "partial byte latched"
            frames.append([int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8)])
            bits = []
        elif low > (450 if bit else 850) + 150:
            assert len(bits) % 8 == 0, "underrun inside a byte"
            assert low <= 140_000, f"ambiguous low time {low:.0f} ns"
    assert not bits, "last frame not latched"
    return frames


# ---------------------------------------------------------------- PS/2


def ps2_word(byte):
    """RX word of a good frame: {stop, odd parity, data, start}."""
    parity = 1 ^ (bin(byte).count("1") & 1)
    return 1 << 10 | parity << 9 | byte << 1


class Ps2DevicePeer(GenPeer):
    """Keyboard side of PS/2: open-drain CLK and DAT, DAT changes while CLK is high.

    frames: byte, (byte, n) to stop after n bits, or ("bad", byte) for wrong parity.
    gap is the time between the last falling edge of a frame and the first of the next.
    glitch > 0 adds a low pulse of that many cycles in every high phase of CLK.
    """

    def __init__(self, frames, half, gap=None, glitch=0, clk="uio0", dat="uio1"):
        super().__init__()
        self.frames, self.half, self.glitch = frames, half, glitch
        self.gap = gap if gap is not None else 4 * half
        self.clk, self.dat = clk, dat

    def proc(self):
        self.set(self.clk, 1)
        self.set(self.dat, 1)
        yield 2 * self.half
        for fr in self.frames:
            word, n = None, 11
            if isinstance(fr, tuple) and fr[0] == "bad":
                word = ps2_word(fr[1]) ^ 1 << 9
            elif isinstance(fr, tuple):
                word, n = ps2_word(fr[0]), fr[1]
            else:
                word = ps2_word(fr)
            for i in range(n):
                self.set(self.dat, (word >> i) & 1)
                quarter = self.half // 4
                yield quarter
                if self.glitch:
                    self.set(self.clk, 0)
                    yield self.glitch
                    self.set(self.clk, 1)
                yield self.half - quarter - self.glitch
                self.set(self.clk, 0)
                yield self.half
                self.set(self.clk, 1)
            self.set(self.dat, 1)
            yield self.gap - 2 * self.half


# ---------------------------------------------------------------- MDIO


class MdioPhyPeer:
    """IEEE 802.3 Clause 22 PHY: 32 registers, output `delay` cycles after MDC rises."""

    def __init__(self, addr=1, regs=None, delay=18, mdc="uo0", mdio="uio0"):
        self.addr, self.regs, self.delay = addr, dict(regs or {}), delay
        self.mdc, self.mdio = mdc, mdio
        self.prev, self.ones, self.n, self.sh = 0, 0, None, 0
        self.pend = []
        self.writes, self.errors, self.rises, self.changed = [], [], [], 0
        self.last = None

    def tick(self):
        b = self.board
        while self.pend and self.pend[0][0] <= b.t:
            b.drive[self.mdio] = self.pend.pop(0)[1]
        c, d = b.level[self.mdc], b.level[self.mdio]
        if d != self.last:
            self.changed, self.last = b.t, d
        if c and not self.prev:
            self.rise(d)
        self.prev = c

    def out(self, v):
        self.pend.append((self.board.t + self.delay, v))

    def rise(self, d):
        t = self.board.t
        self.rises.append(t)
        if self.n is None:
            if d:
                self.ones += 1
            else:
                if self.ones < 32:
                    self.errors.append(f"t={t}: preamble of {self.ones}")
                self.ones, self.n, self.sh = 0, 1, 0
            return
        if self.n < 14 or self.n >= 14 and not self.read:
            if t - self.changed < 1:                # 10 ns setup is less than a cycle
                self.errors.append(f"t={t}: MDIO setup")
        self.sh, self.n = self.sh << 1 | d, self.n + 1
        if self.n == 14:
            self.op, self.pa, self.ra = self.sh >> 10 & 3, self.sh >> 5 & 31, self.sh & 31
            if self.sh >> 12 != 1 or self.op not in (1, 2):
                self.errors.append(f"t={t}: bad header {self.sh:#x}")
            self.read = self.op == 2
            self.mine = self.pa == self.addr
        if self.read and self.mine if self.n >= 14 else False:
            if self.n == 15:
                self.out(0)
            elif 16 <= self.n < 32:
                self.out(self.regs.get(self.ra, 0xFFFF) >> (31 - self.n) & 1)
            elif self.n == 32:
                self.out(None)
        if self.n == 32:
            if not self.read:
                if self.sh >> 16 & 3 != 2:
                    self.errors.append(f"t={t}: bad turnaround")
                if self.mine:
                    self.regs[self.ra] = self.sh & 0xFFFF
                    self.writes.append((self.ra, self.sh & 0xFFFF))
            self.n = None


# ---------------------------------------------------------------- LIN


def lin_pid(ident):
    b = [ident >> i & 1 for i in range(6)]
    return ident | (b[0] ^ b[1] ^ b[2] ^ b[4]) << 6 | (1 ^ b[1] ^ b[3] ^ b[4] ^ b[5]) << 7


def lin_checksum(data, pid=None):
    """Enhanced checksum (LIN 2.x) with a PID, classic without."""
    s = pid or 0
    for d in data:
        s += d
        if s > 255:
            s -= 255
    return ~s & 0xFF


class LinBus:
    """Wired-AND LIN bus: chip TXD (uo0) and peers in, chip RXD (ui0) out, after `delay`."""

    def __init__(self, peers=(), delay=0, txd="uo0", rxd="ui0"):
        self.peers, self.txd, self.rxd = list(peers), txd, rxd
        self.fifo = [1] * delay
        self.level, self.trace, self.short = 1, [], None

    def tick(self):
        v = self.board.level[self.txd]
        for p in self.peers:
            v &= p.step(self.level, self.board.t)
        if self.short is not None:
            v = self.short
        self.level = v
        self.trace.append(v)
        self.fifo.append(v)
        self.board.drive[self.rxd] = self.fifo.pop(0)


class LinNode:
    """Bus-side LIN node: sends scripted (level, bits) lists, and as a responder
    answers PIDs in `replies` after measuring break, sync and PID itself."""

    def __init__(self, bit, replies=None, script=(), start=0):
        self.bit, self.replies = bit, dict(replies or {})
        self.wave, self.low, self.frames = [], 0, []
        self.st, self.t0, self.prev = "idle", 0, 1
        for level, bits in script:
            self.wave.append((level, bits))
        self.start, self.pos, self.done = start, 0.0, not script

    def send(self, data, gap=1):
        for d in data:
            self.wave += [(1, gap), (0, 1)] + [(d >> i & 1, 1) for i in range(8)] + [(1, 1)]
        self.done = False

    def step(self, level, t):
        self.listen(level, t)
        if t < self.start or not self.wave:
            self.done = not self.wave
            return 1
        lv, bits = self.wave[0]
        self.pos += 1
        if self.pos >= bits * self.bit:
            self.pos -= bits * self.bit
            self.wave.pop(0)
        return lv

    def listen(self, level, t):
        fall, rise = self.prev and not level, level and not self.prev
        self.prev = level
        if fall:
            self.fell = t
        if rise and t - getattr(self, "fell", t) >= 12.5 * self.bit:
            self.st, self.bytes, self.brk = "gap", [], (t - self.fell) / self.bit
            return
        if self.st == "gap" and fall:
            self.st, self.t0, self.sh, self.n = "byte", t, 0, 0
        elif self.st == "byte" and t - self.t0 >= (self.n + 0.5) * self.bit:
            self.sh |= level << self.n
            self.n += 1
            if self.n == 10:
                self.bytes.append((self.sh >> 1 & 0xFF, self.sh & 1 == 0 and self.sh >> 9 == 1))
                self.st = "gap"
                if len(self.bytes) == 1:
                    self.frames.append(self.bytes)
                if len(self.bytes) == 2 and self.bytes[1][0] in self.replies:
                    self.send(self.replies[self.bytes[1][0]])


# ---------------------------------------------------------------- Modbus RTU


def modbus_crc(data):
    crc = 0xFFFF
    for d in data:
        crc ^= d
        for _ in range(8):
            crc = crc >> 1 ^ (0xA001 if crc & 1 else 0)
    return [crc & 0xFF, crc >> 8]


def even_parity(d):
    return bin(d).count("1") & 1


def modbus_wave(data, bad_parity=None, crc=True):
    """(level, bits) of a frame in 8E1."""
    w = []
    for i, d in enumerate(list(data) + (modbus_crc(data) if crc else [])):
        w += [(0, 1)] + [(d >> k & 1, 1) for k in range(8)] + [(even_parity(d) ^ (i == bad_parity), 1), (1, 1)]
    return w


def uart_8e1(trace, bit):
    """[(byte, parity ok, stop ok, start)] of a per-cycle trace."""
    out, t = [], 1
    while t < len(trace):
        if trace[t - 1] and not trace[t]:
            at = [t + int((k + 0.5) * bit) for k in range(11)]
            if at[-1] >= len(trace):
                break
            v = [trace[a] for a in at]
            d = sum(b << i for i, b in enumerate(v[1:9]))
            out.append((d, v[9] == even_parity(d), v[10] == 1, t))
            t = at[-1]
        t += 1
    return out


# ---------------------------------------------------------------- SD card, SPI mode


def crc7(data):
    c = 0
    for d in data:
        for i in range(7, -1, -1):
            fb = (c >> 6 ^ d >> i) & 1
            c = (c << 1 & 0x7F) ^ (0x09 if fb else 0)
    return c


def crc16_ccitt(data):
    c = 0
    for d in data:
        c ^= d << 8
        for _ in range(8):
            c = (c << 1 ^ (0x1021 if c & 0x8000 else 0)) & 0xFFFF
    return c


class SdCardPeer:
    """SDHC card in SPI mode: CMD0, 8, 17, 24, 55, 58, ACMD41, CRC always checked."""

    def __init__(self, ncr=1, nac=3, busy=2, init=2, sck="uo0", mosi="uo1", cs="uo2", miso="ui0"):
        self.pins = (sck, mosi, cs, miso)
        self.ncr, self.nac, self.busy, self.left = ncr, nac, busy, init
        self.mem, self.idle, self.app, self.log = {}, True, False, []
        self.out, self.inp, self.psck, self.clocks = [], [], 0, 0
        self.powered, self.bad_read, self.mute = False, False, False
        self.wr, self.reset()

    wr = None

    def reset(self):
        self.sh, self.n, self.inp, self.out, self.wr = 0, 0, [], [], None

    def tick(self):
        sck, mosi, cs, miso = self.pins
        lv = self.board.level
        rise, fall = lv[sck] and not self.psck, not lv[sck] and self.psck
        self.psck = lv[sck]
        if lv[cs]:
            self.reset()
            self.board.drive[miso] = 1
            if rise:
                self.clocks += 1
                self.powered |= self.clocks >= 74
            return
        if rise:
            self.sh, self.n = (self.sh << 1 | lv[mosi]) & 0xFF, self.n + 1
            if self.n == 8:
                self.n = 0
                self.byte(self.sh)
        if fall:
            if self.n == 0:
                self.cur = self.out.pop(0) if self.out else 0xFF
            self.board.drive[miso] = self.cur >> (7 - self.n) & 1

    cur = 0xFF

    def byte(self, b):
        if self.wr is not None:
            if self.wr["data"] is None:
                if b == 0xFE:
                    self.wr["data"] = []
                return
            self.wr["data"].append(b)
            if len(self.wr["data"]) == 514:
                d = self.wr["data"]
                ok = crc16_ccitt(d[:512]) == d[512] << 8 | d[513]
                if ok:
                    self.mem[self.wr["addr"]] = d[:512]
                self.out = [0xE5 if ok else 0xEB] + [0x00] * self.busy
                self.wr = None
            return
        if not self.inp and b & 0xC0 != 0x40:
            return
        self.inp.append(b)
        if len(self.inp) == 6:
            c, self.inp = self.inp, []
            self.command(c)

    def command(self, c):
        idx, arg = c[0] & 0x3F, int.from_bytes(bytes(c[1:5]), "big")
        ok = c[5] == crc7(c[:5]) << 1 | 1
        acmd, self.app = self.app, False
        self.log.append((idx, arg, ok))
        if not self.powered or self.mute:
            return
        r, more = int(self.idle), []
        if not ok:
            r |= 8
        elif idx == 0:
            self.idle, r = True, 1
        elif idx == 8:
            more = [0, 0, 1, arg & 0xFF]
        elif idx == 55:
            self.app = True
        elif idx == 41 and acmd:
            self.left -= 1
            self.idle = self.left > 0
            r = int(self.idle)
        elif idx == 58:
            more = [0xC0, 0xFF, 0x80, 0x00]
        elif idx == 17 and not self.idle:
            d = self.mem.get(arg, [0xFF] * 512)
            crc = crc16_ccitt(d) ^ self.bad_read
            more = [0xFF] * self.nac + [0xFE] + d + [crc >> 8, crc & 0xFF]
        elif idx == 24 and not self.idle:
            self.wr = {"addr": arg, "data": None}
        else:
            r |= 4
        self.out = [0xFF] * self.ncr + [r] + more


# ---------------------------------------------------------------- Quad SPI flash


class QspiFlashPeer:
    """Serial flash that knows one command: 0xEB, fast read quad I/O. Mode 0: it
    samples on rising and changes its outputs 1 + `tv` cycles after falling edges.
    Any other clock count or a short command shows up in `log`."""

    IO = [f"uio{i}" for i in range(4)]

    def __init__(self, mem, dummy=4, tv=0):
        self.mem, self.dummy, self.tv = mem, dummy, tv
        self.log = []                   # (command, address, mode, nibbles sent)
        self.sck, self.cs = 0, 1
        self.pending = []               # (time, nibble)
        self.min_high = self.min_low = 1 << 30
        self.last_edge = 0

    def tick(self):
        b = self.board
        cs, sck = b.level["uo1"], b.level["uo0"]
        io = sum(b.level[p] << i for i, p in enumerate(self.IO))
        if self.cs and not cs:
            assert not sck, "mode 0: SCK low when CS# falls"
            self.n = self.cmd = self.am = self.sent = 0
        elif not cs and sck != self.sck:
            width = b.t - self.last_edge
            if sck:
                if self.n:
                    self.min_low = min(self.min_low, width)
                if self.n < 8:
                    self.cmd = self.cmd << 1 | io & 1
                elif self.n < 16:
                    self.am = self.am << 4 | io
                self.n += 1
            else:
                self.min_high = min(self.min_high, width)
                if self.cmd == 0xEB and self.n >= 16 + self.dummy:
                    k = self.sent
                    byte = self.mem[((self.am >> 8) + k // 2) % len(self.mem)]
                    self.pending.append((b.t + self.tv, byte >> 4 if k % 2 == 0 else byte & 15))
                    self.sent += 1
        elif cs and not self.cs:
            self.log.append((self.cmd, self.am >> 8, self.am & 0xFF, self.sent))
            self.pending = []
            for p in self.IO:
                b.drive.pop(p, None)
        while self.pending and self.pending[0][0] <= b.t:
            for i, p in enumerate(self.IO):
                b.drive[p] = self.pending[0][1] >> i & 1
            self.pending.pop(0)
        if sck != self.sck:
            self.last_edge = b.t
        self.sck, self.cs = sck, cs


class NorFlashPeer:
    """Serial NOR flash: single, 1-1-4, 1-4-4 and QPI (4-4-4) transfers, mode 0.
    Programming only clears bits and wraps in the page, needs WEL, takes `busy` cycles
    and happens when CS# rises on a byte boundary. While busy only status reads work.
    It samples on rising edges and changes outputs 1 + `tv` cycles after falling ones."""

    IO = [f"uio{i}" for i in range(4)]
    # command: (address lanes or 0, clocks between address and data, data lanes, output)
    CMDS = {0x9F: (0, 0, 1, True), 0x05: (0, 0, 1, True), 0x06: (0, 0, 0, False),
            0x04: (0, 0, 0, False), 0x38: (0, 0, 0, False), 0xFF: (0, 0, 0, False),
            0x03: (1, 0, 1, True), 0x6B: (1, 8, 4, True), 0xEB: (4, 6, 4, True),
            0x02: (1, 0, 1, False), 0x32: (1, 0, 4, False), 0x20: (1, 0, 0, False)}

    def __init__(self, size=1 << 16, busy=3000, tv=0, stuck=False):
        self.mem = [0xFF] * size
        self.busy, self.tv, self.stuck = busy, tv, stuck
        self.wel = self.qpi = False
        self.until = -1                 # busy up to this time
        self.sck, self.cs, self.pending = 0, 1, []
        self.log, self.ignored, self.errors = [], [], []
        self.min_high = self.min_low = self.min_cs = 1 << 30
        self.last_edge = self.cs_rise = -1 << 20

    def status(self):
        return int(self.wip()) | self.wel << 1

    def wip(self):
        return self.board.t < self.until

    def release(self):
        self.pending = []
        for p in self.IO:
            self.board.drive.pop(p, None)

    def out(self):
        k, lanes = self.sent, 4 if self.qpi else self.fmt[2]
        i, sh = divmod(k * lanes, 8)
        if self.cmd == 0x05:
            byte = self.status()
        elif self.cmd == 0x9F:
            byte = [0xEF, 0x40, 0x18][i % 3]
        else:
            byte = self.mem[(self.addr + i) % len(self.mem)]
        v = byte >> (8 - lanes - sh) & (1 << lanes) - 1
        self.pending.append((self.board.t + self.tv, (lanes, v)))
        self.sent += 1

    def rise(self, io):
        """One clock of command, address, gap or data in."""
        self.n += 1
        one = 4 if self.qpi else 1
        if self.phase == "cmd":
            self.sh = self.sh << one | io & (1 << one) - 1
            self.k += one
            if self.k == 8:
                self.cmd = self.sh
                self.fmt = self.CMDS.get(self.cmd)
                if self.fmt is None:
                    self.errors.append(f"unknown command {self.cmd:#x}")
                    self.phase = "dead"
                elif self.wip() and self.cmd != 0x05:
                    self.ignored.append(self.cmd)
                    self.phase = "dead"
                else:
                    self.phase = "addr" if self.fmt[0] else "data"
                self.k = self.sh = 0
        elif self.phase == "addr":
            n = 4 if self.qpi else self.fmt[0]
            self.sh = self.sh << n | io & (1 << n) - 1
            self.k += n
            if self.k == 24:
                self.addr, self.k, self.sh = self.sh, 0, 0
                self.phase = "gap" if self.fmt[1] else "data"
        elif self.phase == "gap":
            self.k += 1
            if self.k == self.fmt[1]:
                if hasattr(b := self.board, "sys") and b.sys.uio()[1] & 0xF:
                    self.errors.append("pins still driven in the last dummy clock")
                self.phase, self.k = "data", 0
        elif self.phase == "data" and not self.fmt[3]:
            n = 4 if self.qpi else self.fmt[2]
            if not n:
                self.errors.append(f"extra clock in {self.cmd:#x}")
                return
            self.sh = self.sh << n | io & (1 << n) - 1
            self.k += n
            if self.k == 8:
                self.data.append(self.sh)
                self.k = self.sh = 0

    def finish(self):
        b = self.board
        if self.phase == "dead":
            return
        if self.phase != "data" or self.k:
            self.errors.append(f"CS# rose inside a byte or header ({self.phase}, {self.k})")
            return
        c = self.cmd
        self.log.append((c, self.addr, list(self.data) if self.data else self.sent))
        if c == 0x06:
            self.wel = True
        elif c == 0x04:
            self.wel = False
        elif c in (0x38, 0xFF):
            self.qpi = c == 0x38
        elif c in (0x02, 0x32, 0x20):
            if not self.wel:
                self.ignored.append(c)
                return
            if c == 0x20:
                a = self.addr & ~0xFFF
                self.mem[a:a + 4096] = [0xFF] * 4096
            else:
                for i, d in enumerate(self.data):
                    self.mem[self.addr & ~0xFF | (self.addr + i) & 0xFF] &= d
            self.wel = False
            self.until = b.t + (1 << 40 if self.stuck else self.busy)

    def tick(self):
        b = self.board
        cs, sck = b.level["uo1"], b.level["uo0"]
        io = sum(b.level[p] << i for i, p in enumerate(self.IO))
        if self.cs and not cs:
            if sck:
                self.errors.append("SCK high when CS# fell")
            self.min_cs = min(self.min_cs, b.t - self.cs_rise)
            self.phase, self.n, self.k, self.sh = "cmd", 0, 0, 0
            self.cmd = self.addr = self.sent = 0
            self.data, self.fmt = [], None
        elif not cs and sck != self.sck:
            w = b.t - self.last_edge
            if sck:
                if self.n:
                    self.min_low = min(self.min_low, w)
                self.rise(io)
            else:
                self.min_high = min(self.min_high, w)
                if self.phase == "data" and self.fmt[3]:
                    self.out()
        elif cs and not self.cs:
            self.cs_rise = b.t
            self.release()
            self.finish()
        while self.pending and self.pending[0][0] <= b.t:
            lanes, v = self.pending.pop(0)[1]
            if lanes == 1:
                b.drive["uio1"] = v
            else:
                for i, p in enumerate(self.IO):
                    b.drive[p] = v >> i & 1
        if sck != self.sck:
            self.last_edge = b.t
        self.sck, self.cs = sck, cs


# ---------------------------------------------------------------- SD card, native bus


def sd_bits(value, n):
    return [value >> i & 1 for i in reversed(range(n))]


def sd_block_lanes(data, lanes):
    """Line levels of a data block per clock, without start and end: data and CRC16s."""
    bits = [b for d in data for b in sd_bits(d, 8)]
    if lanes == 1:
        return bits + sd_bits(crc16_ccitt(data), 16)
    out = [bits[i] << 3 | bits[i + 1] << 2 | bits[i + 2] << 1 | bits[i + 3] for i in range(0, len(bits), 4)]
    crcs = []
    for lane in range(4):
        b = [v >> lane & 1 for v in out]
        crcs.append(sd_bits(crc16_ccitt([int("".join(map(str, b[i:i + 8])), 2) for i in range(0, len(b), 8)]), 16))
    return out + [sum(crcs[lane][i] << lane for lane in range(4)) for i in range(16)]


class SdNativeCard:
    """SDHC card on the native bus: identification, bus width, single and multiple block
    transfers. CRC7 and CRC16 are always checked and wrong commands get no answer, as on a
    real card. Samples on rising edges, changes lines 1 + `tv` cycles after falling ones.
    `ncr`: clocks from command to response; `nac`: from command to read data."""

    CID = bytes(range(0x11, 0x20))
    RCA = 0xB368

    def __init__(self, ncr=2, nac=2, busy=20, tv=0, init=2):
        self.ncr, self.nac, self.busy, self.tv, self.left = ncr, nac, busy, tv, init
        self.mem, self.log, self.errors, self.writes = {}, [], [], []
        self.state, self.app, self.lanes, self.clocks = "idle", False, 1, 0
        self.psck, self.inp = 0, None
        self.cq, self.dq = [], []       # per clock: level or None, for CMD and DAT
        self.rx = None                  # block being received
        self.multi = None               # (command, next address)
        self.pending = []
        self.mute, self.bad_crc, self.bad_data, self.bad_end, self.stuck = False, False, None, False, False
        self.since_resp = 1 << 20
        self.min_gap = 1 << 20
        self.min_high = self.min_low = 1 << 30
        self.last_edge = 0
        self.last_cmd_change = self.prev = None
        self.min_setup = self.min_hold = 1 << 30
        self.change = 0
        self.rise_t = -1 << 20

    def respond(self, bits):
        if self.mute:
            return
        if self.bad_end:
            bits = bits[:-1] + [0]
        self.cq = [None] * (self.ncr - 1) + bits + [None]
        self.since_resp = -len(self.cq)

    def r48(self, idx, arg, crc=True):
        c = crc7([idx, *arg.to_bytes(4, "big")]) if crc else 0x7F
        self.respond(sd_bits(idx, 8) + sd_bits(arg, 32) + sd_bits(c ^ self.bad_crc, 7) + [1])

    def status(self):
        return {"idle": 0, "ready": 1, "ident": 2, "stby": 3, "tran": 4, "data": 5, "rcv": 6}[self.state] << 9 | 0x100

    def read_block(self, addr, gap):
        d = self.mem.get(addr, [0xFF] * 512)
        v = sd_block_lanes(d, self.lanes)
        if self.bad_data is not None:
            v[self.bad_data] ^= 1
        full = (1 << self.lanes) - 1
        self.dq += [None] * (gap - 1) + [0] + v + [full] + [None]

    def command(self, bits):
        idx = int("".join(map(str, bits[2:8])), 2)
        arg = int("".join(map(str, bits[8:40])), 2)
        ok = crc7([0x40 | idx, *arg.to_bytes(4, "big")]) == int("".join(map(str, bits[40:47])), 2)
        ok &= bits[1] == 1 and bits[47] == 1
        app, self.app = self.app, False
        self.log.append((("A" if app else "") + str(idx), arg, ok))
        if not ok or self.clocks < 74:
            return
        st = self.state
        if idx == 0:
            self.state = "idle"
        elif idx == 8 and st == "idle":
            self.r48(8, arg & 0xFFF)
        elif idx == 55:
            self.app = True
            self.r48(55, self.status() | 0x20)
        elif app and idx == 41 and st == "idle":
            self.left -= 1
            self.r48(0x3F, 0x40FF8000 | (self.left <= 0) << 31, crc=False)
            if self.left <= 0:
                self.state = "ready"
        elif idx == 2 and st == "ready":
            self.state = "ident"
            self.respond(sd_bits(0x3F, 8) + [b for d in self.CID for b in sd_bits(d, 8)]
                         + sd_bits(crc7(self.CID) ^ self.bad_crc, 7) + [1])
        elif idx == 3 and st == "ident":
            self.state = "stby"
            self.r48(3, self.RCA << 16 | 0x500)
        elif idx == 7 and st == "stby" and arg >> 16 == self.RCA:
            self.state = "tran"
            self.r48(7, self.status())
            self.dq = [None] * 2 + [0] * self.busy
        elif idx == 13:
            self.r48(13, self.status())
        elif app and idx == 6 and st == "tran":
            self.lanes = {0: 1, 2: 4}[arg & 3]
            self.r48(6, self.status())
        elif idx in (17, 18) and st == "tran":
            self.r48(idx, self.status())
            self.dq = []
            self.read_block(arg, self.nac)
            if idx == 18:
                self.state, self.multi = "data", (18, arg + 1)
        elif idx in (24, 25) and st == "tran":
            self.state = "rcv"
            self.r48(idx, self.status())
            self.multi = (idx, arg)
            self.rx = []
        elif idx == 12 and st in ("data", "rcv"):
            self.r48(12, self.status())
            self.state, self.multi, self.rx = "tran", None, None
            self.dq = [None] * 2 + [0] * self.busy if st == "rcv" else []
        # everything else: illegal, no response

    def data_in(self, dat):
        full = (1 << self.lanes) - 1
        v = dat & full
        if self.rx == [] and v == full:
            return
        if not self.rx:
            if v:
                self.errors.append(f"start bit {v:x}")
            if self.cq:
                self.errors.append("write data during the response")
        self.rx.append(v)
        n = 4096 // self.lanes + 16
        if len(self.rx) == n + 2:
            if v != full:
                self.errors.append("no end bit")
            if hasattr(self.board, "sys") and not self.board.sys.uio()[1] & 0x10:
                self.errors.append("end bit not driven")
            cmd, addr = self.multi
            bits = [b for x in self.rx[1:-17] for b in sd_bits(x, self.lanes)]
            d = [int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, 4096, 8)]
            ok = sd_block_lanes(d, self.lanes) == self.rx[1:-1]
            self.writes.append((addr, ok))
            if ok:
                self.mem[addr] = d
            self.rx = [] if cmd == 25 else None
            if cmd == 24:
                self.state = "tran"
            self.multi = (cmd, addr + 1)
            stat = [0] + sd_bits(2 if ok else 5, 3) + [1]
            self.dq = [None] + [("s", b) for b in stat] + [("s", 0)] * (200_000 if self.stuck else self.busy * ok)

    def tick(self):
        b = self.board
        lv = b.level
        sck, cmd = lv["uo0"], lv["uio0"]
        dat = sum(lv[f"uio{4 + i}"] << i for i in range(4))
        if (cmd, dat) != self.prev:
            self.change, self.prev = b.t, (cmd, dat)
            if not self.cq and not self.dq:
                self.min_hold = min(self.min_hold, b.t - self.rise_t)
        if sck != self.psck:
            w = b.t - self.last_edge
            self.last_edge = b.t
            if sck:
                self.min_low = min(self.min_low, w)
                self.min_setup = min(self.min_setup, b.t - self.change)
                self.rise_t = b.t
                self.clocks += 1
                self.since_resp += 1
                if self.inp is None and not cmd and not self.cq:
                    self.inp = []
                    self.min_gap = min(self.min_gap, self.since_resp)
                if self.inp is not None:
                    self.inp.append(cmd)
                    if len(self.inp) == 48:
                        bits, self.inp = self.inp, None
                        self.command(bits)
                if self.rx is not None and not self.dq and "uio4" not in b.drive:
                    self.data_in(dat)
            else:
                self.min_high = min(self.min_high, w)
                c = self.cq.pop(0) if self.cq else None
                if not self.dq and self.multi and self.multi[0] == 18:
                    self.read_block(self.multi[1], 2)
                    self.multi = (18, self.multi[1] + 1)
                d = self.dq.pop(0) if self.dq else None
                self.pending.append((b.t + self.tv, c, d))
        self.psck = sck
        while self.pending and self.pending[0][0] <= b.t:
            _, c, d = self.pending.pop(0)
            if c is None:
                b.drive.pop("uio0", None)
            else:
                b.drive["uio0"] = c
            for i in range(4):
                if d is None or (i and (self.lanes == 1 or isinstance(d, tuple))):
                    b.drive.pop(f"uio{4 + i}", None)
                else:
                    b.drive[f"uio{4 + i}"] = d[1] if isinstance(d, tuple) else d >> i & 1


# ---------------------------------------------------------------- I3C


class I3cBus:
    """Targets on one SDA line (uio0), SCL is uio1. Zeros win in open drain; a target that
    drives a one against a zero is an error."""

    def __init__(self, *targets):
        self.targets = targets
        self.min_low = self.min_high = self.min_header_low = 1 << 30
        self.scl, self.last = 1, 0
        self.events = []                # START, Sr, STOP as all targets see them

    def tick(self):
        b = self.board
        sda, scl = b.level["uio0"], b.level["uio1"]
        for t in self.targets:
            t.bus = self
            t.step(b.t, sda, scl)
        if scl != self.scl:
            w = b.t - self.last
            self.last = b.t
            if scl:
                self.min_low = min(self.min_low, w)
                if any(t.phase in ("addr", "daa", "daaddr") and t.n for t in self.targets):
                    self.min_header_low = min(self.min_header_low, w)
            else:
                self.min_high = min(self.min_high, w)
        self.scl = scl
        d = [t.sda for t in self.targets if t.sda is not None]
        assert not (0 in d and 1 in d), f"t={b.t}: targets drive against each other"
        b.drive["uio0"] = d[0] if d else None


class I3cTarget:
    """SDR target: ENTDAA, SETDASA, RSTDAA, ENEC/DISEC, GETPID/GETBCR/GETDCR, private
    transfers on a register file with an index byte, in-band interrupts, hot-join.
    Changes SDA 1 + `tv` cycles after falling SCL edges, samples on rising ones."""

    def __init__(self, pid, bcr=0, dcr=0, static=None, tv=0, mem=None, dyn=None):
        self.pid, self.bcr, self.dcr, self.static, self.tv, self.dyn = pid, bcr, dcr, static, tv, dyn
        self.mem = list(mem or range(256))
        self.ptr, self.index_next = 0, True
        self.ibi = []                   # queued interrupts: payload bytes
        self.hot_join = self.request_role = False
        self.enabled = True
        self.nack_next = 0
        self.writes, self.errors, self.served, self.refused = [], [], [], 0
        self.phase, self.sda, self.queue = "idle", None, []
        self.psda = self.pscl = 1
        self.n = self.sh = 0
        self.ccc = None
        self.daa = False
        self.free_since = 0
        self.asking = None

    def put(self, v):
        self.queue.append((self.t + self.tv, v))

    def wants(self):
        if self.hot_join and self.dyn is None:
            return 0x04
        if self.dyn is not None and self.request_role:
            return self.dyn << 1
        if self.dyn is not None and self.ibi and self.enabled:
            return self.dyn << 1 | 1
        return None

    def step(self, t, sda, scl):
        self.t = t
        if scl and self.pscl and sda != self.psda:
            if sda:
                self.phase, self.ccc, self.daa, self.free_since, self.index_next = "idle", None, False, t, True
                self.queue, self.sda, self.asking = [], None, None
            else:
                fresh = self.phase == "idle" and self.ccc is None and self.free_since is not None
                self.phase, self.n, self.sh, self.index_next = "addr", 0, 0, True
                self.asking = self.wants() if fresh else None
                self.free_since = None
                if self.asking is None and self.sda is not None:
                    self.queue.append((t, None))
        elif scl and not self.pscl:
            self.rise(sda)
        elif not scl and self.pscl:
            self.fall()
        if self.free_since is not None and self.wants() is not None and t - self.free_since > 60 and sda and scl:
            self.sda = 0                # bus available: ask for the bus
        while self.queue and self.queue[0][0] <= t:
            self.sda = self.queue.pop(0)[1]
        self.psda, self.pscl = sda, scl

    def rise(self, sda):
        self.n += 1
        p = self.phase
        if p in ("addr", "rx", "daaddr"):
            if self.n <= 8:
                self.sh = self.sh << 1 | sda
                if p == "addr" and self.asking is not None and sda != self.asking >> (8 - self.n) & 1:
                    self.asking = None  # lost the arbitration
            elif p == "rx":
                if bin(self.sh).count("1") + sda & 1 != 1:
                    self.errors.append("parity")
                    self.phase = "dead"
                else:
                    self.byte(self.sh)
            elif p == "addr" and self.asking is not None:
                self.accepted = not sda
        elif p == "daa" and sda != self.bits[self.n - 1]:
            self.phase = "dead"         # a lower PID wins
            self.put(None)
        elif p == "tx" and self.n == 9 and self.more:
            self.put(None)              # T=1: the controller may take SDA now

    def fall(self):
        p, n = self.phase, self.n
        if p == "addr":
            if self.asking is not None:
                if n < 8:
                    self.put(0 if not self.asking >> (7 - n) & 1 else None)
                elif n == 8:
                    self.put(None)
                else:
                    self.asked()
            elif n < 8:
                self.put(None)
            elif n == 8:
                self.next = self.header(self.sh)
                self.put(0 if self.next else None)
                if not self.next:
                    self.phase = "dead"
            else:
                self.put(None)
                self.begin(self.next)
        elif p == "rx" and n == 9:
            self.n = self.sh = 0
        elif p == "tx":
            if n == 9:
                if not self.more:
                    self.put(None)
                    self.phase = "dead"
                    return
                self.n = n = 0
                self.cur = self.data.pop(0)
            if n < 8:
                self.put(self.cur >> (7 - n) & 1)
            else:
                self.more = bool(self.data)
                self.put(int(self.more))
        elif p == "daa":
            if n < 64:
                self.put(None if self.bits[n] else 0)
            else:
                self.put(None)
                self.phase, self.n, self.sh = "daaddr", 0, 0
        elif p == "daaddr":
            if n == 8:
                ok = bin(self.sh).count("1") & 1 and not self.nack_next
                if ok:
                    self.dyn = self.sh >> 1
                self.nack_next = max(0, self.nack_next - 1)
                self.put(0 if ok else None)
            elif n == 9:
                self.put(None)
                self.phase = "dead"

    def asked(self):
        if not self.accepted:
            self.refused += 1
            self.request_role = self.phase = None
            self.phase = "dead"
        elif self.asking == 0x04:
            self.hot_join, self.phase = False, "dead"
        else:
            data = self.ibi.pop(0)
            self.served.append(data)
            if self.bcr & 4:
                self.begin(("tx", list(data)))
            else:
                self.phase = "dead"

    def header(self, byte):
        a, r = byte >> 1, byte & 1
        if a == 0x7E:
            if not r:
                self.ccc = None
                return ("rx", "ccc")
            return ("daa",) if self.daa and self.dyn is None else None
        if self.ccc == 0x87 and self.static is not None and a == self.static and not r:
            return ("rx", "setdasa")
        if self.dyn is None or a != self.dyn:
            return None
        if self.nack_next:
            self.nack_next -= 1
            return None
        if self.ccc is not None and self.ccc & 0x80:
            get = {0x8D: list(self.pid.to_bytes(6, "big")), 0x8E: [self.bcr], 0x8F: [self.dcr]}
            if r:
                return ("tx", list(get[self.ccc])) if self.ccc in get else None
            return ("rx", "direct")
        if r:
            d = [self.mem[(self.ptr + i) & 0xFF] for i in range(256 - self.ptr)]
            return ("tx", d)
        return ("rx", "private")

    def begin(self, nxt):
        self.n = self.sh = 0
        self.phase = nxt[0]
        if nxt[0] == "tx":
            self.data = nxt[1]
            self.cur = self.data.pop(0)
            self.more = True
            self.put(self.cur >> 7)
        elif nxt[0] == "rx":
            self.what = nxt[1]
        else:
            v = self.pid << 16 | self.bcr << 8 | self.dcr
            self.bits = [v >> i & 1 for i in reversed(range(64))]
            self.put(None if self.bits[0] else 0)

    def byte(self, d):
        if self.what == "ccc" and self.ccc is None:
            self.ccc = d
            if d == 0x06:
                self.dyn = None
            elif d == 0x07:
                self.daa = True
        elif self.what == "setdasa":
            self.dyn = d >> 1
        elif self.what in ("ccc", "direct"):
            if self.ccc & 0x7F in (0, 1) and d & 1:
                self.enabled = self.ccc & 0x7F == 0
        elif self.index_next:
            self.ptr, self.index_next = d, False
        else:
            self.mem[self.ptr] = d
            self.writes.append((self.ptr, d))
            self.ptr = self.ptr + 1 & 0xFF


# ---------------------------------------------------------------- I2S


class I2sCodec:
    """Other end of an I2S link. As a target it follows BCLK (uo0) and WS (uo1), as a
    controller it makes them on ui0 and ui1 with `half` cycles (may be a fraction) per half
    period and `slot` bits per channel. `got`: (channel, bits) of each finished slot."""

    def __init__(self, samples, slot=16, half=None, tv=2, ws_skew=0):
        self.samples, self.slot, self.half, self.tv, self.skew = iter(samples), slot, half, tv, ws_skew
        self.master = half is not None
        self.bck, self.ws, self.n = (0, 1, 0)
        self.got, self.bits, self.chan = [], None, None
        self.cur, self.pending = [], []
        self.high, self.low = set(), set()      # widths seen
        self.last, self.first_ws, self.ws_out, self.dout = None, None, [], 0
        self.next_edge, self.count = None, 0
        self.errors = []

    def word(self):
        v = next(self.samples, 0)
        return [v >> i & 1 for i in reversed(range(self.slot))]

    def rise(self, ws, din):
        if self.first_ws is None:
            self.first_ws = ws
        if self.bits is not None:
            self.bits.append(din)
        if ws != self.chan:             # this was the last bit of the old channel
            if self.bits is not None:
                self.got.append((self.chan, self.bits))
            if self.bits is not None or ws == 0:
                self.bits = []
            self.chan = ws
            self.start = True

    def fall(self):
        """The next data bit, one BCLK after WS changed."""
        if getattr(self, "start", False):
            self.cur, self.start = self.word() if self.bits is not None else [], False
        return self.cur.pop(0) if self.cur else 0

    def tick(self):
        b = self.board
        t = b.t
        if self.master:
            din = b.level["uo0"]
            if self.next_edge is None:
                self.next_edge = t + 50.0
            if t >= self.next_edge:
                self.next_edge += self.half
                self.bck ^= 1
                if self.bck:
                    self.rise(self.ws, din)
                else:
                    self.count += 1
                    d = self.fall()
                    if self.count % self.slot == 0:
                        self.ws ^= 1
                    self.pending.append((t + self.tv, d))
            if din != self.dout and self.bck:
                self.errors.append(f"data changed while BCLK is high at {t}")
            self.dout = din
            self.ws_out.append(self.ws)
            b.drive["ui0"] = self.bck
            b.drive["ui1"] = self.ws_out[max(0, len(self.ws_out) - 1 - self.skew)]
        else:
            bck, ws, din = b.level["uo0"], b.level["uo1"], b.level["uo2"]
            if bck != self.bck:
                w, self.last = self.last is not None and t - self.last, t
                if w:
                    (self.low if bck else self.high).add(w)
                if bck:
                    self.rise(ws, din)
                else:
                    self.pending.append((t + self.tv, self.fall()))
            self.bck = bck
        while self.pending and self.pending[0][0] <= t:
            b.drive["ui2" if self.master else "ui0"] = self.pending.pop(0)[1]


# ---------------------------------------------------------------- RFFE


class RffeDevice:
    """RFFE device with a unique address (and the broadcast address 0), 64K registers,
    all register commands. Samples on falling, drives on rising edges. A frame with wrong
    parity ends the sequence without effect."""

    def __init__(self, usid, tv=1):
        self.usid, self.tv = usid, tv
        self.mem, self.log, self.errors = {}, [], []
        self.state, self.sck, self.sd, self.high = "idle", 0, 0, 0
        self.pending, self.corrupt = [], False
        self.min_half = 1 << 30
        self.last, self.idle, self.ssc_low = 0, [], None

    def expect(self, n, then):
        self.n, self.sh, self.then, self.state = n + 1, 0, then, "rx"

    def put(self, v):
        self.pending.append((self.board.t + self.tv, v))

    def command(self, v):
        sa, c = v >> 8, v & 0xFF
        if sa not in (self.usid, 0):
            self.state = "idle"
            return
        self.sa, self.cmd = sa, c
        if c & 0x80:
            self.write(0, [c & 0x7F])
        elif c >> 5 == 2:
            self.expect(8, lambda d: self.write(c & 31, [d]))
        elif c >> 5 == 3:
            self.read(c & 31, 1)
        else:
            long, rd = (c >> 4 == 3), c >> 5 == 1 if c >> 4 != 3 else c >> 3 & 1
            n = (c & 7 if long else c & 15) + 1
            self.todo, self.addr, self.data = n, 0, []
            left = [2 if long else 1]

            def address(d):
                self.addr, left[0] = self.addr << 8 | d, left[0] - 1
                if left[0]:
                    self.expect(8, address)
                elif rd:
                    self.read(self.addr, n)
                else:
                    self.expect(8, data)

            def data(d):
                self.data.append(d)
                if len(self.data) == n:
                    self.write(self.addr, self.data)
                else:
                    self.expect(8, data)
            self.expect(8, address)

    def write(self, a, data):
        self.todo_write = (a, data)
        self.state, self.parks = "park", 1

    def read(self, a, n):
        if self.sa == 0:
            self.errors.append("read from the broadcast address")
        bits = []
        for i in range(n):
            d = self.mem.get(a + i, (a + i) * 7 + 3 & 0xFF)
            b = [d >> k & 1 for k in reversed(range(8))]
            bits += b + [(sum(b) + 1 + self.corrupt) & 1]
        self.out, self.state, self.parks = bits, "turn", 1
        self.log.append(("r", a, n))

    def tick(self):
        b = self.board
        t, sck, sd = b.t, b.level["uo0"], b.level["uio0"]
        if sck != self.sck:
            self.min_half = min(self.min_half, t - self.last)
            if self.ssc:                # first clock of a sequence
                self.ssc_low = t - self.ssc_end
            self.last = t
            (self.rise if sck else self.fall)(sd)
            self.ssc = 0
        elif not sck:
            if sd and not self.sd:
                self.ssc = t
            elif self.sd and not sd and self.ssc:
                if self.state not in ("idle", "dead"):
                    self.errors.append(f"sequence start in state {self.state}")
                self.ssc_width, self.ssc_end = t - self.ssc, t
                self.idle.append(self.ssc - self.last)
                self.expect(12, self.command)
        self.sck, self.sd = sck, sd
        if "uio0" in b.drive and b.sys.uio()[1] & 1:
            self.errors.append("controller and device both drive")
        while self.pending and self.pending[0][0] <= t:
            v = self.pending.pop(0)[1]
            if v is None:
                b.drive.pop("uio0", None)
            else:
                b.drive["uio0"] = v

    ssc = ssc_width = ssc_end = 0

    def fall(self, sd):
        if self.state == "rx":
            self.sh, self.n = self.sh << 1 | sd, self.n - 1
            if self.n == 0:
                if bin(self.sh).count("1") & 1:
                    self.then(self.sh >> 1)
                else:
                    self.errors.append("parity")
                    self.state = "dead"
        elif self.state == "park":
            if sd:
                self.errors.append("bus park not low")
            a, data = self.todo_write
            for i, d in enumerate(data):
                self.mem[a + i] = d
            self.log.append(("w", a, list(data)))
            self.state = "idle"
        elif self.state == "turn":
            self.state = "tx"
        elif self.state == "txpark":
            self.put(None)
            self.state = "idle"

    def rise(self, sd):
        if self.state == "tx":
            if self.out:
                self.put(self.out.pop(0))
            else:
                self.put(0)
                self.state = "txpark"


# ---------------------------------------------------------------- DALI


class DaliBus:
    """DALI bus: low while anybody pulls it (uo0 low, or a wave added with `send`). Decodes
    every frame on it from the edge times; `gear(bits)` may return (delay, byte) replies."""

    def __init__(self, te, gear=None, dead=False):
        self.te, self.gear, self.dead = te, gear, dead
        self.level, self.edges, self.frames = 1, [], []
        self.waves = []                 # [start, levels per half bit, half bit length]
        self.gaps, self.last_end = [], None

    def send(self, start, bits, te=None):
        lv = [0, 1]
        for x in bits:
            lv += [1 - x, x]
        self.waves.append((start, lv, te or self.te))

    def reply(self, delay, byte, te=None):
        self.send(self.board.t + delay, [byte >> i & 1 for i in reversed(range(8))], te)

    def tick(self):
        b = self.board
        t = b.t
        v = b.level["uo0"]
        for s, lv, te in self.waves:
            k = int((t - s) // te)
            if 0 <= k < len(lv):
                v &= lv[k]
        if self.dead:
            v = 0
        b.drive["ui0"] = v
        if v != self.level:
            if not self.edges and self.last_end is not None:
                self.gaps.append(t - self.last_end)
            self.edges.append(t)
            self.level = v
        elif self.edges and v and t - self.edges[-1] > 3.5 * self.te:
            self.last_end = self.edges[-1]
            self.frames.append(self.decode(self.edges))
            self.edges = []
            if self.gear:
                for r in self.gear(self.frames[-1]) or ():
                    self.reply(*r)

    def decode(self, e):
        """Half-bit levels from the run lengths; None if it is no Manchester code."""
        lv, v = [], 0
        for a, b in zip(e, e[1:]):
            n = (b - a) / self.te
            if min(abs(n - 1), abs(n - 2)) > 0.25:
                return None
            lv += [v] * round(n)
            v ^= 1
        lv += [1] * (len(lv) % 2)
        pairs = list(zip(lv[::2], lv[1::2]))
        if any(x == y for x, y in pairs) or pairs[0] != (0, 1):
            return None
        return [y for _, y in pairs[1:]]


# ---------------------------------------------------------------- SENT

SENT_CRC = [0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5]   # table of SAE J2716


def sent_crc(nibbles):
    c = 5
    for n in nibbles:
        c = SENT_CRC[c] ^ n
    return SENT_CRC[c]


class SentSensor:
    """Sends SENT frames on ui0: pulses of `low` low ticks, tick length in cycles (may be a
    fraction), edges moved by up to `jitter` cycles."""

    def __init__(self, tick, jitter=0, rng=None, low=5):
        self.tk, self.jitter, self.rng, self.low = tick, jitter, rng, low
        self.falls = [200.0]            # start of each pulse

    def pulse(self, ticks):
        self.falls.append(self.falls[-1] + ticks * self.tk)

    def frame(self, status, data, crc=None, pause=0, skip=None):
        self.pulse(56)
        ns = [status, *data, sent_crc(data) if crc is None else crc]
        for i, n in enumerate(ns):
            if i != skip:
                self.pulse(12 + n)
        if pause:
            self.pulse(pause)

    def wave(self):
        j = (lambda: self.rng.uniform(-self.jitter, self.jitter)) if self.jitter else (lambda: 0)
        self.ev = [x for f in self.falls for x in ((f + j(), 0), (f + j() + self.low * self.tk, 1))]
        return self

    def tick(self):
        b = self.board
        b.drive.setdefault("ui0", 1)
        while self.ev and self.ev[0][0] <= b.t:
            b.drive["ui0"] = self.ev.pop(0)[1]

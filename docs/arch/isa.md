# Transition-Row Engine — ISA Draft v0.5

Status: the encoding in sections 5–8 is frozen. The golden model
(`sw/asm/model.py`) runs every acceptance program in section 12 in simulation;
the pytest suite is in `sw/tests`. The RTL (`src/`) matches the golden model
cycle by cycle in the cocotb suite (`test/`) and closes 60 MHz timing in all
three signoff corners (section 10). The engine FIFOs and the SPI host interface
are proven with SymbiYosys for every input sequence (`formal/README.md`).

Changes from v0.4:

- Section 8 and 11 define the implemented `IRQ`: a per-engine source mask
  (flags, RX FIFO not empty, TX FIFO not full), registered, routed through the
  output crossbar.
- Section 7.2 records how edge resync interacts with a pin the engine drives.
- Section 11: host IMEM row writes reach the macro one cycle later, through
  per-macro registers.

Changes from v0.3:

- Section 9 describes the implemented input path: the per-virtual-pin select
  sits between the two synchronizer stages, so the latency is unchanged.
- Section 10 adds the signoff results from the Tiny Tapeout flow.
- Section 11 replaces the register map sketch with the implemented map, and
  defines host read latency, pop commit and the reset synchronizer.

Changes from v0.2:

- Section 8.1 makes explicit eleven corner-case rules the golden model had to
  decide.
- Two paper-program bugs found in simulation are fixed: the SPI target CPHA=0
  bit order across frames (12.4), and the I2C controller `R1` values (12.5).

Changes from v0.1:

- 64-bit rows, 8-bit branch target (256 rows per engine), 8-bit immediate,
  6 reserved must-be-zero bits.
- Harvard organization: each engine owns a private instruction memory, one IHP
  single-port SRAM macro `RM_IHPSG13_1P_256x64_c2_bm_bist`. The macro's
  registered output is the fetch stage, with no branch penalty.
- Four protocol-agnostic primitives with frozen encodings: edge resync, 16-bit
  LFSR/CRC, run-length counter, timer capture.
- Real macro area and timing from the PDK liberty files. Tile area corrected to
  1.22 mm².
- New sections: related work and implementation risk.

## 1. Design principle

The hardware implements only primitives that serial IO protocols have in common.
Every protocol-specific decision lives in firmware. A program is a transition
table: each instruction ("row") is one state of a Mealy machine. It waits for a
condition, performs a set of actions, and picks one of two successor states.

| Category | Hardware primitive | Firmware (transition table) |
|---|---|---|
| 1. Signal level | Independent `out` and `oe` per pin, both writable in the same cycle; 2-FF input synchronizer; per-pin stability filter; output inversion | Open-drain (`out=0` fixed, toggle `oe`), push-pull, direction turnaround |
| 2. Timing | Auto-reloading timer, edge resync, timer capture, edge/level predicates, wait-for-condition, 2-input condition LUTs | Baud rate, sample point, CPOL/CPHA, setup/hold delays, clock recovery policy |
| 3. Framing | Shift registers with configurable direction, width and fill bit; FIFOs; masked compare; run-length counter | Start/stop bits, CS, START/STOP conditions, address match policy, bit stuffing |
| 4. Flow/error | Host-visible sticky flags, LFSR/CRC accumulator, trap (asynchronous abort) | ACK/NACK, clock stretching, stop-bit check, parity/CRC policy, error policy |
| 5. Host path | Fixed SPI host interface, program/config load, FIFO access, status/IRQ | Command word formats per protocol |
| 6. Concurrency | Independent engines, each with its own instruction memory; 4 global signal bits | Partitioning of protocols across engines |

Voltage levels are set by the pads and are out of scope.

The acceptance programs (section 12) required primitives beyond the initial list.
All are protocol-agnostic:

- **Trap**: a per-engine condition that aborts whatever the engine is doing and
  jumps to a vector. Needed for SPI-target CS deassertion and I2C START/STOP,
  both of which can occur at any point in a frame.
- **Input stability filter**: I2C spike suppression (50 ns at 400 kHz), skewing
  SDA against SCL so a data change at SCL fall is not taken for START/STOP, and
  debouncing.
- **Shift fill bit**: the value shifted into the vacated end of the output shift
  register. With fill=1 an empty register releases an open-drain line.
- **`S` / `I` predicates**: the next output bit and the last input bit, for
  bit-serial decoding of host command words and the I2C R/W bit.
- **Output inversion** in the pin crossbar: one virtual pin drives a differential
  pair (USB D+/D-, 10BASE-T TD+/TD-).

The stretch protocols (section 13) add four more, which keep firmware size bounded:

- **Edge resync**: clock recovery for self-clocked links (USB, CAN).
- **LFSR/CRC**: CRC5/CRC16 (USB), CRC15 (CAN), CRC8 (SMBus PEC) in one
  configurable register; parity is its 1-bit case.
- **Run-length counter**: bit stuffing and destuffing (USB, CAN, HDLC).
- **Timer capture**: pulse-width measurement (auto-baud, 1-Wire, IR, PWM decode).

## 2. Top level

```
                 +--------------------------------------------------------+
 ui_in[7:5] ---->| Host SPI target  --> IMEM write (engine stopped)        |
 uo_out[7] <-----|  (fixed HW)      --> config registers                  |
                 |                  <-> per-engine TX/RX FIFOs, status    |
                 |                                                        |
                 |   IMEM 0: SRAM 256x64          IMEM 1: SRAM 256x64     |
                 |       | (registered row)           | (registered row)  |
                 |   engine 0  <---- SIG[3:0] ---->  engine 1             |
                 |       |                             |                  |
                 |   input crossbar (sync + filter + select + invert)     |
                 |   output crossbar (select + invert, per physical pin)  |
                 +--------------------------------------------------------+
   ui_in[4:0], uio_in[7:0] --> input crossbar
   uo_out[6:0], uio_out[7:0], uio_oe[7:0] <-- output crossbar
```

**Harvard organization.** Each engine fetches only from its own IMEM. Engines
never read or write IMEM as data, and there is no self-modifying code. Constants
come from the 8-bit immediate, from host-written registers, or from the FIFO. The
host writes an engine's IMEM only while that engine is stopped, through the
macro's single port.

The first silicon target is `N_ENG = 2`. The word format allows up to 4 engines:
4 `SIG` predicates and 2 engine bits in the output crossbar. A 4-engine build
needs one more SRAM macro per engine (section 14).

## 3. Pin plan

| Pins | Use |
|---|---|
| `ui_in[7]` | `HOST_CSN` |
| `ui_in[6]` | `HOST_SCK` |
| `ui_in[5]` | `HOST_MOSI` |
| `uo_out[7]` | `HOST_MISO` |
| `ui_in[4:0]` | `IN0`–`IN4`, general protocol inputs |
| `uo_out[6:0]` | `OUT0`–`OUT6`, general protocol outputs |
| `uio[7:0]` | `BIO0`–`BIO7`, general bidirectional |

The host interface uses no bidirectional pins, so all 8 `uio` pins stay available
for protocols. Open-drain buses (I2C, 1-Wire) and tri-stated outputs (SPI-target
MISO) must sit on `uio`. Up to four I2C buses can coexist.

## 4. Engine state

| State | Width | Notes |
|---|---|---|
| `PC` | 8 | Address presented to the IMEM this cycle |
| `R0`–`R5` | 6 x 16 | General registers, host-writable as parameters; `R5` receives timer captures |
| `TC` | 16 | Timer counter; `PSEL` (2 bit) selects which of R0–R3 is the reload period |
| `OSR`, `oc` | 16 + 5 | Output shift register and shifted-bit count |
| `ISR`, `ic` | 16 + 5 | Input shift register and received-bit count |
| `CRC` | 16 | LFSR/CRC accumulator (width 1 = parity) |
| `RL`, `RLB` | 4 + 1 | Run-length count and last bit |
| `Z` | 1 | Zero flag from ALU ops |
| `out[7:0]`, `oe[7:0]` | 16 | Virtual pin output and output-enable latches |
| `F[3:0]` | 4 | Host-visible sticky flags |
| `TRAP_ARMED` | 1 | |
| Timeout | 8 + 16 | Prescaler and counter; `TMO` and the watchdog-stop flag (section 8.3) |

The host writes the per-engine configuration (section 11):

- entry PC
- shift configuration
- trap predicate and vector
- condition LUT slots `C0`–`C3`
- per-virtual-pin input select, invert and filter length
- LFSR width, polynomial and residue
- resync predicate
- timeout and watchdog enable
- run-length source, mode and length

## 5. Row format (64 bits)

```
 63   58 57 56     49 48    42 41    35 34    28 27 25 24       15 14     8 7      0
+-------+--+---------+--------+--------+--------+-----+-----------+--------+--------+
| RSVD  |IS|  IMM8   |  WAIT  | PIN A  | PIN B  | TMR |    DP     | BRANCH |  TGT   |
|   6   |1 |    8    | i|pred6| p3|t|s3| p3|t|s3|  3  | op4|a3|b3 | i|pred6|   8    |
+-------+--+---------+--------+--------+--------+-----+-----------+--------+--------+
```

| Field | Bits | Meaning |
|---|---|---|
| `RSVD` | 6 | Must be zero. The assembler and golden model reject nonzero values. |
| `IS` | 1 | DP operand `b` is replaced by `IMM8` (section 7.3) |
| `IMM8` | 8 | Zero-extended immediate. Must be zero when `IS=0`. |
| `WAIT` | 7 | Invert + predicate. The row holds until this is true. |
| `PIN A`, `PIN B` | 7 each | Virtual pin (3), target `out`/`oe` (1), source (3) |
| `TMR` | 3 | Timer control |
| `DP` | 10 | Datapath op (4) with two 3-bit operands |
| `BRANCH` | 7 | Invert + predicate. Selects `TGT` instead of `PC+1`. |
| `TGT` | 8 | Branch target |

The extra 16 bits over v0.1 go only to the 8-bit target, the immediate and its
select bit, and reserved bits. The datapath does not grow to fill them.

### 5.1 Execution semantics

Every engine evaluates one row per clock cycle.

1. All predicates read state at the start of the cycle. Nothing a row does is
   visible to its own `WAIT` or `BRANCH`.
2. If the trap is armed and the trap predicate is true, the row is ignored, the
   next row is the trap vector, and the trap disarms. This takes priority over
   the row.
3. Otherwise, if `WAIT` is false, the row stalls: no action, and the next row is
   the same row. Timers, resync, autopull and autopush keep running.
4. Otherwise all actions in the row commit at the clock edge, and the next row is
   `BRANCH ? TGT : PC+1`.

A row with no wait executes in one cycle. A wait releases on the first cycle its
predicate is true, and the row's actions happen in that same cycle. Default
encodings are `WAIT = TRUE` and `BRANCH = FALSE` (fall through).

If both pin slots write the same pin and target, slot B wins.

### 5.2 Fetch

The SRAM read is synchronous: an address presented at a clock edge returns its
row after that edge, and the macro's output register holds the current row. Each
cycle the engine computes the next row address combinationally from the current
row and predicates (stall, `PC+1`, `TGT` or trap vector) and presents it to the
SRAM. The next row is therefore available in the next cycle whatever the
decision, so branches, traps and stalls cost no extra cycles and the ISA timing
in 5.1 holds exactly.

Starting or restarting an engine costs one fetch cycle before the entry row
executes. A stalled row is simply re-read.

Because of rule 1, all 64 predicates, including the LUT slots, depend only on
registered state. They are computed in parallel with the SRAM access. After the
SRAM output, the critical path holds only the predicate select, the trap/branch
decision and the next-address mux (section 10).

## 6. Predicates (6-bit id)

| Id | Name | Meaning |
|---|---|---|
| `0x00` | `TRUE` | Always (inverted: `FALSE`, park forever) |
| `0x01` | `TICK` | Timer reached zero this cycle (one-cycle pulse) |
| `0x02` | `S` | Next bit `OSR` would shift out |
| `0x03` | `I` | Last bit shifted into `ISR` |
| `0x04` | `OSRE` | OSR empty (`oc == out_bits`) |
| `0x05` | `OSRL` | OSR on its last bit (`oc == out_bits-1`); in wide mode on its last group (section 8.4) |
| `0x06` | `ISRF` | ISR full (`ic == in_bits`) |
| `0x07` | `ISRL` | ISR one bit from full (`ic == in_bits-1`); in wide mode one group |
| `0x08` | `TXE` | TX FIFO (host to engine) empty |
| `0x09` | `RXF` | RX FIFO (engine to host) full |
| `0x0A` | `Z` | ALU zero flag |
| `0x0B` | `ACC` | `CRC[w-1]`: parity bit for `w=1`, CRC output bit otherwise |
| `0x0C`–`0x0F` | `SIG0`–`SIG3` | Global engine-to-engine signal bits |
| `0x10`–`0x17` | `<pin>` | Level of virtual pin 0–7 (synchronized, filtered) |
| `0x18`–`0x1F` | `rise(<pin>)` | Rising edge, one-cycle pulse |
| `0x20`–`0x27` | `fall(<pin>)` | Falling edge, one-cycle pulse |
| `0x28`–`0x2F` | `edge(<pin>)` | Either edge; the dual-edge primitive |
| `0x30`–`0x33` | `C0`–`C3` | Condition LUT slots |
| `0x34` | `CRCM` | `CRC` equals the configured residue |
| `0x35` | `RUN` | `RL >= RL_LEN` (a stuff bit is due) |
| `0x36` | `TMO` | Timeout: no `KICK` for the configured time (section 8.3) |
| `0x37`–`0x3F` | — | Reserved |

**Condition LUT slots.** Each slot holds two predicate ids `pa` and `pb` from
`0x00`–`0x2F` and a 4-bit truth table: `Cn = lut[{pa, pb}]`. This is how a
condition on two pins becomes a single predicate. For example, I2C START/STOP is
`edge(SDA) AND SCL` (`lut = 4'b1000`). Slots cannot reference slots.

Edge predicates are single-cycle pulses, so a row must already be waiting when
the edge arrives. Where that is not guaranteed, firmware waits on a level instead.

## 7. Actions

### 7.1 Pin slots

`target`: 0 = `out`, 1 = `oe`. `source`:

| Code | Syntax | Value written |
|---|---|---|
| 0 | — | No operation |
| 1 | `0` | 0 |
| 2 | `1` | 1 |
| 3 | `~` | Toggle current value |
| 4 | `S` | Next OSR output bit |
| 5 | `~S` | Its inverse (open-drain data: `SDA.oe=~S`) |
| 6 | `A` | `CRC[w-1]` (parity or CRC bit) |
| 7 | `~A` | Its inverse |

Open-drain is not a hardware mode. Firmware sets `out=0` once and then drives
`oe`: `oe=1` pulls the line low and `oe=0` releases it. For output-only pins
(`uo_out`), `oe` is ignored.

### 7.2 Timer control

| Code | Syntax | Effect |
|---|---|---|
| 0 | — | No change |
| 1–4 | `T=R0` … `T=R3` | `TC <- Rn`, `PSEL <- n`, timer runs |
| 5 | `T=half` | `TC <- R[PSEL] >> 1` (half-bit alignment) |
| 6 | `T=stop` | Timer stops; `TICK` never fires |
| 7 | `T=cap` | `R5 <- R[PSEL] - TC` (cycles elapsed since the last load), then `TC <- R[PSEL]` |

While the timer runs, each cycle: if `TC == 0`, `TICK` fires and
`TC <- R[PSEL]`; otherwise `TC <- TC - 1`. A load in the same cycle wins. A
period register value of `n` gives a `TICK` every `n+1` cycles, so periodic waits
do not drift.

**Edge resync** (configuration, no row bits). If enabled, whenever the resync
predicate (any id `0x00`–`0x2F`, usually `edge(<pin>)`) is true and the timer
runs, `TC <- R[PSEL] >> 1`. This re-centers the sample point on every data
transition, which is a digital PLL with hard synchronization. A timer action in
the executed row takes priority. Phase-error-limited resynchronization (CAN SJW)
is not provided; firmware can still disable resync between bits.

Resync also sees the engine's own edges. The input path of a bidirectional pin
follows what the engine drives, and so does a loopback select, so on a
half-duplex line every transition the engine drives re-centers its own timer
2–3 cycles later (plus any external loop delay). With a free-running bit timer
this stretches each bit that ends in a driven transition by that latency plus
one cycle. This is a property of the architecture, not something the RTL
filters. Programs handle it in one of two ways:

- Accept it where the protocol resynchronizes on edges anyway. The CAN node
  (`programs/can_node.s`) reloads half a bit on every tick, so its own edges
  move its sample point to the bus as seen through the transceiver. This also
  stretches its bits, which CAN does not allow (section 12.8).
- Leave resync off and re-center in firmware (as `programs/can_safe.s` does): a row that waits for a received
  edge issues `T=half`. The low-speed USB transceiver (`programs/usb_ls.s`)
  does this, and its transmit edges stay exactly on the bit grid.

### 7.3 Datapath ops

`a` and `b` index registers: 0–5 = `R0`–`R5`, 6 = `ISR`, 7 = `OSR`. With `IS=1`,
operand `b` is the zero-extended `IMM8`. This is allowed only for `MOV`, `XOR`,
`AND`, `MATCH` and `SEEK`, and for `ADD`, which sign-extends it; elsewhere `IS`
must be 0.

| Op | Syntax | Effect |
|---|---|---|
| 0 | — | No operation |
| 1 | `SHO` | Shift OSR one bit; feeds CRC and run-length if configured |
| 2 | `SHI p` | Shift level of virtual pin `p` into ISR; feeds CRC and run-length if configured |
| 3 | `SHX p` | `SHO` and `SHI p` in the same cycle |
| 4 | `PULL` | `OSR <- TX FIFO`, `oc <- 0`. If empty: TX underflow flag, OSR unchanged |
| 5 | `PUSH` | `RX FIFO <- ISR` (right-aligned), ISR and `ic` cleared. If full: RX overflow flag |
| 6 | `MOV a, b` | `reg[a] <- b`; writing ISR/OSR resets its count |
| 7 | `XOR a, b` | `reg[a] ^= b`, sets `Z` |
| 8 | `AND a, b` | `reg[a] &= b`, sets `Z` |
| 9 | `DEC a` | `reg[a] -= 1`, sets `Z` |
| 9, `IS=1` | `ADD a, #n` | `reg[a] += n`, `n` signed, -128 to 127; sets `Z`. `ADD a, #0` only tests for zero |
| A | `MATCH a, b` | `Z <- ((ISR ^ R[a]) & b) == 0` (address or sync-word match; `b` is the mask) |
| B | `CLR a` | `reg[a] <- 0`; `CLR OSR` marks OSR empty |
| C | `ACC a` | `CRC` control, see below; `b` must be 0 |
| D | `FLAG a, b` | `a`: 0 clear, 1 set host flag `F[b]` |
| E | `SIG a, b` | `a`: 0 clear, 1 set global `SIG[b]` (set wins over clear) |
| F | `CTL a, b` | `a`: 0 `TRAP off`, 1 `TRAP on`, 2 `STUFF`, 3 `SEEK b` (section 8.2), 4 `WIDE off`, 5 `WIDE on` (section 8.4), 6 `KICK` (section 8.3); 7 reserved |

`ACC a` sub-ops: 0 `CRC <- 0`; 1 `CRC <-` all ones (common CRC preset); 2 invert
all `w` bits; 3 accumulate on; 4 accumulate off; 5 `CRC <- CRC << 1` without
feedback (emits the next CRC bit on `A`); 6 and 7 (`ACC bank0`, `ACC bank1`)
select the CRC bank.

`CTL STUFF` records an inserted or removed stuff bit in the run-length counter
(section 8).

## 8. Shift unit, CRC, run-length, FIFOs, flags, trap

**OSR.** `out_bits` (1–16), direction (MSB/LSB first) and `fill` are configured
per engine. `S` is `OSR[out_bits-1]` (MSB first) or `OSR[0]` (LSB first). `SHO`
shifts toward the output end and inserts `fill` at the other. Loading the OSR
replaces the bits at and above `out_bits` with `fill`, so after `out_bits` shifts
`S` equals `fill`. `oc` saturates at `out_bits`, and `SHO` on an empty OSR only
shifts in `fill`. **Autopull** (optional): whenever `OSRE` and the TX FIFO is not
empty, the OSR reloads at the end of the cycle. A `SHO` in the reload cycle is
dropped.

**ISR.** `in_bits` (1–16) and direction are configured. Pushed words are always
right-aligned: MSB-first shifts left with the new bit at bit 0, and LSB-first
inserts at bit `in_bits-1` and shifts right. **Autopush** (optional): when `ISRF`
and the RX FIFO has room, the ISR is pushed and cleared at the end of the cycle.

**CRC.** Configured with width `w` (1–16), polynomial `P` (the `x^w` term is
implicit) and residue `Q`. With accumulate on, every bit `x` that `SHO` shifts
out or `SHI` shifts in (the source is selectable: in, out, or both) updates the
register:

```
fb  = x ^ CRC[w-1]
CRC = (CRC << 1) & mask(w)
if fb: CRC ^= P
```

Bits are processed in wire order. With `w=1, P=1` this reduces to `CRC ^= x`,
the v0.1 parity accumulator. To transmit a CRC, firmware drives `A` (or `~A`)
and issues `ACC 5` once per bit. To check a received CRC, firmware shifts the
CRC field in with accumulate on, then tests `CRCM`. Examples: USB CRC5
`w=5, P=0x05, Q=0x0C`; USB CRC16 `w=16, P=0x8005, Q=0x800D`; CAN CRC15
`w=15, P=0x4599`. CRC32 (Ethernet) is left to the host.

**CRC banks.** Width, polynomial and residue exist twice. `ACC bank0` and
`ACC bank1` choose the set that every CRC operation, `A`, `ACC` and `CRCM` use
from the next cycle on; restart selects bank 0. There is still one CRC register,
which the switch does not change, so firmware presets it afterwards. The source
(in, out or both) is common. One program can thus check USB tokens (CRC5) and
data packets (CRC16).

**Run-length.** Configured with source (input or output bit stream), mode
(consecutive ones, or consecutive equal bits) and length `RL_LEN` (1–8). For each
bit `x` on the source stream:

- Ones mode: `RL <- x ? RL+1 : 0`.
- Equal mode: `RL <- (x == RLB) ? RL+1 : 1`, then `RLB <- x`.

`RL` saturates at 15. `RUN` is true when `RL >= RL_LEN`. `CTL STUFF` applies the
effect of a complementary stuff bit: `RL <- 0` in ones mode, or `RL <- 1,
RLB <- ~RLB` in equal mode. Examples: USB is ones mode with length 6, CAN is
equal mode with length 5, and HDLC is ones mode with length 5.

**FIFOs.** Each engine has one TX (host to engine) and one RX (engine to host)
FIFO, 16 bits x 4 entries each. Each of them can be extended by a 255-word ring
in the buffer memory (section 8.2).

**Flags.** Each engine has `F0`–`F3` (set by firmware), TX underflow, RX
overflow, a host-side flag for a push into a full TX FIFO and the watchdog stop
(section 8.3). All are sticky,
and the host clears them with write-1-to-clear.

**IRQ.** Each engine has a source mask (host register `E+0x1B`) over its eight
flags, "RX FIFO not empty" and "TX FIFO not full". The chip `IRQ` is the OR over
engines of the masked sources, registered: it follows a condition two
cycles later. With the FIFO extension on, "RX FIFO not empty" means a word is ready for
the host, and "TX FIFO not full" means the TX ring is less than half full. The output crossbar can route it to any output pin, optionally inverted
for an active-low line. The level sources let a host sleep until data arrives or
room appears instead of polling; firmware can raise an interrupt with
`FLAG set n` on a masked flag.

**Trap.** Each engine has one trap: a predicate id (usually a LUT slot) and a
vector. It is armed by `TRAP on` and disarmed when taken or by `TRAP off`. It is
checked every cycle, including while a row is stalled.

### 8.1 Defined corner cases

The golden model implements these rules, and the RTL must match them.

1. `SHO` on an empty OSR shifts in `fill` only. It does not feed the CRC or the
   run-length counter.
2. `SHI` while the ISR is full drops the bit and sets RX overflow, even if
   autopush fires in the same cycle.
3. Autopull and an explicit `PULL` in the same cycle pop the TX FIFO once.
   Autopush and an explicit `PUSH` push once.
4. If `T=cap` and a datapath op both write `R5` in the same row, the datapath
   write wins.
5. Only `MOV` and `CLR` reset the ISR/OSR bit counts. `XOR`, `AND`, `DEC` and `ADD` on
   ISR/OSR leave the counts unchanged.
6. `MATCH a, b` requires `a` in `R0`–`R5`; any other value is an encoding error.
7. A partial `PUSH` in LSB-first mode is right-aligned as `ISR >> (in_bits - ic)`.
8. `T=half` loads the counter but does not start a stopped timer.
9. Engine restart clears the FIFOs, so the host must push TX data after starting
   the engine.
10. Loopback inputs (select codes 16–23) pass through the same 2-FF synchronizer
    as pad inputs.
11. Output inversion applies to `out` only. `uo_out` pins ignore `oe`.

### 8.2 FIFO extension and `SEEK`

Two switches per engine (host register `E+0x1C`, assembler `.buffer tx rx`) put
a ring of up to 255 words behind the TX and the RX FIFO. The rings live in the
buffer memory, one quarter each:

| Rows | Ring |
|---|---|
| 0–63 | engine 0 TX |
| 64–127 | engine 0 RX |
| 128–191 | engine 1 TX |
| 192–255 | engine 1 RX |

Word `n` of a ring is in row `base + n/4`; word 0 of a row is its first two
bytes on the host interface. A quarter whose switch is off is free for the host.

- **For the firmware nothing changes.** `PULL`, `PUSH`, autopull, autopush, `TXE`
  and `RXF` act on the 4-word FIFOs, which hardware refills from and drains into
  the rings. A refill delivers a word every 3 cycles when the memory is free.
- **For the host** the push and pop commands are the same. A push into a full TX
  ring is dropped and sets the flag at bit 6. RX overflow happens when the ring
  and the FIFO are both full (259 words).
- **Switched off**, which is the reset state, the host reaches the 4-word FIFOs
  directly.
- **Restart** empties the rings and sets their pointers to 0. Change the switches
  only while the engine is stopped, and restart it afterwards.

**`SEEK b`** empties the 4-word TX FIFO and moves the read position of the TX ring
to word `b[7:0]`, a register or an immediate. The next word the engine pulls is
the one at that position, and reading goes on from there up to the last word the
host pushed. `TXE` is true in the next cycle and becomes false 5 cycles after the
`SEEK` row if the memory is free. This covers two uses:

- **Prepared replies.** The host pushes several messages once. Firmware picks one
  with `SEEK` as soon as it knows which is needed, without the host.
- **Retransmission.** The host puts the ring position of a frame into its header
  word. Firmware keeps it in a register and seeks back when the frame fails.

Rules:

1. A word that would enter the TX FIFO in the cycle of the `SEEK` row is dropped.
2. `SEEK` does not touch the OSR. With autopull, the OSR may hold an old word;
   `CLR OSR` in the row after `SEEK` drops it.
3. The ring counts as full when its level, write position minus read position,
   is 255. The hardware does not protect words the engine has already read. A
   host that wants them replayed must not write that far.
4. With the switch off, `SEEK` only empties the TX FIFO.

The memory has one port. Each cycle it serves the first of: a host write, a host
row read, an RX drain, a TX refill, a fetch for the host.

### 8.3 Timeout and watchdog

Each engine has a second counter that only measures "nothing happened for too
long". It leaves the bit timer free and needs no rows.

- The host sets the time in units of 256 cycles (4.27 us at 60 MHz) in the
  global register `0x17 + e`; 0 switches it off. The longest time is 280 ms.
  Assembler: `.timeout CYCLES [watchdog]`, rounded up to the next unit.
- The counter starts at a restart and at every `KICK` (`CTL` 6). It runs while
  the engine runs. `KICK` in cycle t makes `TMO` false from the next row on, and
  true again from cycle t + 256 N + 1.
- `TMO` stays true until the next `KICK`. A row can wait or branch on it, and the
  trap can use it, which also ends a stalled `WAIT` (`.trap TMO -> label`).
- With the watchdog on (`E+0x05[7]`), a second full time without `KICK` stops the
  engine. All `out` and `oe` bits go to 0, as after a restart; no further row
  runs; flag bit 7 is set and can raise the IRQ (`E+0x1B[9]`, `.irq wdog`). Pins
  behind the crossbar inversion go to 1. A `uo` pin has no output enable, so its
  idle level should be the restart level (`oinv` for idle high).
- A stopped engine stays stopped until the host restarts it. A run command without
  restart does nothing, unless the host cleared flag bit 7 first; the engine
  then continues at the row it had reached, with its pins released.
- The other engine, `SIG` and the FIFOs are not affected.

Proven for every program and host behavior (`formal/tre_engine_props.vh`): after a
watchdog stop no pin is driven until a restart or a clear of the flag. With the
timeout off the engine equals the one before this feature (`formal/equiv.sby`).

The watchdog catches firmware that hangs or loops without `KICK`. It does not
catch firmware that keeps kicking while it does the wrong thing.

### 8.4 Wide shifts

One row can move 2 or 4 bits through as many pins, for dual and quad SPI and
narrow parallel buses. `E+0x05[8]` sets the number of lanes `N` (`.wide 2|4`).
`WIDE on` and `WIDE off` (`CTL` 5 and 4) switch the mode from the next row on, so
one program can send a command on one pin and data on four. A restart switches it
off. While it is on:

| Item | Meaning |
|---|---|
| `SHO` | Shifts the OSR by `N` bits, `oc += N` |
| `SHI p` | Shifts the levels of the pin group of `p` into the ISR, `ic += N` |
| `SHX p` | Both |
| `P.out=S` in the first pin slot | Puts the next `N` bits on the pin group of `P` |
| `P.oe=0`, `P.oe=1` in the first pin slot | Switches the whole group |
| `OSRL`, `ISRL` | `oc == out_bits-N`, `ic == in_bits-N` |

- A pin group is `N` virtual pins that start at a multiple of `N`; the low bits of
  the pin number are ignored. Any pads can be behind them.
- MSB first, the highest pin of the group carries the first bit (IO3 is bit 7, as
  in quad SPI). LSB first, the lowest pin does.
- The second pin slot, and every other source in the first, still act on one pin.
  In assembler the first pin action of a row takes the first slot. `S` and `I`
  stay single bits: the first to go out and the last that came in.
- `out_bits` and `in_bits` must be multiples of `N`, and the mode should change
  only on a word boundary: the counters are compared for equality.
- Wide shifts feed neither the CRC nor the run-length counter. Four chained CRC
  steps do not fit the clock period.

With the mode off the engine equals the one before this feature
(`formal/equiv.sby`). Examples: `programs/qspi_read.s`, `programs/qspi_flash.s`,
`programs/sd_dat.s`.

## 9. IO conditioning and derived limits

The input path for each physical pin is a 2-FF synchronizer. Each engine then
applies, per virtual pin: a 5-bit physical select, invert, a stability filter and
a previous-value register for edges. In the RTL the select and invert sit between
the two synchronizer stages: the first stage is shared per physical pin, and the
second stage is one register per virtual pin. The latency is the same two cycles
as a plain 2-FF synchronizer, and the 24:1 select mux is off the execute path.
Virtual pin configuration is meant to change only while the engine is stopped. The filter has length `N` in {0, 2, 4, 8}:
the filtered level changes only after the input has been stable for `N` cycles.

Physical input select codes are: 0–7 `ui_in`, 8–15 `uio_in`, 16–23 `uo_out`
loopback (on-chip self-test between engines), 24–31 reserved.

The output crossbar has one entry per physical output pin (`uo_out[6:0]`,
`uio[7:0]`): enable, invert, engine (2 bit), virtual pin (3 bit), plus a code for
`IRQ`. `uio_oe` follows the selected virtual pin's `oe`.

**Response latency.** An external edge reaches the predicates 2–3 cycles later,
plus `N` cycles of filter. A row that reacts drives the pad one cycle after it
executes. Worst case with filters off: 3 cycles, 50 ns at 60 MHz, plus about 10 ns
of pad round trip.

**SPI target maximum SCK.** The target changes MISO on one edge, and the
controller samples it half a period later:
`T/2 >= 3 x 16.7 ns + 10 ns + t_su(controller) ~ 65 ns`. So
**f_SCK <= ~7.5 MHz (f_clk/8)**. The same bound applies to the host interface,
whose SCK is specified at <= 5 MHz for margin.

**SPI controller.** SCK goes up to f_clk/4 (15 MHz). MISO is sampled through the
same synchronizer, though, so data is reliable only up to about f_clk/8 unless
firmware delays the sample row.

**Engine minimum phase.** A row turns around in one cycle, so an engine
alternating between two edge waits needs each phase to be at least 2 cycles.

## 10. Timing budget

**Two-stage engine.** The engine decides a row (predicates, next PC, pins, trap)
in the cycle the SRAM delivers it and executes its timer, datapath, FIFO and
`SIG` effects in the next cycle. The predicates the decide stage uses are those
of the state being written in that cycle, so the ISA is unchanged: a row sees
every effect of the row before it, branches cost nothing, and pins react as
before. `formal/equiv.sby` proves this against the single-cycle engine. Outside
the engine only two things move, both by one cycle: the `IRQ` output, and the
state the host reads. The numbers below are from the single-cycle engine.

These numbers come from the PDK liberty files for `RM_IHPSG13_1P_256x64_c2_bm_bist`
(IHP-Open-PDK `2bbec755`). The CMOS5L SRAM library is a link to the SG13G2 one.

| Parameter | slow 1.08 V / 125 °C | typ 1.20 V / 25 °C |
|---|---|---|
| Clock to `A_DOUT` | <= 5.46 ns | <= 3.27 ns |
| `A_ADDR` setup | negative (-0.07 to -1.27 ns) | negative |
| `A_ADDR` hold | 0.31–1.38 ns (fixed by hold buffers) | lower |

At 60 MHz (16.67 ns), slow corner: 16.67 - 5.46 - 0.5 (clock uncertainty) =
**10.7 ns** remains for the path from SRAM output to SRAM address:

- `A_DOUT` buffering (the macro drives at most 0.064 pF)
- predicate select: one 64:1 mux whose select comes from the row
- trap/branch combination
- 4:1 next-address mux (hold, `PC+1`, `TGT`, vector)

Estimated at 5–6 ns with routing, which leaves about 5 ns of slack. The
512-row macros are 1.3 ns slower, which is one reason to stay at 256 rows.

**Signoff results** (two engines, host interface, two SRAM macros; Tiny Tapeout
CMOS5L flow, LibreLane, 8x4 tiles, 16.66 ns clock):

| Item | Result |
|---|---|
| Setup worst slack, slow / typ / fast | +0.42 / +6.57 / +10.16 ns |
| Hold worst slack, slow / typ / fast | +0.84 / +0.43 / +0.21 ns |
| Routing DRC, LVS | 0 errors, match |
| Antenna | 0 violations |
| Max slew / capacitance / fanout checks | 0 / 5 / 1 pins (listed below) |
| Standard cells, utilization | 23.8K cells, 34.6 % (placement density target 33 %) |

The critical paths turned out not to be the SRAM fetch path but the
execute path: quasi-static configuration (shift and LUT configuration) through the
predicate mux, branch decision and the shared `SIG` register, routed across the
die. Closing them took three RTL changes (the input path above, a two-stage host
read mux, a synchronized reset) and four flow settings: resizer repair in all
three corners, timing-driven placement, post-global-route repair, and a 3.0 ns
placement-time setup margin. The placement-time timing estimate was 7 ns
optimistic for the slow corner, and the margin covers that gap. The slow corner
keeps only 0.96 ns of slack, so every feature added to the datapath needs a new
signoff run.

The v0.5 round (IRQ) then registered every value derived from the
configuration (bit-count compares, masks, the LSB-first insert position, CRC
index, masked polynomial and residue). The configuration paths moved from
+0.88 ns to +6.8 ns. The worst path is now the fetch-execute path the estimate
above describes: `A_DOUT` (5.5 ns), the predicate select, and the `executed`
fanout into the register write enables, at +0.79 ns. Per-macro IMEM write
registers and wider repair margins took the electrical check violations from
20 / 18 / 120 (slew / capacitance / fanout) to 2 / 4 / 1.

That configuration left two antenna violations after detailed routing, on
two long Metal2 nets into hold buffers, and a hold slack of only +0.07 ns in
the fast corner. Heuristic diode insertion before routing removed the
violations but inserted about 24K diodes and failed slow-corner setup by
0.61 ns. Raising the hold repair margins instead (placement 0.1 to 0.2 ns,
post-global-route 0.05 to 0.15 ns) gave 0 antenna violations and +0.21 ns of
hold slack, for 0.37 ns of slow-corner setup slack (+0.79 to +0.42 ns). The
table above is that configuration. Tiny Tapeout precheck passes.

**Remaining electrical check violations** (post-route STA, the same in all
three corners):

| Check | Pin | Value / limit | What drives it |
|---|---|---|---|
| Max capacitance | `u_imem0` `A_DOUT[38]` | 0.0730 / 0.064 pF (+14 %) | pin slot A target (out/oe) |
| Max capacitance | `u_imem1` `A_DOUT[10]` | 0.0681 / 0.064 pF (+6 %) | branch predicate bit 2 |
| Max capacitance | `u_imem1` `A_DOUT[1]` | 0.0681 / 0.064 pF (+6 %) | branch target bit 1 |
| Max capacitance | `u_imem1` `A_DOUT[40]` | 0.0652 / 0.064 pF (+2 %) | pin slot A pin bit 1 |
| Max capacitance | `u_imem1` `A_DOUT[0]` | 0.0644 / 0.064 pF (+0.6 %) | branch target bit 0 |
| Max fanout | resizer buffer `place4542` | 9 / 8 | a data net |

Silicon risk is low:

- **What the limit means.** 0.064 pF is the largest load in the SRAM macro's
  timing characterization. Above it, STA extrapolates the clock-to-output
  delay. Unlike an antenna violation, there is no damage mechanism.
- **How large the error can be.** Fitting the reported `A_DOUT` delays against
  their loads gives about 1.9 ns/pF in the slow corner and 0.7 ns/pF in the
  fast corner. The worst excess, 0.0096 pF, adds about 0.02 ns, which is 5 % of
  the 0.42 ns setup slack even if the extrapolation is off by a factor of two.
- **Where the pins sit.** None of the 1000 worst setup paths (slack +0.42 to
  +8.0 ns) or the 1000 worst hold paths in any corner goes through these five
  pins. The branch target bits feed only the next-address mux, which is short.
- **Slew.** There are no max-slew violations, so the signals these pins drive
  still have edges within the library limits.
- **The fanout violation** is one over the flow's limit of 8 on a buffer whose
  slew and capacitance pass. It is a flow rule, not a library limit.

## 11. Host interface

SPI mode 0, MSB first, byte-oriented. A transaction starts when `HOST_CSN` goes
low, followed by a command byte. `HOST_SCK` is specified at <= 5 MHz (half
period >= 6 clock cycles at 60 MHz).

| Cmd | Payload | Action |
|---|---|---|
| `0x02` | addr, then 2 bytes per register | Write config registers, auto-increment |
| `0x03` | addr, then read 2 bytes per register | Read config/status, auto-increment |
| `0x04` | run mask, restart mask | Start/stop engines; restart = fetch `ENTRY`, clear shift state, FIFOs, pins |
| `0x10+e` | 2 bytes per word | Push into engine `e` TX FIFO |
| `0x20+e` | read 2 bytes per word | Pop from engine `e` RX FIFO |
| `0x30+e` | addr, then 8 bytes per row | Write engine `e` IMEM, auto-increment; ignored (host error flag) while `e` runs |
| `0x40` | addr, then 8 bytes per row | Write the buffer memory, auto-increment |
| `0x41` | addr, then read 8 bytes per row | Read the buffer memory, auto-increment |

The buffer memory is a third 256 x 64 SRAM macro, shared with the FIFO
extension (section 8.2). The host may read and write it at any time. A read fetches the next row ahead, so after the last requested byte MISO
may show data of a row that was never written.

Registers are 16 bits, sent high byte first. Unlisted addresses read as 0 and
ignore writes.

| Address | Register | Fields |
|---|---|---|
| `0x00` | ID | `0x5452` |
| `0x01` | Global status | `[1:0]` running mask, `[8]` IMEM write error (sticky), `[9]` `IRQ` |
| `0x08`–`0x16` | Output crossbar, physical pins `uo0`–`uo6`, `uio0`–`uio7` | `[0]` enable, `[1]` invert, `[3:2]` engine, `[6:4]` virtual pin, `[7]` drive `IRQ` instead (oe = 1) |
| `0x17`, `0x18` | Timeout of engine 0, 1 | Units of 256 cycles, 0 = off (section 8.3) |
| `E+0x00` | Entry row | `[7:0]` |
| `E+0x01` | Engine status (read only) | `[7:0]` PC, `[10:8]` TX FIFO level, `[13:11]` RX FIFO level, `[14]` running |
| `E+0x02` | Flags, write 1 to clear | `[3:0]` `F0`–`F3`, `[4]` TX underflow, `[5]` RX overflow, `[6]` host push to a full TX FIFO, `[7]` stopped by the watchdog |
| `E+0x03` | Shift config | `[4:0]` out bits, `[5]` OSR MSB first, `[6]` fill, `[7]` autopull, `[12:8]` in bits, `[13]` ISR MSB first, `[14]` autopush |
| `E+0x04` | Trap | `[5:0]` predicate, `[6]` enable, `[15:8]` vector row |
| `E+0x05` | Resync, watchdog, lanes | `[5:0]` resync predicate, `[6]` resync enable, `[7]` watchdog enable, `[8]` lanes of a wide shift (0: 2, 1: 4) |
| `E+0x06`–`0x09` | Condition LUTs `C0`–`C3` | `[5:0]` predicate A, `[11:6]` predicate B, `[15:12]` truth table |
| `E+0x0A`–`0x11` | Virtual pins 0–7 | `[4:0]` physical select, `[5]` invert, `[7:6]` filter (0, 2, 4, 8 cycles), `[8]` enable |
| `E+0x12` | CRC / run-length config | `[4:0]` CRC width (1–16), `[6:5]` CRC source (0 in, 1 out, 2 both), `[7]` run-length stream (0 in, 1 out), `[8]` run-length mode (0 ones, 1 equal bits), `[12:9]` run-length threshold (1–8) |
| `E+0x13` | CRC polynomial | |
| `E+0x14` | CRC residue | |
| `E+0x15`–`0x1A` | `R0`–`R5` | Read returns the live register |
| `E+0x1B` | IRQ mask | `[6:0]` flags as in `E+0x02`, `[7]` RX FIFO not empty, `[8]` TX FIFO not full, `[9]` watchdog stop |
| `E+0x1C` | FIFO extension, CRC bank 1 width | `[0]` TX ring, `[1]` RX ring, `[12:8]` CRC bank 1 width (1–16) |
| `E+0x1D` | Ring levels (read only) | `[7:0]` TX, `[15:8]` RX; the 4-word FIFOs are not included |
| `E+0x1E` | CRC bank 1 polynomial | |
| `E+0x1F` | CRC bank 1 residue | |

Reserved for sampling pads on both clock edges, write 0: `E+0x05` `[9]` and
`E+0x0A`–`0x11` `[9]`. All pad sampling is in `src/tre_input.v`.

`E = 0x20 + 0x20*e`. Configuration registers are meant to change only while the
engine is stopped; `R0`–`R5` may be written at any time.

Semantics the RTL defines:

- **Run and restart.** `0x04` with a run bit set and its restart bit clear
  resumes the engine where it stopped. Restart without run resets the engine
  stopped, so the host can preload the TX FIFO before starting it.
- **Reads.** A received byte is processed one cycle after its last SCK edge, and
  a register read takes two more cycles (block muxes, then block select). The
  first MISO bit of a 16-bit word is therefore valid about 7 cycles after the
  last SCK rise of the address byte, within the 12-cycle low phase at 5 MHz.
- **Pop.** `0x20+e` peeks the RX FIFO head when the command byte arrives and
  removes the word only after its low byte has been clocked out. A transaction
  that ends early leaves the word in the FIFO. An empty FIFO reads as 0 and
  removes nothing.
- **Push.** A push into a full TX FIFO is dropped and sets the flag at bit 6.
- **IMEM writes** to a running engine are dropped and set the IMEM write error
  bit. A row reaches the macro one cycle after its last byte, through a
  register next to each macro.

`rst_n` passes through a 2-FF synchronizer, so the internal reset starts and ends
two cycles after the pin. On reset, all engines stop and all configuration
resets. IMEM is not reset, and engines cannot run until the host loads them. A
full reload is 2 x 256 rows x 8 bytes = 4 KB, about 7 ms at 5 MHz.

## 12. Acceptance programs

Assembly syntax:

```
label:  [WAIT cond,] action, action, ... [-> target [if cond]]
```

- A condition can be prefixed with `!`.
- `-> target` without `if` is unconditional.
- `#n` is an immediate.
- `; text` is a comment.

All numbers below are for 60 MHz.

### 12.1 UART TX (8N1, optional parity)

Config: LSB first, `out_bits=8`, no autopull. `R0` = cycles per bit - 1
(115200 baud: `R0=520`, -0.03 % error).

```
        TX.out=1, TX.oe=1, T=R0             ; idle high
idle:   WAIT !TXE, PULL, TX.out=0, T=R0     ; start bit, restart bit timer
bit:    WAIT TICK, TX.out=S, SHO -> bit if !OSRL
        WAIT TICK, TX.out=1                 ; stop bit
        WAIT TICK -> idle
```

5 rows. Parity: set CRC width 1 with accumulate on, insert `WAIT TICK, TX.out=A`
before the stop bit, and clear the CRC in the stop-bit row.

### 12.2 UART RX (hard case 1)

Config: LSB first, `in_bits=9` (8 data + stop), autopush. `R0` = cycles per bit - 1.

```
        T=R0                                ; period register = R0
idle:   WAIT fall(RX), T=half               ; start edge: next TICK at mid start bit
        WAIT TICK -> idle if RX             ; high at mid start bit: glitch, ignore
bit:    WAIT TICK, SHI RX -> bit if !ISRL   ; 8 data bits + stop bit at bit centers
        -> idle if RX                       ; stop bit high: frame OK
        WAIT RX, FLAG set 0 -> idle         ; framing error or break: wait for idle line
```

6 rows. After `T=half`, the timer reloads from `R0`, so every later `TICK` lands
on a bit center. Each pushed word carries the stop bit in bit 8, which lets the
host tie framing errors to individual bytes. `F0` is the sticky summary.

### 12.3 SPI controller, modes 0–3 (hard case 2a)

Pins: SCK, MOSI and CS on `uo_out`, MISO on `ui_in`. Config: MSB first,
`out_bits=in_bits=8`, autopull, autopush. `R0` = half SCK period - 1.

CPOL only sets the idle level of SCK. Every edge is a toggle, so one body serves
both polarities, and CPHA selects the body.

CPHA = 0 (modes 0, 2):

```
        SCK.out=CPOL, CS.out=1, T=R0
idle:   WAIT !OSRE, CS.out=0, T=R0          ; byte available: select, restart phase
        MOSI.out=S, SHO                     ; first bit before the leading edge
lead:   WAIT TICK, SCK.out=~, SHI MISO      ; leading edge: sample
        WAIT TICK, SCK.out=~, MOSI.out=S, SHO -> lead if !OSRE  ; trailing: next bit
        WAIT TICK, CS.out=1 -> idle         ; CS hold, deselect
```

CPHA = 1 (modes 1, 3):

```
        SCK.out=CPOL, CS.out=1, T=R0
idle:   WAIT !OSRE, CS.out=0, T=R0
lead:   WAIT TICK, SCK.out=~, MOSI.out=S, SHO   ; leading edge: shift out
        WAIT TICK, SCK.out=~, SHI MISO -> lead if !OSRE  ; trailing: sample
        WAIT TICK, CS.out=1 -> idle
```

6 and 5 rows. Autopull refills the OSR two cycles after it empties, so CS stays
low across bytes as long as the host keeps the FIFO fed. CS deasserts when the
FIFO runs dry at a byte boundary. Longer framing can put a control bit in the
FIFO word and decode it with `S`, as in 12.5.

### 12.4 SPI target, modes 0–3 (hard case 2b)

Pins: SCK, MOSI and CS are inputs; MISO is on a `uio` pin so it can tri-state.
Config: MSB first, 8/8 bits, autopull, autopush. Trap: `rise(CS)` -> `idle`.

`edge(SCK)` makes the program independent of CPOL. SCK idles at CPOL while CS is
high, so the first edge after CS falls is always the leading edge.

CPHA = 0:

```
idle:   MISO.oe=0, TRAP on                  ; released; CS rise anywhere lands here
        CLR ISR                             ; drop a partial word from an aborted frame
        WAIT !CS, MISO.oe=1, MISO.out=S     ; selected: first bit before leading edge
lead:   WAIT edge(SCK), SHX MOSI            ; leading edge: sample MOSI, retire the MISO bit
        WAIT edge(SCK), MISO.out=S -> lead  ; trailing edge: present the next bit
```

The MISO bit is retired on the leading edge, when the controller samples it, not
on the trailing edge. Otherwise the final trailing edge of a frame would already
consume bit 7 of the next byte, and the next frame would start at bit 6.

CPHA = 1:

```
idle:   MISO.oe=0, TRAP on
        CLR ISR
        WAIT !CS, MISO.oe=1
lead:   WAIT edge(SCK), MISO.out=S, SHO     ; leading edge: shift out
        WAIT edge(SCK), SHI MOSI -> lead    ; trailing edge: sample
```

5 rows each. Maximum SCK is about 7.5 MHz (section 9). If a frame is aborted,
any partial OSR word left over is sent at the start of the next frame, unless
one more row does `CLR OSR`.

### 12.5 I2C controller (hard case 3)

Pins: SDA and SCL on `uio`, open-drain. Config: MSB first, `out_bits=11`, fill=1,
no autopull; `in_bits=9`, autopush. `R0` = half of tLOW - 1, `R1` = tHIGH - 1.
At 400 kHz: `R0=39`, `R1=66`. At 100 kHz: `R0=149`, `R1=297`. The SCL period is
`2(R0+1) + (R1+1) + ~3` cycles of synchronizer delay plus the bus rise time, so
`R1` is sized for <= 400 kHz and <= 100 kHz even on an ideal bus.

The host sends one command word per bus action:

| Bits | Meaning |
|---|---|
| 10 | `START` (repeated START allowed) before the 9 payload bits |
| 9 | `STOP` only, no payload |
| 8:0 | 9 bits clocked onto the bus: write = `{data, 1}`, read = `{0xFF, ack}` with `ack` 0 = ACK, 1 = NACK |

Every payload clock samples SDA, so each pushed RX word is `{bus data, ack bit}`.
For a write, bit 0 is the target's ACK. For a read, bits 8:1 are the data.

```
        SDA.out=0, SCL.out=0, T=R0          ; open-drain: out=0, oe=1 pulls low
cmd:    WAIT !TXE, PULL
        SHO -> start if S                   ; bit 10: START first
d2:     SHO -> stop if S                    ; bit 9: STOP only
bit:    WAIT TICK, SDA.oe=~S, SHO           ; mid-low: put bit on SDA (1 = release)
        WAIT TICK, SCL.oe=0                 ; end of low: release SCL
        WAIT SCL, T=R1                      ; clock stretching: wait for real high
        WAIT TICK, SCL.oe=1, T=R0, SHI SDA -> bit if !OSRE  ; end of high: sample, SCL low
        -> cmd
start:  WAIT TICK, SDA.oe=0
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT TICK, SDA.oe=1                 ; SDA falls while SCL high: START
        WAIT TICK, SCL.oe=1, T=R0 -> d2
stop:   WAIT TICK, SDA.oe=1
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT TICK, SDA.oe=0 -> cmd          ; SDA rises while SCL high: STOP
```

18 rows. The ACK is read in the 9th clock of every byte. `WAIT SCL` after every
SCL release handles clock stretching, and tHIGH is timed from the actual rise.
Arbitration loss detection (multi-controller) is not implemented; it would take
one more branch on SDA in the sample row.

### 12.6 I2C target (hard case 4)

Pins: SDA and SCL on `uio`, open-drain. Filters: SCL `N=2`, SDA `N=4`. The extra
SDA delay is longer than the hold-time slop around SCL fall and shorter than the
100 ns data setup time, so data changes never look like START/STOP.
`C0 = edge(SDA) AND SCL`, and the trap is `C0` -> `evt`. `R0` = own address << 1;
`R1` = data setup delay (>= 250 ns). Config: MSB first, `in_bits=8`, no autopush;
`out_bits=8`, fill=1, no autopull.

```
        SDA.out=0, SCL.out=0, TRAP on
idle:   WAIT FALSE                          ; park; only a bus event leaves
evt:    SDA.oe=0, SCL.oe=0, TRAP on -> idle if SDA  ; SDA high now: it was a STOP
        CLR ISR                             ; START: receive address byte
abit:   WAIT rise(SCL), SHI SDA -> abit if !ISRL
        MATCH R0, #0xFE                     ; Z = address match (R/W bit masked)
        WAIT fall(SCL) -> idle if !Z        ; not addressed: wait for next START
        SDA.oe=1, PUSH -> rd if I           ; ACK; report address+R/W; R/W=1: read
wr:     WAIT fall(SCL), SDA.oe=0            ; end of ACK clock: release SDA
wbit:   WAIT rise(SCL), SHI SDA -> wbit if !ISRL
        WAIT fall(SCL), SDA.oe=1, PUSH -> wr    ; ACK the byte, hand it to the host
rd:     WAIT fall(SCL), SCL.oe=1, SDA.oe=0  ; end of ACK clock: stretch SCL
rdat:   WAIT !TXE, PULL                     ; stretch until the host supplies data
        SDA.oe=~S, SHO, T=R1                ; first bit
        WAIT TICK, SCL.oe=0                 ; after data setup time, release SCL
rbit:   WAIT fall(SCL), SDA.oe=~S, SHO -> rbit if !OSRE ; after bit 8, S=fill releases SDA
        WAIT rise(SCL) -> idle if SDA       ; controller NACK: done, wait for STOP
        WAIT fall(SCL), SCL.oe=1 -> rdat    ; controller ACK: next byte
```

18 rows. The trap alone catches START, repeated START and STOP at any point,
including mid-byte and during stretching. No row checks for them. When the host
has not supplied read data in time, the target stretches SCL, so host latency
becomes a protocol feature rather than a failure.

### 12.7 Result

| Program | Rows | Primitives exercised |
|---|---|---|
| UART TX | 5 | timer, `S`, OSR count |
| UART RX | 6 | `fall`, `T=half`, level branch, per-byte stop bit, flag |
| SPI controller CPHA0 / CPHA1 | 6 / 5 | toggle, two pin slots, autopull/autopush |
| SPI target CPHA0 / CPHA1 | 5 / 5 | `edge`, trap, tri-state |
| I2C controller | 18 | open-drain via `oe`, stretching wait, `S` command decode, fill |
| I2C target | 18 | LUT condition, trap, filters, `MATCH` with immediate, `I`, target stretching |

All four hard cases fit the format with no protocol-specific hardware. The
largest program uses 18 of the 256 rows of one engine.

### 12.8 Extended programs

The same primitives carry the protocols beyond the acceptance set. Each one
splits the work in the same way: firmware owns bit timing and line-level
framing, and the host owns everything that is not time-critical.

| Program | Rows | Firmware | Host |
|---|---|---|---|
| 1-Wire controller (`onewire_ctrl.s`) | 20 | reset and presence detect, write and read slots | ROM commands, CRC8 |
| WS2812B LED chain (`ws2812_tx.s`) | 7 | bit waveform in thirds of a bit, gapless bytes | pixel data, latch gap between LED frames |
| PS/2 receiver (`ps2_rx.s`) | 4 | clock filtering, 11-bit frames, dropping partial frames on a timeout | parity check, scan codes |
| MDIO controller (`mdio_ctrl.s`) | 34 | Clause 22 preamble, header, turnaround, 2.5 MHz MDC, missing-PHY flag | register map, polling |
| LIN commander (`lin_ctrl.s`) | 40 | break, sync, bit-error check, response timeout | PID parity, checksum, schedule |
| LIN responder (`lin_resp.s`) | 67 | break detection, bit time measured on the sync byte, identifier lookup, prepared responses | response contents and checksum |
| DMX512-A transmitter (`dmx512_tx.s`) | 14 | break, mark after break, slots | slot data (`uart_rx.s` receives) |
| Modbus RTU link (`modbus_rtu.s`) | 79 | 8E1 with parity check, CRC16, 3.5-character silence, RS-485 driver enable | function codes, 1.5-character rule, retries |
| SD card host, SPI mode (`sd_spi.s`) | 139 | commands with CRC7, responses, 512-byte blocks with CRC16, tokens, busy, timeouts | card setup, addresses, file system |
| SD card host, native bus (`sd_cmd.s` + `sd_dat.s`, both engines) | 62 + 72 | commands with CRC7, 48 and 136-bit responses, blocks on one or four lines, CRC status, busy, timeouts, clock pause for a slow host | card setup, block CRC16 (added to writes; checked on four-line reads), file system |
| Serial flash controller, single and quad (`qspi_flash.s`) | 59 | transactions built from write, read, dummy and poll segments; 1-1-1, 1-1-4, 1-4-4 and 4-4-4; busy polling with a limit | command set, write enable, page limits |
| SMBus controller (`smbus_ctrl.s`) | 122 | whole transactions with PEC and block length, SCL-low timeout, bus recovery, arbitration, bus-free wait | command tables, retries |
| SMBus target (`smbus_tgt.s`) | 112 | address match, PEC check with NACK, length check, clock stretching, timeout | what each command means, answers within the timeout |
| I3C controller, SDR (`i3c_ctrl.s`) | 127 | open-drain and push-pull phases, ENTDAA rounds, parity and T bits, in-band interrupts with payload, hot-join, retry after losing the header, bus recovery | CCCs, address table, when to assign |
| I2S controller and target (`i2s_ctrl.s`, `i2s_tgt.s`) | 21, 25 | full duplex, 16 or 32-bit slots, channel order kept when words are missing or dropped | sample buffers |
| RFFE controller (`rffe_ctrl.s`), also SPMI frames | 40 | sequence start, command and data frames, odd parity both ways, bus park | command codes, addresses, retries |
| DALI controller (`dali_ctrl.s`) | 80 | 16 and 24-bit forward frames, send-twice, settling time, collision check, replies, events from other devices | command set, addressing, retries |
| SENT receiver (`sent_rx.s`) | 66 | tick length measured on every frame, nibbles, CRC4, pause pulses, missing signal | sensor scaling, slow channel, message counters |
| SWD host (`swd_host.s`) | 48 | request, turnaround, ACK (aborts on WAIT/FAULT), data and parity bits | parity, DP/AP transactions, retries on WAIT |
| JTAG controller (`jtag_ctrl.s`) | 44 | TCK, TMS walks, scans with TDO capture, flow control by stopping TCK low | TAP state walk, IR/DR contents, chains |
| CAN node with fault confinement (`can_safe.s`) | 255 | the five error checks, error and overload frames, TEC/REC, error passive, bus-off recovery, automatic retransmission, extended frames (receive) | frame contents; sending extended frames is not supported |
| CAN 2.0A node (`can_node.s`) | 130 | stuffing, CRC15, arbitration, ACK, bit and stuff errors | frame contents, retransmission, error counting, restart after an error |
| Low-speed USB device (`usb_dev.s`) | 197 | address, CRC5, CRC16, ACK/NAK/STALL within the turnaround time, retransmission, bus reset, two endpoints | requests, descriptors, data toggles, preparing packets |
| Low-speed USB link (`usb_ls.s`) | 94 | SYNC, NRZI, stuffing, EOP, CRC16 | PIDs, CRC5, transactions |

Limits that follow from this split, on purpose:

- **CAN** `can_node.s` has no error frames or fault confinement: a node that sees an
  error stops and reports it, and the host restarts it. It also resynchronizes on
  its own edges, which stretches the bits it sends by up to the loop delay after
  every dominant edge. ISO 11898-1 does not allow that, and other nodes tolerate it
  only within their SJW. `can_safe.s` has neither limit. Use it on a real bus.
- **USB** handshakes must come within the bus turnaround time (6.5 bit times), too
  short for a round trip through the host interface. `usb_dev.s` therefore decides
  them in the engine, from packets the host has prepared; `usb_ls.s` only sends,
  receives and sniffs. The device uses `SIG0`-`SIG2` and has no suspend or remote
  wakeup. Pad levels and edge rates need external parts and are not verified.
- **SMBus** measures one clock-low period (26 ms), not the cumulative stretch limits
  (tLOW:SEXT, tLOW:MEXT). The controller stays inside them if the host pushes whole
  transactions; the target if the host answers quickly. The target has one address:
  no ARP, no general call, no alert response. SMBALERT# is a plain input of the host.
- **I3C** is SDR only and the only controller on a pure I3C bus: no HDR modes, no role
  handoff, no I2C devices with clock stretching. SCL is about 4.5 MHz with the default
  timing. All address headers use open-drain timing, which the standard allows but which
  costs speed after a repeated START. Interrupt payloads depend on the address the host
  assigns (odd: payload).
- **SD native** needs both engines, because read data may overlap the response. It runs
  default speed at 3.3 V only (up to 7.5 MHz): no high speed, UHS or 1.8 V switch. Wide
  shifts do not feed the CRC, so on four lines the host computes the four CRC16s.
- **Serial flash** stops and stays stopped when a poll reaches its limit, so queued
  writes cannot hit a busy chip. WP# and HOLD# need pull-ups. No DDR, no octal.
- **I2S** sample rates of the controller are whole numbers of 60 MHz cycles: 48.08 kHz
  for 48 kHz, and no MCLK output. Use the target with a codec that makes the clocks for
  an exact rate. BCLK up to 3.1 MHz. No TDM.
- **RFFE** reads and writes at 5 MHz at most (the standard allows 26 and 52 MHz), from a
  single controller, without interrupt sequences. **SPMI** shares only the frames:
  there is no bus arbitration, no ACK bit (version 2) and no device request.
- **DALI** is the controller side: no backward frames from the chip, no collision
  recovery beyond the report, no bus power supply.
- **SENT** receives one sensor. Whether it sends pause pulses must be set (`PAUSE`), and
  the slow channel is left to the host. No SPC triggering.
- **JTAG** has no adaptive clocking (RTCK).
- **PS/2** is receive only: no host-to-device commands (keyboard LEDs, mouse enable).

## 13. Encoding headroom and stretch protocols

The following encodings are kept free on purpose, so later work does not force a
new word format:

- Row bits `[63:58]` (must be zero today).
- Predicates `0x37`–`0x3F` (9 ids).
- `ACC` sub-ops 6–7 and the `ACC` `b` operand.
- `CTL` sub-op 7: candidates are 1-deep call/return, halt and FIFO routing between
  engines.
- Physical input select codes 24–31.

All four stretch primitives are encoded in v0.2, so they do not consume this
headroom.

| Protocol | Assessment |
|---|---|
| JTAG, SWD, PS/2, 1-Wire | Implemented (section 12.8), PS/2 for receive only. TMS walks and the last-bit TMS come from host words; SWD turnaround is an `oe` change. |
| CAN, 125–500 kbit/s | 120–480 cycles per bit. Resync on recessive-to-dominant edges, equal-mode run-length (5) for stuffing, CRC15, and arbitration as one branch comparing the sampled bit with `S`. SJW-limited soft sync is approximated by hard sync. |
| Low-speed USB, 1.5 Mbit/s | 40 cycles per bit. TX: differential output by crossbar inversion, SE0 via two virtual pins in one row, NRZI as branches on `S`, ones-mode run-length (6), CRC5/CRC16. RX: resync on every transition, destuffing with `RUN` and `CTL STUFF`, CRC residue check with `CRCM`. Pad voltage compatibility with USB levels still has to be checked. |
| 10BASE-T | TX only (Manchester at 3 cycles per half bit, 6 per bit), and only for data that is already on the chip: the host interface at 5 MHz SCK cannot feed 10 Mbit/s, and the FIFOs hold 8 bytes. RX is out of scope: with a 2–3 cycle synchronizer there is no margin to tell 0.5-bit from 1-bit edge spacing, plus preamble lock and CRC32, at 60 MHz. |

## 14. Area

| Block | Area | Share of 1.22 mm² |
|---|---|---|
| IMEM: 2 x `RM_IHPSG13_1P_256x64_c2_bm_bist` (784.48 x 118.78 µm each) | 0.186 mm² | 15.3 % |
| Engine logic, ~2 x 480 flip-flops at ~52 µm² plus combinational (est. 2–3x) | ~0.15–0.2 mm² | ~12–16 % |
| FIFOs (256 flip-flops), crossbars, host interface | ~0.05 mm² | ~4 % |
| Total (estimate) | ~0.4–0.45 mm² | ~33–37 % |

The engine logic is an estimate until synthesis. Area is not judged. `N_ENG = 4`
is not realistic in these tiles: an estimated 1.9 times the logic plus 0.186 mm² for two more
macros leaves about 80 % standard-cell utilization. The two macros
fit side by side along the bottom edge (2 x 784.48 µm in a 1724 µm wide tile) or
stacked.

## 15. Related work

| Design | Shared idea | Difference |
|---|---|---|
| RP2040 PIO | Pin side-set in every instruction ≈ the two pin slots in every row; FIFOs with autopull/autopush | PIO uses a per-instruction delay field and a 16-bit word; here an auto-reloading timer with resync handles timing, and each row also carries a wait, a 2-way branch and a trap |
| NXP FlexIO | Autonomous timers and shifters | FlexIO has no program counter, and its timers and shifters are configured into fixed protocol shapes; here the row machine sequences everything and only timing and shifting run autonomously |
| TI PRU | Deterministic single-cycle execution, direct pin access | PRU is a general RISC core; here a row is a whole Mealy transition (wait + actions + branch) with no register-to-pin move |
| PSoC UDB | Small datapath plus programmable condition logic ≈ datapath plus LUT slots | UDB combinational logic is fixed at configuration; here conditions are selected per row from a predicate space |

The distinguishing idea is the row: one instruction is one transition-table row.
It waits on a predicate (including 2-pin LUT conditions), applies up to two pin
actions plus a timer action and a datapath action in the cycle the condition
holds, and chooses between two successors. Together with a trap that can
preempt any row, this lets cross-pin conditions such as I2C START/STOP be handled
without polling.

## 16. Implementation risk: SRAM in the Tiny Tapeout flow

- **Precheck:** the official `tt-support-tools` precheck already allows
  `SRAM.drawing` and `DigiBnd.drawing` for `ihp-sg13cmos5l`.
- **PDN:** the tile grid is a single Metal4 stripe layer, and the macro's supply
  pins (`VDD!`, `VDDARRAY!`, `VSS!`) are Metal4 columns. In stock LibreLane, the
  per-macro grid then has nothing to connect, and the PDN step fails (PDN-0233).
  The published example (`kdp1965/ihp-um-janestreet-prism`, Apache-2.0) works
  around this as follows:
  - a `pdn_cfg.tcl` without the macro grid
  - stripes aligned to the macro columns (`PDN_VPITCH` 44.96, `PDN_VOFFSET` 6.15)
  - a flow plugin that extends the stripes across the macros
  - local hardening published through `custom_gds`
- **IR-drop check:** the macro LEF has a Metal4 obstruction band between `VDD!`
  and `VDDARRAY!`, which every VPWR stripe crosses. The macro GDS has no Metal4
  under any of the LEF's 201 Metal4 obstructions, but OpenROAD 26.4 (LibreLane
  3.1.0) reports the crossings as shorts and stops the flow.
  `librelane_plugin_sram_irdrop.py` runs the check on a scratch copy of the
  layout without the obstructions that have no GDS metal. The PDK files and the
  delivered layout do not change, and a disconnected rail still fails.
- **Simulation:** RTL tests use the PDK behavioral models (Apache-2.0) with
  `-DSIM -DFUNCTIONAL`. The gate-level test also needs them.

**Fallback.** The RTL hides the IMEM behind a wrapper with a registered,
one-cycle read port. A flip-flop implementation of that wrapper keeps the ISA and
the fetch timing identical, with fewer rows:

| Fallback | Area |
|---|---|
| 32 rows per engine | 2 x 32 x 64 bits ≈ 0.21 mm² |
| 64 rows per engine | ≈ 0.43 mm² |

Every acceptance program fits in 32 rows.

## 17. Open decisions

1. SRAM integration route: reproduce the PDN workaround in the CI flow, or harden
   locally and publish through `custom_gds`. A smoke design with only the two
   macros decides this before core RTL depends on it.
2. Register count. With the immediate, the acceptance programs use only `R0`–`R1`
   (plus `R5` for captures), so `R2`–`R4` could be dropped to save area.
3. `N_ENG = 4` after the first area and timing results.

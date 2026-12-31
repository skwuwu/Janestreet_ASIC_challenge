# Transition-Row Engine: a protocol emulator ASIC

`tt_um_skwuwu_protocol_emu`: IHP 130 nm (CMOS5L), Tiny Tapeout, 8x4 tiles, 60 MHz.

## Summary

The chip has two small programmable engines that bit-bang serial protocols on
20 general pins, plus an SPI host interface through which an external
controller loads programs and exchanges data.

- **Primitives only in hardware.** Timers, shift registers, a configurable
  CRC, a run-length counter, condition LUTs and FIFOs are all generic. None of
  them knows a protocol.
- **Protocols in firmware.** Every protocol is a firmware program of 4 to 130
  rows.
- **The host keeps what is not time-critical.** Each protocol is split so that
  the engine handles bit timing and line-level framing, and the host handles
  the rest.

| | |
|---|---|
| Engines | 2, each with a 256 x 64-bit SRAM instruction memory |
| Execution | One 64-bit row per cycle: a wait condition, two pin actions, a timer action, a datapath op and a conditional branch |
| Pins | 5 inputs, 7 outputs, 8 bidirectional (open-drain capable); any engine pin maps to any pad through crossbars |
| Host | SPI mode 0 up to 5 MHz on 4 dedicated pins; per-engine 4-deep TX/RX FIFOs, status, IRQ output |
| Signoff | 60 MHz in all three corners (setup +0.42 ns slow, hold +0.21 ns fast), DRC 0, LVS clean, 0 antenna violations, precheck passes |

The ISA, register map and signoff details are in
[`docs/arch/isa.md`](arch/isa.md).

## Protocols

All programs run unchanged on the same silicon. Row counts are out of 256.

| Protocol | Program | Rows | Firmware | Host |
|---|---|---|---|---|
| UART TX / RX | `uart_tx.s`, `uart_rx.s` | 5 / 6 | bit timing, start/stop bits, mid-bit sampling, framing-error flag | bytes |
| SPI controller, modes 0–3 | `spi_ctrl_cpha0.s`, `spi_ctrl_cpha1.s` | 6 / 5 | SCK, chip select, shift in and out | bytes |
| SPI target, modes 0–3 | `spi_tgt_cpha0.s`, `spi_tgt_cpha1.s` | 5 / 5 | edge-triggered shift, tri-stated MISO | bytes |
| I2C controller | `i2c_ctrl.s` | 18 | START/STOP, open drain, clock stretching, ACK | addresses, bytes |
| I2C target | `i2c_tgt.s` | 18 | START/STOP detection, address match, ACK, clock stretching | read data, handling of received bytes |
| 1-Wire controller | `onewire_ctrl.s` | 20 | reset and presence detect, read and write slots | ROM commands, CRC8 |
| WS2812B LED chain | `ws2812_tx.s` | 7 | bit waveform, gapless bytes | pixel data, latch gap between frames |
| PS/2 receiver | `ps2_rx.s` | 4 | clock filtering, 11-bit frames, dropping partial frames | parity check, scan codes |
| Arm SWD host | `swd_host.s` | 48 | request, turnaround, ACK (aborts on WAIT/FAULT), data | parity, DP/AP transactions, retries |
| JTAG controller | `jtag_ctrl.s` | 44 | TCK, TMS walks, scans with TDO capture, flow control | TAP state walk, IR/DR contents, chains |
| CAN 2.0A node | `can_node.s` | 130 | stuffing, CRC15, arbitration, ACK, bit and stuff errors | frame contents, retransmission, restart after an error |
| Low-speed USB link | `usb_ls.s` | 94 | SYNC, NRZI, stuffing, EOP, CRC16 | PIDs, CRC5, transactions |

The first six rows are the competition's acceptance cases, and none of them
needed protocol-specific hardware. The others were added after the RTL was
frozen. They needed no RTL change; the only tool change was one assembler
option (output inversion for the CAN TX pin, which the hardware already had).

## Verification

Five layers, each with a different job. Every layer runs in CI on every push.

1. **Golden model** (`sw/asm/model.py`). A cycle-accurate Python model of the
   ISA and the host interface. The pytest suite (165 tests, `sw/tests`) runs
   every program against a behavioral model of the far end:
   - a UART peer, SPI peers and I2C peers;
   - a 1-Wire device, a PS/2 keyboard and an SW-DP;
   - a WS2812B decoder with the datasheet timing windows;
   - a daisy-chained TAP;
   - a CAN node on a wired-AND bus with loop delay;
   - a low-speed USB node that recovers its clock.

   The peers check timing, framing, CRCs and bus contention, not just the
   data.
2. **RTL lockstep** (`test/`, cocotb + Icarus). The RTL and the golden model
   run side by side. Every pad output and every FIFO value must match on every
   cycle, for every protocol program and for a directed IRQ test.

   A host stress test drives SPI with a random length for every SCK half
   period and CSN gap. It aborts 15 % of the transactions mid-byte or
   mid-word, and checks that an aborted register write or push leaves the
   target untouched. The test also times host transactions against a firmware
   loop in which every row writes a register, a flag or a FIFO. As a result,
   host writes, flag clears, pushes and pops land on the same cycle as the
   engine's own update of that register, flag or FIFO. The lockstep then shows
   that the RTL resolves each collision as the model does (the host wins a
   register, a clear wins a flag).
3. **Random lockstep fuzzing** (`test/fuzz.py`). Each run has:
   - random programs that keep the encoding rules;
   - random configuration (pins, LUTs, trap, resync, CRC, shift, IRQ);
   - pad noise and random host traffic, including restarts at random entry
     rows and writes to live registers.

   At the end, the engine state is read back through the host and compared.
   The fuzzer has found a real RTL/model mismatch (the host read mux) and
   catches injected faults that the directed tests miss.

   Coverage counts what the engines actually did, not which rows exist:

   - every datapath op that executed;
   - every predicate that decided a wait, a branch or a trap with the value
     0 and with the value 1 (53 predicates; `TRUE` is constant).

   The generator keeps random programs moving: waits mostly on pins that see
   noise, branches mostly forward, and the host restarts an engine that
   stops making progress.

   | Run | Ops | Predicates decided both ways |
   |---|---|---|
   | CI, full suite (directed tests + 12 fuzz seeds) | 16/16 | 50/53 |
   | 48 fuzz seeds alone | 16/16 | 52/53 |
   | Both together | 16/16 | 53/53 |

   Every timer action ran, and traps were taken.
4. **Formal proofs** (`formal/`, SymbiYosys k-induction). The engine FIFOs,
   the safety invariants of the execute core and the SPI host interface are
   proven for every input sequence:
   - no overflow or underflow, and word order and integrity;
   - reset and restart state, a stopped engine frozen, and the PC, pins,
     registers, FIFO traffic, `SIG` and timer changing only in the ways the
     current row, trap or host write allows;
   - an independent reference deserializer;
   - strobes bound to their command and byte position;
   - read/write boundaries, and configuration changed only by writes.

   Fifteen injected bugs each break a proof. See
   [`formal/README.md`](../formal/README.md).
5. **Gate level.** The test suite also runs on the post-layout netlist in the
   GDS workflow, with unit delays.

   A second gate-level bench uses the signoff delays: cell, wire and SRAM
   clock-to-output delays from the SDF files of the GDS run, at the 16.66 ns
   signoff period. The routed netlist runs next to the RTL on the same inputs,
   and its pads must equal the RTL pads on every cycle, while the RTL stays in
   lockstep with the golden model.

   The slow (1.08 V, 125 °C) and fast (1.32 V, -40 °C) corners pass the
   following tests:
   - host registers, UART TX and RX, SPI target modes 0–3, I2C target and IRQ;
   - one fuzz seed;
   - the host stress test with 150 transactions. It hits every collision kind,
     and the netlist resolves each one as the RTL does.

   That is about 300K cycles per corner. The rest of the suite is left out
   because an SDF simulation runs at about 16 cycles per second (see
   [`test/README.md`](../test/README.md)).

## Design decisions and their limits

### Two engines

The word format supports four engines (two engine-select bits in the crossbar,
four shared `SIG` bits). Two engines were built for these reasons:

- **Routable area.** Standard cells fill 34.6 % of the area outside the SRAM
  macros. Four engines need about 1.9 times the logic (estimated from the
  synthesized cell count per module) and two more macros, which leaves about
  80 % utilization in the remaining area. An earlier attempt at only 40 %
  placement density already ended with 54 routing DRC errors.
- **Timing.** Slow-corner setup slack is +0.42 ns. The worst path runs from an
  engine's SRAM output through the predicate select into the register write
  enables, and the shared structures grow with every engine: the `SIG`
  register, the output crossbar and the host read mux. Two more SRAM macros
  also sit farther from the shared logic.
- **Pins.** There are 20 protocol pins, and only the 8 bidirectional ones can
  carry open-drain buses or tri-stated outputs. Four engines would compete for
  them.
- **Need.** Every protocol fits in one engine (the largest uses 130 of 256
  rows). Two engines already allow two protocols at once, or a controller and
  a target in on-chip loopback for self-test (`test_two_engines_uart_loopback`).

The ISA already encodes four engines, so a build with more tiles or a smaller
engine could add them without changing the instruction format.

### Setup slack traded for hold margin and antenna repair

The first signoff configuration closed with +0.79 ns of slow-corner setup
slack, but only +0.07 ns of hold slack in the fast corner and two antenna
violations: two Metal2 nets into hold-buffer inputs (reported ratios 1.07 and
1.75). Three fixes were tried:

- **Global-route antenna repair with more iterations and margin.** It
  produced an identical netlist. The violations appear only after detailed
  routing, and detailed-route repair stalls at two.
- **Heuristic diode insertion before routing.** It removes the violations but
  inserts about 24K diodes (cells 22.7K to 46.7K), fails slow-corner setup by
  0.61 ns and adds 2542 fanout violations. Rejected.
- **Larger hold repair margins** (placement 0.1 to 0.2 ns, post-global-route
  0.05 to 0.15 ns). Adopted. Hold slack rises to +0.21 ns, the antenna
  violations go to 0 and the slew violations from 2 to 0. Slow-corner setup
  slack drops to +0.42 ns.

A hold violation fails at any clock frequency, and an antenna violation can
damage a gate during fabrication, while setup slack only sets the margin at
60 MHz in the slow corner. That is why the signoff configuration spends
0.37 ns of setup slack on them.

A second run added 8-word FIFOs (from 4) on top of these settings, which
would double how long the host may fall behind. Slow-corner setup dropped to
+0.14 ns, too thin to keep, so the FIFOs stay at 4 words.

### CAN: no error frames

The CAN node transmits with arbitration, receives and acknowledges frames, and
detects bit and stuff errors. It does not send error or overload frames or
keep the error counters (TEC/REC, error-passive, bus-off).

- **On an error,** the node releases the bus, reports a status word and parks.
  The host restarts it, which clears both FIFOs, and resubmits the frame.
- **Error state is host policy.** Fault confinement is counting and state
  logic with no tight deadline, so the host can keep it from the status words.
- **The real gap** is the 6-bit error flag that would tell other nodes to
  discard the frame. A node used for emulation and testing can live without
  it; a production node needs it.
- **Arbitration loss.** A node that loses arbitration does not receive the
  winning frame. Receiving it would need a second engine.

### USB: a packet engine, not a function

The USB program handles the whole low-speed link layer at 1.5 Mbit/s: SYNC,
NRZI, bit stuffing and destuffing, EOP and CRC16, on both TX and RX. It is a
packet transmitter, receiver and sniffer.

- **No handshakes.** A USB function must answer within about 7.5 bit times
  (5 µs). One SPI word transfer to the host already takes about that long,
  before the host's own latency. The firmware could send a pre-loaded
  handshake, but choosing ACK, NAK or STALL is the function's own logic.
- **Line levels.** USB line levels still have to be checked against the pad
  specification. The series resistors and the pull-up are external.

### JTAG: no adaptive clocking

The JTAG controller clocks TCK at up to 7.5 MHz (`R0 = 3`). TCK stops low
whenever the host falls behind, so slow hosts lose no data. It does not
support RTCK (adaptive clocking for targets with slow or gated clocks).

### Edge resync on half-duplex pins

Hardware edge resync re-centers the bit timer on input edges. On a
bidirectional pin, the engine's own transmit edges are inputs too, so resync
reacts to them. This is documented as an architectural property rather than
filtered in hardware. Programs either accept it (CAN, which resynchronizes on
edges anyway) or turn resync off and re-center in firmware (USB, whose
transmit edges stay exactly on the bit grid).

## Repository

| Path | Contents |
|---|---|
| `src/` | RTL: top level, engine, host interface, IMEM wrapper, flow configuration |
| `programs/` | Protocol firmware |
| `sw/asm/` | Assembler and golden model |
| `sw/tests/` | Behavioral peers and pytest suite |
| `test/` | cocotb RTL/gate-level tests and the fuzzer |
| `formal/` | SymbiYosys proofs |
| `docs/arch/isa.md` | ISA, host interface, timing and signoff |
| `docs/arch/roadmap.md` | Proposed next step: pipelined engine, wider host register map |

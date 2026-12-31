# Roadmap: a pipelined engine and a wider host register map

Status: proposal, not implemented. The submitted design is the v0.5 engine
with the signoff in `isa.md` section 10. This document describes the next step
and how it would be verified. It is written so that the step can be taken
without giving up what the current design guarantees.

## 1. The problem

**Timing.** Slow-corner setup slack is +0.42 ns at 60 MHz. The worst paths all
start at the SRAM output:

```
A_DOUT (5.5 ns) -> predicate select (64:1) -> executed -> next PC   -> SRAM address
                                                       -> write enables of ~500 flip-flops
                                         op fields -> datapath     -> flip-flops
```

The row that executes in a cycle arrives from the macro 5.5 ns into that cycle,
and everything the row does has to settle in the remaining 11 ns. Any new
datapath feature lengthens one of these paths. An experiment that only grew
the FIFOs from 4 to 8 words took setup slack from +0.42 ns to +0.14 ns
(branch `exp/fifo8-hold`).

**Host path.** The FIFOs are 4 words deep, and the 16-bit engine status
register already packs the PC, both FIFO levels and the running bit. Deeper
FIFOs do not fit its fields.

## 2. What must not change

**One row per cycle.** The requirement behind it is that a program's timing can
be counted statically, so the property itself is not sacred. But it is what
the current verification relies on:

- **Timer-anchored edges.** Most edges sit in a `WAIT TICK` row, so their timing
  comes from the timer. The rows between two ticks must fit in one timer
  period, and every extra cycle per loop lowers the maximum protocol rate
  (JTAG TCK, SPI controller SCK).
- **Edge reaction latency.** Target protocols (SPI target, I2C target) respond
  a fixed number of cycles after an input edge, and that number sets their
  maximum clock.
- **The verification assets.** The golden model, the 165 peer tests, RTL
  lockstep, the fuzzer and all 11 programs are written against the current
  cycle semantics.

A pipeline that costs a cycle on taken branches would keep timing deterministic
but change it. Most loops end in a taken branch, so most programs would get
slower. Their timing budgets would have to be redone, the golden model would
change, and the old RTL could no longer serve as a reference.

## 3. Pipelining: split decide and commit

> Implemented on branch `exp/pipeline`, with one difference: the pin registers
> stay in the decide stage, so pins do not move and the input-to-output reaction
> stays at 3 cycles. See `isa.md` section 10 and `formal/equiv.sby`.

**Current.** In cycle t, the row R(t) arrives from the macro. The engine
evaluates the predicates on the state S(t), decides whether the row executes
and where to go next, and computes the new state S(t+1), all in that cycle:

```
executed(t) = W(S(t), R(t), I(t))
PC(t+1)     = B(S(t), R(t), I(t))
S(t+1)      = F(S(t), R(t), executed(t), I(t))
```

**Proposed.** The row, the executed bit and the inputs are registered, and F is
computed one cycle later, from flip-flops:

```
cycle t+1:
  commit  S(t+1) = F(S(t), row_q, exec_q, I_q)          from flip-flops only
  decide  R(t+1) from A_DOUT
          executed(t+1), PC(t+2) from P(S(t+1)), R(t+1), I(t+1)
          S(t+1) is registered at the end of the cycle
```

- **The decide stage uses the commit result directly.** It does not wait for
  S(t+1) to be registered, so the decision happens in the same cycle as today,
  with the same predicate values.
- **The fetch sequence is unchanged.** `imem_addr` is identical to today on
  every cycle, and a taken branch still costs nothing.
- **Outputs move by one cycle.** Every pin, FIFO and register effect appears
  one cycle later than today, uniformly for every row. Relative timing within
  a program does not change.
- **Little logic is added.** The commit result that feeds the decide stage is
  the same logic that writes the registers, so the datapath is not
  duplicated. What is added: `row_q` (64 bits), `exec_q`, registered inputs,
  and one more copy of the predicate base vector, because trap and resync
  still need the predicates of the registered state.

**Paths after the change** (estimates, to be checked by a prototype run):

| Path | Today | Proposed |
|---|---|---|
| `A_DOUT` -> datapath -> flip-flops | 5.5 ns + buffering + datapath (worst path) | gone; the datapath starts at flip-flops and has the whole cycle |
| `executed` -> write enables | after `A_DOUT` | from `exec_q`, a flip-flop |
| next-PC loop | `A_DOUT` -> select -> next PC | two branches that meet at the mux: `A_DOUT` selects (about 6.5 ns), and the forwarded predicates P(S(t+1)) supply the data (about 5–7 ns) |

The estimate is 12–13 ns for the longest path, about +3 ns of slow-corner
slack. The longest forwarded predicates are expected to be:

- `tick`: next timer value, then a zero compare;
- `z`: a decrement, then a zero detect;
- `s_bit`: a shift, then a bit select;
- LUTs evaluated on those values;
- `SIG`: it adds a path across engines, because one engine's commit result
  feeds the other engine's decision.

**Costs.**

- **Input-to-output reaction** goes from 3 to 4 cycles (50 to 67 ns). The SPI
  target maximum SCK drops from about 7.5 MHz to about 6 MHz. UART, I2C, SWD,
  JTAG, CAN and low-speed USB have many cycles per bit and are not affected.
- **The minimum phase of an engine** that alternates between two edge waits
  stays at 2 cycles.
- **Timing points to define.** Trap, resync and `SIG` must each say whether
  they act on the registered state or on the forwarded one. These are the
  places where an implementation bug is most likely, and the equivalence
  proof below targets them.

**Alternatives considered.**

| Option | Result | Why not |
|---|---|---|
| Prefetch `PC+1`, one-cycle bubble on taken branches | Largest slack, simplest logic | Changes program timing (section 2) |
| Duplicate `executed`, retime, raise resizer margins | No architectural change | Expected gain under 1 ns; the margin experiments in `isa.md` section 10 already show diminishing returns |
| Two rows per fetch, or a dual-port macro | Removes the bubble without forwarding | Area and macro availability; no gain over the proposal |

## 4. Host register map (backward compatible)

The address map already has room:

- **Free addresses:** `E+0x1C`–`0x1F` per engine, and `0x02`–`0x07` and
  `0x17`–`0x1F` in the global block.
- **The engine count is not the limit.** The commands (`0x10+e`, `0x20+e`,
  `0x30+e`) and the engine base `E = 0x20 + 0x20*e` already cover four engines.

Only the packed status fields are the limit.

| Address | Content | Purpose |
|---|---|---|
| `0x02` capability (read only) | `[3:0]` engines, `[7:4]` log2 FIFO depth, `[11:8]` log2 IMEM rows - 4, `[15:12]` interface revision | Host drivers read the parameters instead of hard-coding them |
| `E+0x01` status | Unchanged; the level fields saturate at 7 | Existing host code keeps working |
| `E+0x1C` FIFO levels | `[7:0]` TX level, `[15:8]` RX level | Depths up to 255 |
| `E+0x1D` IRQ watermarks | `[7:0]` RX level >= N, `[15:8]` TX free >= N; reset value 1 | N = 1 is today's "not empty / not full"; a larger N lets one IRQ cover a burst |

- **Parameterized depth.** The FIFO depth becomes a parameter, and the formal
  properties use the same parameter. The properties already track one word
  through the FIFO without depending on the depth.
- **A registered FIFO head.** It takes the read mux off the `PULL` path, so
  FIFO depth no longer reaches the execute path. (The FIFO8 experiment did not
  produce a path report that shows why its slack fell. The head register
  addresses the likely cause either way.)
- **Watermark IRQs.** They matter more than depth. Today the host reads status
  (3 bytes or more) before each pop. With a watermark, one IRQ is followed by
  one `0x20+e` transaction that pops N words.

## 5. What this does and does not solve

| Issue | Effect |
|---|---|
| Setup slack +0.42 ns | about +3 ns (estimate); room for later features |
| FIFO depth | 16 words, about 170 µs of host latency at low-speed USB |
| Register map | capability register and 8-bit level fields |
| Host polling | watermark IRQ |
| More engines | timing is no longer the first limit; the 8 open-drain pins still are |
| Not solved | USB handshakes (host latency), CAN error frames (firmware scope), the protocol speed ceiling (rows per bit), a slightly lower SPI target maximum |

## 6. Plan and acceptance

Firmware, the assembler and the instruction encoding do not change. The
pipeline changes exactly one thing, a fixed one-cycle output delay, and that
change is proven.

1. **Keep a reference.** Copy the v0.5 `tre_engine.v` into `formal/ref/`.
2. **Equivalence miter (SymbiYosys).**
   - Setup: the old and the new engine get the same `row` stream, pads and
     host inputs.
   - Assert that `imem_addr` is equal on every cycle.
   - Assert that every output (pins, FIFO traffic, flags, registers) of the
     new engine equals `$past` of the old one.
   - The new engine holds the old state one cycle late, so the induction
     invariant is direct: new registered state == `$past(old state)`.
   - A passing proof carries every existing verification result over to the
     new RTL.
3. **Golden model.** Add one output-delay parameter. Lockstep and the fuzzer
   run unchanged. Only the peer tests that probe the SPI target maximum rate
   move to the new limit.
4. **One change per GDS run:**
   - (a) the pipeline;
   - (b) the FIFO head register and 16-word FIFOs;
   - (c) the register map.

   Merge each one only if slow-corner setup is at least +2 ns, hold at least
   +0.2 ns, antenna 0, DRC, LVS and precheck clean, and the miter proof passes.
5. **Fallback.** If (a) misses its target, the submitted v0.5 design stays as
   it is.

## 7. A clean-slate redesign (assessed, not planned)

A second option drops the current firmware and the one-row-per-cycle semantics
and aims at a different class of chip: four engines at 110–125 MHz, full-speed
USB and CAN FD. It has five parts. Each is assessed against the current design.

| Part | Assessment |
|---|---|
| Two-stage pipeline with a branch delay slot and predication, 110–125 MHz | The registered row removes the SRAM clock-to-output from the execute path, but the execute stage itself is not about 7 ns. Without `A_DOUT` the worst paths still hold roughly 10 ns of logic (64:1 predicate select, LUTs, 16-bit datapath, write enables of about 500 flip-flops) in the slow corner. 110 MHz would need that logic split again, and that changes the ISA. Delay slots change the timing of every program. The clock and I/O path of the Tiny Tapeout harness also has to be checked against a 100 MHz-plus design clock before any of this matters. |
| 2P 256 x 32 shared SRAM, 32-bit rows, four engines | The macro exists in the PDK. A 32-bit row holds about half of today's fields (two pin actions, timer, datapath op, branch and wait share one row today), so programs get longer and each bit takes more rows. That works against the clock gain. Four engines roughly double the engine area, and the eight open-drain pins still limit how many bus protocols can run at once. |
| Line-coding offload (NRZI, bit stuffing, Manchester) | The run-length counter already detects stuff bits and stuff errors in hardware (`RUN` in `usb_ls.s` and `can_node.s`); firmware only inserts and drops the bit. A fixed NRZI and stuffing block would remove some rows, but it would be the first protocol-specific block in the design. It can stay generic only if the run length, the inserted bit and the NRZI enable stay configuration. |
| Quad SPI host at 25–30 MHz, auto-ACK response buffer | The host pins go through 2-flip-flop synchronizers, which limits SCK to a fraction of the 60 MHz clock. 25 MHz needs SCK as a second clock domain. That adds a clock-domain crossing, which is the hardest part to verify, and it takes four of the eight bidirectional pins. A preloaded response can already be done in firmware: a register or a FIFO word holds the handshake, and the engine sends it without the host. The missing piece is FIFO depth and watermark IRQs (section 4), not a new block. |
| Windowed pin mapping instead of full crossbars | The crossbars are small: one 16:1 select per output pad and one 24:1 select per virtual input, and the input select already sits between the synchronizer flip-flops (`isa.md`). They are not on the critical path. Windows would forbid pin assignments that the programs use today, for example I2C on any two open-drain pads. |

**Conclusion.**

- **Not for this submission.** The redesign replaces the ISA, the assembler,
  the golden model, all programs, the 165 peer tests, the lockstep and
  fuzz benches and the formal properties. That cannot be done and verified to
  the current level before the deadline.
- **Two parts are worth keeping for a later version.** The dual-port macro
  scales the engine count without more macros. A configurable stuffing and
  NRZI stage could keep the hardware generic.
- **The others conflict with the current design.** Delay slots and narrow
  rows conflict with static program timing. Windowed pins conflict with the
  crossbar flexibility the protocols rely on.

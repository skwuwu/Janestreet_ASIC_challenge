# Formal verification

SymbiYosys proofs of the engine FIFOs, safety invariants of the engine's
execute core, the FIFO extension, and the SPI host interface. Each property file is included at the end of
its module under `` `ifdef FORMAL ``, so the synthesized netlist is unchanged.

```bash
source env.sh
cd formal
sby -f engine.sby prove cover   # about 30 s
sby -f host.sby prove cover     # about 3 min
sby -f buf.sby prove cover      # a few seconds
sby -f equiv.sby prove          # about 10 s
```

CI runs the same commands (`.github/workflows/formal.yaml`).

## Engine FIFOs (`engine.sby`, `tre_engine_props.vh`)

The top is the whole `tre_engine`, with every input free: instruction rows,
configuration, host strobes and pads. The properties therefore hold for every
program, configuration and host behavior.

Proven by k-induction (depth 8):

- **Occupancy.** TX and RX occupancy stay at or below 4. Each cycle they change
  by exactly that cycle's pushes and pops.
- **No overflow or underflow.**
  - The engine pops TX and the host pops RX only when the FIFO holds data.
  - Nothing is written into a full FIFO.
  - A host push into a full TX FIFO is dropped and sets `hfull`.
  - A PULL on an empty TX FIFO sets `txu`.
  - A PUSH into a full RX FIFO sets `rxo`.
- **Order and integrity.** The solver picks any one word as it enters. It stays
  unchanged in the FIFO and leaves after exactly the words that entered before
  it.
- **Restart** empties both FIFOs, and `SEEK` empties the TX FIFO.

Covers reach a full FIFO and the pop of a tracked word at full depth, for both
directions.

## Two-stage engine (`equiv.sby`, `tre_equiv.v`)

`ref/tre_engine_ref.v` is the single-cycle engine of commit 52033f9. Both
engines get the same rows, pads, `SIG` level and host strobes, all free; the
strobes of the execute stage reach the new engine one cycle later, as in
`project.v`. The configuration is constant, the timeout is off and no
row is an `ADD` or `WIDE on`, features the reference does not have. Proven by k-induction (depth 4):

- The instruction address, PC, pins and run state are equal on every cycle, and
  so are all 64 predicates while a row is decided.
- Registers, timer, shifters, CRC, flags, FIFO content and the `SIG` and `SEEK`
  outputs equal those of the old engine one cycle earlier.

Eleven deliberate faults (missing forwarding, zero tests, restart, trap,
resync and level timing) each make the proof fail. The proof covers one engine;
the host interface and the FIFO extension around it are covered by their own
proofs and by the RTL lockstep.

## FIFO extension (`buf.sby`, `tre_buf_props.vh`)

The top is `tre_buf`, the memory arbiter and the ring pointers of both engines.
The engine FIFO levels, host strobes and `SEEK` are free, under these
assumptions: one host strobe at a time (proven for `tre_host`), strobes not in
consecutive cycles, FIFO levels that only this module raises (TX) or lowers (RX),
and constant switches. The memory is one word at a solver-chosen address; reads
of other words return anything. Proven by k-induction (depth 8):

- One memory access per cycle. A stream reads and writes only its own ring.
- Every word delivered to an engine or to the host is the content of the ring
  position it stands for. Positions advance by one per word, or start at the
  `SEEK` target. Nothing read before a `SEEK` or restart is delivered after it.
- No push into a full engine FIFO. A push into a full ring is dropped and flagged.
  A drained word never overwrites one the host has not taken.
- With a switch off, that direction is a plain connection.

Fourteen deliberate faults in `tre_buf` (kill terms, busy checks, full checks, word
select, pointers, head registers, port priority) and one in the engine's `SEEK`
flush all make a proof fail.

## Engine safety invariants (`engine.sby`, `tre_engine_props.vh`)

Same top and free inputs as the FIFO proof, so the configuration may even
change while the engine runs. These properties do not say that a row computes
the right value; the golden-model lockstep covers that. They say that the
engine never does something its state does not allow. Proven by k-induction
(depth 8):

- **Reset and restart.** After either, the PC is the entry row, the engine
  fetches, and pins, timer, trap, accumulator, flags and both FIFOs are clear.
  Reset also stops the engine and clears R0–R5.
- **A stopped engine is frozen.** PC, fetch state, pins, timer, shift
  registers, counters, CRC, run length, `Z` and trap stay unchanged. Flags
  change only by host clears. The engine makes no FIFO traffic, and the IMEM
  address is the PC.
- **Execution.**
  - Only an enabled engine past its fetch cycle executes a row or takes a
    trap, and never both in one cycle.
  - The first enabled cycle after a restart only fetches.
  - The PC moves only to the branch target or PC+1 of an executed row, or to
    the trap vector of a taken trap, which disarms the trap. Otherwise it holds.
- **Wide mode** changes only on a `WIDE` row, and a restart clears it. In it a row
  may change one pin group and one more bit.
- **Pins** otherwise change only on an executed row, at most two bits per cycle (the two
  pin slots).
- **Registers.** R0–R5 change only by a host write to that register, by an
  executed `MOV`/`XOR`/`AND`/`DEC`/`ADD`/`CLR` that names it, or by the timer capture
  into R5.
- **FIFO traffic** comes only from the engine's `PULL`/`PUSH` rows or from
  autopull and autopush.
- **`SIG`** is driven only on a `SIG` row, one bit at a time, never set and
  clear together.
- **Timer.** It starts only on an executed timer row, and a stopped timer
  holds its count.

- **Timeout and watchdog.** `TMO` rises only at the end of a period and falls
  only on `KICK`. A stop happens only with `TMO` already set and the watchdog on.
  After it the engine is not running and drives no pin, whatever the rows and
  the host do, until a restart or a clear of its flag. That a hung program is
  stopped in time is checked in simulation, because a period is 256 cycles or more.
  Eight deliberate faults in this logic are each caught by the proof or by
  `test_watchdog`.

Covers reach a taken trap and a `SIG` set.

## SPI host interface (`host.sby`, `tre_host_props.vh`)

CSN, SCK and MOSI are free, so the host may do anything:

- glitch SCK;
- abort mid-byte or mid-word;
- send unknown commands or overlong transactions.

A reference deserializer, written independently of the RTL, recovers each byte
and its position in the transaction.

Proven by k-induction (depth 6):

- **Deserializer.** Every byte equals the 8 MOSI bits sampled on the SCK rises
  since the byte boundary. No byte crosses a CSN deassertion. MISO is low while
  CSN is high.
- **State transitions.** The command, address and phase registers are a
  function of the byte position for each command. These invariants are what
  make the induction close.
- **Strobes.** Every strobe is a one-cycle pulse on a completed byte and
  targets one engine:
  - run/restart only in `0x04`;
  - register writes and flag clears only in `0x02`, on the second byte of a
    word;
  - push only in `0x1e`;
  - pop only in `0x2e`;
  - IMEM write only in `0x3e`, after the eighth byte of a row, and never to a
    running engine.
- **Read/write boundaries.**
  - Push and register-write data are the two bytes of the word.
  - An IMEM row is the last eight bytes.
  - Write addresses auto-increment from the address byte.
  - Every configuration register (entry, shift, trap, resync, CRC, polynomial,
    residue, IRQ mask, LUTs, virtual pins, output selectors) changes only on a
    `0x02` data byte. Reads and every other command leave it unchanged.

Covers reach push, pop, run/restart, register writes to engine 1, and
configuration changes (about 64 SPI cycles deep).

## Mutation checks

Each property set was checked against injected bugs. Every mutation makes the
proof fail (an induction counterexample or a base-case trace):

| Block | Mutation |
|---|---|
| FIFO | RX pop pointer not advanced |
| FIFO | TX full check off by one (accepts a fifth word) |
| FIFO | RX full check off by one |
| FIFO | TX write slot off by one |
| Engine | Pins written on rows that do not execute |
| Engine | A taken trap stays armed |
| Engine | Restart leaves the pin outputs set |
| Engine | `MATCH` writes its register |
| Engine | The timer counts while the engine is stopped |
| Engine | `SIG` sets and clears the same bit |
| Engine | The fetch cycle also executes the row |
| Engine | `PUSH` also pops the TX FIFO |
| Host | A read (`0x03`) writes the entry register |
| Host | Push on the high byte of a word |
| Host | IMEM write address off by one |

The first version of the configuration check used `$stable` over one wide
concatenation of the register arrays. The read mutation passed it, so it was
vacuous. It is now one assertion per register.

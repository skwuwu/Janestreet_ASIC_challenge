# Formal verification

SymbiYosys proofs of the two blocks that every protocol depends on: the engine
FIFOs and the SPI host interface. Each property file is included at the end of
its module under `` `ifdef FORMAL ``, so the synthesized netlist is unchanged.

```bash
source env.sh
cd formal
sby -f fifo.sby prove cover     # about 10 s
sby -f host.sby prove cover     # about 3 min
```

CI runs the same commands (`.github/workflows/formal.yaml`).

## Engine FIFOs (`fifo.sby`, `tre_engine_props.vh`)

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
- **Restart** empties both FIFOs.

Covers reach a full FIFO and the pop of a tracked word at full depth, for both
directions.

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
| Host | A read (`0x03`) writes the entry register |
| Host | Push on the high byte of a word |
| Host | IMEM write address off by one |

The first version of the configuration check used `$stable` over one wide
concatenation of the register arrays. The read mutation passed it, so it was
vacuous. It is now one assertion per register.

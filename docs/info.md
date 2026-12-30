## How it works

A programmable protocol emulator. Two Transition-Row Engines bit-bang serial
protocols on 20 general pins. Each engine executes one 64-bit instruction row per
clock from its own 256-row SRAM. A row holds:

- a wait condition;
- two pin actions;
- a timer action;
- a datapath operation;
- a conditional branch.

The hardware provides only protocol-agnostic primitives: bit timers, shift
registers, a configurable CRC, a run-length counter (bit stuffing), condition
LUTs, a trap, and 4-deep TX/RX FIFOs. An input crossbar (synchronizer, glitch
filter, inversion) and an output crossbar (any engine pin to any pad, inversion)
connect the engines to the pads.

Every protocol is firmware. The repository has programs for:

- UART;
- SPI controller and target (modes 0–3);
- I2C controller and target;
- 1-Wire;
- PS/2 receive and WS2812 LED chains;
- Arm SWD;
- JTAG;
- CAN 2.0A;
- low-speed USB (packet level).

A host (a microcontroller) loads programs and exchanges data over a dedicated
SPI target interface.

The design document is `docs/arch/isa.md`, and `docs/WRITEUP.md` summarizes the
protocols, the verification and the design trade-offs.

## How to test

The host interface is SPI mode 0, MSB first, up to 5 MHz.

| Pin | Signal |
|---|---|
| `ui[7]` | CSN |
| `ui[6]` | SCK |
| `ui[5]` | MOSI |
| `uo[7]` | MISO |

Each transaction starts with a command byte.

| Command | Payload | Action |
|---|---|---|
| `0x02` | address, 2 bytes per register | write registers |
| `0x03` | address, then read 2 bytes per register | read registers (register 0x00 reads `0x5452`) |
| `0x04` | run mask, restart mask | start, stop or restart engines |
| `0x10+e` / `0x20+e` | 2 bytes per word | push to / pop from engine `e` |
| `0x30+e` | row address, 8 bytes per row | write engine `e` instruction memory (engine stopped) |

To run a protocol:

1. Reset with `rst_n` low. Engines stay stopped and the instruction memories
   are not cleared.
2. Assemble a program:
   `python -m sw.asm.asm programs/uart_tx.s -o rows.hex -c config.json`.
   This gives the rows and the engine configuration. `config_words` in
   `test/tre_tb.py` maps the configuration to register values.
3. Write the rows with `0x30`, then write the configuration and the
   output-crossbar registers with `0x02`.
4. Start the engine with `0x04` (run and restart bits).
5. Push data words with `0x10` and pop results with `0x20`.

An IRQ line can be routed to any output pin. It signals FIFO levels or
firmware flags, so the host does not have to poll.

Example: `programs/uart_tx.s` on engine 0 sends each pushed byte as 8N1 on
`uo[0]`.

## External hardware

- **Host.** A microcontroller or USB-SPI bridge for the host interface.
- **Protocol targets.** Connect the target devices to the pins each program
  assigns:
  - I2C and 1-Wire need external pull-ups on `uio` pins.
  - CAN needs a CAN transceiver.
  - USB needs series resistors and a pull-up.
- **Inspection.** A logic analyzer on the protocol pins shows the waveforms.

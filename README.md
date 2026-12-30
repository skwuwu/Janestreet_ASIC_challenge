![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/formal/badge.svg)

# Transition-Row Engine: protocol emulator ASIC

A programmable protocol emulator for IHP 130 nm through Tiny Tapeout (8x4
tiles, 60 MHz). Two small engines bit-bang serial protocols from firmware, and a
host loads them over SPI. The hardware provides only protocol-agnostic
primitives. UART, SPI, I2C, 1-Wire, PS/2, WS2812, SWD, JTAG, CAN and
low-speed USB are programs of 4 to 130 rows.

- [Write-up](docs/WRITEUP.md): protocols, the split between firmware and host,
  verification, design trade-offs
- [Architecture and ISA](docs/arch/isa.md): instruction format, host
  interface, timing and signoff
- [Datasheet](docs/info.md): pins and how to test
- [Formal verification](formal/README.md)
- [Roadmap](docs/arch/roadmap.md): a pipelined engine and a wider host register
  map (proposal)

## Running the checks

```bash
source env.sh                       # Python venv and OSS CAD Suite
python -m pytest sw/tests           # golden model: every program against a reference peer
cd test && make -B                  # RTL in lockstep with the golden model, plus the fuzzer
FUZZ_SEEDS=48 make -B COCOTB_TEST_FILTER=test_fuzz_lockstep   # longer fuzz campaign
cd ../formal && sby -f engine.sby prove cover && sby -f host.sby prove cover
```

Programs are in `programs/`. The assembler and golden model are in `sw/asm/`.

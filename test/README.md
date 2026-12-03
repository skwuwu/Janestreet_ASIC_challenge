# Sample testbench for a Tiny Tapeout project

This is a sample testbench for a Tiny Tapeout project. It uses [cocotb](https://docs.cocotb.org/en/stable/) to drive the DUT and check the outputs.
See below to get started or for more information, check the [website](https://tinytapeout.com/hdl/testing/).

## Setting up

1. Edit [Makefile](Makefile) and modify `PROJECT_SOURCES` to point to your Verilog files.
2. Edit [tb.v](tb.v) and replace `tt_um_example` with your module name.

## How to run

To run the RTL simulation:

```sh
make -B
```

To run gatelevel simulation, first harden your project and copy `../runs/wokwi/results/final/verilog/gl/{your_module_name}.v` to `gate_level_netlist.v`.

Then run:

```sh
make -B GATES=yes
```

## Gate level with back-annotated delays (SDF)

The routed netlist runs next to the RTL with the delays from the GDS run, on
the same inputs, and its pads must equal the RTL pads on every cycle. The RTL
keeps its lockstep with the golden model, so every test in `test.py`, the
fuzzer included, runs this way. It needs the `GDS_logs` artifact of the GDS
workflow (`runs/wokwi/final/nl` and `final/sdf`), the `sg13cmos5l` cell models
and Icarus 13 or later for `-gspecify -ginterconnect` (the OSS CAD Suite build
works; Ubuntu's Icarus 12 drops the flip-flop timing-check nets):

```sh
F=<GDS_logs>/runs/wokwi/final
make -B ICARUS_BIN_DIR=<icarus 13+ bin> PDK_ROOT=<pdk root> CLK_PS=16660 \
  GL_NETLIST=$F/nl/tt_um_skwuwu_protocol_emu.nl.v \
  SDF=$F/sdf/nom_slow_1p08V_125C/tt_um_skwuwu_protocol_emu__nom_slow_1p08V_125C.sdf
```

`CLK_PS=16660` is the signoff clock period (the RTL default is 16000). Use the
`nom_fast_1p32V_m40C` file for the hold corner. Icarus does not run timing
checks, so a setup or hold failure shows up as a pad mismatch, not as a
violation message.

The make rule passes the SDF through `sdf_prep.py` first. Without it, Icarus
skips the top cell, which holds every wire delay, because the netlist runs
under a renamed module. It also stops reading at the SRAM macro, because it
cannot parse a bit-select in an `IOPATH`. The script renames the top cell
type and replaces the 64 per-bit SRAM clock-to-output paths with their
maximum. `SRAM_SPECIFY` adds the matching path to the functional SRAM model,
which otherwise drives its output with no delay. After annotation, the only
SDF messages left are the two "Chosen value not defined" lines for the empty
typical voltage and process fields, and warnings about negative hold limits,
which Icarus treats as zero.

An SDF parse takes about 30 minutes, and the simulation runs at about 16 cycles
per second. cocotb runs all selected tests in one process, so select several
tests with `COCOTB_TEST_FILTER` per run instead of starting one process per
test.

If you wish to save the waveform in VCD format instead of FST format, edit tb.v to use `$dumpfile("tb.vcd");` and then run:

```sh
make -B FST=
```

This will generate `tb.vcd` instead of `tb.fst`.

## How to view the waveform file

Using GTKWave

```sh
gtkwave tb.fst tb.gtkw
```

Using Surfer

```sh
surfer tb.fst
```

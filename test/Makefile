# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v tre_engine.v tre_input.v tre_host.v tre_buf.v imem.v sram_bb.v
SRAM_MODELS = $(PWD)/ihp_sram/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
              $(PWD)/ihp_sram/RM_IHPSG13_1P_256x64_c2_bm_bist.v

ifneq ($(SDF),)

# RTL with a timing-annotated gate-level shadow: SDF=<file.sdf> and
# GL_NETLIST=<file.nl.v> from the GDS run (runs/wokwi/final/sdf, final/nl).
# The RTL keeps the golden-model lockstep; the netlist is compared with the
# RTL pad for pad on every cycle. -gspecify and -ginterconnect enable the cell
# and wire delays; they need Icarus 13 or later (ICARUS_BIN_DIR=...).
# sdf_prep.py rewrites the SDF into a form Icarus reads to the end, and
# SRAM_SPECIFY gives the SRAM model a clock-to-output path to annotate.
SIM_BUILD       ?= sim_build/sdf
SDF_PREP         = $(abspath $(SIM_BUILD))/annotate.sdf
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
COMPILE_ARGS    += -DSIM -DFUNCTIONAL -DGL_SHADOW -DSRAM_SPECIFY -gspecify -ginterconnect -DSDF_FILE=\"$(SDF_PREP)\"
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(SIM_BUILD)/gl_shadow.v

else ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
COMPILE_ARGS    += -DSIM -DFUNCTIONAL

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
GL_NETLIST ?= $(PWD)/gate_level_netlist.v
VERILOG_SOURCES += $(GL_NETLIST)


endif

# IHP SRAM behavioral models (Apache-2.0, IHP-Open-PDK 2bbec755), RTL and GL
VERILOG_SOURCES += $(SRAM_MODELS)

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# The tests import the golden model from sw/
export PYTHONPATH := $(PWD)/..:$(PWD):$(PYTHONPATH)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim

ifneq ($(SDF),)
# the netlist under a second module name, next to the RTL
$(SIM_BUILD)/gl_shadow.v: $(GL_NETLIST)
	mkdir -p $(SIM_BUILD)
	sed 's/^module tt_um_skwuwu_protocol_emu\b/module tt_um_skwuwu_protocol_emu_gl/' $< > $@

$(SDF_PREP): $(SDF) $(PWD)/sdf_prep.py
	mkdir -p $(SIM_BUILD)
	python $(PWD)/sdf_prep.py $< $@

$(SIM_BUILD)/sim.vvp: $(SDF_PREP)
endif

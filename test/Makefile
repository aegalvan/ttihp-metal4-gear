# Makefile for Metal Gear (tt_um_metal4_gear) cocotb verification (Icarus, Verilator, and GLS)

SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog
TEST_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
SRC_DIR := $(abspath $(TEST_DIR)/../src)
PROJECT_SOURCES = \
	tt_um_metal4_gear.v \
	sram_bb.v \
	host_spi/host_spi_top_level.v \
	host_spi/host_spi_reg.v \
	host_spi/host_spi_ctrl.v \
	pmem_arbiter/pmem_arbiter_top_level.v \
	pmem_arbiter/pmem_arbiter_reg.v \
	pmem_arbiter/pmem_arbiter_ctrl.v \
	pin_matrix/pin_matrix_top_level.v \
	pin_matrix/pin_matrix_reg.v \
	pin_matrix/pin_matrix_ctrl.v \
	crc32_prog/crc32_prog_top_level.v \
	crc32_prog/crc32_prog_reg.v \
	crc32_prog/crc32_prog_ctrl.v \
	prl_codec_shifter/prl_codec_shifter_top_level.v \
	prl_codec_shifter/prl_codec_shifter_reg.v \
	prl_codec_shifter/prl_codec_shifter_ctrl.v \
	pe_core/pe_core_top_level.v \
	pe_core/pe_core_reg.v \
	pe_core/pe_core_ctrl.v \
	trace_unit/trace_unit_top_level.v \
	trace_unit/trace_unit_reg.v \
	trace_unit/trace_unit_ctrl.v

# Behavioral model of the IHP SRAM macro (RTL and gate level simulation).
SRAM_MODEL = $(TEST_DIR)/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v $(TEST_DIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS += -DFUNCTIONAL -DSIM

ifeq ($(SIM),verilator)
EXTRA_ARGS += --no-timing --x-initial unique --x-assign unique -Wall -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-MODDUP -Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Wno-STMTDLY
endif

ifneq ($(GATES),yes)
SIM_BUILD = $(TEST_DIR)/sim_build/rtl_$(SIM)
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
else
SIM_BUILD = $(TEST_DIR)/sim_build/gl_$(SIM)
COMPILE_ARGS += -DGL_TEST
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(TEST_DIR)/gate_level_netlist.v
endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(TEST_DIR)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test

include $(shell cocotb-config --makefiles)/Makefile.sim

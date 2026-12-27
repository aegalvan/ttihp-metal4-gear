# Metal Gear (tt_um_metal4_gear) Root Makefile

export PATH := /opt/oss-cad-suite/bin:/opt/ttsetup/venv/bin:$(PATH)
PYTHON ?= python3
TT_PYTHON ?= /opt/ttsetup/venv/bin/python
TT_TOOL ?= /opt/ttsetup/tt-support-tools/tt_tool.py
export PDK ?= ihp-sg13cmos5l
export PDK_ROOT ?= /opt/ttsetup/pdk
TOP_MODULE := $(shell sed -n 's/^[[:space:]]*top_module:[[:space:]]*"\([^"]*\)".*/\1/p' info.yaml | head -n 1)

.PHONY: verify test-all test-toolchain test-rtl test-verilator test-fuzz test-protocols test-tier2 lint verify-config formal zybo-bit harden test-gl test-gl-protocols test-gl-tier2 clean

verify: verify-config lint test-toolchain test-rtl test-verilator

test-all: verify test-protocols test-tier2

verify-config:
	$(PYTHON) tools/verify_config.py

test-toolchain:
	$(PYTHON) -m unittest discover -s tools -p "test_*.py" -v

test-rtl:
	$(MAKE) -C test SIM=icarus

test-verilator:
	$(MAKE) -C test SIM=verilator

test-fuzz:
	$(MAKE) -C test SIM=verilator COCOTB_TEST_MODULES=test_diff_fuzz

test-protocols:
	$(MAKE) -C test SIM=verilator COCOTB_TEST_MODULES=test_protocols

test-tier2:
	$(MAKE) -C test SIM=verilator COCOTB_TEST_MODULES=test_tier2_protocols

RTL_SRCS := \
	src/$(TOP_MODULE).v \
	src/host_spi/host_spi_top_level.v src/host_spi/host_spi_reg.v src/host_spi/host_spi_ctrl.v \
	src/pmem_arbiter/pmem_arbiter_top_level.v src/pmem_arbiter/pmem_arbiter_reg.v src/pmem_arbiter/pmem_arbiter_ctrl.v \
	src/pin_matrix/pin_matrix_top_level.v src/pin_matrix/pin_matrix_reg.v src/pin_matrix/pin_matrix_ctrl.v \
	src/crc32_prog/crc32_prog_top_level.v src/crc32_prog/crc32_prog_reg.v src/crc32_prog/crc32_prog_ctrl.v \
	src/prl_codec_shifter/prl_codec_shifter_top_level.v src/prl_codec_shifter/prl_codec_shifter_reg.v src/prl_codec_shifter/prl_codec_shifter_ctrl.v \
	src/pe_core/pe_core_top_level.v src/pe_core/pe_core_reg.v src/pe_core/pe_core_ctrl.v \
	src/trace_unit/trace_unit_top_level.v src/trace_unit/trace_unit_reg.v src/trace_unit/trace_unit_ctrl.v

lint:
	verilator --lint-only --no-timing -Wall -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-STMTDLY -Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Isrc -DSIM -DFUNCTIONAL \
		test/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v \
		test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
		$(RTL_SRCS)
	verilator --lint-only -Wall -Werror-LATCH -Wno-DECLFILENAME -Isrc $(RTL_SRCS) src/sram_bb.v
	verilator --lint-only -Wall -Werror-LATCH -Wno-DECLFILENAME -DSYNTH_FPGA -Isrc \
		fpga/zybo_z7/zybo_z7_top_level.v \
		fpga/zybo_z7/zybo_z7_reg.v \
		fpga/zybo_z7/zybo_z7_ctrl.v \
		$(RTL_SRCS) src/wf_bram_256x16.v

formal:
	cd formal && sby -f pin_ownership.sby && sby -f fifo_safety.sby && sby -f reset_safety.sby && sby -f arbiter_liveness.sby

zybo-bit:
	@printf '%s\n' "Build locally with Vivado 2022.1 (PowerShell): & 'C:\\Xilinx\\Vivado\\2022.1\\bin\\vivado.bat' -mode batch -source fpga/zybo_z7/build_vivado.tcl"
	@echo "Dry-run HIL runner offline:      $(PYTHON) tools/zybo_hil.py --dry-run"

harden:
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --create-user-config
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --harden
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --print-warnings
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --print-stats
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --create-tt-submission

GL_PDK_ROOT := $(if $(wildcard $(PDK_ROOT)/$(PDK)/libs.ref),$(PDK_ROOT),$(shell ls -d $(PDK_ROOT)/ciel/ihp-sg13/versions/* 2>/dev/null | tail -n 1))

test-gl:
	cp runs/wokwi/final/nl/$(TOP_MODULE).nl.v test/gate_level_netlist.v
	PDK_ROOT=$(GL_PDK_ROOT) $(MAKE) -C test GATES=yes SIM=icarus

test-gl-protocols:
	cp runs/wokwi/final/nl/$(TOP_MODULE).nl.v test/gate_level_netlist.v
	PDK_ROOT=$(GL_PDK_ROOT) $(MAKE) -C test GATES=yes SIM=icarus COCOTB_TEST_MODULES=test_protocols

test-gl-tier2:
	cp runs/wokwi/final/nl/$(TOP_MODULE).nl.v test/gate_level_netlist.v
	PDK_ROOT=$(GL_PDK_ROOT) $(MAKE) -C test GATES=yes SIM=icarus COCOTB_TEST_MODULES=test_tier2_protocols

clean:
	$(MAKE) -C test clean
	rm -rf test/sim_build test/results.xml test/tb.fst

# WireForge Root Makefile

export PATH := /opt/oss-cad-suite/bin:/opt/ttsetup/venv/bin:$(PATH)
PYTHON ?= python3
TT_PYTHON ?= /opt/ttsetup/venv/bin/python
TT_TOOL ?= /opt/ttsetup/tt-support-tools/tt_tool.py
export PDK ?= ihp-sg13cmos5l
export PDK_ROOT ?= /opt/ttsetup/pdk

.PHONY: verify test-toolchain test-rtl test-verilator lint verify-config formal zybo-bit harden test-gl clean

verify: verify-config lint test-toolchain test-rtl test-verilator

verify-config:
	$(PYTHON) tools/verify_config.py

test-toolchain:
	$(PYTHON) -m unittest discover -s tools -p "test_*.py" -v

test-rtl:
	$(MAKE) -C test SIM=icarus

test-verilator:
	$(MAKE) -C test SIM=verilator

lint:
	verilator --lint-only --no-timing -Wall -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-STMTDLY -Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Isrc -DSIM -DFUNCTIONAL \
		test/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v \
		test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
		src/tt_um_wireforge.v
	verilator --lint-only -Wall -Wno-DECLFILENAME -Isrc src/tt_um_wireforge.v src/sram_bb.v

formal:
	@echo "Phase 2 target: run SymbiYosys proofs in formal/*.sby"

zybo-bit:
	@echo "Phase 2 target: build Zybo Z7-10 Vivado 2022.1 bitstream in fpga/zybo_z7/"

harden:
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --create-user-config
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --harden
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --print-warnings
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --print-stats
	$(TT_PYTHON) $(TT_TOOL) --pdk $(PDK) --create-tt-submission

test-gl:
	cp runs/wokwi/final/nl/tt_um_wireforge.nl.v test/gate_level_netlist.v
	$(MAKE) -C test GATES=yes SIM=icarus

clean:
	$(MAKE) -C test clean
	rm -rf test/sim_build test/results.xml test/tb.fst

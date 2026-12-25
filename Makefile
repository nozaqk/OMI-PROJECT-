# OMI SoC - simulation Makefile (Icarus Verilog)
#
#   make sim-dec   Phase 1: address decoder unit test
#   make sim-ic    Phase 1: bus interconnect + SRAM integration test
#   make sim-sec   Phase 2: security register block test
#   make sim-soc   Phase 3: full SoC (PicoRV32 boots demo firmware)
#   make all       run everything
#   make firmware  regenerate tb/firmware/soc_demo.hex from the Python assembler
#
# Requires: iverilog + vvp on PATH.  Tests must be run from the repo root
# (the SoC test loads tb/firmware/soc_demo.hex by relative path).
# Each test prints "TEST PASSED"/"TEST FAILED"; the make target fails if
# the pass marker is absent.

IVERILOG ?= iverilog
VVP      ?= vvp
BUILD    := build
FLAGS    := -g2012 -Wall

P1_RTL   := rtl/phase1/omi_addr_decoder.v rtl/phase1/omi_axi_lite_interconnect.v \
            rtl/phase1/omi_sram_axi_lite.v
P2_RTL   := rtl/phase2/omi_sec_ctrl.v
P3_RTL   := rtl/phase3/omi_soc_top.v third_party/picorv32/picorv32.v

all: sim-dec sim-ic sim-sec sim-soc

$(BUILD):
	mkdir -p $(BUILD)

sim-dec: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_addr_decoder.vvp \
		rtl/phase1/omi_addr_decoder.v tb/tb_addr_decoder.v
	$(VVP) $(BUILD)/tb_addr_decoder.vvp | tee $(BUILD)/dec.log
	@grep -q "TEST PASSED" $(BUILD)/dec.log

sim-ic: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_axi_lite_interconnect.vvp \
		$(P1_RTL) tb/tb_axi_lite_interconnect.v
	$(VVP) $(BUILD)/tb_axi_lite_interconnect.vvp | tee $(BUILD)/ic.log
	@grep -q "TEST PASSED" $(BUILD)/ic.log

sim-sec: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_sec_ctrl.vvp \
		$(P2_RTL) tb/tb_sec_ctrl.v
	$(VVP) $(BUILD)/tb_sec_ctrl.vvp | tee $(BUILD)/sec.log
	@grep -q "TEST PASSED" $(BUILD)/sec.log

sim-soc: firmware $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_soc_top.vvp \
		$(P1_RTL) $(P2_RTL) $(P3_RTL) tb/tb_soc_top.v
	$(VVP) $(BUILD)/tb_soc_top.vvp | tee $(BUILD)/soc.log
	@grep -q "TEST PASSED" $(BUILD)/soc.log

firmware:
	python3 tools/make_demo_firmware.py

clean:
	rm -rf $(BUILD)

.PHONY: all sim-dec sim-ic sim-sec sim-soc firmware clean

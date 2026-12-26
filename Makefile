# OMI SoC - simulation Makefile (Icarus Verilog)
#
#   make sim-dec     Phase 1: address decoder unit test
#   make sim-ic      Phase 1: bus interconnect + SRAM integration test
#   make sim-sec     Phase 2: security register block test
#   make sim-periph  Phase 4: ROM + UART + timer peripheral tests
#   make sim-intc    Phase 5/12: interrupt controller (levels + priority/claim-complete)
#   make sim-errmon  Phase 6: bus error monitor unit test
#   make sim-serial  Phase 7: bit-level UART TX/RX loopback test
#   make sim-gpio    Phase 8: GPIO slave unit test
#   make sim-adapter Phase 9: PicoRV32 AXI adapter (precise bus errors)
#   make sim-arbiter Phase 10: 2-to-1 AXI-Lite arbiter test
#   make sim-dma     Phase 10: DMA copy engine test
#   make sim-spi     Phase 11: SPI master test (modes 0/2/3, MSB/LSB)
#   make sim-wdt     Phase 13: watchdog timer test
#   make sim-soc     Phase 3+4: full SoC (ROM boots app on PicoRV32)
#   make all         run everything
#   make firmware    regenerate tb/firmware/{soc_demo,boot_rom}.hex
#
# Requires: iverilog + vvp on PATH.  Tests must be run from the repo root
# (the SoC test loads tb/firmware/boot_rom.hex by relative path).
# Each test prints "TEST PASSED"/"TEST FAILED"; the make target fails if
# the pass marker is absent.

IVERILOG ?= iverilog
VVP      ?= vvp
BUILD    := build
FLAGS    := -g2012 -Wall

P1_RTL   := rtl/phase1/omi_addr_decoder.v rtl/phase1/omi_axi_lite_interconnect.v \
            rtl/phase1/omi_sram_axi_lite.v
P2_RTL   := rtl/phase2/omi_sec_ctrl.v
P4_RTL   := rtl/phase4/omi_rom_axi_lite.v rtl/phase4/omi_uart_axi_lite.v \
            rtl/phase4/omi_timer_axi_lite.v
P5_RTL   := rtl/phase5/omi_intc_axi_lite.v
P6_RTL   := rtl/phase6/omi_bus_err_mon.v
P7_RTL   := rtl/phase7/omi_uart_tx.v rtl/phase7/omi_uart_rx.v
P8_RTL   := rtl/phase8/omi_gpio_axi_lite.v
P9_RTL   := rtl/phase9/omi_picorv32_axi_adapter.v
P10_RTL  := rtl/phase10/omi_axi_lite_arbiter2.v rtl/phase10/omi_dma_axi_lite.v
P11_RTL  := rtl/phase11/omi_spi_master_axi_lite.v
P13_RTL  := rtl/phase13/omi_wdt_axi_lite.v
P3_RTL   := rtl/phase3/omi_soc_top.v third_party/picorv32/picorv32.v

all: sim-dec sim-ic sim-sec sim-periph sim-intc sim-errmon sim-serial sim-gpio sim-adapter sim-arbiter sim-dma sim-spi sim-wdt sim-soc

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

sim-periph: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_phase4_peripherals.vvp \
		rtl/phase1/omi_addr_decoder.v rtl/phase1/omi_axi_lite_interconnect.v \
		$(P4_RTL) tb/tb_phase4_peripherals.v
	$(VVP) $(BUILD)/tb_phase4_peripherals.vvp | tee $(BUILD)/periph.log
	@grep -q "TEST PASSED" $(BUILD)/periph.log

sim-intc: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_intc.vvp \
		$(P5_RTL) tb/tb_intc.v
	$(VVP) $(BUILD)/tb_intc.vvp | tee $(BUILD)/intc.log
	@grep -q "TEST PASSED" $(BUILD)/intc.log

sim-errmon: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_bus_err_mon.vvp \
		$(P6_RTL) tb/tb_bus_err_mon.v
	$(VVP) $(BUILD)/tb_bus_err_mon.vvp | tee $(BUILD)/errmon.log
	@grep -q "TEST PASSED" $(BUILD)/errmon.log

sim-serial: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_uart_serial.vvp \
		$(P7_RTL) tb/tb_uart_serial.v
	$(VVP) $(BUILD)/tb_uart_serial.vvp | tee $(BUILD)/serial.log
	@grep -q "TEST PASSED" $(BUILD)/serial.log

sim-gpio: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_gpio.vvp \
		$(P8_RTL) tb/tb_gpio.v
	$(VVP) $(BUILD)/tb_gpio.vvp | tee $(BUILD)/gpio.log
	@grep -q "TEST PASSED" $(BUILD)/gpio.log

sim-adapter: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_picorv32_adapter.vvp \
		$(P9_RTL) tb/tb_picorv32_adapter.v
	$(VVP) $(BUILD)/tb_picorv32_adapter.vvp | tee $(BUILD)/adapter.log
	@grep -q "TEST PASSED" $(BUILD)/adapter.log

sim-arbiter: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_axi_lite_arbiter2.vvp \
		$(P10_RTL) tb/tb_axi_lite_arbiter2.v
	$(VVP) $(BUILD)/tb_axi_lite_arbiter2.vvp | tee $(BUILD)/arbiter.log
	@grep -q "TEST PASSED" $(BUILD)/arbiter.log

sim-dma: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_dma.vvp \
		$(P10_RTL) tb/tb_dma.v
	$(VVP) $(BUILD)/tb_dma.vvp | tee $(BUILD)/dma.log
	@grep -q "TEST PASSED" $(BUILD)/dma.log

sim-spi: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_spi_master.vvp \
		$(P11_RTL) tb/tb_spi_master.v
	$(VVP) $(BUILD)/tb_spi_master.vvp | tee $(BUILD)/spi.log
	@grep -q "TEST PASSED" $(BUILD)/spi.log

sim-wdt: $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_wdt.vvp \
		$(P13_RTL) tb/tb_wdt.v
	$(VVP) $(BUILD)/tb_wdt.vvp | tee $(BUILD)/wdt.log
	@grep -q "TEST PASSED" $(BUILD)/wdt.log

sim-soc: firmware $(BUILD)
	$(IVERILOG) $(FLAGS) -o $(BUILD)/tb_soc_top.vvp \
		$(P1_RTL) $(P2_RTL) $(P4_RTL) $(P5_RTL) $(P6_RTL) $(P7_RTL) $(P8_RTL) $(P9_RTL) $(P10_RTL) $(P11_RTL) $(P13_RTL) $(P3_RTL) tb/tb_soc_top.v
	$(VVP) $(BUILD)/tb_soc_top.vvp | tee $(BUILD)/soc.log
	@grep -q "TEST PASSED" $(BUILD)/soc.log

firmware:
	python3 tools/make_demo_firmware.py

clean:
	rm -rf $(BUILD)

.PHONY: all sim-dec sim-ic sim-sec sim-periph sim-intc sim-errmon sim-serial sim-gpio sim-adapter sim-arbiter sim-dma sim-spi sim-wdt sim-soc firmware clean

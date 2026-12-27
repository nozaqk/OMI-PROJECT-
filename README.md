# OMI-PROJECT-

OMI is a small RISC-V SoC built one verified module at a time:

- **Phase 1 — System bus:** AXI4-Lite address decoder + 1-master/N-slave
  interconnect with read/write support and DECERR handling, plus an SRAM
  slave. Self-checking testbenches included.
- **Phase 2 — Security block:** lockable configuration registers
  (`omi_sec_ctrl`) that freeze policy once the LOCK bit is set — the
  root-of-trust policy store. Lock survives warm reset; only power-on
  reset clears it.
- **Phase 3 — Top level:** PicoRV32 (open-source RV32I) CPU instantiated
  with the bus and security block, booting demo firmware that programs
  and locks the security policy, then proves by readback that its own
  post-lock overwrite attempt was rejected.
- **Phase 4 — Boot ROM + peripherals:** mask-ROM slave (core resets into
  ROM; boot code copies the app image to SRAM and jumps to it), a UART
  (byte interface with loopback self-test strap), and a one-shot timer.
  Top level grows to 5 bus slaves; firmware exercises all of them.
- **Phase 5 — Interrupts:** AXI-Lite interrupt controller (per-source
  enable + global gate) wiring timer and UART RX level IRQs into the
  CPU's built-in IRQ mechanism (handler in ROM, `maskirq`/`retirq`
  custom instructions). Firmware services both sources interrupt-driven
  in addition to the Phase 4 polling tests.
- **Phase 6 — Bus error monitor:** snoop monitor on the CPU bus port
  latches SLVERR/DECERR fault details (addr/data/resp/count) and raises
  CPU IRQ bit 5 — the PicoRV32 AXI adapter ignores error responses, so
  this makes locked-register/DECERR faults interrupt-visible. The demo's
  deliberate post-lock attack store is serviced by the handler.
- **Phase 7 — Serial UART:** bit-level 8N1 TX/RX engines (16x
  oversampling, baud = clk/(16*BAUD_DIV), glitch/framing handling)
  between the byte-level UART and the pins. The SoC TB loopbacks the
  serial pins, so firmware's UART tests now traverse the real wire
  protocol; TX_READY is governed by the serial engine's busy signal.
- **Phase 8 — GPIO:** 8-pin register-mapped GPIO (per-pin direction,
  DATA readback mux, 2-flop synchronised inputs) with rising-edge
  interrupt capture wired through the INTC to CPU IRQ bit 6. The demo
  toggles pin 0 (looped back on the SoC TB pins) and the handler
  mailboxes the captured INT_STATUS.
- **Phase 9 — Precise bus-error trap:** the vendored PicoRV32 AXI
  wrapper (which ignores BRESP/RRESP) is replaced by the native core
  plus `omi_picorv32_axi_adapter`: erroring loads complete with data
  suppressed to 0, stores drop, and the core traps on IRQ2 at the
  faulting instruction's retirement (q0 = PC+4, demo mb[12]). ERRLOG
  keeps logging; its deferred IRQ5 is retired.
- **Phase 10 — DMA + arbiter:** `omi_dma_axi_lite` copies LEN words
  SRC->DST as a second bus master through the new
  `omi_axi_lite_arbiter2` (per-direction ownership, CPU priority) into
  the Phase 1 interconnect. Completion/error IRQ reaches the CPU as
  bit 7; the demo copies a 4-word SRAM pattern into a buffer the TB
  verifies word-for-word.
- **Phase 11 — SPI master:** bit-level SPI (`omi_spi_master_axi_lite`)
  with runtime CPOL/CPHA/LSB_FIRST, programmable divider, one CS line
  and DONE/RX_VALID/IRQ status (CPU IRQ8 via INTC). Modes 0/2/3 and
  both bit orders are verified byte-exact against a behavioral SPI
  slave; the SoC TB loopbacks MOSI->MISO.
- **Phase 12 — INTC priorities + claim/complete:** per-source `PRIOi`
  registers (0 = unclaimable) and a PLIC-style `CLAIM` register: reading
  it returns the highest-priority pending source (id+1, ties to the
  lowest index) and marks it in-service, dropping its PENDING bit and
  IRQ line until firmware completes it by writing the id back. The demo
  handler claims at entry (id in mb[18]) and completes before `retirq`;
  existing q1-mask dispatch is unchanged.
- **Phase 13 — Watchdog timer:** down-counter WDT (`omi_wdt_axi_lite`,
  `LOAD`/`KICK`/`STATUS` read-clear/`COUNT`/`VERSION`) at
  `0x1000_8000`: expiry sets sticky EXPIRED, halts the counter at 0,
  pulses `wdt_reset_o` (top-level pin for a future reset controller)
  and raises a level IRQ via INTC source 5 -> CPU bit 9. STATUS reads
  clear the flag but do not re-arm (KICK or re-enable required), like
  the Phase 4 timer's halt. The demo expires twice (kick between),
  verified via handler mailboxes and a TB pulse count.

Design rationale, address map, and limitations: see
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## Quick start

```sh
make all          # all four self-checking simulations (Icarus Verilog)
make sim-dec      # Phase 1 decoder only
make sim-ic       # Phase 1 interconnect + SRAM
make sim-sec      # Phase 2 security block
make sim-periph   # Phase 4 ROM/UART/timer peripherals
make sim-intc     # Phase 5/12 interrupt controller (levels, priorities, claim/complete)
make sim-errmon   # Phase 6 bus error monitor
make sim-serial   # Phase 7 bit-level UART TX/RX loopback
make sim-gpio     # Phase 8 GPIO slave
make sim-adapter  # Phase 9 PicoRV32 AXI adapter / precise bus errors
make sim-arbiter  # Phase 10 2-to-1 AXI arbiter
make sim-dma      # Phase 10 DMA copy engine
make sim-spi      # Phase 11 SPI master
make sim-wdt      # Phase 13 watchdog timer
make sim-soc      # Full SoC: ROM boot + lock + UART/timer + IRQs + bus errors + resets
```

Requires `iverilog`/`vvp` on PATH (run from the repo root). Each test
prints `TEST PASSED` / `TEST FAILED` and the make target fails if the
pass marker is missing.

## Layout

```
rtl/phase1/  omi_addr_decoder.v            combinational window decoder
             omi_axi_lite_interconnect.v   1-master/N-slave AXI-Lite bus
             omi_sram_axi_lite.v           SRAM slave (boot image store)
rtl/phase2/  omi_sec_ctrl.v                lockable security registers
rtl/phase3/  omi_soc_top.v                 CPU + bus + security top level
rtl/phase10/ omi_axi_lite_arbiter2.v      2-to-1 AXI-Lite arbiter (CPU+DMA)
rtl/phase11/ omi_spi_master_axi_lite.v     SPI master (modes 0-3, MSB/LSB)
rtl/phase10/ omi_dma_axi_lite.v            DMA copy engine (reg slave + master)
rtl/phase9/  omi_picorv32_axi_adapter.v    native core -> AXI, precise bus-error trap
rtl/phase8/  omi_gpio_axi_lite.v           GPIO slave + edge IRQ
rtl/phase7/  omi_uart_tx.v / omi_uart_rx.v bit-level serial UART engines
rtl/phase6/  omi_bus_err_mon.v             bus error snoop/log + IRQ
rtl/phase5/  omi_intc_axi_lite.v           interrupt controller
rtl/phase4/  omi_rom_axi_lite.v            boot ROM slave (read-only)
             omi_uart_axi_lite.v           UART register/byte interface
             omi_timer_axi_lite.v          one-shot timer
third_party/picorv32/                      vendored PicoRV32 core (ISC)
tb/          tb_addr_decoder.v  tb_axi_lite_interconnect.v
             tb_sec_ctrl.v     tb_phase4_peripherals.v  tb_intc.v  tb_bus_err_mon.v  tb_uart_serial.v  tb_gpio.v  tb_picorv32_adapter.v  tb_axi_lite_arbiter2.v  tb_dma.v  tb_spi_master.v  tb_soc_top.v
             firmware/         demo firmware (.hex + generated .s listing)
tools/       make_demo_firmware.py         tiny RV32I assembler for the demo
docs/        ARCHITECTURE.md
```

## Address map (v0.1)

| Address | Peripheral |
|---------|------------|
| `0x0000_0000` | SRAM (default 32 KiB), application runs here |
| `0x1000_0000` | SEC_CTRL security register block |
| `0x1000_1000` | UART |
| `0x1000_2000` | TIMER |
| `0x1000_3000` | INTC interrupt controller |
| `0x1000_4000` | ERRLOG bus error monitor |
| `0x2000_0000` | Boot ROM (reset vector here; boot code copies app to SRAM) |
| other | DECERR |

## Status

All phases simulate green (Icarus Verilog, `-g2012`; 14 testbenches,
run with `make all`). Phase 12 added interrupt priorities to the INTC
(static per-source `PRIOi` registers, 0 = unclaimable) and a PLIC-style
`CLAIM`/complete path. Known limits (single outstanding transaction per
channel, DMA single-beat, fetch-time bus errors complete with word 0,
static INTC priorities with no threshold or preemption) are documented
in `docs/ARCHITECTURE.md` under "Known limitations", along with suggested
Phase 14+ work.


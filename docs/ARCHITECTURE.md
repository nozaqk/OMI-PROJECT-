# OMI SoC architecture

OMI is a small RISC-V SoC built in verified phases:

| Phase | Deliverable | Verification |
|-------|-------------|--------------|
| 1 | AXI4-Lite address decoder + 1-master/N-slave interconnect + SRAM slave | `tb/tb_addr_decoder.v` (17 checks), `tb/tb_axi_lite_interconnect.v` (58 checks) |
| 2 | Lockable security register block (`omi_sec_ctrl`) | `tb/tb_sec_ctrl.v` (59 checks) |
| 3 | Top level: PicoRV32 CPU + bus + security block, demo firmware | `tb/tb_soc_top.v` (end-to-end, see Phase 5 row) |
| 4 | Boot ROM slave + UART + timer; top level grown to 5 slaves, ROM boot flow | `tb/tb_phase4_peripherals.v` (41 checks), `tb/tb_soc_top.v` (18 end-to-end checks across cold/warm/POR boots) |
| 5 | Interrupt controller (INTC) + PicoRV32 IRQ path; handler in ROM | `tb/tb_intc.v` (56 checks incl. Phase 12 priorities/claim-complete), `tb/tb_soc_top.v` (21 end-to-end checks across cold/warm/POR boots) |
| 6 | Bus error monitor (ERRLOG snoop) → CPU IRQ bit 5 | `tb/tb_bus_err_mon.v` (26 checks), `tb/tb_soc_top.v` (21 end-to-end checks; deliberate locked write serviced via IRQ) |
| 7 | Bit-level UART TX/RX (8N1, 16x oversampling) behind the byte interface | `tb/tb_uart_serial.v` (28 checks), `tb/tb_soc_top.v` (21 checks; SERIAL loopback TX->RX) |
| 8 | GPIO slave (8 pins, edge IRQ via INTC bit 6) | `tb/tb_gpio.v` (44 checks), `tb/tb_soc_top.v` (21 checks; GPIO pin loopback) |
| 9 | Precise bus-error trap (OMI AXI adapter, CPU IRQ2) | `tb/tb_picorv32_adapter.v` (14 checks), `tb/tb_soc_top.v` (21 checks; mb[12]=fault PC+4) |
| 10 | DMA copy engine + 2-to-1 AXI arbiter (CPU IRQ7) | `tb/tb_dma.v` (49 checks), `tb/tb_axi_lite_arbiter2.v` (9 checks), `tb/tb_soc_top.v` (24 checks) |
| 11 | SPI master (modes 0-3 selectable, MSB/LSB, CPU IRQ8) | `tb/tb_spi_master.v` (53 checks), `tb/tb_soc_top.v` (24 checks; MOSI->MISO loopback) |
| 12 | INTC priorities + PLIC-style claim/complete | `tb/tb_intc.v` (56 checks; +31 for PRIO/CLAIM), `tb/tb_soc_top.v` (24 checks; handler claims/completes, mb[18]=6 for WDT) |
| 13 | Watchdog timer (down-counter, KICK re-arm, CPU IRQ9) | `tb/tb_wdt.v` (74 checks), `tb/tb_soc_top.v` (24 checks; two expiries + 2 reset pulses counted) |

## Why AXI4-Lite (not full AXI4)

OMI v0.1 has a single bus master and only register/SRAM slaves; there are
no bursts, no cache coherence, and no multiple outstanding transactions.
AXI4-Lite is the standard subset for exactly this shape of system and
keeps the interconnect small enough to verify exhaustively in simulation.
If DMA or a second master arrives later, the path is an AXI4 crossbar at
the same slave ports — the slaves already speak a clean channel protocol.

## Bus semantics (`omi_axi_lite_interconnect`)

- One outstanding transaction per direction; read and write channels are
  independent and may overlap.
- Decode is **latched** at AW/AR handshake (`wr_addr_q`, `rd_addr_q`).
  AXI allows masters to drop the address after handshake, so forwarding
  the live master address would be a bug (the PicoRV32 adapter does drop
  it — this matters in practice, not just in theory).
- The interconnect forwards AW, then W, to the selected slave. A master
  presenting W before AW is legal AXI and is handled by holding WREADY
  low until the target is known; data cannot be lost because AXI requires
  the master to hold WDATA/WVALID stable until accepted.
- Unmapped accesses are terminated by the interconnect itself:
  `BRESP/RRESP = DECERR (2'b11)`, write data is sunk, no slave is touched.
- Slaves must accept AW and W independently (standard AXI-Lite practice);
  both OMI slaves do, and the Phase 2 TB tests W-before-AW directly.

## Address map (v0.9)

| Address | Size | Slave |
|---------|------|-------|
| `0x0000_0000` | `SRAM_DEPTH*4` (default 32 KiB) | SRAM (execute + data) |
| `0x1000_0000` | 4 KiB window | SEC_CTRL (regs at `0x00..0x17`) |
| `0x1000_1000` | 4 KiB window | UART (byte interface, §Phase 4 peripherals) |
| `0x1000_2000` | 4 KiB window | TIMER (one-shot counter) |
| `0x1000_3000` | 4 KiB window | INTC (interrupt controller, Phase 5) |
| `0x1000_4000` | 4 KiB window | ERRLOG (bus error monitor, Phase 6) |
| `0x1000_5000` | 4 KiB window | GPIO (8 pins + edge IRQ, Phase 8) |
| `0x1000_6000` | 4 KiB window | DMA registers (Phase 10; engine is bus master 1 via arbiter) |
| `0x1000_7000` | 4 KiB window | SPI master (Phase 11) |
| `0x1000_8000` | 4 KiB window | Watchdog timer (Phase 13) |
| `0x2000_0000` | `ROM_DEPTH*4` (default 16 KiB) | Boot ROM (read-only; writes → SLVERR) |
| anything else | — | DECERR |

### Boot flow (Phase 4)

The core resets at `PROGADDR_RESET = 0x2000_0000` (ROM base), not at SRAM.
Boot code (11 instructions) copies the application image from
`ROM+0x1000` to SRAM `0x0` and jumps there with `jalr`. The application
then runs the Phase 2/3 sequence (program + lock SEC_CTRL, attack itself,
readback-verify into the SRAM mailbox) plus UART and timer exercises, and
signals completion with the mailbox magic word. ROM contents are supplied
via `$readmemh` (`ROM_INIT_FILE`) in simulation — the stand-in for mask
programming; `tools/make_demo_firmware.py` generates both images.

### Phase 4 peripherals

- **UART** (`omi_uart_axi_lite` + Phase 7 serial engines): `DATA`
  (W=TX byte when ready else SLVERR, R=RX byte when valid else SLVERR),
  `STATUS` (TX_READY | RX_VALID | OVERRUN | IRQ_PENDING), `BAUD_DIV`,
  `VERSION`, `CTRL.IRQ_EN`. FIFO-less. Phase 7 (`omi_uart_tx` /
  `omi_uart_rx` in `rtl/phase7/`): real 8N1 serial at
  `clk/(16*BAUD_DIV)` on the `uart_serial_tx_o`/`uart_serial_rx_i` pins;
  RX uses a 2-flop synchronizer, start-bit glitch rejection at mid-bit,
  mid-bit data sampling, and framing-error detection. The serial TX
  `tx_busy` feeds the byte UART's `tx_busy_i`, so TX_READY reflects the
  wire; standalone byte-UART use (Phase 4 TB) ties it low and models
  busy time with `TX_BUSY_CYCLES`. The old internal `LOOPBACK` byte strap
  remains available but defaults off at top level - loopback is now
  external serial wiring (the SoC TB connects TX pin to RX pin).
- **ERRLOG** (`omi_bus_err_mon`, Phase 6): snoops the CPU AXI master
  port; on BRESP/RRESP != OKAY it latches {addr, data, resp, is_write}
  and increments a count. Reading ERR_STATUS returns the flags then
  clears the sticky (ADDR/DATA/COUNT persist; latest error wins). This
  Historically (Phase 6) it also raised a deferred CPU `irq[5]`; Phase 9
  replaced that path (see below) - ERRLOG is now log-only at top level
  (its `irq_o` unconnected, CPU bit5 tied 0), still mailbox-serviced by
  the handler (mailbox[8..10]).  The read-clear is guarded by the
  pre-edge sticky value so an error landing on the STATUS-read
  handshake edge is not lost.
- **Precise bus errors** (`omi_picorv32_axi_adapter`, Phase 9): the
  vendored `picorv32_axi` wrapper (no BRESP/RRESP inputs) is replaced
  by the native `picorv32` core plus this adapter.  On SLVERR/DECERR it
  completes the native transaction with read data suppressed to 0 (or
  the store dropped) and pulses core `irq[2]` for the completion cycle;
  with `MASKED_IRQ=0x3`/`LATCHED_IRQ[2]=1` the core traps at the
  faulting instruction's retirement (handler q0 = faulting PC+4,
  demo-verified: store at 0x154 -> mb[12]=0x158), latest fault record
  on `fault_*_o`.  A level-hold instead of the pulse would re-latch
  pending at the entry edge and double-trap.  Fetch faults raise the
  same pulse but complete with instruction word 0 (illegal-instruction
  IRQ masked) - not precise; data faults are.
- **GPIO** (`omi_gpio_axi_lite`, Phase 8): `DATA` (output latch; reads
  mux latch-vs-pin by DIR), `DIR` (1=output), `INT_EN`, `INT_STATUS`
  (rising-edge capture on the 2-flop-synchronised pins, write-1-to-clear;
  capture is INT_EN-independent, `irq_o` is the masked OR), `VERSION`.
  Pins `gpio_o`/`gpio_i`/`gpio_oe_o` at top level; the level IRQ enters
  the INTC and reaches the CPU as `irq[6]` (handler W1C-clears it,
  mailbox[11]).
- **DMA + arbiter** (Phase 10): `omi_axi_lite_arbiter2` muxes two
  AXI-Lite masters (CPU adapter, DMA engine) onto the Phase 1
  interconnect with per-direction ownership (write AW->B, read AR->R,
  CPU priority); ERRLOG still snoops the CPU side only.
  `omi_dma_axi_lite` copies LEN words SRC->DST single-beat at a time:
  `CTRL` (START/IRQ_EN), `SRC`/`DST`/`LEN` (START-snapshotted),
  `STATUS` (BUSY/DONE/ERROR sticky, W1C), `WORDS_DONE`, `VERSION`.
  Bus errors stop the transfer with ERROR sticky; the level IRQ enters
  the INTC as local source 3 -> CPU `irq[7]`.
- **SPI** (`omi_spi_master_axi_lite`, Phase 11): `CTRL` (START/IRQ_EN/
  CPOL/CPHA/LSB_FIRST, sampled at START), `DIV` (sclk period =
  2*DIV clk), `DATA` (TX write / RX read-clears-RX_VALID), `STATUS`
  (BUSY/DONE W1C/RX_VALID/IRQ_PENDING), `VERSION`. One active-low CS,
  8-bit frames; level IRQ (DONE & IRQ_EN) via INTC local source 4 ->
  CPU `irq[8]`.
- **WDT** (`omi_wdt_axi_lite`, Phase 13): `CTRL` (ENABLE/IRQ_EN;
  ENABLE rising edge loads COUNT from LOAD and clears EXPIRED),
  `STATUS` (EXPIRED/IRQ_PENDING; read returns flags then clears
  EXPIRED but the counter stays halted at 0 — same halt idiom as the
  timer), `COUNT` (RO down-counter), `LOAD` (reload value), `KICK`
  (write: reload COUNT from LOAD, clear EXPIRED; works while
  disabled), `VERSION`. Expiry sets EXPIRED, holds COUNT at 0, pulses
  `wdt_reset_o` for one cycle and asserts the level IRQ via INTC
  source 5 -> CPU `irq[9]`. LOAD=0 expires on the first tick after
  enable/kick; a KICK in the final-count cycle suppresses the expiry
  (write-wins priority). The reset pulse is a top-level output pin
  only — it is not wired into the SoC reset tree.
- **INTC** (`omi_intc_axi_lite`, Phase 5; priorities Phase 12): `CTRL`
  (GLOBAL_EN), `ENABLE` (per-source mask), `PENDING` (live sources &
  ENABLE & not-in-service), `VERSION`, `EOI_COUNT` (diagnostic
  rising-edge counter), `CLAIM` at +0x14 (read: highest-priority
  pending & enabled & not-in-service source id+1, 0 if none — ties to
  the lowest index, priority 0 never selected — and marks it
  in-service, dropping its PENDING bit/IRQ line; write: COMPLETE,
  releases the in-service source named by the id; unknown ids are
  no-ops), and `PRIOi` at +0x18.. (per-source priority, 0 at reset).
  CLAIM works regardless of GLOBAL_EN, like PENDING. Level-sensitive gated
  outputs feed CPU `irq[3]` (timer), `irq[4]` (UART RX), `irq[6]`
  (GPIO, Phase 8), `irq[7]` (DMA, Phase 10), `irq[8]` (SPI,
  Phase 11) and `irq[9]` (watchdog, Phase 13). The handler
  (in ROM at `0x2000_0800`, `PROGADDR_IRQ`) identifies sources from the
  PicoRV32 q1 pending mask, clears each source (timer STATUS read /
  UART DATA read), and `retirq`s. Two development catches are encoded in
  the TBs: `LATCHED_IRQ` bits 3/4 must be 0 (level) or a latched UART
  pending re-enters the handler after the source was consumed; and a
  stale loopback RX byte asserts the UART IRQ the moment IRQ_EN is set,
  so firmware drains RX before enabling it.
- **Timer** (`omi_timer_axi_lite`): `CTRL` (ENABLE, IRQ_EN), `STATUS`
  (EXPIRED, IRQ_PENDING; read returns flags then clears EXPIRED),
  `COUNT`, `COMPARE`, `PRESCALE`, `VERSION`. One-shot: COUNT increments
  per tick (every PRESCALE+1 cycles) and halts at COMPARE with EXPIRED
  set. Reading STATUS does **not** restart it — re-arm by writing COMPARE
  or COUNT (a still-enabled timer at COUNT==COMPARE would otherwise
  re-expire one cycle after every read-clear; the peripheral TB caught
  exactly this during development). The timer IRQ now also drives the CPU
  via the INTC (Phase 5); the demo firmware uses both polling (Phase 4
  segment) and interrupt-driven servicing (Phase 5 segment).

Decoder windows must be power-of-two sized and base-aligned to their size;
windows must not overlap (checked in the decoder TB).

## Security model (`omi_sec_ctrl`)

The block is a policy store for the root of trust. Intended boot flow:

1. Power-on reset clears all policy (and LOCK).
2. First-stage boot ROM measures the next stage, writes the measurement
   (`BOOT_HASH_LO/HI`), policy (`SEC_POLICY`), enables secure boot
   (`SECURE_BOOT_EN`), then sets `LOCK` (write-1-to-set).
3. From that point, any write that would change policy/hash/secure-boot
   returns `SLVERR`, changes nothing (writes are atomic), sets
   `VIOLATION_STICKY`, and pulses `lock_violation_o`.
4. `cfg_locked_o` freezes strap overrides elsewhere in the SoC;
   `debug_en_o = debug_en_i & ~LOCK & ~DEBUG_DIS` closes the debug path.

### Resets: POR vs warm reset (the load-bearing detail)

- `por_n` is the **only** reset that clears LOCK/policy/hash and the
  sticky flags. In silicon this flop would be fused or fed exclusively by
  the true POR circuit; here `por_n` is that POR.
- `rst_n` (warm reset) resets only the bus FSMs. If warm reset cleared
  the policy while something else still believed the device was locked,
  a warm-reset attack would silently downgrade the configuration.
  `tb_soc_top` proves lock survives warm reset *through rebooting
  firmware*.

### Register map

| Offset | Name | Access |
|--------|------|--------|
| `0x00` | SEC_CTRL: `[0] LOCK` W1S sticky (POR-only clear), `[1] DEBUG_DIS` W1S sticky, `[2] SECURE_BOOT_EN` RW until locked | see left |
| `0x04` | SEC_POLICY: `[7:0] BOOT_MODE`, `[15:8] KEY_POLICY`, `[23:16] MEDIA_POLICY` | RW until locked |
| `0x08` | SEC_STATUS RO: `[0] LOCKED`, `[1] BOOT_VERIFIED` (input), `[2] TAMPER_STICKY`, `[3] VIOLATION_STICKY` | RO |
| `0x0C` | VERSION = `0x4F4D_4931` ("OMI1") | RO |
| `0x10` | BOOT_HASH_LO | RW until locked |
| `0x14` | BOOT_HASH_HI | RW until locked |
| other / misaligned | `SLVERR` | — |

## CPU integration notes

- Core: vendored PicoRV32 (`third_party/picorv32/`, ISC), used via its
  AXI4-Lite wrapper `picorv32_axi`. Plain RV32I: no MUL/DIV, no compressed
  ISA. IRQs enabled (Phase 5/6) for INTC sources on bits 3 (timer) and 4
  (UART RX) plus ERRLOG bit 5 (bus error): `ENABLE_IRQ_TIMER=0`,
  `MASKED_IRQ=0x7` (core-internal timer/ebreak/buserror permanently masked
  - bit 5 is the monitor, not the core's unaligned-access source),
  `LATCHED_IRQ=0xFFFFFFC7` (bits 3/4/5 level-sensitive). Custom
  instructions used: `maskirq`, `getq`/`setq`, `retirq` (encodings in
  `tools/make_demo_firmware.py`).
- **PicoRV32's AXI adapter does not consume BRESP/RRESP** (the core would
  otherwise never see bus errors). The Phase 6 ERRLOG monitor closes this
  for interrupt-visible errors: SLVERR/DECERR responses latch details and
  raise irq[5]. Caveats: the faulting instruction still completes (the
  IRQ is taken at the next instruction boundary, so this is a deferred
  notification, not a precise trap - a load that errored returns garbage
  data to the core before the handler runs), and if several errors occur
  before the handler reads the log only the latest is latched (COUNT
  keeps the total). Firmware should still readback-verify security writes.
- Stack pointer initializes to the top of SRAM; reset vector is the ROM
  base (`PROGADDR_RESET`, default `0x2000_0000`).

## Known limitations / honest scope

- Single outstanding AXI-Lite transaction per channel (~3–4 cycles per
  channel of forwarding latency). Fine for control registers and a small
  CPU; not a bandwidth fabric.
- SRAM model uses combinational (async) reads → maps to distributed RAM
  or registers in synthesis. A block-RAM version registers the read data
  and adds one R-channel cycle; the slave FSM shape stays the same.
- ROM/SRAM contents are loaded with `$readmemh` (`ROM_INIT_FILE` /
  `SRAM_INIT_FILE`) — the simulation stand-in for mask ROM / FPGA init.
  The bus contract is the production one; only the content source differs.
- DMA is single-beat, single-outstanding (no bursts or overlapping
  read/write pairs) and launched from the register snapshot taken at
  START. SPI is single-CS, fixed 8-bit frames, no FIFO (one frame in
  flight; DATA/START while BUSY -> SLVERR). GPIO has no
  glitch filtering beyond the 2-flop synchronizer (single-cycle input
  pulses may or may not be captured) and rising-edge-only IRQ capture.
  INTC priorities are static per-source values (no per-context
  threshold or preemption registers) and EOI is diagnostic only. Serial RX framing errors are pulsed out of
  `omi_uart_rx` but not yet recorded in a UART status register. Bus
  traps are precise for data accesses; instruction-fetch faults are
  logged/raised but complete with word 0 (see Phase 9 bullet).
- Simulation-verified with Icarus Verilog (`-g2012`); Yosys frontend
  elaboration is clean (no latches). No timing sign-off, CDC, or formal
  protocol proofs are claimed.

## Next steps (suggested Phase 14+)

1. Fetch-precise bus errors (today data faults trap precisely; fetch
   faults complete with word 0; the native core interface cannot
   distinguish fetch from data reads without core changes) and/or an
   exception entry that can skip/emulate the faulting load.
2. AXI protocol formal checks (SVA) or a cocotb randomized bus test.
3. Block-RAM SRAM variant and a synthesis/timing pass with a full
   Yosys/ABC or vendor flow.

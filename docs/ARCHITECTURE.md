# OMI SoC architecture

OMI is a small RISC-V SoC built in verified phases:

| Phase | Deliverable | Verification |
|-------|-------------|--------------|
| 1 | AXI4-Lite address decoder + 1-master/N-slave interconnect + SRAM slave | `tb/tb_addr_decoder.v` (17 checks), `tb/tb_axi_lite_interconnect.v` (58 checks) |
| 2 | Lockable security register block (`omi_sec_ctrl`) | `tb/tb_sec_ctrl.v` (59 checks) |
| 3 | Top level: PicoRV32 CPU + bus + security block, demo firmware | `tb/tb_soc_top.v` (end-to-end, see Phase 5 row) |
| 4 | Boot ROM slave + UART + timer; top level grown to 5 slaves, ROM boot flow | `tb/tb_phase4_peripherals.v` (41 checks), `tb/tb_soc_top.v` (18 end-to-end checks across cold/warm/POR boots) |
| 5 | Interrupt controller (INTC) + PicoRV32 IRQ path; handler in ROM | `tb/tb_intc.v` (25 checks), `tb/tb_soc_top.v` (21 end-to-end checks across cold/warm/POR boots) |
| 6 | Bus error monitor (ERRLOG snoop) → CPU IRQ bit 5 | `tb/tb_bus_err_mon.v` (26 checks), `tb/tb_soc_top.v` (21 end-to-end checks; deliberate locked write serviced via IRQ) |
| 7 | Bit-level UART TX/RX (8N1, 16x oversampling) behind the byte interface | `tb/tb_uart_serial.v` (28 checks), `tb/tb_soc_top.v` (21 checks; SERIAL loopback TX->RX) |
| 8 | GPIO slave (8 pins, edge IRQ via INTC bit 6) | `tb/tb_gpio.v` (44 checks), `tb/tb_soc_top.v` (21 checks; GPIO pin loopback) |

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

## Address map (v0.5)

| Address | Size | Slave |
|---------|------|-------|
| `0x0000_0000` | `SRAM_DEPTH*4` (default 32 KiB) | SRAM (execute + data) |
| `0x1000_0000` | 4 KiB window | SEC_CTRL (regs at `0x00..0x17`) |
| `0x1000_1000` | 4 KiB window | UART (byte interface, §Phase 4 peripherals) |
| `0x1000_2000` | 4 KiB window | TIMER (one-shot counter) |
| `0x1000_3000` | 4 KiB window | INTC (interrupt controller, Phase 5) |
| `0x1000_4000` | 4 KiB window | ERRLOG (bus error monitor, Phase 6) |
| `0x1000_5000` | 4 KiB window | GPIO (8 pins + edge IRQ, Phase 8) |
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
  port; on BRESP/RRESP != OKAY it latches {addr, data, resp, is_write},
  increments a count, and asserts CPU `irq[5]` (level, while ERR_STATUS
  sticky & CTRL.IRQ_EN). Reading ERR_STATUS returns the flags then
  clears the sticky (ADDR/DATA/COUNT persist; latest error wins). This
  closes the hole that PicoRV32's AXI adapter ignores error responses:
  e.g. the demo's post-lock SEC_POLICY store is now serviced by the
  handler (mailbox[8..10]) instead of only being caught by readback.
  The read-clear is guarded by the pre-edge sticky value so an error
  landing on the STATUS-read handshake edge is not lost.
- **GPIO** (`omi_gpio_axi_lite`, Phase 8): `DATA` (output latch; reads
  mux latch-vs-pin by DIR), `DIR` (1=output), `INT_EN`, `INT_STATUS`
  (rising-edge capture on the 2-flop-synchronised pins, write-1-to-clear;
  capture is INT_EN-independent, `irq_o` is the masked OR), `VERSION`.
  Pins `gpio_o`/`gpio_i`/`gpio_oe_o` at top level; the level IRQ enters
  the INTC and reaches the CPU as `irq[6]` (handler W1C-clears it,
  mailbox[11]).
- **INTC** (`omi_intc_axi_lite`, Phase 5): `CTRL` (GLOBAL_EN), `ENABLE`
  (per-source mask), `PENDING` (live sources & ENABLE), `VERSION`,
  `EOI_COUNT` (diagnostic rising-edge counter). Level-sensitive gated
  outputs feed CPU `irq[3]` (timer), `irq[4]` (UART RX) and `irq[6]`
  (GPIO, Phase 8). The handler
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
- No DMA yet — additional slaves on the same interconnect. GPIO has no
  glitch filtering beyond the 2-flop synchronizer (single-cycle input
  pulses may or may not be captured) and rising-edge-only IRQ capture.
  INTC
  has no priorities (handler checks q1 bits in fixed order) and EOI is
  diagnostic only. Serial RX framing errors are pulsed out of
  `omi_uart_rx` but not yet recorded in a UART status register.
- Simulation-verified with Icarus Verilog (`-g2012`); Yosys frontend
  elaboration is clean (no latches). No timing sign-off, CDC, or formal
  protocol proofs are claimed.

## Next steps (suggested Phase 9+)

1. Precise bus-error handling: replace/extend the PicoRV32 AXI adapter
   so an erroring load's result is suppressed and the faulting PC is
   exact (today irq[5] is a deferred, latest-wins notification).
3. INTC priorities/claim-complete semantics if source count grows.
4. AXI protocol formal checks (SVA) or a cocotb randomized bus test.
5. Block-RAM SRAM variant and a synthesis/timing pass with a full
   Yosys/ABC or vendor flow.

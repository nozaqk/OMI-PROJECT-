# OMI SoC architecture

OMI is a small RISC-V SoC built in verified phases:

| Phase | Deliverable | Verification |
|-------|-------------|--------------|
| 1 | AXI4-Lite address decoder + 1-master/N-slave interconnect + SRAM slave | `tb/tb_addr_decoder.v` (17 checks), `tb/tb_axi_lite_interconnect.v` (58 checks) |
| 2 | Lockable security register block (`omi_sec_ctrl`) | `tb/tb_sec_ctrl.v` (59 checks) |
| 3 | Top level: PicoRV32 CPU + bus + security block, demo firmware | `tb/tb_soc_top.v` (end-to-end, see Phase 5 row) |
| 4 | Boot ROM slave + UART + timer; top level grown to 5 slaves, ROM boot flow | `tb/tb_phase4_peripherals.v` (41 checks), `tb/tb_soc_top.v` (18 end-to-end checks across cold/warm/POR boots) |
| 5 | Interrupt controller (INTC) + PicoRV32 IRQ path; handler in ROM | `tb/tb_intc.v` (25 checks), `tb/tb_soc_top.v` (21 end-to-end checks across cold/warm/POR boots) |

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

## Address map (v0.3)

| Address | Size | Slave |
|---------|------|-------|
| `0x0000_0000` | `SRAM_DEPTH*4` (default 32 KiB) | SRAM (execute + data) |
| `0x1000_0000` | 4 KiB window | SEC_CTRL (regs at `0x00..0x17`) |
| `0x1000_1000` | 4 KiB window | UART (byte interface, §Phase 4 peripherals) |
| `0x1000_2000` | 4 KiB window | TIMER (one-shot counter) |
| `0x1000_3000` | 4 KiB window | INTC (interrupt controller, Phase 5) |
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

- **UART** (`omi_uart_axi_lite`): `DATA` (W=TX byte when ready else
  SLVERR, R=RX byte when valid else SLVERR), `STATUS` (TX_READY |
  RX_VALID | OVERRUN), `BAUD_DIV`, `VERSION`. FIFO-less: TX_READY low for
  `TX_BUSY_CYCLES` per byte; a downstream bit-level transmitter consumes
  `uart_tx_data_o`/`uart_tx_valid_o`. `LOOPBACK=1` strap (top-level
  default) feeds TX into RX for bring-up self-test.
- **INTC** (`omi_intc_axi_lite`, Phase 5): `CTRL` (GLOBAL_EN), `ENABLE`
  (per-source mask), `PENDING` (live sources & ENABLE), `VERSION`,
  `EOI_COUNT` (diagnostic rising-edge counter). Level-sensitive gated
  outputs feed CPU `irq[3]` (timer) and `irq[4]` (UART RX). The handler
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
  ISA. IRQs enabled (Phase 5) for INTC sources on bits 3 (timer) and 4
  (UART RX): `ENABLE_IRQ_TIMER=0`, `MASKED_IRQ=0x7` (core-internal
  timer/ebreak/buserror permanently masked), `LATCHED_IRQ=0xFFFFFFE7`
  (bits 3/4 level-sensitive). Custom instructions used: `maskirq`,
  `getq`/`setq`, `retirq` (encodings in `tools/make_demo_firmware.py`).
- **The PicoRV32 AXI adapter does not consume BRESP/RRESP.** Bus errors
  therefore do not trap the core; a store to a locked register or to an
  unmapped address silently "succeeds" from the core's point of view.
  Firmware must verify security-relevant writes by reading back — the
  demo firmware in `tb/firmware/` does exactly this, and the SoC TB
  checks the readbacks. (Fixing this properly means an adapter that
  converts SLVERR/DECERR into a trap; listed under Next steps.)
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
- UART is a register/byte interface (downstream bit-level TX/RX not yet
  implemented); no GPIO or DMA yet — additional slaves on the same
  interconnect. INTC has no priorities (handler checks q1 bits in fixed
  order) and EOI is diagnostic only.
- Simulation-verified with Icarus Verilog (`-g2012`); Yosys frontend
  elaboration is clean (no latches). No timing sign-off, CDC, or formal
  protocol proofs are claimed.

## Next steps (suggested Phase 6+)

1. Error-aware CPU adapter: turn DECERR/SLVERR into a core trap (or write
   the built-in buserror IRQ path), or add a bus-error status register
   the firmware polls after security writes.
2. Bit-level UART TX/RX (16x oversampling serial) behind the Phase 4
   byte interface; GPIO slave.
3. INTC priorities/claim-complete semantics if source count grows.
4. AXI protocol formal checks (SVA) or a cocotb randomized bus test.
5. Block-RAM SRAM variant and a synthesis/timing pass with a full
   Yosys/ABC or vendor flow.

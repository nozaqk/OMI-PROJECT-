# OMI SoC architecture

OMI is a small RISC-V SoC built in three verified phases:

| Phase | Deliverable | Verification |
|-------|-------------|--------------|
| 1 | AXI4-Lite address decoder + 1-master/N-slave interconnect + SRAM slave | `tb/tb_addr_decoder.v` (17 checks), `tb/tb_axi_lite_interconnect.v` (58 checks) |
| 2 | Lockable security register block (`omi_sec_ctrl`) | `tb/tb_sec_ctrl.v` (59 checks) |
| 3 | Top level: PicoRV32 CPU + bus + security block, demo firmware | `tb/tb_soc_top.v` (13 end-to-end checks across cold/warm/POR boots) |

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

## Address map (v0.1)

| Address | Size | Slave |
|---------|------|-------|
| `0x0000_0000` | `SRAM_DEPTH*4` (default 32 KiB) | SRAM (execute + data) |
| `0x1000_0000` | 4 KiB window | SEC_CTRL (regs at `0x00..0x17`) |
| anything else | — | DECERR |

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
  ISA, no interrupts in v0.1 (all tied off in `omi_soc_top`).
- **The PicoRV32 AXI adapter does not consume BRESP/RRESP.** Bus errors
  therefore do not trap the core; a store to a locked register or to an
  unmapped address silently "succeeds" from the core's point of view.
  Firmware must verify security-relevant writes by reading back — the
  demo firmware in `tb/firmware/` does exactly this, and the SoC TB
  checks the readbacks. (Fixing this properly means an adapter that
  converts SLVERR/DECERR into a trap; listed under Next steps.)
- Stack pointer initializes to the top of SRAM; reset vector is `0x0`.

## Known limitations / honest scope

- Single outstanding AXI-Lite transaction per channel (~3–4 cycles per
  channel of forwarding latency). Fine for control registers and a small
  CPU; not a bandwidth fabric.
- SRAM model uses combinational (async) reads → maps to distributed RAM
  or registers in synthesis. A block-RAM version registers the read data
  and adds one R-channel cycle; the slave FSM shape stays the same.
- `SRAM_INIT_FILE` `$readmemh` is a simulation/FPGA bring-up convenience.
  Production boot needs a mask ROM/OTP boot block in front of the CPU;
  the bus contract for that ROM is the same slave interface.
- No interrupt controller, timer, UART, GPIO, or DMA yet — those are
  additional slaves on the same interconnect (Phase 4 candidates).
- Simulation-verified with Icarus Verilog (`-g2012`); Yosys frontend
  elaboration is clean (no latches). No timing sign-off, CDC, or formal
  protocol proofs are claimed.

## Next steps (suggested Phase 4+)

1. Mask-ROM boot block + ROM slave; move demo firmware flow into ROM.
2. Error-aware CPU adapter: turn DECERR/SLVERR into a core trap, or add a
   bus-error status register the firmware polls after security writes.
3. UART/GPIO/timer slaves + a simple interrupt controller (PicoRV32 IRQ).
4. AXI protocol formal checks (SVA) or a cocotb randomized bus test.
5. Block-RAM SRAM variant and a synthesis/timing pass with a full
   Yosys/ABC or vendor flow.

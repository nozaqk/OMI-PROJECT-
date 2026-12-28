# OMI SoC v2 Roadmap: RV64 Application Processor (CVA6 + Ara)

Status: **planning only.** The current v1 design (RV32I PicoRV32 SoC,
`rtl/`, `omi_soc_top`) stays as the manufacturable baseline on the Sky130
path. Nothing in this document changes v1 RTL.

## 1. Goals

- Run Linux-class software: RV64GC, MMU with virtual memory, a D-extension FPU.
- Add vector compute (RVV 1.0) for heavy numeric workloads.
- Keep the AXI bus architecture and the OMI security block (lock, debug
  gating, measured boot) in the design.
- Target **GNU Octave** for numeric work. MATLAB does not run on RISC-V
  (MathWorks ships it for x86-64 and ARM64 only), and it is not a
  requirement for this project.

## 2. Core selection

| Option | RV64GC | Sv39 MMU | FPU (D) | Vector | Notes |
|---|---|---|---|---|---|
| **CVA6 (Ariane)** | yes | yes (I/D TLB, PTW) | yes | no (add Ara) | Open source, Linux-capable, AXI4 master. **Recommended.** |
| Rocket (Chipyard) | yes | yes | yes | via Saturn/Hwacha | Chisel toolchain; larger ecosystem change. |
| BOOM | yes | yes | yes | no | Out-of-order, much larger. Overkill for v2. |

**Recommendation:** CVA6 for the scalar core with its MMU and FPU, plus
**Ara** as the RVV 1.0 vector coprocessor on CVA6's accelerator port.

The MMU is part of the core (CVA6 provides I/D TLBs and a page-table
walker). It is not a separate block to design.

## 3. Bus and interface changes

- **CVA6 → AXI4** (bursts, IDs). Our fabric is AXI4-Lite today. Add an
  AXI4 crossbar in front of memory, and keep AXI4-Lite bridges for the
  existing peripherals (UART, GPIO, SPI, timer, watchdog, INTC, SEC, DMA).
- **Wishbone is not used.** The AXI path stays.
- **DMA and arbiter** need AXI4 burst support or a bridge. The current
  arbiter is AXI4-Lite only.
- **Interrupts:** replace the custom INTC and timer with the standard PLIC
  and CLINT so Linux drivers work without changes to the kernel core.
- **Debug:** connect the SEC block's `debug_en_o` to CVA6's debug module
  (JTAG / Debug Module). The lock must keep protecting the debug path.

## 4. Security block (must stay intact)

v1 facts (verified in `rtl/phase2/omi_sec_ctrl.v`):
- Lock, policy, and debug-disable registers work as designed.
- `boot_hash` is a **64-bit register that software writes** before LOCK.
  There is **no hashing or signature hardware** in v1.

For v2 to deliver real measured boot, add:
1. A hardware hash engine, at least SHA-256 (256-bit measurement).
2. A boot ROM that measures the next stage into a measurement register
   before handing off.
3. Signature verification of boot images (for example Ed25519 or ECDSA),
   with the public key held in OTP or ROM.
4. Keep the existing lock semantics: measurements and policy freeze at LOCK.

The 64-bit `boot_hash` field should be widened to the hash width.

## 5. Memory

- v1 has 32 KiB SRAM and 16 KiB ROM. These are boot and scratch memory
  only.
- Linux needs **external DRAM**: a DRAM controller plus PHY. The PHY is
  process- and board-specific, so it is the largest integration item.
- CVA6 has L1 I and D caches. An L2 is optional and adds area.

## 6. Estimated impact (order of magnitude, **not measured**)

| Metric | v1 (RV32I) | v2 (CVA6 + Ara) | Confidence |
|---|---|---|---|
| Core logic | small (tens of kGE class) | several hundred kGE for CVA6 with caches, FPU, MMU | low |
| Vector unit | none | comparable to or larger than CVA6, depending on lanes and VLEN | low |
| Power | baseline | several times v1 at the same clock; vector and FPU dominate | low |
| Memory | 48 KiB on-chip | adds DRAM controller and PHY, caches | medium |
| Fit on Sky130 | yes (after OpenLane run) | unlikely at a useful clock; FPGA first | medium |

Replace these with real numbers from the v2 synthesis runs. The v1
reduced-depth OpenLane run gives the logic baseline to compare against.

## 7. Software stack changes

- **Toolchain:** `riscv64-unknown-linux-gnu` GCC or LLVM with `rv64gcv`.
  Use RVV intrinsics or autovectorization.
- **Boot chain:** boot ROM (measured) → OpenSBI (M-mode) → U-Boot or direct
  kernel boot. Each stage verified by the new hash and signature hardware.
- **Kernel:** RV64 Linux with Sv39. Drivers for the PLIC, CLINT, UART,
  GPIO, SPI, DMA, watchdog, and the SEC block.
- **Device tree:** describes the memory map, interrupts, and peripherals.
- **Userspace:** Buildroot or Debian. **GNU Octave** replaces MATLAB.
- **Firmware:** the bare-metal `tb/firmware` tests stay for bring-up and
  regression.

## 8. Phased plan

1. **Simulation: CVA6 standalone.** Integrate CVA6 with an AXI4 adapter
   behind our fabric. Run riscv-tests in simulation.
2. **MMU and Linux in simulation.** Verify Sv39 translation, then boot
   Linux in Verilator or QEMU-compared simulation.
3. **Ara.** Attach the vector coprocessor and run RVV tests.
4. **Security v2.** Hash engine, measured boot ROM, signature verification.
5. **DRAM.** Controller and PHY for the target board.
6. **FPGA prototype.** Bring up on an FPGA board.
7. **ASIC.** Revisit Sky130 or another node once the FPGA numbers exist.

Each phase gets its own CI workflow (simulation, then synthesis).

## 9. Risks

- **Area and power** may exceed what a small open-source flow can
  implement at useful clocks. Measure early.
- **Ara maturity:** check its current RVV coverage before committing.
- **DRAM PHY** is the schedule risk. Choose an FPGA board that provides
  a hard memory controller first.
- **Security:** the v1 `boot_hash` is not a measurement. Do not describe
  v1 as having measured boot.

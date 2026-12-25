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

Design rationale, address map, and limitations: see
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## Quick start

```sh
make all          # all four self-checking simulations (Icarus Verilog)
make sim-dec      # Phase 1 decoder only
make sim-ic       # Phase 1 interconnect + SRAM
make sim-sec      # Phase 2 security block
make sim-soc      # Phase 3 full SoC boot + lock + warm-reset/POR tests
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
third_party/picorv32/                      vendored PicoRV32 core (ISC)
tb/          tb_addr_decoder.v  tb_axi_lite_interconnect.v
             tb_sec_ctrl.v     tb_soc_top.v
             firmware/         demo firmware (.hex + generated .s listing)
tools/       make_demo_firmware.py         tiny RV32I assembler for the demo
docs/        ARCHITECTURE.md
```

## Address map (v0.1)

| Address | Peripheral |
|---------|------------|
| `0x0000_0000` | SRAM (default 32 KiB), reset vector at `0x0` |
| `0x1000_0000` | SEC_CTRL security register block |
| other | DECERR |

## Status

All phases simulate green (Icarus Verilog, `-g2012`). Known v0.1 limits
(single outstanding transaction, PicoRV32 adapter ignores bus error
responses so firmware must readback-verify, `$readmemh` boot image
instead of a ROM block) are documented in `docs/ARCHITECTURE.md`
along with suggested Phase 4 work.

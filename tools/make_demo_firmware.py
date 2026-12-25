#!/usr/bin/env python3
"""Mini RV32I assembler for the OMI demo firmware (Phase 3 app + Phase 4 boot).

Encodes lui/addi/andi/lw/sw/beq/bne/jal/jalr with canonical RISC-V encodings
and a two-pass label resolver.  Regenerate the images with:

    python3 tools/make_demo_firmware.py

Outputs (under tb/firmware/):
    soc_demo.hex    application image (loaded at SRAM 0x0 by the boot ROM,
                    or directly via SRAM_INIT_FILE in a Phase-3-style TB)
    soc_demo.s      application listing
    boot_rom.hex    full ROM image: boot code at ROM offset 0x0, padded to
                    0x1000, application image at ROM offset 0x1000
    boot_rom.s      boot-code listing

Boot flow: core resets into the ROM at 0x2000_0000; boot code copies the
application image from ROM+0x1000 to SRAM 0x0 and jumps to SRAM entry 0.
The application then programs/locks SEC_CTRL, exercises UART loopback and
the timer, and writes results to the SRAM mailbox at 0x2000:
  [0]=policy [1]=sec_ctrl [2]=hash_lo [3]=magic [4]=timer_status [5]=uart_rx
"""
import os

REPO = os.path.join(os.path.dirname(__file__), "..")
FW_DIR = os.path.join(REPO, "tb", "firmware")
MASK32 = 0xFFFFFFFF

ROM_BASE = 0x2000_0000
APP_ROM_OFF = 0x1000           # application image offset inside the ROM
UART_BASE = 0x1000_1000
TIMER_BASE = 0x1000_2000
SEC_BASE = 0x1000_0000


class Asm:
    """Tiny two-pass assembler: emit instructions, labels, resolve branches."""

    def __init__(self):
        self.items = []        # ('word', w, text) | ('label', name) |
                               # ('beq'|'bne', rs1, rs2, label, text) |
                               # ('jal', rd, label, text)

    # -- fixed encodings -------------------------------------------------
    def _w(self, word, text):
        self.items.append(("word", word, text))

    def lui(self, rd, imm20):
        self._w(((imm20 & 0xFFFFF) << 12) | (rd << 7) | 0x37,
                f"lui x{rd}, 0x{imm20 & 0xFFFFF:05x}")

    def addi(self, rd, rs1, imm12):
        self._w(((imm12 & 0xFFF) << 20) | (rs1 << 15) | (rd << 7) | 0x13,
                f"addi x{rd}, x{rs1}, {imm12}")

    def andi(self, rd, rs1, imm12):
        self._w(((imm12 & 0xFFF) << 20) | (rs1 << 15) | (7 << 12) | (rd << 7) | 0x13,
                f"andi x{rd}, x{rs1}, {imm12}")

    def lw(self, rd, rs1, imm12):
        self._w(((imm12 & 0xFFF) << 20) | (rs1 << 15) | (2 << 12) | (rd << 7) | 0x03,
                f"lw x{rd}, {imm12}(x{rs1})")

    def sw(self, rs2, rs1, imm12):
        imm = imm12 & 0xFFF
        self._w((((imm >> 5) & 0x7F) << 25) | (rs2 << 20) | (rs1 << 15)
                | (2 << 12) | ((imm & 0x1F) << 7) | 0x23,
                f"sw x{rs2}, {imm12}(x{rs1})")

    def jalr(self, rd, rs1, imm12):
        self._w(((imm12 & 0xFFF) << 20) | (rs1 << 15) | (rd << 7) | 0x67,
                f"jalr x{rd}, {imm12}(x{rs1})")

    def li(self, rd, val):
        """Standard lui/addi expansion."""
        val &= MASK32
        hi = ((val + 0x800) >> 12) & 0xFFFFF
        diff = (val - ((hi << 12) & MASK32)) & MASK32
        lo = diff - (1 << 32) if diff >= 0x80000000 else diff
        self.lui(rd, hi)
        if lo != 0:
            self.addi(rd, rd, lo)

    # -- symbolic items --------------------------------------------------
    def label(self, name):
        self.items.append(("label", name))

    def beq(self, rs1, rs2, target, text=""):
        self.items.append(("beq", rs1, rs2, target, text or f"beq x{rs1}, x{rs2}, {target}"))

    def bne(self, rs1, rs2, target, text=""):
        self.items.append(("bne", rs1, rs2, target, text or f"bne x{rs1}, x{rs2}, {target}"))

    def jal(self, rd, target, text=""):
        self.items.append(("jal", rd, target, text or f"jal x{rd}, {target}"))

    # -- resolution ------------------------------------------------------
    def assemble(self):
        labels = {}
        pc = 0
        for it in self.items:
            if it[0] == "label":
                labels[it[1]] = pc
            else:
                pc += 4
        words = []
        listing = []
        pc = 0

        def emit(word, text):
            words.append(word)
            listing.append((pc, word, text))

        for it in self.items:
            if it[0] == "label":
                continue
            if it[0] == "word":
                emit(it[1], it[2])
            elif it[0] in ("beq", "bne"):
                _, rs1, rs2, target, text = it
                imm = labels[target] - pc
                assert -4096 <= imm < 4096 and imm % 2 == 0, f"branch range: {target}"
                i = imm & 0x1FFF
                funct3 = 0 if it[0] == "beq" else 1
                word = (
                    (((i >> 12) & 0x1) << 31) | (((i >> 5) & 0x3F) << 25)
                    | (rs2 << 20) | (rs1 << 15) | (funct3 << 12)
                    | (((i >> 1) & 0xF) << 8) | (((i >> 11) & 0x1) << 7) | 0x63
                )
                emit(word, text)
            elif it[0] == "jal":
                _, rd, target, text = it
                imm = labels[target] - pc
                assert -1048576 <= imm < 1048576 and imm % 2 == 0, f"jal range: {target}"
                i = imm & 0x1FFFFF
                word = (
                    (((i >> 20) & 0x1) << 31) | (((i >> 1) & 0x3FF) << 21)
                    | (((i >> 11) & 0x1) << 20) | (((i >> 12) & 0xFF) << 12)
                    | (rd << 7) | 0x6F
                )
                emit(word, text)
            pc += 4
        return words, listing


def build_app():
    a = Asm()
    a.li(1, SEC_BASE)                                        # x1 = SEC_CTRL
    a.li(2, 0x0000_02A5)
    a.sw(2, 1, 4)                                            # SEC_POLICY
    a.li(2, 0xDEAD_BEEF)
    a.sw(2, 1, 16)                                           # BOOT_HASH_LO
    a.li(2, 0xCAFE_F00D)
    a.sw(2, 1, 20)                                           # BOOT_HASH_HI
    a.li(2, 0x0000_0007)
    a.sw(2, 1, 0)                                            # LOCK|DEBUG_DIS|SECURE_BOOT_EN
    a.li(2, 0xFFFF_FFFF)
    a.sw(2, 1, 4)                                            # attack (rejected)
    a.lw(3, 1, 4)                                            # POLICY readback
    a.li(4, 0x0000_2000)                                     # x4 = mailbox
    a.sw(3, 4, 0)                                            # mb[0] policy
    a.lw(3, 1, 0)                                            # SEC_CTRL readback
    a.sw(3, 4, 4)                                            # mb[1] sec_ctrl
    a.lw(3, 1, 16)                                           # HASH_LO readback
    a.sw(3, 4, 8)                                            # mb[2] hash_lo

    a.li(6, UART_BASE)                                       # x6 = UART
    # send 'O', wait TX ready, read back looped byte -> mb[5]
    a.li(2, 0x4F)                                            # 'O'
    a.label("uart_poll_o1")
    a.lw(8, 6, 4)
    a.andi(8, 8, 1)
    a.beq(8, 0, "uart_poll_o1")
    a.sw(2, 6, 0)                                            # DATA <- 'O'
    a.label("uart_poll_o2")
    a.lw(8, 6, 4)
    a.andi(8, 8, 1)
    a.beq(8, 0, "uart_poll_o2")
    a.lw(3, 6, 0)                                            # DATA read (loopback)
    a.sw(3, 4, 20)                                           # mb[5] = uart_rx

    for ch, name in ((0x4D, "m"), (0x49, "i")):              # 'M', 'I' (no readback)
        a.li(2, ch)
        a.label(f"uart_poll_{name}")
        a.lw(8, 6, 4)
        a.andi(8, 8, 1)
        a.beq(8, 0, f"uart_poll_{name}")
        a.sw(2, 6, 0)

    a.li(7, TIMER_BASE)                                      # x7 = TIMER
    a.li(2, 120)
    a.sw(2, 7, 12)                                           # COMPARE=120 (clears expired)
    a.li(2, 3)
    a.sw(2, 7, 0)                                            # CTRL = enable|irq_en
    a.label("timer_poll")
    a.lw(8, 7, 4)
    a.sw(8, 4, 16)                                           # mb[4] = status (expired=1)
    a.andi(8, 8, 1)
    a.beq(8, 0, "timer_poll")

    a.li(2, 0x0A)                                            # '\n'
    a.label("uart_poll_nl")
    a.lw(8, 6, 4)
    a.andi(8, 8, 1)
    a.beq(8, 0, "uart_poll_nl")
    a.sw(2, 6, 0)

    a.li(2, 0x4F4D_494F)                                     # "OMIO"
    a.sw(2, 4, 12)                                           # mb[3] = magic (last!)
    a.label("hang")
    a.jal(0, "hang")
    return a.assemble()


def build_boot(app_words):
    a = Asm()
    src = ROM_BASE + APP_ROM_OFF
    end = src + len(app_words) * 4
    a.li(1, src)                                             # x1 = src ptr
    a.li(2, 0x0000_0000)                                     # x2 = dst (SRAM 0)
    a.li(3, end)                                             # x3 = end ptr
    a.label("copy")
    a.lw(4, 1, 0)
    a.sw(4, 2, 0)
    a.addi(1, 1, 4)
    a.addi(2, 2, 4)
    a.bne(1, 3, "copy")
    a.li(5, 0x0000_0000)                                     # x5 = SRAM entry
    a.jalr(0, 5, 0)                                          # jump to app @ SRAM 0
    return a.assemble()


def write_hex(path, words):
    with open(path, "w") as f:
        for w in words:
            f.write(f"{w:08x}\n")


def write_listing(path, header, listing):
    with open(path, "w") as f:
        f.write(header)
        for pc, w, text in listing:
            f.write(f"{pc:04x}:  {w:08x}  {text}\n")


def main():
    os.makedirs(FW_DIR, exist_ok=True)
    app_words, app_listing = build_app()
    boot_words, boot_listing = build_boot(app_words)

    write_hex(os.path.join(FW_DIR, "soc_demo.hex"), app_words)
    write_listing(os.path.join(FW_DIR, "soc_demo.s"),
                  "# soc_demo.s - generated by tools/make_demo_firmware.py; do not edit\n"
                  "# Application image (runs from SRAM 0x0, copied there by boot ROM).\n",
                  app_listing)

    rom_words = list(boot_words)
    rom_words += [0] * (APP_ROM_OFF // 4 - len(rom_words))  # pad to app offset
    assert len(rom_words) == APP_ROM_OFF // 4
    rom_words += app_words
    write_hex(os.path.join(FW_DIR, "boot_rom.hex"), rom_words)
    write_listing(os.path.join(FW_DIR, "boot_rom.s"),
                  "# boot_rom.s - generated by tools/make_demo_firmware.py; do not edit\n"
                  "# Boot ROM at 0x2000_0000: copy app ROM+0x1000 -> SRAM 0, jump to 0.\n",
                  boot_listing)

    print(f"app: {len(app_words)} words ({len(app_words)*4} bytes)")
    print(f"boot: {len(boot_words)} words; ROM image: {len(rom_words)} words")
    print("expected mailbox: [0]=0x2A5 [1]=0x7 [2]=0xDEADBEEF [3]=0x4F4D494F "
          "[4]=timer_status(expired=1) [5]=0x4F ('O' loopback)")
    print("expected UART TX stream: 'O' 'M' 'I' '\\n'")


if __name__ == "__main__":
    main()

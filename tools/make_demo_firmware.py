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
INTC_BASE = 0x1000_3000
ERRLOG_BASE = 0x1000_4000
GPIO_BASE = 0x1000_5000
DMA_BASE = 0x1000_6000
SPI_BASE = 0x1000_7000
WDT_BASE = 0x1000_8000
HANDLER_ROM_OFF = 0x800        # IRQ handler offset inside the ROM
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

    # PicoRV32 custom0 IRQ instructions (opcode 0x0B; f7 selects the op,
    # canonical f3 values per upstream firmware/custom_ops.S)
    def getq(self, rd, q):
        self._w(((q & 3) << 15) | (0b100 << 12) | (rd << 7) | 0x0B,
                f"getq x{rd}, q{q}")

    def setq(self, q, rs):
        self._w((1 << 25) | (rs << 15) | (0b010 << 12) | ((q & 3) << 7) | 0x0B,
                f"setq q{q}, x{rs}")

    def retirq(self):
        self._w((2 << 25) | 0x0B, "retirq")

    def maskirq(self, rd, rs):
        self._w((3 << 25) | (rs << 15) | (0b110 << 12) | (rd << 7) | 0x0B,
                f"maskirq x{rd}, x{rs}")

    def waitirq(self, rd):
        self._w((4 << 25) | (0b100 << 12) | (rd << 7) | 0x0B,
                f"waitirq x{rd}")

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
    a.li(2, 1)
    a.sw(2, 6, 8)                                            # BAUD_DIV=1 (16x tick = 1 clk; Phase 7 serial)
    # send 'O', wait TX ready, wait RX valid (serial loopback), read byte -> mb[5]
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
    a.label("uart_poll_rx")
    a.lw(8, 6, 4)
    a.andi(8, 8, 2)                                          # RX_VALID (serial byte received)
    a.beq(8, 0, "uart_poll_rx")
    a.lw(3, 6, 0)                                            # DATA read (serial loopback)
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

    # ---- interrupt test (Phase 5): INTC + CPU IRQ (timer bit3, uart bit4)
    a.li(9, INTC_BASE)                                       # x9 = INTC
    a.li(2, 63)
    a.sw(2, 9, 4)                                            # INTC ENABLE = timer|uart|gpio|dma|spi|wdt
    a.li(2, 1)
    a.sw(2, 9, 24)                                           # PRIO0 timer=1
    a.li(2, 2)
    a.sw(2, 9, 28)                                           # PRIO1 uart=2
    a.li(2, 3)
    a.sw(2, 9, 32)                                           # PRIO2 gpio=3
    a.li(2, 4)
    a.sw(2, 9, 36)                                           # PRIO3 dma=4
    a.li(2, 5)
    a.sw(2, 9, 40)                                           # PRIO4 spi=5
    a.li(2, 6)
    a.sw(2, 9, 44)                                           # PRIO5 wdt=6
    a.li(2, 1)
    a.sw(2, 9, 0)                                            # INTC CTRL global on
    a.li(2, 0xFFFFFC03)   # unmask CPU bits 2,3,4,6,7,8,9 (buserr, timer, uart, gpio, dma, spi, wdt)
    a.maskirq(0, 2)                                          # CPU unmask bits 2,3,4,6,7,8
    a.lw(8, 6, 0)                                            # drain stale loopback RX (e.g. 'M')
    a.li(2, 1)
    a.sw(2, 6, 16)                                           # UART CTRL irq_en=1
    a.li(10, ERRLOG_BASE)                                    # x10 = ERRLOG
    a.lw(8, 10, 0)                                           # drain sticky from the early attack
    a.li(2, 1)
    a.sw(2, 10, 16)                                          # ERRLOG CTRL irq_en=1
    a.li(2, 0xFFFF_FFFF)
    a.sw(2, 1, 4)                                            # deliberate locked POLICY write -> SLVERR -> precise IRQ2
    a.label("irq_poll_e")
    a.lw(8, 4, 32)
    a.beq(8, 0, "irq_poll_e")                                # mb[8] = handler-written error status
    a.li(2, 80)
    a.sw(2, 7, 12)                                           # TIMER COMPARE=80 (re-arm)
    a.sw(0, 7, 8)                                            # TIMER COUNT=0
    a.li(2, 3)
    a.sw(2, 7, 0)                                            # TIMER enable|irq_en
    a.label("irq_poll_t")
    a.lw(8, 4, 24)
    a.beq(8, 0, "irq_poll_t")                                # mb[6] = handler-written timer status
    a.li(2, 0x55)                                            # 'U'
    a.label("uart_poll_u")
    a.lw(8, 6, 4)
    a.andi(8, 8, 1)
    a.beq(8, 0, "uart_poll_u")
    a.sw(2, 6, 0)                                            # loopback -> RX irq
    a.label("irq_poll_u")
    a.lw(8, 4, 28)
    a.beq(8, 0, "irq_poll_u")                                # mb[7] = handler-read UART byte
    # ---- GPIO edge IRQ test (Phase 8): pin0 output looped to pin0 input
    a.li(11, GPIO_BASE)                                      # x11 = GPIO
    a.li(2, 0)
    a.sw(2, 11, 0)                                           # DATA=0
    a.li(2, 1)
    a.sw(2, 11, 4)                                           # DIR pin0 = output
    a.li(2, 0xFF)
    a.sw(2, 11, 12)                                          # INT_STATUS clear (W1C)
    a.li(2, 1)
    a.sw(2, 11, 8)                                           # INT_EN pin0
    a.li(2, 1)
    a.sw(2, 11, 0)                                           # DATA pin0=1 -> rising edge on looped pin -> IRQ6
    a.label("irq_poll_g")
    a.lw(8, 4, 44)
    a.beq(8, 0, "irq_poll_g")                                # mb[11] = handler-read GPIO INT_STATUS
    # ---- DMA copy test (Phase 10): SRAM 0x4000 -> 0x4100, 4 words, IRQ7
    a.li(11, DMA_BASE)                                       # x11 = DMA
    a.li(12, 0x0000_4000)                                    # x12 = src buffer
    a.li(2, 0x11111111)
    a.sw(2, 12, 0)
    a.li(2, 0x22222222)
    a.sw(2, 12, 4)
    a.li(2, 0x33333333)
    a.sw(2, 12, 8)
    a.li(2, 0x44444444)
    a.sw(2, 12, 12)
    a.sw(12, 11, 4)                                          # DMA SRC = 0x4000
    a.li(2, 0x0000_4100)
    a.sw(2, 11, 8)                                           # DMA DST = 0x4100
    a.li(2, 4)
    a.sw(2, 11, 12)                                          # DMA LEN = 4 words
    a.li(2, 3)
    a.sw(2, 11, 0)                                           # DMA CTRL = irq_en | start
    a.label("irq_poll_d")
    a.lw(8, 4, 56)
    a.beq(8, 0, "irq_poll_d")                                # mb[14] = handler-read DMA STATUS
    # ---- SPI loopback test (Phase 11): MOSI->MISO wire in TB, mode 0 MSB
    a.li(11, SPI_BASE)                                       # x11 = SPI
    a.li(2, 1)
    a.sw(2, 11, 4)                                           # DIV=1 (sclk = clk/2)
    a.li(2, 2)
    a.sw(2, 11, 0)                                           # CTRL irq_en, mode0 MSB
    a.li(2, 0x50)                                            # 'P'
    a.sw(2, 11, 8)                                           # DATA TX
    a.li(2, 3)
    a.sw(2, 11, 0)                                           # CTRL START|irq_en
    a.label("irq_poll_s")
    a.lw(8, 4, 64)
    a.beq(8, 0, "irq_poll_s")                                # mb[16] = handler-read SPI RX byte
    # ---- watchdog test (Phase 13): expiry -> IRQ9 -> handler; kick; expire again
    a.li(11, WDT_BASE)                                       # x11 = WDT
    a.li(2, 2048)
    a.sw(2, 11, 12)                                          # LOAD=2048 clocks
    a.li(2, 3)
    a.sw(2, 11, 0)                                           # CTRL EN|IRQ_EN
    a.label("irq_poll_w1")
    a.lw(8, 4, 80)
    a.beq(8, 0, "irq_poll_w1")                               # mb[20] = handler wdt count
    a.li(2, 1)
    a.sw(2, 11, 16)                                          # KICK (re-arm)
    a.label("irq_poll_w2")
    a.lw(8, 4, 80)
    a.li(2, 2)
    a.bne(8, 2, "irq_poll_w2")
    a.li(2, 0)
    a.sw(2, 11, 0)                                           # CTRL=0 disable
    a.lw(2, 11, 20)                                          # VERSION
    a.sw(2, 4, 84)                                           # mb[21] = wdt version
    a.li(2, 0xFFFFFFFF)
    a.maskirq(0, 2)                                          # CPU mask all again
    a.li(2, 0)
    a.sw(2, 9, 0)                                            # INTC global off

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


def build_handler():
    """IRQ handler placed in ROM at HANDLER_ROM_OFF (PROGADDR_IRQ).

    PicoRV32 entry contract: q1 = pending mask (bit3 timer, bit4 uart),
    eoi asserted during the handler, retirq returns to q0.  The handler
    preserves x1/x2 via q2/q3 and x3-x11 in SRAM scratch at 0x3000, then
    clears each source it services (timer STATUS read, UART DATA read,
    GPIO INT_STATUS W1C) and records evidence in mb[6]/mb[7]/mb[11].
    """
    a = Asm()
    a.setq(2, 1)                                             # q2 = x1
    a.setq(3, 2)                                             # q3 = x2
    a.getq(1, 1)                                             # x1 = q1 pending
    a.li(2, 0x0000_3000)                                     # scratch
    for i, r in enumerate((3, 4, 5, 6, 7, 8, 9, 10, 11)):
        a.sw(r, 2, i * 4)
    a.li(2, INTC_BASE)
    a.lw(11, 2, 20)                                          # CLAIM -> x11 (0 if none/buserr-only)
    a.li(2, 0x0000_2000)
    a.sw(11, 2, 72)                                          # mb[18] = claimed id
    a.andi(5, 1, 8)                                          # timer bit3?
    a.beq(5, 0, "no_timer")
    a.li(2, TIMER_BASE)
    a.lw(5, 2, 4)                                            # STATUS read clears EXPIRED
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 24)                                           # mb[6] = timer status
    a.label("no_timer")
    a.andi(5, 1, 16)                                         # uart bit4?
    a.beq(5, 0, "chk_gpio")
    a.li(2, UART_BASE)
    a.lw(5, 2, 0)                                            # DATA read consumes RX byte
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 28)                                           # mb[7] = uart byte
    a.label("chk_gpio")
    a.andi(5, 1, 64)                                         # gpio bit6?
    a.beq(5, 0, "chk_dma")
    a.li(2, GPIO_BASE)
    a.lw(5, 2, 12)                                           # INT_STATUS
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 44)                                           # mb[11] = gpio int status
    a.li(2, GPIO_BASE)
    a.li(6, 1)
    a.sw(6, 2, 12)                                           # W1C clear bit0 (source clear before retirq)
    a.label("chk_dma")
    a.andi(5, 1, 128)                                        # dma bit7?
    a.beq(5, 0, "chk_spi")
    a.li(2, DMA_BASE)
    a.lw(5, 2, 16)                                           # STATUS (DONE|ERROR)
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 56)                                           # mb[14] = dma status
    a.li(2, DMA_BASE)
    a.lw(5, 2, 20)                                           # WORDS_DONE
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 60)                                           # mb[15] = dma words done
    a.li(2, DMA_BASE)
    a.li(6, 6)
    a.sw(6, 2, 16)                                           # STATUS W1C clear DONE|ERROR
    a.label("chk_spi")
    a.andi(5, 1, 256)                                        # spi bit8?
    a.beq(5, 0, "chk_wdt")
    a.li(2, SPI_BASE)
    a.lw(5, 2, 8)                                            # DATA (rx byte; clears RX_VALID)
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 64)                                           # mb[16] = spi rx byte
    a.li(2, SPI_BASE)
    a.lw(5, 2, 12)                                           # STATUS (DONE|IRQ_PENDING)
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 68)                                           # mb[17] = spi status
    a.li(2, SPI_BASE)
    a.li(6, 2)
    a.sw(6, 2, 12)                                           # STATUS W1C DONE
    a.label("chk_wdt")
    a.andi(5, 1, 512)                                        # wdt bit9?
    a.beq(5, 0, "chk_err")
    a.li(2, WDT_BASE)
    a.lw(5, 2, 4)                                            # STATUS (read clears EXPIRED)
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 76)                                           # mb[19] = wdt status
    a.lw(5, 2, 80)
    a.addi(5, 5, 1)
    a.sw(5, 2, 80)                                           # mb[20]++ (wdt IRQ count)
    a.label("chk_err")
    a.andi(5, 1, 4)                                          # precise bus-error bit2?
    a.beq(5, 0, "done")
    a.getq(6, 0)                                             # q0 = return PC (faulting insn + 4)
    a.li(2, 0x0000_2000)
    a.sw(6, 2, 48)                                           # mb[12] = precise fault next-PC
    a.li(2, ERRLOG_BASE)
    a.lw(6, 2, 0)                                            # STATUS (clears sticky source)
    a.lw(5, 2, 4)                                            # ADDR
    a.li(2, 0x0000_2000)
    a.sw(6, 2, 32)                                           # mb[8] = error status
    a.sw(5, 2, 36)                                           # mb[9] = error addr
    a.li(2, ERRLOG_BASE)
    a.lw(5, 2, 8)                                            # DATA
    a.li(2, 0x0000_2000)
    a.sw(5, 2, 40)                                           # mb[10] = error data
    a.label("done")
    a.li(2, INTC_BASE)
    a.sw(11, 2, 20)                                          # COMPLETE claimed id (no-op if 0)
    a.li(2, 0x0000_3000)
    for i, r in enumerate((3, 4, 5, 6, 7, 8, 9, 10, 11)):
        a.lw(r, 2, i * 4)
    a.getq(1, 2)                                             # x1 restored
    a.getq(2, 3)                                             # x2 restored
    a.retirq()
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

    handler_words, handler_listing = build_handler()
    rom_words = list(boot_words)
    rom_words += [0] * (HANDLER_ROM_OFF // 4 - len(rom_words))  # pad to handler
    assert len(rom_words) == HANDLER_ROM_OFF // 4
    rom_words += handler_words
    rom_words += [0] * (APP_ROM_OFF // 4 - len(rom_words))      # pad to app offset
    assert len(rom_words) == APP_ROM_OFF // 4
    rom_words += app_words
    write_listing(os.path.join(FW_DIR, "irq_handler.s"),
                  "# irq_handler.s - generated by tools/make_demo_firmware.py; do not edit\n"
                  "# PicoRV32 IRQ handler at ROM 0x2000_0800 (PROGADDR_IRQ).\n",
                  handler_listing)
    write_hex(os.path.join(FW_DIR, "boot_rom.hex"), rom_words)
    write_listing(os.path.join(FW_DIR, "boot_rom.s"),
                  "# boot_rom.s - generated by tools/make_demo_firmware.py; do not edit\n"
                  "# Boot ROM at 0x2000_0000: copy app ROM+0x1000 -> SRAM 0, jump to 0.\n",
                  boot_listing)

    print(f"app: {len(app_words)} words ({len(app_words)*4} bytes)")
    print(f"boot: {len(boot_words)} words; handler: {len(handler_words)} words; ROM image: {len(rom_words)} words")
    print("expected mailbox: [0]=0x2A5 [1]=0x7 [2]=0xDEADBEEF [3]=0x4F4D494F "
          "[4]=timer poll status [5]=0x4F ('O') [6]=0x3 (handler timer status) "
          "[7]=0x55 ('U' via IRQ) [8]=0xB [9]=0x10000004 [10]=0xFFFFFFFF (bus err)")
    print("expected UART TX stream: 'O' 'M' 'I' 'U' '\\n'")


if __name__ == "__main__":
    main()

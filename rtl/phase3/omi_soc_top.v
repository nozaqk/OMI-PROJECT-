//============================================================================
// omi_soc_top.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 3 top level, extended in Phase 4 (ROM boot, UART, timer)
// Phase 5 (interrupt controller + CPU IRQ path), Phase 6 (bus-error monitor),
// Phase 7 (bit-level serial UART engines), Phase 8 (GPIO), Phase 9
// (precise bus-error trap via OMI AXI adapter around the native core)
// Phase 10 (DMA master via 2-to-1 AXI arbiter) and Phase 11 (SPI master)
//
//   +-------------------+      AXI4-Lite       +----------------------+
//   | PicoRV32 (RV32I)  | -------------------> | omi_axi_lite_        |
//   | picorv32_axi wrap |   2 masters (CPU+DMA), 11 slaves | interconnect         |
//   +---+------------+-+                      +----+---+---+----+---+
//       | irq[6:3]   ^ eoi[6:3]                    |   |   |    |   |
//       v            |                    slave0 SRAM |   |    |   |
//   +-------------------+   slave1 SEC_CTRL -------    |   |    |   |
//   | omi_intc (Phase5) |   slave2 ROM --------------- +---+   |   |
//   +-------------------+   slave3 UART ---------------------+   |
//        ^         ^        slave4 TIMER ----------------------- +---+
//        |         |        slave5 INTC -------------------------- (also feeds CPU irq[4:3])
//   timer_irq   uart_irq   slave6 ERRLOG --------------------- (also feeds CPU irq[5])
//        ^         ^        slave7 GPIO ----------------------- (GPIO IRQ via INTC -> CPU irq[6])
//
// Address map (v0.5, see docs/ARCHITECTURE.md):
//   0x0000_0000  SRAM, SRAM_DEPTH*4 bytes (default 32 KiB)   - app runs here
//   0x1000_0000  SEC_CTRL, 4 KiB window                      - Phase 2 lock
//   0x1000_1000  UART, 4 KiB window                          - Phase 4 (+IRQ_EN)
//   0x1000_2000  TIMER, 4 KiB window                         - Phase 4
//   0x1000_3000  INTC, 4 KiB window                          - Phase 5
//   0x1000_4000  ERRLOG, 4 KiB window                        - Phase 6 bus-error log
//   0x1000_5000  GPIO, 4 KiB window                          - Phase 8 GPIO + edge IRQ
//   0x1000_6000  DMA, 4 KiB window                           - Phase 10 DMA regs (DMA is bus master 1)
//   0x1000_7000  SPI, 4 KiB window                           - Phase 11 SPI master + IRQ
//   0x2000_0000  ROM, ROM_DEPTH*4 bytes (default 16 KiB)    - Phase 4 boot
//   everything else: DECERR from the interconnect
//
// Boot flow: the core resets at PROGADDR_RESET = ROM_BASE.  Boot ROM code
// copies the application image (ROM+0x1000) into SRAM and jumps to SRAM
// entry 0x0.  ROM_INIT_FILE loads the ROM image ($readmemh model of mask
// ROM contents).  SRAM_INIT_FILE remains as a direct-load alternative.
//
// Interrupts (Phase 5): the INTC gates level sources into the CPU:
// irq[3] = timer, irq[4] = UART RX, irq[6] = GPIO edge (Phase 8).
// Bus errors are trapped precisely on irq[2] by the Phase 9 adapter
// (omi_picorv32_axi_adapter): it watches BRESP/RRESP, suppresses error
// read data to 0, and pulses irq[2] at the error completion cycle; the
// core latches it (LATCHED_IRQ[2]) and traps at the faulting
// instruction's retirement (q0 = faulting PC + 4).  The
// Phase 6 ERRLOG snoop still logs every fault into its
// registers (handler mailbox), but no longer drives a CPU IRQ (bit5=0).
// CPU configuration: ENABLE_IRQ=1, ENABLE_IRQ_TIMER=0, MASKED_IRQ=32'h3
// (core-internal timer/ebreak permanently masked; buserror OPEN),
// LATCHED_IRQ bit2=1 (latched), bits 3/4/5/6 = 0 (level-sensitive).
// Handler entry is PROGADDR_IRQ = ROM+0x800.  The CPU starts with all
// IRQs masked; firmware unmasks via maskirq after configuring
// INTC/ERRLOG.
//
// Reset architecture (intentional, security-relevant, unchanged):
//   * por_n_i / rst_n_i are async-assert inputs conditioned by 2-flop
//     synchronizers (async assert, sync deassert) at the top boundary.
//   * The synchronised POR goes ONLY to omi_sec_ctrl's por_n - it is the
//     sole way LOCK clears.  Warm rst_n_i reaches the CPU, bus and the
//     sec_ctrl bus FSM, but never the lock/policy registers: a warm reset
//     therefore cannot rewrite a locked security configuration.
//
// Core notes:
//   * Phase 6's ERRLOG snoop monitor made bus errors visible to the
//     handler (deferred latest-wins notification on irq[5]).  Phase 9
//     replaces the vendored picorv32_axi wrapper (no BRESP/RRESP inputs)
//     with the native core plus omi_picorv32_axi_adapter, so data faults
//     trap precisely on irq[2] (faulting load result suppressed to 0;
//     q0 = faulting PC + 4).  ERRLOG keeps logging in parallel.  Fetch
//     faults raise the same trap but complete with instruction word 0
//     (illegal-instruction IRQ masked) - not precise, see adapter
//     header.  Firmware should still readback-verify security-relevant
//     writes (the demo does).
//   * PCPI unused.  UART physical layer (Phase 7): omi_uart_tx/rx serial
//     engines sit between the byte-level UART and the pins
//     (uart_serial_tx_o / uart_serial_rx_i, 8N1 at clk/(16*BAUD_DIV)).
//     TX busy from the serial engine governs STATUS.TX_READY
//     (UART_TX_BUSY_CYCLES=0); the byte loopback strap (UART_LOOPBACK,
//     default 0) is now redundant - simulation loopback is external
//     wire TX->RX, as on a board with a loopback plug.  The byte-level
//     uart_tx_data_o/uart_tx_valid_o strobes remain as observability taps.
//============================================================================
`timescale 1ns/1ps

module omi_soc_top #(
    parameter integer SRAM_DEPTH = 8192,                  // words, power of two
    parameter integer ROM_DEPTH  = 4096,                  // words, power of two
    parameter [31:0]  SEC_BASE   = 32'h1000_0000,
    parameter [31:0]  UART_BASE  = 32'h1000_1000,
    parameter [31:0]  TIMER_BASE = 32'h1000_2000,
    parameter [31:0]  INTC_BASE  = 32'h1000_3000,
    parameter [31:0]  ERRLOG_BASE = 32'h1000_4000,
    parameter [31:0]  GPIO_BASE  = 32'h1000_5000,
    parameter [31:0]  DMA_BASE   = 32'h1000_6000,
    parameter [31:0]  SPI_BASE   = 32'h1000_7000,
    parameter [31:0]  WDT_BASE   = 32'h1000_8000,
    parameter [31:0]  ROM_BASE   = 32'h2000_0000,
    parameter [31:0]  PROGADDR_RESET = 32'h2000_0000,     // ROM entry (boot code)
    parameter [31:0]  PROGADDR_IRQ   = 32'h2000_0800,     // ROM+0x800 handler
    parameter         ROM_INIT_FILE  = "",
    parameter         SRAM_INIT_FILE = "",                // legacy direct-load
    parameter integer UART_LOOPBACK  = 0,   // byte-level strap; serial loopback is external wiring
    parameter integer UART_TX_BUSY_CYCLES = 0   // 0 = serial TX engine governs TX_READY
) (
    input  wire        clk_i,
    input  wire        por_n_i,        // true power-on reset (async assert)
    input  wire        rst_n_i,        // warm/system reset (async assert)

    // security block environment / outputs
    input  wire        boot_verified_i,
    input  wire        tamper_i,
    input  wire        debug_en_i,
    output wire        cfg_locked_o,
    output wire        debug_en_o,
    output wire        secure_boot_en_o,
    output wire        lock_violation_o,
    output wire [7:0]  boot_mode_o,
    output wire [7:0]  key_policy_o,
    output wire [7:0]  media_policy_o,
    output wire [63:0] boot_hash_o,
    output wire [31:0] sec_policy_o,

    // UART byte interface
    output wire [7:0]  uart_tx_data_o,      // byte-level tap (debug)
    output wire        uart_tx_valid_o,     // byte-level tap (debug)
    output wire        uart_serial_tx_o,    // Phase 7 serial TX pin
    input  wire        uart_serial_rx_i,    // Phase 7 serial RX pin
    output wire        uart_irq_o,

    // SPI pins (Phase 11)
    output wire        spi_sclk_o,
    output wire        spi_mosi_o,
    input  wire        spi_miso_i,
    output wire        spi_cs_o,

    // watchdog (Phase 13): expiry pulse to (future) reset controller
    output wire        wdt_reset_o,
    output wire        wdt_expired_o,

    // GPIO pins (Phase 8; gpio_oe_o steers the pad IO buffers)
    output wire [7:0]  gpio_o,
    input  wire [7:0]  gpio_i,
    output wire [7:0]  gpio_oe_o,

    // timer / interrupt controller observability
    output wire        timer_irq_o,
    output wire        timer_expired_o,
    output wire [5:0]  intc_pending_o,

    output wire        trap_o         // core trap/halt indication
);

    localparam [31:0] SRAM_BYTES = SRAM_DEPTH * 4;
    localparam [31:0] ROM_BYTES  = ROM_DEPTH * 4;
    localparam integer NUM_SLAVES = 11;

    //---------------------------------------------------- reset synchronizers
    wire por_sync_n, rst_sync_n;
    omi_reset_sync u_sync_por (.clk(clk_i), .async_rst_n(por_n_i), .sync_rst_n(por_sync_n));
    omi_reset_sync u_sync_rst (.clk(clk_i), .async_rst_n(rst_n_i), .sync_rst_n(rst_sync_n));

    //--------------------------------------------------------------- CPU core
    wire        cpu_awvalid, cpu_awready;
    wire [31:0] cpu_awaddr;
    wire [2:0]  cpu_awprot;
    wire        cpu_wvalid, cpu_wready;
    wire [31:0] cpu_wdata;
    wire [3:0]  cpu_wstrb;
    wire        cpu_bvalid, cpu_bready;
    wire [1:0]  cpu_bresp;             // to ERRLOG snoop (adapter ignores it)
    wire        cpu_arvalid, cpu_arready;
    wire [31:0] cpu_araddr;
    wire [2:0]  cpu_arprot;
    wire        cpu_rvalid, cpu_rready;
    wire [31:0] cpu_rdata;
    wire [1:0]  cpu_rresp;             // to ERRLOG snoop (adapter ignores it)
    wire        pcpi_valid_unused;
    wire [31:0] pcpi_insn_unused, pcpi_rs1_unused, pcpi_rs2_unused;
    wire [31:0] cpu_eoi;
    // interconnect master side (arbiter output; Phase 10)
    wire        bus_awvalid, bus_awready, bus_wvalid, bus_wready;
    wire [31:0] bus_awaddr, bus_wdata;
    wire [2:0]  bus_awprot;
    wire [3:0]  bus_wstrb;
    wire        bus_bvalid, bus_bready;
    wire [1:0]  bus_bresp;
    wire        bus_arvalid, bus_arready;
    wire [31:0] bus_araddr;
    wire [2:0]  bus_arprot;
    wire        bus_rvalid, bus_rready;
    wire [31:0] bus_rdata;
    wire [1:0]  bus_rresp;
    // DMA master side (arbiter m1 inputs)
    wire        dma_awvalid, dma_awready, dma_wvalid, dma_wready;
    wire [31:0] dma_awaddr, dma_wdata;
    wire [2:0]  dma_awprot;
    wire [3:0]  dma_wstrb;
    wire        dma_bvalid, dma_bready;
    wire [1:0]  dma_bresp;
    wire        dma_arvalid, dma_arready;
    wire [31:0] dma_araddr;
    wire [2:0]  dma_arprot;
    wire        dma_rvalid, dma_rready;
    wire [31:0] dma_rdata;
    wire [1:0]  dma_rresp;
    wire        trace_valid_unused;
    wire [35:0] trace_data_unused;

    // interrupt sources into the CPU: bit2 = precise bus error (Phase 9
    // adapter), bit3 = timer, bit4 = UART RX, bit6 = GPIO edge (via INTC),
    // bit7 = DMA done/error, bit8 = SPI done, bit9 = watchdog expiry
    // (all via INTC).  bit5 tied 0.
    wire [5:0]  intc_irq_vec;
    wire        errmon_irq;
    wire        gpio_irq_int;
    wire        dma_irq_int;
    wire        spi_irq_int;
    wire        wdt_irq_int;
    wire        bus_err_int;
    wire [31:0] cpu_irq = {22'b0, intc_irq_vec[5], intc_irq_vec[4], intc_irq_vec[3], intc_irq_vec[2], 1'b0, intc_irq_vec[1], intc_irq_vec[0], bus_err_int, 2'b00};

    // Phase 9: native PicoRV32 core + OMI AXI adapter (precise bus errors).
    // The vendored picorv32_axi wrapper is no longer used at top level.
    wire        core_mem_valid, core_mem_ready;
    wire [31:0] core_mem_addr, core_mem_wdata, core_mem_rdata;
    wire [3:0]  core_mem_wstrb;
    picorv32 #(
        .ENABLE_MUL      (0),
        .ENABLE_DIV      (0),
        .ENABLE_IRQ      (1),
        .ENABLE_IRQ_QREGS(1),
        .ENABLE_IRQ_TIMER(0),
        .MASKED_IRQ      (32'h0000_0003),   // mask core srcs 0,1 (timer, ebreak); buserror (2) OPEN
        .LATCHED_IRQ     (32'hFFFF_FC07),   // bits0-2 latched; bits 3-9 level-sensitive (INTC lines)
        .COMPRESSED_ISA  (0),
        .CATCH_MISALIGN  (1),
        .CATCH_ILLINSN   (1),
        .PROGADDR_RESET  (PROGADDR_RESET),
        .PROGADDR_IRQ    (PROGADDR_IRQ),
        .STACKADDR       (SRAM_BYTES)       // top of SRAM; stack grows down
    ) u_cpu (
        .clk(clk_i), .resetn(rst_sync_n), .trap(trap_o),
        .mem_valid(core_mem_valid), .mem_ready(core_mem_ready),
        .mem_addr(core_mem_addr), .mem_wdata(core_mem_wdata), .mem_wstrb(core_mem_wstrb),
        .mem_rdata(core_mem_rdata),
        .mem_la_read(), .mem_la_write(), .mem_la_addr(), .mem_la_wdata(), .mem_la_wstrb(),
        .pcpi_valid(pcpi_valid_unused), .pcpi_insn(pcpi_insn_unused),
        .pcpi_rs1(pcpi_rs1_unused), .pcpi_rs2(pcpi_rs2_unused),
        .pcpi_wr(1'b0), .pcpi_rd(32'h0), .pcpi_wait(1'b0), .pcpi_ready(1'b0),
        .irq(cpu_irq), .eoi(cpu_eoi),
        .trace_valid(trace_valid_unused), .trace_data(trace_data_unused)
    );

    omi_picorv32_axi_adapter u_cpu_axi (
        .clk(clk_i), .rst_n(rst_sync_n),
        .mem_valid_i(core_mem_valid), .mem_ready_o(core_mem_ready),
        .mem_addr_i(core_mem_addr), .mem_wdata_i(core_mem_wdata), .mem_wstrb_i(core_mem_wstrb),
        .mem_rdata_o(core_mem_rdata),
        .bus_err_o(bus_err_int),
        .fault_addr_o(), .fault_resp_o(), .fault_write_o(),
        .m_awvalid(cpu_awvalid), .m_awready(cpu_awready),
        .m_awaddr(cpu_awaddr), .m_awprot(cpu_awprot),
        .m_wvalid(cpu_wvalid), .m_wready(cpu_wready),
        .m_wdata(cpu_wdata), .m_wstrb(cpu_wstrb),
        .m_bvalid(cpu_bvalid), .m_bready(cpu_bready), .m_bresp(cpu_bresp),
        .m_arvalid(cpu_arvalid), .m_arready(cpu_arready),
        .m_araddr(cpu_araddr), .m_arprot(cpu_arprot),
        .m_rvalid(cpu_rvalid), .m_rready(cpu_rready),
        .m_rdata(cpu_rdata), .m_rresp(cpu_rresp)
    );

    // Phase 10: 2-to-1 arbiter (m0 = CPU adapter, m1 = DMA) -> interconnect.
    // cpu_bresp/cpu_rresp now come from the arbiter (routed to CPU), so the
    // ERRLOG snoop below still observes exactly the CPU's transactions.
    omi_axi_lite_arbiter2 u_arb (
        .clk(clk_i), .rst_n(rst_sync_n),
        .m0_awvalid(cpu_awvalid), .m0_awready(cpu_awready), .m0_awaddr(cpu_awaddr), .m0_awprot(cpu_awprot),
        .m0_wvalid(cpu_wvalid), .m0_wready(cpu_wready), .m0_wdata(cpu_wdata), .m0_wstrb(cpu_wstrb),
        .m0_bvalid(cpu_bvalid), .m0_bready(cpu_bready), .m0_bresp(cpu_bresp),
        .m0_arvalid(cpu_arvalid), .m0_arready(cpu_arready), .m0_araddr(cpu_araddr), .m0_arprot(cpu_arprot),
        .m0_rvalid(cpu_rvalid), .m0_rready(cpu_rready), .m0_rdata(cpu_rdata), .m0_rresp(cpu_rresp),
        .m1_awvalid(dma_awvalid), .m1_awready(dma_awready), .m1_awaddr(dma_awaddr), .m1_awprot(dma_awprot),
        .m1_wvalid(dma_wvalid), .m1_wready(dma_wready), .m1_wdata(dma_wdata), .m1_wstrb(dma_wstrb),
        .m1_bvalid(dma_bvalid), .m1_bready(dma_bready), .m1_bresp(dma_bresp),
        .m1_arvalid(dma_arvalid), .m1_arready(dma_arready), .m1_araddr(dma_araddr), .m1_arprot(dma_arprot),
        .m1_rvalid(dma_rvalid), .m1_rready(dma_rready), .m1_rdata(dma_rdata), .m1_rresp(dma_rresp),
        .s_awvalid(bus_awvalid), .s_awready(bus_awready), .s_awaddr(bus_awaddr), .s_awprot(bus_awprot),
        .s_wvalid(bus_wvalid), .s_wready(bus_wready), .s_wdata(bus_wdata), .s_wstrb(bus_wstrb),
        .s_bvalid(bus_bvalid), .s_bready(bus_bready), .s_bresp(bus_bresp),
        .s_arvalid(bus_arvalid), .s_arready(bus_arready), .s_araddr(bus_araddr), .s_arprot(bus_arprot),
        .s_rvalid(bus_rvalid), .s_rready(bus_rready), .s_rdata(bus_rdata), .s_rresp(bus_rresp)
    );

    //------------------------------------------------------------- interconnect
    wire [NUM_SLAVES*32-1:0] s_awaddr, s_araddr, s_wdata, s_rdata;
    wire [NUM_SLAVES*3-1:0]  s_awprot, s_arprot;
    wire [NUM_SLAVES-1:0]    s_awvalid, s_awready, s_wvalid, s_wready;
    wire [NUM_SLAVES-1:0]    s_bvalid, s_bready, s_arvalid, s_arready;
    wire [NUM_SLAVES-1:0]    s_rvalid, s_rready;
    wire [NUM_SLAVES*4-1:0]  s_wstrb;
    wire [NUM_SLAVES*2-1:0]  s_bresp, s_rresp;

    omi_axi_lite_interconnect #(
        .NUM_SLAVES(NUM_SLAVES),
        .SLAVE_BASE({WDT_BASE, SPI_BASE, DMA_BASE, GPIO_BASE, ERRLOG_BASE, INTC_BASE, TIMER_BASE, UART_BASE, ROM_BASE, SEC_BASE, 32'h0000_0000}),
        .SLAVE_SIZE({32'h0000_1000, 32'h0000_1000, 32'h0000_1000, 32'h0000_1000, 32'h0000_1000, 32'h0000_1000, 32'h0000_1000, 32'h0000_1000, ROM_BYTES,
                     32'h0000_1000, SRAM_BYTES})
    ) u_bus (
        .clk(clk_i), .rst_n(rst_sync_n),
        .m_awaddr(bus_awaddr), .m_awprot(bus_awprot),
        .m_awvalid(bus_awvalid), .m_awready(bus_awready),
        .m_wdata(bus_wdata), .m_wstrb(bus_wstrb),
        .m_wvalid(bus_wvalid), .m_wready(bus_wready),
        .m_bresp(bus_bresp), .m_bvalid(bus_bvalid), .m_bready(bus_bready),
        .m_araddr(bus_araddr), .m_arprot(bus_arprot),
        .m_arvalid(bus_arvalid), .m_arready(bus_arready),
        .m_rdata(bus_rdata), .m_rresp(bus_rresp),
        .m_rvalid(bus_rvalid), .m_rready(bus_rready),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    //--------------------------------------------------------------- slave 0: SRAM
    omi_sram_axi_lite #(
        .DEPTH(SRAM_DEPTH), .BASE_ADDR(32'h0000_0000), .INIT_FILE(SRAM_INIT_FILE)
    ) u_sram0 (
        .clk(clk_i), .rst_n(rst_sync_n),
        .s_awaddr(s_awaddr[0*32 +: 32]), .s_awprot(s_awprot[0*3 +: 3]),
        .s_awvalid(s_awvalid[0]), .s_awready(s_awready[0]),
        .s_wdata(s_wdata[0*32 +: 32]), .s_wstrb(s_wstrb[0*4 +: 4]),
        .s_wvalid(s_wvalid[0]), .s_wready(s_wready[0]),
        .s_bresp(s_bresp[0*2 +: 2]), .s_bvalid(s_bvalid[0]), .s_bready(s_bready[0]),
        .s_araddr(s_araddr[0*32 +: 32]), .s_arprot(s_arprot[0*3 +: 3]),
        .s_arvalid(s_arvalid[0]), .s_arready(s_arready[0]),
        .s_rdata(s_rdata[0*32 +: 32]), .s_rresp(s_rresp[0*2 +: 2]),
        .s_rvalid(s_rvalid[0]), .s_rready(s_rready[0])
    );

    //---------------------------------------------------------- slave 1: SEC_CTRL
    omi_sec_ctrl #(.BASE_ADDR(SEC_BASE)) u_sec_ctrl (
        .clk(clk_i), .por_n(por_sync_n), .rst_n(rst_sync_n),
        .boot_verified_i(boot_verified_i), .tamper_i(tamper_i), .debug_en_i(debug_en_i),
        .cfg_locked_o(cfg_locked_o), .debug_en_o(debug_en_o),
        .secure_boot_en_o(secure_boot_en_o),
        .boot_mode_o(boot_mode_o), .key_policy_o(key_policy_o), .media_policy_o(media_policy_o),
        .boot_hash_o(boot_hash_o), .lock_violation_o(lock_violation_o),
        .s_awaddr(s_awaddr[1*32 +: 32]), .s_awprot(s_awprot[1*3 +: 3]),
        .s_awvalid(s_awvalid[1]), .s_awready(s_awready[1]),
        .s_wdata(s_wdata[1*32 +: 32]), .s_wstrb(s_wstrb[1*4 +: 4]),
        .s_wvalid(s_wvalid[1]), .s_wready(s_wready[1]),
        .s_bresp(s_bresp[1*2 +: 2]), .s_bvalid(s_bvalid[1]), .s_bready(s_bready[1]),
        .s_araddr(s_araddr[1*32 +: 32]), .s_arprot(s_arprot[1*3 +: 3]),
        .s_arvalid(s_arvalid[1]), .s_arready(s_arready[1]),
        .s_rdata(s_rdata[1*32 +: 32]), .s_rresp(s_rresp[1*2 +: 2]),
        .s_rvalid(s_rvalid[1]), .s_rready(s_rready[1])
    );

    //--------------------------------------------------------------- slave 2: ROM
    omi_rom_axi_lite #(
        .DEPTH(ROM_DEPTH), .BASE_ADDR(ROM_BASE), .INIT_FILE(ROM_INIT_FILE)
    ) u_rom (
        .clk(clk_i), .rst_n(rst_sync_n),
        .s_awaddr(s_awaddr[2*32 +: 32]), .s_awprot(s_awprot[2*3 +: 3]),
        .s_awvalid(s_awvalid[2]), .s_awready(s_awready[2]),
        .s_wdata(s_wdata[2*32 +: 32]), .s_wstrb(s_wstrb[2*4 +: 4]),
        .s_wvalid(s_wvalid[2]), .s_wready(s_wready[2]),
        .s_bresp(s_bresp[2*2 +: 2]), .s_bvalid(s_bvalid[2]), .s_bready(s_bready[2]),
        .s_araddr(s_araddr[2*32 +: 32]), .s_arprot(s_arprot[2*3 +: 3]),
        .s_arvalid(s_arvalid[2]), .s_arready(s_arready[2]),
        .s_rdata(s_rdata[2*32 +: 32]), .s_rresp(s_rresp[2*2 +: 2]),
        .s_rvalid(s_rvalid[2]), .s_rready(s_rready[2])
    );

    //-------------------------------------------------------------- slave 3: UART
    wire uart_irq_int;
    wire        ser_tx_busy;
    wire [31:0] uart_baud_div;
    wire [7:0]  ser_rx_data;
    wire        ser_rx_valid;
    wire        ser_frame_err_unused;
    omi_uart_axi_lite #(
        .BASE_ADDR(UART_BASE), .LOOPBACK(UART_LOOPBACK),
        .TX_BUSY_CYCLES(UART_TX_BUSY_CYCLES)
    ) u_uart (
        .clk(clk_i), .rst_n(rst_sync_n),
        .uart_tx_data_o(uart_tx_data_o), .uart_tx_valid_o(uart_tx_valid_o),
        .tx_busy_i(ser_tx_busy), .baud_div_o(uart_baud_div),
        .rx_data_i(ser_rx_data), .rx_valid_i(ser_rx_valid),
        .uart_irq_o(uart_irq_int),
        .s_awaddr(s_awaddr[3*32 +: 32]), .s_awprot(s_awprot[3*3 +: 3]),
        .s_awvalid(s_awvalid[3]), .s_awready(s_awready[3]),
        .s_wdata(s_wdata[3*32 +: 32]), .s_wstrb(s_wstrb[3*4 +: 4]),
        .s_wvalid(s_wvalid[3]), .s_wready(s_wready[3]),
        .s_bresp(s_bresp[3*2 +: 2]), .s_bvalid(s_bvalid[3]), .s_bready(s_bready[3]),
        .s_araddr(s_araddr[3*32 +: 32]), .s_arprot(s_arprot[3*3 +: 3]),
        .s_arvalid(s_arvalid[3]), .s_arready(s_arready[3]),
        .s_rdata(s_rdata[3*32 +: 32]), .s_rresp(s_rresp[3*2 +: 2]),
        .s_rvalid(s_rvalid[3]), .s_rready(s_rready[3])
    );
    assign uart_irq_o = uart_irq_int;

    // Phase 7 serial engines between the byte UART and the pins.
    omi_uart_tx u_uart_ser_tx (
        .clk(clk_i), .rst_n(rst_sync_n), .baud_div_i(uart_baud_div),
        .tx_byte_i(uart_tx_data_o), .tx_valid_i(uart_tx_valid_o),
        .serial_o(uart_serial_tx_o), .tx_busy_o(ser_tx_busy), .tx_done_o()
    );
    omi_uart_rx u_uart_ser_rx (
        .clk(clk_i), .rst_n(rst_sync_n), .baud_div_i(uart_baud_div),
        .serial_i(uart_serial_rx_i),
        .rx_data_o(ser_rx_data), .rx_valid_o(ser_rx_valid),
        .framing_err_o(ser_frame_err_unused)
    );

    //------------------------------------------------------------- slave 4: TIMER
    omi_timer_axi_lite #(.BASE_ADDR(TIMER_BASE)) u_timer (
        .clk(clk_i), .rst_n(rst_sync_n),
        .timer_irq_o(timer_irq_o), .timer_expired_o(timer_expired_o),
        .s_awaddr(s_awaddr[4*32 +: 32]), .s_awprot(s_awprot[4*3 +: 3]),
        .s_awvalid(s_awvalid[4]), .s_awready(s_awready[4]),
        .s_wdata(s_wdata[4*32 +: 32]), .s_wstrb(s_wstrb[4*4 +: 4]),
        .s_wvalid(s_wvalid[4]), .s_wready(s_wready[4]),
        .s_bresp(s_bresp[4*2 +: 2]), .s_bvalid(s_bvalid[4]), .s_bready(s_bready[4]),
        .s_araddr(s_araddr[4*32 +: 32]), .s_arprot(s_arprot[4*3 +: 3]),
        .s_arvalid(s_arvalid[4]), .s_arready(s_arready[4]),
        .s_rdata(s_rdata[4*32 +: 32]), .s_rresp(s_rresp[4*2 +: 2]),
        .s_rvalid(s_rvalid[4]), .s_rready(s_rready[4])
    );

    //-------------------------------------------------------------- slave 5: INTC
    omi_intc_axi_lite #(.BASE_ADDR(INTC_BASE), .NUM_IRQ(6)) u_intc (
        .clk(clk_i), .rst_n(rst_sync_n),
        .irq_i({wdt_irq_int, spi_irq_int, dma_irq_int, gpio_irq_int, uart_irq_int, timer_irq_o}),
        .eoi_i({cpu_eoi[9], cpu_eoi[8], cpu_eoi[7], cpu_eoi[6], cpu_eoi[4], cpu_eoi[3]}),
        .irq_o(intc_irq_vec),
        .pending_o(intc_pending_o),
        .s_awaddr(s_awaddr[5*32 +: 32]), .s_awprot(s_awprot[5*3 +: 3]),
        .s_awvalid(s_awvalid[5]), .s_awready(s_awready[5]),
        .s_wdata(s_wdata[5*32 +: 32]), .s_wstrb(s_wstrb[5*4 +: 4]),
        .s_wvalid(s_wvalid[5]), .s_wready(s_wready[5]),
        .s_bresp(s_bresp[5*2 +: 2]), .s_bvalid(s_bvalid[5]), .s_bready(s_bready[5]),
        .s_araddr(s_araddr[5*32 +: 32]), .s_arprot(s_arprot[5*3 +: 3]),
        .s_arvalid(s_arvalid[5]), .s_arready(s_arready[5]),
        .s_rdata(s_rdata[5*32 +: 32]), .s_rresp(s_rresp[5*2 +: 2]),
        .s_rvalid(s_rvalid[5]), .s_rready(s_rready[5])
    );

    //----------------------------------------------------- slave 6: ERRLOG
    omi_bus_err_mon #(.BASE_ADDR(ERRLOG_BASE)) u_errmon (
        .clk(clk_i), .rst_n(rst_sync_n),
        .sn_awaddr(cpu_awaddr), .sn_awvalid(cpu_awvalid), .sn_awready(cpu_awready),
        .sn_wdata(cpu_wdata), .sn_wvalid(cpu_wvalid), .sn_wready(cpu_wready),
        .sn_bresp(cpu_bresp), .sn_bvalid(cpu_bvalid), .sn_bready(cpu_bready),
        .sn_araddr(cpu_araddr), .sn_arvalid(cpu_arvalid), .sn_arready(cpu_arready),
        .sn_rdata(cpu_rdata), .sn_rresp(cpu_rresp), .sn_rvalid(cpu_rvalid), .sn_rready(cpu_rready),
        .irq_o(errmon_irq),
        .s_awaddr(s_awaddr[6*32 +: 32]), .s_awprot(s_awprot[6*3 +: 3]),
        .s_awvalid(s_awvalid[6]), .s_awready(s_awready[6]),
        .s_wdata(s_wdata[6*32 +: 32]), .s_wstrb(s_wstrb[6*4 +: 4]),
        .s_wvalid(s_wvalid[6]), .s_wready(s_wready[6]),
        .s_bresp(s_bresp[6*2 +: 2]), .s_bvalid(s_bvalid[6]), .s_bready(s_bready[6]),
        .s_araddr(s_araddr[6*32 +: 32]), .s_arprot(s_arprot[6*3 +: 3]),
        .s_arvalid(s_arvalid[6]), .s_arready(s_arready[6]),
        .s_rdata(s_rdata[6*32 +: 32]), .s_rresp(s_rresp[6*2 +: 2]),
        .s_rvalid(s_rvalid[6]), .s_rready(s_rready[6])
    );

    //-------------------------------------------------------------- slave 7: GPIO
    omi_gpio_axi_lite #(.BASE_ADDR(GPIO_BASE), .WIDTH(8)) u_gpio (
        .clk(clk_i), .rst_n(rst_sync_n),
        .gpio_i(gpio_i), .gpio_o(gpio_o), .gpio_oe_o(gpio_oe_o), .irq_o(gpio_irq_int),
        .s_awaddr(s_awaddr[7*32 +: 32]), .s_awprot(s_awprot[7*3 +: 3]),
        .s_awvalid(s_awvalid[7]), .s_awready(s_awready[7]),
        .s_wdata(s_wdata[7*32 +: 32]), .s_wstrb(s_wstrb[7*4 +: 4]),
        .s_wvalid(s_wvalid[7]), .s_wready(s_wready[7]),
        .s_bresp(s_bresp[7*2 +: 2]), .s_bvalid(s_bvalid[7]), .s_bready(s_bready[7]),
        .s_araddr(s_araddr[7*32 +: 32]), .s_arprot(s_arprot[7*3 +: 3]),
        .s_arvalid(s_arvalid[7]), .s_arready(s_arready[7]),
        .s_rdata(s_rdata[7*32 +: 32]), .s_rresp(s_rresp[7*2 +: 2]),
        .s_rvalid(s_rvalid[7]), .s_rready(s_rready[7])
    );

    //-------------------------------------------------------------- slave 8: DMA
    omi_dma_axi_lite #(.BASE_ADDR(DMA_BASE)) u_dma (
        .clk(clk_i), .rst_n(rst_sync_n),
        .irq_o(dma_irq_int),
        .s_awaddr(s_awaddr[8*32 +: 32]), .s_awprot(s_awprot[8*3 +: 3]),
        .s_awvalid(s_awvalid[8]), .s_awready(s_awready[8]),
        .s_wdata(s_wdata[8*32 +: 32]), .s_wstrb(s_wstrb[8*4 +: 4]),
        .s_wvalid(s_wvalid[8]), .s_wready(s_wready[8]),
        .s_bresp(s_bresp[8*2 +: 2]), .s_bvalid(s_bvalid[8]), .s_bready(s_bready[8]),
        .s_araddr(s_araddr[8*32 +: 32]), .s_arprot(s_arprot[8*3 +: 3]),
        .s_arvalid(s_arvalid[8]), .s_arready(s_arready[8]),
        .s_rdata(s_rdata[8*32 +: 32]), .s_rresp(s_rresp[8*2 +: 2]),
        .s_rvalid(s_rvalid[8]), .s_rready(s_rready[8]),
        .m_awvalid(dma_awvalid), .m_awready(dma_awready), .m_awaddr(dma_awaddr), .m_awprot(dma_awprot),
        .m_wvalid(dma_wvalid), .m_wready(dma_wready), .m_wdata(dma_wdata), .m_wstrb(dma_wstrb),
        .m_bvalid(dma_bvalid), .m_bready(dma_bready), .m_bresp(dma_bresp),
        .m_arvalid(dma_arvalid), .m_arready(dma_arready), .m_araddr(dma_araddr), .m_arprot(dma_arprot),
        .m_rvalid(dma_rvalid), .m_rready(dma_rready), .m_rdata(dma_rdata), .m_rresp(dma_rresp)
    );

    //-------------------------------------------------------------- slave 9: SPI
    omi_spi_master_axi_lite #(.BASE_ADDR(SPI_BASE)) u_spi (
        .clk(clk_i), .rst_n(rst_sync_n),
        .sclk_o(spi_sclk_o), .mosi_o(spi_mosi_o), .miso_i(spi_miso_i), .cs_o(spi_cs_o),
        .irq_o(spi_irq_int),
        .s_awaddr(s_awaddr[9*32 +: 32]), .s_awprot(s_awprot[9*3 +: 3]),
        .s_awvalid(s_awvalid[9]), .s_awready(s_awready[9]),
        .s_wdata(s_wdata[9*32 +: 32]), .s_wstrb(s_wstrb[9*4 +: 4]),
        .s_wvalid(s_wvalid[9]), .s_wready(s_wready[9]),
        .s_bresp(s_bresp[9*2 +: 2]), .s_bvalid(s_bvalid[9]), .s_bready(s_bready[9]),
        .s_araddr(s_araddr[9*32 +: 32]), .s_arprot(s_arprot[9*3 +: 3]),
        .s_arvalid(s_arvalid[9]), .s_arready(s_arready[9]),
        .s_rdata(s_rdata[9*32 +: 32]), .s_rresp(s_rresp[9*2 +: 2]),
        .s_rvalid(s_rvalid[9]), .s_rready(s_rready[9])
    );

    //-------------------------------------------------------------- slave 10: WDT
    omi_wdt_axi_lite #(.BASE_ADDR(WDT_BASE)) u_wdt (
        .clk(clk_i), .rst_n(rst_sync_n),
        .wdt_irq_o(wdt_irq_int), .wdt_expired_o(wdt_expired_o), .wdt_reset_o(wdt_reset_o),
        .s_awaddr(s_awaddr[10*32 +: 32]), .s_awprot(s_awprot[10*3 +: 3]),
        .s_awvalid(s_awvalid[10]), .s_awready(s_awready[10]),
        .s_wdata(s_wdata[10*32 +: 32]), .s_wstrb(s_wstrb[10*4 +: 4]),
        .s_wvalid(s_wvalid[10]), .s_wready(s_wready[10]),
        .s_bresp(s_bresp[10*2 +: 2]), .s_bvalid(s_bvalid[10]), .s_bready(s_bready[10]),
        .s_araddr(s_araddr[10*32 +: 32]), .s_arprot(s_arprot[10*3 +: 3]),
        .s_arvalid(s_arvalid[10]), .s_arready(s_arready[10]),
        .s_rdata(s_rdata[10*32 +: 32]), .s_rresp(s_rresp[10*2 +: 2]),
        .s_rvalid(s_rvalid[10]), .s_rready(s_rready[10])
    );

    assign sec_policy_o = {8'h00, media_policy_o, key_policy_o, boot_mode_o};

endmodule


//============================================================================
// omi_reset_sync: async-assert / sync-deassert reset conditioner (2-flop).
//----------------------------------------------------------------------------
// Reset assertion is asynchronous (asynchronous clear of both flops); the
// deassertion seen by the SoC is synchronised to clk so recovery/removal
// timing is met on every flop in the design.
//============================================================================
module omi_reset_sync (
    input  wire clk,
    input  wire async_rst_n,
    output wire sync_rst_n
);
    reg [1:0] q;
    always @(posedge clk or negedge async_rst_n) begin
        if (!async_rst_n)
            q <= 2'b00;
        else
            q <= {q[0], 1'b1};
    end
    assign sync_rst_n = q[1];
endmodule

//============================================================================
// omi_soc_top.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 3: top level
//
//   +-------------------+      AXI4-Lite       +----------------------+
//   | PicoRV32 (RV32I)  | -------------------> | omi_axi_lite_        |
//   | picorv32_axi wrap |   1 master, 2 slaves | interconnect         |
//   +-------------------+                      +----+------------- +---+
//                                                  |               |
//                                      slave0 SRAM v               v slave1 SEC_CTRL
//                                      0x00000000   32'h1000_0000  0x1000_0000
//                                      (boot img)   (Phase 2 lockable policy)
//
// Address map (see docs/ARCHITECTURE.md):
//   0x0000_0000  SRAM, SRAM_DEPTH*4 bytes (default 32 KiB), exec + data
//   0x1000_0000  SEC_CTRL, 4 KiB window (registers in the first 0x18 bytes)
//   everything else: DECERR from the interconnect
//
// Reset architecture (intentional, security-relevant):
//   * por_n_i / rst_n_i are async-assert inputs conditioned by 2-flop
//     synchronizers (async assert, sync deassert) at the top boundary.
//   * The synchronised POR goes ONLY to omi_sec_ctrl's por_n - it is the
//     sole way LOCK clears.  Warm rst_n_i reaches the CPU, bus and the
//     sec_ctrl bus FSM, but never the lock/policy registers: a warm reset
//     therefore cannot rewrite a locked security configuration.
//
// Core notes:
//   * PicoRV32's picorv32_axi_adapter has no BRESP/RRESP inputs: bus
//     errors (e.g. DECERR, locked-register SLVERR) are NOT visible to the
//     core and do not trap.  Firmware must verify security-relevant writes
//     by reading them back (the Phase 3 demo firmware does exactly this).
//   * PCPI and IRQ are unused in v0.1 (tied off); ENABLE_MUL/ENABLE_DIV=0
//     keeps the core plain RV32I.
//
// SRAM_INIT_FILE: optional $readmemh boot image for the SRAM slave
// (simulation / FPGA flow).  A production tape-out replaces this with a
//-mask ROM boot block; the bus contract is identical.
//============================================================================
`timescale 1ns/1ps

module omi_soc_top #(
    parameter integer SRAM_DEPTH = 8192,                  // words, power of two
    parameter [31:0]  SEC_BASE   = 32'h1000_0000,
    parameter [31:0]  PROGADDR_RESET = 32'h0000_0000,
    parameter         SRAM_INIT_FILE = ""
) (
    input  wire        clk_i,
    input  wire        por_n_i,        // true power-on reset (async assert)
    input  wire        rst_n_i,        // warm/system reset (async assert)

    // security block environment
    input  wire        boot_verified_i,
    input  wire        tamper_i,
    input  wire        debug_en_i,

    // security block outputs (frozen policy toward the rest of the SoC)
    output wire        cfg_locked_o,
    output wire        debug_en_o,
    output wire        secure_boot_en_o,
    output wire        lock_violation_o,
    output wire [7:0]  boot_mode_o,
    output wire [7:0]  key_policy_o,
    output wire [7:0]  media_policy_o,
    output wire [63:0] boot_hash_o,
    output wire [31:0] sec_policy_o,

    output wire        trap_o         // core trap/halt indication
);

    localparam [31:0] SRAM_BYTES = SRAM_DEPTH * 4;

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
    wire [1:0]  cpu_bresp_unused;      // adapter does not consume BRESP
    wire        cpu_arvalid, cpu_arready;
    wire [31:0] cpu_araddr;
    wire [2:0]  cpu_arprot;
    wire        cpu_rvalid, cpu_rready;
    wire [31:0] cpu_rdata;
    wire [1:0]  cpu_rresp_unused;      // adapter does not consume RRESP
    wire        pcpi_valid_unused;
    wire [31:0] pcpi_insn_unused, pcpi_rs1_unused, pcpi_rs2_unused;
    wire [31:0] eoi_unused;
    wire        trace_valid_unused;
    wire [35:0] trace_data_unused;

    picorv32_axi #(
        .ENABLE_MUL      (0),
        .ENABLE_DIV      (0),
        .ENABLE_IRQ      (0),
        .COMPRESSED_ISA  (0),
        .PROGADDR_RESET  (PROGADDR_RESET),
        .STACKADDR       (SRAM_BYTES)       // top of SRAM; stack grows down
    ) u_cpu (
        .clk(clk_i), .resetn(rst_sync_n), .trap(trap_o),
        .mem_axi_awvalid(cpu_awvalid), .mem_axi_awready(cpu_awready),
        .mem_axi_awaddr(cpu_awaddr), .mem_axi_awprot(cpu_awprot),
        .mem_axi_wvalid(cpu_wvalid), .mem_axi_wready(cpu_wready),
        .mem_axi_wdata(cpu_wdata), .mem_axi_wstrb(cpu_wstrb),
        .mem_axi_bvalid(cpu_bvalid), .mem_axi_bready(cpu_bready),
        .mem_axi_arvalid(cpu_arvalid), .mem_axi_arready(cpu_arready),
        .mem_axi_araddr(cpu_araddr), .mem_axi_arprot(cpu_arprot),
        .mem_axi_rvalid(cpu_rvalid), .mem_axi_rready(cpu_rready),
        .mem_axi_rdata(cpu_rdata),
        .pcpi_valid(pcpi_valid_unused), .pcpi_insn(pcpi_insn_unused),
        .pcpi_rs1(pcpi_rs1_unused), .pcpi_rs2(pcpi_rs2_unused),
        .pcpi_wr(1'b0), .pcpi_rd(32'h0), .pcpi_wait(1'b0), .pcpi_ready(1'b0),
        .irq(32'h0), .eoi(eoi_unused),
        .trace_valid(trace_valid_unused), .trace_data(trace_data_unused)
    );

    //------------------------------------------------------------- interconnect
    wire [2*32-1:0] s_awaddr, s_araddr, s_wdata, s_rdata;
    wire [2*3-1:0]  s_awprot, s_arprot;
    wire [1:0]      s_awvalid, s_awready, s_wvalid, s_wready;
    wire [1:0]      s_bvalid, s_bready, s_arvalid, s_arready;
    wire [1:0]      s_rvalid, s_rready;
    wire [2*4-1:0]  s_wstrb;
    wire [2*2-1:0]  s_bresp, s_rresp;

    omi_axi_lite_interconnect #(
        .NUM_SLAVES(2),
        .SLAVE_BASE({SEC_BASE, 32'h0000_0000}),
        .SLAVE_SIZE({32'h0000_1000, SRAM_BYTES})
    ) u_bus (
        .clk(clk_i), .rst_n(rst_sync_n),
        .m_awaddr(cpu_awaddr), .m_awprot(cpu_awprot),
        .m_awvalid(cpu_awvalid), .m_awready(cpu_awready),
        .m_wdata(cpu_wdata), .m_wstrb(cpu_wstrb),
        .m_wvalid(cpu_wvalid), .m_wready(cpu_wready),
        .m_bresp(cpu_bresp_unused), .m_bvalid(cpu_bvalid), .m_bready(cpu_bready),
        .m_araddr(cpu_araddr), .m_arprot(cpu_arprot),
        .m_arvalid(cpu_arvalid), .m_arready(cpu_arready),
        .m_rdata(cpu_rdata), .m_rresp(cpu_rresp_unused),
        .m_rvalid(cpu_rvalid), .m_rready(cpu_rready),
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

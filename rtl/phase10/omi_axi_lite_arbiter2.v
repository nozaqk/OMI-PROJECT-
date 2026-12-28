//============================================================================
// omi_axi_lite_arbiter2.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 10: 2-to-1 AXI4-Lite master arbiter
//
// Sits between two AXI-Lite masters (m0 = CPU, m1 = DMA) and the single
// Phase 1 interconnect master port.  Channels are arbitrated
// independently per direction:
//
//   * Write direction: ownership is acquired by the first master to
//     request (awvalid or wvalid; m0 has priority on simultaneous
//     requests) and held until the B handshake completes.  AW/W are
//     forwarded only from the owner; awready/wready/bvalid/bresp are
//     routed only to the owner.
//   * Read direction: ownership acquired on arvalid (m0 priority),
//     held until the R handshake completes; ar/r routed to the owner.
//
// Either AW or W acquires write ownership (the request is
// awvalid || wvalid).  Both OMI masters assert AW+W together.  A master
// that sends W before AW owns the write channel until its B handshake,
// so it must still send AW for that transfer to complete.
// Ownership release takes effect the cycle after the completing
// handshake, so a contending master may wait one extra cycle (no
// combinational loops: grants are registered, routing selects are
// combinational from the owner regs plus the current request lines).
//
// Resets: rst_n only (owners cleared).
//============================================================================
`timescale 1ns/1ps

module omi_axi_lite_arbiter2 (
    input  wire clk,
    input  wire rst_n,

    // ------------------------------------------------------ master 0 (CPU)
    input  wire        m0_awvalid,
    output wire        m0_awready,
    input  wire [31:0] m0_awaddr,
    input  wire [2:0]  m0_awprot,
    input  wire        m0_wvalid,
    output wire        m0_wready,
    input  wire [31:0] m0_wdata,
    input  wire [3:0]  m0_wstrb,
    output wire        m0_bvalid,
    input  wire        m0_bready,
    output wire [1:0]  m0_bresp,
    input  wire        m0_arvalid,
    output wire        m0_arready,
    input  wire [31:0] m0_araddr,
    input  wire [2:0]  m0_arprot,
    output wire        m0_rvalid,
    input  wire        m0_rready,
    output wire [31:0] m0_rdata,
    output wire [1:0]  m0_rresp,

    // ------------------------------------------------------ master 1 (DMA)
    input  wire        m1_awvalid,
    output wire        m1_awready,
    input  wire [31:0] m1_awaddr,
    input  wire [2:0]  m1_awprot,
    input  wire        m1_wvalid,
    output wire        m1_wready,
    input  wire [31:0] m1_wdata,
    input  wire [3:0]  m1_wstrb,
    output wire        m1_bvalid,
    input  wire        m1_bready,
    output wire [1:0]  m1_bresp,
    input  wire        m1_arvalid,
    output wire        m1_arready,
    input  wire [31:0] m1_araddr,
    input  wire [2:0]  m1_arprot,
    output wire        m1_rvalid,
    input  wire        m1_rready,
    output wire [31:0] m1_rdata,
    output wire [1:0]  m1_rresp,

    // ------------------------------------------------- interconnect side
    output wire        s_awvalid,
    input  wire        s_awready,
    output wire [31:0] s_awaddr,
    output wire [2:0]  s_awprot,
    output wire        s_wvalid,
    input  wire        s_wready,
    output wire [31:0] s_wdata,
    output wire [3:0]  s_wstrb,
    input  wire        s_bvalid,
    output wire        s_bready,
    input  wire [1:0]  s_bresp,
    output wire        s_arvalid,
    input  wire        s_arready,
    output wire [31:0] s_araddr,
    output wire [2:0]  s_arprot,
    input  wire        s_rvalid,
    output wire        s_rready,
    input  wire [31:0] s_rdata,
    input  wire [1:0]  s_rresp
);

    // ---------------------------------------------------------- ownership
    reg wr_own_valid_q, wr_own_q;    // owner select: 0 = m0, 1 = m1
    reg rd_own_valid_q, rd_own_q;

    wire wr_req0 = m0_awvalid || m0_wvalid;
    wire wr_req1 = m1_awvalid || m1_wvalid;
    wire rd_req0 = m0_arvalid;
    wire rd_req1 = m1_arvalid;

    // combinational select: registered owner if held, else requester (m0 priority)
    wire wr_sel = wr_own_valid_q ? wr_own_q : (wr_req0 ? 1'b0 : 1'b1);
    wire rd_sel = rd_own_valid_q ? rd_own_q : (rd_req0 ? 1'b0 : 1'b1);

    wire wr_done = wr_own_valid_q && s_bvalid &&
                   (wr_own_q ? m1_bready : m0_bready);
    wire rd_done = rd_own_valid_q && s_rvalid &&
                   (rd_own_q ? m1_rready : m0_rready);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_own_valid_q <= 1'b0;
            wr_own_q       <= 1'b0;
            rd_own_valid_q <= 1'b0;
            rd_own_q       <= 1'b0;
        end else begin
            if (wr_done)
                wr_own_valid_q <= 1'b0;
            else if (!wr_own_valid_q && (wr_req0 || wr_req1)) begin
                wr_own_valid_q <= 1'b1;
                wr_own_q       <= wr_req0 ? 1'b0 : 1'b1;
            end
            if (rd_done)
                rd_own_valid_q <= 1'b0;
            else if (!rd_own_valid_q && (rd_req0 || rd_req1)) begin
                rd_own_valid_q <= 1'b1;
                rd_own_q       <= rd_req0 ? 1'b0 : 1'b1;
            end
        end
    end

    // ------------------------------------------------------------- write ch
    assign s_awvalid = wr_sel ? m1_awvalid : m0_awvalid;
    assign s_awaddr  = wr_sel ? m1_awaddr  : m0_awaddr;
    assign s_awprot  = wr_sel ? m1_awprot  : m0_awprot;
    assign s_wvalid  = wr_sel ? m1_wvalid  : m0_wvalid;
    assign s_wdata   = wr_sel ? m1_wdata   : m0_wdata;
    assign s_wstrb   = wr_sel ? m1_wstrb   : m0_wstrb;
    assign s_bready  = wr_sel ? m1_bready  : m0_bready;

    assign m0_awready = !wr_sel && s_awready;
    assign m1_awready =  wr_sel && s_awready;
    assign m0_wready  = !wr_sel && s_wready;
    assign m1_wready  =  wr_sel && s_wready;
    assign m0_bvalid  = !wr_sel && s_bvalid;
    assign m1_bvalid  =  wr_sel && s_bvalid;
    assign m0_bresp   = s_bresp;
    assign m1_bresp   = s_bresp;

    // -------------------------------------------------------------- read ch
    assign s_arvalid = rd_sel ? m1_arvalid : m0_arvalid;
    assign s_araddr  = rd_sel ? m1_araddr  : m0_araddr;
    assign s_arprot  = rd_sel ? m1_arprot  : m0_arprot;
    assign s_rready  = rd_sel ? m1_rready  : m0_rready;

    assign m0_arready = !rd_sel && s_arready;
    assign m1_arready =  rd_sel && s_arready;
    assign m0_rvalid  = !rd_sel && s_rvalid;
    assign m1_rvalid  =  rd_sel && s_rvalid;
    assign m0_rdata   = s_rdata;
    assign m1_rdata   = s_rdata;
    assign m0_rresp   = s_rresp;
    assign m1_rresp   = s_rresp;

endmodule

//============================================================================
// omi_picorv32_axi_adapter.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 9: PicoRV32 native-memory -> AXI4-Lite master adapter
// with precise bus-error reporting.
//
// Replaces the vendored picorv32_axi wrapper (whose adapter has no
// BRESP/RRESP inputs, so bus errors were invisible to the core) with the
// native picorv32 core plus this OMI-owned adapter.  The vendored core
// file is untouched.
//
// Native interface: core asserts mem_valid_i with addr/wdata/wstrb and
// waits; the adapter asserts mem_ready_o for one cycle with mem_rdata_o
// valid (the core's mem_xfer), completing the transaction.
//
// Error semantics (the "precise" part):
//   * READ SLVERR/DECERR: the transaction completes with mem_rdata = 0
//     (the interconnect's garbage/error data is suppressed, so a faulting
//     load writes a deterministic 0), and a fault record is latched.
//   * WRITE SLVERR/DECERR: the transaction completes (the store is
//     dropped by the slave/interconnect as usual for an error response).
//   * In both cases bus_err_o pulses for exactly the S_DONE completion
//     cycle.  Wired to core irq[2] with LATCHED_IRQ[2]=1 and
//     MASKED_IRQ[2]=0: the core samples irq into its pending register
//     every cycle and the latched bit then persists (across firmware
//     maskirq masking and across an intervening handler) until the core
//     takes the IRQ at an instruction boundary and clears it at entry.
//     A level hold until eoi would be re-sampled at the entry edge
//     itself (after the core's pending clear) and double-trap - the
//     completion-cycle pulse avoids that.  q1 bit2 identifies the
//     source; q0 is the core's return PC (see boundary note below).
//   * fault_addr_o / fault_resp_o / fault_write_o expose the latest
//     fault record (the ERRLOG snoop monitor independently logs the same
//     event on the AXI wires; latest wins in both).
//
// Known limit: the native interface does not distinguish instruction
// fetches from data loads.  A fetch fault completes with instruction
// word 0x0000_0000 and raises the same bus-error; executing that word is
// an illegal instruction whose internal IRQ is masked in this SoC, so
// fetch-fault recovery is NOT precise (data faults are).  The core's
// mem_la_* lookahead hints are ignored (correct, just no prefetch).
//
// Boundary note: the pulse is sampled into the core's pending register
// at the completion edge of the faulting access, and the core takes
// irq[2] at that instruction's retirement - q0 (return PC) is exactly
// faulting_pc+4 and the following instruction has not executed yet
// (verified end-to-end in tb_soc_top: demo store at 0x154 -> mb[12]=0x158
// with the next instruction preserved).  A fault taken while the
// firmware mask has bit2 masked is latched in the core and delivered
// when unmasked (the demo's early attack store behaves this way).
//
// Resets: rst_n only (also clears any pending fault record).
//============================================================================
`timescale 1ns/1ps

module omi_picorv32_axi_adapter (
    input  wire        clk,
    input  wire        rst_n,

    // native PicoRV32 memory interface
    input  wire        mem_valid_i,
    output wire        mem_ready_o,
    input  wire [31:0] mem_addr_i,
    input  wire [31:0] mem_wdata_i,
    input  wire [3:0]  mem_wstrb_i,
    output wire [31:0] mem_rdata_o,

    // precise bus-error reporting to core irq[2]
    output wire        bus_err_o,          // 1-cycle pulse at error completion
    output wire [31:0] fault_addr_o,       // latest fault record
    output wire [1:0]  fault_resp_o,
    output wire        fault_write_o,

    // AXI4-Lite master
    output wire        m_awvalid,
    input  wire        m_awready,
    output wire [31:0] m_awaddr,
    output wire [2:0]  m_awprot,
    output wire        m_wvalid,
    input  wire        m_wready,
    output wire [31:0] m_wdata,
    output wire [3:0]  m_wstrb,
    input  wire        m_bvalid,
    output wire        m_bready,
    input  wire [1:0]  m_bresp,
    output wire        m_arvalid,
    input  wire        m_arready,
    output wire [31:0] m_araddr,
    output wire [2:0]  m_arprot,
    input  wire        m_rvalid,
    output wire        m_rready,
    input  wire [31:0] m_rdata,
    input  wire [1:0]  m_rresp
);

    localparam [1:0] RESP_OKAY = 2'b00;

    function resp_is_err;
        input [1:0] r;
        begin
            resp_is_err = (r == 2'b10) || (r == 2'b11);   // SLVERR / DECERR
        end
    endfunction

    // ------------------------------------------------------------- FSM
    localparam [2:0] S_IDLE    = 3'd0,
                     S_READ_AR = 3'd1,
                     S_READ_W  = 3'd2,
                     S_WR_AW   = 3'd3,
                     S_WR_B    = 3'd4,
                     S_DONE    = 3'd5;
    reg [2:0]  state_q;
    reg        aw_done_q, w_done_q;
    reg [31:0] addr_q, wdata_q, resp_rdata_q;
    reg [3:0]  wstrb_q;

    wire is_write = |wstrb_q;

    // --------------------------------------------------------- fault log
    reg        fault_pend_q;
    reg [31:0] fault_addr_q;
    reg [1:0]  fault_resp_q;
    reg        fault_write_q;

    assign bus_err_o      = fault_pend_q && (state_q == S_DONE);
    assign fault_addr_o   = fault_addr_q;
    assign fault_resp_o   = fault_resp_q;
    assign fault_write_o  = fault_write_q;

    wire rd_err = (state_q == S_READ_W) && m_rvalid && resp_is_err(m_rresp);
    wire wr_err = (state_q == S_WR_B)   && m_bvalid && resp_is_err(m_bresp);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fault_pend_q  <= 1'b0;
            fault_addr_q  <= 32'h0;
            fault_resp_q  <= RESP_OKAY;
            fault_write_q <= 1'b0;
        end else if (rd_err || wr_err) begin          // new fault wins over pulse clear
            fault_pend_q  <= 1'b1;
            fault_addr_q  <= addr_q;
            fault_resp_q  <= rd_err ? m_rresp : m_bresp;
            fault_write_q <= is_write;
        end else if (state_q == S_DONE) begin
            fault_pend_q  <= 1'b0;                    // pulse ends with completion cycle
        end
    end

    // ------------------------------------------------------------ outputs
    assign m_awaddr  = addr_q;
    assign m_awprot  = 3'b000;
    assign m_wdata   = wdata_q;
    assign m_wstrb   = wstrb_q;
    assign m_araddr  = addr_q;
    assign m_arprot  = 3'b000;

    assign m_awvalid = (state_q == S_WR_AW) && !aw_done_q;
    assign m_wvalid  = (state_q == S_WR_AW) && !w_done_q;
    assign m_bready  = (state_q == S_WR_B);
    assign m_arvalid = (state_q == S_READ_AR);
    assign m_rready  = (state_q == S_READ_W);

    assign mem_ready_o = (state_q == S_DONE);
    assign mem_rdata_o = resp_rdata_q;

    // ------------------------------------------------------------ sequencer
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q      <= S_IDLE;
            aw_done_q    <= 1'b0;
            w_done_q     <= 1'b0;
            addr_q       <= 32'h0;
            wdata_q      <= 32'h0;
            wstrb_q      <= 4'h0;
            resp_rdata_q <= 32'h0;
        end else begin
            case (state_q)
                S_IDLE: begin
                    aw_done_q <= 1'b0;
                    w_done_q  <= 1'b0;
                    if (mem_valid_i) begin
                        addr_q  <= mem_addr_i;
                        wdata_q <= mem_wdata_i;
                        wstrb_q <= mem_wstrb_i;
                        state_q <= (|mem_wstrb_i) ? S_WR_AW : S_READ_AR;
                    end
                end
                S_READ_AR: begin
                    if (m_arready)          // arvalid is high in this state
                        state_q <= S_READ_W;
                end
                S_READ_W: begin
                    if (m_rvalid) begin
                        // suppress error data: faulting loads read 0
                        resp_rdata_q <= resp_is_err(m_rresp) ? 32'h0 : m_rdata;
                        state_q <= S_DONE;
                    end
                end
                S_WR_AW: begin
                    if (m_awvalid && m_awready) aw_done_q <= 1'b1;
                    if (m_wvalid  && m_wready)  w_done_q  <= 1'b1;
                    if (((aw_done_q || (m_awvalid && m_awready))) &&
                        ((w_done_q  || (m_wvalid  && m_wready))))
                        state_q <= S_WR_B;
                end
                S_WR_B: begin
                    if (m_bvalid) begin
                        resp_rdata_q <= 32'h0;
                        state_q <= S_DONE;
                    end
                end
                S_DONE: begin
                    // mem_ready_o high this cycle: core takes the transfer
                    state_q <= S_IDLE;
                end
                default: state_q <= S_IDLE;
            endcase
        end
    end

endmodule

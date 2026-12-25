//============================================================================
// omi_axi_lite_interconnect.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 1: AXI4-Lite system bus interconnect (1 master -> N slaves)
//
// Why AXI4-Lite and not full AXI4?  OMI v0.1 has a single bus master (the
// CPU), every slave is a register bank or a small SRAM, and no bursting or
// multiple-outstanding traffic exists.  AXI4-Lite gives us a standard,
// well-understood deadlock-free protocol subset; a full AXI crossbar would
// add arbitration, ID tracking and burst handling that nothing here needs.
//
// Programming model / protocol rules implemented here:
//   * Exactly ONE outstanding transaction per channel direction (write and
//     read channels are independent and may overlap).
//   * Address decode is LATCHED at AW/AR handshake.  AXI permits a master
//     to drop AWADDR/ARADDR after the handshake, so addresses (and the
//     selected slave index) are registered and held until B/R completes.
//   * AW is forwarded to the slave first, then W (AXI-Lite slaves must be
//     able to accept AW and W independently - both OMI slaves do).
//   * A master may present W before AW.  That is legal AXI; we simply
//     keep M_WREADY low until AW has been latched and forwarded.  AXI
//     requires the master to hold WDATA/WSTRB stable while WVALID is high,
//     so no data can be lost by delaying WREADY.
//   * Unmapped addresses never reach a slave: the interconnect sinks the
//     write data itself and returns BRESP/RRESP = DECERR (2'b11).
//   * Slave outputs (BVALID/RVALID...) are muxed by the latched index;
//     slave inputs (addresses, write data) are broadcast with per-slave
//     VALID/BREADY/RREADY gating generated per slave slice.
//
// Slave-side bus vectors are packed LSB-first: slice i occupies
// [i*W +: W] and belongs to slave i (slave 0 = SRAM in the OMI map).
//
// Latency note: ~3-4 cycles per channel due to the serialized forwarding
// states.  This is a control-plane bus, not a high-bandwidth fabric; the
// simplicity is deliberate and is what makes the TB sign-off tractable.
//
// Reset: active-low rst_n, asynchronous assert (deassert synchronously in
// the top level).  ERR/RRESP encodings: OKAY=2'b00, SLVERR=2'b10,
// DECERR=2'b11 (AXI spec values).
//============================================================================
`timescale 1ns/1ps

module omi_axi_lite_interconnect #(
    parameter integer ADDR_W     = 32,
    parameter integer DATA_W     = 32,
    parameter integer NUM_SLAVES = 4,
    parameter integer IDX_W = (NUM_SLAVES <= 1) ? 1 : $clog2(NUM_SLAVES),
    parameter [NUM_SLAVES*ADDR_W-1:0] SLAVE_BASE = {32'h1000_2000, 32'h1000_1000,
                                                    32'h1000_0000, 32'h0000_0000},
    parameter [NUM_SLAVES*ADDR_W-1:0] SLAVE_SIZE = {32'h0000_1000, 32'h0000_1000,
                                                    32'h0000_1000, 32'h0001_0000}
) (
    input  wire clk,
    input  wire rst_n,

    // ---------------- master port (from CPU / bus functional model) -------
    input  wire [ADDR_W-1:0] m_awaddr,
    input  wire [2:0]        m_awprot,
    input  wire              m_awvalid,
    output wire              m_awready,
    input  wire [DATA_W-1:0] m_wdata,
    input  wire [DATA_W/8-1:0] m_wstrb,
    input  wire              m_wvalid,
    output wire              m_wready,
    output wire [1:0]        m_bresp,
    output wire              m_bvalid,
    input  wire              m_bready,
    input  wire [ADDR_W-1:0] m_araddr,
    input  wire [2:0]        m_arprot,
    input  wire              m_arvalid,
    output wire              m_arready,
    output wire [DATA_W-1:0] m_rdata,
    output wire [1:0]        m_rresp,
    output wire              m_rvalid,
    input  wire              m_rready,

    // ---------------- slave ports (packed vectors, slave i = slice i) -----
    output wire [NUM_SLAVES*ADDR_W-1:0]     s_awaddr,
    output wire [NUM_SLAVES*3-1:0]          s_awprot,
    output wire [NUM_SLAVES-1:0]            s_awvalid,
    input  wire [NUM_SLAVES-1:0]            s_awready,
    output wire [NUM_SLAVES*DATA_W-1:0]     s_wdata,
    output wire [NUM_SLAVES*(DATA_W/8)-1:0] s_wstrb,
    output wire [NUM_SLAVES-1:0]            s_wvalid,
    input  wire [NUM_SLAVES-1:0]            s_wready,
    input  wire [NUM_SLAVES*2-1:0]          s_bresp,
    input  wire [NUM_SLAVES-1:0]            s_bvalid,
    output wire [NUM_SLAVES-1:0]            s_bready,
    output wire [NUM_SLAVES*ADDR_W-1:0]     s_araddr,
    output wire [NUM_SLAVES*3-1:0]          s_arprot,
    output wire [NUM_SLAVES-1:0]            s_arvalid,
    input  wire [NUM_SLAVES-1:0]            s_arready,
    input  wire [NUM_SLAVES*DATA_W-1:0]     s_rdata,
    input  wire [NUM_SLAVES*2-1:0]          s_rresp,
    input  wire [NUM_SLAVES-1:0]            s_rvalid,
    output wire [NUM_SLAVES-1:0]            s_rready
);

    localparam [1:0] RESP_OKAY   = 2'b00;
    localparam [1:0] RESP_DECERR = 2'b11;

    // ------------------------------------------------------------- decode
    wire [NUM_SLAVES-1:0] aw_hit, ar_hit;
    wire                  aw_err_c, ar_err_c;
    wire [IDX_W-1:0]      aw_idx_c, ar_idx_c;

    omi_addr_decoder #(
        .ADDR_W(ADDR_W), .NUM_SLAVES(NUM_SLAVES),
        .SLAVE_BASE(SLAVE_BASE), .SLAVE_SIZE(SLAVE_SIZE)
    ) u_dec_aw (
        .addr_i(m_awaddr), .sel_o(aw_hit), .idx_o(aw_idx_c),
        .err_o(aw_err_c), .offset_o()
    );

    omi_addr_decoder #(
        .ADDR_W(ADDR_W), .NUM_SLAVES(NUM_SLAVES),
        .SLAVE_BASE(SLAVE_BASE), .SLAVE_SIZE(SLAVE_SIZE)
    ) u_dec_ar (
        .addr_i(m_araddr), .sel_o(ar_hit), .idx_o(ar_idx_c),
        .err_o(ar_err_c), .offset_o()
    );

    // --------------------------------------------------------- write chan
    localparam [1:0] W_IDLE = 2'd0, W_AW = 2'd1, W_W = 2'd2, W_B = 2'd3;
    reg [1:0]        w_state_q;
    reg [IDX_W-1:0]  wr_sel_q;
    reg              wr_err_q;
    reg [ADDR_W-1:0] wr_addr_q;
    reg [2:0]        wr_prot_q;

    // ---------------------------------------------------------- read chan
    localparam [1:0] R_IDLE = 2'd0, R_AR = 2'd1, R_DATA = 2'd2, R_ERR = 2'd3;
    reg [1:0]        r_state_q;
    reg [IDX_W-1:0]  rd_sel_q;
    reg              rd_err_q;
    reg [ADDR_W-1:0] rd_addr_q;
    reg [2:0]        rd_prot_q;

    // ------------------------------------------------------ master ready
    assign m_awready = (w_state_q == W_IDLE);
    assign m_arready = (r_state_q == R_IDLE);
    assign m_wready  = (w_state_q == W_W) &&
                       (wr_err_q ? 1'b1 : s_wready[wr_sel_q]);

    wire aw_accept = m_awvalid && m_awready;
    wire ar_accept = m_arvalid && m_arready;
    wire w_accept  = m_wvalid  && m_wready;
    wire s_aw_hs   = s_awvalid[wr_sel_q] && s_awready[wr_sel_q];
    wire s_ar_hs   = s_arvalid[rd_sel_q] && s_arready[rd_sel_q];

    // ------------------------------------------------- master responses
    assign m_bvalid = (w_state_q == W_B) &&
                      (wr_err_q || s_bvalid[wr_sel_q]);
    assign m_bresp  = (w_state_q == W_B) ?
                      (wr_err_q ? RESP_DECERR
                                : s_bresp[wr_sel_q*2 +: 2]) : RESP_OKAY;
    wire b_accept = m_bvalid && m_bready;

    assign m_rvalid = (r_state_q == R_DATA && !rd_err_q && s_rvalid[rd_sel_q]) ||
                      (r_state_q == R_ERR);
    assign m_rdata  = (r_state_q == R_DATA && !rd_err_q) ?
                      s_rdata[rd_sel_q*DATA_W +: DATA_W] : {DATA_W{1'b0}};
    assign m_rresp  = (r_state_q == R_ERR)    ? RESP_DECERR :
                      (r_state_q == R_DATA)   ? s_rresp[rd_sel_q*2 +: 2]
                                              : RESP_OKAY;
    wire r_accept = m_rvalid && m_rready;

    // ------------------------------------------------------ slave wiring
    generate
        genvar gs;
        for (gs = 0; gs < NUM_SLAVES; gs = gs + 1) begin : g_slave
            assign s_awaddr[gs*ADDR_W +: ADDR_W] = wr_addr_q;
            assign s_awprot[gs*3 +: 3]           = wr_prot_q;
            assign s_awvalid[gs] = (w_state_q == W_AW) && !wr_err_q &&
                                   (wr_sel_q == gs[IDX_W-1:0]);
            assign s_wdata[gs*DATA_W +: DATA_W]  = m_wdata;
            assign s_wstrb[gs*(DATA_W/8) +: (DATA_W/8)] = m_wstrb;
            assign s_wvalid[gs]  = (w_state_q == W_W) && !wr_err_q &&
                                   (wr_sel_q == gs[IDX_W-1:0]) && m_wvalid;
            assign s_bready[gs]  = (w_state_q == W_B) && !wr_err_q &&
                                   (wr_sel_q == gs[IDX_W-1:0]) && m_bready;
            assign s_araddr[gs*ADDR_W +: ADDR_W] = rd_addr_q;
            assign s_arprot[gs*3 +: 3]           = rd_prot_q;
            assign s_arvalid[gs] = (r_state_q == R_AR) && !rd_err_q &&
                                   (rd_sel_q == gs[IDX_W-1:0]);
            assign s_rready[gs]  = (r_state_q == R_DATA) && !rd_err_q &&
                                   (rd_sel_q == gs[IDX_W-1:0]) && m_rready;
        end
    endgenerate

    // ------------------------------------------------------------- FSMs
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_state_q <= W_IDLE;
            wr_sel_q  <= {IDX_W{1'b0}};
            wr_err_q  <= 1'b0;
            wr_addr_q <= {ADDR_W{1'b0}};
            wr_prot_q <= 3'b000;
        end else begin
            case (w_state_q)
                W_IDLE: if (aw_accept) begin
                    wr_sel_q  <= aw_idx_c;
                    wr_err_q  <= aw_err_c;
                    wr_addr_q <= m_awaddr;
                    wr_prot_q <= m_awprot;
                    w_state_q <= W_AW;
                end
                W_AW: begin
                    if (wr_err_q)      w_state_q <= W_W;   // sink data ourselves
                    else if (s_aw_hs)  w_state_q <= W_W;
                end
                W_W:  if (w_accept)    w_state_q <= W_B;
                W_B:  if (b_accept)    w_state_q <= W_IDLE;
                default:               w_state_q <= W_IDLE;
            endcase
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_state_q <= R_IDLE;
            rd_sel_q  <= {IDX_W{1'b0}};
            rd_err_q  <= 1'b0;
            rd_addr_q <= {ADDR_W{1'b0}};
            rd_prot_q <= 3'b000;
        end else begin
            case (r_state_q)
                R_IDLE: if (ar_accept) begin
                    rd_sel_q  <= ar_idx_c;
                    rd_err_q  <= ar_err_c;
                    rd_addr_q <= m_araddr;
                    rd_prot_q <= m_arprot;
                    r_state_q <= R_AR;
                end
                R_AR:   r_state_q <= rd_err_q ? R_ERR : (s_ar_hs ? R_DATA : R_AR);
                R_DATA: if (r_accept)  r_state_q <= R_IDLE;
                R_ERR:  if (r_accept)  r_state_q <= R_IDLE;
                default:               r_state_q <= R_IDLE;
            endcase
        end
    end

endmodule

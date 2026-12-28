//============================================================================
// omi_dma_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 10: AXI4-Lite DMA copy engine (single outstanding beat)
//
// Register slave (programmed by the CPU) + AXI4-Lite master (connected
// through omi_axi_lite_arbiter2 in the SoC).  Copies LEN 32-bit words
// from SRC to DST, one read/write pair at a time (no bursts - the OMI
// buses are AXI-Lite).
//
// Register model (byte offsets from BASE_ADDR, 32-bit):
//   0x00 CTRL       [0] START (write 1 = kick; reads back BUSY)
//                   [1] IRQ_EN RW
//   0x04 SRC        RW source byte address (latched at START)
//   0x08 DST        RW destination byte address (latched at START)
//   0x0C LEN        RW length in WORDS (latched at START; 0 = immediate DONE)
//   0x10 STATUS     [0] BUSY (RO), [1] DONE (sticky), [2] ERROR (sticky).
//                   DONE/ERROR are write-1-to-clear.
//   0x14 WORDS_DONE RO completed word count of the current/last transfer
//   0x18 VERSION    RO: 32'h444D_4131 ("DMA1")
//   others/misaligned: SLVERR.  Writes to RO regs (other than STATUS
//   W1C): SLVERR.  START while BUSY: SLVERR.
//
// irq_o = (DONE | ERROR) & IRQ_EN, level.  On a bus error (read or
// write) the engine stops at once, sets ERROR (DONE stays 0), and
// WORDS_DONE holds the count of fully completed words.  SRC/DST/LEN
// writes while busy update the register file only; the running
// transfer uses its START snapshot.
//
// Completion wins a same-cycle W1C: if a STATUS write that clears DONE or
// ERROR commits on the same clock edge that the engine sets that bit, the
// bit stays set (the clear is dropped), so no completion is lost.
//
// Unsupported (not checked by hardware; software must avoid them):
//   - SRC or DST that is not 4-byte aligned. Only the register addresses
//     are checked at START; the transfer uses the raw SRC/DST values.
//   - A transfer whose SRC + 4*LEN or DST + 4*LEN passes 2^32. Address
//     arithmetic is 32-bit and wraps silently to low memory.
//
// Resets: rst_n only.
//============================================================================
`timescale 1ns/1ps

module omi_dma_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_6000,
    parameter [31:0] VERSION = 32'h444D_4131           // "DMA1"
) (
    input  wire clk,
    input  wire rst_n,

    output wire irq_o,             // level: (DONE|ERROR) & IRQ_EN

    // AXI4-Lite register slave port
    input  wire [ADDR_W-1:0]   s_awaddr,
    input  wire [2:0]          s_awprot,
    input  wire                s_awvalid,
    output wire                s_awready,
    input  wire [DATA_W-1:0]   s_wdata,
    input  wire [DATA_W/8-1:0] s_wstrb,
    input  wire                s_wvalid,
    output wire                s_wready,
    output wire [1:0]          s_bresp,
    output wire                s_bvalid,
    input  wire                s_bready,
    input  wire [ADDR_W-1:0]   s_araddr,
    input  wire [2:0]          s_arprot,
    input  wire                s_arvalid,
    output wire                s_arready,
    output wire [DATA_W-1:0]   s_rdata,
    output wire [1:0]          s_rresp,
    output wire                s_rvalid,
    input  wire                s_rready,

    // AXI4-Lite master port (to arbiter)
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

    localparam [1:0] RESP_OKAY   = 2'b00;
    localparam [1:0] RESP_SLVERR = 2'b10;

    function resp_is_err;
        input [1:0] r;
        begin
            resp_is_err = (r == 2'b10) || (r == 2'b11);
        end
    endfunction

    // ------------------------------------------------------------- state
    reg        irq_en_q;
    reg [31:0] src_q, dst_q, len_q;              // register file
    reg [31:0] snap_src_q, snap_dst_q, snap_len_q;
    reg [31:0] idx_q, words_done_q;
    reg [31:0] rdata_q;
    reg        done_q, err_q;

    localparam [2:0] M_IDLE = 3'd0, M_READ_AR = 3'd1, M_READ_W = 3'd2,
                     M_WR_AW = 3'd3, M_WR_B = 3'd4;
    reg [2:0] m_state_q;
    reg       aw_done_q, w_done_q;

    wire busy = (m_state_q != M_IDLE);
    assign irq_o = (done_q || err_q) && irq_en_q;

    // Completion events from the transfer FSM in this cycle. They win over a
    // same-cycle STATUS W1C clear (see header).
    wire fsm_done_set = (m_state_q == M_WR_B) && m_bvalid &&
                        !resp_is_err(m_bresp) && (idx_q + 1'b1 >= snap_len_q);
    wire fsm_err_set  = ((m_state_q == M_READ_W) && m_rvalid && resp_is_err(m_rresp)) ||
                        ((m_state_q == M_WR_B)   && m_bvalid && resp_is_err(m_bresp));

    // --------------------------------------------------------- write chan
    localparam [1:0] W_COLLECT = 2'd0, W_RESP = 2'd1;
    reg [1:0]        w_state_q;
    reg              awd_q, wd_q;
    reg [ADDR_W-1:0] wr_addr_q;
    reg [DATA_W-1:0] wr_data_q;
    reg [DATA_W/8-1:0] wr_strb_q;
    reg [1:0]        wr_resp_q;

    assign s_awready = (w_state_q == W_COLLECT) && !awd_q;
    assign s_wready  = (w_state_q == W_COLLECT) && !wd_q;
    wire aw_accept = s_awvalid && s_awready;
    wire w_accept  = s_wvalid  && s_wready;
    wire wr_commit = (w_state_q == W_COLLECT) &&
                     (awd_q || aw_accept) && (wd_q || w_accept);

    wire [ADDR_W-1:0]    commit_addr = aw_accept ? s_awaddr : wr_addr_q;
    wire [DATA_W-1:0]    commit_data = w_accept  ? s_wdata  : wr_data_q;
    wire [DATA_W/8-1:0]  commit_strb = w_accept  ? s_wstrb  : wr_strb_q;
    wire [ADDR_W-1:0]    commit_off  = commit_addr - BASE_ADDR;

    wire start_kick = wr_commit && (commit_off == 32'h00) &&
                      commit_strb[0] && commit_data[0];

    reg wr_err;
    always @* begin
        wr_err = 1'b0;
        if (commit_addr[1:0] != 2'b00)
            wr_err = 1'b1;
        else begin
            case (commit_off)
                32'h00, 32'h04, 32'h08, 32'h0C, 32'h10: begin end
                default: wr_err = 1'b1;              // WORDS_DONE/VERSION RO, holes
            endcase
        end
        if (start_kick && busy)
            wr_err = 1'b1;                           // START while BUSY rejected
    end
    wire [1:0] commit_resp = wr_err ? RESP_SLVERR : RESP_OKAY;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_state_q <= W_COLLECT;
            awd_q <= 1'b0; wd_q <= 1'b0;
            wr_addr_q <= {ADDR_W{1'b0}};
            wr_data_q <= {DATA_W{1'b0}};
            wr_strb_q <= {(DATA_W/8){1'b0}};
            wr_resp_q <= RESP_OKAY;
        end else begin
            case (w_state_q)
                W_COLLECT: begin
                    if (aw_accept) begin wr_addr_q <= s_awaddr; awd_q <= 1'b1; end
                    if (w_accept)  begin wr_data_q <= s_wdata;  wr_strb_q <= s_wstrb; wd_q <= 1'b1; end
                    if (wr_commit) begin
                        wr_resp_q <= commit_resp;
                        w_state_q <= W_RESP;
                    end
                end
                W_RESP: if (s_bvalid && s_bready) begin
                    w_state_q <= W_COLLECT;
                    awd_q <= 1'b0; wd_q <= 1'b0;
                end
                default: w_state_q <= W_COLLECT;
            endcase
        end
    end
    assign s_bvalid = (w_state_q == W_RESP);
    assign s_bresp  = wr_resp_q;

    // ---------------------------------------------------------- read chan
    localparam [0:0] R_IDLE = 1'd0, R_RESP = 1'd1;
    reg              r_state_q;
    reg [ADDR_W-1:0] rd_addr_q;

    assign s_arready = (r_state_q == R_IDLE);
    wire ar_accept = s_arvalid && s_arready;
    wire [ADDR_W-1:0] rd_off = rd_addr_q - BASE_ADDR;
    wire              rd_hs  = s_rvalid && s_rready;

    reg [DATA_W-1:0] rd_data;
    reg [1:0]        rd_resp;
    always @* begin
        rd_resp = RESP_OKAY;
        case (rd_off)
            32'h00: rd_data = {30'b0, irq_en_q, busy};
            32'h04: rd_data = src_q;
            32'h08: rd_data = dst_q;
            32'h0C: rd_data = len_q;
            32'h10: rd_data = {29'b0, err_q, done_q, busy};
            32'h14: rd_data = words_done_q;
            32'h18: rd_data = VERSION;
            default: begin rd_data = {DATA_W{1'b0}}; rd_resp = RESP_SLVERR; end
        endcase
        if (rd_addr_q[1:0] != 2'b00) begin
            rd_data = {DATA_W{1'b0}};
            rd_resp = RESP_SLVERR;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_state_q <= R_IDLE;
            rd_addr_q <= {ADDR_W{1'b0}};
        end else begin
            case (r_state_q)
                R_IDLE: if (ar_accept) begin
                    rd_addr_q <= s_araddr;
                    r_state_q <= R_RESP;
                end
                R_RESP: if (rd_hs)
                    r_state_q <= R_IDLE;
                default: r_state_q <= R_IDLE;
            endcase
        end
    end
    assign s_rvalid = (r_state_q == R_RESP);
    assign s_rdata  = rd_data;
    assign s_rresp  = rd_resp;

    // ------------------------------------------------------------ master ch
    wire [31:0] cur_src = snap_src_q + (idx_q << 2);
    wire [31:0] cur_dst = snap_dst_q + (idx_q << 2);

    assign m_arvalid = (m_state_q == M_READ_AR);
    assign m_araddr  = cur_src;
    assign m_arprot  = 3'b000;
    assign m_rready  = (m_state_q == M_READ_W);

    assign m_awvalid = (m_state_q == M_WR_AW) && !aw_done_q;
    assign m_awaddr  = cur_dst;
    assign m_awprot  = 3'b000;
    assign m_wvalid  = (m_state_q == M_WR_AW) && !w_done_q;
    assign m_wdata   = rdata_q;
    assign m_wstrb   = 4'b1111;
    assign m_bready  = (m_state_q == M_WR_B);

    // ------------------------------------------- datapath sequential logic
    // Priority: master FSM transitions (incl. DONE/ERROR set) below, then
    // register writes.  A STATUS W1C in the same cycle as a completion does
    // not clear that completion's bit (documented in header).
    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_en_q     <= 1'b0;
            src_q        <= 32'h0;
            dst_q        <= 32'h0;
            len_q        <= 32'h0;
            snap_src_q   <= 32'h0;
            snap_dst_q   <= 32'h0;
            snap_len_q   <= 32'h0;
            idx_q        <= 32'h0;
            words_done_q <= 32'h0;
            rdata_q      <= 32'h0;
            done_q       <= 1'b0;
            err_q        <= 1'b0;
            m_state_q    <= M_IDLE;
            aw_done_q    <= 1'b0;
            w_done_q     <= 1'b0;
        end else begin
            // 1) transfer FSM (lowest priority)
            case (m_state_q)
                M_IDLE: begin
                    aw_done_q <= 1'b0;
                    w_done_q  <= 1'b0;
                end
                M_READ_AR: begin
                    if (m_arready)
                        m_state_q <= M_READ_W;
                end
                M_READ_W: begin
                    if (m_rvalid) begin
                        if (resp_is_err(m_rresp)) begin
                            err_q     <= 1'b1;
                            m_state_q <= M_IDLE;
                        end else begin
                            rdata_q   <= m_rdata;
                            m_state_q <= M_WR_AW;
                        end
                    end
                end
                M_WR_AW: begin
                    if (m_awvalid && m_awready) aw_done_q <= 1'b1;
                    if (m_wvalid  && m_wready)  w_done_q  <= 1'b1;
                    if ((aw_done_q || (m_awvalid && m_awready)) &&
                        (w_done_q  || (m_wvalid  && m_wready)))
                        m_state_q <= M_WR_B;
                end
                M_WR_B: begin
                    if (m_bvalid) begin
                        aw_done_q <= 1'b0;   // consumed; re-arm for next word
                        w_done_q  <= 1'b0;
                        if (resp_is_err(m_bresp)) begin
                            err_q     <= 1'b1;
                            m_state_q <= M_IDLE;
                        end else begin
                            words_done_q <= words_done_q + 1'b1;
                            if (idx_q + 1'b1 >= snap_len_q) begin
                                done_q    <= 1'b1;
                                m_state_q <= M_IDLE;
                            end else begin
                                idx_q     <= idx_q + 1'b1;
                                m_state_q <= M_READ_AR;
                            end
                        end
                    end
                end
                default: m_state_q <= M_IDLE;
            endcase

            // 2) register writes / START kick (highest priority)
            if (wr_commit && !wr_err) begin
                case (commit_off)
                    32'h00: begin
                        if (commit_strb[0]) begin
                            irq_en_q <= commit_data[1];
                            if (commit_data[0]) begin
                                // snapshot + (re)start; busy case filtered by wr_err
                                snap_src_q   <= src_q;
                                snap_dst_q   <= dst_q;
                                snap_len_q   <= len_q;
                                idx_q        <= 32'h0;
                                words_done_q <= 32'h0;
                                done_q       <= 1'b0;
                                err_q        <= 1'b0;
                                if (len_q == 32'h0)
                                    done_q <= 1'b1;        // zero-length: immediate DONE
                                else
                                    m_state_q <= M_READ_AR;
                            end
                        end
                    end
                    32'h04: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b]) src_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    32'h08: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b]) dst_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    32'h0C: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b]) len_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    32'h10: begin
                        if (commit_strb[0]) begin
                            // A clear loses to a completion in the same cycle.
                            if (commit_data[1] && !fsm_done_set) done_q <= 1'b0;
                            if (commit_data[2] && !fsm_err_set)  err_q  <= 1'b0;
                        end
                    end
                    default: begin end
                endcase
            end
        end
    end

endmodule

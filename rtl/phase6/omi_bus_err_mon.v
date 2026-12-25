//============================================================================
// omi_bus_err_mon.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 6: bus error monitor (snoop + AXI-Lite log registers)
//
// Why this exists: PicoRV32's picorv32_axi_adapter has no BRESP/RRESP
// inputs, so AXI error responses (DECERR from the interconnect, SLVERR
// from a locked security register, a write to ROM, ...) are invisible to
// the core - the faulting instruction "completes" and execution resumes.
// The core's internal buserror IRQ only covers unaligned accesses.
//
// This block snoops the CPU master port (the same signals that feed the
// interconnect) and turns error responses into an observable interrupt:
//
//   * On a B handshake with BRESP != OKAY: latch {AWADDR, WDATA, BRESP},
//     is_write=1.  On an R handshake with RRESP != OKAY: latch
//     {ARADDR, RDATA, RRESP}, is_write=0.  (Addresses/data are latched at
//     their own handshakes, mirroring the interconnect's discipline.)
//   * Sets ERR_STICKY, increments ERR_COUNT, and asserts irq_o (level)
//     while ERR_STICKY & CTRL.IRQ_EN.  In omi_soc_top this drives CPU
//     irq[5] directly (it is generated at the CPU bus interface, so it
//     does not go through the peripheral INTC).
//   * Latest error wins: if several errors occur before firmware reads
//     the log, the latch registers hold the most recent one and
//     ERR_COUNT holds the total.
//
// Register map (byte offsets from BASE_ADDR, 32-bit, AXI-Lite slave):
//   0x00 ERR_STATUS  RO: [0] STICKY, [1] IS_WRITE, [3:2] RESP (BRESP/RRESP
//                    of the latched error).  READING it returns the
//                    current flags and THEN clears STICKY (irq_o drops);
//                    IS_WRITE/RESP remain as the last latched error's
//                    fields (meaningful only while STICKY=1), and the
//                    ADDR/DATA latch registers remain readable after the
//                    clear until the next error overwrites them.
//   0x04 ERR_ADDR    RO: address of the latched faulting transaction.
//   0x08 ERR_DATA    RO: WDATA (write) / RDATA (read) of that transaction.
//   0x0C ERR_COUNT   RO: total number of error responses seen since reset.
//   0x10 CTRL        [0] IRQ_EN RW (gates irq_o only; logging always on).
//   0x14 VERSION     RO: 32'h4552_524C ("ERRL").
//   others/misaligned: SLVERR (and, like any error response on the bus,
//   that SLVERR is itself snooped/logged - firmware should not do that).
//
// Handler contract (see ROM handler): on irq[5], read ERR_STATUS first
// (clears the source), then ERR_ADDR/ERR_DATA.  The read-clear is guarded
// by the pre-edge STICKY value so a fresh error landing on the very cycle
// of the STATUS read handshake is not lost (snoop-set has priority over
// read-clear within the cycle; the returned STATUS then reflects the
// previous error - latest-wins race, documented above).
//
// Resets: rst_n only.  (Logging state is diagnostic, not security state;
// the authoritative lock semantics remain in omi_sec_ctrl.)
//============================================================================
`timescale 1ns/1ps

module omi_bus_err_mon #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_4000,
    parameter [31:0] VERSION = 32'h4552_524C           // "ERRL"
) (
    input  wire clk,
    input  wire rst_n,

    // ---------------- snoop port: CPU AXI-Lite master signals ----------
    input  wire [ADDR_W-1:0]   sn_awaddr,
    input  wire                sn_awvalid,
    input  wire                sn_awready,
    input  wire [DATA_W-1:0]   sn_wdata,
    input  wire                sn_wvalid,
    input  wire                sn_wready,
    input  wire [1:0]          sn_bresp,
    input  wire                sn_bvalid,
    input  wire                sn_bready,
    input  wire [ADDR_W-1:0]   sn_araddr,
    input  wire                sn_arvalid,
    input  wire                sn_arready,
    input  wire [DATA_W-1:0]   sn_rdata,
    input  wire [1:0]          sn_rresp,
    input  wire                sn_rvalid,
    input  wire                sn_rready,

    output wire                irq_o,       // level: STICKY & IRQ_EN

    // ---------------- AXI4-Lite slave port (log registers) -------------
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
    input  wire                s_rready
);

    localparam [1:0] RESP_OKAY   = 2'b00;
    localparam [1:0] RESP_SLVERR = 2'b10;

    // ------------------------------------------------------------- state
    reg                  sticky_q;
    reg                  is_write_q;
    reg [1:0]            err_resp_q;
    reg [ADDR_W-1:0]     err_addr_q;
    reg [DATA_W-1:0]     err_data_q;
    reg [31:0]           err_count_q;
    reg                  irq_en_q;

    // snoop-side transaction latches
    reg [ADDR_W-1:0]     sn_awaddr_q;
    reg [ADDR_W-1:0]     sn_araddr_q;
    reg [DATA_W-1:0]     sn_wdata_q;

    assign irq_o = sticky_q & irq_en_q;

    wire sn_aw_hs = sn_awvalid & sn_awready;
    wire sn_w_hs  = sn_wvalid  & sn_wready;
    wire sn_b_hs  = sn_bvalid  & sn_bready;
    wire sn_ar_hs = sn_arvalid & sn_arready;
    wire sn_r_hs  = sn_rvalid  & sn_rready;
    wire sn_wr_err = sn_b_hs & (sn_bresp != RESP_OKAY);
    wire sn_rd_err = sn_r_hs & (sn_rresp != RESP_OKAY);

    // --------------------------------------------------------- write chan
    localparam [1:0] W_COLLECT = 2'd0, W_RESP = 2'd1;
    reg [1:0]        w_state_q;
    reg              aw_done_q, w_done_q;
    reg [ADDR_W-1:0] wr_addr_q;
    reg [DATA_W-1:0] wr_data_q;
    reg [DATA_W/8-1:0] wr_strb_q;
    reg [1:0]        wr_resp_q;

    assign s_awready = (w_state_q == W_COLLECT) && !aw_done_q;
    assign s_wready  = (w_state_q == W_COLLECT) && !w_done_q;
    wire aw_accept = s_awvalid && s_awready;
    wire w_accept  = s_wvalid  && s_wready;
    wire wr_commit = (w_state_q == W_COLLECT) &&
                     (aw_done_q || aw_accept) && (w_done_q || w_accept);

    wire [ADDR_W-1:0]    commit_addr = aw_accept ? s_awaddr : wr_addr_q;
    wire [DATA_W-1:0]    commit_data = w_accept  ? s_wdata  : wr_data_q;
    wire [DATA_W/8-1:0]  commit_strb = w_accept  ? s_wstrb  : wr_strb_q;
    wire [ADDR_W-1:0]    commit_off  = commit_addr - BASE_ADDR;

    reg wr_err;
    always @* begin
        wr_err = 1'b0;
        if (commit_addr[1:0] != 2'b00)
            wr_err = 1'b1;
        else begin
            case (commit_off)
                32'h10: begin end                        // CTRL
                default: wr_err = 1'b1;                  // log regs are RO
            endcase
        end
    end
    wire [1:0] commit_resp = wr_err ? RESP_SLVERR : RESP_OKAY;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_state_q <= W_COLLECT;
            aw_done_q <= 1'b0;
            w_done_q  <= 1'b0;
            wr_addr_q <= {ADDR_W{1'b0}};
            wr_data_q <= {DATA_W{1'b0}};
            wr_strb_q <= {(DATA_W/8){1'b0}};
            wr_resp_q <= RESP_OKAY;
        end else begin
            case (w_state_q)
                W_COLLECT: begin
                    if (aw_accept) begin wr_addr_q <= s_awaddr; aw_done_q <= 1'b1; end
                    if (w_accept)  begin wr_data_q <= s_wdata;  wr_strb_q <= s_wstrb; w_done_q <= 1'b1; end
                    if (wr_commit) begin
                        wr_resp_q <= commit_resp;
                        w_state_q <= W_RESP;
                    end
                end
                W_RESP: if (s_bvalid && s_bready) begin
                    w_state_q <= W_COLLECT;
                    aw_done_q <= 1'b0;
                    w_done_q  <= 1'b0;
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
            32'h00: rd_data = {28'b0, err_resp_q, is_write_q, sticky_q};
            32'h04: rd_data = err_addr_q;
            32'h08: rd_data = err_data_q;
            32'h0C: rd_data = err_count_q;
            32'h10: rd_data = {31'b0, irq_en_q};
            32'h14: rd_data = VERSION;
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

    // ------------------------------ snoop + log sequential logic
    // Priority within a cycle: snoop address/data latches < STATUS
    // read-clear < snoop error set (wins over clear) < CTRL write.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sticky_q    <= 1'b0;
            is_write_q  <= 1'b0;
            err_resp_q  <= RESP_OKAY;
            err_addr_q  <= {ADDR_W{1'b0}};
            err_data_q  <= {DATA_W{1'b0}};
            err_count_q <= 32'd0;
            irq_en_q    <= 1'b0;
            sn_awaddr_q <= {ADDR_W{1'b0}};
            sn_araddr_q <= {ADDR_W{1'b0}};
            sn_wdata_q  <= {DATA_W{1'b0}};
        end else begin
            if (sn_aw_hs) sn_awaddr_q <= sn_awaddr;
            if (sn_w_hs)  sn_wdata_q  <= sn_wdata;
            if (sn_ar_hs) sn_araddr_q <= sn_araddr;

            // STATUS read-clear (guarded by pre-edge STICKY, see header)
            if ((r_state_q == R_RESP) && rd_hs && (rd_off == 32'h00) && sticky_q)
                sticky_q <= 1'b0;

            // snoop error capture (highest priority for log state)
            if (sn_wr_err) begin
                sticky_q    <= 1'b1;
                is_write_q  <= 1'b1;
                err_resp_q  <= sn_bresp;
                err_addr_q  <= sn_awaddr_q;
                err_data_q  <= sn_wdata_q;
                err_count_q <= err_count_q + 1'b1;
            end else if (sn_rd_err) begin
                sticky_q    <= 1'b1;
                is_write_q  <= 1'b0;
                err_resp_q  <= sn_rresp;
                err_addr_q  <= sn_araddr_q;
                err_data_q  <= sn_rdata;
                err_count_q <= err_count_q + 1'b1;
            end

            // CTRL write
            if (wr_commit && !wr_err && (commit_off == 32'h10) && commit_strb[0])
                irq_en_q <= commit_data[0];
        end
    end

endmodule

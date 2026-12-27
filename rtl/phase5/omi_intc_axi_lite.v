//============================================================================
// omi_intc_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 5: AXI4-Lite interrupt controller (PLIC-lite)
//
// Aggregates level-sensitive peripheral IRQ sources behind per-source
// enables and a global enable, producing one gated level line per source
// for the CPU (PicoRV32 irq[3] = source 0 = timer, irq[4] = source 1 =
// UART RX, irq[6] = source 2 = GPIO, irq[7] = source 3 = DMA,
// irq[8] = source 4 = SPI in the OMI top level).  The handler reads the
// CPU q1 pending mask (PicoRV32 has a built-in pending register) to find
// which sources fired, services them (clearing the source itself, e.g.
// timer STATUS read / UART DATA read), and returns with retirq.  If a
// source is still asserted when the handler returns, the CPU simply
// re-enters - which is why handlers MUST clear their source.
//
// Phase 12 adds PLIC-style priority + claim/complete (back-compatible:
// priorities reset to 0 = unclaimable, and the q1 flow above is
// unchanged): PRIOi registers give per-source priority (higher wins,
// ties go to the lowest index, 0 = never selected by CLAIM).  Reading
// CLAIM returns (highest-priority pending & enabled & not-in-service
// source index + 1), or 0 if none, and marks that source in-service:
// its PENDING bit and irq_o line drop until firmware writes the same
// id to CLAIM (COMPLETE).  CLAIM operates regardless of GLOBAL_EN
// (like PENDING); completing an id that is not in service is a no-op.
//
// Register map (byte offsets from BASE_ADDR, 32-bit):
//   0x00 CTRL       [0] GLOBAL_EN RW (0 at reset: all outputs gated off)
//   0x04 ENABLE     RW per-source enable mask (bit i = source i)
//   0x08 PENDING    RO: irq_i & ENABLE, per source (GLOBAL_EN-independent,
//                   so firmware can see what is knocking before opening
//                   the gate)
//   0x0C VERSION    RO: 32'h494E_5443 ("INTC")
//   0x10 EOI_COUNT  RO: count of EOI rising-edge events seen (diagnostic;
//                   increments once per cycle in which any eoi_i bit rises)
//   0x14 CLAIM      R: claim highest-priority pending source (id+1, or 0),
//                   marking it in-service.  W: COMPLETE (write id back to
//                   release the in-service mark).
//   0x18..0x18+4*(NUM_IRQ-1) PRIOi RW: priority of source i (0 at reset)
//   others/misaligned: SLVERR.  Writes to RO regs: SLVERR.
//
// Outputs:
//   irq_o[NUM_IRQ-1:0]    = GLOBAL_EN ? PENDING : 0   (per-source lines)
//   pending_o[NUM_IRQ-1:0] = PENDING = irq_i & ENABLE & ~in_service
//
// EOI input: the CPU asserts eoi (per source bit) for the whole duration
// of the handler.  This block only edge-counts it for observability; it
// does not (and must not) clear level sources.
//
// CPU-side configuration in omi_soc_top: PicoRV32 LATCHED_IRQ has bits
// 3/4 = 0 (level-sensitive, matching these level outputs) and
// MASKED_IRQ = 32'h7 permanently masks the core-internal sources
// (timer=0, ebreak=1, buserror=2) that this SoC does not use.
//
// Resets: rst_n only.
//============================================================================
`timescale 1ns/1ps

module omi_intc_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter integer NUM_IRQ   = 2,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_3000,
    parameter [31:0] VERSION = 32'h494E_5443           // "INTC"
) (
    input  wire clk,
    input  wire rst_n,

    input  wire [NUM_IRQ-1:0] irq_i,        // level sources
    input  wire [NUM_IRQ-1:0] eoi_i,        // per-source EOI from CPU
    output wire [NUM_IRQ-1:0] irq_o,        // gated per-source lines to CPU
    output wire [NUM_IRQ-1:0] pending_o,

    // AXI4-Lite slave port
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
    reg                  global_en_q;
    reg [DATA_W-1:0]     enable_q;
    reg [31:0]           eoi_count_q;
    reg [NUM_IRQ-1:0]    eoi_prev_q;
    reg [NUM_IRQ*32-1:0] prio_flat_q;        // PRIOi packed, i*32 +: 32
    reg [NUM_IRQ-1:0]    in_service_q;

    wire [NUM_IRQ-1:0] pending = irq_i & enable_q[NUM_IRQ-1:0] & ~in_service_q;
    assign pending_o = pending;
    assign irq_o     = global_en_q ? pending : {NUM_IRQ{1'b0}};

    // CLAIM candidate: highest PRIO (nonzero) among pending; lowest index on ties
    localparam [31:0] PRIO_END = 32'h18 + NUM_IRQ*4;
    reg [31:0] claim_id_c;
    reg        claim_valid_c;
    reg [31:0] best_prio_c;
    reg [31:0] best_idx_c;
    integer ci;
    always @* begin
        claim_valid_c = 1'b0;
        claim_id_c    = 32'h0;
        best_prio_c   = 32'h0;
        best_idx_c    = 32'h0;
        for (ci = 0; ci < NUM_IRQ; ci = ci + 1) begin
            if (pending[ci] && (prio_flat_q[ci*32 +: 32] > best_prio_c)) begin
                best_prio_c   = prio_flat_q[ci*32 +: 32];
                best_idx_c    = ci;
                claim_valid_c = 1'b1;
                claim_id_c    = ci + 1;
            end
        end
    end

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

    wire prio_wr_sel = (commit_off >= 32'h18) && (commit_off < PRIO_END);
    wire [31:0] prio_wr_idx = (commit_off - 32'h18) >> 2;

    reg wr_err;
    always @* begin
        wr_err = 1'b0;
        if (commit_addr[1:0] != 2'b00)
            wr_err = 1'b1;
        else begin
            case (commit_off)
                32'h00, 32'h04, 32'h14: begin end       // CTRL / ENABLE / COMPLETE
                default: if (!prio_wr_sel) wr_err = 1'b1;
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
            32'h00: rd_data = {31'b0, global_en_q};
            32'h04: rd_data = enable_q;
            32'h08: rd_data = {{(DATA_W-NUM_IRQ){1'b0}}, pending};
            32'h0C: rd_data = VERSION;
            32'h10: rd_data = eoi_count_q;
            32'h14: rd_data = claim_id_c;
            default: begin
                if ((rd_off >= 32'h18) && (rd_off < PRIO_END))
                    rd_data = prio_flat_q[((rd_off - 32'h18) >> 2)*32 +: 32];
                else begin rd_data = {DATA_W{1'b0}}; rd_resp = RESP_SLVERR; end
            end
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
                R_RESP: if (s_rvalid && s_rready)
                    r_state_q <= R_IDLE;
                default: r_state_q <= R_IDLE;
            endcase
        end
    end
    assign s_rvalid = (r_state_q == R_RESP);
    assign s_rdata  = rd_data;
    assign s_rresp  = rd_resp;

    // ------------------------------------------- register sequential logic
    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            global_en_q  <= 1'b0;
            enable_q     <= {DATA_W{1'b0}};
            eoi_count_q  <= 32'd0;
            eoi_prev_q   <= {NUM_IRQ{1'b0}};
            prio_flat_q  <= {NUM_IRQ*32{1'b0}};
            in_service_q <= {NUM_IRQ{1'b0}};
        end else begin
            // CLAIM read side effect: mark the claimed source in-service
            if ((r_state_q == 1'd1) && rd_hs && (rd_off == 32'h14) && claim_valid_c)
                in_service_q[best_idx_c] <= 1'b1;
            // EOI rising-edge event counter (diagnostic)
            eoi_prev_q <= eoi_i;
            if (|(eoi_i & ~eoi_prev_q))
                eoi_count_q <= eoi_count_q + 1'b1;

            if (wr_commit && !wr_err) begin
                case (commit_off)
                    32'h00: if (commit_strb[0])
                        global_en_q <= commit_data[0];
                    32'h04: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b])
                            enable_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    32'h14: if (commit_strb[0] && (commit_data >= 32'd1) &&
                                (commit_data <= NUM_IRQ))
                        in_service_q[commit_data - 1] <= 1'b0;   // COMPLETE
                    default: if (prio_wr_sel)
                        for (b = 0; b < 4; b = b + 1)
                            if (commit_strb[b])
                                prio_flat_q[prio_wr_idx*32 + b*8 +: 8] <= commit_data[b*8 +: 8];
                endcase
            end
        end
    end

endmodule

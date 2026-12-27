//============================================================================
// omi_gpio_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 8: AXI4-Lite general-purpose I/O peripheral
//
// Register model (byte offsets from BASE_ADDR, 32-bit; only the low
// WIDTH bits of each register are meaningful, WIDTH <= 32):
//   0x00 DATA       RW output latch.  Reading DATA returns pin LEVELS:
//                   bits with DIR=1 read back the output latch, bits
//                   with DIR=0 read the synchronised input pin.
//   0x04 DIR        RW pin direction: 1 = output, 0 = input.
//   0x08 INT_EN     RW per-pin rising-edge interrupt enable mask.
//   0x0C INT_STATUS RO/W1C: captured rising-edge flags.  A rising edge
//                   on the synchronised pin sets the bit regardless of
//                   INT_EN/DIR (INT_EN only gates the irq_o output);
//                   writing 1 to a bit clears it.  If a new edge lands
//                   in the same cycle as a clear of the same bit, the
//                   edge wins (the event is not lost).
//   0x10 VERSION    RO: 32'h4750_494F ("GPIO").
//   others/misaligned: SLVERR.  Writes to VERSION: SLVERR.
//
// Pins:
//   gpio_o   = DIR & DATA (disabled drivers read 0 on this net; the pad
//              itself is steered by gpio_oe_o = DIR at the IO boundary)
//   gpio_i   async inputs, passed through a 2-flop synchronizer before
//            any use (DATA readback and edge detect see sync2_q)
//   irq_o    = |(INT_STATUS & INT_EN)   (level; gated again by the INTC)
//
// Edge detect compares sync2_q against its previous value, so a pin
// change takes ~3 clk cycles to reach INT_STATUS.  Glitch filtering
// beyond the synchronizer is intentionally absent (single-cycle pulses
// may or may not be captured - synchronous-input assumption).
//
// Resets: rst_n only (warm reset returns all pins to inputs, latch 0).
//============================================================================
`timescale 1ns/1ps

module omi_gpio_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter integer WIDTH     = 8,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_5000,
    parameter [31:0] VERSION = 32'h4750_494F           // "GPIO"
) (
    input  wire clk,
    input  wire rst_n,

    input  wire [WIDTH-1:0] gpio_i,        // async pin inputs
    output wire [WIDTH-1:0] gpio_o,        // driven levels (DIR=0 bits: 0)
    output wire [WIDTH-1:0] gpio_oe_o,     // pad output enables (= DIR)
    output wire             irq_o,         // level: |(INT_STATUS & INT_EN)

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
    reg [WIDTH-1:0] data_q;        // output latch
    reg [WIDTH-1:0] dir_q;         // 1 = output
    reg [WIDTH-1:0] int_en_q;
    reg [WIDTH-1:0] int_pend_q;

    // input synchronizer + previous sample for edge detect
    reg [WIDTH-1:0] sync1_q, sync2_q, prev_q;

    // DATA readback mux: DIR=1 bits read the latch, DIR=0 bits the pin
    wire [WIDTH-1:0] levels = (data_q & dir_q) | (sync2_q & ~dir_q);
    assign gpio_o  = data_q & dir_q;
    assign gpio_oe_o = dir_q;
    assign irq_o   = |(int_pend_q & int_en_q);

    // rising edges on the synchronised pins (pre-edge values)
    wire [WIDTH-1:0] edge_new = sync2_q & ~prev_q;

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
                32'h00, 32'h04, 32'h08, 32'h0C: begin end   // DATA/DIR/INT_EN/INT_STATUS(W1C)
                default: wr_err = 1'b1;                      // VERSION RO and holes
            endcase
        end
    end
    wire [1:0] commit_resp = wr_err ? RESP_SLVERR : RESP_OKAY;

    // W1C clear mask for INT_STATUS, honouring byte strobes
    reg [WIDTH-1:0] clr_mask;
    always @* begin : clr_mask_calc
        integer cb;
        clr_mask = {WIDTH{1'b0}};
        cb = 0;
        if ((commit_off == 32'h0C) && wr_commit && !wr_err) begin
            for (cb = 0; cb < WIDTH; cb = cb + 1)
                if (commit_strb[cb/8])
                    clr_mask[cb] = commit_data[cb];
        end
    end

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
            32'h00: rd_data = {{(DATA_W-WIDTH){1'b0}}, levels};
            32'h04: rd_data = {{(DATA_W-WIDTH){1'b0}}, dir_q};
            32'h08: rd_data = {{(DATA_W-WIDTH){1'b0}}, int_en_q};
            32'h0C: rd_data = {{(DATA_W-WIDTH){1'b0}}, int_pend_q};
            32'h10: rd_data = VERSION;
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

    // ------------------------------------------- datapath sequential logic
    // synchronizer (own block: sync1 -> sync2 -> prev sample)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync1_q <= {WIDTH{1'b0}};
            sync2_q <= {WIDTH{1'b0}};
            prev_q  <= {WIDTH{1'b0}};
        end else begin
            sync1_q <= gpio_i;
            sync2_q <= sync1_q;
            prev_q  <= sync2_q;
        end
    end

    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_q     <= {WIDTH{1'b0}};
            dir_q      <= {WIDTH{1'b0}};
            int_en_q   <= {WIDTH{1'b0}};
            int_pend_q <= {WIDTH{1'b0}};
        end else begin
            // 1) rising-edge capture (lowest priority)
            int_pend_q <= int_pend_q | edge_new;

            // 2) register writes (highest priority; W1C keeps new edges)
            if (wr_commit && !wr_err) begin
                case (commit_off)
                    32'h00: for (b = 0; b < WIDTH; b = b + 1)
                        if (commit_strb[b/8]) data_q[b] <= commit_data[b];
                    32'h04: for (b = 0; b < WIDTH; b = b + 1)
                        if (commit_strb[b/8]) dir_q[b] <= commit_data[b];
                    32'h08: for (b = 0; b < WIDTH; b = b + 1)
                        if (commit_strb[b/8]) int_en_q[b] <= commit_data[b];
                    32'h0C: int_pend_q <= (int_pend_q & ~clr_mask) | edge_new;
                    default: begin end
                endcase
            end
        end
    end

endmodule

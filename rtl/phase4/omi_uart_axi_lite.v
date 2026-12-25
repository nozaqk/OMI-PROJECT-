//============================================================================
// omi_uart_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 4: AXI4-Lite UART (byte interface, FIFO-less v0.1)
//
// Register model (byte offsets from BASE_ADDR, 32-bit):
//   0x00 DATA     W: transmit low byte (only when TX_READY, else SLVERR)
//                 R: receive byte   (only when RX_VALID, else SLVERR);
//                    a successful read consumes the byte and clears
//                    RX_VALID + OVERRUN.
//   0x04 STATUS   RO: [0] TX_READY, [1] RX_VALID, [2] OVERRUN (sticky:
//                    an RX byte arrived while RX_VALID was still set and
//                    was dropped; cleared by reading DATA),
//                    [3] IRQ_PENDING (= RX_VALID & CTRL.IRQ_EN).
//   0x08 BAUD_DIV RW: stored divisor for the external serial transmitter.
//   0x0C VERSION  RO: 32'h5541_5231 ("UAR1").
//   0x10 CTRL     [0] IRQ_EN RW (Phase 5): gates uart_irq_o = RX_VALID &
//                    IRQ_EN (level interrupt source for the INTC).
//   others/misaligned: SLVERR.
//
// Physical layer (Phase 7): this block is the register-level UART.  A
// transmitted byte is presented as uart_tx_data_o + a 1-cycle
// uart_tx_valid_o strobe to the bit-level transmitter (omi_uart_tx),
// whose baud_div_i is this block's BAUD_DIV register (exported on
// baud_div_o); its tx_busy_o feeds tx_busy_i here so TX_READY follows
// the real serial engine.  Tie tx_busy_i=0 and set TX_BUSY_CYCLES>0 to
// run the byte interface standalone with a modelled busy time (the
// Phase 4 peripheral TB does this).  No FIFO in v0.1 - a write while
// busy is rejected with SLVERR rather than silently dropped; polling
// STATUS bit 0 is the intended flow.
//
// RX path: bytes arrive on rx_data_i with a 1-cycle rx_valid_i strobe
// (from the downstream serial receiver).  With LOOPBACK=1 the last
// transmitted byte is also fed back into the RX buffer - a bring-up /
// self-test strap, useful in simulation and on the bench, NOT a
// production configuration.
//
// Resets: rst_n only (no locked state in this peripheral).
//============================================================================
`timescale 1ns/1ps

module omi_uart_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_1000,
    parameter [31:0] VERSION = 32'h5541_5231,          // "UAR1"
    parameter integer TX_BUSY_CYCLES = 32,             // cycles TX_READY low / byte
    parameter integer LOOPBACK = 0                     // 1 = TX -> RX loopback strap
) (
    input  wire clk,
    input  wire rst_n,

    // serial-side byte interface
    output wire [7:0] uart_tx_data_o,
    output wire       uart_tx_valid_o,     // 1-cycle strobe per transmitted byte
    input  wire       tx_busy_i,           // serial TX busy (Phase 7; tie 0 if modelled)
    output wire [31:0] baud_div_o,         // BAUD_DIV register to the serial engines
    input  wire [7:0] rx_data_i,
    input  wire       rx_valid_i,          // 1-cycle strobe per received byte
    output wire       uart_irq_o,          // level: RX_VALID & IRQ_EN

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
    reg [7:0]  tx_data_q;
    reg        tx_pulse_q;
    reg [31:0] busy_cnt_q;              // TX ready when this reaches 0
    reg [7:0]  rx_data_q;
    reg        rx_valid_q;
    reg        overrun_q;
    reg [31:0] baud_div_q;
    reg        irq_en_q;

    wire tx_ready = (busy_cnt_q == 32'd0) & ~tx_busy_i;
    assign baud_div_o = baud_div_q;

    assign uart_tx_data_o  = tx_data_q;
    assign uart_tx_valid_o = tx_pulse_q;
    assign uart_irq_o      = rx_valid_q & irq_en_q;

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
        if (commit_addr[1:0] != 2'b00) begin
            wr_err = 1'b1;
        end else begin
            case (commit_off)
                32'h00: if (!tx_ready) wr_err = 1'b1;   // DATA while busy
                32'h08: begin end                        // BAUD_DIV: always OK
                32'h10: begin end                        // CTRL: always OK
                default: wr_err = 1'b1;                  // STATUS/VERSION RO, holes
            endcase
        end
    end
    wire [1:0] commit_resp = wr_err ? RESP_SLVERR : RESP_OKAY;
    wire       commit_is_tx = wr_commit && !wr_err && (commit_off == 32'h00);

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
    wire [ADDR_W-1:0] rd_off    = rd_addr_q - BASE_ADDR;
    wire              rd_is_data = (r_state_q == R_RESP) && (rd_off == 32'h00);
    wire              rd_hs      = s_rvalid && s_rready;

    reg [DATA_W-1:0] rd_data;
    reg [1:0]        rd_resp;
    always @* begin
        rd_resp = RESP_OKAY;
        case (rd_off)
            32'h00: begin
                if (rx_valid_q) rd_data = {24'b0, rx_data_q};
                else begin rd_data = {DATA_W{1'b0}}; rd_resp = RESP_SLVERR; end
            end
            32'h04: rd_data = {28'b0, (rx_valid_q & irq_en_q), overrun_q, rx_valid_q, tx_ready};
            32'h08: rd_data = baud_div_q;
            32'h0C: rd_data = VERSION;
            32'h10: rd_data = {31'b0, irq_en_q};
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
    // One block owns tx/rx state.  Priority within a cycle (later wins):
    // countdown < RX injection < read-consume < TX commit < BAUD_DIV write.
    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_data_q  <= 8'h00;
            tx_pulse_q <= 1'b0;
            busy_cnt_q <= 32'd0;
            rx_data_q  <= 8'h00;
            rx_valid_q <= 1'b0;
            overrun_q  <= 1'b0;
            baud_div_q <= 32'd0;
            irq_en_q   <= 1'b0;
        end else begin
            tx_pulse_q <= 1'b0;                          // strobe is 1 cycle
            if (busy_cnt_q != 32'd0)
                busy_cnt_q <= busy_cnt_q - 1'b1;

            // RX injection from the serial receiver
            if (rx_valid_i) begin
                if (!rx_valid_q) begin
                    rx_data_q  <= rx_data_i;
                    rx_valid_q <= 1'b1;
                end else begin
                    overrun_q <= 1'b1;                   // byte dropped
                end
            end

            // Successful DATA read consumes the RX byte
            if (rd_is_data && rd_hs && rx_valid_q) begin
                rx_valid_q <= 1'b0;
                overrun_q  <= 1'b0;
            end

            // TX commit (accepted DATA write)
            if (commit_is_tx) begin
                tx_data_q  <= commit_data[7:0];
                tx_pulse_q <= 1'b1;
                busy_cnt_q <= TX_BUSY_CYCLES[31:0];
                if (LOOPBACK != 0) begin
                    if (!rx_valid_q || (rd_is_data && rd_hs)) begin
                        rx_data_q  <= commit_data[7:0];
                        rx_valid_q <= 1'b1;
                    end else begin
                        overrun_q <= 1'b1;
                    end
                end
            end

            // BAUD_DIV write (byte strobes honoured)
            if (wr_commit && !wr_err && (commit_off == 32'h08)) begin
                for (b = 0; b < 4; b = b + 1)
                    if (commit_strb[b])
                        baud_div_q[b*8 +: 8] <= commit_data[b*8 +: 8];
            end

            // CTRL write (IRQ_EN in byte 0)
            if (wr_commit && !wr_err && (commit_off == 32'h10) && commit_strb[0])
                irq_en_q <= commit_data[0];
        end
    end

endmodule

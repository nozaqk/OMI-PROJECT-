//============================================================================
// omi_timer_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 4: AXI4-Lite timer / counter peripheral
//
// Register model (byte offsets from BASE_ADDR, 32-bit):
//   0x00 CTRL     [0] ENABLE, [1] IRQ_EN (byte 0 strobe honoured)
//   0x04 STATUS   RO: [0] EXPIRED, [1] IRQ_PENDING (= EXPIRED & IRQ_EN).
//                    Reading STATUS returns the current flags and THEN
//                    clears EXPIRED (poll-then-clear idiom; the value
//                    returned still shows the pre-clear flags).
//   0x08 COUNT    RW: counter (stops at COMPARE, see below).
//   0x0C COMPARE  RW: expiry threshold; writing COMPARE clears EXPIRED.
//   0x10 PRESCALE RW: tick every (PRESCALE+1) clk cycles.
//   0x14 VERSION  RO: 32'h5449_4D31 ("TIM1").
//   others/misaligned: SLVERR.
//
// Counting semantics (one-shot):
//   * While ENABLE=1 and EXPIRED=0, COUNT increments once per tick
//     (tick = every PRESCALE+1 cycles).  When COUNT == COMPARE at a tick,
//     EXPIRED is set and COUNT holds its value (timer stops).
//   * COMPARE=0 therefore expires on the first tick after enable.
//   * Reading STATUS clears EXPIRED but does NOT restart counting: at
//     expiry the timer halts until re-armed by writing COMPARE (also
//     clears EXPIRED) or COUNT.  COUNT resumes from its held value, so
//     write COUNT=0 as well for a clean period.  (Without the halt, a
//     still-enabled timer sitting at COUNT==COMPARE would re-expire one
//     cycle after every STATUS read-clear.)
//   * irq_o = EXPIRED & IRQ_EN (level).  In omi_soc_top this is exported
//     as timer_irq_o but not yet wired into the CPU IRQ input - the CPU
//     interrupt path (handler at PROGADDR_IRQ, enable semantics) is
//     Phase 5 work; firmware polls STATUS bit 0 meanwhile.
//
// Priority within one clock (single sequential block): tick/expiry first,
// then read-clear of EXPIRED, then register writes - a write in the same
// cycle as an expiry therefore wins deterministically.
//
// Resets: rst_n only.
//============================================================================
`timescale 1ns/1ps

module omi_timer_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_2000,
    parameter [31:0] VERSION = 32'h5449_4D31           // "TIM1"
) (
    input  wire clk,
    input  wire rst_n,

    output wire timer_irq_o,       // level: EXPIRED & IRQ_EN
    output wire timer_expired_o,   // level: EXPIRED flag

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
    reg        enable_q;
    reg        irq_en_q;
    reg        expired_q;
    reg        halted_q;          // set at expiry; cleared only by re-arm writes
    reg [31:0] count_q;
    reg [31:0] compare_q;
    reg [31:0] prescale_q;
    reg [31:0] presc_cnt_q;

    assign timer_expired_o = expired_q;
    assign timer_irq_o     = expired_q & irq_en_q;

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
                32'h00, 32'h08, 32'h0C, 32'h10: begin end   // CTRL/COUNT/COMPARE/PRESCALE
                default: wr_err = 1'b1;                      // STATUS/VERSION RO, holes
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
            32'h00: rd_data = {30'b0, irq_en_q, enable_q};
            32'h04: rd_data = {30'b0, (expired_q & irq_en_q), expired_q};
            32'h08: rd_data = count_q;
            32'h0C: rd_data = compare_q;
            32'h10: rd_data = prescale_q;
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

    // ------------------------------------------- datapath sequential logic
    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            enable_q   <= 1'b0;
            irq_en_q   <= 1'b0;
            expired_q  <= 1'b0;
            halted_q   <= 1'b0;
            count_q    <= 32'd0;
            compare_q  <= 32'd0;
            prescale_q <= 32'd0;
            presc_cnt_q <= 32'd0;
        end else begin
            // 1) tick / expiry (lowest priority)
            if (enable_q && !expired_q && !halted_q) begin
                if (presc_cnt_q >= prescale_q) begin
                    presc_cnt_q <= 32'd0;
                    if (count_q == compare_q) begin
                        expired_q <= 1'b1;
                        halted_q  <= 1'b1;
                    end else
                        count_q <= count_q + 1'b1;
                end else begin
                    presc_cnt_q <= presc_cnt_q + 1'b1;
                end
            end

            // 2) read-clear of EXPIRED on STATUS read handshake - but only
            //    when EXPIRED was set during this read cycle (the value
            //    being returned).  If expiry lands on this very edge, the
            //    tick above must win, otherwise the flag is lost while
            //    halted_q keeps the timer stopped forever.
            if ((r_state_q == R_RESP) && rd_hs && (rd_off == 32'h04) && expired_q)
                expired_q <= 1'b0;

            // 3) register writes (highest priority)
            if (wr_commit && !wr_err) begin
                case (commit_off)
                    32'h00: begin
                        if (commit_strb[0]) begin
                            enable_q <= commit_data[0];
                            irq_en_q <= commit_data[1];
                        end
                    end
                    32'h08: begin
                        for (b = 0; b < 4; b = b + 1)
                            if (commit_strb[b]) count_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                        halted_q <= 1'b0;       // COUNT write re-arms (tick still gated by EXPIRED)
                    end
                    32'h0C: begin
                        for (b = 0; b < 4; b = b + 1)
                            if (commit_strb[b]) compare_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                        expired_q <= 1'b0;      // writing COMPARE re-arms
                        halted_q  <= 1'b0;
                    end
                    32'h10: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b]) prescale_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    default: begin end
                endcase
            end
        end
    end

endmodule

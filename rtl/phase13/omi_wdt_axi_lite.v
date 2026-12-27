//============================================================================
// omi_wdt_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 13: AXI4-Lite watchdog timer peripheral
//
// A free-running down-counter.  While ENABLE=1 the counter decrements
// once per clock; when it reaches zero the watchdog "fires": EXPIRED is
// set (sticky), the counter holds at 0, a one-cycle pulse is emitted on
// wdt_reset_o (intended for an external reset controller; at SoC top it
// is an output pin - it does not reset this SoC), and - if IRQ_EN=1 -
// the level IRQ wdt_irq_o asserts (via the INTC to the CPU).  Firmware
// must KICK the watchdog (or read STATUS) before the window elapses to
// postpone the next expiry.
//
// Register model (byte offsets from BASE_ADDR, 32-bit):
//   0x00 CTRL     [0] ENABLE, [1] IRQ_EN (byte 0 strobe honoured).
//                    A 0->1 transition of ENABLE loads COUNT from LOAD
//                    and clears EXPIRED (fresh window).
//   0x04 STATUS   RO: [0] EXPIRED, [1] IRQ_PENDING (= EXPIRED & IRQ_EN).
//                    Reading STATUS returns the current flags and THEN
//                    clears EXPIRED (poll-then-clear, like the timer);
//                    the counter is NOT reloaded by the read and stays
//                    halted at 0 until a KICK or ENABLE rising edge
//                    re-arms it (otherwise it would re-expire one cycle
//                    after every read-clear).
//   0x08 COUNT    RO: current down-counter value (holds at 0 once expired,
//                    and frozen while ENABLE=0).
//   0x0C LOAD     RW: reload value, loaded into COUNT on ENABLE rising
//                    edge and on KICK.  Writing LOAD alone does not
//                    disturb the running count.
//   0x10 KICK     WO: any write with byte-0 strobe reloads COUNT from
//                    LOAD and clears EXPIRED (even while ENABLE=0).
//   0x14 VERSION  RO: 32'h5744_5431 ("WDT1").
//   others/misaligned: SLVERR.  Writes to RO regs: SLVERR.
//   Reads of KICK: SLVERR.
//
// Semantics / edge cases:
//   * LOAD=0 expires on the first tick after enable/kick.
//   * Disabling (ENABLE=1->0) freezes COUNT in place; EXPIRED is not
//     affected.  Re-enabling reloads COUNT and clears EXPIRED.
//   * irq_o = EXPIRED & IRQ_EN (level), so flipping IRQ_EN 0->1 while
//     EXPIRED=1 raises the line immediately.
//   * A KICK (or ENABLE rising edge) in the same cycle as the final
//     decrement suppresses that expiry deterministically: the write
//     wins, and no reset pulse is emitted ("kicked just in time").
//   * Priority within one clock (single sequential block): tick/expiry
//     first, then STATUS read-clear, then register writes - a write in
//     the same cycle as an expiry therefore wins deterministically.
//     The STATUS read-clear is guarded by the pre-edge EXPIRED value
//     (same idiom as omi_timer_axi_lite), so an expiry landing exactly
//     on the STATUS-read handshake edge is never lost.
//
// Resets: rst_n only (all registers reset to 0; firmware must write
// LOAD before enabling, unless LOAD=0 expiry is intended).
//============================================================================
`timescale 1ns/1ps

module omi_wdt_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_8000,
    parameter [31:0] VERSION = 32'h5744_5431           // "WDT1"
) (
    input  wire clk,
    input  wire rst_n,

    output wire wdt_irq_o,       // level: EXPIRED & IRQ_EN (to INTC)
    output wire wdt_expired_o,   // level: EXPIRED flag
    output wire wdt_reset_o,     // 1-cycle pulse on expiry (to reset ctl)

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
    reg        reset_pulse_q;
    reg [31:0] count_q;
    reg [31:0] load_q;

    assign wdt_expired_o = expired_q;
    assign wdt_irq_o     = expired_q & irq_en_q;
    assign wdt_reset_o   = reset_pulse_q;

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
                32'h00, 32'h0C, 32'h10: begin end   // CTRL / LOAD / KICK
                default: wr_err = 1'b1;             // STATUS/COUNT/VERSION RO, holes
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
            32'h0C: rd_data = load_q;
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

    // expiry suppression: a KICK or ENABLE-rising write committing this
    // cycle overrides the tick (see header).  expire_now is the tick
    // that takes the counter to zero this cycle.
    wire kick_wr      = wr_commit && !wr_err && (commit_off == 32'h10) && commit_strb[0];
    wire en_rising_wr = wr_commit && !wr_err && (commit_off == 32'h00) &&
                        commit_strb[0] && commit_data[0] && !enable_q;
    wire expire_now   = enable_q && !expired_q && !halted_q &&
                        (count_q <= 32'd1) && !kick_wr && !en_rising_wr;

    // ------------------------------------------- datapath sequential logic
    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            enable_q      <= 1'b0;
            irq_en_q      <= 1'b0;
            expired_q     <= 1'b0;
            halted_q      <= 1'b0;
            reset_pulse_q <= 1'b0;
            count_q       <= 32'd0;
            load_q        <= 32'd0;
        end else begin
            // 1) tick / expiry (lowest priority)
            reset_pulse_q <= 1'b0;
            if (enable_q && !expired_q && !halted_q) begin
                if (expire_now) begin
                    expired_q     <= 1'b1;
                    halted_q      <= 1'b1;
                    reset_pulse_q <= 1'b1;
                    count_q       <= 32'd0;
                end else
                    count_q <= count_q - 1'b1;
            end

            // 2) read-clear of EXPIRED on STATUS read handshake - guarded
            //    by the pre-edge EXPIRED value (see header), so an expiry
            //    landing on this very edge is not lost.
            if ((r_state_q == R_RESP) && rd_hs && (rd_off == 32'h04) && expired_q)
                expired_q <= 1'b0;

            // 3) register writes (highest priority)
            if (wr_commit && !wr_err) begin
                case (commit_off)
                    32'h00: begin
                        if (commit_strb[0]) begin
                            enable_q <= commit_data[0];
                            irq_en_q <= commit_data[1];
                            if (commit_data[0] && !enable_q) begin
                                count_q   <= load_q;    // fresh window
                                expired_q <= 1'b0;
                                halted_q  <= 1'b0;      // re-armed
                            end
                        end
                    end
                    32'h0C: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b]) load_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    32'h10: if (commit_strb[0]) begin   // KICK
                        count_q   <= load_q;
                        expired_q <= 1'b0;
                        halted_q  <= 1'b0;
                    end
                    default: begin end
                endcase
            end
        end
    end

endmodule

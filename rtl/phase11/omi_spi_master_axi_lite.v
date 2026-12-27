//============================================================================
// omi_spi_master_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 11: AXI4-Lite SPI master (single chip-select, 8-bit frames)
//
// Register model (byte offsets from BASE_ADDR, 32-bit):
//   0x00 CTRL       [0] START (write 1 = kick frame; reads back BUSY)
//                   [1] IRQ_EN RW
//                   [2] CPOL  RW sclk idle level (sampled at START)
//                   [3] CPHA  RW clock phase (sampled at START)
//                   [4] LSB_FIRST RW bit order (sampled at START)
//   0x04 DIV        RW sclk divider: sclk period = 2*DIV clk cycles
//                   (DIV=0 treated as 1; sampled at START)
//   0x08 DATA       W: TX byte (low 8 bits).  R: RX byte of the last
//                   completed frame (reading clears RX_VALID).
//                   DATA write while BUSY: SLVERR.
//   0x0C STATUS     [0] BUSY (RO) [1] DONE (sticky, W1C / cleared at START)
//                   [2] RX_VALID (RO, cleared by DATA read)
//                   [3] IRQ_PENDING = DONE & IRQ_EN (RO)
//   0x10 VERSION    RO: 32'h5350_4931 ("SPI1")
//   others/misaligned: SLVERR.  START while BUSY: SLVERR.
//
// Frame semantics: CS (active low) asserts for exactly one 8-bit frame
// (16 sclk edges).  CPHA=0: MOSI bit0 is driven at CS assertion, MISO is
// sampled on leading edges, MOSI advances on trailing edges.
// CPHA=1: MOSI advances on leading edges (bit0 placed on the first),
// MISO is sampled on trailing edges.  (Leading = sclk moving away from
// the CPOL idle level.)  irq_o = DONE & IRQ_EN (level until DONE cleared).
//
// Resets: rst_n only (sclk/CS return to idle: CS high, sclk = CPOL=0).
//============================================================================
`timescale 1ns/1ps

module omi_spi_master_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_7000,
    parameter [31:0] VERSION = 32'h5350_4931           // "SPI1"
) (
    input  wire clk,
    input  wire rst_n,

    output wire        sclk_o,
    output wire        mosi_o,
    input  wire        miso_i,
    output wire        cs_o,               // active low, single slave
    output wire        irq_o,              // level: DONE & IRQ_EN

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
    reg        irq_en_q, cpol_q, cpha_q, lsb_first_q;
    reg [31:0] div_q;
    reg [7:0]  tx_data_q;                  // DATA register (TX)
    reg [7:0]  rx_data_q;                  // last received byte
    reg        done_q, rx_valid_q;

    // transfer snapshot + engine
    reg        snap_cpol_q, snap_cpha_q, snap_lsb_q;
    reg [31:0] snap_div_q;
    reg [7:0]  tx_shift_q;                 // TX byte being shifted out
    reg [7:0]  rx_shift_q;
    reg [3:0]  edge_idx_q;                 // 0..15 sclk edges per frame
    reg [3:0]  driven_q;                   // bits placed on MOSI so far (0..8)
    reg [2:0]  sampled_q;                  // bits sampled from MISO so far
    reg [31:0] phase_cnt_q;
    reg        phase_level_q;              // 0 = sclk at idle (CPOL)
    reg        mosi_q;
    reg        busy_q;

    assign sclk_o = snap_cpol_q ^ phase_level_q;
    assign mosi_o = mosi_q;
    assign cs_o   = busy_q ? 1'b0 : 1'b1;
    assign irq_o  = done_q && irq_en_q;

    wire [31:0] div_eff = (snap_div_q == 32'h0) ? 32'd1 : snap_div_q;
    wire tick = busy_q && (phase_cnt_q >= (div_eff - 1'b1));

    // bit helpers
    function [7:0] bit_at;
        input [7:0] v;
        input integer idx;
        input lsb;
        begin
            bit_at = lsb ? v[idx] : v[7 - idx];
        end
    endfunction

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
    wire data_write = wr_commit && (commit_off == 32'h08);

    reg wr_err;
    always @* begin
        wr_err = 1'b0;
        if (commit_addr[1:0] != 2'b00)
            wr_err = 1'b1;
        else begin
            case (commit_off)
                32'h00, 32'h04, 32'h08, 32'h0C: begin end
                default: wr_err = 1'b1;              // VERSION RO and holes
            endcase
        end
        if ((start_kick || data_write) && busy_q)
            wr_err = 1'b1;                           // no kick/load mid-frame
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
            32'h00: rd_data = {27'b0, lsb_first_q, cpha_q, cpol_q, irq_en_q, busy_q};
            32'h04: rd_data = div_q;
            32'h08: rd_data = {24'b0, rx_data_q};
            32'h0C: rd_data = {28'b0, (done_q & irq_en_q), rx_valid_q, done_q, busy_q};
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
    // Priority: bit engine (lowest), STATUS read-clears (mid), register
    // writes / START (highest).  A START in the completion cycle wins.
    integer b;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_en_q     <= 1'b0;
            cpol_q       <= 1'b0;
            cpha_q       <= 1'b0;
            lsb_first_q  <= 1'b0;
            div_q        <= 32'h1;
            tx_data_q    <= 8'h0;
            rx_data_q    <= 8'h0;
            done_q       <= 1'b0;
            rx_valid_q   <= 1'b0;
            snap_cpol_q  <= 1'b0;
            snap_cpha_q  <= 1'b0;
            snap_lsb_q   <= 1'b0;
            snap_div_q   <= 32'h1;
            tx_shift_q   <= 8'h0;
            rx_shift_q   <= 8'h0;
            edge_idx_q   <= 4'h0;
            driven_q     <= 4'h0;
            sampled_q    <= 3'h0;
            phase_cnt_q  <= 32'h0;
            phase_level_q<= 1'b0;
            mosi_q       <= 1'b0;
            busy_q       <= 1'b0;
        end else begin
            // 1) bit engine: one sclk edge per tick
            if (tick) begin
                phase_cnt_q   <= 32'h0;
                phase_level_q <= ~phase_level_q;
                if (edge_idx_q == 4'd15) begin
                    // frame complete: CS rises, sclk back at idle.
                    // CPHA=1 takes its 8th sample on this final edge.
                    busy_q     <= 1'b0;
                    done_q     <= 1'b1;
                    rx_valid_q <= 1'b1;
                    if (snap_cpha_q)
                        rx_data_q <= snap_lsb_q ? {miso_i, rx_shift_q[6:0]}
                                                 : {rx_shift_q[7:1], miso_i};
                    else
                        rx_data_q <= rx_shift_q;
                end else begin
                    edge_idx_q <= edge_idx_q + 1'b1;
                    // even edge_idx = leading, odd = trailing
                    if (!snap_cpha_q) begin
                        if (!edge_idx_q[0]) begin        // leading: sample MISO
                            if (snap_lsb_q)
                                rx_shift_q[sampled_q] <= miso_i;
                            else
                                rx_shift_q[7 - sampled_q] <= miso_i;
                            sampled_q <= sampled_q + 1'b1;
                        end else if (driven_q < 4'd8) begin  // trailing: advance MOSI
                            mosi_q   <= bit_at(tx_shift_q, driven_q, snap_lsb_q);
                            driven_q <= driven_q + 1'b1;
                        end
                    end else begin
                        if (!edge_idx_q[0]) begin        // leading: advance MOSI
                            mosi_q   <= bit_at(tx_shift_q, driven_q, snap_lsb_q);
                            if (driven_q < 3'd7)
                                driven_q <= driven_q + 1'b1;
                        end else begin                   // trailing: sample MISO
                            if (snap_lsb_q)
                                rx_shift_q[sampled_q] <= miso_i;
                            else
                                rx_shift_q[7 - sampled_q] <= miso_i;
                            sampled_q <= sampled_q + 1'b1;
                        end
                    end
                end
            end else if (busy_q) begin
                phase_cnt_q <= phase_cnt_q + 1'b1;
            end

            // 2) read side-effects: DATA read clears RX_VALID (value still
            //    returned), STATUS is plain RO here (DONE cleared by W1C)
            if ((r_state_q == R_RESP) && rd_hs && (rd_off == 32'h08))
                rx_valid_q <= 1'b0;

            // 3) register writes / START kick (highest priority)
            if (wr_commit && !wr_err) begin
                case (commit_off)
                    32'h00: begin
                        if (commit_strb[0]) begin
                            irq_en_q    <= commit_data[1];
                            cpol_q      <= commit_data[2];
                            cpha_q      <= commit_data[3];
                            lsb_first_q <= commit_data[4];
                            if (commit_data[0]) begin
                                snap_cpol_q   <= commit_data[2];
                                snap_cpha_q   <= commit_data[3];
                                snap_lsb_q    <= commit_data[4];
                                snap_div_q    <= div_q;
                                tx_shift_q    <= tx_data_q;
                                rx_shift_q    <= 8'h0;
                                edge_idx_q    <= 4'h0;
                                sampled_q     <= 3'h0;
                                phase_cnt_q   <= 32'h0;
                                phase_level_q <= 1'b0;
                                busy_q        <= 1'b1;
                                done_q        <= 1'b0;
                                if (!commit_data[3]) begin
                                    // CPHA=0: drive bit0 before first leading edge
                                    mosi_q   <= bit_at(tx_data_q, 0, commit_data[4]);
                                    driven_q <= 4'd1;
                                end else begin
                                    mosi_q   <= 1'b0;
                                    driven_q <= 4'd0;
                                end
                            end
                        end
                    end
                    32'h04: for (b = 0; b < 4; b = b + 1)
                        if (commit_strb[b]) div_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                    32'h08: if (commit_strb[0]) tx_data_q <= commit_data[7:0];
                    32'h0C: if (commit_strb[0] && commit_data[1]) done_q <= 1'b0;
                    default: begin end
                endcase
            end
        end
    end

endmodule

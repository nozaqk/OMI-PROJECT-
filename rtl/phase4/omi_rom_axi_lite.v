//============================================================================
// omi_rom_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 4: AXI4-Lite mask-ROM slave (boot block)
//
// The boot ROM is the first code executed after reset (PROGADDR_RESET
// points here).  In this model its contents come from INIT_FILE via
// $readmemh - the simulation stand-in for mask-programmed ROM contents.
// The boot code copies the application image from ROM+0x1000 into SRAM
// and jumps to it (see tools/make_demo_firmware.py).
//
// Protocol: reads behave exactly like omi_sram_axi_lite reads.  ANY write
// is rejected with SLVERR (a mask ROM has no write path - returning an
// error instead of silently dropping the store makes firmware bugs
// observable once the error-aware adapter exists; see ARCHITECTURE.md).
// Reads beyond DEPTH (possible if the interconnect window is larger than
// the ROM) also return SLVERR.
//============================================================================
`timescale 1ns/1ps

module omi_rom_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter integer DEPTH     = 4096,             // words (power of two)
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h2000_0000,
    parameter INIT_FILE = ""
) (
    input  wire clk,
    input  wire rst_n,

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
    localparam integer IDX_W = $clog2(DEPTH);
    localparam integer OFF_W = $clog2(DEPTH*4);

    reg [DATA_W-1:0] mem [0:DEPTH-1];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < DEPTH; init_i = init_i + 1)
            mem[init_i] = {DATA_W{1'b0}};
        if (INIT_FILE != "")
            $readmemh(INIT_FILE, mem);
    end

    function [1:0] range_resp;
        input [ADDR_W-1:0] addr;
        reg [ADDR_W-1:0] off;
        begin
            off = addr - BASE_ADDR;
            if ((addr[1:0] != 2'b00) || (off >= DEPTH*4))
                range_resp = RESP_SLVERR;
            else
                range_resp = RESP_OKAY;
        end
    endfunction

    function [IDX_W-1:0] word_idx;
        input [ADDR_W-1:0] addr;
        reg [ADDR_W-1:0] off;
        begin
            off      = addr - BASE_ADDR;
            word_idx = off[OFF_W-1:2];
        end
    endfunction

    // --------------------------------------------------------- write chan
    // Collect AW+W in any order, then respond SLVERR.  Nothing is stored.
    localparam [1:0] W_COLLECT = 2'd0, W_RESP = 2'd1;
    reg [1:0]        w_state_q;
    reg              aw_done_q, w_done_q;

    assign s_awready = (w_state_q == W_COLLECT) && !aw_done_q;
    assign s_wready  = (w_state_q == W_COLLECT) && !w_done_q;
    wire aw_accept = s_awvalid && s_awready;
    wire w_accept  = s_wvalid  && s_wready;
    wire wr_commit = (w_state_q == W_COLLECT) &&
                     (aw_done_q || aw_accept) && (w_done_q || w_accept);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_state_q <= W_COLLECT;
            aw_done_q <= 1'b0;
            w_done_q  <= 1'b0;
        end else begin
            case (w_state_q)
                W_COLLECT: begin
                    if (aw_accept) aw_done_q <= 1'b1;
                    if (w_accept)  w_done_q  <= 1'b1;
                    if (wr_commit) w_state_q <= W_RESP;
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
    assign s_bresp  = RESP_SLVERR;

    // ---------------------------------------------------------- read chan
    localparam [0:0] R_IDLE = 1'd0, R_RESP = 1'd1;
    reg              r_state_q;
    reg [ADDR_W-1:0] rd_addr_q;

    assign s_arready = (r_state_q == R_IDLE);
    wire ar_accept = s_arvalid && s_arready;
    wire [1:0] rd_resp = range_resp(rd_addr_q);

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
    assign s_rresp  = rd_resp;
    assign s_rdata  = (rd_resp == RESP_OKAY) ? mem[word_idx(rd_addr_q)]
                                             : {DATA_W{1'b0}};

endmodule

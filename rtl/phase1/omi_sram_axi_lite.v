//============================================================================
// omi_sram_axi_lite.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 1: AXI4-Lite SRAM slave (system memory / boot image store)
//
// Behavioural/verifiable model of the OMI internal SRAM:
//   * DEPTH 32-bit words at BASE_ADDR (byte address), power-of-two DEPTH,
//     DEPTH a multiple of 512 words.
//   * AW and W accepted independently, in any order (the interconnect
//     forwards AW first, but this slave does not rely on that).
//   * Byte strobes honoured on writes; reads return the full word.
//   * Misaligned addresses and offsets beyond DEPTH return SLVERR and
//     perform no access (the interconnect has already range-checked the
//     window, this is defence in depth for a misconfigured map).
//   * INIT_FILE (optional, simulation init): $readmemh image loaded at
//     time 0.  Empty string = zero-filled memory.
//
// Two storage implementations, selected by the SYNTHESIS macro:
//   * Simulation (SYNTHESIS undefined, Icarus/Verilator): behavioural array
//     `mem`.  Testbenches reference `dut.u_sram0.mem` hierarchically, so the
//     name must not change.
//   * Synthesis (SYNTHESIS defined, OpenLane): banks of Sky130 OpenRAM
//     2 KB macros (sky130_sram_2kbyte_1rw1r_32x512_8, 512 words each).
//     Bank select = upper word-index bits.  Writes use the RW port (csb0,
//     web0 low, wmask0 = byte strobes), reads use the R port (csb1, addr1).
//
// Timing is identical in both implementations: the AR address is captured
// on the accepting clock edge and the read data is valid from the next
// cycle onward, held until the next accepted read.  The AXI-Lite wrapper
// FSMs are the same for both.  The macros are synchronous, so the sim model
// is also a registered read (sim_dout_q), which keeps the two paths
// cycle-equivalent.
//
// AXI-Lite response encodings: OKAY=2'b00, SLVERR=2'b10, DECERR=2'b11.
//============================================================================
`timescale 1ns/1ps

module omi_sram_axi_lite #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter integer DEPTH     = 4096,             // words (power of two, >= 512)
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h0000_0000,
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
    localparam integer OFF_W = $clog2(DEPTH*4);   // byte-offset width
    localparam integer MAW   = 9;                 // 512 words per 2 KB macro
    localparam integer NBANK = DEPTH / (1 << MAW);

`ifndef SYNTHESIS
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [DATA_W-1:0] sim_dout_q;

    integer init_i;
    initial begin
        for (init_i = 0; init_i < DEPTH; init_i = init_i + 1)
            mem[init_i] = {DATA_W{1'b0}};
        if (INIT_FILE != "")
            $readmemh(INIT_FILE, mem);
    end
`endif

    // ------------------------------------------------------------ helpers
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

    // The write data/address that will be committed this cycle: prefer the
    // just-accepted values over the latched ones (the other channel may
    // have been latched cycles earlier).
    wire [ADDR_W-1:0]    commit_addr = aw_accept ? s_awaddr : wr_addr_q;
    wire [DATA_W-1:0]    commit_data = w_accept  ? s_wdata  : wr_data_q;
    wire [DATA_W/8-1:0]  commit_strb = w_accept  ? s_wstrb  : wr_strb_q;
    wire [1:0]           commit_resp = range_resp(commit_addr);

    integer k;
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
                    if (aw_accept) begin
                        wr_addr_q <= s_awaddr;
                        aw_done_q <= 1'b1;
                    end
                    if (w_accept) begin
                        wr_data_q <= s_wdata;
                        wr_strb_q <= s_wstrb;
                        w_done_q  <= 1'b1;
                    end
                    if (wr_commit) begin
`ifndef SYNTHESIS
                        if (commit_resp == RESP_OKAY) begin
                            for (k = 0; k < DATA_W/8; k = k + 1)
                                if (commit_strb[k])
                                    mem[word_idx(commit_addr)][k*8 +: 8]
                                        <= commit_data[k*8 +: 8];
                        end
`endif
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
    reg [IDX_W-1:0]  rd_hi_q;                // bank select of the accepted read

    assign s_arready = (r_state_q == R_IDLE);
    wire ar_accept = s_arvalid && s_arready;
    wire [1:0] rd_resp = range_resp(rd_addr_q);

    // Read request issued on the accepting edge (in-range only).
    wire [IDX_W-1:0] ar_word = word_idx(s_araddr);
    wire [IDX_W-1:0] ar_hi   = ar_word >> MAW;
    wire             ar_ok   = ar_accept && (range_resp(s_araddr) == RESP_OKAY);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_state_q <= R_IDLE;
            rd_addr_q <= {ADDR_W{1'b0}};
            rd_hi_q   <= {IDX_W{1'b0}};
        end else begin
            case (r_state_q)
                R_IDLE: if (ar_accept) begin
                    rd_addr_q <= s_araddr;
                    rd_hi_q   <= ar_hi;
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

    // ------------------------------------------------ storage (both paths)
`ifdef SYNTHESIS
    // ---- Sky130 OpenRAM macro banks (2 KB = 512 x 32, 1RW + 1R) ----------
    wire [IDX_W-1:0] commit_word = word_idx(commit_addr);
    wire [IDX_W-1:0] commit_hi   = commit_word >> MAW;
    wire [MAW-1:0]   commit_lo   = commit_word[MAW-1:0];
    wire [MAW-1:0]   ar_lo       = ar_word[MAW-1:0];

    wire [NBANK*DATA_W-1:0] rdout_flat;
    genvar b;
    generate
        for (b = 0; b < NBANK; b = b + 1) begin : g_bank
            wire wen = wr_commit && (commit_resp == RESP_OKAY) && (commit_hi == b);
            wire ren = ar_ok && (ar_hi == b);
            sky130_sram_2kbyte_1rw1r_32x512_8 u_mac (
                .clk0  (clk),
                .csb0  (~wen),
                .web0  (1'b0),
                .wmask0(commit_strb),
                .addr0 (commit_lo),
                .din0  (commit_data),
                .dout0 (),
                .clk1  (clk),
                .csb1  (~ren),
                .addr1 (ar_lo),
                .dout1 (rdout_flat[b*DATA_W +: DATA_W])
            );
        end
    endgenerate

    wire [DATA_W-1:0] rd_mux = rdout_flat[rd_hi_q*DATA_W +: DATA_W];

    assign s_rdata = (rd_resp == RESP_OKAY) ? rd_mux : {DATA_W{1'b0}};
`else
    // ---- Behavioural model (simulation only) -------------------------------
    always @(posedge clk) begin
        if (ar_ok)
            sim_dout_q <= mem[ar_word];
    end

    assign s_rdata = (rd_resp == RESP_OKAY) ? sim_dout_q : {DATA_W{1'b0}};
`endif

endmodule

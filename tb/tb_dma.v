//============================================================================
// tb_dma.v - self-checking TB for omi_dma_axi_lite (Phase 10)
//
// Register port driven by an AXI-Lite BFM (tb_gpio style); master port
// terminated by a behavioral memory:
//   addr 0x000..0x3FF -> word array mem[addr>>2], OKAY
//   read  addr 0x800  -> DECERR     write addr 0x900 -> SLVERR
// Covers: reset reads, 4-word copy + DONE/IRQ/W1C, WORDS_DONE,
// zero-length immediate DONE, read-error and write-error stop with
// ERROR sticky, START-while-BUSY SLVERR + long transfer completion,
// VERSION/RO/hole/misaligned rejection, and the same-cycle race where a
// STATUS W1C lands in the cycle DONE or ERROR completes (completion must win).
//============================================================================
`timescale 1ns/1ps

module tb_dma;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10, DECERR = 2'b11;
    localparam [31:0] BASE = 32'h1000_6000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    wire irq_o;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    wire        m_awvalid, m_wvalid, m_bready, m_arvalid, m_rready;
    wire [31:0] m_awaddr, m_wdata, m_araddr;
    wire [2:0]  m_awprot, m_arprot;
    wire [3:0]  m_wstrb;
    wire        m_awready, m_wready, m_bvalid, m_arready, m_rvalid;
    wire [1:0]  m_bresp, m_rresp;
    wire [31:0] m_rdata;

    omi_dma_axi_lite #(.BASE_ADDR(BASE)) dut (
        .clk(clk), .rst_n(rst_n), .irq_o(irq_o),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready),
        .m_awvalid(m_awvalid), .m_awready(m_awready), .m_awaddr(m_awaddr), .m_awprot(m_awprot),
        .m_wvalid(m_wvalid), .m_wready(m_wready), .m_wdata(m_wdata), .m_wstrb(m_wstrb),
        .m_bvalid(m_bvalid), .m_bready(m_bready), .m_bresp(m_bresp),
        .m_arvalid(m_arvalid), .m_arready(m_arready), .m_araddr(m_araddr), .m_arprot(m_arprot),
        .m_rvalid(m_rvalid), .m_rready(m_rready), .m_rdata(m_rdata), .m_rresp(m_rresp)
    );

    // ------------------------------------------------------- memory slave
    reg [31:0] mem [0:255];
    integer i;

    reg [1:0] rs_state = 0;
    reg [31:0] rs_addr = 0;
    assign m_arready = (rs_state == 2'd0);
    assign m_rvalid  = (rs_state == 2'd2);
    assign m_rdata   = mem[rs_addr[9:2]];
    assign m_rresp   = (rs_addr == 32'h800) ? DECERR : OKAY;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rs_state <= 0; rs_addr <= 0; end
        else begin
            case (rs_state)
                2'd0: if (m_arvalid && m_arready) begin rs_addr <= m_araddr; rs_state <= 2'd1; end
                2'd1: rs_state <= 2'd2;
                2'd2: if (m_rready) rs_state <= 2'd0;
                default: rs_state <= 2'd0;
            endcase
        end
    end

    reg [1:0] ws_state = 0;
    reg [31:0] ws_addr = 0, ws_data = 0;
    reg ws_aw = 0, ws_w = 0;
    assign m_awready = (ws_state == 2'd0);
    assign m_wready  = (ws_state == 2'd0);
    assign m_bvalid  = (ws_state == 2'd2);
    assign m_bresp   = (ws_addr == 32'h900) ? SLVERR : OKAY;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ws_state <= 0; ws_addr <= 0; ws_data <= 0; ws_aw <= 0; ws_w <= 0; end
        else begin
            case (ws_state)
                2'd0: begin
                    if (m_awvalid && m_awready) begin ws_addr <= m_awaddr; ws_aw <= 1'b1; end
                    if (m_wvalid && m_wready)   begin ws_data <= m_wdata;  ws_w  <= 1'b1; end
                    if ((ws_aw || (m_awvalid && m_awready)) &&
                        (ws_w  || (m_wvalid  && m_wready))) begin
                        if (m_awaddr != 32'h900) mem[m_awaddr[9:2]] <= m_wdata;
                        ws_state <= 2'd1; ws_aw <= 1'b0; ws_w <= 1'b0;
                    end
                end
                2'd1: ws_state <= 2'd2;
                2'd2: if (m_bready) ws_state <= 2'd0;
                default: ws_state <= 2'd0;
            endcase
        end
    end

    // ------------------------------------------------------------ BFM tasks
    integer errors;
    integer checks;

    task axi_write;
        input [31:0] a; input [31:0] d; input [3:0] strb; output [1:0] resp;
        integer to; reg done;
        begin
            resp = OKAY; done = 1'b0; to = 0;
            @(negedge clk);
            s_awaddr = a; s_awvalid = 1'b1;
            s_wdata = d;  s_wstrb = strb; s_wvalid = 1'b1; s_bready = 1'b0;
            begin : aw_w_wait
                reg awd, wd;
                awd = 1'b0; wd = 1'b0;
                while ((!awd || !wd) && to < 500) begin
                    @(posedge clk); to = to + 1;
                    if (s_awvalid && s_awready) awd = 1'b1;
                    if (s_wvalid && s_wready)  wd  = 1'b1;
                    @(negedge clk);
                    if (awd) s_awvalid = 1'b0;
                    if (wd)  s_wvalid  = 1'b0;
                end
                if (!awd || !wd) begin errors = errors + 1; $display("FAIL AW/W timeout %h", a); end
            end
            @(negedge clk); s_bready = 1'b1;
            done = 1'b0; to = 0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (s_bvalid && s_bready) begin resp = s_bresp; done = 1'b1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL B timeout %h", a); end
            @(negedge clk); s_bready = 1'b0;
        end
    endtask

    task axi_read;
        input [31:0] a; output [31:0] data; output [1:0] resp;
        integer to; reg done;
        begin
            data = 0; resp = OKAY; done = 1'b0; to = 0;
            @(negedge clk);
            s_araddr = a; s_arvalid = 1'b1; s_rready = 1'b0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (s_arvalid && s_arready) done = 1'b1;
            end
            if (!done) begin errors = errors + 1; $display("FAIL AR timeout %h", a); end
            @(negedge clk); s_arvalid = 1'b0; s_rready = 1'b1;
            done = 1'b0; to = 0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (s_rvalid && s_rready) begin data = s_rdata; resp = s_rresp; done = 1'b1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL R timeout %h", a); end
            @(negedge clk); s_rready = 1'b0;
        end
    endtask

    task check_write;
        input [31:0] a; input [31:0] d; input [1:0] exp_resp;
        reg [1:0] resp;
        begin
            axi_write(a, d, 4'b1111, resp); checks = checks + 1;
            if (resp !== exp_resp) begin
                errors = errors + 1;
                $display("FAIL write %h=%h resp=%b exp %b", a, d, resp, exp_resp);
            end
        end
    endtask

    task check_read;
        input [31:0] a; input [31:0] exp_data; input [1:0] exp_resp;
        reg [31:0] data; reg [1:0] resp;
        begin
            axi_read(a, data, resp); checks = checks + 1;
            if (resp !== exp_resp || (exp_resp == OKAY && data !== exp_data)) begin
                errors = errors + 1;
                $display("FAIL read %h data=%h(exp %h) resp=%b(exp %b)", a, data, exp_data, resp, exp_resp);
            end
        end
    endtask

    task check_val;
        input cond; input [127:0] tag;
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("FAIL check %0s", tag); end
        end
    endtask

    // poll STATUS until mask bits appear (bit1 DONE / bit2 ERROR)
    task poll_status;
        input [31:0] mask;
        reg [31:0] data; reg [1:0] resp;
        integer to;
        begin
            data = 0; to = 0;
            while (((data & mask) == 0) && to < 3000) begin
                axi_read(BASE + 32'h10, data, resp);
                to = to + 1;
            end
            if ((data & mask) == 0) begin
                errors = errors + 1;
                $display("FAIL poll_status mask=%h timeout status=%h", mask, data);
            end
        end
    endtask

    // Drive a STATUS W1C so that it commits on the same clock edge the DMA
    // accepts the final response: the B response of the last write
    // (is_read=0) or the R response carrying the read error (is_read=1).
    task w1c_on_response;
        input [31:0] wdata;
        input        is_read;
        integer to;
        begin
            // entered on a negedge: check the current cycle before waiting
            to = 0;
            while (!(is_read ? (dut.m_state_q == 3'd2 && m_rvalid)
                             : (dut.m_state_q == 3'd4 && m_bvalid)) && to < 500) begin
                @(negedge clk); to = to + 1;
            end
            if (to >= 500) begin errors = errors + 1; $display("FAIL race: response never seen"); end
            // this edge: DMA accepts the response AND the W1C commits
            s_awaddr = BASE + 32'h10; s_awvalid = 1'b1;
            s_wdata  = wdata; s_wstrb = 4'b1111; s_wvalid = 1'b1;
            s_bready = 1'b1;
            @(posedge clk);
            @(negedge clk); s_awvalid = 1'b0; s_wvalid = 1'b0;
            @(posedge clk);                  // B handshake for the W1C itself
            @(negedge clk); s_bready = 1'b0;
            checks = checks + 1;
        end
    endtask

    // --------------------------------------------------------------- tests
    initial begin
        errors = 0; checks = 0;
        s_awaddr = 0; s_awprot = 0; s_awvalid = 0;
        s_wdata = 0; s_wstrb = 0; s_wvalid = 0; s_bready = 0;
        s_araddr = 0; s_arprot = 0; s_arvalid = 0; s_rready = 0;
        for (i = 0; i < 256; i = i + 1) mem[i] = 32'hC0DE_0000 + i;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (3) @(posedge clk);
        @(negedge clk);

        // reset reads
        check_read(BASE + 32'h18, 32'h444D_4131, OKAY);        // VERSION "DMA1"
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);        // CTRL idle, irq_en 0
        check_read(BASE + 32'h10, 32'h0000_0000, OKAY);        // STATUS idle
        check_read(BASE + 32'h14, 32'h0000_0000, OKAY);        // WORDS_DONE 0
        check_val(irq_o === 1'b0, "irq low after reset");

        // 4-word copy: mem[16..19] (0x40) -> mem[64..67] (0x100), IRQ on
        check_write(BASE + 32'h04, 32'h0000_0040, OKAY);       // SRC
        check_write(BASE + 32'h08, 32'h0000_0100, OKAY);       // DST
        check_write(BASE + 32'h0C, 32'h0000_0004, OKAY);       // LEN=4
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);       // CTRL irq_en|start
        poll_status(32'h2);
        check_read(BASE + 32'h10, 32'h0000_0002, OKAY);        // DONE, not busy
        check_read(BASE + 32'h14, 32'h0000_0004, OKAY);        // WORDS_DONE=4
        check_val(irq_o === 1'b1, "irq asserted on DONE with IRQ_EN");
        check_val(mem[64] === 32'hC0DE_0010 && mem[65] === 32'hC0DE_0011 &&
                  mem[66] === 32'hC0DE_0012 && mem[67] === 32'hC0DE_0013,
                  "copied words landed at DST");
        check_write(BASE + 32'h10, 32'h0000_0002, OKAY);       // W1C DONE
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(irq_o === 1'b0, "irq drops after W1C");
        check_read(BASE + 32'h10, 32'h0000_0000, OKAY);

        // zero-length: immediate DONE, no words
        check_write(BASE + 32'h0C, 32'h0000_0000, OKAY);       // LEN=0
        check_write(BASE + 32'h00, 32'h0000_0001, OKAY);       // START (irq_en=0)
        poll_status(32'h2);
        check_read(BASE + 32'h14, 32'h0000_0000, OKAY);        // WORDS_DONE=0
        check_val(irq_o === 1'b0, "no irq with IRQ_EN=0");
        check_write(BASE + 32'h10, 32'h0000_0006, OKAY);       // clear DONE|ERROR

        // read error: SRC=0x800 DECERR -> ERROR sticky, 0 words, irq
        check_write(BASE + 32'h04, 32'h0000_0800, OKAY);
        check_write(BASE + 32'h08, 32'h0000_0100, OKAY);
        check_write(BASE + 32'h0C, 32'h0000_0002, OKAY);
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);
        poll_status(32'h4);
        check_read(BASE + 32'h10, 32'h0000_0004, OKAY);        // ERROR only
        check_read(BASE + 32'h14, 32'h0000_0000, OKAY);        // WORDS_DONE=0
        check_val(irq_o === 1'b1, "irq asserted on ERROR");
        check_write(BASE + 32'h10, 32'h0000_0004, OKAY);       // W1C ERROR

        // write error: DST=0x900 SLVERR on first word
        check_write(BASE + 32'h04, 32'h0000_0040, OKAY);
        check_write(BASE + 32'h08, 32'h0000_0900, OKAY);
        check_write(BASE + 32'h0C, 32'h0000_0001, OKAY);
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);
        poll_status(32'h4);
        check_read(BASE + 32'h10, 32'h0000_0004, OKAY);
        check_read(BASE + 32'h14, 32'h0000_0000, OKAY);
        check_write(BASE + 32'h10, 32'h0000_0004, OKAY);

        // START while BUSY rejected; long transfer still completes
        check_write(BASE + 32'h04, 32'h0000_0040, OKAY);
        check_write(BASE + 32'h08, 32'h0000_0200, OKAY);       // DST word128 (disjoint from SRC)
        check_write(BASE + 32'h0C, 32'h0000_0064, OKAY);       // LEN=100
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);       // start
        check_write(BASE + 32'h00, 32'h0000_0003, SLVERR);     // busy: rejected
        poll_status(32'h2);
        check_read(BASE + 32'h14, 32'h0000_0064, OKAY);        // WORDS_DONE=100
        check_val(mem[128 + 99] === 32'hC0DE_0010 + 99, "long copy last word landed");
        check_write(BASE + 32'h10, 32'h0000_0002, OKAY);

        // RO / hole / misaligned rejection
        check_write(BASE + 32'h18, 32'hFFFF_FFFF, SLVERR);     // VERSION RO
        check_write(BASE + 32'h14, 32'hFFFF_FFFF, SLVERR);     // WORDS_DONE RO
        check_write(BASE + 32'h40, 32'hFFFF_FFFF, SLVERR);     // hole
        check_read(BASE + 32'h40, 32'h0, SLVERR);
        check_read(BASE + 32'h01, 32'h0, SLVERR);              // misaligned read

        // ---- same-cycle race: W1C(DONE|ERROR) lands on the DONE completion
        // The completion must win: DONE stays set, IRQ stays high.
        check_write(BASE + 32'h04, 32'h0000_0040, OKAY);       // SRC word16
        check_write(BASE + 32'h08, 32'h0000_0300, OKAY);       // DST word192
        check_write(BASE + 32'h0C, 32'h0000_0001, OKAY);       // LEN=1
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);       // irq_en|start
        w1c_on_response(32'h0000_0006, 1'b0);                  // clear DONE|ERROR
        check_read(BASE + 32'h10, 32'h0000_0002, OKAY);        // DONE survived
        check_read(BASE + 32'h14, 32'h0000_0001, OKAY);        // WORDS_DONE=1
        check_val(irq_o === 1'b1, "race: irq high after DONE won");
        check_val(mem[192] === 32'hC0DE_0010, "race: copied word landed");
        check_write(BASE + 32'h10, 32'h0000_0002, OKAY);       // ordinary W1C DONE
        check_val(irq_o === 1'b0, "race: irq drops after ordinary W1C");
        check_read(BASE + 32'h10, 32'h0000_0000, OKAY);

        // ---- same-cycle race: W1C(ERROR) lands on the read-error completion
        // ERROR must win: ERROR stays set, DONE stays clear, IRQ stays high.
        check_write(BASE + 32'h04, 32'h0000_0800, OKAY);       // SRC=DECERR
        check_write(BASE + 32'h08, 32'h0000_0500, OKAY);
        check_write(BASE + 32'h0C, 32'h0000_0001, OKAY);
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);
        w1c_on_response(32'h0000_0006, 1'b1);                  // clear DONE|ERROR
        check_read(BASE + 32'h10, 32'h0000_0004, OKAY);        // ERROR survived
        check_read(BASE + 32'h14, 32'h0000_0000, OKAY);        // WORDS_DONE=0
        check_val(irq_o === 1'b1, "race: irq high after ERROR won");
        check_write(BASE + 32'h10, 32'h0000_0004, OKAY);       // ordinary W1C ERROR
        check_read(BASE + 32'h10, 32'h0000_0000, OKAY);

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

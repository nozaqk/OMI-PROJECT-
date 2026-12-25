//============================================================================
// tb_axi_lite_arbiter2.v - self-checking TB for omi_axi_lite_arbiter2
// (Phase 10)
//
// Two AXI-Lite master BFMs (m0 = CPU-like, m1 = DMA-like) contend for one
// behavioral slave (256-byte word array).  Covers:
//   * basic routed writes/reads per master (responses go to the owner)
//   * concurrent reads from both masters (serialized by the arbiter,
//     both complete with correct data)
//   * concurrent writes from both masters
//   * read/write direction overlap (m0 read while m1 writes)
//============================================================================
`timescale 1ns/1ps

module tb_axi_lite_arbiter2;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // master 0 BFM signals
    reg        m0_awvalid = 0, m0_wvalid = 0, m0_bready = 0, m0_arvalid = 0, m0_rready = 0;
    reg [31:0] m0_awaddr = 0, m0_wdata = 0, m0_araddr = 0;
    reg [2:0]  m0_awprot = 0, m0_arprot = 0;
    reg [3:0]  m0_wstrb = 0;
    wire       m0_awready, m0_wready, m0_bvalid, m0_arready, m0_rvalid;
    wire [1:0] m0_bresp, m0_rresp;
    wire [31:0] m0_rdata;

    // master 1 BFM signals
    reg        m1_awvalid = 0, m1_wvalid = 0, m1_bready = 0, m1_arvalid = 0, m1_rready = 0;
    reg [31:0] m1_awaddr = 0, m1_wdata = 0, m1_araddr = 0;
    reg [2:0]  m1_awprot = 0, m1_arprot = 0;
    reg [3:0]  m1_wstrb = 0;
    wire       m1_awready, m1_wready, m1_bvalid, m1_arready, m1_rvalid;
    wire [1:0] m1_bresp, m1_rresp;
    wire [31:0] m1_rdata;

    // interconnect-side wires to the slave model
    wire        s_awvalid, s_wvalid, s_bready, s_arvalid, s_rready;
    wire [31:0] s_awaddr, s_wdata, s_araddr;
    wire [2:0]  s_awprot, s_arprot;
    wire [3:0]  s_wstrb;
    wire        s_awready, s_wready, s_bvalid, s_arready, s_rvalid;
    wire [1:0]  s_bresp, s_rresp;
    wire [31:0] s_rdata;

    omi_axi_lite_arbiter2 dut (
        .clk(clk), .rst_n(rst_n),
        .m0_awvalid(m0_awvalid), .m0_awready(m0_awready), .m0_awaddr(m0_awaddr), .m0_awprot(m0_awprot),
        .m0_wvalid(m0_wvalid), .m0_wready(m0_wready), .m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb),
        .m0_bvalid(m0_bvalid), .m0_bready(m0_bready), .m0_bresp(m0_bresp),
        .m0_arvalid(m0_arvalid), .m0_arready(m0_arready), .m0_araddr(m0_araddr), .m0_arprot(m0_arprot),
        .m0_rvalid(m0_rvalid), .m0_rready(m0_rready), .m0_rdata(m0_rdata), .m0_rresp(m0_rresp),
        .m1_awvalid(m1_awvalid), .m1_awready(m1_awready), .m1_awaddr(m1_awaddr), .m1_awprot(m1_awprot),
        .m1_wvalid(m1_wvalid), .m1_wready(m1_wready), .m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb),
        .m1_bvalid(m1_bvalid), .m1_bready(m1_bready), .m1_bresp(m1_bresp),
        .m1_arvalid(m1_arvalid), .m1_arready(m1_arready), .m1_araddr(m1_araddr), .m1_arprot(m1_arprot),
        .m1_rvalid(m1_rvalid), .m1_rready(m1_rready), .m1_rdata(m1_rdata), .m1_rresp(m1_rresp),
        .s_awvalid(s_awvalid), .s_awready(s_awready), .s_awaddr(s_awaddr), .s_awprot(s_awprot),
        .s_wvalid(s_wvalid), .s_wready(s_wready), .s_wdata(s_wdata), .s_wstrb(s_wstrb),
        .s_bvalid(s_bvalid), .s_bready(s_bready), .s_bresp(s_bresp),
        .s_arvalid(s_arvalid), .s_arready(s_arready), .s_araddr(s_araddr), .s_arprot(s_arprot),
        .s_rvalid(s_rvalid), .s_rready(s_rready), .s_rdata(s_rdata), .s_rresp(s_rresp)
    );

    // ------------------------------------------------------- slave model
    reg [31:0] mem [0:63];
    integer i;
    reg [1:0] rs_state = 0;
    reg [31:0] rs_addr = 0;
    assign s_arready = (rs_state == 2'd0);
    assign s_rvalid  = (rs_state == 2'd2);
    assign s_rdata   = mem[rs_addr[7:2]];
    assign s_rresp   = 2'b00;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rs_state <= 0; rs_addr <= 0; end
        else begin
            case (rs_state)
                2'd0: if (s_arvalid && s_arready) begin rs_addr <= s_araddr; rs_state <= 2'd1; end
                2'd1: rs_state <= 2'd2;
                2'd2: if (s_rready) rs_state <= 2'd0;
                default: rs_state <= 2'd0;
            endcase
        end
    end

    reg [1:0] ws_state = 0;
    reg [31:0] ws_addr = 0, ws_data = 0;
    reg ws_aw = 0, ws_w = 0;
    assign s_awready = (ws_state == 2'd0);
    assign s_wready  = (ws_state == 2'd0);
    assign s_bvalid  = (ws_state == 2'd2);
    assign s_bresp   = 2'b00;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ws_state <= 0; ws_addr <= 0; ws_data <= 0; ws_aw <= 0; ws_w <= 0; end
        else begin
            case (ws_state)
                2'd0: begin
                    if (s_awvalid && s_awready) begin ws_addr <= s_awaddr; ws_aw <= 1'b1; end
                    if (s_wvalid && s_wready)   begin ws_data <= s_wdata;  ws_w  <= 1'b1; end
                    if ((ws_aw || (s_awvalid && s_awready)) &&
                        (ws_w  || (s_wvalid  && s_wready))) begin
                        mem[s_awaddr[7:2]] <= s_wdata;
                        ws_state <= 2'd1; ws_aw <= 1'b0; ws_w <= 1'b0;
                    end
                end
                2'd1: ws_state <= 2'd2;
                2'd2: if (s_bready) ws_state <= 2'd0;
                default: ws_state <= 2'd0;
            endcase
        end
    end

    // ------------------------------------------------------------ BFM tasks
    integer errors;
    integer checks;

    task check_val;
        input cond; input [127:0] tag;
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("FAIL check %0s", tag); end
        end
    endtask

    task automatic axi_write;
        input integer m; input [31:0] a; input [31:0] d;
        integer to; reg awd, wd, done;
        begin
            awd = 0; wd = 0; done = 0; to = 0;
            @(negedge clk);
            if (m == 0) begin m0_awaddr = a; m0_awvalid = 1; m0_wdata = d; m0_wstrb = 4'hF; m0_wvalid = 1; m0_bready = 0; end
            else        begin m1_awaddr = a; m1_awvalid = 1; m1_wdata = d; m1_wstrb = 4'hF; m1_wvalid = 1; m1_bready = 0; end
            while ((!awd || !wd) && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m == 0) begin
                    if (m0_awvalid && m0_awready) awd = 1;
                    if (m0_wvalid && m0_wready) wd = 1;
                end else begin
                    if (m1_awvalid && m1_awready) awd = 1;
                    if (m1_wvalid && m1_wready) wd = 1;
                end
                @(negedge clk);
                if (m == 0) begin if (awd) m0_awvalid = 0; if (wd) m0_wvalid = 0; end
                else        begin if (awd) m1_awvalid = 0; if (wd) m1_wvalid = 0; end
            end
            if (!awd || !wd) begin errors = errors + 1; $display("FAIL AW/W timeout m%0d addr %h", m, a); end
            @(negedge clk);
            if (m == 0) m0_bready = 1; else m1_bready = 1;
            to = 0;
            while (!done && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m == 0) begin if (m0_bvalid && m0_bready) done = 1; end
                else        begin if (m1_bvalid && m1_bready) done = 1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL B timeout m%0d addr %h", m, a); end
            @(negedge clk);
            if (m == 0) m0_bready = 0; else m1_bready = 0;
        end
    endtask

    task automatic axi_read;
        input integer m; input [31:0] a; output [31:0] d;
        integer to; reg ard, done;
        begin
            d = 0; ard = 0; done = 0; to = 0;
            @(negedge clk);
            if (m == 0) begin m0_araddr = a; m0_arvalid = 1; m0_rready = 0; end
            else        begin m1_araddr = a; m1_arvalid = 1; m1_rready = 0; end
            while (!ard && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m == 0) begin if (m0_arvalid && m0_arready) ard = 1; end
                else        begin if (m1_arvalid && m1_arready) ard = 1; end
            end
            if (!ard) begin errors = errors + 1; $display("FAIL AR timeout m%0d addr %h", m, a); end
            @(negedge clk);
            if (m == 0) begin m0_arvalid = 0; m0_rready = 1; end
            else        begin m1_arvalid = 0; m1_rready = 1; end
            to = 0;
            while (!done && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m == 0) begin if (m0_rvalid && m0_rready) begin d = m0_rdata; done = 1; end end
                else        begin if (m1_rvalid && m1_rready) begin d = m1_rdata; done = 1; end end
            end
            if (!done) begin errors = errors + 1; $display("FAIL R timeout m%0d addr %h", m, a); end
            @(negedge clk);
            if (m == 0) m0_rready = 0; else m1_rready = 0;
        end
    endtask

    // --------------------------------------------------------------- tests
    reg [31:0] rd0, rd1;
    initial begin
        errors = 0; checks = 0;
        for (i = 0; i < 64; i = i + 1) mem[i] = 32'hDEAD_0000 + i;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (3) @(posedge clk);
        @(negedge clk);

        // basic routing: each master writes its own slot, reads it back
        axi_write(0, 32'h00, 32'hAAAA_0000);
        axi_write(1, 32'h04, 32'hBBBB_1111);
        axi_read(0, 32'h00, rd0);
        check_val(rd0 === 32'hAAAA_0000, "m0 write/read routing");
        axi_read(1, 32'h04, rd1);
        check_val(rd1 === 32'hBBBB_1111, "m1 write/read routing");
        axi_read(1, 32'h00, rd1);
        check_val(rd1 === 32'hAAAA_0000, "m1 reads m0-written word");

        // concurrent reads: both complete (serialized) with own data
        fork
            axi_read(0, 32'h00, rd0);
            axi_read(1, 32'h04, rd1);
        join
        check_val(rd0 === 32'hAAAA_0000 && rd1 === 32'hBBBB_1111, "concurrent reads both correct");

        // concurrent writes
        fork
            axi_write(0, 32'h10, 32'h1111_2222);
            axi_write(1, 32'h14, 32'h3333_4444);
        join
        axi_read(0, 32'h10, rd0);
        axi_read(1, 32'h14, rd1);
        check_val(rd0 === 32'h1111_2222 && rd1 === 32'h3333_4444, "concurrent writes both landed");

        // direction overlap: m0 read while m1 writes
        fork
            axi_read(0, 32'h10, rd0);
            axi_write(1, 32'h18, 32'h5555_6666);
        join
        check_val(rd0 === 32'h1111_2222, "read during other's write correct");
        axi_read(0, 32'h18, rd0);
        check_val(rd0 === 32'h5555_6666, "overlapped write landed");

        // many alternating transfers keep ordering/data integrity
        axi_write(1, 32'h1C, 32'h7777_8888);
        axi_write(0, 32'h20, 32'h9999_AAAA);
        axi_read(1, 32'h20, rd1);
        check_val(rd1 === 32'h9999_AAAA, "post-contention read m1<-m0");
        axi_read(0, 32'h1C, rd0);
        check_val(rd0 === 32'h7777_8888, "post-contention read m0<-m1");

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

//============================================================================
// tb_bus_err_mon.v - self-checking TB for omi_bus_err_mon (Phase 6)
//
// Drives the snoop port (AW/W/B and AR/R handshakes) and reads the log
// registers through the AXI-Lite slave port.  Covers: OKAY responses are
// ignored; write/read error capture (addr/data/resp/is_write); STATUS
// read returns flags then clears STICKY (ADDR/DATA persist); IRQ_EN
// gating of irq_o; ERR_COUNT accumulation with latest-wins latching;
// CTRL/VERSION access rules.
//============================================================================
`timescale 1ns/1ps

module tb_bus_err_mon;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10, DECERR = 2'b11;
    localparam [31:0] BASE = 32'h1000_4000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // snoop port stimulus
    reg [31:0] sn_awaddr = 0; reg sn_awvalid = 0; reg sn_awready = 1;
    reg [31:0] sn_wdata = 0;  reg sn_wvalid = 0;  reg sn_wready = 1;
    reg [1:0]  sn_bresp = 0;  reg sn_bvalid = 0;  reg sn_bready = 1;
    reg [31:0] sn_araddr = 0; reg sn_arvalid = 0; reg sn_arready = 1;
    reg [31:0] sn_rdata = 0;  reg [1:0] sn_rresp = 0;
    reg        sn_rvalid = 0; reg sn_rready = 1;
    wire irq_o;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    omi_bus_err_mon #(.BASE_ADDR(BASE)) dut (
        .clk(clk), .rst_n(rst_n),
        .sn_awaddr(sn_awaddr), .sn_awvalid(sn_awvalid), .sn_awready(sn_awready),
        .sn_wdata(sn_wdata), .sn_wvalid(sn_wvalid), .sn_wready(sn_wready),
        .sn_bresp(sn_bresp), .sn_bvalid(sn_bvalid), .sn_bready(sn_bready),
        .sn_araddr(sn_araddr), .sn_arvalid(sn_arvalid), .sn_arready(sn_arready),
        .sn_rdata(sn_rdata), .sn_rresp(sn_rresp), .sn_rvalid(sn_rvalid), .sn_rready(sn_rready),
        .irq_o(irq_o),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    integer errors;
    integer checks;

    // ------------------------------------------------------------ snoop tasks
    task snoop_write;
        input [31:0] a; input [31:0] d; input [1:0] resp;
        begin
            @(negedge clk); sn_awaddr = a; sn_awvalid = 1'b1;
            @(negedge clk); sn_awvalid = 1'b0; sn_wdata = d; sn_wvalid = 1'b1;
            @(negedge clk); sn_wvalid = 1'b0; sn_bresp = resp; sn_bvalid = 1'b1;
            @(negedge clk); sn_bvalid = 1'b0;
            repeat (2) @(posedge clk);
        end
    endtask

    task snoop_read;
        input [31:0] a; input [31:0] d; input [1:0] resp;
        begin
            @(negedge clk); sn_araddr = a; sn_arvalid = 1'b1;
            @(negedge clk); sn_arvalid = 1'b0; sn_rdata = d; sn_rresp = resp; sn_rvalid = 1'b1;
            @(negedge clk); sn_rvalid = 1'b0;
            repeat (2) @(posedge clk);
        end
    endtask

    // ------------------------------------------------------------ BFM tasks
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

    // --------------------------------------------------------------- tests
    initial begin
        errors = 0; checks = 0;
        s_awaddr = 0; s_awprot = 0; s_awvalid = 0;
        s_wdata = 0; s_wstrb = 0; s_wvalid = 0; s_bready = 0;
        s_araddr = 0; s_arprot = 0; s_arvalid = 0; s_rready = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (2) @(posedge clk);

        check_read(BASE + 32'h14, 32'h4552_524C, OKAY);       // VERSION "ERRL"
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);       // STATUS=0
        check_read(BASE + 32'h0C, 32'd0, OKAY);               // COUNT=0
        check_val(irq_o === 1'b0, "irq_o low after reset");

        // OKAY responses are not errors
        snoop_write(32'h1000_0004, 32'hFFFF_FFFF, OKAY);
        snoop_read(32'h2000_0000, 32'h1234_5678, OKAY);
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);
        check_read(BASE + 32'h0C, 32'd0, OKAY);

        // write error (SLVERR, e.g. locked SEC_POLICY store)
        snoop_write(32'h1000_0004, 32'hFFFF_FFFF, SLVERR);
        repeat (2) @(posedge clk);
        check_val(irq_o === 1'b0, "irq_o gated off while IRQ_EN=0");
        check_read(BASE + 32'h00, 32'h0000_000B, OKAY);       // sticky|write|resp=10
        check_read(BASE + 32'h00, 32'h0000_000A, OKAY);       // sticky cleared; resp/is_write fields persist
        check_read(BASE + 32'h04, 32'h1000_0004, OKAY);       // ADDR persists
        check_read(BASE + 32'h08, 32'hFFFF_FFFF, OKAY);       // DATA persists
        check_read(BASE + 32'h0C, 32'd1, OKAY);               // COUNT=1

        // enable IRQ, then a read error (DECERR, unmapped read)
        check_write(BASE + 32'h10, 32'h0000_0001, OKAY);      // CTRL.IRQ_EN=1
        check_read(BASE + 32'h10, 32'h0000_0001, OKAY);
        snoop_read(32'h2000_0000, 32'h0000_0000, DECERR);
        repeat (2) @(posedge clk);
        check_val(irq_o === 1'b1, "irq_o asserted on read error");
        check_read(BASE + 32'h00, 32'h0000_000D, OKAY);       // sticky|~write|resp=11 (clears)
        repeat (2) @(posedge clk);
        check_val(irq_o === 1'b0, "irq_o drops after STATUS read-clear");
        check_read(BASE + 32'h04, 32'h2000_0000, OKAY);
        check_read(BASE + 32'h0C, 32'd2, OKAY);

        // two errors before any STATUS read: count grows, latest wins
        snoop_write(32'h1000_0010, 32'h0000_00AA, SLVERR);
        snoop_write(32'h1000_1337, 32'h0000_ABCD, SLVERR);
        check_read(BASE + 32'h0C, 32'd4, OKAY);               // COUNT=4
        check_read(BASE + 32'h04, 32'h1000_1337, OKAY);       // latest ADDR
        check_read(BASE + 32'h08, 32'h0000_ABCD, OKAY);       // latest DATA
        check_read(BASE + 32'h00, 32'h0000_000B, OKAY);       // latest is a write SLVERR

        // access rules
        check_write(BASE + 32'h00, 32'hFFFF_FFFF, SLVERR);    // STATUS RO
        check_write(BASE + 32'h14, 32'hFFFF_FFFF, SLVERR);    // VERSION RO
        check_read(BASE + 32'h40, 32'h0, SLVERR);             // hole

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

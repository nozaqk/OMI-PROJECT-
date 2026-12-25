//============================================================================
// tb_gpio.v - self-checking TB for omi_gpio_axi_lite (Phase 8)
//
// Direct-slave BFM (same style as tb_intc).  Covers:
//   * reset state: all pins inputs, latch 0, no pending, irq_o low
//   * DATA readback mux: input pins read the synchronised pin, output
//     pins read back the latch; gpio_o/gpio_oe_o follow DIR & DATA
//   * byte-strobe behaviour (strb=0 write is a no-op)
//   * rising-edge capture into INT_STATUS (independent of INT_EN),
//     irq_o gated by INT_EN, W1C clear, no retrigger while pin held high
//   * VERSION read; VERSION/hole/misaligned write+read rejection
//   * reset clears DIR/DATA/INT_EN/INT_STATUS
//============================================================================
`timescale 1ns/1ps

module tb_gpio;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10;
    localparam [31:0] BASE = 32'h1000_5000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg  [7:0] gpio_i = 8'h00;
    wire [7:0] gpio_o;
    wire [7:0] gpio_oe_o;
    wire       irq_o;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    omi_gpio_axi_lite #(.BASE_ADDR(BASE), .WIDTH(8)) dut (
        .clk(clk), .rst_n(rst_n),
        .gpio_i(gpio_i), .gpio_o(gpio_o), .gpio_oe_o(gpio_oe_o), .irq_o(irq_o),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    integer errors;
    integer checks;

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

    task check_write_strb;
        input [31:0] a; input [31:0] d; input [3:0] strb; input [1:0] exp_resp;
        reg [1:0] resp;
        begin
            axi_write(a, d, strb, resp); checks = checks + 1;
            if (resp !== exp_resp) begin
                errors = errors + 1;
                $display("FAIL write(strb %b) %h=%h resp=%b exp %b", strb, a, d, resp, exp_resp);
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

    // drive pins at negedge, wait out the 2-flop synchronizer + edge detect
    task drive_pins;
        input [7:0] v;
        begin
            @(negedge clk); gpio_i = v;
            repeat (6) @(posedge clk);
            @(negedge clk);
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
        repeat (4) @(posedge clk);
        @(negedge clk);

        // reset state: all inputs, latch 0
        check_read(BASE + 32'h10, 32'h4750_494F, OKAY);        // VERSION "GPIO"
        check_read(BASE + 32'h04, 32'h0000_0000, OKAY);        // DIR=0
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);        // DATA=0
        check_read(BASE + 32'h08, 32'h0000_0000, OKAY);        // INT_EN=0
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);        // INT_STATUS=0
        check_val(gpio_o === 8'h00 && gpio_oe_o === 8'h00 && irq_o === 1'b0,
                  "pins quiet after reset");

        // input readback: DATA follows the (synchronised) pins
        drive_pins(8'hA5);
        check_read(BASE + 32'h00, 32'h0000_00A5, OKAY);
        // rising edges captured even with INT_EN=0 (bits 0,2,5,7)
        check_read(BASE + 32'h0C, 32'h0000_00A5, OKAY);
        check_val(irq_o === 1'b0, "INT_EN=0 gates irq_o despite pending");
        // W1C clears all; pins held high do not retrigger
        check_write(BASE + 32'h0C, 32'h0000_00FF, OKAY);
        repeat (4) @(posedge clk); @(negedge clk);
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);

        // outputs: latch + direction, DATA readback mux
        check_write(BASE + 32'h00, 32'h0000_003C, OKAY);       // DATA latch
        check_write(BASE + 32'h04, 32'h0000_000F, OKAY);       // DIR low nibble out
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(gpio_o === 8'h0C && gpio_oe_o === 8'h0F, "gpio_o/oe follow DIR&DATA");
        // low nibble reads latch (0xC), high nibble reads pins (0xA)
        check_read(BASE + 32'h00, 32'h0000_00AC, OKAY);

        // strobe behaviour: strb=0 is a no-op write, strb[0] writes latch
        check_write_strb(BASE + 32'h00, 32'h0000_00FF, 4'b0000, OKAY);
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(gpio_o === 8'h0C, "strb=0 write is a no-op");
        check_write_strb(BASE + 32'h00, 32'h0000_00FF, 4'b0001, OKAY);
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(gpio_o === 8'h0F, "strb[0] write updates latch");

        // rising-edge IRQ on pin0
        check_write(BASE + 32'h0C, 32'h0000_00FF, OKAY);       // clear pending
        check_write(BASE + 32'h08, 32'h0000_0001, OKAY);       // INT_EN pin0
        drive_pins(8'hA4);                                      // pin0 low (falling: no capture)
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);
        drive_pins(8'hA5);                                      // pin0 high (rising)
        check_val(irq_o === 1'b1, "irq_o asserts on enabled rising edge");
        check_read(BASE + 32'h0C, 32'h0000_0001, OKAY);
        check_write(BASE + 32'h0C, 32'h0000_0001, OKAY);       // W1C pin0
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(irq_o === 1'b0, "irq_o drops after W1C (pin still high)");
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);

        // capture is INT_EN-independent; only the output is gated
        check_write(BASE + 32'h08, 32'h0000_0000, OKAY);       // INT_EN=0
        drive_pins(8'hA4);
        drive_pins(8'hA5);
        check_val(irq_o === 1'b0, "edge captured but masked at output");
        check_read(BASE + 32'h0C, 32'h0000_0001, OKAY);

        // multi-pin capture
        check_write(BASE + 32'h0C, 32'h0000_00FF, OKAY);
        check_write(BASE + 32'h08, 32'h0000_00FF, OKAY);
        drive_pins(8'h00);
        drive_pins(8'h02);                                      // pin1 rising
        check_val(irq_o === 1'b1, "irq_o asserts for pin1 edge");
        check_read(BASE + 32'h0C, 32'h0000_0002, OKAY);

        // RO / hole / misaligned rejection
        check_write(BASE + 32'h10, 32'hFFFF_FFFF, SLVERR);    // VERSION RO
        check_write(BASE + 32'h40, 32'hFFFF_FFFF, SLVERR);    // hole
        check_read(BASE + 32'h40, 32'h0, SLVERR);
        check_read(BASE + 32'h01, 32'h0, SLVERR);             // misaligned read
        check_write(BASE + 32'h02, 32'hFFFF_FFFF, SLVERR);    // misaligned write

        // reset clears everything (pins low during reset)
        drive_pins(8'h00);
        @(negedge clk); rst_n = 1'b0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        check_val(gpio_o === 8'h00 && gpio_oe_o === 8'h00 && irq_o === 1'b0,
                  "pins quiet after mid-test reset");
        check_read(BASE + 32'h04, 32'h0000_0000, OKAY);        // DIR=0
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);        // DATA=0
        check_read(BASE + 32'h08, 32'h0000_0000, OKAY);        // INT_EN=0
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);        // INT_STATUS=0

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

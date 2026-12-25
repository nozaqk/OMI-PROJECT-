//============================================================================
// tb_spi_master.v - self-checking TB for omi_spi_master_axi_lite (Phase 11)
//
// Register port driven by an AXI-Lite BFM (tb_dma style); MOSI/MISO/CS/SCLK
// terminated by a behavioral SPI slave() that captures MOSI and returns a
// preset byte, honoring the TB-side CPOL/CPHA/LSB_FIRST mirror variables.
// Covers: mode 0 MSB div=1, mode 0 LSB div=2, mode 3 MSB, mode 2 LSB div=3
// (byte-exact both directions), DONE/RX_VALID/IRQ_PENDING status flow,
// DATA-read clears RX_VALID, W1C DONE, busy rejections (DATA write and
// START while BUSY -> SLVERR), CS/SCLK idle levels, VERSION/RO/hole/
// misaligned rejection.
//============================================================================
`timescale 1ns/1ps

module tb_spi_master;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10;
    localparam [31:0] BASE = 32'h1000_7000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    wire        sclk_o, mosi_o, cs_o, irq_o;
    reg         miso_drv = 1'b0;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    omi_spi_master_axi_lite #(.BASE_ADDR(BASE)) dut (
        .clk(clk), .rst_n(rst_n),
        .sclk_o(sclk_o), .mosi_o(mosi_o), .miso_i(miso_drv), .cs_o(cs_o), .irq_o(irq_o),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    // ------------------------------------------------------ SPI slave model
    reg        tb_cpol = 0, tb_cpha = 0, tb_lsb = 0;
    reg [7:0]  slave_tx = 0, slave_rx = 0;
    integer    s_idx = 0;
    reg        s_active = 0;

    function sbit;
        input [7:0] v;
        input integer idx;
        begin
            sbit = tb_lsb ? v[idx] : v[7 - idx];
        end
    endfunction

    always @(negedge cs_o) begin
        s_active <= 1'b1;
        s_idx = 0;
        slave_rx = 8'h00;
        if (!tb_cpha)
            miso_drv = sbit(slave_tx, 0);   // CPHA=0: first bit ready at CS fall
        else
            miso_drv = 1'b0;
    end
    always @(posedge cs_o) begin
        s_active <= 1'b0;
    end
    always @(sclk_o) begin
        if (s_active && !cs_o) begin
            if (sclk_o != tb_cpol) begin                 // leading edge
                if (!tb_cpha) begin
                    slave_rx[tb_lsb ? s_idx : 7 - s_idx] = mosi_o;   // sample MOSI
                end else begin
                    miso_drv = sbit(slave_tx, s_idx);                // drive MISO bit
                end
            end else begin                               // trailing edge
                if (!tb_cpha) begin
                    s_idx = s_idx + 1;
                    if (s_idx < 8) miso_drv = sbit(slave_tx, s_idx);
                end else begin
                    slave_rx[tb_lsb ? s_idx : 7 - s_idx] = mosi_o;   // sample MOSI
                    s_idx = s_idx + 1;
                end
            end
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

    task poll_done;
        reg [31:0] data; reg [1:0] resp;
        integer to;
        begin
            data = 0; to = 0;
            while (!data[1] && to < 3000) begin
                axi_read(BASE + 32'h0C, data, resp);
                to = to + 1;
            end
            if (!data[1]) begin
                errors = errors + 1;
                $display("FAIL poll_done timeout status=%h", data);
            end
        end
    endtask

    // one full frame: configure mirrors, load DATA, START, verify both bytes
    task do_frame;
        input [31:0] ctrl_cfg;      // IRQ_EN/CPOL/CPHA/LSB bits (no START)
        input [31:0] div;
        input [7:0]  tx_byte;
        input [7:0]  exp_rx;
        reg [31:0] data; reg [1:0] resp;
        begin
            check_write(BASE + 32'h04, div, OKAY);                // DIV
            check_write(BASE + 32'h00, ctrl_cfg, OKAY);           // config (no start)
            check_write(BASE + 32'h08, {24'b0, tx_byte}, OKAY);   // DATA
            slave_tx = exp_rx;
            check_write(BASE + 32'h00, ctrl_cfg | 32'h1, OKAY);   // START
            poll_done;
            check_val(irq_o === (ctrl_cfg[1] ? 1'b1 : 1'b0), "irq level matches IRQ_EN after DONE");
            axi_read(BASE + 32'h08, data, resp); checks = checks + 1;
            if (resp !== OKAY || data !== {24'b0, exp_rx}) begin
                errors = errors + 1;
                $display("FAIL frame rx data=%h exp %h", data, exp_rx);
            end
            check_val(slave_rx === tx_byte, "slave captured MOSI byte");
            check_val(cs_o === 1'b1, "CS released after frame");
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
        repeat (3) @(posedge clk);
        @(negedge clk);

        // reset state
        check_read(BASE + 32'h10, 32'h5350_4931, OKAY);        // VERSION "SPI1"
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);        // CTRL=0
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);        // STATUS=0
        check_val(cs_o === 1'b1 && sclk_o === 1'b0 && irq_o === 1'b0, "pins idle after reset");

        // mode 0, MSB-first, DIV=1
        tb_cpol = 0; tb_cpha = 0; tb_lsb = 0;
        do_frame(32'h0000_0002, 32'd1, 8'hA5, 8'h3C);
        // STATUS after DATA read: DONE|IRQ_PENDING (RX_VALID cleared by read)
        check_read(BASE + 32'h0C, 32'h0000_000A, OKAY);
        check_write(BASE + 32'h0C, 32'h0000_0002, OKAY);       // W1C DONE
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(irq_o === 1'b0, "irq drops after W1C DONE");
        check_read(BASE + 32'h0C, 32'h0000_0000, OKAY);

        // mode 0, LSB-first, DIV=2
        tb_cpol = 0; tb_cpha = 0; tb_lsb = 1;
        do_frame(32'h0000_0012, 32'd2, 8'h96, 8'hC5);

        // mode 3 (CPOL=1, CPHA=1), MSB-first, DIV=1; sclk idles high after
        tb_cpol = 1; tb_cpha = 1; tb_lsb = 0;
        do_frame(32'h0000_000E, 32'd1, 8'h5A, 8'h99);
        check_val(sclk_o === 1'b1, "sclk idles at CPOL=1 after frame");

        // mode 2 (CPOL=1, CPHA=0), LSB-first, DIV=3
        tb_cpol = 1; tb_cpha = 0; tb_lsb = 1;
        do_frame(32'h0000_0016, 32'd3, 8'h42, 8'h81);

        // busy rejections with a long frame (DIV=50)
        tb_cpol = 0; tb_cpha = 0; tb_lsb = 0;
        check_write(BASE + 32'h04, 32'd50, OKAY);
        check_write(BASE + 32'h00, 32'h0000_0002, OKAY);
        check_write(BASE + 32'h08, 32'h0000_00FF, OKAY);
        slave_tx = 8'h00;
        check_write(BASE + 32'h00, 32'h0000_0003, OKAY);       // START
        check_write(BASE + 32'h08, 32'h0000_0011, SLVERR);     // DATA while BUSY
        check_write(BASE + 32'h00, 32'h0000_0003, SLVERR);     // START while BUSY
        poll_done;
        check_read(BASE + 32'h08, 32'h0000_0000, OKAY);        // RX = slave 0x00
        check_val(slave_rx === 8'hFF, "long frame MOSI byte intact");

        // RO / hole / misaligned rejection
        check_write(BASE + 32'h10, 32'hFFFF_FFFF, SLVERR);     // VERSION RO
        check_write(BASE + 32'h40, 32'hFFFF_FFFF, SLVERR);     // hole
        check_read(BASE + 32'h40, 32'h0, SLVERR);
        check_read(BASE + 32'h02, 32'h0, SLVERR);              // misaligned read

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

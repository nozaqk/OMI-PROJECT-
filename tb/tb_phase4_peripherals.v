//============================================================================
// tb_phase4_peripherals.v - self-checking TB for the Phase 4 slaves
//
// DUTs behind the Phase 1 interconnect (also re-tests address routing):
//   slave0: ROM    0x2000_0000 (window 0x1000, DEPTH=64 words)
//   slave1: UART   0x1000_1000 (LOOPBACK=1, TX_BUSY_CYCLES=48)
//   slave2: TIMER  0x1000_2000
//
// ROM:       contents poked hierarchically after reset; writes -> SLVERR,
//            reads beyond DEPTH (inside the interconnect window) -> SLVERR.
// UART:      TX_READY/BUSY rejection, tx strobe byte capture, loopback RX,
//            DATA read consumes byte, empty read -> SLVERR, RX injection,
//            overrun flag set on second byte + cleared by DATA read.
// TIMER:     one-shot expiry at COMPARE, COUNT holds, STATUS read returns
//            then clears EXPIRED, IRQ_EN gates irq_o, re-arm via COMPARE
//            write, prescaler path exercised.
//============================================================================
`timescale 1ns/1ps

module tb_phase4_peripherals;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10;
    localparam [31:0] ROM_B   = 32'h2000_0000;
    localparam [31:0] UART_B  = 32'h1000_1000;
    localparam [31:0] TIMER_B = 32'h1000_2000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg  [31:0] m_awaddr; reg [2:0] m_awprot; reg m_awvalid; wire m_awready;
    reg  [31:0] m_wdata;  reg [3:0] m_wstrb;  reg m_wvalid;  wire m_wready;
    wire [1:0]  m_bresp;  wire m_bvalid;      reg  m_bready;
    reg  [31:0] m_araddr; reg [2:0] m_arprot; reg m_arvalid; wire m_arready;
    wire [31:0] m_rdata;  wire [1:0] m_rresp; wire m_rvalid; reg m_rready;

    wire [3*32-1:0] s_awaddr, s_araddr, s_wdata_s, s_rdata_s;
    wire [3*3-1:0]  s_awprot, s_arprot;
    wire [3*4-1:0]  s_wstrb;
    wire [3*2-1:0]  s_bresp, s_rresp;
    wire [2:0]      s_awvalid, s_awready, s_wvalid, s_wready;
    wire [2:0]      s_bvalid, s_bready, s_arvalid, s_arready;
    wire [2:0]      s_rvalid, s_rready;

    omi_axi_lite_interconnect #(
        .NUM_SLAVES(3),
        .SLAVE_BASE({TIMER_B, UART_B, ROM_B}),
        .SLAVE_SIZE({32'h0000_1000, 32'h0000_1000, 32'h0000_1000})
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .m_awaddr(m_awaddr), .m_awprot(m_awprot), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_araddr(m_araddr), .m_arprot(m_arprot), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rvalid(m_rvalid), .m_rready(m_rready),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata_s), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata_s), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    omi_rom_axi_lite #(.DEPTH(64), .BASE_ADDR(ROM_B)) u_rom (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(s_awaddr[0*32 +: 32]), .s_awprot(s_awprot[0*3 +: 3]),
        .s_awvalid(s_awvalid[0]), .s_awready(s_awready[0]),
        .s_wdata(s_wdata_s[0*32 +: 32]), .s_wstrb(s_wstrb[0*4 +: 4]),
        .s_wvalid(s_wvalid[0]), .s_wready(s_wready[0]),
        .s_bresp(s_bresp[0*2 +: 2]), .s_bvalid(s_bvalid[0]), .s_bready(s_bready[0]),
        .s_araddr(s_araddr[0*32 +: 32]), .s_arprot(s_arprot[0*3 +: 3]),
        .s_arvalid(s_arvalid[0]), .s_arready(s_arready[0]),
        .s_rdata(s_rdata_s[0*32 +: 32]), .s_rresp(s_rresp[0*2 +: 2]),
        .s_rvalid(s_rvalid[0]), .s_rready(s_rready[0])
    );

    wire [7:0] uart_tx_data_o;
    wire       uart_tx_valid_o;
    reg  [7:0] rx_data_i = 8'h0;
    reg        rx_valid_i = 1'b0;
    omi_uart_axi_lite #(.BASE_ADDR(UART_B), .LOOPBACK(1), .TX_BUSY_CYCLES(48)) u_uart (
        .clk(clk), .rst_n(rst_n),
        .uart_tx_data_o(uart_tx_data_o), .uart_tx_valid_o(uart_tx_valid_o),
        .tx_busy_i(1'b0), .baud_div_o(),
        .rx_data_i(rx_data_i), .rx_valid_i(rx_valid_i),
        .s_awaddr(s_awaddr[1*32 +: 32]), .s_awprot(s_awprot[1*3 +: 3]),
        .s_awvalid(s_awvalid[1]), .s_awready(s_awready[1]),
        .s_wdata(s_wdata_s[1*32 +: 32]), .s_wstrb(s_wstrb[1*4 +: 4]),
        .s_wvalid(s_wvalid[1]), .s_wready(s_wready[1]),
        .s_bresp(s_bresp[1*2 +: 2]), .s_bvalid(s_bvalid[1]), .s_bready(s_bready[1]),
        .s_araddr(s_araddr[1*32 +: 32]), .s_arprot(s_arprot[1*3 +: 3]),
        .s_arvalid(s_arvalid[1]), .s_arready(s_arready[1]),
        .s_rdata(s_rdata_s[1*32 +: 32]), .s_rresp(s_rresp[1*2 +: 2]),
        .s_rvalid(s_rvalid[1]), .s_rready(s_rready[1])
    );

    wire timer_irq_o, timer_expired_o;
    omi_timer_axi_lite #(.BASE_ADDR(TIMER_B)) u_timer (
        .clk(clk), .rst_n(rst_n),
        .timer_irq_o(timer_irq_o), .timer_expired_o(timer_expired_o),
        .s_awaddr(s_awaddr[2*32 +: 32]), .s_awprot(s_awprot[2*3 +: 3]),
        .s_awvalid(s_awvalid[2]), .s_awready(s_awready[2]),
        .s_wdata(s_wdata_s[2*32 +: 32]), .s_wstrb(s_wstrb[2*4 +: 4]),
        .s_wvalid(s_wvalid[2]), .s_wready(s_wready[2]),
        .s_bresp(s_bresp[2*2 +: 2]), .s_bvalid(s_bvalid[2]), .s_bready(s_bready[2]),
        .s_araddr(s_araddr[2*32 +: 32]), .s_arprot(s_arprot[2*3 +: 3]),
        .s_arvalid(s_arvalid[2]), .s_arready(s_arready[2]),
        .s_rdata(s_rdata_s[2*32 +: 32]), .s_rresp(s_rresp[2*2 +: 2]),
        .s_rvalid(s_rvalid[2]), .s_rready(s_rready[2])
    );

    integer errors;
    integer checks;
    reg [7:0] cap [0:63];
    integer cap_n;
    integer irq_high_cycles;
    always @(posedge clk) begin
        if (uart_tx_valid_o) begin cap[cap_n] = uart_tx_data_o; cap_n = cap_n + 1; end
        if (timer_irq_o) irq_high_cycles = irq_high_cycles + 1;
    end

    // ------------------------------------------------------------ BFM tasks
    task axi_write;
        input [31:0] a; input [31:0] d; input [3:0] strb; output [1:0] resp;
        integer to; reg done;
        begin
            resp = OKAY; to = 0;
            @(negedge clk);
            m_awaddr = a; m_awvalid = 1'b1;
            m_wdata = d;  m_wstrb = strb; m_wvalid = 1'b1; m_bready = 1'b0;
            begin : aw_w_wait
                reg awd, wd;
                awd = 1'b0; wd = 1'b0;
                while ((!awd || !wd) && to < 1000) begin
                    @(posedge clk); to = to + 1;
                    if (m_awvalid && m_awready) awd = 1'b1;
                    if (m_wvalid && m_wready)  wd  = 1'b1;
                    @(negedge clk);
                    if (awd) m_awvalid = 1'b0;
                    if (wd)  m_wvalid  = 1'b0;
                end
                if (!awd || !wd) begin errors = errors + 1; $display("FAIL write AW/W timeout %h", a); end
            end
            @(negedge clk); m_bready = 1'b1;
            done = 1'b0; to = 0;
            while (!done && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m_bvalid && m_bready) begin resp = m_bresp; done = 1'b1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL write B timeout %h", a); end
            @(negedge clk); m_bready = 1'b0;
        end
    endtask

    task axi_read;
        input [31:0] a; output [31:0] data; output [1:0] resp;
        integer to; reg done;
        begin
            data = 0; resp = OKAY; done = 1'b0; to = 0;
            @(negedge clk);
            m_araddr = a; m_arvalid = 1'b1; m_rready = 1'b0;
            while (!done && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m_arvalid && m_arready) done = 1'b1;
            end
            if (!done) begin errors = errors + 1; $display("FAIL read AR timeout %h", a); end
            @(negedge clk); m_arvalid = 1'b0; m_rready = 1'b1;
            done = 1'b0; to = 0;
            while (!done && to < 1000) begin
                @(posedge clk); to = to + 1;
                if (m_rvalid && m_rready) begin data = m_rdata; resp = m_rresp; done = 1'b1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL read R timeout %h", a); end
            @(negedge clk); m_rready = 1'b0;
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

    task inject_rx;
        input [7:0] b;
        begin
            @(negedge clk); rx_data_i = b; rx_valid_i = 1'b1;
            @(negedge clk); rx_valid_i = 1'b0;
        end
    endtask

    task poll_timer_expired;
        output [31:0] status_val;
        integer i; reg [1:0] resp; reg found;
        begin
            found = 1'b0; status_val = 0;
            for (i = 0; i < 500 && !found; i = i + 1) begin
                axi_read(TIMER_B + 32'h04, status_val, resp);
                if (resp === OKAY && status_val[0] === 1'b1) found = 1'b1;
            end
            checks = checks + 1;
            if (!found) begin errors = errors + 1; $display("FAIL timer never expired"); end
        end
    endtask

    // --------------------------------------------------------------- tests
    reg [31:0] st;
    integer irq_before;
    initial begin
        errors = 0; checks = 0; cap_n = 0; irq_high_cycles = 0;
        m_awaddr = 0; m_awprot = 0; m_awvalid = 0;
        m_wdata = 0;  m_wstrb = 0;  m_wvalid = 0;  m_bready = 0;
        m_araddr = 0; m_arprot = 0; m_arvalid = 0; m_rready = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;

        // ROM contents (simulating mask programming)
        u_rom.mem[0] = 32'h1111_2222;
        u_rom.mem[1] = 32'h3333_4444;
        u_rom.mem[63] = 32'hCAFE_0001;

        // ---- ROM ----
        check_read(ROM_B + 32'h00, 32'h1111_2222, OKAY);
        check_read(ROM_B + 32'h04, 32'h3333_4444, OKAY);
        check_read(ROM_B + 32'hFC, 32'hCAFE_0001, OKAY);       // last word
        check_write(ROM_B + 32'h00, 32'hFFFF_FFFF, SLVERR);    // ROM is read-only
        check_read(ROM_B + 32'h00, 32'h1111_2222, OKAY);       // unchanged
        check_read(ROM_B + 32'h100, 32'h0, SLVERR);            // beyond DEPTH in window

        // ---- UART ----
        check_read(UART_B + 32'h04, 32'h0000_0001, OKAY);      // TX_READY
        check_read(UART_B + 32'h0C, 32'h5541_5231, OKAY);      // VERSION "UAR1"
        check_write(UART_B + 32'h08, 32'h0000_1234, OKAY);     // BAUD_DIV
        check_read(UART_B + 32'h08, 32'h0000_1234, OKAY);
        check_write(UART_B + 32'h04, 32'h0000_0000, SLVERR);   // STATUS is RO
        check_write(UART_B + 32'h00, 32'h0000_0041, OKAY);     // DATA <- 'A'
        repeat (3) @(posedge clk);
        checks = checks + 1;
        if (cap_n != 1 || cap[0] !== 8'h41) begin
            errors = errors + 1; $display("FAIL UART TX capture n=%0d cap0=%h exp 41", cap_n, cap[0]);
        end
        check_write(UART_B + 32'h00, 32'h0000_0042, SLVERR);   // busy: reject 'B'
        repeat (60) @(posedge clk);                            // busy drains (48 cyc)
        check_read(UART_B + 32'h04, 32'h0000_0003, OKAY);      // TX_READY|RX_VALID(loopback 'A')
        check_read(UART_B + 32'h00, 32'h0000_0041, OKAY);      // read looped 'A', consumes it
        check_read(UART_B + 32'h04, 32'h0000_0001, OKAY);      // RX_VALID cleared
        check_read(UART_B + 32'h00, 32'h0, SLVERR);            // empty RX read
        inject_rx(8'h5A);                                      // 'Z'
        repeat (2) @(posedge clk);
        check_read(UART_B + 32'h04, 32'h0000_0003, OKAY);      // RX_VALID set
        inject_rx(8'h59);                                      // 'Y' arrives while 'Z' unread
        repeat (2) @(posedge clk);
        check_read(UART_B + 32'h04, 32'h0000_0007, OKAY);      // + OVERRUN
        check_read(UART_B + 32'h00, 32'h0000_005A, OKAY);      // first byte kept ('Z')
        check_read(UART_B + 32'h04, 32'h0000_0001, OKAY);      // overrun cleared by DATA read

        // ---- TIMER ----
        check_read(TIMER_B + 32'h14, 32'h5449_4D31, OKAY);     // VERSION "TIM1"
        check_read(TIMER_B + 32'h04, 32'h0000_0000, OKAY);     // STATUS=0 after reset
        check_read(TIMER_B + 32'h08, 32'h0000_0000, OKAY);     // COUNT=0
        check_write(TIMER_B + 32'h04, 32'h0000_0001, SLVERR);  // STATUS RO
        check_write(TIMER_B + 32'h0C, 32'd5, OKAY);            // COMPARE=5
        check_write(TIMER_B + 32'h00, 32'd1, OKAY);            // CTRL enable, irq_en=0
        irq_before = irq_high_cycles;
        poll_timer_expired(st);
        checks = checks + 1;
        if (st !== 32'h0000_0001) begin
            errors = errors + 1; $display("FAIL timer STATUS at expiry=%h exp 1 (irq_en=0)", st);
        end
        repeat (3) @(posedge clk);
        checks = checks + 1;
        if (irq_high_cycles != irq_before) begin
            errors = errors + 1; $display("FAIL timer irq_o asserted while IRQ_EN=0");
        end
        check_read(TIMER_B + 32'h08, 32'd5, OKAY);             // COUNT holds at COMPARE
        check_read(TIMER_B + 32'h04, 32'h0000_0000, OKAY);     // EXPIRED cleared by poll read

        // re-arm with prescaler + IRQ enabled
        check_write(TIMER_B + 32'h0C, 32'd3, OKAY);            // COMPARE=3 (clears EXPIRED)
        check_write(TIMER_B + 32'h08, 32'd0, OKAY);            // COUNT=0
        check_write(TIMER_B + 32'h10, 32'd2, OKAY);            // PRESCALE=2 (tick/3 cyc)
        check_write(TIMER_B + 32'h00, 32'd3, OKAY);            // enable|irq_en
        irq_before = irq_high_cycles;
        poll_timer_expired(st);
        checks = checks + 1;
        if (st !== 32'h0000_0003) begin
            errors = errors + 1; $display("FAIL timer STATUS at expiry=%h exp 3 (expired|irq_pending)", st);
        end
        checks = checks + 1;
        if (irq_high_cycles <= irq_before) begin
            errors = errors + 1; $display("FAIL timer irq_o never asserted with IRQ_EN=1");
        end
        check_read(TIMER_B + 32'h08, 32'd3, OKAY);             // COUNT holds at 3

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

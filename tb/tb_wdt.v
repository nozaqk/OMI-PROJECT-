//============================================================================
// tb_wdt.v - self-checking TB for omi_wdt_axi_lite (Phase 13)
//
// Direct-slave BFM (same style as tb_gpio/tb_intc).  Covers:
//   * reset state & VERSION; SLVERR discipline (RO writes, KICK read,
//     holes, misaligned accesses)
//   * LOAD byte strobes; KICK reload (incl. while disabled, strb0 gate)
//   * enable rising-edge reloads COUNT from LOAD and clears EXPIRED
//   * expiry: EXPIRED sticky, counter holds 0, reset pulse (exactly one
//     per expiry), irq_o = EXPIRED & IRQ_EN (incl. IRQ_EN flip 0->1)
//   * STATUS read returns flags then clears EXPIRED (no reload)
//   * disable freezes COUNT; LOAD=0 expires on first tick after enable
//   * CTRL byte-0 strobe gating; reset clears everything
//============================================================================
`timescale 1ns/1ps

module tb_wdt;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10;
    localparam [31:0] BASE = 32'h1000_8000;
    localparam [31:0] CTRL = BASE + 32'h00;
    localparam [31:0] STATUS = BASE + 32'h04;
    localparam [31:0] COUNT = BASE + 32'h08;
    localparam [31:0] LOAD = BASE + 32'h0C;
    localparam [31:0] KICK = BASE + 32'h10;
    localparam [31:0] VERSION = BASE + 32'h14;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    wire wdt_irq_o;
    wire wdt_expired_o;
    wire wdt_reset_o;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    omi_wdt_axi_lite #(.BASE_ADDR(BASE)) dut (
        .clk(clk), .rst_n(rst_n),
        .wdt_irq_o(wdt_irq_o), .wdt_expired_o(wdt_expired_o), .wdt_reset_o(wdt_reset_o),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    integer errors;
    integer checks;
    integer pulses;

    // count 1-cycle reset pulses (sampled value during the pulse cycle)
    always @(posedge clk)
        if (wdt_reset_o) pulses = pulses + 1;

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
                $display("FAIL write %h data=%h resp=%b(exp %b)", a, d, resp, exp_resp);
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

    // wait (at negedges) until EXPIRED asserts, bounded
    task wait_expire;
        input integer maxc; output reg ok;
        integer n;
        begin
            ok = 1'b0; n = 0;
            while (!ok && n < maxc) begin
                @(negedge clk); n = n + 1;
                if (wdt_expired_o) ok = 1'b1;
            end
        end
    endtask

    reg [31:0] d1; reg [1:0] r1; reg ok;
    reg [31:0] c1, c2;

    initial begin
        errors = 0; checks = 0; pulses = 0;
        s_awaddr = 0; s_awprot = 0; s_awvalid = 0;
        s_wdata = 0; s_wstrb = 0; s_wvalid = 0; s_bready = 0;
        s_araddr = 0; s_arprot = 0; s_arvalid = 0; s_rready = 0;
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (2) @(posedge clk); @(negedge clk);

        // ---- reset state ----
        check_read(VERSION, 32'h5744_5431, OKAY);
        check_read(CTRL, 32'h0, OKAY);
        check_read(STATUS, 32'h0, OKAY);
        check_read(COUNT, 32'h0, OKAY);
        check_read(LOAD, 32'h0, OKAY);
        check_val(wdt_irq_o === 1'b0 && wdt_expired_o === 1'b0 && wdt_reset_o === 1'b0, "rst outputs 0");

        // ---- error discipline (state untouched) ----
        check_write(STATUS, 32'h1, SLVERR);
        check_write(COUNT, 32'h1, SLVERR);
        check_write(VERSION, 32'h1, SLVERR);
        check_read(KICK, 32'h0, SLVERR);
        check_read(BASE + 32'h18, 32'h0, SLVERR);
        check_write(BASE + 32'h18, 32'h1, SLVERR);
        check_read(BASE + 32'h2, 32'h0, SLVERR);
        check_write(BASE + 32'h1, 32'h1, SLVERR);

        // ---- LOAD byte strobes ----
        check_write(LOAD, 32'h1122_3344, OKAY);
        axi_write(LOAD, 32'h0000_AB00, 4'b0010, r1); checks = checks + 1;
        if (r1 !== OKAY) begin errors = errors + 1; $display("FAIL LOAD byte write resp %b", r1); end
        check_read(LOAD, 32'h1122_AB44, OKAY);
        check_write(LOAD, 32'd10, OKAY);

        // ---- KICK while disabled: reloads COUNT, frozen ----
        check_write(KICK, 32'hDEAD_BEEF, OKAY);
        check_read(COUNT, 32'd10, OKAY);
        check_write(LOAD, 32'd7, OKAY);
        axi_write(KICK, 32'h1, 4'b0000, r1); checks = checks + 1;   // strb0=0: no kick
        if (r1 !== OKAY) begin errors = errors + 1; $display("FAIL KICK strb0 resp %b", r1); end
        check_read(COUNT, 32'd10, OKAY);                            // unchanged (not 7)
        check_write(LOAD, 32'd10, OKAY);

        // ---- enable, expiry #1 ----
        check_write(CTRL, 32'd3, OKAY);                             // EN|IRQ_EN; loads 10
        wait_expire(200, ok);
        check_val(ok === 1'b1, "expire1 reached");
        @(negedge clk);
        check_val(wdt_expired_o === 1'b1 && wdt_irq_o === 1'b1, "expire1 pins");
        check_val(pulses === 1, "expire1 one pulse");
        check_read(STATUS, 32'd3, OKAY);                            // EXPIRED|IRQ_PENDING, then clears
        @(negedge clk);
        check_val(wdt_expired_o === 1'b0 && wdt_irq_o === 1'b0, "status rd cleared");
        check_read(STATUS, 32'd0, OKAY);
        check_read(COUNT, 32'd0, OKAY);                             // held at 0

        // ---- kick re-arms while enabled, expiry #2 ----
        check_write(KICK, 32'h1, OKAY);
        axi_read(COUNT, d1, r1); checks = checks + 1;
        if (r1 !== OKAY || d1 < 32'd1 || d1 > 32'd10) begin
            errors = errors + 1; $display("FAIL count after kick %h", d1);
        end
        wait_expire(200, ok);
        check_val(ok === 1'b1, "expire2 reached");
        @(negedge clk);
        check_val(pulses === 2, "expire2 two pulses");

        // ---- IRQ_EN gating: expire with IRQ_EN=0, then flip it ----
        check_read(STATUS, 32'd3, OKAY);                            // consume expiry2
        check_write(KICK, 32'h1, OKAY);
        check_write(CTRL, 32'd1, OKAY);                             // EN only (no rising reload)
        wait_expire(200, ok);
        check_val(ok === 1'b1, "expire3 reached");
        @(negedge clk);
        check_val(wdt_expired_o === 1'b1 && wdt_irq_o === 1'b0, "expire3 irq gated");
        check_val(pulses === 3, "expire3 pulse");
        check_write(CTRL, 32'd3, OKAY);                             // IRQ_EN=1 while EXPIRED
        @(negedge clk);
        check_val(wdt_irq_o === 1'b1, "irq_en flip asserts");
        check_read(STATUS, 32'd3, OKAY);                            // consume

        // ---- disable freezes COUNT ----
        check_write(LOAD, 32'd50, OKAY);
        check_write(KICK, 32'h1, OKAY);                             // count=50
        check_write(CTRL, 32'd0, OKAY);                             // disable quickly
        axi_read(COUNT, c1, r1); checks = checks + 1;
        repeat (15) @(posedge clk); @(negedge clk);
        axi_read(COUNT, c2, r1); checks = checks + 1;
        if (r1 !== OKAY || c1 !== c2 || c1 === 32'd0 || c1 > 32'd50) begin
            errors = errors + 1; $display("FAIL freeze c1=%h c2=%h", c1, c2);
        end

        // ---- enable rising edge reloads + clears, expiry #4/#5 ----
        check_write(LOAD, 32'd30, OKAY);
        check_write(CTRL, 32'd1, OKAY);                             // rising: count=30
        wait_expire(200, ok);
        check_val(ok === 1'b1, "expire4 reached");
        check_write(CTRL, 32'd0, OKAY);                             // disable (EXPIRED stays)
        @(negedge clk);
        check_val(wdt_expired_o === 1'b1, "expired holds disabled");
        check_write(CTRL, 32'd1, OKAY);                             // rising: reload, clear
        @(negedge clk);
        check_val(wdt_expired_o === 1'b0, "rising clears expired");  // LOAD=30 >> write latency
        wait_expire(200, ok);
        check_val(ok === 1'b1, "expire5 reached");
        @(negedge clk);
        check_val(pulses === 5, "five pulses so far");

        // ---- LOAD=0 expires on first tick, expiry #6 ----
        check_write(CTRL, 32'd0, OKAY);
        check_write(LOAD, 32'd0, OKAY);
        check_write(KICK, 32'h1, OKAY);                             // count=0, cleared
        @(negedge clk);
        check_val(wdt_expired_o === 1'b0, "load0 not yet expired");
        check_write(CTRL, 32'd1, OKAY);
        wait_expire(50, ok);
        check_val(ok === 1'b1, "expire6 reached");
        @(negedge clk);
        check_val(pulses === 6, "six pulses");

        // ---- CTRL byte-0 strobe: strb=0 write is a no-op ----
        axi_write(CTRL, 32'hFFFF_FFFF, 4'b0000, r1); checks = checks + 1;
        if (r1 !== OKAY) begin errors = errors + 1; $display("FAIL CTRL strb0 resp %b", r1); end
        check_read(CTRL, 32'd1, OKAY);                              // still EN only
        @(negedge clk);
        check_val(wdt_expired_o === 1'b1, "strb0 kept expired");

        // ---- reset clears everything ----
        @(negedge clk); rst_n = 1'b0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (2) @(posedge clk); @(negedge clk);
        check_read(CTRL, 32'd0, OKAY);
        check_read(STATUS, 32'd0, OKAY);
        check_read(LOAD, 32'd0, OKAY);
        check_read(COUNT, 32'd0, OKAY);
        check_val(wdt_irq_o === 1'b0 && wdt_expired_o === 1'b0 && wdt_reset_o === 1'b0, "rst2 outputs 0");

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

//============================================================================
// tb_intc.v - self-checking TB for omi_intc_axi_lite (Phase 5)
//
// Direct-slave BFM (same style as tb_sec_ctrl).  Covers:
//   * reset state: GLOBAL_EN=0, ENABLE=0, PENDING reads sources & ENABLE,
//     irq_o gated off by GLOBAL_EN even when a source is pending
//   * per-source ENABLE gating of PENDING and irq_o
//   * GLOBAL_EN gating of irq_o (PENDING stays visible with gate closed)
//   * VERSION read, RO/hole/misaligned write+read rejection
//   * Phase 12: PRIO regs (reset 0 = unclaimable), CLAIM picks highest
//     priority (tie -> lowest index), in-service masking of PENDING/
//     irq_o, COMPLETE release, bad-id no-op, CLAIM=0 when none/prio=0
//   * EOI_COUNT: counts rising-edge events only (level held = 1 event),
//     either source bit counts, falling/re-assert cycles do not recount
//============================================================================
`timescale 1ns/1ps

module tb_intc;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10;
    localparam [31:0] BASE = 32'h1000_3000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg  [1:0] irq_i = 2'b00;
    reg  [1:0] eoi_i = 2'b00;
    wire [1:0] irq_o;
    wire [1:0] pending_o;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    omi_intc_axi_lite #(.BASE_ADDR(BASE), .NUM_IRQ(2)) dut (
        .clk(clk), .rst_n(rst_n),
        .irq_i(irq_i), .eoi_i(eoi_i), .irq_o(irq_o), .pending_o(pending_o),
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

        // reset state with both sources asserted
        @(negedge clk); irq_i = 2'b11;
        repeat (2) @(posedge clk);
        check_read(BASE + 32'h0C, 32'h494E_5443, OKAY);       // VERSION "INTC"
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);       // CTRL global off
        check_read(BASE + 32'h04, 32'h0000_0000, OKAY);       // ENABLE=0
        check_read(BASE + 32'h08, 32'h0000_0000, OKAY);       // PENDING gated by ENABLE
        check_val(irq_o === 2'b00 && pending_o === 2'b00, "outputs zero after reset");

        // enable source0 only: pending shows bit0, global still off -> irq_o=0
        check_write(BASE + 32'h04, 32'h0000_0001, OKAY);
        repeat (2) @(posedge clk);
        check_val(pending_o === 2'b01 && irq_o === 2'b00, "pending visible, global gate closed");
        check_read(BASE + 32'h08, 32'h0000_0001, OKAY);

        // open global gate: irq_o bit0 follows pending, bit1 still masked
        check_write(BASE + 32'h00, 32'h0000_0001, OKAY);
        repeat (2) @(posedge clk);
        check_val(irq_o === 2'b01, "irq_o bit0 asserted through gate");

        // enable source1 too
        check_write(BASE + 32'h04, 32'h0000_0003, OKAY);
        repeat (2) @(posedge clk);
        check_val(irq_o === 2'b11 && pending_o === 2'b11, "both sources through");

        // source0 drops: level behaviour (no latching in the INTC)
        @(negedge clk); irq_i = 2'b10;
        repeat (2) @(posedge clk);
        check_val(irq_o === 2'b10, "level source0 drop propagates");

        // close global gate: outputs off, PENDING register unaffected
        check_write(BASE + 32'h00, 32'h0000_0000, OKAY);
        repeat (2) @(posedge clk);
        check_val(irq_o === 2'b00 && pending_o === 2'b10, "global gate closes outputs only");
        check_read(BASE + 32'h08, 32'h0000_0002, OKAY);

        // RO / hole / misaligned rejection
        check_write(BASE + 32'h08, 32'hFFFF_FFFF, SLVERR);    // PENDING RO
        check_write(BASE + 32'h0C, 32'hFFFF_FFFF, SLVERR);    // VERSION RO
        check_write(BASE + 32'h40, 32'hFFFF_FFFF, SLVERR);    // hole
        check_read(BASE + 32'h40, 32'h0, SLVERR);
        check_write(BASE + 32'h01, 32'hFFFF_FFFF, SLVERR);    // misaligned
        check_read(BASE + 32'h02, 32'h0, SLVERR);             // misaligned read

        // EOI counting: rising edges only
        check_read(BASE + 32'h10, 32'd0, OKAY);               // EOI_COUNT=0
        @(negedge clk); eoi_i = 2'b01;
        repeat (3) @(posedge clk);                            // held level = 1 event
        @(negedge clk); eoi_i = 2'b11;                        // second bit rises
        repeat (3) @(posedge clk);
        @(negedge clk); eoi_i = 2'b00;
        repeat (2) @(posedge clk);
        check_read(BASE + 32'h10, 32'd2, OKAY);               // two rising events
        @(negedge clk); eoi_i = 2'b10;                        // re-assert after drop
        repeat (2) @(posedge clk);
        @(negedge clk); eoi_i = 2'b00;
        repeat (2) @(posedge clk);
        check_read(BASE + 32'h10, 32'd3, OKAY);

        // ---- Phase 12: priority + claim/complete (NUM_IRQ=2 here) ----
        // state now: ENABLE=3, GLOBAL_EN=0, irq_i=2'b10 (set below explicitly)
        check_read(BASE + 32'h18, 32'h0000_0000, OKAY);       // PRIO0 resets 0
        check_read(BASE + 32'h1C, 32'h0000_0000, OKAY);       // PRIO1 resets 0
        @(negedge clk); irq_i = 2'b11;
        repeat (2) @(posedge clk); @(negedge clk);
        check_read(BASE + 32'h14, 32'h0000_0000, OKAY);       // CLAIM=0: prio 0 never selected
        check_val(pending_o === 2'b11, "claim=0 does not mark in-service");
        check_write(BASE + 32'h18, 32'h0000_0001, OKAY);      // PRIO0=1
        check_write(BASE + 32'h1C, 32'h0000_0009, OKAY);      // PRIO1=9
        check_read(BASE + 32'h1C, 32'h0000_0009, OKAY);       // PRIO1 readback
        check_read(BASE + 32'h14, 32'h0000_0002, OKAY);       // CLAIM -> source1 (id 2)
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(pending_o === 2'b01, "claimed source masked from pending_o");
        check_read(BASE + 32'h08, 32'h0000_0001, OKAY);       // PENDING reg agrees
        check_read(BASE + 32'h14, 32'h0000_0001, OKAY);       // CLAIM -> source0 next
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(pending_o === 2'b00, "both claimed: pending empty");
        check_write(BASE + 32'h14, 32'h0000_0002, OKAY);      // COMPLETE id2
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(pending_o === 2'b10, "complete(2) re-pends source1");
        check_write(BASE + 32'h14, 32'h0000_0001, OKAY);      // COMPLETE id1
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(pending_o === 2'b11, "complete(1) re-pends source0");
        check_write(BASE + 32'h18, 32'h0000_0001, OKAY);      // PRIO0=1 (already)
        check_write(BASE + 32'h1C, 32'h0000_0001, OKAY);      // PRIO1=1 (tie)
        check_read(BASE + 32'h14, 32'h0000_0001, OKAY);       // tie -> lowest index
        check_write(BASE + 32'h14, 32'h0000_0001, OKAY);      // COMPLETE id1
        repeat (2) @(posedge clk); @(negedge clk);
        // in-service masking of irq_o lines with the global gate open
        check_write(BASE + 32'h1C, 32'h0000_0009, OKAY);      // PRIO1=9 again
        check_write(BASE + 32'h00, 32'h0000_0001, OKAY);      // GLOBAL_EN=1
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(irq_o === 2'b11, "both lines asserted through gate");
        check_read(BASE + 32'h14, 32'h0000_0002, OKAY);       // CLAIM -> source1
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(irq_o === 2'b01, "claimed line drops while in-service");
        check_write(BASE + 32'h14, 32'h0000_0002, OKAY);      // COMPLETE id2
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(irq_o === 2'b11, "complete re-asserts line");
        check_write(BASE + 32'h14, 32'h0000_0007, OKAY);      // COMPLETE bad id: no-op OKAY
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(pending_o === 2'b11, "bad complete id changes nothing");
        check_write(BASE + 32'h20, 32'h0000_0001, SLVERR);    // PRIO2 doesn't exist (NUM_IRQ=2)
        check_read(BASE + 32'h20, 32'h0, SLVERR);

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

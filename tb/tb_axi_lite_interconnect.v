//============================================================================
// tb_axi_lite_interconnect.v - self-checking TB for the Phase 1 bus
//
// DUT: omi_axi_lite_interconnect (1 master -> 2 slaves)
//   slave0: SRAM   0x0000_0000 size 0x4000 (omi_sram_axi_lite, 4096 words)
//   slave1: SRAM   0x1000_0000 size 0x4000 (omi_sram_axi_lite, 1024 words)
//
// A procedural AXI-Lite master BFM (drive on negedge, sample on posedge)
// issues transactions and checks BRESP/RRESP + readback data.  Directed
// tests cover: slave isolation, byte strobes, DECERR on unmapped writes
// AND reads, stalled BREADY/RREADY, WVALID-before-AWVALID (legal AXI that
// must not be accepted early), read/write channel overlap, back-to-back
// bursts of single-beat transactions.
//============================================================================
`timescale 1ns/1ps

module tb_axi_lite_interconnect;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10, DECERR = 2'b11;
    localparam integer NUM_SLAVES = 2;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // master-side signals
    reg  [31:0] m_awaddr; reg [2:0] m_awprot; reg m_awvalid; wire m_awready;
    reg  [31:0] m_wdata;  reg [3:0] m_wstrb;  reg m_wvalid;  wire m_wready;
    wire [1:0]  m_bresp;  wire m_bvalid;      reg  m_bready;
    reg  [31:0] m_araddr; reg [2:0] m_arprot; reg m_arvalid; wire m_arready;
    wire [31:0] m_rdata;  wire [1:0] m_rresp; wire m_rvalid; reg m_rready;

    // slave-side packed vectors
    wire [NUM_SLAVES*32-1:0] s_awaddr, s_araddr, s_wdata_s, s_rdata_s;
    wire [NUM_SLAVES*3-1:0]  s_awprot, s_arprot;
    wire [NUM_SLAVES-1:0]    s_awvalid, s_awready, s_wvalid, s_wready;
    wire [NUM_SLAVES-1:0]    s_bvalid, s_bready, s_arvalid, s_arready;
    wire [NUM_SLAVES-1:0]    s_rvalid, s_rready;
    wire [NUM_SLAVES*4-1:0]  s_wstrb;
    wire [NUM_SLAVES*2-1:0]  s_bresp, s_rresp;

    omi_axi_lite_interconnect #(
        .NUM_SLAVES(NUM_SLAVES),
        .SLAVE_BASE({32'h1000_0000, 32'h0000_0000}),
        .SLAVE_SIZE({32'h0000_4000, 32'h0000_4000})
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

    omi_sram_axi_lite #(.DEPTH(4096), .BASE_ADDR(32'h0000_0000)) u_sram0 (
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

    omi_sram_axi_lite #(.DEPTH(1024), .BASE_ADDR(32'h1000_0000)) u_sram1 (
        .clk(clk), .rst_n(rst_n),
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

    integer errors;
    integer checks;

    // ------------------------------------------------------------ BFM tasks
    task axi_write;
        input [31:0] a; input [31:0] d; input [3:0] strb;
        input integer bstall; output [1:0] resp;
        integer to; reg done;
        begin
            resp = OKAY; done = 1'b0; to = 0;
            @(negedge clk);
            m_awaddr = a; m_awvalid = 1'b1;
            m_wdata = d;  m_wstrb = strb; m_wvalid = 1'b1;
            m_bready = 1'b0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (m_awvalid && m_awready) done = 1'b1;
            end
            if (!done) begin errors = errors + 1; $display("FAIL write AW timeout addr=%h", a); end
            @(negedge clk); m_awvalid = 1'b0;
            done = 1'b0; to = 0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (m_wvalid && m_wready) done = 1'b1;
            end
            if (!done) begin errors = errors + 1; $display("FAIL write W timeout addr=%h", a); end
            @(negedge clk); m_wvalid = 1'b0;
            repeat (bstall) @(posedge clk);
            @(negedge clk); m_bready = 1'b1;
            done = 1'b0; to = 0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (m_bvalid && m_bready) begin resp = m_bresp; done = 1'b1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL write B timeout addr=%h", a); end
            @(negedge clk); m_bready = 1'b0;
        end
    endtask

    task axi_read;
        input [31:0] a; input integer rstall;
        output [31:0] data; output [1:0] resp;
        integer to; reg done;
        begin
            data = 0; resp = OKAY; done = 1'b0; to = 0;
            @(negedge clk);
            m_araddr = a; m_arvalid = 1'b1; m_rready = 1'b0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (m_arvalid && m_arready) done = 1'b1;
            end
            if (!done) begin errors = errors + 1; $display("FAIL read AR timeout addr=%h", a); end
            @(negedge clk); m_arvalid = 1'b0;
            repeat (rstall) @(posedge clk);
            @(negedge clk); m_rready = 1'b1;
            done = 1'b0; to = 0;
            while (!done && to < 500) begin
                @(posedge clk); to = to + 1;
                if (m_rvalid && m_rready) begin
                    data = m_rdata; resp = m_rresp; done = 1'b1;
                end
            end
            if (!done) begin errors = errors + 1; $display("FAIL read R timeout addr=%h", a); end
            @(negedge clk); m_rready = 1'b0;
        end
    endtask

    task check_write;
        input [31:0] a; input [31:0] d; input [3:0] strb; input [1:0] exp_resp;
        reg [1:0] resp;
        begin
            axi_write(a, d, strb, 0, resp); checks = checks + 1;
            if (resp !== exp_resp) begin
                errors = errors + 1;
                $display("FAIL write %h data=%h resp=%b exp %b", a, d, resp, exp_resp);
            end
        end
    endtask

    task check_read;
        input [31:0] a; input [31:0] exp_data; input [1:0] exp_resp;
        reg [31:0] data; reg [1:0] resp;
        begin
            axi_read(a, 0, data, resp); checks = checks + 1;
            if (resp !== exp_resp || (exp_resp == OKAY && data !== exp_data)) begin
                errors = errors + 1;
                $display("FAIL read %h data=%h(exp %h) resp=%b(exp %b)",
                         a, data, exp_data, resp, exp_resp);
            end
        end
    endtask

    // --------------------------------------------------------------- tests
    integer i;
    reg [31:0] rd_lo, rd_hi;
    reg [1:0]  rresp_lo, rresp_hi;
    initial begin
        errors = 0; checks = 0;
        m_awaddr = 0; m_awprot = 0; m_awvalid = 0;
        m_wdata = 0;  m_wstrb = 0;  m_wvalid = 0;  m_bready = 0;
        m_araddr = 0; m_arprot = 0; m_arvalid = 0; m_rready = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;

        // 1) basic write/read on both slaves + isolation
        check_write(32'h0000_0010, 32'hDEAD_0001, 4'b1111, OKAY);
        check_read (32'h0000_0010, 32'hDEAD_0001, OKAY);
        check_write(32'h1000_0010, 32'hCAFE_BABE, 4'b1111, OKAY);
        check_read (32'h1000_0010, 32'hCAFE_BABE, OKAY);
        check_read (32'h0000_0010, 32'hDEAD_0001, OKAY);   // slave0 untouched

        // 2) byte strobes
        check_write(32'h0000_0010, 32'h1122_3344, 4'b0011, OKAY);
        check_read (32'h0000_0010, 32'hDEAD_3344, OKAY);
        check_write(32'h0000_0010, 32'hAABB_CCDD, 4'b1100, OKAY);
        check_read (32'h0000_0010, 32'hAABB_3344, OKAY);
        check_write(32'h0000_0010, 32'hFFFF_FFFF, 4'b0000, OKAY); // strobe-none = no-op
        check_read (32'h0000_0010, 32'hAABB_3344, OKAY);

        // 3) unmapped accesses -> DECERR, no side effects
        check_write(32'h2000_0000, 32'h1234_5678, 4'b1111, DECERR);
        check_read (32'h2000_0000, 32'h0000_0000, DECERR);
        check_write(32'h1000_4000, 32'h1234_5678, 4'b1111, DECERR); // just above slave1
        check_read (32'h1000_4000, 32'h0000_0000, DECERR);
        check_read (32'h0000_4000, 32'h0000_0000, DECERR);          // just above slave0

        // 4) stalled BREADY / RREADY
        axi_write(32'h0000_0020, 32'h0BAD_F00D, 4'b1111, 5, rresp_lo);
        checks = checks + 1;
        if (rresp_lo !== OKAY) begin errors = errors + 1; $display("FAIL stalled-B write resp=%b", rresp_lo); end
        axi_read(32'h0000_0020, 7, rd_lo, rresp_lo); checks = checks + 1;
        if (rresp_lo !== OKAY || rd_lo !== 32'h0BAD_F00D) begin
            errors = errors + 1; $display("FAIL stalled-R read data=%h resp=%b", rd_lo, rresp_lo);
        end

        // 5) WVALID presented BEFORE AWVALID: must be held, not accepted early
        @(negedge clk);
        m_wdata = 32'h5EED_0001; m_wstrb = 4'b1111; m_wvalid = 1'b1; m_bready = 1'b1;
        m_awaddr = 32'h1000_0030; m_awvalid = 1'b0;
        repeat (3) begin
            @(posedge clk); checks = checks + 1;
            if (m_wready) begin
                errors = errors + 1;
                $display("FAIL W accepted before AW was presented/latched");
            end
        end
        @(negedge clk); m_awvalid = 1'b1;
        begin : w_first_txn
            integer to; reg awd, wd, bd;
            awd = 0; wd = 0; bd = 0; to = 0;
            while ((!awd || !wd || !bd) && to < 500) begin
                @(posedge clk); to = to + 1;
                if (m_awvalid && m_awready) awd = 1;
                if (m_wvalid && m_wready) wd = 1;
                if (m_bvalid && m_bready) begin
                    bd = 1; checks = checks + 1;
                    if (m_bresp !== OKAY) begin
                        errors = errors + 1; $display("FAIL W-first txn BRESP=%b", m_bresp);
                    end
                end
                @(negedge clk);
                if (awd) m_awvalid = 1'b0;
                if (wd)  m_wvalid = 1'b0;
            end
            if (!awd || !wd || !bd) begin
                errors = errors + 1; $display("FAIL W-first txn timeout aw=%b w=%b b=%b", awd, wd, bd);
            end
            m_bready = 1'b0;
        end
        check_read(32'h1000_0030, 32'h5EED_0001, OKAY);

        // 6) read and write channels overlap (fork the two BFMs)
        check_write(32'h0000_0040, 32'h1111_2222, 4'b1111, OKAY);
        fork
            axi_write(32'h1000_0040, 32'h3333_4444, 4'b1111, 3, rresp_lo);
            axi_read (32'h0000_0040, 2, rd_lo, rresp_hi);
        join
        checks = checks + 1;
        if (rresp_lo !== OKAY || rresp_hi !== OKAY || rd_lo !== 32'h1111_2222) begin
            errors = errors + 1;
            $display("FAIL overlapped txn wr_resp=%b rd_data=%h rd_resp=%b", rresp_lo, rd_lo, rresp_hi);
        end
        check_read(32'h1000_0040, 32'h3333_4444, OKAY);

        // 7) back-to-back sequential writes + readback
        for (i = 0; i < 16; i = i + 1)
            check_write(32'h0000_0100 + i*4, 32'hC000_0000 + i, 4'b1111, OKAY);
        for (i = 0; i < 16; i = i + 1)
            check_read(32'h0000_0100 + i*4, 32'hC000_0000 + i, OKAY);

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

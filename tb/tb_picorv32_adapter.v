//============================================================================
// tb_picorv32_adapter.v - self-checking TB for omi_picorv32_axi_adapter
// (Phase 9, precise bus errors)
//
// The DUT's native core port is driven by a BFM; its AXI master port is
// terminated by a small behavioral slave:
//   read  0x1000 -> 0xCAFE_BABE / OKAY
//   read  0x2000 -> 0xFFFF_FFFF / SLVERR   (adapter must deliver 0)
//   read  other  -> 0x0000_0000 / DECERR   (adapter must deliver 0)
//   write 0x3000 -> SLVERR, other writes -> OKAY
// Covers: OKAY read/write pass-through, error read suppression + fault
// record + bus_err completion pulse, error write fault record, DECERR,
// and clean operation after faults.
//============================================================================
`timescale 1ns/1ps

module tb_picorv32_adapter;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // native BFM
    reg        mem_valid = 1'b0;
    wire       mem_ready;
    reg [31:0] mem_addr = 0, mem_wdata = 0;
    reg [3:0]  mem_wstrb = 0;
    wire [31:0] mem_rdata;

    wire        bus_err;
    wire [31:0] fault_addr;
    wire [1:0]  fault_resp;
    wire        fault_write;

    // AXI wires
    wire        awvalid, awready, wvalid, wready, bvalid, bready;
    wire [31:0] awaddr, wdata;
    wire [2:0]  awprot;
    wire [3:0]  wstrb;
    wire [1:0]  bresp;
    wire        arvalid, arready, rvalid, rready;
    wire [31:0] araddr;
    wire [2:0]  arprot;
    wire [31:0] rdata;
    wire [1:0]  rresp;

    omi_picorv32_axi_adapter dut (
        .clk(clk), .rst_n(rst_n),
        .mem_valid_i(mem_valid), .mem_ready_o(mem_ready),
        .mem_addr_i(mem_addr), .mem_wdata_i(mem_wdata), .mem_wstrb_i(mem_wstrb),
        .mem_rdata_o(mem_rdata),
        .bus_err_o(bus_err),
        .fault_addr_o(fault_addr), .fault_resp_o(fault_resp), .fault_write_o(fault_write),
        .m_awvalid(awvalid), .m_awready(awready), .m_awaddr(awaddr), .m_awprot(awprot),
        .m_wvalid(wvalid), .m_wready(wready), .m_wdata(wdata), .m_wstrb(wstrb),
        .m_bvalid(bvalid), .m_bready(bready), .m_bresp(bresp),
        .m_arvalid(arvalid), .m_arready(arready), .m_araddr(araddr), .m_arprot(arprot),
        .m_rvalid(rvalid), .m_rready(rready), .m_rdata(rdata), .m_rresp(rresp)
    );

    // ------------------------------------------------------- AXI slave model
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10, DECERR = 2'b11;

    // read channel: immediate AR accept, 2-cycle delay, then R until taken
    reg [1:0]  rs_state = 2'd0;
    reg [31:0] rs_addr = 0;
    integer    rs_delay = 0;
    assign arready = (rs_state == 2'd0);
    assign rvalid  = (rs_state == 2'd2);
    assign rdata   = (rs_addr == 32'h1000) ? 32'hCAFE_BABE :
                     (rs_addr == 32'h2000) ? 32'hFFFF_FFFF : 32'h0000_0000;
    assign rresp   = (rs_addr == 32'h1000) ? OKAY :
                     (rs_addr == 32'h2000) ? SLVERR : DECERR;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs_state <= 2'd0; rs_addr <= 0; rs_delay <= 0;
        end else begin
            case (rs_state)
                2'd0: if (arvalid && arready) begin
                    rs_addr <= araddr; rs_delay <= 2; rs_state <= 2'd1;
                end
                2'd1: if (rs_delay == 0) rs_state <= 2'd2;
                      else rs_delay <= rs_delay - 1;
                2'd2: if (rready) rs_state <= 2'd0;
                default: rs_state <= 2'd0;
            endcase
        end
    end

    // write channel: accept AW/W (either order), delay, then B until taken
    reg [1:0]  ws_state = 2'd0;
    reg [31:0] ws_addr = 0;
    reg        ws_aw_seen = 0, ws_w_seen = 0;
    integer    ws_delay = 0;
    assign awready = (ws_state == 2'd0);
    assign wready  = (ws_state == 2'd0);
    assign bvalid  = (ws_state == 2'd2);
    assign bresp   = (ws_addr == 32'h3000) ? SLVERR : OKAY;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ws_state <= 2'd0; ws_addr <= 0; ws_aw_seen <= 0; ws_w_seen <= 0; ws_delay <= 0;
        end else begin
            case (ws_state)
                2'd0: begin
                    if (awvalid && awready) begin ws_addr <= awaddr; ws_aw_seen <= 1'b1; end
                    if (wvalid && wready) ws_w_seen <= 1'b1;
                    if ((ws_aw_seen || (awvalid && awready)) &&
                        (ws_w_seen  || (wvalid  && wready))) begin
                        ws_delay <= 1; ws_state <= 2'd1; ws_aw_seen <= 1'b0; ws_w_seen <= 1'b0;
                    end
                end
                2'd1: if (ws_delay == 0) ws_state <= 2'd2;
                      else ws_delay <= ws_delay - 1;
                2'd2: if (bready) ws_state <= 2'd0;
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

    reg txn_bus_err = 1'b0;   // bus_err level seen in the completion cycle

    // one native transaction; captures rdata in the mem_ready cycle
    task native_txn;
        input [31:0] a; input [31:0] wd; input [3:0] ws; output [31:0] rd;
        integer to; reg done;
        begin
            rd = 0; done = 1'b0; to = 0; txn_bus_err = 1'b0;
            @(negedge clk);
            mem_addr = a; mem_wdata = wd; mem_wstrb = ws; mem_valid = 1'b1;
            while (!done && to < 300) begin
                @(negedge clk); to = to + 1;
                if (mem_ready) begin rd = mem_rdata; txn_bus_err = bus_err; done = 1'b1; end
            end
            if (!done) begin errors = errors + 1; $display("FAIL native txn timeout addr=%h", a); end
            @(negedge clk); mem_valid = 1'b0;
        end
    endtask

    task settle;   // let the completion pulse fully retire
        begin
            repeat (3) @(posedge clk);
            @(negedge clk);
        end
    endtask

    // --------------------------------------------------------------- tests
    reg [31:0] rd;
    initial begin
        errors = 0; checks = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (3) @(posedge clk);
        @(negedge clk);
        check_val(bus_err === 1'b0 && fault_resp === OKAY, "no fault after reset");

        // OKAY read passes data through
        native_txn(32'h1000, 0, 4'b0000, rd);
        check_val(rd === 32'hCAFE_BABE, "OKAY read data passes through");
        check_val(bus_err === 1'b0, "OKAY read raises no fault");

        // SLVERR read: data suppressed to 0, fault latched, level held
        native_txn(32'h2000, 0, 4'b0000, rd);
        check_val(rd === 32'h0000_0000, "SLVERR read data suppressed to 0");
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(txn_bus_err === 1'b1 && bus_err === 1'b0, "bus_err pulsed at read completion only");
        check_val(fault_addr === 32'h2000 && fault_resp === SLVERR && fault_write === 1'b0,
                  "fault record: addr/resp/is_write for read");
        settle;
        check_val(bus_err === 1'b0, "bus_err stays low after pulse (no level hold)");

        // SLVERR write: fault record is_write
        native_txn(32'h3000, 32'h1234_5678, 4'b1111, rd);
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(txn_bus_err === 1'b1 && bus_err === 1'b0, "bus_err pulsed at write completion only");
        check_val(fault_addr === 32'h3000 && fault_resp === SLVERR && fault_write === 1'b1,
                  "fault record: addr/resp/is_write for write");
        settle;
        check_val(bus_err === 1'b0, "bus_err stays low after write pulse");

        // OKAY write: no fault
        native_txn(32'h1004, 32'hDEAD_BEEF, 4'b1111, rd);
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(bus_err === 1'b0 && txn_bus_err === 1'b0, "OKAY write raises no fault");

        // DECERR read: suppressed + fault resp=11
        native_txn(32'h9000, 0, 4'b0000, rd);
        check_val(rd === 32'h0000_0000, "DECERR read data suppressed to 0");
        repeat (2) @(posedge clk); @(negedge clk);
        check_val(txn_bus_err === 1'b1 && fault_resp === DECERR && fault_addr === 32'h9000,
                  "DECERR fault record + pulse");
        settle;

        // clean read still works after faults
        native_txn(32'h1000, 0, 4'b0000, rd);
        check_val(rd === 32'hCAFE_BABE && bus_err === 1'b0 && txn_bus_err === 1'b0, "OKAY read works after fault recovery");

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

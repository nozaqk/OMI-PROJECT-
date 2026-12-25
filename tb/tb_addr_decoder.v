//============================================================================
// tb_addr_decoder.v - self-checking TB for omi_addr_decoder (Phase 1)
//
// Checks: every window's base / last word / first address above the window /
// address below the window, unmapped holes, one-hotness, idx and offset.
// A second instance with a different slave count/map proves the parameters
// really are parameters (not hard-wired constants).
//============================================================================
`timescale 1ns/1ps

module tb_addr_decoder;
    reg  [31:0] addr;
    wire [3:0]  sel;
    wire [1:0]  idx;
    wire        err;
    wire [31:0] offset;

    // slave0 SRAM 0x0000_0000/64K, slave1 SEC 0x1000_0000/4K,
    // slave2 UART 0x1000_1000/4K, slave3 GPIO 0x1000_2000/4K (decoder defaults)
    omi_addr_decoder dut (
        .addr_i(addr), .sel_o(sel), .idx_o(idx), .err_o(err), .offset_o(offset)
    );

    // second configuration: 2 slaves
    reg  [31:0] addr2;
    wire [1:0]  sel2;
    wire [0:0]  idx2;
    wire        err2;
    wire [31:0] offset2;
    omi_addr_decoder #(
        .NUM_SLAVES(2),
        .SLAVE_BASE({32'h1000_0000, 32'h0000_0000}),
        .SLAVE_SIZE({32'h0000_1000, 32'h0000_8000})
    ) dut2 (
        .addr_i(addr2), .sel_o(sel2), .idx_o(idx2), .err_o(err2), .offset_o(offset2)
    );

    integer errors;
    integer checks;

    task check;
        input [31:0] a;
        input [3:0]  exp_sel;
        input [31:0] exp_off;
        begin
            addr = a; checks = checks + 1;
            #1;
            if (sel !== exp_sel || err !== ~|exp_sel || offset !== exp_off ||
                (exp_sel !== 4'b0 && sel[idx] !== 1'b1)) begin
                errors = errors + 1;
                $display("FAIL addr=%h sel=%b(exp %b) err=%b off=%h(exp %h)",
                         a, sel, exp_sel, err, offset, exp_off);
            end
        end
    endtask

    initial begin
        errors = 0; checks = 0; addr = 0; addr2 = 0;

        // slave 0: SRAM window [0x0000_0000, 0x0001_0000)
        check(32'h0000_0000, 4'b0001, 32'h0000_0000);
        check(32'h0000_0004, 4'b0001, 32'h0000_0004);
        check(32'h0000_FFFC, 4'b0001, 32'h0000_FFFC);
        check(32'h0001_0000, 4'b0000, 32'h0000_0000);   // just above SRAM

        // hole between SRAM and peripherals
        check(32'h0FFF_FFFC, 4'b0000, 32'h0000_0000);

        // slave 1: SEC window
        check(32'h1000_0000, 4'b0010, 32'h0000_0000);
        check(32'h1000_0FFC, 4'b0010, 32'h0000_0FFC);
        check(32'h1000_1000, 4'b0100, 32'h0000_0000);   // next window, not SEC

        // slave 2: UART window
        check(32'h1000_1FFC, 4'b0100, 32'h0000_0FFC);

        // slave 3: GPIO window
        check(32'h1000_2000, 4'b1000, 32'h0000_0000);
        check(32'h1000_2FFC, 4'b1000, 32'h0000_0FFC);
        check(32'h1000_3000, 4'b0000, 32'h0000_0000);   // just above GPIO

        // far unmapped
        check(32'h2000_0000, 4'b0000, 32'h0000_0000);
        check(32'hFFFF_FFFC, 4'b0000, 32'h0000_0000);

        // --- instance 2: 2 slaves, SRAM only 32K ---
        addr2 = 32'h0000_7FFC; #1;
        checks = checks + 1;
        if (sel2 !== 2'b01 || err2 !== 1'b0 || offset2 !== 32'h7FFC) begin
            errors = errors + 1;
            $display("FAIL dut2 SRAM top sel2=%b err2=%b off2=%h", sel2, err2, offset2);
        end
        addr2 = 32'h0000_8000; #1;   // above 32K SRAM in this config
        checks = checks + 1;
        if (sel2 !== 2'b00 || err2 !== 1'b1) begin
            errors = errors + 1;
            $display("FAIL dut2 above SRAM sel2=%b err2=%b", sel2, err2);
        end
        addr2 = 32'h1000_0004; #1;
        checks = checks + 1;
        if (sel2 !== 2'b10 || idx2 !== 1'b1 || offset2 !== 32'h4) begin
            errors = errors + 1;
            $display("FAIL dut2 SEC sel2=%b idx2=%b off2=%h", sel2, idx2, offset2);
        end

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d of %0d checks failed)", errors, checks);
        $finish;
    end
endmodule

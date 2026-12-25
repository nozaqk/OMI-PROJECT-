//============================================================================
// tb_uart_serial.v - self-checking TB for omi_uart_tx + omi_uart_rx (Phase 7)
//
// The TX serial output is wired straight into the RX serial input
// (external loopback, as a board would with TX->RX strap).  Tests:
//   * idle line high, no spurious receives
//   * waveform: start/data(LSB-first)/stop bits sampled at mid-bit
//   * byte integrity for 0x55/0x00/0xFF at baud_div=2
//   * tx_valid while busy is ignored (first byte wins)
//   * start-bit glitch (short low pulse) rejected, no byte, no framing err
//   * framing error (stop bit held low) pulses framing_err, byte dropped
//   * baud_div=1 and baud_div=3 loopback still byte-exact
//============================================================================
`timescale 1ns/1ps

module tb_uart_serial;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg [31:0] baud_div_i = 32'd2;
    reg [7:0]  tx_byte_i = 8'h00;
    reg        tx_valid_i = 1'b0;
    wire       serial_tx;
    wire       tx_busy_o, tx_done_o;

    // RX input mux: loopback from TX, or TB-forced for glitch/frame tests
    reg        force_en = 1'b0;
    reg        force_val = 1'b1;
    wire       serial_rx = force_en ? force_val : serial_tx;

    wire [7:0] rx_data_o;
    wire       rx_valid_o, framing_err_o;

    omi_uart_tx u_tx (
        .clk(clk), .rst_n(rst_n), .baud_div_i(baud_div_i),
        .tx_byte_i(tx_byte_i), .tx_valid_i(tx_valid_i),
        .serial_o(serial_tx), .tx_busy_o(tx_busy_o), .tx_done_o(tx_done_o)
    );

    omi_uart_rx u_rx (
        .clk(clk), .rst_n(rst_n), .baud_div_i(baud_div_i),
        .serial_i(serial_rx),
        .rx_data_o(rx_data_o), .rx_valid_o(rx_valid_o),
        .framing_err_o(framing_err_o)
    );

    integer errors;
    integer checks;
    reg [7:0] cap [0:31];
    integer cap_n;
    integer done_count;
    integer ferr_count;
    always @(posedge clk) begin
        if (rx_valid_o) begin cap[cap_n] = rx_data_o; cap_n = cap_n + 1; end
        if (tx_done_o) done_count = done_count + 1;
        if (framing_err_o) ferr_count = ferr_count + 1;
    end

    task wait_cycles;
        input integer n;
        begin repeat (n) @(posedge clk); end
    endtask

    task send_byte;
        input [7:0] b;
        begin
            @(negedge clk); tx_byte_i = b; tx_valid_i = 1'b1;
            @(negedge clk); tx_valid_i = 1'b0;
        end
    endtask

    task wait_done_count;
        input integer target;
        integer to;
        begin
            to = 0;
            while (done_count < target && to < 5000) begin
                @(posedge clk); to = to + 1;
            end
            if (done_count < target) begin
                errors = errors + 1;
                $display("FAIL timeout waiting tx_done=%0d (at %0d)", target, done_count);
            end
        end
    endtask

    task wait_rx_count;
        input integer target;
        integer to;
        begin
            to = 0;
            while (cap_n < target && to < 5000) begin
                @(posedge clk); to = to + 1;
            end
            checks = checks + 1;
            if (cap_n < target) begin
                errors = errors + 1;
                $display("FAIL timeout waiting rx byte %0d (at %0d)", target, cap_n);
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

    // drive forced serial level for n cycles (changes on negedge)
    task drive_cycles;
        input val; input integer n;
        begin
            @(negedge clk); force_val = val;
            repeat (n) @(posedge clk);
        end
    endtask

    integer i;
    integer ferr_before;
    reg sampled;
    initial begin
        errors = 0; checks = 0; cap_n = 0; done_count = 0; ferr_count = 0;
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (4) @(posedge clk);
        check_val(serial_tx === 1'b1 && tx_busy_o === 1'b0, "idle high/not busy");
        check_val(cap_n == 0, "no spurious rx bytes");

        // ---- waveform check: 0xA5 at div=2 (bit = 32 cycles) ----
        send_byte(8'hA5);
        // wait for start-bit falling edge (seen on negedge)
        begin : find_start
            integer to;
            to = 0;
            while (serial_tx === 1'b1 && to < 200) begin @(negedge clk); to = to + 1; end
        end
        // we are ~mid-cycle into the start bit; step half a bit (16 cyc) to mid-start
        repeat (16) @(negedge clk);
        sampled = serial_tx; checks = checks + 1;
        if (sampled !== 1'b0) begin errors = errors + 1; $display("FAIL start bit=%b exp 0", sampled); end
        // 0xA5 LSB-first: 1,0,1,0,0,1,0,1 then stop=1
        for (i = 0; i < 8; i = i + 1) begin
            repeat (32) @(negedge clk);
            sampled = serial_tx; checks = checks + 1;
            if (sampled !== ((8'hA5 >> i) & 8'h01)) begin
                errors = errors + 1;
                $display("FAIL data bit%0d=%b exp %b", i, sampled, ((8'hA5 >> i) & 8'h01));
            end
        end
        repeat (32) @(negedge clk);
        sampled = serial_tx; checks = checks + 1;
        if (sampled !== 1'b1) begin errors = errors + 1; $display("FAIL stop bit=%b exp 1", sampled); end
        wait_done_count(1);
        wait_rx_count(1);
        check_val(cap[0] === 8'hA5, "loopback 0xA5 byte-exact");

        // ---- more bytes at div=2 ----
        send_byte(8'h00); wait_done_count(2); wait_rx_count(2);
        check_val(cap[1] === 8'h00, "loopback 0x00");
        send_byte(8'hFF); wait_done_count(3); wait_rx_count(3);
        check_val(cap[2] === 8'hFF, "loopback 0xFF");
        check_val(ferr_count == 0, "no framing errors on clean loopback");

        // ---- tx_valid while busy is ignored ----
        send_byte(8'h11);
        repeat (20) @(posedge clk);
        send_byte(8'h22);                                    // mid-frame: must be ignored
        wait_done_count(4);
        repeat (50) @(posedge clk);
        check_val(cap_n == 4 && cap[3] === 8'h11, "busy tx_valid ignored, first byte received");

        // ---- start-bit glitch rejected ----
        ferr_before = ferr_count;
        @(negedge clk); force_en = 1'b1;
        drive_cycles(1'b0, 6);                               // low blip << bit time (32 cyc)
        drive_cycles(1'b1, 80);
        @(negedge clk); force_en = 1'b0;
        repeat (10) @(posedge clk);
        checks = checks + 1;
        if (cap_n != 4) begin errors = errors + 1; $display("FAIL glitch produced a byte (cap=%0d)", cap_n); end
        check_val(ferr_count == ferr_before, "glitch is not a framing error");

        // ---- framing error: stop bit held low ----
        @(negedge clk); force_en = 1'b1;
        drive_cycles(1'b0, 32);                              // start
        drive_cycles(1'b1, 256);                             // 8 data bits, all 1
        drive_cycles(1'b0, 32);                              // bogus stop (low)
        drive_cycles(1'b1, 80);
        @(negedge clk); force_en = 1'b0;
        repeat (10) @(posedge clk);
        checks = checks + 1;
        if (ferr_count != ferr_before + 1) begin
            errors = errors + 1;
            $display("FAIL framing error not signalled (ferr=%0d exp %0d)", ferr_count, ferr_before + 1);
        end
        check_val(cap_n == 4, "framing-error byte dropped");

        // ---- other divisors ----
        @(negedge clk); baud_div_i = 32'd1;
        send_byte(8'h3C); wait_done_count(5); wait_rx_count(5);
        check_val(cap[4] === 8'h3C, "loopback div=1 0x3C");
        @(negedge clk); baud_div_i = 32'd3;
        send_byte(8'hC3); wait_done_count(6); wait_rx_count(6);
        check_val(cap[5] === 8'hC3, "loopback div=3 0xC3");

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

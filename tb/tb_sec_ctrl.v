//============================================================================
// tb_sec_ctrl.v - self-checking TB for omi_sec_ctrl (Phase 2)
//
// Covers the security contract, not just register plumbing:
//   * default/POR state, VERSION readback
//   * POLICY/HASH programming while unlocked (+ byte strobes, outputs)
//   * SECURE_BOOT_EN RW while unlocked, DEBUG_DIS/Lock W1S stickiness
//   * debug_en gating: debug_en_i & ~LOCK & ~DEBUG_DIS
//   * after LOCK: POLICY/HASH writes and SECURE_BOOT_EN changes -> SLVERR,
//     registers unchanged, lock_violation_o pulses, STATUS sticky bits set
//   * atomicity: a rejected write changes nothing, even W1S bits
//   * warm reset (rst_n) does NOT unlock or clear policy; POR (por_n) does
//   * tamper input sticky-latches; boot_verified passes through to STATUS
//   * RO/hole/misaligned accesses -> SLVERR
//   * W-before-AW channel ordering on the slave port
//============================================================================
`timescale 1ns/1ps

module tb_sec_ctrl;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10;
    localparam [31:0] BASE = 32'h1000_0000;

    reg clk = 1'b0;
    reg por_n = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg        boot_verified_i = 1'b0;
    reg        tamper_i = 1'b0;
    reg        debug_en_i = 1'b0;
    wire       cfg_locked_o, debug_en_o, secure_boot_en_o, lock_violation_o;
    wire [7:0] boot_mode_o, key_policy_o, media_policy_o;
    wire [63:0] boot_hash_o;

    reg  [31:0] s_awaddr; reg [2:0] s_awprot; reg s_awvalid; wire s_awready;
    reg  [31:0] s_wdata;  reg [3:0] s_wstrb;  reg s_wvalid;  wire s_wready;
    wire [1:0]  s_bresp;  wire s_bvalid;      reg  s_bready;
    reg  [31:0] s_araddr; reg [2:0] s_arprot; reg s_arvalid; wire s_arready;
    wire [31:0] s_rdata;  wire [1:0] s_rresp; wire s_rvalid; reg s_rready;

    omi_sec_ctrl #(.BASE_ADDR(BASE)) dut (
        .clk(clk), .por_n(por_n), .rst_n(rst_n),
        .boot_verified_i(boot_verified_i), .tamper_i(tamper_i), .debug_en_i(debug_en_i),
        .cfg_locked_o(cfg_locked_o), .debug_en_o(debug_en_o),
        .secure_boot_en_o(secure_boot_en_o),
        .boot_mode_o(boot_mode_o), .key_policy_o(key_policy_o), .media_policy_o(media_policy_o),
        .boot_hash_o(boot_hash_o), .lock_violation_o(lock_violation_o),
        .s_awaddr(s_awaddr), .s_awprot(s_awprot), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_araddr(s_araddr), .s_arprot(s_arprot), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    integer errors;
    integer checks;
    integer pulse_count;
    always @(posedge clk)
        if (lock_violation_o) pulse_count = pulse_count + 1;

    // ------------------------------------------------------------ BFM tasks
    task axi_write;
        input [31:0] a; input [31:0] d; input [3:0] strb; output [1:0] resp;
        integer to; reg done;
        begin
            resp = OKAY; done = 1'b0; to = 0;
            @(negedge clk);
            s_awaddr = a; s_awvalid = 1'b1;
            s_wdata = d;  s_wstrb = strb; s_wvalid = 1'b1; s_bready = 1'b0;
            // AW and W handshakes are independent: watch BOTH concurrently
            // (a slave may accept W in the same cycle as AW).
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
                if (!awd) begin errors = errors + 1; $display("FAIL AW timeout %h", a); end
                if (!wd)  begin errors = errors + 1; $display("FAIL W timeout %h", a); end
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
        input [31:0] a; input [31:0] d; input [3:0] strb; input [1:0] exp_resp;
        reg [1:0] resp;
        begin
            axi_write(a, d, strb, resp); checks = checks + 1;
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
        errors = 0; checks = 0; pulse_count = 0;
        s_awaddr = 0; s_awprot = 0; s_awvalid = 0;
        s_wdata = 0; s_wstrb = 0; s_wvalid = 0; s_bready = 0;
        s_araddr = 0; s_arprot = 0; s_arvalid = 0; s_rready = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); por_n = 1'b1; rst_n = 1'b1;
        debug_en_i = 1'b1;
        boot_verified_i = 1'b1;

        // POR defaults
        check_read(BASE + 32'h0C, 32'h4F4D_4931, OKAY);            // VERSION
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);            // CTRL=0
        check_read(BASE + 32'h04, 32'h0000_0000, OKAY);            // POLICY=0
        check_read(BASE + 32'h08, 32'h0000_0002, OKAY);            // STATUS: verified only
        check_val(cfg_locked_o === 1'b0, "unlocked after POR");
        check_val(debug_en_o === 1'b1, "debug allowed before lock/dis");

        // program policy + hash while unlocked
        check_write(BASE + 32'h04, 32'h0011_2233, 4'b1111, OKAY);  // media=11 key=22 mode=33
        check_read (BASE + 32'h04, 32'h0011_2233, OKAY);
        check_val(boot_mode_o === 8'h33 && key_policy_o === 8'h22 && media_policy_o === 8'h11,
                  "policy outputs");
        check_write(BASE + 32'h04, 32'hFF44_5566, 4'b0011, OKAY);  // low half only
        check_read (BASE + 32'h04, 32'h0011_5566, OKAY);
        check_write(BASE + 32'h10, 32'hDEAD_BEEF, 4'b1111, OKAY);
        check_write(BASE + 32'h14, 32'hCAFE_F00D, 4'b1111, OKAY);
        check_val(boot_hash_o === 64'hCAFE_F00D_DEAD_BEEF, "hash outputs");

        // SECURE_BOOT_EN is RW while unlocked
        check_write(BASE + 32'h00, 32'h0000_0004, 4'b1111, OKAY);
        check_read (BASE + 32'h00, 32'h0000_0004, OKAY);
        check_write(BASE + 32'h00, 32'h0000_0000, 4'b1111, OKAY);  // clear it again
        check_read (BASE + 32'h00, 32'h0000_0000, OKAY);
        check_write(BASE + 32'h00, 32'h0000_0004, 4'b1111, OKAY);  // set it back

        // DEBUG_DIS is W1S: set it, try (and fail) to clear it
        check_write(BASE + 32'h00, 32'h0000_0006, 4'b1111, OKAY);  // DIS + SBE
        check_read (BASE + 32'h00, 32'h0000_0006, OKAY);
        check_val(debug_en_o === 1'b0, "debug killed by DEBUG_DIS");
        check_write(BASE + 32'h00, 32'h0000_0004, 4'b1111, OKAY);  // DIS bit = 0: no-op
        check_read (BASE + 32'h00, 32'h0000_0006, OKAY);

        // tamper sticky
        @(negedge clk); tamper_i = 1'b1;
        repeat (2) @(posedge clk);
        @(negedge clk); tamper_i = 1'b0;
        repeat (2) @(posedge clk);
        check_read(BASE + 32'h08, 32'h0000_0006, OKAY);            // tamper|verified

        // RO / hole / misaligned accesses while unlocked
        check_write(BASE + 32'h0C, 32'hFFFF_FFFF, 4'b1111, SLVERR); // VERSION RO
        check_write(BASE + 32'h40, 32'hFFFF_FFFF, 4'b1111, SLVERR); // hole
        check_read (BASE + 32'h40, 32'h0, SLVERR);
        check_write(BASE + 32'h05, 32'hFFFF_FFFF, 4'b1111, SLVERR); // misaligned

        // ---- LOCK the configuration (LOCK|DEBUG_DIS|SECURE_BOOT_EN) ----
        check_write(BASE + 32'h00, 32'h0000_0007, 4'b1111, OKAY);
        check_read (BASE + 32'h00, 32'h0000_0007, OKAY);
        check_val(cfg_locked_o === 1'b1, "locked");
        check_val(debug_en_o === 1'b0, "debug still off when locked");
        check_read (BASE + 32'h08, 32'h0000_0007, OKAY);            // locked|tamper|verified

        // locked writes are rejected atomically + pulse + sticky
        check_write(BASE + 32'h04, 32'hFFFF_FFFF, 4'b1111, SLVERR);
        check_read (BASE + 32'h04, 32'h0011_5566, OKAY);            // unchanged
        check_write(BASE + 32'h10, 32'h0000_0000, 4'b1111, SLVERR);
        check_val(boot_hash_o === 64'hCAFE_F00D_DEAD_BEEF, "hash frozen");
        check_write(BASE + 32'h00, 32'h0000_0000, 4'b1111, SLVERR); // try clear SBE+LOCK
        check_read (BASE + 32'h00, 32'h0000_0007, OKAY);            // still 0x7
        check_read (BASE + 32'h08, 32'h0000_000F, OKAY);            // + VIOLATION_STICKY
        repeat (2) @(posedge clk);
        check_val(pulse_count >= 3, "violation pulses fired");
        check_val(secure_boot_en_o === 1'b1, "secure boot still enabled");

        // idempotent W1S write while locked (no change attempted) is OKAY
        check_write(BASE + 32'h00, 32'h0000_0007, 4'b1111, OKAY);
        check_read (BASE + 32'h00, 32'h0000_0007, OKAY);

        // reads still work while locked
        check_read(BASE + 32'h0C, 32'h4F4D_4931, OKAY);

        // W-before-AW ordering on the slave port (write to POLICY must fail locked)
        begin : w_first
            integer to; reg wd, doneb; reg [1:0] resp;
            wd = 0; doneb = 0; to = 0; resp = OKAY;
            @(negedge clk);
            s_wdata = 32'h9999_9999; s_wstrb = 4'b1111; s_wvalid = 1'b1; s_bready = 1'b1;
            s_awaddr = BASE + 32'h04; s_awvalid = 1'b0;
            repeat (3) @(posedge clk);
            @(negedge clk); s_awvalid = 1'b1;
            while (!doneb && to < 500) begin
                @(posedge clk); to = to + 1;
                if (s_wvalid && s_wready) wd = 1;
                if (s_bvalid && s_bready) begin resp = s_bresp; doneb = 1; end
                @(negedge clk);
                if (wd) s_wvalid = 1'b0;
                if (doneb) s_awvalid = 1'b0;
            end
            checks = checks + 1;
            if (!doneb || resp !== SLVERR) begin
                errors = errors + 1;
                $display("FAIL W-first locked write done=%b resp=%b exp SLVERR", doneb, resp);
            end
            @(negedge clk); s_bready = 1'b0; s_awvalid = 1'b0; s_wvalid = 1'b0;
        end
        check_read(BASE + 32'h04, 32'h0011_5566, OKAY);

        // ---- warm reset must NOT unlock / clear policy ----
        @(negedge clk); rst_n = 1'b0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        repeat (2) @(posedge clk);
        check_val(cfg_locked_o === 1'b1, "warm reset keeps LOCK");
        check_read(BASE + 32'h00, 32'h0000_0007, OKAY);
        check_read(BASE + 32'h04, 32'h0011_5566, OKAY);
        check_write(BASE + 32'h04, 32'h0000_0000, 4'b1111, SLVERR); // still locked

        // ---- POR (only) unlocks and clears everything ----
        @(negedge clk); por_n = 1'b0;
        #2;  // async assert: no clock edge needed
        check_val(cfg_locked_o === 1'b0, "POR asynchronously clears LOCK");
        repeat (2) @(posedge clk);
        @(negedge clk); por_n = 1'b1;
        boot_verified_i = 1'b0;
        check_read(BASE + 32'h00, 32'h0000_0000, OKAY);
        check_read(BASE + 32'h04, 32'h0000_0000, OKAY);
        check_read(BASE + 32'h08, 32'h0000_0000, OKAY);            // stickies cleared
        check_val(debug_en_o === 1'b1, "debug back after POR (debug_en_i=1)");
        check_write(BASE + 32'h04, 32'h0000_00AB, 4'b1111, OKAY);  // writable again
        check_read (BASE + 32'h04, 32'h0000_00AB, OKAY);

        if (errors == 0)
            $display("TEST PASSED (%0d checks)", checks);
        else
            $display("TEST FAILED (%0d errors, %0d checks)", errors, checks);
        $finish;
    end
endmodule

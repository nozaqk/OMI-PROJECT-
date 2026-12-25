//============================================================================
// omi_sec_ctrl.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 2: custom security register block (root-of-trust policy)
//
// This block is the SoC's trust anchor for configuration policy.  Boot ROM
// firmware (the first code that runs, from ROM) measures the next stage,
// programs the policy/hash registers below, and then sets LOCK.  From that
// moment the configuration is immutable until the next POWER-ON reset -
// warm resets deliberately cannot change it (see "resets" below).
//
// Register map (byte offsets from BASE_ADDR, 32-bit, AXI4-Lite):
//   0x00 SEC_CTRL    [0] LOCK            W1S, sticky: 1 = config frozen.
//                                       Write 1 to set, write 0 = no-op.
//                                       Cleared ONLY by por_n.
//                    [1] DEBUG_DIS       W1S, sticky (por_n only).  Kills
//                                       the debug enable path (see below).
//                    [2] SECURE_BOOT_EN  RW while unlocked; RO once locked.
//                                       A write that would CHANGE it while
//                                       locked is rejected (SLVERR).
//                    [31:3]             RO, read as 0.
//   0x04 SEC_POLICY  [7:0] BOOT_MODE, [15:8] KEY_POLICY, [23:16] MEDIA_POLICY
//                    RW while unlocked; writes while locked -> SLVERR.
//   0x08 SEC_STATUS  RO: [0] LOCKED, [1] BOOT_VERIFIED (live input from the
//                    measured-boot block), [2] TAMPER_STICKY,
//                    [3] VIOLATION_STICKY (any rejected locked write).
//   0x0C VERSION     RO, 32'h4F4D_4931 ("OMI1").
//   0x10 BOOT_HASH_LO / 0x14 BOOT_HASH_HI
//                    Measured-boot hash written by boot ROM before locking;
//                    RW while unlocked, RO (reject writes) once locked.
//   others           Writes -> SLVERR.  Reads -> SLVERR, data 0.
//                    Misaligned addresses -> SLVERR.
//
// Write semantics:
//   * Byte strobes honoured per byte for POLICY/HASH; SEC_CTRL bits live in
//     byte 0, strobes on other bytes have no effect on it.
//   * Writes are atomic: a rejected write changes NOTHING (not even the
//     W1S bits in the same beat) and sets VIOLATION_STICKY + pulses
//     lock_violation_o for one cycle.
//   * Setting LOCK in the same write as SECURE_BOOT_EN applies the new
//     SECURE_BOOT_EN value first, then freezes (documented ordering, so
//     boot ROM can do "enable + lock" in a single store if it wishes).
//   * Reads are always allowed, locked or not: LOCK is integrity, not
//     secrecy.
//
// Resets - the important part:
//   * por_n (power-on reset): resets EVERYTHING including lock_q.  In real
//     silicon this register would additionally be fused/OTP; por_n is the
//     simulation/Bring-up equivalent and must be driven by the true POR
//     circuit, never by a software-accessible warm reset.
//   * rst_n (warm/system reset): resets ONLY the AXI-Lite FSM.  It must
//     NOT clear lock/policy/hash: if it did, an attacker who can trigger a
//     warm reset could revert a locked-down policy to defaults while the
//     "locked" story told to the rest of the SoC stayed inconsistent.
//
// Root-of-trust tie-ins (outputs consumed by the rest of the SoC):
//   * cfg_locked_o    - freeze input for strap overrides/debug logic.
//   * debug_en_o      - debug_en_i AND NOT LOCK AND NOT DEBUG_DIS.  Once
//                       locked (or debug_dis set), a debug request pin can
//                       no longer open the debug path.
//   * boot_mode_o / key_policy_o / media_policy_o - frozen policy outputs.
//   * boot_hash_o     - frozen measured-boot hash for later attestation.
//
// AXI-Lite slave: AW/W accepted independently in any order, one
// outstanding transaction per channel (same idiom as omi_sram_axi_lite).
//============================================================================
`timescale 1ns/1ps

module omi_sec_ctrl #(
    parameter integer ADDR_W    = 32,
    parameter integer DATA_W    = 32,
    parameter [ADDR_W-1:0] BASE_ADDR = 32'h1000_0000,
    parameter [31:0] VERSION = 32'h4F4D_4931          // "OMI1"
) (
    input  wire clk,
    input  wire por_n,          // power-on reset (async assert): clears LOCK
    input  wire rst_n,          // warm reset: bus FSM only

    input  wire        boot_verified_i,   // from measured-boot block
    input  wire        tamper_i,          // level/event; sticky-latched here
    input  wire        debug_en_i,        // debug request (strap/pin/fuse)

    output wire        cfg_locked_o,
    output wire        debug_en_o,
    output wire        secure_boot_en_o,
    output wire [7:0]  boot_mode_o,
    output wire [7:0]  key_policy_o,
    output wire [7:0]  media_policy_o,
    output wire [63:0] boot_hash_o,
    output wire        lock_violation_o,  // 1-cycle pulse on rejected write

    // AXI4-Lite slave port
    input  wire [ADDR_W-1:0]   s_awaddr,
    input  wire [2:0]          s_awprot,
    input  wire                s_awvalid,
    output wire                s_awready,
    input  wire [DATA_W-1:0]   s_wdata,
    input  wire [DATA_W/8-1:0] s_wstrb,
    input  wire                s_wvalid,
    output wire                s_wready,
    output wire [1:0]          s_bresp,
    output wire                s_bvalid,
    input  wire                s_bready,
    input  wire [ADDR_W-1:0]   s_araddr,
    input  wire [2:0]          s_arprot,
    input  wire                s_arvalid,
    output wire                s_arready,
    output wire [DATA_W-1:0]   s_rdata,
    output wire [1:0]          s_rresp,
    output wire                s_rvalid,
    input  wire                s_rready
);

    localparam [1:0] RESP_OKAY   = 2'b00;
    localparam [1:0] RESP_SLVERR = 2'b10;

    // ------------------------------------------------------- stored state
    // All of these are POR-reset only (see header).  rst_n never touches them.
    reg        lock_q;
    reg        debug_dis_q;
    reg        secure_boot_en_q;
    reg [31:0] policy_q;        // {8'b0, MEDIA_POLICY, KEY_POLICY, BOOT_MODE}
    reg [31:0] hash_lo_q;
    reg [31:0] hash_hi_q;
    reg        tamper_sticky_q;
    reg        violation_sticky_q;
    reg        violation_pulse_q;

    assign cfg_locked_o     = lock_q;
    assign secure_boot_en_o = secure_boot_en_q;
    assign boot_mode_o      = policy_q[7:0];
    assign key_policy_o     = policy_q[15:8];
    assign media_policy_o   = policy_q[23:16];
    assign boot_hash_o      = {hash_hi_q, hash_lo_q};
    assign debug_en_o       = debug_en_i & ~lock_q & ~debug_dis_q;
    assign lock_violation_o = violation_pulse_q;

    // --------------------------------------------------------- write chan
    localparam [1:0] W_COLLECT = 2'd0, W_RESP = 2'd1;
    reg [1:0]        w_state_q;
    reg              aw_done_q, w_done_q;
    reg [ADDR_W-1:0] wr_addr_q;
    reg [DATA_W-1:0] wr_data_q;
    reg [DATA_W/8-1:0] wr_strb_q;
    reg [1:0]        wr_resp_q;

    assign s_awready = (w_state_q == W_COLLECT) && !aw_done_q;
    assign s_wready  = (w_state_q == W_COLLECT) && !w_done_q;
    wire aw_accept = s_awvalid && s_awready;
    wire w_accept  = s_wvalid  && s_wready;
    wire wr_commit = (w_state_q == W_COLLECT) &&
                     (aw_done_q || aw_accept) && (w_done_q || w_accept);

    wire [ADDR_W-1:0]    commit_addr = aw_accept ? s_awaddr : wr_addr_q;
    wire [DATA_W-1:0]    commit_data = w_accept  ? s_wdata  : wr_data_q;
    wire [DATA_W/8-1:0]  commit_strb = w_accept  ? s_wstrb  : wr_strb_q;
    wire [ADDR_W-1:0]    commit_off  = commit_addr - BASE_ADDR;

    // Write-error classification (combinational, evaluated at commit time).
    reg        wr_err;
    reg        wr_is_violation;   // rejected BECAUSE locked (vs bad address)
    always @* begin
        wr_err          = 1'b0;
        wr_is_violation = 1'b0;
        if (commit_addr[1:0] != 2'b00) begin
            wr_err = 1'b1;                                   // misaligned
        end else begin
            case (commit_off)
                32'h00: begin  // SEC_CTRL
                    if (lock_q && commit_strb[0] &&
                        (commit_data[2] != secure_boot_en_q)) begin
                        wr_err = 1'b1; wr_is_violation = 1'b1;
                    end
                end
                32'h04, 32'h10, 32'h14: begin  // POLICY / HASH: RO when locked
                    if (lock_q) begin
                        wr_err = 1'b1; wr_is_violation = 1'b1;
                    end
                end
                default: wr_err = 1'b1;          // STATUS/VERSION RO, holes
            endcase
        end
    end
    wire [1:0] commit_resp = wr_err ? RESP_SLVERR : RESP_OKAY;

    // Bus FSM (warm-reset only) + response latch.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_state_q <= W_COLLECT;
            aw_done_q <= 1'b0;
            w_done_q  <= 1'b0;
            wr_addr_q <= {ADDR_W{1'b0}};
            wr_data_q <= {DATA_W{1'b0}};
            wr_strb_q <= {(DATA_W/8){1'b0}};
            wr_resp_q <= RESP_OKAY;
        end else begin
            case (w_state_q)
                W_COLLECT: begin
                    if (aw_accept) begin wr_addr_q <= s_awaddr; aw_done_q <= 1'b1; end
                    if (w_accept)  begin wr_data_q <= s_wdata;  wr_strb_q <= s_wstrb; w_done_q <= 1'b1; end
                    if (wr_commit) begin
                        wr_resp_q <= commit_resp;
                        w_state_q <= W_RESP;
                    end
                end
                W_RESP: if (s_bvalid && s_bready) begin
                    w_state_q <= W_COLLECT;
                    aw_done_q <= 1'b0;
                    w_done_q  <= 1'b0;
                end
                default: w_state_q <= W_COLLECT;
            endcase
        end
    end
    assign s_bvalid = (w_state_q == W_RESP);
    assign s_bresp  = wr_resp_q;

    // Register-file updates (POR-reset only).  Runs on the commit cycle;
    // a rejected write applies nothing.
    integer b;
    always @(posedge clk or negedge por_n) begin
        if (!por_n) begin
            lock_q             <= 1'b0;
            debug_dis_q        <= 1'b0;
            secure_boot_en_q   <= 1'b0;
            policy_q           <= 32'h0000_0000;
            hash_lo_q          <= 32'h0000_0000;
            hash_hi_q          <= 32'h0000_0000;
            tamper_sticky_q    <= 1'b0;
            violation_sticky_q <= 1'b0;
            violation_pulse_q  <= 1'b0;
        end else begin
            violation_pulse_q <= 1'b0;                 // default: pulse is 1 cycle
            if (tamper_i)
                tamper_sticky_q <= 1'b1;
            if (wr_commit) begin
                if (wr_is_violation) begin
                    violation_sticky_q <= 1'b1;
                    violation_pulse_q  <= 1'b1;
                end
                if (!wr_err) begin
                    case (commit_off)
                        32'h00: begin                 // SEC_CTRL (byte 0 only)
                            if (commit_strb[0]) begin
                                secure_boot_en_q <= commit_data[2];
                                if (commit_data[1]) debug_dis_q <= 1'b1;  // W1S
                                if (commit_data[0]) lock_q      <= 1'b1;  // W1S
                            end
                        end
                        32'h04: for (b = 0; b < 4; b = b + 1)
                            if (commit_strb[b]) policy_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                        32'h10: for (b = 0; b < 4; b = b + 1)
                            if (commit_strb[b]) hash_lo_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                        32'h14: for (b = 0; b < 4; b = b + 1)
                            if (commit_strb[b]) hash_hi_q[b*8 +: 8] <= commit_data[b*8 +: 8];
                        default: begin end
                    endcase
                end
            end
        end
    end

    // ---------------------------------------------------------- read chan
    localparam [0:0] R_IDLE = 1'd0, R_RESP = 1'd1;
    reg              r_state_q;
    reg [ADDR_W-1:0] rd_addr_q;

    assign s_arready = (r_state_q == R_IDLE);
    wire ar_accept = s_arvalid && s_arready;
    wire [ADDR_W-1:0] rd_off = rd_addr_q - BASE_ADDR;

    reg [DATA_W-1:0] rd_data;
    reg [1:0]        rd_resp;
    always @* begin
        rd_resp = RESP_OKAY;
        case (rd_off)
            32'h00: rd_data = {29'b0, secure_boot_en_q, debug_dis_q, lock_q};
            32'h04: rd_data = policy_q;
            32'h08: rd_data = {28'b0, violation_sticky_q, tamper_sticky_q,
                               boot_verified_i, lock_q};
            32'h0C: rd_data = VERSION;
            32'h10: rd_data = hash_lo_q;
            32'h14: rd_data = hash_hi_q;
            default: begin
                rd_data = {DATA_W{1'b0}};
                rd_resp = RESP_SLVERR;
            end
        endcase
        if (rd_addr_q[1:0] != 2'b00) begin
            rd_data = {DATA_W{1'b0}};
            rd_resp = RESP_SLVERR;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_state_q <= R_IDLE;
            rd_addr_q <= {ADDR_W{1'b0}};
        end else begin
            case (r_state_q)
                R_IDLE: if (ar_accept) begin
                    rd_addr_q <= s_araddr;
                    r_state_q <= R_RESP;
                end
                R_RESP: if (s_rvalid && s_rready)
                    r_state_q <= R_IDLE;
                default: r_state_q <= R_IDLE;
            endcase
        end
    end
    assign s_rvalid = (r_state_q == R_RESP);
    assign s_rdata  = rd_data;
    assign s_rresp  = rd_resp;

endmodule

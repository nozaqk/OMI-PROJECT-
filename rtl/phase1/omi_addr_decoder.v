//============================================================================
// omi_addr_decoder.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 1: address decoder
//
// Purely combinational decode of a byte address against a programmable,
// power-of-two-aligned slave map.  This block is intentionally tiny and
// side-effect free so it can be exhaustively verified in isolation
// (see tb/tb_addr_decoder.v) and reused for both the AW and AR channels
// of the interconnect.
//
// Map description is passed as two packed parameters, one ADDR_W slice per
// slave (slave 0 in the least-significant slice):
//
//   SLAVE_BASE[i*ADDR_W +: ADDR_W]   first address of slave i
//   SLAVE_SIZE[i*ADDR_W +: ADDR_W]   size of slave i (power of two)
//
// A slave is selected when the address bits ABOVE the window match the
// base: (addr & ~(size-1)) == (base & ~(size-1)), which requires each base
// to be aligned to its own size (true for every window in the OMI map).
// REQUIREMENT (integrator responsibility): windows must not overlap.
// If they do, sel_o will have more than one bit set; the interconnect
// picks the lowest-numbered slave, but overlapping maps are a design
// error, not a runtime condition we try to recover from.
//
// Outputs:
//   sel_o    one-hot slave select (all-zero when no window matches)
//   idx_o    binary index of the lowest matching slave (0 when none)
//   err_o    1 when no window matches (unmapped access -> DECERR upstream)
//   offset_o addr - base[selected slave]  (0 when none matches)
//
// Author: OMI project (Phase 1)
//============================================================================
`timescale 1ns/1ps

module omi_addr_decoder #(
    parameter integer ADDR_W     = 32,
    parameter integer NUM_SLAVES = 4,
    parameter integer IDX_W = (NUM_SLAVES <= 1) ? 1 : $clog2(NUM_SLAVES),
    // slave 3,2,1,0 in MSB->LSB order (slave 0 = least significant slice)
    parameter [NUM_SLAVES*ADDR_W-1:0] SLAVE_BASE = {32'h1000_2000, 32'h1000_1000,
                                                    32'h1000_0000, 32'h0000_0000},
    parameter [NUM_SLAVES*ADDR_W-1:0] SLAVE_SIZE = {32'h0000_1000, 32'h0000_1000,
                                                    32'h0000_1000, 32'h0001_0000}
) (
    input  wire [ADDR_W-1:0] addr_i,
    output wire [NUM_SLAVES-1:0] sel_o,
    output wire [IDX_W-1:0] idx_o,
    output wire err_o,
    output wire [ADDR_W-1:0] offset_o
);
    wire [NUM_SLAVES-1:0] hit;

    generate
        genvar g;
        for (g = 0; g < NUM_SLAVES; g = g + 1) begin : g_hit
            wire [ADDR_W-1:0] base_g = SLAVE_BASE[g*ADDR_W +: ADDR_W];
            wire [ADDR_W-1:0] size_g = SLAVE_SIZE[g*ADDR_W +: ADDR_W];
            wire [ADDR_W-1:0] mask_g = size_g - 1'b1;
            assign hit[g] = ((addr_i & ~mask_g) == (base_g & ~mask_g));
        end
    endgenerate

    assign sel_o = hit;
    assign err_o = ~|hit;

    // Lowest-numbered hit wins (deterministic even for a bad overlapping map).
    reg [IDX_W-1:0] idx_r;
    reg [ADDR_W-1:0] offset_r;
    integer i;
    always @* begin
        idx_r    = {IDX_W{1'b0}};
        offset_r = {ADDR_W{1'b0}};
        for (i = NUM_SLAVES-1; i >= 0; i = i - 1) begin
            if (hit[i]) begin
                idx_r    = i[IDX_W-1:0];
                offset_r = addr_i - SLAVE_BASE[i*ADDR_W +: ADDR_W];
            end
        end
    end
    assign idx_o    = idx_r;
    assign offset_o = offset_r;

endmodule

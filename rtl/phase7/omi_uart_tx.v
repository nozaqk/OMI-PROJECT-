//============================================================================
// omi_uart_tx.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 7: bit-level UART transmitter (8N1, 16x tick)
//
// Byte interface (matches omi_uart_axi_lite's strobe): a 1-cycle
// tx_valid_i pulse with tx_byte_i stable starts a frame when idle;
// pulses while busy are ignored (the byte-level UART already rejects
// writes while TX_READY is low, so this is defence in depth).
//
// Serial format: idle high, 1 start bit (0), 8 data bits LSB-first,
// 1 stop bit (1).  Each bit lasts 16 oversample ticks; a tick occurs
// every baud_div_i clk cycles (baud_div_i=0 is treated as 1), i.e.
// baud = clk / (16 * baud_div) - the divisor convention of
// omi_uart_axi_lite's BAUD_DIV register.
//
// Outputs: serial_o (combinational from the state registers, so it is
// glitch-free between clk edges), tx_busy_o (high for the whole frame,
// wired back to the byte UART's tx_busy_i so STATUS.TX_READY reflects
// the real serial engine), tx_done_o (1-cycle pulse at frame end).
//============================================================================
`timescale 1ns/1ps

module omi_uart_tx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] baud_div_i,
    input  wire [7:0]  tx_byte_i,
    input  wire        tx_valid_i,
    output wire        serial_o,
    output wire        tx_busy_o,
    output wire        tx_done_o
);

    localparam [1:0] S_IDLE = 2'd0, S_START = 2'd1, S_DATA = 2'd2, S_STOP = 2'd3;

    reg [1:0]  state_q;
    reg [3:0]  phase_q;              // oversample ticks within current bit
    reg [2:0]  bit_idx_q;
    reg [7:0]  shift_q;
    reg [31:0] tick_cnt_q;
    reg        done_q;

    wire [31:0] div = (baud_div_i == 32'd0) ? 32'd1 : baud_div_i;
    wire        tick = (tick_cnt_q >= div - 1'b1);   // >= so shrinking baud_div can't strand the counter

    assign tx_busy_o = (state_q != S_IDLE);
    assign tx_done_o = done_q;
    assign serial_o  = (state_q == S_START) ? 1'b0 :
                       (state_q == S_DATA)  ? shift_q[bit_idx_q] :
                       1'b1;                       // IDLE and STOP are high

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q    <= S_IDLE;
            phase_q    <= 4'd0;
            bit_idx_q  <= 3'd0;
            shift_q    <= 8'h00;
            tick_cnt_q <= 32'd0;
            done_q     <= 1'b0;
        end else begin
            done_q <= 1'b0;
            // oversample tick generator (free-running)
            if (tick)
                tick_cnt_q <= 32'd0;
            else
                tick_cnt_q <= tick_cnt_q + 1'b1;

            case (state_q)
                S_IDLE: begin
                    phase_q <= 4'd0;
                    if (tx_valid_i) begin
                        shift_q  <= tx_byte_i;
                        state_q  <= S_START;
                        phase_q  <= 4'd0;
                    end
                end
                S_START: begin
                    if (tick) begin
                        if (phase_q == 4'd15) begin
                            state_q   <= S_DATA;
                            phase_q   <= 4'd0;
                            bit_idx_q <= 3'd0;
                        end else
                            phase_q <= phase_q + 1'b1;
                    end
                end
                S_DATA: begin
                    if (tick) begin
                        if (phase_q == 4'd15) begin
                            phase_q <= 4'd0;
                            if (bit_idx_q == 3'd7) begin
                                state_q <= S_STOP;
                            end else begin
                                bit_idx_q <= bit_idx_q + 1'b1;
                            end
                        end else
                            phase_q <= phase_q + 1'b1;
                    end
                end
                S_STOP: begin
                    if (tick) begin
                        if (phase_q == 4'd15) begin
                            state_q <= S_IDLE;
                            phase_q <= 4'd0;
                            done_q  <= 1'b1;
                        end else
                            phase_q <= phase_q + 1'b1;
                    end
                end
                default: state_q <= S_IDLE;
            endcase
        end
    end

endmodule

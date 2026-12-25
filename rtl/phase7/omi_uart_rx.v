//============================================================================
// omi_uart_rx.v
//----------------------------------------------------------------------------
// OMI SoC - Phase 7: bit-level UART receiver (8N1, 16x oversampling)
//
// Serial input is synchronised through a 2-flop synchronizer (async pin,
// clk domain logic).  The receiver runs on an oversample tick generated
// every baud_div_i clk cycles (baud = clk / (16 * baud_div);
// baud_div_i=0 treated as 1):
//
//   * IDLE: on a tick with the synchronised line low, a start bit is
//     assumed and the phase counter aligns to it.
//   * START: at phase 8 (mid-start-bit) the line is re-checked; if it is
//     high again the edge was a glitch and reception aborts silently.
//   * DATA: each of the 8 bits is sampled at phase 8 of its bit time,
//     LSB first - mid-bit sampling gives maximal setup/hold margin.
//   * STOP: at phase 8 of the stop bit the line must be high; the
//     received byte is then presented with a 1-cycle rx_valid_o pulse.
//     A low stop sample pulses framing_err_o instead and the byte is
//     dropped (framing error: baud mismatch or break condition).
//
// Outputs: rx_data_o (holds the last good byte), rx_valid_o (1-cycle
// pulse - connect to omi_uart_axi_lite.rx_valid_i), framing_err_o
// (1-cycle pulse).  The byte-level UART owns overrun policy for bytes
// arriving while its RX buffer is still full.
//============================================================================
`timescale 1ns/1ps

module omi_uart_rx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] baud_div_i,
    input  wire        serial_i,
    output wire [7:0]  rx_data_o,
    output wire        rx_valid_o,
    output wire        framing_err_o
);

    localparam [1:0] S_IDLE = 2'd0, S_START = 2'd1, S_DATA = 2'd2, S_STOP = 2'd3;

    reg [1:0]  state_q;
    reg [3:0]  phase_q;              // oversample phase within current bit
    reg [2:0]  bit_idx_q;
    reg [7:0]  shift_q;
    reg [31:0] tick_cnt_q;
    reg        sync1_q, sync2_q;
    reg [7:0]  rx_data_q;
    reg        rx_valid_q;
    reg        frame_err_q;

    wire [31:0] div = (baud_div_i == 32'd0) ? 32'd1 : baud_div_i;
    wire        tick = (tick_cnt_q >= div - 1'b1);   // >= so shrinking baud_div can't strand the counter

    assign rx_data_o     = rx_data_q;
    assign rx_valid_o    = rx_valid_q;
    assign framing_err_o = frame_err_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q     <= S_IDLE;
            phase_q     <= 4'd0;
            bit_idx_q   <= 3'd0;
            shift_q     <= 8'h00;
            tick_cnt_q  <= 32'd0;
            sync1_q     <= 1'b1;
            sync2_q     <= 1'b1;
            rx_data_q   <= 8'h00;
            rx_valid_q  <= 1'b0;
            frame_err_q <= 1'b0;
        end else begin
            // 2-flop input synchronizer
            sync1_q <= serial_i;
            sync2_q <= sync1_q;

            // pulses are 1 cycle
            rx_valid_q  <= 1'b0;
            frame_err_q <= 1'b0;

            // oversample tick generator (free-running)
            if (tick)
                tick_cnt_q <= 32'd0;
            else
                tick_cnt_q <= tick_cnt_q + 1'b1;

            case (state_q)
                S_IDLE: begin
                    phase_q <= 4'd0;
                    if (tick && !sync2_q) begin
                        state_q <= S_START;
                        phase_q <= 4'd0;
                    end
                end
                S_START: begin
                    if (tick) begin
                        if ((phase_q == 4'd8) && sync2_q) begin
                            state_q <= S_IDLE;           // glitch, not a start bit
                            phase_q <= 4'd0;
                        end else if (phase_q == 4'd15) begin
                            state_q   <= S_DATA;
                            bit_idx_q <= 3'd0;
                            phase_q   <= 4'd0;
                        end else
                            phase_q <= phase_q + 1'b1;
                    end
                end
                S_DATA: begin
                    if (tick) begin
                        if (phase_q == 4'd8)
                            shift_q[bit_idx_q] <= sync2_q;   // mid-bit sample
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
                        if (phase_q == 4'd8) begin
                            phase_q <= 4'd0;
                            state_q <= S_IDLE;
                            if (sync2_q) begin
                                rx_data_q  <= shift_q;
                                rx_valid_q <= 1'b1;
                            end else begin
                                frame_err_q <= 1'b1;
                            end
                        end else
                            phase_q <= phase_q + 1'b1;
                    end
                end
                default: state_q <= S_IDLE;
            endcase
        end
    end

endmodule

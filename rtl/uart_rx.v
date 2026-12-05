`timescale 1ns/1ps
//==============================================================================
// uart_rx.v -- 8N1 UART receiver
// Parameters: CLK_HZ, BAUD
// Ports:
//   rx_pin    : serial input (idle HIGH)
//   rx_data   : received byte
//   rx_valid  : pulses HIGH for 1 clock when byte ready
//==============================================================================
module uart_rx #(
    parameter CLK_HZ = 27_000_000,
    parameter BAUD   = 9_600
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       rx_pin,
    output reg  [7:0] rx_data,
    output reg        rx_valid
);

localparam integer DIV      = CLK_HZ / BAUD;
localparam integer DIV_HALF = DIV / 2;

localparam [1:0]
    S_IDLE  = 2'd0,
    S_START = 2'd1,
    S_DATA  = 2'd2,
    S_STOP  = 2'd3;

reg [1:0]  state;
reg [2:0]  bit_cnt;
reg [15:0] baud_cnt;
reg [7:0]  shift;
reg        rx_r, rx_rr;   // two-stage synchroniser

initial begin
    state=S_IDLE; bit_cnt=0; baud_cnt=0; shift=0;
    rx_data=0; rx_valid=0; rx_r=1; rx_rr=1;
end

// Two-stage synchroniser for rx_pin
always @(posedge clk) begin
    rx_r  <= rx_pin;
    rx_rr <= rx_r;
end

always @(posedge clk) begin
    if (rst) begin
        state<=S_IDLE; baud_cnt<=0; bit_cnt<=0;
        rx_valid<=0; rx_data<=0;
    end else begin
        rx_valid <= 0;
        case (state)
            S_IDLE: begin
                if (!rx_rr) begin          // falling edge = start bit
                    baud_cnt <= DIV_HALF;  // sample in middle of bit
                    state    <= S_START;
                end
            end
            S_START: begin
                if (baud_cnt == 0) begin
                    if (!rx_rr) begin      // confirm still low
                        baud_cnt <= DIV - 1;
                        bit_cnt  <= 0;
                        state    <= S_DATA;
                    end else begin
                        state <= S_IDLE;   // glitch, abort
                    end
                end else begin
                    baud_cnt <= baud_cnt - 1;
                end
            end
            S_DATA: begin
                if (baud_cnt == 0) begin
                    shift    <= {rx_rr, shift[7:1]};  // LSB first
                    baud_cnt <= DIV - 1;
                    if (bit_cnt == 7) begin
                        state <= S_STOP;
                    end else begin
                        bit_cnt <= bit_cnt + 1;
                    end
                end else begin
                    baud_cnt <= baud_cnt - 1;
                end
            end
            S_STOP: begin
                if (baud_cnt == 0) begin
                    if (rx_rr) begin       // valid stop bit
                        rx_data  <= shift;
                        rx_valid <= 1;
                    end
                    state <= S_IDLE;
                end else begin
                    baud_cnt <= baud_cnt - 1;
                end
            end
        endcase
    end
end

endmodule
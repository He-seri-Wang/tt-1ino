/*
 * TinyCord - compact 8N1 UART (RX 16x oversampled, TX)
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// UART receiver: 8N1, samples each bit at its middle. div16 = clocks per
// 1/16 bit period = clk/(baud*16); a bit is 16*div16 clocks, its middle is
// 8*div16 clocks after the bit boundary.
module tcu_uart_rx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [5:0] div16,     // clocks per 1/16 bit period
    input  wire       rx,
    output reg        rx_valid,  // 1-cycle pulse
    output reg  [7:0] rx_data
);

  localparam [1:0] S_IDLE = 2'd0, S_START = 2'd1, S_DATA = 2'd2, S_STOP = 2'd3;

  reg [1:0] st;
  reg [9:0] cnt;      // raw clock cycles within current phase
  reg [2:0] bits;
  reg [7:0] sh;
  reg [4:0] idle_cnt; // consecutive high samples; filters reset glitches

  wire [9:0] MID = {1'b0, div16, 3'b000}; // 8 * div16
  wire [9:0] BIT = {div16, 4'b0000};      // 16 * div16

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st       <= S_IDLE;
      rx_valid <= 1'b0;
      rx_data  <= 8'h00;
      cnt      <= 10'd0;
      bits     <= 3'd0;
      sh       <= 8'h00;
      idle_cnt <= 5'd0;
    end else begin
      rx_valid <= 1'b0;
      case (st)
        S_IDLE: begin
          if (rx) begin
            if (idle_cnt != 5'h1F) idle_cnt <= idle_cnt + 5'd1;
          end else begin
            idle_cnt <= 5'd0;
            if (idle_cnt >= 5'd16) begin
              // confirmed idle (>=16 high cycles) before arming a start
              cnt <= 10'd0;
              st  <= S_START;
            end
          end
        end
        S_START: begin
          cnt <= cnt + 10'd1;
          if (cnt == MID - 10'd1) begin
            cnt <= 10'd0;
            if (!rx) begin
              bits <= 3'd0;
              st   <= S_DATA;
            end else begin
              st <= S_IDLE;  // glitch, not a start bit
            end
          end
        end
        S_DATA: begin
          cnt <= cnt + 10'd1;
          if (cnt == BIT - 10'd1) begin
            sh  <= {rx, sh[7:1]};  // LSB first
            cnt <= 10'd0;
            if (bits == 3'd7) st <= S_STOP;
            else bits <= bits + 3'd1;
          end
        end
        S_STOP: begin
          cnt <= cnt + 10'd1;
          if (cnt == BIT - 10'd1) begin
            if (rx) begin
              rx_data  <= sh;
              rx_valid <= 1'b1;
              idle_cnt <= 5'd16;   // stop bit confirmed high; ready for next start
            end
            st <= S_IDLE;
          end
        end
        default: st <= S_IDLE;
      endcase
    end
  end

endmodule

// UART transmitter: 8N1. DIVBIT = clocks per bit period (16 * div16).
module tcu_uart_tx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [9:0] DIVBIT,    // clocks per bit period
    input  wire       load,      // 1-cycle pulse, ignored while busy
    input  wire [7:0] data,
    output reg        tx,
    output reg        busy
);

  reg [3:0] biti;  // 0=start, 1..8=data, 9=stop
  reg [9:0] cnt;
  reg [7:0] sh;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx   <= 1'b1;
      busy <= 1'b0;
      cnt  <= 10'd0;
      biti <= 4'd0;
      sh   <= 8'h00;
    end else begin
      if (!busy) begin
        if (load) begin
          busy <= 1'b1;
          tx   <= 1'b0;  // start bit
          sh   <= data;
          biti <= 4'd0;
          cnt  <= 10'd0;
        end
      end else begin
        if (cnt == DIVBIT - 10'd1) begin
          cnt <= 10'd0;
          if (biti == 4'd9) begin
            busy <= 1'b0;
          end else begin
            biti <= biti + 4'd1;
            if (biti == 4'd8) tx <= 1'b1;  // stop bit
            else begin
              tx <= sh[0];
              sh <= {1'b1, sh[7:1]};
            end
          end
        end else begin
          cnt <= cnt + 10'd1;
        end
      end
    end
  end

endmodule

`default_nettype wire

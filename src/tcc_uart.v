/*
 * TinyCord - ultra-compact half-duplex 8N1 UART (16x oversampled RX + TX).
 * Shares a single 10-bit baud counter, 4-bit bit counter, and 8-bit shift
 * register across RX and TX (protocol is strictly request-then-response).
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tcc_uart (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [5:0] div16,     // clocks per 1/16 bit period = clk/(baud*16)
    input  wire       rx,
    output reg        rx_valid,  // 1-cycle pulse; rx_data valid on same cycle
    output wire [7:0] rx_data,
    input  wire       tx_load,   // 1-cycle pulse, ignored while tx_busy
    input  wire [7:0] tx_data,
    output reg        tx,
    output reg        tx_busy
);

  localparam [1:0] R_INIT  = 2'd0,
                   R_IDLE  = 2'd1,
                   R_START = 2'd2,
                   R_BITS  = 2'd3;

  wire [9:0] MID = {1'b0, div16, 3'b000}; // 8 * div16
  wire [9:0] BIT = {div16, 4'b0000};      // 16 * div16

  reg [1:0] rx_st;
  reg [9:0] cnt;
  reg [3:0] biti;
  reg [7:0] sh;

  assign rx_data = sh;

  wire cnt_bit = (cnt == BIT - 10'd1);
  wire cnt_mid = (cnt == MID - 10'd1);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_st    <= R_INIT;
      rx_valid <= 1'b0;
      cnt      <= 10'd0;
      biti     <= 4'd0;
      sh       <= 8'h00;
      tx       <= 1'b1;
      tx_busy  <= 1'b0;
    end else begin
      rx_valid <= 1'b0;

      if (tx_busy) begin
        if (cnt_bit) begin
          cnt <= 10'd0;
          if (biti == 4'd9) begin
            tx_busy <= 1'b0;
          end else begin
            biti <= biti + 4'd1;
            if (biti == 4'd8) begin
              tx <= 1'b1;  // stop bit
            end else begin
              tx <= sh[0];
              sh <= {1'b1, sh[7:1]};
            end
          end
        end else begin
          cnt <= cnt + 10'd1;
        end
      end else if (tx_load) begin
        tx_busy <= 1'b1;
        tx      <= 1'b0;  // start bit
        sh      <= tx_data;
        biti    <= 4'd0;
        cnt     <= 10'd0;
        rx_st   <= R_IDLE;
      end else begin
        case (rx_st)
          R_INIT: begin
            // require >=16 consecutive high cycles after reset before arming RX
            if (rx) begin
              if (cnt[4]) begin
                cnt   <= 10'd0;
                rx_st <= R_IDLE;
              end else begin
                cnt <= cnt + 10'd1;
              end
            end else begin
              cnt <= 10'd0;
            end
          end
          R_IDLE: begin
            if (!rx) begin
              cnt   <= 10'd0;
              rx_st <= R_START;
            end
          end
          R_START: begin
            if (cnt_mid) begin
              cnt <= 10'd0;
              if (!rx) begin
                biti  <= 4'd0;
                rx_st <= R_BITS;
              end else begin
                rx_st <= R_IDLE;
              end
            end else begin
              cnt <= cnt + 10'd1;
            end
          end
          R_BITS: begin
            if (cnt_bit) begin
              cnt <= 10'd0;
              if (biti == 4'd8) begin
                // stop bit sample
                if (rx) rx_valid <= 1'b1;
                rx_st <= R_IDLE;
              end else begin
                sh   <= {rx, sh[7:1]};
                biti <= biti + 4'd1;
              end
            end else begin
              cnt <= cnt + 10'd1;
            end
          end
          default: rx_st <= R_IDLE;
        endcase
      end
    end
  end

endmodule

`default_nettype wire

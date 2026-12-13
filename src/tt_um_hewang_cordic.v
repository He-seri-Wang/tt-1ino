/*
 * TinyTapeout: TinyCord - serial CORDIC DSP coprocessor.
 *
 * Pin map:
 *   ui_in[3]   : UART RX (RP2040 USB-serial, TT Commander standard)
 *   ui_in[1:0] : baud preset @ 50 MHz:
 *                  00 = 115,200 baud (div16=27)
 *                  01 = 230,400 baud (div16=14)
 *                  10 = 460,800 baud (div16=7)
 *                  11 = 1,562,500 baud (div16=2, high-speed / fast-sim)
 *   uo_out[4]  : UART TX (RP2040 USB-serial)
 *   uo_out[3]  : LED busy
 *   uo_out[2]  : LED result toggle (flips on each completed operation)
 *   uo_out[1:0]: last opcode echo (1=ROT, 2=VEC, 3=DIV)
 *   uo_out[7:5]: 0
 *   uio        : unused (inputs, uio_oe=0)
 *
 * Clock: 50 MHz (tt.clock_project_PWM(50e6)).
 * Protocol: OP(0x01 ROT / 0x02 VEC / 0x03 DIV) + x(2B) + y(2B) + z(2B)
 *           -> ACK(0x06) + result x(2B) + y(2B). Big-endian 16-bit signed words.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_hewang_cordic (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // 2-FF input synchronizers
  reg r_s0, r_s1;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      r_s0 <= 1'b1;
      r_s1 <= 1'b1;
    end else begin
      r_s0 <= ui_in[3];
      r_s1 <= r_s0;
    end
  end

  reg [1:0] b_s0, b_s1;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      b_s0 <= 2'b00;
      b_s1 <= 2'b00;
    end else begin
      b_s0 <= ui_in[1:0];
      b_s1 <= b_s0;
    end
  end

  reg [5:0] div16;
  always @(*) begin
    case (b_s1)
      2'b00:   div16 = 6'd27;
      2'b01:   div16 = 6'd14;
      2'b10:   div16 = 6'd7;
      default: div16 = 6'd2;
    endcase
  end

  wire       rx_valid;
  wire [7:0] rx_data;
  wire       tx_load;
  wire [7:0] tx_data;
  wire       tx_busy;
  wire       uart_tx;
  wire       busy;
  wire [1:0] op_echo;

  tcu_uart_rx u_rx (
    .clk     (clk),
    .rst_n   (rst_n),
    .div16   (div16),
    .rx      (r_s1),
    .rx_valid(rx_valid),
    .rx_data (rx_data)
  );

  tcu_uart_tx u_tx (
    .clk   (clk),
    .rst_n (rst_n),
    .DIVBIT({div16, 4'b0000}),
    .load  (tx_load),
    .data  (tx_data),
    .tx    (uart_tx),
    .busy  (tx_busy)
  );

  tcc_cordic u_core (
    .clk     (clk),
    .rst_n   (rst_n),
    .rx_valid(rx_valid),
    .rx_data (rx_data),
    .tx_busy (tx_busy),
    .tx_load (tx_load),
    .tx_data (tx_data),
    .busy    (busy),
    .op_echo (op_echo)
  );

  // Result activity toggle LED (flips once per completed frame)
  reg busy_d;
  reg done_tog;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy_d   <= 1'b0;
      done_tog <= 1'b0;
    end else begin
      busy_d <= busy;
      if (busy_d && !busy) done_tog <= ~done_tog;
    end
  end

  assign uo_out  = {3'b000, uart_tx, busy, done_tog, op_echo};
  assign uio_out = 8'h00;
  assign uio_oe  = 8'h00;

  wire _unused = &{ena, ui_in[7:4], ui_in[2], uio_in, 1'b0};

endmodule

`default_nettype wire

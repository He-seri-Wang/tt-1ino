`default_nettype none
`timescale 1ns / 1ps

/* This testbench instantiates the user project and exposes convenient wires
   driven and observed by cocotb in test.py (both RTL and gate-level sim).
*/
module tb ();

  // Dump signals to FST for waveform inspection (gtkwave / surfer)
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  // Wire up inputs and outputs
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  tt_um_hewang_cordic user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

  // Helper wire for cocotb polling (compatible with RTL and GL simulation)
  wire uart_txb = uo_out[4];

endmodule

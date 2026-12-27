`default_nettype none
`timescale 1ns / 1ps

module tb ();

`ifndef VERILATOR
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end
`endif

  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // Wire-level bidirectional pad resolution: driven bits reflect uio_out back to uio_in
  wire [7:0] uio_pad = (uio_oe & uio_out) | (~uio_oe & uio_in);

  tt_um_metal4_gear user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_pad),  // IOs: Pad-resolved input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path
      .ena    (ena),      // enable
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // active-low reset
  );

endmodule

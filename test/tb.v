`default_nettype none
`timescale 1ns / 1ps

/* This testbench just instantiates the module and makes some convenient wires
   that can be driven / tested by the cocotb test.py.
*/
module tb ();

  // Dump the signals to a FST file. You can view it with gtkwave or surfer.
  // (not in SDF runs: a dump of the whole netlist would dominate run time)
`ifndef GL_SHADOW
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end
`endif

  // Wire up the inputs and outputs:
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // Replace tt_um_example with your module name:
  tt_um_skwuwu_protocol_emu user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

`ifdef GL_TEST
  // An instruction SRAM that was never read has some value on its outputs, not
  // X. The netlist holds the state of a stopped engine for any value of them,
  // but gate by gate an X can look as if it mattered.
  initial begin
    user_project.\u_imem0.i_sram .i_SRAM_1P_behavioral_bm_bist.dr_r = {$urandom, $urandom};
    user_project.\u_imem1.i_sram .i_SRAM_1P_behavioral_bm_bist.dr_r = {$urandom, $urandom};
  end
`endif

`ifdef GL_SHADOW
  // The routed netlist with back-annotated delays runs next to the RTL on the
  // same inputs; the testbench compares the pads of both on every cycle.
  wire [7:0] gl_uo_out, gl_uio_out, gl_uio_oe;
  tt_um_skwuwu_protocol_emu_gl gl_project (
      .ui_in(ui_in), .uo_out(gl_uo_out), .uio_in(uio_in), .uio_out(gl_uio_out),
      .uio_oe(gl_uio_oe), .ena(ena), .clk(clk), .rst_n(rst_n)
  );
`ifdef SDF_FILE
  initial $sdf_annotate(`SDF_FILE, gl_project);
`endif
`endif

endmodule

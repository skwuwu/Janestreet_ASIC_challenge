`default_nettype none

// One 256x64 IHP single-port SRAM (an engine's instruction memory, or the
// buffer memory): synchronous read, registered output held while no read is
// issued. bm enables each 16-bit word of a write, [3] for din[63:48].
module imem (
    input  wire        clk,
    input  wire        wen,
    input  wire        ren,
    input  wire [7:0]  addr,
    input  wire [63:0] din,
    input  wire [3:0]  bm,
    output wire [63:0] dout
);

  RM_IHPSG13_1P_256x64_c2_bm_bist i_sram (
      .A_CLK      (clk),
      .A_MEN      (wen | ren),
      .A_WEN      (wen),
      .A_REN      (ren),
      .A_ADDR     (addr),
      .A_DIN      (din),
      .A_DLY      (1'b1),
      .A_DOUT     (dout),
      .A_BM       ({{16{bm[3]}}, {16{bm[2]}}, {16{bm[1]}}, {16{bm[0]}}}),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'h00),
      .A_BIST_DIN (64'h0),
      .A_BIST_BM  (64'h0)
  );

endmodule

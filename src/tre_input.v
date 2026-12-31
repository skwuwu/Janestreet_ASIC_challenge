`default_nettype none

// Input path of one engine: from the first synchronizer stage to the level of
// each virtual pin in this cycle and the last one. Everything that depends on
// how pads are sampled is in here, so a later version can sample on both clock
// edges (configuration bits reserved in docs/arch/isa.md section 11) without
// touching the engine.
module tre_input (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [71:0] cfg_vpin,
    input  wire [23:0] pads,          // first synchronizer stage
    output reg  [7:0]  lv,
    output reg  [7:0]  prev
`ifdef FORMAL_EQ
    , output wire [55:0] eq_in
`endif
);

  // The per-vpin select and invert sit between the two synchronizer stages, so
  // `inp` has the same two-cycle latency as a plain 2-FF synchronizer but the
  // 24:1 mux is off the execute path.
  wire [31:0] pads32 = {8'd0, pads};
  reg [7:0] inp;
  reg [7:0]  filt;
  reg [31:0] fcnt;
  integer v, k;
  genvar gv;
  generate
    for (gv = 0; gv < 8; gv = gv + 1) begin : g_inp
      always @(posedge clk)
        inp[gv] <= rst_n && (pads32[cfg_vpin[9*gv +: 5]] ^ cfg_vpin[9*gv + 5]);
    end
  endgenerate
  always @* begin
    for (v = 0; v < 8; v = v + 1) begin
      if (!cfg_vpin[9*v + 8]) lv[v] = 1'b0;
      else if (cfg_vpin[9*v + 6 +: 2] != 2'd0) lv[v] = filt[v];
      else lv[v] = inp[v];
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      filt <= 8'd0;
      prev <= 8'd0;
      fcnt <= 32'd0;
    end else begin
      prev <= lv;
      for (k = 0; k < 8; k = k + 1) begin
        if (cfg_vpin[9*k + 8] && cfg_vpin[9*k + 6 +: 2] != 2'd0) begin
          if (inp[k] != filt[k]) begin
            if ({1'b0, fcnt[4*k +: 4]} + 5'd1 >= (5'd1 << cfg_vpin[9*k + 6 +: 2])) begin
              filt[k] <= inp[k];
              fcnt[4*k +: 4] <= 4'd0;
            end else begin
              fcnt[4*k +: 4] <= fcnt[4*k +: 4] + 4'd1;
            end
          end else begin
            fcnt[4*k +: 4] <= 4'd0;
          end
        end
      end
    end
  end

`ifdef FORMAL_EQ
  assign eq_in = {inp, filt, prev, fcnt};
`endif

endmodule

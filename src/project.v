/*
 * Copyright (c) 2026 skwuwu
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// SRAM integration smoke test: after reset, write a seed-dependent pattern to
// every row of both instruction memories, read every row back and compare.
// uo_out[0] = done, uo_out[1] = pass, uo_out[2] = fail.
module tt_um_skwuwu_protocol_emu (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  localparam [1:0] S_WRITE = 2'd0, S_READ = 2'd1, S_DONE = 2'd2;

  reg  [1:0] state;
  reg  [7:0] addr;
  reg  [3:0] seed;
  reg        check;
  reg  [7:0] check_addr;
  reg        fail;
  reg        done;
  wire [63:0] dout0, dout1;

  function automatic [63:0] pattern(input [7:0] a, input [3:0] s);
    reg [7:0] r, k;
    begin
      r = {a[3:0], a[7:4]};
      k = a ^ {s, s};
      pattern = {a, ~a, a ^ 8'hA5, a ^ 8'h5A, r, ~r, k, ~k};
    end
  endfunction

  wire        wen  = (state == S_WRITE);
  wire        ren  = (state == S_READ);
  wire [63:0] din0 = pattern(addr, seed);

  imem u_imem0 (.clk(clk), .wen(wen), .ren(ren), .addr(addr), .din(din0),  .dout(dout0));
  imem u_imem1 (.clk(clk), .wen(wen), .ren(ren), .addr(addr), .din(~din0), .dout(dout1));

  wire [63:0] exp0 = pattern(check_addr, seed);
  wire        mismatch = check && ((dout0 != exp0) || (dout1 != ~exp0));

  always @(posedge clk) begin
    if (!rst_n) begin
      state      <= S_WRITE;
      addr       <= 8'd0;
      seed       <= ui_in[3:0];
      check      <= 1'b0;
      check_addr <= 8'd0;
      fail       <= 1'b0;
      done       <= 1'b0;
    end else begin
      check      <= ren;
      check_addr <= addr;
      if (mismatch) fail <= 1'b1;
      case (state)
        S_WRITE: begin
          addr <= addr + 8'd1;
          if (addr == 8'hFF) state <= S_READ;
        end
        S_READ: begin
          addr <= addr + 8'd1;
          if (addr == 8'hFF) state <= S_DONE;
        end
        default: if (!check) done <= 1'b1;
      endcase
    end
  end

  wire [63:0] fold = dout0 ^ dout1;
  assign uo_out  = {^fold[63:48], ^fold[47:32], ^fold[31:16], ^fold[15:8], ^fold[7:0], fail, done & ~fail, done};
  assign uio_out = 8'h00;
  assign uio_oe  = 8'h00;

  wire _unused = &{ena, ui_in[7:4], uio_in, 1'b0};

endmodule

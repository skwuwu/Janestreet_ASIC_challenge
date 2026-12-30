/*
 * Copyright (c) 2026 skwuwu
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Programmable protocol emulator: two Transition-Row Engines, each with a
// private SRAM instruction memory, behind an SPI host interface.
// ui_in[7:5] = HOST_CSN, HOST_SCK, HOST_MOSI; uo_out[7] = HOST_MISO.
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

  // ------------------------------------------------------------ reset
  // rst_n is synchronized so the internal synchronous reset starts at a flop
  // instead of an input port with a 1500-flop fanout.
  reg rst_s1, rst_s2;
  always @(posedge clk) begin
    rst_s1 <= rst_n;
    rst_s2 <= rst_s1;
  end
  wire rst_i = rst_s2;

  // ------------------------------------------------------------ pads
  wire [6:0]  uo_drv;
  wire [23:0] pads = {1'b0, uo_drv, uio_in, ui_in};
  reg  [23:0] sync1, sync2;
  always @(posedge clk) begin
    if (!rst_i) begin
      sync1 <= 24'd0;
      sync2 <= 24'd0;
    end else begin
      sync1 <= pads;
      sync2 <= sync1;
    end
  end

  // ------------------------------------------------------------ host
  wire        ctrl_we;
  wire [1:0]  ctrl_run, ctrl_restart, reg_we, push, pop, imem_we;
  wire [2:0]  reg_idx;
  wire [15:0] reg_wdata, push_data;
  wire [13:0] flag_clr;
  wire [7:0]  imem_waddr;
  wire [63:0] imem_wdata;
  wire        bmem_we, bmem_re;
  wire [7:0]  bmem_raddr;
  wire [63:0] bmem_rdata;
  wire [15:0] cfg_entry;
  wire [31:0] cfg_shift, cfg_trap, cfg_resync, cfg_crc, cfg_poly, cfg_res;
  wire [127:0] cfg_lut;
  wire [143:0] cfg_vpin;
  wire [119:0] outsel;
  wire [17:0] cfg_irq;
  reg         irq_q;
  wire        miso;

  wire [1:0]  enabled;
  wire [15:0] pc;
  wire [11:0] fifo_counts;
  wire [13:0] flags;
  wire [191:0] regs;
  wire [31:0] rx_head;

  tre_host u_host (
      .clk(clk), .rst_n(rst_i),
      .csn(sync2[7]), .sck(sync2[6]), .mosi(sync2[5]), .miso(miso),
      .ctrl_we(ctrl_we), .ctrl_run(ctrl_run), .ctrl_restart(ctrl_restart),
      .reg_we(reg_we), .reg_idx(reg_idx), .reg_wdata(reg_wdata), .flag_clr(flag_clr),
      .push(push), .push_data(push_data), .pop(pop),
      .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
      .bmem_we(bmem_we), .bmem_re(bmem_re), .bmem_raddr(bmem_raddr), .bmem_rdata(bmem_rdata),
      .cfg_entry(cfg_entry), .cfg_shift(cfg_shift), .cfg_trap(cfg_trap), .cfg_resync(cfg_resync),
      .cfg_lut(cfg_lut), .cfg_vpin(cfg_vpin), .cfg_crc(cfg_crc), .cfg_poly(cfg_poly),
      .cfg_res(cfg_res), .cfg_irq(cfg_irq), .outsel(outsel),
      .enabled(enabled), .pc(pc), .fifo_counts(fifo_counts), .flags(flags), .regs(regs),
      .rx_head(rx_head), .irq(irq_q)
  );

  // ------------------------------------------------------------ engines
  reg  [3:0]  sig;
  wire [7:0]  sig_set, sig_clr;
  wire [15:0] eng_addr;
  wire [127:0] rows;
  wire [15:0] out, oe;

  tre_engine u_eng0 (
      .clk(clk), .rst_n(rst_i),
      .ctrl_we(ctrl_we), .ctrl_run(ctrl_run[0]), .ctrl_restart(ctrl_restart[0]),
      .cfg_entry(cfg_entry[7:0]), .cfg_shift(cfg_shift[15:0]), .cfg_trap(cfg_trap[15:0]),
      .cfg_resync(cfg_resync[15:0]), .cfg_lut(cfg_lut[63:0]), .cfg_vpin(cfg_vpin[71:0]),
      .cfg_crc(cfg_crc[15:0]), .cfg_poly(cfg_poly[15:0]), .cfg_res(cfg_res[15:0]),
      .pads(sync1), .sig(sig), .sig_set(sig_set[3:0]), .sig_clr(sig_clr[3:0]),
      .h_reg_we(reg_we[0]), .h_reg_idx(reg_idx), .h_reg_wdata(reg_wdata), .h_flag_clr(flag_clr[6:0]),
      .h_push(push[0]), .h_push_data(push_data), .h_pop(pop[0]), .h_rx_head(rx_head[15:0]),
      .imem_addr(eng_addr[7:0]), .row(rows[63:0]),
      .enabled(enabled[0]), .pc(pc[7:0]), .tx_count(fifo_counts[2:0]), .rx_count(fifo_counts[5:3]),
      .flags_out(flags[6:0]), .regs(regs[95:0]), .out(out[7:0]), .oe(oe[7:0])
  );

  tre_engine u_eng1 (
      .clk(clk), .rst_n(rst_i),
      .ctrl_we(ctrl_we), .ctrl_run(ctrl_run[1]), .ctrl_restart(ctrl_restart[1]),
      .cfg_entry(cfg_entry[15:8]), .cfg_shift(cfg_shift[31:16]), .cfg_trap(cfg_trap[31:16]),
      .cfg_resync(cfg_resync[31:16]), .cfg_lut(cfg_lut[127:64]), .cfg_vpin(cfg_vpin[143:72]),
      .cfg_crc(cfg_crc[31:16]), .cfg_poly(cfg_poly[31:16]), .cfg_res(cfg_res[31:16]),
      .pads(sync1), .sig(sig), .sig_set(sig_set[7:4]), .sig_clr(sig_clr[7:4]),
      .h_reg_we(reg_we[1]), .h_reg_idx(reg_idx), .h_reg_wdata(reg_wdata), .h_flag_clr(flag_clr[13:7]),
      .h_push(push[1]), .h_push_data(push_data), .h_pop(pop[1]), .h_rx_head(rx_head[31:16]),
      .imem_addr(eng_addr[15:8]), .row(rows[127:64]),
      .enabled(enabled[1]), .pc(pc[15:8]), .tx_count(fifo_counts[8:6]), .rx_count(fifo_counts[11:9]),
      .flags_out(flags[13:7]), .regs(regs[191:96]), .out(out[15:8]), .oe(oe[15:8])
  );

  always @(posedge clk) begin
    if (!rst_i) sig <= 4'd0;
    else sig <= (sig & ~(sig_clr[3:0] | sig_clr[7:4])) | sig_set[3:0] | sig_set[7:4];
  end

  genvar g;

  // ------------------------------------------------------------ IMEM
  // Host row writes land one cycle late through per-macro registers, so each
  // macro's 64 data pins are driven from flops placed next to it instead of
  // one net spanning both macros. Each copy loads only on its own write
  // strobe, which also keeps synthesis from merging the two copies.
  generate
    for (g = 0; g < 2; g = g + 1) begin : g_wr
      reg [63:0] wdata;
      reg [7:0]  waddr;
      reg        we;
      always @(posedge clk) begin
        if (!rst_i) we <= 1'b0;
        else we <= imem_we[g] & ~enabled[g];
        if (imem_we[g]) begin
          wdata <= imem_wdata;
          waddr <= imem_waddr;
        end
      end
    end
  endgenerate
  imem u_imem0 (
      .clk(clk), .wen(g_wr[0].we & ~enabled[0]), .ren(enabled[0]),
      .addr(enabled[0] ? eng_addr[7:0] : g_wr[0].waddr), .din(g_wr[0].wdata), .dout(rows[63:0])
  );
  imem u_imem1 (
      .clk(clk), .wen(g_wr[1].we & ~enabled[1]), .ren(enabled[1]),
      .addr(enabled[1] ? eng_addr[15:8] : g_wr[1].waddr), .din(g_wr[1].wdata), .dout(rows[127:64])
  );

  // ------------------------------------------------------------ buffer memory
  // Third macro, reached only by the host for now. Same registered write path
  // as the IMEMs; a write and a read never meet (one command at a time).
  reg [63:0] buf_wdata;
  reg [7:0]  buf_waddr;
  reg        buf_we;
  always @(posedge clk) begin
    if (!rst_i) buf_we <= 1'b0;
    else buf_we <= bmem_we;
    if (bmem_we) begin
      buf_wdata <= imem_wdata;
      buf_waddr <= imem_waddr;
    end
  end
  imem u_buf (
      .clk(clk), .wen(buf_we), .ren(bmem_re & ~buf_we),
      .addr(buf_we ? buf_waddr : bmem_raddr), .din(buf_wdata), .dout(bmem_rdata)
  );

  // ------------------------------------------------------------ IRQ
  // Per engine: flags [6:0] masked by cfg_irq[6:0], RX FIFO not empty
  // (cfg_irq[7]), TX FIFO not full (cfg_irq[8]). Registered, OR of engines.
  wire [1:0] eng_irq;
  generate
    for (g = 0; g < 2; g = g + 1) begin : g_irq
      assign eng_irq[g] = |(flags[7*g +: 7] & cfg_irq[9*g +: 7])
                          | (cfg_irq[9*g + 7] & (fifo_counts[6*g + 3 +: 3] != 3'd0))
                          | (cfg_irq[9*g + 8] & (fifo_counts[6*g +: 3] != 3'd4));
    end
  endgenerate
  always @(posedge clk) begin
    if (!rst_i) irq_q <= 1'b0;
    else irq_q <= |eng_irq;
  end

  // ------------------------------------------------------------ output crossbar
  // Physical outputs 0-6 = uo_out[6:0], 7-14 = uio[7:0].
  // Selector [0] enable, [1] invert, [3:2] engine, [6:4] virtual pin,
  // [7] IRQ instead of a virtual pin (driven, oe = 1).
  wire [14:0] drv_out, drv_oe;
  generate
    for (g = 0; g < 15; g = g + 1) begin : g_xbar
      wire [7:0] s  = outsel[8*g +: 8];
      wire [3:0] ix = {s[2], s[6:4]};
      wire       v  = s[7] ? irq_q : out[ix];
      assign drv_out[g] = s[0] & (v ^ s[1]);
      assign drv_oe[g]  = s[0] & (s[7] | oe[ix]);
    end
  endgenerate

  assign uo_drv  = drv_out[6:0];
  assign uo_out  = {miso, drv_out[6:0]};
  assign uio_out = drv_out[14:7];
  assign uio_oe  = drv_oe[14:7];

  wire _unused = &{ena, 1'b0};

endmodule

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
  wire [15:0] flag_clr;
  wire [7:0]  imem_waddr;
  wire [63:0] imem_wdata;
  wire        bmem_we, bmem_re;
  wire [7:0]  bmem_raddr;
  wire [1:0]  bmem_rword;
  wire [15:0] bmem_rdata;
  wire [15:0] cfg_entry;
  wire [31:0] cfg_shift, cfg_trap, cfg_resync, cfg_crc, cfg_poly, cfg_res;
  wire [127:0] cfg_lut;
  wire [143:0] cfg_vpin;
  wire [119:0] outsel;
  wire [19:0] cfg_irq;
  wire [31:0] cfg_tmo;
  reg         irq_q;
  wire        miso;

  wire [1:0]  enabled;
  wire [15:0] pc;
  wire [11:0] fifo_counts;
  wire [15:0] flags;
  wire [191:0] regs;
  wire [31:0] rx_head;

  // engine FIFO ports, behind the FIFO extension (tre_buf)
  wire [3:0]  cfg_buf;
  wire [9:0]  cfg_crcw1;
  wire [31:0] cfg_poly1, cfg_res1;
  wire [1:0]  rx_avail, irq_rx, irq_tx, e_push, e_drop, e_pop, seek;
  wire [31:0] buf_levels, e_push_data, e_rx_head;
  wire [15:0] seek_addr;

  tre_host u_host (
      .clk(clk), .rst_n(rst_i),
      .csn(sync2[7]), .sck(sync2[6]), .mosi(sync2[5]), .miso(miso),
      .ctrl_we(ctrl_we), .ctrl_run(ctrl_run), .ctrl_restart(ctrl_restart),
      .reg_we(reg_we), .reg_idx(reg_idx), .reg_wdata(reg_wdata), .flag_clr(flag_clr),
      .push(push), .push_data(push_data), .pop(pop),
      .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
      .bmem_we(bmem_we), .bmem_re(bmem_re), .bmem_raddr(bmem_raddr),
      .bmem_rword(bmem_rword), .bmem_rdata(bmem_rdata),
      .cfg_entry(cfg_entry), .cfg_shift(cfg_shift), .cfg_trap(cfg_trap), .cfg_resync(cfg_resync),
      .cfg_lut(cfg_lut), .cfg_vpin(cfg_vpin), .cfg_crc(cfg_crc), .cfg_poly(cfg_poly),
      .cfg_res(cfg_res), .cfg_irq(cfg_irq), .cfg_buf(cfg_buf),
      .cfg_crcw1(cfg_crcw1), .cfg_poly1(cfg_poly1), .cfg_res1(cfg_res1), .cfg_tmo(cfg_tmo), .outsel(outsel),
      .enabled(enabled), .pc(pc), .fifo_counts(fifo_counts), .flags(flags), .regs(regs),
      .rx_head(rx_head), .rx_avail(rx_avail), .buf_levels(buf_levels), .irq(irq_q)
  );

  // ------------------------------------------------------------ execute-stage strobes
  // The execute stage of the engines runs one cycle behind the host interface's
  // view of time, and the FIFO extension with it, so the host strobes that act
  // on it wait one cycle. The words they carry (reg_wdata, push_data) and the
  // buffer row address stay valid for that cycle (proven in tre_host_props.vh).
  reg  [1:0]  x_reg_we, x_push, x_pop, x_restart;
  reg  [2:0]  x_reg_idx;
  reg  [15:0] x_flag_clr;
  reg         x_bmem_we, x_bmem_re;
  always @(posedge clk) begin
    x_reg_idx <= reg_idx;
    if (!rst_i) begin
      x_reg_we <= 2'd0; x_push <= 2'd0; x_pop <= 2'd0; x_restart <= 2'd0;
      x_flag_clr <= 16'd0; x_bmem_we <= 1'b0; x_bmem_re <= 1'b0;
    end else begin
      x_reg_we <= reg_we; x_push <= push; x_pop <= pop;
      x_restart <= {2{ctrl_we}} & ctrl_restart;
      x_flag_clr <= flag_clr; x_bmem_we <= bmem_we; x_bmem_re <= bmem_re;
    end
  end

  // ------------------------------------------------------------ engines
  reg  [3:0]  sig;
  wire [3:0]  sig_n;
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
      .cfg_crcw1(cfg_crcw1[4:0]), .cfg_poly1(cfg_poly1[15:0]), .cfg_res1(cfg_res1[15:0]), .cfg_tmo(cfg_tmo[15:0]),
      .pads(sync1), .sig_n(sig_n), .sig_set(sig_set[3:0]), .sig_clr(sig_clr[3:0]),
      .h_reg_we(x_reg_we[0]), .h_reg_idx(x_reg_idx), .h_reg_wdata(reg_wdata), .h_flag_clr(x_flag_clr[7:0]),
      .h_push(e_push[0]), .h_push_data(e_push_data[15:0]), .h_drop(e_drop[0]), .h_pop(e_pop[0]),
      .h_rx_head(e_rx_head[15:0]), .seek(seek[0]), .seek_addr(seek_addr[7:0]),
      .imem_addr(eng_addr[7:0]), .row(rows[63:0]),
      .enabled(enabled[0]), .pc(pc[7:0]), .tx_count(fifo_counts[2:0]), .rx_count(fifo_counts[5:3]),
      .flags_out(flags[7:0]), .regs(regs[95:0]), .out(out[7:0]), .oe(oe[7:0])
  );

  tre_engine u_eng1 (
      .clk(clk), .rst_n(rst_i),
      .ctrl_we(ctrl_we), .ctrl_run(ctrl_run[1]), .ctrl_restart(ctrl_restart[1]),
      .cfg_entry(cfg_entry[15:8]), .cfg_shift(cfg_shift[31:16]), .cfg_trap(cfg_trap[31:16]),
      .cfg_resync(cfg_resync[31:16]), .cfg_lut(cfg_lut[127:64]), .cfg_vpin(cfg_vpin[143:72]),
      .cfg_crc(cfg_crc[31:16]), .cfg_poly(cfg_poly[31:16]), .cfg_res(cfg_res[31:16]),
      .cfg_crcw1(cfg_crcw1[9:5]), .cfg_poly1(cfg_poly1[31:16]), .cfg_res1(cfg_res1[31:16]), .cfg_tmo(cfg_tmo[31:16]),
      .pads(sync1), .sig_n(sig_n), .sig_set(sig_set[7:4]), .sig_clr(sig_clr[7:4]),
      .h_reg_we(x_reg_we[1]), .h_reg_idx(x_reg_idx), .h_reg_wdata(reg_wdata), .h_flag_clr(x_flag_clr[15:8]),
      .h_push(e_push[1]), .h_push_data(e_push_data[31:16]), .h_drop(e_drop[1]), .h_pop(e_pop[1]),
      .h_rx_head(e_rx_head[31:16]), .seek(seek[1]), .seek_addr(seek_addr[15:8]),
      .imem_addr(eng_addr[15:8]), .row(rows[127:64]),
      .enabled(enabled[1]), .pc(pc[15:8]), .tx_count(fifo_counts[8:6]), .rx_count(fifo_counts[11:9]),
      .flags_out(flags[15:8]), .regs(regs[191:96]), .out(out[15:8]), .oe(oe[15:8])
  );

  always @(posedge clk) begin
    if (!rst_i) sig <= 4'd0;
    else sig <= sig_n;
  end
  assign sig_n = (sig & ~(sig_clr[3:0] | sig_clr[7:4])) | sig_set[3:0] | sig_set[7:4];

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
      .addr(enabled[0] ? eng_addr[7:0] : g_wr[0].waddr), .din(g_wr[0].wdata), .bm(4'hF), .dout(rows[63:0])
  );
  imem u_imem1 (
      .clk(clk), .wen(g_wr[1].we & ~enabled[1]), .ren(enabled[1]),
      .addr(enabled[1] ? eng_addr[15:8] : g_wr[1].waddr), .din(g_wr[1].wdata), .bm(4'hF), .dout(rows[127:64])
  );

  // ------------------------------------------------------------ buffer memory
  // Third macro, shared by the host (rows) and the FIFO extensions (words).
  wire        m_wen, m_ren;
  wire [7:0]  m_addr;
  wire [63:0] m_din, m_dout;
  wire [3:0]  m_bm;
  tre_buf u_bufctl (
      .clk(clk), .rst_n(rst_i), .restart(x_restart),
      .cfg_tx({cfg_buf[2], cfg_buf[0]}), .cfg_rx({cfg_buf[3], cfg_buf[1]}),
      .bmem_ld(bmem_we), .bmem_we(x_bmem_we), .bmem_re(x_bmem_re), .bmem_raddr(bmem_raddr),
      .bmem_rword(bmem_rword), .bmem_rdata(bmem_rdata), .bmem_waddr(imem_waddr), .bmem_wdata(imem_wdata),
      .h_push(x_push), .h_push_data(push_data), .h_pop(x_pop),
      .h_rx_head(rx_head), .h_rx_avail(rx_avail), .levels(buf_levels),
      .irq_rx(irq_rx), .irq_tx(irq_tx),
      .e_push(e_push), .e_push_data(e_push_data), .e_drop(e_drop), .e_pop(e_pop),
      .e_rx_head(e_rx_head),
      .e_tx_count({fifo_counts[8:6], fifo_counts[2:0]}),
      .e_rx_count({fifo_counts[11:9], fifo_counts[5:3]}),
      .seek(seek), .seek_addr(seek_addr),
      .m_wen(m_wen), .m_ren(m_ren), .m_addr(m_addr), .m_din(m_din), .m_bm(m_bm),
      .m_dout(m_dout)
  );
  imem u_buf (
      .clk(clk), .wen(m_wen), .ren(m_ren),
      .addr(m_addr), .din(m_din), .bm(m_bm), .dout(m_dout)
  );

  // ------------------------------------------------------------ IRQ
  // Per engine: flags [6:0] masked by cfg_irq[6:0], a word for the host
  // (cfg_irq[7]), room for host words (cfg_irq[8]), watchdog flag [7]
  // (cfg_irq[9]). Registered, OR of engines.
  wire [1:0] eng_irq;
  generate
    for (g = 0; g < 2; g = g + 1) begin : g_irq
      assign eng_irq[g] = |(flags[8*g +: 7] & cfg_irq[10*g +: 7])
                          | (cfg_irq[10*g + 7] & irq_rx[g])
                          | (cfg_irq[10*g + 8] & irq_tx[g])
                          | (cfg_irq[10*g + 9] & flags[8*g + 7]);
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

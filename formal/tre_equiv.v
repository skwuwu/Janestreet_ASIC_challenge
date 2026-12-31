`default_nettype none

// The two-stage engine against the single-cycle engine it replaced
// (ref/tre_engine_ref.v). Both get the same rows, pads and SIG level; the rows,
// the pads and every host strobe are free. The host strobes of the execute
// stage reach the new engine one cycle later, as in project.v.
//
// Proven, for every program and input sequence:
//   - the instruction address, PC, pins and run state are equal on every cycle;
//   - all 64 predicates that decide a row are equal on every cycle;
//   - registers, timer, shifters, CRC, flags, FIFOs, SIG and SEEK outputs of
//     the new engine equal those of the old one a cycle earlier.
// The configuration is constant here. The host changes it only while the
// engine is stopped, and restarts it afterwards.
module tre_equiv (
    input wire         clk,
    input wire         rst_n,
    input wire         ctrl_we, ctrl_run, ctrl_restart,
    input wire [23:0]  pads,
    input wire [3:0]   sig,
    input wire         h_reg_we, h_push, h_drop, h_pop,
    input wire [2:0]   h_reg_idx,
    input wire [15:0]  h_reg_wdata, h_push_data,
    input wire [6:0]   h_flag_clr,
    input wire [63:0]  row
);
  (* anyconst *) wire [7:0]  cfg_entry;
  (* anyconst *) wire [15:0] cfg_shift, cfg_trap, cfg_resync, cfg_crc, cfg_poly, cfg_res, cfg_poly1, cfg_res1;
  (* anyconst *) wire [63:0] cfg_lut;
  (* anyconst *) wire [71:0] cfg_vpin;
  (* anyconst *) wire [4:0]  cfg_crcw1;

  reg         q_reg_we, q_push, q_drop, q_pop;
  reg [2:0]   q_reg_idx;
  reg [15:0]  q_reg_wdata, q_push_data;
  reg [6:0]   q_flag_clr;
  always @(posedge clk) begin
    q_reg_we <= rst_n && h_reg_we; q_push <= rst_n && h_push;
    q_drop <= rst_n && h_drop; q_pop <= rst_n && h_pop;
    q_flag_clr <= rst_n ? h_flag_clr : 7'd0;
    q_reg_idx <= h_reg_idx; q_reg_wdata <= h_reg_wdata; q_push_data <= h_push_data;
  end

  wire [3:0]   a_set, a_clr, b_set, b_clr;
  wire [15:0]  a_head, b_head;
  wire         a_seek, b_seek, a_en, b_en;
  wire [7:0]   a_sa, b_sa, a_ia, b_ia, a_pc, b_pc, a_out, b_out, a_oe, b_oe;
  wire [215:0] a_st, b_st;
  wire [127:0] a_f, b_f;
  wire [65:0]  a_d, b_d;
  wire [205:0] a_c, b_c;
  wire [55:0]  a_i, b_i;

`define CFG .clk(clk), .rst_n(rst_n), .ctrl_we(ctrl_we), .ctrl_run(ctrl_run), .ctrl_restart(ctrl_restart), \
      .cfg_entry(cfg_entry), .cfg_shift(cfg_shift), .cfg_trap(cfg_trap), .cfg_resync(cfg_resync), \
      .cfg_lut(cfg_lut), .cfg_vpin(cfg_vpin), .cfg_crc(cfg_crc), .cfg_poly(cfg_poly), .cfg_res(cfg_res), \
      .cfg_crcw1(cfg_crcw1), .cfg_poly1(cfg_poly1), .cfg_res1(cfg_res1), .pads(pads), .row(row)
  tre_engine_ref a (`CFG, .sig(sig), .sig_set(a_set), .sig_clr(a_clr),
      .h_reg_we(h_reg_we), .h_reg_idx(h_reg_idx), .h_reg_wdata(h_reg_wdata), .h_flag_clr(h_flag_clr),
      .h_push(h_push), .h_drop(h_drop), .h_push_data(h_push_data), .h_pop(h_pop),
      .h_rx_head(a_head), .seek(a_seek), .seek_addr(a_sa), .imem_addr(a_ia), .enabled(a_en), .pc(a_pc),
      .out(a_out), .oe(a_oe), .eq_state(a_st), .eq_fifo(a_f), .eq_decide(a_d), .eq_cfg(a_c), .eq_in(a_i));
  // The reference has no timeout: cfg_tmo is 0. The watchdog enable is free and
  // the reference ignores it.
  wire [4:0] b_wd;
  tre_engine b (`CFG, .cfg_tmo(16'd0), .eq_wd(b_wd), .sig_n(sig), .sig_set(b_set), .sig_clr(b_clr),
      .h_reg_we(q_reg_we), .h_reg_idx(q_reg_idx), .h_reg_wdata(q_reg_wdata), .h_flag_clr({1'b0, q_flag_clr}),
      .h_push(q_push), .h_drop(q_drop), .h_push_data(q_push_data), .h_pop(q_pop),
      .h_rx_head(b_head), .seek(b_seek), .seek_addr(b_sa), .imem_addr(b_ia), .enabled(b_en), .pc(b_pc),
      .out(b_out), .oe(b_oe), .eq_state(b_st), .eq_fifo(b_f), .eq_decide(b_d), .eq_cfg(b_c), .eq_in(b_i));

  // DEC with an immediate is ADD, which the reference does not have.
  always @* if (row[24:21] == 4'd9) assume (!row[57]);
  // Nor does it have WIDE on. The number of lanes is free and has no effect.
  always @* if (row[24:21] == 4'd15) assume (row[20:18] != 3'd5);

  // two reset cycles, as the chip's reset synchronizer guarantees at power-up
  reg [1:0] f_n = 2'd0;
  always @(posedge clk) if (!f_n[1]) f_n <= f_n + 2'd1;
  always @* if (!f_n[1]) assume (!rst_n);
  reg f_rst = 1'b1;               // the last cycle was a reset cycle
  always @(posedge clk) f_rst <= !rst_n;

  wire [2:0] tx_n = b_st[8:6], rx_n = b_st[3:1];
  wire [1:0] tx_rd = b_st[10:9], rx_rd = b_st[5:4];
  reg [215:0] p_st; reg [127:0] p_f; reg [3:0] p_set, p_clr; reg [7:0] p_sa;
  always @(posedge clk) begin p_st <= a_st; p_f <= a_f; p_set <= a_set; p_clr <= a_clr; p_sa <= a_sa; end

  integer i;
  always @* if (f_n[1] && !f_rst && rst_n) begin
    assert (a_en == b_en && a_pc == b_pc && a_out == b_out && a_oe == b_oe);
    assert (a_d[65:64] == b_d[65:64]);
    assert (a_i == b_i && a_c == b_c);
    assert (b_wd == 5'd0);
    assert (a_ia == b_ia);
    if (a_en && !a_d[64]) assert (a_d[63:0] == b_d[63:0]);
  end
  // The execute stage holds the reference state of the cycle before. After a
  // reset both hold the reset state.
  always @(posedge clk) if (f_n[1] && !f_rst && rst_n) begin
    if (!$past(f_rst)) begin
      assert (b_st == p_st);
      assert (b_set == p_set && b_clr == p_clr);
      if (b_seek) assert (b_sa == p_sa);
    end
  end
  always @* if (f_n[1] && !f_rst && rst_n) begin
    for (i = 0; i < 4; i = i + 1) begin
      if (i < tx_n) assert (b_f[64 + 16*((tx_rd + i) & 3) +: 16] == p_f[64 + 16*((tx_rd + i) & 3) +: 16]);
      if (i < rx_n) assert (b_f[16*((rx_rd + i) & 3) +: 16] == p_f[16*((rx_rd + i) & 3) +: 16]);
    end
  end
endmodule

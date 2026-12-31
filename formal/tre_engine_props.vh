// Formal properties of the engine FIFOs and execute-core safety invariants
// (second half of the file), included at the end of tre_engine
// under `ifdef FORMAL. Every input of the engine is free: the instruction rows,
// the configuration, the host strobes and the pads. The properties therefore
// hold for every program, every configuration and every host behavior.
//
// Checked:
//   - TX and RX occupancy never exceed the depth (4) and match the pushes and
//     pops of each cycle.
//   - The engine pops the TX FIFO and the host pops the RX FIFO only when it
//     holds data; nothing is written into a full FIFO.
//   - A host push into a full TX FIFO is dropped and sets its flag; a PULL on
//     an empty TX FIFO and a PUSH into a full RX FIFO set theirs.
//   - Order and integrity: any one word, picked by the solver, leaves the FIFO
//     unchanged and after exactly the words that entered before it.
//   - Restart empties both FIFOs, SEEK empties the TX FIFO.

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @* if (!f_past_valid) assume (!rst_n);

  // ---------------------------------------------------------------- occupancy
  always @* begin
    if (rst_n && f_past_valid) begin
      assert (tx_n <= 3'd4);
      assert (rx_n <= 3'd4);
      if (tx_pop) assert (tx_n != 3'd0);
      if (host_pop_ok) assert (rx_n != 3'd0);
      if (rx_push) assert (!rxf_full);
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && $past(rst_n) && rst_n) begin
      if ($past(restart_q)) begin
        assert (tx_n == 3'd0 && rx_n == 3'd0);
      end else begin
        if ($past(tx_flush)) assert (tx_n == 3'd0);
        else assert (tx_n == $past(tx_n) - $past(tx_pop) + $past(host_push_ok));
        assert (seek == $past(tx_flush));
        if (seek) assert (seek_addr == $past(bval[7:0]));
        assert (rx_n == $past(rx_n) + $past(rx_push) - $past(host_pop_ok));
        // flags
        if ($past((h_drop || (h_push && !host_push_ok && !tx_flush)) && !h_flag_clr[6])) assert (hfull);
        if ($past(executed && f_op == OP_PULL && !autopull && txe && !h_flag_clr[4]))
          assert (txu);
        if ($past(executed && f_op == OP_PUSH && !autopush && rxf_full && !h_flag_clr[5]))
          assert (rxo);
      end
    end
  end

  // ---------------------------------------------------------------- TX order
  (* anyseq *) wire f_pick_tx;
  reg        f_tt;              // tracking one TX word
  reg [15:0] f_td;              // its value
  reg [2:0]  f_tp;              // words ahead of it
  always @(posedge clk) begin
    if (!rst_n || restart_q || tx_flush) begin
      f_tt <= 1'b0;
    end else if (f_tt) begin
      if (tx_pop) begin
        if (f_tp == 3'd0) f_tt <= 1'b0;
        else f_tp <= f_tp - 3'd1;
      end
    end else if (host_push_ok && f_pick_tx) begin
      f_tt <= 1'b1;
      f_td <= h_push_data;
      f_tp <= tx_n - {2'd0, tx_pop};
    end
  end
  always @* begin
    if (rst_n && f_tt) begin
      assert (f_tp < tx_n);
      assert (txf[tx_rd + f_tp[1:0]] == f_td);
      if (tx_pop && f_tp == 3'd0) assert (tx_head == f_td);
    end
  end

  // ---------------------------------------------------------------- RX order
  (* anyseq *) wire f_pick_rx;
  reg        f_rt;
  reg [15:0] f_rd;
  reg [2:0]  f_rp;
  always @(posedge clk) begin
    if (!rst_n || restart_q) begin
      f_rt <= 1'b0;
    end else if (f_rt) begin
      if (host_pop_ok) begin
        if (f_rp == 3'd0) f_rt <= 1'b0;
        else f_rp <= f_rp - 3'd1;
      end
    end else if (rx_push && f_pick_rx) begin
      f_rt <= 1'b1;
      f_rd <= rx_data;
      f_rp <= rx_n - {2'd0, host_pop_ok};
    end
  end
  always @* begin
    if (rst_n && f_rt) begin
      assert (f_rp < rx_n);
      assert (rxf[rx_rd + f_rp[1:0]] == f_rd);
      if (host_pop_ok && f_rp == 3'd0) assert (h_rx_head == f_rd);
    end
  end

  // ---------------------------------------------------------------- reachability
  always @* begin
    if (rst_n) begin
      cover (tx_n == 3'd4);
      cover (rx_n == 3'd4);
      cover (f_tt && tx_pop && f_tp == 3'd0 && tx_n == 3'd4);
      cover (f_rt && host_pop_ok && f_rp == 3'd0 && rx_n == 3'd4);
    end
  end

  // ================================================================ engine safety
  // Safety invariants of the execute core. They hold for every row stream,
  // configuration (including changes while running), pad input and host
  // behavior; they do not say that a row computes the right value (the golden
  // model lockstep covers that), only that the engine never does what its
  // state does not allow.

  wire sp_trap = d_trap;
  reg sp_prev_ok = 1'b0;        // last cycle was out of reset and not a restart
  always @(posedge clk) sp_prev_ok <= rst_n && !restart;
  wire sp_live = f_past_valid && sp_prev_ok && rst_n;
  reg sx_prev_ok = 1'b0;        // the same for the execute stage
  always @(posedge clk) sx_prev_ok <= rst_n && !restart_q;
  wire sx_live = f_past_valid && sx_prev_ok && rst_n;

  function [4:0] sp_pop16(input [15:0] v);
    integer b;
    begin
      sp_pop16 = 5'd0;
      for (b = 0; b < 16; b = b + 1) sp_pop16 = sp_pop16 + {4'd0, v[b]};
    end
  endfunction

  // ---- every cycle
  always @* begin
    if (rst_n && f_past_valid) begin
      // only an enabled, fetched engine executes, traps or moves data
      if (d_exec || sp_trap) assert (enabled && !fetching);
      assert (!(d_exec && sp_trap));
      if (!enabled) assert (imem_addr == pc);
      if (executed) assert (enabled_q);
      if (!enabled_q) assert (!tx_pop && !rx_push);
      // engine FIFO traffic only from its own instructions or auto modes
      if (tx_pop) assert (autopull || (executed && f_op == OP_PULL));
      if (rx_push) assert (autopush || (executed && f_op == OP_PUSH));
      // SIG: only on a SIG row, one bit, never set and clear together
      if (sig_set != 4'd0 || sig_clr != 4'd0) assert (executed && f_op == OP_SIG);
      assert ($onehot0({sig_set, sig_clr}));
      if (tx_flush) assert (executed && f_op == OP_CTL && f_a == 3'd3);
    end
  end

  // ---- reset and restart: the documented initial state
  always @(posedge clk) begin
    if (f_past_valid && !$past(rst_n)) begin
      assert (!enabled && regs == 96'd0);
    end
    if (f_past_valid && (!$past(rst_n) || $past(restart))) begin
      assert (pc == $past(cfg_entry) && fetching && !wide);
      assert (out == 8'd0 && oe == 8'd0 && !trap_armed);
    end
    if (f_past_valid && (!$past(rst_n) || $past(restart_q))) begin
      assert (!t_run && tc == 16'd0 && !acc_on && !bank);
      assert (flags == 4'd0 && !txu && !rxo && !hfull && !tmo && !wdf);
      assert (tx_n == 3'd0 && rx_n == 3'd0);
    end
  end

  // ---- one step
  integer sr;
  always @(posedge clk) begin
    if (sp_live) begin
      // a stopped engine is frozen: only the host may touch it
      if (!$past(enabled)) begin
        assert (pc == $past(pc));
        if (!$past(halt)) begin
          assert (fetching == $past(fetching));
          assert (out == $past(out) && oe == $past(oe));
        end
        assert (trap_armed == $past(trap_armed));
        assert (wide == $past(wide));
      end
    end
    if (sx_live) begin
      if (!$past(enabled_q)) begin
        assert (tc == $past(tc) && t_run == $past(t_run) && psel == $past(psel));
        assert (osr == $past(osr) && oc == $past(oc) && isr == $past(isr) && ic == $past(ic));
        assert (crc == $past(crc) && acc_on == $past(acc_on) && rl == $past(rl) && rlb == $past(rlb));
        assert (z == $past(z));
        assert (flags == ($past(flags) & ~$past(h_flag_clr[3:0])));
        assert (txu == ($past(txu) && !$past(h_flag_clr[4])));
        assert (rxo == ($past(rxo) && !$past(h_flag_clr[5])));
      end
    end
    if (sp_live) begin
      // the first enabled cycle after a restart only fetches
      if ($past(enabled && fetching)) assert (fetching == $past(halt) && pc == $past(pc));
      // the PC moves only by an executed row or a taken trap
      if ($past(halt))
        assert (pc == $past(pc) && fetching && !executed);
      else if ($past(d_exec))
        assert (pc == $past(f_tgt) || pc == $past(pc) + 8'd1);
      else if ($past(sp_trap))
        assert (pc == $past(trap_vec) && !trap_armed);
      else
        assert (pc == $past(pc));
    end
    if (sx_live) begin
      // the CRC bank changes only on an ACC bank row, to the bank it names
      if (bank != $past(bank))
        assert ($past(executed && f_op == OP_ACC && f_a[2:1] == 2'b11) && bank == $past(f_a[0]));
    end
    if (sp_live) begin
      // pins change only on an executed row, at most two bits (two pin slots), or
      // in wide mode one pin group and one more bit
      if ($past(halt)) assert (out == 8'd0 && oe == 8'd0);
      else if (!$past(d_exec)) assert (out == $past(out) && oe == $past(oe));
      if (!$past(halt)) assert (sp_pop16({out ^ $past(out), oe ^ $past(oe)})
                                <= (!$past(wide) ? 5'd2 : lanes4 || $past(lanes4) ? 5'd5 : 5'd3));
      if (wide != $past(wide))
        assert ($past(d_exec && row[24:21] == OP_CTL && row[20:18] == {2'b10, !wide}));
    end
    if (sx_live) begin
      // a register changes only by a host write or by an executed row that
      // names it (MOV/XOR/AND/DEC/CLR into A, or the timer capture into r5)
      for (sr = 0; sr < 6; sr = sr + 1) begin
        if (regs[16*sr +: 16] != $past(regs[16*sr +: 16]))
          assert (($past(h_reg_we) && $past(h_reg_idx) == sr)
                  || ($past(executed) && $past(f_a) == sr
                      && ($past(f_op) == OP_MOV || $past(f_op) == OP_XOR || $past(f_op) == OP_AND
                          || $past(f_op) == OP_DEC || $past(f_op) == OP_CLR))
                  || ($past(executed) && $past(f_tmr) == 3'd7 && sr == 5));
      end
      // the timer runs only after an executed start, and stopped means frozen
      if (t_run && !$past(t_run))
        assert ($past(executed) && $past(f_tmr) != 3'd0 && $past(f_tmr) <= 3'd4);
      if (!$past(t_run) && !($past(executed) && $past(f_tmr) != 3'd0))
        assert (tc == $past(tc));
    end
  end

  // ---- timeout and watchdog
  // f_dead: the watchdog stopped the engine, and neither a restart nor a clear
  // of its flag has come since. No row, host strobe or run command gets the
  // engine going or drives a pin in that state.
  reg f_dead = 1'b0;
  always @(posedge clk) begin
    if (!rst_n || restart) f_dead <= 1'b0;
    else if (halt) f_dead <= !h_flag_clr[7];
    else if (h_flag_clr[7]) f_dead <= 1'b0;
  end
  always @* begin
    if (rst_n && f_past_valid) begin
      if (f_dead) assert (!enabled && out == 8'd0 && oe == 8'd0 && (wdf || restart_q));
      if (halt) assert (tmo && wd_en && !kick);
      if (n_tmo) assert (!kick);
      assert (wt_pz == (wt_pre == 8'd0));
    end
  end
  always @(posedge clk) begin
    if (sx_live) begin
      // TMO rises only at the end of a period and falls only on KICK
      if (tmo && !$past(tmo)) assert ($past(wt_hit));
      if (!tmo && $past(tmo)) assert ($past(kick));
      if (wdf && !$past(wdf)) assert ($past(halt) && (!enabled || restart_q));
    end
  end

  always @* begin
    if (rst_n) begin
      cover (sp_trap);
      cover (executed && sig_set != 4'd0);
    end
  end

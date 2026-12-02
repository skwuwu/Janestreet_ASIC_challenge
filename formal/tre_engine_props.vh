// Formal properties of the engine FIFOs, included at the end of tre_engine
// under `ifdef FORMAL. Every input of the engine is free: the instruction rows,
// the configuration, the host strobes and the pads. The properties therefore
// hold for every program, every configuration and every host behavior.
//
// Checked:
//   - TX and RX occupancy never exceed the depth (8) and match the pushes and
//     pops of each cycle.
//   - The engine pops the TX FIFO and the host pops the RX FIFO only when it
//     holds data; nothing is written into a full FIFO.
//   - A host push into a full TX FIFO is dropped and sets its flag; a PULL on
//     an empty TX FIFO and a PUSH into a full RX FIFO set theirs.
//   - Order and integrity: any one word, picked by the solver, leaves the FIFO
//     unchanged and after exactly the words that entered before it.
//   - Restart empties both FIFOs.

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @* if (!f_past_valid) assume (!rst_n);

  // ---------------------------------------------------------------- occupancy
  always @* begin
    if (rst_n && f_past_valid) begin
      assert (tx_n <= FDEPTH);
      assert (rx_n <= FDEPTH);
      if (tx_pop) assert (tx_n != 4'd0);
      if (host_pop_ok) assert (rx_n != 4'd0);
      if (rx_push) assert (!rxf_full);
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && $past(rst_n) && rst_n) begin
      if ($past(restart)) begin
        assert (tx_n == 4'd0 && rx_n == 4'd0);
      end else begin
        assert (tx_n == $past(tx_n) - $past(tx_pop) + $past(host_push_ok));
        assert (rx_n == $past(rx_n) + $past(rx_push) - $past(host_pop_ok));
        // flags
        if ($past(h_push && !host_push_ok && !h_flag_clr[6])) assert (hfull);
        if ($past(enabled && executed && f_op == OP_PULL && !autopull && txe && !h_flag_clr[4]))
          assert (txu);
        if ($past(enabled && executed && f_op == OP_PUSH && !autopush && rxf_full && !h_flag_clr[5]))
          assert (rxo);
      end
    end
  end

  // ---------------------------------------------------------------- TX order
  (* anyseq *) wire f_pick_tx;
  reg        f_tt;              // tracking one TX word
  reg [15:0] f_td;              // its value
  reg [3:0]  f_tp;              // words ahead of it
  always @(posedge clk) begin
    if (!rst_n || restart) begin
      f_tt <= 1'b0;
    end else if (f_tt) begin
      if (tx_pop) begin
        if (f_tp == 4'd0) f_tt <= 1'b0;
        else f_tp <= f_tp - 4'd1;
      end
    end else if (host_push_ok && f_pick_tx) begin
      f_tt <= 1'b1;
      f_td <= h_push_data;
      f_tp <= tx_n - {3'd0, tx_pop};
    end
  end
  always @* begin
    if (rst_n && f_tt) begin
      assert (f_tp < tx_n);
      assert (txf[tx_rd + f_tp[2:0]] == f_td);
      if (tx_pop && f_tp == 4'd0) assert (tx_head == f_td);
    end
  end

  // ---------------------------------------------------------------- RX order
  (* anyseq *) wire f_pick_rx;
  reg        f_rt;
  reg [15:0] f_rd;
  reg [3:0]  f_rp;
  always @(posedge clk) begin
    if (!rst_n || restart) begin
      f_rt <= 1'b0;
    end else if (f_rt) begin
      if (host_pop_ok) begin
        if (f_rp == 4'd0) f_rt <= 1'b0;
        else f_rp <= f_rp - 4'd1;
      end
    end else if (rx_push && f_pick_rx) begin
      f_rt <= 1'b1;
      f_rd <= rx_data;
      f_rp <= rx_n - {3'd0, host_pop_ok};
    end
  end
  always @* begin
    if (rst_n && f_rt) begin
      assert (f_rp < rx_n);
      assert (rxf[rx_rd + f_rp[2:0]] == f_rd);
      if (host_pop_ok && f_rp == 4'd0) assert (h_rx_head == f_rd);
    end
  end

  // ---------------------------------------------------------------- reachability
  always @* begin
    if (rst_n) begin
      cover (tx_n == FDEPTH);
      cover (rx_n == FDEPTH);
      cover (f_tt && tx_pop && f_tp == 4'd0 && tx_n == FDEPTH);
      cover (f_rt && host_pop_ok && f_rp == 4'd0 && rx_n == FDEPTH);
    end
  end

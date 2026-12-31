// Formal properties of the FIFO extension, included at the end of tre_buf
// under `ifdef FORMAL. The engine FIFOs, the host and SEEK are free inputs,
// restricted only by the assumptions below. The memory is replaced by one
// solver-chosen word (address and content tracked exactly); a read of any
// other word returns anything. Whatever holds for that word holds for all.
//
// Checked:
//   - The head registers always hold the first words of the RX ring.
//   - One memory access per cycle; a stream write goes only into its own ring,
//     and a TX refill or RX fetch reads only its own ring.
//   - Every word delivered to an engine or to the host is the memory content at
//     the ring position it stands for, in order, with none lost or repeated:
//     a TX word is the one after the previous word, or the SEEK target.
//   - Nothing from before a SEEK or a restart is delivered after it.
//   - No push into a full engine FIFO; a push into a full ring is dropped,
//     flagged and leaves the ring unchanged.
//   - A ring that is switched off is transparent.

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @* if (!f_past_valid) assume (!rst_n);

  // ---------------------------------------------------------------- environment
  // The host sends one strobe at a time (proven in tre_host), and strobes are
  // at least a byte apart; the row read is one cycle, away from any write.
  // bmem_ld and the row come one cycle before bmem_we.
  reg f_ld = 1'b0;
  always @(posedge clk) f_ld <= rst_n && bmem_ld;
  always @* assume (bmem_we == f_ld);
  wire f_strobe = bmem_we || bmem_re || (|h_push) || (|h_pop) || (|restart);
  always @* begin
    assume ($onehot0({bmem_we, bmem_re, |h_push, |h_pop}));
    if (bmem_ld) assume (!f_strobe);
    assume ($onehot0(h_push) && $onehot0(h_pop));
    if (|restart) assume (!(bmem_we || bmem_re || (|h_push) || (|h_pop)));
    assume (e_tx_count[2:0] <= 3'd4 && e_tx_count[5:3] <= 3'd4);
    assume (e_rx_count[2:0] <= 3'd4 && e_rx_count[5:3] <= 3'd4);
  end
  always @(posedge clk) begin
    if (f_past_valid && $past(f_strobe)) assume (!f_strobe);
    // the switches change only while nothing moves, followed by a restart
    if (f_past_valid && $past(rst_n)) assume ($stable(cfg_tx) && $stable(cfg_rx));
  end

  // a row write puts the row taken with bmem_ld into the memory
  reg [71:0] f_row;
  always @(posedge clk) if (bmem_ld) f_row <= {bmem_waddr, bmem_wdata};
  always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n) && $past(bmem_we))
    assert (m_wen && m_bm == 4'hF && {m_addr, m_din} == $past(f_row));
  always @* if (f_past_valid && rst_n && bmem_we) assert ({sl_addr, sl_data, sl_bm} == {f_row, 4'hF});

  // ---------------------------------------------------------------- memory: one word
  (* anyconst *) wire [9:0] f_a;
  reg [15:0] f_m;
  wire [9:0] f_wa = {m_addr, 2'b00};
  wire       f_hit = (m_addr == f_a[9:2]);
  always @(posedge clk) if (m_wen && f_hit && m_bm[2'd3 - f_a[1:0]]) f_m <= m_din[16*(2'd3 - f_a[1:0]) +: 16];
  reg f_rd;                       // last cycle read the tracked row
  reg [15:0] f_rv;
  always @(posedge clk) begin
    f_rd <= m_ren && f_hit;
    f_rv <= f_m;
  end
  always @* if (f_rd) assume (m_dout[16*(2'd3 - f_a[1:0]) +: 16] == f_rv);

  // ---------------------------------------------------------------- arbiter
  wire [7:0] f_fp = rx_rd[do_fetch[1]] + {6'd0, hn[do_fetch[1]]};  // next word to fetch
  wire [7:0] f_ptr = {m_addr[5:0], m_bm[3] ? 2'd0 : m_bm[2] ? 2'd1 : m_bm[1] ? 2'd2 : 2'd3};
  always @* begin
    if (f_past_valid && rst_n) begin
      assert (!(m_wen && m_ren));
      assert ($onehot0({sl_v, bmem_re, do_drain, do_refill, do_fetch}));
      if (|do_drain) begin
        assert (m_wen && m_addr[7] == do_drain[1] && m_addr[6] && $onehot(m_bm));
        assert (f_ptr == rx_wr[do_drain[1]]);
      end
      if (|do_refill) assert (m_ren && m_addr == {do_refill[1], 1'b0, tx_rd[do_refill[1]][7:2]});
      if (|do_fetch)  assert (m_ren && m_addr == {do_fetch[1], 1'b1, f_fp[7:2]});
      if (bmem_re) assert (m_ren && m_addr == bmem_raddr);
    end
  end

  // a host read returns the word it asked for
  reg f_hr;
  reg [1:0] f_hw;
  always @(posedge clk) begin
    f_hr <= rst_n && bmem_re;
    f_hw <= bmem_rword;
  end
  always @* if (f_past_valid && rst_n && f_hr && f_rd && f_hw == f_a[1:0]) assert (bmem_rdata == f_rv);

  // ---------------------------------------------------------------- reads in flight
  // f_p1/f_p2: the ring position of the read in r1/r2.
  reg [7:0] f_p1, f_p2;
  reg       f_ok2;                // r2_data is known (the tracked word)
  wire [9:0] f_a1 = {r1_e, !r1_tx, f_p1};
  wire [9:0] f_a2 = {r2_e, !r2_tx, f_p2};
  reg  [15:0] f_v2;               // its content when it was read
  always @(posedge clk) begin
    f_p1 <= s_ptr;
    f_p2 <= f_p1;
    f_ok2 <= r1_v && f_a1 == f_a;
    f_v2 <= f_rv;
  end

  always @* begin
    if (f_past_valid && rst_n) begin
      if (r1_v) begin
        assert (r1_w == f_p1[1:0]);
        assert (cfg_tx[r1_e] || !r1_tx);
        assert (cfg_rx[r1_e] || r1_tx);
        if (f_a1 == f_a) assert (f_rd);
      end
      if (r2_v && f_ok2) assert (r2_data == f_v2 && f_a2 == f_a);
      assert (!(r1_v && r2_v && r1_tx == r2_tx && r1_e == r2_e));     // one read per ring
    end
  end

  // ---------------------------------------------------------------- per engine
  genvar fg;
  generate
    for (fg = 0; fg < 2; fg = fg + 1) begin : f_eng
      localparam [0:0] E = fg;
      wire tx1 = r1_v && r1_tx && r1_e == fg;
      wire tx2 = r2_v && r2_tx && r2_e == fg;
      wire rx1 = r1_v && !r1_tx && r1_e == fg;
      wire rx2 = r2_v && !r2_tx && r2_e == fg;
      // the content of the tracked word when it was read, while a head register
      // holds it: kn = which one, kv = valid
      reg        kv, kn;
      reg [15:0] kd;
      always @(posedge clk) begin
        if (!rst_n || restart[fg]) kv <= 1'b0;
        else if (rx2 && f_ok2) begin
          kv <= 1'b1; kd <= f_v2; kn <= (hn[fg] != {1'b0, rx_out[fg]});
        end else if (kv && rx_out[fg]) begin
          if (!kn) kv <= 1'b0;
          kn <= 1'b0;
        end
      end
      wire [7:0] kpos = f_a[7:0] - rx_rd[fg];     // distance of the tracked word from the head
      reg [7:0] next;             // ring position of the next word the engine gets
      always @(posedge clk) begin
        if (!rst_n || restart[fg]) next <= 8'd0;
        else if (seek[fg]) next <= seek_addr[8*fg +: 8];
        else if (cfg_tx[fg] && e_push[fg]) next <= next + 8'd1;
      end
      // pointers of the last cycle, as plain registers: $past of a part select of a
      // memory word does not give the past value in Yosys
      reg [7:0] twq, rwq;
      always @(posedge clk) begin
        twq <= tx_wr[fg];
        rwq <= rx_wr[fg];
      end
      // the engine FIFO: only this module fills it
      reg [2:0] tcq;
      always @(posedge clk) tcq <= e_tx_count[3*fg +: 3] + {2'd0, e_push[fg]};
      always @* if (f_past_valid && rst_n) assume (e_tx_count[3*fg +: 3] <= tcq);
      // the RX FIFO: only this module empties it
      reg [2:0] rcq;
      always @(posedge clk) rcq <= restart[fg] ? 3'd0 : e_rx_count[3*fg +: 3] - {2'd0, e_pop[fg]};
      always @* if (f_past_valid && rst_n) assume (e_rx_count[3*fg +: 3] >= rcq);

      always @* begin
        if (f_past_valid && rst_n) begin
          // TX: position, room, content
          if (cfg_tx[fg]) begin
            assert (tx_rd[fg] == next + {7'd0, tx1 || tx2});
            if (tx1) assert (f_p1 == next);
            if (tx2) assert (f_p2 == next);
            if (tx1 || tx2) assert (e_tx_count[3*fg +: 3] != 3'd4);
            if (e_push[fg]) begin
              assert (e_tx_count[3*fg +: 3] != 3'd4 && !seek[fg] && !restart[fg]);
              if ({E, 1'b0, next} == f_a) assert (f_ok2 && e_push_data[16*fg +: 16] == f_v2);
            end
            assert (!(e_drop[fg] && !h_push[fg]));
            assert (e_drop[fg] == (h_push[fg] && levels[16*fg +: 8] == 8'hFF));
          end else begin
            assert (e_push[fg] == h_push[fg] && e_push_data[16*fg +: 16] == h_push_data);
            assert (!e_drop[fg] && !tx1 && !tx2);
          end
          // RX: the hold word is the ring head
          if (cfg_rx[fg]) begin
            assert (h_rx_avail[fg] == (hn[fg] != 2'd0) && hn[fg] <= 2'd2);
            if (rx1 || rx2) assert (!hn[fg][1]);
            if (rx1) assert (f_p1 == rx_rd[fg] + {6'd0, hn[fg]});
            if (rx2) assert (f_p2 == rx_rd[fg] + {6'd0, hn[fg]});
            assert (levels[16*fg + 8 +: 8] >= {6'd0, hn[fg]} + {7'd0, rx1 || rx2});
            assert (kv == (f_a[9:8] == {E, 1'b1} && kpos < {6'd0, hn[fg]}));
            if (kv) assert (kpos == {7'd0, kn} && kd == (kn ? hold1[fg] : hold0[fg]));
            if (kv && !kn) assert (h_rx_head[16*fg +: 16] == kd);
            if (e_pop[fg]) assert (e_rx_count[3*fg +: 3] != 3'd0 && levels[16*fg + 8 +: 8] != 8'hFF);
          end else begin
            assert (e_pop[fg] == h_pop[fg] && hn[fg] == 2'd0 && !rx1 && !rx2);
            assert (h_rx_head[16*fg +: 16] == e_rx_head[16*fg +: 16]);
          end
        end
      end

      always @(posedge clk) begin
        if (f_past_valid && $past(rst_n) && rst_n) begin
          if ($past(restart[fg])) begin
            assert (levels[16*fg +: 16] == 16'd0 && hn[fg] == 2'd0);
          end else begin
            // the write pointers count accepted words only
            assert (tx_wr[fg] == twq
                    + {7'd0, $past(h_push[fg] && cfg_tx[fg] && !e_drop[fg])});
            assert (rx_wr[fg] == rwq + {7'd0, $past(cfg_rx[fg] && e_pop[fg])});
            assert (rx_rd[fg] == $past(rx_rd[fg]) + {7'd0, $past(cfg_rx[fg] && h_pop[fg] && h_rx_avail[fg])});
            if ($past(seek[fg])) assert (tx_rd[fg] == $past(seek_addr[8*fg +: 8]));
          end
          // an accepted word is in the memory one cycle after its strobe
          if ($past(h_push[fg] && cfg_tx[fg] && !e_drop[fg])) begin
            assert (m_wen && m_addr == {E, 1'b0, twq[7:2]});
            assert (m_bm == (4'b1000 >> twq[1:0]));
            assert (m_din == {4{$past(h_push_data)}});
          end
          // a drained word is written at the old write pointer
          if ($past(cfg_rx[fg] && e_pop[fg]) && {E, 1'b1, rwq} == f_a)
            assert (f_m == $past(e_rx_head[16*fg +: 16]));
        end
      end
      // delivered RX words come out in write order: rx_rd steps by one per pop
      // (above) and the head is the memory content at rx_rd.
    end
  endgenerate

  // ---------------------------------------------------------------- content is not lost
  // Between its write and its delivery no stream write touches the word: a
  // stream writes only at its write pointer, which never reaches a live word.
  always @* begin
    if (f_past_valid && rst_n && m_wen && !sl_v && f_hit && m_bm[2'd3 - f_a[1:0]]) begin
      assert (f_a[8]);
      assert (f_a[7:0] - rx_rd[f_a[9]] >= levels[{f_a[9], 1'b1, 3'd0} +: 8]);
    end
  end

  // ---------------------------------------------------------------- reachability
  always @* begin
    if (rst_n) begin
      cover (e_push[1] && cfg_tx[1]);
      cover (hn[0] == 2'd2 && hn[1] == 2'd2);
      cover (r1_v && r2_v && want_drain == 2'b11);
      cover (r2_v && r2_tx && seek[r2_e]);
      cover (h_pop[0] && cfg_rx[0] && hn[0] == 2'd1 && rx_in[0] && rx_wr[0] == 8'd3);
    end
  end

// Formal properties of the SPI host interface, included at the end of tre_host
// under `ifdef FORMAL. CSN, SCK and MOSI are free, so the host may do anything:
// glitch SCK, abort a transaction, send unknown commands. A reference
// deserializer written independently of the RTL recovers the bytes and their
// position in the transaction.
//
// Checked:
//   - Every received byte equals the 8 MOSI bits sampled on SCK rises since the
//     byte boundary, and bytes never cross a CSN deassertion.
//   - Every strobe (control, register write, flag clear, push, pop, IMEM
//     write) is a one-cycle pulse on a completed byte, targets one engine, and
//     belongs to its command: push only in 0x1e, pop only in 0x2e after the
//     low byte of a word, IMEM write only in 0x3e after the eighth byte of a
//     row, register writes only in 0x02, run/restart only in 0x04.
//   - Strobes carry the bytes of the transaction: push data and register write
//     data are the two bytes of the word, an IMEM row is the last eight bytes,
//     and write addresses auto-increment from the address byte.
//   - Reads and every other command leave the configuration unchanged; only
//     the second byte of a 0x02 word changes it. IMEM writes never reach a
//     running engine. MISO is low while CSN is high.

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @* if (!f_past_valid) assume (!rst_n);

  // ---------------------------------------------------------------- reference deserializer
  reg        f_sck;             // previous SCK
  reg [2:0]  f_cnt;             // SCK rises in the current byte
  reg [6:0]  f_sr;
  reg        f_new;             // a byte completed last cycle (aligned with byte_v)
  reg [7:0]  f_b1, f_b0;        // last byte and the one before
  reg [63:0] f_hist;            // last eight bytes
  reg [7:0]  f_cmd, f_abyte;    // first and second byte of the transaction
  reg [11:0] f_idx;             // bytes handled so far (wraps at a multiple of 512)
  reg        f_got;             // the command byte has been handled
  reg        f_far;             // more than 15 bytes handled (f_idx may have wrapped)
  wire f_rise = !csn && sck && !f_sck;
  wire [7:0] f_byte = {f_sr, mosi};
  wire [11:0] f_c = f_idx;      // index of the byte being handled when f_new

  always @(posedge clk) begin
    if (!rst_n) begin
      f_sck <= 1'b0; f_cnt <= 3'd0; f_sr <= 7'd0; f_new <= 1'b0; f_idx <= 12'd0; f_got <= 1'b0; f_far <= 1'b0;
      f_b1 <= 8'd0; f_b0 <= 8'd0;
    end else begin
      f_sck <= sck;
      if (csn) begin
        f_cnt <= 3'd0; f_new <= 1'b0; f_idx <= 12'd0; f_got <= 1'b0; f_far <= 1'b0;
      end else begin
        f_new <= f_rise && f_cnt == 3'd7;
        if (f_rise) begin
          f_sr <= f_byte[6:0];
          f_cnt <= f_cnt + 3'd1;
          if (f_cnt == 3'd7) begin
            f_b1 <= f_byte;
            f_b0 <= f_b1;
            f_hist <= {f_hist[55:0], f_byte};
          end
        end
        if (f_new) begin
          f_idx <= f_idx + 12'd1;
          f_got <= 1'b1;
          if (f_idx == 12'd15) f_far <= 1'b1;
          if (!f_got) f_cmd <= f_b1;
          if (f_got && !f_far && f_idx == 12'd1) f_abyte <= f_b1;
        end
      end
    end
  end

  // ---------------------------------------------------------------- deserializer
  always @* begin
    if (f_past_valid && rst_n) begin
      assert (sck_q == f_sck);
      if (!csn) begin
        assert (bitcnt == f_cnt);
      end
      assert (rx_sr == f_sr);
      assert (byte_v == f_new);
      if (byte_v) assert (bq == f_b1);
      assert (got_cmd == f_got);
      assert (f_got == (f_idx != 12'd0 || f_far));
      if (!f_got) assert (!f_far);
      if (!f_far) assert (f_idx <= 12'd15);
      if (got_cmd) assert (cmd == f_cmd);
      if (csn) assert (!miso);
    end
  end

  // ---------------------------------------------------------------- command state
  // Invariants tying the command state machine to the byte position; they make
  // the properties below provable by induction.
  wire [11:0] f_ra = f_idx - 12'd2;                       // row bytes handled (0x3e)
  wire [55:0] f_prev7 = f_new ? f_hist[63:8] : f_hist[55:0];
  wire [55:0] f_rmask = ~(56'hFFFFFFFFFFFFFF << {f_ra[2:0], 3'd0});
  always @* begin
    if (f_past_valid && rst_n && !got_cmd)
      assert (!got_addr && ph == 3'd0 && !need_peek && !pend_pop && !rd_pend && !rd_pend2
              && !bm_rd && !bm_sel && !bm_ld);
    if (f_past_valid && rst_n && got_cmd) begin
      if (cmd == 8'h02 || cmd[7:4] == 4'h3 || cmd[7:1] == 7'h20) assert (got_addr == (f_far || f_idx >= 12'd2));
      if (cmd == 8'h02 && got_addr) begin
        assert (ph[2:1] == 2'd0 && ph[0] == f_idx[0]);
        assert (addr == f_abyte + f_idx[8:1] - 8'd1);
        if (ph[0]) assert (data_hi == (f_new ? f_b0 : f_b1));
      end
      if (cmd[7:4] == 4'h1 && !cmd[1]) begin
        assert (ph[2:1] == 2'd0 && ph[0] == !f_idx[0]);
        if (ph[0]) assert (data_hi == (f_new ? f_b0 : f_b1));
      end
      if (cmd[7:4] == 4'h2 && !cmd[1]) assert (ph == (f_idx[0] ? 3'd1 : 3'd2));
      if (cmd == 8'h04) assert (ph == ((f_far || f_idx >= 12'd3) ? 3'd2 : f_idx[2:0] - 3'd1));
      if (((cmd[7:4] == 4'h3 && !cmd[1]) || cmd[7:1] == 7'h20) && got_addr) begin
        assert (ph == f_ra[2:0]);
        assert (addr == f_abyte + f_ra[10:3]);
        if (cmd != 8'h41) assert (((row_sr ^ f_prev7) & f_rmask) == 56'd0);
      end
      // buffer reads: only in 0x41, once the row address is known
      if (bm_rd || bm_sel || bm_ld) assert (cmd == 8'h41 && got_addr);
    end
  end

  // ---------------------------------------------------------------- strobes
  wire f_any = ctrl_we | (|reg_we) | (|flag_clr) | (|push) | (|pop) | (|imem_we) | bmem_we;
  always @* begin
    if (f_past_valid && rst_n) begin
      if (f_any) assert (byte_v && got_cmd);
      assert ($onehot0({ctrl_we, |reg_we, |push, |pop, |imem_we, bmem_we}));
      assert ($onehot0(reg_we) && $onehot0(push) && $onehot0(pop) && $onehot0(imem_we));
      if (ctrl_we) assert (cmd == 8'h04 && f_c == 12'd2);
      if (|reg_we || |flag_clr) assert (cmd == 8'h02 && (f_far || f_c >= 12'd3) && f_c[0]);
      if (|push) assert (cmd[7:4] == 4'h1 && !cmd[1] && push[cmd[0]] && (f_far || f_c >= 12'd2) && f_c[0] == 1'b0);
      if (|pop)  assert (cmd[7:4] == 4'h2 && !cmd[1] && pop[cmd[0]] && (f_far || f_c >= 12'd2) && f_c[0] == 1'b0);
      if (|imem_we) begin
        assert (cmd[7:4] == 4'h3 && !cmd[1] && imem_we[cmd[0]] && !enabled[cmd[0]]);
        assert ((f_far || f_c >= 12'd9) && f_c[2:0] == 3'd1);
        assert (imem_wdata == f_hist);
        assert (imem_waddr == f_abyte + f_c[10:3] - 8'd1);
      end
      if (bmem_we) begin
        assert (cmd == 8'h40 && (f_far || f_c >= 12'd9) && f_c[2:0] == 3'd1);
        assert (imem_wdata == f_hist);
        assert (imem_waddr == f_abyte + f_c[10:3] - 8'd1);
      end
      assert (!(bmem_we && bmem_re));
      // data carried by the strobes
      if (|push) assert (push_data == {f_b0, f_b1});
      if (|reg_we) assert (reg_wdata == {f_b0, f_b1});
      // write addresses: word k of a 0x02 transaction goes to address byte + k
      if (byte_v && cmd == 8'h02 && (f_far || f_c >= 12'd3) && f_c[0]) begin
        assert (addr == f_abyte + f_c[8:1] - 8'd1);
        if (|reg_we) assert (addr == 8'h35 + {reg_we[1], 5'd0} + {5'd0, reg_idx});
      end
    end
  end

  // one-cycle pulses
  always @(posedge clk) begin
    if (f_past_valid && $past(rst_n) && rst_n && $past(f_any)) assert (!f_any);
  end

  // ---------------------------------------------------------------- configuration only via 0x02
  // Every configuration register is checked on its own: $stable over one wide
  // concatenation of memory reads was found to be vacuous (a mutation that
  // writes the entry register on a read passed it).
  reg f_cfg_wr = 1'b0, f_rst_q = 1'b0;     // a 0x02 data byte completed last cycle; previous rst_n
  always @(posedge clk) begin
    f_cfg_wr <= byte_v && !csn && cmd == 8'h02 && got_addr && ph[0];
    f_rst_q <= rst_n;
  end
  wire f_chk = f_past_valid && f_rst_q && rst_n && !f_cfg_wr;
  genvar f_g;
  generate
    for (f_g = 0; f_g < 2; f_g = f_g + 1) begin : f_cfg_eng
      always @(posedge clk) if (f_chk) begin
        assert ($stable(entry[f_g]));  assert ($stable(shiftc[f_g])); assert ($stable(trapc[f_g]));
        assert ($stable(resyncc[f_g])); assert ($stable(crcc[f_g]));  assert ($stable(polyc[f_g]));
        assert ($stable(resc[f_g]));   assert ($stable(irqc[f_g]));
        assert ($stable(bufc[f_g]));  assert ($stable(crcw1[f_g]));
        assert ($stable(polyc1[f_g])); assert ($stable(resc1[f_g]));
      end
    end
    for (f_g = 0; f_g < 8; f_g = f_g + 1) begin : f_cfg_lut
      always @(posedge clk) if (f_chk) assert ($stable(lutc[f_g]));
    end
    for (f_g = 0; f_g < 16; f_g = f_g + 1) begin : f_cfg_vpin
      always @(posedge clk) if (f_chk) assert ($stable(vpinc[f_g]));
    end
    for (f_g = 0; f_g < 15; f_g = f_g + 1) begin : f_cfg_osel
      always @(posedge clk) if (f_chk) assert ($stable(osel[f_g]));
    end
  endgenerate

  // ---------------------------------------------------------------- reachability
  always @* begin
    if (rst_n) begin
      cover (|push);
      cover (|pop);
      cover (ctrl_we);
      cover (reg_we[1]);
      cover (bm_ld);
    end
  end
  always @(posedge clk) if (f_past_valid && $past(rst_n) && rst_n) cover ($changed(entry[1]));

  // ---------------------------------------------------------------- strobe data
  // The execute stage uses a strobe one cycle late (project.v), so what a strobe
  // carries, except the register index, must still be there one cycle later.
  always @(posedge clk) begin
    if (f_past_valid && $past(rst_n) && rst_n) begin
      if ($past(|reg_we)) assert (reg_wdata == $past(reg_wdata));
      if ($past(|push)) assert (push_data == $past(push_data));
      if ($past(bmem_re) && !csn && !$past(csn)) assert (bmem_raddr == $past(bmem_raddr) && bmem_rword == $past(bmem_rword));
    end
  end

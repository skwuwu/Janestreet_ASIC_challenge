`default_nettype none

// One Transition-Row Engine (docs/arch/isa.md). The next-state block follows
// the operation order of the golden model (sw/asm/model.py, Engine.step), so
// same-row interactions resolve identically.
//
// Two stages. In cycle t the decide stage takes row t from the instruction SRAM,
// evaluates the predicates, picks the next PC and sets the pins. In cycle t+1
// the execute stage applies the timer, datapath and FIFO effects of row t, and
// hands the predicates of the resulting state straight to the decide stage,
// which is looking at row t+1. A row therefore still sees every effect of the
// row before it, and a branch costs no cycle; only the registers of the execute
// stage hold their values one cycle later than the golden model does.
// Host strobes other than ctrl_* reach the execute stage and arrive one cycle
// late for the same reason (project.v). formal/equiv.sby proves this against
// the single-cycle engine in formal/ref.
module tre_engine (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        ctrl_we,
    input  wire        ctrl_run,
    input  wire        ctrl_restart,

    input  wire [7:0]  cfg_entry,
    input  wire [15:0] cfg_shift,
    input  wire [15:0] cfg_trap,
    input  wire [15:0] cfg_resync,
    input  wire [63:0] cfg_lut,
    input  wire [71:0] cfg_vpin,
    input  wire [15:0] cfg_crc,
    input  wire [15:0] cfg_poly,
    input  wire [15:0] cfg_res,
    input  wire [4:0]  cfg_crcw1,     // CRC bank 1: width, polynomial, residue
    input  wire [15:0] cfg_poly1,
    input  wire [15:0] cfg_res1,
    input  wire [15:0] cfg_tmo,       // timeout, unit 256 cycles, 0 = off

    input  wire [23:0] pads,
    input  wire [3:0]  sig_n,         // SIG including this cycle's set and clear
    output reg  [3:0]  sig_set,
    output reg  [3:0]  sig_clr,

    // host strobes, one cycle after the host interface issued them
    input  wire        h_reg_we,
    input  wire [2:0]  h_reg_idx,
    input  wire [15:0] h_reg_wdata,
    input  wire [7:0]  h_flag_clr,
    input  wire        h_push,
    input  wire        h_drop,
    input  wire [15:0] h_push_data,
    input  wire        h_pop,
    output wire [15:0] h_rx_head,
    output reg         seek,          // SEEK executed last cycle: move the TX ring
    output reg  [7:0]  seek_addr,

    output wire [7:0]  imem_addr,
    input  wire [63:0] row,

    output reg         enabled,
    output reg  [7:0]  pc,
    output wire [2:0]  tx_count,
    output wire [2:0]  rx_count,
    output wire [7:0]  flags_out,
    output reg  [95:0] regs,
    output reg  [7:0]  out,
    output reg  [7:0]  oe
`ifdef FORMAL_EQ
    , output wire [215:0] eq_state, output wire [127:0] eq_fifo, output wire [65:0] eq_decide,
      output wire [205:0] eq_cfg, output wire [55:0] eq_in,
      output wire [4:0] eq_wd
`endif
);

  // ------------------------------------------------------------ config
  wire [4:0] out_bits = cfg_shift[4:0];
  wire       out_msb  = cfg_shift[5];
  wire       fill     = cfg_shift[6];
  wire       autopull_en = cfg_shift[7];
  wire [4:0] in_bits  = cfg_shift[12:8];
  wire       in_msb   = cfg_shift[13];
  wire       autopush_en = cfg_shift[14];
  wire [5:0] trap_pred = cfg_trap[5:0];
  wire       trap_en   = cfg_trap[6];
  wire [7:0] trap_vec  = cfg_trap[15:8];
  wire [5:0] resync_pred = cfg_resync[5:0];
  wire       resync_en   = cfg_resync[6];
  wire       wd_en       = cfg_resync[7];
  wire       lanes4      = cfg_resync[8];  // pins of a wide shift: 0 = 2, 1 = 4
  wire [4:0] lanes       = lanes4 ? 5'd4 : 5'd2;
  wire [4:0] crc_w    = cfg_crc[4:0];
  wire [1:0] crc_src  = cfg_crc[6:5];
  wire       rl_src_out = cfg_crc[7];
  wire       rl_equal   = cfg_crc[8];
  wire [3:0] rl_len   = cfg_crc[12:9];

  function [15:0] mask16(input [4:0] n);
    mask16 = (n >= 5'd16) ? 16'hFFFF : ((16'h0001 << n) - 16'h0001);
  endfunction

  // All inputs are arguments: a function that reads module signals is not
  // re-evaluated in simulation when only those signals change.
  function [15:0] crc_step(input [15:0] c, input x, input [3:0] msb, input [15:0] m,
                           input [15:0] poly_m);
    reg [15:0] t;
    begin
      t = (c << 1) & m;
      crc_step = (x ^ c[msb]) ? (t ^ poly_m) : t;
    end
  endfunction

  // Values derived from the configuration, registered. Configuration changes
  // only while the engine is stopped, so the one-cycle lag is invisible, and
  // the execute paths start at these flops instead of at subtractors, mask
  // decoders and the high-fanout configuration registers.
  reg [4:0]  out_bits_q, in_bits_q, ob_m1, ib_m1, ob_mw, ib_mw;    // bits, bits-1, bits-lanes
  reg [15:0] m_out, m_in, ins_in, ins_w;
  // CRC parameters of both banks; `bank` selects the one in use.
  reg        bank;
  reg [4:0]  cw_m1_b [0:1];
  reg [15:0] m_crc_b [0:1];
  reg [15:0] poly_b  [0:1];
  reg [15:0] res_b   [0:1];
  wire [4:0]  cw_m1  = cw_m1_b[bank];
  wire [15:0] m_crc  = m_crc_b[bank];
  wire [15:0] poly_m = poly_b[bank];
  always @(posedge clk) begin
    out_bits_q <= out_bits;
    in_bits_q  <= in_bits;
    ob_m1  <= out_bits - 5'd1;
    ib_m1  <= in_bits - 5'd1;
    ob_mw  <= out_bits - lanes;
    ib_mw  <= in_bits - lanes;
    cw_m1_b[0] <= crc_w - 5'd1;
    cw_m1_b[1] <= cfg_crcw1 - 5'd1;
    m_out  <= mask16(out_bits);
    m_in   <= mask16(in_bits);
    m_crc_b[0] <= mask16(crc_w);
    m_crc_b[1] <= mask16(cfg_crcw1);
    ins_in <= 16'h0001 << (in_bits - 5'd1);
    ins_w  <= 16'h0001 << (in_bits - lanes);
    poly_b[0] <= cfg_poly & mask16(crc_w);
    poly_b[1] <= cfg_poly1 & mask16(cfg_crcw1);
    res_b[0]  <= cfg_res & mask16(crc_w);
    res_b[1]  <= cfg_res1 & mask16(cfg_crcw1);
  end

  // ------------------------------------------------------------ state
  reg        fetching;
  reg [15:0] tc;
  reg [1:0]  psel;
  reg        t_run;
  reg [15:0] osr, isr, crc;
  reg [4:0]  oc, ic;
  reg        acc_on, rlb, z, trap_armed;
  reg [3:0]  rl;
  reg [3:0]  flags;
  reg        txu, rxo, hfull;
  // Timeout: tmo rises cfg_tmo * 256 cycles after a restart or the last KICK.
  // With wd_en, a second period without KICK halts the engine and releases its
  // pins; wdf keeps it from running again until a restart (or a flag clear).
  reg [7:0]  wt_pre;
  reg [15:0] wt_cnt;
  reg        wt_on, wt_last, wt_pz;        // cfg_tmo != 0, wt_cnt == 1, wt_pre == 0
  reg        tmo, wdf;
  // Wide mode: shifts move `lanes` bits. It belongs to the decide stage, like the
  // trap enable, so the next row needs no forwarding; wide_q goes with the row in
  // the execute stage.
  reg        wide, wide_q;
  wire       w2 = wide_q && !lanes4;
  wire       w4 = wide_q && lanes4;

  reg [15:0] txf [0:3];
  reg [15:0] rxf [0:3];
  reg [1:0]  tx_rd, rx_rd;
  reg [2:0]  tx_n, rx_n;

  assign tx_count  = tx_n;
  assign rx_count  = rx_n;
  assign h_rx_head = rxf[rx_rd];
  assign flags_out = {wdf, hfull, rxo, txu, flags};

  wire [15:0] tx_head = txf[tx_rd];
  wire        txe = (tx_n == 3'd0);
  wire        rxf_full = (rx_n == 3'd4);

  // ------------------------------------------------------------ inputs
  wire [7:0] lv, prev;
  tre_input u_in (
      .clk(clk), .rst_n(rst_n), .cfg_vpin(cfg_vpin), .pads(pads), .lv(lv), .prev(prev)
`ifdef FORMAL_EQ
      , .eq_in(eq_in)
`endif
  );

  // ------------------------------------------------------------ predicates
  // Of the state the execute stage writes at the end of this cycle (n_*), so the
  // row in the decide stage sees the row before it. Pin levels and edges belong
  // to the decide stage and come from its own registers.
  wire [2:0]  tx_nn, rx_nn;                // next FIFO levels
  reg         tc_zero, z_now;              // n_tc == 0 and n_z, without the subtractor
  wire [4:0]  cw_m1_n = cw_m1_b[n_bank];
  wire        tick   = n_trun && tc_zero;
  wire        s_bit  = out_msb ? n_osr[ob_m1[3:0]] : n_osr[0];
  wire        i_bit  = in_msb ? n_isr[0] : n_isr[ib_m1[3:0]];
  wire        a_bit  = n_crc[cw_m1_n[3:0]];
  wire [47:0] pbase = {
      lv ^ prev,                 // 0x28 edge
      ~lv & prev,                // 0x20 fall
      lv & ~prev,                // 0x18 rise
      lv,                        // 0x10 level
      sig_n,                     // 0x0C
      a_bit, z_now, (rx_nn == 3'd4), (tx_nn == 3'd0),              // 0x0B..0x08
      (n_ic == (wide ? ib_mw : ib_m1)), (n_ic == in_bits_q), (n_oc == (wide ? ob_mw : ob_m1)), (n_oc == out_bits_q),
      i_bit, s_bit, tick, 1'b1   // 0x03..0x00
  };
  reg  [3:0]  lut_out, lw;
  reg  [1:0]  li;
  integer n, wp;
  always @* begin
    lw = 4'd0;
    li = 2'd0;
    for (n = 0; n < 4; n = n + 1) begin
      lw = cfg_lut[16*n + 12 +: 4];
      li = {pbase[cfg_lut[16*n +: 6]], pbase[cfg_lut[16*n + 6 +: 6]]};
      lut_out[n] = lw[li];
    end
  end
  wire        crcm = ((n_crc & m_crc_b[n_bank]) == res_b[n_bank]);
  wire        run_p = (n_rl >= rl_len);
  wire [63:0] P = {9'd0, n_tmo, run_p, crcm, lut_out, pbase};

  // ------------------------------------------------------------ row fields
  // decide stage
  wire [7:0] f_tgt    = row[7:0];
  wire [5:0] f_bpred  = row[13:8];
  wire       f_binv   = row[14];
  wire [2:0] f_pbsrc  = row[30:28];
  wire       f_pbtgt  = row[31];
  wire [2:0] f_pbpin  = row[34:32];
  wire [2:0] f_pasrc  = row[37:35];
  wire       f_patgt  = row[38];
  wire [2:0] f_papin  = row[41:39];
  wire [5:0] f_wpred  = row[47:42];
  wire       f_winv   = row[48];
  // execute stage: the row of the last cycle and what was decided about it
  reg        enabled_q, executed, resync_q;
  reg [7:0]  lv_q;
  reg [2:0]  f_b, f_a, f_tmr;
  reg [3:0]  f_op;
  reg [7:0]  f_imm;
  reg        f_is;
  reg [8:0]  f_neg;               // what DEC/ADD subtracts: 1, or minus the immediate
  wire [15:0] neg16 = {{7{f_neg[8]}}, f_neg};

  localparam OP_SHO = 4'd1, OP_SHI = 4'd2, OP_SHX = 4'd3, OP_PULL = 4'd4, OP_PUSH = 4'd5,
             OP_MOV = 4'd6, OP_XOR = 4'd7, OP_AND = 4'd8, OP_DEC = 4'd9, OP_MATCH = 4'd10,
             OP_CLR = 4'd11, OP_ACC = 4'd12, OP_FLAG = 4'd13, OP_SIG = 4'd14, OP_CTL = 4'd15;

  // ------------------------------------------------------------ timeout
  // Row t is in the execute stage while halt is up, row t+1 in the decide stage;
  // that row is dropped and the pins are released instead.
  reg         restart_q;                   // the execute stage restarts one cycle later
  wire        kick   = executed && f_op == OP_CTL && f_a == 3'd6;
  wire        wt_hit = enabled_q && wt_on && wt_last && wt_pz && !kick;
  wire        n_tmo  = !kick && (tmo || wt_hit);
  wire        halt   = wt_hit && tmo && wd_en && !restart_q;

  // ------------------------------------------------------------ next state
  reg        n_wide, n_fetching, n_trun, n_bank, n_accon, n_rlb, n_z, n_trap, n_txu, n_rxo;
  reg [7:0]  n_pc, n_out, n_oe;
  reg [15:0] n_tc, n_osr, n_isr, n_crc;
  reg [1:0]  n_psel;
  reg [4:0]  n_oc, n_ic;
  reg [3:0]  n_rl, n_flags;
  reg [95:0] n_r;
  reg        tx_pop, rx_push, autopull, autopush, tx_flush;
  reg [15:0] rx_data, bval, res, cap, a_val;
  reg        sv, x;
  reg [3:0]  nib;
  wire [2:0] tmr_m1 = f_tmr - 3'd1;
  // the state the execute stage starts from
  wire       osr_bit = out_msb ? osr[ob_m1[3:0]] : osr[0];
  wire       osr_empty = (oc == out_bits_q);
  wire       isr_full  = (ic == in_bits_q);
  wire [4:0] step  = w4 ? 5'd4 : w2 ? 5'd2 : 5'd1;
  wire [15:0] ins_x = wide_q ? ins_w : ins_in;
  // The next `lanes` bits, for each pin of a group: MSB first, the highest pin
  // carries the first bit; LSB first, the lowest pin does.
  wire [15:0] osr_al = n_osr << (4'd15 - ob_m1[3:0]);
  wire [3:0]  lane = lanes4 ? (out_msb ? osr_al[15:12] : n_osr[3:0])
                            : {2{out_msb ? osr_al[15:14] : n_osr[1:0]}};

  function [15:0] load_osr_val(input [15:0] val, input [15:0] m, input f);
    load_osr_val = (val & m) | (f ? ~m : 16'h0000);
  endfunction

  function pin_val(input [2:0] src, input cur, input s, input a);
    case (src)
      3'd1: pin_val = 1'b0;
      3'd2: pin_val = 1'b1;
      3'd3: pin_val = ~cur;
      3'd4: pin_val = s;
      3'd5: pin_val = ~s;
      3'd6: pin_val = a;
      default: pin_val = ~a;
    endcase
  endfunction

  // ------------------------------------------------------------ decide stage
  wire d_trap = enabled && !fetching && trap_armed && trap_en && P[trap_pred];
  wire d_exec = enabled && !fetching && !d_trap && (P[f_wpred] ^ f_winv);

  always @* begin
    n_pc = pc; n_fetching = fetching; n_out = out; n_oe = oe; n_trap = trap_armed; n_wide = wide;
    sv = 1'b0;
    if (enabled && fetching) n_fetching = 1'b0;
    if (d_trap) begin
      n_trap = 1'b0;
      n_pc = trap_vec;
    end
    if (d_exec) begin
      n_pc = (P[f_bpred] ^ f_binv) ? f_tgt : pc + 8'd1;
      if (f_pasrc != 3'd0) begin
        sv = pin_val(f_pasrc, f_patgt ? oe[f_papin] : out[f_papin], s_bit, a_bit);
        if (f_patgt) n_oe[f_papin] = sv; else n_out[f_papin] = sv;
        // wide: slot A drives the whole pin group with out=S and oe=0/1
        if (wide && (f_patgt ? (f_pasrc == 3'd1 || f_pasrc == 3'd2) : f_pasrc == 3'd4))
          for (wp = 0; wp < 8; wp = wp + 1)
            if (wp[2] == f_papin[2] && (lanes4 || wp[1] == f_papin[1])) begin
              if (f_patgt) n_oe[wp] = f_pasrc[1]; else n_out[wp] = lane[wp[1:0]];
            end
      end
      if (f_pbsrc != 3'd0) begin
        sv = pin_val(f_pbsrc, f_pbtgt ? oe[f_pbpin] : out[f_pbpin], s_bit, a_bit);
        if (f_pbtgt) n_oe[f_pbpin] = sv; else n_out[f_pbpin] = sv;
      end
      // TRAP on/off and WIDE on/off belong to this stage
      if (row[24:21] == OP_CTL && row[20:19] == 2'b00) n_trap = row[18];
      if (row[24:21] == OP_CTL && row[20:19] == 2'b10) n_wide = row[18];
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      enabled_q <= 1'b0;
      executed  <= 1'b0;
    end else begin
      enabled_q <= enabled;
      executed  <= d_exec && !halt;
    end
    resync_q <= P[resync_pred];
    lv_q  <= lv;
    wide_q <= wide;
    f_b   <= row[17:15];
    f_a   <= row[20:18];
    f_op  <= row[24:21];
    f_tmr <= row[27:25];
    f_imm <= row[56:49];
    f_is  <= row[57];
    f_neg <= row[57] ? 9'd0 - {row[56], row[56:49]} : 9'd1;
  end

  // ------------------------------------------------------------ execute stage
  always @* begin
    n_tc = tc; n_psel = psel; n_trun = t_run;
    n_osr = osr; n_oc = oc; n_isr = isr; n_ic = ic; n_crc = crc; n_accon = acc_on; n_bank = bank;
    n_rl = rl; n_rlb = rlb; n_z = z; n_flags = flags;
    n_r = regs; n_txu = txu; n_rxo = rxo;
    tx_pop = 1'b0; rx_push = 1'b0; rx_data = 16'h0000;
    autopull = 1'b0; autopush = 1'b0; tx_flush = 1'b0; bval = 16'h0000; res = 16'h0000; cap = 16'h0000;
    a_val = 16'h0000; x = 1'b0; nib = 4'd0;
    sig_set = 4'd0; sig_clr = 4'd0;

    if (enabled_q) begin
      autopull = autopull_en && osr_empty && !txe;
      autopush = autopush_en && isr_full && !rxf_full;

      // timer
      if (executed && f_tmr != 3'd0) begin
        if (f_tmr <= 3'd4) begin
          n_psel = tmr_m1[1:0];
          n_tc = regs[16*tmr_m1[1:0] +: 16];
          n_trun = 1'b1;
        end else if (f_tmr == 3'd5) begin
          n_tc = regs[16*psel +: 16] >> 1;
        end else if (f_tmr == 3'd6) begin
          n_trun = 1'b0;
        end else begin
          cap = regs[16*psel +: 16] - tc;
          n_tc = regs[16*psel +: 16];
          n_r[80 +: 16] = cap;
        end
      end else if (t_run && resync_en && resync_q) begin
        n_tc = regs[16*psel +: 16] >> 1;
      end else if (t_run) begin
        n_tc = (tc == 16'd0) ? regs[16*psel +: 16] : tc - 16'd1;
      end

      if (executed && f_is) bval = {8'd0, f_imm};
      else if (f_b < 3'd6) bval = n_r[16*f_b +: 16];
      else if (f_b == 3'd6) bval = isr;
      else bval = osr;

      // shifts
      if (executed && (f_op == OP_SHO || f_op == OP_SHX) && !autopull) begin
        if (n_oc < out_bits_q) begin
          if (!wide_q && acc_on && (crc_src == 2'd2 || crc_src == 2'd1)) n_crc = crc_step(n_crc, osr_bit, cw_m1[3:0], m_crc, poly_m);
          if (!wide_q && rl_src_out) begin
            if (!rl_equal) n_rl = osr_bit ? ((n_rl == 4'd15) ? 4'd15 : n_rl + 4'd1) : 4'd0;
            else begin
              n_rl = (osr_bit == n_rlb) ? ((n_rl == 4'd15) ? 4'd15 : n_rl + 4'd1) : 4'd1;
              n_rlb = osr_bit;
            end
          end
          n_oc = n_oc + step;
        end
        if (out_msb) n_osr = w4 ? {n_osr[11:0], {4{fill}}} : w2 ? {n_osr[13:0], {2{fill}}} : {n_osr[14:0], fill};
        else n_osr = w4 ? {{4{fill}}, n_osr[15:4]} : w2 ? {{2{fill}}, n_osr[15:2]} : {fill, n_osr[15:1]};
      end
      if (executed && (f_op == OP_SHI || f_op == OP_SHX)) begin
        x = lv_q[f_a];
        nib = w4 ? (f_a[2] ? lv_q[7:4] : lv_q[3:0])
            : w2 ? {2'b00, lv_q[{f_a[2:1], 1'b1}], lv_q[{f_a[2:1], 1'b0}]} : {3'b000, x};
        if (isr_full) n_rxo = 1'b1;
        else begin
          if (in_msb) n_isr = ((w4 ? n_isr << 4 : w2 ? n_isr << 2 : n_isr << 1) | {12'd0, nib}) & m_in;
          else n_isr = ((w4 ? n_isr >> 4 : w2 ? n_isr >> 2 : n_isr >> 1)
                        | (nib[0] ? ins_x : 16'h0000) | (nib[1] ? ins_x << 1 : 16'h0000)
                        | (nib[2] ? ins_x << 2 : 16'h0000) | (nib[3] ? ins_x << 3 : 16'h0000)) & m_in;
          n_ic = n_ic + step;
          if (!wide_q && acc_on && (crc_src == 2'd2 || crc_src == 2'd0)) n_crc = crc_step(n_crc, x, cw_m1[3:0], m_crc, poly_m);
          if (!wide_q && !rl_src_out) begin
            if (!rl_equal) n_rl = x ? ((n_rl == 4'd15) ? 4'd15 : n_rl + 4'd1) : 4'd0;
            else begin
              n_rl = (x == n_rlb) ? ((n_rl == 4'd15) ? 4'd15 : n_rl + 4'd1) : 4'd1;
              n_rlb = x;
            end
          end
        end
      end
      if (executed && f_op == OP_PULL && !autopull) begin
        if (txe) n_txu = 1'b1;
        else begin
          n_osr = load_osr_val(tx_head, m_out, fill);
          n_oc = 5'd0;
          tx_pop = 1'b1;
        end
      end
      if (autopull) begin
        n_osr = load_osr_val(tx_head, m_out, fill);
        n_oc = 5'd0;
        tx_pop = 1'b1;
      end
      if (executed && f_op == OP_PUSH && !autopush) begin
        if (rxf_full) n_rxo = 1'b1;
        else begin
          rx_push = 1'b1;
          rx_data = in_msb ? n_isr : (n_isr >> (in_bits_q - n_ic));
        end
        n_isr = 16'h0000;
        n_ic = 5'd0;
      end
      if (autopush) begin
        rx_push = 1'b1;
        rx_data = n_isr;
        n_isr = 16'h0000;
        n_ic = 5'd0;
      end

      // register ops
      if (f_a < 3'd6) a_val = n_r[16*f_a +: 16];
      else if (f_a == 3'd6) a_val = n_isr;
      else a_val = n_osr;

      if (executed) begin
        case (f_op)
          OP_MOV: begin
            if (f_a < 3'd6) n_r[16*f_a +: 16] = bval;
            else if (f_a == 3'd6) begin n_isr = bval; n_ic = 5'd0; end
            else begin n_osr = load_osr_val(bval, m_out, fill); n_oc = 5'd0; end
          end
          OP_XOR, OP_AND, OP_DEC: begin
            if (f_op == OP_XOR) res = a_val ^ bval;
            else if (f_op == OP_AND) res = a_val & bval;
            else res = a_val - neg16;
            if (f_a < 3'd6) n_r[16*f_a +: 16] = res;
            else if (f_a == 3'd6) n_isr = res;
            else n_osr = res;
            n_z = (res == 16'h0000);
          end
          OP_MATCH: n_z = (((n_isr ^ n_r[16*f_a +: 16]) & bval) == 16'h0000);
          OP_CLR: begin
            if (f_a == 3'd7) begin n_osr = fill ? 16'hFFFF : 16'h0000; n_oc = out_bits_q; end
            else if (f_a == 3'd6) begin n_isr = 16'h0000; n_ic = 5'd0; end
            else n_r[16*f_a +: 16] = 16'h0000;
          end
          OP_ACC: begin
            case (f_a)
              3'd0: n_crc = 16'h0000;
              3'd1: n_crc = m_crc;
              3'd2: n_crc = n_crc ^ m_crc;
              3'd3: n_accon = 1'b1;
              3'd4: n_accon = 1'b0;
              3'd5: n_crc = (n_crc << 1) & m_crc;
              default: n_bank = f_a[0];
            endcase
          end
          OP_FLAG: n_flags[f_b[1:0]] = f_a[0];
          OP_SIG: if (f_a[0]) sig_set[f_b[1:0]] = 1'b1; else sig_clr[f_b[1:0]] = 1'b1;
          OP_CTL: begin
            if (f_a == 3'd2) begin
              if (!rl_equal) n_rl = 4'd0;
              else begin n_rl = 4'd1; n_rlb = ~n_rlb; end
            end else if (f_a == 3'd3) tx_flush = 1'b1;
          end
          default: ;
        endcase
      end
    end
  end

  // tc_zero and z_now are n_tc == 0 and n_z, computed from the operands: the
  // decide stage waits for them, and a 16-bit borrow chain would come first.
  function per_zero(input [95:0] r, input [1:0] s, input half);
    per_zero = (r[16*s + 1 +: 15] == 15'd0) && (half || !r[16*s]);
  endfunction

  always @* begin
    tc_zero = (tc == 16'd0);
    z_now = z;
    if (enabled_q) begin
      if (executed && f_tmr != 3'd0) begin
        if (f_tmr <= 3'd4) tc_zero = per_zero(regs, tmr_m1[1:0], 1'b0);
        else if (f_tmr == 3'd5) tc_zero = per_zero(regs, psel, 1'b1);
        else if (f_tmr == 3'd7) tc_zero = per_zero(regs, psel, 1'b0);
      end else if (t_run && resync_en && resync_q) tc_zero = per_zero(regs, psel, 1'b1);
      else if (t_run) tc_zero = (tc == 16'd0) ? per_zero(regs, psel, 1'b0) : (tc == 16'd1);
      if (executed) begin
        case (f_op)
          OP_XOR:   z_now = (a_val == bval);
          OP_AND:   z_now = ((a_val & bval) == 16'h0000);
          OP_DEC:   z_now = (a_val == neg16);
          OP_MATCH: z_now = n_z;
          default: ;
        endcase
      end
    end
  end

  // The IMEM read for the next cycle; while fetching, n_pc holds the entry.
  assign imem_addr = n_pc;

  // ------------------------------------------------------------ registers
  wire [2:0] tx_after_pop = tx_n - {2'd0, tx_pop};
  // SEEK empties the TX FIFO; a word that arrives in the same cycle is dropped.
  wire tx_room = (tx_after_pop != 3'd4);
  wire host_push_ok = h_push && tx_room && !tx_flush;
  wire host_pop_ok  = h_pop && (rx_n != 3'd0);
  wire restart = ctrl_we && ctrl_restart;
  assign tx_nn = tx_flush ? 3'd0 : tx_n - {2'd0, tx_pop} + {2'd0, host_push_ok};
  assign rx_nn = rx_n + {2'd0, rx_push} - {2'd0, host_pop_ok};
  always @(posedge clk) restart_q <= rst_n && restart;

  always @(posedge clk) begin
    if (!rst_n) begin
      enabled <= 1'b0;
      regs <= 96'd0;
    end else begin
      if (ctrl_we) enabled <= ctrl_run && (ctrl_restart || !(wdf || halt));
      else if (halt) enabled <= 1'b0;
      regs <= n_r;
      if (h_reg_we && h_reg_idx < 3'd6) regs[16*h_reg_idx +: 16] <= h_reg_wdata;
    end
  end

  always @(posedge clk) begin
    if (!rst_n || restart) begin
      pc <= cfg_entry;
      fetching <= 1'b1;
      out <= 8'd0;
      oe <= 8'd0;
      trap_armed <= 1'b0;
      wide <= 1'b0;
    end else if (halt) begin
      fetching <= 1'b1;
      out <= 8'd0;
      oe <= 8'd0;
    end else begin
      pc <= n_pc;
      fetching <= n_fetching;
      out <= n_out;
      oe <= n_oe;
      trap_armed <= n_trap;
      wide <= n_wide;
    end
  end

  always @(posedge clk) begin
    if (!rst_n || restart_q) begin
      tc <= 16'd0;
      psel <= 2'd0;
      t_run <= 1'b0;
      osr <= cfg_shift[6] ? 16'hFFFF : 16'h0000;
      oc <= cfg_shift[4:0];
      isr <= 16'd0;
      ic <= 5'd0;
      crc <= 16'd0;
      acc_on <= 1'b0;
      bank <= 1'b0;
      rl <= 4'd0;
      rlb <= 1'b0;
      z <= 1'b0;
      flags <= 4'd0;
      txu <= 1'b0;
      rxo <= 1'b0;
      hfull <= 1'b0;
      tmo <= 1'b0;
      wdf <= 1'b0;
      seek <= 1'b0;
      tx_rd <= 2'd0;
      tx_n <= 3'd0;
      rx_rd <= 2'd0;
      rx_n <= 3'd0;
    end else begin
      tc <= n_tc;
      psel <= n_psel;
      t_run <= n_trun;
      osr <= n_osr;
      oc <= n_oc;
      isr <= n_isr;
      ic <= n_ic;
      crc <= n_crc;
      acc_on <= n_accon;
      bank <= n_bank;
      rl <= n_rl;
      rlb <= n_rlb;
      z <= n_z;
      flags <= n_flags & ~h_flag_clr[3:0];
      txu <= n_txu & ~h_flag_clr[4];
      rxo <= n_rxo & ~h_flag_clr[5];
      tmo <= n_tmo;
      wdf <= (wdf | halt) & ~h_flag_clr[7];
      if (h_flag_clr[6]) hfull <= 1'b0;
      else if (h_drop || (h_push && !tx_room && !tx_flush)) hfull <= 1'b1;

      if (tx_pop) tx_rd <= tx_rd + 2'd1;
      if (host_push_ok) txf[tx_rd + tx_n[1:0]] <= h_push_data;
      tx_n <= tx_nn;
      seek <= tx_flush;

      if (rx_push) rxf[rx_rd + rx_n[1:0]] <= rx_data;
      if (host_pop_ok) rx_rd <= rx_rd + 2'd1;
      rx_n <= rx_nn;
    end
  end

  // wt_last lags wt_cnt by a cycle; wt_cnt settles 255 cycles before it is used.
  always @(posedge clk) begin
    wt_on   <= (cfg_tmo != 16'd0);
    wt_last <= (wt_cnt == 16'd1);
    if (!rst_n || restart_q) begin
      wt_pre <= 8'hFF;
      wt_pz  <= 1'b0;
      wt_cnt <= cfg_tmo;
    end else if (enabled_q) begin
      wt_pre <= (kick || wt_pz) ? 8'hFF : wt_pre - 8'd1;
      wt_pz  <= !kick && (wt_pre == 8'd1);
      if (kick || (wt_pz && wt_last)) wt_cnt <= cfg_tmo;
      else if (wt_pz) wt_cnt <= wt_cnt - 16'd1;
    end
  end

  always @(posedge clk) if (tx_flush) seek_addr <= bval[7:0];

`ifdef FORMAL_EQ
  // The execute-stage state for the equivalence proof (formal/equiv.sby).
  assign eq_state = {regs, tc, psel, t_run, osr, oc, isr, ic, crc, acc_on, bank, rl, rlb, z,
                     flags, txu, rxo, hfull, tx_rd, tx_n, rx_rd, rx_n, seek};
  assign eq_fifo = {txf[3], txf[2], txf[1], txf[0], rxf[3], rxf[2], rxf[1], rxf[0]};
  assign eq_wd = {tmo, wdf, wt_on, wide, wide_q};
  assign eq_decide = {trap_armed, fetching, P};
  assign eq_cfg = {out_bits_q, in_bits_q, ob_m1, ib_m1, m_out, m_in, ins_in,
                   cw_m1_b[1], cw_m1_b[0], m_crc_b[1], m_crc_b[0], poly_b[1], poly_b[0], res_b[1], res_b[0]};
`endif

`ifndef FORMAL_EQ
`ifdef FORMAL
  // Formal properties (formal/), not part of synthesis.
`include "tre_engine_props.vh"
`endif
`endif

endmodule

`default_nettype none

// FIFO extension behind the engine FIFOs (docs/arch/isa.md section 8.2), and
// the arbiter for the single port of the buffer memory. Each engine direction
// that is switched on gets a ring of up to 255 words in its own quarter of the
// memory (1024 words of 16 bits, word 0 of a row in its top bits):
//   {engine, rx, ptr[7:2]} = row, ptr[1:0] = word in the row.
// Switched off, the host strobes go straight to the engine FIFOs.
//
// One memory access per cycle, in this order: host write (slot), host row
// read, RX drains, TX refills, RX fetches. A read takes three cycles: the
// access, the word select into r2_data, and the push into the engine FIFO or
// the load of the host's head registers. There are two of those because the
// host looks at the next word one cycle after it pops one.
module tre_buf (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [1:0]  restart,
    input  wire [1:0]  cfg_tx,
    input  wire [1:0]  cfg_rx,

    // host rows
    input  wire        bmem_ld,       // takes the row into the write slot, one cycle
    input  wire        bmem_we,       // before bmem_we writes it
    input  wire        bmem_re,
    input  wire [7:0]  bmem_raddr,
    input  wire [1:0]  bmem_rword,
    output wire [15:0] bmem_rdata,    // that word, in the cycle after bmem_re
    input  wire [7:0]  bmem_waddr,
    input  wire [63:0] bmem_wdata,

    // host words
    input  wire [1:0]  h_push,
    input  wire [15:0] h_push_data,
    input  wire [1:0]  h_pop,
    output wire [31:0] h_rx_head,
    output wire [1:0]  h_rx_avail,
    output wire [31:0] levels,        // per engine {rx, tx}
    output wire [1:0]  irq_rx,        // a word waits for the host
    output wire [1:0]  irq_tx,        // room: FIFO not full, or ring under half full

    // engine FIFO ports
    output wire [1:0]  e_push,
    output wire [31:0] e_push_data,
    output wire [1:0]  e_drop,        // host push into a full ring
    output wire [1:0]  e_pop,
    input  wire [31:0] e_rx_head,
    input  wire [5:0]  e_tx_count,
    input  wire [5:0]  e_rx_count,
    input  wire [1:0]  seek,
    input  wire [15:0] seek_addr,

    // memory port: read data is valid in the cycle after m_ren
    output wire        m_wen,
    output wire        m_ren,
    output wire [7:0]  m_addr,
    output wire [63:0] m_din,
    output wire [3:0]  m_bm,          // word write enables, [3] = word 0
    input  wire [63:0] m_dout
);

  // ------------------------------------------------------------ state
  reg [7:0]  tx_wr [0:1];
  reg [7:0]  tx_rd [0:1];
  reg [7:0]  rx_wr [0:1];
  reg [7:0]  rx_rd [0:1];
  reg [15:0] hold0 [0:1];             // the first words of the RX ring, ready for
  reg [15:0] hold1 [0:1];             // the host; hn = how many (0-2)
  reg [1:0]  hn    [0:1];

  // host write slot: bmem_we or an accepted push is written in the next cycle
  reg        sl_v;
  reg [7:0]  sl_addr;
  reg [63:0] sl_data;
  reg [3:0]  sl_bm;

  // stream reads in flight: r1 = memory output valid, r2 = word selected
  reg        r1_v, r1_tx, r1_e, r2_v, r2_tx, r2_e;
  reg [1:0]  r1_w;
  reg [15:0] r2_data;

  // ------------------------------------------------------------ requests
  wire [1:0] tx_busy, rx_busy, tx_kill, rx_kill, tx_full, rx_full;
  wire [1:0] want_drain, want_refill, want_fetch;
  wire [1:0] do_drain, do_refill, do_fetch;
  genvar g;
  generate
    for (g = 0; g < 2; g = g + 1) begin : g_e
      wire [7:0] tx_lvl = tx_wr[g] - tx_rd[g];
      wire [7:0] rx_lvl = rx_wr[g] - rx_rd[g];
      wire [2:0] tc = e_tx_count[3*g +: 3];
      wire [2:0] rc = e_rx_count[3*g +: 3];
      assign levels[16*g +: 16] = {rx_lvl, tx_lvl};
      assign tx_full[g] = (tx_lvl == 8'hFF);
      assign rx_full[g] = (rx_lvl == 8'hFF);
      assign tx_busy[g] = (r1_v && r1_tx && r1_e == g) || (r2_v && r2_tx && r2_e == g);
      assign rx_busy[g] = (r1_v && !r1_tx && r1_e == g) || (r2_v && !r2_tx && r2_e == g);
      assign tx_kill[g] = restart[g] || seek[g];
      assign rx_kill[g] = restart[g];
      assign want_drain[g]  = cfg_rx[g] && rc != 3'd0 && !rx_full[g];
      assign want_refill[g] = cfg_tx[g] && tc != 3'd4 && tx_lvl != 8'd0 && !tx_busy[g];
      assign want_fetch[g]  = cfg_rx[g] && rx_lvl > {6'd0, hn[g]} && !hn[g][1] && !rx_busy[g];

      assign e_push[g] = cfg_tx[g] ? (r2_v && r2_tx && r2_e == g && !tx_kill[g]) : h_push[g];
      assign e_push_data[16*g +: 16] = cfg_tx[g] ? r2_data : h_push_data;
      assign e_drop[g] = cfg_tx[g] && h_push[g] && tx_full[g];
      assign e_pop[g]  = cfg_rx[g] ? do_drain[g] : h_pop[g];
      assign h_rx_head[16*g +: 16] = cfg_rx[g] ? hold0[g] : e_rx_head[16*g +: 16];
      assign h_rx_avail[g] = cfg_rx[g] ? (hn[g] != 2'd0) : (rc != 3'd0);
      assign irq_rx[g] = h_rx_avail[g];
      assign irq_tx[g] = cfg_tx[g] ? !tx_lvl[7] : (tc != 3'd4);
    end
  endgenerate

  // ------------------------------------------------------------ arbiter
  wire       host = sl_v || bmem_re;
  assign do_drain[0]  = !host && want_drain[0];
  assign do_drain[1]  = !host && want_drain[1] && !want_drain[0];
  wire       idle1 = !host && want_drain == 2'd0;
  assign do_refill[0] = idle1 && want_refill[0];
  assign do_refill[1] = idle1 && want_refill[1] && !want_refill[0];
  wire       idle2 = idle1 && want_refill == 2'd0;
  assign do_fetch[0]  = idle2 && want_fetch[0];
  assign do_fetch[1]  = idle2 && want_fetch[1] && !want_fetch[0];

  wire       s_read = (|do_refill) || (|do_fetch);
  wire       s_e  = do_drain[1] || do_refill[1] || do_fetch[1];
  wire       s_rx = !(|do_refill);
  wire [7:0] s_ptr = (|do_drain) ? rx_wr[s_e] : (|do_refill) ? tx_rd[s_e] : rx_rd[s_e] + {6'd0, hn[s_e]};

  assign m_wen  = sl_v || (|do_drain);
  assign m_ren  = !sl_v && (bmem_re || s_read);
  assign m_addr = sl_v ? sl_addr : bmem_re ? bmem_raddr : {s_e, s_rx, s_ptr[7:2]};
  assign m_din  = sl_v ? sl_data : {4{e_rx_head[16*s_e +: 16]}};
  assign m_bm   = sl_v ? sl_bm : (4'b1000 >> s_ptr[1:0]);

  // ------------------------------------------------------------ registers
  wire [1:0] rx_out = h_pop & cfg_rx & {hn[1] != 2'd0, hn[0] != 2'd0};
  wire [1:0] rx_in  = {2{r2_v && !r2_tx}} & {r2_e, !r2_e};
  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      sl_v <= 1'b0;
      r1_v <= 1'b0;
      r2_v <= 1'b0;
      for (i = 0; i < 2; i = i + 1) begin
        tx_wr[i] <= 8'd0; tx_rd[i] <= 8'd0; rx_wr[i] <= 8'd0; rx_rd[i] <= 8'd0;
        hn[i] <= 2'd0;
      end
    end else begin
      sl_v <= bmem_we || (|(h_push & cfg_tx & ~tx_full));
      r1_v <= s_read && !(s_rx ? rx_kill[s_e] : tx_kill[s_e]);
      r2_v <= r1_v && !(r1_tx ? tx_kill[r1_e] : rx_kill[r1_e]);
      for (i = 0; i < 2; i = i + 1) begin
        if (h_push[i] && cfg_tx[i] && !tx_full[i]) tx_wr[i] <= tx_wr[i] + 8'd1;
        if (do_refill[i]) tx_rd[i] <= tx_rd[i] + 8'd1;
        if (seek[i]) tx_rd[i] <= seek_addr[8*i +: 8];
        if (do_drain[i]) rx_wr[i] <= rx_wr[i] + 8'd1;
        if (rx_out[i]) rx_rd[i] <= rx_rd[i] + 8'd1;
        hn[i] <= hn[i] + {1'b0, rx_in[i]} - {1'b0, rx_out[i]};
        if (restart[i]) begin
          tx_wr[i] <= 8'd0; tx_rd[i] <= 8'd0; rx_wr[i] <= 8'd0; rx_rd[i] <= 8'd0;
          hn[i] <= 2'd0;
        end
      end
    end
  end

  // Datapath registers, no reset. sl_* loads only on a host strobe, next to the
  // macro, so the SPI side never drives the 64 data pins directly.
  // One word select for the streams and the host: each memory output drives a
  // single mux input, since the macro can only drive 0.064 pF.
  assign bmem_rdata = m_dout[{~r1_w, 4'd0} +: 16];
  integer j;
  always @(posedge clk) begin
    if (bmem_ld) begin
      sl_addr <= bmem_waddr;
      sl_data <= bmem_wdata;
      sl_bm   <= 4'b1111;
    end else if (|h_push) begin
      sl_addr <= {h_push[1], 1'b0, h_push[1] ? tx_wr[1][7:2] : tx_wr[0][7:2]};
      sl_data <= {4{h_push_data}};
      sl_bm   <= 4'b1000 >> (h_push[1] ? tx_wr[1][1:0] : tx_wr[0][1:0]);
    end
    r1_tx <= !s_rx;
    r1_e  <= s_e;
    r1_w  <= bmem_re ? bmem_rword : s_ptr[1:0];
    r2_tx <= r1_tx;
    r2_e  <= r1_e;
    if (r1_v) r2_data <= bmem_rdata;
    for (j = 0; j < 2; j = j + 1) begin
      if (rx_out[j]) hold0[j] <= hold1[j];
      if (rx_in[j]) begin
        if (hn[j] == {1'b0, rx_out[j]}) hold0[j] <= r2_data;
        else hold1[j] <= r2_data;
      end
    end
  end

`ifdef FORMAL
  // Formal properties (formal/), not part of synthesis.
`include "tre_buf_props.vh"
`endif

endmodule

`default_nettype none

// Host interface (docs/arch/isa.md section 11): SPI mode 0 target, MSB first,
// byte oriented, plus the configuration register file for two engines.
// Every action is a one-cycle strobe in the cycle a byte completes.
module tre_host (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        csn,
    input  wire        sck,
    input  wire        mosi,
    output wire        miso,

    output reg         ctrl_we,
    output reg  [1:0]  ctrl_run,
    output reg  [1:0]  ctrl_restart,
    output reg  [1:0]  reg_we,
    output reg  [2:0]  reg_idx,
    output reg  [15:0] reg_wdata,
    output reg  [15:0] flag_clr,
    output reg  [1:0]  push,
    output reg  [15:0] push_data,
    output reg  [1:0]  pop,
    output reg  [1:0]  imem_we,
    output reg  [7:0]  imem_waddr,
    output reg  [63:0] imem_wdata,

    // Buffer memory: writes share imem_waddr/imem_wdata; bmem_re reads word
    // bmem_rword of the row at bmem_raddr, valid on bmem_rdata two cycles later.
    output reg         bmem_we,
    output wire        bmem_re,
    output wire [7:0]  bmem_raddr,
    output wire [1:0]  bmem_rword,
    input  wire [15:0] bmem_rdata,

    output wire [15:0] cfg_entry,
    output wire [31:0] cfg_shift,
    output wire [31:0] cfg_trap,
    output wire [31:0] cfg_resync,
    output wire [127:0] cfg_lut,
    output wire [143:0] cfg_vpin,
    output wire [31:0] cfg_crc,
    output wire [31:0] cfg_poly,
    output wire [31:0] cfg_res,
    output wire [19:0] cfg_irq,
    output wire [31:0] cfg_tmo,       // per engine timeout, unit 256 cycles
    output wire [9:0]  cfg_crcw1,     // CRC bank 1: width, polynomial, residue
    output wire [31:0] cfg_poly1,
    output wire [31:0] cfg_res1,
    output wire [3:0]  cfg_buf,       // per engine {rx, tx} FIFO extension
    output wire [119:0] outsel,

    input  wire [1:0]  enabled,
    input  wire [15:0] pc,
    input  wire [11:0] fifo_counts,
    input  wire [15:0] flags,
    input  wire [191:0] regs,
    input  wire [31:0] rx_head,
    input  wire [1:0]  rx_avail,
    input  wire [31:0] buf_levels,
    input  wire        irq
);

  localparam [15:0] ID = 16'h5452;

  // ------------------------------------------------------------ config file
  reg [7:0]  entry   [0:1];
  reg [15:0] shiftc  [0:1];
  reg [15:0] trapc   [0:1];
  reg [8:0]  resyncc [0:1];
  reg [15:0] lutc    [0:7];
  reg [8:0]  vpinc   [0:15];
  reg [12:0] crcc    [0:1];
  reg [15:0] polyc   [0:1];
  reg [15:0] resc    [0:1];
  reg [9:0]  irqc    [0:1];
  reg [15:0] tmoc    [0:1];
  reg [1:0]  bufc    [0:1];
  reg [4:0]  crcw1   [0:1];
  reg [15:0] polyc1  [0:1];
  reg [15:0] resc1   [0:1];
  reg [7:0]  osel    [0:14];
  reg        imem_err;

  genvar g;
  generate
    for (g = 0; g < 2; g = g + 1) begin : g_eng
      assign cfg_entry[8*g +: 8]   = entry[g];
      assign cfg_shift[16*g +: 16] = shiftc[g];
      assign cfg_trap[16*g +: 16]  = trapc[g];
      assign cfg_resync[16*g +: 16] = {7'd0, resyncc[g]};
      assign cfg_tmo[16*g +: 16]   = tmoc[g];
      assign cfg_crc[16*g +: 16]   = {3'd0, crcc[g]};
      assign cfg_poly[16*g +: 16]  = polyc[g];
      assign cfg_res[16*g +: 16]   = resc[g];
      assign cfg_irq[10*g +: 10]   = irqc[g];
      assign cfg_buf[2*g +: 2]     = bufc[g];
      assign cfg_crcw1[5*g +: 5]   = crcw1[g];
      assign cfg_poly1[16*g +: 16] = polyc1[g];
      assign cfg_res1[16*g +: 16]  = resc1[g];
    end
    for (g = 0; g < 8; g = g + 1) begin : g_lut
      assign cfg_lut[16*g +: 16] = lutc[g];
    end
    for (g = 0; g < 16; g = g + 1) begin : g_vpin
      assign cfg_vpin[9*g +: 9] = vpinc[g];
    end
    for (g = 0; g < 15; g = g + 1) begin : g_osel
      assign outsel[8*g +: 8] = osel[g];
    end
  endgenerate

  // ------------------------------------------------------------ SPI
  reg       sck_q;
  reg [2:0] bitcnt;
  reg [6:0] rx_sr;
  reg [7:0] tx_sr;
  reg       got_cmd, got_addr;
  reg [7:0] cmd, addr, data_hi, ctrl_tmp, rd_lo;
  reg [2:0] ph;
  reg [55:0] row_sr;
  // The RX head follows a pop two cycles later (project.v), so the next peek
  // waits one cycle (peek_wait).
  reg       peek_wait, need_peek, pend_pop;
  // Received bytes are handled one cycle after the last SCK rise (byte_v, bq),
  // and register reads use the registered address one cycle later (rd_pend),
  // so neither the MOSI synchronizer nor the decode feeds the read mux.
  reg       byte_v, rd_pend;
  reg [7:0] bq;
  // Buffer memory read (0x41): bm_rd asks for the SRAM read, bm_sel picks the byte
  // of the word into bm_q, bm_ld loads it into the MISO shift register.
  reg       bm_rd, bm_wait, bm_sel, bm_ld;
  reg [7:0] bm_q;

  wire       rise = !csn && sck && !sck_q;
  wire       fall = !csn && !sck && sck_q;
  wire       done = rise && (bitcnt == 3'd7);
  wire [7:0] b    = {rx_sr, mosi};   // only shifted into rx_sr and bq
  wire       ce   = cmd[0];
  wire       cmd_ok = (cmd[1] == 1'b0);
  wire [3:0] cls  = cmd[7:4];

  assign miso = !csn && tx_sr[7];
  assign bmem_re = bm_rd;
  assign bmem_raddr = addr;
  assign bmem_rword = ph[2:1];

  wire       w_eng = (addr[7:5] == 3'd1 || addr[7:5] == 3'd2);
  wire       w_e   = addr[6];
  wire [4:0] w_o   = addr[4:0];
  wire [4:0] w_vi  = w_o - 5'h0A;
  wire [4:0] w_ri  = w_o - 5'h15;
  wire [7:0] w_oi  = addr - 8'h08;
  wire [1:0] w_li  = w_o[1:0] - 2'd2;
  reg  [15:0] rq_g, rq_e0, rq_e1;
  reg  [1:0]  rq_c;
  reg         rd_pend2;

  // Register reads take two cycles: the global block and each engine block are
  // muxed into their own registers (rq_*), then the block is selected. The muxes
  // are plain always @* blocks, not functions: a function called from a
  // continuous assignment re-evaluates in simulation only when its arguments
  // change, not when the module signals it reads do.
  reg  [15:0] rd_g_w;
  always @* begin
    rd_g_w = 16'h0000;
    if (addr == 8'h00) rd_g_w = ID;
    else if (addr == 8'h01) rd_g_w = {6'd0, irq, imem_err, 6'd0, enabled};
    else if (addr >= 8'h08 && addr <= 8'h16) rd_g_w = {8'd0, osel[w_oi[3:0]]};
    else if (addr == 8'h17) rd_g_w = tmoc[0];
    else if (addr == 8'h18) rd_g_w = tmoc[1];
  end

  generate
    for (g = 0; g < 2; g = g + 1) begin : g_rd
      reg [15:0] v;
      always @* begin
        case (w_o)
          5'h00: v = {8'd0, entry[g]};
          5'h01: v = {1'b0, enabled[g], fifo_counts[6*g + 3 +: 3], fifo_counts[6*g +: 3], pc[8*g +: 8]};
          5'h02: v = {8'd0, flags[8*g +: 8]};
          5'h03: v = shiftc[g];
          5'h04: v = trapc[g];
          5'h05: v = {7'd0, resyncc[g]};
          5'h06, 5'h07, 5'h08, 5'h09: v = lutc[4*g + w_li];
          5'h0A, 5'h0B, 5'h0C, 5'h0D, 5'h0E, 5'h0F, 5'h10, 5'h11:
            v = {7'd0, vpinc[8*g + w_vi[2:0]]};
          5'h12: v = {3'd0, crcc[g]};
          5'h13: v = polyc[g];
          5'h14: v = resc[g];
          5'h15, 5'h16, 5'h17, 5'h18, 5'h19, 5'h1A: v = regs[96*g + 16*w_ri[2:0] +: 16];
          5'h1B: v = {6'd0, irqc[g]};
          5'h1C: v = {3'd0, crcw1[g], 6'd0, bufc[g]};
          5'h1D: v = buf_levels[16*g +: 16];
          5'h1E: v = polyc1[g];
          5'h1F: v = resc1[g];
          default: v = 16'h0000;
        endcase
      end
    end
  endgenerate
  wire [15:0] rd_now = rq_c[0] ? rq_e0 : rq_c[1] ? rq_e1 : rq_g;

  always @* begin
    ctrl_we = 1'b0; ctrl_run = 2'd0; ctrl_restart = 2'd0;
    reg_we = 2'd0; reg_idx = 3'd0; reg_wdata = {data_hi, bq};
    flag_clr = 16'd0; push = 2'd0; push_data = {data_hi, bq}; pop = 2'd0;
    imem_we = 2'd0; bmem_we = 1'b0; imem_waddr = addr; imem_wdata = {row_sr, bq};
    if (byte_v && got_cmd) begin
      if (cmd == 8'h02 && got_addr && ph[0] && w_eng) begin
        if (w_o == 5'h02) flag_clr[8*w_e +: 8] = bq;
        if (w_o >= 5'h15 && w_o <= 5'h1A) begin
          reg_we[w_e] = 1'b1;
          reg_idx = w_ri[2:0];
        end
      end
      if (cmd == 8'h04 && ph == 3'd1) begin
        ctrl_we = 1'b1;
        ctrl_run = ctrl_tmp[1:0];
        ctrl_restart = bq[1:0];
      end
      if (cls == 4'h1 && cmd_ok && ph[0]) push[ce] = 1'b1;
      if (cls == 4'h2 && cmd_ok && ph == 3'd2 && pend_pop) pop[ce] = 1'b1;
      if (cls == 4'h3 && cmd_ok && got_addr && ph == 3'd7 && !enabled[ce]) imem_we[ce] = 1'b1;
      if (cmd == 8'h40 && got_addr && ph == 3'd7) bmem_we = 1'b1;
    end
  end

  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      sck_q <= 1'b0;
      bitcnt <= 3'd0; rx_sr <= 7'd0; tx_sr <= 8'd0;
      got_cmd <= 1'b0; got_addr <= 1'b0; cmd <= 8'd0; addr <= 8'd0; ph <= 3'd0;
      data_hi <= 8'd0; ctrl_tmp <= 8'd0; rd_lo <= 8'd0; row_sr <= 56'd0;
      peek_wait <= 1'b0; need_peek <= 1'b0; pend_pop <= 1'b0; imem_err <= 1'b0;
      byte_v <= 1'b0; rd_pend <= 1'b0; bq <= 8'd0; rd_pend2 <= 1'b0;
      bm_rd <= 1'b0; bm_wait <= 1'b0; bm_sel <= 1'b0; bm_ld <= 1'b0; bm_q <= 8'd0;
      rq_g <= 16'd0; rq_e0 <= 16'd0; rq_e1 <= 16'd0; rq_c <= 2'd0;
      for (i = 0; i < 2; i = i + 1) begin
        entry[i] <= 8'd0; shiftc[i] <= 16'd0; trapc[i] <= 16'd0; resyncc[i] <= 9'd0; tmoc[i] <= 16'd0;
        crcc[i] <= 13'd0; polyc[i] <= 16'd0; resc[i] <= 16'd0; irqc[i] <= 10'd0;
        bufc[i] <= 2'd0; crcw1[i] <= 5'd0; polyc1[i] <= 16'd0; resc1[i] <= 16'd0;
      end
      for (i = 0; i < 8; i = i + 1) lutc[i] <= 16'd0;
      for (i = 0; i < 16; i = i + 1) vpinc[i] <= 9'd0;
      for (i = 0; i < 15; i = i + 1) osel[i] <= 8'd0;
    end else begin
      sck_q <= sck;
      if (csn) begin
        bitcnt <= 3'd0; tx_sr <= 8'd0;
        got_cmd <= 1'b0; got_addr <= 1'b0; ph <= 3'd0;
        peek_wait <= 1'b0; need_peek <= 1'b0; pend_pop <= 1'b0;
        byte_v <= 1'b0; rd_pend <= 1'b0; rd_pend2 <= 1'b0;
        bm_rd <= 1'b0; bm_wait <= 1'b0; bm_sel <= 1'b0; bm_ld <= 1'b0;
      end else begin
        byte_v <= done;
        if (done) bq <= b;
        if (rd_pend) begin
          rd_pend <= 1'b0;
          rd_pend2 <= 1'b1;
          rq_g  <= rd_g_w;
          rq_e0 <= g_rd[0].v;
          rq_e1 <= g_rd[1].v;
          rq_c  <= {addr[7:5] == 3'd2, addr[7:5] == 3'd1};
        end
        if (rd_pend2) begin
          rd_pend2 <= 1'b0;
          tx_sr <= rd_now[15:8];
          rd_lo <= rd_now[7:0];
          addr <= addr + 8'd1;
        end
        bm_rd  <= 1'b0;
        bm_wait <= bm_rd;
        bm_sel <= bm_wait;
        bm_ld  <= bm_sel;
        if (bm_sel) bm_q <= ph[0] ? bmem_rdata[7:0] : bmem_rdata[15:8];
        if (fall && bitcnt != 3'd0) tx_sr <= {tx_sr[6:0], 1'b0};
        if (bm_ld) tx_sr <= bm_q;
        peek_wait <= 1'b0;
        need_peek <= peek_wait;
        if (need_peek) begin
          pend_pop <= rx_avail[ce];
          if (rx_avail[ce]) begin
            tx_sr <= rx_head[16*ce + 8 +: 8];
            rd_lo <= rx_head[16*ce +: 8];
          end else begin
            tx_sr <= 8'd0;
            rd_lo <= 8'd0;
          end
        end
        if (rise) begin
          rx_sr <= b[6:0];
          bitcnt <= bitcnt + 3'd1;
        end
        if (byte_v) begin
          if (!got_cmd) begin
            got_cmd <= 1'b1;
            cmd <= bq;
            ph <= 3'd0;
            tx_sr <= 8'd0;
            if (bq[7:4] == 4'h2 && bq[1] == 1'b0) begin
              peek_wait <= 1'b1;
              ph <= 3'd1;
            end
          end else begin
            case (cls)
              4'h0: begin
                if (cmd == 8'h02) begin
                  if (!got_addr) begin addr <= bq; got_addr <= 1'b1; ph <= 3'd0; end
                  else if (!ph[0]) begin data_hi <= bq; ph <= 3'd1; end
                  else begin
                    ph <= 3'd0;
                    addr <= addr + 8'd1;
                    if (addr >= 8'h08 && addr <= 8'h16) osel[w_oi[3:0]] <= bq;
                    else if (addr == 8'h17) tmoc[0] <= {data_hi, bq};
                    else if (addr == 8'h18) tmoc[1] <= {data_hi, bq};
                    else if (w_eng) begin
                      case (w_o)
                        5'h00: entry[w_e] <= bq;
                        5'h03: shiftc[w_e] <= {data_hi, bq};
                        5'h04: trapc[w_e] <= {data_hi, bq};
                        5'h05: resyncc[w_e] <= {data_hi[0], bq};
                        5'h06, 5'h07, 5'h08, 5'h09: lutc[{w_e, w_o[1:0] - 2'd2}] <= {data_hi, bq};
                        5'h0A, 5'h0B, 5'h0C, 5'h0D, 5'h0E, 5'h0F, 5'h10, 5'h11:
                          vpinc[{w_e, w_vi[2:0]}] <= {data_hi[0], bq};
                        5'h12: crcc[w_e] <= {data_hi[4:0], bq};
                        5'h13: polyc[w_e] <= {data_hi, bq};
                        5'h14: resc[w_e] <= {data_hi, bq};
                        5'h1B: irqc[w_e] <= {data_hi[1:0], bq};
                        5'h1C: begin bufc[w_e] <= bq[1:0]; crcw1[w_e] <= data_hi[4:0]; end
                        5'h1E: polyc1[w_e] <= {data_hi, bq};
                        5'h1F: resc1[w_e] <= {data_hi, bq};
                        default: ;
                      endcase
                    end
                  end
                end else if (cmd == 8'h03) begin
                  if (!got_addr) begin
                    got_addr <= 1'b1;
                    addr <= bq;
                    rd_pend <= 1'b1;
                    ph <= 3'd1;
                  end else if (ph[0]) begin
                    tx_sr <= rd_lo;
                    ph <= 3'd0;
                  end else begin
                    rd_pend <= 1'b1;
                    ph <= 3'd1;
                  end
                end else if (cmd == 8'h04) begin
                  if (ph == 3'd0) begin ctrl_tmp <= bq; ph <= 3'd1; end
                  else ph <= 3'd2;
                end
              end
              4'h1: begin
                if (!ph[0]) begin data_hi <= bq; ph <= 3'd1; end
                else ph <= 3'd0;
              end
              4'h2: begin
                if (ph == 3'd1) begin tx_sr <= rd_lo; ph <= 3'd2; end
                else begin peek_wait <= 1'b1; ph <= 3'd1; end
              end
              4'h3: begin
                if (!got_addr) begin addr <= bq; got_addr <= 1'b1; ph <= 3'd0; end
                else begin
                  row_sr <= {row_sr[47:0], bq};
                  ph <= ph + 3'd1;
                  if (ph == 3'd7) begin
                    addr <= addr + 8'd1;
                    if (enabled[ce] && cmd_ok) imem_err <= 1'b1;
                  end
                end
              end
              4'h4: if (cmd[3:1] == 3'd0) begin
                if (!got_addr) begin addr <= bq; got_addr <= 1'b1; ph <= 3'd0; end
                else begin
                  if (!cmd[0]) row_sr <= {row_sr[47:0], bq};
                  ph <= ph + 3'd1;
                  if (ph == 3'd7) addr <= addr + 8'd1;
                end
                bm_rd <= cmd[0];
              end
              default: ;
            endcase
          end
        end
      end
    end
  end

`ifdef FORMAL
  // Formal properties (formal/), not part of synthesis.
`include "tre_host_props.vh"
`endif

endmodule

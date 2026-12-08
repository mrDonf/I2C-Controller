//-----------------------------------------------------------------------------
// i2c_sync_fifo (low-power edition)
//   Synchronous FIFO, show-ahead read data, synchronous flush.
//   Same behaviour at the ports as the reference FIFO; storage organised for
//   low clock power:
//
//   - two-level clock gating of the storage: one ICG opened only in push
//     cycles (wr_en) drives one ICG per row, opened for the row at wptr.
//     In a cycle without push no storage flop (and no row ICG) sees a clock
//     edge; in a push cycle only the WIDTH (+1 mark) flops of one row do.
//     The rows have no load-enable mux (D = wdata directly).
//   - pointers: one gated group, clocked only on flush / push / pop.
//   - MEM_LATCH = 1: standard-cell-memory (SCM) style storage made of
//     latches instead of flops (about 25-35 % smaller storage area, hence
//     less leakage). Write data and row are staged in flops at the push
//     edge; the selected row latch is transparent during the following low
//     phase of clk. Read data of a row written at edge t is valid from t+T/2,
//     i.e. before every consumer samples it (edge t+T): cycle-equivalent to
//     the flop version, with a half-cycle latch -> capture path for STA.
//   - level is zero-extended to 6 bits (DEPTH <= 32)
//   - MARK = 1: every entry carries a mark bit (wmark); mpos returns the
//     1-based position (from the head) of the first marked entry among the
//     valid ones, 0 = none.
//
//   nempty (= ~empty) is provided for the power-domain boundary (clamp-0).
//-----------------------------------------------------------------------------
`include "lp_defs.svh"

module i2c_sync_fifo #(
  parameter int WIDTH     = 8,
  parameter int DEPTH     = 16,
  parameter bit MARK      = 1'b0,
  parameter bit CG_EN     = 1'b1,
  parameter bit MEM_LATCH = 1'b0
) (
  input  logic             clk,
  input  logic             rst_n,
  input  logic             cg_te,
  input  logic             flush,
  input  logic             push,
  input  logic [WIDTH-1:0] wdata,
  input  logic             wmark,
  input  logic             pop,
  output logic [WIDTH-1:0] rdata,
  output logic [5:0]       level,
  output logic             full,
  output logic             empty,
  output logic             nempty,
  output logic [5:0]       mpos
);

  localparam int AW = $clog2(DEPTH);

  logic [AW:0]      r_wptr;          // one extra wrap bit to tell full from empty
  logic [AW:0]      r_rptr;
  logic [AW:0]      count;
  logic             wr_en;
  logic             rd_en;

  assign wr_en = push & ~full;
  assign rd_en = pop  & ~empty;

  //---------------------------------------------------------------------------
  // Pointers (one gated group)
  //---------------------------------------------------------------------------
  logic [AW:0] wptr_nxt, rptr_nxt;
  logic        ptr_en;
  logic        ptr_gclk;

  assign wptr_nxt = flush ? '0 : wr_en ? (r_wptr + 1'b1) : r_wptr;
  assign rptr_nxt = flush ? '0 : rd_en ? (r_rptr + 1'b1) : r_rptr;
  assign ptr_en   = flush | wr_en | rd_en;

  lp_icg #(.CG_EN(CG_EN)) u_icg_ptr (.clk(clk), .en(ptr_en), .te(cg_te), .gclk(ptr_gclk));

  always_ff @(posedge ptr_gclk or negedge rst_n) begin : p_ptr
    if (!rst_n) begin
      r_wptr <= '0;
      r_rptr <= '0;
    end else begin
      r_wptr <= wptr_nxt;
      r_rptr <= rptr_nxt;
    end
  end

  `LP_CG_CHK(a_cg_ptr, clk, rst_n, ptr_en, {wptr_nxt, rptr_nxt}, {r_wptr, r_rptr})

  // count is computed at pointer width (modulo 2*DEPTH), then zero-extended
  assign count  = r_wptr - r_rptr;
  assign level  = 6'(count);
  assign empty  = (r_wptr == r_rptr);
  assign nempty = ~empty;
  assign full   = (r_wptr[AW] != r_rptr[AW]) && (r_wptr[AW-1:0] == r_rptr[AW-1:0]);

  //---------------------------------------------------------------------------
  // Write clock tree: level 1 = push cycles only
  //---------------------------------------------------------------------------
  logic wr_gclk;

  lp_icg #(.CG_EN(CG_EN)) u_icg_wr (.clk(clk), .en(wr_en), .te(cg_te), .gclk(wr_gclk));

  //---------------------------------------------------------------------------
  // Storage
  //---------------------------------------------------------------------------
  logic [WIDTH-1:0] mem [DEPTH];

  if (!MEM_LATCH) begin : g_mem_ff
    // level 2 = one ICG per row, open for the row at wptr
    for (genvar i = 0; i < DEPTH; i++) begin : g_row
      logic row_gclk;

      lp_icg #(.CG_EN(CG_EN)) u_icg_row (
        .clk (wr_gclk), .en (r_wptr[AW-1:0] == AW'(i)), .te (cg_te), .gclk (row_gclk)
      );

      if (CG_EN) begin : g_cg
        always_ff @(posedge row_gclk) begin : p_row
          mem[i] <= wdata;
        end
      end else begin : g_nocg
        always_ff @(posedge clk) begin : p_row
          if (wr_en && (r_wptr[AW-1:0] == AW'(i))) mem[i] <= wdata;
        end
      end
    end
  end else begin : g_mem_latch
    // staging flops (written at the push edge, clocked only in push cycles)
    logic [WIDTH-1:0] r_wdata;
    logic [AW-1:0]    r_widx;
    logic             r_wvalid;     // a row write is pending in this cycle
    logic             wv_gclk;

    always_ff @(posedge wr_gclk) begin : p_stage
      r_wdata <= wdata;
      r_widx  <= r_wptr[AW-1:0];
    end

    lp_icg #(.CG_EN(CG_EN)) u_icg_wv (.clk(clk), .en(wr_en | r_wvalid), .te(cg_te), .gclk(wv_gclk));

    always_ff @(posedge wv_gclk or negedge rst_n) begin : p_wvalid
      if (!rst_n) r_wvalid <= 1'b0;
      else        r_wvalid <= wr_en;
    end

    // row latch enables: ICG on the inverted clock -> pulse in the low phase
    for (genvar i = 0; i < DEPTH; i++) begin : g_row
      logic row_g;

      lp_icg #(.CG_EN(1'b1)) u_icg_row (
        .clk (~clk), .en (r_wvalid && (r_widx == AW'(i))), .te (1'b0), .gclk (row_g)
      );

      always_latch begin : p_row
        if (row_g) mem[i] <= r_wdata;
      end
    end
  end

  assign rdata = mem[r_rptr[AW-1:0]];

  //---------------------------------------------------------------------------
  // Mark bits (row-gated flops) and first marked entry
  //---------------------------------------------------------------------------
  if (MARK) begin : g_mark
    logic             r_mark_a [DEPTH];   // one flop per row
    logic [DEPTH-1:0] r_mark;

    for (genvar i = 0; i < DEPTH; i++) begin : g_mrow
      logic m_gclk;

      lp_icg #(.CG_EN(CG_EN)) u_icg_mrow (
        .clk (wr_gclk), .en (r_wptr[AW-1:0] == AW'(i)), .te (cg_te), .gclk (m_gclk)
      );

      if (CG_EN) begin : g_cg
        always_ff @(posedge m_gclk or negedge rst_n) begin : p_mark
          if (!rst_n) r_mark_a[i] <= 1'b0;
          else        r_mark_a[i] <= wmark;
        end
      end else begin : g_nocg
        always_ff @(posedge clk or negedge rst_n) begin : p_mark
          if (!rst_n)                                        r_mark_a[i] <= 1'b0;
          else if (wr_en && (r_wptr[AW-1:0] == AW'(i)))      r_mark_a[i] <= wmark;
        end
      end

      assign r_mark[i] = r_mark_a[i];
    end

    function automatic logic [5:0] first_mark(input logic [DEPTH-1:0] mk,
                                              input logic [AW-1:0]    rp,
                                              input logic [5:0]       lvl);
      logic [AW-1:0] idx;
      first_mark = 6'd0;
      for (int i = DEPTH - 1; i >= 0; i--) begin
        idx = rp + AW'(i);
        if ((6'(i) < lvl) && mk[idx]) first_mark = 6'(i + 1);
      end
    endfunction

    assign mpos = first_mark(r_mark, r_rptr[AW-1:0], level);
  end else begin : g_nomark
    assign mpos = 6'd0;
  end

endmodule

//-----------------------------------------------------------------------------
// i2c_sync_fifo (cg_rtl)
//   Synchronous FIFO, show-ahead read data, synchronous flush.
//   Same behaviour at the ports as the reference FIFO.
//
//   Register groups (one load enable each -> one clock gate each)
//     P   : write and read pointers, enable = flush | write | read. The
//           pointers advance by the write / read strobe (+0 / +1), so there
//           is no hold branch and both stay in one group.
//     M   : storage (packed array, no reset).
//           ROW_EN = 0 (default): ONE group for the whole storage, enable =
//             write. The row at wptr takes the write data, the other rows
//             keep their value through an AND / OR data select. One clock
//             gate per FIFO; in a push cycle all rows are clocked, in every
//             other cycle none, and there is no per-row gate whose clock pin
//             toggles in every cycle.
//           ROW_EN = 1: one group per row, enable = write & (wptr == row)
//             (DEPTH clock gates per FIFO, no data select in front of the
//             rows): smaller area, but DEPTH gate clock pins on the
//             free-running clock tree.
//           With MARK = 1 the mark bit is stored in the row next to the data
//           (WIDTH + 1 bits) instead of a separate 1-bit register per row.
//           It needs no reset: it is read only for valid entries, which
//           were written before.
//   - level is zero-extended to 6 bits (DEPTH <= 32)
//   - MARK = 1: mpos returns the 1-based position (from the head) of the
//     first marked entry among the valid ones, 0 = none.
//-----------------------------------------------------------------------------
module i2c_sync_fifo #(
  parameter int WIDTH  = 8,
  parameter int DEPTH  = 16,
  parameter bit MARK   = 1'b0,
  parameter bit ROW_EN = 1'b0
) (
  input  logic             clk,
  input  logic             rst_n,
  input  logic             flush,
  input  logic             push,
  input  logic [WIDTH-1:0] wdata,
  input  logic             wmark,
  input  logic             pop,
  output logic [WIDTH-1:0] rdata,
  output logic [5:0]       level,
  output logic             full,
  output logic             empty,
  output logic [5:0]       mpos
);

  localparam int AW = $clog2(DEPTH);
  localparam int RW = MARK ? (WIDTH + 1) : WIDTH;   // row width

  logic [AW:0] r_wptr;          // one extra wrap bit to tell full from empty
  logic [AW:0] r_rptr;
  logic [AW:0] count;
  logic        wr_en;
  logic        rd_en;

  assign wr_en = push & ~full;
  assign rd_en = pop  & ~empty;

  //---------------------------------------------------------------------------
  // Group P: pointers
  //---------------------------------------------------------------------------
  logic [AW:0] wptr_nxt, rptr_nxt;
  logic        ptr_en;

  assign ptr_en   = flush | wr_en | rd_en;
  assign wptr_nxt = flush ? '0 : (r_wptr + {{AW{1'b0}}, wr_en});
  assign rptr_nxt = flush ? '0 : (r_rptr + {{AW{1'b0}}, rd_en});

  always_ff @(posedge clk or negedge rst_n) begin : p_ptr
    if (!rst_n) begin
      r_wptr <= '0;
      r_rptr <= '0;
    end else if (ptr_en) begin
      r_wptr <= wptr_nxt;
      r_rptr <= rptr_nxt;
    end
  end

`ifdef CG_CHECK
  a_cg_ptr: assert property (@(posedge clk) disable iff (!rst_n)
                             !ptr_en |-> ({wptr_nxt, rptr_nxt} == {r_wptr, r_rptr}))
    else $error("a_cg_ptr: group enable is 0 while its next state differs");
`endif

  // count is computed at pointer width (modulo 2*DEPTH), then zero-extended
  assign count = r_wptr - r_rptr;
  assign level = 6'(count);
  assign empty = (r_wptr == r_rptr);
  assign full  = (r_wptr[AW] != r_rptr[AW]) && (r_wptr[AW-1:0] == r_rptr[AW-1:0]);

  //---------------------------------------------------------------------------
  // Group(s) M: storage (no reset)
  //---------------------------------------------------------------------------
  logic [DEPTH-1:0][RW-1:0] r_mem;
  logic [RW-1:0]            wrow;
  logic [RW-1:0]            rrow;
  logic [DEPTH-1:0]         row_sel;    // row at the write pointer (one-hot)

  if (MARK) begin : g_wrow_mark
    assign wrow = {wmark, wdata};
  end else begin : g_wrow
    assign wrow = wdata;
  end

  for (genvar i = 0; i < DEPTH; i++) begin : g_row_sel
    assign row_sel[i] = (r_wptr[AW-1:0] == AW'(i));
  end

  if (ROW_EN) begin : g_mem_row
    always_ff @(posedge clk) begin : p_mem
      for (int i = 0; i < DEPTH; i++) begin
        if (wr_en && row_sel[i]) r_mem[i] <= wrow;
      end
    end
  end else begin : g_mem_one
    always_ff @(posedge clk) begin : p_mem
      if (wr_en) begin
        for (int i = 0; i < DEPTH; i++) begin
          r_mem[i] <= ({RW{row_sel[i]}} & wrow) | ({RW{~row_sel[i]}} & r_mem[i]);
        end
      end
    end
  end

  assign rrow  = r_mem[r_rptr[AW-1:0]];
  assign rdata = rrow[WIDTH-1:0];

  //---------------------------------------------------------------------------
  // First marked entry (smallest distance from the head)
  //---------------------------------------------------------------------------
  if (MARK) begin : g_mark
    logic [DEPTH-1:0] mark;

    for (genvar i = 0; i < DEPTH; i++) begin : g_mbit
      assign mark[i] = r_mem[i][WIDTH];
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

    assign mpos = first_mark(mark, r_rptr[AW-1:0], level);
  end else begin : g_nomark
    assign mpos = 6'd0;
  end

endmodule

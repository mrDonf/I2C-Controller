//-----------------------------------------------------------------------------
// i2c_in_filter (cg_rtl)
//   2-FF synchronizer + glitch (spike) filter + edge detection (spec 4.2).
//   Pulses of width <= spklen PCLK cycles are suppressed.
//   Latency pad -> dout : spklen + 3 cycles.
//
//   Register groups
//     synchronizer : no enable (only observer of the asynchronous pad)
//     F            : counter, filtered level, delayed level (10 flops),
//                    enable = input differs from the filtered level, or the
//                    counter is not back to 0, or the delayed level has not
//                    caught up. On a stable line (most of the time, also
//                    during a transfer) the group is not clocked.
//   The filtered level toggles when the input is accepted: written as
//   r_filt ^ accept (no hold branch, the register stays in group F).
//-----------------------------------------------------------------------------
module i2c_in_filter (
  input  logic       clk,
  input  logic       rst_n,
  input  logic       din,      // asynchronous pad input
  input  logic [7:0] spklen,
  output logic       dout,     // filtered level
  output logic       rise,     // 1-cycle pulse: dout 0 -> 1
  output logic       fall      // 1-cycle pulse: dout 1 -> 0
);

  //---------------------------------------------------------------------------
  // Synchronizer (reset value 1 = released line)
  //---------------------------------------------------------------------------
  (* ASYNC_REG = "TRUE" *) logic r_sync1;
  (* ASYNC_REG = "TRUE" *) logic r_sync2;

  always_ff @(posedge clk or negedge rst_n) begin : p_sync
    if (!rst_n) begin
      r_sync1 <= 1'b1;
      r_sync2 <= 1'b1;
    end else begin
      r_sync1 <= din;
      r_sync2 <= r_sync1;
    end
  end

  //---------------------------------------------------------------------------
  // Group F: spike filter - the output follows the input once it has differed
  // for more than spklen consecutive cycles
  //---------------------------------------------------------------------------
  logic       r_filt;
  logic [7:0] r_cnt;           // cycles the synchronized input differs from r_filt
  logic       r_filt_d;
  logic       differ;
  logic       accept;
  logic [7:0] cnt_nxt;
  logic       filt_nxt;
  logic       filt_en;

  assign differ   = (r_sync2 != r_filt);
  assign accept   = differ & (r_cnt >= spklen);
  assign cnt_nxt  = (!differ || accept) ? 8'd0 : (r_cnt + 8'd1);
  assign filt_nxt = r_filt ^ accept;            // accept => r_sync2 = ~r_filt
  assign filt_en  = differ | (r_cnt != 8'd0) | (r_filt != r_filt_d);

  always_ff @(posedge clk or negedge rst_n) begin : p_filt
    if (!rst_n) begin
      r_cnt    <= 8'd0;
      r_filt   <= 1'b1;
      r_filt_d <= 1'b1;
    end else if (filt_en) begin
      r_cnt    <= cnt_nxt;
      r_filt   <= filt_nxt;
      r_filt_d <= r_filt;
    end
  end

`ifdef CG_CHECK
  a_cg_filt: assert property (@(posedge clk) disable iff (!rst_n)
                              !filt_en |-> ({cnt_nxt, filt_nxt, r_filt} ==
                                            {r_cnt, r_filt, r_filt_d}))
    else $error("a_cg_filt: group enable is 0 while its next state differs");
`endif

  //---------------------------------------------------------------------------
  // Edges
  //---------------------------------------------------------------------------
  assign dout = r_filt;
  assign rise =  r_filt & ~r_filt_d;
  assign fall = ~r_filt &  r_filt_d;

endmodule

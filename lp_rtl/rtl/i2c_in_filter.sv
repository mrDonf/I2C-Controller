//-----------------------------------------------------------------------------
// i2c_in_filter (low-power edition)
//   2-FF synchronizer + glitch (spike) filter + edge detection (spec 4.2).
//   Pulses of width <= spklen PCLK cycles are suppressed.
//   Latency pad -> dout : spklen + 3 cycles.
//
//   Clocking: the synchronizer runs on the free clock (it is the only
//   observer of the asynchronous pad). The filter state (counter, filtered
//   level, delayed level) is clock-gated: it can change only while the
//   synchronized input differs from the filtered level, while the counter is
//   not 0, or in the cycle after the filtered level changed (edge flop).
//   On a stable line (most of the time, also during a transfer: a line
//   changes once per SCL half period) the 10 filter flops see no clock.
//-----------------------------------------------------------------------------
`include "lp_defs.svh"

module i2c_in_filter #(
  parameter bit CG_EN = 1'b1
) (
  input  logic       clk,
  input  logic       rst_n,
  input  logic       cg_te,
  input  logic       din,      // asynchronous pad input
  input  logic [7:0] spklen,
  output logic       dout,     // filtered level
  output logic       rise,     // 1-cycle pulse: dout 0 -> 1
  output logic       fall      // 1-cycle pulse: dout 1 -> 0
);

  //---------------------------------------------------------------------------
  // Synchronizer (reset value 1 = released line), free clock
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
  // Spike filter: the output follows the input once it has differed for more
  // than spklen consecutive cycles
  //---------------------------------------------------------------------------
  logic       r_filt;
  logic [7:0] r_cnt;           // cycles the synchronized input differs from r_filt
  logic       r_filt_d;
  logic       differ;
  logic       accept;
  logic [7:0] cnt_nxt;
  logic       filt_nxt;

  assign differ   = (r_sync2 != r_filt);
  assign accept   = differ & (r_cnt >= spklen);
  assign cnt_nxt  = (!differ || accept) ? 8'd0 : (r_cnt + 8'd1);
  assign filt_nxt = accept ? r_sync2 : r_filt;

  // gate: open while the input differs, the counter is not back to 0, or the
  // edge flop has not caught up with the filtered level
  logic cg_en;
  logic gclk;

  assign cg_en = differ | (r_cnt != 8'd0) | (r_filt != r_filt_d);

  lp_icg #(.CG_EN(CG_EN)) u_icg (.clk(clk), .en(cg_en), .te(cg_te), .gclk(gclk));

  always_ff @(posedge gclk or negedge rst_n) begin : p_filt
    if (!rst_n) begin
      r_cnt    <= 8'd0;
      r_filt   <= 1'b1;
      r_filt_d <= 1'b1;
    end else begin
      r_cnt    <= cnt_nxt;
      r_filt   <= filt_nxt;
      r_filt_d <= r_filt;
    end
  end

  `LP_CG_CHK(a_cg_filt, clk, rst_n, cg_en, {cnt_nxt, filt_nxt, r_filt}, {r_cnt, r_filt, r_filt_d})

  //---------------------------------------------------------------------------
  // Edges
  //---------------------------------------------------------------------------
  assign dout = r_filt;
  assign rise =  r_filt & ~r_filt_d;
  assign fall = ~r_filt &  r_filt_d;

endmodule

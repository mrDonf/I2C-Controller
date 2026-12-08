//-----------------------------------------------------------------------------
// lp_defs.svh - macros of the low-power RTL
//
//   `LP_CG_CHK(label, clk, rst_n, en, nxt, q)
//     Clock-gating safety check (simulation only, +define+LP_CG_CHECK):
//     whenever the gate of a register group is closed (en = 0) its next state
//     must equal its current state. A failure means a missing term in the
//     enable equation, i.e. the gated design would differ from the ungated one.
//     The check is independent of CG_EN (it also runs with clock gating off).
//-----------------------------------------------------------------------------
`ifndef LP_DEFS_SVH
`define LP_DEFS_SVH

`ifdef LP_CG_CHECK
  `define LP_CG_CHK(lbl, clk, rst_n, en, nxt, q) \
    lbl: assert property (@(posedge clk) disable iff (!(rst_n)) !(en) |-> ((nxt) == (q))) \
      else $error("LP_CG_CHK: register group gated while its next state differs");
`else
  `define LP_CG_CHK(lbl, clk, rst_n, en, nxt, q)
`endif

`endif

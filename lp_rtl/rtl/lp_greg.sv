//-----------------------------------------------------------------------------
// lp_greg - clock-gated register with load enable
//
//   if (we) q <= d   implemented as an ICG (enable = we) + plain flops on the
//   gated clock: no load-enable mux in front of the flops (less area, less
//   leakage) and no clock toggling on the flops while we = 0.
//   CG_EN = 0: ordinary enable flops on clk (reference structure).
//
// lp_sgreg - self-gated register (data-driven clock gating)
//
//   q <= d every cycle, but the clock is enabled only when d differs from q
//   (we = |(d ^ q)). For registers that copy a slowly changing value every
//   cycle (registered outputs, status copies): exact by construction.
//-----------------------------------------------------------------------------
module lp_greg #(
  parameter int           W     = 1,
  parameter logic [W-1:0] RST   = '0,
  parameter bit           CG_EN = 1'b1
) (
  input  logic         clk,
  input  logic         rst_n,
  input  logic         te,
  input  logic         we,
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);

  if (CG_EN) begin : g_cg
    logic gclk;

    lp_icg #(.CG_EN(1'b1)) u_icg (.clk(clk), .en(we), .te(te), .gclk(gclk));

    always_ff @(posedge gclk or negedge rst_n) begin : p_q
      if (!rst_n) q <= RST;
      else        q <= d;
    end
  end else begin : g_nocg
    always_ff @(posedge clk or negedge rst_n) begin : p_q
      if (!rst_n)  q <= RST;
      else if (we) q <= d;
    end
  end

endmodule


module lp_sgreg #(
  parameter int           W     = 1,
  parameter logic [W-1:0] RST   = '0,
  parameter bit           CG_EN = 1'b1
) (
  input  logic         clk,
  input  logic         rst_n,
  input  logic         te,
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);

  lp_greg #(.W(W), .RST(RST), .CG_EN(CG_EN)) u_reg (
    .clk (clk), .rst_n (rst_n), .te (te),
    .we  (|(d ^ q)), .d (d), .q (q)
  );

endmodule

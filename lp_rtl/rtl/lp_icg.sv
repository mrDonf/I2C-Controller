//-----------------------------------------------------------------------------
// lp_icg - integrated clock gate (latch-based, glitch free)
//
//   gclk = clk & latch(en | te), latch transparent while clk = 0.
//   te : test enable (scan shift / capture), 0 in functional mode.
//
//   CG_EN = 0 : bypass (gclk = clk) - same RTL with clock gating removed, for
//               A/B power comparison; the register enables then remain as
//               ordinary data enables (load-enable muxes).
//
//   Technology mapping (define one of them for synthesis, none for RTL sim):
//     LP_ICG_SKY130 : sky130_fd_sc_hd__sdlclkp_1  (CLK, GATE, SCE, GCLK)
//     LP_ICG_GF180  : gf180mcu_fd_sc_mcu7t5v0__icgtp_1 (CLK, E, TE, Q)
//     LP_ICG_IHP    : sg13g2_slgcp_1              (CLK, GATE, SCE, GCLK)
//   Check the pin names against the liberty of the PDK version in use.
//   Without a define, a behavioural latch + AND is used: synthesis keeps it
//   as a latch and an AND gate; STA infers the clock gating check on the AND.
//-----------------------------------------------------------------------------
module lp_icg #(
  parameter bit CG_EN = 1'b1
) (
  input  logic clk,
  input  logic en,
  input  logic te,
  output logic gclk
);

  if (!CG_EN) begin : g_bypass
    assign gclk = clk;
  end else begin : g_cg
`ifdef LP_ICG_SKY130
    sky130_fd_sc_hd__sdlclkp_1 u_cell (.CLK(clk), .GATE(en), .SCE(te), .GCLK(gclk));
`elsif LP_ICG_GF180
    gf180mcu_fd_sc_mcu7t5v0__icgtp_1 u_cell (.CLK(clk), .E(en), .TE(te), .Q(gclk));
`elsif LP_ICG_IHP
    sg13g2_slgcp_1 u_cell (.CLK(clk), .GATE(en), .SCE(te), .GCLK(gclk));
`else
    logic en_l;

    always_latch begin : p_latch
      if (!clk) en_l <= en | te;
    end

    assign gclk = clk & en_l;
`endif
  end

endmodule

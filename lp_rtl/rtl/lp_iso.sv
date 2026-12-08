//-----------------------------------------------------------------------------
// lp_iso - clamp-0 isolation of the outputs of a switchable power domain
//
//   dout = iso ? 0 : din     (AND-type isolation, placed in the always-on
//                             parent, powered by the always-on supply)
//
//   Every output of the switchable domains of apb_i2c is defined so that its
//   inactive value is 0 (FIFO "not empty" instead of "empty", "busy" instead
//   of "idle", ...): one clamp-0 strategy covers the whole boundary.
//
//   Used only with +define+LP_RTL_ISO, for flows that do not insert isolation
//   from the UPF (e.g. plain Yosys synthesis). With a UPF-driven flow leave
//   LP_RTL_ISO undefined: set_isolation in upf/ inserts the same cells.
//     LP_ISO_SKY130 : sky130_fd_sc_hd__lpflow_inputiso0p_1 (X = A & !SLEEP)
//-----------------------------------------------------------------------------
module lp_iso #(
  parameter int W = 1
) (
  input  logic         iso,
  input  logic [W-1:0] din,
  output logic [W-1:0] dout
);

`ifdef LP_ISO_SKY130
  for (genvar i = 0; i < W; i++) begin : g_bit
    sky130_fd_sc_hd__lpflow_inputiso0p_1 u_cell (.A(din[i]), .SLEEP(iso), .X(dout[i]));
  end
`else
  assign dout = din & {W{~iso}};
`endif

endmodule

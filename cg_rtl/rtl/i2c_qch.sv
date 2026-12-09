//-----------------------------------------------------------------------------
// i2c_qch (cg_rtl)
//   Arm Low Power Interface (LPI) Q-Channel - device side (spec 3.8, 4.12).
//   Controls the gating of PCLK by an external clock / power controller.
//
//   Handshake states, encoded by {QREQn, QACCEPTn, QDENY}:
//     Q_RUN      1 1 0     Q_REQUEST  0 1 0     Q_STOPPED  0 0 0
//     Q_EXIT     1 0 0     Q_DENIED   0 1 1     Q_CONTINUE 1 1 1
//
//   Q_REQUEST is answered in one cycle (after the QREQn synchronizer):
//     accept (QACCEPTn 1 -> 0) when the IP has been quiescent for 3
//     consecutive cycles (this one and the 2 before), otherwise deny
//     (QDENY 0 -> 1).
//   Q_EXIT    : QACCEPTn 0 -> 1 once QREQn = 1 is seen.
//   Q_CONTINUE: QDENY    1 -> 0 once QREQn = 1 is seen.
//
//   QREQn is asynchronous: 2-FF synchronizer, reset to QREQN_RST (the level
//   the LPI controller drives while PRESETn is asserted). QACCEPTn resets to
//   QREQN_RST too (Q_RUN or Q_STOPPED at reset), QDENY resets to 0.
//   QACCEPTn and QDENY come straight from flops.
//
//   Register groups
//     synchronizer : no enable (only observer of the asynchronous QREQn)
//     Q            : idle history + QACCEPTn + QDENY (4 flops), enabled only
//                    when the idle history shifts in a new value or a
//                    handshake step is taken (the separate set / clear
//                    registers of the reference design are 1-bit groups,
//                    below the minimum gating width)
//-----------------------------------------------------------------------------
module i2c_qch #(
  parameter logic QREQN_RST = 1'b1
) (
  input  logic clk,
  input  logic rst_n,
  input  logic qreqn_i,       // asynchronous
  input  logic idle,          // IP quiescent this cycle (synchronous)
  output logic qacceptn_o,
  output logic qdeny_o
);

  //---------------------------------------------------------------------------
  // QREQn synchronizer
  //---------------------------------------------------------------------------
  (* ASYNC_REG = "TRUE" *) logic r_qreqn_s1;
  (* ASYNC_REG = "TRUE" *) logic r_qreqn_s2;

  always_ff @(posedge clk or negedge rst_n) begin : p_sync
    if (!rst_n) begin
      r_qreqn_s1 <= QREQN_RST;
      r_qreqn_s2 <= QREQN_RST;
    end else begin
      r_qreqn_s1 <= qreqn_i;
      r_qreqn_s2 <= r_qreqn_s1;
    end
  end

  //---------------------------------------------------------------------------
  // Quiescence history: idle in the two previous cycles.
  //   An interrupt event is raised at the latest in the first idle cycle e
  //   (e.g. stop_det / BUS_ERR when bus_busy was already cleared by the
  //   bus-idle detection); it reaches INTR_STAT at edge e+1 and irq_* /
  //   debug_* at edge e+2. Accepting only after 3 idle cycles puts the accept
  //   edge at e+3 or later: every output has settled even if the clock
  //   controller stops PCLK right after the accept edge (2 cycles needed,
  //   1 cycle margin).
  //---------------------------------------------------------------------------
  logic [1:0] r_idle_d;       // {idle 2 cycles ago, idle 1 cycle ago}
  logic       quiet;

  assign quiet = idle & r_idle_d[1] & r_idle_d[0];

  //---------------------------------------------------------------------------
  // Handshake (flat, mutually exclusive strobes)
  //---------------------------------------------------------------------------
  logic r_qacceptn;
  logic r_qdeny;
  logic in_req;       // Q_REQUEST
  logic do_accept;    // Q_REQUEST -> Q_STOPPED
  logic do_deny;      // Q_REQUEST -> Q_DENIED
  logic do_exit;      // Q_EXIT    -> Q_RUN
  logic do_cont;      // Q_CONTINUE -> Q_RUN

  assign in_req    =  r_qacceptn & ~r_qdeny & ~r_qreqn_s2;
  assign do_accept =  in_req &  quiet;
  assign do_deny   =  in_req & ~quiet;
  assign do_exit   = ~r_qacceptn &  r_qreqn_s2;
  assign do_cont   =  r_qdeny    &  r_qreqn_s2;

  //---------------------------------------------------------------------------
  // Group Q
  //---------------------------------------------------------------------------
  logic [1:0] idle_d_nxt;
  logic       qacceptn_nxt, qdeny_nxt;
  logic       q_en;

  assign idle_d_nxt   = {r_idle_d[0], idle};
  assign qacceptn_nxt = do_exit | (r_qacceptn & ~do_accept);
  assign qdeny_nxt    = do_deny | (r_qdeny    & ~do_cont);
  assign q_en         = (idle_d_nxt != r_idle_d) | do_accept | do_deny | do_exit | do_cont;

  always_ff @(posedge clk or negedge rst_n) begin : p_q
    if (!rst_n) begin
      r_idle_d   <= 2'b00;
      r_qacceptn <= QREQN_RST;
      r_qdeny    <= 1'b0;
    end else if (q_en) begin
      r_idle_d   <= idle_d_nxt;
      r_qacceptn <= qacceptn_nxt;
      r_qdeny    <= qdeny_nxt;
    end
  end

`ifdef CG_CHECK
  a_cg_q: assert property (@(posedge clk) disable iff (!rst_n)
                           !q_en |-> ({idle_d_nxt, qacceptn_nxt, qdeny_nxt} ==
                                      {r_idle_d, r_qacceptn, r_qdeny}))
    else $error("a_cg_q: group enable is 0 while its next state differs");
`endif

  assign qacceptn_o = r_qacceptn;
  assign qdeny_o    = r_qdeny;

endmodule

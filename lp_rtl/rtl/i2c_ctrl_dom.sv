//-----------------------------------------------------------------------------
// i2c_ctrl_dom - switchable power domain PD_CTRL
//   Controller engine + CMD FIFO + CRX FIFO.
//
//   Boundary rule (power gating): every output is "active high, inactive 0",
//   so one clamp-0 isolation strategy covers the domain (UPF set_isolation /
//   lp_iso). With the domain held in reset all outputs are 0, which is also
//   the value the reference design shows in the state the domain is switched
//   off in (C_IDLE, CMD and CRX empty).
//     cmd_nempty / crx_nempty : FIFO not empty (instead of "empty")
//     busy                    : controller not quiescent (Q-Channel)
//     stay_on                 : controller not at its idle fixed point
//
//   clk_en (power sequencer) gates the domain clock as a whole; the register
//   groups inside are clock-gated further (two-level gating).
//-----------------------------------------------------------------------------
module i2c_ctrl_dom
  import apb_i2c_pkg::*;
#(
  parameter int FIFO_DEPTH = 16,
  parameter bit CG_EN      = 1'b1,
  parameter bit PG_EN      = 1'b0,
  parameter bit MEM_LATCH  = 1'b0
) (
  input  logic             clk,
  input  logic             rst_n,        // domain reset (PRESETn & sequencer)
  input  logic             cg_te,
  input  logic             clk_en,       // sequencer: domain clock allowed
  // configuration / control
  input  logic             en,
  input  logic             ctrl_en,
  input  logic             hs_en,
  input  logic             sb_en,
  input  logic [2:0]       mcode,
  input  logic             abort_req,
  input  logic             busclr_req,
  input  i2c_timing_t      tim_fs,
  input  i2c_timing_t      tim_hs,
  input  logic             tim_wr,
  // bus
  input  logic             scl_f,
  input  logic             sda_f,
  input  logic             stop_det,
  input  logic             bus_free,
  input  logic             hs_active,
  input  logic             scl_tout,
  input  logic             bus_err,
  // APB side of the FIFOs
  input  logic             cmd_push,
  input  logic [CMD_W-1:0] cmd_wdata,
  input  logic             cmd_sw_flush,
  input  logic             crx_pop,
  input  logic             crx_sw_flush,
  // outputs (all clamp 0)
  output logic             cmd_full,
  output logic             cmd_nempty,
  output logic [5:0]       cmd_lvl,
  output logic             crx_full,
  output logic             crx_nempty,
  output logic [5:0]       crx_lvl,
  output logic [8:0]       crx_rdata,
  output logic [5:0]       crx_last_pos,
  output logic             scl_oe,
  output logic             sda_oe,
  output logic             cs_en,
  output logic             owner,
  output logic             busclr_active,
  output logic             hold,
  output logic             busy,
  output logic             stay_on,
  output logic             abort_clr,
  output logic             busclr_clr,
  output logic             cmd_flush,
  output logic             ev_cmpl,
  output logic             ev_nack,
  output logic             ev_arb,
  output logic             ev_cmderr,
  output logic             ev_stall,
  output logic             ev_bcdone,
  output logic [6:0]       cstat_set
);

  //---------------------------------------------------------------------------
  // Domain clock
  //---------------------------------------------------------------------------
  logic dclk;

  if (PG_EN) begin : g_dclk
    lp_icg #(.CG_EN(1'b1)) u_icg_dom (.clk(clk), .en(clk_en), .te(cg_te), .gclk(dclk));
  end else begin : g_nodclk
    assign dclk = clk;
  end

  //---------------------------------------------------------------------------
  // FIFOs
  //---------------------------------------------------------------------------
  logic             cmd_pop, cmd_empty, crx_push, crx_empty;
  logic [CMD_W-1:0] cmd_rdata;
  logic [8:0]       crx_wdata;
  logic             ctrl_idle, ctrl_can_off;

  i2c_sync_fifo #(.WIDTH(CMD_W), .DEPTH(FIFO_DEPTH), .CG_EN(CG_EN), .MEM_LATCH(MEM_LATCH)) u_cmd_fifo (
    .clk    (dclk),       .rst_n  (rst_n),      .cg_te (cg_te),
    .flush  (cmd_sw_flush | cmd_flush),
    .push   (cmd_push),   .wdata  (cmd_wdata),  .wmark (1'b0),
    .pop    (cmd_pop),    .rdata  (cmd_rdata),
    .level  (cmd_lvl),    .full   (cmd_full),   .empty (cmd_empty), .nempty (cmd_nempty),
    .mpos   ()
  );

  i2c_sync_fifo #(.WIDTH(9), .DEPTH(FIFO_DEPTH), .MARK(1'b1), .CG_EN(CG_EN), .MEM_LATCH(MEM_LATCH)) u_crx_fifo (
    .clk    (dclk),       .rst_n  (rst_n),      .cg_te (cg_te),
    .flush  (crx_sw_flush),
    .push   (crx_push),   .wdata  (crx_wdata),  .wmark (crx_wdata[8]),
    .pop    (crx_pop),    .rdata  (crx_rdata),
    .level  (crx_lvl),    .full   (crx_full),   .empty (crx_empty), .nempty (crx_nempty),
    .mpos   (crx_last_pos)
  );

  //---------------------------------------------------------------------------
  // Controller
  //---------------------------------------------------------------------------
  i2c_ctrl #(.CG_EN(CG_EN)) u_ctrl (
    .clk           (dclk),
    .rst_n         (rst_n),
    .cg_te         (cg_te),
    .en            (en),
    .ctrl_en       (ctrl_en),
    .hs_en         (hs_en),
    .sb_en         (sb_en),
    .mcode         (mcode),
    .abort_req     (abort_req),
    .busclr_req    (busclr_req),
    .tim_fs        (tim_fs),
    .tim_hs        (tim_hs),
    .tim_wr        (tim_wr),
    .cmd_empty     (cmd_empty),
    .cmd_rdata     (cmd_rdata),
    .cmd_pop       (cmd_pop),
    .cmd_flush     (cmd_flush),
    .crx_full      (crx_full),
    .crx_push      (crx_push),
    .crx_wdata     (crx_wdata),
    .scl_f         (scl_f),
    .sda_f         (sda_f),
    .stop_det      (stop_det),
    .bus_free      (bus_free),
    .hs_active     (hs_active),
    .scl_tout      (scl_tout),
    .bus_err       (bus_err),
    .scl_oe        (scl_oe),
    .sda_oe        (sda_oe),
    .cs_en         (cs_en),
    .owner         (owner),
    .busclr_active (busclr_active),
    .hold          (hold),
    .idle          (ctrl_idle),
    .can_off       (ctrl_can_off),
    .abort_clr     (abort_clr),
    .busclr_clr    (busclr_clr),
    .ev_cmpl       (ev_cmpl),
    .ev_nack       (ev_nack),
    .ev_arb        (ev_arb),
    .ev_cmderr     (ev_cmderr),
    .ev_stall      (ev_stall),
    .ev_bcdone     (ev_bcdone),
    .cstat_set     (cstat_set)
  );

  assign busy    = ~ctrl_idle;
  assign stay_on = ~ctrl_can_off;

endmodule

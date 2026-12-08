//-----------------------------------------------------------------------------
// i2c_tgt_dom - switchable power domain PD_TGT
//   Target engine + TTX FIFO + TRX FIFO.
//
//   Boundary rule as in i2c_ctrl_dom: every output is "inactive 0", one
//   clamp-0 isolation strategy covers the domain; in reset all outputs are 0,
//   equal to the reference values in the state the domain is switched off in
//   (T_IDLE, TTX and TRX empty, target disabled).
//     ttx_nempty / trx_nempty : FIFO not empty
//     stay_on                 : target not at its idle fixed point
//-----------------------------------------------------------------------------
module i2c_tgt_dom
  import apb_i2c_pkg::*;
#(
  parameter int FIFO_DEPTH = 16,
  parameter bit CG_EN      = 1'b1,
  parameter bit PG_EN      = 1'b0,
  parameter bit MEM_LATCH  = 1'b0
) (
  input  logic        clk,
  input  logic        rst_n,        // domain reset (PRESETn & sequencer)
  input  logic        cg_te,
  input  logic        clk_en,       // sequencer: domain clock allowed
  // configuration / control
  input  logic        en,
  input  logic        soft_rst,
  input  logic        tgt_en,
  input  logic [6:0]  addr0,
  input  logic        addr0_en,
  input  logic [6:0]  addr1,
  input  logic        addr1_en,
  input  logic        gc_en,
  input  logic        nostretch,
  input  logic        tnack,
  input  logic        devid_en,
  input  logic [23:0] devid,
  input  logic [15:0] t_hddat,
  input  logic [15:0] t_sudat,
  // bus
  input  logic        scl_f,
  input  logic        sda_f,
  input  logic        scl_rise,
  input  logic        scl_fall,
  input  logic        start_det,
  input  logic        stop_det,
  input  logic        bus_busy,
  input  logic        scl_tout,
  input  logic        ctrl_owner,
  input  logic        is_sr,
  // APB side of the FIFOs
  input  logic        ttx_push,
  input  logic [7:0]  ttx_wdata,
  input  logic        ttx_sw_flush,
  input  logic        trx_pop,
  input  logic        trx_sw_flush,
  // outputs (all clamp 0)
  output logic        ttx_full,
  output logic        ttx_nempty,
  output logic [5:0]  ttx_lvl,
  output logic        trx_full,
  output logic        trx_nempty,
  output logic [5:0]  trx_lvl,
  output logic [9:0]  trx_rdata,
  output logic [5:0]  trx_stop_pos,
  output logic        scl_oe,
  output logic        sda_oe,
  output logic        ev_tx_req,
  output logic        ev_taddr,
  output logic        ev_tstop,
  output logic        ev_ttx_done,
  output logic        ev_gc_swrst,
  output logic        ev_trx_ovf,
  output logic        ev_ttx_unf,
  output logic        active,
  output logic        hold,
  output logic        devid_armed,
  output logic        tstat_upd,
  output logic [6:0]  tstat_addr,
  output logic        tstat_rw,
  output logic        tstat_gc,
  output logic        tstat_a1,
  output logic        stay_on
);

  localparam logic [5:0] DEPTH6 = 6'(FIFO_DEPTH);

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
  logic       ttx_pop, ttx_empty, trx_push, trx_empty;
  logic [7:0] ttx_rdata;
  logic [9:0] trx_wdata;
  logic       tgt_can_off;

  i2c_sync_fifo #(.WIDTH(8), .DEPTH(FIFO_DEPTH), .CG_EN(CG_EN), .MEM_LATCH(MEM_LATCH)) u_ttx_fifo (
    .clk    (dclk),       .rst_n  (rst_n),      .cg_te (cg_te),
    .flush  (ttx_sw_flush),
    .push   (ttx_push),   .wdata  (ttx_wdata),  .wmark (1'b0),
    .pop    (ttx_pop),    .rdata  (ttx_rdata),
    .level  (ttx_lvl),    .full   (ttx_full),   .empty (ttx_empty), .nempty (ttx_nempty),
    .mpos   ()
  );

  i2c_sync_fifo #(.WIDTH(10), .DEPTH(FIFO_DEPTH), .MARK(1'b1), .CG_EN(CG_EN), .MEM_LATCH(MEM_LATCH)) u_trx_fifo (
    .clk    (dclk),       .rst_n  (rst_n),      .cg_te (cg_te),
    .flush  (trx_sw_flush),
    .push   (trx_push),   .wdata  (trx_wdata),  .wmark (trx_wdata[9:8] == TAG_STOP),
    .pop    (trx_pop),    .rdata  (trx_rdata),
    .level  (trx_lvl),    .full   (trx_full),   .empty (trx_empty), .nempty (trx_nempty),
    .mpos   (trx_stop_pos)
  );

  //---------------------------------------------------------------------------
  // Target
  //---------------------------------------------------------------------------
  i2c_tgt #(.CG_EN(CG_EN)) u_tgt (
    .clk         (dclk),
    .rst_n       (rst_n),
    .cg_te       (cg_te),
    .en          (en),
    .soft_rst    (soft_rst),
    .tgt_en      (tgt_en),
    .scl_f       (scl_f),
    .sda_f       (sda_f),
    .scl_rise    (scl_rise),
    .scl_fall    (scl_fall),
    .start_det   (start_det),
    .stop_det    (stop_det),
    .bus_busy    (bus_busy),
    .scl_tout    (scl_tout),
    .ctrl_owner  (ctrl_owner),
    .is_sr       (is_sr),
    .addr0       (addr0),
    .addr0_en    (addr0_en),
    .addr1       (addr1),
    .addr1_en    (addr1_en),
    .gc_en       (gc_en),
    .nostretch   (nostretch),
    .tnack       (tnack),
    .devid_en    (devid_en),
    .devid       (devid),
    .t_hddat     (t_hddat),
    .t_sudat     (t_sudat),
    .trx_free1   (~trx_full),
    .trx_free2   (trx_lvl <= (DEPTH6 - 6'd2)),
    .trx_push    (trx_push),
    .trx_wdata   (trx_wdata),
    .ttx_empty   (ttx_empty),
    .ttx_rdata   (ttx_rdata),
    .ttx_pop     (ttx_pop),
    .scl_oe      (scl_oe),
    .sda_oe      (sda_oe),
    .ev_tx_req   (ev_tx_req),
    .ev_taddr    (ev_taddr),
    .ev_tstop    (ev_tstop),
    .ev_ttx_done (ev_ttx_done),
    .ev_gc_swrst (ev_gc_swrst),
    .ev_trx_ovf  (ev_trx_ovf),
    .ev_ttx_unf  (ev_ttx_unf),
    .active      (active),
    .hold        (hold),
    .devid_armed (devid_armed),
    .tstat_upd   (tstat_upd),
    .tstat_addr  (tstat_addr),
    .tstat_rw    (tstat_rw),
    .tstat_gc    (tstat_gc),
    .tstat_a1    (tstat_a1),
    .can_off     (tgt_can_off)
  );

  assign stay_on = ~tgt_can_off;

endmodule

//-----------------------------------------------------------------------------
// apb_i2c - low-power edition, top level
//   APB4 I2C Controller / Target IP. Same ports, same registers and, with the
//   default parameters, cycle-identical behaviour at every port as the
//   reference RTL (rtl/apb_i2c.sv).
//
// Power architecture
//
//   PD_AON  (always on)   : APB register file, input filters, bus monitor,
//                           DMA channel, Q-Channel, power sequencers, output
//                           and status flops
//   PD_CTRL (switchable)  : u_ctrl_dom = controller + CMD FIFO + CRX FIFO
//   PD_TGT  (switchable)  : u_tgt_dom  = target     + TTX FIFO + TRX FIFO
//
//   PG_EN = 0 (default): one supply, the two domains are always on; all
//   low-power measures are clock gating and switching-activity reduction:
//     - ~40 register groups behind ICGs, two-level gating (CSR write root,
//       FIFO write root, domain root), per-row FIFO gating, data-driven
//       (self-gated) output / status flops
//     - exact gating enables (the clock runs only when a value changes),
//       checked in simulation by LP_CG_CHK (+define+LP_CG_CHECK)
//     - counters that stop when their value can no longer be observed
//     - APB operand isolation, shared comparators, low-toggle FSM codes
//   PG_EN = 1: additionally autonomous power gating of PD_CTRL and PD_TGT
//   (i2c_pmu). A domain is switched off HYST cycles after it is no longer
//   needed and only in a state its reset state reproduces exactly (FSM idle,
//   FIFOs empty), so no retention is needed. An APB access that needs a
//   domain that is off (CMD / TTXDATA write, CTRL write of ABORT / BUSCLR or
//   enabling the target) is held with PREADY = 0 until the domain is on.
//
//   Power states (see README / UPF)
//     ALL_ON              controller and target working
//     CTRL_ON  / TGT_OFF  controller-only use, target disabled and drained
//     TGT_ON   / CTRL_OFF target enabled, no controller command pending
//     CORE_OFF            IP idle (or disabled): only PD_AON powered
//     + PCLK stopped through the Q-Channel in any of them (Q_STOPPED)
//
// Domain boundary
//   Every output of a switchable domain is "inactive 0" (clamp-0 isolation,
//   one strategy per domain). Without UPF simulation the domain is simply
//   held in reset while off, which drives the same 0s; +define+LP_RTL_ISO
//   adds explicit isolation gates (lp_iso) in this module, for flows without
//   UPF support.
//
// Parameters (in addition to the reference ones)
//   CG_EN     : 1 = clock gating (ICGs); 0 = reference enable-flop structure
//   PG_EN     : 1 = power gating of PD_CTRL / PD_TGT (needs the UPF)
//   PG_HYST   : idle cycles before a domain is switched off (1..256)
//   PG_PWRUP  : cycles from switch-on to reset release (1..256)
//   MEM_LATCH : 1 = latch-based FIFO storage (standard-cell memory)
//   DFT       : +define+LP_DFT adds input dft_cg_te (ICG test enable)
//-----------------------------------------------------------------------------
module apb_i2c
  import apb_i2c_pkg::*;
#(
  parameter int          FIFO_DEPTH = 16,                // 4, 8, 16, 32
  parameter int          APB_AW     = 12,
  parameter logic [23:0] DEVID_RST  = 24'h000000,
  parameter logic [31:0] VERSION    = 32'h0002_0200,
  parameter logic        QREQN_RST  = 1'b1,              // QREQn level during PRESETn
  parameter bit          CG_EN      = 1'b1,
  parameter bit          PG_EN      = 1'b0,
  parameter int          PG_HYST    = 32,
  parameter int          PG_PWRUP   = 4,
  parameter bit          MEM_LATCH  = 1'b0
) (
  // APB4
  input  logic              PCLK,
  input  logic              PRESETn,
  input  logic              PSEL,
  input  logic              PENABLE,
  input  logic              PWRITE,
  input  logic [APB_AW-1:0] PADDR,
  input  logic [31:0]       PWDATA,
  input  logic [3:0]        PSTRB,
  input  logic [2:0]        PPROT,
  output logic [31:0]       PRDATA,
  output logic              PREADY,
  output logic              PSLVERR,
  // I2C pads
  input  logic              scl_i,
  output logic              scl_oe_o,
  input  logic              sda_i,
  output logic              sda_oe_o,
  output logic              scl_cs_en_o,
  output logic              hs_mode_o,
  // interrupts
  output logic              irq_o,
  output logic              irq_ctrl_o,
  output logic              irq_tgt_o,
  output logic              irq_err_o,
  // DMA request / acknowledge (4-phase handshake with type qualifiers)
  output logic              dma_req_o,
  output logic [1:0]        dma_req_type_o,
  input  logic              dma_ack_i,
  input  logic [1:0]        dma_ack_type_i,
  // DMA end of operation, DMAC -> IP (4-phase handshake or pulse)
  input  logic              dma_end_req_i,
  output logic              dma_end_ack_o,
  // status for SoC logic (registered, spec 3.5)
  output logic              debug_bus_busy_o,
  output logic              debug_ctrl_active_o,
  output logic              debug_ctrl_hold_o,
  output logic              debug_tgt_active_o,
  output logic              debug_tgt_hold_o,
  output logic [1:0]        debug_dma_sel_o,
  output logic [21:0]       debug_intr_stat_o,
  // Arm LPI Q-Channel (clock gating of PCLK)
  input  logic              QREQn,          // asynchronous
  output logic              QACCEPTn,
  output logic              QDENY,
  output logic              QACTIVE         // asynchronous (combinational) hint
`ifdef LP_DFT
  ,
  input  logic              dft_cg_te       // scan: all clock gates open
`endif
);

  //---------------------------------------------------------------------------
  // Parameter checks (elaboration time)
  //---------------------------------------------------------------------------
  if (!((FIFO_DEPTH == 4) || (FIFO_DEPTH == 8) || (FIFO_DEPTH == 16) || (FIFO_DEPTH == 32))) begin : g_bad_depth
    $fatal(1, "apb_i2c: FIFO_DEPTH must be 4, 8, 16 or 32");
  end
  if (APB_AW != 12) begin : g_bad_aw
    $fatal(1, "apb_i2c: APB_AW must be 12");
  end

  localparam logic [5:0] DEPTH6 = 6'(FIFO_DEPTH);

  logic cg_te;
`ifdef LP_DFT
  assign cg_te = dft_cg_te;
`else
  assign cg_te = 1'b0;
`endif

  //---------------------------------------------------------------------------
  // Domain boundary signals (all inactive 0, clamp-0 isolation)
  //---------------------------------------------------------------------------
  typedef struct packed {
    logic             cmd_full;
    logic             cmd_nempty;
    logic [5:0]       cmd_lvl;
    logic             crx_full;
    logic             crx_nempty;
    logic [5:0]       crx_lvl;
    logic [8:0]       crx_rdata;
    logic [5:0]       crx_last_pos;
    logic             scl_oe;
    logic             sda_oe;
    logic             cs_en;
    logic             owner;
    logic             busclr_active;
    logic             hold;
    logic             busy;
    logic             stay_on;
    logic             abort_clr;
    logic             busclr_clr;
    logic             cmd_flush;
    logic             ev_cmpl;
    logic             ev_nack;
    logic             ev_arb;
    logic             ev_cmderr;
    logic             ev_stall;
    logic             ev_bcdone;
    logic [6:0]       cstat_set;
  } ctrl_dom_out_t;

  typedef struct packed {
    logic             ttx_full;
    logic             ttx_nempty;
    logic [5:0]       ttx_lvl;
    logic             trx_full;
    logic             trx_nempty;
    logic [5:0]       trx_lvl;
    logic [9:0]       trx_rdata;
    logic [5:0]       trx_stop_pos;
    logic             scl_oe;
    logic             sda_oe;
    logic             ev_tx_req;
    logic             ev_taddr;
    logic             ev_tstop;
    logic             ev_ttx_done;
    logic             ev_gc_swrst;
    logic             ev_trx_ovf;
    logic             ev_ttx_unf;
    logic             active;
    logic             hold;
    logic             devid_armed;
    logic             tstat_upd;
    logic [6:0]       tstat_addr;
    logic             tstat_rw;
    logic             tstat_gc;
    logic             tstat_a1;
    logic             stay_on;
  } tgt_dom_out_t;

  ctrl_dom_out_t cdo_raw, cdo;     // PD_CTRL outputs before / after isolation
  tgt_dom_out_t  tdo_raw, tdo;     // PD_TGT  outputs before / after isolation

  //---------------------------------------------------------------------------
  // Signals
  //---------------------------------------------------------------------------
  // configuration (CSR)
  logic        cfg_en, cfg_ctrl_en, cfg_tgt_en, cfg_hs_en, cfg_sb_en;
  logic        abort_req, busclr_req, swrst;
  logic        sw_flush_cmd, sw_flush_crx, sw_flush_ttx, sw_flush_trx;
  logic [5:0]  thr_cmd, thr_crx, thr_ttx, thr_trx;
  logic [6:0]  taddr0, taddr1;
  logic        taddr0_en, taddr1_en;
  logic        gc_en, nostretch, tnack, devid_en;
  logic [2:0]  mcode;
  i2c_timing_t tim_fs, tim_hs;
  logic        tim_wr;
  logic [15:0] fs_tbuf;
  logic [7:0]  spklen_fs, spklen_hs;
  logic        tout_en;
  logic [23:0] tout_val;
  logic [15:0] idle_val;
  logic [23:0] devid;
  logic        ovrd_en, scl_ovrd, sda_ovrd;
  logic        dma_en, dma_pfc_cfg, dma_end_en_cfg, dma_clr;
  logic [1:0]  dma_sel;
  logic [5:0]  dma_blk_cfg;
  logic        core_en;

  // FIFO access from APB
  logic             cmd_push, crx_pop, ttx_push, trx_pop;
  logic [CMD_W-1:0] cmd_wdata;
  logic [7:0]       ttx_wdata;
  logic [3:0]       lvl_irq;

  // bus
  logic        scl_f, sda_f;
  logic        scl_rise, scl_fall, sda_rise, sda_fall;
  logic        start_det, stop_det, bus_busy, bus_free, hs_active, hs_det;
  logic        bus_err, scl_tout;
  logic        bus_idle;
  logic        tgt_is_sr;
  logic [7:0]  spklen;

  // DMA
  logic [5:0]  dma_avail, dma_lpos;
  logic        dma_done, dma_deny, dma_end_ev, dma_idle;
  dma_state_t  dma_state;

  // misc
  logic [IR_W-1:0] hw_ev;
  logic [IR_W-1:0] intr_stat;
  logic        scl_oe_nxt, sda_oe_nxt, cs_en_nxt;

  // power control
  //   iso / sw_on are used by the UPF (isolation enable, switch control):
  //   kept through synthesis although no RTL logic reads them
  logic        ctrl_ready, ctrl_rst_n_pmu, ctrl_clk_en, ctrl_pmu_busy;
  logic        tgt_ready,  tgt_rst_n_pmu,  tgt_clk_en,  tgt_pmu_busy;
  (* keep = "true" *) logic ctrl_iso, ctrl_sw_on;
  (* keep = "true" *) logic tgt_iso,  tgt_sw_on;
  logic        ctrl_rst_n, tgt_rst_n;
  logic        need_ctrl, need_tgt;
  logic        wake_ctrl_acc, wake_tgt_acc;
  logic        pg_hold;

  // Q-Channel
  logic        qch_idle;        // core quiescent (APB access not included)
  logic        r_qch_busy;
  logic        apb_penable;

  function automatic logic [5:0] thr_clamp(input logic [5:0] v);
    return (v >= DEPTH6) ? (DEPTH6 - 6'd1) : v;
  endfunction

  //---------------------------------------------------------------------------
  // APB / CSR
  //   Transfers complete only while the Q-Channel is not stopped and no
  //   domain needed by the access is being switched on: PREADY = QACCEPTn
  //   (and not pg_hold). The access strobe seen by the register file is
  //   qualified by PREADY so that a stretched access phase acts exactly once.
  //---------------------------------------------------------------------------
  assign PREADY      = QACCEPTn & ~pg_hold;
  assign apb_penable = PENABLE & PREADY;

  i2c_regs #(
    .FIFO_DEPTH (FIFO_DEPTH),
    .DEVID_RST  (DEVID_RST),
    .VERSION    (VERSION),
    .CG_EN      (CG_EN)
  ) u_regs (
    .PCLK              (PCLK),
    .PRESETn           (PRESETn),
    .cg_te             (cg_te),
    .PSEL              (PSEL),
    .PENABLE           (apb_penable),
    .PWRITE            (PWRITE),
    .PADDR             (PADDR),
    .PWDATA            (PWDATA),
    .PSTRB             (PSTRB),
    .PRDATA            (PRDATA),
    .PSLVERR           (PSLVERR),
    .cfg_en            (cfg_en),
    .cfg_ctrl_en       (cfg_ctrl_en),
    .cfg_tgt_en        (cfg_tgt_en),
    .cfg_hs_en         (cfg_hs_en),
    .cfg_sb_en         (cfg_sb_en),
    .abort_req         (abort_req),
    .busclr_req        (busclr_req),
    .swrst             (swrst),
    .flush_cmd         (sw_flush_cmd),
    .flush_crx         (sw_flush_crx),
    .flush_ttx         (sw_flush_ttx),
    .flush_trx         (sw_flush_trx),
    .thr_cmd           (thr_cmd),
    .thr_crx           (thr_crx),
    .thr_ttx           (thr_ttx),
    .thr_trx           (thr_trx),
    .taddr0            (taddr0),
    .taddr0_en         (taddr0_en),
    .taddr1            (taddr1),
    .taddr1_en         (taddr1_en),
    .gc_en             (gc_en),
    .nostretch         (nostretch),
    .tnack             (tnack),
    .devid_en          (devid_en),
    .mcode             (mcode),
    .tim_fs            (tim_fs),
    .tim_hs            (tim_hs),
    .tim_wr            (tim_wr),
    .fs_tbuf           (fs_tbuf),
    .spklen_fs         (spklen_fs),
    .spklen_hs         (spklen_hs),
    .tout_en           (tout_en),
    .tout_val          (tout_val),
    .idle_val          (idle_val),
    .devid             (devid),
    .ovrd_en           (ovrd_en),
    .scl_ovrd          (scl_ovrd),
    .sda_ovrd          (sda_ovrd),
    .dma_en            (dma_en),
    .dma_pfc           (dma_pfc_cfg),
    .dma_sel           (dma_sel),
    .dma_blk           (dma_blk_cfg),
    .dma_end_en        (dma_end_en_cfg),
    .dma_clr           (dma_clr),
    .cmd_push          (cmd_push),
    .cmd_wdata         (cmd_wdata),
    .cmd_full          (cdo.cmd_full),
    .cmd_empty         (~cdo.cmd_nempty),
    .crx_pop           (crx_pop),
    .crx_rdata         (cdo.crx_rdata),
    .crx_full          (cdo.crx_full),
    .crx_empty         (~cdo.crx_nempty),
    .ttx_push          (ttx_push),
    .ttx_wdata         (ttx_wdata),
    .ttx_full          (tdo.ttx_full),
    .ttx_empty         (~tdo.ttx_nempty),
    .trx_pop           (trx_pop),
    .trx_rdata         (tdo.trx_rdata),
    .trx_full          (tdo.trx_full),
    .trx_empty         (~tdo.trx_nempty),
    .cmd_lvl           (cdo.cmd_lvl),
    .crx_lvl           (cdo.crx_lvl),
    .ttx_lvl           (tdo.ttx_lvl),
    .trx_lvl           (tdo.trx_lvl),
    .st_bus_busy       (bus_busy),
    .st_ctrl_active    (cdo.owner | cdo.busclr_active),
    .st_ctrl_hold      (cdo.hold),
    .st_tgt_active     (tdo.active),
    .st_tgt_hold       (tdo.hold),
    .st_hs_active      (hs_active),
    .st_busclr         (cdo.busclr_active),
    .mon_scl           (scl_f),
    .mon_sda           (sda_f),
    .mon_scl_oe        (scl_oe_o),
    .mon_sda_oe        (sda_oe_o),
    .tstat_upd         (tdo.tstat_upd),
    .tstat_addr        (tdo.tstat_addr),
    .tstat_rw          (tdo.tstat_rw),
    .tstat_gc          (tdo.tstat_gc),
    .tstat_a1          (tdo.tstat_a1),
    .tstat_devid_armed (tdo.devid_armed),
    .lvl_irq           (lvl_irq),
    .hw_ev             (hw_ev),
    .cstat_set         (cdo.cstat_set),
    .abort_clr         (cdo.abort_clr),
    .busclr_clr        (cdo.busclr_clr),
    .cmd_dma_clr       (cdo.cmd_flush),
    .dma_req           (dma_req_o),
    .dma_busy          (dma_state != D_IDLE),
    .dma_done          (dma_done),
    .dma_deny          (dma_deny),
    .dma_end           (dma_end_ev),
    .intr_stat         (intr_stat),
    .irq_o             (irq_o),
    .irq_ctrl_o        (irq_ctrl_o),
    .irq_tgt_o         (irq_tgt_o),
    .irq_err_o         (irq_err_o)
  );

  // core enable: CTRL.EN and not in the software reset cycle
  assign core_en = cfg_en & ~swrst;

  // threshold (level) interrupts {TTX_THR, TRX_THR, CRX_THR, CMD_THR}
  assign lvl_irq = {(tdo.ttx_lvl <= thr_clamp(thr_ttx)),
                    (tdo.trx_lvl >  thr_clamp(thr_trx)),
                    (cdo.crx_lvl >  thr_clamp(thr_crx)),
                    (cdo.cmd_lvl <= thr_clamp(thr_cmd))};

  //---------------------------------------------------------------------------
  // Input conditioning and bus monitor (always on)
  //---------------------------------------------------------------------------
  assign spklen = hs_active ? spklen_hs : spklen_fs;

  i2c_in_filter #(.CG_EN(CG_EN)) u_scl_filt (
    .clk    (PCLK),     .rst_n  (PRESETn),  .cg_te (cg_te), .din  (scl_i),
    .spklen (spklen),
    .dout   (scl_f),    .rise   (scl_rise), .fall  (scl_fall)
  );

  i2c_in_filter #(.CG_EN(CG_EN)) u_sda_filt (
    .clk    (PCLK),     .rst_n  (PRESETn),  .cg_te (cg_te), .din  (sda_i),
    .spklen (spklen),
    .dout   (sda_f),    .rise   (sda_rise), .fall  (sda_fall)
  );

  i2c_bus_mon #(.CG_EN(CG_EN)) u_bus_mon (
    .clk           (PCLK),
    .rst_n         (PRESETn),
    .cg_te         (cg_te),
    .en            (core_en),
    .busclr_active (cdo.busclr_active),
    .scl_f         (scl_f),
    .sda_f         (sda_f),
    .scl_rise      (scl_rise),
    .scl_fall      (scl_fall),
    .sda_rise      (sda_rise),
    .sda_fall      (sda_fall),
    .tbuf          (fs_tbuf),
    .idle_val      (idle_val),
    .tout_en       (tout_en),
    .tout_val      (tout_val),
    .start_det     (start_det),
    .stop_det      (stop_det),
    .bus_busy      (bus_busy),
    .bus_free      (bus_free),
    .idle          (bus_idle),
    .hs_active     (hs_active),
    .hs_det        (hs_det),
    .bus_err       (bus_err),
    .scl_tout      (scl_tout),
    .tgt_is_sr     (tgt_is_sr)
  );

  //---------------------------------------------------------------------------
  // Power sequencers (always on; constant "on" outputs when PG_EN = 0)
  //
  //   Wake accesses (APB transfers that need a domain, decoded in the setup
  //   phase so that the access phase can already be held):
  //     PD_CTRL : CMD write; CTRL write setting ABORT or BUSCLR
  //     PD_TGT  : TTXDATA write; CTRL write with EN = TGT_EN = 1
  //   A domain is needed while
  //     - a wake access is in progress, or its request (ABORT, BUSCLR,
  //       EN & TGT_EN) is pending in the CSRs (always-on signals), or
  //     - it is on and not at its idle fixed point or holds FIFO data
  //       (domain signals, used only while the domain is ready)
  //   Reads of a domain that is off need no wake-up: its FIFOs are empty and
  //   its status is 0, which the clamp values reproduce.
  //---------------------------------------------------------------------------
  localparam logic [9:0] W_CTRL    = 10'h000;
  localparam logic [9:0] W_CMD     = 10'h007;
  localparam logic [9:0] W_TTXDATA = 10'h009;

  logic [9:0] apb_word;
  assign apb_word = PADDR[11:2];

  assign wake_ctrl_acc = PSEL & PWRITE &
                         (((apb_word == W_CMD) & (|PSTRB)) |
                          ((apb_word == W_CTRL) & PSTRB[2] & (PWDATA[16] | PWDATA[17])));
  assign wake_tgt_acc  = PSEL & PWRITE &
                         (((apb_word == W_TTXDATA) & (|PSTRB)) |
                          ((apb_word == W_CTRL) & PSTRB[0] & PWDATA[0] & PWDATA[2]));

  assign need_ctrl = wake_ctrl_acc | abort_req | busclr_req |
                     (ctrl_ready & (cdo.stay_on | cdo.cmd_nempty | cdo.crx_nempty));
  assign need_tgt  = wake_tgt_acc | (cfg_en & cfg_tgt_en) |
                     (tgt_ready & (tdo.stay_on | tdo.ttx_nempty | tdo.trx_nempty));

  (* keep_hierarchy = "yes" *)
  i2c_pmu #(.PG_EN(PG_EN), .HYST(PG_HYST), .PWRUP(PG_PWRUP), .CG_EN(CG_EN)) u_pmu_ctrl (
    .clk       (PCLK),         .rst_n  (PRESETn),    .cg_te   (cg_te),
    .need      (need_ctrl),
    .ready     (ctrl_ready),   .iso_en (ctrl_iso),   .dom_rst_n (ctrl_rst_n_pmu),
    .clk_en    (ctrl_clk_en),  .sw_on  (ctrl_sw_on), .busy    (ctrl_pmu_busy)
  );

  (* keep_hierarchy = "yes" *)
  i2c_pmu #(.PG_EN(PG_EN), .HYST(PG_HYST), .PWRUP(PG_PWRUP), .CG_EN(CG_EN)) u_pmu_tgt (
    .clk       (PCLK),         .rst_n  (PRESETn),    .cg_te   (cg_te),
    .need      (need_tgt),
    .ready     (tgt_ready),    .iso_en (tgt_iso),    .dom_rst_n (tgt_rst_n_pmu),
    .clk_en    (tgt_clk_en),   .sw_on  (tgt_sw_on),  .busy    (tgt_pmu_busy)
  );

  assign ctrl_rst_n = PRESETn & ctrl_rst_n_pmu;
  assign tgt_rst_n  = PRESETn & tgt_rst_n_pmu;

  // hold the access phase of a wake access until the domain is ready
  if (PG_EN) begin : g_pg_hold
    logic r_pg_hold;

    always_ff @(posedge PCLK or negedge PRESETn) begin : p_pg_hold
      if (!PRESETn) r_pg_hold <= 1'b0;
      else          r_pg_hold <= (wake_ctrl_acc & ~ctrl_ready) | (wake_tgt_acc & ~tgt_ready);
    end

    assign pg_hold = r_pg_hold;
  end else begin : g_no_pg_hold
    assign pg_hold = 1'b0;
  end

  //---------------------------------------------------------------------------
  // PD_CTRL: controller + CMD FIFO + CRX FIFO
  //---------------------------------------------------------------------------
  (* keep_hierarchy = "yes" *)
  i2c_ctrl_dom #(
    .FIFO_DEPTH (FIFO_DEPTH),
    .CG_EN      (CG_EN),
    .PG_EN      (PG_EN),
    .MEM_LATCH  (MEM_LATCH)
  ) u_ctrl_dom (
    .clk           (PCLK),
    .rst_n         (ctrl_rst_n),
    .cg_te         (cg_te),
    .clk_en        (ctrl_clk_en),
    .en            (core_en),
    .ctrl_en       (cfg_ctrl_en),
    .hs_en         (cfg_hs_en),
    .sb_en         (cfg_sb_en),
    .mcode         (mcode),
    .abort_req     (abort_req),
    .busclr_req    (busclr_req),
    .tim_fs        (tim_fs),
    .tim_hs        (tim_hs),
    .tim_wr        (tim_wr),
    .scl_f         (scl_f),
    .sda_f         (sda_f),
    .stop_det      (stop_det),
    .bus_free      (bus_free),
    .hs_active     (hs_active),
    .scl_tout      (scl_tout),
    .bus_err       (bus_err),
    .cmd_push      (cmd_push),
    .cmd_wdata     (cmd_wdata),
    .cmd_sw_flush  (sw_flush_cmd | swrst),
    .crx_pop       (crx_pop),
    .crx_sw_flush  (sw_flush_crx | swrst),
    .cmd_full      (cdo_raw.cmd_full),
    .cmd_nempty    (cdo_raw.cmd_nempty),
    .cmd_lvl       (cdo_raw.cmd_lvl),
    .crx_full      (cdo_raw.crx_full),
    .crx_nempty    (cdo_raw.crx_nempty),
    .crx_lvl       (cdo_raw.crx_lvl),
    .crx_rdata     (cdo_raw.crx_rdata),
    .crx_last_pos  (cdo_raw.crx_last_pos),
    .scl_oe        (cdo_raw.scl_oe),
    .sda_oe        (cdo_raw.sda_oe),
    .cs_en         (cdo_raw.cs_en),
    .owner         (cdo_raw.owner),
    .busclr_active (cdo_raw.busclr_active),
    .hold          (cdo_raw.hold),
    .busy          (cdo_raw.busy),
    .stay_on       (cdo_raw.stay_on),
    .abort_clr     (cdo_raw.abort_clr),
    .busclr_clr    (cdo_raw.busclr_clr),
    .cmd_flush     (cdo_raw.cmd_flush),
    .ev_cmpl       (cdo_raw.ev_cmpl),
    .ev_nack       (cdo_raw.ev_nack),
    .ev_arb        (cdo_raw.ev_arb),
    .ev_cmderr     (cdo_raw.ev_cmderr),
    .ev_stall      (cdo_raw.ev_stall),
    .ev_bcdone     (cdo_raw.ev_bcdone),
    .cstat_set     (cdo_raw.cstat_set)
  );

  //---------------------------------------------------------------------------
  // PD_TGT: target + TTX FIFO + TRX FIFO
  //---------------------------------------------------------------------------
  (* keep_hierarchy = "yes" *)
  i2c_tgt_dom #(
    .FIFO_DEPTH (FIFO_DEPTH),
    .CG_EN      (CG_EN),
    .PG_EN      (PG_EN),
    .MEM_LATCH  (MEM_LATCH)
  ) u_tgt_dom (
    .clk          (PCLK),
    .rst_n        (tgt_rst_n),
    .cg_te        (cg_te),
    .clk_en       (tgt_clk_en),
    .en           (core_en),
    .soft_rst     (swrst),
    .tgt_en       (cfg_tgt_en),
    .addr0        (taddr0),
    .addr0_en     (taddr0_en),
    .addr1        (taddr1),
    .addr1_en     (taddr1_en),
    .gc_en        (gc_en),
    .nostretch    (nostretch),
    .tnack        (tnack),
    .devid_en     (devid_en),
    .devid        (devid),
    .t_hddat      (hs_active ? tim_hs.thd_dat : tim_fs.thd_dat),
    .t_sudat      (hs_active ? tim_hs.tsu_dat : tim_fs.tsu_dat),
    .scl_f        (scl_f),
    .sda_f        (sda_f),
    .scl_rise     (scl_rise),
    .scl_fall     (scl_fall),
    .start_det    (start_det),
    .stop_det     (stop_det),
    .bus_busy     (bus_busy),
    .scl_tout     (scl_tout),
    .ctrl_owner   (cdo.owner),
    .is_sr        (tgt_is_sr),
    .ttx_push     (ttx_push),
    .ttx_wdata    (ttx_wdata),
    .ttx_sw_flush (sw_flush_ttx | swrst),
    .trx_pop      (trx_pop),
    .trx_sw_flush (sw_flush_trx | swrst),
    .ttx_full     (tdo_raw.ttx_full),
    .ttx_nempty   (tdo_raw.ttx_nempty),
    .ttx_lvl      (tdo_raw.ttx_lvl),
    .trx_full     (tdo_raw.trx_full),
    .trx_nempty   (tdo_raw.trx_nempty),
    .trx_lvl      (tdo_raw.trx_lvl),
    .trx_rdata    (tdo_raw.trx_rdata),
    .trx_stop_pos (tdo_raw.trx_stop_pos),
    .scl_oe       (tdo_raw.scl_oe),
    .sda_oe       (tdo_raw.sda_oe),
    .ev_tx_req    (tdo_raw.ev_tx_req),
    .ev_taddr     (tdo_raw.ev_taddr),
    .ev_tstop     (tdo_raw.ev_tstop),
    .ev_ttx_done  (tdo_raw.ev_ttx_done),
    .ev_gc_swrst  (tdo_raw.ev_gc_swrst),
    .ev_trx_ovf   (tdo_raw.ev_trx_ovf),
    .ev_ttx_unf   (tdo_raw.ev_ttx_unf),
    .active       (tdo_raw.active),
    .hold         (tdo_raw.hold),
    .devid_armed  (tdo_raw.devid_armed),
    .tstat_upd    (tdo_raw.tstat_upd),
    .tstat_addr   (tdo_raw.tstat_addr),
    .tstat_rw     (tdo_raw.tstat_rw),
    .tstat_gc     (tdo_raw.tstat_gc),
    .tstat_a1     (tdo_raw.tstat_a1),
    .stay_on      (tdo_raw.stay_on)
  );

  //---------------------------------------------------------------------------
  // Isolation (clamp 0). Normally inserted from the UPF (set_isolation,
  // location parent); +define+LP_RTL_ISO instantiates it in the RTL instead.
  //---------------------------------------------------------------------------
`ifdef LP_RTL_ISO
  lp_iso #(.W($bits(ctrl_dom_out_t))) u_iso_ctrl (.iso(ctrl_iso), .din(cdo_raw), .dout(cdo));
  lp_iso #(.W($bits(tgt_dom_out_t)))  u_iso_tgt  (.iso(tgt_iso),  .din(tdo_raw), .dout(tdo));
`else
  assign cdo = cdo_raw;
  assign tdo = tdo_raw;
`endif

  //---------------------------------------------------------------------------
  // Interrupt events at INTR_STAT bit positions (bit 20 FIFO_ERR and bit 21
  // DMA_DONE are generated in i2c_regs; level bits 0, 1, 8, 9 are 0 here)
  //---------------------------------------------------------------------------
  always_comb begin : p_hw_ev
    hw_ev                 = '0;
    hw_ev[IR_CMPL]        = cdo.ev_cmpl;
    hw_ev[IR_NACK]        = cdo.ev_nack;
    hw_ev[IR_ARB_LOST]    = cdo.ev_arb;
    hw_ev[IR_CMD_ERR]     = cdo.ev_cmderr;
    hw_ev[IR_CMD_STALL]   = cdo.ev_stall;
    hw_ev[IR_BUSCLR_DONE] = cdo.ev_bcdone;
    hw_ev[IR_TX_REQ]      = tdo.ev_tx_req;
    hw_ev[IR_TADDR]       = tdo.ev_taddr;
    hw_ev[IR_TSTOP]       = tdo.ev_tstop;
    hw_ev[IR_TTX_DONE]    = tdo.ev_ttx_done;
    hw_ev[IR_GC_SWRST]    = tdo.ev_gc_swrst;
    hw_ev[IR_HS_DET]      = hs_det;
    hw_ev[IR_TRX_OVF]     = tdo.ev_trx_ovf;
    hw_ev[IR_TTX_UNF]     = tdo.ev_ttx_unf;
    hw_ev[IR_SCL_TOUT]    = scl_tout;
    hw_ev[IR_BUS_ERR]     = bus_err;
  end

  //---------------------------------------------------------------------------
  // DMA channel - FIFO selected by DMA_CTRL.SEL
  //   TX FIFOs (CMD, TTX): avail = free entries, DMAC is flow controller
  //   RX FIFOs (CRX, TRX): avail = entries, optional peripheral flow control
  //---------------------------------------------------------------------------
  always_comb begin : p_dma_mux
    unique case (dma_sel)
      2'd0:    begin dma_avail = DEPTH6 - cdo.cmd_lvl; dma_lpos = 6'd0;             end
      2'd1:    begin dma_avail = cdo.crx_lvl;          dma_lpos = cdo.crx_last_pos; end
      2'd2:    begin dma_avail = DEPTH6 - tdo.ttx_lvl; dma_lpos = 6'd0;             end
      default: begin dma_avail = tdo.trx_lvl;          dma_lpos = tdo.trx_stop_pos; end
    endcase
  end

  i2c_dma_ch #(.CG_EN(CG_EN)) u_dma_ch (
    .clk        (PCLK),
    .rst_n      (PRESETn),
    .cg_te      (cg_te),
    .en         (dma_en),
    .pfc        (dma_pfc_cfg & dma_sel[0]),                   // RX FIFOs only
    .end_en     (dma_end_en_cfg),
    .clr        (dma_clr),
    .blk        ((dma_blk_cfg > DEPTH6) ? DEPTH6 : dma_blk_cfg),
    .avail      (dma_avail),
    .lpos       (dma_lpos),
    .req_o      (dma_req_o),
    .req_type_o (dma_req_type_o),
    .ack_i      (dma_ack_i),
    .ack_type_i (dma_ack_type_i),
    .end_req_i  (dma_end_req_i),
    .end_ack_o  (dma_end_ack_o),
    .done       (dma_done),
    .deny       (dma_deny),
    .end_ev     (dma_end_ev),
    .idle       (dma_idle),
    .state      (dma_state)
  );

  //---------------------------------------------------------------------------
  // Output stage (registered, glitch free; self-gated)
  //---------------------------------------------------------------------------
  always_comb begin : p_out_nxt
    if (!cfg_en) begin
      scl_oe_nxt = ovrd_en & ~scl_ovrd;
      sda_oe_nxt = ovrd_en & ~sda_ovrd;
      cs_en_nxt  = 1'b0;
    end else begin
      scl_oe_nxt = cdo.scl_oe | (tdo.scl_oe & ~cdo.owner);
      sda_oe_nxt = cdo.sda_oe | (tdo.sda_oe & ~cdo.owner);
      cs_en_nxt  = cdo.cs_en & ~scl_oe_nxt;
    end
  end

  lp_sgreg #(.W(4), .CG_EN(CG_EN)) u_out (
    .clk (PCLK), .rst_n (PRESETn), .te (cg_te),
    .d   ({scl_oe_nxt, sda_oe_nxt, cs_en_nxt,   hs_active}),
    .q   ({scl_oe_o,   sda_oe_o,   scl_cs_en_o, hs_mode_o})
  );

  //---------------------------------------------------------------------------
  // Status outputs for SoC logic (registered: 1 PCLK after the internal value;
  // self-gated)
  //---------------------------------------------------------------------------
  lp_sgreg #(.W(29), .CG_EN(CG_EN)) u_status (
    .clk (PCLK), .rst_n (PRESETn), .te (cg_te),
    .d   ({bus_busy, cdo.owner | cdo.busclr_active, cdo.hold, tdo.active, tdo.hold,
           dma_sel, intr_stat}),
    .q   ({debug_bus_busy_o, debug_ctrl_active_o, debug_ctrl_hold_o, debug_tgt_active_o,
           debug_tgt_hold_o, debug_dma_sel_o, debug_intr_stat_o})
  );

  //---------------------------------------------------------------------------
  // Arm LPI Q-Channel (spec 3.8, 4.12)
  //   Quiescent: DMA idle (Q2), controller idle (Q3, Q4: no ABORT / BUSCLR /
  //   command pending - ABORT / BUSCLR are also checked here, from the
  //   always-on CSRs, for the cycles in which PD_CTRL is off), bus idle (Q5),
  //   target not addressed (Q4), no power sequence in progress; plus no APB
  //   access (Q1, PSEL at the u_qch input).
  //---------------------------------------------------------------------------
  assign qch_idle = dma_idle & ~cdo.busy & ~abort_req & ~busclr_req & bus_idle &
                    ~tdo.active & ~ctrl_pmu_busy & ~tgt_pmu_busy;

  i2c_qch #(.QREQN_RST(QREQN_RST)) u_qch (
    .clk        (PCLK),
    .rst_n      (PRESETn),
    .qreqn_i    (QREQn),
    .idle       (qch_idle & ~PSEL),
    .qacceptn_o (QACCEPTn),
    .qdeny_o    (QDENY)
  );

  lp_sgreg #(.W(1), .CG_EN(CG_EN)) u_qch_busy (
    .clk (PCLK), .rst_n (PRESETn), .te (cg_te),
    .d   (~qch_idle), .q (r_qch_busy)
  );

  // QACTIVE: registered "busy" plus the sources that must be seen while PCLK
  // is stopped (no further clock edge needed): APB access, DMA channel not
  // idle / DMAC end request, bus line low while stopped with CTRL.EN = 1
  assign QACTIVE = r_qch_busy | PSEL | ~dma_idle | (cfg_en & ~QACCEPTn & ~(scl_i & sda_i));

  //---------------------------------------------------------------------------
  // Unused
  //---------------------------------------------------------------------------
  logic unused_ok;
  assign unused_ok = ^{PPROT, ctrl_sw_on, tgt_sw_on, PADDR[1:0]};

endmodule

//-----------------------------------------------------------------------------
// i2c_regs (spec 3.6, 3.7, 4.8, 5) - cg_rtl
//   APB4 slave interface and CSR file of the I2C IP.
//   - zero wait state (PREADY at top level), PSLVERR on unmapped access
//     and on write-full / read-empty FIFO data registers
//   - interrupt status / enable / test, 4 registered IRQ outputs
//   - TSTAT is held here and updated by the target engine (tstat_upd)
//
// Register groups (one load enable each -> one clock gate each)
//   G_TIM  : timing registers TIM_* / HS_* / FILTER / BUSIDLE (272 flops),
//            enabled by a write to one of these words (while CTRL.EN = 0)
//   G_TGT  : TADDR, TCFG, HSCFG, DEVID, BUSMON (50 flops)
//   G_MISC : FIFO_CTRL, INTR_EN, TIMEOUT (71 flops)
//   G_CTRL : CTRL, ABORT, BUSCLR, tim_upd (8 flops), APB write of CTRL,
//            software reset, hardware clear, timing write
//   G_EVT  : INTR_STAT, CSTAT, TSTAT (33 flops), enabled by an event, a W1C
//            write or a software reset
//   G_DMA  : DMA_CTRL, DMA_BLK, DMA_STAT (14 flops)
//   G_IRQ  : IRQ outputs (4 flops), data-driven (enabled when the value
//            changes)
//   Inside a group, the byte lanes / fields that are not written keep their
//   value through a data select (wr_merge, AND / OR, no hold branch): the
//   tool sees one enable per group and inserts 7 clock gates for the whole register file
//   (one per byte lane would be ~50 gates, all on the free-running PCLK
//   tree). A configuration word is written a few times per session, so
//   clocking the whole group on such a write costs less than the clock pins
//   of the extra gates in every cycle.
//
// Other measures
//   - APB input operand isolation: PADDR / PWDATA / PSTRB are forced to 0
//     unless this slave is selected, so the address decoders, write-data
//     paths and the read multiplexer do not switch when the shared APB bus
//     carries transfers to other slaves.
//   - tim_upd: tells the controller when the timing registers have changed,
//     so it recomputes its STOP watchdog limits only then.
//-----------------------------------------------------------------------------
module i2c_regs
  import apb_i2c_pkg::*;
#(
  parameter int          FIFO_DEPTH = 16,
  parameter logic [23:0] DEVID_RST  = 24'h000000,
  parameter logic [31:0] VERSION    = 32'h0002_0200
) (
  input  logic             PCLK,
  input  logic             PRESETn,
  // APB4
  input  logic             PSEL,
  input  logic             PENABLE,
  input  logic             PWRITE,
  input  logic [11:0]      PADDR,
  input  logic [31:0]      PWDATA,
  input  logic [3:0]       PSTRB,
  output logic [31:0]      PRDATA,
  output logic             PSLVERR,
  // CTRL
  output logic             cfg_en,
  output logic             cfg_ctrl_en,
  output logic             cfg_tgt_en,
  output logic             cfg_hs_en,
  output logic             cfg_sb_en,
  output logic             abort_req,
  output logic             busclr_req,
  output logic             swrst,
  output logic             flush_cmd,
  output logic             flush_crx,
  output logic             flush_ttx,
  output logic             flush_trx,
  // FIFO thresholds (raw register values)
  output logic [5:0]       thr_cmd,
  output logic [5:0]       thr_crx,
  output logic [5:0]       thr_ttx,
  output logic [5:0]       thr_trx,
  // target configuration
  output logic [6:0]       taddr0,
  output logic             taddr0_en,
  output logic [6:0]       taddr1,
  output logic             taddr1_en,
  output logic             gc_en,
  output logic             nostretch,
  output logic             tnack,
  output logic             devid_en,
  output logic [2:0]       mcode,
  // timing (raw register values)
  output i2c_timing_t      tim_fs,
  output i2c_timing_t      tim_hs,
  output logic             tim_upd,     // TIM_SCL / TIM_STO / HS_SCL / HS_STO written in the previous cycle (1 after reset)
  output logic [15:0]      fs_tbuf,
  output logic [7:0]       spklen_fs,
  output logic [7:0]       spklen_hs,
  output logic             tout_en,
  output logic [23:0]      tout_val,
  output logic [15:0]      idle_val,
  output logic [23:0]      devid,
  output logic             ovrd_en,
  output logic             scl_ovrd,
  output logic             sda_ovrd,
  output logic             dma_en,
  output logic             dma_pfc,
  output logic [1:0]       dma_sel,     // 0 CMD, 1 CRX, 2 TTX, 3 TRX
  output logic [5:0]       dma_blk,
  output logic             dma_end_en,  // DMA_CTRL.END_EN
  output logic             dma_clr,     // DMA_CTRL.CLR write pulse
  // FIFO access
  output logic             cmd_push,
  output logic [CMD_W-1:0] cmd_wdata,
  input  logic             cmd_full,
  input  logic             cmd_empty,
  output logic             crx_pop,
  input  logic [8:0]       crx_rdata,
  input  logic             crx_full,
  input  logic             crx_empty,
  output logic             ttx_push,
  output logic [7:0]       ttx_wdata,
  input  logic             ttx_full,
  input  logic             ttx_empty,
  output logic             trx_pop,
  input  logic [9:0]       trx_rdata,
  input  logic             trx_full,
  input  logic             trx_empty,
  input  logic [5:0]       cmd_lvl,
  input  logic [5:0]       crx_lvl,
  input  logic [5:0]       ttx_lvl,
  input  logic [5:0]       trx_lvl,
  // status
  input  logic             st_bus_busy,
  input  logic             st_ctrl_active,
  input  logic             st_ctrl_hold,
  input  logic             st_tgt_active,
  input  logic             st_tgt_hold,
  input  logic             st_hs_active,
  input  logic             st_busclr,
  input  logic             mon_scl,
  input  logic             mon_sda,
  input  logic             mon_scl_oe,
  input  logic             mon_sda_oe,
  // TSTAT update from the target
  input  logic             tstat_upd,
  input  logic [6:0]       tstat_addr,
  input  logic             tstat_rw,
  input  logic             tstat_gc,
  input  logic             tstat_a1,
  input  logic             tstat_devid_armed,
  // interrupt sources
  input  logic [3:0]       lvl_irq,     // {TTX_THR, TRX_THR, CRX_THR, CMD_THR}
  input  logic [IR_W-1:0]  hw_ev,       // event pulses at INTR_STAT bit positions
  input  logic [6:0]       cstat_set,
  input  logic             abort_clr,
  input  logic             busclr_clr,
  input  logic             cmd_dma_clr,
  // DMA channel status
  input  logic             dma_req,
  input  logic             dma_busy,    // handshake not IDLE
  input  logic             dma_done,
  input  logic             dma_deny,
  input  logic             dma_end,     // end event from the DMAC (dma_end_req_i)
  output logic [IR_W-1:0]  intr_stat,   // raw INTR_STAT (debug)
  // interrupts
  output logic             irq_o,
  output logic             irq_ctrl_o,
  output logic             irq_tgt_o,
  output logic             irq_err_o
);

  //---------------------------------------------------------------------------
  // Address map (word offsets)
  //---------------------------------------------------------------------------
  localparam logic [9:0] A_CTRL      = 10'h000;
  localparam logic [9:0] A_STATUS    = 10'h001;
  localparam logic [9:0] A_INTR_STAT = 10'h002;
  localparam logic [9:0] A_INTR_EN   = 10'h003;
  localparam logic [9:0] A_INTR_TEST = 10'h004;
  localparam logic [9:0] A_FIFO_CTRL = 10'h005;
  localparam logic [9:0] A_FIFO_STAT = 10'h006;
  localparam logic [9:0] A_CMD       = 10'h007;
  localparam logic [9:0] A_CRXDATA   = 10'h008;
  localparam logic [9:0] A_TTXDATA   = 10'h009;
  localparam logic [9:0] A_TRXDATA   = 10'h00A;
  localparam logic [9:0] A_TADDR     = 10'h00B;
  localparam logic [9:0] A_TCFG      = 10'h00C;
  localparam logic [9:0] A_HSCFG     = 10'h00D;
  localparam logic [9:0] A_CSTAT     = 10'h00E;
  localparam logic [9:0] A_TSTAT     = 10'h00F;
  localparam logic [9:0] A_TIM_SCL   = 10'h010;
  localparam logic [9:0] A_TIM_STA   = 10'h011;
  localparam logic [9:0] A_TIM_STO   = 10'h012;
  localparam logic [9:0] A_TIM_DAT   = 10'h013;
  localparam logic [9:0] A_HS_SCL    = 10'h014;
  localparam logic [9:0] A_HS_STA    = 10'h015;
  localparam logic [9:0] A_HS_STO    = 10'h016;
  localparam logic [9:0] A_HS_DAT    = 10'h017;
  localparam logic [9:0] A_FILTER    = 10'h018;
  localparam logic [9:0] A_TIMEOUT   = 10'h019;
  localparam logic [9:0] A_BUSIDLE   = 10'h01A;
  localparam logic [9:0] A_DEVID     = 10'h01B;
  localparam logic [9:0] A_BUSMON    = 10'h01C;
  localparam logic [9:0] A_DMA_CTRL  = 10'h01D;
  localparam logic [9:0] A_DMA_BLK   = 10'h01E;
  localparam logic [9:0] A_DMA_STAT  = 10'h01F;
  localparam logic [9:0] A_PARAM     = 10'h03E;
  localparam logic [9:0] A_VERSION   = 10'h03F;

  //---------------------------------------------------------------------------
  // APB input operand isolation (inputs held at 0 while not selected)
  //---------------------------------------------------------------------------
  logic [11:0] paddr_i;
  logic [31:0] pwdata_i;
  logic [3:0]  pstrb_i;

  assign paddr_i  = PADDR  & {12{PSEL}};
  assign pwdata_i = PWDATA & {32{PSEL & PWRITE}};
  assign pstrb_i  = PSTRB  & {4{PSEL & PWRITE}};

  //---------------------------------------------------------------------------
  // APB decode
  //---------------------------------------------------------------------------
  logic [9:0]  word_addr;
  logic        apb_access;
  logic        apb_write;
  logic        apb_read;
  logic        addr_mapped;
  logic [31:0] wdata_masked;   // PWDATA with unstrobed byte lanes = 0
  logic        any_strb;

  assign word_addr    = paddr_i[11:2];
  assign apb_access   = PSEL & PENABLE;
  assign apb_write    = apb_access &  PWRITE;
  assign apb_read     = apb_access & ~PWRITE;
  assign wdata_masked = pwdata_i & {{8{pstrb_i[3]}}, {8{pstrb_i[2]}}, {8{pstrb_i[1]}}, {8{pstrb_i[0]}}};
  assign any_strb     = |pstrb_i;

  always_comb begin : p_addr_mapped
    unique case (word_addr)
      A_CTRL, A_STATUS, A_INTR_STAT, A_INTR_EN, A_INTR_TEST, A_FIFO_CTRL,
      A_FIFO_STAT, A_CMD, A_CRXDATA, A_TTXDATA, A_TRXDATA, A_TADDR, A_TCFG,
      A_HSCFG, A_CSTAT, A_TSTAT, A_TIM_SCL, A_TIM_STA, A_TIM_STO, A_TIM_DAT,
      A_HS_SCL, A_HS_STA, A_HS_STO, A_HS_DAT, A_FILTER, A_TIMEOUT, A_BUSIDLE,
      A_DEVID, A_BUSMON, A_DMA_CTRL, A_DMA_BLK, A_DMA_STAT,
      A_PARAM, A_VERSION: addr_mapped = 1'b1;
      default:            addr_mapped = 1'b0;
    endcase
  end

  // one-hot write strobe per register word (all registers are below 0x100)
  logic [63:0] wr_hit;
  assign wr_hit = (apb_write && (word_addr[9:6] == 4'd0)) ? (64'd1 << word_addr[5:0]) : 64'd0;

  // Register word after an APB write, byte lanes merged by a data select
  // (AND / OR): byte b is the write data when the word is written with
  // PSTRB[b] = 1, else the current value. There is no if / ?: hold branch per
  // byte lane, so the register group keeps its single load enable.
  function automatic logic [31:0] wr_merge(input logic        hit,
                                           input logic [3:0]  strb,
                                           input logic [31:0] wdata,
                                           input logic [31:0] cur);
    logic [31:0] lane_m;        // 1 = bit in a written byte lane
    lane_m = {{8{hit & strb[3]}}, {8{hit & strb[2]}}, {8{hit & strb[1]}}, {8{hit & strb[0]}}};
    return (wdata & lane_m) | (cur & ~lane_m);
  endfunction

  //---------------------------------------------------------------------------
  // FIFO data registers (CMD, TTXDATA push; CRXDATA, TRXDATA pop) and PSLVERR
  //---------------------------------------------------------------------------
  logic wr_cmd, wr_ttx, rd_crx, rd_trx, fifo_err;

  assign wr_cmd    = wr_hit[A_CMD]     & any_strb;
  assign wr_ttx    = wr_hit[A_TTXDATA] & any_strb;
  assign rd_crx    = apb_read & (word_addr == A_CRXDATA);
  assign rd_trx    = apb_read & (word_addr == A_TRXDATA);

  assign cmd_push  = wr_cmd & ~cmd_full;
  assign cmd_wdata = wdata_masked[CMD_W-1:0];
  assign ttx_push  = wr_ttx & ~ttx_full;
  assign ttx_wdata = wdata_masked[7:0];
  assign crx_pop   = rd_crx & ~crx_empty;
  assign trx_pop   = rd_trx & ~trx_empty;

  assign fifo_err  = (wr_cmd & cmd_full) | (wr_ttx & ttx_full) |
                     (rd_crx & crx_empty) | (rd_trx & trx_empty);
  assign PSLVERR   = apb_access & (~addr_mapped | fifo_err);

  //===========================================================================
  // G_CTRL: CTRL (EN / CTRL_EN / TGT_EN / HS_EN / STARTBYTE_EN), ABORT,
  // BUSCLR, timing-update flag.
  //   SWRST clears EN / CTRL_EN / TGT_EN / ABORT / BUSCLR (CTRL[4:3] keep the
  //   value written in the same access). ABORT / BUSCLR: SW set (W1SC), HW
  //   clear, SWRST clear.
  //===========================================================================
  logic       wr_ctrl, wr_ctrl_l0;
  logic       set_abort, set_busclr;
  logic       tim_wr_en;        // timing registers writable (CTRL.EN = 0)
  logic       tim_wr;           // TIM_SCL / TIM_STO / HS_SCL / HS_STO written in this cycle
  logic [4:0] r_ctrl;           // {STARTBYTE_EN, HS_EN, TGT_EN, CTRL_EN, EN}
  logic       r_abort;
  logic       r_busclr;
  logic       r_tim_upd;
  logic [4:0] ctrl_nxt;
  logic       abort_nxt, busclr_nxt;
  logic       ctrl_en_g;

  assign wr_ctrl    = wr_hit[A_CTRL];
  assign wr_ctrl_l0 = wr_ctrl & pstrb_i[0];
  assign swrst      = wr_ctrl & pstrb_i[3] & pwdata_i[31];
  assign flush_cmd  = wr_ctrl & pstrb_i[1] & pwdata_i[8];
  assign flush_crx  = wr_ctrl & pstrb_i[1] & pwdata_i[9];
  assign flush_ttx  = wr_ctrl & pstrb_i[1] & pwdata_i[10];
  assign flush_trx  = wr_ctrl & pstrb_i[1] & pwdata_i[11];
  assign set_abort  = wr_ctrl & pstrb_i[2] & pwdata_i[16];
  assign set_busclr = wr_ctrl & pstrb_i[2] & pwdata_i[17];

  assign tim_wr_en  = ~r_ctrl[0];
  assign tim_wr     = tim_wr_en & (wr_hit[A_TIM_SCL] | wr_hit[A_TIM_STO] |
                                   wr_hit[A_HS_SCL]  | wr_hit[A_HS_STO]);

  assign ctrl_nxt[4:3] = ({2{wr_ctrl_l0}}  & pwdata_i[4:3]) | ({2{~wr_ctrl_l0}} & r_ctrl[4:3]);
  assign ctrl_nxt[2:0] = ({3{wr_ctrl_l0 & ~swrst}}  & pwdata_i[2:0]) |       // SWRST clears
                         ({3{~wr_ctrl_l0 & ~swrst}} & r_ctrl[2:0]);
  assign abort_nxt     = ~swrst & (set_abort  | (r_abort  & ~abort_clr));
  assign busclr_nxt    = ~swrst & (set_busclr | (r_busclr & ~busclr_clr));

  assign ctrl_en_g = swrst | wr_ctrl_l0 | set_abort | set_busclr | abort_clr | busclr_clr |
                     tim_wr | r_tim_upd;

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_ctrl
    if (!PRESETn) begin
      r_ctrl    <= 5'd0;
      r_abort   <= 1'b0;
      r_busclr  <= 1'b0;
      r_tim_upd <= 1'b1;        // limits of the controller computed after reset
    end else if (ctrl_en_g) begin
      r_ctrl    <= ctrl_nxt;
      r_abort   <= abort_nxt;
      r_busclr  <= busclr_nxt;
      r_tim_upd <= tim_wr;
    end
  end

`ifdef CG_CHECK
  a_cg_ctrl: assert property (@(posedge PCLK) disable iff (!PRESETn)
                              !ctrl_en_g |-> ({ctrl_nxt, abort_nxt, busclr_nxt, tim_wr} ==
                                              {r_ctrl, r_abort, r_busclr, r_tim_upd}))
    else $error("a_cg_ctrl: group enable is 0 while its next state differs");
`endif

  assign tim_upd = r_tim_upd;

  //===========================================================================
  // G_EVT: INTR_STAT (HW / INTR_TEST set wins over W1C), CSTAT (W1C, HW set
  // wins), TSTAT (updated at every ACKed address). SWRST clears all three.
  // Each next value is the full next-state function: with the enable caused
  // by another register of the group it equals the current value.
  //===========================================================================
  logic [IR_W-1:0] r_intr_stat;     // event bits only (IR_EVENT_MASK)
  logic [IR_W-1:0] intr_set, intr_w1c, intr_stat_nxt;
  logic [6:0]      r_cstat;
  logic [6:0]      cstat_w1c, cstat_nxt;
  logic [9:0]      r_tstat;         // {ADDR1_HIT, GC, RW, MATCH_ADDR}
  logic [9:0]      tstat_nxt;
  logic            evt_en_g;

  assign intr_set      = hw_ev | {dma_done, fifo_err, 20'd0} |
                         (wr_hit[A_INTR_TEST] ? wdata_masked[IR_W-1:0] : '0);
  assign intr_w1c      = wr_hit[A_INTR_STAT] ? wdata_masked[IR_W-1:0] : '0;
  assign intr_stat_nxt = swrst ? '0 : (((r_intr_stat & ~intr_w1c) | intr_set) & IR_EVENT_MASK);

  assign cstat_w1c     = wr_hit[A_CSTAT] ? wdata_masked[6:0] : 7'd0;
  assign cstat_nxt     = swrst ? 7'd0 : ((r_cstat & ~cstat_w1c) | cstat_set);

  assign tstat_nxt     = ({10{tstat_upd & ~swrst}}  & {tstat_a1, tstat_gc, tstat_rw, tstat_addr}) |
                         ({10{~tstat_upd & ~swrst}} & r_tstat);            // SWRST clears

  assign evt_en_g = swrst | wr_hit[A_INTR_STAT] | (|intr_set) |
                    wr_hit[A_CSTAT] | (|cstat_set) | tstat_upd;

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_evt
    if (!PRESETn) begin
      r_intr_stat <= '0;
      r_cstat     <= 7'd0;
      r_tstat     <= 10'd0;
    end else if (evt_en_g) begin
      r_intr_stat <= intr_stat_nxt;
      r_cstat     <= cstat_nxt;
      r_tstat     <= tstat_nxt;
    end
  end

`ifdef CG_CHECK
  a_cg_evt: assert property (@(posedge PCLK) disable iff (!PRESETn)
                             !evt_en_g |-> ({intr_stat_nxt, cstat_nxt, tstat_nxt} ==
                                            {r_intr_stat, r_cstat, r_tstat}))
    else $error("a_cg_evt: group enable is 0 while its next state differs");
`endif

  //===========================================================================
  // G_MISC: FIFO_CTRL thresholds, INTR_EN, TIMEOUT (not locked)
  //===========================================================================
  logic [5:0]      r_thr_cmd, r_thr_crx, r_thr_ttx, r_thr_trx;
  logic [IR_W-1:0] r_intr_en;
  logic            r_tout_en;
  logic [23:0]     r_tout_val;
  logic [23:0]     thr_nxt;           // {trx, ttx, crx, cmd}
  logic [IR_W-1:0] intr_en_nxt;
  logic [24:0]     tout_nxt;          // {EN, VAL}
  logic            misc_en_g;
  logic [31:0]     fifo_ctrl_w, intr_en_w, timeout_w;   // register words after the write

  assign fifo_ctrl_w = wr_merge(wr_hit[A_FIFO_CTRL], pstrb_i, pwdata_i,
                                {2'd0, r_thr_trx, 2'd0, r_thr_ttx, 2'd0, r_thr_crx, 2'd0, r_thr_cmd});
  assign intr_en_w   = wr_merge(wr_hit[A_INTR_EN], pstrb_i, pwdata_i, 32'(r_intr_en));
  assign timeout_w   = wr_merge(wr_hit[A_TIMEOUT], pstrb_i, pwdata_i, {r_tout_en, 7'd0, r_tout_val});

  assign thr_nxt     = {fifo_ctrl_w[29:24], fifo_ctrl_w[21:16], fifo_ctrl_w[13:8], fifo_ctrl_w[5:0]};
  assign intr_en_nxt = intr_en_w[IR_W-1:0];
  assign tout_nxt    = {timeout_w[31], timeout_w[23:0]};

  assign misc_en_g = wr_hit[A_FIFO_CTRL] | wr_hit[A_INTR_EN] | wr_hit[A_TIMEOUT];

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_misc
    if (!PRESETn) begin
      {r_thr_trx, r_thr_ttx, r_thr_crx, r_thr_cmd} <= 24'd0;
      r_intr_en                                    <= '0;
      {r_tout_en, r_tout_val}                      <= {1'b0, 24'h3567E0};
    end else if (misc_en_g) begin
      {r_thr_trx, r_thr_ttx, r_thr_crx, r_thr_cmd} <= thr_nxt;
      r_intr_en                                    <= intr_en_nxt;
      {r_tout_en, r_tout_val}                      <= tout_nxt;
    end
  end

  //===========================================================================
  // G_TGT: TADDR, TCFG, HSCFG, DEVID, BUSMON override
  //===========================================================================
  logic [15:0] r_taddr;         // {ADDR1_EN, ADDR1, ADDR0_EN, ADDR0}
  logic [3:0]  r_tcfg;          // {DEVID_EN, TNACK, NOSTRETCH, GC_EN}
  logic [2:0]  r_mcode;
  logic [23:0] r_devid;
  logic [2:0]  r_busmon;        // {SDA_OVRD, SCL_OVRD, OVRD_EN}
  logic [15:0] taddr_nxt;
  logic [3:0]  tcfg_nxt;
  logic [2:0]  mcode_nxt;
  logic [23:0] devid_nxt;
  logic [2:0]  busmon_nxt;
  logic        tgt_en_g;
  logic [31:0] taddr_w, tcfg_w, hscfg_w, devid_w, busmon_w;   // register words after the write

  assign taddr_w    = wr_merge(wr_hit[A_TADDR],  pstrb_i, pwdata_i, {16'd0, r_taddr});
  assign tcfg_w     = wr_merge(wr_hit[A_TCFG],   pstrb_i, pwdata_i, {28'd0, r_tcfg});
  assign hscfg_w    = wr_merge(wr_hit[A_HSCFG],  pstrb_i, pwdata_i, {29'd0, r_mcode});
  assign devid_w    = wr_merge(wr_hit[A_DEVID],  pstrb_i, pwdata_i, {8'd0, r_devid});
  assign busmon_w   = wr_merge(wr_hit[A_BUSMON], pstrb_i, pwdata_i, {21'd0, r_busmon, 8'd0});

  assign taddr_nxt  = taddr_w[15:0];
  assign tcfg_nxt   = tcfg_w[3:0];
  assign mcode_nxt  = hscfg_w[2:0];
  assign devid_nxt  = devid_w[23:0];
  assign busmon_nxt = busmon_w[10:8];

  assign tgt_en_g = wr_hit[A_TADDR] | wr_hit[A_TCFG] | wr_hit[A_HSCFG] | wr_hit[A_DEVID] |
                    wr_hit[A_BUSMON];

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_tgt
    if (!PRESETn) begin
      r_taddr  <= 16'd0;
      r_tcfg   <= 4'd0;
      r_mcode  <= 3'b001;
      r_devid  <= DEVID_RST;
      r_busmon <= 3'b110;
    end else if (tgt_en_g) begin
      r_taddr  <= taddr_nxt;
      r_tcfg   <= tcfg_nxt;
      r_mcode  <= mcode_nxt;
      r_devid  <= devid_nxt;
      r_busmon <= busmon_nxt;
    end
  end

  //===========================================================================
  // G_TIM: timing registers, writes ignored while CTRL.EN = 1
  //===========================================================================
  logic [15:0] r_fs_scl_low, r_fs_scl_high, r_fs_thd_sta, r_fs_tsu_sta;
  logic [15:0] r_fs_tsu_sto, r_fs_thd_dat, r_fs_tsu_dat;
  logic [15:0] r_hs_scl_low, r_hs_scl_high, r_hs_thd_sta, r_hs_tsu_sta;
  logic [15:0] r_hs_tsu_sto, r_hs_thd_dat, r_hs_tsu_dat;
  logic [15:0] r_tbuf;
  logic [15:0] r_idle_val;
  logic [7:0]  r_spklen_fs, r_spklen_hs;
  logic        tim_en_g;

  // register words after the write: {high field, low field}
  logic [31:0] tim_scl_w, tim_sta_w, tim_sto_w, tim_dat_w;
  logic [31:0] hs_scl_w,  hs_sta_w,  hs_sto_w,  hs_dat_w;
  logic [31:0] filter_w,  busidle_w;

  assign tim_scl_w = wr_merge(wr_hit[A_TIM_SCL], pstrb_i, pwdata_i, {r_fs_scl_high, r_fs_scl_low});
  assign tim_sta_w = wr_merge(wr_hit[A_TIM_STA], pstrb_i, pwdata_i, {r_fs_tsu_sta,  r_fs_thd_sta});
  assign tim_sto_w = wr_merge(wr_hit[A_TIM_STO], pstrb_i, pwdata_i, {r_tbuf,        r_fs_tsu_sto});
  assign tim_dat_w = wr_merge(wr_hit[A_TIM_DAT], pstrb_i, pwdata_i, {r_fs_tsu_dat,  r_fs_thd_dat});
  assign hs_scl_w  = wr_merge(wr_hit[A_HS_SCL],  pstrb_i, pwdata_i, {r_hs_scl_high, r_hs_scl_low});
  assign hs_sta_w  = wr_merge(wr_hit[A_HS_STA],  pstrb_i, pwdata_i, {r_hs_tsu_sta,  r_hs_thd_sta});
  assign hs_sto_w  = wr_merge(wr_hit[A_HS_STO],  pstrb_i, pwdata_i, {16'd0,         r_hs_tsu_sto});
  assign hs_dat_w  = wr_merge(wr_hit[A_HS_DAT],  pstrb_i, pwdata_i, {r_hs_tsu_dat,  r_hs_thd_dat});
  assign filter_w  = wr_merge(wr_hit[A_FILTER],  pstrb_i, pwdata_i, {16'd0, r_spklen_hs, r_spklen_fs});
  assign busidle_w = wr_merge(wr_hit[A_BUSIDLE], pstrb_i, pwdata_i, {16'd0,         r_idle_val});

  assign tim_en_g = tim_wr_en & (wr_hit[A_TIM_SCL] | wr_hit[A_TIM_STA] | wr_hit[A_TIM_STO] |
                                 wr_hit[A_TIM_DAT] | wr_hit[A_HS_SCL]  | wr_hit[A_HS_STA]  |
                                 wr_hit[A_HS_STO]  | wr_hit[A_HS_DAT]  | wr_hit[A_FILTER]  |
                                 wr_hit[A_BUSIDLE]);

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_tim
    if (!PRESETn) begin
      r_fs_scl_low  <= 16'd500;
      r_fs_scl_high <= 16'd490;
      r_fs_thd_sta  <= 16'd400;
      r_fs_tsu_sta  <= 16'd470;
      r_fs_tsu_sto  <= 16'd400;
      r_tbuf        <= 16'd470;
      r_fs_thd_dat  <= 16'd30;
      r_fs_tsu_dat  <= 16'd125;
      r_hs_scl_low  <= 16'd15;
      r_hs_scl_high <= 16'd5;
      r_hs_thd_sta  <= 16'd16;
      r_hs_tsu_sta  <= 16'd16;
      r_hs_tsu_sto  <= 16'd16;
      r_hs_thd_dat  <= 16'd1;
      r_hs_tsu_dat  <= 16'd9;
      r_idle_val    <= 16'd1000;
      r_spklen_fs   <= 8'd5;
      r_spklen_hs   <= 8'd1;
    end else if (tim_en_g) begin
      {r_fs_scl_high, r_fs_scl_low} <= tim_scl_w;
      {r_fs_tsu_sta,  r_fs_thd_sta} <= tim_sta_w;
      {r_tbuf,        r_fs_tsu_sto} <= tim_sto_w;
      {r_fs_tsu_dat,  r_fs_thd_dat} <= tim_dat_w;
      {r_hs_scl_high, r_hs_scl_low} <= hs_scl_w;
      {r_hs_tsu_sta,  r_hs_thd_sta} <= hs_sta_w;
      r_hs_tsu_sto                  <= hs_sto_w[15:0];
      {r_hs_tsu_dat,  r_hs_thd_dat} <= hs_dat_w;
      {r_spklen_hs,   r_spklen_fs}  <= filter_w[15:0];
      r_idle_val                    <= busidle_w[15:0];
    end
  end

  //===========================================================================
  // G_DMA: DMA_CTRL / DMA_BLK / DMA_STAT
  //   EN is cleared by HW when the channel completes and, with SEL = CMD, on a
  //   controller abort (HW clear > SW write). SEL / PFC / END_EN / BLK writes
  //   are ignored while EN = 1 or a handshake is in progress. CLR is a write
  //   command (reads 0).
  //===========================================================================
  logic       dma_cfg_wr_en;
  logic       wr_dma_ctrl;
  logic       wr_dma_blk;
  logic       dma_en_clr;
  logic       r_dma_en;
  logic       r_dma_pfc;
  logic       r_dma_end_en;
  logic [1:0] r_dma_sel;
  logic [5:0] r_dma_blk;
  logic [2:0] r_dma_stat;       // {END, DENY, DONE}
  logic [2:0] dma_stat_w1c;
  logic       dma_en_nxt;
  logic [3:0] dma_cfg_nxt;      // {SEL, END_EN, PFC}
  logic [5:0] dma_blk_nxt;
  logic [2:0] dma_stat_nxt;
  logic       wr_dma_cfg;       // SEL / END_EN / PFC written
  logic       dma_en_g;

  assign dma_cfg_wr_en = ~r_dma_en & ~dma_busy;
  assign wr_dma_ctrl   = wr_hit[A_DMA_CTRL] & pstrb_i[0];
  assign wr_dma_blk    = wr_hit[A_DMA_BLK]  & pstrb_i[0] & dma_cfg_wr_en;
  assign dma_en_clr    = swrst | dma_done | (cmd_dma_clr & (r_dma_sel == 2'd0));
  assign dma_clr       = wr_dma_ctrl & pwdata_i[3];
  assign dma_stat_w1c  = wr_hit[A_DMA_STAT] ? {wdata_masked[24], wdata_masked[16], wdata_masked[8]} : 3'd0;

  assign wr_dma_cfg   = wr_dma_ctrl & dma_cfg_wr_en;

  assign dma_en_nxt   = ~dma_en_clr & ((wr_dma_ctrl & pwdata_i[0]) | (~wr_dma_ctrl & r_dma_en));
  assign dma_cfg_nxt  = ({4{wr_dma_cfg}}  & {pwdata_i[5:4], pwdata_i[2], pwdata_i[1]}) |
                        ({4{~wr_dma_cfg}} & {r_dma_sel, r_dma_end_en, r_dma_pfc});
  assign dma_blk_nxt  = ({6{wr_dma_blk}}  & pwdata_i[5:0]) | ({6{~wr_dma_blk}} & r_dma_blk);
  assign dma_stat_nxt = swrst ? 3'd0 : ((r_dma_stat & ~dma_stat_w1c) | {dma_end, dma_deny, dma_done});

  assign dma_en_g = dma_en_clr | wr_dma_ctrl | wr_dma_blk |
                    wr_hit[A_DMA_STAT] | dma_deny | dma_end;

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_dma
    if (!PRESETn) begin
      r_dma_en                              <= 1'b0;
      {r_dma_sel, r_dma_end_en, r_dma_pfc}  <= 4'd0;
      r_dma_blk                             <= 6'd0;
      r_dma_stat                            <= 3'd0;
    end else if (dma_en_g) begin
      r_dma_en                              <= dma_en_nxt;
      {r_dma_sel, r_dma_end_en, r_dma_pfc}  <= dma_cfg_nxt;
      r_dma_blk                             <= dma_blk_nxt;
      r_dma_stat                            <= dma_stat_nxt;
    end
  end

`ifdef CG_CHECK
  a_cg_dma: assert property (@(posedge PCLK) disable iff (!PRESETn)
                             !dma_en_g |-> ({dma_en_nxt, dma_cfg_nxt, dma_blk_nxt, dma_stat_nxt} ==
                                            {r_dma_en, r_dma_sel, r_dma_end_en, r_dma_pfc, r_dma_blk,
                                             r_dma_stat}))
    else $error("a_cg_dma: group enable is 0 while its next state differs");
`endif

  //===========================================================================
  // G_IRQ: interrupt outputs, data-driven enable (value changes)
  //===========================================================================
  logic [IR_W-1:0] intr_pend;
  logic [3:0]      irq_nxt;
  logic [3:0]      r_irq;           // {irq, ctrl, tgt, err}

  assign intr_stat = r_intr_stat | {12'd0, lvl_irq[3:2], 6'd0, lvl_irq[1:0]};
  assign intr_pend = intr_stat & r_intr_en;
  assign irq_nxt   = {|intr_pend, |intr_pend[7:0], |intr_pend[15:8], |intr_pend[20:16]};

  always_ff @(posedge PCLK or negedge PRESETn) begin : p_g_irq
    if (!PRESETn)               r_irq <= 4'd0;
    else if (irq_nxt != r_irq)  r_irq <= irq_nxt;
  end

  assign {irq_o, irq_ctrl_o, irq_tgt_o, irq_err_o} = r_irq;

  //---------------------------------------------------------------------------
  // Configuration outputs
  //---------------------------------------------------------------------------
  assign cfg_en      = r_ctrl[0];
  assign cfg_ctrl_en = r_ctrl[1];
  assign cfg_tgt_en  = r_ctrl[2];
  assign cfg_hs_en   = r_ctrl[3];
  assign cfg_sb_en   = r_ctrl[4];
  assign abort_req   = r_abort;
  assign busclr_req  = r_busclr;
  assign thr_cmd     = r_thr_cmd;
  assign thr_crx     = r_thr_crx;
  assign thr_ttx     = r_thr_ttx;
  assign thr_trx     = r_thr_trx;
  assign taddr0      = r_taddr[6:0];
  assign taddr0_en   = r_taddr[7];
  assign taddr1      = r_taddr[14:8];
  assign taddr1_en   = r_taddr[15];
  assign gc_en       = r_tcfg[0];
  assign nostretch   = r_tcfg[1];
  assign tnack       = r_tcfg[2];
  assign devid_en    = r_tcfg[3];
  assign mcode       = r_mcode;
  assign tim_fs      = '{scl_low: r_fs_scl_low, scl_high: r_fs_scl_high,
                         thd_sta: r_fs_thd_sta, tsu_sta:  r_fs_tsu_sta, tsu_sto: r_fs_tsu_sto,
                         thd_dat: r_fs_thd_dat, tsu_dat:  r_fs_tsu_dat};
  assign tim_hs      = '{scl_low: r_hs_scl_low, scl_high: r_hs_scl_high,
                         thd_sta: r_hs_thd_sta, tsu_sta:  r_hs_tsu_sta, tsu_sto: r_hs_tsu_sto,
                         thd_dat: r_hs_thd_dat, tsu_dat:  r_hs_tsu_dat};
  assign fs_tbuf     = r_tbuf;
  assign spklen_fs   = r_spklen_fs;
  assign spklen_hs   = r_spklen_hs;
  assign tout_en     = r_tout_en;
  assign tout_val    = r_tout_val;
  assign idle_val    = r_idle_val;
  assign devid       = r_devid;
  assign ovrd_en     = r_busmon[0];
  assign scl_ovrd    = r_busmon[1];
  assign sda_ovrd    = r_busmon[2];
  assign dma_en      = r_dma_en;
  assign dma_pfc     = r_dma_pfc;
  assign dma_sel     = r_dma_sel;
  assign dma_blk     = r_dma_blk;
  assign dma_end_en  = r_dma_end_en;

  //---------------------------------------------------------------------------
  // Read data (driven only during a read transfer to limit bus toggling)
  //---------------------------------------------------------------------------
  logic [10:0] tstat;
  assign tstat = {tstat_devid_armed, r_tstat};

  always_comb begin : p_prdata
    PRDATA = 32'd0;
    if (PSEL && !PWRITE) begin
      unique case (word_addr)
        A_CTRL:      PRDATA = {14'd0, r_busclr, r_abort, 11'd0, r_ctrl};
        A_STATUS:    PRDATA = {16'd0,
                               trx_empty, trx_full, ttx_empty, ttx_full,
                               crx_empty, crx_full, cmd_empty, cmd_full,
                               st_busclr, st_hs_active, st_tgt_hold, r_tstat[7],
                               st_tgt_active, st_ctrl_hold, st_ctrl_active, st_bus_busy};
        A_INTR_STAT: PRDATA = {10'd0, intr_stat};
        A_INTR_EN:   PRDATA = {10'd0, r_intr_en};
        A_FIFO_CTRL: PRDATA = {2'd0, r_thr_trx, 2'd0, r_thr_ttx, 2'd0, r_thr_crx, 2'd0, r_thr_cmd};
        A_FIFO_STAT: PRDATA = {2'd0, trx_lvl, 2'd0, ttx_lvl, 2'd0, crx_lvl, 2'd0, cmd_lvl};
        A_CRXDATA:   PRDATA = crx_empty ? 32'd0 : {23'd0, crx_rdata};
        A_TRXDATA:   PRDATA = trx_empty ? 32'd0 : {22'd0, trx_rdata};
        A_TADDR:     PRDATA = {16'd0, r_taddr};
        A_TCFG:      PRDATA = {28'd0, r_tcfg};
        A_HSCFG:     PRDATA = {29'd0, r_mcode};
        A_CSTAT:     PRDATA = {25'd0, r_cstat};
        A_TSTAT:     PRDATA = {21'd0, tstat};
        A_TIM_SCL:   PRDATA = {r_fs_scl_high, r_fs_scl_low};
        A_TIM_STA:   PRDATA = {r_fs_tsu_sta,  r_fs_thd_sta};
        A_TIM_STO:   PRDATA = {r_tbuf,        r_fs_tsu_sto};
        A_TIM_DAT:   PRDATA = {r_fs_tsu_dat,  r_fs_thd_dat};
        A_HS_SCL:    PRDATA = {r_hs_scl_high, r_hs_scl_low};
        A_HS_STA:    PRDATA = {r_hs_tsu_sta,  r_hs_thd_sta};
        A_HS_STO:    PRDATA = {16'd0,         r_hs_tsu_sto};
        A_HS_DAT:    PRDATA = {r_hs_tsu_dat,  r_hs_thd_dat};
        A_FILTER:    PRDATA = {16'd0, r_spklen_hs, r_spklen_fs};
        A_TIMEOUT:   PRDATA = {r_tout_en, 7'd0, r_tout_val};
        A_BUSIDLE:   PRDATA = {16'd0, r_idle_val};
        A_DEVID:     PRDATA = {8'd0, r_devid};
        A_BUSMON:    PRDATA = {21'd0, r_busmon, 4'd0, mon_sda_oe, mon_scl_oe, mon_sda, mon_scl};
        A_DMA_CTRL:  PRDATA = {26'd0, r_dma_sel, 1'b0, r_dma_end_en, r_dma_pfc, r_dma_en};
        A_DMA_BLK:   PRDATA = {26'd0, r_dma_blk};
        A_DMA_STAT:  PRDATA = {7'd0, r_dma_stat[2], 7'd0, r_dma_stat[1], 7'd0, r_dma_stat[0],
                               6'd0, dma_busy, dma_req};
        A_PARAM:     PRDATA = {19'd0, 5'b11111, 8'(FIFO_DEPTH)};  // QCH, DMA_END, DMA, DEVID, HS
        A_VERSION:   PRDATA = VERSION;
        default:     PRDATA = 32'd0;     // WO / unmapped
      endcase
    end
  end

endmodule

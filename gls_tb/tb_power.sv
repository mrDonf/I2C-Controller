//-----------------------------------------------------------------------------
// tb_power : multi-scenario testbench of apb_i2c for power analysis
//
//   dut  : the routed gate-level netlist (6_final_pwr.v, module apb_i2c), or
//          the RTL with MODE=rtl (TB debug)            <- power is measured here
//   ref0 : the same IP as RTL (module apb_i2c_ref, a renamed copy of
//          rtl/apb_i2c.sv): I2C partner, controller + target 0x3A
//   tsl  : TB I2C target model 0x55 (ACKs every byte of a write): traffic on
//          the bus that is not for the DUT
//   PCLK = 50 MHz, one open-drain bus (tri1 pull-up, t_r = t_f = 0).
//   The DUT PCLK goes through a TB clock gate driven by an Arm LPI Q-Channel
//   clock-controller model (Q_STOPPED scenarios); its APB master and the DMAC
//   model run on the free-running clock.
//   The DUT CPU is interrupt driven (irq_o), so polling does not inflate the
//   power of the active scenarios; ref0 is polled (not measured).
//
// Every scenario is a measurement window ("phase"), written to phases.txt:
//     <name> <t0_ps> <t1_ps> <DUT PCLK rising edges> <description>
// (the edge count gives the effective PCLK frequency of Q_STOPPED windows:
//  OpenSTA takes the clock-network activity from the SDC period, not the VCD)
// for  PHASES=phases.txt VCD=... sta -no_init -exit pd/scripts/power.tcl
// Self-checking: data of every transfer, CSTAT, DMA, Q-Channel handshakes.
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
// PA_SIM (Questa Power Aware) and the power-gated netlist log power states
`ifdef PA_SIM
  `ifndef PG_STATES
    `define PG_STATES
  `endif
`endif

module tb_power;

  //---------------------------------------------------------------------------
  // Register map / constants (spec 5)
  //---------------------------------------------------------------------------
  localparam logic [11:0] R_CTRL      = 12'h000;
  localparam logic [11:0] R_STATUS    = 12'h004;
  localparam logic [11:0] R_INTR_STAT = 12'h008;
  localparam logic [11:0] R_INTR_EN   = 12'h00C;
  localparam logic [11:0] R_FIFO_STAT = 12'h018;
  localparam logic [11:0] R_CMD       = 12'h01C;
  localparam logic [11:0] R_CRXDATA   = 12'h020;
  localparam logic [11:0] R_TTXDATA   = 12'h024;
  localparam logic [11:0] R_TRXDATA   = 12'h028;
  localparam logic [11:0] R_TADDR     = 12'h02C;
  localparam logic [11:0] R_TCFG      = 12'h030;
  localparam logic [11:0] R_CSTAT     = 12'h038;
  localparam logic [11:0] R_TIM_SCL   = 12'h040;
  localparam logic [11:0] R_TIM_STA   = 12'h044;
  localparam logic [11:0] R_TIM_STO   = 12'h048;
  localparam logic [11:0] R_TIM_DAT   = 12'h04C;
  localparam logic [11:0] R_FILTER    = 12'h060;
  localparam logic [11:0] R_DMA_CTRL  = 12'h074;
  localparam logic [11:0] R_DMA_BLK   = 12'h078;
  localparam logic [11:0] R_DMA_STAT  = 12'h07C;
  localparam logic [11:0] R_PARAM     = 12'h0F8;
  localparam logic [11:0] R_VERSION   = 12'h0FC;

  localparam int I_CMPL     = 2;
  localparam int I_NACK     = 3;
  localparam int I_TX_REQ   = 10;
  localparam int I_TSTOP    = 12;
  localparam int I_TTX_DONE = 13;
  localparam int I_DMA_DONE = 21;

  localparam logic [31:0] EV_ALL = 32'h003F_FCFC;
  localparam logic [31:0] EV_BAD = 32'h000F_0030;  // ARB, CMD_ERR, OVF, UNF, TOUT, BUS_ERR

  // DMA_CTRL: SEL[5:4] (0 CMD, 1 CRX, 2 TTX, 3 TRX), PFC[1], EN[0]
  localparam logic [31:0] DMA_CMD = 32'h0000_0001;
  localparam logic [31:0] DMA_CRX = 32'h0000_0011;
  localparam logic [31:0] DMA_TRX = 32'h0000_0031;
  localparam logic [31:0] DMA_PFC = 32'h0000_0002;

  localparam logic [6:0] A_DUT = 7'h2B;   // DUT target address
  localparam logic [6:0] A_REF = 7'h3A;   // ref0 target address
  localparam logic [6:0] A_TSL = 7'h55;   // TB target model
  localparam logic [6:0] A_NON = 7'h11;   // nobody

  localparam int SM = 0;
  localparam int FM = 1;
  localparam int FP = 2;

  localparam real TCLK = 20.0;            // 50 MHz

  //---------------------------------------------------------------------------
  // Clock / reset / bus
  //---------------------------------------------------------------------------
  logic clk   = 1'b0;
  logic rst_n = 1'b0;
  always #(TCLK / 2) clk = ~clk;

  tri1  scl;
  tri1  sda;
  logic tsl_sda_oe = 1'b0;               // TB target model
  assign sda = tsl_sda_oe ? 1'b0 : 1'bz;

  //---------------------------------------------------------------------------
  // DUT (power is measured on this instance: SCOPE = tb_power/dut)
  //---------------------------------------------------------------------------
  logic        d_psel, d_penable, d_pwrite, d_pready, d_pslverr;
  logic [11:0] d_paddr;
  logic [31:0] d_pwdata, d_prdata;
  logic [3:0]  d_pstrb;
  logic        d_scl_oe, d_sda_oe, d_cs_en, d_hs;
  logic        d_irq, d_irq_c, d_irq_t, d_irq_e;
  logic        d_dreq;
  logic [1:0]  d_dreq_t;
  logic        d_dack   = 1'b0;
  logic [1:0]  d_dack_t = 2'b00;
  logic        d_dend_ack;
  logic        d_busy, d_cact, d_chold, d_tact, d_thold;
  logic [1:0]  d_dma_sel;
  logic [21:0] d_intr;
  logic        qreqn = 1'b1;
  logic        qacc, qdeny, qactive;
  logic        cg_en = 1'b1;
  logic        cg_lat;
  logic        pclk;

  apb_bfm dbfm (
    .clk (clk), .psel (d_psel), .penable (d_penable), .pwrite (d_pwrite), .paddr (d_paddr),
    .pwdata (d_pwdata), .pstrb (d_pstrb), .prdata (d_prdata), .pready (d_pready),
    .pslverr (d_pslverr)
  );

  // gate-level netlist: parameters fixed at synthesis (FIFO_DEPTH 16, CG_EN 1,
  // PG_EN 0 (f50) or 1 (pg50), MEM_LATCH 0, DEVID 0); the RTL (MODE=rtl)
  // uses the same values (-G PG_EN for the power-gated variant)
  apb_i2c dut (
    .PCLK (pclk), .PRESETn (rst_n), .PSEL (d_psel), .PENABLE (d_penable), .PWRITE (d_pwrite),
    .PADDR (d_paddr), .PWDATA (d_pwdata), .PSTRB (d_pstrb), .PPROT (3'b000),
    .PRDATA (d_prdata), .PREADY (d_pready), .PSLVERR (d_pslverr),
    .scl_i (scl), .scl_oe_o (d_scl_oe), .sda_i (sda), .sda_oe_o (d_sda_oe),
    .scl_cs_en_o (d_cs_en), .hs_mode_o (d_hs),
    .irq_o (d_irq), .irq_ctrl_o (d_irq_c), .irq_tgt_o (d_irq_t), .irq_err_o (d_irq_e),
    .dma_req_o (d_dreq), .dma_req_type_o (d_dreq_t), .dma_ack_i (d_dack), .dma_ack_type_i (d_dack_t),
    .dma_end_req_i (1'b0), .dma_end_ack_o (d_dend_ack),
    .debug_bus_busy_o (d_busy), .debug_ctrl_active_o (d_cact), .debug_ctrl_hold_o (d_chold),
    .debug_tgt_active_o (d_tact), .debug_tgt_hold_o (d_thold),
    .debug_dma_sel_o (d_dma_sel), .debug_intr_stat_o (d_intr),
    .QREQn (qreqn), .QACCEPTn (qacc), .QDENY (qdeny), .QACTIVE (qactive)
  );

  assign scl = (d_scl_oe === 1'b1) ? 1'b0 : 1'bz;
  assign sda = (d_sda_oe === 1'b1) ? 1'b0 : 1'bz;

  //---------------------------------------------------------------------------
  // ref0: RTL partner (controller + target 0x3A), on the free-running clock
  //---------------------------------------------------------------------------
  logic        r_psel, r_penable, r_pwrite, r_pready, r_pslverr;
  logic [11:0] r_paddr;
  logic [31:0] r_pwdata, r_prdata;
  logic [3:0]  r_pstrb;
  logic        r_scl_oe, r_sda_oe;

  apb_bfm rbfm (
    .clk (clk), .psel (r_psel), .penable (r_penable), .pwrite (r_pwrite), .paddr (r_paddr),
    .pwdata (r_pwdata), .pstrb (r_pstrb), .prdata (r_prdata), .pready (r_pready),
    .pslverr (r_pslverr)
  );

  apb_i2c_ref #(.FIFO_DEPTH(16)) ref0 (
    .PCLK (clk), .PRESETn (rst_n), .PSEL (r_psel), .PENABLE (r_penable), .PWRITE (r_pwrite),
    .PADDR (r_paddr), .PWDATA (r_pwdata), .PSTRB (r_pstrb), .PPROT (3'b000),
    .PRDATA (r_prdata), .PREADY (r_pready), .PSLVERR (r_pslverr),
    .scl_i (scl), .scl_oe_o (r_scl_oe), .sda_i (sda), .sda_oe_o (r_sda_oe),
    .scl_cs_en_o (), .hs_mode_o (),
    .irq_o (), .irq_ctrl_o (), .irq_tgt_o (), .irq_err_o (),
    .dma_req_o (), .dma_req_type_o (), .dma_ack_i (1'b0), .dma_ack_type_i (2'b00),
    .dma_end_req_i (1'b0), .dma_end_ack_o (),
    .debug_bus_busy_o (), .debug_ctrl_active_o (), .debug_ctrl_hold_o (),
    .debug_tgt_active_o (), .debug_tgt_hold_o (),
    .debug_dma_sel_o (), .debug_intr_stat_o (),
    .QREQn (1'b1), .QACCEPTn (), .QDENY (), .QACTIVE ()
  );

  assign scl = (r_scl_oe === 1'b1) ? 1'b0 : 1'bz;
  assign sda = (r_sda_oe === 1'b1) ? 1'b0 : 1'bz;

  //---------------------------------------------------------------------------
  // Bookkeeping
  //---------------------------------------------------------------------------
  int errors = 0;
  int checks = 0;

  task automatic chk(input string what, input logic [31:0] got, input logic [31:0] exp);
    checks++;
    if (got !== exp) begin
      errors++;
      $display("[%0t] ERROR %s : got 0x%08h, exp 0x%08h", $time, what, got, exp);
    end
  endtask

  task automatic chk_q(input string what, input logic [31:0] got[$], input logic [31:0] exp[$]);
    chk({what, " count"}, got.size(), exp.size());
    foreach (exp[k]) begin
      if (k < got.size()) chk($sformatf("%s[%0d]", what, k), got[k], exp[k]);
    end
  endtask

  // deterministic pseudo-random data (x^8 + x^6 + x^5 + x^4 + 1)
  logic [7:0] lfsr = 8'hA5;
  task automatic rnd_bytes(input int n, output logic [7:0] q[$]);
    q = {};
    repeat (n) begin
      lfsr = {lfsr[6:0], lfsr[7] ^ lfsr[5] ^ lfsr[4] ^ lfsr[3]};
      q.push_back(lfsr);
    end
  endtask

  //---------------------------------------------------------------------------
  // Phases (measurement windows)
  //---------------------------------------------------------------------------
  int      phf;
  string   ph_name = "";
  string   ph_desc = "";
  realtime ph_t0;
  int      ph_err0;
  int      pclk_edges = 0;                   // rising edges of the (gated) DUT PCLK
  int      ph_edges0;
  always @(posedge pclk) pclk_edges++;

`ifdef PG_STATES
  //---------------------------------------------------------------------------
  // Power states of the DUT (PG_EN = 1 netlist / RTL): every change of the
  // switch controls is written to pstates.txt with the cumulative PCLK edge
  // count, and so is every phase boundary (power.tcl splits each phase into
  // intervals of constant power state)
  //   "<t_ps> <ctrl_sw_on> <tgt_sw_on> <pclk_edges> <tag>"
  // and the share of time each domain is on is reported per phase
  //---------------------------------------------------------------------------
  int      psf;
  logic    ps_ctrl, ps_tgt;
  realtime ps_t = 0, ctrl_on_t = 0, tgt_on_t = 0, ph_ctrl0 = 0, ph_tgt0 = 0;
  int      n_ctrl_off = 0, n_tgt_off = 0;
  initial psf = $fopen("pstates.txt", "w");
  task automatic ps_acc();
    if (ps_ctrl === 1'b1) ctrl_on_t += $realtime - ps_t;
    if (ps_tgt  === 1'b1) tgt_on_t  += $realtime - ps_t;
    ps_t = $realtime;
  endtask
  task automatic ps_log(input string tag);
    $fdisplay(psf, "%0.0f %0d %0d %0d %s", $realtime * 1000.0, dut.ctrl_sw_on === 1'b1,
              dut.tgt_sw_on === 1'b1, pclk_edges, tag);
    $fflush(psf);
  endtask
  always @(dut.ctrl_sw_on or dut.tgt_sw_on) begin
    ps_acc();
    if (rst_n && ps_ctrl === 1'b1 && dut.ctrl_sw_on === 1'b0) n_ctrl_off++;
    if (rst_n && ps_tgt  === 1'b1 && dut.tgt_sw_on  === 1'b0) n_tgt_off++;
    ps_ctrl = dut.ctrl_sw_on;
    ps_tgt  = dut.tgt_sw_on;
    ps_log("sw");
  end
  final $display("PG: PD_CTRL switched off %0d times, PD_TGT switched off %0d times", n_ctrl_off, n_tgt_off);
`endif

  task automatic ph_begin(input string name, input string desc);
    ph_name = name;
    ph_desc = desc;
    ph_err0 = errors;
    ph_t0   = $realtime;
    ph_edges0 = pclk_edges;
`ifdef PG_STATES
    ps_acc(); ph_ctrl0 = ctrl_on_t; ph_tgt0 = tgt_on_t; ps_log({"begin ", name});
`endif
    $display("[%0t] PHASE %-14s begin  - %s", $time, name, desc);
  endtask

  task automatic ph_end();
    $fdisplay(phf, "%-14s %0.0f %0.0f %0d %s", ph_name, ph_t0 * 1000.0, $realtime * 1000.0,
              pclk_edges - ph_edges0, ph_desc);
    $fflush(phf);
    $display("[%0t] PHASE %-14s end    %0.1f us, %0d errors", $time, ph_name,
             ($realtime - ph_t0) / 1000.0, errors - ph_err0);
`ifdef PG_STATES
    ps_acc(); ps_log({"end ", ph_name});
    $display("[%0t]   power state: PD_CTRL on %5.1f %%, PD_TGT on %5.1f %%", $time,
             100.0 * (ctrl_on_t - ph_ctrl0) / ($realtime - ph_t0),
             100.0 * (tgt_on_t - ph_tgt0) / ($realtime - ph_t0));
`endif
    ph_name = "";
  endtask

  task automatic idle_us(input int us);
    #(us * 1000.0);
  endtask

  //---------------------------------------------------------------------------
  // SCL frequency monitor (period of the last full SCL cycle in each phase)
  //---------------------------------------------------------------------------
  realtime scl_rise = 0, scl_per_min = 1.0e12;
  always @(posedge scl) begin
    if ((scl_rise > 0) && ($realtime - scl_rise < scl_per_min)) scl_per_min = $realtime - scl_rise;
    scl_rise = $realtime;
  end
  task automatic scl_meas_start();
    scl_rise    = 0;
    scl_per_min = 1.0e12;
  endtask
  task automatic scl_meas_report(input string what);
    if (scl_per_min < 1.0e11)
      $display("[%0t]   %s: f_SCL(max) = %0.1f kHz", $time, what, 1.0e6 / scl_per_min);
  endtask

  //---------------------------------------------------------------------------
  // Arm LPI Q-Channel clock controller of the DUT (free-running clk)
  //   ICG (latch + AND) gates the DUT PCLK
  //   lpi_try : Q_RUN -> Q_REQUEST -> Q_STOPPED (accepted, clock gated) or
  //             Q_DENIED -> Q_CONTINUE -> Q_RUN
  //   lpi_wake: Q_STOPPED -> clock on -> Q_EXIT -> Q_RUN
  //   lpi_auto: QACTIVE (2-FF synchronized) wakes the DUT after lpi_wake_lat
  //---------------------------------------------------------------------------
  bit   lpi_auto     = 1'b0;
  int   lpi_wake_lat = 0;
  int   n_wake       = 0;
  logic qact_s1 = 1'b0, qact_s2 = 1'b0;

  always_latch if (!clk) cg_lat = cg_en;
  assign pclk = clk & cg_lat;

  always @(posedge clk) begin
    qact_s1 <= qactive;
    qact_s2 <= qact_s1;
  end

  task automatic lpi_wake();
    @(posedge clk); #1;
    cg_en = 1'b1;
    qreqn = 1'b1;
    fork : f_exit
      do @(posedge clk); while (qacc !== 1'b1);
      begin
        repeat (20) @(posedge clk);
        $display("[%0t] ERROR Q_EXIT: QACCEPTn not raised", $time);
        errors++;
      end
    join_any
    disable f_exit;
    n_wake++;
  endtask

  task automatic lpi_try(output bit accepted);
    @(posedge clk); #1;
    qreqn    = 1'b0;
    accepted = 1'b0;
    fork : f_req
      begin
        do @(posedge clk); while ((qacc === 1'b1) && (qdeny === 1'b0));
        accepted = (qacc === 1'b0);
      end
      begin
        repeat (20) @(posedge clk);
        $display("[%0t] ERROR Q_REQUEST: no accept / deny", $time);
        errors++;
      end
    join_any
    disable f_req;
    if (accepted) begin
      @(posedge clk); #1;
      cg_en = 1'b0;                          // stop the DUT PCLK
    end else begin
      #1 qreqn = 1'b1;                       // Q_DENIED -> Q_CONTINUE
      do @(posedge clk); while (qdeny !== 1'b0);
    end
  endtask

  // request Q_STOPPED, retry while denied (QACTIVE still high after traffic)
  task automatic lpi_sleep(output bit accepted);
    accepted = 1'b0;
    for (int k = 0; (k < 20) && !accepted; k++) begin
      lpi_try(accepted);
      if (!accepted) #1000;
    end
  endtask

  initial forever begin
    @(posedge clk);
    if (lpi_auto && (cg_en === 1'b0) && (qact_s2 === 1'b1)) begin
      repeat (lpi_wake_lat) @(posedge clk);
      lpi_wake();
    end
  end

  //---------------------------------------------------------------------------
  // DMAC model of the DUT channel (4-phase req/ack; from the smoke TB)
  //   serves requests until 'count' items are moved (DMAC flow control) or a
  //   LAST_* request was served (peripheral flow control)
  //---------------------------------------------------------------------------
  task automatic dmac_serve(input logic [11:0] addr, input bit rx, input int count, input int blk,
                            ref logic [31:0] data[$], output string tlog);
    int          remaining;
    int          nx;
    logic [1:0]  typ;
    logic [31:0] v;
    bit          fin;
    string       tn [4];
    tn[0] = "SINGLE"; tn[1] = "LAST_SINGLE"; tn[2] = "BLOCK"; tn[3] = "LAST_BLOCK";
    remaining = count;
    tlog      = "";
    fin       = 1'b0;
    while (!fin) begin
      do @(posedge clk); while (d_dreq !== 1'b1);
      typ = d_dreq_t;
      repeat (2) @(posedge clk);             // DMAC arbitration latency
      nx = typ[1] ? blk : 1;
      if (nx > remaining) nx = remaining;
      for (int k = 0; k < nx; k++) begin
        if (rx) begin dbfm.rd(addr, v); data.push_back(v); end
        else    dbfm.wr(addr, data.pop_front());
      end
      remaining -= nx;
      fin  = typ[0] || (remaining == 0);
      tlog = {tlog, tn[typ], " "};
      @(posedge clk); #1;
      d_dack   = 1'b1;
      d_dack_t = (!typ[0] && (remaining == 0)) ? 2'b10 : 2'b00;   // LAST_OKAY / OKAY
      do @(posedge clk); while (d_dreq !== 1'b0);
      #1;
      d_dack   = 1'b0;
      d_dack_t = 2'b00;
    end
  endtask

  //---------------------------------------------------------------------------
  // TB target model 0x55: ACKs the address and every byte of a write
  //---------------------------------------------------------------------------
  task automatic tsl_xfer();
    logic [7:0] b;
    for (int k = 7; k >= 0; k--) begin @(posedge scl); b[k] = sda; end
    if (b !== {A_TSL, 1'b0}) return;          // not for this target
    forever begin
      @(negedge scl); #(TCLK * 4);           // ACK
      tsl_sda_oe = 1'b1;
      @(negedge scl); #(TCLK * 4);
      tsl_sda_oe = 1'b0;
      for (int k = 7; k >= 0; k--) @(posedge scl);
    end
  endtask

  initial forever begin
    @(negedge sda iff (scl === 1'b1));       // START / Sr
    fork : f_tsl
      tsl_xfer();
      @(posedge sda iff (scl === 1'b1));     // STOP
    join_any
    disable f_tsl;
    if (!(scl === 1'b1 && sda === 1'b1)) @(posedge sda iff (scl === 1'b1));
    tsl_sda_oe = 1'b0;
  end

  //---------------------------------------------------------------------------
  // CPU tasks
  //---------------------------------------------------------------------------
  task automatic dwr(input logic [11:0] a, input logic [31:0] v); dbfm.wr(a, v); endtask
  task automatic drd(input logic [11:0] a, output logic [31:0] v); dbfm.rd(a, v); endtask
  task automatic rwr(input logic [11:0] a, input logic [31:0] v); rbfm.wr(a, v); endtask
  task automatic rrd(input logic [11:0] a, output logic [31:0] v); rbfm.rd(a, v); endtask

  task automatic dcmds(input logic [31:0] c[$]); foreach (c[k]) dwr(R_CMD, c[k]); endtask
  task automatic rcmds(input logic [31:0] c[$]); foreach (c[k]) rwr(R_CMD, c[k]); endtask

  // DUT: interrupt driven wait (INTR_EN = mask, wait irq_o, read + W1C)
  task automatic dut_wait_irq(input logic [31:0] mask, input int tmo_us, input string what,
                              output logic [31:0] st);
    bit tmo;
    dwr(R_INTR_EN, mask);
    tmo = 1'b0;
    fork : f_irq
      wait (d_irq === 1'b1);
      begin #(tmo_us * 1000.0); tmo = 1'b1; end
    join_any
    disable f_irq;
    drd(R_INTR_STAT, st);
    dwr(R_INTR_EN, 32'h0);
    dwr(R_INTR_STAT, st & EV_ALL);           // W1C what was seen
    if (tmo || ((st & mask) == 0)) begin
      errors++;
      $display("[%0t] ERROR DUT %s: no interrupt (INTR_STAT 0x%08h)", $time, what, st);
    end
    while (d_irq === 1'b1) @(posedge clk);
  endtask

  // ref0: polled
  task automatic ref_wait_ev(input int bitn, input int tmo_us, input string what);
    logic [31:0] v;
    realtime     t0;
    t0 = $realtime;
    forever begin
      rrd(R_INTR_STAT, v);
      if (v[bitn]) break;
      if (($realtime - t0) > tmo_us * 1000.0) begin
        errors++;
        $display("[%0t] ERROR ref0 %s: timeout waiting INTR_STAT[%0d]", $time, what, bitn);
        break;
      end
      #1000;
    end
    rwr(R_INTR_STAT, 32'h1 << bitn);
  endtask

  task automatic dut_clear_ev();
    dwr(R_INTR_STAT, EV_ALL);
    dwr(R_CSTAT, 32'h7F);
  endtask

  task automatic ref_clear_ev();
    rwr(R_INTR_STAT, EV_ALL);
    rwr(R_CSTAT, 32'h7F);
  endtask

  task automatic dut_no_err(input string what);
    logic [31:0] v;
    drd(R_INTR_STAT, v);
    chk({"DUT no error event: ", what}, v & EV_BAD, 32'h0);
  endtask

  task automatic drain_dut_trx(input logic [31:0] exp[$], input string what);
    logic [31:0] v;
    logic [31:0] got[$];
    foreach (exp[k]) begin drd(R_TRXDATA, v); got.push_back(v); end
    chk_q({"DUT TRX ", what}, got, exp);
    drd(R_FIFO_STAT, v);
    chk({"DUT TRX empty ", what}, {26'd0, v[29:24]}, 32'h0);
  endtask

  task automatic drain_dut_crx(input logic [31:0] exp[$], input string what);
    logic [31:0] v;
    logic [31:0] got[$];
    foreach (exp[k]) begin drd(R_CRXDATA, v); got.push_back(v); end
    chk_q({"DUT CRX ", what}, got, exp);
  endtask

  task automatic drain_ref_trx(input logic [31:0] exp[$], input string what);
    logic [31:0] v;
    logic [31:0] got[$];
    foreach (exp[k]) begin rrd(R_TRXDATA, v); got.push_back(v); end
    chk_q({"ref0 TRX ", what}, got, exp);
  endtask

  task automatic drain_ref_crx(input logic [31:0] exp[$], input string what);
    logic [31:0] v;
    logic [31:0] got[$];
    foreach (exp[k]) begin rrd(R_CRXDATA, v); got.push_back(v); end
    chk_q({"ref0 CRX ", what}, got, exp);
  endtask

  // timing for PCLK = 50 MHz (half the cycle counts of the smoke TB at 100 MHz)
  task automatic cfg_speed(input bit is_dut, input int mode, input logic [31:0] ctrl);
    logic [31:0] t[4];
    unique case (mode)
      SM: t = '{32'h00F5_00FA, 32'h00EB_00C8, 32'h00EB_00C8, 32'h003E_000F};
      FM: t = '{32'h0032_0044, 32'h001E_001E, 32'h0041_001E, 32'h0014_000F};
      default: t = '{32'h0011_0019, 32'h000D_000D, 32'h0019_000D, 32'h0009_0005};
    endcase
    if (is_dut) begin
      dwr(R_CTRL, 32'h0);                    // EN = 0 unlocks the timing registers
      dwr(R_TIM_SCL, t[0]); dwr(R_TIM_STA, t[1]); dwr(R_TIM_STO, t[2]); dwr(R_TIM_DAT, t[3]);
      dwr(R_FILTER, 32'h0103);
      dwr(R_CTRL, ctrl);
    end else begin
      rwr(R_CTRL, 32'h0);
      rwr(R_TIM_SCL, t[0]); rwr(R_TIM_STA, t[1]); rwr(R_TIM_STO, t[2]); rwr(R_TIM_DAT, t[3]);
      rwr(R_FILTER, 32'h0103);
      rwr(R_CTRL, ctrl);
    end
  endtask

  // command lists
  function automatic void wr_cmds(input logic [6:0] a, input logic [7:0] d[$], output logic [31:0] c[$]);
    c = {};
    c.push_back(32'h100 | {a, 1'b0});
    foreach (d[k]) c.push_back(((k == d.size() - 1) ? 32'h200 : 32'h0) | d[k]);
  endfunction

  function automatic void rd_cmds(input logic [6:0] a, input int n, output logic [31:0] c[$]);
    c = {};
    c.push_back(32'h100 | {a, 1'b1});
    repeat (n - 1) c.push_back(32'h400);
    c.push_back(32'hE00);                    // READ + NACK + STOP
  endfunction

  // expected TRX content of the addressed target for a write
  function automatic void trx_wr(input logic [6:0] a, input logic [7:0] d[$], output logic [31:0] e[$]);
    e = {};
    e.push_back(32'h100 | {a, 1'b0});
    foreach (d[k]) e.push_back({24'd0, d[k]});
    e.push_back(32'h200);
  endfunction

  // expected CRX content of a controller read (last byte tagged)
  function automatic void crx_rd(input logic [7:0] d[$], output logic [31:0] e[$]);
    e = {};
    foreach (d[k]) e.push_back(((k == d.size() - 1) ? 32'h100 : 32'h0) | d[k]);
  endfunction

  //---------------------------------------------------------------------------
  // Scenarios
  //---------------------------------------------------------------------------
  // DUT controller write of n bytes to ref0
  task automatic s_ctrl_write(input string name, input string desc, input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    rnd_bytes(n, d);
    wr_cmds(A_REF, d, c);
    trx_wr(A_REF, d, e);
    dut_clear_ev(); ref_clear_ev();
    scl_meas_start();
    ph_begin(name, desc);
    dcmds(c);
    dut_wait_irq(32'h1 << I_CMPL, 5000, name, st);
    drd(R_CSTAT, st);
    chk({"DUT CSTAT ", name}, st, 32'h0);
    idle_us(2);
    ph_end();
    scl_meas_report(name);
    drain_ref_trx(e, name);
    dut_no_err(name);
  endtask

  // DUT controller read of n bytes from ref0 (ref0 TTX preloaded)
  task automatic s_ctrl_read(input string name, input string desc, input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    rnd_bytes(n, d);
    rd_cmds(A_REF, n, c);
    crx_rd(d, e);
    dut_clear_ev(); ref_clear_ev();
    foreach (d[k]) rwr(R_TTXDATA, d[k]);
    ph_begin(name, desc);
    dcmds(c);
    dut_wait_irq(32'h1 << I_CMPL, 5000, name, st);
    drain_dut_crx(e, name);
    drd(R_CSTAT, st);
    chk({"DUT CSTAT ", name}, st, 32'h0);
    idle_us(2);
    ph_end();
    drain_ref_trx('{32'h100 | {A_REF, 1'b1}, 32'h200}, name);
    dut_no_err(name);
  endtask

  // DUT: write 2 bytes, Sr, read 4 bytes
  task automatic s_ctrl_wr_sr_rd();
    logic [7:0]  w[$], r[$];
    logic [31:0] c[$], e[$], st;
    rnd_bytes(2, w);
    rnd_bytes(4, r);
    c = '{32'h100 | {A_REF, 1'b0}, w[0], w[1], 32'h100 | {A_REF, 1'b1}, 32'h400, 32'h400, 32'h400, 32'hE00};
    crx_rd(r, e);
    dut_clear_ev(); ref_clear_ev();
    foreach (r[k]) rwr(R_TTXDATA, r[k]);
    ph_begin("ctrl_wr_sr_rd", "DUT controller: write 2 B, repeated START, read 4 B (Fm)");
    dcmds(c);
    dut_wait_irq(32'h1 << I_CMPL, 5000, "wr_sr_rd", st);
    drain_dut_crx(e, "wr_sr_rd");
    drd(R_CSTAT, st);
    chk("DUT CSTAT wr_sr_rd", st, 32'h0);
    idle_us(2);
    ph_end();
    drain_ref_trx('{32'h100 | {A_REF, 1'b0}, w[0], w[1], 32'h300 | {A_REF, 1'b1}, 32'h200}, "wr_sr_rd");
    dut_no_err("wr_sr_rd");
  endtask

  // DUT: address NACK x3, interrupt service each time
  task automatic s_ctrl_nack();
    logic [31:0] st;
    dut_clear_ev();
    ph_begin("ctrl_nack", "DUT controller: 3 x write to an absent address (NACK), IRQ service");
    repeat (3) begin
      dcmds('{32'h100 | {A_NON, 1'b0}, 32'h2A5});
      dut_wait_irq(32'h1 << I_CMPL, 1000, "nack", st);
      chk("DUT NACK event", {31'd0, st[I_NACK]}, 32'd1);
      drd(R_CSTAT, st);
      chk("DUT CSTAT.NACK_ADDR", st, 32'h1);
      dwr(R_CSTAT, 32'h7F);
      idle_us(5);
    end
    ph_end();
  endtask

  // ref0 controller writes n bytes to the DUT target; DUT ISR on TSTOP drains TRX
  task automatic s_tgt_write(input string name, input string desc, input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    rnd_bytes(n, d);
    wr_cmds(A_DUT, d, c);
    trx_wr(A_DUT, d, e);
    dut_clear_ev(); ref_clear_ev();
    ph_begin(name, desc);
    rcmds(c);
    dut_wait_irq(32'h1 << I_TSTOP, 5000, name, st);
    drain_dut_trx(e, name);
    ref_wait_ev(I_CMPL, 5000, name);
    idle_us(2);
    ph_end();
    rrd(R_CSTAT, st);
    chk({"ref0 CSTAT ", name}, st, 32'h0);
    dut_no_err(name);
  endtask

  // ref0 reads n bytes from the DUT target; DUT TTX loaded by the CPU first
  task automatic s_tgt_read(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    rnd_bytes(n, d);
    rd_cmds(A_DUT, n, c);
    crx_rd(d, e);
    dut_clear_ev(); ref_clear_ev();
    ph_begin("tgt_rd", $sformatf("ref0 reads %0d B from the DUT target (TTX loaded by CPU)", n));
    foreach (d[k]) dwr(R_TTXDATA, d[k]);
    rcmds(c);
    dut_wait_irq(32'h1 << I_TSTOP, 5000, "tgt_rd", st);
    chk("DUT TTX_DONE", {31'd0, st[I_TTX_DONE]}, 32'd1);
    drain_dut_trx('{32'h100 | {A_DUT, 1'b1}, 32'h200}, "tgt_rd");
    ref_wait_ev(I_CMPL, 5000, "tgt_rd");
    idle_us(2);
    ph_end();
    drain_ref_crx(e, "tgt_rd");
    dut_no_err("tgt_rd");
  endtask

  // ref0 reads n bytes, DUT TTX empty: target stretches SCL, TX_REQ, ISR after 20 us
  task automatic s_tgt_read_txreq(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    rnd_bytes(n, d);
    rd_cmds(A_DUT, n, c);
    crx_rd(d, e);
    dut_clear_ev(); ref_clear_ev();
    ph_begin("tgt_rd_txreq", $sformatf("ref0 reads %0d B, DUT TTX empty: SCL stretched, TX_REQ ISR after 20 us", n));
    rcmds(c);
    dut_wait_irq(32'h1 << I_TX_REQ, 5000, "tx_req", st);
    idle_us(20);                             // interrupt latency
    drain_dut_trx('{32'h100 | {A_DUT, 1'b1}}, "txreq addr");
    foreach (d[k]) dwr(R_TTXDATA, d[k]);
    dwr(R_INTR_STAT, 32'h1 << I_TX_REQ);
    dut_wait_irq(32'h1 << I_TSTOP, 5000, "txreq stop", st);
    drain_dut_trx('{32'h200}, "txreq stop");
    ref_wait_ev(I_CMPL, 5000, "tgt_rd_txreq");
    idle_us(2);
    ph_end();
    drain_ref_crx(e, "tgt_rd_txreq");
    dut_no_err("tgt_rd_txreq");
  endtask

  // ref0 writes n bytes to the TB target 0x55: DUT only observes the bus
  task automatic s_bus_other(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], st;
    rnd_bytes(n, d);
    wr_cmds(A_TSL, d, c);
    dut_clear_ev(); ref_clear_ev();
    ph_begin("bus_other", $sformatf("ref0 writes %0d B to another target (0x55); DUT enabled, not addressed", n));
    rcmds(c);
    ref_wait_ev(I_CMPL, 5000, "bus_other");
    idle_us(2);
    ph_end();
    rrd(R_CSTAT, st);
    chk("ref0 CSTAT bus_other (0x55 ACKed)", st, 32'h0);
    drd(R_FIFO_STAT, st);
    chk("DUT TRX empty (not addressed)", {26'd0, st[29:24]}, 32'h0);
  endtask

  // DUT controller write, commands moved by the DMA (SEL = CMD, BLK = 4)
  task automatic s_dma_ctrl_write(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    string       tl;
    rnd_bytes(n, d);
    wr_cmds(A_REF, d, c);
    trx_wr(A_REF, d, e);
    dut_clear_ev(); ref_clear_ev();
    ph_begin("dma_ctrl_wr", $sformatf("DUT controller write %0d B to ref0, CMD FIFO fed by DMA (BLK 4)", n));
    dwr(R_DMA_BLK, 32'h4);
    fork
      dmac_serve(R_CMD, 1'b0, c.size(), 4, c, tl);
      dwr(R_DMA_CTRL, DMA_CMD);
    join
    dut_wait_irq(32'h1 << I_CMPL, 5000, "dma_ctrl_wr", st);
    drd(R_DMA_STAT, st);
    chk("DUT DMA_STAT (DONE) dma_ctrl_wr", st, 32'h0000_0100);
    dwr(R_DMA_STAT, 32'h0001_0100);
    dwr(R_DMA_CTRL, 32'h0);
    dwr(R_DMA_BLK, 32'h0);
    drd(R_CSTAT, st);
    chk("DUT CSTAT dma_ctrl_wr", st, 32'h0);
    idle_us(2);
    ph_end();
    $display("[%0t]   DMA CMD requests: %s", $time, tl);
    drain_ref_trx(e, "dma_ctrl_wr");
    dut_no_err("dma_ctrl_wr");
  endtask

  // DUT controller read, CRX drained by the DMA (SEL = CRX, BLK = 4)
  task automatic s_dma_ctrl_read(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], got[$], st;
    string       tl;
    rnd_bytes(n, d);
    rd_cmds(A_REF, n, c);
    crx_rd(d, e);
    dut_clear_ev(); ref_clear_ev();
    foreach (d[k]) rwr(R_TTXDATA, d[k]);
    ph_begin("dma_ctrl_rd", $sformatf("DUT controller read %0d B from ref0, CRX drained by DMA (BLK 4)", n));
    dwr(R_DMA_BLK, 32'h4);
    dwr(R_DMA_CTRL, DMA_CRX);
    fork
      dmac_serve(R_CRXDATA, 1'b1, n, 4, got, tl);
      dcmds(c);
    join
    dut_wait_irq(32'h1 << I_CMPL, 5000, "dma_ctrl_rd", st);
    dwr(R_DMA_STAT, 32'h0001_0100);
    dwr(R_DMA_CTRL, 32'h0);
    dwr(R_DMA_BLK, 32'h0);
    idle_us(2);
    ph_end();
    $display("[%0t]   DMA CRX requests: %s", $time, tl);
    chk_q("DUT DMA CRX", got, e);
    drain_ref_trx('{32'h100 | {A_REF, 1'b1}, 32'h200}, "dma_ctrl_rd");
    dut_no_err("dma_ctrl_rd");
  endtask

  // ref0 writes n bytes to the DUT target, TRX drained by the DMA (SEL = TRX, PFC)
  task automatic s_dma_tgt_rx(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], got[$], st;
    string       tl;
    rnd_bytes(n, d);
    wr_cmds(A_DUT, d, c);
    trx_wr(A_DUT, d, e);
    dut_clear_ev(); ref_clear_ev();
    ph_begin("dma_tgt_rx", $sformatf("ref0 writes %0d B to the DUT target, TRX drained by DMA (PFC, BLK 4)", n));
    dwr(R_DMA_BLK, 32'h4);
    dwr(R_DMA_CTRL, DMA_TRX | DMA_PFC);
    fork
      dmac_serve(R_TRXDATA, 1'b1, 1000, 4, got, tl);
      begin rcmds(c); ref_wait_ev(I_CMPL, 5000, "dma_tgt_rx"); end
    join
    drd(R_DMA_STAT, st);
    chk("DUT DMA_STAT (DONE) dma_tgt_rx", st, 32'h0000_0100);
    dwr(R_DMA_STAT, 32'h0001_0100);
    dwr(R_DMA_CTRL, 32'h0);
    dwr(R_DMA_BLK, 32'h0);
    dut_clear_ev();
    idle_us(2);
    ph_end();
    $display("[%0t]   DMA TRX requests: %s", $time, tl);
    chk_q("DUT DMA TRX", got, e);
    rrd(R_CSTAT, st);
    chk("ref0 CSTAT dma_tgt_rx", st, 32'h0);
  endtask

  // DUT PCLK stopped through the Q-Channel, bus idle
  task automatic s_qch_stopped(input string name, input string desc, input int us);
    bit acc;
    dut_clear_ev();
    idle_us(1);
    lpi_sleep(acc);                          // denied while the bus monitor has not yet seen the bus idle
    chk("DUT Q-Channel request accepted (idle)", {31'd0, acc}, 32'd1);
    ph_begin(name, $sformatf("Q-Channel Q_STOPPED: DUT PCLK gated by the SoC, bus idle, %0d us%s", us, desc));
    idle_us(us);
    ph_end();
    lpi_wake();
    chk("DUT QACCEPTn after wake", {31'd0, qacc}, 32'd1);
  endtask

  // sleep (Q_STOPPED) with wake-up on traffic: ref0 writes to the DUT target,
  // QACTIVE wakes the DUT, ISR drains TRX, DUT is stopped again
  task automatic s_qch_wake_tgt(input int n);
    logic [7:0]  d[$];
    logic [31:0] c[$], e[$], st;
    bit          acc;
    int          nw;
    rnd_bytes(n, d);
    wr_cmds(A_DUT, d, c);
    trx_wr(A_DUT, d, e);
    dut_clear_ev(); ref_clear_ev();
    idle_us(1);
    lpi_auto     = 1'b1;
    lpi_wake_lat = 10;                       // 200 ns < tHD;STA
    nw           = n_wake;
    ph_begin("qch_wake_tgt", $sformatf("Q_STOPPED 10 us, woken by START, ref0 writes %0d B to DUT, ISR, Q_STOPPED 30 us", n));
    lpi_sleep(acc);
    chk("DUT accepted before wake", {31'd0, acc}, 32'd1);
    idle_us(10);
    rcmds(c);
    ref_wait_ev(I_CMPL, 5000, "qch_wake_tgt");
    chk("DUT woken by START", n_wake, nw + 1);
    drain_dut_trx(e, "qch_wake_tgt");
    dut_clear_ev();
    idle_us(2);
    lpi_sleep(acc);
    chk("DUT accepted after ISR", {31'd0, acc}, 32'd1);
    idle_us(30);
    ph_end();
    lpi_auto = 1'b0;
    lpi_wake();
    rrd(R_CSTAT, st);
    chk("ref0 CSTAT qch_wake_tgt (DUT ACKed)", st, 32'h0);
  endtask

`ifdef PA_SIM
  //---------------------------------------------------------------------------
  // Questa Power Aware simulation (RTL with PG_EN = 1 + upf/apb_i2c_lp.upf):
  // drive the top supply ports of the DUT, count the domain power cycles
  //---------------------------------------------------------------------------
  import UPF::*;
  initial begin
    void'(supply_on("/tb_power/dut/VDD", 1.8));
    void'(supply_on("/tb_power/dut/VSS", 0.0));
  end
`endif

  //---------------------------------------------------------------------------
  // Main
  //---------------------------------------------------------------------------
  initial begin : p_main
    logic [31:0] v;
    $timeformat(-6, 3, " us", 12);
    phf = $fopen("phases.txt", "w");
    $fdisplay(phf, "# name t0_ps t1_ps pclk_edges description   (tb_power, PCLK 50 MHz, scope tb_power/dut)");
    repeat (10) @(posedge clk);
    #(TCLK / 4) rst_n = 1'b1;
    repeat (5) @(posedge clk);

    // ref0: Fm, target 0x3A, controller + target enabled
    rwr(R_TADDR, {24'd0, 1'b1, A_REF});
    cfg_speed(1'b0, FM, 32'h7);

    // ---- IP disabled (after reset) ------------------------------------------
    drd(R_VERSION, v);
    chk("DUT VERSION", v, 32'h0002_0200);
    drd(R_PARAM, v);
    chk("DUT PARAM", v, 32'h0000_1F10);
    ph_begin("off_idle", "after reset, CTRL.EN = 0, no APB / bus activity");
    idle_us(40);
    ph_end();
    ph_begin("off_apb_other", "CTRL.EN = 0, shared APB busy with transfers to other slaves (PSEL = 0)");
    dbfm.foreign(1000);
    ph_end();

    // ---- configuration --------------------------------------------------------
    ph_begin("config", "CPU configures the DUT: timing (Fm), filter, target 0x2B, CTRL = EN|CTRL_EN|TGT_EN");
    dwr(R_TADDR, {24'd0, 1'b1, A_DUT});
    dwr(R_TCFG, 32'h0);
    cfg_speed(1'b1, FM, 32'h7);
    dwr(R_INTR_EN, 32'h0);
    idle_us(1);
    ph_end();

    // ---- enabled, idle --------------------------------------------------------
    ph_begin("en_idle", "enabled (controller + target), bus idle, no APB");
    idle_us(40);
    ph_end();
    ph_begin("apb_poll", "enabled, bus idle, CPU polls STATUS / INTR_STAT / FIFO_STAT back-to-back");
    begin
      realtime t_end;
      t_end = $realtime + 40000.0;            // (no disable: the BFM holds a semaphore)
      while ($realtime < t_end) begin drd(R_STATUS, v); drd(R_INTR_STAT, v); drd(R_FIFO_STAT, v); end
    end
    ph_end();

    // ---- controller -----------------------------------------------------------
    s_ctrl_write("ctrl_wr_fm", "DUT controller writes 8 B to ref0 (Fm ~385 kHz)", 8);
    s_ctrl_read ("ctrl_rd_fm", "DUT controller reads 8 B from ref0 (Fm)", 8);
    s_ctrl_wr_sr_rd();
    s_ctrl_nack();

    // ---- target ---------------------------------------------------------------
    s_tgt_write("tgt_wr", "ref0 writes 8 B to the DUT target (Fm), ISR on TSTOP drains TRX", 8);
    s_tgt_read(8);
    s_tgt_read_txreq(4);
    s_bus_other(8);

    // ---- DMA ------------------------------------------------------------------
    s_dma_ctrl_write(8);
    s_dma_ctrl_read(8);
    s_dma_tgt_rx(6);

    // ---- power states without the target (CTRL = EN | CTRL_EN, TGT_EN = 0) -----
    // PG_EN = 1: PD_TGT is no longer needed and switches off (after PG_HYST
    // cycles); PD_CTRL is on only while the controller has work
    dwr(R_CTRL, 32'h3);
    idle_us(2);
    ph_begin("ctrl_only_idle", "CTRL = EN | CTRL_EN (target disabled), bus idle, no APB");
    idle_us(40);
    ph_end();
    s_ctrl_write("ctrl_only_wr", "target disabled: DUT controller writes 8 B to ref0 (Fm)", 8);
    s_ctrl_read ("ctrl_only_rd", "target disabled: DUT controller reads 8 B from ref0 (Fm)", 8);
    s_qch_stopped("qch_stop_ctrl", " (target disabled)", 40);
    dwr(R_CTRL, 32'h7);
    idle_us(2);

    // ---- bus speed --------------------------------------------------------------
    cfg_speed(1'b1, SM, 32'h7);
    cfg_speed(1'b0, SM, 32'h7);
    idle_us(10);
    s_ctrl_write("ctrl_wr_sm", "DUT controller writes 4 B to ref0 (Sm ~100 kHz)", 4);
    cfg_speed(1'b1, FP, 32'h7);
    cfg_speed(1'b0, FP, 32'h7);
    idle_us(10);
    s_ctrl_write("ctrl_wr_fmp", "DUT controller writes 8 B to ref0 (Fm+ ~0.9 MHz)", 8);
    cfg_speed(1'b1, FM, 32'h7);
    cfg_speed(1'b0, FM, 32'h7);
    idle_us(10);

    // ---- Q-Channel --------------------------------------------------------------
    s_qch_stopped("qch_stopped", " (target enabled)", 40);
    s_qch_wake_tgt(4);

    // ---- enabled idle again (steady state after all traffic) --------------------
    dut_clear_ev();
    idle_us(1);
    ph_begin("en_idle_end", "enabled, bus idle, after all scenarios");
    idle_us(40);
    ph_end();

    $fclose(phf);
    $display("\n==================================================");
    if (errors == 0) $display(" TB_POWER PASSED  (%0d checks)", checks);
    else             $display(" TB_POWER FAILED  (%0d errors / %0d checks)", errors, checks);
    $display("==================================================\n");
    $finish;
  end

  initial begin
    #20ms;
    $display("[%0t] ERROR global timeout (phase %s)", $time, ph_name);
    $display(" TB_POWER FAILED (timeout)");
    $finish;
  end

endmodule

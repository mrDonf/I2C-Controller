//-----------------------------------------------------------------------------
// i2c_pmu - power sequencer of one switchable power domain (always-on)
//
//   Autonomous power gating: the domain is switched off after it has not
//   been needed for HYST consecutive cycles, and switched on again as soon
//   as it is needed (the APB access that needs it is held with PREADY = 0
//   until the domain is ready, see apb_i2c).
//
//   need : domain needed. Built by the parent only from always-on signals
//          while the domain is not ready, and additionally from the
//          domain's own "stay on" / FIFO status while it is ready.
//
//   Sequence (every control output comes straight from a flop: glitch free)
//
//     state   | iso_en | dom_rst_n | clk_en | sw_on | ready
//     P_ON    |   0    |    1      |   1    |   1   |   1
//     P_ISO   |   1    |    1      |   1    |   1   |   0    1 cycle
//     P_OFF   |   1    |    0      |   0    |   0   |   0
//     P_UP    |   1    |    0      |   0    |   1   |   0    PWRUP cycles
//     P_RST   |   1    |    1      |   1    |   1   |   0    1 cycle
//
//     P_ON  -> P_ISO : not needed for HYST cycles
//     P_ISO -> P_ON  : needed again (domain still powered and intact)
//     P_ISO -> P_OFF : isolate, reset, stop the clock, open the switch
//     P_OFF -> P_UP  : needed: close the switch, keep reset and isolation
//     P_UP  -> P_RST : supply settled (PWRUP cycles = switch ramp time; a
//                      switch with an acknowledge output would end P_UP)
//     P_RST -> P_ON  : reset released, clock running: remove isolation
//
//   No retention: the domain is switched off only at a state that its reset
//   state reproduces exactly at its ports (idle FSM, empty FIFOs - an empty
//   FIFO is the same whatever its pointer values), see apb_i2c.
//
//   PG_EN = 0: no sequencer, the domain is always on (reference behaviour).
//-----------------------------------------------------------------------------
module i2c_pmu #(
  parameter bit PG_EN = 1'b0,
  parameter int HYST  = 32,      // idle cycles before power-down, 1..256
  parameter int PWRUP = 4,       // power-up (switch ramp) cycles, 1..256
  parameter bit CG_EN = 1'b1
) (
  input  logic clk,
  input  logic rst_n,
  input  logic cg_te,
  input  logic need,
  output logic ready,
  output logic iso_en,
  output logic dom_rst_n,
  output logic clk_en,
  output logic sw_on,
  output logic busy            // power sequence in progress (needs the clock)
);

  if (!PG_EN) begin : g_on
    assign ready     = 1'b1;
    assign iso_en    = 1'b0;
    assign dom_rst_n = 1'b1;
    assign clk_en    = 1'b1;
    assign sw_on     = 1'b1;
    assign busy      = 1'b0;
  end else begin : g_pg
    if ((HYST < 1) || (HYST > 256) || (PWRUP < 1) || (PWRUP > 256)) begin : g_bad
      $fatal(1, "i2c_pmu: HYST and PWRUP must be 1..256");
    end

    localparam logic [2:0] P_ON  = 3'd0;
    localparam logic [2:0] P_ISO = 3'd1;
    localparam logic [2:0] P_OFF = 3'd2;
    localparam logic [2:0] P_UP  = 3'd3;
    localparam logic [2:0] P_RST = 3'd4;

    localparam logic [7:0] HYST_M1  = 8'(HYST - 1);
    localparam logic [7:0] PWRUP_M1 = 8'(PWRUP - 1);

    logic [2:0] r_state, state_nxt;
    logic [7:0] r_cnt,   cnt_nxt;
    logic       r_iso, r_rst_n, r_clk_en, r_sw;
    logic       iso_nxt, rst_n_nxt, clk_en_nxt, sw_nxt;

    always_comb begin : p_nxt
      state_nxt = r_state;
      cnt_nxt   = r_cnt;
      unique case (r_state)
        P_ON:
          if (need)                    cnt_nxt = 8'd0;
          else if (r_cnt == HYST_M1)   begin state_nxt = P_ISO; cnt_nxt = 8'd0; end
          else                         cnt_nxt = r_cnt + 8'd1;
        P_ISO:
          if (need)                    state_nxt = P_ON;
          else                         state_nxt = P_OFF;
        P_OFF:
          if (need)                    begin state_nxt = P_UP; cnt_nxt = 8'd0; end
        P_UP:
          if (r_cnt == PWRUP_M1)       begin state_nxt = P_RST; cnt_nxt = 8'd0; end
          else                         cnt_nxt = r_cnt + 8'd1;
        P_RST:                         state_nxt = P_ON;
        default:                       state_nxt = P_ON;
      endcase
    end

    assign iso_nxt    = (state_nxt != P_ON);
    assign rst_n_nxt  = (state_nxt != P_OFF) && (state_nxt != P_UP);
    assign clk_en_nxt = rst_n_nxt;
    assign sw_nxt     = (state_nxt != P_OFF);

    // self-gated: clocked only while the sequencer moves or counts
    lp_sgreg #(.W(15), .RST({P_ON, 8'd0, 1'b0, 1'b1, 1'b1, 1'b1}), .CG_EN(CG_EN)) u_regs (
      .clk (clk), .rst_n (rst_n), .te (cg_te),
      .d   ({state_nxt, cnt_nxt, iso_nxt, rst_n_nxt, clk_en_nxt, sw_nxt}),
      .q   ({r_state,   r_cnt,   r_iso,   r_rst_n,   r_clk_en,   r_sw})
    );

    assign ready     = (r_state == P_ON);
    assign iso_en    = r_iso;
    assign dom_rst_n = r_rst_n;
    assign clk_en    = r_clk_en;
    assign sw_on     = r_sw;
    assign busy      = (r_state == P_ISO) | (r_state == P_UP) | (r_state == P_RST);
  end

endmodule

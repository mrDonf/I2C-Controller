//-----------------------------------------------------------------------------
// i2c_bus_mon (spec 4.3) - cg_rtl
//   - START / STOP detection
//   - bus busy / bus free (tBUF), bus-idle detection
//   - bit counter, bus error (misplaced START/STOP)
//   - Hs-mode detection (S + 0000_1xxx + NACK) and exit on STOP
//   - SCL low timeout
//
// Register groups (one load enable each, exact: a group is enabled in every
// cycle in which one of its registers would change)
//   T : SCL-low timeout counter (25 flops) - only while counting (TOUT_EN,
//       SCL low)
//   I : bus-idle counter (16 flops)        - only while counting; stops once
//       both thresholds (IDLE_VAL, TBUF) are passed (the value is no longer
//       observable afterwards)
//   S : bus state (10 flops)               - only on line edges, enable
//       changes, threshold crossings, bus clear
//   With the bus idle (or CTRL.EN = 0) no group is enabled.
//-----------------------------------------------------------------------------
module i2c_bus_mon (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        en,             // CTRL.EN and not soft reset
  input  logic        busclr_active,  // controller is doing bus clear
  input  logic        scl_f,
  input  logic        sda_f,
  input  logic        scl_rise,
  input  logic        scl_fall,
  input  logic        sda_rise,
  input  logic        sda_fall,
  input  logic [15:0] tbuf,           // TIM_STO.TBUF   (0 behaves as 1)
  input  logic [15:0] idle_val,       // BUSIDLE.IDLE_VAL (0 behaves as 1)
  input  logic        tout_en,
  input  logic [23:0] tout_val,       // TIMEOUT.TOUT_VAL (0 behaves as 1)
  output logic        start_det,      // 1-cycle pulse
  output logic        stop_det,       // 1-cycle pulse
  output logic        bus_busy,
  output logic        bus_free,
  output logic        idle,           // nothing to track: disabled, or bus idle with SCL = SDA = 1
  output logic        hs_active,
  output logic        hs_det,         // 1-cycle pulse
  output logic        bus_err,        // 1-cycle pulse
  output logic        scl_tout        // 1-cycle pulse
);

  import apb_i2c_pkg::min1;

  //---------------------------------------------------------------------------
  // START / STOP: SDA edge while SCL is high in this and the previous cycle
  //---------------------------------------------------------------------------
  assign start_det = en & sda_fall & scl_f & ~scl_rise;
  assign stop_det  = en & sda_rise & scl_f & ~scl_rise;

  //===========================================================================
  // Group I: bus idle counter - consecutive cycles with SCL = SDA = 1 (also
  // the tBUF counter after a STOP). Saturates once both thresholds are passed.
  //===========================================================================
  logic [15:0] r_idle_cnt, idle_cnt_nxt;
  logic        idle_rc;        // counter cleared
  logic        idle_inc;
  logic        idle_reached;
  logic        tbuf_reached;
  logic        i_en;

  assign idle_reached = (r_idle_cnt >= min1(idle_val));
  assign tbuf_reached = (r_idle_cnt >  min1(tbuf));
  assign idle_rc      = ~en | ~(scl_f & sda_f);
  assign idle_inc     = ~idle_rc & (r_idle_cnt != 16'hFFFF) & ~(idle_reached & tbuf_reached);
  assign idle_cnt_nxt = ({16{idle_inc & ~idle_rc}}  & (r_idle_cnt + 16'd1)) |   // count
                        ({16{~idle_rc & ~idle_inc}} & r_idle_cnt);           // hold (clear: 0)
  assign i_en         = idle_rc ? (r_idle_cnt != 16'd0) : idle_inc;

  always_ff @(posedge clk or negedge rst_n) begin : p_idle_cnt
    if (!rst_n)    r_idle_cnt <= 16'd0;
    else if (i_en) r_idle_cnt <= idle_cnt_nxt;
  end

`ifdef CG_CHECK
  a_cg_i: assert property (@(posedge clk) disable iff (!rst_n)
                           !i_en |-> (idle_cnt_nxt == r_idle_cnt))
    else $error("a_cg_i: group enable is 0 while its next state differs");
`endif

  //===========================================================================
  // Group T: SCL low timeout (reported once per continuous SCL-low period).
  // r_tout_n = SCL-low cycles including the current one (1 when SCL is high).
  //===========================================================================
  logic [23:0] r_tout_n, tout_n_nxt;
  logic        r_tout_hit, tout_hit_nxt;
  logic        tout_clr;
  logic        tout_run;       // counting
  logic        tout_reached;
  logic        t_en;

  assign tout_clr     = ~en | ~tout_en | scl_f;
  assign tout_reached = (r_tout_n >= tout_val);
  assign tout_run     = ~tout_clr & ~r_tout_hit & ~tout_reached;
  assign tout_n_nxt   = ({24{tout_clr}} & 24'd1) |                            // clear to 1
                        ({24{tout_run}} & (r_tout_n + 24'd1)) |               // count
                        ({24{~tout_clr & ~tout_run}} & r_tout_n);             // hold
  assign tout_hit_nxt = ~tout_clr & (tout_reached | r_tout_hit);
  assign t_en         = tout_clr ? (r_tout_hit | (r_tout_n != 24'd1)) : ~r_tout_hit;

  always_ff @(posedge clk or negedge rst_n) begin : p_tout
    if (!rst_n) begin
      r_tout_n   <= 24'd1;
      r_tout_hit <= 1'b0;
    end else if (t_en) begin
      r_tout_n   <= tout_n_nxt;
      r_tout_hit <= tout_hit_nxt;
    end
  end

`ifdef CG_CHECK
  a_cg_t: assert property (@(posedge clk) disable iff (!rst_n)
                           !t_en |-> ({tout_n_nxt, tout_hit_nxt} == {r_tout_n, r_tout_hit}))
    else $error("a_cg_t: group enable is 0 while its next state differs");
`endif

  assign scl_tout = ~tout_clr & ~r_tout_hit & tout_reached;

  //===========================================================================
  // Group S: bus state
  //===========================================================================
  logic       r_en_d;         // CTRL.EN delayed (detects 0 -> 1)
  logic       r_busy,      busy_nxt;
  logic       r_tbuf_done, tbuf_done_nxt;
  logic [3:0] r_bit_cnt,   bit_cnt_nxt;
  logic       r_bit_valid, bit_valid_nxt;    // bit counter is aligned to a START
  logic       r_hs_code,   hs_code_nxt;      // first byte after S still matches 0000_1xxx + NACK
  logic       r_hs_active, hs_active_nxt;
  logic       ack_clk_end;                   // SCL falling edge of the 9th clock
  logic       hs_bit_ok;                     // SDA value of the current bit matches the code

  //---------------------------------------------------------------------------
  // Busy / tBUF (set / clear equations)
  //   (start_det and stop_det are never active together)
  //---------------------------------------------------------------------------
  logic busy_set, busy_clr, tbuf_set, tbuf_clr;

  assign busy_set = en & (~r_en_d | start_det);            // just enabled: state unknown
  assign busy_clr = ~en | (r_en_d & ~start_det & (stop_det | idle_reached));
  assign busy_nxt = busy_set | (r_busy & ~busy_clr);

  assign tbuf_clr = ~en | ~r_en_d | stop_det;
  assign tbuf_set = ~tbuf_clr & ~start_det & (idle_reached | (~r_busy & tbuf_reached));
  assign tbuf_done_nxt = tbuf_set | (r_tbuf_done & ~tbuf_clr);

  assign bus_busy = r_busy;
  assign bus_free = ~r_busy & r_tbuf_done;

  // quiescent (Q-Channel, spec 4.12.1 Q5); r_en_d covers the enable cycle
  // before r_busy is set
  assign idle     = ~en | (r_en_d & ~r_busy & scl_f & sda_f);

  //---------------------------------------------------------------------------
  // Bit counter and bus error
  //---------------------------------------------------------------------------
  logic bit_zero, bit_inc;

  assign ack_clk_end   = scl_fall & (r_bit_cnt == 4'd9);
  assign bit_zero      = ~en | busclr_active | start_det | stop_det |
                         (~(scl_rise & (r_bit_cnt != 4'd9)) & ack_clk_end);
  assign bit_inc       = ~bit_zero & scl_rise & (r_bit_cnt != 4'd9);
  assign bit_cnt_nxt   = ({4{bit_inc & ~bit_zero}}  & (r_bit_cnt + 4'd1)) |   // count
                         ({4{~bit_zero & ~bit_inc}} & r_bit_cnt);           // hold (clear: 0)

  assign bit_valid_nxt = ~(~en | busclr_active) & (start_det | (r_bit_valid & ~stop_det));

  assign bus_err = ~busclr_active & r_bit_valid & (start_det | stop_det) & (r_bit_cnt >= 4'd2);

  //---------------------------------------------------------------------------
  // Hs-mode detection: the first byte after a START in F/S mode is checked
  // bit by bit against 0000_1xxx followed by NACK
  //---------------------------------------------------------------------------
  always_comb begin : p_hs_bit_ok
    unique case (r_bit_cnt)
      4'd0, 4'd1, 4'd2, 4'd3: hs_bit_ok = ~sda_f;   // must be 0
      4'd4, 4'd8:             hs_bit_ok =  sda_f;   // 1, NACK
      default:                hs_bit_ok = 1'b1;     // MCODE
    endcase
  end

  logic hs_code_clr;

  assign hs_code_clr = ~en | stop_det | (~start_det & ((scl_rise & ~hs_bit_ok) | (~scl_rise & ack_clk_end)));
  assign hs_code_nxt = ~hs_code_clr & ((start_det & ~r_hs_active) | (~start_det & r_hs_code));

  // (START / STOP need SCL high, ack_clk_end SCL falling: never together)
  assign hs_det        = en & r_hs_code & ack_clk_end;
  assign hs_active_nxt = ~(~en | stop_det) & (hs_det | r_hs_active);
  assign hs_active     = r_hs_active;

  //---------------------------------------------------------------------------
  // Group S enable: line edges, enable change, threshold crossings, bus clear
  //---------------------------------------------------------------------------
  logic s_en;

  assign s_en = (en ^ r_en_d) | scl_rise | scl_fall | sda_rise | sda_fall | busclr_active |
                (r_busy & idle_reached) |
                (~r_tbuf_done & (idle_reached | (~r_busy & tbuf_reached)));

  always_ff @(posedge clk or negedge rst_n) begin : p_state
    if (!rst_n) begin
      r_en_d      <= 1'b0;
      r_busy      <= 1'b0;
      r_tbuf_done <= 1'b0;
      r_bit_cnt   <= 4'd0;
      r_bit_valid <= 1'b0;
      r_hs_code   <= 1'b0;
      r_hs_active <= 1'b0;
    end else if (s_en) begin
      r_en_d      <= en;
      r_busy      <= busy_nxt;
      r_tbuf_done <= tbuf_done_nxt;
      r_bit_cnt   <= bit_cnt_nxt;
      r_bit_valid <= bit_valid_nxt;
      r_hs_code   <= hs_code_nxt;
      r_hs_active <= hs_active_nxt;
    end
  end

`ifdef CG_CHECK
  a_cg_s: assert property (@(posedge clk) disable iff (!rst_n)
                           !s_en |-> ({en, busy_nxt, tbuf_done_nxt, bit_cnt_nxt, bit_valid_nxt,
                                       hs_code_nxt, hs_active_nxt} ==
                                      {r_en_d, r_busy, r_tbuf_done, r_bit_cnt, r_bit_valid,
                                       r_hs_code, r_hs_active}))
    else $error("a_cg_s: group enable is 0 while its next state differs");
`endif

endmodule

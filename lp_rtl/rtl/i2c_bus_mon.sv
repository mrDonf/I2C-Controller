//-----------------------------------------------------------------------------
// i2c_bus_mon (spec 4.3) - low-power edition, always-on domain
//   - START / STOP detection
//   - bus busy / bus free (tBUF), bus-idle detection
//   - bit counter, bus error (misplaced START/STOP)
//   - Hs-mode detection (S + 0000_1xxx + NACK) and exit on STOP
//   - SCL low timeout
//   - first-byte tracker of the target (moved here from i2c_tgt so that the
//     target can be power-gated without losing transaction history): "a real
//     address byte was transferred in this transaction" and the Sr tag of the
//     next address entry (TAG_START / TAG_RSTART, spec 4.5.2). Bit-exact
//     replica of the target's T_ADDR byte reception.
//
// Clock gating (three groups, exact: each group is clocked in every cycle in
// which one of its registers would change)
//   T : SCL-low timeout counter      - only while counting (TOUT_EN, SCL low)
//   I : bus-idle counter             - only while counting; stops as soon as
//                                      both thresholds (IDLE_VAL, TBUF) are
//                                      passed (early saturation: the value
//                                      is no longer observable afterwards)
//   S : bus state + first-byte tracker - only on line edges, enable changes,
//                                      threshold crossings, bus clear
//   With the bus idle (or CTRL.EN = 0) no flop of this module is clocked.
//-----------------------------------------------------------------------------
`include "lp_defs.svh"

module i2c_bus_mon #(
  parameter bit CG_EN = 1'b1
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        cg_te,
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
  output logic        scl_tout,       // 1-cycle pulse
  output logic        tgt_is_sr       // target: next address entry is TAG_RSTART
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
  logic        en_i;
  logic        gclk_i;

  assign idle_reached = (r_idle_cnt >= min1(idle_val));
  assign tbuf_reached = (r_idle_cnt >  min1(tbuf));
  assign idle_rc      = ~en | ~(scl_f & sda_f);
  assign idle_inc     = ~idle_rc & (r_idle_cnt != 16'hFFFF) & ~(idle_reached & tbuf_reached);
  assign idle_cnt_nxt = idle_rc ? 16'd0 : idle_inc ? (r_idle_cnt + 16'd1) : r_idle_cnt;
  assign en_i         = idle_rc ? (r_idle_cnt != 16'd0) : idle_inc;

  lp_icg #(.CG_EN(CG_EN)) u_icg_i (.clk(clk), .en(en_i), .te(cg_te), .gclk(gclk_i));

  always_ff @(posedge gclk_i or negedge rst_n) begin : p_idle_cnt
    if (!rst_n) r_idle_cnt <= 16'd0;
    else        r_idle_cnt <= idle_cnt_nxt;
  end

  `LP_CG_CHK(a_cg_i, clk, rst_n, en_i, idle_cnt_nxt, r_idle_cnt)

  //===========================================================================
  // Group T: SCL low timeout (reported once per continuous SCL-low period).
  // r_tout_n = SCL-low cycles including the current one (1 when SCL is high).
  //===========================================================================
  logic [23:0] r_tout_n, tout_n_nxt;
  logic        r_tout_hit, tout_hit_nxt;
  logic        tout_clr;
  logic        tout_reached;
  logic        en_t;
  logic        gclk_t;

  assign tout_clr     = ~en | ~tout_en | scl_f;
  assign tout_reached = (r_tout_n >= tout_val);
  assign tout_n_nxt   = tout_clr ? 24'd1 :
                        (!r_tout_hit && !tout_reached) ? (r_tout_n + 24'd1) : r_tout_n;
  assign tout_hit_nxt = tout_clr ? 1'b0 : tout_reached ? 1'b1 : r_tout_hit;
  assign en_t         = tout_clr ? (r_tout_hit | (r_tout_n != 24'd1)) : ~r_tout_hit;

  lp_icg #(.CG_EN(CG_EN)) u_icg_t (.clk(clk), .en(en_t), .te(cg_te), .gclk(gclk_t));

  always_ff @(posedge gclk_t or negedge rst_n) begin : p_tout
    if (!rst_n) begin
      r_tout_n   <= 24'd1;
      r_tout_hit <= 1'b0;
    end else begin
      r_tout_n   <= tout_n_nxt;
      r_tout_hit <= tout_hit_nxt;
    end
  end

  `LP_CG_CHK(a_cg_t, clk, rst_n, en_t, {tout_n_nxt, tout_hit_nxt}, {r_tout_n, r_tout_hit})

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
  // Busy / tBUF
  //---------------------------------------------------------------------------
  always_comb begin : p_busy_nxt
    if (!en)               busy_nxt = 1'b0;
    else if (!r_en_d)      busy_nxt = 1'b1;   // just enabled: state unknown
    else if (start_det)    busy_nxt = 1'b1;
    else if (stop_det)     busy_nxt = 1'b0;
    else if (idle_reached) busy_nxt = 1'b0;
    else                   busy_nxt = r_busy;
  end

  // (start_det and stop_det are never active together)
  always_comb begin : p_tbuf_nxt
    if (!en || !r_en_d || stop_det)
      tbuf_done_nxt = 1'b0;
    else if (!start_det && (idle_reached || (!r_busy && tbuf_reached)))
      tbuf_done_nxt = 1'b1;
    else
      tbuf_done_nxt = r_tbuf_done;
  end

  assign bus_busy = r_busy;
  assign bus_free = ~r_busy & r_tbuf_done;

  // quiescent (Q-Channel, spec 4.12.1 Q5); r_en_d covers the enable cycle
  // before r_busy is set
  assign idle     = ~en | (r_en_d & ~r_busy & scl_f & sda_f);

  //---------------------------------------------------------------------------
  // Bit counter and bus error
  //---------------------------------------------------------------------------
  assign ack_clk_end = scl_fall & (r_bit_cnt == 4'd9);

  always_comb begin : p_bit_cnt_nxt
    if (!en || busclr_active)                 bit_cnt_nxt = 4'd0;
    else if (start_det || stop_det)           bit_cnt_nxt = 4'd0;
    else if (scl_rise && (r_bit_cnt != 4'd9)) bit_cnt_nxt = r_bit_cnt + 4'd1;
    else if (ack_clk_end)                     bit_cnt_nxt = 4'd0;
    else                                      bit_cnt_nxt = r_bit_cnt;
  end

  always_comb begin : p_bit_valid_nxt
    if (!en || busclr_active) bit_valid_nxt = 1'b0;
    else if (start_det)       bit_valid_nxt = 1'b1;
    else if (stop_det)        bit_valid_nxt = 1'b0;
    else                      bit_valid_nxt = r_bit_valid;
  end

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

  always_comb begin : p_hs_code_nxt
    if (!en || stop_det)               hs_code_nxt = 1'b0;
    else if (start_det)                hs_code_nxt = ~r_hs_active;
    else if (scl_rise && !hs_bit_ok)   hs_code_nxt = 1'b0;
    else if (!scl_rise && ack_clk_end) hs_code_nxt = 1'b0;
    else                               hs_code_nxt = r_hs_code;
  end

  // (START / STOP need SCL high, ack_clk_end SCL falling: never together)
  assign hs_det        = en & r_hs_code & ack_clk_end;
  assign hs_active_nxt = (!en || stop_det) ? 1'b0 : hs_det ? 1'b1 : r_hs_active;
  assign hs_active     = r_hs_active;

  //---------------------------------------------------------------------------
  // First-byte tracker (replica of i2c_tgt T_ADDR, spec 4.5.2 / 4.5.10)
  //   g_rel / g_stop / g_start / run : the target's global decisions
  //   r_fb_act : target is receiving the first byte after S / Sr (T_ADDR)
  //   r_fb_cnt : bits received (target bit counter in T_ADDR)
  //   r_fb_hs  : byte so far is a prefix of 0000_1xxx (Hs controller code)
  //   r_fb_sb  : byte so far is a prefix of 0000_0001 (START byte)
  //   at the byte end: real address byte = neither of both
  //---------------------------------------------------------------------------
  logic       r_fb_act,    fb_act_nxt;
  logic [3:0] r_fb_cnt,    fb_cnt_nxt;
  logic       r_fb_hs,     fb_hs_nxt;
  logic       r_fb_sb,     fb_sb_nxt;
  logic       r_addr_seen, addr_seen_nxt;
  logic       r_is_sr,     is_sr_nxt;
  logic       g_rel, g_stop, g_start, fb_run, fb_shift, fb_end, txn_clr;

  assign g_rel    = ~en | scl_tout;
  assign g_stop   = ~g_rel & stop_det;
  assign g_start  = ~g_rel & ~stop_det & start_det;
  assign fb_run   = ~(g_rel | g_stop | g_start);
  assign fb_shift = fb_run & r_fb_act & scl_rise;
  assign fb_end   = fb_run & r_fb_act & scl_fall & (r_fb_cnt == 4'd8);
  assign txn_clr  = g_rel | g_stop | (g_start & ~r_busy);

  assign fb_act_nxt = (g_rel | g_stop) ? 1'b0 : g_start ? 1'b1 : fb_end ? 1'b0 : r_fb_act;
  assign fb_cnt_nxt = g_start ? 4'd0 : fb_shift ? (r_fb_cnt + 4'd1) : r_fb_cnt;

  always_comb begin : p_fb_pat_nxt
    fb_hs_nxt = r_fb_hs;
    fb_sb_nxt = r_fb_sb;
    if (g_start) begin
      fb_hs_nxt = 1'b1;
      fb_sb_nxt = 1'b1;
    end else if (fb_shift) begin
      unique case (r_fb_cnt)
        4'd0, 4'd1, 4'd2, 4'd3: begin fb_hs_nxt = r_fb_hs & ~sda_f; fb_sb_nxt = r_fb_sb & ~sda_f; end
        4'd4:                   begin fb_hs_nxt = r_fb_hs &  sda_f; fb_sb_nxt = r_fb_sb & ~sda_f; end
        4'd5, 4'd6:             begin                               fb_sb_nxt = r_fb_sb & ~sda_f; end
        4'd7:                   begin                               fb_sb_nxt = r_fb_sb &  sda_f; end
        default: ;
      endcase
    end
  end

  assign addr_seen_nxt = txn_clr ? 1'b0 : fb_end ? ~(r_fb_hs | r_fb_sb) : r_addr_seen;
  assign is_sr_nxt     = g_start ? (r_busy & r_addr_seen) : r_is_sr;
  assign tgt_is_sr     = r_is_sr;

  //---------------------------------------------------------------------------
  // Group S gate: line edges, enable change, threshold crossings, bus clear,
  // timeout (target release)
  //---------------------------------------------------------------------------
  logic en_s;
  logic gclk_s;

  assign en_s = (en ^ r_en_d) | scl_rise | scl_fall | sda_rise | sda_fall | busclr_active | scl_tout |
                (r_busy & idle_reached) |
                (~r_tbuf_done & (idle_reached | (~r_busy & tbuf_reached)));

  lp_icg #(.CG_EN(CG_EN)) u_icg_s (.clk(clk), .en(en_s), .te(cg_te), .gclk(gclk_s));

  always_ff @(posedge gclk_s or negedge rst_n) begin : p_state
    if (!rst_n) begin
      r_en_d      <= 1'b0;
      r_busy      <= 1'b0;
      r_tbuf_done <= 1'b0;
      r_bit_cnt   <= 4'd0;
      r_bit_valid <= 1'b0;
      r_hs_code   <= 1'b0;
      r_hs_active <= 1'b0;
      r_fb_act    <= 1'b0;
      r_fb_cnt    <= 4'd0;
      r_fb_hs     <= 1'b0;
      r_fb_sb     <= 1'b0;
      r_addr_seen <= 1'b0;
      r_is_sr     <= 1'b0;
    end else begin
      r_en_d      <= en;
      r_busy      <= busy_nxt;
      r_tbuf_done <= tbuf_done_nxt;
      r_bit_cnt   <= bit_cnt_nxt;
      r_bit_valid <= bit_valid_nxt;
      r_hs_code   <= hs_code_nxt;
      r_hs_active <= hs_active_nxt;
      r_fb_act    <= fb_act_nxt;
      r_fb_cnt    <= fb_cnt_nxt;
      r_fb_hs     <= fb_hs_nxt;
      r_fb_sb     <= fb_sb_nxt;
      r_addr_seen <= addr_seen_nxt;
      r_is_sr     <= is_sr_nxt;
    end
  end

  `LP_CG_CHK(a_cg_s, clk, rst_n, en_s,
             {en, busy_nxt, tbuf_done_nxt, bit_cnt_nxt, bit_valid_nxt, hs_code_nxt, hs_active_nxt,
              fb_act_nxt, fb_cnt_nxt, fb_hs_nxt, fb_sb_nxt, addr_seen_nxt, is_sr_nxt},
             {r_en_d, r_busy, r_tbuf_done, r_bit_cnt, r_bit_valid, r_hs_code, r_hs_active,
              r_fb_act, r_fb_cnt, r_fb_hs, r_fb_sb, r_addr_seen, r_is_sr})

endmodule

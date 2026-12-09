//-----------------------------------------------------------------------------
// i2c_dma_ch (cg_rtl)
//   One DMA channel (spec 3.4, 4.9). Two 4-phase handshakes:
//
//   Request (= Arm DMA-350 trigger input), the IP is the requester:
//     peripheral -> DMAC : req,  req_type[1:0]
//     DMAC -> peripheral : ack,  ack_type[1:0]
//     req_type : 00 SINGLE, 01 LAST_SINGLE, 10 BLOCK, 11 LAST_BLOCK
//     ack_type : 00 OKAY,   01 DENY,        10 LAST_OKAY, 11 reserved (= OKAY)
//
//   End (= DMA-350 trigger output), the DMAC is the requester (spec 4.9.6):
//     end_ack = end_req delayed one cycle; every 0 -> 1 of end_req (sampled
//     with end_ack = 0) is one end event. A 1-cycle pulse is also accepted.
//
//   avail  : RX channel = entries in FIFO, TX channel = free entries.
//   lpos   : RX channel, 1-based position of the first LAST-marked entry.
//   blk    : block size (0 = no BLOCK requests), <= FIFO depth.
//   pfc    : peripheral flow control (RX channels only, else tie to 0).
//   end_en : an end event completes the channel (while en = 1).
//
// Register group D (11 flops, one load enable): enabled only while a
// handshake is in progress, a request is issued, the end handshake moves, or
// a DENY block is released. Unused / waiting channel: no clock. Every
// register of the group is updated through an AND / OR data select (no
// per-register if / ?: hold branch).
//-----------------------------------------------------------------------------
module i2c_dma_ch
  import apb_i2c_pkg::*;
(
  input  logic       clk,
  input  logic       rst_n,
  input  logic       en,
  input  logic       pfc,
  input  logic       end_en,
  input  logic       clr,        // SW command: withdraw a pending request
  input  logic [5:0] blk,
  input  logic [5:0] avail,
  input  logic [5:0] lpos,
  // request handshake
  output logic       req_o,
  output logic [1:0] req_type_o,
  input  logic       ack_i,
  input  logic [1:0] ack_type_i,
  // end handshake
  input  logic       end_req_i,
  output logic       end_ack_o,
  // status
  output logic       done,       // 1-cycle pulse: DMA operation finished
  output logic       deny,       // 1-cycle pulse: request denied
  output logic       end_ev,     // 1-cycle pulse: end event from the DMAC
  output logic       idle,       // both handshakes idle (Q-Channel, spec 4.12.1 Q2)
  output dma_state_t state       // 0 IDLE, 1 REQ, 2 ACK
);

  (* fsm_encoding = "none" *)
  dma_state_t r_state, state_nxt;           // state[0] is the request flop itself
  logic [1:0] r_req_type, req_type_nxt;
  logic [5:0] r_deny_avail, deny_avail_nxt;  // avail when the last DENY was received, 0 = none
  logic       r_end_ack;

  //---------------------------------------------------------------------------
  // Request type selection (spec 4.9.2)
  //---------------------------------------------------------------------------
  logic       want;
  logic [1:0] want_type;
  logic       blk_en;

  assign blk_en = (blk != 6'd0);

  always_comb begin : p_want
    want      = 1'b0;
    want_type = RT_SINGLE;
    if (pfc && (lpos != 6'd0)) begin
      want = 1'b1;
      if (lpos == 6'd1)                 want_type = RT_LAST_SINGLE;
      else if (blk_en && (lpos == blk)) want_type = RT_LAST_BLOCK;
      else if (blk_en && (lpos >  blk)) want_type = RT_BLOCK;
      else                              want_type = RT_SINGLE;
    end else if (blk_en && (avail >= blk)) begin
      want      = 1'b1;
      want_type = RT_BLOCK;
    end else if ((avail != 6'd0) && !(pfc && blk_en)) begin
      want      = 1'b1;
      want_type = RT_SINGLE;
    end
  end

  //---------------------------------------------------------------------------
  // Handshake decisions (spec 4.9.3, 4.9.7)
  //---------------------------------------------------------------------------
  logic st_idle, st_req, st_ack;
  logic blocked;
  logic issue;        // IDLE -> REQ
  logic ack_seen;     // REQ  -> ACK, ack_type processed

  assign st_idle  = (r_state == D_IDLE);
  assign st_req   = (r_state == D_REQ);
  assign st_ack   = (r_state == D_ACK);
  assign blocked  = (avail == r_deny_avail);
  assign issue    = st_idle & ~ack_i & en & want & ~blocked;
  assign ack_seen = st_req & ack_i;

  //---------------------------------------------------------------------------
  // Next state (change condition + new value)
  //---------------------------------------------------------------------------
  logic       to_ack, to_req, to_idle;
  logic       deny_load, deny_clr;
  logic       state_chg;
  dma_state_t state_new;

  assign to_ack    = (st_idle & ack_i) | (st_req & (ack_i | clr));   // late ack / acknowledged / withdrawn
  assign to_req    = issue;
  assign to_idle   = (st_ack & ~ack_i) | ~(st_idle | st_req | st_ack);
  assign state_new = to_ack ? D_ACK : to_req ? D_REQ : D_IDLE;
  assign state_chg = to_ack | to_req | to_idle;
  assign state_nxt = dma_state_t'(({2{state_chg}} & state_new) | ({2{~state_chg}} & r_state));

  assign req_type_nxt = ({2{issue}} & want_type) | ({2{~issue}} & r_req_type);

  assign deny_load      = ack_seen;
  assign deny_clr       = st_idle & (~en | ~blocked);
  assign deny_avail_nxt = ({6{deny_load & (ack_type_i == AT_DENY)}} & avail) |         // load
                          ({6{~deny_load & ~deny_clr}}             & r_deny_avail);   // hold (clear: 0)

  //---------------------------------------------------------------------------
  // Group D
  //---------------------------------------------------------------------------
  logic d_en;

  assign d_en = ~st_idle | ack_i | issue | end_req_i | r_end_ack |
                ((r_deny_avail != 6'd0) & (~en | ~blocked));

  always_ff @(posedge clk or negedge rst_n) begin : p_regs
    if (!rst_n) begin
      r_state      <= D_IDLE;
      r_req_type   <= RT_SINGLE;
      r_deny_avail <= 6'd0;
      r_end_ack    <= 1'b0;
    end else if (d_en) begin
      r_state      <= state_nxt;
      r_req_type   <= req_type_nxt;
      r_deny_avail <= deny_avail_nxt;
      r_end_ack    <= end_req_i;       // end handshake: acknowledged immediately
    end
  end

`ifdef CG_CHECK
  a_cg_dma: assert property (@(posedge clk) disable iff (!rst_n)
                             !d_en |-> ({state_nxt, req_type_nxt, deny_avail_nxt, end_req_i} ==
                                        {r_state, r_req_type, r_deny_avail, r_end_ack}))
    else $error("a_cg_dma: group enable is 0 while its next state differs");
`endif

  //---------------------------------------------------------------------------
  // Outputs
  //---------------------------------------------------------------------------
  logic ack_done;     // completion reported on the request handshake

  assign ack_done   = ack_seen & (ack_type_i != AT_DENY) &
                      (r_req_type[0] | (ack_type_i == AT_LAST_OKAY));
  assign end_ev     = end_req_i & ~r_end_ack;
  assign deny       = ack_seen & (ack_type_i == AT_DENY);
  assign done       = ack_done | (end_ev & end_en & en);
  assign req_o      = r_state[0];
  assign req_type_o = r_req_type;
  assign end_ack_o  = r_end_ack;
  assign state      = r_state;
  assign idle       = st_idle & ~end_req_i & ~r_end_ack;

endmodule

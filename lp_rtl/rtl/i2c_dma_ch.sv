//-----------------------------------------------------------------------------
// i2c_dma_ch - low-power edition (always-on domain)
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
// Clock gating: all 11 flops in one group, clocked only while a handshake is
// in progress, a request is issued, the end handshake moves, or a DENY
// block is released (exact; checked by LP_CG_CHK). Unused / waiting channel:
// no clock.
//-----------------------------------------------------------------------------
`include "lp_defs.svh"

module i2c_dma_ch
  import apb_i2c_pkg::*;
#(
  parameter bit CG_EN = 1'b1
) (
  input  logic       clk,
  input  logic       rst_n,
  input  logic       cg_te,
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
  logic blocked;
  logic issue;        // IDLE -> REQ
  logic ack_seen;     // REQ  -> ACK, ack_type processed

  assign blocked  = (avail == r_deny_avail);
  assign issue    = (r_state == D_IDLE) & ~ack_i & en & want & ~blocked;
  assign ack_seen = (r_state == D_REQ) & ack_i;

  //---------------------------------------------------------------------------
  // Next state
  //---------------------------------------------------------------------------
  always_comb begin : p_state_nxt
    state_nxt = r_state;
    unique case (r_state)
      D_IDLE:
        if (ack_i)              state_nxt = D_ACK;      // late ack of a withdrawn request
        else if (issue)         state_nxt = D_REQ;
      D_REQ:
        if (ack_i || clr)       state_nxt = D_ACK;      // acknowledged, or withdrawn by SW
      D_ACK:
        if (!ack_i)             state_nxt = D_IDLE;
      default:                  state_nxt = D_IDLE;
    endcase
  end

  assign req_type_nxt = issue ? want_type : r_req_type;

  always_comb begin : p_deny_avail_nxt
    if (ack_seen)
      deny_avail_nxt = (ack_type_i == AT_DENY) ? avail : 6'd0;
    else if ((r_state == D_IDLE) && (!en || !blocked))
      deny_avail_nxt = 6'd0;
    else
      deny_avail_nxt = r_deny_avail;
  end

  //---------------------------------------------------------------------------
  // Clock gate and registers
  //---------------------------------------------------------------------------
  logic cg_en;
  logic gclk;

  assign cg_en = (r_state != D_IDLE) | ack_i | issue | end_req_i | r_end_ack |
                 ((r_deny_avail != 6'd0) & (~en | ~blocked));

  lp_icg #(.CG_EN(CG_EN)) u_icg (.clk(clk), .en(cg_en), .te(cg_te), .gclk(gclk));

  always_ff @(posedge gclk or negedge rst_n) begin : p_regs
    if (!rst_n) begin
      r_state      <= D_IDLE;
      r_req_type   <= RT_SINGLE;
      r_deny_avail <= 6'd0;
      r_end_ack    <= 1'b0;
    end else begin
      r_state      <= state_nxt;
      r_req_type   <= req_type_nxt;
      r_deny_avail <= deny_avail_nxt;
      r_end_ack    <= end_req_i;       // end handshake: acknowledged immediately
    end
  end

  `LP_CG_CHK(a_cg_dma, clk, rst_n, cg_en,
             {state_nxt, req_type_nxt, deny_avail_nxt, end_req_i},
             {r_state, r_req_type, r_deny_avail, r_end_ack})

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
  assign idle       = (r_state == D_IDLE) & ~end_req_i & ~r_end_ack;

endmodule

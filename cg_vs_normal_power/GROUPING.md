# Is the 22-group clock gating of cg_rtl the intent of its coding?

**Short answer: yes.** Outside the FIFO, the routed cg_rtl netlist has exactly 22 clock gates. They are exactly the 22 register groups written in the RTL: one `always_ff` block with a single load enable per group. The tool does not choose this grouping; the RTL dictates it.

The group boundaries follow how often each set of registers changes:
- registers that change on the same events share one enable;
- registers whose update rates differ widely have separate enables.

Under the measured cost of a clock gate and of a clocked flip-flop, that is what minimises clock power. With `FIFO_ROW_EN = 0`, the 4 FIFOs add 8 gates (pointers + storage), for 30 in total, the number planned in `cg_rtl/README.md` §4.

**Sources:**
- netlist and VCD analysis: `scripts/clock_structure.py`, `scripts/icg_duty.py`;
- tables: `data/icg_duty_cgr_row0.md`, `data/icg_duty_normal.md`.

## 1. How a synthesis tool forms clock-gate groups

| Step | Yosys (this flow) | Design Compiler |
|---|---|---|
| Find the load enable of each flip-flop | `opt_dff`: a feedback path from Q through a mux to D becomes a flip-flop with enable = the mux condition (nested `if` → AND/OR of conditions) | HDL Compiler infers a SEQGEN with `synch_enable` from the same hold structure |
| Group | flip-flops with the same clock and the **same enable net** | same |
| Insert | one ICG per group of ≥ `min_net_size` (4) flip-flops | one ICG per group of ≥ `minimum_bitwidth` (default 3) |

Three consequences follow:
- **Number of gates = number of distinct enable signals** with enough flip-flops.
- A register with no visible hold structure has no enable and stays **ungated**.
- A group whose registers end up with different enables is **split**. Parts below the threshold stay ungated.

## 2. The coding pattern that controls the result

**Pattern A: one block, one enable, next values computed outside.**

```systemverilog
// next values: AND/OR selects, no "if" that holds the register
assign state_nxt = ctrl_state_t'(({4{state_chg}} & state_new) | ({4{~state_chg}} & r_state));
assign en_b      = state_chg | byte_ld | bit_done | ...;      // every event that can change the group

always_ff @(posedge clk or negedge rst_n) begin : p_regs_b
  if (!rst_n) begin
    r_state <= C_IDLE; r_byte <= '0; ...
  end else if (en_b) begin          // the ONLY condition in the block -> ONE enable -> ONE gate
    r_state <= state_nxt;
    r_byte  <= byte_nxt;
    ...
  end
end
`ifdef CG_CHECK                      // proves the enable is exact
  a_cg_b: assert property (@(posedge clk) disable iff (!rst_n) !en_b |-> (nxt_b == q_b));
`endif
```

**Pattern B: data-driven enable for mirror registers** (outputs, status, IRQ):

```systemverilog
else if (status_nxt != r_status) r_status <= status_nxt;
```

**The same byte-lane write, coded two ways.** The two functions below are functionally identical; only the form the tool sees differs.

```systemverilog
// Normal: the ?: that returns `old` is a feedback mux -> the tool makes ONE ENABLE PER BYTE LANE
function automatic logic [15:0] wr16(input logic [15:0] old, d, input logic [1:0] strb);
  return {strb[1] ? d[15:8] : old[15:8], strb[0] ? d[7:0] : old[7:0]};
endfunction
...
end else if (tim_wr_en && wr_hit[A_TIM_SCL]) begin
  r_fs_scl_low <= wr16(r_fs_scl_low, PWDATA[15:0], PSTRB[1:0]);   // -> 2 gates of 8

// cg_rtl: AND/OR select, no hold branch -> the lanes stay in the group's single enable
function automatic logic [31:0] wr_merge(input logic hit, input logic [3:0] strb,
                                         input logic [31:0] wdata, cur);
  logic [31:0] lane_m;
  lane_m = {{8{hit & strb[3]}}, {8{hit & strb[2]}}, {8{hit & strb[1]}}, {8{hit & strb[0]}}};
  return (wdata & lane_m) | (cur & ~lane_m);
endfunction
```

Result: the 272 timing-register flip-flops get **34 gates of 8 in Normal** and **1 gate in cg_rtl**.

**What Pattern A avoids (Normal):**

| Normal coding | What the tool does |
|---|---|
| `r_state <= state_nxt;` every cycle (the hold is inside the `case` of the next-state logic) | no enable: 9 + 6 FSM flip-flops ungated |
| `strb ? d : old` per byte lane (`wr16`, `if (PSTRB[k]) r[8k+:8] <= ...`) | one enable per lane: 52 gates of 4–8 flip-flops in `u_regs` |
| `if (x) r <= v;` inside an otherwise common block | a separate enable for `r`: the group is split |
| 1–3-bit flags with their own condition | group below the threshold: ungated, plus a hold mux |
| `r <= f(...)` with no condition, e.g. `r_intr_stat <= ((r_intr_stat & ~w1c) \| set) & MASK;` | no enable: ungated, although the value rarely changes |

## 3. Evidence: one RTL group = one clock gate

The table maps each RTL group to its ICG in the routed cg_rtl netlist:
- the **gate net** is the signal on the ICG GATE pin (`_0xxxx_` = an unnamed comparator or enable net created by synthesis);
- the **duty** is the percentage of PCLK cycles in which the gate was open, measured from the `tb_power` VCD.

| Module | RTL group, enable | Flip-flops | Gate net in the netlist | Duty: whole TB | `en_idle` | `ctrl_wr_fm` | `tgt_wr` |
|---|---|---:|---|---:|---:|---:|---:|
| `i2c_regs` | G_TIM, `tim_en_g` | 272 | `net1729` (buffered `tim_en_g`) | 0.00 | 0 | 0 | 0 |
| | G_MISC, `misc_en_g` | 71 | `u_regs.misc_en_g` | 0.02 | 0 | 0.02 | 0.02 |
| | G_TGT, `tgt_en_g` | 50 | `u_regs.tgt_en_g` | 0.00 | 0 | 0 | 0 |
| | G_EVT, `evt_en_g` | 35 | `u_regs.evt_en_g` | 0.03 | 0 | 0.02 | 0.03 |
| | G_DMA, `dma_en_g` | 14 | `u_regs.dma_en_g` | 0.01 | 0 | 0 | 0 |
| | G_CTRL, `ctrl_en_g` | 8 | `u_regs.ctrl_en_g` | 0.00 | 0 | 0 | 0 |
| | G_IRQ, `irq_nxt != r_irq` | 4 | `_01366_` | 0.02 | 0 | 0.02 | 0.02 |
| `apb_i2c` | OUT, `out_nxt != r_out` | 5 | `_00000_` | 1.10 | 0.05 | 2.09 | 0.18 |
| | STATUS, `status_nxt != r_status` | 29 | `_00001_` | 0.17 | 0.05 | 0.21 | 0.05 |
| `i2c_ctrl` | A (phase counter), `en_a` | 17 | `_00980_` | **57.5** | 0 | **93.6** | 0 |
| | B (FSM + byte + bit index), `en_b` | 31 | `u_ctrl.en_b` | 1.71 | 0 | 3.14 | 0 |
| | W (watchdog limits), `en_w` | 36 | `tim_upd` | 0.00 | 0 | 0 | 0 |
| `i2c_tgt` | A (SCL-low counter), `en_a` | 16 | `_00979_` | 3.48 | 0 | 1.05 | 10.8 |
| | B (FSM + byte), `en_b` | 32 | `u_tgt.en_b` | 0.41 | 0 | 0.10 | 1.02 |
| | C (address config), `en_c` | 19 | `u_tgt.en_c` | 0.01 | 0 | 0.01 | 0.01 |
| `i2c_bus_mon` | I (bus-idle counter), `i_en` | 16 | `u_bus_mon.i_en` | 23.1 | 47.4 | 19.0 | 31.5 |
| | T (timeout counter), `t_en` | 25 | `u_bus_mon.t_en` | 0.00 | 0 | 0 | 0 |
| | S (bit / START / STOP tracking), `s_en` | 10 | `u_bus_mon.s_en` | 1.66 | 0.05 | 2.05 | 1.87 |
| `i2c_in_filter` SCL | F, `filt_en` | 10 | `u_scl_filt.filt_en` | 6.43 | 0 | 7.59 | 7.56 |
| `i2c_in_filter` SDA | F, `filt_en` | 10 | `u_sda_filt.filt_en` | 1.81 | 0 | 2.59 | 1.75 |
| `i2c_dma_ch` | D, `d_en` | 11 | `u_dma_ch.d_en` | 0.10 | 0 | 0 | 0 |
| `i2c_qch` | Q, `q_en` | 4 | `u_qch.q_en` | 1.44 | 0.10 | 0.16 | 0.43 |
| **22 groups** | | **725** | | **flip-flop-weighted mean: 1.1 %** | 0.5 | 1.5 | |

**Every RTL group maps to exactly one gate**, and every gate drives exactly one RTL group. No group was split and no group was merged by the tool. `cg_rtl/README.md` §4 planned 30 groups with `FIFO_ROW_EN = 0`; the netlist has 30. The flip-flop counts match the plan, except G_EVT: 35 in the netlist against 33 estimated.

**For comparison:** Normal has 64 gates outside the FIFO.
- 52 of them are in `u_regs`, one per byte lane. The 272 timing-register flip-flops alone use **34 gates of 8**, where cg_rtl uses **1 gate**.
- 208 flip-flops have no gate at all.
- The bus-monitor and DMA counters of Normal are gated but open 91–100 % of the time, because they never stop.

## 4. Why these boundaries minimise clock power

Measured costs at 50 MHz (`CLOCK_NETWORK.md` §4):
- a clock gate costs **≈ 3.35 µW** whether open or not (cell + its share of the free-running tree);
- a flip-flop behind it costs **≈ 2.43 µW × duty**.

Merging two groups (N₁ flip-flops at duty d₁, N₂ at duty d₂) into one, whose duty d∪ is the duty of `en1 | en2`, changes clock power by:

```
Δ = − 3.35 µW  +  2.43 µW · [ N₁ · (d∪ − d₁) + N₂ · (d∪ − d₂) ]        merge if Δ < 0
```

| Case | Example | Δ of merging | Decision in cg_rtl |
|---|---|---|---|
| Registers that change on the **same events** (d∪ = d₁ = d₂) | FSM state, shift byte, bit index, kind and action of the controller (Normal: state, kind and action ungated; byte and bit index on 2 separate gates) | −3.35 µW per gate saved | **merged** into group B |
| Registers that **almost never change** (d ≈ 0) | timing configuration, 34 byte-lane groups in Normal | −3.35 µW × 33 ≈ **−110 µW** | **merged** into G_TIM (1 gate) |
| A **fast counter** next to rare state | `i2c_ctrl` A (17 FF, 93.6 % during a transfer) with B (31 FF, 3.1 %) | +2.43 × 31 × (0.936 − 0.031) − 3.35 ≈ **+65 µW** during transfers | **kept separate** |
| | `i2c_bus_mon` I (idle counter, 47 % after activity) with T (timeout, 0 %) | +2.43 × 25 × 0.47 − 3.35 ≈ **+25 µW** | **kept separate** |
| Two rare groups with slightly different events | `i2c_ctrl` W (36 FF, ≈ 0 %) with B (3.1 %) | +2.43 × 36 × 0.031 − 3.35 ≈ −0.6 µW | separate; either choice is equivalent |
| Two small active groups in different modules | SCL filter (6.4 %) with SDA filter (1.8 %) | ≈ −1 µW | separate (module boundary kept) |

The remaining possible merges gain at most 1–2 µW each. **The 22 groups sit at the optimum of this model.** The large gains come from:
1. giving every register an enable (no 100 % duty flip-flops);
2. merging registers that change together or rarely (fewer gates);
3. isolating the few registers that change often (counters), so that they do not drag large groups into high duty.

The threshold matters too. The smallest groups (G_IRQ 4, Q 4, OUT 5) were made exactly large enough for `min_net_size 4`. In Normal, the equivalent 1–3-bit flags stay ungated.

## 5. What the intent depends on

| Condition | Effect on the 1 group = 1 gate mapping |
|---|---|
| Yosys `clockgate`, DC `compile_ultra -gate_clock` with default style | mapping holds (verified here for Yosys) |
| DC `set_clock_gating_style -max_fanout N` | groups larger than N are split into several gates on the same enable (for example G_TIM 272). Each extra gate costs ≈ 3.35 µW and saves nothing, so set N above the largest group unless timing needs it. This may contribute to the "more ICGs at the first stage" you saw in DC. |
| DC `-num_stages 2/3` | may add a gate above several groups that share an enable term. It does not undo the grouping, and your DC runs show cg_rtl still lower. |
| `minimum_bitwidth` / `min_net_size` above 4 | the 4–5-bit groups (G_IRQ, Q, OUT) would become ungated: keep the threshold ≤ 4 or enlarge those groups |
| Register merging or retiming in synthesis | could change groups; not used in this flow |

**Conclusion.** The cg_rtl coding deliberately decides **which flip-flops share a clock gate**: one `always_ff` block = one enable = one gate. The tool only executes that decision. Normal leaves the decision to the accidental structure of its code, which yields 64 small gates, 208 ungated flip-flops and counters that are gated but never stop.

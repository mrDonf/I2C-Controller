# Summary: power of Normal vs `cg_rtl`

**Question:** if only the coding style of the RTL changes, with the same synthesis settings, the same place and route and the same measurement, does power go down?

**Measurement conditions:** all figures are post-route power with activity from gate-level simulation; sky130hd, TT 25 °C 1.8 V, PCLK 50 MHz. The method is described in `README.md`. Further detail:
- `CLOCK_NETWORK.md`: why the clock network costs less;
- `GROUPING.md`: how the RTL decides the clock gates;
- `data/`: the full tables.

**Headline (like-for-like, `FIFO_ROW_EN = 1`):** cg_rtl uses **34 % of Normal's power** over a realistic mission profile: 1267 → 436 µW, energy 36.75 → 12.65 µJ. It uses 33–38 % in every operating mode, for +5 % instance area.

## 1. What was run

| Item | Normal | cg_rtl row1 | cg_rtl row0 |
|---|:---:|:---:|:---:|
| Synthesis + PD to finish (50 MHz), no timing / DRC violation | ✓ | ✓ | ✓ |
| `tb_power`: gate-level simulation + power of 25 phases | ✓ 194/194 checks | ✓ 194/194 | ✓ 194/194 |
| `tb_real`: gate-level simulation + power of 7 use cases | ✓ 324/324 checks | ✓ 324/324 | ✓ 324/324 |
| VCD annotation (pins without activity) | 0 / 23 637 | 0 / 26 724 | 0 / 30 615 |
| Clock-structure and per-gate enable-duty analysis | ✓ | ✓ (structure) | ✓ |

Not completed:
- 100 MHz builds of cg_rtl;
- Yosys clock-gating option sweep on cg_rtl;
- power of the Normal option sweep, which was placed and routed but not simulated.

## 2. Builds compared

| Build | RTL | `FIFO_ROW_EN` | Config | Role |
|---|---|---|---|---|
| Normal | `Normal_I2C/*.sv` | (no such parameter) | `Normal_I2C/pd/sky130hd/config.mk` | reference |
| **cg_rtl row1** | `cg_rtl/rtl/*.sv` | **1** | `cg_rtl/pd/sky130hd/config_row1.mk` | **like-for-like comparison** (§2.3) |
| cg_rtl row0 | `cg_rtl/rtl/*.sv` | 0 (default) | `cg_rtl/pd/sky130hd/config.mk` | FIFO storage kept as flip-flops and gated per FIFO |

### 2.1 What `FIFO_ROW_EN` is

`FIFO_ROW_EN` is a parameter of the cg_rtl top `apb_i2c`. It is passed as `ROW_EN` to the four FIFOs:

| FIFO | Row width |
|---|---|
| CMD | 13 bits |
| CRX | 9 bits + mark |
| TTX | 8 bits |
| TRX | 10 bits + mark |

With 16 rows each, the FIFOs hold 672 storage flip-flops in total. The parameter selects only how the clock of the **storage** is gated. Pointers, the rest of the IP, ports and cycle behaviour do not change.

**`FIFO_ROW_EN = 0`: one enable for the whole storage of a FIFO**

```systemverilog
always_ff @(posedge clk)
  if (wr_en)                                        // ONE enable -> ONE gate per FIFO
    for (int i = 0; i < DEPTH; i++)
      r_mem[i] <= ({RW{row_sel[i]}} & wrow) | ({RW{~row_sel[i]}} & r_mem[i]);
```

On a push, all 16 rows are clocked: the addressed row loads the new data, and the other 15 reload their own value through an AND/OR select. This needs 4 gates for the 4 FIFOs, plus one select in front of each storage bit.

**`FIFO_ROW_EN = 1`: one enable per row**

```systemverilog
always_ff @(posedge clk)
  for (int i = 0; i < DEPTH; i++)
    if (wr_en && row_sel[i]) r_mem[i] <= wrow;      // one enable per row -> 16 gates per FIFO
```

On a push, only the addressed row is clocked, and no select is needed. This needs 64 gates, whose clock pins sit on the free-running tree.

### 2.2 Differences between the two settings

| | `FIFO_ROW_EN = 0` (row0) | `FIFO_ROW_EN = 1` (row1) |
|---|---|---|
| Gates for FIFO storage + pointers | 4 + 4 | 64 + 4 |
| Gates in the whole design | 30 | 90 |
| Storage flip-flops clocked by a push | 16 rows of the FIFO | 1 row |
| Hold select in front of storage | yes (672 bits) | no |
| Synthesis area (µm²) | 77 713 | 71 669 |
| Mission-profile power (`tb_real`) | 312 µW | 436 µW (+125 µW, +40 %) |
| …of which clock tree / gates / flip-flops | 246 / 29 / 18 | 316 / 85 / 18 |

**When does row1 pay off?** row1 pays ≈ 2.1 µW for each extra gate, in every cycle. row0 pays, on each push, the clocking of 15 extra rows. For a 10-bit row, row1 wins only if a FIFO is pushed more often than once every ~11 PCLK cycles. An I2C byte at Fm takes ~1 100 PCLK cycles, so with I2C traffic coarse gating (row0) is cheaper. This comparison only matters if the FIFO stays as flip-flops.

### 2.3 Which setting matches Normal, and which one to compare

**Functionally, both settings are identical to Normal at every port and in every cycle:**
- same write, read, show-ahead data, flush, level and mark behaviour;
- both pass the same 194 + 324 self-checks;
- their `phases.txt` files match Normal's to the ps.

The parameter changes only how the storage clock is gated, never what the FIFO does.

**Structurally, `FIFO_ROW_EN = 1` is the one that matches Normal:**

| | Normal | row1 | row0 |
|---|---|---|---|
| Storage write | only the addressed row (`if (wr_en) mem[wptr] <= wdata;`) | only the addressed row | all 16 rows (15 rewrite themselves) |
| Storage gates | 16 per FIFO | 16 per FIFO | 1 per FIFO |
| Hold select in front of storage | no | no | yes |
| Gates of FIFO storage + pointers | 72 | 68 (pointers in one group) | 8 |

**In the product, the FIFO storage becomes an SRAM.** An SRAM writes only the addressed word, like Normal and row1. Its power would be the same in both designs. For a fair comparison, the FIFO must therefore be the same in both designs, and **Normal vs cg_rtl row1 is the like-for-like comparison**: the FIFO clocking is the same (72 vs 68 gates; the 4-gate difference is the pointer grouping), so the measured difference comes from the rest of the IP.

row0 is reported as a variant that only matters if the FIFO stays as flip-flops. Its extra saving (−125 µW) disappears with an SRAM.

## 3. Physical-design results

| | Normal | cg_rtl row1 | cg_rtl row0 |
|---|---:|---:|---:|
| Synthesis area (µm²) | 67 361 | 71 669 (+6 %) | 77 713 (+15 %) |
| Instance area after PD (µm²) | 82 076 | 86 209 (+5 %) | 90 651 (+10 %) |
| Flip-flops | 1 453 | 1 427 | 1 443 |
| Clock gates: FIFO / rest | 72 / 64 | 68 / **22** | 8 / 22 |
| **Ungated flip-flops** | 208 | **6** | **6** |
| Free-running sinks (gates + ungated flip-flops) | 344 | **96** | 36 |
| Free-running clock buffers | 96 | **55** | 48 |
| **Capacitance switched every cycle** (wire + pins) | 2.91 pF | **1.34 pF** | 0.96 pF |
| Setup / hold worst slack (ns) | +0.162 / +0.104 | +0.051 / +0.112 | +0.067 / +0.118 |

Where the extra area of cg_rtl comes from (hierarchical synthesis):
- **`wr_merge` byte-lane selects in `i2c_regs`:** +3 447 µm². These replace the per-lane clock gates.
- **FIFO row-hold selects:** +7 082 µm², row0 only.

## 4. Power, `tb_real` (mission profile, 29 ms)

| Use case | Duration | Normal (µW) | **cg_rtl row1** | cg_rtl row0 |
|---|---:|---:|---:|---:|
| uc1 sensor hub, PCLK running | 5 ms | 1729 | **593 (34 %)** | 424 (25 %) |
| uc2 sensor hub, Q-Channel clock stop | 5 ms | 425 | **162 (38 %)** | 127 (30 %) |
| uc3 SMBus host target, PCLK running | 6 ms | 1706 | **577 (34 %)** | 405 (24 %) |
| uc4 SMBus host target, Q-Channel | 6 ms | 911 | **314 (34 %)** | 224 (25 %) |
| uc5 EEPROM log via DMA (Fm+) | 5 ms | 1715 | **591 (34 %)** | 421 (25 %) |
| uc6 standby, PCLK running | 1 ms | 1692 | **562 (33 %)** | 391 (23 %) |
| uc7 standby, PCLK stopped | 1 ms | 17.0 | 11.2 | 11.8 |
| **Mission profile (time-weighted)** | 29 ms | **1267** | **436 (34 %)** | 312 (25 %) |
| Energy over the mission (µJ) | | 36.75 | **12.65** | 9.04 |
| Leakage (nW) | | 36.8 | 37.7 | 38.1 |

Where the saving comes from, Normal → cg_rtl row1 (mission-profile mean, µW):

| Cell class | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| Clock tree (CTS buffers) | 710 | 316 | 394 | **47 %** |
| Clock gates | 133 | 85 | 48 | 6 % |
| Flip-flops | 393 | 18 | 375 | **45 %** |
| Logic + data buffers | 31 | 17 | 14 | 2 % |
| **Total** | **1267** | **436** | **831** | |

In Normal, **97.5 % of the power is clock power**: clock buffers, gates and flip-flop clock pins.

## 5. Power, `tb_power` (25 single-mode phases, 3.6 ms)

| Phase | Normal (µW) | **cg_rtl row1** | cg_rtl row0 |
|---|---:|---:|---:|
| `en_idle` (enabled, bus idle) | 1675 | **590** | 418 |
| `apb_poll` (CPU polls back-to-back) | 1793 | **760** | 537 |
| `ctrl_wr_fm` (controller writes 8 B) | 1845 | **679** | 518 |
| `tgt_wr` (target receives 8 B) | 1712 | **601** | 428 |
| `dma_ctrl_wr` (DMA feeds the controller) | 1844 | **677** | 516 |
| **Whole testbench (time-weighted)** | **1732** | **628 (36 %)** | 467 (27 %) |
| Energy (µJ) | 6.27 | **2.27** | 1.69 |

The two testbenches agree: like-for-like, cg_rtl uses **33–38 %** of Normal's power in every operating mode.

## 6. Cross-check with Design Compiler (run by the user, post-synthesis)

| | Normal | cg_rtl |
|---|---|---|
| Power after `compile_ultra` | 100 % | **≈ 60 %** |
| Clock-network share of the build's own total | ≈ 74 % | ≈ 65 % |
| Multistage gating (`num_stages` 2 and 3) | | cg_rtl still lower |
| First clock-gating stage | fewer gates, **more flip-flops** | **more gates, fewer flip-flops** |
| Area | about equal | about equal |

**Same direction with a second tool.** cg_rtl is lower with Design Compiler too, also with multistage gating.

**"More gates, fewer flip-flops" at the first stage is the saving mechanism:**
- In Normal, the clock root drives 208 flip-flops that have no enable.
- In cg_rtl, the root drives gates that each stop a whole group (`CLOCK_NETWORK.md`).

**Like-for-like with DC.** If the DC runs used the default `FIFO_ROW_EN = 0`, rerun cg_rtl with `FIFO_ROW_EN = 1`, or black-box the FIFO storage in both builds.

**Expect a larger gap after CTS and with real activity.** The ≈ 60 % at synthesis compares with 34 % (row1) post-route in this flow:
- **No clock tree at synthesis.** The tree term is about 2 µW per free-running sink, and the free-running sinks fall from 344 to 96.
- **Default enable activity without SAIF.** The real duties are 0.5–1.5 %.
- **The clock-network share is not a good metric.** It stays high in both builds (97.5 % vs 96 %) even though clock power falls by 2/3. Compare absolute power per group, after `read_saif` from `tb_real`, or with PrimePower on a post-route VCD.

## 7. Conclusions

1. **In a control IP, dynamic power is clock power.** PCLK runs at 50 MHz; the I2C bus at 0.1–1 MHz. In almost every cycle nothing changes, so power is set by **how many clock pins toggle every cycle**, not by logic (97.5 % of Normal's power is clock).

2. **The tool gates only what the RTL states.** Yosys and Design Compiler both derive enables from the hold structure of the RTL and insert one gate per distinct enable:
   - In Normal, 208 flip-flops are written every cycle, so they get no gate.
   - The configuration registers are split per byte lane, giving 52 gates of 4–8 flip-flops.
   - Several counters are gated but never stop, so their gates are open 91–93 % of the time.

3. **cg_rtl decides the clock gates in the RTL** (`GROUPING.md`): one `always_ff` block = one enable = one gate.
   - The 22 gates outside the FIFO map 1:1 to the 22 groups written in the RTL, and their GATE pins are the RTL enables.
   - The group boundaries follow the update rate: fast counters are isolated, and registers that change together or rarely are merged.

4. **Effect on the clock network** (`CLOCK_NETWORK.md`), like-for-like:

   | Metric | Normal | cg_rtl row1 |
   |---|---:|---:|
   | Free-running sinks | 344 | 96 |
   | Capacitance switched every cycle | 2.91 pF | 1.34 pF |
   | Flip-flops clocked per cycle, on average | ≈ 272 | ≈ 22 |
   | Clock power, idle | 1663 µW | 582 µW |

   Removing the ungated flip-flops gives 85 % of that saving (≈ 4.5 µW each at 50 MHz); fewer, larger groups give 13 % (≈ 3.3 µW per gate).

5. **The measured result, like-for-like with the same FIFO:**
   - mission-profile power 1267 → 436 µW (**34 %**);
   - energy 36.75 → 12.65 µJ;
   - **cost:** +5 % instance area, +0.9 nW leakage, setup slack +0.162 → +0.051 ns (still met).

   With a flip-flop FIFO gated per FIFO (row0), the ratio is 25 %.

6. **A second tool agrees.** Design Compiler gives ≈ 60 % at synthesis. The gap widens once the clock tree and real activity are included.

## 8. Low-power RTL coding rules

The rules below are ordered by measured impact on this IP. The code examples are taken from cg_rtl. The complete rule set is in `power_study/rtl_power_guidelines.md`.

### A. Clock gating structure (≈ 98 % of the saving)

**Rule 1: Every register has a load enable; never reassign a register in every cycle.**
An ungated flip-flop costs ≈ 4.5 µW at 50 MHz (≈ 2.4 µW for itself, ≈ 2 µW for its share of the clock tree) even when its value never changes. Normal has 208 of them, which is 85 % of the clock saving.

Look for:
- `q <= f(...)` with no condition;
- `else q <= 0;` executed every cycle;
- set/clear equations written unconditionally;
- edge-detect delay flops (`_d`);
- registered outputs and debug buses;
- re-synchronising data that is already synchronous.

```systemverilog
// Normal: recomputed every cycle            // cg_rtl: only after a timing-register write
r_wd_fs <= min1(tim.scl_low) + ...;          else if (tim_upd) r_wd_fs <= wd_fs_nxt;
```

**Rule 2: Give each FSM an explicit change enable.**
A two-process FSM (`r_state <= state_nxt;`) hides the hold inside the `case`, so the tool sees no enable (15 FSM flip-flops ungated in Normal). Compute `state_chg` / `state_new`, and update the state together with the data that changes on the same events:

```systemverilog
assign state_nxt = ({4{state_chg}} & state_new) | ({4{~state_chg}} & r_state);
always_ff ... else if (en_b) begin r_state <= state_nxt; r_byte <= byte_nxt; ... end
```

**Rule 3: One `always_ff` block per group, one enable per block; compute next values outside with AND/OR selects.**
Any `if (x) r <= v;` or `c ? d : r` that returns the register's own value is a feedback mux. The tool turns it into a separate enable and splits the group. Byte-lane writes are the typical case. `strb ? d : old` gave Normal 34 gates of 8 for the timing registers; the AND/OR form `wr_merge` gives 1 gate:

```systemverilog
lane_m = {{8{hit & strb[3]}}, ..., {8{hit & strb[0]}}};
return (wdata & lane_m) | (cur & ~lane_m);       // no hold branch -> the group keeps one enable
```

**Rule 4: Group registers by update events and update rate.**
A gate costs ≈ 3.3 µW whether open or not. Merging two groups is worth it when 3.35 µW > 2.43 µW × (extra cycles in which each group is clocked):
- **Merge** registers that change on the same events (FSM + its datapath) and registers that almost never change (configuration: 272 timing flip-flops behind 1 gate).
- **Isolate** registers that change often (phase counters, at 94 % duty during transfers), so that they do not drag large, quiet groups into high duty.
- **Keep every group at or above the tool threshold** (`min_net_size`, `minimum_bitwidth`). Gather small flags into one group: G_IRQ 4, Q 4, OUT 5.

**Rule 5: Make every enable exact, and prove it.**
`en` must be the OR of every event that can change the group, no wider: a wide enable (`en = busy`) gates almost nothing; a narrow one is a functional bug. Put one assertion next to each group and run it in every regression:

```systemverilog
a_cg_b: assert property (@(posedge clk) disable iff (!rst_n) !en_b |-> (nxt_b == q_b));
```

**Rule 6: Choose the gating granularity of storage from its write rate.**
- **Rare writes:** one gate for the whole array.
- **Writes almost every cycle:** one gate per row. For a 10-bit row the break-even is about one write every 10 cycles.

Arrays that will become SRAM must keep the same write semantics as the SRAM (only the addressed word), so that the comparison is not distorted.

### B. Activity of what stays clocked

**Rule 7: Mirror registers load only when the value changes.**
This covers registered outputs, status, debug buses and IRQ lines. The comparator costs about half a gate per bit; the flip-flops then clock almost never (38 bits in cg_rtl).

```systemverilog
else if (status_nxt != r_status) r_status <= status_nxt;
```

**Rule 8: Counters and timers stop when their value is no longer observed.**
- Stop past the last threshold that is compared.
- Stop after a timeout has fired.
- Do not count while the FSM waits.
- Filters idle when the input equals the filtered level.

In Normal, the bus-monitor counters are gated but open 91 % of the time; in cg_rtl, 7.6 %.

**Rule 9: Synchronise only truly asynchronous inputs.**
Synchronisers are the irreducible ungated flip-flops: 6 in cg_rtl.

### C. System level and data path

**Rule 10: Let the SoC stop the clock when the IP is idle.**
With a Q-Channel/LPI clock-stop handshake, power falls by 73–75 % between the same use case with PCLK running and with PCLK stopped while idle (uc1 → uc2, both builds). This is an architectural decision and complements Rules 1–9.

**Rule 11: Reduce data-path toggling last.**
- Operand isolation of bus inputs when not selected (`PSEL = 0`).
- Shared comparators.
- Low-toggle FSM encodings.

Logic is only 1–3 % of power in this IP, so do this after Rules 1–9.

### D. Measure

**Rule 12: Track clock-structure metrics from the netlist, and measure power post-CTS with simulation activity on a realistic mission profile.**

| Metric | Normal | cg_rtl row1 | Target |
|---|---:|---:|---|
| Ungated flip-flops | 208 | 6 | synchronisers only |
| Leaf clock gates outside storage | 64 | 22 | one per functional group |
| Median flip-flops per gate | 8 | 17 | ≥ 16 where duties allow |
| Free-running sinks | 344 | 96 | minimal |
| Capacitance switched every cycle | 2.91 pF | 1.34 pF | minimal |

Synthesis-level or vectorless power misses the clock tree and assumes default enable activity, so it understates the effect of these rules.

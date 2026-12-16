# Clock Gating Study: low-power clock-gating trees for low-speed IPs

**This document holds the complete study in one place:**
- every experiment run in this workspace on clock gating;
- every measurement;
- the design method that follows from them;
- the published work it relates to;
- the tool behaviour that matters for reproducing it.

It replaces reading the individual study notes. Those notes, the scripts and the raw data are listed in §15.

**Designs:**
- **`apb_i2c`**: an APB I2C controller/target, the low-speed peripheral under study;
- **PicoRV32**: a small RISC-V core, used to check that the method carries over and to sweep gating depth.

**Measurement conventions:**
- every number is post-route power with activity from a gate-level simulation of the routed netlist;
- sky130hd, TT 25 °C 1.8 V, 50 MHz unless stated;
- *measured* = from this flow; *estimate* = from the cost model of §11.

---

## Contents

1. [Summary](#1-summary)
2. [Designs, flow and measurement](#2-designs-flow-and-measurement)
3. [Study A: I2C, RTL coding for clock gating (Normal vs cg_rtl)](#3-study-a-i2c-rtl-coding-for-clock-gating-normal-vs-cg_rtl)
4. [Study B: root gating and Design Compiler](#4-study-b-root-gating-and-design-compiler)
5. [Study C: LP_I2C, hand-placed gates, SoC clock stop, power gating](#5-study-c-lp_i2c-hand-placed-gates-soc-clock-stop-power-gating)
6. [Study D: multi-level gating with a one-level synthesis tool](#6-study-d-multi-level-gating-with-a-one-level-synthesis-tool)
7. [Study E: PicoRV32, the method on a CPU core](#7-study-e-picorv32-the-method-on-a-cpu-core)
8. [Study F: gating depth](#8-study-f-gating-depth)
9. [Study G: CTS insertion-delay (latency) balancing](#9-study-g-cts-insertion-delay-latency-balancing)
10. [Study H: I2C two-level tree under a 16-flop gate fan-out](#10-study-h-i2c-two-level-tree-under-a-16-flop-gate-fan-out)
11. [Cost model of a gated clock network](#11-cost-model-of-a-gated-clock-network)
12. [Design method](#12-design-method)
13. [Published work](#13-published-work)
14. [Limits and open items](#14-limits-and-open-items)
15. [Files, reproduction and tool notes](#15-files-reproduction-and-tool-notes)

---

## 1. Summary

### 1.1 Results

| Measured, 50 MHz | Reference RTL | Gating-aware RTL, 1 level, default CTS | Best measured |
|---|---:|---:|---:|
| I2C, mission profile (`tb_real`, 29 ms) | 1267 µW | 436 µW (34 %) | 312 µW (25 %), FIFO gated per FIFO |
| I2C, idle with the clock running (`en_idle`) | 1675 µW | 590 µW (35 %) | **356 µW (21 %)**, same RTL, CTS latency balancing off |
| I2C, standby with PCLK stopped by the SoC | 17.0 µW | 11.2 µW | 6.7 µW (LP) |
| PicoRV32, six-phase program | 4685 µW | 2041 µW (44 %) | **1594 µW (34 %)**, 3 gating levels, balancing off |
| PicoRV32, sleep in `waitirq` | 3847 µW | 947 µW (25 %) | **333 µW (8.7 %)** |

### 1.2 What carries the result, by size

1. **RTL coding that exposes exact load enables** (Studies A, E). With the same tools and settings: −66 % (I2C) and −56 % (PicoRV32).
   - A synthesis tool gates only the enables the RTL states.
   - Registers rewritten every cycle stay on the free clock.
   - Enables wider than the change condition keep gates open.
2. **SoC clock stop** (Study C). −73 to −76 % for the same use case when the SoC may stop PCLK between activities.
3. **CTS without latency balancing across gating levels** (Study G). A further −16 % to −40 %, with less area.
   - The delay buffers that CTS adds to balance gated and ungated branches sit on the part of the tree that toggles every cycle.
   - The price is skew between gating levels, paid in setup and hold margin.
4. **Few, large gates** (Studies A, H). Every gate on the free-running tree costs ≈ 3.35 µW whether open or not. Row gating of the I2C FIFOs costs +40 % against one gate per FIFO.
5. **Upper (parent) gates** (Studies D, F, H). They pay when many children share a rare condition. With latency balancing on, their benefit is eaten by delay buffers; with it off, they pay in every phase.

### 1.3 What does not carry it

- **Gating options of the synthesis tool** (DC `-num_stages`, root gating, `-minimum_bitwidth`). They act only on the enables the RTL provides (Study B).
- **Power gating** at this node and corner. Leakage is ≈ 40 nW, and the multi-domain floorplan lengthens the clock tree: +21 to +36 % (Study C).
- **Combinational-logic optimisation.** Logic is 1–3 % of the power of a control IP.

---

## 2. Designs, flow and measurement

### 2.1 Builds

**I2C** (`apb_i2c`, 1427–1453 flip-flops):

| Build | RTL | Gating | CTS balancing | Notes |
|---|---|---|---|---|
| Normal | `Normal_I2C/*.sv`, functional RTL, no power intent | 1 level, tool-inferred | on | reference |
| cg_rtl row1 | `cg_rtl/rtl/*.sv`, `FIFO_ROW_EN = 1` | 1 level, tool-inferred, FIFO gated per row | on | like-for-like with Normal: same FIFO clocking |
| cg_rtl row0 | same, `FIFO_ROW_EN = 0` | FIFO gated per FIFO | on | |
| cg_rtl row1nb | as row1 | as row1 | **off** | Study G |
| LP f50 | `LP_I2C/rtl/`, hand-placed `lp_icg` cells | 2 levels (block + leaf) | on | Q-Channel, PMU, isolation |
| LP pg50 | LP + 3 power domains, switches, isolation | 2 levels | on | power gating |

**PicoRV32** (2356–2367 flip-flops; `ENABLE_MUL/DIV/IRQ = 1`, counters, dual-port register file):

| Build | RTL | Gating levels | CTS balancing |
|---|---|---:|---|
| orig | upstream | 1 (tool) | on |
| cgnc | rewritten for gating, **no ICG cell in the RTL** | 1 (tool) | on |
| cgnc_nb | as cgnc | 1 | **off** |
| cg2 | rewritten + RTL core gate | 2 | on |
| cg | rewritten + core gate + register-file gate | 3 | on |
| cg_nb | as cg | 3 | **off** |
| cg iter1 | as cg, counter gates cascaded | 5 | on |

All builds of one IP are functionally identical:
- I2C: 194 self-checks (`tb_power`) and 324 (`tb_real`) on every routed netlist.
- PicoRV32: cycle-exact lockstep against upstream RTL, 772 565 compares per routed netlist with SDF.

### 2.2 Flow

| Step | Setting |
|---|---|
| Synthesis | ORFS Yosys, `INFER_CLKGATES = 1`: `clockgate -pos sky130_fd_sc_hd__dlclkp_1 GATE:CLK:GCLK -min_net_size 4`. One gating level: flip-flops with the same clock and enable net share one ICG. |
| Floorplan, place, route | OpenROAD (bc739ca), flat flow (hierarchical SPEF does not match the netlist) |
| CTS | TritonCTS `-sink_clustering_enable -repair_clock_nets -dont_use_dummy_load -delay_buffer_derate 0`, buffers `clkbuf_2/4/8`. Variants "nb" add `-no_insertion_delay`. |
| Constraints | 20 ns clock, IO delay 20 % (PicoRV32) or 8 ns (I2C), input min delay 0 |
| Parasitics | RCX SPEF of the routed design |
| Simulation | Questa 10.7c, gate level; zero-delay, or with the SDF of the routed design (OpenSTA `write_sdf`, `-sdfmax`). VCD of every cell port. |
| Power | OpenSTA `sta::instance_power` per instance and per window. Clock-network instances grouped by level with `clock_groups.py` (root = level 0, behind n gates = level n). |
| Timing by class | OpenSTA, routed SPEF, TT; SS (`ss_100C_1v60`) and FF (`ff_n40C_1v95`) libraries with the same SPEF, no OCV derate |

### 2.3 Why simulation-based post-route power

OpenSTA computes, per cell and net:

```
P_switching(net) = ½ · C_net · V² · TR(net)            C_net = wire (SPEF) + input pins (Liberty)
P_internal(cell) = Σ_pins E_int(slew, load) · TR(pin)
```

**Free-running vs gated toggle rate:**
- A free-running clock net has TR = 2·f.
- A net behind a gate of duty d has TR = 2·f·d.

**Where the clock energy goes:**
- A flip-flop or ICG on the free-running part dissipates on every edge, whatever its data does. The internal clock buffers and latches switch even when D = Q.
- An ICG clock pin switches even while the gate is closed.

**What other estimates miss.** A synthesis-level or vectorless estimate misses two of the three terms that matter here:

| Term | Pre-CTS / vectorless | Post-route simulation |
|---|---|---|
| Free-running clock tree | invisible: ideal clock, no buffers | real tree, ≈ 2 µW per free-running sink |
| Enable duty | default probability; an always-true and a rarely-true enable look alike | measured per gate |
| Nets created by synthesis / CTS | absent from an RTL SAIF | present |

**Validation:**
- SDF vs zero-delay simulation changed total power by ≤ 0.6 %; the ratio between builds did not change.
- Logic power was 4–13 % lower with SDF, because zero-width glitches are filtered.
- Both I2C builds had 0 setup / hold / recovery / removal violations in SDF simulation.

---

## 3. Study A: I2C, RTL coding for clock gating (Normal vs cg_rtl)

**Question.** Only the coding style of the RTL changes:
- no ICG cell is instantiated;
- no gated clock appears in the RTL;
- every gate is inferred by synthesis.

Does power go down, with the same synthesis, place-and-route and measurement?

### 3.1 The two FIFO settings of cg_rtl

`FIFO_ROW_EN` selects only how the FIFO **storage** is clocked: 4 FIFOs × 16 rows, 672 flip-flops. Pointers, ports and cycle behaviour do not change.

```systemverilog
// FIFO_ROW_EN = 0: ONE enable per FIFO; non-addressed rows reload through an AND/OR select
always_ff @(posedge clk)
  if (wr_en)
    for (int i = 0; i < DEPTH; i++)
      r_mem[i] <= ({RW{row_sel[i]}} & wrow) | ({RW{~row_sel[i]}} & r_mem[i]);

// FIFO_ROW_EN = 1: one enable per row (16 gates per FIFO), as in Normal
always_ff @(posedge clk)
  for (int i = 0; i < DEPTH; i++)
    if (wr_en && row_sel[i]) r_mem[i] <= wrow;
```

| | row0 | row1 |
|---|---|---|
| Gates, FIFO storage + pointers | 4 + 4 | 64 + 4 |
| Gates, whole design | 30 | 90 |
| Storage flip-flops clocked by a push | 16 rows | 1 row |
| Synthesis area (µm²) | 77 713 | 71 669 |
| Mission power (`tb_real`) | 312 µW | 436 µW (+40 %) |

row1 is the like-for-like comparison with Normal. row0 shows that fewer, larger gates win when the write rate is low.

### 3.2 Physical design

| | Normal | cg_rtl row1 | cg_rtl row0 |
|---|---:|---:|---:|
| Synthesis area (µm²) | 67 361 | 71 669 (+6 %) | 77 713 (+15 %) |
| Instance area after PD (µm²) | 82 076 | 86 209 (+5 %) | 90 651 (+10 %) |
| Flip-flops | 1 453 | 1 427 | 1 443 |
| Clock gates: FIFO / rest | 72 / 64 | 68 / **22** | 8 / 22 |
| **Ungated flip-flops** | 208 | **6** | **6** |
| Free-running sinks (gates + ungated flip-flops) | 344 | **96** | 36 |
| Free-running clock buffers | 96 | **55** | 48 |
| Capacitance switched every cycle (wire + pins) | 2.91 pF | **1.34 pF** | 0.96 pF |
| Setup / hold worst slack (ns) | +0.162 / +0.104 | +0.051 / +0.112 | +0.067 / +0.118 |

**Where the extra area goes:**
- **`wr_merge` byte-lane selects** in `i2c_regs`: +3 447 µm², of which 281 hold muxes ≈ 3 160 µm².
- **FIFO row-hold selects**: +7 082 µm², row0 only.

### 3.3 Power

**`tb_real`: mission profile, 7 use cases, 29 ms**

| Use case | Normal (µW) | cg_rtl row1 | cg_rtl row0 |
|---|---:|---:|---:|
| uc1 sensor hub, PCLK running | 1729 | 593 (34 %) | 424 (25 %) |
| uc2 sensor hub, Q-Channel clock stop | 425 | 162 (38 %) | 127 (30 %) |
| uc3 SMBus host target, PCLK running | 1706 | 577 (34 %) | 405 (24 %) |
| uc4 SMBus host target, Q-Channel | 911 | 314 (34 %) | 224 (25 %) |
| uc5 EEPROM log via DMA (Fm+) | 1715 | 591 (34 %) | 421 (25 %) |
| uc6 standby, PCLK running | 1692 | 562 (33 %) | 391 (23 %) |
| uc7 standby, PCLK stopped | 17.0 | 11.2 | 11.8 |
| **Mission (time-weighted)** | **1267** | **436 (34 %)** | **312 (25 %)** |
| Energy (µJ) | 36.75 | 12.65 | 9.04 |
| Leakage (nW) | 36.8 | 37.7 | 38.1 |

**Where the saving comes from**, Normal → row1 (mission mean, µW):

| Class | Normal | row1 | Saved | Share |
|---|---:|---:|---:|---:|
| Clock tree (CTS buffers) | 710 | 316 | 394 | 47 % |
| Clock gates | 133 | 85 | 48 | 6 % |
| Flip-flops | 393 | 18 | 375 | 45 % |
| Logic + data buffers (§3.3.1) | 31 | 17 | 14 | 2 % |
| **Total** | **1267** | **436** | **831** | |

**97.5 % of Normal's power is clock power.**

**`tb_power`: 25 single-mode phases, 3.6 ms**

| Phase | Normal | row1 | row0 |
|---|---:|---:|---:|
| `en_idle` (enabled, bus idle) | 1675 | 590 | 418 |
| `apb_poll` | 1793 | 760 | 537 |
| `ctrl_wr_fm` (controller writes 8 B) | 1845 | 679 | 518 |
| `tgt_wr` (target receives 8 B) | 1712 | 601 | 428 |
| `dma_ctrl_wr` | 1844 | 677 | 516 |
| **Whole testbench** | **1732** | **628 (36 %)** | **467 (27 %)** |

**SDF-annotated simulation:**
- `tb_real`: 1266.0 vs 435.6 µW (34.4 %);
- `tb_power`: 1729.7 vs 624.0 µW (36.1 %).

### 3.3.1 Where the logic saving comes from: shared comparators or something else?

**Question.** Combinational logic falls from 31 to 17 µW (mission mean). cg_rtl replaces the eight threshold comparators of the controller with two shared ones (`gtA`, `geB`, threshold selected by state). Is that the reason?

**Method.**
- `tb_real` re-simulated on both routed netlists, with the SDF of the routed design (as in `../cg_vs_normal_power/README.md` §3.7) and, for comparison, zero-delay.
- Both runs PASSED, 324 checks; the SDF runs report 0 timing violations.
- OpenSTA gives the power of every instance in every phase (TT, routed SPEF).
- Every LOGIC cell (not a clock buffer, ICG, flip-flop or CTS hold buffer) goes into one group, decided by the flip-flops and ports in its transitive fan-in cone:
  - **1a:** `u_ctrl.r_cnt` and a threshold register (timing CSR, watchdog limit). These are the comparators and the decisions after them.
  - **1b:** `u_ctrl.r_cnt` without a threshold: incrementer, `== 0` and the fan-out buffers of `r_cnt`.
  - then the bus-idle counter cone, the target counter cone, APB-only logic, and the rest.
- The totals match `../cg_vs_normal_power/data/sdf_compare.md` exactly (logic + hold buffers: 29.6 and 16.4 µW).

**Result, mission mean, dynamic power, SDF** (`results/logic_attr_sdf.md`; zero-delay in `results/logic_attr_zd.md`):

| Logic group | Normal | cg_rtl row1 | Saved | Share (SDF) | Share (zero-delay) | RTL cause |
|---|---:|---:|---:|---:|---:|---|
| 1a `r_cnt` × thresholds | 3.19 | 1.31 | 1.88 | 14 % | 12 % | **shared comparators** |
| 1b `r_cnt` fan-out buffers, incrementer | 3.08 | 0.87 | 2.21 | 16 % | 15 % | **shared comparators** (fan-out) |
| Bus-idle counter `r_idle_cnt` cone | 5.59 | 1.64 | 3.96 | 29 % | 29 % | counter stops once both thresholds are passed (rule 6) |
| Target SCL-low counter cone | 2.38 | 0.36 | 2.02 | 15 % | 15 % | counter runs only during a transfer (rule 6) |
| APB inputs only (decode, write data) | 9.43 | 5.87 | 3.56 | 26 % | 30 % | operand isolation, `PADDR / PWDATA / PSTRB & PSEL` |
| Pads, output buffers, rest | 4.09 | 4.21 | −0.13 | −1 % | −1 % | |
| **Total** | **27.76** | **14.26** | **13.51** | | | |

**Answer: the shared comparators explain about 30 % of the logic saving (4.1 of 13.5 µW).** About 44 % comes from counters that stop when their value is no longer read, and 26 % from APB operand isolation.

**Evidence for the comparator part** (`uc1_sensor_run`, controller active):
- **The counter itself toggles identically in both builds.** `u_ctrl.r_cnt[0]` toggles 9.49 M/s and `[6]` 0.17 M/s in both. The difference lies entirely after the counter.
- **Normal has seven comparators that all follow the counter.** There are seven `ha_1` cells, one per threshold (`scl_low`, `scl_high`, `thd_dat`, `thd_sta`, `tsu_sta`, `tsu_sto`, watchdog), each at 19.0 M/s. cg_rtl has two.
- Output toggles of group 1a: 508 → 179 M/s with SDF (−65 %), and 510 → 200 M/s with zero-delay.
- **The indirect effect is larger than the direct one.** Each `r_cnt` bit drives eight comparators in Normal, so placement adds 22 buffers on `r_cnt`: 4.87 µW in uc1. cg_rtl has 3 buffers, 0.01 µW.
- **The saving appears only while the controller generates SCL.** By phase, the comparator part is:
  - uc1, controller active: 9.2 of 22.4 µW (41 %);
  - uc3 (target), uc6 (idle) and uc7 (PCLK stopped): 0, because `r_cnt` does not move.

**The other causes, by phase (SDF, µW saved):**

| Phase | Total | Comparators | Bus-idle counter | Target counter | APB isolation |
|---|---:|---:|---:|---:|---:|
| uc1 sensor, controller active | 22.4 | 9.2 | 8.3 | 1.5 | 3.6 |
| uc3 host, DUT is target | 11.2 | 0 | 4.3 | 3.2 | 3.6 |
| uc6 idle, PCLK running | 15.3 | 0 | 11.5 | 0 | 3.7 |
| uc7 idle, PCLK stopped | 3.7 | 0 | 0 | 0 | 3.6 |

- **Bus-idle counter.** In Normal, `r_idle_cnt` counts toward 0xFFFF whenever the bus is idle (`Normal_I2C/i2c_bus_mon.sv:54`), together with its incrementer and the `idle_reached` / `tbuf_reached` comparators. cg_rtl stops it once both thresholds are passed (`cg_rtl/rtl/i2c_bus_mon.sv:68`).
  - This saving depends on how long the bus stays idle. Normal's counter saturates by itself after 65 535 cycles (1.31 ms at 50 MHz). The idle gaps of `tb_real` are shorter than that.
- **APB isolation.** The shared APB carries 8 transfers every 5 µs to other slaves. In Normal they toggle the address decode and the write-data logic even when PCLK is stopped (uc7). The isolation AND gates still see these toggles at their inputs, so the group does not fall to zero.

**SDF compared with zero-delay.**
- The comparator share rises from 27 to 30 %: with real delays, Normal's comparator trees glitch more.
- The APB share falls from 30 to 26 %: the zero-delay run counted more decode toggles than the real delays produce.
- The conclusion does not change.

**Scale.** All of this is 13.5 µW, 1.6 % of the 831 µW saved by cg_rtl; the comparators alone are 0.5 %. This is consistent with rule 15 (§12): data-path toggling comes last.

### 3.4 How the RTL decides the netlist: three mechanisms

Yosys `opt_dff` and DC HDL Compiler build gates in the same way:
1. They find a load enable where Q is fed back to D through a mux.
2. They group flip-flops with the same clock and enable net.
3. They insert one ICG per group above a threshold: Yosys `-min_net_size 4`, DC `-minimum_bitwidth` (default 3).

| # | Mechanism | Netlist effect | Normal | cg_rtl row1 |
|---|---|---|---:|---:|
| M1 | **Is there a hold path?** A register assigned every cycle has no enable. | flip-flop on the root clock | 157 flops with no RTL enable | 0 |
| M2 | **How many distinct enables?** Every `if (x) r <= …` or `c ? d : r` with its own condition is a separate enable. | number and size of ICGs; groups below the threshold stay ungated | 136 ICGs, median 8; 51 flops left as a mux | 90 ICGs (22 outside the FIFO), median 11; 0 |
| M3 | **How often is the enable true?** | gate duty | bus-monitor counters open 91–100 % | 7.6 % |

**Examples: same function, two codings.**

(a) **Value recomputed every cycle (M1).** Watchdog limits, 36 flip-flops.

```systemverilog
// Normal: no condition -> no enable -> 36 flops on the root clock (duty 100 %)
else begin r_wd_fs <= 18'(min1(tim_fs.scl_low)) + 18'(min1(tim_fs.scl_high)) + 18'(min1(tim_fs.tsu_sto)); ... end
// cg_rtl: 1 ICG, GATE = tim_upd (a timing register was written), duty 0.00 %
else if (en_w) begin r_wd_fs <= wd_fs_nxt; r_wd_hs <= wd_hs_nxt; end
```

(b) **Set/clear register written unconditionally (M1).** Interrupt status.

```systemverilog
// Normal: 18 (+7) flops on the root clock
else r_intr_stat <= ((r_intr_stat & ~intr_w1c) | intr_set) & IR_EVENT_MASK;
// cg_rtl: 35 flops (three status registers) behind 1 ICG, duty 0.03 %
assign evt_en_g = swrst | wr_hit[A_INTR_STAT] | (|intr_set) | wr_hit[A_CSTAT] | (|cstat_set) | tstat_upd;
else if (evt_en_g) begin r_intr_stat <= intr_stat_nxt; r_cstat <= cstat_nxt; r_tstat <= tstat_nxt; end
```

(c) **Counter with "reset to 0" in the idle branch (M1 + M3).** Glitch filter, 2 × 10 flip-flops.

```systemverilog
// Normal: writes 0 over 0 every idle cycle; the edge-detect delay is clocked every cycle
else if (!differ || accept) r_cnt <= 8'd0; else r_cnt <= r_cnt + 8'd1;  ...  r_filt_d <= r_filt;
// cg_rtl: 1 ICG per filter, 0 % in idle, 2–8 % during transfers
assign filt_en = differ | (r_cnt != 8'd0) | (r_filt != r_filt_d);
else if (filt_en) begin r_cnt <= cnt_nxt; r_filt <= filt_nxt; r_filt_d <= r_filt; end
```

(d) **Byte-lane writes (M2).** Timing registers, 272 flip-flops.

```systemverilog
// Normal: the ?: that returns `old` is a feedback mux -> one enable per lane -> 34 ICGs of 8
function automatic logic [15:0] wr16(input logic [15:0] old, d, input logic [1:0] strb);
  return {strb[1] ? d[15:8] : old[15:8], strb[0] ? d[7:0] : old[7:0]};
endfunction
// cg_rtl: AND/OR select, no hold branch -> 1 ICG (GATE = tim_en_g) + 192 hold muxes
lane_m = {{8{hit & strb[3]}}, {8{hit & strb[2]}}, {8{hit & strb[1]}}, {8{hit & strb[0]}}};
return (wdata & lane_m) | (cur & ~lane_m);
```

**Synthesis audit, whole IP** (`1_2_yosys.v`):

| | Normal | cg_rtl row1 |
|---|---:|---:|
| ICGs (all level 1) | 136 | 90 |
| ICGs per size bin, 4–7 / 8 / 9–16 / 17–63 / ≥ 64 flops | 20 / 62 / 51 / 3 / 0 | 3 / 17 / 59 / 9 / 2 |
| Median / largest group | 8 / 24 | 11 / 272 |
| Flip-flops on the root clock | 208 | 6 (synchronisers) |
| …with an RTL enable left as a mux | 51 | 0 |
| RTL blocks split over several ICGs | 23 | 4 (FIFO rows, intended) |
| ICGs shared by flops of several RTL blocks | 33 | 0 |
| Hold muxes D = mux(Q, …) | 12 | 284 |
| Largest enable cone (cells / levels) | 427 / 16 | 940 / 19 (`evt_en_g`) |

In Normal, gating is decided by **accidents of coding**:
- unrelated registers that happen to share an enable net share a gate;
- registers are split into byte lanes;
- small groups stay ungated.

In cg_rtl, **one `always_ff` block = one enable = one ICG**, whose GATE pin is the enable named in the RTL.

**Why Normal has 208 ungated flip-flops:**

| Cause | Flip-flops | Example | cg_rtl |
|---|---:|---|---|
| Value recomputed every cycle | 67 | watchdog limits, `r_intr_stat` set/clear | recomputed only on `tim_upd`; events in one group |
| FSM state and small flags | 67 | two-process FSM `r_state <= state_nxt;` (hold hidden in the `case`); 1–3-bit flags | FSM + data in one group with explicit `en_b`; flags grouped |
| Registered outputs and mirrors | 45 | `debug_intr_stat_o <= intr_stat;` every cycle; IRQ, pad enables, Q-Channel outputs | load only on change |
| Filter counters, edge-detect delays | 23 | `r_cnt <= 0` every idle cycle; `r_filt_d <= r_filt` | enable only while something can change |
| Input synchronisers | 6 | 2-flop synchronisers | kept: the only ungated flops |

### 3.5 Grouping: one RTL group = one gate

Outside the FIFO, the routed cg_rtl netlist has exactly 22 gates, one per RTL group. Duty is the % of PCLK cycles in which the gate is open, measured from the `tb_power` VCD.

| Module | Group, enable | Flops | Duty: whole TB / `en_idle` / `ctrl_wr_fm` / `tgt_wr` (%) |
|---|---|---:|---|
| `i2c_regs` | G_TIM, `tim_en_g` | 272 | 0.00 / 0 / 0 / 0 |
| | G_MISC, `misc_en_g` | 71 | 0.02 / 0 / 0.02 / 0.02 |
| | G_TGT, `tgt_en_g` | 50 | 0.00 / 0 / 0 / 0 |
| | G_EVT, `evt_en_g` | 35 | 0.03 / 0 / 0.02 / 0.03 |
| | G_DMA, `dma_en_g` | 14 | 0.01 / 0 / 0 / 0 |
| | G_CTRL, `ctrl_en_g` | 8 | 0.00 / 0 / 0 / 0 |
| | G_IRQ, `irq_nxt != r_irq` | 4 | 0.02 / 0 / 0.02 / 0.02 |
| `apb_i2c` | OUT, `out_nxt != r_out` | 5 | 1.10 / 0.05 / 2.09 / 0.18 |
| | STATUS, `status_nxt != r_status` | 29 | 0.17 / 0.05 / 0.21 / 0.05 |
| `i2c_ctrl` | A phase counter, `en_a` | 17 | **57.5** / 0 / **93.6** / 0 |
| | B FSM + byte + bit index, `en_b` | 31 | 1.71 / 0 / 3.14 / 0 |
| | W watchdog limits, `en_w` | 36 | 0.00 / 0 / 0 / 0 |
| `i2c_tgt` | A SCL-low counter, `en_a` | 16 | 3.48 / 0 / 1.05 / 10.8 |
| | B FSM + byte, `en_b` | 32 | 0.41 / 0 / 0.10 / 1.02 |
| | C address config, `en_c` | 19 | 0.01 / 0 / 0.01 / 0.01 |
| `i2c_bus_mon` | I bus-idle counter, `i_en` | 16 | 23.1 / 47.4 / 19.0 / 31.5 |
| | T timeout counter, `t_en` | 25 | 0.00 / 0 / 0 / 0 |
| | S bit / START / STOP, `s_en` | 10 | 1.66 / 0.05 / 2.05 / 1.87 |
| `i2c_in_filter` SCL / SDA | F, `filt_en` | 10 + 10 | 6.43 / 1.81 (whole TB) |
| `i2c_dma_ch` | D, `d_en` | 11 | 0.10 / 0 / 0 / 0 |
| `i2c_qch` | Q, `q_en` | 4 | 1.44 / 0.10 / 0.16 / 0.43 |
| **22 groups** | | **725** | **flop-weighted mean 1.1 %** (0.5 idle, 1.5 transfer) |

**Why these boundaries minimise power.** Use the costs of §11: gate ≈ 3.35 µW, clocked flop ≈ 2.43 µW × duty. Merging groups (N₁, d₁) and (N₂, d₂) into one of duty d∪ changes power by:

```
Δ = − 3.35 µW + 2.43 µW · [ N₁ · (d∪ − d₁) + N₂ · (d∪ − d₂) ]        merge if Δ < 0
```

| Case | Example | Δ of merging | Decision |
|---|---|---|---|
| Same events (d∪ = d₁ = d₂) | FSM state + byte + bit index + kind/action | −3.35 µW per gate saved | merged (group B) |
| Almost never change | 34 timing byte-lane groups of Normal | −3.35 × 33 ≈ −110 µW | merged (G_TIM, 1 gate) |
| Fast counter next to rare state | ctrl A (93.6 %) with B (3.1 %) | +2.43 × 31 × 0.905 − 3.35 ≈ +65 µW | kept separate |
| | bus_mon I (47 %) with T (0 %) | ≈ +25 µW | kept separate |
| Two rare groups | ctrl W with B | ≈ −0.6 µW | either |

**Threshold.** The smallest groups (G_IRQ 4, Q 4, OUT 5) were made exactly large enough for `min_net_size 4`. In Normal, the equivalent 1–3-bit flags stay ungated.

### 3.6 Why the clock network costs less

![Clock-network structure, Normal vs cg_rtl](../cg_vs_normal_power/clock_network.png)

| | Normal | row1 | row0 |
|---|---:|---:|---:|
| Free-running clock buffers | 96 | 55 | 48 |
| Gates, FIFO / rest | 72 / 64 | 68 / 22 | 8 / 22 |
| Flops behind the non-FIFO gates (median per gate) | 533 (8) | 725 (17) | 725 (17) |
| Ungated flip-flops | 208 | 6 | 6 |
| Free-running wire capacitance | 1.60 pF | 0.76 pF | 0.65 pF |
| Free-running pin capacitance | 1.31 pF | 0.58 pF | 0.30 pF |
| **Capacitance switched every cycle** | **2.91 pF** | **1.34 pF** | 0.96 pF |
| Its C·V²·f power | 472 µW | 217 µW | 155 µW |
| Wire capacitance **behind** the gates | 4.16 pF | 5.03 pF | 3.47 pF |

**Capacitance moves behind the gates.** cg_rtl has *more* clock wire behind its gates than Normal, but that wire switches only when a group is enabled.

**Pin capacitance:** ICG CLK pin 4.15 fF, flop CLK pin 1.79 fF. A gate in front of two flip-flops loads the free-running tree more than the two flip-flops would.

**Activity:**

| | Normal | cg_rtl |
|---|---:|---:|
| Flops behind gates, flop-weighted mean duty, whole TB | 5.1 % | 1.1 % |
| …in `en_idle` / `ctrl_wr_fm` | 3.7 % / 5.7 % | 0.53 % / 1.5 % |
| **Flops clocked per cycle, mean** | **≈ 272** | **≈ 22** |

**Clocked vs changed** (whole `tb_power`, 175 022 cycles):

| | Clocked per cycle | Changed per cycle | Efficiency |
|---|---:|---:|---:|
| Normal, root flops | 208.0 | 0.8 | 0.4 % |
| Normal, behind gates | 63.7 | 21.7 | 34 % |
| cg_rtl row1, behind gates | 15.9 | 15.2 | **96 %** |

**Wasted edges in Normal** (clocked − changed): 42.0 per cycle, against 0.7 in cg_rtl.

| Source | Flops | Clocked | Changed | Wasted edges per cycle |
|---|---:|---:|---:|---:|
| `r_tout_n` | 24 | 100 % | 0 % | 24.0 |
| `r_idle_cnt` | 16 | 100 % | 26 % | 11.8 |
| `r_deny_avail` | 6 | 93 % | 0 % | 5.6 |

**Saving breakdown, Normal → row1** (from the cost model of §11):

| Change | Count | Saving | Share |
|---|---:|---:|---:|
| Ungated flops removed | 208 → 6 | ≈ 899 µW | 85 % |
| Fewer, larger groups outside the FIFO | 64 → 22 gates | ≈ 141 µW | 13 % |
| FIFO pointers merged | 72 → 68 gates | ≈ 13 µW | 1 % |
| **Model** | | **≈ 1053 µW** | |
| **Measured** (1663 → 582 µW) | | **1081 µW** | |

### 3.7 Clock power by tree level (`en_idle`, µW)

| Group (cells / µW) | Normal | row1 |
|---|---:|---:|
| Root clock buffers | 93 / 860.7 | 35 / 298.1 |
| Root latency-balancing delay buffers | 3 / 29.1 | 20 / **124.9** |
| Root flip-flops | 208 / **421.9** | 6 / 12.1 |
| ICGs (clock pin always toggling) | 136 / 180.8 | 90 / 116.8 |
| Gated clock buffers | 408 / 70.1 | 336 / 11.6 |
| Gated flip-flops | 1245 / 100.6 | 1421 / 18.2 |
| **Free-running part** | **1492.5 (89 %)** | **551.9 (94 %)** |
| Gated part | 170.7 | 29.8 |
| Logic and data buffers | 11.8 | 8.5 |
| **Total** | **1675.0** | **590.2** |

**What remains in cg_rtl row1 is free-running overhead:**
- the root trunk;
- 90 ICG clock pins, 64 of them FIFO row gates;
- **125 µW of delay buffers, 21 % of the IP power.** These include a chain of 9 delay buffers in front of the 6 synchronisers, and chains of 1–5 in front of ICG branches.

The RTL coding cannot remove these. A parent gate level (Studies D, H) and the CTS setting (Study G) can.

### 3.8 Cross-check with Design Compiler (run by the user, post-synthesis)

| | Normal | cg_rtl |
|---|---|---|
| Power after `compile_ultra` | 100 % | ≈ 60 % |
| Clock-network share of the build's total | ≈ 74 % | ≈ 65 % |
| Multi-stage gating (`num_stages` 2, 3) | | cg_rtl still lower |
| First gating stage | fewer gates, more flops | more gates, fewer flops |

**Why DC shows ≈ 60 % while post-route shows 34 %.** At synthesis there is no clock tree, and without SAIF the enable duties are defaults (§2.3).

**The clock-network share is not a good metric.** It stays near 97 % in both designs even though clock power falls by two thirds.

---

## 4. Study B: root gating and Design Compiler

### 4.1 Does DC multi-stage gating replace the RTL coding?

`set_clock_gating_style -num_stages N` adds up to N − 1 levels of gates above the leaf gates:
- it factors enable terms shared by several leaf enables;
- correctness requires child enable ⇒ parent enable.

Its inputs are the leaf enables inferred from the RTL.

| What limits Normal | Fixed by `-num_stages`? |
|---|---|
| 157 flops with no enable (M1) | **No.** There is no enable to factor. |
| 51 flops in groups below the threshold (M2) | Partly (threshold 3 instead of 4). |
| 136 small leaf ICGs on the root (M2) | **Yes, partly.** Register-file lane gates can move behind an "APB write" parent. |
| Gates whose enable is almost always true (M3) | **No.** A parent of an always-open gate is itself open. |

**Optimistic bound** (`en_idle`, *estimate*). Every leaf ICG goes behind a closed parent: −ICG pin power, −2.0 µW tree share per ICG, +8 parents at 3.35 µW.

| | Normal | cg_rtl row1 |
|---|---:|---:|
| Measured, one level | 1675 µW | 590 µW |
| − ICG clock pins | −181 | −117 |
| − root-tree share of the ICGs | −272 | −180 |
| + parent gates | +27 | +27 |
| **Ideal multi-stage** | **≈ 1250 µW** | **≈ 320 µW** |
| Of which root flops + their tree share (untouchable by the tool) | ≈ 840 µW | ≈ 24 µW |

**Even ideal multi-stage gating leaves Normal at about 4× cg_rtl.** Multi-stage gates *gates*; the dominant cost of Normal is flip-flops that have no gate.

### 4.2 Why cg_rtl stays ≈ 10 % lower when DC gates Normal's root registers

The user's experiment:
- DC gated every root register of Normal except the 6 synchronisers;
- the rest of the coding was unchanged;
- the configuration was the same as cg_rtl.

cg_rtl was still ≈ 10 % lower.

**Gating the root fixes one of three differences.** The root registers change in only 0.8 of 208 flops per cycle, so their new gates are almost always closed. Two differences remain:

1. **Granularity.**
   - The root of Normal holds 75 register groups, **55 of them 1-bit**.
   - Gating them adds up to 75 ICGs, each with a clock pin 2.3× a flop pin. A 1-bit gate saves almost nothing.
   - Normal + root gating: ≈ 211 ICGs, against 90 in cg_rtl.
2. **Inexact enables.** 42 wasted flop edges per cycle behind Normal's existing gates (§3.6: `r_tout_n`, `r_idle_cnt`, `r_deny_avail`).
   - No gating option removes them.
   - XOR self-gating (D ≠ Q) would catch `r_tout_n` and `r_deny_avail`, but not `r_idle_cnt`, whose value really changes.

**Estimate, post-route, real activity** (`en_idle`, µW):

| | Normal (measured) | Normal + root gated (*estimate*) | cg_rtl row1 (measured) |
|---|---:|---:|---:|
| Free-running sinks | 344 | 217 (211 ICG + 6) | 96 |
| Root tree + delay buffers | 889.8 | ≈ 650 | 423.0 |
| Root flip-flops | 421.9 | 12.1 | 12.1 |
| ICG cells | 180.8 | ≈ 281 | 116.8 |
| Gated side | 170.7 | 170.7 | 29.8 |
| Logic | 11.8 | ≈ 12 | 8.5 |
| **Total** | **1675** | **≈ 1126** | **590** |

The estimate uses an ICG cell cost of 1.33 µW and a root-tree fit of 242 + 1.88 µW per sink.

**Remaining gap ≈ 536 µW:**
- larger free-running tree: 227 µW;
- more ICG cells: 164 µW;
- busier gated side: 141 µW.

**Why DC shows only ≈ 10 %.** DC after synthesis without SAIF sees only the ICG-cell term:
- the tree term is invisible before CTS;
- the inexact-enable term is invisible without SAIF.

cg_rtl's extra logic (hold muxes, enable cones) is overestimated under default toggle rates, which counts against cg_rtl.

**How to confirm in DC:**

| Step | Command | Expected |
|---|---|---|
| 1 | `report_clock_gating -gating_elements -verbose` | ≈ 200 vs 90 ICGs; many 1-bit gates in Normal |
| 2 | `read_saif` of an RTL `tb_real` simulation, then `report_power` | the gap widens |
| 3 | `report_power -hierarchy` | extra power in `u_bus_mon`, `u_dma_ch` |
| 4 | power after CTS (ICC2 / Innovus) | approaches the ≈ 50 % of the estimate |
| 5 | `report_clock_gating -ungated`, `-multi_stage -verbose` | ungated Normal ≈ 150–200 without root gating, cg_rtl 6 |

---

## 5. Study C: LP_I2C, hand-placed gates, SoC clock stop, power gating

**LP_I2C:**
- ICGs instantiated in RTL (`lp_icg`): a block level (configuration clock opened on APB write, a domain gate per controller / target) plus leaf gates;
- a Q-Channel clock-stop handshake, PMU and isolation;
- optional power gating (pg50).

| | Normal | cg_rtl row0 | LP f50 | LP pg50 |
|---|---:|---:|---:|---:|
| Ungated flip-flops | 208 | 6 | 10 | |
| ICGs fed directly by PCLK | 136 | 30 | 32 | |
| Clock buffers in front of ICGs | 96 | 48 | 52 | |
| Clock wire capacitance (SPEF) | 5.7 pF | 4.2 pF | 5.5 pF | 19.3 pF |
| `en_idle` (µW) | 1675 | 418 | 468 | |
| `tb_real` mission (µW) | 1267 | 312 | 343 | 413 |
| Standby, PCLK stopped (µW) | 17.0 | 11.8 | 6.7 | 6.7 |
| `tb_power` mean (µW) | 1732 | 467 | 512 | 696 |

**Findings:**

1. **Hand-placed block gates are not required to reach a small free-running tree.**
   - cg_rtl row0 has only inferred gates: 48 buffers, 30 ICGs, 6 flops.
   - That is as small as LP (52 / 32 / 10), and its power is 9 % lower (mission 312 vs 343 µW).
   - It stays technology-independent, and DFT can use the tool's scan-enabled ICGs.
2. **The SoC clock stop is the largest lever in real use**, independent of RTL quality:

   | Use case | PCLK running | PCLK stopped when idle |
   |---|---:|---:|
   | Sensor hub, Normal / cg_rtl row0 / LP | 1729 / 424 / 468 | 425 / 127 / 132 |
   | SMBus target, Normal / cg_rtl row0 / LP | 1706 / 405 / 450 | 911 / 224 / 245 |

   The RTL must support it:
   - detect quiescence exactly;
   - drive `QACTIVE` from logic that does not need PCLK;
   - wake on a START condition in time.
3. **Power gating increases power here.**
   - Leakage of the whole IP is ≈ 40 nW (TT 25 °C).
   - The multi-domain floorplan lengthened the clock tree: 19.3 vs 5.5 pF of clock wire, +100 to +190 µW of CTS power.
   - Result: +36 % (`tb_power`) and +21 % (mission).
   - Power gating is an architectural decision for nodes and corners where leakage matters.
4. **CTS dummy loads.** Default TritonCTS inserted ≈ 120 `clkload*` cells (up to `clkbuf_16`) and ≈ 35 delay buffers. The clock tree then took 605 of 666 µW. With `-dont_use_dummy_load` and small clock buffers: 426 of 487 µW (−27 %), timing still met.

---

## 6. Study D: multi-level gating with a one-level synthesis tool

**What Yosys does.** Yosys `clockgate` builds **one** level:
- it groups by (clock net, enable net);
- it has no equivalent of `-num_stages` and no factoring of shared enable terms;
- flops clocked by the output of an existing ICG form their own groups, so leaf gates are inferred **behind** any gate written in the RTL.

### 6.1 Audit of the cg_rtl netlist

| Check | row1 | row0 |
|---|---:|---:|
| Flip-flops / ICGs | 1 427 / 90 | 1 443 / 30 |
| ICG levels | all level 1 | all level 1 |
| ICGs clocking more than one RTL block | 0 | 0 |
| RTL blocks split over several ICGs | 4 (FIFO rows, intended) | 0 |
| Root flip-flops | 6 | 6 |
| Enables lost to the threshold | 0 | 0 |
| Hold muxes on gated flops | 284 | 437 |

**The netlist implements the RTL intent exactly.** Two costs of the one-level tree remain:
- **Hold muxes:** 192 in G_TIM, 57 in G_MISC, 32 in G_TGT, 3 in ctrl B. With one gate per group, the registers that are not addressed reload their value through logic.
- **FIFO row gates:** with `FIFO_ROW_EN = 1`, 64 row gates sit on the free-running clock.

**Enable cones** are deep (`evt_en_g` 940 cells / 19 levels; `en_b` 682 / 18) but mostly shared with the next-state logic. They do not limit timing.

**No common factor.** 84 of the 90 enables depend on APB signals, but as an OR term next to internal events. A shared input is not a parent condition: the parent must satisfy child ⇒ parent.

### 6.2 What an optimal tree is

Put a parent gate of duty d_p in front of k children, each child enable implying the parent enable:

```
gain ≈ 3.35 µW · [ k · (1 − d_p) − 1 ]        worth it when  k · (1 − d_p) > 1   (+ b, see §9)
```

**Leaves behind a rarely open parent cost almost nothing.** They can therefore be fine (one per register or row), which removes the hold muxes.

| Level | Enable | Rule |
|---|---|---|
| SoC | IP clock request (Q-Channel) | stop PCLK when idle |
| Upper | a rare super-condition over many leaves (FIFO push, configuration write) | k ≫ 1, d_p ≪ 1 |
| Leaf | update condition of each register group | merge what changes together; isolate counters |

**Candidates in cg_rtl** (*estimates*):

| Parent | Children | Effect |
|---|---|---|
| FIFO push, one per FIFO | 16 row gates each | free-running gates 90 → 30. Expected close to row0 power, without the 7 082 µm² of row-hold selects. |
| APB write to the configuration space | per-register gates of G_TIM, G_MISC, G_TGT | ≈ −7 µW; −281 hold muxes (≈ −3 160 µm²) |
| Controller / target busy | 2–3 groups | ≤ ±5 µW: not worth it at one level (see Study H for a fan-out-limited flow) |

### 6.3 Method: write the upper level in RTL, let the tool infer the leaves

```systemverilog
// cg_cell: behavioural for RTL simulation, library ICG for synthesis
module cg_cell (input logic clk, en, test_en, output logic gclk);
`ifdef SYNTHESIS
  sky130_fd_sc_hd__sdlclkp_1 u_icg (.CLK(clk), .GATE(en), .SCE(test_en), .GCLK(gclk));
`else
  logic en_l;
  always_latch if (!clk) en_l = en | test_en;
  assign gclk = clk & en_l;
`endif
endmodule

// FIFO storage: parent gate on the push, row gates inferred behind it
cg_cell u_cg_mem (.clk(clk), .en(wr_en), .test_en(1'b0), .gclk(mclk));
always_ff @(posedge mclk)
  for (int i = 0; i < DEPTH; i++)
    if (wr_en && row_sel[i]) r_mem[i] <= wrow;      // full child enable kept
```

**Verified with the ORFS Yosys:**

| Variant | ICGs | On the root clock | Behind another ICG |
|---|---:|---:|---:|
| Row gates inferred only | 16 | 16 | 0 |
| Parent gate on `wr_en` in RTL + row gates inferred | 17 | **1** | **16** |

**Rules for RTL-instantiated upper gates:**
1. **Parent enable ⊇ child enables.** Use the OR of the children's events.
2. **Keep the full condition in each child enable.** The function then does not depend on the parent, and removing the parent is always safe.
3. **Add a level only where k · (1 − d_p) > 1 + b**, with measured duties.
4. **Make the parent enable early and simple:** registered, or a shallow decode. The parent ICG sits higher in the tree than the flops.
5. **The wrapper is the only place with a gated clock:**
   - no `assign gclk = clk & en` in the RTL;
   - a test-enable pin for scan;
   - a lint waiver limited to the wrapper.
6. **Timing.** The Liberty `clock_gating_integrated_cell` provides the clock-gating check. After CTS, check the sub-tree behind each parent, the skew, and the delay buffers (§9).

---

## 7. Study E: PicoRV32, the method on a CPU core

### 7.1 Why upstream PicoRV32 gates poorly

| Item | Value |
|---|---|
| Flip-flops | 2367 |
| Inferred ICGs | 48 |
| Flops on the free clock | **548 (23.2 %)**, 239 of them with an RTL enable kept as a mux |

| Register (bits on the root clock) | Upstream code | Why no gate |
|---|---|---|
| `count_cycle` (64), `count_instr` (64) | `count_cycle <= resetn ? count_cycle + 1 : 0;` | written every cycle, or sync reset over the enable |
| `alu_out_q` (32) | `alu_out_q <= alu_out;` | written every cycle |
| `reg_out` (32), `reg_sh` (5) | `reg_out <= 'bx;` default | `'bx` default becomes "always load" |
| `reg_pc`, `reg_next_pc`, `eoi`, `irq_mask`, `latched_*`, `cpu_state` | `if (!resetn) … else case (cpu_state) …` | sync reset with priority over the enable |
| `irq_pending` (32) | `irq_pending <= next_irq_pending & ~MASKED_IRQ;` | recomputed every cycle |
| `timer` (32) | `if (timer) timer <= timer - 1;` | gated as a whole, every bit clocked on every count |
| `mem_rdata_q` (32) | `if (mem_xfer) …` | enable mux shared with `mem_rdata_latched` |
| `pcpi_div.pcpi_rd` (32) | `pcpi_rd <= 'bx;` | `'bx` default |
| 23 decoder flags | cleared by `if (!resetn)` at the end of the block | sync reset over the enable |

Gated but almost always open:
- the multiplier datapath (214 flops): enable = `resetn`, because the operands are reloaded in every waiting cycle;
- the divider shift registers (95 flops): they shift even when idle.

**Yosys and synchronous reset:**

```verilog
always @(posedge clk) if (!rst_n) a <= 0; else if (en) a <= d;   // a: NOT gated ($sdffe: reset over enable)
always @(posedge clk) if (en || !rst_n) b <= rst_n ? d : 8'd0;   // b: gated, enable = en | !rst_n
always @(posedge clk) if (en) c <= d;                             // c: gated
always @(posedge clk) begin e <= 'bx; if (en) e <= d; end         // e: NOT gated
```

### 7.2 The rewrite (rtl/cg)

About 900 of 3049 lines were changed, every change following one rule:

| # | Rule | Applied to |
|---|---|---|
| R1 | Two-process form with an explicit write enable per datapath register (`x_n = v; x_w = 1;` in `always @*`, `if (x_w) x <= x_n;`). The enable covers the reset. | `reg_pc reg_next_pc reg_op1 reg_op2 reg_out reg_sh alu_out_q latched_rd eoi irq_mask` |
| R2 | Fold the sync reset into the enable: `if (trig \|\| !resetn) f <= resetn && expr;` | 23 decoder flags |
| R3 | No `'bx` defaults | `reg_out reg_sh reg_op1 reg_op2 pcpi_div.pcpi_rd` |
| R4 | Narrow enables to the cycles where the value is used | `alu_out_q` only in exec; multiplier loads on `mul_start`; divider shifts only while running |
| R5 | Data-driven enable: `if (!resetn \|\| irq_pending_n != irq_pending) …` | `irq_pending` |
| R6 | Split wide counters into chunks, each with its own gate | `count_cycle`, `count_instr` ([3:0] [7:4] [15:8] [63:16]); `timer` (low byte / upper 24 bits) |
| R7 | Upper gates written in RTL through one wrapper (`picorv32_cg_cell`), leaf gates inferred. Every leaf enable implies its parent. | core gate `cg_core` (closed while sleeping in `waitirq`); register-file gate `cg_rf` (any register write) |
| R8 | Keep the enable mux of a register unshared | `mem_rdata_q` (`if (mem_xfer && resetn)`) |
| R9 | Keep the gating tree shallow (Study F) | counter chunk gates side by side, not cascaded |

**Core gate condition:**

```verilog
assign core_stall = ENABLE_IRQ && resetn && !trap && cpu_state == cpu_state_fetch &&
        do_waitirq && instr_waitirq && !decoder_trigger && !irq_state && !irq_pending &&
        !latched_store && !latched_branch && !mem_valid &&
        !mem_do_prefetch && !mem_do_rinst && !mem_do_rdata && !mem_do_wdata;
```

In this state the upstream core rewrites the same values into every register behind the gate, so closing the clock does not change the function. The gate opens in the cycle after an interrupt becomes pending; `irq_pending` is on the free clock.

**Verification:**

| Check | Result |
|---|---|
| Lockstep with upstream (`tb_cpu`), power firmware | PASSED, 772 565 compares, 93 146 cycles |
| 200 random RV32IM programs with interrupts | 200/200 PASSED: 1.48 M cycles, 1651 interrupts, 211 837 cycles asleep |
| Mutation check (3 injected bugs) | caught by 20/20, 20/20 and 19/20 seeds |
| Counter unit test | PASSED, 400 000 cycles |
| Every routed netlist with SDF, same lockstep | PASSED |

### 7.3 Structure and physical design

```
clk ─┬─ 41 control flops (cpu_state, mem_do_*, latched_*, trap, irq_state ...) and count_cycle[3:0]
     ├─ timer chunks, irq_pending, count_cycle chunks                 level 1
     └─ cg_core (RTL, !core_stall)                                    level 1
          ├─ datapath, decoder, memory interface, mul/div, ...        level 2
          └─ cg_rf (RTL, register write)                              level 2
               └─ 36 word gates (x0..x31, q0..q3)                     level 3
```

| | orig | cg |
|---|---:|---:|
| Flops on the free clock | 548 (23.2 %) | 41 (1.7 %) |
| ICGs | 48 | 67 (9 RTL, 58 inferred) |
| Gating levels | 1: 48 | 1: 7, 2: 24, 3: 36 |
| Synthesis cell area (µm²) | 105 369 | 104 937 (−0.4 %) |
| Std-cell area after routing (µm²) | 123 192 | 125 709 (+2.0 %) |
| Clock buffers / delay buffers / hold buffers | 421 / 25 / 121 | 490 / 98 / 255 |
| Clock latency, min / max (ns) | 0.52 / 2.14 | 0.27 / 4.09 |
| Skew, setup / hold (ns) | 1.33 / 0.68 | 2.70 / 2.05 |
| Setup WNS at 20 ns / hold WNS (ns) | 8.94 / 0.038 | 6.97 / 0.067 |
| Routed wirelength (µm) | 497 266 | 543 687 (+9.3 %) |

**Most hold buffers sit on input-port paths:** orig 110 of 121, cg 188 of 257. The SDC input minimum delay is 0 against the propagated clock latency. Hold buffers consume 6 µW (orig) and 24 µW (cg).

### 7.4 Power

Workload `fw/power.hex`: six phases, 93 146 cycles at 50 MHz, SDF-annotated, fully annotated VCD.

| Phase | Cycles | orig (µW) | cg (µW) | cg / orig |
|---|---:|---:|---:|---:|
| sieve | 19 391 | 4697.7 | 2194.0 | 46.7 % |
| memcpy | 17 756 | 4928.7 | 2346.4 | 47.6 % |
| crc | 16 140 | 4986.8 | 2468.2 | 49.5 % |
| muldiv | 15 074 | 4611.0 | 2146.0 | 46.5 % |
| sleep (`waitirq`) | 12 649 | 3846.5 | 564.0 | **14.7 %** |
| poll | 12 048 | 4877.2 | 2156.5 | 44.2 % |
| **Program** | | **4685.4** | **2036.4** | **43.5 %** |

| Item | orig | cg |
|---|---:|---:|
| Energy | 8.72 µJ | 3.79 µJ |
| Leakage | 49.1 nW | 50.6 nW |

**Where the 2.65 mW go:**

| Part | Change | Share of the saving |
|---|---:|---:|
| Flip-flops | −1576 µW | 60 % |
| Clock tree | −1053 µW | 40 % |
| ICGs | −20 µW | |
| Logic | unchanged (771 µW) | |

**Clock activity, mean per cycle:**

| Phase | Flops clocked: orig | cg | Clock buffers clocked: orig | cg |
|---|---:|---:|---:|---:|
| sieve | 915 | 180 | 198 | 122 |
| muldiv | 970 | 243 | 206 | 132 |
| sleep | 933 | **57** | 202 | 64 |
| all | 935 (39.5 %) | 172 (7.3 %) | 201 | 116 |

**Per-gate duty that makes the difference:**
- multiplier: orig 100 % in every phase, cg 31 % in muldiv and 0 % elsewhere;
- divider: 100 % vs 21 % / 0 %;
- `reg_pc`: 100 % vs 18–48 %;
- `count_cycle[63:16]`: 100 % vs ≈ 0;
- register file: `cg_rf` open 8–15 % (0.8 % in sleep);
- core gate: 100 % while running, 5.3 % in sleep.

---

## 8. Study F: gating depth

### 8.1 Builds and results (PicoRV32, same function, lockstep PASSED with SDF)

| Build | Levels | CTS balancing | Program (µW) | Active mean (µW) | Sleep (µW) | Energy (µJ) | Clock network (µW) | Delay buffers | Hold buffers | Std-cell area (µm²) | Skew setup / hold (ns) | Wirelength (µm) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| orig | 1 | on | 4685 | 4817 | 3847 | 8.72 | 3939 | 25 | 121 | 123 192 | 1.33 / 0.68 | 497 266 |
| cgnc | 1 | on | 2041 | 2213 | 947 | 3.80 | 1332 | 40 | 183 | 124 376 | 1.77 / 1.12 | 509 285 |
| cgnc_nb | 1 | off | 1706 | 1878 | 612 | 3.18 | 998 | 0 | 107 | 122 872 | 1.33 / 0.87 | 505 024 |
| cg2 | 2 | on | 2158 | 2414 | 532 | 4.02 | 1427 | 79 | 209 | 125 380 | 2.41 / 1.76 | 536 646 |
| cg | 3 | on | 2036 | 2268 | 564 | 3.79 | 1296 | 98 | 255 | 125 709 | 2.70 / 2.05 | 543 687 |
| **cg_nb** | 3 | off | **1594** | **1793** | **333** | **2.97** | **851** | 0 | 250 | 123 730 | 2.12 / 1.97 | 525 666 |
| cg iter1 | 5 | on | – | – | – | – | – | 222 | 425 | 128 123 (design) | 3.87 | – |

**Notes:**
- Sleep is 13.6 % of the program time.
- cgnc keeps the rewrite but has no RTL gate cell. 21 flops lose their gate (`reg_sh`, `latched_rd`, divider `running/outsign`, decoder flags, `pcpi_rs1`, …): 62 root flops instead of 41.

**Phase detail (µW):**

| Phase | orig | cgnc | cgnc_nb | cg2 | cg | cg_nb |
|---|---:|---:|---:|---:|---:|---:|
| sieve | 4697.7 | 2140.1 | 1805.4 | 2344.5 | 2194.0 | 1724.2 |
| memcpy | 4928.7 | 2285.7 | 1955.0 | 2485.9 | 2346.4 | 1862.5 |
| crc | 4986.8 | 2389.5 | 2047.1 | 2599.2 | 2468.2 | 1984.3 |
| muldiv | 4611.0 | 2117.5 | 1788.0 | 2305.3 | 2146.0 | 1673.6 |
| sleep | 3846.5 | 946.7 | 612.2 | 532.0 | 564.0 | 332.8 |
| poll | 4877.2 | 2103.7 | 1768.5 | 2306.0 | 2156.5 | 1691.9 |

**Clock network by level** (whole program, cells / µW):

| Group | orig | cgnc | cgnc_nb | cg2 | cg | cg_nb |
|---|---:|---:|---:|---:|---:|---:|
| Root tree | 118 / 1113.7 | 36 / 350.8 | 17 / 257.1 | 9 / 103.8 | 9 / 105.1 | 5 / 81.4 |
| Root delay buffers | 25 / 149.9 | 40 / 241.5 | – | 38 / 156.9 | 48 / 196.1 | – |
| Root flops | 548 / 1143.6 | 62 / 147.0 | 62 / 147.1 | 41 / 98.8 | 41 / 100.7 | 41 / 99.6 |
| Level-1 tree | 278 / 600.5 | 360 / 194.6 | 360 / 194.6 | 54 / 253.5 | 42 / 175.1 | 27 / 110.8 |
| Level-1 delay buffers | – | – | – | 41 / 214.7 | 25 / 143.5 | – |
| Level-1 ICGs | 48 / 74.1 | 66 / 96.4 | 66 / 96.0 | 7 / 11.8 | 7 / 12.4 | 7 / 11.2 |
| Level-1 flops | 1819 / 857.5 | 2305 / 302.0 | 2305 / 303.5 | 165 / 81.6 | 154 / 60.0 | 154 / 60.0 |
| Level-2 (tree + delay + ICG + flops) | – | – | – | 506.0 | 473.8 | 459.6 |
| Level-3 (tree + ICG + flops) | – | – | – | – | 29.0 | 28.4 |
| **Clock network** | **3939** | **1332** | **998** | **1427** | **1296** | **851** |
| …delay buffers | 150 | 242 | 0 | 372 | 352 | 0 |
| …free-running (root + level-1 ICGs) | 2481 | 836 | 500 | 371 | 414 | 192 |

### 8.2 One upper gate at a time (balancing on)

- **Core gate (cgnc → cg2).**
  - Duty: 100 % while running, 5 % in sleep.
  - k = 24 gates + the register-file words.
  - While running, k·(1 − d_p) ≈ 0, so the gate is pure cost: **+201 µW active**, from one more ICG, a deeper tree and 39 more delay buffers.
  - In sleep: −415 µW.
- **Register-file gate (cg2 → cg).**
  - Duty 8–15 %, 36 children: k·(1 − d_p) ≈ 32.
  - −146 µW active, +32 µW in sleep (extra padding).
- **Break-even (cg vs cgnc).** +56 µW active against −383 µW in sleep: the upper gates pay off above ≈ 13 % sleep time.

### 8.3 Depth × balancing (2 × 2)

| µW (program / active / sleep) | Balancing on | Balancing off | Effect of balancing off |
|---|---|---|---|
| 1 level (cgnc / cgnc_nb) | 2041 / 2213 / 947 | 1706 / 1878 / 612 | −16 % / −15 % / −35 % |
| 3 levels (cg / cg_nb) | 2036 / 2268 / 564 | **1594 / 1793 / 333** | −22 % / −21 % / −41 % |
| **Effect of the two upper gates** | −0.2 % / +2.5 % / −40 % | **−6.6 % / −4.5 % / −46 %** | |

| Timing / structure | 1 level, on | 1 level, off | 3 levels, on | 3 levels, off |
|---|---:|---:|---:|---:|
| Delay buffers (power) | 40 (242 µW) | 0 | 98 (352 µW) | 0 |
| Hold buffers | 183 | 107 | 255 | 250 |
| Reg → reg setup slack, SS (ns) | 8.06 | 7.41 | 7.36 | 4.89 |
| Reg → reg fmax, SS | 84 MHz | 79 MHz | 79 MHz | 66 MHz |

**Conclusions:**
1. **Balancing taxes depth.** With balancing on, the two upper gates are a wash over the program, because every level adds delay buffers.
2. **Without balancing, the upper gates pay in every phase.** The break-even idle fraction is 0: the cost term b of the parent criterion is ≈ 0.
3. **Turning balancing off is worth more the deeper the tree** (−16 % vs −22 %), and its timing cost also grows with depth (−0.65 vs −2.47 ns at SS).
4. **Cascades are expensive.** Five levels for 64 counter flops cost 124 more delay buffers and 170 more hold buffers than three. Side-by-side gates do not deepen the tree.

---

## 9. Study G: CTS insertion-delay (latency) balancing

![CTS latency balancing](latency_balancing.png)

*Figure: top: what balancing does to a three-level gated tree. Bottom: measured clock latency at every flop and ICG clock pin of PicoRV32 cg (balancing on) and cg_nb (off).*

### 9.1 What balancing is

**CTS target.** CTS builds the tree to a target skew: every flop clock pin should see the edge at about the same latency.

**What a gate adds.** A flop behind a gate is reached through:

```
root tree  →  ICG (≈ 0.25–0.4 ns)  →  gated sub-tree (≈ 0.3–0.6 ns)
```

A flop three levels deep is 1–2 ns later than a root flop, by construction.

**How TritonCTS balances:**
1. It builds one tree per gated net, then the root tree, whose sinks are the ICG clock pins and the root flops.
2. Its **latency balancer** (`balanceMacroRegisterLatencies` / `LatencyBalancer`) adds `delaybuf_*` cells on every branch shallower than the deepest one.

**Where the delay buffers land:** on the shallowest branches, that is the root flops (synchronisers, state) and the ICGs with small sub-trees. Those are exactly the branches that toggle every cycle.

**Controls:**
- `-no_insertion_delay` turns the balancer off.
- `-delay_buffer_derate 0` does **not**: the buffers were still inserted.

**Other tools.** Commercial CTS tools balance through clock gates by default, as part of skew-group / clock-balance-point handling. They offer per-pin or per-group exceptions and target-skew settings; the commands differ by tool and are not covered here.

### 9.2 Measured latency (ns; min / mean / max; routed, TT)

| Group | cg (on) | cg_nb (off) | cgnc (on) | cgnc_nb (off) | I2C row1 (on) | I2C row1nb (off) | I2C Normal (on) |
|---|---|---|---|---|---|---|---|
| Level-0 flops | 2.33 / 2.36 / 2.37 | **0.38 / 0.41 / 0.42** | 1.46 / 1.48 / 1.50 | 0.67 / 0.70 / 0.71 | 1.55 / 1.55 / 1.55 | **0.57 / 0.57 / 0.57** | 1.01 / 1.08 / 1.10 |
| Level-1 ICGs | 0.27 / 1.69 / 2.00 | 0.38 / 0.41 / 0.42 | 0.46 / 0.94 / 2.31 | 0.67 / 0.71 / 0.73 | 0.46 / 1.15 / 1.23 | 0.57 / 0.59 / 0.61 | 0.67 / 0.75 / 0.86 |
| Level-1 flops | 2.15 / 2.31 / 2.42 | 0.83 / 0.93 / 1.16 | 1.18 / 1.43 / 1.68 | 1.06 / 1.30 / 1.52 | 1.21 / 1.53 / 1.72 | 0.97 / 1.14 / 1.45 | 1.06 / 1.17 / 1.32 |
| Level-2 ICGs | 1.01 / 1.53 / 1.91 | 1.08 / 1.14 / 1.17 | | | | | |
| Level-2 flops | 1.83 / 1.98 / 2.39 | 1.49 / 1.76 / 1.94 | | | | | |
| Level-3 ICGs | 1.44 / 1.58 / 4.09 | 1.62 / 1.64 / 1.66 | | | | | |
| Level-3 flops | 2.01 / 2.11 / 2.19 | 2.09 / 2.25 / 2.33 | | | | | |

32 register-file flops (word x0) have no clock arrival: their gate enable is constant 0.

**With balancing on.** All PicoRV32 cg flops arrive at 1.8–2.4 ns. The 41 root flops are delayed to 2.36 ns by chains of delay buffers, and the deepest branch sets the insertion delay of the whole design.

**With balancing off:**
- Latency follows depth: 0.41 → 0.93 → 1.76 → 2.25 ns, i.e. ≈ 0.5–0.8 ns per level.
- That is a **systematic skew of ≈ 1.9 ns** at three levels and ≈ 0.6–0.8 ns at one level.

### 9.3 Benefits of turning balancing off (measured)

| Benefit | I2C row1 → row1nb (1 level) | PicoRV32 cgnc → cgnc_nb (1 level) | PicoRV32 cg → cg_nb (3 levels) |
|---|---|---|---|
| **Power, idle** | 590 → 356 µW (**−40 %**) | sleep 947 → 612 µW (**−35 %**) | sleep 564 → 333 µW (**−41 %**) |
| **Power, active** | `ctrl_wr_fm` 679 → 444 µW (−35 %) | program 2041 → 1706 µW (**−16 %**) | program 2036 → 1594 µW (**−22 %**) |
| Other I2C windows | `apb_poll` 760 → 521, `tgt_wr` 601 → 367 µW | | |
| Delay buffers | 20 → 0 | 40 → 0 | 98 → 0 |
| Clock buffers | 55 → 9 (root tree) | 436 → 377 (−14 %) | 490 → 373 (−24 %) |
| Std-cell area | 86 209 → 84 973 µm² (−1.4 %) | 124 376 → 122 872 µm² (−1.2 %) | 125 709 → 123 730 µm² (−1.6 %) |
| Routed wirelength | – | −0.8 % | −3.3 % |
| Insertion delay, root flops | 1.55 → 0.57 ns | 1.48 → 0.70 ns | 2.36 → 0.41 ns |
| Hold buffers | 146 → **81** (−45 %) | 183 → **107** (−42 %) | 255 → 250 |
| Clock skew reported by ORFS | 1.76 → 1.48 ns | 1.77 / 1.12 → 1.33 / 0.87 ns | 2.70 / 2.05 → 2.12 / 1.97 ns |
| Gate-level tests with SDF | PASSED | PASSED | PASSED |

**Why power falls so much:**
- Every delay buffer is on a branch that toggles every cycle.
- One delay buffer costs as much as one or two ungated flops.
- Removing them also shortens the root tree: I2C root-tree power fell from 298 to 189 µW.

**Why hold buffers fall at one level.**
- Most hold buffers are on input-port paths: requirement = capture latency − input min delay (0).
- Earlier root and level-1 flops need less padding.
- At three levels the count stays: the saved input-path buffers are replaced by buffers on reg-to-reg paths between levels.

**Also expected (not measured):**
- a smaller part of the clock path exposed to on-chip variation and supply noise;
- a shorter clock-to-output time.

### 9.4 Drawbacks of turning balancing off (measured)

**The skew between levels moves into the data-path timing.**

**Worst slack by path class (ns).** TT = routed SPEF + TT library; SS = same SPEF + `ss_100C_1v60` (setup); FF = same SPEF + `ff_n40C_1v95` (hold). Hold was repaired by the flow at TT only.

| Path class | Check | cgnc (on) | cgnc_nb (off) | cg (on) | cg_nb (off) | I2C row1 (on) | I2C row1nb (off) |
|---|---|---:|---:|---:|---:|---:|---:|
| reg → reg | setup, TT | 13.59 | 13.25 (−0.34) | 13.19 | **11.92 (−1.27)** | 12.44 | 12.56 |
| reg → reg | setup, SS | 8.06 | 7.41 (−0.65) | 7.36 | **4.89 (−2.47)** | 5.64 | 5.87 |
| reg → reg | hold, TT | 0.125 | 0.111 | 0.067 | 0.105 | 0.294 | 0.107 |
| reg → reg | hold, FF | 0.046 | 0.052 | 0.029 | **0.015** | 0.170 | **0.041** |
| any → ICG enable | setup, TT | 11.46 | 11.30 | 11.00 | 11.80 | 6.40 | **5.90** |
| any → ICG enable | setup, SS | 7.65 | 7.38 | 6.80 | 8.31 | 1.82 | **0.85** |
| any → ICG enable | hold, FF | 0.434 | 0.428 | 0.060 | 0.066 | 0.084 | 0.321 |
| input → reg | setup, SS | 8.55 | 8.75 | 6.94 | 7.70 | 4.12 | 6.46 |
| input → reg | hold, FF | 0.036 | 0.035 | 0.031 | 0.077 | 0.417 | 0.177 |

**1. Setup on deep → shallow paths gets worse.**
- Worst PicoRV32 path with balancing off: `pcpi_rs1[11]` (level 2, clock at 1.62 ns) → `latched_branch` (level 0, clock at 0.41 ns), a skew of −1.21 ns.
- With balancing on, the same pair is at 2.08 → 2.37 ns (+0.29 ns, helpful).
- Equivalent reg-to-reg fmax:

| Corner | cgnc (on) | cgnc_nb (off) | cg (on) | cg_nb (off) |
|---|---:|---:|---:|---:|
| TT | 156 MHz | 148 MHz | 147 MHz | 124 MHz |
| SS | 84 MHz | 79 MHz | 79 MHz | 66 MHz |

- The loss grows with depth.
- I2C (one level, spread ≤ 0.9 ns) shows none.
- At 50 MHz it is harmless.

**2. Hold on shallow → deep paths gets worse.**
- FF reg-to-reg hold margin: 0.029 → 0.015 ns (cg), 0.170 → 0.041 ns (I2C).
- Still met, but a sign-off with OCV derates and several RC corners will need more hold buffers.

**3. Clock-gate enable timing changes.**
- The parent ICG clock is now early: level-1 ICGs at 0.4–0.7 ns, while the flops that compute their enables may clock later.
- PicoRV32: the worst enable path starts at an input, and the slack improved.
- I2C: `PWDATA` → ICG (an APB write enable) went from 1.82 to 0.85 ns at SS.
- Remedy: parent enables from root-level flops or early decodes.

**4. Skew follows gating depth, not timing.**
- *Useful skew* (Fishburn 1990) assigns skew per path to gain slack; balancing off assigns it per level, whatever the paths need.
- It works when slack is large. It is not a timing optimisation.

**5. Corner and variation sensitivity.**
- The level-to-level skew is made of ICGs and small clock buffers, which scale differently across corners.
- The deep → shallow setup loss doubled from TT to SS.
- The checks above use one RC corner and no OCV derate.

**6. SoC integration.**
- **Soft IP:** if the SoC CTS runs with balancing on, it balances the IP again and the benefit is lost. The setting must be applied in the SoC CTS.
- **Hard IP:** its timing model must carry per-level latencies.
- Macros with their own insertion delay (SRAMs) still need balancing.

**7. Tool support.**
- TritonCTS offers only global on/off.
- Partial balancing was not available and not tested:
  - balance gated sub-trees against each other within a level;
  - do not pad root flops and ICG clock pins.

### 9.5 When to turn balancing off

**Turn it off, or relax the target skew, when all of these hold:**
1. Reg-to-reg setup slack at the slowest corner, balanced, exceeds the gating spread with margin:
   ```
   WNS_setup,SS(balanced) > D · (t_ICG + t_subtree)_SS + margin
   ```
   - The spread is ≈ 0.6–0.8 ns per level at TT, roughly double at SS.
   - PicoRV32 at 50 MHz: 7.4 ns of slack against ≈ 2.5 ns.
2. Hold is repaired in a multi-corner flow with OCV derates.
3. The SoC flow keeps the setting (soft IP), or the timing model carries per-level latencies (hard IP).
4. The IP spends most of its time with the clock running and most gates closed.

**Keep balancing on** when the clock is fast relative to the logic depth, or when the IP shares a balanced clock with many interface flops. In that case reduce the cost instead:
- fewer levels;
- side-by-side parents;
- deep gates on branches that need no padding.

**One level with balancing off is the low-risk step:**
- −16 % (PicoRV32) to −40 % (I2C);
- −42 to −45 % hold buffers;
- SS fmax −6 %.

---

## 10. Study H: I2C two-level tree under a 16-flop gate fan-out

**Setting:** DC with `set_clock_gating_style -max_fanout 16` (or any flow with this limit); cg_rtl row1.

**Status:** *estimate*, not implemented.

### 10.1 What the limit changes

A group larger than the limit is replicated: n flops become ⌈n/16⌉ ICGs with the same enable, all on the free-running clock in a one-level tree.

| Group | Flops | ICGs without limit | ICGs at fan-out 16 |
|---|---:|---:|---:|
| G_TIM | 272 | 1 | 17 |
| G_MISC | 71 | 1 | 5 |
| G_TGT | 50 | 1 | 4 |
| G_EVT | 35 | 1 | 3 |
| ctrl W | 36 | 1 | 3 |
| STATUS | 29 | 1 | 2 |
| ctrl B, tgt B, tgt C, ctrl A, bus_mon T | 31, 32, 19, 17, 25 | 5 | 10 |
| 11 groups ≤ 16 | | 11 | 11 |
| FIFO rows + pointers | | 68 | 68 |
| **Total** | 1 427 | **90** | **123** |

**Consequences:**
- The limit adds 33 free-running gates (≈ +110 µW).
- Merging above 16 flops loses its point: G_TIM pays 192 hold muxes and still ends behind 17 gates.

The answer is a second level.

### 10.2 Grouping rules with a fan-out limit F

1. **Leaf = one natural register or field, ≤ F flops, with its own write condition.** Do not merge different enables to fill a gate.
2. **Merge only what changes together and is ≤ F.** Gather flags below the tool threshold instead of gating 1 bit.
3. **Parent = a rare condition implied by every child**, worth it when k · (1 − d_p) > 1 + b. For a parent needed only while the IP is active, the condition becomes: idle fraction f > 1 / (k · a), with a the fraction of active cycles in which the parent is not needed.
4. **A parent has ≤ F children.** Use side-by-side parents, not a grandparent.
5. **Keep on the root:** high-duty groups, the wake-up path (Q-Channel, synchronisers), groups with no natural parent.
6. **Write the full condition in every leaf enable** and one named net for the parent enable. DC `-num_stages 2` can then find the parent (check with `report_clock_gating -multi_stage`); with Yosys, instantiate it.
7. **At most 2 levels inside the IP, plus the SoC clock stop.** Use CTS without latency balancing (Study G).
8. **Parent enables early and simple:** registered conditions or shallow decodes.

### 10.3 Proposed tree

![I2C level-1 block gates](../clock_depth_study/i2c_l1_gates.png)

| Parent (level 1) | Enable | Children (≤ 16 flops each) | k | Duty: idle / transfer / whole TB |
|---|---|---|---:|---|
| P_CFG_FS | APB write to F/S timing, FILTER, BUSIDLE, or `tim_upd` | 8 F/S fields, FILTER, BUSIDLE, `r_wd_fs` (2) | 12 | 0 / ≈ 0 / ≈ 0 |
| P_CFG_HS | APB write to Hs timing, CTRL, DMA, target address, or `tim_upd` | 7 Hs fields, `r_wd_hs` (2), G_CTRL, G_DMA, tgt C (2) | 13 | 0 / ≈ 0 / ≈ 0 |
| P_MISC | APB write to MISC, TGT | G_MISC (5), G_TGT (4) | 9 | 0 / ≈ 0 / ≈ 0 |
| P_EVT | `evt_en_g \| status / out / irq change` | G_EVT (3), STATUS (2), OUT, IRQ | 7 | 0.05 % / ≈ 2 % / ≈ 1 % |
| P_CTRL | controller busy | ctrl A (2), ctrl B (2) | 4 | 0 / 94–100 % / ≈ 57 % |
| P_TGT | target addressed | tgt A (1), tgt B (2) | 3 | 0 / ≈ 11 % / ≈ 4 % |
| P_FIFO × 4 | push (`wr_en`) | 16 row gates each | 16 | 0 / push rate / ≪ 1 % |
| root leaves | | bus_mon I (47 % in idle), S, T (2), filters (2), DMA D, Q-Channel, 4 FIFO pointer groups | | |
| root flops | | 6 synchronisers | | |

**Notes on the proposal:**
- **Configuration parents.** `wr_merge` is removed, so each field is a leaf. Most of the 281 hold muxes go (≈ −3 100 µm²).
- **P_CTRL** pays off when the controller is idle more than ≈ 20 % of the time: 4 · (1 − 0.94 · (1 − f)) > 1.
- **P_TGT** is marginal.

**Expected effect** (`en_idle`, *estimate*, balancing on):

| | row1 (measured) | 1 level at fan-out 16 | 2 levels at fan-out 16 |
|---|---:|---:|---:|
| Free-running sinks | 96 | 129 | 27 (9 parents + 12 root leaves + 6 flops) |
| Gates | 90 | 123 | ≈ 9 + 120 |
| Clock power in idle | 582 µW | ≈ 690 µW | ≈ 350 µW |
| Hold muxes in `u_regs` | 281 | 281 | ≈ 0–90 |

**With balancing off as well,** the tree term falls further (row1: −234 µW measured): one change removes sinks, the other removes padding.

**A run must check:**
- the setup of the parent enables;
- hold on input paths;
- the real duty of P_CTRL and P_EVT on `tb_real`.

---

## 11. Cost model of a gated clock network

Fitted on the routed I2C builds (Normal and row0, checked on row1 within 5 %) and consistent with PicoRV32. Values are at 50 MHz, sky130hd TT; scale with f · C · V².

| Element | Cost per cycle in which it is clocked |
|---|---:|
| Fixed trunk of the root tree | ≈ 266 µW (I2C) |
| Flop clock pin, internal | ≈ 2.43 µW |
| ICG cell (CLK pin + latch, open or closed) | ≈ 1.33 µW |
| Root-tree share per free-running sink | ≈ 2.0 µW |
| **One free-running ICG** (cell + tree share) | **≈ 3.35 µW** |
| **One ungated flop** (pin + tree share) | **≈ 4.45 µW** |
| One delay buffer on the free-running tree | ≈ 4–6 µW (PicoRV32: 196 µW / 48, 242 µW / 40) |
| Anything behind a gate of duty d | d × the above |

```
P_clock ≈ 266 + 3.35 · N_ICG,free + 4.45 · N_FF,ungated + P_delay + Σ_g d_g · P_g      [µW]
```

| Check (I2C clock power, CTS + ICG + FF) | Measured | Model |
|---|---:|---:|
| Normal | 1663 | 1663 (fit) |
| row0 | 410 | 410 (fit) |
| row1 | 582 | 611 (+5 %) |

**Consequences:**
- A free-running gate costs about as much as an ungated flop pin plus its tree share, so a gate must stop several flops or other gates.
- Delay buffers on the free-running tree are pure cost.
- Behind a closed gate, almost anything is free, including fine leaf gates and the wire they need.

---

## 12. Design method

### 12.1 Principles

1. **In a low-speed control IP, dynamic power is clock power** (97.5 % in Normal I2C). Fix the clock network before anything else.
2. **The tool gates only what the RTL states.** One gate per distinct hold condition; no enable is created for a register written every cycle. Tool options (`-num_stages`, root gating, thresholds) act only on existing enables.
3. **Minimise what toggles every cycle:**
   - ungated flops (≈ 4.45 µW each);
   - free-running ICG clock pins (≈ 3.35 µW each);
   - delay buffers on the free-running tree (≈ 4–6 µW each).
4. **Behind the gates, make every clock edge useful:** efficiency, i.e. flops changed / flops clocked, close to 100 %.
5. **Let the SoC stop the clock** while the IP waits. It is the largest single step in real use.
6. **Design the gating tree and the CTS setting together.** CTS latency balancing decides whether gating levels pay off.

### 12.2 Criteria (50 MHz, sky130hd; scale with f · C · V²)

**(a) Gate a group of n flops of duty d:**

```
n · 4.45 · (1 − d) > 3.35     ⇔     n · (1 − d) > 0.75
```

Every register should have an exact load enable. Do not gate a single bit alone; gather flags that change on the same event.

**(b) Merge two groups:**

```
2.43 · Σ_i n_i · Δd_i  <  3.35
```

Δd_i = the extra fraction of cycles in which group i is clocked only because of the merge.
- Merge registers that change together or almost never.
- Isolate counters and fast registers.
- Never merge beyond the gate fan-out limit.

**(c) Parent over k children** (child enable ⇒ parent enable):

```
k · (1 − d_p) > 1 + b
```

- d_p is measured over the mission profile.
- b is the delay-buffer cost in gate units: large with balancing on (cg2: +39 delay buffers for one gate), ≈ 0 with balancing off.

**(d) Block or core gate, open while active, closed while idle (idle fraction f):**

```
k · f > 1 + b
```

Measured break-even for PicoRV32: f ≈ 13 % with balancing on, **0 with balancing off**. A low-speed peripheral has f ≈ 0.9–0.99.

**(e) Depth:**
- Each level is a parent decision and adds ≈ 0.6–0.8 ns of skew or padding.
- Prefer side-by-side parents to chains: 5 levels cost 222 delay / 425 hold buffers, against 98 / 255 at 3.
- **Default: SoC clock stop + block level + leaf level.** Add a third level only for a large array behind a rare write (register file: k = 36, d ≈ 0.1).
- With balancing off, deeper trees pay in power (PicoRV32: 3 levels −6.6 % vs 1) at a cost in timing (SS setup −2.47 vs −0.65 ns).

### 12.3 RTL coding rules

**A. Clock-gating structure:**

| # | Rule | Measured effect |
|---|---|---|
| 1 | **Every register has a load enable; nothing is reassigned every cycle.** Look for `q <= f(...)` with no condition, `else q <= 0` every cycle, unconditional set/clear equations, edge-detect delays, registered outputs and debug buses. | 208 → 6 ungated flops; 85 % of the I2C clock saving |
| 2 | **FSMs have an explicit change enable.** A two-process FSM hides the hold inside the `case`. Compute `state_chg` / `state_new` and update the state with the data that changes on the same events. | 15 FSM flops ungated in Normal |
| 3 | **One `always_ff` block per group, one enable per block; next values computed outside with AND/OR selects.** Any `if (x) r <= v;` or `c ? d : r` returning the register's own value is a separate enable. | byte lanes: 34 gates of 8 → 1 gate |
| 4 | **Group by update events and rate** (criteria (a), (b)). Keep every group ≥ the tool threshold; gather small flags. | 22 groups at the model optimum |
| 5 | **Make every enable exact, and prove it:** `assert property (!en |-> nxt == q)` per group, in every regression. | efficiency 96 % vs 34 % |
| 6 | **Choose storage gating from its write rate:** one gate per array for rare writes; per row only when writes are frequent (break-even ≈ one write per row width in cycles). | row0 vs row1: −28 % |
| 7 | **Synchronous reset is part of the enable** (`if (en \|\| !rst) q <= rst ? d : 0`); **no `'bx` defaults**; **do not share an enable mux** with combinational logic. | PicoRV32: 548 → 41 root flops |
| 8 | **Split wide counters into chunks with their own gates, side by side.** | `count_cycle[63:16]` ≈ 0 % duty |

**B. Activity of what stays clocked:**

| # | Rule | Measured effect |
|---|---|---|
| 9 | **Mirror registers load only on change:** `if (nxt != q) q <= nxt;` (outputs, status, debug, IRQ). | 38 bits in cg_rtl clock almost never |
| 10 | **Counters and timers stop when unobserved:** past the last threshold, after a timeout fired, while the FSM waits. Filters idle when input = filtered level. | bus monitor 91 % → 7.6 % duty |
| 11 | **Narrow enables to the cycles where the value is used** (load operands on start, not while waiting). | PicoRV32 multiplier 100 % → 0–31 % |
| 12 | **Synchronise only truly asynchronous inputs.** | 6 irreducible ungated flops |

**C. Architecture:**

| # | Rule | Measured effect |
|---|---|---|
| 13 | **Upper gates through one technology-independent wrapper** (§6.3), only where criterion (c)/(d) holds. Leaves stay inferred. | core gate −40 % in sleep; register-file gate −6 % active |
| 14 | **Support a SoC clock stop** (Q-Channel / LPI): exact quiescence detection, `QACTIVE` without PCLK, wake on bus START. | −73 to −76 % |
| 15 | **Reduce data-path toggling last:** operand isolation, shared comparators, low-toggle FSM encodings. | logic is 1–3 % of power |
| 16 | **Power gating only where leakage matters.** | +21 to +36 % here |

### 12.4 Procedure for a new low-speed IP

| Step | Action | Check |
|---|---|---|
| 0 | **SoC clock stop** for the whole IP (level 0) | use case with the clock stopped between activities |
| 1 | **Leaf RTL coding**, rules 1–12 | after synthesis: ungated flops = synchronisers. After simulation: efficiency ≈ 100 %. |
| 2 | **Leaf grouping** by update event, each group ≤ the gate fan-out limit, criteria (a), (b) | no 1-bit gates; no gate replication |
| 3 | **Block gates** where many leaves share a rare superset condition (configuration write, FIFO push, controller / target busy, core active), criteria (c), (d), ≤ F children per parent, side by side. RTL wrapper, or a named shared enable term for DC `-num_stages`. | free-running sinks (I2C proposal: 96 → 27) |
| 4 | **Depth:** stop at two levels unless (c) holds for a third | delay and hold buffers after CTS |
| 5 | **CTS:** no balancing across gating levels, or a relaxed target, when the §9.5 conditions hold; no dummy loads; small clock buffers | delay buffers ≈ 0; setup at SS ≥ gating spread + margin; hold at FF met |
| 6 | **Verify and measure:** one assertion per gate; lockstep or equivalence with the reference; post-route power with real activity on a mission profile | synthesis-level / vectorless power misses the tree and the duties |

### 12.5 Rules for parent enables

- **Every child enable implies the parent enable.** Keep the full condition in the child, so the function does not depend on the parent.
- **Make the parent enable early:** registered, or a shallow decode (FSM state, APB address decode, FIFO flag). The parent ICG is near the root, and with balancing off it clocks before the flops that compute its enable.
- **A parent must be closed for long stretches.** Its value is (1 − d_p) over the mission profile, not over a functional test.

### 12.6 Review checklist

| # | Question | How to check |
|---|---|---|
| 1 | Any register assigned every cycle, other than synchronisers? | ungated-flop count after synthesis (`cg_stats.tcl`, `synth_cg_audit.py`) |
| 2 | Does every enable have an assertion `!en \|-> nxt == q`? | simulation with `+define+CG_CHECK` |
| 3 | Does the ICG count match the planned groups? | synthesis statistics (`dlclkp`) |
| 4 | Any group below the threshold, or split by a hold branch? | more ICGs than planned; `DFFE` left as mux |
| 5 | Any counter running while unobserved? | VCD: GCLK toggling in idle phases (`icg_duty.py`) |
| 6 | Mirror registers self-gated? | review |
| 7 | Can the SoC stop the clock? | testbench phase with the clock stopped |
| 8 | Shared bus inputs isolated? | "bus busy for another slave" phase |
| 9 | Measured on a realistic mission profile? | `tb_real`-style stimulus |
| 10 | Delay buffers on the free-running tree after CTS? | `clock_tree.py`, `delaybuf_topo.py` |
| 11 | Setup at SS covers the gating spread; hold at FF met? | `gating_check_slack.tcl` |

### 12.7 Tool options and what they do

| Option | Effect |
|---|---|
| Synthesis clock gating (`INFER_CLKGATES`, `compile_ultra -gate_clock`) | Required. Without it, RTL enables are only muxes. |
| `min_net_size` / `minimum_bitwidth` | Matters only at the edge. Good RTL has few small groups; keep the threshold ≤ 4 or enlarge small groups. |
| DC `-max_fanout N` | Splits larger groups into replicated gates on the same enable. Set N above the largest group, or add a parent level (Study H). |
| DC `-num_stages` | Adds parents over shared enable terms; does not create or narrow enables. |
| CTS dummy loads | Remove (`-dont_use_dummy_load`): −27 % on LP_I2C. |
| CTS latency balancing | Off or relaxed for low-speed IPs (Study G). |
| ABC area mode, OpenROAD power recovery | Act on logic, already small. |

### 12.8 Best measured configurations

| | I2C | PicoRV32 |
|---|---|---|
| RTL | cg_rtl (exact enables, groups by update event) | cg (exact enables + core gate + register-file gate) |
| Gating levels | 1 (tool) | 3 |
| CTS | balancing off | balancing off |
| Result vs reference | row1nb: 21 % of Normal in idle, 24 % in transfer | 34 % over the program, 8.7 % in sleep |
| Cost | +3.5 % area vs Normal; I2C IO path 4 ps negative (§14) | +0.4 % area; reg-to-reg fmax at SS 79 → 66 MHz |
| Lower-risk alternative | row1 or row0 with balancing on | cgnc_nb: 36 % of upstream, SS fmax 79 MHz |
| Not run yet | two-level tree of §10 (≈ 350 µW idle with balancing on, *estimate*) | partial balancing |

---

## 13. Published work

| Work | Contribution | Used in |
|---|---|---|
| M. Donno, A. Ivaldi, L. Benini, E. Macii, *Clock-tree power optimization based on RTL clock-gating*, DAC 2003 ([PDF](https://websrv.cecs.uci.edu/~papers/compendium94-03/papers/2003/dac03/pdffiles/36_1.pdf)) | RTL gating conditions drive clock-tree construction; up to 75 % more clock-tree saving than gating at module inputs; uncontrolled gating can increase clock power | gating structure decided at RTL (§12.4 steps 1–3) |
| M. Donno, E. Macii, L. Mazzoni, *Power-aware clock tree planning* (LPClock), ISPD 2004 ([PDF](https://cs.york.ac.uk/rts/docs/SIGDA-Compendium-1994-2004/papers/2004/ispd04/pdffiles/p138.pdf)) | gating conditions from observability don't-cares | rule 10: stop unobserved counters |
| J. Oh, M. Pedram, *Gated clock routing for low-power microprocessor design*, IEEE TCAD 20(6), 2001 ([PDF](https://coldflux.usc.edu/~massoud/Papers/gcr-journal.pdf)) | gates at internal tree nodes from module activity; cost of the gate-control network | block gates; k ≫ 1 |
| A. H. Farrahi et al., *Activity-driven clock design*, IEEE TCAD 2001 ([record](https://research.ibm.com/publications/activity-driven-clock-design)); W.-C. Chen, S.-M. Kang, ISLPED 2002 ([PDF](https://www.cecs.uci.edu/~papers/compendium94-03/papers/2002/islped02/pdffiles/p4_6.pdf)) | sinks with similar activity share sub-trees | grouping by update event |
| S. Wimer, I. Koren, *The optimal fan-out of clock network for power minimization by adaptive gating*, IEEE TVLSI 20(10), 2012 ([PDF](https://www.eng.biu.ac.il/~wimers/files/journals/18-Adaptive-Clock-Gating.pdf)) | gater fan-out maximising net saving from toggle probabilities | criteria (a), (b) |
| S. Wimer, I. Koren, *Design flow for flip-flop grouping in data-driven clock gating*, IEEE TVLSI 22(4), 2014 ([PDF](https://www.eng.biu.ac.il/~wimers/files/journals/20-Optimal-FF-Grouping.pdf)); S. Wimer, NP-hardness of FF grouping ([PDF](https://www.eng.biu.ac.il/~wimers/files/journals/21-NP-hardness-FF-Grouping.pdf)) | XOR (D ≠ Q) gating; grouping by toggle correlation and placement; NP-hard | rule 9 (`if (nxt != q)`); designer knowledge beats generic grouping |
| R. Fraer, G. Kamhi, M. K. Mhameed, *A new paradigm for synthesis and propagation of clock gating conditions*, DAC 2008 ([DOI](https://www.doi.org/10.1145/1391469.1391638)) | stability / observability conditions propagated through the design; 14–55 % of clock power | deriving exact enables |
| H. Li, S. Bhunia, Y. Chen, T. N. Vijaykumar, K. Roy, *Deterministic clock gating*, HPCA 2003 | enables known a cycle early from pipeline state | early parent enables (§12.5) |
| J. P. Fishburn, *Clock skew optimization*, IEEE Trans. Computers 39(7), 1990 | skew per launch/capture pair as a timing resource | §9.4 item 4 |
| Skew-bounded clock-tree resynthesis, UT Austin ([PDF](https://www.cerc.utexas.edu/utda/publications/C172.pdf)) | relaxing the skew bound reduces clock capacitance | §9.5 |
| Multiple-mesh clock network with module-level gating, Springer 2015 ([link](https://link.springer.com/chapter/10.1007/978-3-319-25279-7_3)) | module-level gating −16.2 % clock power at a larger skew | block gates trade skew for power |
| US 8 434 047 *Multi-level clock gating circuitry transformation* ([link](https://patents.google.com/patent/US8434047B1/en)); US 7 882 461 *Method for optimized automatic clock gating*; US 9 823 688 *Level balanced clock tree* | factor shared enable sub-functions into upstream gates; balance gate levels per path | what `-num_stages` automates; level balancing is what costs power in Study G |
| SNUG 2000, RTL clock gating of a microcontroller peripheral ([PDF](https://eng.auburn.edu/~agrawvd/COURSE/E6270_Fall07/PROJECT/LUO/snug2000.pdf)); Siemens / AMD clock-gating efficiency ([link](https://resources.sw.siemens.com/en-US/white-paper-overview-of-automatic-sequential-clock-gating)); [SemiEngineering](https://semiengineering.com/utilizing-clock-gating-efficiency-to-reduce-power-in-rtl-designs) | groups sharing an enable term; gating *efficiency* rather than "% of flops gated" as the metric (≈ 20 % dynamic power on a tuned AMD core) | §3.6, §12.4 step 6 |
| Arm AMBA Low Power Interface (Q-Channel, P-Channel), IHI 0068 ([PDF](https://documentation-service.arm.com/static/5f915e69f86e16515cdc3b3e)) | standard clock-quiescence handshake | rule 14 |

**What the literature gives.** Tool-side algorithms: grouping, activity-driven tree construction, condition propagation, useful skew.

**What was not found:**
- RTL coding rules for a flow that gates only one level;
- a quantification of what CTS latency balancing costs in a multi-level gated tree. In this study it is the largest item left after RTL coding: 17–21 % of total power.

Bibliographic data and abstracts were checked; the full texts were not reviewed.

---

## 14. Limits and open items

**Measurement conditions:**
- one library (sky130hd);
- one frequency (50 MHz, plus some 100 MHz I2C builds not compared here);
- power at TT only;
- corner timing used the TT SPEF with SS / FF libraries and no OCV derate;
- open-source tools (Yosys, TritonCTS, OpenSTA).

**Design Compiler.** The DC numbers are the user's post-synthesis runs. The DC root-gating and multi-stage figures here are estimates from the post-route data.

**Balancing off:**
- One build per IP and depth was measured.
- The I2C combinational IO path PADDR → PRDATA ends 4 ps negative at TT with balancing off, and is negative at SS in both I2C builds. It is an artefact of the stand-alone SDC (input delay 8 ns, clock delay 0), not of the clock tree.

**Not implemented:**
- the I2C two-level tree of Study H;
- the FIFO-push parent of Study D;
- partial CTS balancing.

**Mission profiles.**
- The PicoRV32 program sleeps only 13.6 % of the time; real low-speed IPs idle longer, which favours upper gates and balancing-off further.
- The I2C `tb_real` profile is synthetic: sensor hub, SMBus target, EEPROM via DMA, standby.

---

## 15. Files, reproduction and tool notes

### 15.1 Source notes and data

| Path | Content |
|---|---|
| `Clock_Gating_Study.md` | this document |
| `Clock_Gating.md` | shorter earlier version, superseded by this document |
| `rtl_power_guidelines.md` | RTL rules (Vietnamese) |
| `latency_balancing.svg/.png`, `scripts/draw_latency_balancing.py` | figure of §9 |
| `scripts/clock_latency_levels.tcl` → `results/clock_latency_levels.txt` | latency by gating level |
| `scripts/gating_check_slack.tcl` → `results/slack_by_class.txt`, `results/slack_by_class_corners.txt` | worst slack by path class, TT / SS / FF |
| `results/power/` | I2C `tb_real` power per build (Normal, cg_rtl row0/row1, LP f50, LP pg50) |
| `scripts/logic_attr/` → `results/logic_attr_sdf.md`, `results/logic_attr_zd.md` | §3.3.1, logic power of Normal vs cg_rtl row1 by RTL cause. `logic_sim.sh <dir> [sdf\|zd]` (Questa, Git Bash; VCD 0.7–13 GB per build), `logic_power.sh <dir>` (OpenSTA, WSL: `logic_inst_power.tcl` per phase, `logic_pin_activity.tcl` for uc1), `logic_attr.py <dir> [label] > report.md` (fan-in cone grouping from `6_final_pwr.v`) |
| `../cg_vs_normal_power/` | Study A, B, D: `SUMMARY.md`, `README.md` (method), `NETLIST_STRUCTURE.md`, `GROUPING.md`, `CLOCK_NETWORK.md`, `GATING_TREE.md`, `ROOT_GATED_NORMAL.md`, `data/`, `scripts/` (`clock_structure.py`, `icg_duty.py`, `synth_cg_audit.py`, `group_activity.py`), `experiments/multilevel_yosys/` |
| `../LP_I2C/pd/README.md` | Study C |
| `../picorv32_cg/` | Study E, F: `README.md`, `rtl/{cg,cgnc,cg2}`, `scripts/make_variants.py`, `pd/sky130hd/config_{cg,cgnc,cgnc_nb,cg2,cg_nb}.mk`, `pd/scripts/run_queue.sh`, `sim/run_build_power.sh`, `data/cmp_power_depth.md`, `data/cmp_pd_depth.md`, `data/clock_power_<build>.txt`, `data/cg_iter1/` |
| `../clock_depth_study/` | Study F, G, H: `README.md`, `I2C_TWO_LEVEL_FANOUT16.md`, `i2c_l1_gates.png`, `data/clock_power_i2c*.{md,log}`, `data/clock_power_picorv32.md`, `data/clock_tree_i2c_*.md`, `pd/config_i2c_row1_nb.mk`, `pd/results/row1nb/`, `scripts/clock_power_win.tcl`, `delaybuf_topo.py` |

### 15.2 Reproduction (outline)

1. **PD:** ORFS in WSL, `FLOW_VARIANT=<build>` with the configs above. Run data under `~/pd_runs` (WSL `/tmp` is wiped).
2. **Gate-level simulation:** Questa on Windows, SDF from OpenSTA, VCD of all cell ports (`vcd add -r -ports`).
3. **Power:** OpenSTA `sta::instance_power` per window; clock groups from `clock_groups.py`; windowed clock power from `clock_power_win.tcl`.
4. **Timing by class:** `gating_check_slack.tcl` with `LIB=` for the SS / FF corners.

### 15.3 Tool behaviour that matters

| Tool | Behaviour |
|---|---|
| Yosys `clockgate` | one level only; does not gate `if (!rst) … else if (en) …` (sync reset over enable, `$sdffe`) nor registers with a `'bx` default; shared enable muxes are not taken as flop enables |
| TritonCTS | balances latency across all gating levels by default; `-delay_buffer_derate 0` does not stop it, `-no_insertion_delay` does |
| TritonCTS | default dummy loads (`clkload*` up to `clkbuf_16`) dominate clock power; use `-dont_use_dummy_load` |
| OpenROAD hierarchical flow | hierarchical `6_final.v` and SPEF disagree on net names: use the flat flow for power |
| ORFS `6_final.v` | drops antenna diodes that the SPEF keeps: write a netlist keeping them for SPEF-consistent power |
| OpenSTA | takes clock-net activity from the SDC period, not the VCD: a window with the clock stopped must be analysed with the effective period |
| OpenSTA | `read_vcd` annotates cell pins only: dump all cell ports |
| OpenSTA 3.1.0 | `report_power -highest_power_instances` fails (use `sta::instance_power`); `get_property <pin> arrival_max_rise` crashes unless timing is updated first (`report_wns` before it) |
| Hold fixing | most hold buffers land on input ports when the input minimum delay is 0 against a propagated clock |

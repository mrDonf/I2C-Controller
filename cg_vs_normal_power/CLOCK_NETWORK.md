# Why the clock network of cg_rtl consumes less power

This note explains, from the routed netlists, the SPEF and the simulated activity, why the clock network of `cg_rtl` costs about a third of the clock network of Normal.

**Comparison basis:** cg_rtl with `FIFO_ROW_EN = 1`, whose FIFO clocking is the same as Normal's (`SUMMARY.md` §2.3). Outside the FIFO, row0 and row1 are identical, so every statement about the non-FIFO logic holds for both.

**Sources:**

| Data | File | Script |
|---|---|---|
| Clock structure | `data/clock_structure.md` | `scripts/clock_structure.py` |
| Per-ICG enable duty | `data/icg_duty_*.md` | `scripts/icg_duty.py` |
| Power | `data/tb_power_compare.md` (phase `en_idle` unless stated) | |

## 1. How a simulation-based power analysis sees a clock network

OpenSTA computes, for every cell and every net of the routed design:

```
P = P_internal + P_switching + P_leakage

P_switching(net)  = ½ · C_net · V² · TR(net)              C_net = wire (SPEF) + input pins (Liberty)
P_internal(cell)  = Σ_pins E_int(slew, load) · TR(pin)     E_int from the Liberty internal-power tables
```

**Toggle rate TR.** TR is the number of transitions per second of each pin, taken from the VCD.
- A free-running clock net has 2 transitions per cycle: TR = 2·f = 10⁸ /s at 50 MHz.
- A net behind a clock gate toggles only in the cycles where the simulation opened the gate: TR = 2·f·d, with d the enable duty of that gate.

**Two consequences:**

1. The clock network splits into a part that toggles every cycle (**free-running**: root, buffers in front of the gates, gate clock pins, clock pins of ungated flip-flops) and a part that toggles with duty d (**gated**):

   ```
   P_clock = P_free + Σ_groups d_g · P_g
   ```

2. A flip-flop or an ICG on the free-running part dissipates on **every** clock edge, whatever its data does:
   - **Flip-flop:** the internal clock buffers and the master/slave latches switch on each CLK edge even when D = Q. The internal energy of the CLK pin does not depend on D.
   - **ICG** (`dlclkp_1`, a latch + AND): its CLK pin drives the latch and the AND gate on every edge, even while the gate is closed.

   Only a simulation with real activity distinguishes "clocked every cycle" from "clocked when needed". A vectorless analysis cannot, because it assumes default enable activity.

## 2. Structure of the two clock networks

![Clock-network structure](clock_network.png)

| | Normal | cg_rtl (row1) | cg_rtl (row0) |
|---|---:|---:|---:|
| Free-running clock buffers | 96 | **55** | 48 |
| Clock gates, FIFO (rows + pointers) | 72 | 68 | 8 |
| Clock gates, rest of the IP | 64 | **22** | 22 |
| Flip-flops behind those 22 / 64 gates (median per gate) | 533 (8) | 725 (17) | 725 (17) |
| **Ungated flip-flops** (clocked every cycle) | **208** | **6** | 6 |
| **Free-running sinks** (gates + ungated flip-flops) | **344** | **96** | 36 |
| Free-running wire capacitance (SPEF) | 1.60 pF | 0.76 pF | 0.65 pF |
| Free-running pin capacitance (Liberty) | 1.31 pF | 0.58 pF | 0.30 pF |
| **Capacitance switched every cycle** | **2.91 pF** | **1.34 pF** | 0.96 pF |
| Its switching power C·V²·f (1.8 V, 50 MHz) | 472 µW | 217 µW | 155 µW |
| Wire capacitance **behind** the gates | 4.16 pF | 5.03 pF | 3.47 pF |

**Pin capacitances** (Liberty, TT): a flip-flop clock pin is 1.79 fF. An ICG clock pin is 4.15 fF, 2.3× a flip-flop, so a gate in front of a group of 2 flip-flops loads the free-running tree more than the 2 flip-flops would.

**Capacitance moves behind the gates.** cg_rtl row1 has *more* clock wire behind its gates than Normal (5.03 vs 4.16 pF): its groups are larger and spread over more of the die. But that wire switches only when a group is enabled. The saving does not come from less clock wire overall. It comes from **moving capacitance from the free-running side to the gated side**.

## 3. Measured activity of the gated groups

Duty is the fraction of PCLK cycles in which a gate is open. It is measured from the GCLK edges of every ICG in the `tb_power` VCD (`scripts/icg_duty.py`) and weighted by the number of flip-flops behind each gate.

| | Normal | cg_rtl |
|---|---:|---:|
| Flip-flops behind gates, mean duty, whole testbench | 5.1 % | 1.1 % |
| …in `en_idle` | 3.7 % | 0.53 % |
| …in `ctrl_wr_fm` (controller transfer) | 5.7 % | 1.5 % |
| Ungated flip-flops (duty 100 %) | 208 | 6 |
| **Flip-flops clocked per cycle, on average** (whole TB) | **≈ 272** | **≈ 22** |

Two findings:
- In cg_rtl, the gated part is almost idle: P_clock ≈ P_free. What matters is the **size of the free-running part**.
- In Normal, even gating that exists is partly ineffective. The bus-monitor counters (44 flip-flops) are gated but **enabled 91 % of the time**, because they count forever. The DMA group (6 flip-flops) is enabled 93 % of the time. In cg_rtl, the same counters stop once past their last threshold: bus monitor 7.6 %, DMA 0.1 %.

## 4. What one free-running sink costs

The three builds give a simple linear model of clock power. It is fitted on Normal and cg_rtl row0, then checked on row1 (`en_idle`, 50 MHz):

| Term | Value | Basis |
|---|---:|---|
| Fixed trunk of the tree | ≈ 266 µW | CTS power vs number of free-running sinks: (959.9 − 339.1) µW / (344 − 36) sinks |
| Tree per free-running sink | ≈ 2.0 µW | same fit |
| ICG cell (CLK pin + latch, even when closed) | ≈ 1.33 µW | ICG power / ICG count: 180.8/136, 39.8/30, 116.8/90, the same in all three builds |
| Ungated flip-flop (clock pin + internal) | ≈ 2.43 µW | (522.5 − 31.1) µW / (208 − 6) flip-flops |
| Gated flip-flops at ≈ 0.5 % duty | ≈ 16 µW | remainder |

```
P_clock ≈ 266 µW + 3.35 µW · N_ICG + 4.45 µW · N_FF,ungated + P_gated
```

| Clock power (CTS + ICG + FF), µW | Measured | Model |
|---|---:|---:|
| Normal | 1663 | 1663 (fit) |
| cg_rtl row0 | 410 | 410 (fit) |
| cg_rtl row1 | **582** | **611 (+5 %, independent check)** |

Put differently, at 50 MHz:
- **every ungated flip-flop costs ≈ 4.5 µW**;
- **every leaf clock gate costs ≈ 3.3 µW**, whatever its group does.

## 5. Where the saving comes from (Normal → cg_rtl row1)

| Change | Count | Model saving | Share |
|---|---:|---:|---:|
| Ungated flip-flops removed (every register given an enable) | 208 → 6 | ≈ 899 µW | 85 % |
| Fewer, larger groups outside the FIFO | 64 → 22 gates | ≈ 141 µW | 13 % |
| FIFO pointers merged into one group | 72 → 68 gates | ≈ 13 µW | 1 % |
| **Model total** | | **≈ 1053 µW** | |
| **Measured** (1663 − 582) | | **1081 µW** | |

Physically, the capacitance switched every cycle falls from 2.91 to 1.34 pF (−54 %):
- **Wire 1.60 → 0.76 pF:** 96 → 55 buffers, fewer branches to reach scattered sinks.
- **Pins 1.31 → 0.58 pF:** 208 flip-flop clock pins and 42 gate clock pins removed from the free-running net.

The rest of the saving is internal power of the removed buffers, gates and flip-flops.

### Why Normal has 208 ungated flip-flops

| Cause in the Normal RTL | Flip-flops | Example | cg_rtl |
|---|---:|---|---|
| Value recomputed every cycle | 67 | `r_wd_fs` / `r_wd_hs` (watchdog limits, 36 bits) recomputed from the timing registers; `r_intr_stat <= ((r_intr_stat & ~w1c) \| set) & MASK;` written unconditionally | recomputed only after a timing write (`tim_upd`); events in one group with `evt_en_g` |
| FSM state and small control flags | 67 | two-process FSM `r_state <= state_nxt;` (the hold is hidden inside the `case`); 1–3-bit flags with their own conditions | FSM and its data in one group with an explicit `en_b`; flags grouped |
| Registered outputs and mirrors | 45 | `debug_intr_stat_o <= intr_stat;` every cycle; IRQ, pad output enables, Q-Channel outputs | load only when the value changes |
| Filter counters and edge-detect delays | 23 | `else if (!differ \|\| accept) r_cnt <= 0;` (writes 0 over 0 every cycle); `r_filt_d <= r_filt;` | enable only when the input differs from the filtered level, the counter is non-zero, or an edge is pending |
| Input synchronisers | 6 | 2-flop synchronisers | kept: the only 6 ungated flip-flops of cg_rtl |

### Why Normal's gated groups are small

The tool inserts one gate per distinct enable:
- **Configuration registers:** in Normal, every byte lane of every configuration register has its own enable. `u_regs` therefore gets 52 gates of 4–8 flip-flops. cg_rtl writes the same registers as three functional groups (timing 272, target 50, miscellaneous 71) and merges byte lanes with PSTRB selects (`wr_merge`): 7 gates in `u_regs`.
- **Per-register hold branches:** `if (x) r <= v;` inside a block creates a separate enable for `r` and splits the group (`GROUPING.md`).

## 6. Why synthesis-level or vectorless numbers understate this

| Effect | Pre-CTS / vectorless estimate | Post-route simulation |
|---|---|---|
| Free-running tree | Ideal clock: no buffers, no tree. The ≈ 2 µW per sink term (≈ 500 µW for Normal → row1) is invisible. | Real tree from CTS |
| Enable activity | Default toggle rate / probability on enables: gated groups look much more active than their real 0.5–1.5 % | Measured per gate |
| Nets created by synthesis and CTS (enable logic, gate outputs, clock buffers) | Absent from an RTL SAIF | Present in the VCD of the routed netlist |

This explains why Design Compiler shows cg_rtl at ≈ 60 % of Normal after synthesis, while the post-route, simulation-based ratio is 34 % (row1) or 25 % (row0).

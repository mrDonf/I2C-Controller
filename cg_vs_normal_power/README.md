# Power measurement of `apb_i2c`: Normal RTL vs `cg_rtl`

This folder documents how the power of two RTL versions of the `apb_i2c` IP was measured, and what was found.

| Build | RTL | Description |
|---|---|---|
| **Normal** | `Normal_I2C/*.sv` | Original RTL. The synthesis tool inserts clock gates (ICGs) wherever the code happens to have a load enable. |
| **cg_rtl** | `cg_rtl/rtl/*.sv` | Same ports, registers and cycle behaviour, re-coded so that the tool can gate the clock of few, large register groups with exact enables. The RTL instantiates no clock gate. Two variants, selected by the parameter `FIFO_ROW_EN`. **`FIFO_ROW_EN = 1` has the same FIFO clocking as Normal and is the like-for-like comparison**, since the FIFO storage becomes an SRAM in the product (`SUMMARY.md` §2.3). |

Both builds go through **the same synthesis settings, the same place-and-route recipe, the same testbenches and the same power scripts**. The RTL is the only difference.

| File | Content |
|---|---|
| `README.md` | Measurement flow, step by step: how to rerun it, required files, why the method is valid (this file) |
| `SUMMARY.md` | Builds compared (incl. `FIFO_ROW_EN`), results, Design Compiler cross-check, **conclusions and low-power RTL coding rules** |
| `CLOCK_NETWORK.md` | Technical explanation: why the clock network of cg_rtl consumes less power under simulation-based measurement |
| `GROUPING.md` | Analysis: the cg_rtl coding deliberately sets the 22 clock-gate groups, and why those boundaries minimise power |
| `flow.svg`, `flow.png` | Flow diagram |
| `power_analysis.svg`, `power_analysis.png` | Detail of stage 3: power analysis with OpenSTA |
| `clock_network.svg`, `clock_network.png` | Clock-network structure of Normal and cg_rtl |
| `data/` | Result tables: `tb_power_compare.md`, `tb_real_compare.md`, `tb_real_<build>.md`, `clock_structure.md`, `icg_duty_<build>.md`, `effective_period_check.md` |
| `scripts/` | `clock_structure.py` (netlist + SPEF), `icg_duty.py` (per-gate enable duty from a VCD), `draw_clock_network.py` |

## 1. Flow overview

![Power-measurement flow](flow.png)

| Stage | Tool / host | Input | Output |
|---|---|---|---|
| 1. Implementation | OpenROAD-flow-scripts (Yosys + OpenROAD), WSL | RTL, `config.mk`, SDC | Routed netlist, SPEF, SDC |
| 2. Simulation | QuestaSim 10.7c, Windows | Routed netlist, cell models, testbench | VCD of every cell pin, phase windows |
| 3. Power analysis | OpenSTA, WSL | Netlist, SPEF, SDC, Liberty, VCD, phase windows | Power per window and per cell class |
| Build comparison | Python scripts | Power tables of all builds | Time-weighted mean power, energy, class split |

**Conditions:**
- SkyWater sky130, library `sky130_fd_sc_hd`.
- PCLK 50 MHz.
- Power at corner TT, 25 °C, 1.8 V.

## 2. Stage 1: Implementation (WSL)

Both builds use the same `sky130hd/config.mk`. Only `RTL_DIR` and `DESIGN_NICKNAME` differ (`apb_i2c_nrm` / `apb_i2c_cgr`).

| Step | Setting |
|---|---|
| Synthesis | slang front end, `--no-implicit-memories` (FIFO storage as flip-flops), `FIFO_DEPTH 16` |
| Clock gating | `INFER_CLKGATES=1`, cell `sky130_fd_sc_hd__dlclkp_1`, `-min_net_size 4`. Yosys inserts one ICG per group of at least 4 flip-flops that share a clock and a load enable. |
| Constraints | Design SDC `LP_I2C/constraints/apb_i2c_lp.sdc` (identical ports in every build). `scripts/gen_sdc.sh` adds: period 20 ns, APB/DMA I/O delay = 40 % of the period, driving cell `buf_4`, 0.02 pF output load. |
| Floorplan / placement | Utilisation 40 %, one power domain |
| Clock-tree synthesis | `-sink_clustering_enable -repair_clock_nets -dont_use_dummy_load`, buffers `clkbuf_2/4/8` |
| Margins | Setup 0.20 ns, hold 0.05 ns, slew 25 %, cap 20 % |
| Finish | `final_checks.tcl` (ORFS hook `POST_FINAL_REPORT_TCL`) counts ICGs and flip-flops. It then calls `write_pwr_netlist.tcl`, which writes `6_final_pwr.v`: the final netlist without fill / decap / tap cells but **with** the antenna diodes, so that it matches `6_final.spef` exactly. |

```bash
# WSL
cd /mnt/c/DATA/Project/PD/Normal_I2C/pd
scripts/run_orfs.sh && scripts/sync_results.sh                 # -> results/f50/

cd /mnt/c/DATA/Project/PD/cg_rtl/pd
scripts/run_orfs.sh && scripts/sync_results.sh                 # FIFO_ROW_EN = 0 -> results/f50/
CONFIG=config_row1.mk FLOW_VARIANT=row1 scripts/run_orfs.sh && \
  FLOW_VARIANT=row1 scripts/sync_results.sh                    # FIFO_ROW_EN = 1 -> results/row1/
```

**Environment variables** of `run_orfs.sh`:
- `NCPU`: threads, default 8.
- `PERIOD`: clock period in ns.
- `IO_PCT`: I/O delay as a fraction of the period.
- `FLOW_VARIANT`, `CONFIG`.

One run takes about 15–20 min with 8 threads.

**Outputs used by the next stages** (in `<build>/pd/results/<variant>/results/`):
- `6_final_pwr.v`
- `6_final.spef`
- `6_final.sdc`

PD metrics are in `logs/6_report.json`.

## 3. Stage 2: Gate-level simulation in Questa (Windows)

### 3.1 What the simulation has to deliver

The power tool needs, for **every pin of every cell of the routed netlist**, how often it toggles and how long it is high, over a known time window. The simulation therefore runs the **routed netlist itself** (not the RTL) and records all cell pins in a VCD. It also writes `phases.txt`, which gives the start and end time of each measurement window.

### 3.2 Required files

| File | Source | Role |
|---|---|---|
| `6_final_pwr.v` | Stage 1 | DUT: the routed netlist, including clock-tree buffers, ICGs, resized and repair buffers. Module `apb_i2c`. |
| `primitives.v`, `sky130_fd_sc_hd.v` | sky130A PDK, `libs.ref/sky130_fd_sc_hd/verilog/` (copy in `power_tb/pdk/`) | Behavioural Verilog of every standard cell, plus the UDPs (flip-flop, latch and mux tables) the cells are built from. Without them the netlist cannot be simulated. |
| `tb_power.sv` or `tb_real.sv` | `power_tb/` | Stimulus, SoC models (Q-Channel clock controller, DMA controller, an extra I2C target), self-checks; writes `phases.txt` |
| `apb_bfm.sv` | `power_tb/common/` | APB master: CPU accesses to the DUT and to the partner |
| `LP_I2C/rtl/*.sv` (`lp_rtl.f`), top renamed to `apb_i2c_ref` | LP_I2C RTL | I2C partner `ref0` (controller + target) on the same bus. Not measured. The script creates the renamed top. |
| `run_sim.do` (or `<build>/pd/sim/questa_power.do`) | `power_tb/` | Compile, simulate, dump |

### 3.3 What the script does

```tcl
vlib work_gate
vlog -sv +incdir+$REF_RTL <LP RTL files> apb_i2c_ref.sv                 ;# partner ref0 (RTL)
vlog +define+FUNCTIONAL +define+UNIT_DELAY=#1 primitives.v sky130_fd_sc_hd.v
vlog -timescale 1ns/1ps 6_final_pwr.v                                    ;# DUT (gate level)
vlog -sv +define+TB_MHZ=50 apb_bfm.sv tb_real.sv                         ;# testbench
vopt tb_real -o tb_opt +acc=npr                                          ;# keep nets/ports visible
vsim -c -t ps tb_opt
vcd file tb_real.vcd
vcd add -r -ports /tb_real/dut/*                                         ;# every port of every cell instance
run -all ; vcd flush
```

| Setting | Why |
|---|---|
| `+define+FUNCTIONAL` | Uses the logic-only cell models. There is no SDF: power needs toggle counts, not delays. |
| `+define+UNIT_DELAY=#1` | Flip-flops and latches switch 1 ns after the clock edge; logic and clock tree are zero-delay. Every gated clock branch therefore rises at the same instant as the root (an ideally balanced tree, which is what CTS aims for), and no flip-flop samples data that changed in the same edge. |
| `vcd add -r -ports /<tb>/dut/*` | OpenSTA annotates activity on **cell pins**, so the VCD holds the ports of every cell instance under the DUT. Aliased pins share one VCD identifier, which keeps the file small. |
| `-t ps` | Window boundaries in `phases.txt` are in ps, matching the VCD time unit. |

### 3.4 Testbenches

Both testbenches apply bit-identical stimulus to any `apb_i2c` netlist, because all builds have the same ports and register map.

| | `tb_power` | `tb_real` |
|---|---|---|
| Purpose | One operating mode per window, for analysis | Mission profile of an I2C IP in an MCU-class SoC |
| Windows | 25 phases (idle, APB polling, controller write/read at Sm/Fm/Fm+, target, DMA, Q-Channel stop/wake) | 7 use cases + boot (table below) |
| Simulated time | 3.6 ms | 29 ms |
| Self-checks | 194 | 324 |

| `tb_real` use case | Duration | Activity |
|---|---:|---|
| uc1 sensor hub, PCLK running | 5 ms | DUT controller reads a 6-byte sample every 1 ms (Fm), interrupt-driven |
| uc2 sensor hub, Q-Channel | 5 ms | Same, SoC stops PCLK between samples |
| uc3 SMBus host target, PCLK running | 6 ms | DUT target: 2-byte command + 4-byte response every 2 ms (Sm), plus traffic to another device |
| uc4 SMBus host target, Q-Channel | 6 ms | Same, DUT asleep while idle, woken by START |
| uc5 EEPROM log | 5 ms | 8-byte page write by DMA, ACK polling during the 1 ms write cycle, DMA read-back (Fm+) |
| uc6 standby, PCLK running | 1 ms | Enabled, bus idle |
| uc7 standby, PCLK stopped | 1 ms | Enabled, bus idle, clock stopped by the SoC |

Common to both testbenches:
- The shared APB carries transfers to other slaves all the time (`PSEL` of the DUT = 0).
- The CPU is interrupt-driven, so polling does not inflate active power.

### 3.5 Outputs and checks

| Output | Content |
|---|---|
| `sim.log` | `TB_POWER PASSED (194 checks)` or `TB_REAL PASSED (324 checks)` |
| `<tb>.vcd` | About 0.6 GB for `tb_real` |
| `phases.txt` | One line per window: `<name> <t0_ps> <t1_ps> <DUT PCLK rising edges> <description>` |

Normal, cg_rtl (`FIFO_ROW_EN` = 0) and cg_rtl (`FIFO_ROW_EN` = 1) all pass every check. Their `phases.txt` files are identical to the ps.

Simulation time with VCD: 44–110 s per build.

### 3.6 Commands

```bash
# Git Bash
export PATH=/c/questasim64_10.7c/win64:$PATH
export LM_LICENSE_FILE='C:\questasim64_10.7c\filexlm\LICENSE.TXT'

# generic script for any netlist and either testbench
mkdir -p power_tb/runs/cgr_f50 && cd power_tb/runs/cgr_f50
vsim -c -do "set TB tb_real; set NETLIST ../../../cg_rtl/pd/results/f50/results/6_final_pwr.v; do ../../run_sim.do"

# scripts used for the results in this folder
cd Normal_I2C/pd/sim/questa   && vsim -c -do ../questa_power.do                 # tb_power, Normal
cd cg_rtl/pd/sim/questa       && vsim -c -do ../questa_power.do                 # tb_power, cg_rtl row0
cd cg_rtl/pd/sim/questa_row1  && vsim -c -do "set NETLIST ../../results/row1/results/6_final_pwr.v; do ../questa_power.do"
power_study/scripts/sim_power.sh nrm_f50 cgr_f50 cgr1_f50                        # tb_real: simulation + power (env PAR = parallel builds)
```

## 4. Stage 3: Power analysis (OpenSTA, WSL)

![Stage 3: power analysis](power_analysis.png)

**Script:** `LP_I2C/pd/scripts/power.tcl`. The same script runs for every build, on OpenSTA 3.1.0 from the ORFS install.

**Drivers:**
- `<build>/pd/scripts/power_phases.sh` for `tb_power`;
- `power_study/scripts/power_run.sh` for `tb_real`.

### 4.1 Inputs

| Input | File | What OpenSTA takes from it |
|---|---|---|
| Routed netlist | `6_final_pwr.v` | Every cell instance and every net, including the clock tree and the ICGs |
| Parasitics | `6_final.spef` | Wire capacitance and resistance of every routed net |
| Constraints | `6_final.sdc` | PCLK (20 ns), I/O delays, output load. The clock is set to propagated, so the real tree is timed. |
| Cell library | `sky130_fd_sc_hd__tt_025C_1v80.lib` | Pin capacitances, internal-energy tables, leakage per input state |
| Activity | `tb_power.vcd` / `tb_real.vcd` | Transitions and time high of every cell pin |
| Windows | `phases.txt` | One line per window: name, t0, t1 (ps), number of PCLK rising edges |

### 4.2 Power of one cell instance

For every instance, OpenSTA adds three terms:

```
P = P_internal + P_switching + P_leakage

P_internal  = Σ_pins/arcs  E(slew, C_load) · D            E: Liberty internal-power table (energy per transition)
P_switching = ½ · C_load · V² · D_out                       C_load: SPEF wire capacitance + input pins of the fan-out
P_leakage   = Σ_states  P_leak(state) · Prob(state)         Liberty leakage per input state; probabilities from the duties
```

- **D** is the toggle density of a pin (transitions per second); **duty** is the fraction of time the pin is high.
- **Slew and C_load** come from the STA delay calculation on the routed parasitics. The same cell therefore costs a different energy per transition in each build, according to its real load.
- **Switching power of a net is charged to the cell that drives it.** The clock wire is therefore counted in the clock buffers and the ICGs that drive it.
- **A flip-flop dissipates internal power on its CLK pin at every clock edge**, even when Q does not change. That is why the number of flip-flops that receive the clock dominates the result (`CLOCK_NETWORK.md`).

### 4.3 Where the activity of each pin comes from

| Pins | Activity used by OpenSTA |
|---|---|
| **Free-running clock network:** PCLK port, clock buffers in front of the gates, CLK pins of the ICGs, CLK pins of ungated flip-flops | **From the SDC clock:** D = 2 / T, duty 0.5. OpenSTA does not use the VCD for these pins. |
| **Gated clock branches:** ICG output, the buffers behind it, CLK pins of gated flip-flops | **From the VCD.** They toggle only in the cycles where the simulation opened the gate. |
| **All other pins:** data, enables, APB and I2C inputs, outputs | **From the VCD** |
| Pins missing from the VCD | Propagated through the logic from their inputs. **There are none here:** `<tb>_annotation.rpt` shows `unannotated 0`. |

OpenSTA measures the PCLK period from the VCD and compares it with the SDC. When they differ by more than 10 %, it prints Warning 1452 ("vcd period differs from SDC clock period") but keeps the SDC value.

**Consequence:** a window in which the SoC stopped PCLK would still be computed with the free-running tree at 50 MHz. §4.4 corrects this.

### 4.4 Measurement windows and effective clock period

`power.tcl` evaluates each window of `phases.txt` separately:

```tcl
foreach {name t0 t1 edges} $windows {
  read_vcd -scope <tb>/dut -begin_time $t0 -end_time $t1 <tb>.vcd    ;# D and duty of every pin in [t0, t1]
  set T [expr {($t1 - $t0) / 1000.0 / $edges}]                       ;# effective period (ns); 0 edges -> 1e9 ns
  if {abs($T - 20.0) / 20.0 >= 0.01} {
    create_clock -name PCLK -period $T [get_ports PCLK]              ;# free-running clock at its real rate
    set_propagated_clock [all_clocks]
  }
  foreach inst [get_cells *] { add [sta::instance_power $inst] to total and to the class of inst }
  create_clock -name PCLK -period 20 [get_ports PCLK]                ;# restore the SDC clock
}
```

**Why this is exact for a window average:**
- The energy of one clock edge does not depend on when the edge occurs.
- With T = (t1 − t0) / edges, the free-running network is charged exactly `edges` times over the window.

**The windows of `tb_real`** (the same for every build):

| Window | Duration | PCLK edges | Effective period | Effective PCLK | Warning 1452 (period measured by OpenSTA from the VCD) |
|---|---:|---:|---:|---:|---|
| boot, uc1, uc3, uc5, uc6 | 0.02–6 ms | 50 000 per ms | 20 ns | 50 MHz | (none: same as the SDC) |
| uc2 sensor hub, Q-Channel | 5 ms | 55 275 | 90.46 ns | 11.05 MHz | 90.456 ns |
| uc4 SMBus target, Q-Channel | 6 ms | 157 612 | 38.07 ns | 26.27 MHz | 38.068 ns |
| uc7 standby, PCLK stopped | 1 ms | 0 | (no clock) | 0 | 2 000 000 ns |

The period derived from the edge counts of the testbench matches the period OpenSTA measures in the VCD.

**Without this step** (`data/effective_period_check.md`, cg_rtl row0, `tb_power`):

| Window | Edge count used (normal flow) | SDC period used |
|---|---:|---:|
| `qch_stopped` (PCLK stopped) | 0.0 µW | 378.6 µW (91 % of running idle) |
| `qch_wake_tgt` (stopped, then woken) | 317.2 µW | 410.4 µW (+29 %) |

### 4.5 Cell classes

Every instance is assigned to one class, by cell type and by the instance name given by the tool that inserted it:

| Class | Rule in `power.tcl` | Content |
|---|---|---|
| Clock tree (CTS) | instance name `clkbuf_*`, `delaybuf_*`, `clkload*` | Clock buffers inserted by CTS, in front of and behind the ICGs, with the clock wires they drive |
| Clock gates (ICG) | cell `*dlclkp*` / `*sdlclkp*` | ICG cells with the gated-clock wire they drive |
| Flip-flops | cell `*__df*` | All flip-flops: CLK-pin internal power, Q switching |
| Logic + data buffers | everything else (incl. `hold*` buffers) | Enable logic, next-state logic, APB decode, repair buffers |
| Leakage | all cells | Reported separately (≈ 37 nW per build) |

**Unused classes and columns:**
- Isolation cells and power switches exist only in the power-gated `LP_I2C` build. They are 0 here.
- Both builds have one power domain, so every instance is in `PD_AON` and no power-state file is used (`PSTATES` empty).

### 4.6 Running it

The windows are independent, so they run as parallel OpenSTA processes:
- with `SHARD=k/N`, process k evaluates only the windows whose index modulo N equals k;
- `MERGE=N` combines the N partial results into the output tables.

```bash
# WSL, tb_power: 6 shards
cd /mnt/c/DATA/Project/PD/Normal_I2C/pd && scripts/power_phases.sh sim/questa 6        # -> results/f50/power_tb/
cd /mnt/c/DATA/Project/PD/cg_rtl/pd     && scripts/power_phases.sh sim/questa 6        # -> results/f50/power_tb/
FLOW_VARIANT=row1 scripts/power_phases.sh sim/questa_row1 6                            # -> results/row1/power_tb/

# tb_real: one shard per window, run by sim_power.sh after the simulation
power_study/scripts/power_run.sh cgr1_f50 cg_rtl/pd/results/row1/results <sim dir>   # -> power_study/results/power/cgr1_f50/

# what one shard runs
RES=<results dir> VCD=<tb>.vcd SCOPE=<tb>/dut PHASES=phases.txt PSTATES= SHARD=k/N OUT=<tb> \
  sta -no_init -exit LP_I2C/pd/scripts/power.tcl
```

One build takes 30–70 s.

### 4.7 Outputs

| File | Content |
|---|---|
| `<tb>.md` | One row per window: duration, effective PCLK, total power, power per cell class, leakage |
| `<tb>.csv` | The same, with internal / switching / leakage, in W |
| `<tb>_annotation.rpt` | Pins annotated from the VCD and pins not annotated (must be 0) |
| `<tb>.log` | Log of all shards: one line per window, Warning 1452 for each window with a different clock rate |

Example: two windows of `tb_real`, in µW.

| Build | Window | PCLK | Total | Internal | Switching | Leakage | Clock tree | ICG | Flip-flops | Logic |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Normal | uc1 sensor hub | 50 MHz | 1729.3 | 1187.8 | 541.5 | 0.037 | 969.0 | 181.5 | 536.5 | 42.4 |
| cg_rtl row1 | uc1 sensor hub | 50 MHz | 593.1 | 364.1 | 229.0 | 0.038 | 431.2 | 116.6 | 25.5 | 19.8 |
| Normal | uc7 PCLK stopped | 0 | 17.0 | 6.6 | 10.4 | 0.037 | 0.0 | 0.0 | 1.5 | 15.4 |
| cg_rtl row1 | uc7 PCLK stopped | 0 | 11.2 | 4.1 | 7.1 | 0.038 | 0.0 | 0.0 | 0.0 | 11.2 |

With PCLK stopped, the remaining power is the logic switched by APB traffic to other slaves on the shared bus.

## 5. Build comparison

The comparison scripts read the `<tb>.md` tables of all builds and form time-weighted figures. P_i is the power of window i and T_i its duration:

| Result | Formula | `tb_real` | `tb_power` |
|---|---|---|---|
| Mean power | Σ P_i·T_i / Σ T_i | over uc1–uc7 (boot excluded): the mission profile | over the 25 phases: the whole testbench |
| Energy | Σ P_i·T_i | over uc1–uc7 | over the 25 phases |

The same weighting is applied to each cell class. `cmp_real.py` also reads the PD metrics from `6_report.json`.

```bash
python3 cg_rtl/pd/scripts/cmp_power.py cg_rtl/pd/results/compare/cg_vs_normal_lp.md           # tb_power
python3 power_study/scripts/cmp_real.py cg_vs_normal_power/data/tb_real_compare.md \
        "tb_real (mission profile), PCLK 50 MHz" nrm_f50=Normal cgr_f50="cg_rtl row0" cgr1_f50="cg_rtl row1"
```

## 6. Why this measurement is valid

| Requirement | How the flow meets it | Evidence |
|---|---|---|
| **Every power-consuming cell is counted** | Power is computed on the routed netlist, which includes the clock tree built by CTS, every ICG and every repair / hold buffer. In this IP, the clock tree is the largest consumer, and it does not exist before CTS. | The netlists contain 504 clock buffers (Normal), 391 (cg_rtl row1) and 279 (row0). Clock-tree power is reported per build. |
| **Real wire capacitance** | Parasitics come from extraction of the routed layout (SPEF). The netlist is written to match the SPEF exactly (antenna diodes kept). | The power logs contain no parasitic or netlist-mismatch warning. |
| **Real switching activity on every pin** | The activity comes from simulating the same routed netlist, not from defaults or RTL. Behind each ICG, the gated clock toggles only in the cycles where the simulation enables it. Default activity (vectorless, or a synthesis tool without SAIF) assumes enables switch at a fixed rate and misjudges clock gating. An RTL SAIF has no nets for the ICGs, the enable logic or the clock buffers created by synthesis and CTS. | VCD annotation: 0 unannotated pins (Normal 23 637, row0 30 615, row1 26 724 pins annotated). Measured gate duties (0.5–1.5 % on average, 94 % for the phase counter during a transfer) match the function of each group (`GROUPING.md` §3). The flip-flop power of cg_rtl drops to 18 µW, against 393 µW for Normal, which is only possible if the gated clock activity comes from the simulation. |
| **The circuit actually works** | Self-checking testbenches. A broken netlist that does nothing would also show low power, so the result is only accepted if every check passes. | 194/194 and 324/324 checks pass for every build. |
| **Identical stimulus** | Same testbench, same partner, same bus traffic; ports and register maps are identical. | `phases.txt` of all builds identical to the ps, including PCLK edge counts. |
| **Clock-stopped windows evaluated correctly** | Effective period per window from the counted PCLK edges (§4.4). | The period from the edge counts equals the period OpenSTA measures in the VCD (Warning 1452: 90.456 / 38.068 ns). Q-Channel stop windows read ≈ 0 µW. With the SDC period instead, the same stopped window would read 378.6 µW (`data/effective_period_check.md`). |
| **Correct cell energies** | Liberty NLPM internal-power tables of the PDK at the slews and loads of the routed design (with SPEF). | Same library and corner for all builds. |
| **Not an artefact of one testbench** | Two independent testbenches: 25 short single-mode windows, and a 29 ms mission profile. | cg_rtl row1 / Normal = 36 % (`tb_power`) and 34 % (`tb_real`); row0: 27 % and 25 %. |

### Known limitations

- **No glitches.** Zero-delay logic hides glitches, so logic power is slightly low. Logic is 1–3 % of total power here, and all builds are simulated the same way.
- **One corner, one node.** Only TT 25 °C, 1.8 V, sky130 (130 nm), 50 MHz. Leakage is about 37 nW at this corner. At a hot corner or in a leaky node, the extra area of cg_rtl weighs more.
- **One synthesis tool.** All ICGs come from Yosys. The Design Compiler results (synthesis level) are summarised in `SUMMARY.md` §6.

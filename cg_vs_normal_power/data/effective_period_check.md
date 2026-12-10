# Check: effect of the effective clock period on windows with PCLK stopped

**Build:** cg_rtl row0 (`cg_rtl/pd/results/f50/results`).
**Activity:** `tb_power`, VCD `~/pd_runs/cg_i2c/power_tb_f50/tb_power.vcd`.
**Script:** `LP_I2C/pd/scripts/power.tcl`, with the same windows evaluated twice:

| Run | Clock period used for the free-running clock network |
|---|---|
| **With edge count** (normal flow) | `phases.txt` gives the number of PCLK rising edges, so the period is (t1 − t0) / edges |
| **Without edge count** (this check) | Same windows, edge count removed from the window file, so the SDC period (20 ns) is used |

```bash
# WSL, in a scratch directory; ph.txt = "<name> <t0> <t1> no_edge_count" for each window
RES=.../cg_rtl/pd/results/f50/results VCD=.../tb_power.vcd SCOPE=tb_power/dut PHASES=ph.txt \
  PSTATES= OUT=noeff sta -no_init -exit LP_I2C/pd/scripts/power.tcl
```

| Window | PCLK edges | Effective PCLK | Total power with edge count (µW) | Total power at the SDC period (µW) |
|---|---:|---:|---:|---:|
| `en_idle` (reference, PCLK running) | 2 000 | 50.00 MHz | 417.9 | 417.9 (same period) |
| `qch_stopped` (PCLK stopped by the Q-Channel) | 0 | 0 | **0.0** | **378.6** |
| `qch_wake_tgt` (stopped, then woken by a START) | 6 182 | 37.69 MHz | **317.2** | **410.4** |

**What it shows:**
- OpenSTA takes the activity of the free-running clock network from the SDC clock, not from the VCD.
- Without the correction, a window in which the clock is stopped is reported at **91 % of the running-idle power**, whereas the simulation shows that no clock pin toggles.
- A window in which the clock runs part of the time is over-estimated by 29 %.

For the other builds, the corrected values of the same windows are:

| Window | Normal (µW) | cg_rtl row1 (µW) |
|---|---:|---:|
| `qch_stopped` | 0.1 | 0.0 |
| `qch_wake_tgt` | 1288.7 | 447.3 |

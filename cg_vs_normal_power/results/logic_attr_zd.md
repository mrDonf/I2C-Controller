# Logic power attribution, I2C Normal vs cg_rtl row1 (zero-delay simulation)

`tb_real`, 29021 µs; dynamic power (internal + switching) of the LOGIC cells, µW, TT.

## Mission (time-weighted)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 3.34 | 1.64 | 1.70 | 11.9 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 3.27 | 1.08 | 2.19 | 15.3 % |
| 2 bus monitor `r_idle_cnt` cone | 5.77 | 1.65 | 4.13 | 28.9 % |
| 3 target `r_cnt` cone | 2.42 | 0.34 | 2.08 | 14.5 % |
| 4 APB inputs only (decode, write data) | 10.17 | 5.94 | 4.23 | 29.6 % |
| 5 APB mixed with registers | 0.39 | 0.30 | 0.09 | 0.6 % |
| 6 input pad buffers | 3.15 | 3.10 | 0.05 | 0.3 % |
| 8 rest | 0.63 | 0.80 | -0.17 | -1.2 % |
| 9 output buffers | 0.02 | 0.01 | 0.00 | 0.0 % |
| **Total** | **29.16** | **14.87** | **14.29** | |

CTS hold buffers (not in the table), mission: Normal 1.87 µW, cg_rtl row1 2.21 µW

## Phase `boot` (21 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.06 | 0.03 | 0.03 | -0.6 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.00 | 0.00 | -0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 11.44 | 16.93 | -5.48 | 103.1 % |
| 3 target `r_cnt` cone | 0.01 | 0.01 | -0.00 | 0.1 % |
| 4 APB inputs only (decode, write data) | 13.33 | 12.74 | 0.59 | -11.2 % |
| 5 APB mixed with registers | 2.22 | 2.66 | -0.44 | 8.4 % |
| 6 input pad buffers | 3.72 | 3.67 | 0.06 | -1.1 % |
| 8 rest | 0.21 | 0.27 | -0.06 | 1.2 % |
| 9 output buffers | 0.09 | 0.10 | -0.01 | 0.2 % |
| **Total** | **31.08** | **36.40** | **-5.32** | |

## Phase `uc1_sensor_run` (5000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 6.93 | 3.29 | 3.63 | 15.9 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 7.46 | 2.44 | 5.01 | 21.9 % |
| 2 bus monitor `r_idle_cnt` cone | 9.82 | 1.25 | 8.57 | 37.5 % |
| 3 target `r_cnt` cone | 1.78 | 0.25 | 1.53 | 6.7 % |
| 4 APB inputs only (decode, write data) | 10.17 | 5.92 | 4.25 | 18.6 % |
| 5 APB mixed with registers | 0.38 | 0.30 | 0.08 | 0.3 % |
| 6 input pad buffers | 3.15 | 3.11 | 0.04 | 0.2 % |
| 8 rest | 0.76 | 1.00 | -0.24 | -1.0 % |
| 9 output buffers | 0.02 | 0.02 | 0.00 | 0.0 % |
| **Total** | **40.47** | **17.60** | **22.88** | |

## Phase `uc2_sensor_qch` (5000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 6.92 | 3.29 | 3.62 | 25.8 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 7.46 | 2.44 | 5.01 | 35.7 % |
| 2 bus monitor `r_idle_cnt` cone | 0.52 | 0.78 | -0.26 | -1.8 % |
| 3 target `r_cnt` cone | 1.78 | 0.25 | 1.53 | 10.9 % |
| 4 APB inputs only (decode, write data) | 10.15 | 5.91 | 4.24 | 30.2 % |
| 5 APB mixed with registers | 0.37 | 0.29 | 0.08 | 0.6 % |
| 6 input pad buffers | 3.14 | 3.10 | 0.04 | 0.3 % |
| 8 rest | 0.77 | 1.01 | -0.24 | -1.7 % |
| 9 output buffers | 0.02 | 0.02 | 0.00 | 0.0 % |
| **Total** | **31.13** | **17.10** | **14.03** | |

## Phase `uc3_host_run` (6000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.03 | 0.01 | 0.02 | 0.1 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.01 | 0.01 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 7.14 | 2.48 | 4.65 | 37.6 % |
| 3 target `r_cnt` cone | 3.80 | 0.47 | 3.32 | 26.8 % |
| 4 APB inputs only (decode, write data) | 10.10 | 5.83 | 4.27 | 34.5 % |
| 5 APB mixed with registers | 0.40 | 0.26 | 0.13 | 1.1 % |
| 6 input pad buffers | 3.13 | 3.08 | 0.05 | 0.4 % |
| 8 rest | 0.42 | 0.47 | -0.06 | -0.5 % |
| 9 output buffers | 0.01 | 0.00 | 0.00 | 0.0 % |
| **Total** | **25.02** | **12.63** | **12.39** | |

## Phase `uc4_host_qch` (6000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.03 | 0.01 | 0.02 | 0.2 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.01 | 0.01 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 1.51 | 2.19 | -0.68 | -9.6 % |
| 3 target `r_cnt` cone | 3.80 | 0.47 | 3.32 | 46.8 % |
| 4 APB inputs only (decode, write data) | 10.16 | 5.85 | 4.31 | 60.8 % |
| 5 APB mixed with registers | 0.39 | 0.26 | 0.13 | 1.8 % |
| 6 input pad buffers | 3.14 | 3.09 | 0.05 | 0.7 % |
| 8 rest | 0.41 | 0.46 | -0.05 | -0.7 % |
| 9 output buffers | 0.01 | 0.00 | 0.00 | 0.0 % |
| **Total** | **19.44** | **12.35** | **7.10** | |

## Phase `uc5_eeprom_dma` (5000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 5.48 | 2.93 | 2.56 | 13.8 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 4.07 | 1.39 | 2.68 | 14.5 % |
| 2 bus monitor `r_idle_cnt` cone | 10.40 | 1.85 | 8.55 | 46.2 % |
| 3 target `r_cnt` cone | 1.35 | 0.31 | 1.03 | 5.6 % |
| 4 APB inputs only (decode, write data) | 10.28 | 6.26 | 4.02 | 21.7 % |
| 5 APB mixed with registers | 0.45 | 0.47 | -0.02 | -0.1 % |
| 6 input pad buffers | 3.19 | 3.14 | 0.05 | 0.2 % |
| 8 rest | 1.13 | 1.50 | -0.37 | -2.0 % |
| 9 output buffers | 0.04 | 0.04 | 0.00 | 0.0 % |
| **Total** | **36.38** | **17.89** | **18.49** | |

## Phase `uc6_idle_run` (1000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 11.78 | 0.00 | 11.78 | 71.9 % |
| 3 target `r_cnt` cone | 0.00 | 0.00 | 0.00 | 0.0 % |
| 4 APB inputs only (decode, write data) | 10.17 | 5.85 | 4.32 | 26.4 % |
| 5 APB mixed with registers | 0.33 | 0.11 | 0.21 | 1.3 % |
| 6 input pad buffers | 3.15 | 3.09 | 0.06 | 0.4 % |
| 8 rest | 0.00 | 0.00 | 0.00 | 0.0 % |
| 9 output buffers | 0.00 | 0.00 | 0.00 | 0.0 % |
| **Total** | **25.43** | **9.05** | **16.38** | |

## Phase `uc7_idle_qch` (1000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 0.00 | 0.00 | 0.00 | 0.0 % |
| 3 target `r_cnt` cone | 0.00 | 0.00 | 0.00 | 0.0 % |
| 4 APB inputs only (decode, write data) | 10.10 | 5.79 | 4.31 | 93.9 % |
| 5 APB mixed with registers | 0.33 | 0.11 | 0.22 | 4.7 % |
| 6 input pad buffers | 3.14 | 3.08 | 0.06 | 1.4 % |
| 8 rest | 0.00 | 0.00 | 0.00 | 0.0 % |
| 9 output buffers | 0.00 | 0.00 | 0.00 | 0.0 % |
| **Total** | **13.57** | **8.98** | **4.58** | |

## `uc1_sensor_run`: output toggles of the LOGIC cells (millions per second)

| Group | Normal | cg_rtl row1 |
|---|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 510.5 | 200.4 |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 143.1 | 120.7 |
| 2 bus monitor `r_idle_cnt` cone | 853.7 | 84.1 |
| 3 target `r_cnt` cone | 123.9 | 9.8 |
| 4 APB inputs only (decode, write data) | 137.8 | 55.9 |
| 5 APB mixed with registers | 13.4 | 5.7 |
| 6 input pad buffers | 43.0 | 43.0 |
| 8 rest | 27.3 | 37.3 |
| 9 output buffers | 0.3 | 0.3 |

### Normal

- `u_ctrl.r_cnt` Q toggles, bits 0-7 (M/s): 9.49 4.83 2.50 1.17 0.66 0.33 0.17 0.00
- group 1b: 118 cells, 7.46 µW; 22 buffers, 4.87 µW
- most active cells of group 1a (M/s, cell, thresholds in the fan-in):
  - 18.99 `_8443_` ha_1: tim.scl_low
  - 18.99 `_8607_` ha_1: tim.tsu_sta
  - 18.99 `_8614_` ha_1: u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 18.99 `_8692_` ha_1: tim.tsu_sto
  - 18.99 `_8727_` ha_1: tim.scl_high
  - 18.99 `_8752_` ha_1: tim.thd_sta
  - 18.99 `_8830_` ha_1: tim.thd_dat
  - 9.65 `_8729_` ha_1: tim.scl_low

### cg_rtl row1

- `u_ctrl.r_cnt` Q toggles, bits 0-7 (M/s): 9.49 4.83 2.50 1.17 0.66 0.33 0.17 0.00
- group 1b: 115 cells, 2.44 µW; 3 buffers, 0.01 µW
- most active cells of group 1a (M/s, cell, thresholds in the fan-in):
  - 18.99 `_9786_` ha_1: tim.scl_high tim.scl_low
  - 15.30 `_9588_` ha_1: tim.scl_high tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 13.68 `_9587_` ha_1: tim.scl_high tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 9.49 `_6138_` o21ai_0: tim.scl_high tim.scl_low tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 9.49 `_9787_` ha_1: tim.scl_high tim.scl_low
  - 8.80 `_7077_` a211oi_1: tim.scl_high tim.scl_low tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 8.03 `_9825_` ha_1: tim.scl_high tim.scl_low
  - 7.65 `_5000_` nor2b_1: tim.scl_high tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs


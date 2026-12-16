# Logic power attribution, I2C Normal vs cg_rtl row1 (SDF-annotated simulation)

`tb_real`, 29021 µs; dynamic power (internal + switching) of the LOGIC cells, µW, TT.

## Mission (time-weighted)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 3.19 | 1.31 | 1.88 | 14.0 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 3.08 | 0.87 | 2.21 | 16.4 % |
| 2 bus monitor `r_idle_cnt` cone | 5.59 | 1.64 | 3.96 | 29.3 % |
| 3 target `r_cnt` cone | 2.38 | 0.36 | 2.02 | 15.0 % |
| 4 APB inputs only (decode, write data) | 9.43 | 5.87 | 3.56 | 26.4 % |
| 5 APB mixed with registers | 0.28 | 0.32 | -0.03 | -0.3 % |
| 6 input pad buffers | 3.15 | 3.10 | 0.04 | 0.3 % |
| 8 rest | 0.64 | 0.78 | -0.14 | -1.1 % |
| 9 output buffers | 0.02 | 0.01 | 0.00 | 0.0 % |
| **Total** | **27.76** | **14.26** | **13.51** | |

CTS hold buffers (not in the table), mission: Normal 1.86 µW, cg_rtl row1 2.19 µW

## Phase `boot` (21 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.06 | 0.04 | 0.03 | -0.5 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.00 | 0.00 | -0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 11.13 | 16.80 | -5.67 | 97.7 % |
| 3 target `r_cnt` cone | 0.01 | 0.01 | -0.00 | 0.1 % |
| 4 APB inputs only (decode, write data) | 12.67 | 12.45 | 0.22 | -3.7 % |
| 5 APB mixed with registers | 2.17 | 2.67 | -0.50 | 8.6 % |
| 6 input pad buffers | 3.82 | 3.65 | 0.18 | -3.1 % |
| 8 rest | 0.21 | 0.25 | -0.04 | 0.7 % |
| 9 output buffers | 0.09 | 0.10 | -0.01 | 0.2 % |
| **Total** | **30.16** | **35.96** | **-5.80** | |

## Phase `uc1_sensor_run` (5000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 6.62 | 2.45 | 4.18 | 18.6 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 7.00 | 1.94 | 5.05 | 22.5 % |
| 2 bus monitor `r_idle_cnt` cone | 9.59 | 1.26 | 8.33 | 37.2 % |
| 3 target `r_cnt` cone | 1.74 | 0.27 | 1.47 | 6.6 % |
| 4 APB inputs only (decode, write data) | 9.44 | 5.86 | 3.58 | 16.0 % |
| 5 APB mixed with registers | 0.28 | 0.31 | -0.03 | -0.2 % |
| 6 input pad buffers | 3.14 | 3.10 | 0.04 | 0.2 % |
| 8 rest | 0.77 | 0.98 | -0.21 | -0.9 % |
| 9 output buffers | 0.02 | 0.02 | 0.00 | 0.0 % |
| **Total** | **38.60** | **16.19** | **22.41** | |

## Phase `uc2_sensor_qch` (5000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 6.61 | 2.44 | 4.17 | 30.2 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 7.00 | 1.94 | 5.05 | 36.6 % |
| 2 bus monitor `r_idle_cnt` cone | 0.52 | 0.78 | -0.27 | -1.9 % |
| 3 target `r_cnt` cone | 1.74 | 0.27 | 1.47 | 10.7 % |
| 4 APB inputs only (decode, write data) | 9.44 | 5.87 | 3.57 | 25.9 % |
| 5 APB mixed with registers | 0.27 | 0.30 | -0.03 | -0.2 % |
| 6 input pad buffers | 3.15 | 3.10 | 0.05 | 0.3 % |
| 8 rest | 0.78 | 0.98 | -0.21 | -1.5 % |
| 9 output buffers | 0.02 | 0.02 | 0.00 | 0.0 % |
| **Total** | **29.53** | **15.72** | **13.81** | |

## Phase `uc3_host_run` (6000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.03 | 0.01 | 0.02 | 0.2 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.01 | 0.01 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 6.80 | 2.46 | 4.34 | 38.8 % |
| 3 target `r_cnt` cone | 3.75 | 0.50 | 3.24 | 28.9 % |
| 4 APB inputs only (decode, write data) | 9.39 | 5.78 | 3.61 | 32.2 % |
| 5 APB mixed with registers | 0.27 | 0.28 | -0.01 | -0.1 % |
| 6 input pad buffers | 3.13 | 3.09 | 0.04 | 0.4 % |
| 8 rest | 0.43 | 0.47 | -0.04 | -0.4 % |
| 9 output buffers | 0.00 | 0.00 | 0.00 | 0.0 % |
| **Total** | **23.81** | **12.60** | **11.21** | |

## Phase `uc4_host_qch` (6000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.03 | 0.01 | 0.02 | 0.3 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.01 | 0.01 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 1.43 | 2.17 | -0.74 | -12.0 % |
| 3 target `r_cnt` cone | 3.75 | 0.51 | 3.24 | 52.8 % |
| 4 APB inputs only (decode, write data) | 9.39 | 5.77 | 3.62 | 58.9 % |
| 5 APB mixed with registers | 0.27 | 0.28 | -0.01 | -0.1 % |
| 6 input pad buffers | 3.14 | 3.10 | 0.04 | 0.7 % |
| 8 rest | 0.42 | 0.45 | -0.03 | -0.6 % |
| 9 output buffers | 0.01 | 0.00 | 0.00 | 0.0 % |
| **Total** | **18.43** | **12.29** | **6.14** | |

## Phase `uc5_eeprom_dma` (5000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 5.23 | 2.69 | 2.55 | 14.5 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 3.85 | 1.13 | 2.73 | 15.5 % |
| 2 bus monitor `r_idle_cnt` cone | 10.12 | 1.84 | 8.29 | 47.2 % |
| 3 target `r_cnt` cone | 1.35 | 0.33 | 1.01 | 5.8 % |
| 4 APB inputs only (decode, write data) | 9.54 | 6.12 | 3.42 | 19.5 % |
| 5 APB mixed with registers | 0.34 | 0.49 | -0.14 | -0.8 % |
| 6 input pad buffers | 3.17 | 3.14 | 0.03 | 0.2 % |
| 8 rest | 1.15 | 1.47 | -0.32 | -1.8 % |
| 9 output buffers | 0.04 | 0.04 | 0.00 | 0.0 % |
| **Total** | **34.79** | **17.23** | **17.56** | |

## Phase `uc6_idle_run` (1000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 11.49 | 0.00 | 11.49 | 75.1 % |
| 3 target `r_cnt` cone | 0.00 | 0.00 | 0.00 | 0.0 % |
| 4 APB inputs only (decode, write data) | 9.41 | 5.74 | 3.67 | 24.0 % |
| 5 APB mixed with registers | 0.21 | 0.13 | 0.08 | 0.5 % |
| 6 input pad buffers | 3.15 | 3.09 | 0.05 | 0.4 % |
| 8 rest | 0.00 | 0.00 | 0.00 | 0.0 % |
| 9 output buffers | 0.00 | 0.00 | 0.00 | 0.0 % |
| **Total** | **24.26** | **8.96** | **15.30** | |

## Phase `uc7_idle_qch` (1000 µs)

| Group | Normal | cg_rtl row1 | Saved | Share |
|---|---:|---:|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 0.00 | 0.00 | 0.00 | 0.0 % |
| 2 bus monitor `r_idle_cnt` cone | 0.00 | 0.00 | 0.00 | 0.0 % |
| 3 target `r_cnt` cone | 0.00 | 0.00 | 0.00 | 0.0 % |
| 4 APB inputs only (decode, write data) | 9.30 | 5.75 | 3.56 | 95.8 % |
| 5 APB mixed with registers | 0.23 | 0.13 | 0.10 | 2.7 % |
| 6 input pad buffers | 3.11 | 3.05 | 0.05 | 1.4 % |
| 8 rest | 0.00 | 0.00 | 0.00 | 0.0 % |
| 9 output buffers | 0.00 | 0.00 | 0.00 | 0.0 % |
| **Total** | **12.64** | **8.93** | **3.71** | |

## `uc1_sensor_run`: output toggles of the LOGIC cells (millions per second)

| Group | Normal | cg_rtl row1 |
|---|---:|---:|
| 1a ctrl `r_cnt` × thresholds (comparators + decisions) | 508.1 | 178.8 |
| 1b ctrl `r_cnt`, no threshold (incrementer, == 0, fan-out buffers) | 132.0 | 93.6 |
| 2 bus monitor `r_idle_cnt` cone | 856.2 | 85.6 |
| 3 target `r_cnt` cone | 124.2 | 9.8 |
| 4 APB inputs only (decode, write data) | 123.9 | 53.5 |
| 5 APB mixed with registers | 9.7 | 6.9 |
| 6 input pad buffers | 43.0 | 43.0 |
| 8 rest | 28.2 | 37.2 |
| 9 output buffers | 0.3 | 0.3 |

### Normal

- `u_ctrl.r_cnt` Q toggles, bits 0-7 (M/s): 9.49 4.83 2.50 1.17 0.66 0.33 0.17 0.00
- group 1b: 118 cells, 7.00 µW; 22 buffers, 4.87 µW
- most active cells of group 1a (M/s, cell, thresholds in the fan-in):
  - 18.99 `_8443_` ha_1: tim.scl_low
  - 18.99 `_8607_` ha_1: tim.tsu_sta
  - 18.99 `_8614_` ha_1: u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 18.99 `_8692_` ha_1: tim.tsu_sto
  - 18.99 `_8727_` ha_1: tim.scl_high
  - 18.99 `_8752_` ha_1: tim.thd_sta
  - 18.99 `_8830_` ha_1: tim.thd_dat
  - 9.84 `_7325_` a211o_1: tim.scl_high tim.scl_low tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto

### cg_rtl row1

- `u_ctrl.r_cnt` Q toggles, bits 0-7 (M/s): 9.49 4.83 2.50 1.17 0.66 0.33 0.17 0.00
- group 1b: 115 cells, 1.94 µW; 3 buffers, 0.01 µW
- most active cells of group 1a (M/s, cell, thresholds in the fan-in):
  - 18.99 `_9786_` ha_1: tim.scl_high tim.scl_low
  - 15.30 `_9588_` ha_1: tim.scl_high tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 13.68 `_9587_` ha_1: tim.scl_high tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 9.99 `_6138_` o21ai_0: tim.scl_high tim.scl_low tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 9.49 `_9787_` ha_1: tim.scl_high tim.scl_low
  - 8.03 `_9825_` ha_1: tim.scl_high tim.scl_low
  - 7.65 `_5000_` nor2b_1: tim.scl_high tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs
  - 7.17 `_7088_` or4_1: tim.scl_high tim.scl_low tim.thd_dat tim.thd_sta tim.tsu_sta tim.tsu_sto u_ctrl.r_wd_fs u_ctrl.r_wd_hs


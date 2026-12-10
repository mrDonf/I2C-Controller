## tb_real (mission profile), PCLK 50 MHz

Average power per use case (uW, TT 25 C 1.8 V); in brackets: % of the first column.

| use case | dur (us) | Normal | cg_rtl row0 | cg_rtl row1 |
|---|---:|---:|---:|---:|
| uc1_sensor_run | 5000 | 1729.3 | 423.9 (25 %) | 593.1 (34 %) |
| uc2_sensor_qch | 5000 | 424.5 | 126.7 (30 %) | 161.6 (38 %) |
| uc3_host_run | 6000 | 1705.7 | 405.4 (24 %) | 577.1 (34 %) |
| uc4_host_qch | 6000 | 910.9 | 224.3 (25 %) | 314.2 (34 %) |
| uc5_eeprom_dma | 5000 | 1715.3 | 421.0 (25 %) | 591.0 (34 %) |
| uc6_idle_run | 1000 | 1692.0 | 390.5 (23 %) | 562.3 (33 %) |
| uc7_idle_qch | 1000 | 17.0 | 11.8 (69 %) | 11.2 (66 %) |
| **mission profile (time-weighted)** | 29000 | **1267.4** | **311.7** (25 %) | **436.2** (34 %) |
| energy (uJ) | | 36.75 | 9.04 | 12.65 |
| leakage (nW, mean) | | 36.8 | 38.1 | 37.7 |

Split per class (uW): CTS clock tree / ICG / flip-flops / logic (+ ISO + switches).

| use case | Normal | cg_rtl row0 | cg_rtl row1 |
|---|---|---|---|
| uc1_sensor_run | 969 / 182 / 536 / 42 | 336 / 39 / 26 / 22 | 431 / 117 / 26 / 20 |
| uc2_sensor_qch | 221 / 41 / 130 / 33 | 80 / 9 / 15 / 22 | 101 / 26 / 15 / 19 |
| uc3_host_run | 966 / 181 / 531 / 27 | 332 / 39 / 19 / 15 | 427 / 116 / 19 / 15 |
| uc4_host_qch | 511 / 96 / 283 / 21 | 176 / 21 / 12 / 15 | 226 / 61 / 12 / 15 |
| uc5_eeprom_dma | 965 / 181 / 531 / 38 | 336 / 39 / 24 / 22 | 430 / 116 / 24 / 20 |
| uc6_idle_run | 960 / 181 / 524 / 27 | 328 / 39 / 12 / 12 | 423 / 116 / 12 / 11 |
| uc7_idle_qch | 0 / 0 / 2 / 15 | 0 / 0 / 0 / 12 | 0 / 0 / 0 / 11 |

| PD (finish) | Normal | cg_rtl row0 | cg_rtl row1 |
|---|---:|---:|---:|
| instance area (um2) | 82076 | 90651 | 86209 |
| ICG cells | 136 | 30 | 90 |
| clock buffers | 504 | 279 | 391 |
| setup WS (ns) | +0.162 | +0.067 | +0.051 |
| hold WS (ns) | +0.104 | +0.118 | +0.112 |


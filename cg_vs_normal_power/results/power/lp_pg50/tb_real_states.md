| power state | PCLK | time (us) | avg total (uW) | PD_AON | PD_CTRL | PD_TGT | CTS clock | ICG | FF | logic | leakage (nW) | phases |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| CORE_OFF | RUN | 8167.8 | 471.2 | 471.2 | 0.0 | 0.0 | 410.8 | 27.5 | 24.6 | 8.3 | 31.77 | boot, uc1_sensor_run, uc2_sensor_qch, uc5_eeprom_dma |
| CTRL_ONLY | RUN | 6832.8 | 316.6 | 277.4 | 39.2 | 0.0 | 208.9 | 23.8 | 32.9 | 51.0 | 39.77 | uc1_sensor_run, uc2_sensor_qch, uc5_eeprom_dma |
| TGT_ONLY | RUN | 13020.2 | 459.5 | 445.6 | 0.0 | 14.0 | 368.1 | 35.1 | 23.4 | 33.0 | 37.52 | boot, uc3_host_run, uc4_host_qch, uc6_idle_run |
| TGT_ONLY | STOP | 1000.0 | 7.2 | 7.2 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 7.2 | 37.62 | uc7_idle_qch |

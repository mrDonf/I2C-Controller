| | Normal | cg_rtl row0 | cg_rtl row1 |
|---|---:|---:|---:|
| free-running clock buffers | 96 | 48 | 55 |
| ICGs | 136 | 30 | 90 |
|   FIFO (rows + pointers) | 72 | 8 | 68 |
|   other | 64 | 22 | 22 |
| flip-flops behind other ICGs | 533 | 725 | 725 |
| median flip-flops per other ICG | 8 | 17 | 17 |
| ungated flip-flops | 208 | 6 | 6 |
| free-running sinks (ICGs + ungated FFs) | 344 | 36 | 96 |
| free-running wire cap (pF, SPEF) | 1.60 | 0.65 | 0.76 |
| free-running pin cap (pF, Liberty) | 1.31 | 0.30 | 0.58 |
| free-running switched cap (pF) | 2.91 | 0.96 | 1.34 |
| C*V^2*f at 50 MHz, 1.8 V (uW) | 472 | 155 | 217 |
| gated clock wire cap (pF) | 4.16 | 3.47 | 5.03 |

ungated flip-flops per module, Normal: {'(top)': 34, 'u_bus_mon': 7, 'u_ctrl': 63, 'u_dma_ch': 5, 'u_qch': 6, 'u_regs': 47, 'u_scl_filt': 12, 'u_sda_filt': 12, 'u_tgt': 22}
ungated flip-flops per module, cg_rtl row0: {'u_qch': 2, 'u_scl_filt': 2, 'u_sda_filt': 2}
ungated flip-flops per module, cg_rtl row1: {'u_qch': 2, 'u_scl_filt': 2, 'u_sda_filt': 2}

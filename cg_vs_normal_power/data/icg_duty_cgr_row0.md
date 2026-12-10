| module | FFs | registers | whole TB % | en_idle % | ctrl_wr_fm % | tgt_wr % | apb_poll % |
|---|---:|---|---:|---:|---:|---:|---:|
| (top) | 5 | r_out | 1.10 | 0.05 | 2.09 | 0.18 | 0.00 |
| (top) | 29 | r_status | 0.17 | 0.05 | 0.21 | 0.05 | 0.00 |
| u_bus_mon | 10 | r_bit_cnt, r_bit_valid, r_hs_code | 1.66 | 0.05 | 2.05 | 1.87 | 0.00 |
| u_bus_mon | 16 | r_idle_cnt | 23.12 | 47.35 | 19.00 | 31.48 | 0.00 |
| u_bus_mon | 25 | r_tout_n, r_tout_hit | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_cmd_fifo | 10 | r_wptr, r_rptr | 0.09 | 0.00 | 0.17 | 0.00 | 0.00 |
| u_cmd_fifo | 208 | r_mem | 0.05 | 0.00 | 0.08 | 0.00 | 0.00 |
| u_crx_fifo | 10 | r_rptr, r_wptr | 0.03 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_crx_fifo | 160 | r_mem, mark | 0.02 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_ctrl | 17 | r_cnt | 57.50 | 0.00 | 93.60 | 0.00 | 0.00 |
| u_ctrl | 31 | r_byte, r_state, r_bit_idx | 1.71 | 0.00 | 3.14 | 0.00 | 0.00 |
| u_ctrl | 36 | r_wd_fs, r_wd_hs | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_dma_ch | 11 | r_deny_avail, state, req_type_o | 0.10 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_qch | 4 | r_idle_d, qacceptn_o, qdeny_o | 1.44 | 0.10 | 0.16 | 0.43 | 99.95 |
| u_regs | 4 | r_irq | 0.02 | 0.00 | 0.02 | 0.02 | 0.00 |
| u_regs | 8 | r_ctrl, busclr_req, abort_req | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_regs | 14 | dma_blk, r_dma_stat, dma_sel | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_regs | 35 | r_intr_stat, r_tstat, r_cstat | 0.03 | 0.00 | 0.02 | 0.03 | 0.00 |
| u_regs | 50 | devid, r_taddr, r_tcfg | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_regs | 71 | tout_val, r_intr_en, thr_cmd | 0.02 | 0.00 | 0.02 | 0.02 | 0.00 |
| u_regs | 272 | fs_tbuf, r_fs_tsu_dat, r_hs_tsu_dat | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_scl_filt | 10 | r_cnt, dout, r_filt_d | 6.43 | 0.00 | 7.59 | 7.56 | 0.00 |
| u_sda_filt | 10 | r_cnt, dout, r_filt_d | 1.81 | 0.00 | 2.59 | 1.75 | 0.00 |
| u_tgt | 16 | r_cnt | 3.48 | 0.00 | 1.05 | 10.76 | 0.00 |
| u_tgt | 19 | r_cfg_addr1, r_cfg_addr0, r_cfg_addr1_en | 0.01 | 0.00 | 0.01 | 0.01 | 0.00 |
| u_tgt | 32 | r_byte, r_bit_cnt, r_state | 0.41 | 0.00 | 0.10 | 1.02 | 0.00 |
| u_trx_fifo | 10 | r_rptr, r_wptr | 0.03 | 0.00 | 0.00 | 0.18 | 0.00 |
| u_trx_fifo | 176 | r_mem, mark | 0.02 | 0.00 | 0.00 | 0.09 | 0.00 |
| u_ttx_fifo | 10 | r_rptr, r_wptr | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 |
| u_ttx_fifo | 128 | r_mem | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 |

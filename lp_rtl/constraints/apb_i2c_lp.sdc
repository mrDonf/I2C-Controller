#------------------------------------------------------------------------------
# apb_i2c_lp.sdc - timing constraints of the low-power apb_i2c
#   Tools : OpenSTA / OpenROAD (ORFS), Yosys abc -D; also valid for commercial
#           STA (SDC 2.1 subset, no tool-specific commands)
#   Clock : one clock, PCLK. Every gated clock (ICG outputs, domain clocks,
#           FIFO row clocks, latch-FIFO write strobes) is derived from PCLK by
#           an integrated clock-gating cell and is propagated automatically:
#           no generated clocks are needed.
#
#   Variables (override before sourcing, e.g. "set PCLK_PERIOD 20.0"):
#     PCLK_PERIOD   ns, default 10.0 (100 MHz)
#     IO_PCT        fraction of the period used outside the IP on APB / DMA
#                   paths, default 0.4
#------------------------------------------------------------------------------
if {![info exists PCLK_PERIOD]} { set PCLK_PERIOD 10.0 }
if {![info exists IO_PCT]}      { set IO_PCT 0.4 }

set IO_DLY   [expr {$PCLK_PERIOD * $IO_PCT}]
set SLOW_DLY [expr {$PCLK_PERIOD * 0.2}]

#------------------------------------------------------------------------------
# Clock
#------------------------------------------------------------------------------
create_clock -name PCLK -period $PCLK_PERIOD [get_ports PCLK]
set_clock_uncertainty -setup [expr {$PCLK_PERIOD * 0.03}] [get_clocks PCLK]
set_clock_uncertainty -hold  0.05                          [get_clocks PCLK]
set_clock_transition  0.15                                 [get_clocks PCLK]

# Clock-gating checks for the behavioural / generic gates (library ICG cells
# carry their own setup / hold arcs). The enable of every ICG is a flop
# output or decoded logic of the same edge: half a period minimum is never
# needed, the check only protects against glitches.
set_clock_gating_check -setup [expr {$PCLK_PERIOD * 0.05}] -hold 0.0

#------------------------------------------------------------------------------
# Environment (example values for sky130_fd_sc_hd; adapt to the PDK)
#------------------------------------------------------------------------------
# set_driving_cell -lib_cell sky130_fd_sc_hd__buf_4 -pin X [all_inputs]
# set_load 0.02 [all_outputs]
set_max_transition 1.0 [current_design]
set_max_fanout     16  [current_design]

#------------------------------------------------------------------------------
# APB4 (synchronous to PCLK)
#------------------------------------------------------------------------------
set apb_in  [get_ports {PSEL PENABLE PWRITE PADDR* PWDATA* PSTRB* PPROT*}]
set apb_out [get_ports {PRDATA* PREADY PSLVERR}]

set_input_delay  -clock PCLK -max $IO_DLY $apb_in
set_input_delay  -clock PCLK -min 0.0     $apb_in
set_output_delay -clock PCLK -max $IO_DLY $apb_out
set_output_delay -clock PCLK -min 0.0     $apb_out

#------------------------------------------------------------------------------
# DMA handshakes (synchronous to PCLK, DMAC in the same clock domain)
#------------------------------------------------------------------------------
set dma_in  [get_ports {dma_ack_i dma_ack_type_i* dma_end_req_i}]
set dma_out [get_ports {dma_req_o dma_req_type_o* dma_end_ack_o}]

set_input_delay  -clock PCLK -max $IO_DLY $dma_in
set_input_delay  -clock PCLK -min 0.0     $dma_in
set_output_delay -clock PCLK -max $IO_DLY $dma_out
set_output_delay -clock PCLK -min 0.0     $dma_out

#------------------------------------------------------------------------------
# Registered status outputs (flop -> port): interrupts, debug, I2C pad
# controls. The receivers synchronise or the pad is slow: small budget.
#------------------------------------------------------------------------------
set reg_out [get_ports {irq_o irq_ctrl_o irq_tgt_o irq_err_o
                        debug_* scl_oe_o sda_oe_o scl_cs_en_o hs_mode_o}]
set_output_delay -clock PCLK -max $SLOW_DLY $reg_out
set_output_delay -clock PCLK -min 0.0       $reg_out

#------------------------------------------------------------------------------
# Asynchronous inputs: I2C lines and QREQn enter 2-flop synchronisers.
#------------------------------------------------------------------------------
set_input_delay -clock PCLK 0.0 [get_ports {scl_i sda_i QREQn}]
set_false_path -from [get_ports {scl_i sda_i QREQn}]

# Reset: asynchronous assertion; de-assertion is synchronised outside the IP
# (constrained as a synchronous input: recovery / removal checks of the
# flops with asynchronous reset)
set_input_delay -clock PCLK -max $IO_DLY [get_ports PRESETn]
set_input_delay -clock PCLK -min 0.0     [get_ports PRESETn]

#------------------------------------------------------------------------------
# Q-Channel outputs
#   QACTIVE is an asynchronous hint (combinational from PSEL, scl_i, sda_i)
#   to the clock controller, which synchronises it; QACCEPTn / QDENY are
#   flop outputs, synchronised by the controller.
#------------------------------------------------------------------------------
set_output_delay -clock PCLK 0.0 [get_ports {QACTIVE QACCEPTn QDENY}]
set_false_path -to [get_ports {QACTIVE QACCEPTn QDENY}]

#------------------------------------------------------------------------------
# DFT (only with +define+LP_DFT): scan test-enable of the clock gates is
# static in functional mode
#------------------------------------------------------------------------------
if {[llength [get_ports -quiet dft_cg_te]] > 0} {
  set_case_analysis 0 [get_ports dft_cg_te]
}

#------------------------------------------------------------------------------
# Power-gating control (PG_EN = 1): the sequencer outputs (switch enable,
# isolation enable, domain reset) are flop outputs held for >= 1 cycle
# before the next step of the sequence; they are timed as normal paths.
# Power-switch acknowledge chains (if the PDK switch has one) are
# asynchronous and outside this SDC.
#------------------------------------------------------------------------------

# ============================================================================
# Vivado 2023.2 Clock-Domain Crossing (CDC) Constraints for allstar_fm_0
# (implementation only, LATE)
# ============================================================================
# allstar_fm_0 crosses between:
#   - s_axi_aclk : 100 MHz Zynq PS7 FCLK_CLK0 (10 ns)
#   - iq_clk     : 1.536 MHz AD9363A divclk (651 ns)
#
# 1. 2-FF synchronizers (Gray pointers, toggle triggers, ctrl_s1, status_s1):
#    tightly bounded to 8.0 ns -datapath_only (< 1 s_axi_aclk cycle).
# 2. Static AXI configuration words feeding u_*/* DSP multipliers (only
#    changed by user config writes, never during active sample clocks):
#    bounded to 40.0 ns -datapath_only (>16x margin against 651 ns iq_clk).
# ============================================================================

set asl_axi_clk [get_clocks -quiet -of_objects [get_pins -quiet {i_system_wrapper/system_i/allstar_fm_0/s_axi_aclk}]]
set asl_iq_clk  [get_clocks -quiet -of_objects [get_pins -quiet {i_system_wrapper/system_i/allstar_fm_0/iq_clk}]]

set asl_axi_sync_dst [get_cells -quiet -hier -filter { IS_PRIMITIVE && IS_SEQUENTIAL && (
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/ctrl_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/*_tog_s_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/rx_rd_gray_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/tx_wr_gray_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/dtmf_rd_gray_s1_reg* ) }]

set asl_axi_cfg_to_dsp [get_cells -quiet -hier -filter { IS_PRIMITIVE && IS_SEQUENTIAL && (
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_*/* ) }]

set asl_iq_to_axi_dst [get_cells -quiet -hier -filter { IS_PRIMITIVE && IS_SEQUENTIAL && (
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/rx_wr_gray_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/tx_rd_gray_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/dtmf_wr_gray_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/status_s1_reg* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/s_axi_rdata_reg* ) }]

set_max_delay -datapath_only -quiet -from $asl_axi_clk -to $asl_axi_sync_dst   8.0
set_max_delay -datapath_only -quiet -from $asl_axi_clk -to $asl_axi_cfg_to_dsp 40.0
set_max_delay -datapath_only -quiet -from $asl_iq_clk  -to $asl_iq_to_axi_dst  8.0

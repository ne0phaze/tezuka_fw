# ============================================================================
# Timing constraints for the WW7ATS DVB-T RX/TX cores in the Tezuka libre BD
# (added to constrs_1 by integrate_dvbt_rx.tcl step 9; implementation only, LATE)
# ============================================================================
#
# 1. Sample-rate multicycle on the DVB-T core internals
# ----------------------------------------------------
# dvbt_rx_0 / dvbt_tx_0 / xfft_dvbt_2k / xfft_dvbt_tx_2k are clocked by
# util_ad9361_divclk (= the AD9363A sample rate).  ADI constrains that clock
# for the worst case the interface supports (rx_clk 250 MHz -> clk_div_sel_1_s
# 125 MHz / clk_div_sel_0_s 62.5 MHz), but the DVB-T cores only do useful work
# at 6.857143 MSPS (6 MHz DVB-T), i.e. divclk = 6.857 MHz = 145.8 ns period.
# At any other sample rate they must be disabled (CTRL[0]=0): the cores and
# their xfft instances are then held in synchronous reset and the bypass muxes
# pass stock Tezuka IQ, so their internal timing is irrelevant.
#
# The constraint below therefore times every capture element INSIDE the cores
# for 4 divclk periods (32 ns at the 125 MHz worst case) instead of 1.  This
# is still a real setup/hold check with 4.6x margin against the 145.8 ns the
# cores actually see, and it means the DVB-T cores are valid for sample rates
# up to 31.25 MSPS.  It is NOT a false path: everything stays timed.
#
# Paths that end OUTSIDE the cores (bypass muxes -> cs12_8mux, upack/dac
# handshake, AXI wrapper registers) are untouched and keep full-rate timing.
#
# Multicycle N=4 setup / N-1=3 hold keeps the hold check at the launch edge.

set dvbt_iq_clks [get_clocks -quiet -of_objects [get_pins -quiet {i_system_wrapper/system_i/dvbt_rx_0/iq_clk i_system_wrapper/system_i/dvbt_tx_0/iq_clk}]]

set dvbt_core_cells [get_cells -quiet -hier -filter { IS_PRIMITIVE && IS_SEQUENTIAL && (
    NAME =~ i_system_wrapper/system_i/dvbt_rx_0/inst/u_dvbt_rx_core/* ||
    NAME =~ i_system_wrapper/system_i/dvbt_tx_0/inst/u_dvbt_tx_core/* ||
    NAME =~ i_system_wrapper/system_i/xfft_dvbt_2k/* ||
    NAME =~ i_system_wrapper/system_i/xfft_dvbt_tx_2k/* ) }]

# (XDC allows no 'if'; check the applied exceptions with report_exceptions.)
set_multicycle_path -setup 4 -from $dvbt_iq_clks -to $dvbt_core_cells
set_multicycle_path -hold  3 -from $dvbt_iq_clks -to $dvbt_core_cells

# Clock-domain crossings (AXI-Lite <-> divclk) are constrained in vivado/dvbt_cdc.xdc.
# Dual-clock TDP BRAMs (TX PA DPD LUT static write -> iq_clk read, and RX 54-bin
# Channel Tap iq_clk write -> AXI read) are async across their two ports while both
# same-clock paths remain fully timed.
set dvbt_axi_clks [get_clocks -quiet -of_objects [get_pins -quiet {i_system_wrapper/system_i/dvbt_rx_0/s_axi_aclk i_system_wrapper/system_i/dvbt_tx_0/s_axi_aclk}]]
set_false_path -quiet -from $dvbt_axi_clks -through [get_cells -quiet -hier -filter {NAME =~ *dvbt_tx_0*u_tx_dpd_lut/dpd_mem_reg*}] -to $dvbt_iq_clks
set_false_path -quiet -from $dvbt_iq_clks  -through [get_cells -quiet -hier -filter {NAME =~ *dvbt_rx_0*ch_tap_ram_reg*}] -to $dvbt_axi_clks

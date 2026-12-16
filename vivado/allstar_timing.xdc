# ============================================================================
# Sample-rate multicycle constraints for allstar_fm_0 (implementation only, LATE)
# ============================================================================
# ADI constrains util_ad9361_divclk at 125 MHz (8 ns) / 62.5 MHz (16 ns),
# while the AllStar NBFM core operates at 1.536 MSPS (651 ns period -> >80x margin).
# Time every sequential capture element inside allstar_fm_0/inst/u_*/* for 8
# divclk cycles (64 ns at 125 MHz -> still >10x safety margin against 651 ns!).
# (XDC allows no 'if' statements — match exact hierarchy directly.)
# ============================================================================

set asl_iq_clks [get_clocks -quiet -of_objects [get_pins -quiet {i_system_wrapper/system_i/allstar_fm_0/iq_clk}]]

set asl_core_cells [get_cells -quiet -hier -filter { IS_PRIMITIVE && IS_SEQUENTIAL && (
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_cic_decim/* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_fm_demod/* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_ctcss_dcs/* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_dtmf_hw/* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_tone_cw/* ||
    NAME =~ i_system_wrapper/system_i/allstar_fm_0/inst/u_fm_mod/* ) }]

set_multicycle_path -setup 8 -from $asl_iq_clks -to $asl_core_cells
set_multicycle_path -hold  7 -from $asl_iq_clks -to $asl_core_cells

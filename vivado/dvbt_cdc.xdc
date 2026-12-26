# ============================================================================
# Vivado 2023.1 Clock-Domain Crossing (CDC) Constraints for DVB-T RX & TX
# ============================================================================
# Both dvbt_tx_axi (0x43C40000) and dvbt_rx_axi (0x43C30000) cross between:
#   - s_axi_aclk : 100 MHz Zynq PS7 FCLK_CLK0 (10 ns period)
#   - iq_clk     : 6.857143 MHz AD9363A divclk (145.8 ns period)
#
# All multi-bit buses are protected by req/ack toggle handshakes with static
# shadow registers (control) and coherent snapshot banks (telemetry).
# Bounding the datapath delay to 8 ns (< 1 s_axi_aclk cycle) guarantees zero
# skew relative to the 2-FF toggle synchronizers (which carry ASYNC_REG=TRUE).
# ============================================================================

# 1. Single-bit 2-FF toggle synchronizer inputs (max 8 ns datapath-only)
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_ctrl_req_tog_reg}] -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_ctrl_req_iq1_reg}] 8.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_ctrl_ack_iq_reg}]  -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_ctrl_ack_s1_reg}]  8.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_snap_req_axi_reg}] -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_snap_req_iq1_reg}] 8.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_snap_ack_iq_reg}]  -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_snap_ack_s1_reg}]  8.0

# 2. Control shadow buses (s_axi_aclk -> iq_clk, held static while req != ack)
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_*_shadow_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*/iq_*_reg* || NAME =~ *dvbt_*_0*/m_axis_fft_cfg_*_reg*}] 8.0

# 3. Telemetry snapshot buses (iq_clk -> s_axi_aclk, held static while ack == req)
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*/cdc_snap_*_iq_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*/axi_*_snap_reg*}] 8.0

# 4. RX HW FEC clock (50 MHz, MMCM u_fec_mmcm in dvbt_rx_axi) <-> iq_clk, named by register
#    (no clock lookup: the MMCM's derived clock may not exist yet when this file is read).
#    Each crossing ends in a 2-FF synchronizer (ASYNC_REG) or, for the cdc_bus hold register
#    and the TS FIFO's LUT-RAM, is stable for 2+ destination cycles before it is used.
#    15 ns < 1 fec_clk period bounds the gray-pointer skew. These rules take precedence over
#    the sample-rate multicycle in dvbt_timing.xdc.
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/*_fifo/wgray_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/*_fifo/fifo_wgray_r1_reg*}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/*_fifo/rgray_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/*_fifo/fifo_rgray_w1_reg*}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_ts_fifo/gen_lutram.mem_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_ts_fifo/gen_lutram.r_data_reg*}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_cdc_*/cdcbus_hold_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_cdc_*/dst_data_reg*}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_cdc_*/cdcbus_req_reg}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_cdc_*/cdcbus_req_s1_reg}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_cdc_*/cdcbus_ack_reg}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/u_cdc_*/cdcbus_ack_s1_reg}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/rst_q_reg}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/fec_rst_sync_reg*}] 15.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/fec_rst_sync_reg[1]}] -to [get_cells -hier -filter {NAME =~ *dvbt_rx_0*u_dvbt_rx_fec/fec_ready_iq_reg[0]}] 15.0

# 5. Dedicated HW-FEC DVB-T2 & NTSC Audio (100 MHz s_axi_aclk <-> iq_clk) async FIFO gray pointers
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*u_t2_*_fifo/wgray_reg* || NAME =~ *dvbt_rx_0*u_ntsc_aud_fifo/wgray_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*u_t2_*_fifo/fifo_wgray_r1_reg* || NAME =~ *dvbt_rx_0*u_ntsc_aud_fifo/fifo_wgray_r1_reg*}] 8.0
set_max_delay -datapath_only -quiet -from [get_cells -hier -filter {NAME =~ *dvbt_*_0*u_t2_*_fifo/rgray_reg* || NAME =~ *dvbt_rx_0*u_ntsc_aud_fifo/rgray_reg*}] -to [get_cells -hier -filter {NAME =~ *dvbt_*_0*u_t2_*_fifo/fifo_rgray_w1_reg* || NAME =~ *dvbt_rx_0*u_ntsc_aud_fifo/fifo_rgray_w1_reg*}] 8.0

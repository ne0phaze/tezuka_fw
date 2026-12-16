# ============================================================================
# Vivado 2023.2 Block Design Integration Hook for LibreSDR AllStar / EchoLink
# Full-DSP NBFM FPGA Core (rtl/allstar_fm_axi.v @ 0x43C50000, MAGIC="ASLF")
# ============================================================================
# Splices allstar_fm_0 inline onto AD9363A RX1/RX2 & TX1/TX2 at Fs = 1.536 MSPS
# while preserving Maia-SDR waterfall & ADI IIO DMA paths!
#   - Boots safely in bypass / TX-muted mode (CTRL = 0)
#   - Enable via AXI-Lite 0x43C50000 -> full hardware NBFM RX+TX, CTCSS/DCS,
#     8-tone Goertzel DTMF decoder, Morse CW ID, and courtesy tone generator!
# ============================================================================

set ::allstar_fm_script_dir [file dirname [file normalize [info script]]]

proc allstar_disconnect_sink {pin_name} {
    set pin [get_bd_pins -quiet $pin_name]
    if {$pin eq ""} {
        error "allstar_fm: block-design sink pin '$pin_name' not found"
    }
    set net [get_bd_nets -quiet -of_objects $pin]
    if {$net ne ""} {
        disconnect_bd_net $net $pin
    }
}

proc add_allstar_fm_to_tezuka_bd { rtl_dir } {
    # 1. Add Verilog RTL sources
    add_files -norecurse [list \
        "${rtl_dir}/allstar_cic_decim.v" \
        "${rtl_dir}/allstar_fm_demod.v" \
        "${rtl_dir}/allstar_ctcss_dcs.v" \
        "${rtl_dir}/allstar_dtmf_hw.v" \
        "${rtl_dir}/allstar_tone_cw_gen.v" \
        "${rtl_dir}/allstar_fm_mod.v" \
        "${rtl_dir}/allstar_fm_axi.v" \
    ]
    update_compile_order -fileset sources_1

    # 2. Instantiate allstar_fm_axi module reference
    set asl [create_bd_cell -type module -reference allstar_fm_axi allstar_fm_0]

    # 3. Clocks & resets (AXI-Lite: 100 MHz sys_cpu_clk; IQ datapath: util_ad9361_divclk @ 1.536 MHz)
    ad_connect sys_cpu_clk    allstar_fm_0/s_axi_aclk
    ad_connect sys_cpu_resetn allstar_fm_0/s_axi_aresetn
    ad_connect util_ad9361_divclk/clk_out allstar_fm_0/iq_clk
    ad_connect util_ad9361_divclk_reset/peripheral_aresetn allstar_fm_0/iq_rst_n

    # 4. Splice RX1/RX2 inline (pass-through preserves Maia-SDR waterfall & iiod!)
    if {[llength [get_bd_cells -quiet dvbs2_symfront]] > 0} {
        ad_disconnect dvbs2_symfront/re_out     cs12_8mux_chan0/I0
        ad_disconnect dvbs2_symfront/im_out     cs12_8mux_chan0/Q0
        ad_disconnect dvbs2_symfront/strobe_out cs12_8mux_chan0/valid_in
        ad_connect dvbs2_symfront/re_out     allstar_fm_0/rx1_i_in
        ad_connect dvbs2_symfront/im_out     allstar_fm_0/rx1_q_in
        ad_connect dvbs2_symfront/strobe_out allstar_fm_0/rx_strobe_in
    } else {
        ad_disconnect mux_decim_i/data_out  cs12_8mux_chan0/I0
        ad_disconnect mux_decim_q/data_out  cs12_8mux_chan0/Q0
        ad_disconnect mux_decim_i/valid_out cs12_8mux_chan0/valid_in
        ad_connect mux_decim_i/data_out  allstar_fm_0/rx1_i_in
        ad_connect mux_decim_q/data_out  allstar_fm_0/rx1_q_in
        ad_connect mux_decim_i/valid_out allstar_fm_0/rx_strobe_in
    }
    ad_connect util_ad9361_adc_fifo/dout_data_2 allstar_fm_0/rx2_i_in
    ad_connect util_ad9361_adc_fifo/dout_data_3 allstar_fm_0/rx2_q_in

    ad_connect allstar_fm_0/rx_i_out      cs12_8mux_chan0/I0
    ad_connect allstar_fm_0/rx_q_out      cs12_8mux_chan0/Q0
    ad_connect allstar_fm_0/rx_strobe_out cs12_8mux_chan0/valid_in

    # 5. Splice TX1/TX2 inline between util_ad9361_dac_upack and tx_fir_interpolator/dac_fifo
    if {[llength [get_bd_cells -quiet tx_fir_interpolator]] > 0} {
        allstar_disconnect_sink tx_fir_interpolator/data_in_0
        allstar_disconnect_sink tx_fir_interpolator/data_in_1
        allstar_disconnect_sink util_ad9361_dac_upack/fifo_rd_en
        allstar_disconnect_sink dac_fifo_valid_or/Op1

        ad_connect util_ad9361_dac_upack/fifo_rd_data_0 allstar_fm_0/upack_i1_in
        ad_connect util_ad9361_dac_upack/fifo_rd_data_1 allstar_fm_0/upack_q1_in
        ad_connect util_ad9361_dac_upack/fifo_rd_valid  allstar_fm_0/upack_rd_valid
        ad_connect allstar_fm_0/upack_rd_en             util_ad9361_dac_upack/fifo_rd_en

        ad_connect tx_fir_interpolator/valid_out_0      allstar_fm_0/dac_rd_req
        ad_connect allstar_fm_0/dac_i1_out              tx_fir_interpolator/data_in_0
        ad_connect allstar_fm_0/dac_q1_out              tx_fir_interpolator/data_in_1
        ad_connect allstar_fm_0/dac_valid_out           dac_fifo_valid_or/Op1
    } else {
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_data_0
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_data_1
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_0
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_1
        allstar_disconnect_sink util_ad9361_dac_upack/fifo_rd_en

        ad_connect util_ad9361_dac_upack/fifo_rd_data_0 allstar_fm_0/upack_i1_in
        ad_connect util_ad9361_dac_upack/fifo_rd_data_1 allstar_fm_0/upack_q1_in
        ad_connect util_ad9361_dac_upack/fifo_rd_valid  allstar_fm_0/upack_rd_valid
        ad_connect allstar_fm_0/upack_rd_en             util_ad9361_dac_upack/fifo_rd_en

        ad_connect axi_ad9361_dac_fifo/din_valid_0      allstar_fm_0/dac_rd_req
        ad_connect allstar_fm_0/dac_i1_out              axi_ad9361_dac_fifo/din_data_0
        ad_connect allstar_fm_0/dac_q1_out              axi_ad9361_dac_fifo/din_data_1
        ad_connect allstar_fm_0/dac_valid_out           axi_ad9361_dac_fifo/din_valid_in_0
        ad_connect allstar_fm_0/dac_valid_out           axi_ad9361_dac_fifo/din_valid_in_1
    }

    if {[llength [get_bd_pins -quiet axi_ad9361_dac_fifo/din_data_2]] > 0} {
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_data_2
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_data_3
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_2
        allstar_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_3

        ad_connect util_ad9361_dac_upack/fifo_rd_data_2 allstar_fm_0/upack_i2_in
        ad_connect util_ad9361_dac_upack/fifo_rd_data_3 allstar_fm_0/upack_q2_in
        ad_connect allstar_fm_0/dac_i2_out              axi_ad9361_dac_fifo/din_data_2
        ad_connect allstar_fm_0/dac_q2_out              axi_ad9361_dac_fifo/din_data_3
        ad_connect allstar_fm_0/dac_valid_out           axi_ad9361_dac_fifo/din_valid_in_2
        ad_connect allstar_fm_0/dac_valid_out           axi_ad9361_dac_fifo/din_valid_in_3
    }

    # 6. Attach AXI4-Lite slave to PS7 GP0 interconnect at 0x43C50000
    ad_cpu_interconnect 0x43C50000 allstar_fm_0

    # 7. Add CDC & sample-rate multicycle timing constraints (implementation only, LATE)
    set cdc_xdc [file join $::allstar_fm_script_dir "allstar_cdc.xdc"]
    if {[file exists $cdc_xdc] && [llength [get_files -quiet "*allstar_cdc.xdc"]] == 0} {
        add_files -fileset constrs_1 -norecurse $cdc_xdc
        set_property used_in_synthesis false [get_files $cdc_xdc]
        set_property used_in_implementation true [get_files $cdc_xdc]
        set_property processing_order LATE [get_files $cdc_xdc]
    }
    set timing_xdc [file join $::allstar_fm_script_dir "allstar_timing.xdc"]
    if {[file exists $timing_xdc] && [llength [get_files -quiet "*allstar_timing.xdc"]] == 0} {
        add_files -fileset constrs_1 -norecurse $timing_xdc
        set_property used_in_synthesis false [get_files $timing_xdc]
        set_property used_in_implementation true [get_files $timing_xdc]
        set_property processing_order LATE [get_files $timing_xdc]
    }
}

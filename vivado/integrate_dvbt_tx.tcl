# ============================================================================
# Vivado 2023.1 Block Design Integration Hook for LibreSDR DVB-T 2K QPSK TX
# ============================================================================
# Source this Tcl snippet at the end of:
#   F5OEO/maia-sdr/maia-hdl/projects/tezuka/system_bd.tcl
# (with Tezuka's unused DVB-S2 `set dvb "dvb"` disabled to free ~9k LUTs / 60 DSPs,
#  after txfir.tcl and xo_corrector.tcl have run).
#
# What it does:
#   1. Adds rtl/{dvbt_tx_axi.v, dvbt_tx_core.v, dvbt_tx_tps.v, interp3_fir.v}
#      to the Vivado project sources.
#   2. Instantiates Xilinx free xfft:9.1 (2K Pipelined Streaming I/O, Bit-Reversed Order,
#      Scaled 16-bit, FWD_INV=0 IFFT configured via m_axis_fft_cfg = 16'h0AB4).
#   3. Splices dvbt_tx_0 (0x43C40000, MAGIC=0x44565458 "DVTX") inline on TX
#      Channel 0 between util_ad9361_dac_upack and tx_fir_interpolator/dac_fifo.
#      - Boots in bypass mode (CTRL=0) -> stock iio_writedev / dvbt_tx.py unchanged!
#      - Enable via AXI-Lite 0x43C40000 CTRL[0]=1 -> consumes 96 words/sym QPSK
#        dibits from axi_ad9361_dac_dma -> 2K IFFT + GI + 67.6 dB 3x FIR -> DAC!
# ============================================================================

set ::dvbt_tx_script_dir [file dirname [file normalize [info script]]]

proc dvbt_tx_disconnect_sink {pin_name} {
    set pin [get_bd_pins -quiet $pin_name]
    if {$pin eq ""} {
        error "dvbt_tx: block-design sink pin '$pin_name' not found"
    }
    set net [get_bd_nets -quiet -of_objects $pin]
    if {$net ne ""} {
        disconnect_bd_net $net $pin
    }
}

proc add_dvbt_tx_to_tezuka_bd { dvbt_rtl_dir } {
    set t2_unified [expr {[info exists ::env(DVBT_T2_UNIFIED)] && $::env(DVBT_T2_UNIFIED) eq "1"}]
    set t2_hwfec [expr {$t2_unified || ([info exists ::env(DVBT2_HWFEC)] && $::env(DVBT2_HWFEC) eq "1")}]
    # 1. Add Verilog RTL sources for DVB-T / DVB-T2 TX
    set tx_files [list \
        "${dvbt_rtl_dir}/dvbt_tx_axi.v" \
        "${dvbt_rtl_dir}/dvbt_tx_core.v" \
        "${dvbt_rtl_dir}/dvbt_tx_fec.v" \
        "${dvbt_rtl_dir}/dvbt_tx_tps.v" \
        "${dvbt_rtl_dir}/interp3_fir.v" \
        "${dvbt_rtl_dir}/nb_interp_hb.v" \
        "${dvbt_rtl_dir}/tx_dpd_lut.v" \
        "${dvbt_rtl_dir}/dvbt_async_fifo.v" \
    ]
    if {$t2_hwfec} {
        lappend tx_files \
            "${dvbt_rtl_dir}/dvbt2_tx_bbframer.v" \
            "${dvbt_rtl_dir}/dvbt2_tx_fec.v" \
            "${dvbt_rtl_dir}/dvbt2_tx_frame.v" \
            "${dvbt_rtl_dir}/dvbt2_tx_top.v"
    }
    foreach f $tx_files {
        if {[llength [get_files -quiet $f]] == 0} {
            add_files -norecurse $f
        }
    }
    set tx_vhs [list "${dvbt_rtl_dir}/dvbt_2k_prbs_init.vh" "${dvbt_rtl_dir}/dvbt_2k_perm_init.vh"]
    if {$t2_hwfec} {
        lappend tx_vhs \
            "${dvbt_rtl_dir}/dvbt2_tx_tables.vh" \
            "${dvbt_rtl_dir}/dvbt2_frame_tables.vh" \
            "${dvbt_rtl_dir}/dvbt2_p1_rom_init.vh"
    }
    foreach vh $tx_vhs {
        if {[llength [get_files -quiet $vh]] == 0} {
            add_files -norecurse $vh
            set_property file_type {Verilog Header} [get_files $vh]
        }
    }
    set_property include_dirs [concat [get_property include_dirs [current_fileset]] [list "${dvbt_rtl_dir}"]] [current_fileset]
    update_compile_order -fileset sources_1

    # 2. Instantiate free Xilinx 2K IFFT IP (xfft v9.1)
    set xfft_tx [create_bd_cell -type ip -vlnv xilinx.com:ip:xfft:9.1 xfft_dvbt_tx_2k]
    set_property -dict [list \
        CONFIG.transform_length {2048} \
        CONFIG.implementation_options {pipelined_streaming_io} \
        CONFIG.data_format {fixed_point} \
        CONFIG.input_width {16} \
        CONFIG.phase_factor_width {16} \
        CONFIG.scaling_options {scaled} \
        CONFIG.rounding_modes {convergent_rounding} \
        CONFIG.output_ordering {bit_reversed_order} \
        CONFIG.cyclic_prefix_insertion {false} \
        CONFIG.aresetn {true} \
        CONFIG.throttle_scheme {nonrealtime} \
        CONFIG.number_of_stages_using_block_ram_for_data_and_phase_factors {3} \
    ] $xfft_tx
    if {$t2_unified} {
        # Trade +5 free DSP48E1s for ~400 fewer LUTs in Unified Core
        set_property CONFIG.complex_mult_type {use_mults_performance} $xfft_tx
    }

    # 3. Instantiate dvbt_tx_axi module reference
    set dvbt_tx [create_bd_cell -type module -reference dvbt_tx_axi dvbt_tx_0]
    if {$t2_unified} {
        set_property -dict [list CONFIG.ENABLE_T2_HWFEC {1} CONFIG.ENABLE_HW_FEC {1}] $dvbt_tx
        puts "dvbt_tx: DVBT_T2_UNIFIED=1 (Unified 100% HW-FEC DVB-T + DVB-T2 TX, CAP_VER=0x000B037F)"
    } elseif {$t2_hwfec} {
        set_property -dict [list CONFIG.ENABLE_T2_HWFEC {1} CONFIG.ENABLE_HW_FEC {0}] $dvbt_tx
        puts "dvbt_tx: ENABLE_T2_HWFEC=1 (Dedicated 100% HW-FEC DVB-T2 TX, CAP_VER=0x000A017F)"
    }

    # 4. Clocks & resets (xfft_dvbt_tx_2k reset driven directly by dvbt_tx_0/fft_aresetn!)
    ad_connect sys_cpu_clk dvbt_tx_0/s_axi_aclk
    ad_connect sys_cpu_resetn dvbt_tx_0/s_axi_aresetn

    ad_connect util_ad9361_divclk/clk_out dvbt_tx_0/iq_clk
    ad_connect util_ad9361_divclk/clk_out xfft_dvbt_tx_2k/aclk
    ad_connect util_ad9361_divclk_reset/peripheral_aresetn dvbt_tx_0/iq_rst_n
    connect_bd_net [get_bd_pins dvbt_tx_0/fft_aresetn] [get_bd_pins xfft_dvbt_tx_2k/aresetn]

    # 5. Wire dvbt_tx_0 <-> xfft_dvbt_tx_2k AXI4-Stream ports
    connect_bd_net [get_bd_pins dvbt_tx_0/m_axis_fft_cfg_tvalid] [get_bd_pins xfft_dvbt_tx_2k/s_axis_config_tvalid]
    connect_bd_net [get_bd_pins dvbt_tx_0/m_axis_fft_cfg_tdata]  [get_bd_pins xfft_dvbt_tx_2k/s_axis_config_tdata]
    connect_bd_net [get_bd_pins xfft_dvbt_tx_2k/s_axis_config_tready] [get_bd_pins dvbt_tx_0/m_axis_fft_cfg_tready]

    connect_bd_net [get_bd_pins dvbt_tx_0/m_axis_fft_tvalid] [get_bd_pins xfft_dvbt_tx_2k/s_axis_data_tvalid]
    connect_bd_net [get_bd_pins dvbt_tx_0/m_axis_fft_tdata]  [get_bd_pins xfft_dvbt_tx_2k/s_axis_data_tdata]
    connect_bd_net [get_bd_pins dvbt_tx_0/m_axis_fft_tlast]  [get_bd_pins xfft_dvbt_tx_2k/s_axis_data_tlast]
    connect_bd_net [get_bd_pins xfft_dvbt_tx_2k/s_axis_data_tready] [get_bd_pins dvbt_tx_0/m_axis_fft_tready]

    connect_bd_net [get_bd_pins xfft_dvbt_tx_2k/m_axis_data_tvalid] [get_bd_pins dvbt_tx_0/s_axis_fft_tvalid]
    connect_bd_net [get_bd_pins xfft_dvbt_tx_2k/m_axis_data_tdata]  [get_bd_pins dvbt_tx_0/s_axis_fft_tdata]
    connect_bd_net [get_bd_pins xfft_dvbt_tx_2k/m_axis_data_tlast]  [get_bd_pins dvbt_tx_0/s_axis_fft_tlast]
    connect_bd_net [get_bd_pins dvbt_tx_0/s_axis_fft_tready] [get_bd_pins xfft_dvbt_tx_2k/m_axis_data_tready]

    # 6. Splice dvbt_tx_0 inline between util_ad9361_dac_upack and tx_fir_interpolator/dac_fifo_valid_or
    if {[llength [get_bd_cells -quiet tx_fir_interpolator]] > 0} {
        # Boards with the tezuka TX FIR (libre): splice between upack and the FIR.
        dvbt_tx_disconnect_sink tx_fir_interpolator/data_in_0
        dvbt_tx_disconnect_sink tx_fir_interpolator/data_in_1
        dvbt_tx_disconnect_sink util_ad9361_dac_upack/fifo_rd_en
        dvbt_tx_disconnect_sink dac_fifo_valid_or/Op1

        ad_connect util_ad9361_dac_upack/fifo_rd_data_0 dvbt_tx_0/upack_i_in
        ad_connect util_ad9361_dac_upack/fifo_rd_data_1 dvbt_tx_0/upack_q_in
        ad_connect util_ad9361_dac_upack/fifo_rd_valid  dvbt_tx_0/upack_rd_valid
        ad_connect dvbt_tx_0/upack_rd_en                util_ad9361_dac_upack/fifo_rd_en

        ad_connect tx_fir_interpolator/valid_out_0      dvbt_tx_0/dac_rd_req
        ad_connect dvbt_tx_0/dac_i_out                  tx_fir_interpolator/data_in_0
        ad_connect dvbt_tx_0/dac_q_out                  tx_fir_interpolator/data_in_1
        ad_connect dvbt_tx_0/dac_valid_out              dac_fifo_valid_or/Op1
    } else {
        # Boards without it (plutoplus): splice between upack and the DAC FIFO.
        # Stock wiring: dac_fifo/din_valid_0 -> upack/fifo_rd_en,
        # upack/fifo_rd_data_{0,1} -> dac_fifo/din_data_{0,1},
        # upack/fifo_rd_valid -> dac_fifo/din_valid_in_{0,1}.
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_data_0
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_data_1
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_0
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_1
        dvbt_tx_disconnect_sink util_ad9361_dac_upack/fifo_rd_en

        ad_connect util_ad9361_dac_upack/fifo_rd_data_0 dvbt_tx_0/upack_i_in
        ad_connect util_ad9361_dac_upack/fifo_rd_data_1 dvbt_tx_0/upack_q_in
        ad_connect util_ad9361_dac_upack/fifo_rd_valid  dvbt_tx_0/upack_rd_valid
        ad_connect dvbt_tx_0/upack_rd_en                util_ad9361_dac_upack/fifo_rd_en

        ad_connect axi_ad9361_dac_fifo/din_valid_0      dvbt_tx_0/dac_rd_req
        ad_connect dvbt_tx_0/dac_i_out                  axi_ad9361_dac_fifo/din_data_0
        ad_connect dvbt_tx_0/dac_q_out                  axi_ad9361_dac_fifo/din_data_1
        ad_connect dvbt_tx_0/dac_valid_out              axi_ad9361_dac_fifo/din_valid_in_0
        ad_connect dvbt_tx_0/dac_valid_out              axi_ad9361_dac_fifo/din_valid_in_1
    }

    # TX2 (AD9363 DAC channel 2, I1/Q1) for the CTRL[12] channel select.
    # Stock wiring: upack/fifo_rd_data_{2,3} -> dac_fifo/din_data_{2,3} and
    # upack/fifo_rd_valid -> dac_fifo/din_valid_in_{2,3}. In bypass the core
    # passes data_{2,3} straight through and dac_valid_out == fifo_rd_valid,
    # so a disabled core reproduces the stock wiring exactly.
    if {[llength [get_bd_pins -quiet axi_ad9361_dac_fifo/din_data_2]] > 0} {
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_data_2
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_data_3
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_2
        dvbt_tx_disconnect_sink axi_ad9361_dac_fifo/din_valid_in_3

        ad_connect util_ad9361_dac_upack/fifo_rd_data_2 dvbt_tx_0/upack_i2_in
        ad_connect util_ad9361_dac_upack/fifo_rd_data_3 dvbt_tx_0/upack_q2_in
        ad_connect dvbt_tx_0/dac_i2_out                 axi_ad9361_dac_fifo/din_data_2
        ad_connect dvbt_tx_0/dac_q2_out                 axi_ad9361_dac_fifo/din_data_3
        ad_connect dvbt_tx_0/dac_valid_out              axi_ad9361_dac_fifo/din_valid_in_2
        ad_connect dvbt_tx_0/dac_valid_out              axi_ad9361_dac_fifo/din_valid_in_3
    }

    # 7. Attach AXI4-Lite slave to PS7 GP0 interconnect at 0x43C40000
    ad_cpu_interconnect 0x43C40000 dvbt_tx_0

    # 8. Add CDC timing constraints if present alongside this script
    set cdc_xdc [file join $::dvbt_tx_script_dir "dvbt_cdc.xdc"]
    if {[file exists $cdc_xdc] && [llength [get_files -quiet "*dvbt_cdc.xdc"]] == 0} {
        add_files -fileset constrs_1 -norecurse $cdc_xdc
        puts "dvbt_tx: added CDC constraints $cdc_xdc"
    }

    # Sample-rate multicycle (also added by the RX script; needed here for
    # TX-only boards such as plutoplus). Implementation only, LATE.
    set timing_xdc [file join $::dvbt_tx_script_dir "dvbt_timing.xdc"]
    if {[file exists $timing_xdc] && [llength [get_files -quiet "*dvbt_timing.xdc"]] == 0} {
        add_files -fileset constrs_1 -norecurse $timing_xdc
        set_property used_in_synthesis false [get_files $timing_xdc]
        set_property used_in_implementation true [get_files $timing_xdc]
        set_property processing_order LATE [get_files $timing_xdc]
        puts "dvbt_tx: added sample-rate multicycle constraints $timing_xdc"
    }
}

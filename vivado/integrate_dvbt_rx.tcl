# ============================================================================
# Vivado 2023.1 Block Design Integration Hook for LibreSDR Tezuka (maia-hdl)
# ============================================================================
# Source this Tcl snippet at the end of:
#   F5OEO/maia-sdr/maia-hdl/projects/tezuka/system_bd.tcl
# (after dvbs2_symfront and cs12_8mux_chan0 are instantiated, before
#  assign_bd_address / validate_bd_design).
#
# What it does:
#   1. Adds rtl/{dvbt_rx_axi.v, dvbt_rx_core.v, gi_sync.v, pilot_eq.v,
#      sym_deinterleaver.v, dvbt_2k_prbs_init.vh, dvbt_2k_perm_init.vh}
#      to the Vivado project sources.
#   2. Instantiates Xilinx free xfft:9.1 (2K Pipelined Streaming I/O,
#      Natural Order, Scaled fixed-point 16-bit).
#   3. Instantiates dvbt_rx_axi inline on RX Channel 0 between
#      dvbs2_symfront (or mux_decim_{i,q}) and cs12_8mux_chan0.
#      - Boots in bypass mode (CTRL=0) -> stock Tezuka/iio_readdev unchanged!
#      - Enable via AXI-Lite 0x43C30000 CTRL=1 -> streams packed 8-bit DVB-T
#        soft bits through util_ad9361_adc_pack -> axi_ad9361_adc_dma -> DDR3!
# ============================================================================

set ::dvbt_rx_script_dir [file dirname [file normalize [info script]]]

proc add_dvbt_rx_to_tezuka_bd { dvbt_rtl_dir } {
    set t2_unified [expr {[info exists ::env(DVBT_T2_UNIFIED)] && $::env(DVBT_T2_UNIFIED) eq "1"}]
    set t2_repeater [expr {$t2_unified || ([info exists ::env(DVBT2_REPEATER)] && $::env(DVBT2_REPEATER) eq "1")}]
    set t2_hwfec [expr {$t2_repeater || ([info exists ::env(DVBT2_HWFEC)] && $::env(DVBT2_HWFEC) eq "1")}]
    # 1. Add Verilog RTL sources + Verilog header (.vh) files
    set rx_files [list \
        "${dvbt_rtl_dir}/nb_decim_hb.v" \
        "${dvbt_rtl_dir}/decim3_fir.v" \
        "${dvbt_rtl_dir}/ntsc_rx_dsp.v" \
        "${dvbt_rtl_dir}/dvbt2_p1_sync.v" \
        "${dvbt_rtl_dir}/dvbt_rx_axi.v" \
        "${dvbt_rtl_dir}/dvbt_rx_core.v" \
        "${dvbt_rtl_dir}/dvbt_rx_depunc.v" \
        "${dvbt_rtl_dir}/dvbt_rx_viterbi.v" \
        "${dvbt_rtl_dir}/dvbt_rx_sync_forney.v" \
        "${dvbt_rtl_dir}/dvbt_rx_rs204.v" \
        "${dvbt_rtl_dir}/dvbt_rx_fec.v" \
        "${dvbt_rtl_dir}/dvbt_async_fifo.v" \
        "${dvbt_rtl_dir}/dvbt_cdc_bus.v" \
        "${dvbt_rtl_dir}/gi_sync.v" \
        "${dvbt_rtl_dir}/pilot_eq.v" \
        "${dvbt_rtl_dir}/dvbt_qam_demap.v" \
        "${dvbt_rtl_dir}/sym_deinterleaver.v" \
    ]
    if {$t2_hwfec} {
        lappend rx_files \
            "${dvbt_rtl_dir}/dvbt2_rx_demod.v" \
            "${dvbt_rtl_dir}/dvbt2_rx_ldpc.v" \
            "${dvbt_rtl_dir}/dvbt2_rx_bch.v" \
            "${dvbt_rtl_dir}/dvbt2_rx_top.v"
    }
    foreach f $rx_files {
        if {[llength [get_files -quiet $f]] == 0} {
            add_files -norecurse $f
        }
    }
    set rx_vhs [list \
        "${dvbt_rtl_dir}/dvbt_2k_prbs_init.vh" \
        "${dvbt_rtl_dir}/dvbt_2k_perm_init.vh" \
        "${dvbt_rtl_dir}/dvbt_2k_slot_init.vh" \
        "${dvbt_rtl_dir}/dvbt2_qsin_lut.vh" \
        "${dvbt_rtl_dir}/ntsc_atan_rom.vh" \
    ]
    if {$t2_hwfec} {
        lappend rx_vhs \
            "${dvbt_rtl_dir}/dvbt2_tx_tables.vh" \
            "${dvbt_rtl_dir}/dvbt2_frame_tables.vh" \
            "${dvbt_rtl_dir}/dvbt2_rx_tables.vh" \
            "${dvbt_rtl_dir}/dvbt2_ldpc_rx_tables.vh"
    }
    foreach vh $rx_vhs {
        if {[llength [get_files -quiet $vh]] == 0} {
            add_files -norecurse $vh
            set_property file_type {Verilog Header} [get_files $vh]
        }
    }
    set_property include_dirs [concat [get_property include_dirs [current_fileset]] [list "${dvbt_rtl_dir}"]] [current_fileset]
    update_compile_order -fileset sources_1

    # 2. Instantiate free Xilinx 2K FFT IP (xfft v9.1)
    set xfft_dvbt [create_bd_cell -type ip -vlnv xilinx.com:ip:xfft:9.1 xfft_dvbt_2k]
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
    ] $xfft_dvbt
    if {$t2_unified} {
        # Trade +5 free DSP48E1s for ~400 fewer LUTs in Unified Core (201 -> 211/220 DSPs)
        set_property CONFIG.complex_mult_type {use_mults_performance} $xfft_dvbt
    }

    # 3. Instantiate dvbt_rx_axi module reference (FFT_IN_BITREV=1 matches bit_reversed_order -> -2 BRAM36!)
    set dvbt_rx [create_bd_cell -type module -reference dvbt_rx_axi dvbt_rx_0]
    if {$t2_repeater} {
        set_property -dict [list CONFIG.FFT_IN_BITREV {1} CONFIG.ENABLE_T2_HWFEC {1} CONFIG.ENABLE_HW_FEC {1} CONFIG.ENABLE_DVBT_DEMOD {1}] $dvbt_rx
        puts "dvbt_rx: Hybrid Core v2 Repeater (100% HW-FEC DVB-T + 100% HW-FEC DVB-T2 + NTSC, CAP_VER=0x000B03FF)"
    } elseif {$t2_hwfec} {
        set_property -dict [list CONFIG.FFT_IN_BITREV {1} CONFIG.ENABLE_T2_HWFEC {1} CONFIG.ENABLE_HW_FEC {0} CONFIG.ENABLE_DVBT_DEMOD {0}] $dvbt_rx
        puts "dvbt_rx: ENABLE_T2_HWFEC=1 (Dedicated 100% HW-FEC DVB-T2 RX, CAP_VER=0x000A01FF)"
    } else {
        set_property CONFIG.FFT_IN_BITREV {1} $dvbt_rx
    }

    # 4. Clocks & resets
    # AXI-Lite: 100 MHz sys_cpu_clk; IQ datapath & xfft: util_ad9361_divclk/clk_out (6.857 MHz)
    ad_connect sys_cpu_clk dvbt_rx_0/s_axi_aclk
    ad_connect sys_cpu_resetn dvbt_rx_0/s_axi_aresetn

    ad_connect util_ad9361_divclk/clk_out dvbt_rx_0/iq_clk
    ad_connect util_ad9361_divclk/clk_out xfft_dvbt_2k/aclk
    ad_connect util_ad9361_divclk_reset/peripheral_aresetn dvbt_rx_0/iq_rst_n
    connect_bd_net [get_bd_pins dvbt_rx_0/fft_aresetn] [get_bd_pins xfft_dvbt_2k/aresetn]

    # 5. Wire dvbt_rx_0 <-> xfft_dvbt_2k AXI4-Stream ports
    connect_bd_net [get_bd_pins dvbt_rx_0/m_axis_fft_cfg_tvalid] [get_bd_pins xfft_dvbt_2k/s_axis_config_tvalid]
    connect_bd_net [get_bd_pins dvbt_rx_0/m_axis_fft_cfg_tdata]  [get_bd_pins xfft_dvbt_2k/s_axis_config_tdata]
    connect_bd_net [get_bd_pins xfft_dvbt_2k/s_axis_config_tready] [get_bd_pins dvbt_rx_0/m_axis_fft_cfg_tready]

    connect_bd_net [get_bd_pins dvbt_rx_0/m_axis_fft_tvalid] [get_bd_pins xfft_dvbt_2k/s_axis_data_tvalid]
    connect_bd_net [get_bd_pins dvbt_rx_0/m_axis_fft_tdata]  [get_bd_pins xfft_dvbt_2k/s_axis_data_tdata]
    connect_bd_net [get_bd_pins dvbt_rx_0/m_axis_fft_tlast]  [get_bd_pins xfft_dvbt_2k/s_axis_data_tlast]
    connect_bd_net [get_bd_pins xfft_dvbt_2k/s_axis_data_tready] [get_bd_pins dvbt_rx_0/m_axis_fft_tready]

    connect_bd_net [get_bd_pins xfft_dvbt_2k/m_axis_data_tvalid] [get_bd_pins dvbt_rx_0/s_axis_fft_tvalid]
    connect_bd_net [get_bd_pins xfft_dvbt_2k/m_axis_data_tdata]  [get_bd_pins dvbt_rx_0/s_axis_fft_tdata]
    connect_bd_net [get_bd_pins xfft_dvbt_2k/m_axis_data_tlast]  [get_bd_pins dvbt_rx_0/s_axis_fft_tlast]
    connect_bd_net [get_bd_pins dvbt_rx_0/s_axis_fft_tready] [get_bd_pins xfft_dvbt_2k/m_axis_data_tready]

    # 6. Splice dvbt_rx_0 inline on RX Channel 0:
    #    - With dvbs2_symfront (fishball7020): dvbs2_symfront -> dvbt_rx_0 -> cs12_8mux_chan0
    #    - With Maia (stock libre/plutoskyr2): mux_decim_{i,q} -> dvbt_rx_0 -> cs12_8mux_chan0
    #    - Maia-free (DISABLE_MAIA=1):         util_ad9361_adc_fifo -> dvbt_rx_0 -> util_ad9361_adc_pack
    if {[llength [get_bd_cells -quiet dvbs2_symfront]] > 0} {
        ad_disconnect dvbs2_symfront/re_out     cs12_8mux_chan0/I0
        ad_disconnect dvbs2_symfront/im_out     cs12_8mux_chan0/Q0
        ad_disconnect dvbs2_symfront/strobe_out cs12_8mux_chan0/valid_in
        if {[llength [get_bd_cells -quiet cs12_8mux_chan1]] > 0} {
            ad_disconnect dvbs2_symfront/strobe_out cs12_8mux_chan1/valid_in
        }
        ad_connect dvbs2_symfront/re_out     dvbt_rx_0/re_in
        ad_connect dvbs2_symfront/im_out     dvbt_rx_0/im_in
        ad_connect dvbs2_symfront/strobe_out dvbt_rx_0/strobe_in

        ad_connect dvbt_rx_0/re_out     cs12_8mux_chan0/I0
        ad_connect dvbt_rx_0/im_out     cs12_8mux_chan0/Q0
        ad_connect dvbt_rx_0/strobe_out cs12_8mux_chan0/valid_in
        if {[llength [get_bd_cells -quiet cs12_8mux_chan1]] > 0} {
            ad_connect dvbt_rx_0/strobe_out cs12_8mux_chan1/valid_in
        }
    } elseif {[llength [get_bd_cells -quiet mux_decim_i]] > 0} {
        ad_disconnect mux_decim_i/data_out  cs12_8mux_chan0/I0
        ad_disconnect mux_decim_q/data_out  cs12_8mux_chan0/Q0
        ad_disconnect mux_decim_i/valid_out cs12_8mux_chan0/valid_in
        if {[llength [get_bd_cells -quiet cs12_8mux_chan1]] > 0} {
            ad_disconnect mux_decim_i/valid_out cs12_8mux_chan1/valid_in
        }
        ad_connect mux_decim_i/data_out  dvbt_rx_0/re_in
        ad_connect mux_decim_q/data_out  dvbt_rx_0/im_in
        ad_connect mux_decim_i/valid_out dvbt_rx_0/strobe_in

        ad_connect dvbt_rx_0/re_out     cs12_8mux_chan0/I0
        ad_connect dvbt_rx_0/im_out     cs12_8mux_chan0/Q0
        ad_connect dvbt_rx_0/strobe_out cs12_8mux_chan0/valid_in
        if {[llength [get_bd_cells -quiet cs12_8mux_chan1]] > 0} {
            ad_connect dvbt_rx_0/strobe_out cs12_8mux_chan1/valid_in
        }
    } elseif {[llength [get_bd_cells -quiet iq_xo_corrector]] > 0} {
        # Maia-free LibreSDR path: iq_xo_corrector -> dvbt_rx_0 -> util_ad9361_adc_pack
        ad_disconnect iq_xo_corrector/rx_i0_out   util_ad9361_adc_pack/fifo_wr_data_0
        ad_disconnect iq_xo_corrector/rx_q0_out   util_ad9361_adc_pack/fifo_wr_data_1
        ad_disconnect iq_xo_corrector/rx_valid_out util_ad9361_adc_pack/fifo_wr_en

        ad_connect iq_xo_corrector/rx_i0_out    dvbt_rx_0/re_in
        ad_connect iq_xo_corrector/rx_q0_out    dvbt_rx_0/im_in
        ad_connect iq_xo_corrector/rx_valid_out dvbt_rx_0/strobe_in

        ad_connect dvbt_rx_0/re_out     util_ad9361_adc_pack/fifo_wr_data_0
        ad_connect dvbt_rx_0/im_out     util_ad9361_adc_pack/fifo_wr_data_1
        ad_connect dvbt_rx_0/strobe_out util_ad9361_adc_pack/fifo_wr_en
    } else {
        # Maia-free direct path (e.g. plutoskyr2): util_ad9361_adc_fifo -> dvbt_rx_0 -> util_ad9361_adc_pack
        ad_disconnect util_ad9361_adc_fifo/dout_data_0 util_ad9361_adc_pack/fifo_wr_data_0
        ad_disconnect util_ad9361_adc_fifo/dout_data_1 util_ad9361_adc_pack/fifo_wr_data_1
        ad_disconnect util_ad9361_adc_fifo/dout_valid_0 util_ad9361_adc_pack/fifo_wr_en

        ad_connect util_ad9361_adc_fifo/dout_data_0  dvbt_rx_0/re_in
        ad_connect util_ad9361_adc_fifo/dout_data_1  dvbt_rx_0/im_in
        ad_connect util_ad9361_adc_fifo/dout_valid_0 dvbt_rx_0/strobe_in

        ad_connect dvbt_rx_0/re_out     util_ad9361_adc_pack/fifo_wr_data_0
        ad_connect dvbt_rx_0/im_out     util_ad9361_adc_pack/fifo_wr_data_1
        ad_connect dvbt_rx_0/strobe_out util_ad9361_adc_pack/fifo_wr_en
    }

    # RX2 samples (AD9363 channel 2, same divclk strobe as channel 1) for the
    # CTRL[5] channel select.
    if {[llength [get_bd_cells -quiet iq_xo_corrector]] > 0 && [llength [get_bd_cells -quiet mux_decim_i]] == 0} {
        ad_connect iq_xo_corrector/rx_i1_out dvbt_rx_0/re2_in
        ad_connect iq_xo_corrector/rx_q1_out dvbt_rx_0/im2_in
    } else {
        ad_connect util_ad9361_adc_fifo/dout_data_2 dvbt_rx_0/re2_in
        ad_connect util_ad9361_adc_fifo/dout_data_3 dvbt_rx_0/im2_in
    }

    # 7. Attach AXI4-Lite slave to PS7 GP0 interconnect at 0x43C30000 via ADI helper
    ad_cpu_interconnect 0x43C30000 dvbt_rx_0

    # 8. Add CDC timing constraints if present alongside this script
    set cdc_xdc [file join $::dvbt_rx_script_dir "dvbt_cdc.xdc"]
    if {[file exists $cdc_xdc] && [llength [get_files -quiet "*dvbt_cdc.xdc"]] == 0} {
        add_files -fileset constrs_1 -norecurse $cdc_xdc
        puts "dvbt_rx: added CDC constraints $cdc_xdc"
    }

    # 9. Sample-rate multicycle on the DVB-T core internals (dvbt_timing.xdc).
    #    divclk = sample rate; ADI constrains it at 125 MHz, the cores run at
    #    6.857 MSPS. Implementation only: the cells exist by name only in the
    #    full netlist (the cores are synthesized out of context).
    set timing_xdc [file join $::dvbt_rx_script_dir "dvbt_timing.xdc"]
    if {![file exists $timing_xdc]} {
        error "dvbt_rx: required timing constraints missing: $timing_xdc"
    }
    if {[llength [get_files -quiet "*dvbt_timing.xdc"]] == 0} {
        add_files -fileset constrs_1 -norecurse $timing_xdc
        set_property used_in_synthesis false [get_files $timing_xdc]
        set_property used_in_implementation true [get_files $timing_xdc]
        set_property processing_order LATE [get_files $timing_xdc]
        puts "dvbt_rx: added sample-rate multicycle constraints $timing_xdc"
    }
}

# Call after the project's OOC runs exist (after ADI's adi_project, before
# adi_project_run). Vivado 2023.1 on Windows crashed (EXCEPTION_ACCESS_VIOLATION)
# synthesizing dvbt_rx_0 with the default directive; RuntimeOptimized avoids it.
# scripts/build_bitstream.sh calls this; the timing-clean 2023.2 builds used it.
proc set_dvbt_rx_synth_options {} {
    set pre_tcl [file join $::dvbt_rx_script_dir "t2_synth_pre.tcl"]
    set t2_unified [expr {[info exists ::env(DVBT_T2_UNIFIED)] && $::env(DVBT_T2_UNIFIED) eq "1"}]
    foreach r [get_runs -quiet -filter {NAME =~ "*_dvbt_rx_0_*synth_1"}] {
        if {$t2_unified} {
            set_property STEPS.SYNTH_DESIGN.ARGS.DIRECTIVE AreaOptimized_high $r
            set_property STEPS.SYNTH_DESIGN.ARGS.RESOURCE_SHARING on $r
            puts "DVB-T RX: $r -> synth directive AreaOptimized_high, resource_sharing=on (Unified Core)"
        } else {
            set_property STEPS.SYNTH_DESIGN.ARGS.DIRECTIVE RuntimeOptimized $r
            puts "DVB-T RX: $r -> synth directive RuntimeOptimized"
        }
        if {[file exists $pre_tcl]} {
            set_property STEPS.SYNTH_DESIGN.TCL.PRE $pre_tcl $r
        }
    }
    if {$t2_unified} {
        foreach r [get_runs -quiet -filter {NAME =~ "*_dvbt_tx_0_*synth_1" || NAME =~ "*_axi_ad9361_*synth_1" || NAME =~ "*_vctcxo_lock_*synth_1"}] {
            set_property STEPS.SYNTH_DESIGN.ARGS.DIRECTIVE AreaOptimized_high $r
            set_property STEPS.SYNTH_DESIGN.ARGS.RESOURCE_SHARING on $r
            puts "DVB-T Unified: $r -> synth directive AreaOptimized_high, resource_sharing=on"
        }
    }
    set impl [get_runs -quiet impl_1]
    if {$impl ne "" && $t2_unified} {
        set_property STEPS.OPT_DESIGN.ARGS.DIRECTIVE ExploreArea $impl
        set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE WLDrivenBlockPlacement $impl
        set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true $impl
        set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $impl
        set_property STEPS.ROUTE_DESIGN.ARGS.DIRECTIVE Explore $impl
        set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true $impl
        set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $impl
        set _pre_bit_tcl [file join $::dvbt_rx_script_dir "post_physopt_route_fix.tcl"]
        if {[file exists $_pre_bit_tcl]} {
            set_property STEPS.WRITE_BITSTREAM.TCL.PRE $_pre_bit_tcl $impl
        }
        puts "DVB-T Unified: impl_1 -> opt ExploreArea, place/route Explore, phys_opt AggressiveExplore"
    }
    # xc7z010 (Pluto+, -1 speed grade, ~80% LUT / 96% DSP): the stock 125 MHz
    # adc_fifo -> cs12_8mux_chan0 path (9 logic levels) has almost no slack and
    # missed by 66-108 ps with the default Explore placement once the TX2
    # channel-select muxes were added; post-route phys_opt alone could not fix
    # it. Timing-driven placement + aggressive routing closes it
    # (WNS +0.085 ns, WHS +0.009 ns in the trial run).
    set impl [get_runs -quiet impl_1]
    if {$impl ne "" && [string match "xc7z010*" [get_property PART [current_project]]]} {
        set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE ExtraTimingOpt $impl
        set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $impl
        set_property STEPS.ROUTE_DESIGN.ARGS.DIRECTIVE AggressiveExplore $impl
        set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true $impl
        set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $impl
        puts "DVB-T: impl_1 on [get_property PART [current_project]] -> place ExtraTimingOpt, route/phys_opt AggressiveExplore"
    }
}

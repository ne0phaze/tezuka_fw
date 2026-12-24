// ITU-T H.265 / HEVC Annex-B BitWriter and Parameter Set / Slice Header generation

pub struct BitWriter {
    pub buf: Vec<u8>,
    cur: u8,
    bits: u8,
}

impl BitWriter {
    pub fn new(cap: usize) -> Self {
        Self { buf: Vec::with_capacity(cap), cur: 0, bits: 0 }
    }

    #[inline]
    pub fn write_bit(&mut self, b: u32) {
        self.cur = (self.cur << 1) | ((b & 1) as u8);
        self.bits += 1;
        if self.bits == 8 {
            self.buf.push(self.cur);
            self.cur = 0;
            self.bits = 0;
        }
    }

    #[inline]
    pub fn write_bits(&mut self, val: u32, n: u8) {
        for i in (0..n).rev() {
            self.write_bit((val >> i) & 1);
        }
    }

    pub fn write_ue(&mut self, val: u32) {
        let code = val + 1;
        let len = 32 - code.leading_zeros() as u8;
        if len > 1 {
            self.write_bits(0, len - 1);
        }
        self.write_bits(code, len);
    }

    pub fn write_se(&mut self, val: i32) {
        let code = if val > 0 {
            (val as u32) * 2 - 1
        } else {
            ((-val) as u32) * 2
        };
        self.write_ue(code);
    }

    pub fn write_rbsp_trailing_bits(&mut self) {
        self.write_bit(1);
        while self.bits != 0 {
            self.write_bit(0);
        }
    }

    pub fn write_byte_alignment(&mut self) {
        self.write_bit(1);
        while self.bits != 0 {
            self.write_bit(0);
        }
    }
}

/// Append a complete Annex-B NAL unit (4-byte start code + 2-byte HEVC NAL header + EPB-escaped RBSP).
pub fn emit_nal(out: &mut Vec<u8>, nal_type: u8, rbsp: &[u8]) {
    out.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
    out.push((nal_type & 0x3F) << 1);
    out.push(0x01); // nuh_layer_id = 0, nuh_temporal_id_plus1 = 1
    let mut zeros = 0u32;
    for &b in rbsp {
        if zeros >= 2 && b <= 0x03 {
            out.push(0x03);
            zeros = 0;
        }
        out.push(b);
        if b == 0 {
            zeros += 1;
        } else {
            zeros = 0;
        }
    }
}

/// Emit Access Unit Delimiter (NAL type 35). pic_type: 0=I, 1=P/I
pub fn emit_aud(out: &mut Vec<u8>, is_idr: bool) {
    let pic_type: u8 = if is_idr { 0 } else { 1 };
    let b = (pic_type << 5) | 0x10; // rbsp_trailing_bits immediately after 3-bit pic_type
    emit_nal(out, 35, &[b]);
}

fn write_profile_tier_level(bw: &mut BitWriter, level_idc: u8) {
    bw.write_bits(0, 2); // general_profile_space
    bw.write_bit(0);     // general_tier_flag
    bw.write_bits(1, 5); // general_profile_idc = 1 (Main)
    bw.write_bits(0x6000_0000, 32); // profile_compatibility_flag[1..2]
    bw.write_bit(1);     // general_progressive_source_flag
    bw.write_bit(0);     // general_interlaced_source_flag
    bw.write_bit(1);     // general_non_packed_constraint_flag
    bw.write_bit(1);     // general_frame_only_constraint_flag
    bw.write_bits(0, 32);
    bw.write_bits(0, 12); // remaining 44 reserved zero bits
    bw.write_bits(level_idc as u32, 8);
}

pub fn level_idc_for_res(w: usize, h: usize) -> u8 {
    let samples = w * h;
    if samples <= 983_040 { 93 }         // Level 3.1 (<=720p30)
    else if samples <= 2_228_224 { 120 } // Level 4.0 (<=1080p30)
    else { 150 }                         // Level 5.0 (<=1440p/4K)
}

pub fn emit_vps(out: &mut Vec<u8>, level_idc: u8) {
    let mut bw = BitWriter::new(32);
    bw.write_bits(0, 4);      // vps_video_parameter_set_id
    bw.write_bit(1);          // vps_base_layer_internal_flag
    bw.write_bit(1);          // vps_base_layer_available_flag
    bw.write_bits(0, 6);      // vps_max_layers_minus1
    bw.write_bits(0, 3);      // vps_max_sub_layers_minus1
    bw.write_bit(1);          // vps_temporal_id_nesting_flag
    bw.write_bits(0xFFFF, 16);
    write_profile_tier_level(&mut bw, level_idc);
    bw.write_bit(0);          // vps_sub_layer_ordering_info_present_flag
    bw.write_ue(1);           // vps_max_dec_pic_buffering_minus1[0]
    bw.write_ue(0);           // vps_max_num_reorder_pics[0]
    bw.write_ue(0);           // vps_max_latency_increase_plus1[0]
    bw.write_bits(0, 6);      // vps_max_layer_id
    bw.write_ue(0);           // vps_num_layer_sets_minus1
    bw.write_bit(0);          // vps_timing_info_present_flag
    bw.write_bit(0);          // vps_extension_flag
    bw.write_rbsp_trailing_bits();
    emit_nal(out, 32, &bw.buf);
}

pub fn emit_sps(out: &mut Vec<u8>, disp_w: usize, disp_h: usize, coded_w: usize, coded_h: usize, fps: u32, level_idc: u8) {
    let mut bw = BitWriter::new(64);
    bw.write_bits(0, 4);      // sps_video_parameter_set_id
    bw.write_bits(0, 3);      // sps_max_sub_layers_minus1
    bw.write_bit(1);          // sps_temporal_id_nesting_flag
    write_profile_tier_level(&mut bw, level_idc);
    bw.write_ue(0);           // sps_seq_parameter_set_id
    bw.write_ue(1);           // chroma_format_idc = 1 (4:2:0)
    bw.write_ue(coded_w as u32);
    bw.write_ue(coded_h as u32);
    if coded_w != disp_w || coded_h != disp_h {
        bw.write_bit(1);
        bw.write_ue(0);
        bw.write_ue(((coded_w - disp_w) / 2) as u32);
        bw.write_ue(0);
        bw.write_ue(((coded_h - disp_h) / 2) as u32);
    } else {
        bw.write_bit(0);
    }
    bw.write_ue(0);           // bit_depth_luma_minus8
    bw.write_ue(0);           // bit_depth_chroma_minus8
    bw.write_ue(4);           // log2_max_pic_order_cnt_lsb_minus4 (8-bit POC)
    bw.write_bit(0);          // sps_sub_layer_ordering_info_present_flag
    bw.write_ue(1);           // sps_max_dec_pic_buffering_minus1[0]
    bw.write_ue(0);           // sps_max_num_reorder_pics[0]
    bw.write_ue(0);           // sps_max_latency_increase_plus1[0]
    bw.write_ue(0);           // log2_min_luma_coding_block_size_minus3 (MinCbSizeY = 8)
    bw.write_ue(1);           // log2_diff_max_min_luma_coding_block_size (CtbSizeY = 16)
    bw.write_ue(0);           // log2_min_luma_transform_block_size_minus2 (MinTbSizeY = 4)
    bw.write_ue(2);           // log2_diff_max_min_luma_transform_block_size (MaxTbSizeY = 16)
    bw.write_ue(0);           // max_transform_hierarchy_depth_inter = 0
    bw.write_ue(0);           // max_transform_hierarchy_depth_intra = 0
    bw.write_bit(0);          // scaling_list_enabled_flag
    bw.write_bit(0);          // amp_enabled_flag
    bw.write_bit(0);          // sample_adaptive_offset_enabled_flag
    bw.write_bit(0);          // pcm_enabled_flag
    bw.write_ue(1);           // num_short_term_ref_pic_sets = 1
    // st_ref_pic_set(0): single negative reference frame at delta_poc = -1
    bw.write_ue(1);           // num_negative_pics
    bw.write_ue(0);           // num_positive_pics
    bw.write_ue(0);           // delta_poc_s0_minus1[0] => -1
    bw.write_bit(1);          // used_by_curr_pic_s0_flag[0]
    bw.write_bit(0);          // long_term_ref_pics_present_flag
    bw.write_bit(0);          // sps_temporal_mvp_enabled_flag
    bw.write_bit(0);          // strong_intra_smoothing_enabled_flag
    // VUI parameters (BT.709 + timing info)
    bw.write_bit(1);          // vui_parameters_present_flag
    bw.write_bit(1);          // aspect_ratio_info_present_flag
    bw.write_bits(1, 8);      // aspect_ratio_idc = 1 (1:1)
    bw.write_bit(0);          // overscan_info_present_flag
    bw.write_bit(1);          // video_signal_type_present_flag
    bw.write_bits(5, 3);      // video_format = unspecified
    bw.write_bit(0);          // video_full_range_flag = 0 (TV range)
    bw.write_bit(1);          // colour_description_present_flag
    bw.write_bits(1, 8);      // colour_primaries = BT.709
    bw.write_bits(1, 8);      // transfer_characteristics = BT.709
    bw.write_bits(1, 8);      // matrix_coeffs = BT.709
    bw.write_bit(0);          // chroma_loc_info_present_flag
    bw.write_bit(0);          // neutral_chroma_indication_flag
    bw.write_bit(0);          // field_seq_flag
    bw.write_bit(0);          // frame_field_info_present_flag
    bw.write_bit(0);          // default_display_window_flag
    bw.write_bit(1);          // vui_timing_info_present_flag
    bw.write_bits(1, 32);     // vui_num_units_in_tick
    bw.write_bits(fps.max(1), 32); // vui_time_scale
    bw.write_bit(1);          // vui_poc_proportional_to_timing_flag
    bw.write_ue(0);           // vui_num_ticks_poc_diff_one_minus1
    bw.write_bit(0);          // vui_hrd_parameters_present_flag
    bw.write_bit(0);          // bitstream_restriction_flag
    bw.write_bit(0);          // sps_extension_present_flag
    bw.write_rbsp_trailing_bits();
    emit_nal(out, 33, &bw.buf);
}

pub fn emit_pps(out: &mut Vec<u8>) {
    let mut bw = BitWriter::new(32);
    bw.write_ue(0);           // pps_pic_parameter_set_id
    bw.write_ue(0);           // pps_seq_parameter_set_id
    bw.write_bit(0);          // dependent_slice_segments_enabled_flag
    bw.write_bit(0);          // output_flag_present_flag
    bw.write_bits(0, 3);      // num_extra_slice_header_bits
    bw.write_bit(0);          // sign_data_hiding_enabled_flag
    bw.write_bit(0);          // cabac_init_present_flag
    bw.write_ue(0);           // num_ref_idx_l0_default_active_minus1
    bw.write_ue(0);           // num_ref_idx_l1_default_active_minus1
    bw.write_se(0);           // init_qp_minus26
    bw.write_bit(0);          // constrained_intra_pred_flag
    bw.write_bit(0);          // transform_skip_enabled_flag
    bw.write_bit(1);          // cu_qp_delta_enabled_flag
    bw.write_ue(0);           // diff_cu_qp_delta_depth (16x16 CTU level)
    bw.write_se(0);           // pps_cb_qp_offset
    bw.write_se(0);           // pps_cr_qp_offset
    bw.write_bit(0);          // pps_slice_chroma_qp_offsets_present_flag
    bw.write_bit(0);          // weighted_pred_flag
    bw.write_bit(0);          // weighted_bipred_flag
    bw.write_bit(0);          // transquant_bypass_enabled_flag
    bw.write_bit(0);          // tiles_enabled_flag
    bw.write_bit(0);          // entropy_coding_sync_enabled_flag
    bw.write_bit(0);          // pps_loop_filter_across_slices_enabled_flag
    bw.write_bit(1);          // deblocking_filter_control_present_flag
    bw.write_bit(0);          // deblocking_filter_override_enabled_flag
    bw.write_bit(1);          // pps_deblocking_filter_disabled_flag = 1 (zero encoder/decoder drift, faster)
    bw.write_bit(0);          // pps_scaling_list_data_present_flag
    bw.write_bit(0);          // lists_modification_present_flag
    bw.write_ue(0);           // log2_parallel_merge_level_minus2
    bw.write_bit(0);          // slice_segment_header_extension_present_flag
    bw.write_bit(0);          // pps_extension_present_flag
    bw.write_rbsp_trailing_bits();
    emit_nal(out, 34, &bw.buf);
}

pub fn write_slice_header(bw: &mut BitWriter, is_idr: bool, poc: u32, slice_qp: i32) {
    bw.write_bit(1);          // first_slice_segment_in_pic_flag
    if is_idr {
        bw.write_bit(0);      // no_output_of_prior_pics_flag
    }
    bw.write_ue(0);           // slice_pic_parameter_set_id
    bw.write_ue(if is_idr { 2 } else { 1 }); // slice_type: 2=I, 1=P
    if !is_idr {
        bw.write_bits(poc & 0xFF, 8); // slice_pic_order_cnt_lsb (8 bits)
        bw.write_bit(1);      // short_term_ref_pic_set_sps_flag = 1 (uses RPS 0)
        bw.write_bit(0);      // num_ref_idx_active_override_flag = 0
        bw.write_ue(4);       // five_minus_max_num_merge_cand = 4 => MaxNumMergeCand = 1
    }
    bw.write_se(slice_qp - 26); // slice_qp_delta
    bw.write_byte_alignment();
}

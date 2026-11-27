//! Standalone HEVC Annex B header writer (VPS, SPS, PPS, and slice headers)
//! matching the hardware VDEnc+HCP encoder configuration:
//! 64x64 CTB, 8x8 min CB, 4x4..32x32 TB, AMP, SAO, temporal MVP, single slice,
//! Main (8-bit) or Main 10 (10-bit) profile.

use crate::h264enc::headers::BitWriter;

/// Parameters describing an encoded HEVC stream.
#[derive(Clone, Copy, Debug)]
pub struct Stream {
    pub width: u32,
    pub height: u32,
    /// Bit depth (8 for Main, 10 for Main 10).
    pub bit_depth: u8,
    /// Frames per second as `(num, den)`.
    pub frame_rate: (u32, u32),
    /// Enable per-CU QP deltas in PPS (`true` for HuC CBR/VBR, `false` for CQP).
    pub cu_qp_delta: bool,
}

/// Base quantiser signalled in PPS (`init_qp_minus26 = 0` -> QP 26).
pub const INIT_QP: i32 = 26;
/// Bits of `slice_pic_order_cnt_lsb` in non-IDR slice headers.
pub const POC_LSB_BITS: u32 = 8;

/// HEVC level_idc (`level * 30`) appropriate for a coded frame size.
pub fn level_for(width: u32, height: u32) -> u8 {
    let samples = width as u64 * height as u64;
    match samples {
        0..=552_960 => 90,        // 3.0
        552_961..=983_040 => 93,  // 3.1
        983_041..=2_228_224 => 120, // 4.0
        2_228_225..=8_912_896 => 153, // 5.1
        _ => 180,                 // 6.0
    }
}

/// Wraps a payload with a 4-byte Annex B start code, 2-byte HEVC NAL header,
/// and emulation prevention bytes.
fn nal(nal_type: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0, 0, 0, 1, nal_type << 1, 1];
    let mut zeros = 0;
    for &byte in payload {
        if zeros >= 2 && byte <= 3 {
            out.push(3);
            zeros = 0;
        }
        zeros = if byte == 0 { zeros + 1 } else { 0 };
        out.push(byte);
    }
    out
}

fn trailing(w: &mut BitWriter) {
    w.flag(true);
    while w.len() % 8 != 0 {
        w.flag(false);
    }
}

fn write_ptl(w: &mut BitWriter, bit_depth: u8, level_idc: u8) {
    let profile_idc: u32 = if bit_depth > 8 { 2 } else { 1 }; // Main 10 or Main
    w.bits(0, 2); // general_profile_space
    w.flag(false); // general_tier_flag (Main tier)
    w.bits(profile_idc, 5);
    // general_profile_compatibility_flags (32 bits): bit (31 - profile_idc)
    let mut compat = 1u32 << (31 - profile_idc);
    if profile_idc == 1 {
        compat |= 1 << (31 - 2); // Main is compatible with Main 10
    }
    w.bits(compat, 32);
    w.flag(true); // general_progressive_source_flag
    w.flag(false); // general_interlaced_source_flag
    w.flag(true); // general_non_packed_constraint_flag
    w.flag(true); // general_frame_only_constraint_flag
    w.bits(0, 22);
    w.bits(0, 22); // 44 reserved constraint bits
    w.bits(level_idc as u32, 8);
}

/// Video Parameter Set (NAL type 32).
pub fn vps(s: &Stream) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.bits(0, 4); // vps_video_parameter_set_id
    w.bits(3, 2); // vps_base_layer_internal + available
    w.bits(0, 6); // vps_max_layers_minus1
    w.bits(0, 3); // vps_max_sub_layers_minus1
    w.flag(true); // vps_temporal_id_nesting_flag
    w.bits(0xffff, 16); // vps_reserved_0xffff_16bits
    write_ptl(&mut w, s.bit_depth, level_for(s.width, s.height));
    w.flag(false); // vps_sub_layer_ordering_info_present_flag
    w.ue(2); // vps_max_dec_pic_buffering_minus1[0]
    w.ue(0); // vps_max_num_reorder_pics[0]
    w.ue(0); // vps_max_latency_increase_plus1[0]
    w.bits(0, 6); // vps_max_layer_id
    w.ue(0); // vps_num_layer_sets_minus1
    w.flag(false); // vps_timing_info_present_flag
    w.flag(false); // vps_extension_flag
    trailing(&mut w);
    nal(32, &w.into_bytes())
}

/// Sequence Parameter Set (NAL type 33).
pub fn sps(s: &Stream) -> Vec<u8> {
    let (cw, ch) = (s.width.next_multiple_of(8), s.height.next_multiple_of(8));
    let mut w = BitWriter::default();
    w.bits(0, 4); // sps_video_parameter_set_id
    w.bits(0, 3); // sps_max_sub_layers_minus1
    w.flag(true); // sps_temporal_id_nesting_flag
    write_ptl(&mut w, s.bit_depth, level_for(cw, ch));
    w.ue(0); // sps_seq_parameter_set_id
    w.ue(1); // chroma_format_idc = 4:2:0
    w.ue(cw);
    w.ue(ch);
    let (crop_r, crop_b) = ((cw - s.width) / 2, (ch - s.height) / 2);
    w.flag(crop_r != 0 || crop_b != 0);
    if crop_r != 0 || crop_b != 0 {
        w.ue(0);
        w.ue(crop_r);
        w.ue(0);
        w.ue(crop_b);
    }
    let bd_minus8 = (s.bit_depth as u32).saturating_sub(8);
    w.ue(bd_minus8); // bit_depth_luma_minus8
    w.ue(bd_minus8); // bit_depth_chroma_minus8
    w.ue(POC_LSB_BITS - 4); // log2_max_pic_order_cnt_lsb_minus4
    w.flag(false); // sps_sub_layer_ordering_info_present_flag
    w.ue(2); // sps_max_dec_pic_buffering_minus1[0]
    w.ue(0); // sps_max_num_reorder_pics[0]
    w.ue(0); // sps_max_latency_increase_plus1[0]
    w.ue(0); // log2_min_luma_coding_block_size_minus3 = 0 (8x8)
    w.ue(3); // log2_diff_max_min_luma_coding_block_size = 3 (64x64 CTB)
    w.ue(0); // log2_min_luma_transform_block_size_minus2 = 0 (4x4)
    w.ue(3); // log2_diff_max_min_luma_transform_block_size = 3 (32x32)
    w.ue(2); // max_transform_hierarchy_depth_inter
    w.ue(2); // max_transform_hierarchy_depth_intra
    w.flag(false); // scaling_list_enabled_flag
    w.flag(true); // amp_enabled_flag
    w.flag(true); // sample_adaptive_offset_enabled_flag
    w.flag(false); // pcm_enabled_flag
    // One short-term RPS: reference the immediately preceding frame (-1).
    w.ue(1); // num_short_term_ref_pic_sets
    w.ue(1); // num_negative_pics
    w.ue(0); // num_positive_pics
    w.ue(0); // delta_poc_s0_minus1[0] = 0 -> delta_poc = -1
    w.flag(true); // used_by_curr_pic_s0_flag[0]
    w.flag(false); // long_term_ref_pics_present_flag
    w.flag(true); // sps_temporal_mvp_enabled_flag
    w.flag(false); // strong_intra_smoothing_enabled_flag
    // VUI with timing info so decoders/players know the frame rate.
    w.flag(true); // vui_parameters_present_flag
    w.flag(false); // aspect_ratio_info_present_flag
    w.flag(false); // overscan_info_present_flag
    w.flag(false); // video_signal_type_present_flag
    w.flag(false); // chroma_loc_info_present_flag
    w.flag(false); // neutral_chroma_indication_flag
    w.flag(false); // field_seq_flag
    w.flag(false); // frame_field_info_present_flag
    w.flag(false); // default_display_window_flag
    w.flag(true); // vui_timing_info_present_flag
    w.bits(s.frame_rate.1, 32); // vui_num_units_in_tick
    w.bits(s.frame_rate.0, 32); // vui_time_scale
    w.flag(false); // vui_poc_proportional_to_timing_flag
    w.flag(false); // vui_hrd_parameters_present_flag
    w.flag(false); // bitstream_restriction_flag
    w.flag(false); // sps_extension_present_flag
    trailing(&mut w);
    nal(33, &w.into_bytes())
}

/// Picture Parameter Set (NAL type 34).
pub fn pps(s: &Stream) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.ue(0); // pps_pic_parameter_set_id
    w.ue(0); // pps_seq_parameter_set_id
    w.flag(false); // dependent_slice_segments_enabled_flag
    w.flag(false); // output_flag_present_flag
    w.bits(0, 3); // num_extra_slice_header_bits
    w.flag(false); // sign_data_hiding_enabled_flag
    w.flag(false); // cabac_init_present_flag
    w.ue(0); // num_ref_idx_l0_default_active_minus1 = 0 (1 ref)
    w.ue(0); // num_ref_idx_l1_default_active_minus1 = 0 (1 ref)
    w.se(0); // init_qp_minus26 = 0 -> QP 26
    w.flag(false); // constrained_intra_pred_flag
    w.flag(true); // transform_skip_enabled_flag
    w.flag(s.cu_qp_delta);
    if s.cu_qp_delta {
        w.ue(3); // diff_cu_qp_delta_depth = 3 (matches HCP_PIC_STATE dw4 |= 0xe0)
    }
    w.se(0); // pps_cb_qp_offset
    w.se(0); // pps_cr_qp_offset
    w.flag(false); // pps_slice_chroma_qp_offsets_present_flag
    w.flag(false); // weighted_pred_flag
    w.flag(false); // weighted_bipred_flag
    w.flag(false); // transquant_bypass_enabled_flag
    w.flag(false); // tiles_enabled_flag
    w.flag(false); // entropy_coding_sync_enabled_flag
    w.flag(true); // pps_loop_filter_across_slices_enabled_flag
    w.flag(false); // deblocking_filter_control_present_flag
    w.flag(false); // pps_scaling_list_data_present_flag
    w.flag(false); // lists_modification_present_flag
    w.ue(0); // log2_parallel_merge_level_minus2
    w.flag(false); // slice_segment_header_extension_present_flag
    w.flag(false); // pps_extension_present_flag
    trailing(&mut w);
    nal(34, &w.into_bytes())
}

/// Byte-aligned HEVC slice segment header (IDR_W_RADL = 19 for intra,
/// TRAIL_R = 1 with B-slice predicting from `-1` for inter).
pub fn slice_header(intra: bool, poc: u32, qp: i32, temporal_mvp: bool) -> (Vec<u8>, usize) {
    let mut w = BitWriter::default();
    w.flag(true); // first_slice_segment_in_pic_flag
    if intra {
        w.flag(false); // no_output_of_prior_pics_flag
    }
    w.ue(0); // slice_pic_parameter_set_id
    w.ue(if intra { 2 } else { 0 }); // slice_type: 2 = I, 0 = B (same ref in L0 & L1)
    if !intra {
        w.bits(poc & ((1 << POC_LSB_BITS) - 1), POC_LSB_BITS);
        w.flag(true); // short_term_ref_pic_set_sps_flag (use SPS RPS #0: -1)
        w.flag(temporal_mvp); // slice_temporal_mvp_enabled_flag
    }
    w.flag(true); // slice_sao_luma_flag
    w.flag(true); // slice_sao_chroma_flag
    if !intra {
        w.flag(false); // num_ref_idx_active_override_flag
        w.flag(false); // mvd_l1_zero_flag
        if temporal_mvp {
            w.flag(true); // collocated_from_l0_flag
        }
        w.ue(0); // five_minus_max_num_merge_cand = 0 -> 5 merge candidates
    }
    w.se(qp - INIT_QP); // slice_qp_delta
    w.flag(false); // slice_loop_filter_across_slices_enabled_flag
    // Byte alignment before CABAC slice data (`byte_alignment()`).
    trailing(&mut w);
    let nal_type = if intra { 19 } else { 1 };
    let bytes = nal(nal_type, &w.into_bytes());
    let bits = bytes.len() * 8;
    (bytes, bits)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hevc::{NalHeader, Pps, Sps, parse_slice_header};

    #[test]
    fn parameter_sets_and_slice_headers_parse_back() {
        for (bit_depth, cu_qp_delta) in [(8, false), (8, true), (10, false), (10, true)] {
            let st = Stream { width: 1920, height: 1080, bit_depth, frame_rate: (30, 1), cu_qp_delta };
            let v = vps(&st);
            assert_eq!(NalHeader::parse(&v[4..]).unwrap().kind, 32);
            let s_bytes = sps(&st);
            let s = Sps::parse(&s_bytes[4..]).unwrap();
            assert_eq!((s.width, s.height, s.bit_depth_luma), (1920, 1080, bit_depth as u32));
            assert_eq!(s.crop, [0, 0, 0, 0]);
            let cropped = Sps::parse(&sps(&Stream { width: 418, height: 254, ..st })[4..]).unwrap();
            assert_eq!((cropped.width, cropped.height, cropped.crop), (424, 256, [0, 6, 0, 2]));
            assert_eq!((s.log2_min_cb, s.log2_ctb, s.log2_min_tb, s.log2_max_tb), (3, 6, 2, 5));
            let p_bytes = pps(&st);
            let p = Pps::parse(&p_bytes[4..]).unwrap();
            assert_eq!(p.cu_qp_delta, cu_qp_delta);
            assert_eq!(p.init_qp, INIT_QP);

            let (idr, _) = slice_header(true, 0, 28, false);
            let nh = NalHeader::parse(&idr[4..]).unwrap();
            assert!(nh.is_idr());
            let sh = parse_slice_header(&idr[4..], nh, &s, &p, None).unwrap();
            assert_eq!((sh.slice_type, sh.qp_delta), (2, 2));

            let (inter, _) = slice_header(false, 1, 26, true);
            let nh = NalHeader::parse(&inter[4..]).unwrap();
            let sh = parse_slice_header(&inter[4..], nh, &s, &p, None).unwrap();
            assert_eq!((sh.slice_type, sh.poc_lsb, sh.temporal_mvp), (0, 1, true));
        }
    }
}

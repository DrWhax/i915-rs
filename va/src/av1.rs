//! Turning VA-API's AV1 picture parameters into the sequence and frame
//! headers the decoder works from. Every value is brought into the range the
//! bitstream syntax allows, exactly as if it had been parsed from a stream:
//! the application that filled these structures in is not trusted.

#![allow(non_upper_case_globals)]

use crate::ffi;
use i915_vdec::av1::frame::{
    lossless_segments, FilmGrain, FrameHeader, FrameType, GlobalMotion, LoopFilterDeltas, Segmentation, TileInfo,
    MAX_SEGMENTS, PRIMARY_REF_NONE, REFS_PER_FRAME, SEG_LVL_MAX,
};
use i915_vdec::av1::seq::SequenceHeader;
use i915_vdec::Error::{self, Invalid, Unsupported};

/// Largest magnitude of each segmentation feature's value.
const SEGMENT_FEATURE_MAX: [i16; SEG_LVL_MAX] = [255, 63, 63, 63, 63, 7, 0, 0];

pub fn headers(p: &ffi::VADecPictureParameterBufferAV1) -> Result<(SequenceHeader, FrameHeader), Error> {
    // SAFETY (all of these): each union pairs a bit field struct with an
    // integer of the same size; every bit pattern is valid for either view.
    let seq = unsafe { p.seq_info_fields.fields };
    let pic = unsafe { p.pic_info_fields.bits };
    let lf = unsafe { p.loop_filter_info_fields.bits };
    let qm = unsafe { p.qmatrix_fields.bits };
    let mode = unsafe { p.mode_control_fields.bits };
    let lr = unsafe { p.loop_restoration_fields.bits };
    let seg = unsafe { p.seg_info.segment_info_fields.bits };
    let grain = unsafe { p.film_grain_info.film_grain_info_fields.bits };

    if pic.large_scale_tile() != 0 {
        return Err(Unsupported("AV1 large-scale tiles"));
    }
    let enable_order_hint = seq.enable_order_hint() != 0;
    let sequence = SequenceHeader {
        profile: p.profile,
        still_picture: seq.still_picture() != 0,
        reduced_still_picture_header: false,
        decoder_model_info_present: false,
        equal_picture_interval: false,
        buffer_removal_time_length: 0,
        frame_presentation_time_length: 0,
        operating_points: vec![(0, false)],
        frame_width_bits: 16,
        frame_height_bits: 16,
        max_frame_width: p.frame_width_minus1 as u32 + 1,
        max_frame_height: p.frame_height_minus1 as u32 + 1,
        frame_id_numbers_present: false,
        delta_frame_id_length: 0,
        frame_id_length: 0,
        use_128x128_superblock: seq.use_128x128_superblock() != 0,
        enable_filter_intra: seq.enable_filter_intra() != 0,
        enable_intra_edge_filter: seq.enable_intra_edge_filter() != 0,
        enable_interintra_compound: seq.enable_interintra_compound() != 0,
        enable_masked_compound: seq.enable_masked_compound() != 0,
        enable_warped_motion: true,
        enable_dual_filter: seq.enable_dual_filter() != 0,
        enable_order_hint,
        enable_jnt_comp: seq.enable_jnt_comp() != 0,
        enable_ref_frame_mvs: true,
        seq_force_screen_content_tools: 2,
        seq_force_integer_mv: 2,
        order_hint_bits: if enable_order_hint { (p.order_hint_bits_minus_1 & 7) + 1 } else { 0 },
        enable_superres: true,
        enable_cdef: seq.enable_cdef() != 0,
        enable_restoration: true,
        bit_depth: match p.bit_depth_idx {
            0 => 8,
            1 => 10,
            _ => 12,
        },
        mono_chrome: seq.mono_chrome() != 0,
        color_range: seq.color_range() != 0,
        subsampling_x: seq.subsampling_x() != 0,
        subsampling_y: seq.subsampling_y() != 0,
        separate_uv_delta_q: true,
        film_grain_params_present: seq.film_grain_params_present() != 0,
    };

    let frame_type = match pic.frame_type() {
        0 => FrameType::Key,
        1 => FrameType::Inter,
        2 => FrameType::IntraOnly,
        _ => FrameType::Switch,
    };
    let intra = matches!(frame_type, FrameType::Key | FrameType::IntraOnly);

    // The width given is the one after super-resolution; the coded width follows from it.
    let upscaled_width = p.frame_width_minus1 as u32 + 1;
    let frame_height = p.frame_height_minus1 as u32 + 1;
    let use_superres = pic.use_superres() != 0;
    let superres_denom = if use_superres { p.superres_scale_denominator.clamp(9, 16) } else { 8 };
    let frame_width = if use_superres {
        ((upscaled_width * 8 + superres_denom as u32 / 2) / superres_denom as u32).max(1)
    } else {
        upscaled_width
    };

    // Tiles: the widths and heights given must add up to the frame.
    let sb_shift = if sequence.use_128x128_superblock { 7 } else { 6 };
    let sb_cols = frame_width.div_ceil(1 << sb_shift);
    let sb_rows = frame_height.div_ceil(1 << sb_shift);
    let starts = |sizes: &[u16; 63], count: u8, total: u32| -> Result<Vec<u32>, Error> {
        let count = count as usize;
        if count == 0 || count > 64 {
            return Err(Invalid("number of tiles"));
        }
        let mut starts = vec![0u32];
        for size in &sizes[..count - 1] {
            starts.push(starts[starts.len() - 1] + *size as u32 + 1);
        }
        // The last tile takes what is left.
        if starts[count - 1] >= total {
            return Err(Invalid("tiles larger than the frame"));
        }
        starts.push(total);
        Ok(starts)
    };
    let col_starts_sb = starts(&p.width_in_sbs_minus_1, p.tile_cols, sb_cols)?;
    let row_starts_sb = starts(&p.height_in_sbs_minus_1, p.tile_rows, sb_rows)?;
    let log2 = |count: usize| (0..7).find(|&k| (1usize << k) >= count).unwrap_or(6) as u32;
    let tiles = TileInfo {
        cols_log2: log2(col_starts_sb.len() - 1),
        rows_log2: log2(row_starts_sb.len() - 1),
        context_update_tile_id: p.context_update_tile_id as u32,
        tile_size_bytes: 4,
        col_starts_sb,
        row_starts_sb,
    };
    if tiles.context_update_tile_id as usize >= tiles.cols() * tiles.rows() {
        return Err(Invalid("context update tile"));
    }

    let mut segmentation = Segmentation {
        enabled: seg.enabled() != 0,
        update_map: seg.update_map() != 0,
        temporal_update: seg.temporal_update() != 0,
        update_data: seg.update_data() != 0,
        ..Segmentation::default()
    };
    if segmentation.enabled {
        for segment in 0..MAX_SEGMENTS {
            for feature in 0..SEG_LVL_MAX {
                if p.seg_info.feature_mask[segment] >> feature & 1 == 0 {
                    continue;
                }
                let limit = SEGMENT_FEATURE_MAX[feature];
                let signed = feature < 5; // quantizer and loop filter adjustments
                let value = p.seg_info.feature_data[segment][feature];
                segmentation.feature_enabled[segment][feature] = true;
                segmentation.feature_data[segment][feature] = value.clamp(if signed { -limit } else { 0 }, limit);
                segmentation.last_active_seg_id = segment as u8;
                segmentation.seg_id_pre_skip |= feature >= 5;
            }
        }
    }

    let delta = |v: i8| v.clamp(-64, 63);
    let deltas = [delta(p.y_dc_delta_q), delta(p.u_dc_delta_q), delta(p.u_ac_delta_q), delta(p.v_dc_delta_q), delta(p.v_ac_delta_q)];
    let lossless = lossless_segments(p.base_qindex, deltas, &segmentation);
    let coded_lossless = lossless.iter().all(|&l| l);
    let allow_intrabc = pic.allow_intrabc() != 0 && intra;
    let delta_q_present = mode.delta_q_present_flag() != 0 && p.base_qindex > 0;
    let delta_lf_present = delta_q_present && !allow_intrabc && mode.delta_lf_present_flag() != 0;

    let mut gm = [GlobalMotion::default(); REFS_PER_FRAME];
    if !intra {
        for (ours, theirs) in gm.iter_mut().zip(&p.wm) {
            if theirs.invalid != 0 || theirs.wmtype == 0 {
                continue;
            }
            ours.kind = theirs.wmtype.min(3) as u8;
            // Six parameters of 16-bit precision, a few bits above one in magnitude.
            for (to, &from) in ours.params.iter_mut().zip(&theirs.wmmat) {
                *to = from.clamp(-(1 << 23), 1 << 23);
            }
        }
    }

    let film_grain = if grain.apply_grain() != 0 && sequence.film_grain_params_present {
        let g = &p.film_grain_info;
        let points = |values: &[u8], scalings: &[u8], count: u8| -> Result<Vec<[u8; 2]>, Error> {
            let count = (count as usize).min(values.len());
            let points: Vec<[u8; 2]> = values[..count].iter().zip(&scalings[..count]).map(|(&v, &s)| [v, s]).collect();
            // The scaling function is interpolated between points: they must rise.
            if points.windows(2).any(|w| w[1][0] <= w[0][0]) {
                return Err(Invalid("film grain scaling points"));
            }
            Ok(points)
        };
        let from_luma = grain.chroma_scaling_from_luma() != 0;
        let chroma = |values: &[u8], scalings: &[u8], count: u8| {
            if from_luma { Ok(Vec::new()) } else { points(values, scalings, count.min(10)) }
        };
        Some(FilmGrain {
            seed: g.grain_seed,
            y_points: points(&g.point_y_value, &g.point_y_scaling, g.num_y_points.min(14))?,
            chroma_scaling_from_luma: from_luma,
            uv_points: [
                chroma(&g.point_cb_value, &g.point_cb_scaling, g.num_cb_points)?,
                chroma(&g.point_cr_value, &g.point_cr_scaling, g.num_cr_points)?,
            ],
            scaling_shift: grain.grain_scaling_minus_8().min(3) as u8 + 8,
            ar_coeff_lag: grain.ar_coeff_lag().min(3) as u8,
            ar_coeffs_y: g.ar_coeffs_y,
            ar_coeffs_uv: [g.ar_coeffs_cb, g.ar_coeffs_cr],
            ar_coeff_shift: grain.ar_coeff_shift_minus_6().min(3) as u8 + 6,
            grain_scale_shift: grain.grain_scale_shift().min(3) as u8,
            uv_mult: [g.cb_mult as i32 - 128, g.cr_mult as i32 - 128],
            uv_luma_mult: [g.cb_luma_mult as i32 - 128, g.cr_luma_mult as i32 - 128],
            uv_offset: [(g.cb_offset & 0x1ff) as i32 - 256, (g.cr_offset & 0x1ff) as i32 - 256],
            overlap: grain.overlap_flag() != 0,
            clip_to_restricted_range: grain.clip_to_restricted_range() != 0,
        })
    } else {
        None
    };

    let reference_select = !intra && mode.reference_select() != 0;
    let header = FrameHeader {
        show_existing_frame: false,
        frame_to_show_map_idx: 0,
        frame_type,
        show_frame: pic.show_frame() != 0,
        showable_frame: pic.showable_frame() != 0,
        error_resilient_mode: pic.error_resilient_mode() != 0,
        disable_cdf_update: pic.disable_cdf_update() != 0,
        allow_screen_content_tools: pic.allow_screen_content_tools() != 0,
        force_integer_mv: pic.force_integer_mv() != 0,
        current_frame_id: 0,
        order_hint: p.order_hint,
        primary_ref_frame: if intra || p.primary_ref_frame >= REFS_PER_FRAME as u8 { PRIMARY_REF_NONE } else { p.primary_ref_frame },
        refresh_frame_flags: 0,
        ref_frame_idx: p.ref_frame_idx.map(|slot| slot & 7),
        // Filled in from the reference slots when the frame is decoded.
        order_hints: [0; REFS_PER_FRAME],
        frame_width,
        frame_height,
        upscaled_width,
        render_width: upscaled_width,
        render_height: frame_height,
        use_superres,
        superres_denom,
        allow_intrabc,
        allow_high_precision_mv: pic.allow_high_precision_mv() != 0,
        interpolation_filter: p.interp_filter.min(4),
        is_motion_mode_switchable: pic.is_motion_mode_switchable() != 0,
        use_ref_frame_mvs: pic.use_ref_frame_mvs() != 0 && enable_order_hint && !intra,
        disable_frame_end_update_cdf: pic.disable_frame_end_update_cdf() != 0 || pic.disable_cdf_update() != 0,
        tiles,
        base_q_idx: p.base_qindex,
        delta_q_y_dc: deltas[0],
        delta_q_u_dc: deltas[1],
        delta_q_u_ac: deltas[2],
        delta_q_v_dc: deltas[3],
        delta_q_v_ac: deltas[4],
        using_qmatrix: qm.using_qmatrix() != 0,
        qm: [qm.qm_y().min(15) as u8, qm.qm_u().min(15) as u8, qm.qm_v().min(15) as u8],
        segmentation,
        delta_q_present,
        delta_q_res: if delta_q_present { mode.log2_delta_q_res().min(3) as u8 } else { 0 },
        delta_lf_present,
        delta_lf_res: if delta_lf_present { mode.log2_delta_lf_res().min(3) as u8 } else { 0 },
        delta_lf_multi: delta_lf_present && mode.delta_lf_multi() != 0,
        coded_lossless,
        all_lossless: coded_lossless && frame_width == upscaled_width,
        lossless,
        loop_filter_level: [p.filter_level[0].min(63), p.filter_level[1].min(63), p.filter_level_u.min(63), p.filter_level_v.min(63)],
        loop_filter_sharpness: lf.sharpness_level().min(7),
        loop_filter_delta_enabled: lf.mode_ref_delta_enabled() != 0,
        lf_deltas: LoopFilterDeltas { ref_deltas: p.ref_deltas.map(delta), mode_deltas: p.mode_deltas.map(delta) },
        cdef_damping_minus_3: p.cdef_damping_minus_3.min(3),
        cdef_bits: p.cdef_bits.min(3),
        cdef_y_strength: p.cdef_y_strengths.map(|s| s.min(63)),
        cdef_uv_strength: p.cdef_uv_strengths.map(|s| s.min(63)),
        lr_type: [
            lr.yframe_restoration_type().min(3) as u8,
            lr.cbframe_restoration_type().min(3) as u8,
            lr.crframe_restoration_type().min(3) as u8,
        ],
        lr_unit_shift: lr.lr_unit_shift().min(2) as u8,
        lr_uv_shift: lr.lr_uv_shift().min(1) as u8,
        tx_mode: if coded_lossless { 0 } else { mode.tx_mode().clamp(1, 2) as u8 },
        reference_select,
        skip_mode_present: reference_select && mode.skip_mode_present() != 0,
        // Derived from the references' order hints when the frame is decoded.
        skip_mode_frames: None,
        allow_warped_motion: pic.allow_warped_motion() != 0 && !intra && pic.error_resilient_mode() == 0,
        reduced_tx_set: mode.reduced_tx_set_used() != 0,
        gm,
        film_grain,
        header_bits: 0,
    };
    Ok((sequence, header))
}

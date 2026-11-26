//! Turning VA-API's HEVC parameters into what the decoder works from. The
//! structures are VA's (`va/va_dec_hevc.h`); the decoder checks every value.

use crate::ffi;
use crate::mem::Plain;
use i915_vdec::hcp::{HevcPic, HevcSliceState, HevcWeight};
use i915_vdec::hevcdec::{HevcParams, HevcSlice, ScalingLists, MAX_REFERENCES};
use i915_vdec::Error::{self, Invalid, Unsupported};

/// VAPictureHEVC.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Picture {
    pub picture_id: ffi::VASurfaceID,
    pub pic_order_cnt: i32,
    pub flags: u32,
    pub va_reserved: [u32; 4],
}

const PICTURE_INVALID: u32 = 0x1;
const PICTURE_LONG_TERM: u32 = 0x8;
/// The picture is one the current picture may predict from.
const PICTURE_CURRENT: u32 = 0x10 | 0x20 | 0x40;

/// VAPictureParameterBufferHEVC.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PictureParameters {
    pub curr_pic: Picture,
    pub reference_frames: [Picture; 15],
    pub pic_width_in_luma_samples: u16,
    pub pic_height_in_luma_samples: u16,
    pub pic_fields: u32,
    pub sps_max_dec_pic_buffering_minus1: u8,
    pub bit_depth_luma_minus8: u8,
    pub bit_depth_chroma_minus8: u8,
    pub pcm_sample_bit_depth_luma_minus1: u8,
    pub pcm_sample_bit_depth_chroma_minus1: u8,
    pub log2_min_luma_coding_block_size_minus3: u8,
    pub log2_diff_max_min_luma_coding_block_size: u8,
    pub log2_min_transform_block_size_minus2: u8,
    pub log2_diff_max_min_transform_block_size: u8,
    pub log2_min_pcm_luma_coding_block_size_minus3: u8,
    pub log2_diff_max_min_pcm_luma_coding_block_size: u8,
    pub max_transform_hierarchy_depth_intra: u8,
    pub max_transform_hierarchy_depth_inter: u8,
    pub init_qp_minus26: i8,
    pub diff_cu_qp_delta_depth: u8,
    pub pps_cb_qp_offset: i8,
    pub pps_cr_qp_offset: i8,
    pub log2_parallel_merge_level_minus2: u8,
    pub num_tile_columns_minus1: u8,
    pub num_tile_rows_minus1: u8,
    pub column_width_minus1: [u16; 19],
    pub row_height_minus1: [u16; 21],
    pub slice_parsing_fields: u32,
    pub log2_max_pic_order_cnt_lsb_minus4: u8,
    pub num_short_term_ref_pic_sets: u8,
    pub num_long_term_ref_pic_sps: u8,
    pub num_ref_idx_l0_default_active_minus1: u8,
    pub num_ref_idx_l1_default_active_minus1: u8,
    pub pps_beta_offset_div2: i8,
    pub pps_tc_offset_div2: i8,
    pub num_extra_slice_header_bits: u8,
    pub st_rps_bits: u32,
    pub va_reserved: [u32; 8],
}

/// VASliceParameterBufferHEVC.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SliceParameters {
    pub slice_data_size: u32,
    pub slice_data_offset: u32,
    pub slice_data_flag: u32,
    pub slice_data_byte_offset: u32,
    pub slice_segment_address: u32,
    pub ref_pic_list: [[u8; 15]; 2],
    pub long_slice_flags: u32,
    pub collocated_ref_idx: u8,
    pub num_ref_idx_active_minus1: [u8; 2],
    pub slice_qp_delta: i8,
    pub slice_cb_qp_offset: i8,
    pub slice_cr_qp_offset: i8,
    pub slice_beta_offset_div2: i8,
    pub slice_tc_offset_div2: i8,
    pub luma_log2_weight_denom: u8,
    pub delta_chroma_log2_weight_denom: i8,
    pub weights: [ListWeights; 2],
    pub five_minus_max_num_merge_cand: u8,
    pub num_entry_point_offsets: u16,
    pub entry_offset_to_subset_array: u16,
    pub slice_data_num_emu_prevn_bytes: u16,
    pub va_reserved: [u32; 2],
}

/// The prediction weights of one list, as they sit in the slice parameters.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ListWeights {
    pub delta_luma_weight: [i8; 15],
    pub luma_offset: [i8; 15],
    pub delta_chroma_weight: [[i8; 2]; 15],
    pub chroma_offset: [[i8; 2]; 15],
}

/// VAIQMatrixBufferHEVC.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Matrices {
    pub l4: [[u8; 16]; 6],
    pub l8: [[u8; 64]; 6],
    pub l16: [[u8; 64]; 6],
    pub l32: [[u8; 64]; 2],
    pub dc16: [u8; 6],
    pub dc32: [u8; 2],
    pub va_reserved: [u32; 4],
}

// SAFETY: integers and arrays of integers only, for which any bytes are
// valid. (Padding between fields is never read.)
unsafe impl Plain for PictureParameters {}
// SAFETY: as above.
unsafe impl Plain for SliceParameters {}
// SAFETY: as above.
unsafe impl Plain for Matrices {}

// The layouts C gives these structures.
const _: () = assert!(std::mem::size_of::<PictureParameters>() == 604 && std::mem::size_of::<SliceParameters>() == 264);
const _: () = assert!(std::mem::size_of::<Matrices>() == 1016);

fn flag(value: u32, at: u32) -> bool {
    value >> at & 1 != 0
}

/// The reference pictures of `p` that the picture may predict from: for
/// each, its index in `ReferenceFrames`.
pub fn references(p: &PictureParameters) -> Result<Vec<usize>, Error> {
    let current = |r: &Picture| r.picture_id != ffi::VA_INVALID_SURFACE && r.flags & PICTURE_INVALID == 0 && r.flags & PICTURE_CURRENT != 0;
    let found: Vec<usize> = (0..p.reference_frames.len()).filter(|&i| current(&p.reference_frames[i])).collect();
    if found.len() > MAX_REFERENCES {
        return Err(Unsupported("HEVC pictures with more than eight references"));
    }
    Ok(found)
}

pub fn long_term(r: &Picture) -> bool {
    r.flags & PICTURE_LONG_TERM != 0
}

pub fn params(p: &PictureParameters, matrices: Option<&Matrices>) -> Result<HevcParams, Error> {
    let f = p.pic_fields;
    let s = p.slice_parsing_fields;
    if flag(f, 2) {
        return Err(Unsupported("HEVC with separate colour planes"));
    }
    let log2_min_cb = p.log2_min_luma_coding_block_size_minus3 as u32 + 3;
    let log2_ctb = log2_min_cb + p.log2_diff_max_min_luma_coding_block_size as u32;
    let log2_min_tb = p.log2_min_transform_block_size_minus2 as u32 + 2;
    let log2_min_pcm = p.log2_min_pcm_luma_coding_block_size_minus3 as u32 + 3;
    if !(3..=6).contains(&log2_min_cb) || log2_ctb > 6 {
        return Err(Invalid("HEVC coding block sizes"));
    }
    let (width, height) = (p.pic_width_in_luma_samples as u32, p.pic_height_in_luma_samples as u32);
    let tiles = flag(f, 14);
    let ctb = 1u32 << log2_ctb;
    let sizes = |count_minus1: u8, sizes_minus1: &[u16], total: u32| -> Result<Vec<u32>, Error> {
        if !tiles {
            return Ok(vec![total]);
        }
        let count = count_minus1 as usize + 1;
        if count > sizes_minus1.len() + 1 {
            return Err(Invalid("HEVC tile layout"));
        }
        // All but the last are given; the last takes what is left.
        let mut out: Vec<u32> = sizes_minus1[..count - 1].iter().map(|&v| v as u32 + 1).collect();
        let used: u32 = out.iter().sum();
        out.push(total.checked_sub(used).filter(|&left| left > 0).ok_or(Invalid("HEVC tile layout"))?);
        Ok(out)
    };
    let scaling = match (flag(f, 4), matrices) {
        (false, _) => None,
        (true, Some(m)) => Some(ScalingLists { l4: m.l4, l8: m.l8, l16: m.l16, l32: m.l32, dc16: m.dc16, dc32: m.dc32 }),
        (true, None) => return Err(Invalid("HEVC scaling lists enabled but not given")),
    };
    Ok(HevcParams {
        width,
        height,
        chroma_format_idc: f & 3,
        pic: HevcPic {
            width_min_cbs: width >> log2_min_cb,
            height_min_cbs: height >> log2_min_cb,
            log2_min_cb,
            log2_ctb,
            log2_min_tb,
            log2_max_tb: log2_min_tb + p.log2_diff_max_min_transform_block_size as u32,
            log2_min_pcm,
            log2_max_pcm: log2_min_pcm + p.log2_diff_max_min_pcm_luma_coding_block_size as u32,
            sample_adaptive_offset: flag(s, 7),
            pcm: flag(f, 3),
            cu_qp_delta: flag(f, 10),
            diff_cu_qp_delta_depth: p.diff_cu_qp_delta_depth as u32,
            pcm_loop_filter_disabled: flag(f, 18),
            constrained_intra_pred: flag(f, 9),
            log2_parallel_merge_level_minus2: p.log2_parallel_merge_level_minus2 as u32,
            sign_data_hiding: flag(f, 8),
            loop_filter_across_tiles: flag(f, 17),
            entropy_coding_sync: flag(f, 15),
            tiles,
            weighted_pred: flag(f, 11),
            weighted_bipred: flag(f, 12),
            transform_skip: flag(f, 5),
            amp: flag(f, 6),
            transquant_bypass: flag(f, 13),
            strong_intra_smoothing: flag(f, 7),
            cb_qp_offset: p.pps_cb_qp_offset as i32,
            cr_qp_offset: p.pps_cr_qp_offset as i32,
            max_transform_hierarchy_depth_intra: p.max_transform_hierarchy_depth_intra as u32,
            max_transform_hierarchy_depth_inter: p.max_transform_hierarchy_depth_inter as u32,
            pcm_bit_depth_luma_minus1: p.pcm_sample_bit_depth_luma_minus1 as u32,
            pcm_bit_depth_chroma_minus1: p.pcm_sample_bit_depth_chroma_minus1 as u32,
            bit_depth_luma: p.bit_depth_luma_minus8 as u32 + 8,
            bit_depth_chroma: p.bit_depth_chroma_minus8 as u32 + 8,
        },
        tile_columns: sizes(p.num_tile_columns_minus1, &p.column_width_minus1, width.div_ceil(ctb))?,
        tile_rows: sizes(p.num_tile_rows_minus1, &p.row_height_minus1, height.div_ceil(ctb))?,
        scaling,
        poc: p.curr_pic.pic_order_cnt,
    })
}

/// One slice segment. `places` are the indices in `ReferenceFrames` of the
/// references handed to the decoder, in that order; `base` is where the
/// slice's data buffer starts in the picture's data.
pub fn slice(p: &PictureParameters, s: &SliceParameters, places: &[usize], base: usize) -> Result<HevcSlice, Error> {
    let f = s.long_slice_flags;
    let slice_type = f >> 2 & 3;
    let lists = match slice_type {
        0 => 2,
        1 => 1,
        2 => 0,
        _ => return Err(Invalid("HEVC slice type")),
    };
    let mut out_lists: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
    let mut weights: [Vec<HevcWeight>; 2] = [Vec::new(), Vec::new()];
    let weighted = (slice_type == 1 && flag(p.pic_fields, 11)) || (slice_type == 0 && flag(p.pic_fields, 12));
    let mut low_delay = true;
    for l in 0..lists {
        let count = s.num_ref_idx_active_minus1[l] as usize + 1;
        if count > 15 {
            return Err(Invalid("HEVC reference picture list length"));
        }
        for i in 0..count {
            let index = s.ref_pic_list[l][i] as usize;
            let place = places.iter().position(|&at| at == index).ok_or(Invalid("HEVC reference picture list entry"))?;
            low_delay &= p.reference_frames[index].pic_order_cnt < p.curr_pic.pic_order_cnt;
            out_lists[l].push(place as u8);
            if weighted {
                let w = &s.weights[l];
                weights[l].push(HevcWeight {
                    luma: (w.delta_luma_weight[i], w.luma_offset[i]),
                    chroma: [(w.delta_chroma_weight[i][0], w.chroma_offset[i][0]), (w.delta_chroma_weight[i][1], w.chroma_offset[i][1])],
                });
            }
        }
    }
    let luma_denom = s.luma_log2_weight_denom as i32;
    let state = HevcSliceState {
        start: (0, 0),
        next: (0, 0),
        slice_start: (0, 0),
        slice_type,
        last: false,
        dependent: flag(f, 1),
        temporal_mvp: flag(f, 10),
        qp: 26 + p.init_qp_minus26 as i32 + s.slice_qp_delta as i32,
        cb_qp_offset: s.slice_cb_qp_offset as i32,
        cr_qp_offset: s.slice_cr_qp_offset as i32,
        deblocking_disabled: flag(f, 11),
        tc_offset_div2: s.slice_tc_offset_div2 as i32,
        beta_offset_div2: s.slice_beta_offset_div2 as i32,
        loop_filter_across_slices: flag(f, 13),
        sao_luma: flag(f, 6),
        sao_chroma: flag(f, 7),
        mvd_l1_zero: flag(f, 8),
        low_delay,
        collocated_from_l0: flag(f, 12),
        luma_log2_weight_denom: luma_denom as u32,
        chroma_log2_weight_denom: (luma_denom + s.delta_chroma_log2_weight_denom as i32).clamp(0, 255) as u32,
        cabac_init: flag(f, 9),
        max_merge_idx: 4u32.saturating_sub(s.five_minus_max_num_merge_cand as u32),
        collocated_ref_idx: s.collocated_ref_idx as u32,
        header_bytes: s.slice_data_byte_offset.saturating_add(s.slice_data_num_emu_prevn_bytes as u32),
    };
    Ok(HevcSlice {
        data_offset: base.checked_add(s.slice_data_offset as usize).ok_or(Invalid("HEVC slice data"))?,
        data_len: s.slice_data_size as usize,
        state,
        address: s.slice_segment_address,
        lists: out_lists,
        weights,
    })
}

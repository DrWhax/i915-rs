//! Turning VA-API's VP9 parameters into what the decoder works from. The
//! structures are VA's (`va/va_dec_vp9.h`); every value is checked by the
//! decoder, as the application that filled them in is not trusted.

use crate::ffi;
use crate::mem::Plain;
use i915_rs::hcp::Vp9Segment;
use i915_rs::vp9dec::Vp9Params;

/// VADecPictureParameterBufferVP9.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PictureParameters {
    pub frame_width: u16,
    pub frame_height: u16,
    pub reference_frames: [ffi::VASurfaceID; 8],
    pub pic_fields: u32,
    pub filter_level: u8,
    pub sharpness_level: u8,
    pub log2_tile_rows: u8,
    pub log2_tile_columns: u8,
    pub frame_header_length_in_bytes: u8,
    pub first_partition_size: u16,
    pub mb_segment_tree_probs: [u8; 7],
    pub segment_pred_probs: [u8; 3],
    pub profile: u8,
    pub bit_depth: u8,
    pub va_reserved: [u32; 8],
}

/// VASegmentParameterVP9.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SegmentParameters {
    pub segment_flags: u16,
    pub filter_level: [[u8; 2]; 4],
    pub luma_ac_quant_scale: i16,
    pub luma_dc_quant_scale: i16,
    pub chroma_ac_quant_scale: i16,
    pub chroma_dc_quant_scale: i16,
    pub va_reserved: [u32; 4],
}

/// VASliceParameterBufferVP9.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SliceParameters {
    pub slice_data_size: u32,
    pub slice_data_offset: u32,
    pub slice_data_flag: u32,
    pub seg_param: [SegmentParameters; 8],
    pub va_reserved: [u32; 4],
}

// SAFETY: integers and arrays of integers only, for which any bytes are
// valid. (Padding between fields is never read.)
unsafe impl Plain for PictureParameters {}
// SAFETY: as above.
unsafe impl Plain for SliceParameters {}

// The layouts C gives these structures.
const _: () = assert!(std::mem::size_of::<PictureParameters>() == 92 && std::mem::size_of::<SegmentParameters>() == 36);
const _: () = assert!(std::mem::size_of::<SliceParameters>() == 316);

/// The fields of `pic_fields`, lowest bits first.
fn field(value: u32, at: u32, bits: u32) -> u32 {
    value >> at & ((1 << bits) - 1)
}

/// Which reference slots are the last, golden and alternate reference.
pub fn reference_slots(p: &PictureParameters) -> [usize; 3] {
    [field(p.pic_fields, 19, 3) as usize, field(p.pic_fields, 23, 3) as usize, field(p.pic_fields, 27, 3) as usize]
}

pub fn params(p: &PictureParameters, s: &SliceParameters) -> Vp9Params {
    let f = p.pic_fields;
    let flag = |at: u32| field(f, at, 1) != 0;
    let step = |v: i16| v.clamp(0, i16::MAX) as u16;
    let segments = std::array::from_fn(|i| {
        let seg = &s.seg_param[i];
        Vp9Segment {
            skip: seg.segment_flags >> 3 & 1 != 0,
            reference: (seg.segment_flags & 1 != 0).then_some((seg.segment_flags >> 1 & 3) as u8),
            filter_levels: seg.filter_level,
            quantisers: [
                step(seg.luma_dc_quant_scale),
                step(seg.luma_ac_quant_scale),
                step(seg.chroma_dc_quant_scale),
                step(seg.chroma_ac_quant_scale),
            ],
        }
    });
    let key_frame = !flag(2);
    let bit_depth = if p.bit_depth == 0 {
        if p.profile == 2 { 10 } else { 8 }
    } else {
        p.bit_depth
    };
    Vp9Params {
        profile: p.profile,
        bit_depth,
        width: p.frame_width as u32,
        height: p.frame_height as u32,
        key_frame,
        intra_only: !key_frame && flag(5),
        show_frame: flag(3),
        error_resilient_mode: flag(4),
        reset_frame_context: field(f, 11, 2) as u8,
        frame_context_idx: field(f, 14, 2) as u8,
        refresh_frame_context: flag(13),
        frame_parallel_decoding_mode: flag(10),
        allow_high_precision_mv: flag(6),
        interpolation_filter: field(f, 7, 3) as u8,
        ref_frame_sign_bias: [flag(22), flag(26), flag(30)],
        filter_level: p.filter_level,
        sharpness: p.sharpness_level,
        lossless: flag(31),
        segmentation_enabled: flag(16),
        segmentation_update_map: flag(18),
        segmentation_temporal_update: flag(17),
        tree_probs: p.mb_segment_tree_probs,
        pred_probs: p.segment_pred_probs,
        tile_cols_log2: p.log2_tile_columns,
        tile_rows_log2: p.log2_tile_rows,
        uncompressed_size: p.frame_header_length_in_bytes as usize,
        compressed_size: p.first_partition_size as usize,
        segments,
    }
}

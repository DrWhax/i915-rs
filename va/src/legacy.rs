//! VA-API parameter structures and safe parsers for legacy MFX hardware decode:
//! - JPEG Baseline (`va/va_dec_jpeg.h`)
//! - VP8 (`va/va_dec_vp8.h`)
//! - MPEG-2 Simple & Main (`va/va.h`)

use crate::ffi;
use crate::mem::Plain;
use i915_rs::legacy::{
    JpegComponent, JpegHuffTable, JpegParams, JpegSlice, Mpeg2Params, Mpeg2Slice, Vp8Params, MPEG2_DEFAULT_INTRA_QM,
};

// ============================================================================
// JPEG Baseline VA-API structs
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegPicComp {
    pub component_id: u8,
    pub h_sampling_factor: u8,
    pub v_sampling_factor: u8,
    pub quantiser_table_selector: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegPictureParameters {
    pub picture_width: u16,
    pub picture_height: u16,
    pub components: [JpegPicComp; 255],
    pub num_components: u8,
    pub color_space: u8,
    pub rotation: u32,
    pub crop_rectangle: ffi::VARectangle,
    pub va_reserved: [u32; 5],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegIqMatrix {
    pub load_quantiser_table: [u8; 4],
    pub quantiser_table: [[u8; 64]; 4],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegHuffEntry {
    pub num_dc_codes: [u8; 16],
    pub dc_values: [u8; 12],
    pub num_ac_codes: [u8; 16],
    pub ac_values: [u8; 162],
    pub pad: [u8; 2],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegHuffmanTable {
    pub load_huffman_table: [u8; 2],
    pub huffman_table: [JpegHuffEntry; 2],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegSliceComp {
    pub component_selector: u8,
    pub dc_table_selector: u8,
    pub ac_table_selector: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegSliceParameters {
    pub slice_data_size: u32,
    pub slice_data_offset: u32,
    pub slice_data_flag: u32,
    pub slice_horizontal_position: u32,
    pub slice_vertical_position: u32,
    pub components: [JpegSliceComp; 4],
    pub num_components: u8,
    pub restart_interval: u16,
    pub num_mcus: u32,
    pub va_reserved: [u32; 4],
}

// SAFETY: plain integer/array repr(C) structs matching libva ABI.
unsafe impl Plain for JpegPictureParameters {}
// SAFETY: as above.
unsafe impl Plain for JpegIqMatrix {}
// SAFETY: as above.
unsafe impl Plain for JpegHuffmanTable {}
// SAFETY: as above.
unsafe impl Plain for JpegSliceParameters {}

const _: () = assert!(std::mem::size_of::<JpegPictureParameters>() == 1060);
const _: () = assert!(std::mem::size_of::<JpegIqMatrix>() == 276);
const _: () = assert!(std::mem::size_of::<JpegHuffmanTable>() == 436);
const _: () = assert!(std::mem::size_of::<JpegSliceParameters>() == 56);

// ============================================================================
// JPEG Baseline Encode VA-API structs (`va/va_enc_jpeg.h`)
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegEncPictureParameters {
    pub reconstructed_picture: ffi::VASurfaceID,
    pub picture_width: u16,
    pub picture_height: u16,
    pub coded_buf: ffi::VABufferID,
    pub pic_flags: u32,
    pub sample_bit_depth: u8,
    pub num_scan: u8,
    pub num_components: u16,
    pub component_id: [u8; 4],
    pub quantiser_table_selector: [u8; 4],
    pub quality: u8,
    pub _pad: [u8; 3],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegEncSliceParameters {
    pub restart_interval: u16,
    pub num_components: u16,
    pub components: [JpegSliceComp; 4],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct JpegQMatrix {
    pub load_lum_quantiser_matrix: i32,
    pub load_chroma_quantiser_matrix: i32,
    pub lum_quantiser_matrix: [u8; 64],
    pub chroma_quantiser_matrix: [u8; 64],
    pub va_reserved: [u32; 4],
}

// SAFETY: plain integer/array repr(C) structs matching libva ABI.
unsafe impl Plain for JpegEncPictureParameters {}
// SAFETY: as above.
unsafe impl Plain for JpegEncSliceParameters {}
// SAFETY: as above.
unsafe impl Plain for JpegQMatrix {}

const _: () = assert!(std::mem::size_of::<JpegEncPictureParameters>() == 48);
const _: () = assert!(std::mem::size_of::<JpegEncSliceParameters>() == 32);
const _: () = assert!(std::mem::size_of::<JpegQMatrix>() == 152);

pub fn jpeg_params(
    p: &JpegPictureParameters,
    iq: Option<&JpegIqMatrix>,
    huff: Option<&JpegHuffmanTable>,
) -> JpegParams {
    let mut components = [JpegComponent { id: 0, h_sampling: 1, v_sampling: 1, q_selector: 0 }; 4];
    for i in 0..4 {
        let c = p.components[i];
        components[i] = JpegComponent {
            id: c.component_id,
            h_sampling: c.h_sampling_factor,
            v_sampling: c.v_sampling_factor,
            q_selector: c.quantiser_table_selector,
        };
    }
    let quant_tables = iq.map(|m| m.quantiser_table).unwrap_or([[16u8; 64]; 4]);
    let mut huff_tables = [JpegHuffTable {
        load: false,
        dc_bits: [0; 16],
        dc_values: [0; 12],
        ac_bits: [0; 16],
        ac_values: [0; 162],
    }; 2];
    if let Some(h) = huff {
        for i in 0..2 {
            huff_tables[i] = JpegHuffTable {
                load: h.load_huffman_table[i] != 0,
                dc_bits: h.huffman_table[i].num_dc_codes,
                dc_values: h.huffman_table[i].dc_values,
                ac_bits: h.huffman_table[i].num_ac_codes,
                ac_values: h.huffman_table[i].ac_values,
            };
        }
    }
    JpegParams {
        width: p.picture_width as u32,
        height: p.picture_height as u32,
        num_components: p.num_components,
        components,
        quant_tables,
        huff_tables,
    }
}

pub fn jpeg_slice(s: &JpegSliceParameters, base: usize) -> i915_rs::Result<JpegSlice> {
    let base_u32 = u32::try_from(base).map_err(|_| i915_rs::Error::Invalid("JPEG slice base overflow"))?;
    let data_offset = base_u32
        .checked_add(s.slice_data_offset)
        .ok_or(i915_rs::Error::Invalid("JPEG slice offset overflow"))?;
    Ok(JpegSlice {
        data_offset,
        data_size: s.slice_data_size,
        h_pos: s.slice_horizontal_position,
        v_pos: s.slice_vertical_position,
        num_components: s.num_components,
        comp_selectors: [
            s.components[0].component_selector,
            s.components[1].component_selector,
            s.components[2].component_selector,
            s.components[3].component_selector,
        ],
        restart_interval: s.restart_interval,
        num_mcus: s.num_mcus,
    })
}

// ============================================================================
// VP8 VA-API structs
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vp8BoolCoderContext {
    pub range: u8,
    pub value: u8,
    pub count: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vp8PictureParameters {
    pub frame_width: u32,
    pub frame_height: u32,
    pub last_ref_frame: ffi::VASurfaceID,
    pub golden_ref_frame: ffi::VASurfaceID,
    pub alt_ref_frame: ffi::VASurfaceID,
    pub out_of_loop_frame: ffi::VASurfaceID,
    pub pic_fields: u32,
    pub mb_segment_tree_probs: [u8; 3],
    pub loop_filter_level: [u8; 4],
    pub loop_filter_deltas_ref_frame: [i8; 4],
    pub loop_filter_deltas_mode: [i8; 4],
    pub prob_skip_false: u8,
    pub prob_intra: u8,
    pub prob_last: u8,
    pub prob_gf: u8,
    pub y_mode_probs: [u8; 4],
    pub uv_mode_probs: [u8; 3],
    pub mv_probs: [[u8; 19]; 2],
    pub bool_coder_ctx: Vp8BoolCoderContext,
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vp8SliceParameters {
    pub slice_data_size: u32,
    pub slice_data_offset: u32,
    pub slice_data_flag: u32,
    pub macroblock_offset: u32,
    pub num_of_partitions: u8,
    pub partition_size: [u32; 9],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vp8ProbabilityData {
    pub dct_coeff_probs: [u8; 1056],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vp8IqMatrix {
    pub quantization_index: [[u16; 6]; 4],
    pub va_reserved: [u32; 4],
}

// SAFETY: plain integer/array repr(C) structs matching libva ABI.
unsafe impl Plain for Vp8PictureParameters {}
// SAFETY: as above.
unsafe impl Plain for Vp8SliceParameters {}
// SAFETY: as above.
unsafe impl Plain for Vp8ProbabilityData {}
// SAFETY: as above.
unsafe impl Plain for Vp8IqMatrix {}

const _: () = assert!(std::mem::size_of::<Vp8PictureParameters>() == 112);
const _: () = assert!(std::mem::size_of::<Vp8SliceParameters>() == 72);
const _: () = assert!(std::mem::size_of::<Vp8ProbabilityData>() == 1072);
const _: () = assert!(std::mem::size_of::<Vp8IqMatrix>() == 64);

pub fn vp8_params(
    p: &Vp8PictureParameters,
    s: &Vp8SliceParameters,
    iq: &Vp8IqMatrix,
    prob: &Vp8ProbabilityData,
) -> Vp8Params {
    let f = p.pic_fields;
    let bit = |at: u32| (f >> at) & 1 != 0;
    Vp8Params {
        width: p.frame_width,
        height: p.frame_height,
        // VA-API key_frame bit: 0 means keyframe, 1 means interframe.
        key_frame: !bit(0),
        version: ((f >> 1) & 7) as u8,
        segmentation_enabled: bit(4),
        update_mb_seg_map: bit(5),
        filter_type: bit(7),
        sharpness_level: ((f >> 8) & 7) as u8,
        loop_filter_adj_enable: bit(11),
        sign_bias_golden: bit(13),
        sign_bias_alternate: bit(14),
        mb_no_coeff_skip: bit(15),
        loop_filter_disable: bit(16),
        mb_segment_tree_probs: p.mb_segment_tree_probs,
        loop_filter_level: p.loop_filter_level,
        loop_filter_deltas_ref: p.loop_filter_deltas_ref_frame,
        loop_filter_deltas_mode: p.loop_filter_deltas_mode,
        prob_skip_false: p.prob_skip_false,
        prob_intra: p.prob_intra,
        prob_last: p.prob_last,
        prob_gf: p.prob_gf,
        y_mode_probs: p.y_mode_probs,
        uv_mode_probs: p.uv_mode_probs,
        mv_probs: p.mv_probs,
        bool_range: p.bool_coder_ctx.range,
        bool_value: p.bool_coder_ctx.value,
        bool_count: p.bool_coder_ctx.count,
        quant_index: iq.quantization_index,
        coeff_probs: prob.dct_coeff_probs,
        slice_data_offset: s.slice_data_offset,
        macroblock_offset: s.macroblock_offset,
        num_partitions: s.num_of_partitions,
        partition_size: s.partition_size,
    }
}

// ============================================================================
// MPEG-2 VA-API structs
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Mpeg2PictureParameters {
    pub horizontal_size: u16,
    pub vertical_size: u16,
    pub forward_reference_picture: ffi::VASurfaceID,
    pub backward_reference_picture: ffi::VASurfaceID,
    pub picture_coding_type: i32,
    pub f_code: i32,
    pub picture_coding_extension: u32,
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Mpeg2IqMatrix {
    pub load_intra_quantiser_matrix: i32,
    pub load_non_intra_quantiser_matrix: i32,
    pub load_chroma_intra_quantiser_matrix: i32,
    pub load_chroma_non_intra_quantiser_matrix: i32,
    pub intra_quantiser_matrix: [u8; 64],
    pub non_intra_quantiser_matrix: [u8; 64],
    pub chroma_intra_quantiser_matrix: [u8; 64],
    pub chroma_non_intra_quantiser_matrix: [u8; 64],
    pub va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Mpeg2SliceParameters {
    pub slice_data_size: u32,
    pub slice_data_offset: u32,
    pub slice_data_flag: u32,
    pub macroblock_offset: u32,
    pub slice_horizontal_position: u32,
    pub slice_vertical_position: u32,
    pub quantiser_scale_code: i32,
    pub intra_slice_flag: i32,
    pub va_reserved: [u32; 4],
}

// SAFETY: plain integer/array repr(C) structs matching libva ABI.
unsafe impl Plain for Mpeg2PictureParameters {}
// SAFETY: as above.
unsafe impl Plain for Mpeg2IqMatrix {}
// SAFETY: as above.
unsafe impl Plain for Mpeg2SliceParameters {}

const _: () = assert!(std::mem::size_of::<Mpeg2PictureParameters>() == 40);
const _: () = assert!(std::mem::size_of::<Mpeg2IqMatrix>() == 288);
const _: () = assert!(std::mem::size_of::<Mpeg2SliceParameters>() == 48);

pub fn mpeg2_params(p: &Mpeg2PictureParameters, iq: Option<&Mpeg2IqMatrix>) -> Mpeg2Params {
    let e = p.picture_coding_extension;
    let bit = |at: u32| (e >> at) & 1 != 0;
    let intra_qm = match iq {
        Some(m) if m.load_intra_quantiser_matrix != 0 => m.intra_quantiser_matrix,
        _ => MPEG2_DEFAULT_INTRA_QM,
    };
    let non_intra_qm = match iq {
        Some(m) if m.load_non_intra_quantiser_matrix != 0 => m.non_intra_quantiser_matrix,
        _ => [16u8; 64],
    };
    Mpeg2Params {
        width: p.horizontal_size as u32,
        height: p.vertical_size as u32,
        picture_coding_type: p.picture_coding_type as u8,
        f_code: p.f_code as u16,
        intra_dc_precision: (e & 3) as u8,
        picture_structure: ((e >> 2) & 3) as u8,
        top_field_first: bit(4),
        frame_pred_frame_dct: bit(5),
        concealment_motion_vectors: bit(6),
        q_scale_type: bit(7),
        intra_vlc_format: bit(8),
        alternate_scan: bit(9),
        intra_qm,
        non_intra_qm,
    }
}

pub fn mpeg2_slice(s: &Mpeg2SliceParameters, base: usize) -> i915_rs::Result<Mpeg2Slice> {
    let base_u32 = u32::try_from(base).map_err(|_| i915_rs::Error::Invalid("MPEG-2 slice base overflow"))?;
    let data_offset = base_u32
        .checked_add(s.slice_data_offset)
        .ok_or(i915_rs::Error::Invalid("MPEG-2 slice offset overflow"))?;
    Ok(Mpeg2Slice {
        data_offset,
        data_size: s.slice_data_size,
        macroblock_offset: s.macroblock_offset,
        h_pos: s.slice_horizontal_position,
        v_pos: s.slice_vertical_position,
        quantiser_scale_code: s.quantiser_scale_code.clamp(1, 31) as u8,
    })
}

//! Typed HCP (the pipeline for HEVC and VP9) commands for Gen12 media,
//! decode only; so far those that VP9 needs.
//!
//! Layouts were taken word for word from batches captured from iHD (see
//! `tools/ihd-dump`), with field names from iHD's Gen12 command definitions.

use crate::batch::Batch;
use crate::drm::Bo;
use crate::error::Result;

const MFX_WAIT: u32 = 0x6800_0100;
const ATTR_SURFACE: u32 = 0x6;
const ATTR_BUFFER: u32 = 0xa;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

/// Wakes the power well of the HCP pipeline, so that the commands that
/// follow are not dropped.
pub fn force_wakeup(b: &mut Batch) {
    b.emit(&[0x1d << 23, 0x0300_0100]);
}

/// VD_CONTROL_STATE: starts the pipeline for a frame.
pub fn vd_control_initialize(b: &mut Batch) {
    b.emit(&[header(0x738a_0000, 3), 1, 0]);
}

/// VD_CONTROL_STATE with an implicit memory flush, then VD_PIPELINE_FLUSH:
/// what iHD ends a frame with.
pub fn finish(b: &mut Batch) {
    b.emit(&[header(0x738a_0000, 3), 0, 4]);
    b.emit(&[header(0x7780_0000, 2), 0x0001_0011]);
}

/// HCP_PIPE_MODE_SELECT: VP9 decode.
pub fn pipe_mode_select_vp9(b: &mut Batch) {
    const CODEC_STANDARD_VP9: u32 = 1 << 5;
    b.emit(&[MFX_WAIT, header(0x7380_0000, 7), CODEC_STANDARD_VP9, 0, 0, 0, 0, 0, MFX_WAIT]);
}

/// Which picture an HCP_SURFACE_STATE describes.
pub const SURFACE_DECODED: u32 = 0;
pub const SURFACE_LAST: u32 = 2;
pub const SURFACE_GOLDEN: u32 = 3;
pub const SURFACE_ALTERNATE: u32 = 4;

/// HCP_SURFACE_STATE for a Y-tiled NV12 (8-bit) or P010 (10-bit) surface:
/// `pitch` in bytes, `chroma_row` the row at which the chroma plane starts.
pub fn surface_state(b: &mut Batch, surface_id: u32, pitch: u32, chroma_row: u32, ten_bit: bool) {
    const PLANAR_420_8: u32 = 4 << 27;
    const P010: u32 = 13 << 27;
    let format = if ten_bit { P010 } else { PLANAR_420_8 };
    b.emit(&[header(0x7381_0000, 5), surface_id << 28 | (pitch - 1), format | chroma_row, 0xffff, 0]);
}

/// The buffers of a VP9 frame, for HCP_PIPE_BUF_ADDR_STATE.
pub struct PipeBuffers<'a> {
    pub decoded: &'a Bo,
    /// Working memory of the deblocking filter (for the row above, for the
    /// row above across a tile boundary, for the column to the left across
    /// one), then the same three for block metadata, then two for the
    /// bitstream decoder.
    pub deblock: [&'a Bo; 3],
    pub metadata: [&'a Bo; 3],
    pub decoder: [&'a Bo; 2],
    /// Motion vectors: written for this frame, and those of the frame
    /// before if this one may predict from them.
    pub motion: &'a Bo,
    pub motion_before: Option<&'a Bo>,
    /// Last, golden and alternate reference; for intra frames, the decoded
    /// picture itself in all three places.
    pub references: [&'a Bo; 3],
    pub probabilities: &'a Bo,
    pub segment_ids: &'a Bo,
}

/// HCP_PIPE_BUF_ADDR_STATE.
pub fn pipe_buf_addr<'a>(b: &mut Batch<'a>, p: &PipeBuffers<'a>) -> Result<()> {
    const WORDS: usize = 121;
    let mut w = [0u32; WORDS];
    w[0] = header(0x7382_0000, WORDS as u32);
    fn put<'a>(b: &mut Batch<'a>, w: &mut [u32; WORDS], at: usize, bo: &'a Bo, write: bool, attr: Option<u32>) -> Result<()> {
        let [lo, hi] = b.addr(bo, 0, write)?;
        w[at] = lo;
        w[at + 1] = hi;
        if let Some(attr) = attr {
            w[at + 2] = attr;
        }
        Ok(())
    }
    let w = &mut w;
    put(b, w, 1, p.decoded, true, Some(ATTR_SURFACE))?;
    for i in 0..3 {
        put(b, w, 4 + 3 * i, p.deblock[i], true, Some(ATTR_BUFFER))?;
        put(b, w, 13 + 3 * i, p.metadata[i], true, Some(ATTR_BUFFER))?;
    }
    put(b, w, 31, p.motion, true, Some(ATTR_SURFACE))?;
    // Eight reference pictures: the three in use, the rest filled with
    // the decoded picture as iHD does.
    for i in 0..8 {
        match p.references.get(i) {
            Some(reference) if !core::ptr::eq(*reference, p.decoded) => put(b, w, 37 + 2 * i, reference, false, None)?,
            _ => put(b, w, 37 + 2 * i, p.decoded, true, None)?,
        }
    }
    w[53] = ATTR_BUFFER;
    if let Some(before) = p.motion_before {
        put(b, w, 66, before, false, None)?;
    }
    w[82] = ATTR_SURFACE;
    put(b, w, 83, p.probabilities, true, Some(ATTR_BUFFER))?;
    put(b, w, 86, p.segment_ids, true, Some(ATTR_BUFFER))?;
    put(b, w, 89, p.decoder[0], true, Some(ATTR_BUFFER))?;
    put(b, w, 92, p.decoder[1], true, Some(ATTR_BUFFER))?;
    b.emit(&w[..]);
    Ok(())
}

/// HCP_IND_OBJ_BASE_ADDR_STATE: where the compressed frame is, `len` bytes.
pub fn ind_obj_base_addr<'a>(b: &mut Batch<'a>, bitstream: &'a Bo, len: u64) -> Result<()> {
    let mut w = [0u32; 29];
    w[0] = header(0x7383_0000, 29);
    let [lo, hi] = b.addr(bitstream, 0, false)?;
    let [bound_lo, bound_hi] = b.bound(bitstream, len.next_multiple_of(4096))?;
    (w[1], w[2], w[3], w[4], w[5]) = (lo, hi, ATTR_SURFACE, bound_lo, bound_hi);
    b.emit(&w);
    Ok(())
}

/// HCP_BSD_OBJECT: decode `len` bytes at `offset` in the bitstream buffer.
pub fn bsd_object(b: &mut Batch, offset: u32, len: u32) {
    b.emit(&[header(0x73a0_0000, 3), len, offset]);
}

/// One segment of a VP9 frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vp9Segment {
    pub skip: bool,
    /// The reference the segment's blocks are fixed to (0 intra, 1 to 3).
    pub reference: Option<u8>,
    /// Loop filter level by reference (intra, last, golden, alternate) and mode.
    pub filter_levels: [[u8; 2]; 4],
    /// Quantiser steps: luma DC and AC, chroma DC and AC.
    pub quantisers: [u16; 4],
}

/// HCP_VP9_SEGMENT_STATE.
pub fn vp9_segment_state(b: &mut Batch, id: u32, s: &Vp9Segment) {
    let flags = s.skip as u32 | s.reference.map_or(0, |r| (r as u32) << 1 | 1 << 3);
    let levels = |refs: [[u8; 2]; 2]| refs[0][0] as u32 | (refs[0][1] as u32) << 8 | (refs[1][0] as u32) << 16 | (refs[1][1] as u32) << 24;
    let l = s.filter_levels;
    let q = s.quantisers;
    b.emit(&[
        header(0x73b2_0000, 8),
        id,
        flags,
        levels([l[0], l[1]]),
        levels([l[2], l[3]]),
        q[0] as u32 | (q[1] as u32) << 16,
        q[2] as u32 | (q[3] as u32) << 16,
        0,
    ]);
}

/// A reference of a VP9 inter frame: its size, which may differ from the
/// frame's (the prediction is then scaled).
#[derive(Clone, Copy, Default)]
pub struct Vp9Reference {
    pub width: u32,
    pub height: u32,
    pub sign_bias: bool,
}

pub struct Vp9Pic {
    /// Frame size, rounded up to whole 8x8 blocks, and as coded.
    pub width: u32,
    pub height: u32,
    pub coded_width: u32,
    pub coded_height: u32,
    pub key_frame: bool,
    pub intra_only: bool,
    pub adapt_probabilities: bool,
    pub allow_high_precision_mv: bool,
    pub interpolation_filter: u8,
    pub references: Option<[Vp9Reference; 3]>,
    /// Whether motion vectors of the frame before may be predicted from.
    pub use_motion_before: bool,
    /// Whether the frame decoded before this one was an inter frame.
    pub after_inter_frame: bool,
    pub refresh_frame_context: bool,
    pub error_resilient_mode: bool,
    pub frame_parallel_decoding_mode: bool,
    pub filter_level: u8,
    pub sharpness: u8,
    pub segmentation_enabled: bool,
    pub segmentation_update_map: bool,
    pub segmentation_temporal_update: bool,
    pub lossless: bool,
    pub tile_cols_log2: u8,
    pub tile_rows_log2: u8,
    pub uncompressed_header_bytes: u32,
    pub compressed_header_bytes: u32,
    /// VP9 profile (0 for 8-bit 4:2:0, 2 for 10-bit 4:2:0).
    pub profile: u8,
    /// Pixel bit depth (8 or 10).
    pub bit_depth: u8,
}

/// HCP_VP9_PIC_STATE.
pub fn vp9_pic_state(b: &mut Batch, p: &Vp9Pic) {
    let bit = |on: bool, at: u32| (on as u32) << at;
    let refs = p.references.unwrap_or_default();
    let intra = p.key_frame || p.intra_only;
    // The segment map: written where the frame codes one; read where the
    // frame predicts it from the last one or keeps the last one, and
    // (to start it afresh) by frames that do not build on earlier ones.
    let map_out = p.segmentation_enabled && p.segmentation_update_map;
    let map_in = intra
        || p.error_resilient_mode
        || (p.segmentation_enabled && (p.segmentation_temporal_update || !p.segmentation_update_map));
    let flags = bit(!p.key_frame, 0)
        | bit(p.adapt_probabilities, 1)
        | bit(p.intra_only, 2)
        | bit(p.allow_high_precision_mv, 3)
        | (p.interpolation_filter as u32) << 4
        | bit(refs[0].sign_bias, 7)
        | bit(refs[1].sign_bias, 8)
        | bit(refs[2].sign_bias, 9)
        | bit(p.use_motion_before, 10)
        | bit(p.after_inter_frame, 13)
        | bit(p.refresh_frame_context, 14)
        | bit(p.error_resilient_mode, 15)
        | bit(p.frame_parallel_decoding_mode, 16)
        | (p.filter_level as u32) << 17
        | (p.sharpness as u32) << 23
        | bit(p.segmentation_enabled, 26)
        | bit(p.segmentation_update_map, 27)
        | bit(p.segmentation_temporal_update, 28)
        | bit(p.lossless, 29)
        | bit(map_out, 30)
        | bit(map_in, 31);
    // How a reference's size relates to the frame's, in 1/16384ths, and
    // the reference's size itself.
    let scale = |r: &Vp9Reference| match p.references {
        Some(_) => ((r.width << 14) / p.coded_width.max(1)) << 16 | (r.height << 14) / p.coded_height.max(1),
        None => 0,
    };
    let size = |r: &Vp9Reference| match p.references {
        Some(_) => (r.height - 1) << 16 | (r.width - 1),
        None => 0,
    };
    let mut w = [0u32; 42];
    w[0] = header(0x73b0_0000, 12);
    w[1] = (p.height - 1) << 16 | (p.width - 1);
    w[2] = flags;
    w[3] = p.tile_cols_log2 as u32
        | (p.tile_rows_log2 as u32) << 8
        | ((p.bit_depth.saturating_sub(8) as u32) & 0xf) << 24
        | ((p.profile as u32) & 0xf) << 28;
    (w[4], w[5], w[6]) = (scale(&refs[0]), scale(&refs[1]), scale(&refs[2]));
    (w[7], w[8], w[9]) = (size(&refs[0]), size(&refs[1]), size(&refs[2]));
    w[10] = p.compressed_header_bytes << 16 | p.uncompressed_header_bytes;
    w[11] = 2;
    // (The command proper is twelve words; iHD leaves thirty of no-ops
    // after it, where later hardware has more fields.)
    b.emit(&w);
}

// ---- HEVC ----

/// HCP_PIPE_MODE_SELECT: HEVC decode.
pub fn pipe_mode_select_hevc(b: &mut Batch) {
    b.emit(&[MFX_WAIT, header(0x7380_0000, 7), 0, 0, 0, 0, 0, 0, MFX_WAIT]);
}

/// The surface state that describes every reference picture of an HEVC frame.
pub const SURFACE_REFERENCES: u32 = 5;

/// The buffers of an HEVC frame, for HCP_PIPE_BUF_ADDR_STATE.
pub struct HevcBuffers<'a> {
    pub decoded: &'a Bo,
    /// Working memory of the deblocking filter, of block metadata and of
    /// the sample adaptive offset filter: each for the row above, for the
    /// row above across a tile boundary, and for the column to the left
    /// across one. Then one more row buffer of the offset filter.
    pub deblock: [&'a Bo; 3],
    pub metadata: [&'a Bo; 3],
    pub offset_filter: [&'a Bo; 3],
    pub offset_filter_rows: &'a Bo,
    /// Motion vectors written for this picture.
    pub motion: &'a Bo,
    /// Up to eight reference pictures, each with the motion vectors that
    /// were written when it was decoded.
    pub references: &'a [(&'a Bo, &'a Bo)],
}

/// HCP_PIPE_BUF_ADDR_STATE for HEVC.
pub fn pipe_buf_addr_hevc<'a>(b: &mut Batch<'a>, p: &HevcBuffers<'a>) -> Result<()> {
    const WORDS: usize = 121;
    let mut w = [0u32; WORDS];
    w[0] = header(0x7382_0000, WORDS as u32);
    fn put<'a>(b: &mut Batch<'a>, w: &mut [u32; WORDS], at: usize, bo: &'a Bo, write: bool, attr: Option<u32>) -> Result<()> {
        let [lo, hi] = b.addr(bo, 0, write)?;
        w[at] = lo;
        w[at + 1] = hi;
        if let Some(attr) = attr {
            w[at + 2] = attr;
        }
        Ok(())
    }
    let w = &mut w;
    put(b, w, 1, p.decoded, true, Some(ATTR_SURFACE))?;
    for i in 0..3 {
        put(b, w, 4 + 3 * i, p.deblock[i], true, Some(ATTR_BUFFER))?;
        put(b, w, 13 + 3 * i, p.metadata[i], true, Some(ATTR_SURFACE))?;
        put(b, w, 22 + 3 * i, p.offset_filter[i], true, Some(ATTR_SURFACE))?;
    }
    put(b, w, 31, p.motion, true, Some(ATTR_SURFACE))?;
    // Eight places for references and their motion vectors; those not in
    // use repeat the first reference (or, in a picture without any, the
    // picture itself), as iHD fills them.
    for i in 0..8 {
        match p.references.get(i).or(p.references.first()) {
            Some((picture, motion)) => {
                put(b, w, 37 + 2 * i, picture, false, None)?;
                put(b, w, 66 + 2 * i, motion, false, None)?;
            }
            None => put(b, w, 37 + 2 * i, p.decoded, true, None)?,
        }
    }
    w[53] = ATTR_BUFFER;
    w[82] = ATTR_SURFACE;
    put(b, w, 95, p.offset_filter_rows, true, Some(ATTR_SURFACE))?;
    b.emit(&w[..]);
    Ok(())
}

/// HCP_QM_STATE: one scaling list. `size` is 0 for 4x4 up to 3 for 32x32;
/// `inter` and `component` say which blocks it is for; `list` holds the
/// factors in raster order (16 of them for 4x4, else 64) and `dc` the
/// factor of the DC coefficient (16x16 and 32x32 only).
pub fn qm_state(b: &mut Batch, size: u32, inter: bool, component: u32, dc: u8, list: &[u8]) {
    let mut w = [0u32; 18];
    w[0] = header(0x7384_0000, 18);
    w[1] = inter as u32 | size << 1 | component << 3 | (dc as u32) << 5;
    for (i, &factor) in list.iter().take(64).enumerate() {
        w[2 + i / 4] |= (factor as u32) << (8 * (i % 4));
    }
    b.emit(&w);
}

pub struct HevcPic {
    /// Picture size in minimum coding blocks.
    pub width_min_cbs: u32,
    pub height_min_cbs: u32,
    /// Sizes as base-two logarithms: minimum coding block, coding tree
    /// block, minimum and maximum transform block, minimum and maximum
    /// PCM block.
    pub log2_min_cb: u32,
    pub log2_ctb: u32,
    pub log2_min_tb: u32,
    pub log2_max_tb: u32,
    pub log2_min_pcm: u32,
    pub log2_max_pcm: u32,
    pub sample_adaptive_offset: bool,
    pub pcm: bool,
    pub cu_qp_delta: bool,
    pub diff_cu_qp_delta_depth: u32,
    pub pcm_loop_filter_disabled: bool,
    pub constrained_intra_pred: bool,
    pub log2_parallel_merge_level_minus2: u32,
    pub sign_data_hiding: bool,
    pub loop_filter_across_tiles: bool,
    pub entropy_coding_sync: bool,
    pub tiles: bool,
    pub weighted_pred: bool,
    pub weighted_bipred: bool,
    pub transform_skip: bool,
    pub amp: bool,
    pub transquant_bypass: bool,
    pub strong_intra_smoothing: bool,
    pub cb_qp_offset: i32,
    pub cr_qp_offset: i32,
    pub max_transform_hierarchy_depth_intra: u32,
    pub max_transform_hierarchy_depth_inter: u32,
    pub pcm_bit_depth_luma_minus1: u32,
    pub pcm_bit_depth_chroma_minus1: u32,
    pub bit_depth_luma: u32,
    pub bit_depth_chroma: u32,
}

/// HCP_PIC_STATE (4:2:0, 8 or 10 bits).
pub fn hevc_pic_state(b: &mut Batch, p: &HevcPic) {
    let bit = |on: bool, at: u32| (on as u32) << at;
    let mut w = [0u32; 41];
    w[0] = header(0x7390_0000, 41);
    w[1] = (p.height_min_cbs - 1) << 16 | (p.width_min_cbs - 1);
    const CHROMA_420: u32 = 1 << 29;
    w[2] = (p.log2_min_cb - 3) & 3
        | ((p.log2_ctb - 3) & 3) << 2
        | ((p.log2_min_tb - 2) & 3) << 4
        | ((p.log2_max_tb - 2) & 3) << 6
        | (p.log2_min_pcm.wrapping_sub(3) & 3) << 8
        | (p.log2_max_pcm.wrapping_sub(3) & 3) << 10
        | CHROMA_420;
    // (As iHD has it for every picture.)
    w[3] = 1 << 21;
    const FRAME: u32 = 1 << 21;
    w[4] = bit(p.sample_adaptive_offset, 3)
        | bit(p.pcm, 4)
        | bit(p.cu_qp_delta, 5)
        | (p.diff_cu_qp_delta_depth & 3) << 6
        | bit(p.pcm_loop_filter_disabled, 8)
        | bit(p.constrained_intra_pred, 9)
        | (p.log2_parallel_merge_level_minus2 & 7) << 10
        | bit(p.sign_data_hiding, 13)
        | bit(p.loop_filter_across_tiles, 15)
        | bit(p.entropy_coding_sync, 16)
        | bit(p.tiles, 17)
        | bit(p.weighted_bipred, 18)
        | bit(p.weighted_pred, 19)
        | FRAME
        | bit(p.transform_skip, 22)
        | bit(p.amp, 23)
        | bit(p.transquant_bypass, 25)
        | bit(p.strong_intra_smoothing, 26);
    w[5] = (p.cb_qp_offset as u32 & 0x1f)
        | (p.cr_qp_offset as u32 & 0x1f) << 5
        | (p.max_transform_hierarchy_depth_intra & 7) << 10
        | (p.max_transform_hierarchy_depth_inter & 7) << 13
        | (p.pcm_bit_depth_chroma_minus1 & 0xf) << 16
        | (p.pcm_bit_depth_luma_minus1 & 0xf) << 20
        | ((p.bit_depth_chroma - 8) & 7) << 24
        | ((p.bit_depth_luma - 8) & 7) << 27;
    b.emit(&w);
}

/// HCP_TILE_STATE: the first coding tree block of every tile column and row.
pub fn hevc_tile_state(b: &mut Batch, column_starts: &[u32], row_starts: &[u32]) {
    let mut w = [0u32; 17];
    w[0] = header(0x7391_0000, 17);
    w[1] = (row_starts.len() as u32 - 1) | (column_starts.len() as u32 - 1) << 5;
    for (i, &start) in column_starts.iter().take(20).enumerate() {
        w[2 + i / 4] |= (start & 0xff) << (8 * (i % 4));
    }
    for (i, &start) in row_starts.iter().take(22).enumerate() {
        w[7 + i / 4] |= (start & 0xff) << (8 * (i % 4));
    }
    b.emit(&w);
}

/// One entry of a reference picture list.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HevcListEntry {
    /// Which of the eight reference places the picture is in.
    pub place: u32,
    /// The picture's distance in output order (this picture's count minus
    /// the reference's), clipped to a signed byte.
    pub distance: i8,
    pub long_term: bool,
}

/// HCP_REF_IDX_STATE: reference picture list 0 or 1 of a slice.
pub fn hevc_ref_idx_state(b: &mut Batch, list: u32, entries: &[HevcListEntry]) {
    let mut w = [0u32; 18];
    w[0] = header(0x7392_0000, 18);
    w[1] = list | (entries.len().saturating_sub(1) as u32 & 0xf) << 1;
    const FRAME: u32 = 1 << 15;
    for (i, e) in entries.iter().take(16).enumerate() {
        w[2 + i] = e.distance as u8 as u32 | (e.place & 7) << 8 | (e.long_term as u32) << 13 | FRAME;
    }
    b.emit(&w);
}

/// Weighted prediction of one reference: the weight's difference from the
/// default and the offset, for luma and for the two chroma components.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HevcWeight {
    pub luma: (i8, i8),
    pub chroma: [(i8, i8); 2],
}

/// HCP_WEIGHTOFFSET_STATE: the prediction weights of list 0 or 1 of a slice.
pub fn hevc_weightoffset_state(b: &mut Batch, list: u32, weights: &[HevcWeight]) {
    let mut w = [0u32; 42];
    w[0] = header(0x7393_0000, 42);
    w[1] = list;
    let byte = |v: i8| v as u8 as u32;
    // (Offsets are sixteen bits wide for the hardware, the upper byte kept
    // apart from the lower: for these eight-bit ones it repeats the sign.)
    let high = |v: i8| if v < 0 { 0xff } else { 0 };
    for (i, weight) in weights.iter().take(16).enumerate() {
        w[2 + i] = byte(weight.luma.0) | byte(weight.luma.1) << 8 | high(weight.luma.1) << 24;
        let [cb, cr] = weight.chroma;
        w[18 + i] = byte(cb.0) | byte(cb.1) << 8 | byte(cr.0) << 16 | byte(cr.1) << 24;
        w[34 + i / 2] |= (high(cb.1) | high(cr.1) << 8) << (16 * (i % 2));
    }
    b.emit(&w);
}

pub struct HevcSliceState {
    /// Where the slice segment starts, where the next one does (zero for
    /// the last), and where the slice it belongs to started, each as
    /// column and row of a coding tree block.
    pub start: (u32, u32),
    pub next: (u32, u32),
    pub slice_start: (u32, u32),
    /// 0 B, 1 P, 2 I.
    pub slice_type: u32,
    pub last: bool,
    pub dependent: bool,
    pub temporal_mvp: bool,
    pub qp: i32,
    pub cb_qp_offset: i32,
    pub cr_qp_offset: i32,
    pub deblocking_disabled: bool,
    pub tc_offset_div2: i32,
    pub beta_offset_div2: i32,
    pub loop_filter_across_slices: bool,
    pub sao_luma: bool,
    pub sao_chroma: bool,
    pub mvd_l1_zero: bool,
    /// No reference of the slice comes after the picture in output order.
    pub low_delay: bool,
    pub collocated_from_l0: bool,
    pub luma_log2_weight_denom: u32,
    pub chroma_log2_weight_denom: u32,
    pub cabac_init: bool,
    pub max_merge_idx: u32,
    /// The collocated picture: for the caller of the decoder its index in
    /// the slice's list, for the hardware its place among the references.
    pub collocated_ref_idx: u32,
    /// Bytes from the start of the slice's NAL unit to its slice data.
    pub header_bytes: u32,
}

/// HCP_SLICE_STATE.
pub fn hevc_slice_state(b: &mut Batch, s: &HevcSliceState) {
    let bit = |on: bool, at: u32| (on as u32) << at;
    let at = |(x, y): (u32, u32)| (x & 0x3ff) | (y & 0x3ff) << 16;
    let mut w = [0u32; 13];
    w[0] = header(0x7394_0000, 13);
    w[1] = at(s.start);
    w[2] = at(s.next);
    w[3] = (s.slice_type & 3)
        | bit(s.last, 2)
        | bit(s.qp < 0, 3)
        | bit(s.dependent, 4)
        | bit(s.temporal_mvp, 5)
        | (s.qp.unsigned_abs() & 0x3f) << 6
        | (s.cb_qp_offset as u32 & 0x1f) << 12
        | (s.cr_qp_offset as u32 & 0x1f) << 17;
    w[4] = bit(s.deblocking_disabled, 0)
        | (s.tc_offset_div2 as u32 & 0xf) << 1
        | (s.beta_offset_div2 as u32 & 0xf) << 5
        | bit(s.loop_filter_across_slices, 10)
        | bit(s.sao_chroma, 11)
        | bit(s.sao_luma, 12)
        | bit(s.mvd_l1_zero, 13)
        | bit(s.low_delay, 14)
        | bit(s.collocated_from_l0, 15)
        | (s.chroma_log2_weight_denom & 7) << 16
        | (s.luma_log2_weight_denom & 7) << 19
        | bit(s.cabac_init, 22)
        | (s.max_merge_idx & 7) << 23
        | (s.collocated_ref_idx & 7) << 26;
    w[5] = s.header_bytes & 0xffff;
    w[11] = at(s.slice_start);
    b.emit(&w);
}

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

/// HCP_SURFACE_STATE for a Y-tiled NV12 surface: `pitch` in bytes,
/// `chroma_row` the row at which the chroma plane starts.
pub fn surface_state(b: &mut Batch, surface_id: u32, pitch: u32, chroma_row: u32) {
    const PLANAR_420_8: u32 = 4 << 27;
    b.emit(&[header(0x7381_0000, 5), surface_id << 28 | (pitch - 1), PLANAR_420_8 | chroma_row, 0xffff, 0]);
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
    w[3] = p.tile_cols_log2 as u32 | (p.tile_rows_log2 as u32) << 8;
    (w[4], w[5], w[6]) = (scale(&refs[0]), scale(&refs[1]), scale(&refs[2]));
    (w[7], w[8], w[9]) = (size(&refs[0]), size(&refs[1]), size(&refs[2]));
    w[10] = p.compressed_header_bytes << 16 | p.uncompressed_header_bytes;
    w[11] = 2;
    // (The command proper is twelve words; iHD leaves thirty of no-ops
    // after it, where later hardware has more fields.)
    b.emit(&w);
}

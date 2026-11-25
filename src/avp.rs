//! Typed AVP (AV1 pipeline) commands for Gen12 media, decode only.
//!
//! Layouts follow iHD's Gen12 command definitions and were checked word for
//! word against batches captured from iHD (see `tools/ihd-dump`).

use crate::batch::Batch;
use crate::drm::Bo;
use crate::error::Result;

const MFX_WAIT: u32 = 0x6800_0100;
const ATTR_DEFAULT: u32 = 0x6;
const ATTR_REFERENCE: u32 = 0xa;
/// Attribute bit selecting the engine's internal row-store cache instead of a buffer.
const ROWSTORE_CACHE: u32 = 1 << 12;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

/// Wakes the HEVC/AVP power well so the commands that follow are not dropped.
/// iHD sends it twice.
pub fn force_wakeup(b: &mut Batch) {
    for _ in 0..2 {
        b.emit(&[0x1d << 23, 0x0300_0100]);
    }
}

/// VD_CONTROL_STATE: starts the AVP pipeline for a frame.
pub fn vd_control_initialize(b: &mut Batch) {
    b.emit(&[header(0x718a_0000, 3), 1, 0]);
}

/// VD_CONTROL_STATE: asks for an implicit memory flush after a tile.
pub fn vd_control_flush(b: &mut Batch) {
    b.emit(&[header(0x718a_0000, 3), 0, 4]);
}

/// VD_PIPELINE_FLUSH for the AVP pipeline, as iHD issues it after each tile.
pub fn vd_pipeline_flush(b: &mut Batch) {
    b.emit(&[header(0x7780_0000, 2), 0x0010_0030]);
}

/// AVP_PIPE_MODE_SELECT: AV1 decode on a single engine.
pub fn pipe_mode_select(b: &mut Batch) {
    const CODEC_STANDARD_AV1: u32 = 2 << 5;
    b.emit(&[MFX_WAIT, header(0x7180_0000, 6), CODEC_STANDARD_AV1, 0, 0, 0, 0, MFX_WAIT]);
}

/// AVP_SURFACE_STATE for a Y-tiled NV12 (8-bit) or P010 (10-bit) surface.
/// `pitch` is in bytes.
pub fn surface_state(b: &mut Batch, surface_id: u32, pitch: u32, chroma_row: u32, ten_bit: bool) {
    const PLANAR_420_8: u32 = 4 << 27;
    const P010: u32 = 13 << 27;
    let format = if ten_bit { P010 } else { PLANAR_420_8 };
    b.emit(&[header(0x7181_0000, 5), surface_id << 28 | (pitch - 1), format | chroma_row, 0, 0]);
}

/// A row-store slot: either a position in the engine's internal cache
/// (in cache lines) or a real buffer.
#[derive(Clone, Copy)]
pub enum RowStore<'a> {
    Cache(u32),
    Buffer(&'a Bo),
}

/// Every buffer AVP_PIPE_BUF_ADDR_STATE names.
pub struct PipeBuffers<'a> {
    /// Reference pictures: slot 0 is the current frame, 1..=7 LAST..ALTREF.
    /// All empty for key frames.
    pub references: [Option<&'a Bo>; 8],
    pub decoded: &'a Bo,
    /// Pre-filter output, needed when intra block copy is allowed.
    pub intrabc: Option<&'a Bo>,
    pub cdf_init: &'a Bo,
    /// Where the adapted CDFs go; `None` if the frame does not save them.
    pub cdf_write: Option<&'a Bo>,
    pub segment_id_read: Option<&'a Bo>,
    pub segment_id_write: Option<&'a Bo>,
    /// Motion vector buffers of the references, same slots as `references`.
    pub collocated_mv: [Option<&'a Bo>; 8],
    pub current_mv: &'a Bo,
    pub bsd_line: RowStore<'a>,
    pub bsd_tile_line: &'a Bo,
    pub intra_pred_line: RowStore<'a>,
    pub intra_pred_tile_line: &'a Bo,
    pub spatial_mv_line: RowStore<'a>,
    pub spatial_mv_tile_line: &'a Bo,
    pub lr_meta_tile_column: &'a Bo,
    pub lr_tile_line: [&'a Bo; 3],
    pub deblock_line: [RowStore<'a>; 3],
    /// Y, U, V.
    pub deblock_tile_line: [&'a Bo; 3],
    pub deblock_tile_column: [&'a Bo; 3],
    pub cdef_line: RowStore<'a>,
    pub cdef_tile_line: &'a Bo,
    pub cdef_tile_column: &'a Bo,
    pub cdef_meta_tile_line: &'a Bo,
    pub cdef_meta_tile_column: &'a Bo,
    pub cdef_top_left_corner: &'a Bo,
    pub superres_tile_column: [&'a Bo; 3],
    pub lr_tile_column: [&'a Bo; 3],
    pub frame_status: &'a Bo,
    pub block_data_streamout: &'a Bo,
}

/// AVP_PIPE_BUF_ADDR_STATE.
pub fn pipe_buf_addr<'a>(b: &mut Batch<'a>, p: &PipeBuffers<'a>) -> Result<()> {
    let mut w = [0u32; 188];
    w[0] = header(0x7182_0000, 188);
    fn put<'a>(w: &mut [u32; 188], b: &mut Batch<'a>, at: usize, bo: &'a Bo, write: bool, attr: u32) -> Result<()> {
        w[at..at + 2].copy_from_slice(&b.addr(bo, 0, write)?);
        w[at + 2] = attr;
        Ok(())
    }
    fn row<'a>(w: &mut [u32; 188], b: &mut Batch<'a>, at: usize, store: RowStore<'a>, attr: u32) -> Result<()> {
        match store {
            RowStore::Cache(lines) => {
                w[at] = lines << 6;
                w[at + 2] = ROWSTORE_CACHE;
            }
            RowStore::Buffer(bo) => put(w, b, at, bo, true, attr)?,
        }
        Ok(())
    }
    let w = &mut w;

    put(w, b, 18, p.decoded, true, ATTR_DEFAULT)?;
    if let Some(bo) = p.intrabc {
        put(w, b, 24, bo, true, ATTR_DEFAULT)?;
    }
    put(w, b, 27, p.cdf_init, false, ATTR_DEFAULT)?;
    if let Some(bo) = p.cdf_write {
        put(w, b, 30, bo, true, ATTR_DEFAULT)?;
    } else {
        w[32] = ATTR_DEFAULT;
    }
    if let Some(bo) = p.segment_id_read {
        put(w, b, 33, bo, true, ATTR_DEFAULT)?;
    }
    if let Some(bo) = p.segment_id_write {
        put(w, b, 36, bo, true, ATTR_DEFAULT)?;
    }
    put(w, b, 56, p.current_mv, true, ATTR_DEFAULT)?;
    row(w, b, 62, p.bsd_line, ATTR_DEFAULT)?;
    put(w, b, 65, p.bsd_tile_line, true, ATTR_DEFAULT)?;
    row(w, b, 68, p.intra_pred_line, ATTR_DEFAULT)?;
    put(w, b, 71, p.intra_pred_tile_line, true, ATTR_DEFAULT)?;
    row(w, b, 74, p.spatial_mv_line, ATTR_DEFAULT)?;
    put(w, b, 77, p.spatial_mv_tile_line, true, ATTR_DEFAULT)?;
    put(w, b, 80, p.lr_meta_tile_column, true, ATTR_DEFAULT)?;
    // The attribute values per slot are iHD's.
    for (i, attr) in [ATTR_DEFAULT, ATTR_DEFAULT, ATTR_REFERENCE].into_iter().enumerate() {
        put(w, b, 83 + 3 * i, p.lr_tile_line[i], true, attr)?;
    }
    for (i, &line) in p.deblock_line.iter().enumerate() {
        row(w, b, 92 + 3 * i, line, ATTR_REFERENCE)?;
    }
    // The command orders the tile line buffers Y, V, U.
    for (at, plane) in [(101, 0), (104, 2), (107, 1)] {
        put(w, b, at, p.deblock_tile_line[plane], true, ATTR_REFERENCE)?;
    }
    for (i, column) in p.deblock_tile_column.into_iter().enumerate() {
        put(w, b, 110 + 3 * i, column, true, ATTR_REFERENCE)?;
    }
    row(w, b, 119, p.cdef_line, ATTR_DEFAULT)?;
    put(w, b, 128, p.cdef_tile_line, true, ATTR_DEFAULT)?;
    put(w, b, 137, p.cdef_tile_column, true, ATTR_DEFAULT)?;
    put(w, b, 140, p.cdef_meta_tile_line, true, ATTR_DEFAULT)?;
    put(w, b, 143, p.cdef_meta_tile_column, true, ATTR_DEFAULT)?;
    put(w, b, 146, p.cdef_top_left_corner, true, ATTR_DEFAULT)?;
    for i in 0..3 {
        put(w, b, 149 + 3 * i, p.superres_tile_column[i], true, ATTR_DEFAULT)?;
        put(w, b, 158 + 3 * i, p.lr_tile_column[i], true, ATTR_DEFAULT)?;
    }
    put(w, b, 176, p.frame_status, true, ATTR_DEFAULT)?;
    put(w, b, 179, p.block_data_streamout, true, ATTR_DEFAULT)?;

    for (i, bo) in p.references.iter().enumerate() {
        if let Some(bo) = bo {
            w[1 + 2 * i..3 + 2 * i].copy_from_slice(&b.addr(bo, 0, false)?);
        }
    }
    w[17] = ATTR_REFERENCE;
    for (i, bo) in p.collocated_mv.iter().enumerate() {
        if let Some(bo) = bo {
            w[39 + 2 * i..41 + 2 * i].copy_from_slice(&b.addr(bo, 0, false)?);
        }
    }
    w[55] = ATTR_DEFAULT;
    b.emit(&w[..]);
    Ok(())
}

/// AVP_IND_OBJ_BASE_ADDR_STATE: where tile data lives. `len` bytes are readable.
pub fn ind_obj_base_addr<'a>(b: &mut Batch<'a>, bitstream: &'a Bo, len: u64) -> Result<()> {
    const ATTR_BITSTREAM: u32 = 0x3;
    let [lo, hi] = b.addr(bitstream, 0, false)?;
    let [bound_lo, bound_hi] = b.bound(bitstream, len.next_multiple_of(4096))?;
    b.emit(&[header(0x7183_0000, 6), lo, hi, ATTR_BITSTREAM, bound_lo, bound_hi]);
    Ok(())
}

/// AVP_BSD_OBJECT: decode one tile from `len` bytes at `offset` in the bitstream buffer.
pub fn bsd_object(b: &mut Batch, offset: u32, len: u32) {
    b.emit(&[header(0x71a0_0000, 3), len, offset]);
}

pub struct TileCoding {
    pub tile_id: u32,
    /// Index of the tile within its tile group, and the group's index.
    pub index_in_group: u32,
    pub tile_group_id: u32,
    /// Position and size in superblocks.
    pub col_sb: u32,
    pub row_sb: u32,
    pub width_sb: u32,
    pub height_sb: u32,
    pub last_in_column: bool,
    pub last_in_row: bool,
    pub first_in_group: bool,
    pub last_in_group: bool,
    pub last_in_frame: bool,
    pub disable_cdf_update: bool,
    pub disable_frame_context_update: bool,
    pub tile_columns: u32,
    pub tile_rows: u32,
}

/// AVP_TILE_CODING (the seven-word form Gen12 uses).
pub fn tile_coding(b: &mut Batch, t: &TileCoding) {
    b.emit(&[
        header(0x7195_0000, 7),
        t.tile_id | t.index_in_group << 12 | t.tile_group_id << 24,
        t.col_sb | t.row_sb << 16,
        (t.width_sb - 1) | (t.height_sb - 1) << 16,
        (t.last_in_column as u32) << 25
            | (t.last_in_row as u32) << 26
            | (t.first_in_group as u32) << 27
            | (t.last_in_group as u32) << 28
            | (t.last_in_frame as u32) << 29
            | (t.disable_cdf_update as u32) << 30
            | (t.disable_frame_context_update as u32) << 31,
        1 | (t.tile_columns - 1) << 12 | (t.tile_rows - 1) << 22,
        0,
    ]);
}

pub struct Segment {
    pub id: u32,
    pub feature_mask: u32,
    pub delta_qindex: i32,
    pub skip: bool,
    pub global_mv: bool,
    pub lossless: bool,
    pub qm_level: [u8; 3],
    /// Luma vertical, luma horizontal, U, V.
    pub delta_lf: [i32; 4],
    pub ref_frame: u32,
}

/// AVP_SEGMENT_STATE for one segment.
pub fn segment_state(b: &mut Batch, s: &Segment) {
    let lf = |i: usize| (s.delta_lf[i] as u32 & 0x7f) << (7 * i);
    b.emit(&[
        header(0x71b2_0000, 4),
        s.id,
        s.feature_mask
            | (s.delta_qindex as u32 & 0x1ff) << 8
            | (s.skip as u32) << 17
            | (s.global_mv as u32) << 18
            | (s.lossless as u32) << 19
            | (s.qm_level[0] as u32) << 20
            | (s.qm_level[1] as u32) << 24
            | (s.qm_level[2] as u32) << 28,
        lf(0) | lf(1) | lf(2) | lf(3) | s.ref_frame << 28,
    ]);
}

/// AVP_INTER_PRED_STATE: for each reference (LAST..ALTREF) the order hints of
/// the references it used itself, plus which references can project motion.
pub fn inter_pred_state(b: &mut Batch, saved_order_hints: &[[u8; 7]; 7], projection_mask: u8) {
    let mut w = [0u32; 15];
    w[0] = header(0x7192_0000, 15);
    for (i, hints) in saved_order_hints.iter().enumerate() {
        w[1 + 2 * i] = u32::from_le_bytes([hints[0], hints[1], hints[2], hints[3]]);
        w[2 + 2 * i] = u32::from_le_bytes([hints[4], hints[5], hints[6], 0]);
    }
    w[2] |= (projection_mask as u32) << 24;
    b.emit(&w);
}

pub struct InloopFilter {
    /// Luma vertical, luma horizontal, U, V.
    pub level: [u8; 4],
    pub sharpness: u8,
    pub mode_ref_delta_enabled: bool,
    pub delta_lf_res: u8,
    pub delta_lf_multi: bool,
    pub delta_lf_present: bool,
    pub ref_deltas: [i8; 8],
    pub mode_deltas: [i8; 2],
    pub cdef_y_strength: [u8; 8],
    pub cdef_uv_strength: [u8; 8],
    pub cdef_bits: u8,
    pub cdef_damping_minus_3: u8,
    pub upscaled_width: u32,
    pub superres_denom: u8,
    pub lr_type: [u8; 3],
    /// 0 when loop restoration is off, else the unit size selector.
    pub lr_unit_size: u8,
    pub lr_uv_same_size: bool,
    pub luma_step: u32,
    pub luma_x0: u32,
    pub chroma_step: u32,
    pub chroma_x0: u32,
}

/// AVP_INLOOP_FILTER_STATE.
pub fn inloop_filter_state(b: &mut Batch, f: &InloopFilter) {
    let d = |v: i8| v as u32 & 0x7f;
    let strengths = |s: &[u8]| s.iter().enumerate().fold(0u32, |w, (i, &v)| w | (v as u32 & 0x3f) << (6 * i));
    b.emit(&[
        header(0x71b3_0000, 15),
        f.level[0] as u32
            | (f.level[1] as u32) << 6
            | (f.level[2] as u32) << 12
            | (f.level[3] as u32) << 18
            | (f.sharpness as u32) << 24
            | (f.mode_ref_delta_enabled as u32) << 27
            | (f.delta_lf_res as u32) << 28
            | (f.delta_lf_multi as u32) << 30
            | (f.delta_lf_present as u32) << 31,
        d(f.ref_deltas[0]) | d(f.ref_deltas[1]) << 8 | d(f.ref_deltas[2]) << 16 | d(f.ref_deltas[3]) << 24,
        d(f.ref_deltas[4]) | d(f.ref_deltas[5]) << 8 | d(f.ref_deltas[6]) << 16 | d(f.ref_deltas[7]) << 24,
        d(f.mode_deltas[0]) | d(f.mode_deltas[1]) << 8,
        strengths(&f.cdef_y_strength[..4]) | (f.cdef_bits as u32) << 28 | (f.cdef_damping_minus_3 as u32) << 30,
        strengths(&f.cdef_y_strength[4..]),
        strengths(&f.cdef_uv_strength[..4]),
        strengths(&f.cdef_uv_strength[4..]),
        (f.upscaled_width - 1) | (f.superres_denom as u32) << 16,
        f.lr_type[0] as u32
            | (f.lr_type[1] as u32) << 2
            | (f.lr_type[2] as u32) << 4
            | (f.lr_unit_size as u32) << 8
            | (f.lr_uv_same_size as u32) << 10,
        f.luma_step,
        f.luma_x0,
        f.chroma_step,
        f.chroma_x0,
    ]);
}

/// Scale factor meaning "same size as the current frame".
pub const SCALE_1X: u32 = 1 << 14;

/// Everything AVP_PIC_STATE carries, already derived from the headers.
#[derive(Default)]
pub struct Pic {
    pub width: u32,
    pub height: u32,
    pub ten_bit: bool,
    pub sb128: bool,
    pub enable_order_hint: bool,
    pub order_hint_bits: u8,
    pub enable_filter_intra: bool,
    pub enable_intra_edge_filter: bool,
    pub enable_dual_filter: bool,
    pub enable_interintra_compound: bool,
    pub enable_masked_compound: bool,
    pub enable_jnt_comp: bool,
    pub allow_screen_content_tools: bool,
    pub force_integer_mv: bool,
    pub allow_warped_motion: bool,
    pub use_cdef: bool,
    pub use_superres: bool,
    pub use_loop_restoration: bool,
    /// 0 = key, 1 = inter, 2 = intra-only, 3 = switch.
    pub frame_type: u32,
    pub error_resilient_mode: bool,
    pub allow_intrabc: bool,
    pub primary_ref_frame: u8,
    pub segmentation_enabled: bool,
    pub segmentation_update_map: bool,
    pub segmentation_temporal_update: bool,
    pub seg_id_pre_skip: bool,
    pub last_active_seg_id: u8,
    pub delta_q_present: bool,
    pub delta_q_res: u8,
    pub coded_lossless: bool,
    pub segment_map_is_zero: bool,
    pub segment_id_stream_in: bool,
    pub segment_id_stream_out: bool,
    pub base_q_idx: u8,
    /// Y DC, U DC, U AC, V DC, V AC.
    pub delta_q: [i8; 5],
    pub allow_high_precision_mv: bool,
    pub reference_select: bool,
    pub interpolation_filter: u8,
    pub is_motion_mode_switchable: bool,
    pub use_ref_frame_mvs: bool,
    /// Bit i set if reference i (1 = LAST .. 7 = ALTREF) is in the future.
    pub sign_bias: u8,
    pub order_hint: u8,
    pub reduced_tx_set: bool,
    pub tx_mode: u8,
    pub skip_mode_present: bool,
    /// Reference numbers (1 = LAST) of the skip mode pair.
    pub skip_mode_frames: [u8; 2],
    pub ref_frame_side: u8,
    /// Global motion per reference LAST..ALTREF: type, invalid flag, six
    /// parameters in the hardware's 16-bit form.
    pub gm_type: [u8; 7],
    pub gm_invalid: [bool; 7],
    pub gm_params: [[i16; 6]; 7],
    /// For inter frames: size of each reference (LAST..ALTREF).
    pub ref_sizes: Option<[(u32, u32); 7]>,
    /// Order hints of LAST..ALTREF.
    pub ref_order_hints: [u8; 7],
}

/// AVP_PIC_STATE for 4:2:0.
pub fn pic_state(b: &mut Batch, p: &Pic) {
    let mut w = [0u32; 51];
    w[0] = header(0x71b0_0000, 51);
    let pair = |lo: u32, hi: u32| (lo & 0xffff) | hi << 16;
    w[1] = pair(p.width - 1, p.height - 1);
    const CHROMA_420: u32 = 1;
    w[2] = CHROMA_420
        | (p.ten_bit as u32) << 3
        | (p.sb128 as u32) << 7
        | (p.enable_order_hint as u32) << 9
        | if p.enable_order_hint { (p.order_hint_bits as u32 - 1) << 10 } else { 0 }
        | (p.enable_filter_intra as u32) << 16
        | (p.enable_intra_edge_filter as u32) << 17
        | (p.enable_dual_filter as u32) << 18
        | (p.enable_interintra_compound as u32) << 19
        | (p.enable_masked_compound as u32) << 20
        | (p.enable_jnt_comp as u32) << 21;
    let intra_only = p.frame_type == 0 || p.frame_type == 2;
    w[3] = p.allow_screen_content_tools as u32
        | (p.force_integer_mv as u32) << 1
        | (p.allow_warped_motion as u32) << 2
        | (p.use_cdef as u32) << 4
        | (p.use_superres as u32) << 5
        | (p.use_loop_restoration as u32) << 6
        | p.frame_type << 16
        | (intra_only as u32) << 19
        | (p.error_resilient_mode as u32) << 22
        | (p.allow_intrabc as u32) << 23
        | (p.primary_ref_frame as u32) << 28;
    let q = |v: i8| v as u32 & 0x7f;
    w[4] = p.segmentation_enabled as u32
        | (p.segmentation_update_map as u32) << 1
        | ((p.segmentation_temporal_update && !intra_only) as u32) << 2
        | (p.seg_id_pre_skip as u32) << 3
        | (p.last_active_seg_id as u32) << 4
        | (p.delta_q_present as u32) << 7
        | (p.delta_q_res as u32) << 8
        | (p.coded_lossless as u32) << 10
        | (p.segment_map_is_zero as u32) << 11
        | (p.segment_id_stream_in as u32) << 12
        | (p.segment_id_stream_out as u32) << 13
        | (p.base_q_idx as u32) << 16
        | q(p.delta_q[0]) << 24;
    w[5] = q(p.delta_q[1]) | q(p.delta_q[2]) << 8 | q(p.delta_q[3]) << 16 | q(p.delta_q[4]) << 24;
    w[6] = p.allow_high_precision_mv as u32
        | (p.reference_select as u32) << 1
        | (p.interpolation_filter as u32) << 2
        | (p.is_motion_mode_switchable as u32) << 6
        | (p.use_ref_frame_mvs as u32) << 7
        | (p.sign_bias as u32) << 8
        | (p.order_hint as u32) << 16;
    w[7] = p.reduced_tx_set as u32
        | (p.tx_mode as u32) << 1
        | (p.skip_mode_present as u32) << 4
        | (p.skip_mode_frames[0] as u32) << 5
        | (p.skip_mode_frames[1] as u32) << 9
        | (p.ref_frame_side as u32) << 24;
    for i in 0..7 {
        w[8] |= (p.gm_type[i] as u32) << (3 * (i + 1)) | (p.gm_invalid[i] as u32) << (25 + i);
        for j in 0..3 {
            w[9 + 3 * i + j] = pair(p.gm_params[i][2 * j] as u16 as u32, p.gm_params[i][2 * j + 1] as u16 as u32);
        }
    }
    w[30] = 0x7654_3210;
    if let Some(sizes) = &p.ref_sizes {
        w[31] = pair(p.width - 1, p.height - 1);
        w[39] = pair(SCALE_1X, SCALE_1X);
        for (i, &(rw, rh)) in sizes.iter().enumerate() {
            w[32 + i] = pair(rw - 1, rh - 1);
            let horizontal = (rw * SCALE_1X + p.width / 2) / p.width;
            let vertical = (rh * SCALE_1X + p.height / 2) / p.height;
            w[40 + i] = pair(vertical, horizontal);
        }
    }
    let h = &p.ref_order_hints;
    w[47] = u32::from_le_bytes([p.order_hint, h[0], h[1], h[2]]);
    w[48] = u32::from_le_bytes([h[3], h[4], h[5], h[6]]);
    b.emit(&w);
}

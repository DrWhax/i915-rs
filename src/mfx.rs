//! Typed MFX (VDBOX) commands for Gen12 media, AVC decode only.
//!
//! Layouts follow Intel's Gen12 media manuals and were checked word for word
//! against batches captured from iHD (see `tools/ihd-dump`).

use crate::batch::Batch;
use crate::drm::Bo;
use crate::error::Result;
use crate::surface::Nv12Layout;

pub const MI_FORCE_WAKEUP: u32 = 0x1d << 23;
pub const MI_FLUSH_DW: u32 = (0x26 << 23) | 2;
pub const FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE: u32 = 1 << 7;
const MFX_WAIT: u32 = 0x6800_0100;

/// Memory attributes iHD uses for decode buffers and for reference pictures.
const ATTR_DEFAULT: u32 = 0x6;
const ATTR_REFERENCE: u32 = 0xa;
/// Attribute bit selecting the engine's internal row-store cache instead of a buffer.
const ROWSTORE_CACHE: u32 = 1 << 12;
/// Internal row-store cache slots, as iHD assigns them (checked against
/// captures up to 4096 wide). Progressive sequences keep all four row stores
/// in the cache; interlaced ones need a real buffer for the deblocking rows.
const CACHE_BSD_MPC: u32 = 0;
const CACHE_MPR: [u32; 2] = [256 << 6, 512 << 6];
const CACHE_INTRA: [u32; 2] = [512 << 6, 1024 << 6];
const CACHE_DEBLOCK: u32 = 768 << 6;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

/// Wakes the media power well so the commands that follow are not dropped.
pub fn force_wakeup(b: &mut Batch) {
    b.emit(&[MI_FORCE_WAKEUP, 0x0300_0200]);
}

pub fn flush(b: &mut Batch, flags: u32) {
    b.emit(&[MI_FLUSH_DW | flags, 0, 0, 0]);
}

/// MFX_PIPE_MODE_SELECT: AVC, VLD decode, long-format slice parameters.
pub fn pipe_mode_select(b: &mut Batch, post_deblocking: bool) {
    const AVC: u32 = 2;
    const LONG_FORMAT: u32 = 1 << 17;
    let output = if post_deblocking { 1 << 9 } else { 1 << 8 };
    b.emit(&[MFX_WAIT, header(0x7000_0000, 5), AVC | output | LONG_FORMAT, 0, 0, 0, MFX_WAIT]);
}

/// MFX_SURFACE_STATE for the decode target: Y-tiled NV12.
pub fn surface_state(b: &mut Batch, s: &Nv12Layout) {
    const Y_TILED: u32 = 3;
    const INTERLEAVE_CHROMA: u32 = 1 << 27;
    const PLANAR_420_8: u32 = 4 << 28;
    b.emit(&[
        header(0x7001_0000, 6),
        0,
        (s.aligned_height - 1) << 18 | (s.width - 1) << 4,
        PLANAR_420_8 | INTERLEAVE_CHROMA | (s.pitch - 1) << 3 | Y_TILED,
        s.aligned_height,
        s.aligned_height,
    ]);
}

/// MFX_PIPE_BUF_ADDR_STATE. Unused reference slots point at the first
/// reference, or at `dest` when there is none, as iHD does.
/// `deblock_rows` is the deblocking row store of an interlaced sequence
/// (256 bytes per macroblock column); progressive sequences pass `None`.
pub fn pipe_buf_addr<'a>(
    b: &mut Batch<'a>,
    dest: &'a Bo,
    post_deblocking: bool,
    refs: &[Option<&'a Bo>; 16],
    deblock_rows: Option<&'a Bo>,
) -> Result<()> {
    let mut w = [0u32; 68];
    w[0] = header(0x7002_0000, 68);
    let [lo, hi] = b.addr(dest, 0, true)?;
    let at = if post_deblocking { 4 } else { 1 };
    w[at..at + 3].copy_from_slice(&[lo, hi, ATTR_DEFAULT]);
    w[13..16].copy_from_slice(&[CACHE_INTRA[deblock_rows.is_some() as usize], 0, ROWSTORE_CACHE]);
    match deblock_rows {
        Some(rows) => {
            let [lo, hi] = b.addr(rows, 0, true)?;
            w[16..19].copy_from_slice(&[lo, hi, ATTR_REFERENCE]);
        }
        None => w[16..19].copy_from_slice(&[CACHE_DEBLOCK, 0, ROWSTORE_CACHE]),
    }
    let filler = match refs[0] {
        Some(bo) => b.addr(bo, 0, false)?,
        None => [lo, hi],
    };
    for (i, r) in refs.iter().enumerate() {
        let pair = match r {
            Some(bo) => b.addr(bo, 0, false)?,
            None => filler,
        };
        w[19 + 2 * i..21 + 2 * i].copy_from_slice(&pair);
    }
    w[51] = ATTR_REFERENCE;
    b.emit(&w);
    Ok(())
}

/// MFX_IND_OBJ_BASE_ADDR_STATE: where slice data lives. `len` bytes are readable.
pub fn ind_obj_base_addr<'a>(b: &mut Batch<'a>, bitstream: &'a Bo, len: u64) -> Result<()> {
    let mut w = [0u32; 26];
    w[0] = header(0x7003_0000, 26);
    w[1..3].copy_from_slice(&b.addr(bitstream, 0, false)?);
    w[3] = ATTR_DEFAULT;
    w[4..6].copy_from_slice(&b.bound(bitstream, len.next_multiple_of(4096))?);
    b.emit(&w);
    Ok(())
}

/// MFX_BSP_BUF_BASE_ADDR_STATE, using the internal row-store cache.
pub fn bsp_buf_base_addr(b: &mut Batch, interlaced: bool) {
    let mut w = [0u32; 10];
    w[0] = header(0x7004_0000, 10);
    w[1..4].copy_from_slice(&[CACHE_BSD_MPC, 0, ROWSTORE_CACHE]);
    w[4..7].copy_from_slice(&[CACHE_MPR[interlaced as usize], 0, ROWSTORE_CACHE]);
    b.emit(&w);
}

/// MFD_AVC_PICID_STATE: an identifier per frame store, `0xffff` if unused.
pub fn avc_picid_state(b: &mut Batch, ids: &[u16; 16]) {
    let mut w = [0u32; 10];
    w[0] = header(0x7125_0000, 10);
    for (word, pair) in w[2..].iter_mut().zip(ids.chunks(2)) {
        *word = pair[0] as u32 | (pair[1] as u32) << 16;
    }
    b.emit(&w);
}

pub struct AvcImg {
    pub width_mbs: u32,
    /// Height of the frame in macroblocks, also for field pictures.
    pub height_mbs: u32,
    /// 0 = frame, 1 = top field, 3 = bottom field.
    pub image_structure: u32,
    pub mbaff: bool,
    pub frame_mbs_only: bool,
    pub weighted_bipred_idc: u8,
    pub weighted_pred: bool,
    pub chroma_qp_index_offset: [i8; 2],
    pub transform_8x8: bool,
    pub direct_8x8_inference: bool,
    pub constrained_intra_pred: bool,
    pub non_reference: bool,
    pub cabac: bool,
    pub pic_init_qp_minus26: i8,
    pub num_ref_idx_active: [u8; 2],
    /// Number of reference frames available to this picture.
    pub num_ref_frames: u8,
    pub bottom_field_pic_order_present: bool,
    pub delta_pic_order_always_zero: bool,
    pub poc_type: u8,
    pub redundant_pic_cnt_present: bool,
    pub deblocking_filter_control_present: bool,
    pub log2_max_frame_num_minus4: u8,
    pub log2_max_poc_lsb_minus4: u8,
    pub frame_num: u32,
}

/// MFX_AVC_IMG_STATE for a 4:2:0 picture.
pub fn avc_img_state(b: &mut Batch, p: &AvcImg) {
    const CHROMA_420: u32 = 1 << 10;
    let mut w = [0u32; 21];
    w[0] = header(0x7100_0000, 21);
    w[1] = p.width_mbs * p.height_mbs;
    w[2] = (p.height_mbs - 1) << 16 | (p.width_mbs - 1);
    w[3] = p.image_structure << 8
        | (p.weighted_bipred_idc as u32) << 10
        | (p.weighted_pred as u32) << 12
        | (p.chroma_qp_index_offset[0] as u32 & 0x1f) << 16
        | (p.chroma_qp_index_offset[1] as u32 & 0x1f) << 24;
    w[4] = (p.image_structure != 0) as u32
        | (p.mbaff as u32) << 1
        | (p.frame_mbs_only as u32) << 2
        | (p.transform_8x8 as u32) << 3
        | (p.direct_8x8_inference as u32) << 4
        | (p.constrained_intra_pred as u32) << 5
        | (p.non_reference as u32) << 6
        | (p.cabac as u32) << 7
        | CHROMA_420;
    w[5] = 0x0800_0000; // command default
    w[13] = (p.pic_init_qp_minus26 as u8 as u32)
        | (p.num_ref_idx_active[0] as u32) << 8
        | (p.num_ref_idx_active[1] as u32) << 16
        | (p.num_ref_frames as u32) << 24;
    w[14] = p.bottom_field_pic_order_present as u32
        | (p.delta_pic_order_always_zero as u32) << 1
        | (p.poc_type as u32) << 2
        | (p.redundant_pic_cnt_present as u32) << 11
        | (p.deblocking_filter_control_present as u32) << 15
        | (p.log2_max_frame_num_minus4 as u32) << 16
        | (p.log2_max_poc_lsb_minus4 as u32) << 24;
    w[15] = p.frame_num << 16;
    b.emit(&w);
}

/// MFX_QM_STATE: `kind` 0..=3 is AVC 4x4 intra, 4x4 inter, 8x8 intra, 8x8 inter.
/// `matrix` holds up to 64 bytes in raster order.
pub fn qm_state(b: &mut Batch, kind: u32, matrix: &[u8]) {
    let mut bytes = [0u8; 64];
    bytes[..matrix.len()].copy_from_slice(matrix);
    let mut w = [0u32; 18];
    w[0] = header(0x7007_0000, 18);
    w[1] = kind;
    for (word, chunk) in w[2..].iter_mut().zip(bytes.as_chunks::<4>().0) {
        *word = u32::from_le_bytes(*chunk);
    }
    b.emit(&w);
}

/// MFX_AVC_DIRECTMODE_STATE: motion vector buffers and picture order counts.
/// Unused reference slots point at `dmv_unused`.
pub fn avc_directmode_state<'a>(
    b: &mut Batch<'a>,
    dmv_refs: &[Option<&'a Bo>; 16],
    dmv_unused: &'a Bo,
    dmv_current: &'a Bo,
    ref_pocs: &[[i32; 2]; 16],
    current_poc: [i32; 2],
) -> Result<()> {
    let mut w = [0u32; 71];
    w[0] = header(0x7102_0000, 71);
    for (i, r) in dmv_refs.iter().enumerate() {
        w[1 + 2 * i..3 + 2 * i].copy_from_slice(&b.addr(r.unwrap_or(dmv_unused), 0, false)?);
    }
    w[33] = ATTR_DEFAULT;
    w[34..36].copy_from_slice(&b.addr(dmv_current, 0, true)?);
    w[36] = ATTR_DEFAULT;
    for (i, poc) in ref_pocs.iter().enumerate() {
        w[37 + 2 * i] = poc[0] as u32;
        w[38 + 2 * i] = poc[1] as u32;
    }
    w[69] = current_poc[0] as u32;
    w[70] = current_poc[1] as u32;
    b.emit(&w);
    Ok(())
}

/// MFX_AVC_REF_IDX_STATE for reference list `list` (0 or 1).
pub fn avc_ref_idx_state(b: &mut Batch, list: u32, entries: &[u8; 32]) {
    let mut w = [0u32; 10];
    w[0] = header(0x7104_0000, 10);
    w[1] = list;
    for (word, chunk) in w[2..].iter_mut().zip(entries.as_chunks::<4>().0) {
        *word = u32::from_le_bytes(*chunk);
    }
    b.emit(&w);
}

/// MFX_AVC_WEIGHTOFFSET_STATE for list `list`: per reference, (weight, offset)
/// for luma, Cb and Cr.
pub fn avc_weightoffset_state(b: &mut Batch, list: u32, entries: &[[(i16, i16); 3]]) {
    let mut w = [0u32; 98];
    w[0] = header(0x7105_0000, 98);
    w[1] = list;
    for (i, entry) in entries.iter().take(32).enumerate() {
        for (c, &(weight, offset)) in entry.iter().enumerate() {
            w[2 + 3 * i + c] = weight as u16 as u32 | (offset as u16 as u32) << 16;
        }
    }
    b.emit(&w);
}

pub struct AvcSlice {
    /// 0 = P, 1 = B, 2 = I.
    pub slice_type: u32,
    pub qp: u8,
    pub cabac_init_idc: u8,
    pub disable_deblocking_filter_idc: u8,
    pub alpha_c0_offset_div2: i8,
    pub beta_offset_div2: i8,
    pub direct_spatial_mv_pred: bool,
    /// 0 = default, 1 = explicit, 2 = implicit weighted prediction.
    pub weighted_prediction: u8,
    pub log2_weight_denom: [u8; 2],
    pub num_ref_idx_active: [u8; 2],
    pub first_mb: u32,
    /// Macroblock position (x, y) of this slice and of the next one; for the
    /// last slice the next position is (0, picture height in macroblocks).
    pub pos: (u32, u32),
    pub next_pos: (u32, u32),
    pub last: bool,
}

/// MFX_AVC_SLICE_STATE.
pub fn avc_slice_state(b: &mut Batch, s: &AvcSlice) {
    let mut w = [0u32; 11];
    w[0] = header(0x7103_0000, 11);
    w[1] = s.slice_type;
    w[2] = s.log2_weight_denom[0] as u32
        | (s.log2_weight_denom[1] as u32) << 8
        | (s.num_ref_idx_active[0] as u32) << 16
        | (s.num_ref_idx_active[1] as u32) << 24;
    w[3] = (s.alpha_c0_offset_div2 as u32 & 0xf)
        | (s.beta_offset_div2 as u32 & 0xf) << 8
        | (s.qp as u32) << 16
        | (s.cabac_init_idc as u32) << 24
        | (s.disable_deblocking_filter_idc as u32) << 27
        | (s.direct_spatial_mv_pred as u32) << 29
        | (s.weighted_prediction as u32) << 30;
    w[4] = s.first_mb | s.pos.0 << 16 | s.pos.1 << 24;
    w[5] = s.next_pos.0 | s.next_pos.1 << 16;
    w[6] = (s.last as u32) << 19;
    w[9] = 0x2d00_0000; // command default (encoder rounding)
    b.emit(&w);
}

/// MFD_AVC_BSD_OBJECT: decode one slice. `offset`/`len` locate the slice NAL
/// unit in the bitstream buffer; `data_offset` is where slice data starts
/// inside it (byte offset with emulation prevention bytes not counted, bit offset).
pub fn avc_bsd_object(b: &mut Batch, offset: u32, len: u32, data_offset: (u32, u8), last: bool) {
    const INTRA_PRED_ERROR_CONTROL: u32 = 1 << 29;
    const FIX_PREV_MB_SKIPPED: u32 = 1 << 7;
    b.emit(&[
        header(0x7128_0000, 7),
        len,
        offset,
        INTRA_PRED_ERROR_CONTROL,
        data_offset.0 << 16 | FIX_PREV_MB_SKIPPED | (last as u32) << 3 | data_offset.1 as u32,
        0x8000_0003, // error concealment settings as iHD sets them
        0,
    ]);
}

//! Turns one parsed H.264 picture into MFX commands.

use crate::batch::Batch;
use crate::drm::Bo;
use crate::error::{Error, Result};
use crate::h264::{Pps, ScalingLists, SliceHeader, SliceType, Sps, Structure};
use crate::mfx;
use crate::surface::Nv12Layout;

const ZIGZAG_4X4: [usize; 16] = [0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15];
const ZIGZAG_8X8: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21,
    28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61,
    54, 47, 55, 62, 63,
];

fn to_raster<const N: usize>(zigzag: &[u8; N], scan: &[usize; N]) -> [u8; N] {
    let mut out = [0u8; N];
    for (v, &pos) in zigzag.iter().zip(scan) {
        out[pos] = *v;
    }
    out
}

/// A reference picture occupying one of the 16 frame stores.
pub struct Reference<'a> {
    pub surface: &'a Bo,
    /// Motion vectors written when this picture was decoded.
    pub dmv: &'a Bo,
    /// Top and bottom field order counts; 0 for a field not decoded yet.
    pub poc: [i32; 2],
    /// Identifier of the surface, unique among the references.
    pub id: u16,
}

/// Buffers one picture decodes with.
pub struct PictureBuffers<'a> {
    /// Y-tiled NV12 decode target.
    pub dest: &'a Bo,
    /// Slice NAL units, back to back.
    pub bitstream: &'a Bo,
    /// Motion vectors written for this picture.
    pub dmv_current: &'a Bo,
    /// Stand-in motion vector buffer for unused frame stores.
    pub dmv_unused: &'a Bo,
    /// Deblocking row store, required for interlaced sequences
    /// (256 bytes per macroblock column).
    pub deblock_rows: Option<&'a Bo>,
}

/// One slice of the picture.
pub struct Slice<'h> {
    pub header: &'h SliceHeader,
    /// Where the slice's NAL unit sits in the bitstream buffer.
    pub offset: u32,
    pub len: u32,
    /// Reference lists as MFX_AVC_REF_IDX_STATE entries; see [`ref_entry`].
    pub ref_lists: [Vec<u8>; 2],
}

/// A reference list entry: frame store index, which part of the frame it
/// refers to, and whether that is a long-term reference.
pub fn ref_entry(store: u8, structure: Structure, long_term: bool) -> u8 {
    let part = match structure {
        Structure::Frame => 0,
        Structure::Top => 0x20,
        Structure::Bottom => 0x21,
    };
    (store & 0xf) << 1 | part | (long_term as u8) << 6
}

/// Emits the commands that decode one picture (a frame or a single field).
/// `poc` holds the top and bottom field order counts, 0 for a field that is
/// not part of this picture.
#[allow(clippy::too_many_arguments)]
pub fn build_picture<'a>(
    b: &mut Batch<'a>,
    sps: &Sps,
    pps: &Pps,
    poc: [i32; 2],
    refs: &[Reference<'a>],
    slices: &[Slice],
    bufs: &PictureBuffers<'a>,
    layout: &Nv12Layout,
) -> Result<()> {
    let first = slices.first().ok_or(Error::Invalid("picture without slices"))?.header;
    let structure = first.structure;
    if sps.frame_mbs_only == bufs.deblock_rows.is_some() {
        return Err(Error::Invalid("deblocking row store must be given exactly for interlaced sequences"));
    }
    if slices.iter().any(|s| s.header.structure != structure) {
        return Err(Error::Invalid("slices of one picture disagree on its structure"));
    }
    if layout.width != sps.width_mbs * 16 || layout.height != sps.height_mbs() * 16 {
        return Err(Error::Invalid("surface does not match the sequence"));
    }
    if refs.len() > 16 {
        return Err(Error::Invalid("more than 16 reference frames"));
    }
    // The surface state below describes the target and every reference with
    // one geometry, and the engine writes 64 bytes of motion vectors per
    // macroblock (rows in pairs): no buffer may be smaller than that implies.
    let dmv_size = (sps.width_mbs * sps.height_mbs().next_multiple_of(2) * 64) as u64;
    let pictures = std::iter::once(bufs.dest).chain(refs.iter().map(|r| r.surface));
    let vectors = [bufs.dmv_current, bufs.dmv_unused].into_iter().chain(refs.iter().map(|r| r.dmv));
    if pictures.into_iter().any(|p| p.size() < layout.size()) || vectors.into_iter().any(|v| v.size() < dmv_size) {
        return Err(Error::Invalid("a buffer is too small for this picture"));
    }
    // The engine hangs waiting for macroblocks no slice delivers, so a
    // picture that does not begin at macroblock 0 cannot be submitted.
    if first.first_mb != 0 {
        return Err(Error::Invalid("picture does not start at its first macroblock"));
    }
    if slices.windows(2).any(|w| w[1].header.first_mb <= w[0].header.first_mb) {
        // Also what a duplicated or damaged slice looks like: drop the picture.
        return Err(Error::Invalid("slices out of order"));
    }
    let bitstream_len = slices.iter().map(|s| s.offset as u64 + s.len as u64).max().unwrap_or(0);

    let mut surfaces = [None; 16];
    let mut dmvs = [None; 16];
    let mut pocs = [[0i32; 2]; 16];
    let mut ids = [0xffffu16; 16];
    for (i, r) in refs.iter().enumerate() {
        surfaces[i] = Some(r.surface);
        dmvs[i] = Some(r.dmv);
        pocs[i] = r.poc;
        ids[i] = r.id;
    }

    let post_deblocking = slices.iter().any(|s| s.header.disable_deblocking_filter_idc != 1);
    mfx::pipe_mode_select(b, post_deblocking);
    mfx::surface_state(b, layout);
    mfx::pipe_buf_addr(b, bufs.dest, post_deblocking, &surfaces, bufs.deblock_rows)?;
    mfx::ind_obj_base_addr(b, bufs.bitstream, bitstream_len)?;
    mfx::bsp_buf_base_addr(b, !sps.frame_mbs_only);
    mfx::avc_picid_state(b, &ids);
    mfx::avc_img_state(
        b,
        &mfx::AvcImg {
            width_mbs: sps.width_mbs,
            height_mbs: sps.height_mbs(),
            image_structure: match structure {
                Structure::Frame => 0,
                Structure::Top => 1,
                Structure::Bottom => 3,
            },
            mbaff: first.mbaff,
            frame_mbs_only: sps.frame_mbs_only,
            weighted_bipred_idc: pps.weighted_bipred_idc,
            weighted_pred: pps.weighted_pred,
            chroma_qp_index_offset: pps.chroma_qp_index_offset,
            transform_8x8: pps.transform_8x8,
            direct_8x8_inference: sps.direct_8x8_inference,
            constrained_intra_pred: pps.constrained_intra_pred,
            non_reference: first.nal_ref_idc == 0,
            cabac: pps.cabac,
            pic_init_qp_minus26: pps.pic_init_qp - 26,
            // iHD reports the first slice's active counts here, not the PPS defaults.
            num_ref_idx_active: first.num_ref_idx_active.map(|n| n.max(1)),
            num_ref_frames: refs.len() as u8,
            bottom_field_pic_order_present: pps.bottom_field_pic_order_present,
            delta_pic_order_always_zero: sps.delta_pic_order_always_zero,
            poc_type: sps.poc_type,
            redundant_pic_cnt_present: pps.redundant_pic_cnt_present,
            deblocking_filter_control_present: pps.deblocking_filter_control_present,
            log2_max_frame_num_minus4: sps.log2_max_frame_num - 4,
            // Unused by the hardware unless POC type is 0; ffmpeg passes 12 then.
            log2_max_poc_lsb_minus4: if sps.poc_type == 0 { sps.log2_max_poc_lsb - 4 } else { 12 },
            frame_num: first.frame_num,
        },
    );

    let ScalingLists { l4, l8 } = pps.scaling(sps)?;
    for (kind, lists) in [&l4[..3], &l4[3..]].into_iter().enumerate() {
        let raster: Vec<u8> = lists.iter().flat_map(|l| to_raster(l, &ZIGZAG_4X4)).collect();
        mfx::qm_state(b, kind as u32, &raster);
    }
    for (kind, list) in l8.iter().enumerate() {
        mfx::qm_state(b, 2 + kind as u32, &to_raster(list, &ZIGZAG_8X8));
    }

    mfx::avc_directmode_state(b, &dmvs, bufs.dmv_unused, bufs.dmv_current, &pocs, poc)?;

    for (i, s) in slices.iter().enumerate() {
        let h = s.header;
        let (byte, bit) = h.data_offset;
        if byte as u64 >= s.len as u64 || byte > 0xffff {
            return Err(Error::Invalid("slice header longer than its NAL unit"));
        }
        let lists = match h.slice_type {
            SliceType::I => 0,
            SliceType::P => 1,
            SliceType::B => 2,
        };
        // 0 = default, 1 = explicit, 2 = implicit weighted prediction.
        let weighting = match h.slice_type {
            SliceType::I => 0,
            SliceType::P => pps.weighted_pred as u8,
            SliceType::B => pps.weighted_bipred_idc,
        };

        if lists == 0 {
            // iHD sends an empty list-0 state ahead of intra slices too.
            mfx::avc_ref_idx_state(b, 0, &[0; 32]);
        }
        for l in 0..lists {
            let list = &s.ref_lists[l];
            if list.len() != h.num_ref_idx_active[l] as usize || list.len() > 32 {
                return Err(Error::Invalid("reference list length"));
            }
            let mut entries = [0x80u8; 32];
            for (e, &entry) in entries.iter_mut().zip(list) {
                if (entry >> 1 & 0xf) as usize >= refs.len() || entry & 0x80 != 0 {
                    return Err(Error::Invalid("reference list names an empty frame store"));
                }
                *e = entry;
            }
            mfx::avc_ref_idx_state(b, l as u32, &entries);

            if weighting == 1 {
                let t = h.pred_weights.as_ref().ok_or(Error::Invalid("missing prediction weight table"))?;
                let default = |denom: u8| (1i16 << denom, 0i16);
                let wide = |(w, o): (i8, i8)| (w as i16, o as i16);
                let table: Vec<[(i16, i16); 3]> = t.weights[l]
                    .iter()
                    .map(|w| {
                        let luma = w.luma.map_or(default(t.luma_log2_denom), wide);
                        let [cb, cr] = w.chroma.map_or([default(t.chroma_log2_denom); 2], |c| c.map(wide));
                        [luma, cb, cr]
                    })
                    .collect();
                mfx::avc_weightoffset_state(b, l as u32, &table);
            }
        }

        let last = i + 1 == slices.len();
        // Rows are counted in the picture being decoded: field rows for a field.
        let pic_height = sps.height_mbs() / if structure.is_field() { 2 } else { 1 };
        let pos = |mb: u32| (mb % sps.width_mbs, mb / sps.width_mbs);
        mfx::avc_slice_state(
            b,
            &mfx::AvcSlice {
                slice_type: match h.slice_type {
                    SliceType::P => 0,
                    SliceType::B => 1,
                    SliceType::I => 2,
                },
                qp: h.qp,
                cabac_init_idc: h.cabac_init_idc,
                disable_deblocking_filter_idc: h.disable_deblocking_filter_idc,
                alpha_c0_offset_div2: h.alpha_c0_offset_div2,
                beta_offset_div2: h.beta_offset_div2,
                direct_spatial_mv_pred: h.direct_spatial_mv_pred,
                weighted_prediction: weighting,
                log2_weight_denom: match (&h.pred_weights, weighting, h.slice_type) {
                    (Some(t), 1, _) => [t.luma_log2_denom, t.chroma_log2_denom],
                    // Implicit weights have 5 fractional bits. iHD gives the same
                    // for B slices with default weighting, where it is unused.
                    (_, _, SliceType::B) => [5, 5],
                    _ => [0, 0],
                },
                num_ref_idx_active: h.num_ref_idx_active,
                first_mb: h.first_mb,
                pos: pos(h.first_mb),
                next_pos: if last { (0, pic_height) } else { pos(slices[i + 1].header.first_mb) },
                last,
            },
        );
        mfx::avc_bsd_object(b, s.offset, s.len, (byte as u32, bit), last);
    }
    Ok(())
}

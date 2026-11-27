//! HEVC bitstream syntax: NAL units, parameter sets and slice segment
//! headers, as far as decoding 4:2:0 video of the Main and Main 10 profiles
//! on hardware needs them.

use crate::error::{Error, Result};
use crate::h264::bits::BitReader;
use crate::hevcdec::ScalingLists;

fn invalid<T>(what: &'static str) -> Result<T> {
    Err(Error::Invalid(what))
}

/// NAL unit types (the ones that matter here).
pub const NAL_RADL_N: u8 = 6;
pub const NAL_RASL_N: u8 = 8;
pub const NAL_RASL_R: u8 = 9;
pub const NAL_BLA_W_LP: u8 = 16;
pub const NAL_BLA_N_LP: u8 = 18;
pub const NAL_IDR_W_RADL: u8 = 19;
pub const NAL_IDR_N_LP: u8 = 20;
pub const NAL_CRA: u8 = 21;
pub const NAL_VPS: u8 = 32;
pub const NAL_SPS: u8 = 33;
pub const NAL_PPS: u8 = 34;
pub const NAL_AUD: u8 = 35;
pub const NAL_EOS: u8 = 36;
pub const NAL_EOB: u8 = 37;

/// The two-byte header of a NAL unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NalHeader {
    pub kind: u8,
    pub layer: u8,
    pub temporal_id: u8,
}

impl NalHeader {
    pub fn parse(nal: &[u8]) -> Result<Self> {
        let (&a, &b) = (nal.first().ok_or(Error::Truncated)?, nal.get(1).ok_or(Error::Truncated)?);
        if a & 0x80 != 0 || b & 7 == 0 {
            return invalid("HEVC NAL unit header");
        }
        Ok(Self { kind: a >> 1 & 0x3f, layer: (a & 1) << 5 | b >> 3, temporal_id: (b & 7) - 1 })
    }

    /// A coded slice segment.
    pub fn is_slice(&self) -> bool {
        self.kind <= 9 || self.is_irap()
    }

    /// A picture that decoding can start at.
    pub fn is_irap(&self) -> bool {
        (16..=23).contains(&self.kind)
    }

    pub fn is_idr(&self) -> bool {
        self.kind == NAL_IDR_W_RADL || self.kind == NAL_IDR_N_LP
    }

    pub fn is_bla(&self) -> bool {
        (NAL_BLA_W_LP..=NAL_BLA_N_LP).contains(&self.kind)
    }

    /// A leading picture that depends on pictures before its random access point.
    pub fn is_rasl(&self) -> bool {
        self.kind == NAL_RASL_N || self.kind == NAL_RASL_R
    }

    pub fn is_radl(&self) -> bool {
        self.kind == NAL_RADL_N || self.kind == NAL_RADL_N + 1
    }

    /// A picture no other picture of its temporal layer predicts from.
    pub fn is_sublayer_non_reference(&self) -> bool {
        self.kind < 16 && self.kind % 2 == 0
    }
}

/// True if an Annex B stream starts with an HEVC NAL unit (a parameter set,
/// an access unit delimiter or a message), as opposed to an H.264 one.
pub fn is_annex_b(start: &[u8]) -> bool {
    let Some(at) = start.windows(3).position(|w| w == [0, 0, 1]) else { return false };
    matches!(start.get(at + 3..at + 5), Some(&[first, 1]) if matches!(first >> 1, NAL_VPS | NAL_SPS | NAL_PPS | NAL_AUD | 39))
}

/// A short-term reference picture set: differences in picture order count
/// to the pictures before and after, each with whether the current picture
/// may predict from it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ShortTermRps {
    pub before: Vec<(i32, bool)>,
    pub after: Vec<(i32, bool)>,
}

impl ShortTermRps {
    fn deltas(&self) -> usize {
        self.before.len() + self.after.len()
    }

    /// st_ref_pic_set(): set number `index` of `count`, which may be
    /// predicted from the sets before it.
    fn parse(r: &mut BitReader, index: usize, count: usize, sets: &[ShortTermRps]) -> Result<Self> {
        let predicted = index != 0 && r.flag()?;
        if !predicted {
            let (negative, positive) = (r.ue()? as usize, r.ue()? as usize);
            if negative > 16 || positive > 16 {
                return invalid("HEVC reference picture set size");
            }
            let mut set = ShortTermRps::default();
            let mut poc = 0i32;
            for _ in 0..negative {
                poc = poc.checked_sub(r.ue()?.min(1 << 15) as i32 + 1).ok_or(Error::Invalid("HEVC reference picture set"))?;
                set.before.push((poc, r.flag()?));
            }
            poc = 0;
            for _ in 0..positive {
                poc = poc.checked_add(r.ue()?.min(1 << 15) as i32 + 1).ok_or(Error::Invalid("HEVC reference picture set"))?;
                set.after.push((poc, r.flag()?));
            }
            return Ok(set);
        }
        let delta_idx = if index == count { r.ue()? as usize + 1 } else { 1 };
        let reference = sets.get(index.checked_sub(delta_idx).ok_or(Error::Invalid("HEVC reference picture set prediction"))?);
        let reference = reference.ok_or(Error::Invalid("HEVC reference picture set prediction"))?;
        let sign = r.flag()?;
        let abs = r.ue()?.min(1 << 15) as i32 + 1;
        let delta_rps = if sign { -abs } else { abs };
        // For each picture of the reference set, and for the reference
        // set's own picture: used by this one, or at least kept.
        let n = reference.deltas();
        let mut used = Vec::with_capacity(n + 1);
        let mut kept = Vec::with_capacity(n + 1);
        for _ in 0..=n {
            let u = r.flag()?;
            used.push(u);
            kept.push(u || r.flag()?);
        }
        let negatives = reference.before.len();
        let mut set = ShortTermRps::default();
        for (j, &(d, _)) in reference.after.iter().enumerate().rev() {
            if d + delta_rps < 0 && kept[negatives + j] {
                set.before.push((d + delta_rps, used[negatives + j]));
            }
        }
        if delta_rps < 0 && kept[n] {
            set.before.push((delta_rps, used[n]));
        }
        for (j, &(d, _)) in reference.before.iter().enumerate() {
            if d + delta_rps < 0 && kept[j] {
                set.before.push((d + delta_rps, used[j]));
            }
        }
        for (j, &(d, _)) in reference.before.iter().enumerate().rev() {
            if d + delta_rps > 0 && kept[j] {
                set.after.push((d + delta_rps, used[j]));
            }
        }
        if delta_rps > 0 && kept[n] {
            set.after.push((delta_rps, used[n]));
        }
        for (j, &(d, _)) in reference.after.iter().enumerate() {
            if d + delta_rps > 0 && kept[negatives + j] {
                set.after.push((d + delta_rps, used[negatives + j]));
            }
        }
        if set.before.len() > 16 || set.after.len() > 16 {
            return invalid("HEVC reference picture set size");
        }
        Ok(set)
    }
}

/// The positions of an up-right diagonal scan of a square block, as (x, y).
fn diagonal_scan(size: usize) -> Vec<(usize, usize)> {
    let mut out = Vec::with_capacity(size * size);
    let (mut x, mut y) = (0isize, 0isize);
    while out.len() < size * size {
        while y >= 0 {
            if (x as usize) < size && (y as usize) < size {
                out.push((x as usize, y as usize));
            }
            y -= 1;
            x += 1;
        }
        y = x;
        x = 0;
    }
    out
}

const DEFAULT_INTRA: [u8; 64] = [
    16, 16, 16, 16, 17, 18, 21, 24, 16, 16, 16, 16, 17, 19, 22, 25, 16, 16, 17, 18, 20, 22, 25, 29, 16, 16, 18, 21, 24, 27, 31, 36, 17, 17, 20, 24,
    30, 35, 41, 47, 18, 19, 22, 27, 35, 44, 54, 65, 21, 22, 25, 31, 41, 54, 70, 88, 24, 25, 29, 36, 47, 65, 88, 115,
];
const DEFAULT_INTER: [u8; 64] = [
    16, 16, 16, 16, 17, 18, 20, 24, 16, 16, 16, 17, 18, 20, 24, 25, 16, 16, 17, 18, 20, 24, 25, 28, 16, 17, 18, 20, 24, 25, 28, 33, 17, 18, 20, 24,
    25, 28, 33, 41, 18, 20, 24, 25, 28, 33, 41, 54, 20, 24, 25, 28, 33, 41, 54, 71, 24, 25, 28, 33, 41, 54, 71, 91,
];

/// The scaling lists a stream gets when it enables them without sending any.
pub fn default_scaling_lists() -> ScalingLists {
    let by_matrix = |m: usize| if m < 3 { DEFAULT_INTRA } else { DEFAULT_INTER };
    ScalingLists {
        l4: [[16; 16]; 6],
        l8: std::array::from_fn(by_matrix),
        l16: std::array::from_fn(by_matrix),
        l32: [DEFAULT_INTRA, DEFAULT_INTER],
        dc16: [16; 6],
        dc32: [16; 2],
    }
}

/// scaling_list_data(): lists are sent in diagonal order, and kept in raster order.
fn scaling_list_data(r: &mut BitReader) -> Result<ScalingLists> {
    let mut lists = default_scaling_lists();
    let defaults = default_scaling_lists();
    let (scan4, scan8) = (diagonal_scan(4), diagonal_scan(8));
    for size in 0..4 {
        let matrices = if size == 3 { 2 } else { 6 };
        for matrix in 0..matrices {
            // The list and its DC factor, as (list, dc) accessors per size.
            let get = |l: &ScalingLists, m: usize| -> (Vec<u8>, u8) {
                match size {
                    0 => (l.l4[m].to_vec(), 16),
                    1 => (l.l8[m].to_vec(), 16),
                    2 => (l.l16[m].to_vec(), l.dc16[m]),
                    _ => (l.l32[m].to_vec(), l.dc32[m]),
                }
            };
            let (list, dc) = if !r.flag()? {
                // Copied: from the default, or from a list sent earlier.
                let delta = r.ue()? as usize;
                if delta > matrix {
                    return invalid("HEVC scaling list prediction");
                }
                if delta == 0 {
                    get(&defaults, matrix)
                } else {
                    get(&lists, matrix - delta)
                }
            } else {
                let count = if size == 0 { 16 } else { 64 };
                let mut next = 8i32;
                let mut dc = 16;
                if size > 1 {
                    next = r.se()?.clamp(-7, 247) + 8;
                    dc = next as u8;
                }
                let mut list = vec![0u8; count];
                let (scan, n) = if size == 0 { (&scan4, 4) } else { (&scan8, 8) };
                for &(x, y) in scan.iter() {
                    next = (next + r.se()?.clamp(-128, 127) + 256) % 256;
                    list[y * n + x] = next as u8;
                }
                (list, dc)
            };
            match size {
                0 => lists.l4[matrix].copy_from_slice(&list),
                1 => lists.l8[matrix].copy_from_slice(&list),
                2 => {
                    lists.l16[matrix].copy_from_slice(&list);
                    lists.dc16[matrix] = dc;
                }
                _ => {
                    lists.l32[matrix].copy_from_slice(&list);
                    lists.dc32[matrix] = dc;
                }
            }
        }
    }
    Ok(lists)
}

/// profile_tier_level(): only the profile is of interest.
fn profile_tier_level(r: &mut BitReader, max_sub_layers_minus1: u32) -> Result<u8> {
    r.bits(3)?;
    let profile = r.bits(5)? as u8;
    r.bits(32)?;
    r.bits(32)?;
    r.bits(16)?;
    r.bits(8)?; // general_level_idc
    let mut present = Vec::new();
    for _ in 0..max_sub_layers_minus1 {
        present.push((r.flag()?, r.flag()?));
    }
    if max_sub_layers_minus1 > 0 {
        for _ in max_sub_layers_minus1..8 {
            r.bits(2)?;
        }
    }
    for (profile_present, level_present) in present {
        if profile_present {
            r.bits(32)?;
            r.bits(32)?;
            r.bits(24)?;
        }
        if level_present {
            r.bits(8)?;
        }
    }
    Ok(profile)
}

#[derive(Clone)]
pub struct Sps {
    pub id: u32,
    pub profile: u8,
    pub chroma_format_idc: u32,
    pub width: u32,
    pub height: u32,
    /// Columns and rows not to show: left, right, top, bottom, in luma samples.
    pub crop: [u32; 4],
    pub bit_depth_luma: u32,
    pub bit_depth_chroma: u32,
    pub log2_max_poc_lsb: u32,
    /// For the highest temporal layer: how many pictures may come before
    /// one in decoding order and after it in output order.
    pub max_num_reorder: u32,
    pub max_dec_pic_buffering: u32,
    pub log2_min_cb: u32,
    pub log2_ctb: u32,
    pub log2_min_tb: u32,
    pub log2_max_tb: u32,
    pub max_transform_hierarchy_depth_inter: u32,
    pub max_transform_hierarchy_depth_intra: u32,
    pub scaling_list_enabled: bool,
    pub scaling: Option<ScalingLists>,
    pub amp: bool,
    pub sample_adaptive_offset: bool,
    pub pcm: bool,
    pub pcm_bit_depth_luma_minus1: u32,
    pub pcm_bit_depth_chroma_minus1: u32,
    pub log2_min_pcm: u32,
    pub log2_max_pcm: u32,
    pub pcm_loop_filter_disabled: bool,
    pub short_term_sets: Vec<ShortTermRps>,
    pub long_term_ref_pics_present: bool,
    /// Long-term pictures that slices can name by index: count LSBs and use flag.
    pub long_term_sps: Vec<(u32, bool)>,
    pub temporal_mvp: bool,
    pub strong_intra_smoothing: bool,
}

impl Sps {
    /// Parses a sequence parameter set NAL unit (header included).
    pub fn parse(nal: &[u8]) -> Result<Self> {
        let r = &mut BitReader::new(nal.get(2..).ok_or(Error::Truncated)?);
        r.bits(4)?;
        let max_sub_layers_minus1 = r.bits(3)?;
        if max_sub_layers_minus1 > 6 {
            return invalid("HEVC sub-layer count");
        }
        r.flag()?;
        let profile = profile_tier_level(r, max_sub_layers_minus1)?;
        let id = r.ue()?;
        if id > 15 {
            return invalid("HEVC sequence parameter set id");
        }
        let chroma_format_idc = r.ue()?;
        if chroma_format_idc > 3 {
            return invalid("HEVC chroma format");
        }
        if chroma_format_idc == 3 {
            r.flag()?;
        }
        let (width, height) = (r.ue()?, r.ue()?);
        let mut crop = [0u32; 4];
        if r.flag()? {
            // In chroma samples for 4:2:0.
            let unit = if chroma_format_idc == 1 { 2 } else { 1 };
            let unit_y = if chroma_format_idc == 1 { 2 } else { 1 };
            for (i, c) in crop.iter_mut().enumerate() {
                *c = r.ue()?.min(1 << 16) * if i < 2 { unit } else { unit_y };
            }
        }
        let (bit_depth_luma, bit_depth_chroma) = (r.ue()?.min(8) + 8, r.ue()?.min(8) + 8);
        let log2_max_poc_lsb = r.ue()? + 4;
        if log2_max_poc_lsb > 16 {
            return invalid("HEVC picture order count length");
        }
        let all_layers = r.flag()?;
        let (mut max_num_reorder, mut max_dec_pic_buffering) = (0, 1);
        for _ in if all_layers { 0 } else { max_sub_layers_minus1 }..=max_sub_layers_minus1 {
            max_dec_pic_buffering = r.ue()?.min(16) + 1;
            max_num_reorder = r.ue()?.min(16);
            r.ue()?;
        }
        let log2_min_cb = r.ue()?.min(8) + 3;
        let log2_ctb = log2_min_cb + r.ue()?.min(8);
        let log2_min_tb = r.ue()?.min(8) + 2;
        let log2_max_tb = log2_min_tb + r.ue()?.min(8);
        let max_transform_hierarchy_depth_inter = r.ue()?;
        let max_transform_hierarchy_depth_intra = r.ue()?;
        let scaling_list_enabled = r.flag()?;
        let scaling = if scaling_list_enabled && r.flag()? { Some(scaling_list_data(r)?) } else { None };
        let amp = r.flag()?;
        let sample_adaptive_offset = r.flag()?;
        let pcm = r.flag()?;
        let (mut pcm_luma, mut pcm_chroma, mut log2_min_pcm, mut log2_max_pcm, mut pcm_loop_filter_disabled) = (0, 0, 0, 0, false);
        if pcm {
            pcm_luma = r.bits(4)?;
            pcm_chroma = r.bits(4)?;
            log2_min_pcm = r.ue()?.min(8) + 3;
            log2_max_pcm = log2_min_pcm + r.ue()?.min(8);
            pcm_loop_filter_disabled = r.flag()?;
        }
        let sets = r.ue()? as usize;
        if sets > 64 {
            return invalid("HEVC reference picture set count");
        }
        let mut short_term_sets = Vec::with_capacity(sets);
        for i in 0..sets {
            let set = ShortTermRps::parse(r, i, sets, &short_term_sets)?;
            short_term_sets.push(set);
        }
        let long_term_ref_pics_present = r.flag()?;
        let mut long_term_sps = Vec::new();
        if long_term_ref_pics_present {
            let count = r.ue()?;
            if count > 32 {
                return invalid("HEVC long-term reference count");
            }
            for _ in 0..count {
                long_term_sps.push((r.bits(log2_max_poc_lsb)?, r.flag()?));
            }
        }
        let temporal_mvp = r.flag()?;
        let strong_intra_smoothing = r.flag()?;
        let min_cb = 1u32.checked_shl(log2_min_cb).filter(|_| log2_min_cb <= 6).ok_or(Error::Invalid("HEVC coding block size"))?;
        if width == 0 || height == 0 || width % min_cb != 0 || height % min_cb != 0 || width > 16384 || height > 16384 {
            return invalid("HEVC picture size");
        }
        if crop[0] + crop[1] >= width || crop[2] + crop[3] >= height {
            return invalid("HEVC conformance window");
        }
        Ok(Self {
            id,
            profile,
            chroma_format_idc,
            width,
            height,
            crop,
            bit_depth_luma,
            bit_depth_chroma,
            log2_max_poc_lsb,
            max_num_reorder,
            max_dec_pic_buffering,
            log2_min_cb,
            log2_ctb,
            log2_min_tb,
            log2_max_tb,
            max_transform_hierarchy_depth_inter,
            max_transform_hierarchy_depth_intra,
            scaling_list_enabled,
            scaling,
            amp,
            sample_adaptive_offset,
            pcm,
            pcm_bit_depth_luma_minus1: pcm_luma,
            pcm_bit_depth_chroma_minus1: pcm_chroma,
            log2_min_pcm,
            log2_max_pcm,
            pcm_loop_filter_disabled,
            short_term_sets,
            long_term_ref_pics_present,
            long_term_sps,
            temporal_mvp,
            strong_intra_smoothing,
        })
    }

    pub fn ctb_cols(&self) -> u32 {
        self.width.div_ceil(1 << self.log2_ctb)
    }

    pub fn ctb_rows(&self) -> u32 {
        self.height.div_ceil(1 << self.log2_ctb)
    }
}

#[derive(Clone)]
pub struct Pps {
    pub id: u32,
    pub sps_id: u32,
    pub dependent_slice_segments_enabled: bool,
    pub output_flag_present: bool,
    pub num_extra_slice_header_bits: u32,
    pub sign_data_hiding: bool,
    pub cabac_init_present: bool,
    pub num_ref_idx_default_active: [u32; 2],
    pub init_qp: i32,
    pub constrained_intra_pred: bool,
    pub transform_skip: bool,
    pub cu_qp_delta: bool,
    pub diff_cu_qp_delta_depth: u32,
    pub cb_qp_offset: i32,
    pub cr_qp_offset: i32,
    pub slice_chroma_qp_offsets_present: bool,
    pub weighted_pred: bool,
    pub weighted_bipred: bool,
    pub transquant_bypass: bool,
    pub tiles: bool,
    pub entropy_coding_sync: bool,
    /// Explicit tile column widths and row heights in coding tree blocks,
    /// all but the last of each; or the counts, for tiles of even size.
    pub tile_sizes: Option<(Vec<u32>, Vec<u32>)>,
    pub tile_counts: (u32, u32),
    pub loop_filter_across_tiles: bool,
    pub loop_filter_across_slices: bool,
    pub deblocking_override_enabled: bool,
    pub deblocking_disabled: bool,
    pub beta_offset_div2: i32,
    pub tc_offset_div2: i32,
    pub scaling: Option<ScalingLists>,
    pub lists_modification_present: bool,
    pub log2_parallel_merge_level_minus2: u32,
    pub slice_header_extension_present: bool,
}

impl Pps {
    /// Parses a picture parameter set NAL unit (header included).
    pub fn parse(nal: &[u8]) -> Result<Self> {
        let r = &mut BitReader::new(nal.get(2..).ok_or(Error::Truncated)?);
        let id = r.ue()?;
        let sps_id = r.ue()?;
        if id > 63 || sps_id > 15 {
            return invalid("HEVC picture parameter set id");
        }
        let dependent_slice_segments_enabled = r.flag()?;
        let output_flag_present = r.flag()?;
        let num_extra_slice_header_bits = r.bits(3)?;
        let sign_data_hiding = r.flag()?;
        let cabac_init_present = r.flag()?;
        let num_ref_idx_default_active = [r.ue()?.min(14) + 1, r.ue()?.min(14) + 1];
        let init_qp = 26 + r.se()?.clamp(-62, 25);
        let constrained_intra_pred = r.flag()?;
        let transform_skip = r.flag()?;
        let cu_qp_delta = r.flag()?;
        let diff_cu_qp_delta_depth = if cu_qp_delta { r.ue()?.min(3) } else { 0 };
        let cb_qp_offset = r.se()?.clamp(-12, 12);
        let cr_qp_offset = r.se()?.clamp(-12, 12);
        let slice_chroma_qp_offsets_present = r.flag()?;
        let weighted_pred = r.flag()?;
        let weighted_bipred = r.flag()?;
        let transquant_bypass = r.flag()?;
        let tiles = r.flag()?;
        let entropy_coding_sync = r.flag()?;
        let mut tile_sizes = None;
        let mut tile_counts = (1, 1);
        let mut loop_filter_across_tiles = true;
        if tiles {
            tile_counts = (r.ue()? + 1, r.ue()? + 1);
            if tile_counts.0 > 20 || tile_counts.1 > 22 {
                return invalid("HEVC tile count");
            }
            if !r.flag()? {
                let mut sizes = |count: u32| -> Result<Vec<u32>> { (0..count - 1).map(|_| Ok(r.ue()?.min(1 << 12) + 1)).collect() };
                let columns = sizes(tile_counts.0)?;
                let rows = sizes(tile_counts.1)?;
                tile_sizes = Some((columns, rows));
            }
            loop_filter_across_tiles = r.flag()?;
        }
        let loop_filter_across_slices = r.flag()?;
        let (mut deblocking_override_enabled, mut deblocking_disabled, mut beta_offset_div2, mut tc_offset_div2) = (false, false, 0, 0);
        if r.flag()? {
            deblocking_override_enabled = r.flag()?;
            deblocking_disabled = r.flag()?;
            if !deblocking_disabled {
                beta_offset_div2 = r.se()?.clamp(-6, 6);
                tc_offset_div2 = r.se()?.clamp(-6, 6);
            }
        }
        let scaling = if r.flag()? { Some(scaling_list_data(r)?) } else { None };
        let lists_modification_present = r.flag()?;
        let log2_parallel_merge_level_minus2 = r.ue()?.min(4);
        let slice_header_extension_present = r.flag()?;
        Ok(Self {
            id,
            sps_id,
            dependent_slice_segments_enabled,
            output_flag_present,
            num_extra_slice_header_bits,
            sign_data_hiding,
            cabac_init_present,
            num_ref_idx_default_active,
            init_qp,
            constrained_intra_pred,
            transform_skip,
            cu_qp_delta,
            diff_cu_qp_delta_depth,
            cb_qp_offset,
            cr_qp_offset,
            slice_chroma_qp_offsets_present,
            weighted_pred,
            weighted_bipred,
            transquant_bypass,
            tiles,
            entropy_coding_sync,
            tile_sizes,
            tile_counts,
            loop_filter_across_tiles,
            loop_filter_across_slices,
            deblocking_override_enabled,
            deblocking_disabled,
            beta_offset_div2,
            tc_offset_div2,
            scaling,
            lists_modification_present,
            log2_parallel_merge_level_minus2,
            slice_header_extension_present,
        })
    }

    /// Tile column widths and row heights in coding tree blocks, for a
    /// picture of `sps`.
    pub fn tile_layout(&self, sps: &Sps) -> Result<(Vec<u32>, Vec<u32>)> {
        let layout = |count: u32, explicit: Option<&Vec<u32>>, total: u32| -> Result<Vec<u32>> {
            if count > total {
                return invalid("HEVC tile layout");
            }
            match explicit {
                None => Ok((0..count).map(|i| (i + 1) * total / count - i * total / count).collect()),
                Some(sizes) => {
                    let used: u32 = sizes.iter().sum();
                    let last = total.checked_sub(used).filter(|&left| left > 0).ok_or(Error::Invalid("HEVC tile layout"))?;
                    Ok(sizes.iter().copied().chain([last]).collect())
                }
            }
        };
        let sizes = self.tile_sizes.as_ref();
        Ok((layout(self.tile_counts.0, sizes.map(|s| &s.0), sps.ctb_cols())?, layout(self.tile_counts.1, sizes.map(|s| &s.1), sps.ctb_rows())?))
    }
}

pub const SLICE_B: u32 = 0;
pub const SLICE_P: u32 = 1;
pub const SLICE_I: u32 = 2;

/// A long-term reference a slice names: its count LSBs (or whole count, if
/// `msb` gives the upper part's distance), and whether the picture uses it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LongTerm {
    pub poc_lsb: u32,
    pub used: bool,
    pub msb_cycle: Option<u32>,
}

/// One reference's prediction weights as coded: (weight difference, offset)
/// for luma, and for the two chroma components (offset already final).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Weight {
    pub luma: (i8, i8),
    pub chroma: [(i8, i8); 2],
}

#[derive(Clone)]
pub struct SliceHeader {
    pub first_in_picture: bool,
    pub no_output_of_prior_pics: bool,
    pub pps_id: u32,
    pub dependent: bool,
    pub address: u32,
    pub slice_type: u32,
    pub pic_output: bool,
    pub poc_lsb: u32,
    pub short_term: ShortTermRps,
    pub long_term: Vec<LongTerm>,
    pub temporal_mvp: bool,
    pub sao_luma: bool,
    pub sao_chroma: bool,
    pub num_ref_idx_active: [u32; 2],
    /// Reordering of the two lists, if the slice asks for any.
    pub list_entries: [Option<Vec<u32>>; 2],
    pub mvd_l1_zero: bool,
    pub cabac_init: bool,
    pub collocated_from_l0: bool,
    pub collocated_ref_idx: u32,
    pub luma_log2_weight_denom: u32,
    pub chroma_log2_weight_denom: u32,
    pub weights: [Vec<Weight>; 2],
    pub max_merge_idx: u32,
    pub qp_delta: i32,
    pub cb_qp_offset: i32,
    pub cr_qp_offset: i32,
    pub deblocking_disabled: bool,
    pub beta_offset_div2: i32,
    pub tc_offset_div2: i32,
    pub loop_filter_across_slices: bool,
    /// Bytes of the NAL unit before the slice data.
    pub header_bytes: usize,
}

impl SliceHeader {
    /// How many pictures the slice's reference picture sets let it use.
    pub fn pictures_in_use(&self) -> usize {
        let short = self.short_term.before.iter().chain(&self.short_term.after).filter(|(_, used)| *used).count();
        short + self.long_term.iter().filter(|l| l.used).count()
    }
}

fn bits_for(count: u32) -> u32 {
    32 - count.saturating_sub(1).leading_zeros()
}

/// Parses the PPS id a slice segment refers to (to find its parameter sets
/// before parsing the rest).
pub fn slice_pps_id(nal: &[u8], header: NalHeader) -> Result<u32> {
    let r = &mut BitReader::new(nal.get(2..).ok_or(Error::Truncated)?);
    r.flag()?;
    if header.is_irap() {
        r.flag()?;
    }
    let id = r.ue()?;
    if id > 63 {
        return invalid("HEVC picture parameter set id");
    }
    Ok(id)
}

/// Parses a slice segment header. `previous` is the header of the slice
/// that a dependent slice segment continues.
pub fn parse_slice_header(nal: &[u8], header: NalHeader, sps: &Sps, pps: &Pps, previous: Option<&SliceHeader>) -> Result<SliceHeader> {
    let r = &mut BitReader::new(nal.get(2..).ok_or(Error::Truncated)?);
    let first_in_picture = r.flag()?;
    let no_output_of_prior_pics = header.is_irap() && r.flag()?;
    let pps_id = r.ue()?;
    let mut dependent = false;
    let mut address = 0;
    if !first_in_picture {
        if pps.dependent_slice_segments_enabled {
            dependent = r.flag()?;
        }
        let ctbs = sps.ctb_cols() * sps.ctb_rows();
        address = r.bits(bits_for(ctbs))?;
        if address >= ctbs {
            return invalid("HEVC slice segment address");
        }
    }
    let mut h = match (dependent, previous) {
        (true, Some(previous)) => previous.clone(),
        (true, None) => return invalid("HEVC dependent slice segment without a slice"),
        (false, _) => SliceHeader {
            first_in_picture,
            no_output_of_prior_pics,
            pps_id,
            dependent,
            address,
            slice_type: SLICE_I,
            pic_output: true,
            poc_lsb: 0,
            short_term: ShortTermRps::default(),
            long_term: Vec::new(),
            temporal_mvp: false,
            sao_luma: false,
            sao_chroma: false,
            num_ref_idx_active: [0; 2],
            list_entries: [None, None],
            mvd_l1_zero: false,
            cabac_init: false,
            collocated_from_l0: true,
            collocated_ref_idx: 0,
            luma_log2_weight_denom: 0,
            chroma_log2_weight_denom: 0,
            weights: [Vec::new(), Vec::new()],
            max_merge_idx: 4,
            qp_delta: 0,
            cb_qp_offset: 0,
            cr_qp_offset: 0,
            deblocking_disabled: pps.deblocking_disabled,
            beta_offset_div2: pps.beta_offset_div2,
            tc_offset_div2: pps.tc_offset_div2,
            loop_filter_across_slices: pps.loop_filter_across_slices,
            header_bytes: 0,
        },
    };
    h.first_in_picture = first_in_picture;
    h.no_output_of_prior_pics = no_output_of_prior_pics;
    h.pps_id = pps_id;
    h.dependent = dependent;
    h.address = address;
    if !dependent {
        r.bits(pps.num_extra_slice_header_bits)?;
        h.slice_type = r.ue()?;
        if h.slice_type > 2 {
            return invalid("HEVC slice type");
        }
        if pps.output_flag_present {
            h.pic_output = r.flag()?;
        }
        if !header.is_idr() {
            h.poc_lsb = r.bits(sps.log2_max_poc_lsb)?;
            let sets = sps.short_term_sets.len();
            if !r.flag()? {
                h.short_term = ShortTermRps::parse(r, sets, sets, &sps.short_term_sets)?;
            } else {
                let index = if sets > 1 { r.bits(bits_for(sets as u32))? as usize } else { 0 };
                h.short_term = sps.short_term_sets.get(index).cloned().ok_or(Error::Invalid("HEVC reference picture set index"))?;
            }
            if sps.long_term_ref_pics_present {
                let from_sps = if sps.long_term_sps.is_empty() { 0 } else { r.ue()? as usize };
                let own = r.ue()? as usize;
                if from_sps > sps.long_term_sps.len().max(32) || from_sps + own > 32 {
                    return invalid("HEVC long-term reference count");
                }
                let mut cycle = 0u32;
                for i in 0..from_sps + own {
                    let (poc_lsb, used) = if i < from_sps {
                        let index = if sps.long_term_sps.len() > 1 { r.bits(bits_for(sps.long_term_sps.len() as u32))? as usize } else { 0 };
                        *sps.long_term_sps.get(index).ok_or(Error::Invalid("HEVC long-term reference index"))?
                    } else {
                        (r.bits(sps.log2_max_poc_lsb)?, r.flag()?)
                    };
                    let msb_cycle = if r.flag()? {
                        // The distances add up along each of the two groups.
                        let delta = r.ue()?.min(1 << 16);
                        cycle = if i == 0 || i == from_sps { delta } else { cycle.saturating_add(delta) };
                        Some(cycle)
                    } else {
                        None
                    };
                    h.long_term.push(LongTerm { poc_lsb, used, msb_cycle });
                }
            }
            if sps.temporal_mvp {
                h.temporal_mvp = r.flag()?;
            }
        }
        if sps.sample_adaptive_offset {
            h.sao_luma = r.flag()?;
            h.sao_chroma = r.flag()?;
        }
        if h.slice_type != SLICE_I {
            let lists = if h.slice_type == SLICE_B { 2 } else { 1 };
            h.num_ref_idx_active = [pps.num_ref_idx_default_active[0], if lists == 2 { pps.num_ref_idx_default_active[1] } else { 0 }];
            if r.flag()? {
                h.num_ref_idx_active[0] = r.ue()?.min(14) + 1;
                if lists == 2 {
                    h.num_ref_idx_active[1] = r.ue()?.min(14) + 1;
                }
            }
            let in_use = h.pictures_in_use() as u32;
            if pps.lists_modification_present && in_use > 1 {
                for l in 0..lists {
                    if r.flag()? {
                        let entries: Result<Vec<u32>> = (0..h.num_ref_idx_active[l]).map(|_| r.bits(bits_for(in_use))).collect();
                        h.list_entries[l] = Some(entries?);
                    }
                }
            }
            if lists == 2 {
                h.mvd_l1_zero = r.flag()?;
            }
            if pps.cabac_init_present {
                h.cabac_init = r.flag()?;
            }
            if h.temporal_mvp {
                if lists == 2 {
                    h.collocated_from_l0 = r.flag()?;
                }
                let list = if h.collocated_from_l0 { 0 } else { 1 };
                if h.num_ref_idx_active[list] > 1 {
                    h.collocated_ref_idx = r.ue()?;
                    if h.collocated_ref_idx >= h.num_ref_idx_active[list] {
                        return invalid("HEVC collocated reference index");
                    }
                }
            }
            if (pps.weighted_pred && h.slice_type == SLICE_P) || (pps.weighted_bipred && h.slice_type == SLICE_B) {
                h.luma_log2_weight_denom = r.ue()?;
                if h.luma_log2_weight_denom > 7 {
                    return invalid("HEVC weight denominator");
                }
                let chroma_denom = h.luma_log2_weight_denom as i32 + r.se()?;
                if !(0..=7).contains(&chroma_denom) {
                    return invalid("HEVC weight denominator");
                }
                h.chroma_log2_weight_denom = chroma_denom as u32;
                for l in 0..lists {
                    let count = h.num_ref_idx_active[l] as usize;
                    let luma_flags: Result<Vec<bool>> = (0..count).map(|_| r.flag()).collect();
                    let luma_flags = luma_flags?;
                    let chroma_flags: Result<Vec<bool>> = (0..count).map(|_| r.flag()).collect();
                    let chroma_flags = chroma_flags?;
                    let mut weights = Vec::with_capacity(count);
                    for i in 0..count {
                        let mut w = Weight::default();
                        if luma_flags[i] {
                            w.luma = (r.se()?.clamp(-128, 127) as i8, r.se()?.clamp(-128, 127) as i8);
                        }
                        if chroma_flags[i] {
                            for c in &mut w.chroma {
                                let delta_weight = r.se()?.clamp(-128, 127);
                                let delta_offset = r.se()?.clamp(-512, 508);
                                let weight = (1 << chroma_denom) + delta_weight;
                                let offset = (128 + delta_offset - ((128 * weight) >> chroma_denom)).clamp(-128, 127);
                                *c = (delta_weight as i8, offset as i8);
                            }
                        }
                        weights.push(w);
                    }
                    h.weights[l] = weights;
                }
            }
            h.max_merge_idx = 4u32.checked_sub(r.ue()?).ok_or(Error::Invalid("HEVC merge candidate count"))?;
        }
        h.qp_delta = r.se()?;
        if pps.slice_chroma_qp_offsets_present {
            h.cb_qp_offset = r.se()?.clamp(-12, 12);
            h.cr_qp_offset = r.se()?.clamp(-12, 12);
        }
        let overridden = pps.deblocking_override_enabled && r.flag()?;
        if overridden {
            h.deblocking_disabled = r.flag()?;
            if !h.deblocking_disabled {
                h.beta_offset_div2 = r.se()?.clamp(-6, 6);
                h.tc_offset_div2 = r.se()?.clamp(-6, 6);
            }
        }
        if pps.loop_filter_across_slices && (h.sao_luma || h.sao_chroma || !h.deblocking_disabled) {
            h.loop_filter_across_slices = r.flag()?;
        }
    }
    if pps.tiles || pps.entropy_coding_sync {
        let entries = r.ue()?;
        if entries > sps.ctb_cols() * sps.ctb_rows() {
            return invalid("HEVC entry point count");
        }
        if entries > 0 {
            let length = r.ue()? + 1;
            if length > 32 {
                return invalid("HEVC entry point offset length");
            }
            for _ in 0..entries {
                r.bits(length)?;
            }
        }
    }
    if pps.slice_header_extension_present {
        for _ in 0..r.ue()?.min(256) {
            r.bits(8)?;
        }
    }
    // byte_alignment(): a one, then zeros up to the next byte.
    if !r.flag()? {
        return invalid("HEVC slice header alignment");
    }
    while r.position().1 != 0 {
        r.flag()?;
    }
    h.header_bytes = 2 + r.position().0;
    Ok(h)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagonal_scan_of_a_4x4_block() {
        let scan = diagonal_scan(4);
        assert_eq!(&scan[..6], &[(0, 0), (0, 1), (1, 0), (0, 2), (1, 1), (2, 0)]);
        assert_eq!(scan.len(), 16);
        assert_eq!(scan[15], (3, 3));
    }

    #[test]
    fn nal_headers() {
        let h = NalHeader::parse(&[0x40, 0x01]).unwrap();
        assert_eq!((h.kind, h.layer, h.temporal_id), (NAL_VPS, 0, 0));
        assert!(NalHeader::parse(&[0x26, 0x01]).unwrap().is_idr());
        assert!(NalHeader::parse(&[0x80, 0x01]).is_err());
        assert!(is_annex_b(&[0, 0, 0, 1, 0x40, 0x01, 0x0c]));
        assert!(!is_annex_b(&[0, 0, 0, 1, 0x67, 0x64, 0x00]));
    }

    #[test]
    fn explicit_reference_picture_set() {
        // Not predicted (set 0): 2 before (-1 used, -3 unused), 1 after (+2 used).
        // ue(2)=011, ue(1)=010; before: ue(0)=1, used 1; ue(1)=010, used 0; after: ue(1)=010, used 1.
        let bits = [0b0110_1011, 0b0100_0101, 0b1000_0000];
        let set = ShortTermRps::parse(&mut BitReader::new(&bits), 0, 1, &[]).unwrap();
        assert_eq!(set.before, vec![(-1, true), (-3, false)]);
        assert_eq!(set.after, vec![(2, true)]);
    }
}

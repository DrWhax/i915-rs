//! AV1 frame header (uncompressed_header) and tile group layout.

use super::bits::Reader;
use super::seq::{SequenceHeader, SELECT};
use crate::error::{Error, Result};

pub const NUM_REF_FRAMES: usize = 8;
pub const REFS_PER_FRAME: usize = 7;
pub const PRIMARY_REF_NONE: u8 = 7;
pub const MAX_SEGMENTS: usize = 8;
pub const SEG_LVL_MAX: usize = 8;
const SEG_LVL_REF_FRAME: usize = 5;
const MAX_TILE_WIDTH: u32 = 4096;
const MAX_TILE_AREA: u32 = 4096 * 2304;
const MAX_TILE_COLS: u32 = 64;
const MAX_TILE_ROWS: u32 = 64;
pub const WARPEDMODEL_PREC_BITS: u32 = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameType {
    Key = 0,
    Inter = 1,
    IntraOnly = 2,
    Switch = 3,
}

/// Global motion model of one reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GlobalMotion {
    /// 0 = identity, 1 = translation, 2 = rotzoom, 3 = affine.
    pub kind: u8,
    pub params: [i32; 6],
}

impl Default for GlobalMotion {
    fn default() -> Self {
        Self { kind: 0, params: [0, 0, 1 << WARPEDMODEL_PREC_BITS, 0, 0, 1 << WARPEDMODEL_PREC_BITS] }
    }
}

/// Film grain synthesis parameters (film_grain_params), with offsets removed.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FilmGrain {
    pub seed: u16,
    /// Scaling function points (value, scaling) for luma, then Cb and Cr.
    pub y_points: Vec<[u8; 2]>,
    pub chroma_scaling_from_luma: bool,
    pub uv_points: [Vec<[u8; 2]>; 2],
    pub scaling_shift: u8,
    pub ar_coeff_lag: u8,
    pub ar_coeffs_y: [i8; 24],
    /// The last coefficient in use applies to the luma grain.
    pub ar_coeffs_uv: [[i8; 25]; 2],
    pub ar_coeff_shift: u8,
    pub grain_scale_shift: u8,
    pub uv_mult: [i32; 2],
    pub uv_luma_mult: [i32; 2],
    pub uv_offset: [i32; 2],
    pub overlap: bool,
    pub clip_to_restricted_range: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Segmentation {
    pub enabled: bool,
    pub update_map: bool,
    pub temporal_update: bool,
    pub update_data: bool,
    pub feature_enabled: [[bool; SEG_LVL_MAX]; MAX_SEGMENTS],
    pub feature_data: [[i16; SEG_LVL_MAX]; MAX_SEGMENTS],
    pub seg_id_pre_skip: bool,
    pub last_active_seg_id: u8,
}

/// Loop filter deltas, which persist from frame to frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoopFilterDeltas {
    pub ref_deltas: [i8; 8],
    pub mode_deltas: [i8; 2],
}

impl Default for LoopFilterDeltas {
    fn default() -> Self {
        Self { ref_deltas: [1, 0, 0, 0, -1, 0, -1, -1], mode_deltas: [0, 0] }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TileInfo {
    /// Tile column boundaries in superblocks; `cols + 1` entries.
    pub col_starts_sb: Vec<u32>,
    /// Tile row boundaries in superblocks; `rows + 1` entries.
    pub row_starts_sb: Vec<u32>,
    pub cols_log2: u32,
    pub rows_log2: u32,
    pub context_update_tile_id: u32,
    pub tile_size_bytes: u32,
}

impl TileInfo {
    pub fn cols(&self) -> usize {
        self.col_starts_sb.len() - 1
    }
    pub fn rows(&self) -> usize {
        self.row_starts_sb.len() - 1
    }
}

/// What a reference slot remembers about the frame stored in it
/// (the parts of the reference frame update process the parser needs).
#[derive(Clone, Debug)]
pub struct RefInfo {
    pub frame_id: u32,
    pub upscaled_width: u32,
    pub frame_width: u32,
    pub frame_height: u32,
    pub render_width: u32,
    pub render_height: u32,
    pub frame_type: FrameType,
    pub order_hint: u8,
    /// Order hints of the seven references that frame used.
    pub saved_order_hints: [u8; REFS_PER_FRAME],
    pub gm: [GlobalMotion; REFS_PER_FRAME],
    pub lf_deltas: LoopFilterDeltas,
    pub segmentation: Segmentation,
    pub showable_frame: bool,
    pub film_grain: Option<FilmGrain>,
}

#[derive(Clone, Debug)]
pub struct FrameHeader {
    pub show_existing_frame: bool,
    pub frame_to_show_map_idx: u8,
    pub frame_type: FrameType,
    pub show_frame: bool,
    pub showable_frame: bool,
    pub error_resilient_mode: bool,
    pub disable_cdf_update: bool,
    pub allow_screen_content_tools: bool,
    pub force_integer_mv: bool,
    pub current_frame_id: u32,
    pub order_hint: u8,
    pub primary_ref_frame: u8,
    pub refresh_frame_flags: u8,
    pub ref_frame_idx: [u8; REFS_PER_FRAME],
    /// Order hints of the references in use (LAST..ALTREF).
    pub order_hints: [u8; REFS_PER_FRAME],
    pub frame_width: u32,
    pub frame_height: u32,
    pub upscaled_width: u32,
    pub render_width: u32,
    pub render_height: u32,
    pub use_superres: bool,
    pub superres_denom: u8,
    pub allow_intrabc: bool,
    pub allow_high_precision_mv: bool,
    /// 0..=3 fixed filters, 4 = switchable.
    pub interpolation_filter: u8,
    pub is_motion_mode_switchable: bool,
    pub use_ref_frame_mvs: bool,
    pub disable_frame_end_update_cdf: bool,
    pub tiles: TileInfo,
    pub base_q_idx: u8,
    pub delta_q_y_dc: i8,
    pub delta_q_u_dc: i8,
    pub delta_q_u_ac: i8,
    pub delta_q_v_dc: i8,
    pub delta_q_v_ac: i8,
    pub using_qmatrix: bool,
    pub qm: [u8; 3],
    pub segmentation: Segmentation,
    pub delta_q_present: bool,
    pub delta_q_res: u8,
    pub delta_lf_present: bool,
    pub delta_lf_res: u8,
    pub delta_lf_multi: bool,
    pub coded_lossless: bool,
    pub all_lossless: bool,
    pub lossless: [bool; MAX_SEGMENTS],
    /// Luma vertical, luma horizontal, U, V.
    pub loop_filter_level: [u8; 4],
    pub loop_filter_sharpness: u8,
    pub loop_filter_delta_enabled: bool,
    pub lf_deltas: LoopFilterDeltas,
    pub cdef_damping_minus_3: u8,
    pub cdef_bits: u8,
    /// Primary strength in the upper four bits, coded secondary strength below.
    pub cdef_y_strength: [u8; 8],
    pub cdef_uv_strength: [u8; 8],
    /// 0 = none, 1 = Wiener, 2 = self-guided, 3 = switchable; per plane.
    pub lr_type: [u8; 3],
    pub lr_unit_shift: u8,
    pub lr_uv_shift: u8,
    /// 0 = only 4x4, 1 = largest, 2 = select.
    pub tx_mode: u8,
    pub reference_select: bool,
    pub skip_mode_present: bool,
    /// Reference indices (0 = LAST) of the skip mode pair, if skip mode is allowed.
    pub skip_mode_frames: Option<[u8; 2]>,
    pub allow_warped_motion: bool,
    pub reduced_tx_set: bool,
    pub gm: [GlobalMotion; REFS_PER_FRAME],
    /// Film grain to add to the frame when it is shown.
    pub film_grain: Option<FilmGrain>,
    /// Size of the header in bits, before byte alignment.
    pub header_bits: usize,
}

impl FrameHeader {
    pub fn is_intra(&self) -> bool {
        matches!(self.frame_type, FrameType::Key | FrameType::IntraOnly)
    }

    /// Frame size in 4x4 units, rounded up to 8x8.
    pub fn mi_cols(&self) -> u32 {
        2 * ((self.frame_width + 7) >> 3)
    }
    pub fn mi_rows(&self) -> u32 {
        2 * ((self.frame_height + 7) >> 3)
    }

    /// The reference state this frame leaves behind in the slots it refreshes.
    pub fn ref_info(&self) -> RefInfo {
        RefInfo {
            frame_id: self.current_frame_id,
            upscaled_width: self.upscaled_width,
            frame_width: self.frame_width,
            frame_height: self.frame_height,
            render_width: self.render_width,
            render_height: self.render_height,
            frame_type: self.frame_type,
            order_hint: self.order_hint,
            saved_order_hints: self.order_hints,
            gm: self.gm,
            lf_deltas: self.lf_deltas,
            segmentation: self.segmentation,
            showable_frame: self.showable_frame,
            film_grain: self.film_grain.clone(),
        }
    }
}

/// Which segments are coded losslessly: quantizer index 0 after the
/// segment's adjustment, and no quantizer offsets (`deltas`: Y DC, U DC, U
/// AC, V DC, V AC).
pub fn lossless_segments(base_q_idx: u8, deltas: [i8; 5], segmentation: &Segmentation) -> [bool; MAX_SEGMENTS] {
    let mut lossless = [false; MAX_SEGMENTS];
    for (seg, l) in lossless.iter_mut().enumerate() {
        let mut qindex = base_q_idx as i32;
        if segmentation.enabled && segmentation.feature_enabled[seg][0] {
            qindex = (qindex + segmentation.feature_data[seg][0] as i32).clamp(0, 255);
        }
        *l = qindex == 0 && deltas == [0; 5];
    }
    lossless
}

/// skip_mode_params(): the two references skip mode would predict from, for
/// a frame with compound prediction, given the order hints of its seven
/// references. None if order hints are off or no such pair exists.
pub fn skip_mode_frames(seq: &SequenceHeader, order_hint: u8, order_hints: &[u8; REFS_PER_FRAME]) -> Option<[u8; 2]> {
    if !seq.enable_order_hint {
        return None;
    }
    let dist = |a: u8, b: u8| relative_dist(seq, a, b);
    // (reference index, order hint) of the nearest reference each way.
    let (mut forward, mut backward) = (None::<(usize, u8)>, None::<(usize, u8)>);
    for (i, &hint) in order_hints.iter().enumerate() {
        if dist(hint, order_hint) < 0 {
            if forward.is_none_or(|(_, h)| dist(hint, h) > 0) {
                forward = Some((i, hint));
            }
        } else if dist(hint, order_hint) > 0 && backward.is_none_or(|(_, h)| dist(hint, h) < 0) {
            backward = Some((i, hint));
        }
    }
    let (f, forward_hint) = forward?;
    let second = match backward {
        Some((b, _)) => Some(b),
        None => {
            let mut second: Option<(usize, u8)> = None;
            for (i, &hint) in order_hints.iter().enumerate() {
                if dist(hint, forward_hint) < 0 && second.is_none_or(|(_, h)| dist(hint, h) > 0) {
                    second = Some((i, hint));
                }
            }
            second.map(|(i, _)| i)
        }
    };
    second.map(|s| [f.min(s) as u8, f.max(s) as u8])
}

/// get_relative_dist(): signed distance between two order hints.
pub fn relative_dist(seq: &SequenceHeader, a: u8, b: u8) -> i32 {
    if !seq.enable_order_hint {
        return 0;
    }
    let diff = a as i32 - b as i32;
    let m = 1i32 << (seq.order_hint_bits - 1);
    (diff & (m - 1)) - (diff & m)
}

fn tile_log2(blk_size: u32, target: u32) -> u32 {
    let mut k = 0;
    while (blk_size << k) < target {
        k += 1;
    }
    k
}

fn read_delta_q(r: &mut Reader) -> Result<i8> {
    Ok(if r.flag()? { r.su(7)? as i8 } else { 0 })
}

/// Superblock columns and rows for a frame of the given size in 4x4 units.
pub fn sb_dims(seq: &SequenceHeader, mi_cols: u32, mi_rows: u32) -> (u32, u32) {
    if seq.use_128x128_superblock {
        ((mi_cols + 31) >> 5, (mi_rows + 31) >> 5)
    } else {
        ((mi_cols + 15) >> 4, (mi_rows + 15) >> 4)
    }
}

fn tile_info(r: &mut Reader, seq: &SequenceHeader, mi_cols: u32, mi_rows: u32) -> Result<TileInfo> {
    let (sb_cols, sb_rows) = sb_dims(seq, mi_cols, mi_rows);
    let sb_size_log2 = if seq.use_128x128_superblock { 7 } else { 6 };
    let max_tile_width_sb = MAX_TILE_WIDTH >> sb_size_log2;
    let mut max_tile_area_sb = MAX_TILE_AREA >> (2 * sb_size_log2);
    let min_log2_cols = tile_log2(max_tile_width_sb, sb_cols);
    let max_log2_cols = tile_log2(1, sb_cols.min(MAX_TILE_COLS));
    let max_log2_rows = tile_log2(1, sb_rows.min(MAX_TILE_ROWS));
    let min_log2_tiles = min_log2_cols.max(tile_log2(max_tile_area_sb, sb_rows * sb_cols));

    let mut t = TileInfo::default();
    if r.flag()? {
        // uniform_tile_spacing_flag
        t.cols_log2 = min_log2_cols;
        while t.cols_log2 < max_log2_cols && r.flag()? {
            t.cols_log2 += 1;
        }
        let width_sb = (sb_cols + (1 << t.cols_log2) - 1) >> t.cols_log2;
        t.col_starts_sb = (0..sb_cols).step_by(width_sb.max(1) as usize).collect();

        let min_log2_rows = min_log2_tiles.saturating_sub(t.cols_log2);
        t.rows_log2 = min_log2_rows;
        while t.rows_log2 < max_log2_rows && r.flag()? {
            t.rows_log2 += 1;
        }
        let height_sb = (sb_rows + (1 << t.rows_log2) - 1) >> t.rows_log2;
        t.row_starts_sb = (0..sb_rows).step_by(height_sb.max(1) as usize).collect();
    } else {
        let mut widest = 0;
        let mut start = 0;
        while start < sb_cols {
            if t.col_starts_sb.len() as u32 >= MAX_TILE_COLS {
                return Err(Error::Invalid("too many tile columns"));
            }
            t.col_starts_sb.push(start);
            let size = 1 + r.ns((sb_cols - start).min(max_tile_width_sb))?;
            widest = widest.max(size);
            start += size;
        }
        t.cols_log2 = tile_log2(1, t.col_starts_sb.len() as u32);

        max_tile_area_sb = if min_log2_tiles > 0 { (sb_rows * sb_cols) >> (min_log2_tiles + 1) } else { sb_rows * sb_cols };
        let max_tile_height_sb = (max_tile_area_sb / widest.max(1)).max(1);
        let mut start = 0;
        while start < sb_rows {
            if t.row_starts_sb.len() as u32 >= MAX_TILE_ROWS {
                return Err(Error::Invalid("too many tile rows"));
            }
            t.row_starts_sb.push(start);
            start += 1 + r.ns((sb_rows - start).min(max_tile_height_sb))?;
        }
        t.rows_log2 = tile_log2(1, t.row_starts_sb.len() as u32);
    }
    t.col_starts_sb.push(sb_cols);
    t.row_starts_sb.push(sb_rows);
    if t.cols() as u32 > MAX_TILE_COLS || t.rows() as u32 > MAX_TILE_ROWS {
        return Err(Error::Invalid("too many tiles"));
    }

    t.tile_size_bytes = 4;
    if t.cols_log2 > 0 || t.rows_log2 > 0 {
        t.context_update_tile_id = r.f(t.cols_log2 + t.rows_log2)?;
        if t.context_update_tile_id as usize >= t.cols() * t.rows() {
            return Err(Error::Invalid("context_update_tile_id"));
        }
        t.tile_size_bytes = r.f(2)? + 1;
    }
    Ok(t)
}

fn segmentation_params(r: &mut Reader, primary_ref_none: bool, previous: Option<&Segmentation>) -> Result<Segmentation> {
    const BITS: [u32; SEG_LVL_MAX] = [8, 6, 6, 6, 6, 3, 0, 0];
    const MAX: [i32; SEG_LVL_MAX] = [255, 63, 63, 63, 63, 7, 0, 0];
    const SIGNED: [bool; SEG_LVL_MAX] = [true, true, true, true, true, false, false, false];

    let mut s = Segmentation { enabled: r.flag()?, ..Default::default() };
    if !s.enabled {
        return Ok(s);
    }
    if primary_ref_none {
        s.update_map = true;
        s.update_data = true;
    } else {
        s.update_map = r.flag()?;
        s.temporal_update = s.update_map && r.flag()?;
        s.update_data = r.flag()?;
    }
    if s.update_data {
        for i in 0..MAX_SEGMENTS {
            for j in 0..SEG_LVL_MAX {
                s.feature_enabled[i][j] = r.flag()?;
                if s.feature_enabled[i][j] {
                    let value = if SIGNED[j] { r.su(1 + BITS[j])?.clamp(-MAX[j], MAX[j]) } else { (r.f(BITS[j])? as i32).min(MAX[j]) };
                    s.feature_data[i][j] = value as i16;
                }
            }
        }
    } else if let Some(prev) = previous {
        s.feature_enabled = prev.feature_enabled;
        s.feature_data = prev.feature_data;
    }
    for i in 0..MAX_SEGMENTS {
        for j in 0..SEG_LVL_MAX {
            if s.feature_enabled[i][j] {
                s.last_active_seg_id = i as u8;
                s.seg_id_pre_skip |= j >= SEG_LVL_REF_FRAME;
            }
        }
    }
    Ok(s)
}

fn decode_subexp(r: &mut Reader, num_syms: u32) -> Result<u32> {
    let (mut i, mut mk, k) = (0u32, 0u32, 3u32);
    loop {
        let b2 = if i > 0 { k + i - 1 } else { k };
        let a = 1u32 << b2;
        if num_syms <= mk + 3 * a {
            return Ok(r.ns(num_syms - mk)? + mk);
        }
        if r.flag()? {
            i += 1;
            mk += a;
        } else {
            return Ok(r.f(b2)? + mk);
        }
    }
}

fn inverse_recenter(r: i32, v: i32) -> i32 {
    if v > 2 * r {
        v
    } else if v & 1 == 1 {
        r - ((v + 1) >> 1)
    } else {
        r + (v >> 1)
    }
}

fn decode_signed_subexp_with_ref(rd: &mut Reader, low: i32, high: i32, r: i32) -> Result<i32> {
    let mx = high - low;
    let r = r - low;
    let v = decode_subexp(rd, mx as u32)? as i32;
    let x = if (r << 1) <= mx { inverse_recenter(r, v) } else { mx - 1 - inverse_recenter(mx - 1 - r, v) };
    Ok(x + low)
}

fn global_motion_params(
    r: &mut Reader,
    intra: bool,
    allow_high_precision_mv: bool,
    prev: &[GlobalMotion; REFS_PER_FRAME],
) -> Result<[GlobalMotion; REFS_PER_FRAME]> {
    let mut gm = [GlobalMotion::default(); REFS_PER_FRAME];
    if intra {
        return Ok(gm);
    }
    for (g, prev) in gm.iter_mut().zip(prev) {
        g.kind = if !r.flag()? {
            0
        } else if r.flag()? {
            2
        } else if r.flag()? {
            1
        } else {
            3
        };
        let kind = g.kind;
        let read = |r: &mut Reader, params: &mut [i32; 6], idx: usize| -> Result<()> {
            let (mut abs_bits, mut prec_bits) = (12u32, 15u32);
            if idx < 2 {
                if kind == 1 {
                    abs_bits = 9 - !allow_high_precision_mv as u32;
                    prec_bits = 3 - !allow_high_precision_mv as u32;
                } else {
                    abs_bits = 12;
                    prec_bits = 6;
                }
            }
            let prec_diff = WARPEDMODEL_PREC_BITS - prec_bits;
            let diagonal = idx % 3 == 2;
            let round = if diagonal { 1 << WARPEDMODEL_PREC_BITS } else { 0 };
            let sub = if diagonal { 1 << prec_bits } else { 0 };
            let mx = 1i32 << abs_bits;
            // Saved parameters are within range for a conforming stream; clamp
            // so a hostile one cannot overflow the arithmetic below.
            let reference = ((prev.params[idx] >> prec_diff) - sub).clamp(-mx, mx);
            params[idx] = (decode_signed_subexp_with_ref(r, -mx, mx + 1, reference)? << prec_diff) + round;
            Ok(())
        };
        if kind >= 2 {
            read(r, &mut g.params, 2)?;
            read(r, &mut g.params, 3)?;
            if kind == 3 {
                read(r, &mut g.params, 4)?;
                read(r, &mut g.params, 5)?;
            } else {
                g.params[4] = -g.params[3];
                g.params[5] = g.params[2];
            }
        }
        if kind >= 1 {
            read(r, &mut g.params, 0)?;
            read(r, &mut g.params, 1)?;
        }
    }
    Ok(gm)
}

/// film_grain_params().
fn film_grain_params(
    r: &mut Reader,
    seq: &SequenceHeader,
    frame_type: FrameType,
    show: bool,
    refs: &[Option<RefInfo>; NUM_REF_FRAMES],
) -> Result<Option<FilmGrain>> {
    if !seq.film_grain_params_present || !show {
        return Ok(None);
    }
    if !r.flag()? {
        return Ok(None);
    }
    let seed = r.f(16)? as u16;
    let update = frame_type != FrameType::Inter || r.flag()?;
    if !update {
        // Reuse a reference's parameters with the new seed.
        let idx = r.f(3)? as usize;
        let inherited = refs[idx].as_ref().and_then(|i| i.film_grain.clone()).unwrap_or_default();
        return Ok(Some(FilmGrain { seed, ..inherited }));
    }
    let mut g = FilmGrain { seed, ..Default::default() };

    // Scaling function points: x strictly increasing.
    fn points(r: &mut Reader, max: u32, what: &'static str) -> Result<Vec<[u8; 2]>> {
        let n = r.f(4)?;
        if n > max {
            return Err(Error::Invalid(what));
        }
        let mut out: Vec<[u8; 2]> = Vec::new();
        for _ in 0..n {
            let point = [r.f(8)? as u8, r.f(8)? as u8];
            if out.last().is_some_and(|last| point[0] <= last[0]) {
                return Err(Error::Invalid(what));
            }
            out.push(point);
        }
        Ok(out)
    }
    g.y_points = points(r, 14, "film grain luma points")?;
    g.chroma_scaling_from_luma = !seq.mono_chrome && r.flag()?;
    let no_chroma =
        seq.mono_chrome || g.chroma_scaling_from_luma || (seq.subsampling_x && seq.subsampling_y && g.y_points.is_empty());
    if !no_chroma {
        g.uv_points[0] = points(r, 10, "film grain Cb points")?;
        g.uv_points[1] = points(r, 10, "film grain Cr points")?;
    }
    g.scaling_shift = r.f(2)? as u8 + 8;
    g.ar_coeff_lag = r.f(2)? as u8;
    let num_pos_luma = 2 * g.ar_coeff_lag as usize * (g.ar_coeff_lag as usize + 1);
    let num_pos_chroma = num_pos_luma + !g.y_points.is_empty() as usize;
    if !g.y_points.is_empty() {
        for c in g.ar_coeffs_y.iter_mut().take(num_pos_luma) {
            *c = (r.f(8)? as i32 - 128) as i8;
        }
    }
    for plane in 0..2 {
        if g.chroma_scaling_from_luma || !g.uv_points[plane].is_empty() {
            for c in g.ar_coeffs_uv[plane].iter_mut().take(num_pos_chroma) {
                *c = (r.f(8)? as i32 - 128) as i8;
            }
        }
    }
    g.ar_coeff_shift = r.f(2)? as u8 + 6;
    g.grain_scale_shift = r.f(2)? as u8;
    for plane in 0..2 {
        if !g.uv_points[plane].is_empty() {
            g.uv_mult[plane] = r.f(8)? as i32 - 128;
            g.uv_luma_mult[plane] = r.f(8)? as i32 - 128;
            g.uv_offset[plane] = r.f(9)? as i32 - 256;
        }
    }
    g.overlap = r.flag()?;
    g.clip_to_restricted_range = r.flag()?;
    Ok(Some(g))
}

/// set_frame_refs(): derives the seven references from two signalled ones (7.8).
fn set_frame_refs(
    seq: &SequenceHeader,
    refs: &[Option<RefInfo>; NUM_REF_FRAMES],
    order_hint: u8,
    last_frame_idx: u8,
    gold_frame_idx: u8,
) -> Result<[u8; REFS_PER_FRAME]> {
    const LAST: usize = 0;
    const GOLDEN: usize = 3;
    const BWDREF: usize = 4;
    const ALTREF2: usize = 5;
    const ALTREF: usize = 6;
    let cur_frame_hint = 1i32 << (seq.order_hint_bits - 1);
    let mut shifted = [0i32; NUM_REF_FRAMES];
    for (s, info) in shifted.iter_mut().zip(refs) {
        let hint = info.as_ref().ok_or(Error::Invalid("frame_refs_short_signaling with an empty reference slot"))?.order_hint;
        *s = cur_frame_hint + relative_dist(seq, hint, order_hint);
    }
    let mut idx: [Option<u8>; REFS_PER_FRAME] = [None; REFS_PER_FRAME];
    let mut used = [false; NUM_REF_FRAMES];
    idx[LAST] = Some(last_frame_idx);
    idx[GOLDEN] = Some(gold_frame_idx);
    used[last_frame_idx as usize] = true;
    used[gold_frame_idx as usize] = true;
    if shifted[last_frame_idx as usize] >= cur_frame_hint || shifted[gold_frame_idx as usize] >= cur_frame_hint {
        return Err(Error::Invalid("frame_refs_short_signaling references a future frame"));
    }

    // Latest backward reference, earliest backward (twice), then forward ones.
    let pick = |used: &[bool; 8], backward: bool, latest: bool| -> Option<usize> {
        let mut best: Option<usize> = None;
        for i in 0..NUM_REF_FRAMES {
            if used[i] || (shifted[i] >= cur_frame_hint) != backward {
                continue;
            }
            let better = match best {
                None => true,
                Some(b) if latest => shifted[i] >= shifted[b],
                Some(b) => shifted[i] < shifted[b],
            };
            if better {
                best = Some(i);
            }
        }
        best
    };
    for (slot, latest) in [(ALTREF, true), (BWDREF, false), (ALTREF2, false)] {
        if let Some(i) = pick(&used, true, latest) {
            idx[slot] = Some(i as u8);
            used[i] = true;
        }
    }
    for slot in [1, 2, BWDREF, ALTREF2, ALTREF] {
        if idx[slot].is_none() {
            if let Some(i) = pick(&used, false, true) {
                idx[slot] = Some(i as u8);
                used[i] = true;
            }
        }
    }
    // Anything still unset takes the earliest frame overall.
    let mut earliest = 0;
    for i in 1..NUM_REF_FRAMES {
        if shifted[i] < shifted[earliest] {
            earliest = i;
        }
    }
    Ok(idx.map(|i| i.unwrap_or(earliest as u8)))
}

/// Parses a frame header. `refs` is the state of the eight reference slots;
/// `temporal_id` and `spatial_id` come from the OBU extension header.
pub fn parse_frame_header(
    data: &[u8],
    seq: &SequenceHeader,
    refs: &[Option<RefInfo>; NUM_REF_FRAMES],
    temporal_id: u8,
    spatial_id: u8,
) -> Result<FrameHeader> {
    let r = &mut Reader::new(data);
    let all_frames = 0xffu8;
    let id_len = seq.frame_id_length as u32;

    let mut show_existing_frame = false;
    let mut frame_type = FrameType::Key;
    let mut show_frame = true;
    let mut showable_frame = false;
    let mut error_resilient_mode = true;
    let temporal_point_info = |r: &mut Reader| -> Result<()> {
        if seq.decoder_model_info_present && !seq.equal_picture_interval {
            r.f(seq.frame_presentation_time_length as u32)?;
        }
        Ok(())
    };
    if !seq.reduced_still_picture_header {
        show_existing_frame = r.flag()?;
        if show_existing_frame {
            let idx = r.f(3)? as u8;
            temporal_point_info(r)?;
            if seq.frame_id_numbers_present {
                r.f(id_len)?;
            }
            let shown = refs[idx as usize].as_ref().ok_or(Error::Invalid("show_existing_frame of an empty slot"))?;
            let is_key = shown.frame_type == FrameType::Key;
            return Ok(FrameHeader {
                show_existing_frame: true,
                frame_to_show_map_idx: idx,
                frame_type: shown.frame_type,
                show_frame: true,
                showable_frame: shown.showable_frame,
                error_resilient_mode: false,
                disable_cdf_update: false,
                allow_screen_content_tools: false,
                force_integer_mv: false,
                current_frame_id: shown.frame_id,
                order_hint: shown.order_hint,
                primary_ref_frame: PRIMARY_REF_NONE,
                refresh_frame_flags: if is_key { all_frames } else { 0 },
                ref_frame_idx: [0; REFS_PER_FRAME],
                order_hints: shown.saved_order_hints,
                frame_width: shown.frame_width,
                frame_height: shown.frame_height,
                upscaled_width: shown.upscaled_width,
                render_width: shown.render_width,
                render_height: shown.render_height,
                use_superres: false,
                superres_denom: 8,
                allow_intrabc: false,
                allow_high_precision_mv: false,
                interpolation_filter: 0,
                is_motion_mode_switchable: false,
                use_ref_frame_mvs: false,
                disable_frame_end_update_cdf: true,
                tiles: TileInfo::default(),
                base_q_idx: 0,
                delta_q_y_dc: 0,
                delta_q_u_dc: 0,
                delta_q_u_ac: 0,
                delta_q_v_dc: 0,
                delta_q_v_ac: 0,
                using_qmatrix: false,
                qm: [0; 3],
                segmentation: shown.segmentation,
                delta_q_present: false,
                delta_q_res: 0,
                delta_lf_present: false,
                delta_lf_res: 0,
                delta_lf_multi: false,
                coded_lossless: false,
                all_lossless: false,
                lossless: [false; MAX_SEGMENTS],
                loop_filter_level: [0; 4],
                loop_filter_sharpness: 0,
                loop_filter_delta_enabled: false,
                lf_deltas: shown.lf_deltas,
                cdef_damping_minus_3: 0,
                cdef_bits: 0,
                cdef_y_strength: [0; 8],
                cdef_uv_strength: [0; 8],
                lr_type: [0; 3],
                lr_unit_shift: 0,
                lr_uv_shift: 0,
                tx_mode: 0,
                reference_select: false,
                skip_mode_present: false,
                skip_mode_frames: None,
                allow_warped_motion: false,
                reduced_tx_set: false,
                gm: shown.gm,
                film_grain: shown.film_grain.clone(),
                header_bits: r.position(),
            });
        }
        frame_type = match r.f(2)? {
            0 => FrameType::Key,
            1 => FrameType::Inter,
            2 => FrameType::IntraOnly,
            _ => FrameType::Switch,
        };
        show_frame = r.flag()?;
        if show_frame {
            temporal_point_info(r)?;
            showable_frame = frame_type != FrameType::Key;
        } else {
            showable_frame = r.flag()?;
        }
        error_resilient_mode = frame_type == FrameType::Switch || (frame_type == FrameType::Key && show_frame) || r.flag()?;
    }
    let intra = matches!(frame_type, FrameType::Key | FrameType::IntraOnly);
    // A shown key frame invalidates every reference.
    let no_refs: [Option<RefInfo>; NUM_REF_FRAMES] = Default::default();
    let mut refs = if frame_type == FrameType::Key && show_frame { &no_refs } else { refs };

    let disable_cdf_update = r.flag()?;
    let allow_screen_content_tools =
        if seq.seq_force_screen_content_tools == SELECT { r.flag()? } else { seq.seq_force_screen_content_tools == 1 };
    let mut force_integer_mv = allow_screen_content_tools
        && if seq.seq_force_integer_mv == SELECT { r.flag()? } else { seq.seq_force_integer_mv == 1 };
    force_integer_mv |= intra;

    let current_frame_id = if seq.frame_id_numbers_present { r.f(id_len)? } else { 0 };
    let frame_size_override =
        frame_type == FrameType::Switch || (!seq.reduced_still_picture_header && r.flag()?);
    let order_hint = r.f(seq.order_hint_bits as u32)? as u8;
    let primary_ref_frame = if intra || error_resilient_mode { PRIMARY_REF_NONE } else { r.f(3)? as u8 };

    if seq.decoder_model_info_present && r.flag()? {
        for &(idc, model) in &seq.operating_points {
            if model {
                let in_temporal = (idc >> temporal_id) & 1 == 1;
                let in_spatial = (idc >> (spatial_id + 8)) & 1 == 1;
                if idc == 0 || (in_temporal && in_spatial) {
                    r.f(seq.buffer_removal_time_length as u32)?;
                }
            }
        }
    }

    let refresh_frame_flags =
        if frame_type == FrameType::Switch || (frame_type == FrameType::Key && show_frame) { all_frames } else { r.f(8)? as u8 };
    if intra && frame_type == FrameType::IntraOnly && refresh_frame_flags == all_frames {
        return Err(Error::Invalid("intra-only frame refreshing every slot"));
    }
    // Order hints signalled for error resilience override the stored ones;
    // a slot whose hint does not match counts as lost.
    let mut patched;
    if (!intra || refresh_frame_flags != all_frames) && error_resilient_mode && seq.enable_order_hint {
        patched = refs.clone();
        for slot in patched.iter_mut() {
            let hint = r.f(seq.order_hint_bits as u32)? as u8;
            if slot.as_ref().is_some_and(|i| i.order_hint != hint) {
                *slot = None;
            }
        }
        refs = &patched;
    }

    // Frame size.
    let mut frame_width = seq.max_frame_width;
    let mut frame_height = seq.max_frame_height;
    let (upscaled_width, mut render_width, mut render_height);
    let (mut use_superres, mut superres_denom) = (false, 8u8);
    let superres_params = |r: &mut Reader, frame_width: &mut u32, use_superres: &mut bool, denom: &mut u8| -> Result<u32> {
        *use_superres = seq.enable_superres && r.flag()?;
        *denom = if *use_superres { r.f(3)? as u8 + 9 } else { 8 };
        let upscaled = *frame_width;
        *frame_width = (upscaled * 8 + *denom as u32 / 2) / *denom as u32;
        Ok(upscaled)
    };
    let frame_size = |r: &mut Reader, w: &mut u32, h: &mut u32, sr: &mut bool, denom: &mut u8| -> Result<(u32, u32, u32)> {
        if frame_size_override {
            *w = r.f(seq.frame_width_bits as u32)? + 1;
            *h = r.f(seq.frame_height_bits as u32)? + 1;
            if *w > seq.max_frame_width || *h > seq.max_frame_height {
                return Err(Error::Invalid("frame larger than the sequence maximum"));
            }
        }
        let upscaled = superres_params(r, w, sr, denom)?;
        // render_size()
        let (rw, rh) = if r.flag()? { (r.f(16)? + 1, r.f(16)? + 1) } else { (upscaled, *h) };
        Ok((upscaled, rw, rh))
    };

    let mut allow_intrabc = false;
    let mut ref_frame_idx = [0u8; REFS_PER_FRAME];
    let mut order_hints = [0u8; REFS_PER_FRAME];
    let mut allow_high_precision_mv = false;
    let mut interpolation_filter = 0;
    let mut is_motion_mode_switchable = false;
    let mut use_ref_frame_mvs = false;
    if intra {
        (upscaled_width, render_width, render_height) =
            frame_size(r, &mut frame_width, &mut frame_height, &mut use_superres, &mut superres_denom)?;
        if allow_screen_content_tools && upscaled_width == frame_width {
            allow_intrabc = r.flag()?;
        }
    } else {
        let short_signaling = seq.enable_order_hint && r.flag()?;
        if short_signaling {
            let last = r.f(3)? as u8;
            let gold = r.f(3)? as u8;
            ref_frame_idx = set_frame_refs(seq, refs, order_hint, last, gold)?;
        }
        for idx in ref_frame_idx.iter_mut() {
            if !short_signaling {
                *idx = r.f(3)? as u8;
            }
            if seq.frame_id_numbers_present {
                r.f(seq.delta_frame_id_length as u32)?;
            }
            if refs[*idx as usize].is_none() {
                return Err(Error::Invalid("inter frame refers to an empty reference slot"));
            }
        }
        let slot = |i: usize| refs[ref_frame_idx[i] as usize].as_ref().expect("checked above");

        let mut found = false;
        (render_width, render_height) = (0, 0);
        if frame_size_override && !error_resilient_mode {
            for i in 0..REFS_PER_FRAME {
                if r.flag()? {
                    let info = slot(i);
                    frame_width = info.upscaled_width;
                    frame_height = info.frame_height;
                    render_width = info.render_width;
                    render_height = info.render_height;
                    found = true;
                    break;
                }
            }
        }
        if found {
            upscaled_width = superres_params(r, &mut frame_width, &mut use_superres, &mut superres_denom)?;
        } else {
            (upscaled_width, render_width, render_height) =
                frame_size(r, &mut frame_width, &mut frame_height, &mut use_superres, &mut superres_denom)?;
        }

        allow_high_precision_mv = !force_integer_mv && r.flag()?;
        interpolation_filter = if r.flag()? { 4 } else { r.f(2)? as u8 };
        is_motion_mode_switchable = r.flag()?;
        use_ref_frame_mvs = !error_resilient_mode && seq.enable_ref_frame_mvs && r.flag()?;
        for (i, hint) in order_hints.iter_mut().enumerate() {
            *hint = slot(i).order_hint;
        }
    }
    if frame_width == 0 || frame_width > 65536 || frame_height > 65536 {
        return Err(Error::Invalid("frame size"));
    }

    let disable_frame_end_update_cdf = seq.reduced_still_picture_header || disable_cdf_update || r.flag()?;
    // State inherited from the primary reference frame, if any.
    let primary = if primary_ref_frame == PRIMARY_REF_NONE {
        None
    } else {
        refs[ref_frame_idx[primary_ref_frame as usize] as usize].as_ref()
    };

    let mi_cols = 2 * ((frame_width + 7) >> 3);
    let mi_rows = 2 * ((frame_height + 7) >> 3);
    let tiles = tile_info(r, seq, mi_cols, mi_rows)?;

    // quantization_params()
    let base_q_idx = r.f(8)? as u8;
    let delta_q_y_dc = read_delta_q(r)?;
    let (mut delta_q_u_dc, mut delta_q_u_ac, mut delta_q_v_dc, mut delta_q_v_ac) = (0, 0, 0, 0);
    if !seq.mono_chrome {
        let diff_uv_delta = seq.separate_uv_delta_q && r.flag()?;
        delta_q_u_dc = read_delta_q(r)?;
        delta_q_u_ac = read_delta_q(r)?;
        if diff_uv_delta {
            delta_q_v_dc = read_delta_q(r)?;
            delta_q_v_ac = read_delta_q(r)?;
        } else {
            delta_q_v_dc = delta_q_u_dc;
            delta_q_v_ac = delta_q_u_ac;
        }
    }
    let using_qmatrix = r.flag()?;
    let mut qm = [0u8; 3];
    if using_qmatrix {
        qm[0] = r.f(4)? as u8;
        qm[1] = r.f(4)? as u8;
        qm[2] = if seq.separate_uv_delta_q { r.f(4)? as u8 } else { qm[1] };
    }

    let segmentation = segmentation_params(r, primary_ref_frame == PRIMARY_REF_NONE, primary.map(|p| &p.segmentation))?;

    let delta_q_present = base_q_idx > 0 && r.flag()?;
    let delta_q_res = if delta_q_present { r.f(2)? as u8 } else { 0 };
    let (mut delta_lf_present, mut delta_lf_res, mut delta_lf_multi) = (false, 0, false);
    if delta_q_present && !allow_intrabc {
        delta_lf_present = r.flag()?;
        if delta_lf_present {
            delta_lf_res = r.f(2)? as u8;
            delta_lf_multi = r.flag()?;
        }
    }

    let lossless = lossless_segments(
        base_q_idx,
        [delta_q_y_dc, delta_q_u_dc, delta_q_u_ac, delta_q_v_dc, delta_q_v_ac],
        &segmentation,
    );
    let coded_lossless = lossless.iter().all(|&l| l);
    let all_lossless = coded_lossless && frame_width == upscaled_width;

    // loop_filter_params()
    let mut loop_filter_level = [0u8; 4];
    let mut loop_filter_sharpness = 0;
    let mut loop_filter_delta_enabled = false;
    let mut lf_deltas = primary.map_or_else(LoopFilterDeltas::default, |p| p.lf_deltas);
    if coded_lossless || allow_intrabc {
        lf_deltas = LoopFilterDeltas::default();
    } else {
        loop_filter_level[0] = r.f(6)? as u8;
        loop_filter_level[1] = r.f(6)? as u8;
        if !seq.mono_chrome && (loop_filter_level[0] != 0 || loop_filter_level[1] != 0) {
            loop_filter_level[2] = r.f(6)? as u8;
            loop_filter_level[3] = r.f(6)? as u8;
        }
        loop_filter_sharpness = r.f(3)? as u8;
        loop_filter_delta_enabled = r.flag()?;
        if loop_filter_delta_enabled && r.flag()? {
            for d in lf_deltas.ref_deltas.iter_mut().chain(lf_deltas.mode_deltas.iter_mut()) {
                if r.flag()? {
                    *d = r.su(7)? as i8;
                }
            }
        }
    }

    // cdef_params()
    let (mut cdef_damping_minus_3, mut cdef_bits) = (0, 0);
    let mut cdef_y_strength = [0u8; 8];
    let mut cdef_uv_strength = [0u8; 8];
    if !(coded_lossless || allow_intrabc || !seq.enable_cdef) {
        cdef_damping_minus_3 = r.f(2)? as u8;
        cdef_bits = r.f(2)? as u8;
        for i in 0..1 << cdef_bits {
            cdef_y_strength[i] = r.f(6)? as u8;
            if !seq.mono_chrome {
                cdef_uv_strength[i] = r.f(6)? as u8;
            }
        }
    }

    // lr_params()
    let mut lr_type = [0u8; 3];
    let (mut lr_unit_shift, mut lr_uv_shift) = (0, 0);
    if !(all_lossless || allow_intrabc || !seq.enable_restoration) {
        const REMAP: [u8; 4] = [0, 3, 1, 2];
        for t in lr_type.iter_mut().take(seq.num_planes()) {
            *t = REMAP[r.f(2)? as usize];
        }
        if lr_type.iter().any(|&t| t != 0) {
            if seq.use_128x128_superblock {
                lr_unit_shift = r.f(1)? as u8 + 1;
            } else {
                lr_unit_shift = r.f(1)? as u8;
                if lr_unit_shift != 0 {
                    lr_unit_shift += r.f(1)? as u8;
                }
            }
            if seq.subsampling_x && seq.subsampling_y && (lr_type[1] != 0 || lr_type[2] != 0) {
                lr_uv_shift = r.f(1)? as u8;
            }
        }
    }

    let tx_mode = if coded_lossless { 0 } else if r.flag()? { 2 } else { 1 };
    let reference_select = !intra && r.flag()?;

    // skip_mode_params()
    let skip_mode_frames =
        if !intra && reference_select { skip_mode_frames(seq, order_hint, &order_hints) } else { None };
    let skip_mode_present = skip_mode_frames.is_some() && r.flag()?;

    let allow_warped_motion = !(intra || error_resilient_mode || !seq.enable_warped_motion) && r.flag()?;
    let reduced_tx_set = r.flag()?;
    let prev_gm = primary.map_or([GlobalMotion::default(); REFS_PER_FRAME], |p| p.gm);
    let gm = global_motion_params(r, intra, allow_high_precision_mv, &prev_gm)?;
    let film_grain = film_grain_params(r, seq, frame_type, show_frame || showable_frame, refs)?;

    Ok(FrameHeader {
        show_existing_frame,
        frame_to_show_map_idx: 0,
        frame_type,
        show_frame,
        showable_frame,
        error_resilient_mode,
        disable_cdf_update,
        allow_screen_content_tools,
        force_integer_mv,
        current_frame_id,
        order_hint,
        primary_ref_frame,
        refresh_frame_flags,
        ref_frame_idx,
        order_hints,
        frame_width,
        frame_height,
        upscaled_width,
        render_width,
        render_height,
        use_superres,
        superres_denom,
        allow_intrabc,
        allow_high_precision_mv,
        interpolation_filter,
        is_motion_mode_switchable,
        use_ref_frame_mvs,
        disable_frame_end_update_cdf,
        tiles,
        base_q_idx,
        delta_q_y_dc,
        delta_q_u_dc,
        delta_q_u_ac,
        delta_q_v_dc,
        delta_q_v_ac,
        using_qmatrix,
        qm,
        segmentation,
        delta_q_present,
        delta_q_res,
        delta_lf_present,
        delta_lf_res,
        delta_lf_multi,
        coded_lossless,
        all_lossless,
        lossless,
        loop_filter_level,
        loop_filter_sharpness,
        loop_filter_delta_enabled,
        lf_deltas,
        cdef_damping_minus_3,
        cdef_bits,
        cdef_y_strength,
        cdef_uv_strength,
        lr_type,
        lr_unit_shift,
        lr_uv_shift,
        tx_mode,
        reference_select,
        skip_mode_present,
        skip_mode_frames,
        allow_warped_motion,
        reduced_tx_set,
        gm,
        film_grain,
        header_bits: r.position(),
    })
}

/// One tile's coded data inside a tile group OBU payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tile {
    /// Tile number in raster order.
    pub number: u32,
    /// Byte offset and length of the tile data within the payload.
    pub offset: usize,
    pub len: usize,
}

/// Parses a tile group: `data` is the OBU payload and `start` the bit
/// position where the tile group syntax begins (0 for a tile group OBU, the
/// end of the frame header for a frame OBU).
pub fn parse_tile_group(data: &[u8], start: usize, tiles: &TileInfo) -> Result<Vec<Tile>> {
    let mut r = Reader::at(data, start);
    let num_tiles = (tiles.cols() * tiles.rows()) as u32;
    let (mut tg_start, mut tg_end) = (0, num_tiles - 1);
    if num_tiles > 1 && r.flag()? {
        let bits = tiles.cols_log2 + tiles.rows_log2;
        tg_start = r.f(bits)?;
        tg_end = r.f(bits)?;
        if tg_start > tg_end || tg_end >= num_tiles {
            return Err(Error::Invalid("tile group range"));
        }
    }
    r.byte_align();
    let mut pos = r.position() / 8;
    let mut out = Vec::new();
    for number in tg_start..=tg_end {
        let len = if number == tg_end {
            data.len().checked_sub(pos).ok_or(Error::Truncated)?
        } else {
            let size_bytes = tiles.tile_size_bytes as usize;
            let bytes = data.get(pos..pos + size_bytes).ok_or(Error::Truncated)?;
            pos += size_bytes;
            1 + bytes.iter().rev().fold(0usize, |v, &b| (v << 8) | b as usize)
        };
        if len == 0 || pos + len > data.len() {
            return Err(Error::Truncated);
        }
        out.push(Tile { number, offset: pos, len });
        pos += len;
    }
    Ok(out)
}

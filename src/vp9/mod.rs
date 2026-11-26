//! VP9 bitstream syntax, as far as a decoder that leaves the compressed
//! data to the hardware needs it: the uncompressed frame header, and the
//! superframes that pack several frames into one container frame.

pub mod tables;

use crate::av1::bits::Reader;
use crate::error::{Error, Result};

pub const REF_SLOTS: usize = 8;
/// The references an inter frame predicts from: last, golden, alternate.
pub const REFS: usize = 3;
pub const SEGMENTS: usize = 8;

/// Segment features, by index in [`Segmentation::features`].
pub const FEATURE_QUANTISER: usize = 0;
pub const FEATURE_FILTER: usize = 1;
pub const FEATURE_REFERENCE: usize = 2;
pub const FEATURE_SKIP: usize = 3;

/// The interpolation filter of a frame, numbered as the hardware wants it.
pub const FILTER_SWITCHABLE: u8 = 4;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoopFilter {
    pub level: u8,
    pub sharpness: u8,
    pub delta_enabled: bool,
    /// Changes to the deltas the stream carries from frame to frame, by
    /// reference (intra, last, golden, alternate) and by mode.
    pub ref_delta_updates: [Option<i8>; 4],
    pub mode_delta_updates: [Option<i8>; 2],
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Segmentation {
    pub enabled: bool,
    pub update_map: bool,
    pub temporal_update: bool,
    pub tree_probs: [u8; 7],
    pub pred_probs: [u8; 3],
    /// New feature data, if the frame carries any: whether the values are
    /// absolute, and per segment and feature the value if the feature is on.
    pub update_data: Option<(bool, [[Option<i16>; 4]; SEGMENTS])>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FrameHeader {
    pub profile: u8,
    /// Set if the frame only shows one decoded earlier; nothing else is
    /// then valid.
    pub show_existing_frame: Option<u8>,
    pub key_frame: bool,
    pub show_frame: bool,
    pub error_resilient_mode: bool,
    pub intra_only: bool,
    pub reset_frame_context: u8,
    pub bit_depth: u8,
    pub subsampling: (bool, bool),
    pub refresh_frame_flags: u8,
    pub ref_frame_idx: [u8; REFS],
    pub ref_frame_sign_bias: [bool; REFS],
    pub width: u32,
    pub height: u32,
    pub allow_high_precision_mv: bool,
    pub interpolation_filter: u8,
    pub refresh_frame_context: bool,
    pub frame_parallel_decoding_mode: bool,
    pub frame_context_idx: u8,
    pub loop_filter: LoopFilter,
    pub base_q_idx: u8,
    pub delta_q_y_dc: i8,
    pub delta_q_uv_dc: i8,
    pub delta_q_uv_ac: i8,
    pub segmentation: Segmentation,
    pub tile_cols_log2: u8,
    pub tile_rows_log2: u8,
    /// Bytes of the uncompressed header, and of the compressed one after it.
    pub uncompressed_size: usize,
    pub compressed_size: usize,
}

impl FrameHeader {
    pub fn intra(&self) -> bool {
        self.key_frame || self.intra_only
    }

    pub fn lossless(&self) -> bool {
        self.base_q_idx == 0 && self.delta_q_y_dc == 0 && self.delta_q_uv_dc == 0 && self.delta_q_uv_ac == 0
    }
}

/// su(n) of VP9: `n` bits of magnitude, then a sign bit.
fn su(r: &mut Reader, n: u32) -> Result<i32> {
    let value = r.f(n)? as i32;
    Ok(if r.flag()? { -value } else { value })
}

fn sync_code(r: &mut Reader) -> Result<()> {
    if r.f(24)? != 0x49_83_42 {
        return Err(Error::Invalid("VP9 frame sync code"));
    }
    Ok(())
}

/// color_config(): bit depth and chroma subsampling.
fn color_config(r: &mut Reader, profile: u8) -> Result<(u8, (bool, bool))> {
    let bit_depth = if profile >= 2 {
        if r.flag()? {
            12
        } else {
            10
        }
    } else {
        8
    };
    const RGB: u32 = 7;
    let color_space = r.f(3)?;
    let odd_profile = profile == 1 || profile == 3;
    let subsampling = if color_space != RGB {
        r.flag()?; // color_range
        if odd_profile {
            let s = (r.flag()?, r.flag()?);
            if r.flag()? {
                return Err(Error::Invalid("VP9 reserved bit"));
            }
            s
        } else {
            (true, true)
        }
    } else {
        if !odd_profile {
            return Err(Error::Invalid("RGB in a VP9 profile without it"));
        }
        if r.flag()? {
            return Err(Error::Invalid("VP9 reserved bit"));
        }
        (false, false)
    };
    Ok((bit_depth, subsampling))
}

fn frame_size(r: &mut Reader) -> Result<(u32, u32)> {
    Ok((r.f(16)? + 1, r.f(16)? + 1))
}

fn render_size(r: &mut Reader) -> Result<()> {
    if r.flag()? {
        r.f(32)?;
    }
    Ok(())
}

/// Parses the uncompressed header at the start of `data`. `ref_sizes` are
/// the sizes of the frames in the reference slots (an inter frame may take
/// its size from one of them).
pub fn parse_frame_header(data: &[u8], ref_sizes: &[Option<(u32, u32)>; REF_SLOTS]) -> Result<FrameHeader> {
    let r = &mut Reader::new(data);
    if r.f(2)? != 2 {
        return Err(Error::Invalid("VP9 frame marker"));
    }
    let low = r.f(1)?;
    let profile = (r.f(1)? << 1 | low) as u8;
    if profile == 3 && r.flag()? {
        return Err(Error::Invalid("VP9 reserved bit"));
    }
    let mut h = FrameHeader {
        profile,
        show_existing_frame: None,
        key_frame: false,
        show_frame: true,
        error_resilient_mode: false,
        intra_only: false,
        reset_frame_context: 0,
        bit_depth: 8,
        subsampling: (true, true),
        refresh_frame_flags: 0,
        ref_frame_idx: [0; REFS],
        ref_frame_sign_bias: [false; REFS],
        width: 0,
        height: 0,
        allow_high_precision_mv: false,
        interpolation_filter: 0,
        refresh_frame_context: false,
        frame_parallel_decoding_mode: true,
        frame_context_idx: 0,
        loop_filter: LoopFilter::default(),
        base_q_idx: 0,
        delta_q_y_dc: 0,
        delta_q_uv_dc: 0,
        delta_q_uv_ac: 0,
        segmentation: Segmentation::default(),
        tile_cols_log2: 0,
        tile_rows_log2: 0,
        uncompressed_size: 0,
        compressed_size: 0,
    };
    if r.flag()? {
        h.show_existing_frame = Some(r.f(3)? as u8);
        return Ok(h);
    }
    h.key_frame = !r.flag()?;
    h.show_frame = r.flag()?;
    h.error_resilient_mode = r.flag()?;
    if h.key_frame {
        sync_code(r)?;
        (h.bit_depth, h.subsampling) = color_config(r, profile)?;
        (h.width, h.height) = frame_size(r)?;
        render_size(r)?;
        h.refresh_frame_flags = 0xff;
    } else {
        h.intra_only = !h.show_frame && r.flag()?;
        h.reset_frame_context = if h.error_resilient_mode { 0 } else { r.f(2)? as u8 };
        if h.intra_only {
            sync_code(r)?;
            if profile > 0 {
                (h.bit_depth, h.subsampling) = color_config(r, profile)?;
            }
            h.refresh_frame_flags = r.f(8)? as u8;
            (h.width, h.height) = frame_size(r)?;
            render_size(r)?;
        } else {
            h.refresh_frame_flags = r.f(8)? as u8;
            for i in 0..REFS {
                h.ref_frame_idx[i] = r.f(3)? as u8;
                h.ref_frame_sign_bias[i] = r.flag()?;
            }
            // frame_size_with_refs(): the size of the first reference
            // flagged, or one of its own.
            let mut size = None;
            for i in 0..REFS {
                if r.flag()? {
                    size = Some(ref_sizes[h.ref_frame_idx[i] as usize].ok_or(Error::Invalid("VP9 frame size from an empty reference slot"))?);
                    break;
                }
            }
            (h.width, h.height) = match size {
                Some(size) => size,
                None => frame_size(r)?,
            };
            render_size(r)?;
            h.allow_high_precision_mv = r.flag()?;
            h.interpolation_filter = if r.flag()? {
                FILTER_SWITCHABLE
            } else {
                // As coded: smooth, regular, sharp, bilinear.
                [1, 0, 2, 3][r.f(2)? as usize]
            };
        }
    }
    if !h.error_resilient_mode {
        h.refresh_frame_context = r.flag()?;
        h.frame_parallel_decoding_mode = r.flag()?;
    }
    h.frame_context_idx = r.f(2)? as u8;

    let lf = &mut h.loop_filter;
    lf.level = r.f(6)? as u8;
    lf.sharpness = r.f(3)? as u8;
    lf.delta_enabled = r.flag()?;
    if lf.delta_enabled && r.flag()? {
        for delta in lf.ref_delta_updates.iter_mut() {
            if r.flag()? {
                *delta = Some(su(r, 6)? as i8);
            }
        }
        for delta in lf.mode_delta_updates.iter_mut() {
            if r.flag()? {
                *delta = Some(su(r, 6)? as i8);
            }
        }
    }

    h.base_q_idx = r.f(8)? as u8;
    let mut delta_q = || -> Result<i8> { Ok(if r.flag()? { su(r, 4)? as i8 } else { 0 }) };
    h.delta_q_y_dc = delta_q()?;
    h.delta_q_uv_dc = delta_q()?;
    h.delta_q_uv_ac = delta_q()?;

    let seg = &mut h.segmentation;
    seg.tree_probs = [255; 7];
    seg.pred_probs = [255; 3];
    seg.enabled = r.flag()?;
    if seg.enabled {
        seg.update_map = r.flag()?;
        if seg.update_map {
            for prob in seg.tree_probs.iter_mut() {
                if r.flag()? {
                    *prob = r.f(8)? as u8;
                }
            }
            seg.temporal_update = r.flag()?;
            for prob in seg.pred_probs.iter_mut() {
                if seg.temporal_update && r.flag()? {
                    *prob = r.f(8)? as u8;
                }
            }
        }
        if r.flag()? {
            let absolute = r.flag()?;
            let mut features = [[None; 4]; SEGMENTS];
            const BITS: [u32; 4] = [8, 6, 2, 0];
            const SIGNED: [bool; 4] = [true, true, false, false];
            for segment in features.iter_mut() {
                for (j, feature) in segment.iter_mut().enumerate() {
                    if r.flag()? {
                        let value = r.f(BITS[j])? as i16;
                        *feature = Some(if SIGNED[j] && r.flag()? { -value } else { value });
                    }
                }
            }
            seg.update_data = Some((absolute, features));
        }
    }

    // tile_info(): tiles are at least 4 and at most 64 superblocks wide.
    let sb_cols = h.width.div_ceil(64);
    let mut min_log2 = 0;
    while (64u32 << min_log2) < sb_cols {
        min_log2 += 1;
    }
    let mut max_log2 = 1;
    while (sb_cols >> max_log2) >= 4 {
        max_log2 += 1;
    }
    max_log2 -= 1;
    h.tile_cols_log2 = min_log2;
    while h.tile_cols_log2 < max_log2 && r.flag()? {
        h.tile_cols_log2 += 1;
    }
    if r.flag()? {
        h.tile_rows_log2 = 1 + r.f(1)? as u8;
    }
    h.compressed_size = r.f(16)? as usize;
    h.uncompressed_size = r.position().div_ceil(8);
    Ok(h)
}

/// The frames packed into one frame of the container. Mostly that is the
/// frame itself; a "superframe" holds several (frames that are not shown,
/// with the one that is), listed in an index at its end.
pub fn frames(chunk: &[u8]) -> Result<Vec<&[u8]>> {
    let whole = || Ok(vec![chunk]);
    let Some(&marker) = chunk.last() else { return Ok(Vec::new()) };
    if marker & 0xe0 != 0xc0 {
        return whole();
    }
    let count = (marker & 7) as usize + 1;
    let size_bytes = (marker >> 3 & 3) as usize + 1;
    let index = 2 + count * size_bytes;
    if chunk.len() < index || chunk[chunk.len() - index] != marker {
        return whole();
    }
    let mut sizes = &chunk[chunk.len() - index + 1..chunk.len() - 1];
    let mut rest = &chunk[..chunk.len() - index];
    let mut out = Vec::new();
    for _ in 0..count {
        let size = sizes[..size_bytes].iter().rev().fold(0usize, |v, &b| v << 8 | b as usize);
        sizes = &sizes[size_bytes..];
        let frame = rest.get(..size).ok_or(Error::Invalid("VP9 superframe index"))?;
        rest = &rest[size..];
        if size > 0 {
            out.push(frame);
        }
    }
    Ok(out)
}

/// True if `file` is an IVF container holding VP9.
pub fn is_ivf(file: &[u8]) -> bool {
    file.starts_with(b"DKIF") && file.get(8..12) == Some(b"VP90")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn superframes_are_split() {
        // Two frames of 3 and 2 bytes, sizes in one byte each.
        let marker = 0xc0 | 1;
        let chunk = [0x80, 1, 2, 0x84, 9, marker, 3, 2, marker];
        let frames = frames(&chunk).unwrap();
        assert_eq!(frames, vec![&chunk[0..3], &chunk[3..5]]);
        // Not a superframe: the index does not start with the marker.
        let plain = [0x80, 1, 2, 3, 4, 5, 6, 7, marker];
        assert_eq!(super::frames(&plain).unwrap(), vec![&plain[..]]);
    }

    #[test]
    fn truncated_headers_are_errors() {
        let none = [None; REF_SLOTS];
        assert!(parse_frame_header(&[], &none).is_err());
        assert!(parse_frame_header(&[0x82, 0x49, 0x83], &none).is_err());
        // show_existing_frame of slot 5.
        let h = parse_frame_header(&[0b1000_1101], &none).unwrap();
        assert_eq!(h.show_existing_frame, Some(5));
    }
}

//! VA-API's H.264 encoding parameters, read from the buffers an
//! application passes. Only the fields the encoder needs are read, at the
//! places C puts them (`va/va_enc_h264.h`); a buffer too short for a field
//! is an error.

use i915_vdec::Error::{self, Invalid};

fn bytes<const N: usize>(buffer: &[u8], at: usize) -> Result<[u8; N], Error> {
    buffer.get(at..at + N).and_then(|b| b.try_into().ok()).ok_or(Invalid("parameter buffer too small"))
}

fn u32_at(buffer: &[u8], at: usize) -> Result<u32, Error> {
    bytes(buffer, at).map(u32::from_ne_bytes)
}

fn u16_at(buffer: &[u8], at: usize) -> Result<u16, Error> {
    bytes(buffer, at).map(u16::from_ne_bytes)
}

fn u8_at(buffer: &[u8], at: usize) -> Result<u8, Error> {
    bytes::<1>(buffer, at).map(|b| b[0])
}

pub const SLICE_SIZE: usize = 3140;
/// VACodedBufferSegment, and where in a coded buffer the stream is put.
pub const SEGMENT_SIZE: usize = 48;
pub const SEGMENT_DATA: usize = 64;

/// VAEncPictureParameterBufferH264.
pub struct Picture {
    /// The surface the reconstructed picture goes to.
    pub reconstructed: u32,
    pub coded_buffer: u32,
    pub pic_init_qp: i32,
    pub entropy_coding: bool,
    pub transform_8x8: bool,
    pub deblocking_control: bool,
}

pub fn picture(buffer: &[u8]) -> Result<Picture, Error> {
    let fields = u32_at(buffer, 628)?;
    Ok(Picture {
        reconstructed: u32_at(buffer, 0)?,
        coded_buffer: u32_at(buffer, 612)?,
        pic_init_qp: u8_at(buffer, 622)? as i32,
        entropy_coding: fields >> 3 & 1 != 0,
        transform_8x8: fields >> 8 & 1 != 0,
        deblocking_control: fields >> 9 & 1 != 0,
    })
}

/// VAEncSliceParameterBufferH264.
pub struct Slice {
    pub first_macroblock: u32,
    pub macroblocks: u32,
    /// 0 P, 1 B, 2 I (as in the standard, less 5 for "all slices").
    pub slice_type: u8,
    /// Active reference surfaces in reference list 0 (up to 3).
    pub references: Vec<u32>,
    pub qp_delta: i32,
}

pub fn slice(buffer: &[u8]) -> Result<Slice, Error> {
    let slice_type = u8_at(buffer, 12)? % 5;
    let num_l0 = (u8_at(buffer, 34)? as usize + 1).min(32);
    let mut references = Vec::new();
    if slice_type != 2 {
        for i in 0..num_l0 {
            let base = 36 + i * 36;
            let id = u32_at(buffer, base)?;
            let flags = u32_at(buffer, base + 8)?;
            if id != 0xffff_ffff && flags & 1 == 0 {
                references.push(id);
            }
        }
    }
    Ok(Slice {
        first_macroblock: u32_at(buffer, 0)?,
        macroblocks: u32_at(buffer, 4)?,
        slice_type,
        references,
        qp_delta: u8_at(buffer, 3119)? as i8 as i32,
    })
}

/// VAEncPackedHeaderParameterBuffer: the kind of header, how many bits of
/// the data that follows count, and whether start codes inside it are
/// escaped already.
pub struct PackedHeader {
    pub kind: u32,
    pub bits: usize,
    pub escaped: bool,
}

pub const PACKED_SLICE: u32 = 3;

pub fn packed_header(buffer: &[u8]) -> Result<PackedHeader, Error> {
    Ok(PackedHeader { kind: u32_at(buffer, 0)?, bits: u32_at(buffer, 4)? as usize, escaped: u8_at(buffer, 8)? != 0 })
}

/// VAEncPictureParameterBufferHEVC, VAEncSliceParameterBufferHEVC and (if
/// the picture came with one) VAEncSequenceParameterBufferHEVC, as far as
/// the encoder needs them (`va/va_enc_hevc.h`).
pub struct HevcPicture {
    pub reconstructed: u32,
    pub poc: i32,
    pub coded_buffer: u32,
    pub pic_init_qp: i32,
    pub tiles: bool,
}

pub fn hevc_picture(buffer: &[u8]) -> Result<HevcPicture, Error> {
    Ok(HevcPicture {
        reconstructed: u32_at(buffer, 0)?,
        poc: u32_at(buffer, 4)? as i32,
        coded_buffer: u32_at(buffer, 448)?,
        pic_init_qp: u8_at(buffer, 454)? as i32,
        tiles: u32_at(buffer, 508)? >> 13 & 1 != 0,
    })
}

pub struct HevcSlice {
    pub first_block: u32,
    pub blocks: u32,
    /// 0 B, 1 P, 2 I.
    pub slice_type: u8,
    /// Active `(surface_id, poc)` entries in reference list 0.
    pub l0: Vec<(u32, i32)>,
    /// Active `(surface_id, poc)` entries in reference list 1.
    pub l1: Vec<(u32, i32)>,
    pub qp_delta: i32,
    pub temporal_mvp: bool,
    pub collocated_from_l0: bool,
}

pub fn hevc_slice(buffer: &[u8]) -> Result<HevcSlice, Error> {
    let slice_type = u8_at(buffer, 8)?;
    let num_l0 = (u8_at(buffer, 10)? as usize + 1).min(15);
    let num_l1 = (u8_at(buffer, 11)? as usize + 1).min(15);
    let read_list = |offset: usize, count: usize| -> Result<Vec<(u32, i32)>, Error> {
        let mut out = Vec::new();
        for i in 0..count {
            let base = offset + i * 28;
            let id = u32_at(buffer, base)?;
            let poc = u32_at(buffer, base + 4)? as i32;
            let flags = u32_at(buffer, base + 8)?;
            if id != 0xffff_ffff && flags & 1 == 0 {
                out.push((id, poc));
            }
        }
        Ok(out)
    };
    let (l0, l1) = if slice_type == 2 {
        (Vec::new(), Vec::new())
    } else {
        let l0 = read_list(12, num_l0)?;
        let l1 = if slice_type == 0 { read_list(432, num_l1)? } else { Vec::new() };
        (l0, l1)
    };
    let slice_fields = u32_at(buffer, 1040)?;
    Ok(HevcSlice {
        first_block: u32_at(buffer, 0)?,
        blocks: u32_at(buffer, 4)?,
        slice_type,
        l0,
        l1,
        qp_delta: u8_at(buffer, 1035)? as i8 as i32,
        temporal_mvp: slice_fields >> 4 & 1 != 0,
        collocated_from_l0: slice_fields >> 13 & 1 != 0,
    })
}

/// Picture dimensions (in luma samples) and whether the block sizes in a
/// `VAEncSequenceParameterBufferHEVC` fit the encoder (8x8..64x64 coding
/// blocks, 4x4..32x32 transforms).
pub fn hevc_sequence(sequence: &[u8]) -> Result<(u32, u32, bool), Error> {
    let width = u16_at(sequence, 20)? as u32;
    let height = u16_at(sequence, 22)? as u32;
    let fits = bytes::<4>(sequence, 28)? == [0, 3, 0, 3];
    Ok((width, height, fits))
}

/// Rate-control hints carried in `VAEncSequenceParameterBuffer{H264,HEVC}`
/// (identical offsets for both codecs).
pub struct SequenceRc {
    pub intra_period: u32,
    pub ip_period: u32,
    pub bits_per_second: u32,
}

pub fn sequence_rc(sequence: &[u8]) -> Result<SequenceRc, Error> {
    let intra_period = u32_at(sequence, 4)?;
    let intra_idr_period = u32_at(sequence, 8)?;
    let ip_period = u32_at(sequence, 12)?;
    let bits_per_second = u32_at(sequence, 16)?;
    let period = if intra_idr_period > 0 { intra_idr_period } else { intra_period };
    Ok(SequenceRc { intra_period: period, ip_period, bits_per_second })
}

/// Decoded `VAEncMiscParameterBuffer` entries relevant to bitrate control.
pub enum MiscParam {
    FrameRate { num: u32, den: u32 },
    RateControl { bits_per_second: u32, target_percentage: u32, min_qp: u8, max_qp: u8 },
    Hrd { initial_fullness: u32, buffer_size: u32 },
    Other,
}

pub fn misc_param(buffer: &[u8]) -> Result<MiscParam, Error> {
    let kind = u32_at(buffer, 0)?;
    let data = buffer.get(4..).ok_or(Invalid("misc parameter buffer too small"))?;
    match kind {
        // VAEncMiscParameterTypeFrameRate = 0
        0 => {
            let fr = u32_at(data, 0)?;
            let num = fr & 0xffff;
            let den = (fr >> 16).max(1);
            Ok(MiscParam::FrameRate { num: num.max(1), den })
        }
        // VAEncMiscParameterTypeRateControl = 1
        1 => {
            let bits_per_second = u32_at(data, 0)?;
            let target_percentage = u32_at(data, 4)?;
            let min_qp = u32_at(data, 16).unwrap_or(0).min(255) as u8;
            let max_qp = u32_at(data, 32).unwrap_or(0).min(255) as u8;
            Ok(MiscParam::RateControl { bits_per_second, target_percentage, min_qp, max_qp })
        }
        // VAEncMiscParameterTypeHRD = 5
        5 => {
            let initial_fullness = u32_at(data, 0)?;
            let buffer_size = u32_at(data, 4)?;
            Ok(MiscParam::Hrd { initial_fullness, buffer_size })
        }
        _ => Ok(MiscParam::Other),
    }
}

/// `VAEncSequenceParameterBufferVP9` (`va/va_enc_vp9.h`).
pub struct Vp9Sequence {
    pub max_width: u32,
    pub max_height: u32,
    pub bits_per_second: u32,
    pub intra_period: u32,
}

pub fn vp9_sequence(buffer: &[u8]) -> Result<Vp9Sequence, Error> {
    let kf_max_dist = u32_at(buffer, 16)?;
    let intra_period = u32_at(buffer, 24)?;
    Ok(Vp9Sequence {
        max_width: u32_at(buffer, 0)?,
        max_height: u32_at(buffer, 4)?,
        bits_per_second: u32_at(buffer, 20)?,
        intra_period: if intra_period > 0 { intra_period } else { kf_max_dist },
    })
}

/// `VAEncPictureParameterBufferVP9` (`va/va_enc_vp9.h`).
pub struct Vp9Picture {
    pub width: u32,
    pub height: u32,
    pub reconstructed: u32,
    pub reference_frames: [u32; 8],
    pub coded_buffer: u32,
    pub key_frame: bool,
    pub refresh_frame_flags: u8,
    pub ref_frame_idx: [u8; 3],
    pub ref_frame_sign_bias: [bool; 3],
    pub q_index: u8,
    pub filter_level: u8,
    pub sharpness_level: u8,
}

pub fn vp9_picture(buffer: &[u8]) -> Result<Vp9Picture, Error> {
    let mut reference_frames = [0xffff_ffffu32; 8];
    for (i, slot) in reference_frames.iter_mut().enumerate() {
        *slot = u32_at(buffer, 20 + i * 4)?;
    }
    let ref_flags = u32_at(buffer, 56)?;
    let pic_flags = u32_at(buffer, 60)?;
    let force_kf = ref_flags & 1 != 0;
    let frame_type = pic_flags & 1; // 0 = KEY, 1 = INTER
    let ref_last_idx = ((ref_flags >> 7) & 7) as u8;
    let ref_last_sb = ((ref_flags >> 10) & 1) != 0;
    let ref_gf_idx = ((ref_flags >> 11) & 7) as u8;
    let ref_gf_sb = ((ref_flags >> 14) & 1) != 0;
    let ref_arf_idx = ((ref_flags >> 15) & 7) as u8;
    let ref_arf_sb = ((ref_flags >> 18) & 1) != 0;
    Ok(Vp9Picture {
        width: u32_at(buffer, 0)?,
        height: u32_at(buffer, 4)?,
        reconstructed: u32_at(buffer, 16)?,
        reference_frames,
        coded_buffer: u32_at(buffer, 52)?,
        key_frame: force_kf || frame_type == 0,
        refresh_frame_flags: u8_at(buffer, 64)?,
        ref_frame_idx: [ref_last_idx, ref_gf_idx, ref_arf_idx],
        ref_frame_sign_bias: [ref_last_sb, ref_gf_sb, ref_arf_sb],
        q_index: u8_at(buffer, 65)?,
        filter_level: u8_at(buffer, 69)?,
        sharpness_level: u8_at(buffer, 70)?,
    })
}

/// Puts emulation prevention bytes into a NAL unit that has none: behind
/// its start code and header byte, wherever two zero bytes are followed by
/// a byte of three or less.
pub fn escape(data: &[u8], bits: usize) -> (Vec<u8>, usize) {
    let start = match data {
        [0, 0, 0, 1, ..] => 5,
        [0, 0, 1, ..] => 4,
        _ => 0,
    };
    let used = bits.div_ceil(8).min(data.len());
    let mut out = data[..start.min(used)].to_vec();
    let mut zeros = 0;
    let mut added = 0;
    for &byte in &data[start.min(used)..used] {
        if zeros >= 2 && byte <= 3 {
            out.push(3);
            zeros = 0;
            added += 1;
        }
        zeros = if byte == 0 { zeros + 1 } else { 0 };
        out.push(byte);
    }
    (out, bits + 8 * added)
}

/// The same for an HEVC NAL unit, whose header is two bytes.
pub fn escape_hevc(data: &[u8], bits: usize) -> (Vec<u8>, usize) {
    let start = match data {
        [0, 0, 0, 1, ..] => 6,
        [0, 0, 1, ..] => 5,
        _ => 0,
    };
    let used = bits.div_ceil(8).min(data.len());
    let head = start.min(used);
    let (tail, tail_bits) = escape(&data[head..used], (used - head) * 8);
    let mut out = data[..head].to_vec();
    out.extend(tail);
    (out, bits + tail_bits - (used - head) * 8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headers_are_escaped_behind_the_nal_header() {
        let (out, bits) = escape(&[0, 0, 0, 1, 0x67, 0, 0, 1, 9], 72);
        assert_eq!(out, vec![0, 0, 0, 1, 0x67, 0, 0, 3, 1, 9]);
        assert_eq!(bits, 80);
        let (out, bits) = escape(&[0, 0, 1, 0x65, 0x88, 0x80], 45);
        assert_eq!((out, bits), (vec![0, 0, 1, 0x65, 0x88, 0x80], 45));
    }
}

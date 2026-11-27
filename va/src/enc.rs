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
    /// The surface of the first entry of reference list 0.
    pub reference: u32,
    pub qp_delta: i32,
}

pub fn slice(buffer: &[u8]) -> Result<Slice, Error> {
    Ok(Slice {
        first_macroblock: u32_at(buffer, 0)?,
        macroblocks: u32_at(buffer, 4)?,
        slice_type: u8_at(buffer, 12)? % 5,
        reference: u32_at(buffer, 36)?,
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
    /// Surface and order count of the first entry of reference list 0.
    pub reference: u32,
    pub reference_poc: i32,
    pub qp_delta: i32,
    pub temporal_mvp: bool,
}

pub fn hevc_slice(buffer: &[u8]) -> Result<HevcSlice, Error> {
    Ok(HevcSlice {
        first_block: u32_at(buffer, 0)?,
        blocks: u32_at(buffer, 4)?,
        slice_type: u8_at(buffer, 8)?,
        reference: u32_at(buffer, 12)?,
        reference_poc: u32_at(buffer, 16)? as i32,
        qp_delta: u8_at(buffer, 1035)? as i8 as i32,
        temporal_mvp: u32_at(buffer, 1040)? >> 4 & 1 != 0,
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
    pub bits_per_second: u32,
}

pub fn sequence_rc(sequence: &[u8]) -> Result<SequenceRc, Error> {
    let intra_period = u32_at(sequence, 4)?;
    let intra_idr_period = u32_at(sequence, 8)?;
    let bits_per_second = u32_at(sequence, 16)?;
    let period = if intra_idr_period > 0 { intra_idr_period } else { intra_period };
    Ok(SequenceRc { intra_period: period, bits_per_second })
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
            let min_qp = u32_at(data, 16).unwrap_or(0).min(51) as u8;
            let max_qp = u32_at(data, 32).unwrap_or(0).min(51) as u8;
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

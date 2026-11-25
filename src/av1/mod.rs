//! AV1 bitstream syntax: OBUs, sequence and frame headers, tile layout.
//! Tile data is never parsed here; the hardware entropy-decodes it.

pub mod bits;
pub mod dummy;
pub mod film_grain;
pub mod frame;
mod gaussian;
pub mod seq;

use crate::error::{Error, Result};
use bits::Reader;

pub const OBU_SEQUENCE_HEADER: u8 = 1;
pub const OBU_TEMPORAL_DELIMITER: u8 = 2;
pub const OBU_FRAME_HEADER: u8 = 3;
pub const OBU_TILE_GROUP: u8 = 4;
pub const OBU_FRAME: u8 = 6;
pub const OBU_REDUNDANT_FRAME_HEADER: u8 = 7;

/// One open bitstream unit.
#[derive(Clone, Copy, Debug)]
pub struct Obu<'a> {
    pub kind: u8,
    pub has_extension: bool,
    pub temporal_id: u8,
    pub spatial_id: u8,
    pub payload: &'a [u8],
}

/// Splits a low-overhead ("Section 5") byte stream into OBUs.
pub fn obus(mut data: &[u8]) -> impl Iterator<Item = Result<Obu<'_>>> {
    let mut failed = false;
    std::iter::from_fn(move || {
        if data.is_empty() || failed {
            return None;
        }
        let mut next = || -> Result<Obu> {
            let mut r = Reader::new(data);
            if r.flag()? {
                return Err(Error::Invalid("obu_forbidden_bit"));
            }
            let kind = r.f(4)? as u8;
            let extension = r.flag()?;
            let has_size = r.flag()?;
            r.flag()?;
            let (mut temporal_id, mut spatial_id) = (0, 0);
            if extension {
                temporal_id = r.f(3)? as u8;
                spatial_id = r.f(2)? as u8;
                r.f(3)?;
            }
            let size = if has_size { r.leb128()? as usize } else { data.len() - r.position() / 8 };
            let start = r.position() / 8;
            let payload = data.get(start..start + size).ok_or(Error::Truncated)?;
            data = &data[start + size..];
            Ok(Obu { kind, has_extension: extension, temporal_id, spatial_id, payload })
        };
        let obu = next();
        failed = obu.is_err();
        Some(obu)
    })
}

/// Length of the longest prefix of `data` made of whole OBUs, for feeding a
/// stream that arrives in arbitrary pieces. OBUs without a size field cannot
/// be delimited this way and end the prefix.
pub fn complete_prefix(data: &[u8]) -> usize {
    let mut pos = 0;
    loop {
        let rest = &data[pos..];
        let mut r = Reader::new(rest);
        let header = (|| -> Result<usize> {
            r.f(5)?;
            let extension = r.flag()?;
            let has_size = r.flag()?;
            r.flag()?;
            if extension {
                r.f(8)?;
            }
            if !has_size {
                return Err(Error::Invalid("OBU without size"));
            }
            let size = r.leb128()? as usize;
            Ok(r.position() / 8 + size)
        })();
        match header {
            Ok(len) if len <= rest.len() => pos += len,
            _ => return pos,
        }
    }
}

/// Returns the OBU byte stream chunks of `file`: the frames of an IVF
/// container, or the whole input if it is a bare OBU stream.
pub fn chunks(file: &[u8]) -> Result<Vec<&[u8]>> {
    if !file.starts_with(b"DKIF") {
        return Ok(vec![file]);
    }
    let header_len = u16::from_le_bytes([*file.get(6).ok_or(Error::Truncated)?, *file.get(7).ok_or(Error::Truncated)?]);
    let mut rest = file.get(header_len as usize..).ok_or(Error::Truncated)?;
    let mut out = Vec::new();
    while !rest.is_empty() {
        let head = rest.get(..12).ok_or(Error::Truncated)?;
        let len = u32::from_le_bytes([head[0], head[1], head[2], head[3]]) as usize;
        out.push(rest.get(12..12 + len).ok_or(Error::Truncated)?);
        rest = &rest[12 + len..];
    }
    Ok(out)
}

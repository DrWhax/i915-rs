//! H.264 bitstream syntax: NAL units, parameter sets, slice headers.
//! Slice data is never parsed here; the hardware entropy-decodes it.

pub mod bits;
pub mod params;
pub mod slice;

pub use params::{Pps, ScalingLists, Sps};
pub use slice::{SliceHeader, SliceType, Structure};

pub const NAL_SLICE: u8 = 1;
pub const NAL_IDR: u8 = 5;
pub const NAL_SEI: u8 = 6;
pub const NAL_SPS: u8 = 7;
pub const NAL_PPS: u8 = 8;

/// Looks for a recovery point message in an SEI NAL unit payload and returns
/// its recovery_frame_cnt: how many frames later output is correct again.
pub fn recovery_point(payload: &[u8]) -> Option<u32> {
    let mut r = bits::BitReader::new(payload);
    // Each message: type and size coded as runs of 0xff plus a final byte.
    let number = |r: &mut bits::BitReader| -> Option<u32> {
        let mut n = 0u32;
        loop {
            let byte = r.bits(8).ok()?;
            n = n.checked_add(byte)?;
            if byte != 0xff {
                return Some(n);
            }
        }
    };
    while r.more_rbsp_data() {
        let kind = number(&mut r)?;
        let size = number(&mut r)?;
        if kind == 6 {
            return r.ue_max(65535, "recovery_frame_cnt").ok();
        }
        for _ in 0..size {
            r.bits(8).ok()?;
        }
    }
    None
}

/// Splits an Annex B byte stream into NAL units (header byte included,
/// start codes removed). A unit runs up to the next `00 00 01`, so it may end
/// in zero bytes; ffmpeg hands slices to the hardware the same way.
pub fn nal_units(stream: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut rest = stream;
    let mut started = false;
    std::iter::from_fn(move || loop {
        if !started {
            let at = rest.windows(3).position(|w| w == [0, 0, 1])?;
            rest = &rest[at + 3..];
            started = true;
        }
        let end = rest.windows(3).position(|w| w == [0, 0, 1]).unwrap_or(rest.len());
        let nal = &rest[..end];
        rest = &rest[end..];
        started = false;
        if nal.iter().any(|&b| b != 0) {
            return Some(nal);
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splits_annex_b() {
        let s = [0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x68, 3, 0, 0, 0, 0, 1, 0x65, 4, 0, 0];
        let nals: Vec<&[u8]> = nal_units(&s).collect();
        assert_eq!(nals, [&[0x67, 1, 2][..], &[0x68, 3, 0, 0], &[0x65, 4, 0, 0]]);
        assert_eq!(nal_units(&[1, 2, 3]).count(), 0);
        assert_eq!(nal_units(&[0, 0, 1]).count(), 0);
    }
}

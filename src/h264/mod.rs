//! H.264 bitstream syntax: NAL units, parameter sets, slice headers.
//! Slice data is never parsed here; the hardware entropy-decodes it.

pub mod bits;
pub mod params;
pub mod slice;

pub use params::{Pps, ScalingLists, Sps};
pub use slice::{SliceHeader, SliceType, Structure};

pub const NAL_SLICE: u8 = 1;
pub const NAL_IDR: u8 = 5;
pub const NAL_SPS: u8 = 7;
pub const NAL_PPS: u8 = 8;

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

//! Memory-safe userspace video decode on Intel's media engine.
//!
//! `sys` (the i915 kernel boundary) and `native::raw` (the hardware boundary of
//! the native driver) are the only modules allowed to use `unsafe`: the
//! compiler rejects it anywhere else.

#![deny(unsafe_code)]
#![deny(unsafe_op_in_unsafe_fn)]

pub mod av1;
pub mod av1dec;
pub mod avc;
pub mod avp;
pub mod batch;
pub mod brc;
pub mod decoder;
pub mod dpb;
pub mod drm;
pub mod error;
pub mod h264;
pub mod h264enc;
pub mod hcp;
pub mod hevc;
pub mod hevcdec;
pub mod hevcenc;
mod hevcenc_tables;
pub mod hevcstream;
pub mod legacy;
pub mod mfx;
pub mod native;
#[cfg(feature = "sandbox")]
pub mod sandbox;
pub mod sfc;
pub mod stateless;
pub mod surface;
pub mod vp9;
pub mod vp9dec;
pub mod vp9enc;
mod vp9enc_tables;
#[allow(unsafe_code)]
mod sys;

pub use error::{Error, Result};

/// The kinds of input the decoders take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// H.264 Annex B byte stream.
    H264,
    /// AV1 in an IVF container.
    Av1Ivf,
    /// AV1 as bare OBUs with size fields.
    Av1Obu,
    /// VP9 in an IVF container.
    Vp9Ivf,
    /// HEVC Annex B byte stream.
    Hevc,
}

/// Guesses the format from the first bytes of a stream (two are enough,
/// twelve to tell what an IVF container holds: AV1 is assumed with fewer).
pub fn sniff(start: &[u8]) -> Format {
    if vp9::is_ivf(start) {
        Format::Vp9Ivf
    } else if hevc::is_annex_b(start) {
        Format::Hevc
    } else if start.starts_with(b"DKIF") {
        Format::Av1Ivf
    } else if start.starts_with(&[0x12, 0x00]) {
        // A temporal delimiter OBU, which opens every AV1 temporal unit.
        Format::Av1Obu
    } else {
        Format::H264
    }
}

/// The GPU that tests and tools use by default: `VDEC_DEVICE` if set (a
/// render node, or a PCI sysfs directory for the native driver), else the
/// first render node.
pub fn test_device() -> String {
    std::env::var("VDEC_DEVICE").unwrap_or_else(|_| "/dev/dri/renderD128".into())
}

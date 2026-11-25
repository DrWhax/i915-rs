//! Memory-safe userspace video decode on Intel's media engine.
//!
//! `sys` is the kernel boundary and the only module allowed to use `unsafe`.

#![deny(unsafe_op_in_unsafe_fn)]

pub mod av1;
pub mod av1dec;
pub mod avc;
pub mod avp;
pub mod batch;
pub mod decoder;
pub mod dpb;
pub mod drm;
pub mod error;
pub mod h264;
pub mod mfx;
#[cfg(feature = "sandbox")]
pub mod sandbox;
pub mod surface;
mod sys;

pub use error::{Error, Result};

//! A driver for the Intel Gen12 video engine that needs no kernel GPU driver:
//! it owns the device directly, with i915 unbound. Work in progress.

pub mod gpu;
pub mod raw;

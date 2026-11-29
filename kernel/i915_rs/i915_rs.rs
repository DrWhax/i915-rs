// SPDX-License-Identifier: MIT

//! Pure-Rust Intel Gen12 (Tiger Lake / Alder Lake-N) GPU, display, and media
//! driver (`i915_rs`): render (RCS0), video decode/encode (VCS0), video
//! enhancement (VECS0), GuC/HuC authentication, 4-pipe atomic KMS display
//! (eDP, HDMI, USB-C DP), display audio, and backlight.

mod display;
mod dmc;
mod driver;
mod engine;
mod file;
mod gem;
mod regs;
mod uc;
mod vm;

kernel::module_pci_driver! {
    type: driver::I915RsPciDriver,
    name: "i915_rs",
    authors: ["The i915-rs authors"],
    description: "Pure-Rust Intel Gen12 GPU, display, and media driver (i915-rs)",
    license: "Dual MIT/GPL",
}

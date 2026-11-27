// SPDX-License-Identifier: MIT

//! Driver for the engines of Intel Gen12 integrated graphics: render,
//! video decode and video enhancement.
//!
//! Drives the engines directly, without GPU firmware, and offers user space
//! the part of i915's interface that Mesa's Intel drivers and this
//! project's decoder use: buffers, contexts and batch submission. Each
//! client gets its own GPU address space, in which only its own buffers
//! are mapped. There is no display support.

mod display;
mod driver;
mod engine;
mod file;
mod gem;
mod regs;
mod uc;
mod vm;

kernel::module_pci_driver! {
    type: driver::VdecPciDriver,
    name: "i915_vdec",
    authors: ["The i915-vdec authors"],
    description: "Render and video driver for Intel Gen12 graphics",
    license: "Dual MIT/GPL",
}

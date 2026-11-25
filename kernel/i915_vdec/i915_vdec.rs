// SPDX-License-Identifier: MIT

//! Video decode driver for Intel Gen12 integrated graphics.
//!
//! Drives the video engine directly, without GPU firmware, and offers user
//! space buffers, batch submission and completion. Each client gets its own
//! GPU address space, in which only its own buffers are mapped.

mod driver;
mod engine;
mod file;
mod gem;
mod regs;
mod vm;

kernel::module_pci_driver! {
    type: driver::VdecPciDriver,
    name: "i915_vdec",
    authors: ["The i915-vdec authors"],
    description: "Video decode driver for Intel Gen12 graphics",
    license: "Dual MIT/GPL",
}

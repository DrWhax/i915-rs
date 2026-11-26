// SPDX-License-Identifier: GPL-2.0

//! How much memory the machine has.
//!
//! C header: [`include/linux/mm.h`](srctree/include/linux/mm.h)

use crate::{
    bindings,
    page::PAGE_SIZE, //
};

/// Bytes of RAM the kernel manages. For drivers that must limit how much
/// memory they let user space pin.
pub fn total_ram() -> u64 {
    // SAFETY: no preconditions; reads a counter.
    (unsafe { bindings::totalram_pages() } as u64).saturating_mul(PAGE_SIZE as u64)
}

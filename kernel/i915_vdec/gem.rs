// SPDX-License-Identifier: MIT

//! Buffers: shmem-backed GEM objects. A client binds a buffer into its own
//! address space when it submits a batch that uses it, and loses the binding
//! when it closes its handle.

use kernel::{
    drm::gem::{
        self,
        shmem, //
    },
    prelude::*,
    sync::atomic::{
        ordering::Relaxed,
        Atomic, //
    }, //
};

use crate::driver::{
    VdecDevice,
    VdecDrmDriver, //
};

/// Pages of memory held for the GPU that the rest of the kernel can neither
/// reclaim nor charge to anyone: buffers whose memory is pinned (from the
/// first time a buffer is made reachable for the GPU until it is freed),
/// page tables and context images. The kernel's own defences against a
/// process that takes too much do not work on such memory, so the driver
/// keeps it within bounds itself.
static HELD: Atomic<i64> = Atomic::new(0);

/// The share of the machine's memory that may be held for the GPU.
fn limit() -> i64 {
    (kernel::meminfo::total_ram() / 2 / kernel::page::PAGE_SIZE as u64) as i64
}

/// Takes `pages` pages from the budget, before they are allocated or
/// pinned. `ENOMEM` if the budget does not have them.
pub(crate) fn take(pages: usize) -> Result {
    let pages = pages as i64;
    if HELD.fetch_add(pages, Relaxed) + pages > limit() {
        HELD.fetch_add(-pages, Relaxed);
        return Err(ENOMEM);
    }
    Ok(())
}

/// Gives pages back to the budget.
pub(crate) fn give(pages: usize) {
    HELD.fetch_add(-(pages as i64), Relaxed);
}

#[pin_data(PinnedDrop)]
pub(crate) struct BoData {
    /// The pages this buffer has taken from the budget; 0 until it is pinned.
    pinned: Atomic<i64>,
}

impl BoData {
    /// Counts a buffer of `pages` pages as pinned, before its memory is.
    /// `ENOMEM` if the budget does not have them.
    pub(crate) fn pin(&self, pages: usize) -> Result {
        if self.pinned.load(Relaxed) != 0 {
            return Ok(());
        }
        take(pages)?;
        // Two threads pinning the same buffer at once: one count is enough.
        if self.pinned.xchg(pages as i64, Relaxed) != 0 {
            give(pages);
        }
        Ok(())
    }
}

#[pinned_drop]
impl PinnedDrop for BoData {
    fn drop(self: Pin<&mut Self>) {
        give(self.pinned.load(Relaxed) as usize);
    }
}

impl gem::DriverObject for BoData {
    type Driver = VdecDrmDriver;
    type Args = ();

    fn new(_dev: &VdecDevice, _size: usize, _args: ()) -> impl PinInit<Self, Error> {
        try_pin_init!(Self { pinned: Atomic::new(0) })
    }

    /// The client closed a handle to the buffer: the GPU loses it in that
    /// client's address space. (Should the client hold another handle, the
    /// next batch that names the buffer binds it again.)
    fn close(obj: &Bo, file: &gem::DriverFile<Self>) {
        file.inner().unbind(obj);
    }
}

pub(crate) type Bo = shmem::Object<BoData>;

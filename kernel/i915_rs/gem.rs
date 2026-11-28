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

use crate::{
    driver::{
        I915RsDevice,
        I915RsDrmDriver, //
    },
    engine::NUM_ENGINES, //
};

/// Pages of memory held for the GPU that the rest of the kernel can neither
/// reclaim nor charge to anyone: buffers whose memory is pinned (from the
/// first time a buffer is made reachable for the GPU until it is freed),
/// page tables and context images. The kernel's own defences against a
/// process that takes too much do not work on such memory, so the driver
/// keeps it within bounds itself.
static HELD: Atomic<i64> = Atomic::new(0);

/// The share of the machine's memory that may be held for the GPU.
pub(crate) fn limit() -> i64 {
    (kernel::meminfo::total_ram() / 2 / kernel::page::PAGE_SIZE as u64) as i64
}

/// Currently pinned GPU pages.
pub(crate) fn held_pages() -> i64 {
    HELD.load(Relaxed).max(0)
}

/// True when pinned GPU memory exceeds 75% of the GPU budget (triggers
/// opportunistic purging of idle `I915_MADV_DONTNEED` buffers).
pub(crate) fn over_pressure() -> bool {
    held_pages() > (limit() * 3) / 4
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

pub(crate) const MADV_WILLNEED: u32 = 0;
pub(crate) const MADV_DONTNEED: u32 = 1;
pub(crate) const MADV_PURGED: u32 = 2;

#[pin_data(PinnedDrop)]
pub(crate) struct BoData {
    /// The pages this buffer has taken from the budget; 0 until it is pinned.
    pinned: Atomic<i64>,
    /// Per engine, the number of the last job that writes the buffer, and of
    /// the last that only reads it (see `schedule`).
    written: [Atomic<i64>; NUM_ENGINES],
    read: [Atomic<i64>; NUM_ENGINES],
    /// Non-zero for dumb scanout buffers created via `DRM_IOCTL_MODE_CREATE_DUMB`
    /// (must not be used for GPU command submission per DRM spec).
    dumb: Atomic<i64>,
    /// Legacy GEM tiling mode set via `DRM_I915_GEM_SET_TILING` (`0`=none,
    /// `1`=X-tiled, `2`=Y-tiled), used when legacy `ADDFB` omits format modifiers.
    tiling: Atomic<i64>,
    /// `MADV_WILLNEED`, `MADV_DONTNEED`, or `MADV_PURGED`.
    madv: Atomic<i64>,
}

impl BoData {
    pub(crate) fn mark_dumb(&self) {
        self.dumb.store(1, Relaxed);
    }

    pub(crate) fn is_dumb(&self) -> bool {
        self.dumb.load(Relaxed) != 0
    }

    pub(crate) fn set_tiling(&self, mode: u32) {
        self.tiling.store(mode as i64, Relaxed);
    }

    pub(crate) fn tiling(&self) -> u32 {
        self.tiling.load(Relaxed) as u32
    }

    pub(crate) fn madv(&self) -> u32 {
        self.madv.load(Relaxed) as u32
    }

    pub(crate) fn set_madv(&self, state: u32) {
        self.madv.store(state as i64, Relaxed);
    }

    pub(crate) fn is_purged(&self) -> bool {
        self.madv() == MADV_PURGED
    }

    /// Records that job `number` of engine `lane` uses the buffer, writing
    /// it if `write`, and raises `after` to the jobs on other engines that
    /// it therefore has to follow: a reader follows the writers, a writer
    /// follows everyone. (Jobs of one engine run in order anyway.) Called
    /// with the engines' lock held, which orders the calls.
    pub(crate) fn schedule(&self, lane: usize, number: u64, write: bool, after: &mut [u64; NUM_ENGINES]) {
        for other in 0..NUM_ENGINES {
            after[other] = after[other].max(self.written[other].load(Relaxed) as u64);
            if write {
                after[other] = after[other].max(self.read[other].load(Relaxed) as u64);
            }
        }
        let record = if write { &self.written[lane] } else { &self.read[lane] };
        record.store(number as i64, Relaxed);
    }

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

    /// Releases accounted pinned pages when a buffer is purged.
    pub(crate) fn unpin_accounting(&self) {
        let pages = self.pinned.xchg(0, Relaxed);
        if pages > 0 {
            give(pages as usize);
        }
    }
}

#[pinned_drop]
impl PinnedDrop for BoData {
    fn drop(self: Pin<&mut Self>) {
        give(self.pinned.load(Relaxed) as usize);
    }
}

impl gem::DriverObject for BoData {
    type Driver = I915RsDrmDriver;
    type Args = ();

    fn new(_dev: &I915RsDevice, _size: usize, _args: ()) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            pinned: Atomic::new(0),
            written: [Atomic::new(0), Atomic::new(0), Atomic::new(0), Atomic::new(0)],
            read: [Atomic::new(0), Atomic::new(0), Atomic::new(0), Atomic::new(0)],
            dumb: Atomic::new(0),
            tiling: Atomic::new(0),
            madv: Atomic::new(MADV_WILLNEED as i64),
        })
    }

    /// The client closed a handle to the buffer: the GPU loses it in that
    /// client's address space. (Should the client hold another handle, the
    /// next batch that names the buffer binds it again.)
    fn close(obj: &Bo, file: &gem::DriverFile<Self>) {
        file.inner().unbind(obj);
    }
}

pub(crate) type Bo = shmem::Object<BoData>;

// SPDX-License-Identifier: MIT

//! Buffers: shmem-backed GEM objects. A client binds a buffer into its own
//! address space when it submits a batch that uses it, and loses the binding
//! when it closes its handle.

use kernel::{
    drm::{
        gem::{
            self,
            shmem,
            BaseObject, //
        },
        kms, //
    },
    page::PAGE_SIZE,
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{
            ordering::{
                Acquire,
                Relaxed,
                Release, //
            },
            Atomic, //
        },
        Mutex, //
    }, //
};

use crate::driver::{
    I915RsDevice,
    I915RsDrmDriver, //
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

const MADV_WILLNEED: i64 = 0;
const MADV_DONTNEED: i64 = 1;
const MADV_PURGING: i64 = 2;
const MADV_PURGED: i64 = 3;

#[pin_data(PinnedDrop)]
pub(crate) struct BoData {
    /// The pages this buffer has taken from the budget; 0 until it is pinned.
    pinned: Atomic<i64>,
    /// Per engine, the number of the last job that writes the buffer, and of
    /// the last that only reads it (see `schedule`).
    written: [Atomic<i64>; 3],
    read: [Atomic<i64>; 3],
    /// Non-zero for dumb scanout buffers created via `DRM_IOCTL_MODE_CREATE_DUMB`
    /// (must not be used for GPU command submission per DRM spec).
    dumb: Atomic<i64>,
    /// Legacy GEM tiling mode set via `DRM_I915_GEM_SET_TILING` (`0`=none,
    /// `1`=X-tiled, `2`=Y-tiled), used when legacy `ADDFB` omits format modifiers.
    tiling: Atomic<i64>,
    /// Purge state machine (`0=WILLNEED, 1=DONTNEED, 2=PURGING, 3=PURGED`).
    madv: Atomic<i64>,
    /// Number of VM bindings or un-reaped retirements referencing this buffer's
    /// physical pages in a GPU PPGTT. Shrinker only purges when this is 0.
    gpu_refs: Atomic<i64>,
    /// Set when a userspace handle to this buffer is closed so `PurgePool` can
    /// drop its reference promptly.
    handle_closed: Atomic<i64>,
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

    pub(crate) fn inc_gpu_ref(&self) {
        self.gpu_refs.fetch_add(1, Acquire);
    }

    pub(crate) fn dec_gpu_ref(&self) {
        self.gpu_refs.fetch_add(-1, Release);
    }

    pub(crate) fn gpu_refs(&self) -> i64 {
        self.gpu_refs.load(Acquire)
    }

    pub(crate) fn is_purged(&self) -> bool {
        let m = self.madv.load(Acquire);
        m == MADV_PURGED || m == MADV_PURGING
    }

    /// Marks the buffer `MADV_DONTNEED`. Returns `true` if still resident (eligible
    /// for the shrinker), `false` if already purged.
    pub(crate) fn set_dontneed(&self) -> bool {
        loop {
            match self.madv.load(Acquire) {
                MADV_WILLNEED => {
                    if self.madv.cmpxchg(MADV_WILLNEED, MADV_DONTNEED, Release).is_ok() {
                        return true;
                    }
                }
                MADV_DONTNEED => return true,
                MADV_PURGING | MADV_PURGED => return false,
                _ => return false,
            }
        }
    }

    /// Marks the buffer `MADV_WILLNEED`. Returns `true` if backing pages are still
    /// retained, `false` if they were purged under memory pressure.
    pub(crate) fn set_willneed(&self) -> bool {
        loop {
            match self.madv.load(Acquire) {
                MADV_WILLNEED => return true,
                MADV_DONTNEED => {
                    if self.madv.cmpxchg(MADV_DONTNEED, MADV_WILLNEED, Acquire).is_ok() {
                        return true;
                    }
                }
                MADV_PURGING => {
                    // Shrinker is actively purging this buffer right now.
                    return false;
                }
                MADV_PURGED => return false,
                _ => return false,
            }
        }
    }

    fn try_begin_purge(&self) -> bool {
        self.madv.cmpxchg(MADV_DONTNEED, MADV_PURGING, Acquire).is_ok()
    }

    fn abort_purge(&self) {
        self.madv.store(MADV_DONTNEED, Release);
    }

    fn finish_purge(&self) {
        self.madv.store(MADV_PURGED, Release);
        let pinned = self.pinned.xchg(0, Relaxed);
        if pinned > 0 {
            give(pinned as usize);
        }
    }

    fn is_purge_candidate(&self) -> bool {
        !self.is_dumb()
            && self.madv.load(Acquire) == MADV_DONTNEED
            && self.gpu_refs() == 0
    }

    /// Records that job `number` of engine `lane` uses the buffer, writing
    /// it if `write`, and raises `after` to the jobs on other engines that
    /// it therefore has to follow: a reader follows the writers, a writer
    /// follows everyone. (Jobs of one engine run in order anyway.) Called
    /// with the engines' lock held, which orders the calls.
    pub(crate) fn schedule(&self, lane: usize, number: u64, write: bool, after: &mut [u64; 3]) {
        for other in 0..3 {
            after[other] = after[other].max(self.written[other].load(Relaxed) as u64);
            if write {
                after[other] = after[other].max(self.read[other].load(Relaxed) as u64);
            }
        }
        let record = if write { &self.written[lane] } else { &self.read[lane] };
        record.store(number as i64, Relaxed);
    }

    /// Counts a buffer of `pages` pages as pinned, before its memory is.
    /// `ENOMEM` if the budget does not have them, `EINVAL` if already purged.
    pub(crate) fn pin(&self, pages: usize) -> Result {
        if self.is_purged() {
            return Err(EINVAL);
        }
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

/// Bounded pool of `MADV_DONTNEED` buffers eligible for purging by the kernel MM shrinker.
pub(crate) struct PurgePool {
    entries: KVec<ARef<Bo>>,
}

const MAX_PURGE_POOL: usize = 512;

impl PurgePool {
    pub(crate) fn new() -> Self {
        Self { entries: KVec::new() }
    }

    pub(crate) fn push(&mut self, bo: ARef<Bo>) {
        // Prune stale entries (closed handles, restored to WILLNEED, or already purged).
        self.entries.retain(|b| {
            b.handle_closed.load(Relaxed) == 0 && b.madv.load(Relaxed) == MADV_DONTNEED
        });
        let key = core::ptr::from_ref(&*bo) as usize;
        if self.entries.iter().any(|b| core::ptr::from_ref(&**b) as usize == key) {
            return;
        }
        if self.entries.len() >= MAX_PURGE_POOL {
            let _ = self.entries.remove(0);
        }
        let _ = self.entries.push(bo, GFP_KERNEL);
    }

    pub(crate) fn remove(&mut self, bo: &Bo) {
        let key = core::ptr::from_ref(bo) as usize;
        self.entries.retain(|b| core::ptr::from_ref(&**b) as usize != key);
    }

    pub(crate) fn clear(&mut self) {
        self.entries.clear();
    }

    /// Shrinker `count_objects` callback (must never sleep or block).
    pub(crate) fn count(pool: &Mutex<Self>) -> core::ffi::c_ulong {
        let Some(guard) = pool.try_lock() else {
            return 0;
        };
        let mut pages: usize = 0;
        for bo in &guard.entries {
            if bo.handle_closed.load(Relaxed) != 0 || bo.is_purge_candidate() {
                pages = pages.saturating_add(bo.size() / PAGE_SIZE);
            }
        }
        pages as core::ffi::c_ulong
    }

    /// Shrinker `scan_objects` callback (non-blocking; drops closed handles and
    /// purges idle, unmapped, non-exported `MADV_DONTNEED` shmem buffers).
    pub(crate) fn scan(pool: &Mutex<Self>, nr_to_scan: core::ffi::c_ulong) -> core::ffi::c_ulong {
        let Some(mut guard) = pool.try_lock() else {
            return 0;
        };
        let target = (nr_to_scan as usize).max(1);
        let mut freed: usize = 0;
        let mut i = 0;
        while i < guard.entries.len() && freed < target {
            if guard.entries[i].handle_closed.load(Relaxed) != 0
                || guard.entries[i].madv.load(Acquire) != MADV_DONTNEED
            {
                if let Ok(dropped) = guard.entries.remove(i) {
                    if dropped.handle_closed.load(Relaxed) != 0 {
                        freed = freed.saturating_add(dropped.size() / PAGE_SIZE);
                    }
                    drop(dropped);
                }
                continue;
            }
            if !guard.entries[i].is_purge_candidate() {
                i += 1;
                continue;
            }
            if !guard.entries[i].try_begin_purge() {
                i += 1;
                continue;
            }
            // Re-check gpu_refs after transitioning to MADV_PURGING so a concurrent
            // `Vm::bind` cannot race with purge.
            if guard.entries[i].gpu_refs() != 0 {
                guard.entries[i].abort_purge();
                i += 1;
                continue;
            }
            // SAFETY: `gpu_refs() == 0` guarantees no PPGTT mapping or unflushed TLB
            // points to this buffer, and `drm_gem_shmem_try_purge` verifies idle/unpinned/non-exported.
            let pages = unsafe { kms::shmem_try_purge(guard.entries[i].as_raw()) };
            if pages > 0 {
                guard.entries[i].finish_purge();
                let _ = guard.entries.remove(i);
                freed = freed.saturating_add(pages);
            } else {
                guard.entries[i].abort_purge();
                i += 1;
            }
        }
        freed as core::ffi::c_ulong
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
            written: [Atomic::new(0), Atomic::new(0), Atomic::new(0)],
            read: [Atomic::new(0), Atomic::new(0), Atomic::new(0)],
            dumb: Atomic::new(0),
            tiling: Atomic::new(0),
            madv: Atomic::new(MADV_WILLNEED),
            gpu_refs: Atomic::new(0),
            handle_closed: Atomic::new(0),
        })
    }

    /// The client closed a handle to the buffer: the GPU loses it in that
    /// client's address space. (Should the client hold another handle, the
    /// next batch that names the buffer binds it again.)
    fn close(obj: &Bo, file: &gem::DriverFile<Self>) {
        obj.handle_closed.store(1, Relaxed);
        let _ = file.inner().unbind(obj);
    }
}

pub(crate) type Bo = shmem::Object<BoData>;

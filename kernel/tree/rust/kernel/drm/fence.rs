// SPDX-License-Identifier: GPL-2.0 OR MIT

//! Fences for a driver that completes jobs some time after accepting them:
//! one fence per job, signalled when the job is done, which user space
//! reaches through sync objects and through the buffers the job uses.
//!
//! C headers: [`include/linux/dma-fence.h`](srctree/include/linux/dma-fence.h),
//! [`include/linux/dma-resv.h`](srctree/include/linux/dma-resv.h)

use crate::{
    bindings,
    drm::gem::IntoGEMObject,
    error::to_result,
    prelude::*,
    time::Jiffies, //
};
use core::ptr::NonNull;

unsafe extern "C" fn name(_fence: *mut bindings::dma_fence) -> *const crate::ffi::c_char {
    c"rust-drm".as_char_ptr()
}

/// The operations of every [`Fence`]: names only. Without a `release`
/// callback the C side frees the fence with `kfree_rcu()`.
static OPS: bindings::dma_fence_ops = bindings::dma_fence_ops {
    get_driver_name: Some(name),
    get_timeline_name: Some(name),
    // SAFETY: every other field is an optional callback or a flag, for which
    // all-zeroes means "none".
    ..unsafe { core::mem::zeroed() }
};

/// True if `fence` was made by [`Fence::new`].
///
/// # Safety
///
/// `fence` must point to a live `struct dma_fence`.
pub(crate) unsafe fn made_here(fence: *mut bindings::dma_fence) -> bool {
    // SAFETY: the caller's promise; a fence's operations never change.
    core::ptr::eq(unsafe { (*fence).ops }, &OPS)
}

/// A reference to a fence made by [`Fence::new`].
///
/// # Invariants
///
/// The pointer is to a live `struct dma_fence` that was initialised with
/// [`OPS`], and this value owns one reference to it.
pub struct Fence(NonNull<bindings::dma_fence>);

// SAFETY: a `struct dma_fence` is made to be shared between threads; all that
// this type does with it goes through functions that do their own locking.
unsafe impl Send for Fence {}
// SAFETY: as above.
unsafe impl Sync for Fence {}

impl Fence {
    /// A number for a new sequence of fences (a "context"), unique in the system.
    pub fn new_context() -> u64 {
        // SAFETY: no preconditions.
        unsafe { bindings::dma_fence_context_alloc(1) }
    }

    /// Creates an unsignalled fence, number `seqno` of sequence `context`.
    /// Fences of one sequence must be signalled in the order of their numbers.
    pub fn new(context: u64, seqno: u64) -> Result<Self> {
        // SAFETY: all-zeroes is a valid (uninitialised) `struct dma_fence`.
        let fence = KBox::new(unsafe { core::mem::zeroed::<bindings::dma_fence>() }, GFP_KERNEL)?;
        let fence = KBox::into_raw(fence);
        // SAFETY: `fence` points to memory of the right size that we own. A
        // null lock makes the fence use the lock embedded in it. From here on
        // the fence is reference-counted, and freed by the C side with
        // `kfree_rcu()`, which matches the allocation `KBox` made.
        unsafe { bindings::dma_fence_init64(fence, &OPS, core::ptr::null_mut(), context, seqno) };
        // INVARIANT: initialised just now with `OPS`; the initial reference is ours.
        // SAFETY: `KBox::into_raw` never returns null.
        Ok(Self(unsafe { NonNull::new_unchecked(fence) }))
    }

    /// Marks the job this fence stands for as done, failed with `error` if given.
    /// To be called once per fence.
    pub fn signal(&self, error: Option<Error>) {
        // SAFETY: by the type invariant the fence is live. The error is set
        // before the fence is signalled, as the C side requires.
        unsafe {
            if let Some(error) = error {
                bindings::dma_fence_set_error(self.0.as_ptr(), error.to_errno());
            }
            bindings::dma_fence_signal(self.0.as_ptr());
        }
    }

    /// The sequence this fence belongs to.
    pub fn context(&self) -> u64 {
        // SAFETY: by the type invariant the fence is live; the field never changes.
        unsafe { (*self.0.as_ptr()).context }
    }

    pub(crate) fn as_raw(&self) -> *mut bindings::dma_fence {
        self.0.as_ptr()
    }
}

impl Clone for Fence {
    fn clone(&self) -> Self {
        // SAFETY: by the type invariant the fence is live; this takes the
        // reference the new value owns.
        unsafe { bindings::dma_fence_get(self.0.as_ptr()) };
        Self(self.0)
    }
}

impl Drop for Fence {
    fn drop(&mut self) {
        // SAFETY: gives up the reference this value owns.
        unsafe { bindings::dma_fence_put(self.0.as_ptr()) };
    }
}

fn resv<O: IntoGEMObject>(obj: &O) -> *mut bindings::dma_resv {
    // SAFETY: `as_raw` returns a valid `struct drm_gem_object`, whose `resv`
    // is set for as long as the object lives.
    unsafe { (*obj.as_raw()).resv }
}

/// Records that the job behind `fence` uses buffer `obj`, writing to it if
/// `write`: whoever waits for the buffer (in this driver, in another one it
/// was shared with, or in user space through a dma-buf) then waits for the job.
pub fn attach<O: IntoGEMObject>(obj: &O, fence: &Fence, write: bool) -> Result {
    let resv = resv(obj);
    let usage = if write { bindings::dma_resv_usage_DMA_RESV_USAGE_WRITE } else { bindings::dma_resv_usage_DMA_RESV_USAGE_READ };
    // SAFETY: `resv` is valid (see `resv`). Without an acquire context the
    // lock cannot fail. A slot is reserved before the fence is added, both
    // under the lock, as the C side requires; it takes its own reference.
    unsafe {
        bindings::dma_resv_lock(resv, core::ptr::null_mut());
        let reserved = to_result(bindings::dma_resv_reserve_fences(resv, 1));
        if reserved.is_ok() {
            bindings::dma_resv_add_fence(resv, fence.as_raw(), usage);
        }
        bindings::dma_resv_unlock(resv);
        reserved
    }
}

/// Waits until every job that uses `obj` is done, for at most `timeout`;
/// a signal interrupts the wait. `ETIME` if the time runs out.
pub fn wait<O: IntoGEMObject>(obj: &O, timeout: Jiffies) -> Result {
    // SAFETY: `resv` is valid (see `resv`); the function takes no lock of ours.
    let left = unsafe { bindings::dma_resv_wait_timeout(resv(obj), bindings::dma_resv_usage_DMA_RESV_USAGE_READ, true, timeout) };
    match left {
        0 => Err(ETIME),
        n if n < 0 => Err(Error::from_errno(n as i32)),
        _ => Ok(()),
    }
}

/// True while a job that uses `obj` is not done.
pub fn busy<O: IntoGEMObject>(obj: &O) -> bool {
    // SAFETY: `resv` is valid (see `resv`).
    !unsafe { bindings::dma_resv_test_signaled(resv(obj), bindings::dma_resv_usage_DMA_RESV_USAGE_READ) }
}

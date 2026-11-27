// SPDX-License-Identifier: GPL-2.0 OR MIT

//! DRM sync objects: handles by which user space names the fence of a job.
//!
//! C header: [`include/drm/drm_syncobj.h`](srctree/include/drm/drm_syncobj.h)

use crate::{
    bindings,
    drm::{
        self,
        fence::Fence, //
    },
    error::to_result,
    prelude::*,
    time::Jiffies, //
};

/// Marks the sync object `handle` of `file` as signalled, replacing whatever
/// fence it held: the work it stands for is complete.
pub fn signal<T: drm::file::DriverFile>(file: &drm::File<T>, handle: u32) -> Result {
    // SAFETY: `file` wraps a valid `struct drm_file`; a null result is handled.
    let syncobj = unsafe { bindings::drm_syncobj_find(file.as_raw().cast(), handle) };
    if syncobj.is_null() {
        return Err(ENOENT);
    }
    // SAFETY: the stub fence is a global, already signalled fence of which we
    // get our own reference; `syncobj` is the reference just looked up. The
    // sync object takes its own reference to the fence, so both of ours are
    // dropped again.
    unsafe {
        let fence = bindings::dma_fence_get_stub();
        bindings::drm_syncobj_replace_fence(syncobj, fence);
        bindings::dma_fence_put(fence);
        bindings::drm_syncobj_put(syncobj);
    }
    Ok(())
}

/// Waits until the fence held by sync object `handle` of `file` has
/// signalled, for at most `timeout`. A sync object without a fence has
/// nothing to wait for. `ETIME` if the fence did not signal in time.
pub fn wait<T: drm::file::DriverFile>(file: &drm::File<T>, handle: u32, timeout: Jiffies) -> Result {
    let mut fence = core::ptr::null_mut();
    // SAFETY: `file` wraps a valid `struct drm_file`; `fence` is a valid out pointer.
    let found = unsafe { bindings::drm_syncobj_find_fence(file.as_raw().cast(), handle, 0, 0, &mut fence) };
    if found == -(bindings::EINVAL as i32) {
        // Per the C side: the sync object exists but holds no fence.
        return Ok(());
    }
    to_result(found)?;
    let timeout = timeout.try_into().unwrap_or(isize::MAX);
    // SAFETY: on success `fence` is a valid fence of which we hold a
    // reference, dropped once the wait is over.
    let left = unsafe {
        let left = bindings::dma_fence_wait_timeout(fence, false, timeout);
        bindings::dma_fence_put(fence);
        left
    };
    match left {
        0 => Err(ETIME),
        n if n < 0 => Err(Error::from_errno(n as i32)),
        _ => Ok(()),
    }
}

/// Has the sync object `handle` of `file` stand for the job behind `fence`.
pub fn replace<T: drm::file::DriverFile>(file: &drm::File<T>, handle: u32, fence: &Fence) -> Result {
    // SAFETY: `file` wraps a valid `struct drm_file`; a null result is handled.
    let syncobj = unsafe { bindings::drm_syncobj_find(file.as_raw().cast(), handle) };
    if syncobj.is_null() {
        return Err(ENOENT);
    }
    // SAFETY: `syncobj` is the reference just looked up, dropped again; the
    // sync object takes its own reference to the fence.
    unsafe {
        bindings::drm_syncobj_replace_fence(syncobj, fence.as_raw());
        bindings::drm_syncobj_put(syncobj);
    }
    Ok(())
}

/// Like [`wait`], but returns at once if the fence belongs to sequence
/// `context`: for a driver that runs its jobs in the order it accepted them,
/// where a new job need not wait for its own earlier ones.
pub fn wait_unless<T: drm::file::DriverFile>(file: &drm::File<T>, handle: u32, context: u64, timeout: Jiffies) -> Result {
    let mut fence = core::ptr::null_mut();
    // SAFETY: `file` wraps a valid `struct drm_file`; `fence` is a valid out pointer.
    let found = unsafe { bindings::drm_syncobj_find_fence(file.as_raw().cast(), handle, 0, 0, &mut fence) };
    if found == -(bindings::EINVAL as i32) {
        return Ok(());
    }
    to_result(found)?;
    let timeout = timeout.try_into().unwrap_or(isize::MAX);
    // SAFETY: on success `fence` is a valid fence of which we hold a
    // reference, dropped once we are done with it.
    let left = unsafe {
        let left = if (*fence).context == context { 1 } else { bindings::dma_fence_wait_timeout(fence, true, timeout) };
        bindings::dma_fence_put(fence);
        left
    };
    match left {
        0 => Err(ETIME),
        n if n < 0 => Err(Error::from_errno(n as i32)),
        _ => Ok(()),
    }
}

/// The sequence and the number in it of the fence that sync object `handle`
/// of `file` holds, and whether it is a fence of [`drm::fence`] (made by a
/// Rust driver): for a driver to tell its own jobs from others'. `None` if
/// the sync object holds no fence.
pub fn fence_of<T: drm::file::DriverFile>(file: &drm::File<T>, handle: u32) -> Result<Option<(u64, u64, bool)>> {
    fence_of_point(file, handle, 0)
}

/// Like [`fence_of`], for timeline point `point` (`0` = binary sync object).
/// Returns `Ok(None)` when the sync object is empty (for `point == 0`) or the
/// requested point is already signalled. When `point > 0` refers to a single
/// un-signalled fence of this driver inside a `dma_fence_chain`, unwraps it so
/// the caller can order it purely on the GPU without blocking the CPU.
pub fn fence_of_point<T: drm::file::DriverFile>(
    file: &drm::File<T>,
    handle: u32,
    point: u64,
) -> Result<Option<(u64, u64, bool)>> {
    let mut fence = core::ptr::null_mut();
    // SAFETY: `file` wraps a valid `struct drm_file`; `fence` is a valid out pointer.
    let found = unsafe { bindings::drm_syncobj_find_fence(file.as_raw().cast(), handle, point, 0, &mut fence) };
    if found == -(bindings::EINVAL as i32) {
        return if point == 0 { Ok(None) } else { Err(EINVAL) };
    }
    to_result(found)?;
    // SAFETY: on success `fence` is a valid `dma_fence` reference that we release
    // with `dma_fence_put` before returning. Reading `flags`, `ops`, `context`,
    // `seqno`, and (for a `dma_fence_chain`) `chain.fence` / `chain.prev` is valid
    // while we hold a reference to `fence`.
    let id = unsafe {
        let signaled_bit = 1usize << bindings::dma_fence_flag_bits_DMA_FENCE_FLAG_SIGNALED_BIT;
        let res = if ((*fence).flags & signaled_bit) != 0 {
            None
        } else if drm::fence::made_here(fence) {
            Some(((*fence).context, (*fence).seqno, true))
        } else if (*fence).ops == core::ptr::addr_of!(bindings::dma_fence_chain_ops) {
            let chain = fence.cast::<bindings::dma_fence_chain>();
            let inner = (*chain).fence;
            let prev = (*chain).prev;
            let prev_done = prev.is_null() || ((*prev).flags & signaled_bit) != 0;
            if !inner.is_null() && prev_done && drm::fence::made_here(inner) {
                Some(((*inner).context, (*inner).seqno, true))
            } else {
                Some(((*fence).context, (*fence).seqno, false))
            }
        } else {
            Some(((*fence).context, (*fence).seqno, false))
        };
        bindings::dma_fence_put(fence);
        res
    };
    Ok(id)
}

/// Waits until timeline point `point` of sync object `handle` has signalled,
/// for at most `timeout`.
pub fn wait_point<T: drm::file::DriverFile>(
    file: &drm::File<T>,
    handle: u32,
    point: u64,
    timeout: Jiffies,
) -> Result {
    let mut fence = core::ptr::null_mut();
    // SAFETY: `file` wraps a valid `struct drm_file`; `fence` is a valid out pointer.
    let found = unsafe { bindings::drm_syncobj_find_fence(file.as_raw().cast(), handle, point, 0, &mut fence) };
    if found == -(bindings::EINVAL as i32) {
        return if point == 0 { Ok(()) } else { Err(EINVAL) };
    }
    to_result(found)?;
    let timeout = timeout.try_into().unwrap_or(isize::MAX);
    // SAFETY: on success `fence` is a valid fence of which we hold a
    // reference, dropped once the wait is over.
    let left = unsafe {
        let left = bindings::dma_fence_wait_timeout(fence, true, timeout);
        bindings::dma_fence_put(fence);
        left
    };
    match left {
        0 => Err(ETIME),
        n if n < 0 => Err(Error::from_errno(n as i32)),
        _ => Ok(()),
    }
}

/// Attaches `fence` to sync object `handle` at timeline `point` (or replaces
/// the binary fence when `point == 0`).
pub fn add_point<T: drm::file::DriverFile>(
    file: &drm::File<T>,
    handle: u32,
    point: u64,
    fence: &Fence,
) -> Result {
    if point == 0 {
        return replace(file, handle, fence);
    }
    let chain = KBox::new(bindings::dma_fence_chain::default(), GFP_KERNEL)?;
    // SAFETY: `file` wraps a valid `struct drm_file`; a null result is handled.
    let syncobj = unsafe { bindings::drm_syncobj_find(file.as_raw().cast(), handle) };
    if syncobj.is_null() {
        return Err(ENOENT);
    }
    let chain_raw = KBox::into_raw(chain);
    // SAFETY: `syncobj` is a valid reference just looked up; `chain_raw` was
    // allocated from `Kmalloc` (matching `kmalloc`/`kfree_rcu` used by
    // `dma_fence_chain`) and ownership transfers to `drm_syncobj_add_point`;
    // `drm_syncobj_add_point` takes its own reference on `fence.as_raw()`.
    unsafe {
        bindings::drm_syncobj_add_point(syncobj, chain_raw, fence.as_raw(), point);
        bindings::drm_syncobj_put(syncobj);
    }
    Ok(())
}

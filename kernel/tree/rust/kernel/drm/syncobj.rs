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
    let mut fence = core::ptr::null_mut();
    // SAFETY: `file` wraps a valid `struct drm_file`; `fence` is a valid out pointer.
    let found = unsafe { bindings::drm_syncobj_find_fence(file.as_raw().cast(), handle, 0, 0, &mut fence) };
    if found == -(bindings::EINVAL as i32) {
        // Per the C side: the sync object exists but holds no fence.
        return Ok(None);
    }
    to_result(found)?;
    // SAFETY: on success `fence` is a valid fence of which we hold a
    // reference, dropped once the two fields, which never change, are read.
    let id = unsafe {
        let id = ((*fence).context, (*fence).seqno, drm::fence::made_here(fence));
        bindings::dma_fence_put(fence);
        id
    };
    Ok(Some(id))
}

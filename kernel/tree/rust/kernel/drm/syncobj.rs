// SPDX-License-Identifier: GPL-2.0 OR MIT

//! DRM sync objects, to the extent a driver needs that has finished a job by
//! the time it reports on it: such a driver never creates fences of its own.
//!
//! C header: [`include/drm/drm_syncobj.h`](srctree/include/drm/drm_syncobj.h)

use crate::{
    bindings,
    drm,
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

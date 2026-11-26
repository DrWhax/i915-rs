// SPDX-License-Identifier: GPL-2.0 OR MIT

//! Huge pages for the memory of GEM objects.
//!
//! C header: [`include/drm/drm_gem.h`](srctree/include/drm/drm_gem.h)

use crate::{
    bindings,
    drm::{
        self,
        device::DeviceContext, //
    },
    error::to_result,
    prelude::*, //
};

/// Has the shmem-backed GEM objects created on `dev` from now on get their
/// memory from a tmpfs mount of the device's own, with huge pages as
/// `policy` says (a value of the tmpfs `huge=` option; `within_size` uses
/// them for objects that are large enough). Without this, objects get what
/// the system-wide setting for shared memory gives, usually small pages.
///
/// Worth it for a GPU whose page tables can map huge pages: it then needs
/// far fewer translations for large buffers.
pub fn use_huge_pages<T: drm::Driver, C: DeviceContext>(dev: &drm::Device<T, C>, policy: &CStr) -> Result {
    // SAFETY: `dev` wraps a valid `struct drm_device`; `policy` is a valid C
    // string, which the callee does not keep.
    to_result(unsafe { bindings::drm_gem_huge_mnt_create(dev.as_raw(), policy.as_char_ptr()) })
}

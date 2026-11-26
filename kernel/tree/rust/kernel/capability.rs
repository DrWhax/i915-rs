// SPDX-License-Identifier: GPL-2.0

//! What the calling task is privileged to do.
//!
//! C header: [`include/linux/capability.h`](srctree/include/linux/capability.h)

use crate::bindings;

/// True if the calling task may raise scheduling priorities (`CAP_SYS_NICE`).
/// For drivers whose own scheduling user space can ask to be favoured in.
pub fn sys_nice() -> bool {
    // SAFETY: no preconditions; to be called in process context, which is
    // where a driver decides about a caller's request.
    unsafe { bindings::capable(bindings::CAP_SYS_NICE as i32) }
}

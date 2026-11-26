//! Process confinement for decoding untrusted streams: Landlock removes all
//! filesystem and network access, seccomp limits system calls to what the
//! decoder needs. Enter it after the render node is open and before reading
//! any untrusted byte. There is no way back out.

use crate::drm::Device;
use landlock::{Access, AccessFs, AccessNet, Ruleset, RulesetAttr, RulesetStatus, Scope, ABI};
use seccompiler::{
    apply_filter, BpfProgram, SeccompAction, SeccompCmpArgLen::Dword, SeccompCmpOp, SeccompCondition as Cond,
    SeccompFilter, SeccompRule,
};
use std::collections::BTreeMap;
use std::io;

fn other(e: impl std::fmt::Display) -> io::Error {
    io::Error::other(e.to_string())
}

/// Closes descriptors inherited from the parent process, other than the
/// three standard ones. Call before opening anything.
pub fn close_inherited_descriptors() -> io::Result<()> {
    crate::sys::close_inherited_descriptors()
}

/// True if the process runs with root's user id.
pub fn running_as_root() -> bool {
    crate::sys::is_root()
}

/// Gives up root, if the process has it (the native driver needs root only to
/// take hold of the GPU). Call after the device is open; returns whether
/// privileges were dropped.
pub fn drop_privileges() -> io::Result<bool> {
    crate::sys::drop_root()
}

/// Confines the calling process (which must be single-threaded). Afterwards it
/// can read fd 0, write fds 1 and 2, use `dev`'s render node through the
/// driver's own ioctls, manage memory, and exit. Anything else kills it.
pub fn enter(dev: &Device) -> io::Result<()> {
    let abi = ABI::V6;
    let status = Ruleset::default()
        .handle_access(AccessFs::from_all(abi))
        .map_err(other)?
        .handle_access(AccessNet::from_all(abi))
        .map_err(other)?
        .scope(Scope::AbstractUnixSocket | Scope::Signal)
        .map_err(other)?
        .create()
        .map_err(other)?
        .restrict_self()
        .map_err(other)?;
    if status.ruleset != RulesetStatus::FullyEnforced {
        return Err(io::Error::new(io::ErrorKind::Unsupported, "kernel cannot fully enforce the Landlock policy"));
    }

    let policy = dev.sandbox_policy();
    let eq = |arg: u8, value: u64| Cond::new(arg, Dword, SeccompCmpOp::Eq, value);
    let rule = |conds: Vec<Cond>| SeccompRule::new(conds).map_err(other);
    let fd_is = |fds: &[u64]| -> io::Result<Vec<SeccompRule>> {
        fds.iter().map(|&fd| rule(vec![eq(0, fd).map_err(other)?])).collect()
    };
    let always = Vec::new;

    let mut rules: BTreeMap<i64, Vec<SeccompRule>> = BTreeMap::new();
    // The native driver sleeps on its interrupt descriptor while the GPU works.
    match dev.sandbox_wait_fd() {
        Some(wait_fd) => {
            rules.insert(libc::SYS_read, fd_is(&[0, wait_fd as u64])?);
            rules.insert(libc::SYS_poll, always());
        }
        None => {
            rules.insert(libc::SYS_read, fd_is(&[0])?);
        }
    }
    rules.insert(libc::SYS_write, fd_is(&[1, 2])?);
    // Without a rule the call is fatal: so it is for the native driver when
    // it maps the device directly.
    if let Some((drm_fd, requests)) = policy {
        rules.insert(
            libc::SYS_ioctl,
            requests
                .iter()
                .map(|&r| rule(vec![eq(0, drm_fd as u64).map_err(other)?, eq(1, r as u64).map_err(other)?]))
                .collect::<io::Result<_>>()?,
        );
    }
    // Rust's standard library checks a descriptor is open before closing it.
    rules.insert(libc::SYS_fcntl, vec![rule(vec![eq(1, libc::F_GETFD as u64).map_err(other)?])?]);
    // Memory: never executable. New mappings are either anonymous memory for
    // the allocator (not locked, not pre-faulted, no huge pages: nothing
    // that pins memory), or buffers of the DRM device.
    let masked = |arg: u8, mask: u64, value: u64| Cond::new(arg, Dword, SeccompCmpOp::MaskedEq(mask), value).map_err(other);
    let no_exec = || masked(2, libc::PROT_EXEC as u64, 0);
    let pinning = (libc::MAP_LOCKED | libc::MAP_POPULATE | libc::MAP_HUGETLB) as u64;
    let anonymous = libc::MAP_ANONYMOUS as u64;
    let mut mmap = vec![rule(vec![no_exec()?, masked(3, anonymous | pinning, anonymous)?])?];
    if let Some(buffers_fd) = dev.sandbox_mmap_fd() {
        // (Buffers may be mapped pre-faulted: that only brings in at once
        // the pages that reading or writing the buffer would bring in.)
        let locking = (libc::MAP_LOCKED | libc::MAP_HUGETLB) as u64;
        mmap.push(rule(vec![no_exec()?, eq(4, buffers_fd as u64).map_err(other)?, masked(3, locking, 0)?])?);
    }
    rules.insert(libc::SYS_mmap, mmap);
    // The allocator returns memory with these two; the other advice values
    // reach into kernel machinery a decoder has no business with.
    rules.insert(
        libc::SYS_madvise,
        [libc::MADV_DONTNEED, libc::MADV_FREE]
            .into_iter()
            .map(|advice| rule(vec![eq(2, advice as u64).map_err(other)?]))
            .collect::<io::Result<_>>()?,
    );
    // Plain waiting and waking only (the standard library's locks), whatever
    // the private and clock flags.
    let futex_flags = (libc::FUTEX_PRIVATE_FLAG | libc::FUTEX_CLOCK_REALTIME) as u32;
    rules.insert(
        libc::SYS_futex,
        [libc::FUTEX_WAIT, libc::FUTEX_WAKE, libc::FUTEX_WAIT_BITSET, libc::FUTEX_WAKE_BITSET]
            .into_iter()
            .map(|op| rule(vec![masked(1, !futex_flags as u64, op as u64)?]))
            .collect::<io::Result<_>>()?,
    );
    for call in [
        libc::SYS_munmap,
        libc::SYS_mremap,
        libc::SYS_brk,
        libc::SYS_close,
        libc::SYS_exit,
        libc::SYS_exit_group,
        libc::SYS_rt_sigreturn,
        libc::SYS_sigaltstack,
        // Polling the GPU for completion, and telling the time: usually
        // answered without a system call, but not with every clock source.
        libc::SYS_clock_nanosleep,
        libc::SYS_nanosleep,
        libc::SYS_clock_gettime,
        // Hash map seeds.
        libc::SYS_getrandom,
        // abort() after a panic or allocation failure.
        libc::SYS_rt_sigprocmask,
        libc::SYS_getpid,
        libc::SYS_gettid,
        libc::SYS_tgkill,
    ] {
        rules.insert(call, always());
    }

    let arch = std::env::consts::ARCH.try_into().map_err(other)?;
    let filter =
        SeccompFilter::new(rules, SeccompAction::KillProcess, SeccompAction::Allow, arch).map_err(other)?;
    let program: BpfProgram = filter.try_into().map_err(other)?;
    apply_filter(&program).map_err(other)
}

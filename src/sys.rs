//! Kernel boundary: i915 ioctls and mmap. The only module with `unsafe`.
//!
//! Every function here is safe to call: raw pointers handed to the kernel are
//! built inside this module from borrowed Rust values, never taken from callers.

use std::io;
use std::os::fd::{AsRawFd, BorrowedFd};

const DRM_IOCTL_BASE: u32 = 0x64; // 'd'
const DRM_COMMAND_BASE: u32 = 0x40;
const IOC_WRITE: u32 = 1;
const IOC_READ: u32 = 2;

const fn ioc(dir: u32, nr: u32, size: usize) -> u32 {
    (dir << 30) | ((size as u32) << 16) | (DRM_IOCTL_BASE << 8) | nr
}
const fn iow<T>(nr: u32) -> u32 {
    ioc(IOC_WRITE, nr, std::mem::size_of::<T>())
}
const fn iowr<T>(nr: u32) -> u32 {
    ioc(IOC_READ | IOC_WRITE, nr, std::mem::size_of::<T>())
}

pub const PARAM_CHIPSET_ID: i32 = 4;
pub const PARAM_HAS_BSD: i32 = 10;
pub const PARAM_HAS_EXEC_SOFTPIN: i32 = 37;

pub const EXEC_RENDER: u64 = 1;
pub const EXEC_BSD: u64 = 2;
pub const EXEC_VEBOX: u64 = 4;
pub const EXEC_OBJECT_WRITE: u64 = 1 << 2;
pub const EXEC_OBJECT_SUPPORTS_48B_ADDRESS: u64 = 1 << 3;
pub const EXEC_OBJECT_PINNED: u64 = 1 << 4;

const MMAP_OFFSET_WC: u64 = 1;
const MMAP_OFFSET_WB: u64 = 2;

#[repr(C)]
struct GemClose {
    handle: u32,
    pad: u32,
}
#[repr(C)]
struct GetParam {
    param: i32,
    value: *mut i32,
}
#[repr(C)]
struct GemCreate {
    size: u64,
    handle: u32,
    pad: u32,
}
#[repr(C)]
struct GemMmapOffset {
    handle: u32,
    pad: u32,
    offset: u64,
    flags: u64,
    extensions: u64,
}
#[repr(C)]
#[derive(Default)]
struct ExecObject2 {
    handle: u32,
    relocation_count: u32,
    relocs_ptr: u64,
    alignment: u64,
    offset: u64,
    flags: u64,
    rsvd1: u64,
    rsvd2: u64,
}
#[repr(C)]
#[derive(Default)]
struct ExecBuffer2 {
    buffers_ptr: u64,
    buffer_count: u32,
    batch_start_offset: u32,
    batch_len: u32,
    dr1: u32,
    dr4: u32,
    num_cliprects: u32,
    cliprects_ptr: u64,
    flags: u64,
    rsvd1: u64,
    rsvd2: u64,
}
#[repr(C)]
struct GemWait {
    bo_handle: u32,
    flags: u32,
    timeout_ns: i64,
}
#[repr(C)]
struct ContextCreate {
    ctx_id: u32,
    pad: u32,
}
#[repr(C)]
struct ContextDestroy {
    ctx_id: u32,
    pad: u32,
}

const _: () = assert!(std::mem::size_of::<ExecObject2>() == 56);
const _: () = assert!(std::mem::size_of::<ExecBuffer2>() == 64);
const _: () = assert!(std::mem::size_of::<GemMmapOffset>() == 32);

/// Every ioctl request this crate issues; the sandbox allows exactly these.
pub const IOCTL_REQUESTS: [u32; 8] = [
    iowr::<GetParam>(DRM_COMMAND_BASE + 0x06),
    iowr::<GemCreate>(DRM_COMMAND_BASE + 0x1b),
    iow::<GemClose>(0x09),
    iowr::<ContextCreate>(DRM_COMMAND_BASE + 0x2d),
    iow::<ContextDestroy>(DRM_COMMAND_BASE + 0x2e),
    iowr::<GemWait>(DRM_COMMAND_BASE + 0x2c),
    iow::<ExecBuffer2>(DRM_COMMAND_BASE + 0x29),
    iowr::<GemMmapOffset>(DRM_COMMAND_BASE + 0x24),
];

// The i915-vdec kernel driver (kernel/i915_vdec_drm.h).
#[repr(C)]
struct VdecGetparam {
    param: u64,
    value: u64,
}
#[repr(C)]
struct VdecGemCreate {
    size: u64,
    handle: u32,
    pad: u32,
    gpu_addr: u64,
    mmap_offset: u64,
}
#[repr(C)]
struct VdecExec {
    handle: u32,
    batch_len: u32,
    timeout_ms: u32,
    engine: u32,
}
/// struct drm_version, with the pointers as the kernel sees them.
#[repr(C)]
struct DrmVersion {
    major: i32,
    minor: i32,
    patchlevel: i32,
    name_len: usize,
    name: *mut u8,
    date_len: usize,
    date: *mut u8,
    desc_len: usize,
    desc: *mut u8,
}

pub const VDEC_PARAM_CHIPSET_ID: u64 = 0;
pub const VDEC_PARAM_SELF_CHECK: u64 = 2;

/// Every ioctl request issued to the i915-vdec kernel driver.
pub const VDEC_IOCTL_REQUESTS: [u32; 4] = [
    iowr::<VdecGetparam>(DRM_COMMAND_BASE),
    iowr::<VdecGemCreate>(DRM_COMMAND_BASE + 1),
    iow::<VdecExec>(DRM_COMMAND_BASE + 2),
    iow::<GemClose>(0x09),
];

/// Name of the kernel driver behind a DRM device, for example `i915`.
pub fn driver_name(fd: BorrowedFd) -> io::Result<String> {
    let mut name = [0u8; 64];
    let mut arg = DrmVersion {
        major: 0,
        minor: 0,
        patchlevel: 0,
        name_len: name.len(),
        name: name.as_mut_ptr(),
        date_len: 0,
        date: std::ptr::null_mut(),
        desc_len: 0,
        desc: std::ptr::null_mut(),
    };
    // The kernel writes at most `name_len` bytes to `name`, which is a live
    // buffer of that length; the other strings are not asked for.
    ioctl(fd, iowr::<DrmVersion>(0x00), &mut arg)?;
    let len = arg.name_len.min(name.len());
    Ok(String::from_utf8_lossy(&name[..len]).into_owned())
}

/// struct drm_mode_create_dumb.
#[repr(C)]
struct CreateDumb {
    height: u32,
    width: u32,
    bpp: u32,
    flags: u32,
    handle: u32,
    pitch: u32,
    size: u64,
}

/// Creates a "dumb" buffer through the DRM core and returns its handle. For
/// tests: such a buffer is not one of the driver's own objects.
pub fn dumb_create(fd: BorrowedFd, width: u32, height: u32) -> io::Result<u32> {
    let mut arg = CreateDumb { height, width, bpp: 32, flags: 0, handle: 0, pitch: 0, size: 0 };
    ioctl(fd, iowr::<CreateDumb>(0xb2), &mut arg)?;
    Ok(arg.handle)
}

pub fn vdec_getparam(fd: BorrowedFd, param: u64) -> io::Result<u64> {
    let mut arg = VdecGetparam { param, value: 0 };
    ioctl(fd, VDEC_IOCTL_REQUESTS[0], &mut arg)?;
    Ok(arg.value)
}

/// Creates a buffer; returns its handle, its GPU address and the offset to
/// map it at.
pub fn vdec_gem_create(fd: BorrowedFd, size: u64) -> io::Result<(u32, u64, u64)> {
    let mut arg = VdecGemCreate { size, handle: 0, pad: 0, gpu_addr: 0, mmap_offset: 0 };
    ioctl(fd, VDEC_IOCTL_REQUESTS[1], &mut arg)?;
    Ok((arg.handle, arg.gpu_addr, arg.mmap_offset))
}

/// Runs a batch and waits for it; `TimedOut` if the GPU did not finish.
/// `engine`: 0 for video decode, 1 for video enhancement.
pub fn vdec_exec(fd: BorrowedFd, handle: u32, batch_len: u32, timeout_ms: u32, engine: u32) -> io::Result<()> {
    let mut arg = VdecExec { handle, batch_len, timeout_ms, engine };
    ioctl(fd, VDEC_IOCTL_REQUESTS[2], &mut arg)
}

fn ioctl<T>(fd: BorrowedFd, request: u32, arg: &mut T) -> io::Result<()> {
    loop {
        // SAFETY: `arg` is a live, exclusively borrowed `#[repr(C)]` struct whose
        // size is encoded in `request`; the kernel reads/writes at most that much.
        let r = unsafe { libc::ioctl(fd.as_raw_fd(), request as _, arg as *mut T) };
        if r == 0 {
            return Ok(());
        }
        let e = io::Error::last_os_error();
        match e.raw_os_error() {
            Some(libc::EINTR) | Some(libc::EAGAIN) => continue,
            _ => return Err(e),
        }
    }
}

pub fn getparam(fd: BorrowedFd, param: i32) -> io::Result<i32> {
    let mut value = 0i32;
    let mut arg = GetParam { param, value: &mut value };
    ioctl(fd, iowr::<GetParam>(DRM_COMMAND_BASE + 0x06), &mut arg)?;
    Ok(value)
}

pub fn gem_create(fd: BorrowedFd, size: u64) -> io::Result<u32> {
    let mut arg = GemCreate { size, handle: 0, pad: 0 };
    ioctl(fd, iowr::<GemCreate>(DRM_COMMAND_BASE + 0x1b), &mut arg)?;
    Ok(arg.handle)
}

pub fn gem_close(fd: BorrowedFd, handle: u32) -> io::Result<()> {
    let mut arg = GemClose { handle, pad: 0 };
    ioctl(fd, iow::<GemClose>(0x09), &mut arg)
}

/// struct drm_prime_handle.
#[repr(C)]
struct PrimeHandle {
    handle: u32,
    flags: u32,
    fd: i32,
}

/// Exports a buffer as a dma-buf, which other devices and processes can
/// import and map. The descriptor is the caller's.
pub fn prime_handle_to_fd(fd: BorrowedFd, handle: u32) -> io::Result<std::os::fd::OwnedFd> {
    let mut arg = PrimeHandle { handle, flags: (libc::O_CLOEXEC | libc::O_RDWR) as u32, fd: -1 };
    ioctl(fd, iowr::<PrimeHandle>(0x2d), &mut arg)?;
    if arg.fd < 0 {
        return Err(io::Error::other("no descriptor returned"));
    }
    // SAFETY: the kernel just created this descriptor for us; nothing else owns it.
    Ok(unsafe { <std::os::fd::OwnedFd as std::os::fd::FromRawFd>::from_raw_fd(arg.fd) })
}

pub fn context_create(fd: BorrowedFd) -> io::Result<u32> {
    let mut arg = ContextCreate { ctx_id: 0, pad: 0 };
    ioctl(fd, iowr::<ContextCreate>(DRM_COMMAND_BASE + 0x2d), &mut arg)?;
    Ok(arg.ctx_id)
}

pub fn context_destroy(fd: BorrowedFd, ctx_id: u32) -> io::Result<()> {
    let mut arg = ContextDestroy { ctx_id, pad: 0 };
    ioctl(fd, iow::<ContextDestroy>(DRM_COMMAND_BASE + 0x2e), &mut arg)
}

/// Waits for all GPU work on `handle`. `Ok(false)` means the timeout expired.
pub fn gem_wait(fd: BorrowedFd, handle: u32, timeout_ns: i64) -> io::Result<bool> {
    let mut arg = GemWait { bo_handle: handle, flags: 0, timeout_ns };
    match ioctl(fd, iowr::<GemWait>(DRM_COMMAND_BASE + 0x2c), &mut arg) {
        Ok(()) => Ok(true),
        Err(e) if e.raw_os_error() == Some(libc::ETIME) => Ok(false),
        Err(e) => Err(e),
    }
}

/// One buffer in an execbuffer call, soft-pinned at `gpu_addr`.
pub struct ExecObject {
    pub handle: u32,
    pub gpu_addr: u64,
    pub write: bool,
}

/// Submits `objects` (batch buffer last) to the engine selected by `engine_flags`.
pub fn execbuffer2(
    fd: BorrowedFd,
    ctx_id: u32,
    engine_flags: u64,
    objects: &[ExecObject],
    batch_len: u32,
) -> io::Result<()> {
    let mut raw: Vec<ExecObject2> = objects
        .iter()
        .map(|o| ExecObject2 {
            handle: o.handle,
            offset: o.gpu_addr,
            flags: EXEC_OBJECT_PINNED
                | EXEC_OBJECT_SUPPORTS_48B_ADDRESS
                | if o.write { EXEC_OBJECT_WRITE } else { 0 },
            ..Default::default()
        })
        .collect();
    let mut arg = ExecBuffer2 {
        buffers_ptr: raw.as_mut_ptr() as u64,
        buffer_count: raw.len() as u32,
        batch_len,
        flags: engine_flags,
        rsvd1: ctx_id as u64,
        ..Default::default()
    };
    // `raw` outlives the call; the kernel reads `buffer_count` entries from it.
    ioctl(fd, iow::<ExecBuffer2>(DRM_COMMAND_BASE + 0x29), &mut arg)
}

/// A CPU mapping of a GEM buffer. The GPU may write the same memory, so access
/// is by bounds-checked copies only; no references into the mapping are handed out.
pub struct Mapping {
    ptr: *mut u8,
    len: usize,
}

// SAFETY: the mapping is plain shared memory, accessed only through copies.
unsafe impl Send for Mapping {}

impl Mapping {
    pub fn new(fd: BorrowedFd, handle: u32, len: usize) -> io::Result<Self> {
        // A cached (write-back) mapping reads far faster than write-combining
        // and is coherent with the GPU where they share a last-level cache;
        // the kernel refuses it elsewhere, and we fall back.
        let mut arg = GemMmapOffset { handle, pad: 0, offset: 0, flags: MMAP_OFFSET_WB, extensions: 0 };
        if ioctl(fd, iowr::<GemMmapOffset>(DRM_COMMAND_BASE + 0x24), &mut arg).is_err() {
            arg = GemMmapOffset { handle, pad: 0, offset: 0, flags: MMAP_OFFSET_WC, extensions: 0 };
            ioctl(fd, iowr::<GemMmapOffset>(DRM_COMMAND_BASE + 0x24), &mut arg)?;
        }
        Self::at_offset(fd, arg.offset, len)
    }

    /// Maps `len` bytes of the device at `offset`, as a buffer's ioctl gave it.
    pub fn at_offset(fd: BorrowedFd, offset: u64, len: usize) -> io::Result<Self> {
        // SAFETY: a fresh shared mapping at a kernel-chosen address; aliases nothing.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd.as_raw_fd(),
                offset as libc::off_t,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        Ok(Self { ptr: ptr.cast(), len })
    }

    fn check(&self, offset: usize, n: usize) -> io::Result<()> {
        match offset.checked_add(n) {
            Some(end) if end <= self.len => Ok(()),
            _ => Err(io::Error::new(io::ErrorKind::InvalidInput, "access outside buffer")),
        }
    }

    pub fn write(&mut self, offset: usize, data: &[u8]) -> io::Result<()> {
        self.check(offset, data.len())?;
        // SAFETY: range checked against the mapping; `data` cannot overlap it.
        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), self.ptr.add(offset), data.len()) };
        Ok(())
    }

    pub fn read(&self, offset: usize, out: &mut [u8]) -> io::Result<()> {
        self.check(offset, out.len())?;
        // SAFETY: range checked against the mapping; `out` cannot overlap it.
        unsafe { std::ptr::copy_nonoverlapping(self.ptr.add(offset), out.as_mut_ptr(), out.len()) };
        Ok(())
    }
}

impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: `ptr`/`len` are exactly what mmap returned; unmapped once.
        unsafe { libc::munmap(self.ptr.cast(), self.len) };
    }
}

/// If running as root, switches for good to the unprivileged user and group
/// `nobody` (65534) with no supplementary groups. Returns whether it did.
/// Open files and mappings stay usable.
#[cfg(feature = "sandbox")]
pub fn drop_root() -> io::Result<bool> {
    const NOBODY: libc::uid_t = 65534;
    // SAFETY: plain system calls with value arguments; the null pointer is
    // paired with a count of zero.
    unsafe {
        if libc::geteuid() != 0 {
            return Ok(false);
        }
        if libc::setgroups(0, std::ptr::null()) != 0
            || libc::setresgid(NOBODY, NOBODY, NOBODY) != 0
            || libc::setresuid(NOBODY, NOBODY, NOBODY) != 0
        {
            return Err(io::Error::last_os_error());
        }
        // Must not be able to get root back, and must hold no id but the new one.
        if libc::setuid(0) == 0 || libc::geteuid() == 0 {
            return Err(io::Error::other("still root after dropping privileges"));
        }
        let (mut real, mut effective, mut saved) = (0, 0, 0);
        let (mut real_group, mut effective_group, mut saved_group) = (0, 0, 0);
        // SAFETY (for the two calls): each pointer is to a live local of the type asked for.
        if libc::getresuid(&mut real, &mut effective, &mut saved) != 0
            || libc::getresgid(&mut real_group, &mut effective_group, &mut saved_group) != 0
            || [real, effective, saved, real_group, effective_group, saved_group] != [NOBODY; 6]
        {
            return Err(io::Error::other("privileges were not dropped completely"));
        }
    }
    Ok(true)
}

/// True if the effective user is root.
#[cfg(feature = "sandbox")]
pub fn is_root() -> bool {
    // SAFETY: geteuid has no preconditions.
    unsafe { libc::geteuid() == 0 }
}

/// Closes every descriptor other than standard input, output and error.
/// Call first thing: a descriptor inherited from whoever started us has no
/// business inside a sandbox, where it could still be mapped or closed.
#[cfg(feature = "sandbox")]
pub fn close_inherited_descriptors() -> io::Result<()> {
    // SAFETY: takes plain values; closing descriptors this process has not
    // opened itself cannot invalidate anything Rust code relies on, as long
    // as it happens before anything else is opened.
    if unsafe { libc::close_range(3, libc::c_uint::MAX, 0) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

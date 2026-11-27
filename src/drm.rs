//! Safe device layer: device, buffer objects, context, submission.
//!
//! Two backends sit behind it. Given a DRM render node, buffers and
//! submission go through the i915 kernel driver. Given a PCI device's sysfs
//! directory, the native driver in [`crate::native`] owns the GPU itself.

use crate::native::gpu::Gpu;
use crate::surface::Band;
use crate::sys;
use std::cell::{Cell, RefCell};
use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsFd;
use std::path::Path;
use std::rc::Rc;
use std::sync::Arc;
use std::time::Duration;

const PAGE: u64 = 4096;
/// First GPU virtual address handed out (i915 backend). Address 0 is never used.
/// How long the CPU waits for the GPU to be done with a buffer it wants.
const SETTLE_TIMEOUT_NS: i64 = 5_000_000_000;
const VA_START: u64 = 0x0010_0000;
/// End of the GPU addresses buffers are placed at (the lower half of 48 bits).
const VA_END: u64 = 1 << 47;

/// Most idle buffer memory kept for reuse.
const POOL_LIMIT: u64 = 512 << 20;
/// Pinned memory the native driver reserves unless `VDEC_ARENA_MB` says otherwise.
const DEFAULT_ARENA: usize = 512 << 20;
const NATIVE_TIMEOUT: Duration = Duration::from_secs(5);

/// Where a buffer's memory lives.
enum Storage {
    /// A GEM object, with its CPU mapping once made (kept for the buffer's
    /// life: mapping afresh costs a page fault per page touched).
    I915 { handle: u32, mapping: RefCell<Option<sys::Mapping>> },
    /// An extent of the native driver's arena.
    Native { offset: usize },
}

/// An idle buffer waiting to be handed out again.
struct Idle {
    size: u64,
    gpu_addr: u64,
    storage: Storage,
    /// See `Bo::used` and `Bo::written`.
    used: [u64; 3],
    written: [u64; 3],
}

enum Backend {
    /// A kernel driver that speaks the i915 interface: i915 itself, or this
    /// project's own i915-vdec (`own`).
    I915 { file: Arc<File>, next_va: Cell<u64>, own: bool },
    Native(Box<RefCell<Gpu>>),
}

struct Inner {
    backend: Backend,
    /// Released buffers, reused by size. This keeps kernel objects, memory
    /// and GPU address space bounded however long a stream is.
    pool: RefCell<Vec<Idle>>,
    pooled_bytes: Cell<u64>,
    reuse: Cell<bool>,
    /// Per engine: how many batches were submitted without waiting for
    /// them, and up to which of them they are known to be done. (An engine
    /// runs its batches in order.)
    submitted: Cell<[u64; 3]>,
    completed: Cell<[u64; 3]>,
    /// The batches not known to be done: engine, number, and the handle of
    /// the buffer the batch is in, by which the kernel can be asked to wait
    /// for just that batch. (A buffer is not destroyed while a batch uses
    /// it, so the handle is good.)
    flying: RefCell<Vec<(usize, u64, u32)>>,
}

impl Inner {
    /// Whether the kernel has a batch queued or running that uses the
    /// buffer. (True if it cannot be asked.)
    fn busy(&self, storage: &Storage) -> bool {
        match (&self.backend, storage) {
            (Backend::I915 { file, .. }, Storage::I915 { handle, .. }) => sys::gem_busy(file.as_fd(), *handle).unwrap_or(true),
            _ => false,
        }
    }

    /// Notes that an engine is done with its batches up to `number`.
    fn note_completed(&self, engine: usize, number: u64) {
        let mut completed = self.completed.get();
        if number > completed[engine] {
            completed[engine] = number;
            self.completed.set(completed);
            self.flying.borrow_mut().retain(|&(e, n, _)| e != engine || n > number);
        }
    }

    /// Waits for one batch to be done; false if it is not within the time
    /// allowed.
    fn wait_batch(&self, engine: usize, number: u64) -> io::Result<bool> {
        if number <= self.completed.get()[engine] {
            return Ok(true);
        }
        let handle = self.flying.borrow().iter().find(|&&(e, n, _)| e == engine && n == number).map(|f| f.2);
        if let (Backend::I915 { file, .. }, Some(handle)) = (&self.backend, handle) {
            if !sys::gem_wait(file.as_fd(), handle, SETTLE_TIMEOUT_NS)? {
                return Ok(false);
            }
        }
        self.note_completed(engine, number);
        Ok(true)
    }

    /// Gives a buffer's memory back for good.
    fn destroy(&self, size: u64, storage: Storage) {
        match (&self.backend, storage) {
            (Backend::I915 { file, .. }, Storage::I915 { handle, .. }) => {
                let _ = sys::gem_close(file.as_fd(), handle);
            }
            (Backend::Native(gpu), Storage::Native { offset }) => gpu.borrow_mut().release(offset, size as usize),
            _ => unreachable!("buffer from another backend"),
        }
    }
}

/// An open GPU.
#[derive(Clone)]
pub struct Device(Rc<Inner>);

impl Device {
    /// Opens a DRM render node (for example `/dev/dri/renderD128`), or takes
    /// over a PCI GPU given its sysfs directory (for example
    /// `/sys/bus/pci/devices/0000:00:02.0`) with the native driver. The
    /// latter needs root, no kernel driver bound to the device, and huge
    /// pages reserved.
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        let path = path.as_ref();
        let backend = if path.starts_with("/sys/") {
            let arena =
                std::env::var("VDEC_ARENA_MB").ok().and_then(|v| v.parse::<usize>().ok()).map_or(DEFAULT_ARENA, |mb| mb << 20);
            let sysfs =
                path.to_str().ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "device path is not UTF-8"))?;
            Backend::Native(Box::new(RefCell::new(Gpu::open(sysfs, arena)?)))
        } else {
            let file = OpenOptions::new().read(true).write(true).open(path)?;
            for (param, what) in [(sys::PARAM_HAS_BSD, "video engine"), (sys::PARAM_HAS_EXEC_SOFTPIN, "softpin")] {
                if sys::getparam(file.as_fd(), param)? == 0 {
                    return Err(io::Error::new(io::ErrorKind::Unsupported, format!("device has no {what}")));
                }
            }
            // Only this project's driver knows the self-check parameter.
            let own = sys::getparam(file.as_fd(), sys::PARAM_SELF_CHECK).is_ok();
            Backend::I915 { file: Arc::new(file), next_va: Cell::new(VA_START), own }
        };
        Ok(Self::with(backend))
    }

    fn with(backend: Backend) -> Self {
        Device(Rc::new(Inner {
            backend,
            pool: RefCell::new(Vec::new()),
            pooled_bytes: Cell::new(0),
            reuse: Cell::new(true),
            submitted: Cell::new([0; 3]),
            completed: Cell::new([0; 3]),
            flying: RefCell::new(Vec::new()),
        }))
    }

    /// True if the native driver owns the GPU (no kernel GPU driver involved).
    pub fn is_native(&self) -> bool {
        matches!(self.0.backend, Backend::Native(_))
    }

    /// The file descriptor ioctls are issued on and the requests used, for
    /// building a sandbox policy. The native driver issues none when it maps
    /// the device directly, and one (to grow its IOMMU mapping) over VFIO.
    pub fn sandbox_policy(&self) -> Option<(std::os::fd::RawFd, &'static [u32])> {
        use std::os::fd::AsRawFd;
        match &self.0.backend {
            Backend::I915 { file, .. } => Some((file.as_raw_fd(), &sys::IOCTL_REQUESTS)),
            Backend::Native(gpu) => gpu.borrow().sandbox_ioctl(),
        }
    }

    /// The descriptor buffers are mapped from after start-up, for building a
    /// sandbox policy: the DRM device. The native driver maps nothing later.
    pub fn sandbox_mmap_fd(&self) -> Option<std::os::fd::RawFd> {
        use std::os::fd::AsRawFd;
        match &self.0.backend {
            Backend::I915 { file, .. } => Some(file.as_raw_fd()),
            Backend::Native(_) => None,
        }
    }

    /// Does now whatever the driver would later need privileges for. Call
    /// before giving up root: over VFIO, an unprivileged process may pin only
    /// little memory, so the whole arena is made reachable for the GPU here
    /// instead of step by step.
    pub fn prepare_to_drop_privileges(&self) -> io::Result<()> {
        match &self.0.backend {
            Backend::Native(gpu) => gpu.borrow_mut().map_whole_arena(),
            _ => Ok(()),
        }
    }

    /// A descriptor the driver sleeps on (with `poll`) and reads while waiting
    /// for the GPU, for building a sandbox policy.
    pub fn sandbox_wait_fd(&self) -> Option<std::os::fd::RawFd> {
        match &self.0.backend {
            Backend::I915 { .. } => None,
            Backend::Native(gpu) => gpu.borrow().wait_fd(),
        }
    }

    /// PCI device ID of the GPU (not available from the native driver).
    pub fn chipset_id(&self) -> io::Result<u32> {
        match &self.0.backend {
            Backend::I915 { file, .. } => Ok(sys::getparam(file.as_fd(), sys::PARAM_CHIPSET_ID)? as u32),
            Backend::Native(_) => Err(io::Error::new(io::ErrorKind::Unsupported, "not available on the native driver")),
        }
    }

    /// Checks that the GPU has not altered anything outside the buffers it
    /// was given: page tables, engine registers, completion marker. The
    /// native driver checks itself (see [`Gpu::self_check`]); the i915-vdec
    /// kernel driver is asked to. `Unsupported` through i915.
    pub fn self_check(&self) -> io::Result<()> {
        match &self.0.backend {
            Backend::Native(gpu) => gpu.borrow().self_check(),
            Backend::I915 { file, own: true, .. } => sys::getparam(file.as_fd(), sys::PARAM_SELF_CHECK).map(|_| ()),
            Backend::I915 { .. } => Err(io::Error::new(io::ErrorKind::Unsupported, "i915 offers no self-check")),
        }
    }

    /// For tests of the i915-vdec kernel driver: asks the DRM core for a
    /// buffer that is not one of the driver's own and tries to run it as a
    /// batch. Returns the two results (creation, execution).
    #[doc(hidden)]
    pub fn exec_foreign_buffer(&self) -> io::Result<io::Result<()>> {
        let Backend::I915 { file, own: true, .. } = &self.0.backend else {
            return Err(io::Error::new(io::ErrorKind::Unsupported, "not the i915-vdec driver"));
        };
        let handle = sys::dumb_create(file.as_fd(), 64, 64)?;
        let object = sys::ExecObject { handle, gpu_addr: VA_START, write: false };
        let ran = sys::execbuffer2(file.as_fd(), 0, sys::EXEC_BSD, &[object], 8);
        let _ = sys::gem_close(file.as_fd(), handle);
        Ok(ran)
    }

    /// True when the kernel driver reports that HuC firmware is loaded and
    /// authenticated (required for hardware bitrate control).
    pub fn huc_status(&self) -> bool {
        match &self.0.backend {
            Backend::I915 { file, .. } => sys::getparam(file.as_fd(), sys::PARAM_HUC_STATUS).unwrap_or(0) == 1,
            Backend::Native(_) => false,
        }
    }

    /// True through i915, which shares the GPU and does its own hang
    /// recovery and confinement; false when this project's own driver
    /// (native or i915-vdec) is in charge.
    pub fn is_i915(&self) -> bool {
        matches!(self.0.backend, Backend::I915 { own: false, .. })
    }

    /// GPU address of the first buffer a client can have (not through i915).
    pub fn first_address(&self) -> Option<u64> {
        match &self.0.backend {
            Backend::I915 { own: false, .. } => None,
            Backend::I915 { own: true, .. } => Some(VA_START),
            Backend::Native(_) => Some(crate::native::gpu::VA_BASE),
        }
    }

    /// Native driver over VFIO only: has the GPU try to write outside the
    /// memory mapped for it and checks that the IOMMU stops it. See
    /// [`Gpu::iommu_check`]. `Unsupported` when there is no IOMMU to test.
    pub fn native_iommu_check(&self) -> io::Result<()> {
        match &self.0.backend {
            Backend::Native(gpu) => gpu.borrow_mut().iommu_check(),
            _ => Err(io::Error::new(io::ErrorKind::Unsupported, "not the native driver")),
        }
    }

    /// Stops recycling released buffers. Called when the GPU failed to finish a
    /// batch, since it may then still be using buffers we think are idle.
    pub fn stop_reuse(&self) {
        // The native and i915-vdec drivers reset the engine on a hang, so nothing is in use.
        if self.is_i915() {
            self.0.reuse.set(false);
        }
    }

    /// Gives the memory of every released buffer back now, instead of
    /// keeping it for reuse.
    pub fn release_idle(&self) {
        self.drain_pool();
    }

    /// Frees every idle pooled buffer.
    fn drain_pool(&self) {
        let idle = std::mem::take(&mut *self.0.pool.borrow_mut());
        self.0.pooled_bytes.set(0);
        for b in idle {
            self.0.destroy(b.size, b.storage);
        }
    }

    /// Creates a buffer of at least `size` bytes with its own GPU address.
    /// Its contents are unspecified: it may be a recycled buffer.
    pub fn create_bo(&self, size: u64) -> io::Result<Bo> {
        if size == 0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "zero-sized buffer"));
        }
        // Sizes are rounded up to one of eight steps per power of two (at
        // most an eighth more than asked for), so that a released buffer
        // fits the next request of about its size: compressed pictures all
        // differ a little, and exact sizes would never be reused.
        let too_large = || io::Error::new(io::ErrorKind::InvalidInput, "buffer too large");
        let size = size.checked_next_multiple_of(PAGE).ok_or_else(too_large)?;
        let step = (size.checked_next_power_of_two().ok_or_else(too_large)? / 8).max(PAGE);
        let size = size.checked_next_multiple_of(step).ok_or_else(too_large)?;
        let mut pool = self.0.pool.borrow_mut();
        // (Not one the GPU may still be using for a batch that was not
        // waited for: its contents are not ours to change yet.)
        let idle = |b: &Idle, completed: [u64; 3]| (0..3).all(|e| b.used[e] <= completed[e]);
        let completed = self.0.completed.get();
        let mut found = pool.iter().position(|b| b.size == size && idle(b, completed));
        if found.is_none() {
            // None that is known to be idle. What is known lags behind the
            // GPU, though: ask about the first candidate, and learn from the
            // answer about the others too.
            if let Some(i) = pool.iter().position(|b| b.size == size) {
                if !self.0.busy(&pool[i].storage) {
                    for (engine, number) in pool[i].used.into_iter().enumerate() {
                        self.0.note_completed(engine, number);
                    }
                    found = Some(i);
                }
            }
        }
        if let Some(i) = found {
            let idle = pool.swap_remove(i);
            self.0.pooled_bytes.set(self.0.pooled_bytes.get() - size);
            return Ok(Bo { dev: self.clone(), size, gpu_addr: idle.gpu_addr, fixed: false, shared: Cell::new(false), storage: Some(idle.storage), used: Cell::new(idle.used), written: Cell::new(idle.written) });
        }
        drop(pool);
        let (gpu_addr, storage) = match &self.0.backend {
            Backend::I915 { file, next_va, .. } => {
                let handle = sys::gem_create(file.as_fd(), size)?;
                // Bump allocation with a guard page; an address stays with its buffer for life.
                let gpu_addr = next_va.get();
                // Addresses are not handed out twice (pooled buffers keep
                // theirs), so the space can run out, if only after years.
                let next = gpu_addr.checked_add(size).and_then(|end| end.checked_add(PAGE)).filter(|&end| end <= VA_END);
                let Some(next) = next else {
                    let _ = sys::gem_close(file.as_fd(), handle);
                    return Err(io::Error::new(io::ErrorKind::OutOfMemory, "GPU address space used up"));
                };
                next_va.set(next);
                (gpu_addr, Storage::I915 { handle, mapping: RefCell::new(None) })
            }
            Backend::Native(gpu) => {
                let first = gpu.borrow_mut().alloc(size as usize);
                let offset = match first {
                    Ok(offset) => offset,
                    Err(_) => {
                        // Out of arena: give up the idle buffers and try once more.
                        self.drain_pool();
                        gpu.borrow_mut().alloc(size as usize)?
                    }
                };
                (Gpu::gpu_addr(offset), Storage::Native { offset })
            }
        };
        Ok(Bo { dev: self.clone(), size, gpu_addr, fixed: false, shared: Cell::new(false), storage: Some(storage), used: Cell::new([0; 3]), written: Cell::new([0; 3]) })
    }

    /// Creates a buffer at a caller-chosen GPU address. Only for replaying
    /// captured batches, which have addresses baked in; the driver proper
    /// never chooses addresses itself. i915 backend only.
    #[cfg(feature = "replay")]
    pub fn create_bo_at(&self, size: u64, gpu_addr: u64) -> io::Result<Bo> {
        if size == 0 || !size.is_multiple_of(PAGE) || !gpu_addr.is_multiple_of(PAGE) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "unaligned size or address"));
        }
        let Backend::I915 { file, .. } = &self.0.backend else {
            return Err(io::Error::new(io::ErrorKind::Unsupported, "fixed addresses need the i915 backend"));
        };
        let handle = sys::gem_create(file.as_fd(), size)?;
        let storage = Storage::I915 { handle, mapping: RefCell::new(None) };
        Ok(Bo { dev: self.clone(), size, gpu_addr, fixed: true, shared: Cell::new(false), storage: Some(storage), used: Cell::new([0; 3]), written: Cell::new([0; 3]) })
    }

    pub fn create_context(&self) -> io::Result<Context> {
        let id = match &self.0.backend {
            Backend::I915 { file, .. } => Some(sys::context_create(file.as_fd())?),
            // The native driver has a single context, made at start-up.
            Backend::Native(_) => None,
        };
        Ok(Context(Rc::new(ContextInner { dev: self.clone(), id, hung: Cell::new(0) })))
    }
}

/// A buffer the GPU can use: sized at creation, at a fixed GPU address.
pub struct Bo {
    dev: Device,
    size: u64,
    gpu_addr: u64,
    /// Placed at a caller-chosen address (replay only); never recycled.
    fixed: bool,
    /// Handed to others as a dma-buf, who may still use it when it is
    /// released here: never recycled either.
    shared: Cell<bool>,
    /// Always present until the buffer is dropped.
    storage: Option<Storage>,
    /// Per engine, the number of the last batch submitted without waiting
    /// that uses the buffer: until that batch is done, the GPU may read or
    /// write it, and the CPU does not write it or give it another purpose
    /// (see `settle`).
    used: Cell<[u64; 3]>,
    /// The same for the last batch that writes the buffer: until that one
    /// is done, the CPU does not read it either. (That batches read a
    /// buffer is no reason not to read it too: a decoded picture is read
    /// back while the next pictures are predicted from it.)
    written: Cell<[u64; 3]>,
}

/// CPU access to a buffer, valid while the buffer is borrowed.
pub struct Map<'a> {
    bo: &'a Bo,
}

impl Map<'_> {
    /// Copies `data` into the buffer at `offset`; fails if it does not fit.
    pub fn write(&mut self, offset: usize, data: &[u8]) -> io::Result<()> {
        self.bo.access(offset, data.len(), true, |a| match a {
            Cpu::Mapping(m) => m.write(offset, data),
            Cpu::Arena(gpu, base) => gpu.write(base + offset, data),
        })
    }
    /// Fills `out` from the buffer at `offset`; fails if out of range.
    pub fn read(&self, offset: usize, out: &mut [u8]) -> io::Result<()> {
        self.bo.access(offset, out.len(), false, |a| match a {
            Cpu::Mapping(m) => m.read(offset, out),
            Cpu::Arena(gpu, base) => gpu.read(base + offset, out),
        })
    }
}

impl Map<'_> {
    /// Copies part of one row of Y tiles out of the buffer, straight to
    /// the rows of pixels it holds (see [`Band`]).
    pub fn scatter(&self, band: &Band, out: &mut [u8]) -> io::Result<()> {
        const N: usize = Band::COLUMN_W;
        const ROWS: usize = Band::COLUMN_ROWS;
        self.bo.access(band.offset, band.columns * N * ROWS, false, |a| match a {
            Cpu::Mapping(m) => m.scatter::<N>(band.offset, ROWS, band.first, band.rows, band.columns, out, band.at, band.stride, N),
            Cpu::Arena(gpu, base) => {
                if band.first + band.rows > ROWS {
                    return Err(io::Error::new(io::ErrorKind::InvalidInput, "access outside buffer"));
                }
                let mut column = [0u8; N * ROWS];
                for c in 0..band.columns {
                    gpu.read(base + band.offset + c * N * ROWS, &mut column)?;
                    for r in 0..band.rows {
                        let to = band.at + c * N + r * band.stride;
                        let place = out.get_mut(to..to + N).ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "access outside buffer"))?;
                        place.copy_from_slice(&column[(band.first + r) * N..][..N]);
                    }
                }
                Ok(())
            }
        })
    }

    /// Mirror of [`Map::scatter`]: copies rows of pixels from `src` straight
    /// into part of one row of Y tiles in the buffer (see [`Band`]).
    pub fn gather(&mut self, band: &Band, src: &[u8]) -> io::Result<()> {
        const N: usize = Band::COLUMN_W;
        const ROWS: usize = Band::COLUMN_ROWS;
        self.bo.access(band.offset, band.columns * N * ROWS, true, |a| match a {
            Cpu::Mapping(m) => m.gather::<N>(band.offset, ROWS, band.first, band.rows, band.columns, src, band.at, band.stride, N),
            Cpu::Arena(gpu, base) => {
                if band.first + band.rows > ROWS {
                    return Err(io::Error::new(io::ErrorKind::InvalidInput, "access outside buffer"));
                }
                let mut column = [0u8; N * ROWS];
                for c in 0..band.columns {
                    for r in 0..band.rows {
                        let from = band.at + c * N + r * band.stride;
                        let place = src.get(from..from + N).ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "access outside buffer"))?;
                        column[(band.first + r) * N..][..N].copy_from_slice(place);
                    }
                    gpu.write(base + band.offset + c * N * ROWS + band.first * N, &column[band.first * N..(band.first + band.rows) * N])?;
                }
                Ok(())
            }
        })
    }
}

/// A `Send` handle that can block until the GPU is done with a buffer without
/// borrowing the [`Device`] (for example, after dropping a driver mutex).
pub struct Waiter {
    file: Arc<File>,
    handle: u32,
}

impl Waiter {
    /// Blocks until the GPU is done with the buffer, or `timeout_ns` elapses.
    pub fn wait(&self, timeout_ns: i64) -> io::Result<bool> {
        sys::gem_wait(self.file.as_fd(), self.handle, timeout_ns)
    }
}

/// The memory behind a buffer, as the CPU reaches it.
enum Cpu<'a> {
    Mapping(&'a mut sys::Mapping),
    Arena(&'a Gpu, usize),
}

impl Bo {
    pub fn size(&self) -> u64 {
        self.size
    }

    /// GPU address of `offset` within this buffer; fails if out of range.
    pub fn addr(&self, offset: u64) -> io::Result<u64> {
        if offset < self.size {
            Ok(self.gpu_addr + offset)
        } else {
            Err(io::Error::new(io::ErrorKind::InvalidInput, "offset outside buffer"))
        }
    }

    /// Like [`Bo::addr`], but also accepts the one-past-the-end address,
    /// for commands that take an upper bound.
    pub fn bound_addr(&self, offset: u64) -> io::Result<u64> {
        if offset <= self.size {
            Ok(self.gpu_addr + offset)
        } else {
            Err(io::Error::new(io::ErrorKind::InvalidInput, "bound outside buffer"))
        }
    }

    /// A number identifying this buffer among the live ones.
    pub(crate) fn id(&self) -> u64 {
        self.gpu_addr
    }

    pub fn map(&self) -> io::Result<Map<'_>> {
        // (Reading and writing wait for the GPU as far as each needs to.)
        self.access(0, 0, false, |_| Ok(()))?;
        Ok(Map { bo: self })
    }

    /// Runs `f` with CPU access to the buffer, after checking that
    /// `offset..offset + len` lies inside it.
    fn access<R>(&self, offset: usize, len: usize, write: bool, f: impl FnOnce(Cpu) -> io::Result<R>) -> io::Result<R> {
        if offset.checked_add(len).is_none_or(|end| end as u64 > self.size) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "access outside buffer"));
        }
        // The CPU writes a buffer only once the GPU is done with it, and
        // reads it only once the GPU is done writing it.
        if len > 0 {
            self.settle(write)?;
        }
        match (&self.dev.0.backend, self.storage.as_ref().expect("live buffer")) {
            (Backend::I915 { file, .. }, Storage::I915 { handle, mapping }) => {
                let mut slot = mapping.borrow_mut();
                let m = match slot.as_mut() {
                    Some(m) => m,
                    None => slot.insert(sys::Mapping::new(file.as_fd(), *handle, self.size as usize)?),
                };
                f(Cpu::Mapping(m))
            }
            (Backend::Native(gpu), Storage::Native { offset: base }) => f(Cpu::Arena(&gpu.borrow(), *base)),
            _ => unreachable!("buffer from another backend"),
        }
    }

    /// Exports the buffer as a dma-buf for another device or process to
    /// import. Not possible with the native driver, whose buffers are not
    /// kernel objects.
    pub fn export_dmabuf(&self) -> io::Result<std::os::fd::OwnedFd> {
        match (&self.dev.0.backend, self.storage.as_ref().expect("live buffer")) {
            (Backend::I915 { file, .. }, Storage::I915 { handle, .. }) => {
                let fd = sys::prime_handle_to_fd(file.as_fd(), *handle)?;
                self.shared.set(true);
                Ok(fd)
            }
            _ => Err(io::Error::new(io::ErrorKind::Unsupported, "buffers of the native driver cannot be exported")),
        }
    }

    /// Returns a [`Waiter`] for this buffer while GPU work is still pending on
    /// it, or `None` if no wait is needed (native backend or already idle).
    pub fn waiter(&self) -> Option<Waiter> {
        if !self.busy() {
            return None;
        }
        match (&self.dev.0.backend, self.storage.as_ref()?) {
            (Backend::I915 { file, .. }, Storage::I915 { handle, .. }) => Some(Waiter { file: Arc::clone(file), handle: *handle }),
            _ => None,
        }
    }

    /// Blocks until the GPU is done with this buffer. `Ok(false)` on timeout.
    pub fn wait(&self, timeout_ns: i64) -> io::Result<bool> {
        let done = match (&self.dev.0.backend, self.storage.as_ref().expect("live buffer")) {
            (Backend::I915 { file, .. }, Storage::I915 { handle, .. }) => sys::gem_wait(file.as_fd(), *handle, timeout_ns)?,
            // Native submission is synchronous.
            _ => true,
        };
        if done {
            // The batches that use this buffer are done, and so are those
            // submitted to the same engines before them.
            for (engine, number) in self.used.get().into_iter().enumerate() {
                self.dev.0.note_completed(engine, number);
            }
        }
        Ok(done)
    }

    /// True while a batch that was submitted without waiting may be using
    /// the buffer.
    fn busy(&self) -> bool {
        let (used, completed) = (self.used.get(), self.dev.0.completed.get());
        (0..3).any(|engine| used[engine] > completed[engine])
    }

    /// Waits until no batch uses the buffer any more (`write`), or until
    /// none writes it.
    fn settle(&self, write: bool) -> io::Result<()> {
        let last = if write { self.used.get() } else { self.written.get() };
        for (engine, number) in last.into_iter().enumerate() {
            if !self.dev.0.wait_batch(engine, number)? {
                self.dev.stop_reuse();
                return Err(io::Error::new(io::ErrorKind::TimedOut, "GPU did not finish the batch"));
            }
        }
        Ok(())
    }
}

impl Drop for Bo {
    fn drop(&mut self) {
        if self.storage.is_none() {
            return;
        }
        let inner = &self.dev.0;
        let pooled = !self.fixed && !self.shared.get() && inner.reuse.get() && inner.pooled_bytes.get() + self.size <= POOL_LIMIT;
        if !pooled && self.busy() {
            // Its memory must outlive the batch, and its handle is how the
            // batch is waited for.
            let _ = self.wait(SETTLE_TIMEOUT_NS);
        }
        let Some(storage) = self.storage.take() else { return };
        if pooled {
            inner.pooled_bytes.set(inner.pooled_bytes.get() + self.size);
            inner.pool.borrow_mut().push(Idle { size: self.size, gpu_addr: self.gpu_addr, storage, used: self.used.get(), written: self.written.get() });
        } else {
            inner.destroy(self.size, storage);
        }
    }
}

/// How a batch uses a buffer.
pub enum Access<'a> {
    Read(&'a Bo),
    Write(&'a Bo),
}

struct ContextInner {
    dev: Device,
    /// The kernel's context id (i915 backend).
    id: Option<u32>,
    /// Batches of this context that the kernel is known to have stopped.
    hung: Cell<u32>,
}

#[derive(Clone)]
pub struct Context(Rc<ContextInner>);

/// The engines of the GPU's media block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Engine {
    /// Video decode.
    Video,
    /// Video enhancement: scaling and format conversion of decoded pictures.
    Enhance,
    /// 3D rendering.
    Render,
}

impl Context {
    /// Runs the first `batch_len` bytes of `batch` on the video engine.
    /// `buffers` lists every other buffer the batch refers to. With the
    /// native driver this returns once the batch has finished.
    pub fn exec_video(&self, batch: &Bo, batch_len: u32, buffers: &[Access]) -> io::Result<()> {
        self.exec(Engine::Video, batch, batch_len, buffers)
    }

    /// Like [`Context::exec_video`], on the engine named.
    pub fn exec(&self, engine: Engine, batch: &Bo, batch_len: u32, buffers: &[Access]) -> io::Result<()> {
        self.submit(engine, batch, batch_len, buffers, true)
    }

    /// Like [`Context::exec`], but returns as soon as the batch is queued
    /// where the kernel driver allows: the buffers are then the GPU's until
    /// the batch is done, which [`Bo::wait`] waits for, and which every CPU
    /// access to one of them waits for by itself. A batch that had to be
    /// stopped shows in [`Context::check`].
    pub fn exec_async(&self, engine: Engine, batch: &Bo, batch_len: u32, buffers: &[Access]) -> io::Result<()> {
        self.submit(engine, batch, batch_len, buffers, false)
    }

    /// Fails if a batch of this context had to be stopped since the last
    /// call (our own kernel driver tells; i915 does its own recovery).
    pub fn check(&self) -> io::Result<()> {
        if let (Backend::I915 { file, own: true, .. }, Some(id)) = (&self.0.dev.0.backend, self.0.id) {
            let hung = sys::hung_batches(file.as_fd(), id)?;
            if hung != self.0.hung.replace(hung) {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "the GPU did not finish the batch"));
            }
        }
        Ok(())
    }

    fn submit(&self, engine: Engine, batch: &Bo, batch_len: u32, buffers: &[Access], wait: bool) -> io::Result<()> {
        if batch_len == 0 || !batch_len.is_multiple_of(8) || batch_len as u64 > batch.size {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "bad batch length"));
        }
        match (&self.0.dev.0.backend, self.0.id) {
            (Backend::I915 { file, own, .. }, Some(id)) => {
                let handle = |bo: &Bo| match bo.storage.as_ref().expect("live buffer") {
                    Storage::I915 { handle, .. } => *handle,
                    _ => unreachable!("buffer from another backend"),
                };
                let mut objects: Vec<sys::ExecObject> = buffers
                    .iter()
                    .map(|a| {
                        let (bo, write) = match a {
                            Access::Read(bo) => (bo, false),
                            Access::Write(bo) => (bo, true),
                        };
                        sys::ExecObject { handle: handle(bo), gpu_addr: bo.gpu_addr, write }
                    })
                    .collect();
                objects.push(sys::ExecObject { handle: handle(batch), gpu_addr: batch.gpu_addr, write: false });
                let (ring, lane) = match engine {
                    Engine::Video => (sys::EXEC_BSD, 0),
                    Engine::Enhance => (sys::EXEC_VEBOX, 1),
                    Engine::Render => (sys::EXEC_RENDER, 2),
                };
                sys::execbuffer2(file.as_fd(), id, ring, &objects, batch_len)?;
                // From here until the batch is done its buffers are the GPU's.
                let mut submitted = self.0.dev.0.submitted.get();
                submitted[lane] += 1;
                self.0.dev.0.submitted.set(submitted);
                self.0.dev.0.flying.borrow_mut().push((lane, submitted[lane], handle(batch)));
                let users = buffers.iter().map(|a| match a {
                    Access::Read(bo) => (*bo, false),
                    Access::Write(bo) => (*bo, true),
                });
                for (bo, write) in users.chain([(batch, false)]) {
                    let mut used = bo.used.get();
                    used[lane] = submitted[lane];
                    bo.used.set(used);
                    if write {
                        let mut written = bo.written.get();
                        written[lane] = submitted[lane];
                        bo.written.set(written);
                    }
                }
                if !wait || !*own {
                    // (i915's callers wait for the batch themselves.)
                    return Ok(());
                }
                // Our own driver is asked to stop a batch that hangs, and
                // the callers want to know: wait for the batch and see
                // whether it was stopped.
                batch.wait(-1)?;
                self.check()
            }
            // Every live buffer is already mapped for the engine.
            (Backend::Native(_), _) if engine != Engine::Video => {
                Err(io::Error::new(io::ErrorKind::Unsupported, "this driver does not run the enhancement engine yet"))
            }
            (Backend::Native(gpu), _) => gpu.borrow_mut().execute(batch.gpu_addr, NATIVE_TIMEOUT),
            _ => unreachable!("context from another backend"),
        }
    }
}

impl Drop for ContextInner {
    fn drop(&mut self) {
        if let (Backend::I915 { file, .. }, Some(id)) = (&self.dev.0.backend, self.id) {
            let _ = sys::context_destroy(file.as_fd(), id);
        }
    }
}

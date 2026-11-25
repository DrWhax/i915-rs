//! Safe DRM layer: device, buffer objects, context, submission.

use crate::sys;
use std::cell::{Cell, RefCell};
use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsFd;
use std::path::Path;
use std::rc::Rc;

const PAGE: u64 = 4096;
/// First GPU virtual address handed out. Address 0 is never used.
const VA_START: u64 = 0x0010_0000;

/// Most idle buffer memory kept for reuse.
const POOL_LIMIT: u64 = 512 << 20;

/// An idle buffer waiting to be handed out again.
struct Idle {
    handle: u32,
    size: u64,
    gpu_addr: u64,
    mapping: Option<sys::Mapping>,
}

struct Inner {
    file: File,
    next_va: Cell<u64>,
    /// Released buffers, reused by size. This keeps both kernel objects and
    /// GPU address space bounded however long a stream is.
    pool: RefCell<Vec<Idle>>,
    pooled_bytes: Cell<u64>,
    reuse: Cell<bool>,
}

/// An open i915 render node.
#[derive(Clone)]
pub struct Device(Rc<Inner>);

impl Device {
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let dev = Device(Rc::new(Inner {
            file,
            next_va: Cell::new(VA_START),
            pool: RefCell::new(Vec::new()),
            pooled_bytes: Cell::new(0),
            reuse: Cell::new(true),
        }));
        for (param, what) in [(sys::PARAM_HAS_BSD, "video engine"), (sys::PARAM_HAS_EXEC_SOFTPIN, "softpin")] {
            if dev.param(param)? == 0 {
                return Err(io::Error::new(io::ErrorKind::Unsupported, format!("device has no {what}")));
            }
        }
        Ok(dev)
    }

    /// The render node's file descriptor and the ioctl requests issued on
    /// it, for building a sandbox policy.
    pub fn sandbox_policy(&self) -> (std::os::fd::RawFd, &'static [u32]) {
        use std::os::fd::AsRawFd;
        (self.0.file.as_raw_fd(), &sys::IOCTL_REQUESTS)
    }

    fn param(&self, param: i32) -> io::Result<i32> {
        sys::getparam(self.0.file.as_fd(), param)
    }

    /// PCI device ID of the GPU.
    pub fn chipset_id(&self) -> io::Result<u32> {
        Ok(self.param(sys::PARAM_CHIPSET_ID)? as u32)
    }

    /// Stops recycling released buffers. Called when the GPU failed to finish a
    /// batch, since it may then still be using buffers we think are idle.
    pub fn stop_reuse(&self) {
        self.0.reuse.set(false);
    }

    /// Creates a buffer of at least `size` bytes with its own GPU address.
    /// Its contents are unspecified: it may be a recycled buffer.
    pub fn create_bo(&self, size: u64) -> io::Result<Bo> {
        if size == 0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "zero-sized buffer"));
        }
        let size = size.div_ceil(PAGE) * PAGE;
        let mut pool = self.0.pool.borrow_mut();
        if let Some(i) = pool.iter().position(|b| b.size == size) {
            let idle = pool.swap_remove(i);
            self.0.pooled_bytes.set(self.0.pooled_bytes.get() - size);
            return Ok(Bo {
                dev: self.clone(),
                handle: idle.handle,
                size,
                gpu_addr: idle.gpu_addr,
                fixed: false,
                mapping: RefCell::new(idle.mapping),
            });
        }
        drop(pool);
        let handle = sys::gem_create(self.0.file.as_fd(), size)?;
        // Bump allocation with a guard page; an address stays with its buffer for life.
        let gpu_addr = self.0.next_va.get();
        self.0.next_va.set(gpu_addr + size + PAGE);
        Ok(Bo { dev: self.clone(), handle, size, gpu_addr, fixed: false, mapping: RefCell::new(None) })
    }

    /// Creates a buffer at a caller-chosen GPU address. Only for replaying
    /// captured batches, which have addresses baked in; the driver proper
    /// never chooses addresses itself.
    #[cfg(feature = "replay")]
    pub fn create_bo_at(&self, size: u64, gpu_addr: u64) -> io::Result<Bo> {
        if size == 0 || !size.is_multiple_of(PAGE) || !gpu_addr.is_multiple_of(PAGE) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "unaligned size or address"));
        }
        let handle = sys::gem_create(self.0.file.as_fd(), size)?;
        Ok(Bo { dev: self.clone(), handle, size, gpu_addr, fixed: true, mapping: RefCell::new(None) })
    }

    pub fn create_context(&self) -> io::Result<Context> {
        let id = sys::context_create(self.0.file.as_fd())?;
        Ok(Context { dev: self.clone(), id })
    }
}

/// A GEM buffer object: sized at creation, pinned at a fixed GPU address.
pub struct Bo {
    dev: Device,
    handle: u32,
    size: u64,
    gpu_addr: u64,
    /// Placed at a caller-chosen address (replay only); never recycled.
    fixed: bool,
    /// The CPU mapping, made on first use and kept for the buffer's life:
    /// mapping afresh for every access costs a page fault per page touched.
    mapping: RefCell<Option<sys::Mapping>>,
}

/// CPU access to a buffer, valid while the buffer is borrowed.
pub struct Map<'a> {
    bo: &'a Bo,
}

impl Map<'_> {
    /// Copies `data` into the buffer at `offset`; fails if it does not fit.
    pub fn write(&mut self, offset: usize, data: &[u8]) -> io::Result<()> {
        self.bo.with_mapping(|m| m.write(offset, data))
    }
    /// Fills `out` from the buffer at `offset`; fails if out of range.
    pub fn read(&self, offset: usize, out: &mut [u8]) -> io::Result<()> {
        self.bo.with_mapping(|m| m.read(offset, out))
    }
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

    pub(crate) fn handle(&self) -> u32 {
        self.handle
    }

    pub fn map(&self) -> io::Result<Map<'_>> {
        self.with_mapping(|_| Ok(()))?;
        Ok(Map { bo: self })
    }

    fn with_mapping<R>(&self, f: impl FnOnce(&mut sys::Mapping) -> io::Result<R>) -> io::Result<R> {
        let mut slot = self.mapping.borrow_mut();
        let mapping = match slot.as_mut() {
            Some(m) => m,
            None => slot.insert(sys::Mapping::new(self.dev.0.file.as_fd(), self.handle, self.size as usize)?),
        };
        f(mapping)
    }

    /// Blocks until the GPU is done with this buffer. `Ok(false)` on timeout.
    pub fn wait(&self, timeout_ns: i64) -> io::Result<bool> {
        sys::gem_wait(self.dev.0.file.as_fd(), self.handle, timeout_ns)
    }
}

impl Drop for Bo {
    fn drop(&mut self) {
        let inner = &self.dev.0;
        if !self.fixed && inner.reuse.get() && inner.pooled_bytes.get() + self.size <= POOL_LIMIT {
            inner.pooled_bytes.set(inner.pooled_bytes.get() + self.size);
            let mapping = self.mapping.borrow_mut().take();
            inner.pool.borrow_mut().push(Idle { handle: self.handle, size: self.size, gpu_addr: self.gpu_addr, mapping });
        } else {
            let _ = sys::gem_close(inner.file.as_fd(), self.handle);
        }
    }
}

/// How a batch uses a buffer.
pub enum Access<'a> {
    Read(&'a Bo),
    Write(&'a Bo),
}

pub struct Context {
    dev: Device,
    id: u32,
}

impl Context {
    /// Runs the first `batch_len` bytes of `batch` on the video engine.
    /// `buffers` lists every other buffer the batch refers to.
    pub fn exec_video(&self, batch: &Bo, batch_len: u32, buffers: &[Access]) -> io::Result<()> {
        if batch_len == 0 || !batch_len.is_multiple_of(8) || batch_len as u64 > batch.size {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "bad batch length"));
        }
        let mut objects: Vec<sys::ExecObject> = buffers
            .iter()
            .map(|a| {
                let (bo, write) = match a {
                    Access::Read(bo) => (bo, false),
                    Access::Write(bo) => (bo, true),
                };
                sys::ExecObject { handle: bo.handle, gpu_addr: bo.gpu_addr, write }
            })
            .collect();
        objects.push(sys::ExecObject { handle: batch.handle, gpu_addr: batch.gpu_addr, write: false });
        sys::execbuffer2(self.dev.0.file.as_fd(), self.id, sys::EXEC_BSD, &objects, batch_len)
    }
}

impl Drop for Context {
    fn drop(&mut self) {
        let _ = sys::context_destroy(self.dev.0.file.as_fd(), self.id);
    }
}

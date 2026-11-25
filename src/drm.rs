//! Safe DRM layer: device, buffer objects, context, submission.

use crate::sys;
use std::cell::Cell;
use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsFd;
use std::path::Path;
use std::rc::Rc;

const PAGE: u64 = 4096;
/// First GPU virtual address handed out. Address 0 is never used.
const VA_START: u64 = 0x0010_0000;

struct Inner {
    file: File,
    next_va: Cell<u64>,
}

/// An open i915 render node.
#[derive(Clone)]
pub struct Device(Rc<Inner>);

impl Device {
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let dev = Device(Rc::new(Inner { file, next_va: Cell::new(VA_START) }));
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

    /// Creates a zero-filled buffer of at least `size` bytes with its own GPU address.
    pub fn create_bo(&self, size: u64) -> io::Result<Bo> {
        if size == 0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "zero-sized buffer"));
        }
        let size = size.div_ceil(PAGE) * PAGE;
        let handle = sys::gem_create(self.0.file.as_fd(), size)?;
        // Bump allocation with a guard page; addresses are not reused yet.
        let gpu_addr = self.0.next_va.get();
        self.0.next_va.set(gpu_addr + size + PAGE);
        Ok(Bo { dev: self.clone(), handle, size, gpu_addr })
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
        Ok(Bo { dev: self.clone(), handle, size, gpu_addr })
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

    pub fn map(&self) -> io::Result<sys::Mapping> {
        sys::Mapping::new(self.dev.0.file.as_fd(), self.handle, self.size as usize)
    }

    /// Blocks until the GPU is done with this buffer. `Ok(false)` on timeout.
    pub fn wait(&self, timeout_ns: i64) -> io::Result<bool> {
        sys::gem_wait(self.dev.0.file.as_fd(), self.handle, timeout_ns)
    }
}

impl Drop for Bo {
    fn drop(&mut self) {
        let _ = sys::gem_close(self.dev.0.file.as_fd(), self.handle);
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

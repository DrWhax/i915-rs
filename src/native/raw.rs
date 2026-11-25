//! Hardware boundary of the native driver: the GPU's register window and the
//! pinned memory the GPU reads and writes. With `crate::sys`, the only code
//! allowed to use `unsafe`. Every function is safe to call: accesses are
//! bounds-checked and done by copy, never by handing out references.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom};
use std::os::fd::AsRawFd;
use std::os::unix::fs::FileExt;

fn out_of_range() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, "access outside the mapped range")
}

/// The GPU's memory-mapped registers (PCI BAR 0).
pub struct Mmio {
    ptr: *mut u8,
    len: usize,
    /// Kept open: its lock makes us the device's only driver.
    _lock: File,
}

impl Mmio {
    /// Turns on memory decoding and bus mastering for the device at `sysfs`
    /// (e.g. `/sys/bus/pci/devices/0000:00:10.0`) and maps its BAR 0.
    pub fn open(sysfs: &str) -> io::Result<Self> {
        let config = OpenOptions::new().read(true).write(true).open(format!("{sysfs}/config"))?;
        let mut command = [0u8; 2];
        config.read_exact_at(&mut command, 4)?;
        command[0] |= 0b110; // memory space, bus master
        config.write_all_at(&command, 4)?;

        let file = OpenOptions::new().read(true).write(true).open(format!("{sysfs}/resource0"))?;
        // One driver at a time: wait for any other process using the device.
        // SAFETY: `file` is an open descriptor.
        if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX) } != 0 {
            return Err(io::Error::last_os_error());
        }
        let len = file.metadata()?.len() as usize;
        // SAFETY: a fresh shared mapping of the device's BAR at a kernel-chosen address.
        let ptr = unsafe {
            libc::mmap(std::ptr::null_mut(), len, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, file.as_raw_fd(), 0)
        };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        Ok(Self { ptr: ptr.cast(), len, _lock: file })
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn check(&self, offset: usize, size: usize) {
        assert!(offset.is_multiple_of(size) && offset.checked_add(size).is_some_and(|end| end <= self.len), "register {offset:#x} out of range");
    }

    pub fn read32(&self, offset: usize) -> u32 {
        self.check(offset, 4);
        // SAFETY: in range and aligned (checked); device memory is read volatilely.
        unsafe { self.ptr.add(offset).cast::<u32>().read_volatile() }
    }

    pub fn write32(&self, offset: usize, value: u32) {
        self.check(offset, 4);
        // SAFETY: as for `read32`.
        unsafe { self.ptr.add(offset).cast::<u32>().write_volatile(value) }
    }

    pub fn write64(&self, offset: usize, value: u64) {
        self.check(offset, 8);
        // SAFETY: as for `read32`.
        unsafe { self.ptr.add(offset).cast::<u64>().write_volatile(value) }
    }
}

impl Drop for Mmio {
    fn drop(&mut self) {
        // SAFETY: exactly the mapping made in `open`.
        unsafe { libc::munmap(self.ptr.cast(), self.len) };
    }
}

pub const PAGE: usize = 4096;
const HUGE: usize = 2 << 20;

/// Pinned memory with known physical addresses, for everything the GPU
/// touches: page tables, context, ring, and all decode buffers. Backed by
/// 2 MiB huge pages, which the kernel does not move.
pub struct Arena {
    ptr: *mut u8,
    len: usize,
    /// Physical address of each huge page.
    phys: Vec<u64>,
}

impl Arena {
    /// Reserves `bytes` (rounded up to huge pages). Needs huge pages set
    /// aside (`vm.nr_hugepages`) and root, to learn physical addresses.
    pub fn new(bytes: usize) -> io::Result<Self> {
        let len = bytes.next_multiple_of(HUGE);
        // SAFETY: a fresh anonymous mapping at a kernel-chosen address.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_PRIVATE | libc::MAP_ANONYMOUS | libc::MAP_HUGETLB | libc::MAP_POPULATE,
                -1,
                0,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        // From here on, dropping `arena` unmaps the memory again.
        let mut arena = Self { ptr: ptr.cast(), len, phys: Vec::new() };
        // SAFETY: the range is the mapping just made.
        if unsafe { libc::mlock(ptr, len) } != 0 {
            return Err(io::Error::last_os_error());
        }
        let mut pagemap = File::open("/proc/self/pagemap")?;
        let mut phys = Vec::new();
        for i in 0..len / HUGE {
            let vaddr = ptr as usize + i * HUGE;
            pagemap.seek(SeekFrom::Start((vaddr / PAGE * 8) as u64))?;
            let mut entry = [0u8; 8];
            pagemap.read_exact(&mut entry)?;
            let entry = u64::from_le_bytes(entry);
            let frame = entry & ((1 << 55) - 1);
            if entry >> 63 == 0 || frame == 0 {
                return Err(io::Error::other("cannot learn physical addresses (not root, or page not present)"));
            }
            phys.push(frame * PAGE as u64);
        }
        arena.phys = phys;
        Ok(arena)
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Physical address of the 4 KiB page containing `offset`.
    pub fn phys(&self, offset: usize) -> io::Result<u64> {
        let base = self.phys.get(offset / HUGE).ok_or_else(out_of_range)?;
        Ok(base + (offset % HUGE / PAGE * PAGE) as u64)
    }

    fn check(&self, offset: usize, n: usize) -> io::Result<()> {
        match offset.checked_add(n) {
            Some(end) if end <= self.len => Ok(()),
            _ => Err(out_of_range()),
        }
    }

    pub fn write(&self, offset: usize, data: &[u8]) -> io::Result<()> {
        self.check(offset, data.len())?;
        // SAFETY: range checked; `data` cannot overlap the arena, which is only reachable through copies.
        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), self.ptr.add(offset), data.len()) };
        Ok(())
    }

    pub fn read(&self, offset: usize, out: &mut [u8]) -> io::Result<()> {
        self.check(offset, out.len())?;
        // SAFETY: range checked; `out` cannot overlap the arena.
        unsafe { std::ptr::copy_nonoverlapping(self.ptr.add(offset), out.as_mut_ptr(), out.len()) };
        Ok(())
    }

    pub fn zero(&self, offset: usize, n: usize) -> io::Result<()> {
        self.check(offset, n)?;
        // SAFETY: range checked.
        unsafe { std::ptr::write_bytes(self.ptr.add(offset), 0, n) };
        Ok(())
    }

    pub fn write_u32(&self, offset: usize, value: u32) -> io::Result<()> {
        self.write(offset, &value.to_le_bytes())
    }

    pub fn write_u64(&self, offset: usize, value: u64) -> io::Result<()> {
        self.write(offset, &value.to_le_bytes())
    }

    /// Reads a value the GPU may be writing at this moment.
    pub fn read_u32(&self, offset: usize) -> io::Result<u32> {
        self.check(offset, 4)?;
        assert!(offset.is_multiple_of(4));
        // SAFETY: range and alignment checked; volatile because the GPU writes this memory.
        Ok(unsafe { self.ptr.add(offset).cast::<u32>().read_volatile() })
    }
}

impl Drop for Arena {
    fn drop(&mut self) {
        // SAFETY: exactly the mapping made in `new`.
        unsafe { libc::munmap(self.ptr.cast(), self.len) };
    }
}

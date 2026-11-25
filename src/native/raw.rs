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

/// Takes the lock that makes this process the device's only driver, waiting
/// for any other holder to finish.
fn lock_device(sysfs: &str) -> io::Result<File> {
    let file = File::open(format!("{sysfs}/config"))?;
    // SAFETY: `file` is an open descriptor.
    if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(file)
}

// VFIO ioctls: _IO(';', 100 + n).
const fn vfio(n: u64) -> u64 {
    (b';' as u64) << 8 | (100 + n)
}
const VFIO_GET_API_VERSION: u64 = vfio(0);
const VFIO_CHECK_EXTENSION: u64 = vfio(1);
const VFIO_SET_IOMMU: u64 = vfio(2);
const VFIO_GROUP_GET_STATUS: u64 = vfio(3);
const VFIO_GROUP_SET_CONTAINER: u64 = vfio(4);
const VFIO_GROUP_GET_DEVICE_FD: u64 = vfio(6);
const VFIO_DEVICE_GET_REGION_INFO: u64 = vfio(8);
const VFIO_DEVICE_SET_IRQS: u64 = vfio(10);
const VFIO_IOMMU_MAP_DMA: u64 = vfio(13);
const VFIO_IOMMU_UNMAP_DMA: u64 = vfio(14);
/// The ioctl requests [`Vfio::map`] issues, for a sandbox policy.
pub const GROW_IOCTLS: [u32; 1] = [VFIO_IOMMU_MAP_DMA as u32];
const VFIO_TYPE1V2_IOMMU: usize = 3;
const VFIO_PCI_CONFIG_REGION: u32 = 7;

#[repr(C)]
#[derive(Default)]
struct VfioRegionInfo {
    argsz: u32,
    flags: u32,
    index: u32,
    cap_offset: u32,
    size: u64,
    offset: u64,
}

#[repr(C)]
struct VfioDmaMap {
    argsz: u32,
    flags: u32,
    vaddr: u64,
    iova: u64,
    size: u64,
}

/// The device's interrupt, delivered as a readable descriptor.
pub struct Irq {
    event: File,
}

impl Irq {
    /// Sleeps until the device interrupts or `limit` passes; true if it did.
    pub fn wait(&self, limit: std::time::Duration) -> io::Result<bool> {
        let mut poll = libc::pollfd { fd: self.event.as_raw_fd(), events: libc::POLLIN, revents: 0 };
        let ms = limit.as_millis().clamp(1, i32::MAX as u128) as libc::c_int;
        // SAFETY: `poll` is one live pollfd, as the count says.
        let ready = unsafe { libc::poll(&mut poll, 1, ms) };
        if ready < 0 {
            let e = io::Error::last_os_error();
            return if e.kind() == io::ErrorKind::Interrupted { Ok(false) } else { Err(e) };
        }
        if ready == 0 {
            return Ok(false);
        }
        let mut count = [0u8; 8];
        (&self.event).read_exact(&mut count)?;
        Ok(true)
    }

    /// The descriptor, for a sandbox policy that must allow reading it.
    pub fn fd(&self) -> std::os::fd::RawFd {
        self.event.as_raw_fd()
    }
}

/// A PCI device handed to us by the kernel's VFIO framework. The device can
/// then reach only the memory we map for it through its IOMMU, at addresses
/// we choose.
pub struct Vfio {
    container: File,
    _group: File,
    device: File,
    _lock: File,
}

impl Vfio {
    /// Opens the device at `sysfs`, which must be bound to `vfio-pci`.
    pub fn open(sysfs: &str) -> io::Result<Self> {
        let lock = lock_device(sysfs)?;
        let group_link = std::fs::read_link(format!("{sysfs}/iommu_group"))?;
        let group_id = group_link.file_name().and_then(|n| n.to_str()).ok_or_else(|| io::Error::other("no IOMMU group"))?;
        let name = std::path::Path::new(sysfs).file_name().and_then(|n| n.to_str()).ok_or_else(out_of_range)?;
        let name = std::ffi::CString::new(name).map_err(io::Error::other)?;

        let container = OpenOptions::new().read(true).write(true).open("/dev/vfio/vfio")?;
        let group = OpenOptions::new().read(true).write(true).open(format!("/dev/vfio/{group_id}"))?;
        let check = |ret: libc::c_int| if ret < 0 { Err(io::Error::last_os_error()) } else { Ok(ret) };
        let (c, g) = (container.as_raw_fd(), group.as_raw_fd());
        let mut status = [8u32, 0]; // argsz, flags
        // SAFETY: each ioctl gets the argument its definition asks for: none,
        // a plain integer, or a pointer to a live value of the right layout.
        let device = unsafe {
            if check(libc::ioctl(c, VFIO_GET_API_VERSION as _))? != 0
                || check(libc::ioctl(c, VFIO_CHECK_EXTENSION as _, VFIO_TYPE1V2_IOMMU))? == 0
            {
                return Err(io::Error::new(io::ErrorKind::Unsupported, "VFIO type 1 IOMMU not available"));
            }
            check(libc::ioctl(g, VFIO_GROUP_GET_STATUS as _, status.as_mut_ptr()))?;
            if status[1] & 1 == 0 {
                return Err(io::Error::other("IOMMU group not viable: another device in it has a driver"));
            }
            check(libc::ioctl(g, VFIO_GROUP_SET_CONTAINER as _, &c as *const libc::c_int))?;
            check(libc::ioctl(c, VFIO_SET_IOMMU as _, VFIO_TYPE1V2_IOMMU))?;
            let fd = check(libc::ioctl(g, VFIO_GROUP_GET_DEVICE_FD as _, name.as_ptr()))?;
            <File as std::os::fd::FromRawFd>::from_raw_fd(fd)
        };
        let vfio = Self { container, _group: group, device, _lock: lock };

        // Memory decoding and bus mastering on.
        let config = vfio.region(VFIO_PCI_CONFIG_REGION)?;
        let mut command = [0u8; 2];
        vfio.device.read_exact_at(&mut command, config.offset + 4)?;
        command[0] |= 0b110;
        vfio.device.write_all_at(&command, config.offset + 4)?;
        Ok(vfio)
    }

    fn region(&self, index: u32) -> io::Result<VfioRegionInfo> {
        let mut info = VfioRegionInfo { argsz: std::mem::size_of::<VfioRegionInfo>() as u32, index, ..Default::default() };
        // SAFETY: `info` is a live struct of the layout this ioctl fills in.
        if unsafe { libc::ioctl(self.device.as_raw_fd(), VFIO_DEVICE_GET_REGION_INFO as _, &mut info as *mut VfioRegionInfo) } < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(info)
    }

    /// The descriptor [`Vfio::map`] issues its ioctl on.
    pub fn container_fd(&self) -> std::os::fd::RawFd {
        self.container.as_raw_fd()
    }

    /// Takes away the device's access to `size` bytes at bus address `iova`.
    pub fn unmap(&self, iova: u64, size: u64) -> io::Result<()> {
        // struct vfio_iommu_type1_dma_unmap: argsz, flags, iova, size.
        let mut unmap: [u64; 3] = [24, iova, size];
        // SAFETY: `unmap` is live, exclusively ours and laid out as this
        // ioctl's argument; the kernel writes the unmapped size back into it.
        if unsafe { libc::ioctl(self.container.as_raw_fd(), VFIO_IOMMU_UNMAP_DMA as _, unmap.as_mut_ptr()) } < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    /// Routes the device's interrupt (MSI) to a descriptor we can wait on.
    pub fn interrupt(&self) -> io::Result<Irq> {
        // SAFETY: eventfd takes plain values; a non-negative result is a new
        // descriptor that nothing else owns.
        let event = unsafe {
            let fd = libc::eventfd(0, libc::EFD_CLOEXEC);
            if fd < 0 {
                return Err(io::Error::last_os_error());
            }
            <File as std::os::fd::FromRawFd>::from_raw_fd(fd)
        };
        // struct vfio_irq_set: argsz, flags, index, start, count, then one descriptor.
        const DATA_EVENTFD: u32 = 1 << 2;
        const ACTION_TRIGGER: u32 = 1 << 5;
        const MSI: u32 = 1;
        let set: [u32; 6] = [24, DATA_EVENTFD | ACTION_TRIGGER, MSI, 0, 1, event.as_raw_fd() as u32];
        // SAFETY: `set` is live and laid out as this ioctl's argument, argsz included.
        if unsafe { libc::ioctl(self.device.as_raw_fd(), VFIO_DEVICE_SET_IRQS as _, set.as_ptr()) } < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(Irq { event })
    }

    /// Maps the device's BAR 0.
    pub fn mmio(&self) -> io::Result<Mmio> {
        let bar = self.region(0)?;
        let len = bar.size as usize;
        // SAFETY: a fresh shared mapping of the device's BAR at a kernel-chosen address.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                self.device.as_raw_fd(),
                bar.offset as libc::off_t,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        Ok(Mmio { ptr: ptr.cast(), len, _lock: self.device.try_clone()? })
    }

    /// Reserves `bytes` of address space for memory the device will see from
    /// bus address `iova` on. Nothing is allocated or reachable by the device
    /// until [`Vfio::map`] is called for a part of it.
    pub fn arena(&self, bytes: usize, iova: u64) -> io::Result<Arena> {
        let len = bytes.next_multiple_of(HUGE);
        // Huge pages if any are set aside (fewer IOMMU and TLB entries), else ordinary ones.
        let map = |extra: libc::c_int| {
            // SAFETY: a fresh anonymous mapping at a kernel-chosen address.
            unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    len,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_PRIVATE | libc::MAP_ANONYMOUS | extra,
                    -1,
                    0,
                )
            }
        };
        let want_huge = std::env::var_os("VDEC_NO_HUGEPAGES").is_none();
        let mut ptr = if want_huge { map(libc::MAP_HUGETLB) } else { libc::MAP_FAILED };
        if ptr == libc::MAP_FAILED {
            ptr = map(0);
        }
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        // From here on, dropping `arena` unmaps the memory again.
        Ok(Arena { ptr: ptr.cast(), len, phys: Vec::new(), linear: Some(iova) })
    }

    /// Lets the device reach `len` bytes of `arena` from `offset` on (both
    /// multiples of 2 MiB), at the arena's bus address plus `offset`. The
    /// kernel allocates and pins that memory now.
    pub fn map(&self, arena: &Arena, offset: usize, len: usize) -> io::Result<()> {
        let Some(base) = arena.linear else { return Err(out_of_range()) };
        if !offset.is_multiple_of(HUGE) || !len.is_multiple_of(HUGE) || offset.checked_add(len).is_none_or(|end| end > arena.len) {
            return Err(out_of_range());
        }
        let map = VfioDmaMap {
            argsz: std::mem::size_of::<VfioDmaMap>() as u32,
            flags: 0b11, // device may read and write
            vaddr: arena.ptr as u64 + offset as u64,
            iova: base + offset as u64,
            size: len as u64,
        };
        // SAFETY: `map` is a live struct of this ioctl's layout, describing a
        // range inside the arena's own mapping (checked above); the kernel
        // pins those pages until the container closes.
        if unsafe { libc::ioctl(self.container.as_raw_fd(), VFIO_IOMMU_MAP_DMA as _, &map as *const VfioDmaMap) } < 0 {
            let e = io::Error::last_os_error();
            return Err(if e.raw_os_error() == Some(libc::ENOMEM) {
                // The kernel counts this memory against the locked-memory limit.
                io::Error::new(
                    io::ErrorKind::OutOfMemory,
                    "could not pin memory for the GPU: the locked-memory limit (ulimit -l) is too low; \
                     tools/native-setup.sh raises it for new login sessions",
                )
            } else {
                e
            });
        }
        Ok(())
    }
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

        let lock = lock_device(sysfs)?;
        let file = OpenOptions::new().read(true).write(true).open(format!("{sysfs}/resource0"))?;
        let len = file.metadata()?.len() as usize;
        // SAFETY: a fresh shared mapping of the device's BAR at a kernel-chosen address.
        let ptr = unsafe {
            libc::mmap(std::ptr::null_mut(), len, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, file.as_raw_fd(), 0)
        };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        Ok(Self { ptr: ptr.cast(), len, _lock: lock })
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
    /// Physical address of each huge page (direct mode).
    phys: Vec<u64>,
    /// Bus address of the arena's first byte, when an IOMMU maps it linearly.
    linear: Option<u64>,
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
        let mut arena = Self { ptr: ptr.cast(), len, phys: Vec::new(), linear: None };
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

    /// Address the device uses for the 4 KiB page containing `offset`: a bus
    /// address behind an IOMMU, else the physical address.
    pub fn phys(&self, offset: usize) -> io::Result<u64> {
        if let Some(base) = self.linear {
            return if offset < self.len { Ok(base + (offset / PAGE * PAGE) as u64) } else { Err(out_of_range()) };
        }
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

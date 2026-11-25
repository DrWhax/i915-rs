// SPDX-License-Identifier: MIT

//! A client's GPU address space: four-level page tables in which every
//! address resolves to a scratch page, except where a buffer is bound.
//!
//! Invariant that memory safety rests on: every entry that does not point at
//! the scratch page points into a buffer held alive by `bound` or `retired`.
//! Retired buffers are released only after the engine has been idle and its
//! translation cache invalidated (see [`Vm::reap`]).

use kernel::{
    device::{
        Bound,
        Device, //
    },
    dma::Coherent,
    io::{
        io_read,
        io_write, //
    },
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{
            ordering::Relaxed,
            AtomicFlag, //
        }, //
    }, //
};

use crate::{
    gem::Bo,
    regs::*, //
};

/// GPU address of the first bindable page.
pub(crate) const VA_BASE: u64 = 1 << 32;
/// Pages of GPU address space a client can bind buffers in (1 GiB).
pub(crate) const VA_PAGES: u32 = 1 << 18;

const ENTRIES: usize = 512;
// Pages of the table memory.
const PML4: usize = 0;
const PDP: usize = 1;
const PD: usize = 2;
const SCRATCH_PDP: usize = 3;
const SCRATCH_PD: usize = 4;
const SCRATCH_PT: usize = 5;
const SCRATCH: usize = 6;
const TABLES: usize = 7;
const TABLE_COUNT: usize = VA_PAGES as usize / ENTRIES;

struct Binding {
    bo: ARef<Bo>,
    /// The client's handle for the buffer, once it has one. Batches are
    /// submitted by handle, and only handles recorded here are accepted: the
    /// DRM core can put objects that are not ours into a file's handle table
    /// (dumb buffers, imported dma-bufs), and those must never be taken for
    /// one of our buffers.
    handle: Option<u32>,
    page: u32,
    pages: u32,
}

/// Most buffers a client can have bound at a time. Bounds the bookkeeping
/// (linear scans) and the kernel memory it takes.
pub(crate) const MAX_BUFFERS: usize = 4096;

/// Set when a GPU could not be reset and may still be running: from then on
/// no memory it could reach is ever released (see [`wedged`]).
static WEDGED: AtomicFlag = AtomicFlag::new(false);

/// Records that a GPU may be running out of control.
pub(crate) fn set_wedged() {
    WEDGED.store(true, Relaxed);
}

/// True once a GPU could not be reset. Buffers and page tables are then
/// leaked instead of freed: a GPU that still runs must not find them reused.
pub(crate) fn wedged() -> bool {
    WEDGED.load(Relaxed)
}

pub(crate) struct Vm {
    tables: Coherent<[u64]>,
    /// Unused ranges of the address space, as (first page, pages).
    free: KVec<(u32, u32)>,
    bound: KVec<Binding>,
    retired: KVec<Binding>,
}

impl Vm {
    pub(crate) fn new(dev: &Device<Bound>) -> Result<Self> {
        let tables = Coherent::<u64>::zeroed_slice(dev, (TABLES + TABLE_COUNT) * ENTRIES, GFP_KERNEL_ACCOUNT)?;
        let mut free = KVec::new();
        free.push((0, VA_PAGES), GFP_KERNEL)?;
        let vm = Self { tables, free, bound: KVec::new(), retired: KVec::new() };

        // Everything resolves to the scratch page until a buffer is bound.
        let scratch = vm.scratch_pte();
        vm.fill(SCRATCH_PT, scratch)?;
        vm.fill(SCRATCH_PD, vm.table_entry(SCRATCH_PT))?;
        vm.fill(SCRATCH_PDP, vm.table_entry(SCRATCH_PD))?;
        vm.fill(PML4, vm.table_entry(SCRATCH_PDP))?;
        vm.fill(PDP, vm.table_entry(SCRATCH_PD))?;
        vm.fill(PD, vm.table_entry(SCRATCH_PT))?;
        for table in 0..TABLE_COUNT {
            vm.fill(TABLES + table, scratch)?;
        }
        // The bindable gigabyte: one directory, starting at VA_BASE.
        let first_directory = (VA_BASE >> 30) as usize;
        for table in 0..TABLE_COUNT {
            vm.write(PD, table, vm.table_entry(TABLES + table))?;
        }
        vm.write(PDP, first_directory, vm.table_entry(PD))?;
        vm.write(PML4, 0, vm.table_entry(PDP))?;
        Ok(vm)
    }

    fn page_address(&self, page: usize) -> u64 {
        self.tables.dma_address() + (page * PAGE) as u64
    }

    fn table_entry(&self, page: usize) -> u64 {
        self.page_address(page) | PTE_PRESENT_RW
    }

    fn scratch_pte(&self) -> u64 {
        self.page_address(SCRATCH) | PTE_PRESENT_RW | PTE_CACHED
    }

    fn write(&self, page: usize, index: usize, value: u64) -> Result {
        io_write!(self.tables, [try: page * ENTRIES + index], value);
        Ok(())
    }

    fn fill(&self, page: usize, value: u64) -> Result {
        for index in 0..ENTRIES {
            self.write(page, index, value)?;
        }
        Ok(())
    }

    /// Bus address of the top-level table, for the context image.
    pub(crate) fn pml4(&self) -> u64 {
        self.page_address(PML4)
    }

    /// GPU address of a page of the bindable range.
    pub(crate) fn address(page: u32) -> u64 {
        VA_BASE + ((page as u64) << 12)
    }

    /// Reserves `pages` of address space; returns the first page.
    pub(crate) fn reserve(&mut self, pages: u32) -> Result<u32> {
        // First fit by address keeps the space compact.
        let slot = self
            .free
            .iter()
            .enumerate()
            .filter(|(_, &(_, free))| free >= pages)
            .min_by_key(|(_, &(start, _))| start)
            .map(|(slot, _)| slot)
            .ok_or(ENOSPC)?;
        let (start, free) = self.free[slot];
        if free == pages {
            self.free.remove(slot).map_err(|_| EINVAL)?;
        } else {
            self.free[slot] = (start + pages, free - pages);
        }
        Ok(start)
    }

    /// Gives back address space from [`Vm::reserve`].
    pub(crate) fn unreserve(&mut self, mut start: u32, mut pages: u32) {
        // Merge with free neighbours.
        while let Some(slot) =
            self.free.iter().position(|&(s, p)| s + p == start || start + pages == s)
        {
            let Ok((s, p)) = self.free.remove(slot) else { break };
            start = start.min(s);
            pages += p;
        }
        // On allocation failure the range is lost to this client, which is safe.
        let _ = self.free.push((start, pages), GFP_KERNEL);
    }

    fn set_scratch(&self, page: u32, pages: u32) {
        let scratch = self.scratch_pte();
        for index in page as usize..(page + pages) as usize {
            // In range by construction: `page + pages <= VA_PAGES`.
            let _ = self.write(TABLES, index, scratch);
        }
    }

    /// Makes `bo` reachable by the GPU at the range reserved for it.
    pub(crate) fn bind(&mut self, dev: &Device<Bound>, bo: ARef<Bo>, page: u32, pages: u32) -> Result {
        if page.checked_add(pages).is_none_or(|end| end > VA_PAGES) {
            return Err(EINVAL);
        }
        if self.bound.len() >= MAX_BUFFERS {
            return Err(ENOSPC);
        }
        self.bound.reserve(1, GFP_KERNEL)?;
        // Room to retire every bound buffer later without allocating.
        self.retired.reserve(self.bound.len() + 1, GFP_KERNEL)?;
        let mut index = page as usize;
        let end = (page + pages) as usize;
        let mapped = (|| -> Result {
            for entry in bo.sg_table(dev)?.iter() {
                let mut address = entry.dma_address();
                let mut left = entry.dma_len();
                while left >= PAGE as u64 && index < end {
                    self.write(TABLES, index, address | PTE_PRESENT_RW | PTE_CACHED)?;
                    address += PAGE as u64;
                    left -= PAGE as u64;
                    index += 1;
                }
            }
            // The buffer must cover its whole range.
            if index == end { Ok(()) } else { Err(EINVAL) }
        })();
        let binding = Binding { bo, handle: None, page, pages };
        if let Err(e) = mapped {
            // Some entries may have been written, and a batch of this client
            // may be running: the buffer has to wait for the next reap like
            // any other that is taken away.
            self.set_scratch(page, pages);
            self.retire(binding);
            return Err(e);
        }
        // Cannot fail: capacity was reserved above.
        if let Err(unpushed) = self.bound.push_within_capacity(binding) {
            self.retire(unpushed.0);
            return Err(ENOMEM);
        }
        Ok(())
    }

    fn retire(&mut self, binding: Binding) {
        // Room was reserved when the buffer was bound. Should that ever not
        // hold, leak the buffer: releasing it now could leave the engine with
        // a translation to freed memory.
        if let Err(unpushed) = self.retired.push_within_capacity(binding) {
            core::mem::forget(unpushed);
        }
    }

    /// Records the handle the client got for the buffer bound at `page`.
    pub(crate) fn set_handle(&mut self, page: u32, handle: u32) {
        if let Some(binding) = self.bound.iter_mut().find(|b| b.page == page) {
            binding.handle = Some(handle);
        }
    }

    /// GPU address and size in bytes of the buffer this client holds as
    /// `handle`, if it is one of ours and still bound.
    pub(crate) fn lookup(&self, handle: u32) -> Option<(u64, usize)> {
        self.bound
            .iter()
            .find(|b| b.handle == Some(handle))
            .map(|b| (Self::address(b.page), b.pages as usize * PAGE))
    }

    /// Takes the buffer bound at `page` away from the GPU. Its memory stays
    /// allocated until [`Vm::reap`], because the engine may still hold
    /// translations to it.
    pub(crate) fn unbind(&mut self, bo: &Bo) {
        // By identity: the same address range may since have gone to another buffer.
        let Some(slot) = self.bound.iter().position(|b| core::ptr::eq(&*b.bo, bo)) else { return };
        let Ok(binding) = self.bound.remove(slot) else { return };
        self.set_scratch(binding.page, binding.pages);
        self.retire(binding);
    }

    /// Like [`Vm::unbind`], for a buffer that has no handle yet.
    pub(crate) fn unbind_page(&mut self, page: u32) {
        let Some(slot) = self.bound.iter().position(|b| b.page == page && b.handle.is_none()) else { return };
        let Ok(binding) = self.bound.remove(slot) else { return };
        self.set_scratch(binding.page, binding.pages);
        self.retire(binding);
    }

    pub(crate) fn has_retired(&self) -> bool {
        !self.retired.is_empty()
    }

    /// Releases unbound buffers. The caller guarantees that the engine is
    /// idle and that its translation cache was invalidated since.
    pub(crate) fn reap(&mut self) {
        if wedged() {
            return;
        }
        while let Some(binding) = self.retired.pop() {
            self.unreserve(binding.page, binding.pages);
        }
    }

    /// Gives up every buffer and the page tables without freeing them. For
    /// when a GPU that could not be reset may still be using them.
    pub(crate) fn leak(self) {
        core::mem::forget(self);
    }

    fn read(&self, page: usize, index: usize) -> Result<u64> {
        Ok(io_read!(self.tables, [try: page * ENTRIES + index]))
    }

    /// Verifies that the tables are exactly what this code wrote: the fixed
    /// upper levels, and at the lowest level each bound buffer's pages and
    /// the scratch page everywhere else. `EIO` if anything differs.
    pub(crate) fn self_check(&self, dev: &Device<Bound>) -> Result {
        let expect = |page: usize, index: usize, value: u64| -> Result {
            if self.read(page, index)? == value { Ok(()) } else { Err(EIO) }
        };
        let first_directory = (VA_BASE >> 30) as usize;
        for index in 0..ENTRIES {
            expect(SCRATCH_PT, index, self.scratch_pte())?;
            expect(SCRATCH_PD, index, self.table_entry(SCRATCH_PT))?;
            expect(SCRATCH_PDP, index, self.table_entry(SCRATCH_PD))?;
            expect(PML4, index, self.table_entry(if index == 0 { PDP } else { SCRATCH_PDP }))?;
            expect(PDP, index, self.table_entry(if index == first_directory { PD } else { SCRATCH_PD }))?;
            expect(PD, index, self.table_entry(TABLES + index))?;
        }
        // Lowest level: walk the address space in order of the bound buffers.
        let mut index = 0usize;
        loop {
            let next = self.bound.iter().filter(|b| b.page as usize >= index).min_by_key(|b| b.page);
            let gap_end = next.map_or(VA_PAGES as usize, |b| b.page as usize);
            while index < gap_end {
                expect(TABLES, index, self.scratch_pte())?;
                index += 1;
            }
            let Some(binding) = next else { break };
            let end = (binding.page + binding.pages) as usize;
            for entry in binding.bo.sg_table(dev)?.iter() {
                let mut address = entry.dma_address();
                let mut left = entry.dma_len();
                while left >= PAGE as u64 && index < end {
                    expect(TABLES, index, address | PTE_PRESENT_RW | PTE_CACHED)?;
                    address += PAGE as u64;
                    left -= PAGE as u64;
                    index += 1;
                }
            }
            if index != end {
                return Err(EIO);
            }
        }
        Ok(())
    }

    /// The buffer bound at `page`.
    pub(crate) fn bound_object(&self, page: u32) -> Option<ARef<Bo>> {
        self.bound.iter().find(|b| b.page == page).map(|b| b.bo.clone())
    }
}

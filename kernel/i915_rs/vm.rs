// SPDX-License-Identifier: MIT

//! A client's GPU address space: four-level page tables over 48 bits in
//! which every address resolves to a scratch page, except where a buffer is
//! bound. Table pages are made as addresses come into use.
//!
//! Invariant that memory safety rests on: every entry that does not point at
//! the scratch page points into a buffer held alive by `bound` or `retired`.
//! Retired buffers are released only after the engines have been idle and
//! their translation caches invalidated (see [`Vm::reap`]).

use kernel::{
    device::{
        Bound,
        Device, //
    },
    dma::Coherent,
    drm::gem::BaseObject,
    io::io_write,
    prelude::*,
    rbtree::RBTree,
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

const ENTRIES: usize = 512;
/// Bytes of address space: 48 bits.
pub(crate) const VA_SIZE: u64 = 1 << 48;
/// Most buffers a client can have bound at a time.
pub(crate) const MAX_BOUND: usize = 1 << 16;
/// Most page-table pages a client's address space can grow to (256 MiB of
/// tables, which map 128 GiB even if every buffer sits in a region of its
/// own). Without a limit, buffers scattered over the address space would
/// make the driver allocate tables without end.
const MAX_TABLES: usize = 1 << 16;
/// Hung batches after which a client is banned.
const MAX_HANGS: u32 = 3;

/// Set when a GPU could not be reset and may still be running: from then on
/// no memory it could reach is ever released (see [`wedged`]).
static WEDGED: AtomicFlag = AtomicFlag::new(false);

/// Records that a GPU may be running out of control.
pub(crate) fn set_wedged() {
    WEDGED.store(true, Relaxed);
}

/// Records that the GPU is under control again (it was reset successfully).
pub(crate) fn clear_wedged() {
    WEDGED.store(false, Relaxed);
}

/// True once a GPU could not be reset. Buffers and page tables are then
/// leaked instead of freed: a GPU that still runs must not find them reused.
pub(crate) fn wedged() -> bool {
    WEDGED.load(Relaxed)
}

/// One page of a page table, with the tables its entries lead to.
struct Table {
    entries: Coherent<[u64]>,
    /// Empty for the lowest level.
    children: KVec<Option<KBox<Table>>>,
    /// In a table of the second-lowest level: which entries map 2 MiB
    /// themselves (a bit per entry).
    huge: [u64; ENTRIES / 64],
}

impl Table {
    /// A table whose every entry is `fill`.
    fn new(dev: &Device<Bound>, fill: u64, leaf: bool) -> Result<Self> {
        // (Two pages: the table and the list of its children.)
        crate::gem::take(2)?;
        let entries = match Coherent::<u64>::zeroed_slice(dev, ENTRIES, GFP_KERNEL_ACCOUNT) {
            Ok(entries) => entries,
            Err(e) => {
                crate::gem::give(2);
                return Err(e.into());
            }
        };
        // (From here on, dropping the table gives the pages back.)
        let mut table = Self { entries, children: KVec::new(), huge: [0; ENTRIES / 64] };
        for i in 0..ENTRIES {
            io_write!(table.entries, [try: i], fill);
        }
        if !leaf {
            for _ in 0..ENTRIES {
                table.children.push(None, GFP_KERNEL_ACCOUNT)?;
            }
        }
        Ok(table)
    }

    fn address(&self) -> u64 {
        self.entries.dma_address() | PTE_PRESENT_RW
    }

    fn set(&self, index: usize, value: u64) -> Result {
        io_write!(self.entries, [try: index], value);
        Ok(())
    }

    fn is_huge(&self, index: usize) -> bool {
        self.huge[index / 64] >> (index % 64) & 1 == 1
    }

    fn mark_huge(&mut self, index: usize, huge: bool) {
        self.huge[index / 64] &= !(1 << (index % 64));
        self.huge[index / 64] |= (huge as u64) << (index % 64);
    }
}

/// Holds an `ARef<Bo>` while its pages are referenced by a PPGTT or awaiting
/// TLB invalidation in `Vm::retired`, keeping `BoData::gpu_refs` > 0 so the
/// memory-pressure shrinker never purges GPU-reachable pages.
struct GpuPinned(ARef<Bo>);

impl GpuPinned {
    fn new(bo: ARef<Bo>) -> Self {
        bo.inc_gpu_ref();
        Self(bo)
    }

    fn size(&self) -> usize {
        self.0.size()
    }
}

impl Drop for GpuPinned {
    fn drop(&mut self) {
        self.0.dec_gpu_ref();
    }
}

struct Binding {
    bo: GpuPinned,
    /// First address and number of pages, when bound.
    at: Option<(u64, u64)>,
}

impl Drop for Table {
    fn drop(&mut self) {
        crate::gem::give(2);
    }
}

pub(crate) struct Vm {
    root: Table,
    /// What unmapped addresses resolve to, level by level: a page, and
    /// tables that lead to it.
    scratch: [Coherent<[u64]>; 4],
    /// The client's buffers, by the address of their object.
    bound: RBTree<usize, Binding>,
    /// Currently mapped GPU virtual ranges, keyed by `end_va -> (start_va, bo_key)`.
    /// All intervals in `by_end` are pairwise disjoint, enabling O(log N) overlap eviction
    /// when userspace (e.g. Mesa softpin BO cache) reassigns a VA before moving/closing an old BO.
    by_end: RBTree<u64, (u64, usize)>,
    count: usize,
    tables: usize,
    retired: KVec<GpuPinned>,
    /// Jobs accepted for this address space, and how many of them are done.
    submitted: u64,
    completed: u64,
    /// Buffers the client closed while jobs were pending, each with the
    /// number of jobs accepted by then: it is unbound once those are done.
    closing: KVec<(usize, u64)>,
    /// How many of the client's batches had to be stopped by a reset.
    hangs: u32,
    /// Set when the client has closed the device.
    abandoned: bool,
    /// Pages of the buffers in `retired`, and whether the engine has been
    /// asked to stop for their release.
    retired_pages: usize,
    listed: bool,
    /// Incremented whenever any page-table entry is modified (bind/move/clear).
    generation: u64,
}

fn key(bo: &Bo) -> usize {
    core::ptr::from_ref(bo) as usize
}

impl Vm {
    pub(crate) fn new(dev: &Device<Bound>) -> Result<Self> {
        let page = || Coherent::<u64>::zeroed_slice(dev, ENTRIES, GFP_KERNEL_ACCOUNT);
        let scratch = [page()?, page()?, page()?, page()?];
        // Level 0 is the data page; each level above points at the one below.
        let pte = scratch[0].dma_address() | PTE_PRESENT_RW | PTE_CACHED;
        for i in 0..ENTRIES {
            io_write!(scratch[1], [try: i], pte);
            io_write!(scratch[2], [try: i], scratch[1].dma_address() | PTE_PRESENT_RW);
            io_write!(scratch[3], [try: i], scratch[2].dma_address() | PTE_PRESENT_RW);
        }
        let root = Table::new(dev, scratch[3].dma_address() | PTE_PRESENT_RW, false)?;
        Ok(Self { root, scratch, bound: RBTree::new(), by_end: RBTree::new(), count: 0, tables: 0, retired: KVec::new(), submitted: 0, completed: 0, closing: KVec::new(), hangs: 0, abandoned: false, retired_pages: 0, listed: false, generation: 1 })
    }

    /// Monotonic counter bumped whenever page tables are modified.
    pub(crate) fn generation(&self) -> u64 {
        self.generation
    }

    /// The entry every slot of a table at `level` starts out with
    /// (level 1 is the lowest table).
    fn empty(&self, level: usize) -> u64 {
        let flags = if level == 1 { PTE_PRESENT_RW | PTE_CACHED } else { PTE_PRESENT_RW };
        self.scratch[level - 1].dma_address() | flags
    }

    /// Bus address of the top-level table, for the context image.
    pub(crate) fn pml4(&self) -> u64 {
        self.root.entries.dma_address()
    }

    /// The table covering `address` that is `levels` below the top (3: the
    /// lowest, with an entry per page; 2: the one above, with an entry per
    /// 2 MiB), made if `dev` is given.
    fn walk(&mut self, dev: Option<&Device<Bound>>, address: u64, levels: usize) -> Result<Option<&mut Table>> {
        let fills = [self.empty(3), self.empty(2), self.empty(1)];
        let mut table = &mut self.root;
        for (step, shift) in [39u32, 30, 21].into_iter().enumerate().take(levels) {
            let index = (address >> shift) as usize % ENTRIES;
            if step == 2 && table.is_huge(index) {
                // The way down is through an entry that maps 2 MiB itself:
                // that mapping ends here, whatever it was for.
                table.mark_huge(index, false);
                let below = table.children[index].as_ref().map_or(fills[step], |child| child.address());
                table.set(index, below)?;
            }
            if table.children[index].is_none() {
                let Some(dev) = dev else { return Ok(None) };
                if self.tables >= MAX_TABLES {
                    return Err(ENOSPC);
                }
                self.tables += 1;
                let child = KBox::new(Table::new(dev, fills[step], step == 2)?, GFP_KERNEL)?;
                table.set(index, child.address())?;
                table.children[index] = Some(child);
            }
            table = match &mut table.children[index] {
                Some(child) => child,
                None => return Err(EINVAL),
            };
        }
        Ok(Some(table))
    }

    /// Points `pages` pages from `address` on at the scratch page again.
    fn clear(&mut self, address: u64, pages: u64) {
        self.generation = self.generation.wrapping_add(1);
        let (scratch, scratch_table) = (self.empty(1), self.empty(2));
        let end = address + pages * PAGE as u64;
        let mut at = address;
        while at < end {
            // Where `bind` may have mapped 2 MiB with one entry.
            if at % HUGE == 0 && end - at >= HUGE {
                if let Ok(Some(directory)) = self.walk(None, at, 2) {
                    let index = (at >> 21) as usize % ENTRIES;
                    if directory.is_huge(index) {
                        directory.mark_huge(index, false);
                        let below = directory.children[index].as_ref().map_or(scratch_table, |child| child.address());
                        let _ = directory.set(index, below);
                        at += HUGE;
                        continue;
                    }
                }
            }
            // One lookup per table: its entries cover 2 MiB.
            let mut index = (at >> 12) as usize % ENTRIES;
            let table = self.walk(None, at, 3).ok().flatten();
            while at < end && index < ENTRIES {
                if let Some(table) = &table {
                    let _ = table.set(index, scratch);
                }
                at += PAGE as u64;
                index += 1;
            }
        }
    }

    /// Makes `bo` reachable by the GPU at `address`. A buffer already bound
    /// elsewhere moves. The caller holds the engines idle.
    pub(crate) fn bind(&mut self, dev: &Device<Bound>, bo: &ARef<Bo>, address: u64, size: usize) -> Result {
        let pages = (size / PAGE) as u64;
        let end = address.checked_add(size as u64).ok_or(EINVAL)?;
        if address % PAGE as u64 != 0 || pages == 0 || end > VA_SIZE {
            return Err(EINVAL);
        }
        if bo.is_purged() {
            return Err(EINVAL);
        }
        // The client uses the buffer (again, perhaps through another
        // handle): a pending close no longer applies.
        let this_key = key(bo);
        self.closing.retain(|(closing, _)| *closing != this_key);
        match self.bound.get(&this_key).map(|b| b.at) {
            Some(Some(at)) if at == (address, pages) => return Ok(()),
            Some(Some((old, old_pages))) => {
                self.by_end.remove(&(old + old_pages * PAGE as u64));
                self.clear(old, old_pages);
                if let Some(binding) = self.bound.get_mut(&this_key) {
                    binding.at = None;
                }
            }
            Some(None) => {}
            None => {
                // Buffers given up but not yet released count as well: they
                // are still pinned.
                if self.count + self.retired.len() >= MAX_BOUND {
                    return Err(ENOSPC);
                }
                // Room to retire every buffer later without allocating.
                self.retired.reserve(self.count + 1, GFP_KERNEL)?;
                self.closing.reserve(self.count + 1, GFP_KERNEL)?;
                self.bound
                    .try_create_and_insert(this_key, Binding { bo: GpuPinned::new(bo.clone()), at: None }, GFP_KERNEL)?;
                // Re-check after incrementing `gpu_refs` so a concurrent shrinker
                // cannot have transitioned `bo` to PURGING/PURGED in between.
                if bo.is_purged() {
                    self.bound.remove(&this_key);
                    return Err(EINVAL);
                }
                self.count += 1;
            }
        }
        // Evict any other bound buffer (whether pending-close or still open in
        // Mesa's softpin BO cache) whose old VA overlaps `[address .. end)`.
        // Without this, a later move or close of that old buffer would clear
        // the new buffer's live page-table entries out from under the GPU!
        while let Some((other_end, other_key)) = self
            .by_end
            .cursor_lower_bound(&(address + 1))
            .map(|c| (*c.current().0, *c.current().1))
            .filter(|&(_, (other_at, _))| other_at < end)
            .map(|(other_end, (_, other_key))| (other_end, other_key))
        {
            self.by_end.remove(&other_end);
            let mut was_closing = false;
            let mut ci = 0;
            while ci < self.closing.len() {
                if self.closing[ci].0 == other_key {
                    let _ = self.closing.remove(ci);
                    was_closing = true;
                } else {
                    ci += 1;
                }
            }
            if was_closing {
                self.unbind_key(other_key);
            } else if let Some(binding) = self.bound.get_mut(&other_key) {
                if let Some((old_at, old_pages)) = binding.at.take() {
                    self.clear(old_at, old_pages);
                }
            }
        }
        let mapped = (|| -> Result {
            let mut at = address;
            // Getting at the buffer's pages pins them, for as long as the
            // buffer lives.
            bo.pin(size / PAGE)?;
            for entry in bo.sg_table(dev)?.iter() {
                let mut bus = entry.dma_address();
                let mut left = entry.dma_len();
                while left >= PAGE as u64 && at < end {
                    // 2 MiB of memory in one piece, at an address the
                    // tables can map with a single entry: the engines then
                    // need one translation for it instead of 512.
                    if at % HUGE == 0 && bus % HUGE == 0 && left >= HUGE && end - at >= HUGE {
                        let directory = self.walk(Some(dev), at, 2)?.ok_or(ENOMEM)?;
                        let index = (at >> 21) as usize % ENTRIES;
                        directory.set(index, bus | PTE_PRESENT_RW | PDE_HUGE)?;
                        directory.mark_huge(index, true);
                        bus += HUGE;
                        left -= HUGE;
                        at += HUGE;
                        continue;
                    }
                    // One lookup per table: its entries cover 2 MiB.
                    let table = self.walk(Some(dev), at, 3)?.ok_or(ENOMEM)?;
                    let mut index = (at >> 12) as usize % ENTRIES;
                    while left >= PAGE as u64 && at < end && index < ENTRIES {
                        table.set(index, bus | PTE_PRESENT_RW | PTE_CACHED)?;
                        bus += PAGE as u64;
                        left -= PAGE as u64;
                        at += PAGE as u64;
                        index += 1;
                    }
                }
            }
            // The buffer must cover its whole range.
            if at == end { Ok(()) } else { Err(EINVAL) }
        })();
        if let Err(e) = mapped {
            self.clear(address, pages);
            return Err(e);
        }
        if let Err(e) = self.by_end.try_create_and_insert(end, (address, this_key), GFP_KERNEL_ACCOUNT) {
            self.clear(address, pages);
            return Err(e.into());
        }
        if let Some(binding) = self.bound.get_mut(&this_key) {
            binding.at = Some((address, pages));
        }
        self.generation = self.generation.wrapping_add(1);
        Ok(())
    }

    /// Takes `bo` away from the GPU. Its memory stays allocated until
    /// [`Vm::reap`], because an engine may still hold translations to it.
    pub(crate) fn unbind(&mut self, bo: &Bo) {
        self.unbind_key(key(bo));
    }

    /// The client closed its handle to `bo`. The GPU loses the buffer now,
    /// or, if jobs are pending that may use it, when those are done.
    pub(crate) fn close(&mut self, bo: &Bo) {
        if self.submitted == self.completed {
            self.unbind(bo);
        } else if self.bound.get(&key(bo)).is_some() {
            // Room was reserved when the buffer was bound; without room the
            // buffer simply stays bound for as long as the address space lives.
            let _ = self.closing.push_within_capacity((key(bo), self.submitted));
        }
    }

    /// A job for this address space was accepted.
    pub(crate) fn job_submitted(&mut self) {
        self.submitted += 1;
    }

    /// The oldest pending job of this address space is done (or will never
    /// run). Called with the engines idle.
    pub(crate) fn job_done(&mut self) {
        self.completed += 1;
        let completed = self.completed;
        let mut i = 0;
        while i < self.closing.len() {
            if self.closing[i].1 <= completed {
                if let Ok((closed, _)) = self.closing.remove(i) {
                    self.unbind_key(closed);
                }
            } else {
                i += 1;
            }
        }
    }

    /// One of the client's batches had to be stopped by a reset.
    pub(crate) fn note_hang(&mut self) {
        self.hangs = self.hangs.saturating_add(1);
    }

    /// True once the client's batches have hung so often that it gets to
    /// run no more: each hang holds up every other client for seconds.
    pub(crate) fn banned(&self) -> bool {
        self.hangs >= MAX_HANGS
    }

    /// The client closed the device: what it still has pending need not run.
    pub(crate) fn abandon(&mut self) {
        self.abandoned = true;
    }

    pub(crate) fn abandoned(&self) -> bool {
        self.abandoned
    }

    /// Jobs accepted and not yet done.
    pub(crate) fn pending(&self) -> u64 {
        self.submitted - self.completed
    }

    fn unbind_key(&mut self, key: usize) {
        let Some(binding) = self.bound.remove(&key) else { return };
        self.count -= 1;
        if let Some((address, pages)) = binding.at {
            self.by_end.remove(&(address + pages * PAGE as u64));
            self.clear(address, pages);
        }
        // Room was reserved when the buffer was first bound. Should that
        // ever not hold, leak the buffer: releasing it now could leave an
        // engine with a translation to freed memory.
        self.retired_pages += binding.bo.size() / PAGE;
        if let Err(unpushed) = self.retired.push_within_capacity(binding.bo) {
            core::mem::forget(unpushed);
        }
    }

    pub(crate) fn has_retired(&self) -> bool {
        !self.retired.is_empty()
    }

    /// Releases unbound buffers. The caller guarantees that the engines are
    /// idle and that their translation caches were invalidated since.
    pub(crate) fn reap(&mut self) {
        if wedged() {
            return;
        }
        self.retired.clear();
        self.retired_pages = 0;
    }

    /// True, once, when so many buffers (or so much memory) wait for their
    /// release that the engines should stop for it. They are otherwise
    /// released when the engines happen to be idle.
    pub(crate) fn wants_reap(&mut self) -> bool {
        let crowded = self.retired.len() >= 64 || self.retired_pages >= (64 << 20) / PAGE;
        let ask = crowded && !self.listed;
        self.listed |= ask;
        ask
    }

    /// True, once, if this address space has any retired buffers waiting for TLB
    /// invalidation and is not already queued on the engine's reap list.
    pub(crate) fn mark_reap(&mut self) -> bool {
        let ask = !self.retired.is_empty() && !self.listed;
        self.listed |= ask;
        ask
    }

    /// The engines have stopped for this address space (or will not).
    pub(crate) fn reaped(&mut self) {
        self.listed = false;
    }
}

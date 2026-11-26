//! The Intel Gen12 video engine, driven directly: power, reset, page tables,
//! one logical ring context, execlists submission and completion. No kernel
//! GPU driver and no GPU firmware are involved.
//!
//! Register and context layouts follow Intel's public documentation and the
//! i915 driver (v6.12), which served as the reference.
//!
//! Isolation: decode buffers are the only memory mapped into the engine's
//! per-process address space; every other address there resolves to a scratch
//! page. Page tables, the context and the ring are reachable only through the
//! global GTT, which unprivileged batches cannot address.

use super::raw::{Arena, Irq, Mmio, Vfio, PAGE};
use std::io;
use std::time::{Duration, Instant};

/// Video decode engine 0.
const VCS0: usize = 0x1c0000;
const RING_TAIL: usize = VCS0 + 0x30;
const RING_HEAD: usize = VCS0 + 0x34;
const RING_HWS_PGA: usize = VCS0 + 0x80;
const RING_MI_MODE: usize = VCS0 + 0x9c;
const RING_RESET_CTL: usize = VCS0 + 0xd0;
const RING_MODE: usize = VCS0 + 0x29c;
const RING_CONTEXT_STATUS_PTR: usize = VCS0 + 0x3a0;
const RING_EXECLIST_SQ_CONTENTS: usize = VCS0 + 0x510;
const RING_EXECLIST_CONTROL: usize = VCS0 + 0x550;
const STOP_RING: u32 = 1 << 8;

const FORCEWAKE_GT: usize = 0xa188;
const FORCEWAKE_ACK_GT: usize = 0x130044;
const FORCEWAKE_MEDIA_VDBOX0: usize = 0xa540;
const FORCEWAKE_ACK_MEDIA_VDBOX0: usize = 0xd50;
const RC_CONTROL: usize = 0xa090;
/// Frequency: software request, control, and the capability register.
const RPNSWREQ: usize = 0xa008;
const RP_CONTROL: usize = 0xa024;
const RP_IDLE_HYSTERESIS: usize = 0xa070;
const RPSTAT: usize = 0xa01c;
const RP_STATE_CAP: usize = 0x145998;
const GDRST: usize = 0x941c;
const GRDOM_FULL: u32 = 1 << 0;
const GRDOM_MEDIA: u32 = 1 << 5;
const PAT_INDEX: usize = 0x4800;
const GFX_FLSH_CNTL: usize = 0x101008;
const GLOBAL_MOCS: usize = 0x4000;
/// Translation cache invalidation for the video decode engines; bit n is engine n.
const VD_TLB_INV_CR: usize = 0xcedc;
// Interrupts (the scheme introduced with generation 11).
const GFX_MSTR_IRQ: usize = 0x190010;
const GT_INTR_DW1: usize = 0x19001c;
const VCS_VECS_INTR_ENABLE: usize = 0x190034;
const INTR_IDENTITY_REG1: usize = 0x190064;
const IIR_REG_SELECTOR1: usize = 0x190074;
const VCS0_VCS1_INTR_MASK: usize = 0x1900a8;
const RING_IMR: usize = VCS0 + 0xa8;
/// The engine switched contexts: raised when ours starts and when it is done.
const CONTEXT_SWITCH: u32 = 1 << 8;
/// Clock gating control of the video engine; bit 22 keeps one unit's clock on.
const VDBOX_CGCTL3F10: usize = VCS0 + 0x3f10;

/// Memory object control table for this generation, as i915 programs it:
/// (index, value); every other entry gets the value of index 2. Batches
/// select an entry per buffer through the "attribute" words of their commands.
const MOCS: [(usize, u32); 30] = [
    (2, 0x37), (3, 0x05), (4, 0x05), (5, 0x37), (6, 0x17), (7, 0x17), (8, 0x27), (9, 0x27),
    (10, 0x77), (11, 0x77), (12, 0x57), (13, 0x57), (14, 0x67), (15, 0x67), (16, 0x4005), (17, 0x4005),
    (18, 0x60037), (19, 0x737), (20, 0x337), (21, 0x137), (22, 0x3b7), (23, 0x7b7),
    (48, 0x37), (49, 0x05), (50, 0x37), (51, 0x05), (60, 0x37), (61, 0x05), (62, 0x37), (63, 0x37),
];

/// Where the global GTT's entries sit in BAR 0, and where in the global
/// address space we put our three objects (far from anything firmware set up).
const GGTT_PTES: usize = 8 << 20;
pub const GGTT_BASE: u64 = 0x8000_0000;
/// Entries in the global GTT: the upper 8 MiB of BAR 0, eight bytes each.
const GGTT_ENTRIES: usize = (8 << 20) / 8;
/// Twelve slots naming registers that unprivileged batches may write.
const RING_FORCE_TO_NONPRIV: usize = VCS0 + 0x4d0;

/// GPU virtual address of the arena's first byte. The arena is mapped
/// linearly from here, page by page, as buffers are allocated.
pub const VA_BASE: u64 = 1 << 32;

/// Bus address the arena is mapped at when an IOMMU sits in front of the GPU.
const IOVA_BASE: u64 = 1 << 32;
/// Step in which the arena is made reachable behind an IOMMU.
const GROWTH: usize = 32 << 20;

/// The growth step: `VDEC_ARENA_STEP_MB` megabytes if set (rounded up to a
/// multiple of 2 MiB), else [`GROWTH`].
fn growth_step() -> usize {
    let chosen = std::env::var("VDEC_ARENA_STEP_MB").ok().and_then(|v| v.parse::<usize>().ok());
    chosen.map_or(GROWTH, |mb| (mb.clamp(2, 4096) << 20).next_multiple_of(2 << 20))
}

const CONTEXT_PAGES: usize = 8;
const RING_PAGES: usize = 4;
/// Status page slots (in 32-bit words): completion marker, and the context
/// status buffer with its write index.
const HWSP_SEQNO: usize = 0x40;
const HWSP_CSB: usize = 0x10;
const HWSP_CSB_WRITE: usize = 0x2f;
const CSB_ENTRIES: u32 = 12;

const PTE_PRESENT_RW: u64 = 0b11;
/// Page attribute index 4: write-back.
const PTE_CACHED: u64 = 1 << 7;

fn masked_enable(bit: u32) -> u32 {
    bit << 16 | bit
}
fn masked_disable(bit: u32) -> u32 {
    bit << 16
}

fn timeout(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::TimedOut, format!("GPU: timed out waiting for {what}"))
}

fn wait_for(limit: Duration, what: &str, mut done: impl FnMut() -> bool) -> io::Result<()> {
    let start = Instant::now();
    let mut spins = 0u32;
    while !done() {
        if start.elapsed() > limit {
            return Err(timeout(what));
        }
        spins += 1;
        if spins > 2000 {
            std::thread::sleep(Duration::from_micros(20));
        } else {
            std::hint::spin_loop();
        }
    }
    Ok(())
}

pub struct Gpu {
    // Field order matters on drop: the memory goes back before the device
    // lock inside `mmio` is released and the next driver instance starts.
    arena: Arena,
    mmio: Mmio,
    /// The VFIO handles, when the device is held through VFIO.
    vfio: Option<Vfio>,
    /// The device's interrupt; without one we poll.
    irq: Option<Irq>,
    hwsp: usize,
    context: usize,
    ring: usize,
    scratch: usize,
    pml4: usize,
    /// Leaf page tables, one per 2 MiB of arena, consecutive.
    tables: usize,
    /// First arena offset available to buffers; everything below is ours.
    data_start: usize,
    /// How much of the arena, from its start, the device can reach. Behind an
    /// IOMMU this grows as buffers are allocated.
    reachable: usize,
    /// Step in which `reachable` grows.
    step: usize,
    /// Where the scratch chain and upper page-table levels begin.
    scratch_tables: usize,
    /// A copy of the upper page-table levels as built, to check against.
    upper_tables: Vec<u8>,
    /// Free extents of the arena as (offset, length), sorted by offset.
    free: Vec<(usize, usize)>,
    /// Extents handed out by `alloc` and not yet released: offset to length.
    live: std::collections::BTreeMap<usize, usize>,
    /// Set when the engine could not be brought back after a hang. Nothing
    /// runs after that.
    dead: bool,
    hwsp_ggtt: u32,
    context_ggtt: u32,
    ring_ggtt: u32,
    seqno: u32,
    /// True until the context has run once: there is no saved state to restore.
    fresh_context: bool,
}

impl Gpu {
    /// Takes over the GPU at the PCI device `sysfs`, with `arena_bytes` of
    /// pinned memory for everything it will touch.
    pub fn open(sysfs: &str, arena_bytes: usize) -> io::Result<Self> {
        // Bound to vfio-pci, the device comes with an IOMMU that confines it to
        // the arena. Otherwise we map it directly and it sees physical memory.
        let bound = std::fs::read_link(format!("{sysfs}/driver")).ok();
        let through_vfio = bound.as_ref().is_some_and(|d| d.ends_with("vfio-pci"));
        if let Some(other) = bound.filter(|_| !through_vfio) {
            let name = other.file_name().unwrap_or_default().to_string_lossy().into_owned();
            return Err(io::Error::new(
                io::ErrorKind::ResourceBusy,
                format!("the GPU is in use by the kernel driver {name}; unbind it or hand the device to vfio-pci first"),
            ));
        }
        if !through_vfio && !cfg!(feature = "direct") {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "the GPU is not held by vfio-pci; without an IOMMU nothing confines it (build with the `direct` feature to do it anyway)",
            ));
        }
        let (vfio, mmio, arena) = if through_vfio {
            let vfio = Vfio::open(sysfs)?;
            let (mmio, arena) = (vfio.mmio()?, vfio.arena(arena_bytes, IOVA_BASE)?);
            (Some(vfio), mmio, arena)
        } else {
            (None, Mmio::open(sysfs)?, Arena::new(arena_bytes)?)
        };
        let len = arena.len();

        // Carve the fixed objects out of the start of the arena.
        let mut next = 0usize;
        let mut pages = |n: usize| {
            let at = next;
            next += n * PAGE;
            at
        };
        let hwsp = pages(1);
        let context = pages(CONTEXT_PAGES);
        let ring = pages(RING_PAGES);
        let scratch = pages(1);
        let (scratch_pt, scratch_pd, scratch_pdp) = (pages(1), pages(1), pages(1));
        let (pml4, pdp) = (pages(1), pages(1));
        let gigabytes = len.div_ceil(1 << 30);
        let directories = pages(gigabytes);
        let table_count = len / (PAGE * 512);
        let tables = pages(table_count);
        let data_start = next;
        if data_start >= len {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "arena too small"));
        }
        // Behind an IOMMU, memory is allocated, pinned and made reachable in
        // steps as it comes into use; mapping it all up front costs a quarter
        // of a second for the default arena.
        let step = growth_step();
        let reachable = match &vfio {
            Some(vfio) => {
                let first = data_start.next_multiple_of(step).min(len);
                vfio.map(&arena, 0, first)?;
                first
            }
            None => len,
        };
        arena.zero(0, data_start)?;

        // Page tables: everything resolves to the scratch page until mapped.
        let entry = |offset: usize| -> io::Result<u64> { Ok(arena.phys(offset)? | PTE_PRESENT_RW) };
        let scratch_pte = arena.phys(scratch)? | PTE_PRESENT_RW | PTE_CACHED;
        let fill = |table: usize, value: u64| -> io::Result<()> {
            for i in 0..512 {
                arena.write_u64(table + i * 8, value)?;
            }
            Ok(())
        };
        fill(scratch_pt, scratch_pte)?;
        fill(scratch_pd, entry(scratch_pt)?)?;
        fill(scratch_pdp, entry(scratch_pd)?)?;
        fill(pml4, entry(scratch_pdp)?)?;
        fill(pdp, entry(scratch_pd)?)?;
        arena.write_u64(pml4 + ((VA_BASE >> 39) as usize & 511) * 8, entry(pdp)?)?;
        for g in 0..gigabytes {
            let directory = directories + g * PAGE;
            fill(directory, entry(scratch_pt)?)?;
            arena.write_u64(pdp + (((VA_BASE >> 30) as usize + g) & 511) * 8, entry(directory)?)?;
        }
        for t in 0..table_count {
            let table = tables + t * PAGE;
            fill(table, scratch_pte)?;
            arena.write_u64(directories + (t / 512) * PAGE + (t % 512) * 8, entry(table)?)?;
        }

        let irq = match &vfio {
            Some(vfio) if std::env::var_os("VDEC_POLL").is_none() => Some(vfio.interrupt()?),
            _ => None,
        };
        let mut gpu = Gpu {
            mmio,
            arena,
            vfio,
            irq,
            hwsp,
            context,
            ring,
            scratch,
            pml4,
            tables,
            data_start,
            reachable,
            step,
            scratch_tables: 0,
            upper_tables: Vec::new(),
            free: vec![(data_start, len - data_start)],
            live: std::collections::BTreeMap::new(),
            dead: false,
            hwsp_ggtt: GGTT_BASE as u32,
            context_ggtt: GGTT_BASE as u32 + PAGE as u32,
            ring_ggtt: GGTT_BASE as u32 + ((1 + CONTEXT_PAGES) * PAGE) as u32,
            seqno: 0,
            fresh_context: true,
        };
        // The scratch chain, top level and directories never change after this.
        let mut upper = vec![0u8; tables - scratch_pt];
        gpu.arena.read(scratch_pt, &mut upper)?;
        gpu.upper_tables = upper;
        gpu.scratch_tables = scratch_pt;
        gpu.start()?;
        Ok(gpu)
    }

    fn forcewake(&self) -> io::Result<()> {
        let limit = Duration::from_millis(50);
        self.mmio.write32(FORCEWAKE_GT, masked_enable(1));
        wait_for(limit, "GT power", || self.mmio.read32(FORCEWAKE_ACK_GT) & 1 == 1)?;
        self.mmio.write32(FORCEWAKE_MEDIA_VDBOX0, masked_enable(1));
        wait_for(limit, "media power", || self.mmio.read32(FORCEWAKE_ACK_MEDIA_VDBOX0) & 1 == 1)?;
        // No render-C6: the engine stays awake while we hold the device.
        self.mmio.write32(RC_CONTROL, 0);
        // Ask for the highest GT frequency (the capability is in 50 MHz
        // units, requests in thirds of that); left alone, the GT idles at
        // its lowest.
        let max = self.mmio.read32(RP_STATE_CAP) & 0xff;
        // Frequency control on, in the mode i915 uses, so the request is honoured.
        const NORMAL_MODE: u32 = 2 << 9;
        const MEDIA_IS_GFX: u32 = 1 << 8;
        const ENABLE: u32 = 1 << 7;
        const UP_BUSY_AVG: u32 = 2 << 3;
        const DOWN_IDLE_AVG: u32 = 2;
        self.mmio.write32(RP_IDLE_HYSTERESIS, 0xa);
        self.mmio.write32(RP_CONTROL, NORMAL_MODE | MEDIA_IS_GFX | ENABLE | UP_BUSY_AVG | DOWN_IDLE_AVG);
        self.mmio.write32(RPNSWREQ, (max * 3) << 23);
        Ok(())
    }

    /// Full bring-up from whatever state the GPU is in.
    fn start(&mut self) -> io::Result<()> {
        self.forcewake()?;
        self.mmio.write32(GDRST, GRDOM_FULL);
        wait_for(Duration::from_millis(500), "GT reset", || self.mmio.read32(GDRST) & GRDOM_FULL == 0)?;
        self.forcewake()?;

        // Page attribute table as i915 programs it for this generation.
        for (i, attribute) in [3u32, 1, 2, 0, 3, 3, 3, 3].into_iter().enumerate() {
            self.mmio.write32(PAT_INDEX + 4 * i, attribute);
        }

        for i in 0..64 {
            let value = MOCS.iter().find(|&&(index, _)| index == i).map_or(0x37, |&(_, v)| v);
            self.mmio.write32(GLOBAL_MOCS + 4 * i, value);
        }

        // Without an IOMMU, the global GTT's leftover entries (from firmware
        // or an earlier driver) point at physical memory that now belongs to
        // others. Nothing unprivileged can reach the global GTT, but nothing
        // should be there to reach either.
        if self.vfio.is_none() {
            for index in 0..GGTT_ENTRIES {
                self.mmio.write64(GGTT_PTES + index * 8, 0);
            }
        }

        // Global GTT: status page, context, ring.
        let objects = [(self.hwsp, 1), (self.context, CONTEXT_PAGES), (self.ring, RING_PAGES)];
        let mut index = (GGTT_BASE >> 12) as usize;
        for (offset, count) in objects {
            for page in 0..count {
                let pte = self.arena.phys(offset + page * PAGE)? | 1;
                self.mmio.write64(GGTT_PTES + index * 8, pte);
                index += 1;
            }
        }
        self.mmio.write32(GFX_FLSH_CNTL, 1);
        let _ = self.mmio.read32(GFX_FLSH_CNTL);

        self.start_engine()
    }

    /// Puts the engine in execlists mode with a clean status page and context.
    fn start_engine(&mut self) -> io::Result<()> {
        self.arena.zero(self.hwsp, PAGE)?;
        let reset_index = CSB_ENTRIES - 1;
        self.arena.write_u32(self.hwsp + HWSP_CSB_WRITE * 4, reset_index)?;
        self.arena.write_u32(self.hwsp + HWSP_SEQNO * 4, self.seqno)?;

        // Intel workaround 14011060649 (Tiger Lake to Alder Lake): keep a clock
        // in the video engine running that its gating logic stops wrongly.
        self.mmio.write32(VDBOX_CGCTL3F10, self.mmio.read32(VDBOX_CGCTL3F10) | 1 << 22);

        // No register is open to unprivileged batches.
        for slot in 0..12 {
            self.mmio.write32(RING_FORCE_TO_NONPRIV + 4 * slot, 0);
        }
        self.mmio.write32(RING_MODE, masked_enable(1 << 3));
        self.mmio.write32(RING_MI_MODE, masked_disable(STOP_RING));
        self.mmio.write32(RING_HWS_PGA, self.hwsp_ggtt);
        let _ = self.mmio.read32(RING_HWS_PGA);
        self.mmio.write32(RING_CONTEXT_STATUS_PTR, 0xffff << 16 | reset_index << 8 | reset_index);

        // The context image: a per-process status page, then register state
        // in the layout the engine saves and restores.
        self.arena.zero(self.context, CONTEXT_PAGES * PAGE)?;
        let regs = self.context + PAGE;
        let reg = |index: usize, value: u32| self.arena.write_u32(regs + index * 4, value);
        let load_registers = |count: u32| 0x22 << 23 | (2 * count - 1) | 1 << 12 | 1 << 19;
        reg(1, load_registers(13))?;
        let first = [0x244u32, 0x34, 0x30, 0x38, 0x3c, 0x168, 0x140, 0x110, 0x1c0, 0x1c4, 0x1c8, 0x180, 0x2b4];
        for (i, r) in first.into_iter().enumerate() {
            reg(2 + 2 * i, VCS0 as u32 + r)?;
        }
        reg(0x21, load_registers(9))?;
        let second = [0x3a8u32, 0x28c, 0x288, 0x284, 0x280, 0x27c, 0x278, 0x274, 0x270];
        for (i, r) in second.into_iter().enumerate() {
            reg(0x22 + 2 * i, VCS0 as u32 + r)?;
        }
        reg(0x34, 0x0a << 23 | 1)?;
        let pml4 = self.arena.phys(self.pml4)?;
        reg(0x31, (pml4 >> 32) as u32)?;
        reg(0x33, pml4 as u32)?;
        reg(0x61, masked_disable(STOP_RING))?;
        self.fresh_context = true;
        if self.irq.is_some() {
            self.enable_interrupts();
        }
        Ok(())
    }

    /// Lets the video engine raise an interrupt on every context switch.
    fn enable_interrupts(&self) {
        self.mmio.write32(RING_IMR, !CONTEXT_SWITCH);
        self.mmio.write32(VCS_VECS_INTR_ENABLE, CONTEXT_SWITCH << 16);
        self.mmio.write32(VCS0_VCS1_INTR_MASK, !(CONTEXT_SWITCH << 16 | CONTEXT_SWITCH));
        self.mmio.write32(GFX_MSTR_IRQ, 1 << 31);
    }

    /// Clears what the GPU has raised so that it can interrupt again.
    fn acknowledge_interrupts(&self) {
        self.mmio.write32(GFX_MSTR_IRQ, 0);
        let pending = self.mmio.read32(GT_INTR_DW1);
        for bit in (0..32).filter(|bit| pending >> bit & 1 == 1) {
            // Each source has to be selected, read and written back.
            self.mmio.write32(IIR_REG_SELECTOR1, 1 << bit);
            let identity = (0..100).map(|_| self.mmio.read32(INTR_IDENTITY_REG1)).find(|v| v >> 31 == 1);
            if let Some(identity) = identity {
                self.mmio.write32(INTR_IDENTITY_REG1, identity);
            }
        }
        if pending != 0 {
            self.mmio.write32(GT_INTR_DW1, pending);
        }
        self.mmio.write32(GFX_MSTR_IRQ, 1 << 31);
    }

    /// Resets the video engine after a hang and brings it back up.
    fn recover(&mut self) -> io::Result<()> {
        let engine_reset = (|| -> io::Result<()> {
            self.mmio.write32(RING_RESET_CTL, masked_enable(1));
            wait_for(Duration::from_millis(10), "engine to stop", || self.mmio.read32(RING_RESET_CTL) & 2 != 0)?;
            self.mmio.write32(GDRST, GRDOM_MEDIA);
            wait_for(Duration::from_millis(100), "engine reset", || self.mmio.read32(GDRST) & GRDOM_MEDIA == 0)?;
            self.mmio.write32(RING_RESET_CTL, masked_disable(1));
            self.forcewake()?;
            self.start_engine()
        })();
        match engine_reset {
            Ok(()) => Ok(()),
            // The engine would not reset on its own: reset the whole GT.
            Err(_) => self.start(),
        }
    }

    /// Proves that the IOMMU bounds the device, independently of our page
    /// tables. Points a GPU page at memory outside the arena and has the GPU
    /// write there. While that memory is mapped in the IOMMU the write must
    /// arrive (which shows the attempt is real); once it is unmapped, the
    /// same write must not. Needs the device held through VFIO.
    pub fn iommu_check(&mut self) -> io::Result<()> {
        const OUTSIDE: u64 = 1 << 36;
        let Some(vfio) = self.vfio.take() else {
            return Err(io::Error::new(io::ErrorKind::Unsupported, "no IOMMU: device not held through VFIO"));
        };
        let result = (|| {
            let canary = vfio.arena(PAGE, OUTSIDE)?;
            vfio.map(&canary, 0, canary.len())?;
            let window = self.alloc(PAGE)?;
            let batch = self.alloc(PAGE)?;
            // Deliberately wrong: this page of GPU address space now leads outside the arena.
            self.arena.write_u64(self.tables + window / PAGE * 8, OUTSIDE | PTE_PRESENT_RW | PTE_CACHED)?;
            let target = Self::gpu_addr(window);
            let attempt = |gpu: &mut Self, value: u32| -> io::Result<u32> {
                canary.write_u32(0, 0)?;
                let words = [0x20 << 23 | 2, target as u32, (target >> 32) as u32, value, 0x0a << 23, 0];
                for (i, word) in words.into_iter().enumerate() {
                    gpu.arena.write_u32(batch + i * 4, word)?;
                }
                // A blocked access may also hang the engine; `execute` recovers from that.
                let _ = gpu.execute(Self::gpu_addr(batch), Duration::from_secs(2));
                canary.read_u32(0)
            };
            let while_mapped = attempt(self, 0x600d_f00d)?;
            vfio.unmap(OUTSIDE, canary.len() as u64)?;
            let once_unmapped = attempt(self, 0x0bad_0bad)?;
            self.set_ptes(window, PAGE, true)?;
            // After a blocked access the engine drops later writes too (seen on
            // Alder Lake-N) until it is reset.
            self.recover()?;
            attempt(self, 0x0000_600d)?;
            let after_reset = self.arena.read_u32(window)?;
            self.release(window, PAGE);
            self.release(batch, PAGE);
            if while_mapped != 0x600d_f00d {
                return Err(io::Error::other("IOMMU check inconclusive: the GPU's write did not arrive even while mapped"));
            }
            if after_reset != 0x0000_600d {
                return Err(io::Error::other("the engine did not come back after the blocked access"));
            }
            if once_unmapped != 0 {
                return Err(io::Error::other("the GPU wrote to memory that is not mapped for it: no IOMMU confinement"));
            }
            Ok(())
        })();
        self.vfio = Some(vfio);
        result
    }

    /// Verifies that nothing the GPU must not touch has changed: the page
    /// tables say exactly "live buffers, else scratch", the engine still
    /// points at our status page, and the completion marker is the one we
    /// last asked for. Meant for tests that attack the isolation.
    pub fn self_check(&self) -> io::Result<()> {
        let bad = |what: &str| Err(io::Error::other(format!("GPU self-check failed: {what}")));
        let mut upper = vec![0u8; self.upper_tables.len()];
        self.arena.read(self.scratch_tables, &mut upper)?;
        if upper != self.upper_tables {
            return bad("upper page tables were modified");
        }
        let scratch = self.arena.phys(self.scratch)? | PTE_PRESENT_RW | PTE_CACHED;
        let mut free = self.free.iter().peekable();
        for page in 0..self.arena.len() / PAGE {
            let offset = page * PAGE;
            while free.peek().is_some_and(|&&(o, l)| o + l <= offset) {
                free.next();
            }
            let is_free = free.peek().is_some_and(|&&(o, _)| o <= offset);
            let live = offset >= self.data_start && !is_free;
            let expected = if live { self.arena.phys(offset)? | PTE_PRESENT_RW | PTE_CACHED } else { scratch };
            let mut entry = [0u8; 8];
            self.arena.read(self.tables + page * 8, &mut entry)?;
            if u64::from_le_bytes(entry) != expected {
                return bad("a page table entry is not what we wrote");
            }
        }
        if self.mmio.read32(RING_HWS_PGA) != self.hwsp_ggtt {
            return bad("the engine's status page address changed");
        }
        if self.mmio.read32(PAT_INDEX + 16) != 3 {
            return bad("the page attribute table changed");
        }
        if self.arena.read_u32(self.hwsp + HWSP_SEQNO * 4)? != self.seqno {
            return bad("the completion marker was overwritten");
        }
        Ok(())
    }

    /// Makes the whole arena reachable for the GPU now, so that no further
    /// IOMMU mapping (and the memory-pinning allowance it needs) is required.
    pub fn map_whole_arena(&mut self) -> io::Result<()> {
        if let Some(vfio) = self.vfio.as_ref().filter(|_| self.reachable < self.arena.len()) {
            vfio.map(&self.arena, self.reachable, self.arena.len() - self.reachable)?;
            self.reachable = self.arena.len();
        }
        Ok(())
    }

    /// The one ioctl the driver still issues once running, and the descriptor
    /// it goes to: making more of the arena reachable through the IOMMU.
    /// None when the device is mapped directly.
    pub fn sandbox_ioctl(&self) -> Option<(std::os::fd::RawFd, &'static [u32])> {
        self.vfio.as_ref().map(|vfio| (vfio.container_fd(), &super::raw::GROW_IOCTLS[..]))
    }

    /// The descriptor the driver sleeps on, if it uses interrupts.
    pub fn wait_fd(&self) -> Option<std::os::fd::RawFd> {
        self.irq.as_ref().map(Irq::fd)
    }

    /// True if an IOMMU confines the device to the arena.
    pub fn confined(&self) -> bool {
        self.vfio.is_some()
    }

    pub fn arena_len(&self) -> usize {
        self.arena.len()
    }

    /// GPU virtual address of an arena offset.
    pub fn gpu_addr(offset: usize) -> u64 {
        VA_BASE + offset as u64
    }

    fn set_ptes(&self, offset: usize, len: usize, mapped: bool) -> io::Result<()> {
        let scratch = self.arena.phys(self.scratch)? | PTE_PRESENT_RW | PTE_CACHED;
        for page in (offset / PAGE)..((offset + len) / PAGE) {
            let pte = if mapped { self.arena.phys(page * PAGE)? | PTE_PRESENT_RW | PTE_CACHED } else { scratch };
            self.arena.write_u64(self.tables + page * 8, pte)?;
        }
        Ok(())
    }

    /// Allocates `len` bytes (a multiple of the page size), zeroed and mapped
    /// for the GPU. Returns the arena offset.
    pub fn alloc(&mut self, len: usize) -> io::Result<usize> {
        assert!(len > 0 && len.is_multiple_of(PAGE));
        let slot = self
            .free
            .iter()
            .position(|&(_, free)| free >= len)
            .ok_or_else(|| io::Error::new(io::ErrorKind::OutOfMemory, "GPU memory arena exhausted"))?;
        let (offset, free) = self.free[slot];
        if let Some(vfio) = self.vfio.as_ref().filter(|_| offset + len > self.reachable) {
            let end = (offset + len).next_multiple_of(self.step).min(self.arena.len());
            vfio.map(&self.arena, self.reachable, end - self.reachable)?;
            self.reachable = end;
        }
        if free == len {
            self.free.remove(slot);
        } else {
            self.free[slot] = (offset + len, free - len);
        }
        self.arena.zero(offset, len)?;
        self.set_ptes(offset, len, true)?;
        self.live.insert(offset, len);
        Ok(offset)
    }

    /// Returns memory from `alloc`: its page table entries go back to the
    /// scratch page, and the engine's cached translations are dropped before
    /// the next batch. Anything that is not exactly an extent `alloc` handed
    /// out is ignored.
    pub fn release(&mut self, offset: usize, len: usize) {
        if self.live.get(&offset) != Some(&len) {
            return;
        }
        self.live.remove(&offset);
        let _ = self.set_ptes(offset, len, false);
        let at = self.free.partition_point(|&(o, _)| o < offset);
        self.free.insert(at, (offset, len));
        // Merge with the neighbours.
        if at + 1 < self.free.len() && self.free[at].0 + self.free[at].1 == self.free[at + 1].0 {
            self.free[at].1 += self.free[at + 1].1;
            self.free.remove(at + 1);
        }
        if at > 0 && self.free[at - 1].0 + self.free[at - 1].1 == self.free[at].0 {
            self.free[at - 1].1 += self.free[at].1;
            self.free.remove(at);
        }
    }

    /// Fails unless `offset..offset + len` lies inside one extent that
    /// `alloc` handed out: the driver's own structures (page tables, context,
    /// ring) share the arena and must stay out of reach of buffer access.
    fn check_live(&self, offset: usize, len: usize) -> io::Result<()> {
        let inside = self
            .live
            .range(..=offset)
            .next_back()
            .is_some_and(|(&start, &extent)| offset.checked_add(len).is_some_and(|end| end <= start + extent));
        if inside {
            Ok(())
        } else {
            Err(io::Error::new(io::ErrorKind::InvalidInput, "access outside an allocated extent"))
        }
    }

    pub fn write(&self, offset: usize, data: &[u8]) -> io::Result<()> {
        self.check_live(offset, data.len())?;
        self.arena.write(offset, data)
    }

    pub fn read(&self, offset: usize, out: &mut [u8]) -> io::Result<()> {
        self.check_live(offset, out.len())?;
        self.arena.read(offset, out)
    }

    /// Makes the engine forget every address translation it has cached, so
    /// that page table changes since the last batch take effect.
    fn invalidate_tlb(&self) -> io::Result<()> {
        self.mmio.write32(VD_TLB_INV_CR, masked_enable(1));
        wait_for(Duration::from_millis(4), "translation cache invalidation", || self.mmio.read32(VD_TLB_INV_CR) & 1 == 0)
    }

    /// True once the engine has switched our context out and saved it.
    fn idle(&self) -> io::Result<bool> {
        let write = self.arena.read_u32(self.hwsp + HWSP_CSB_WRITE * 4)? % CSB_ENTRIES;
        let event = self.arena.read_u32(self.hwsp + (HWSP_CSB + 2 * write as usize) * 4)?;
        // The context the engine switched to; all ones means none.
        Ok(event >> 15 & 0x7ff == 0x7ff)
    }

    /// Runs the batch at GPU address `batch` on the video engine and waits
    /// for it. On a hang the engine is reset and an error returned.
    pub fn execute(&mut self, batch: u64, limit: Duration) -> io::Result<()> {
        if self.dead {
            return Err(io::Error::other("the GPU did not reset after a hang and is no longer used"));
        }
        // A batch starts inside a buffer we handed out, never in our own structures.
        let start = batch.checked_sub(VA_BASE).and_then(|o| usize::try_from(o).ok());
        match start {
            Some(offset) => self.check_live(offset, 8)?,
            None => return Err(io::Error::new(io::ErrorKind::InvalidInput, "batch address outside the arena")),
        }
        self.invalidate_tlb()?;
        self.seqno = self.seqno.wrapping_add(1);
        // The ring: enter the batch without privileges, then leave a
        // completion marker in the status page.
        let ring = [
            0x31 << 23 | 1 << 8 | 1,
            batch as u32,
            (batch >> 32) as u32,
            0,
            0x20 << 23 | 1 << 22 | 2,
            self.hwsp_ggtt + (HWSP_SEQNO * 4) as u32,
            0,
            self.seqno,
        ];
        for (i, word) in ring.iter().enumerate() {
            self.arena.write_u32(self.ring + i * 4, *word)?;
        }

        let regs = self.context + PAGE;
        let reg = |index: usize, value: u32| self.arena.write_u32(regs + index * 4, value);
        let restore = if self.fresh_context { masked_enable(1) } else { masked_disable(1) };
        reg(0x03, masked_enable(1 << 3) | restore)?;
        reg(0x05, 0)?;
        reg(0x07, (ring.len() * 4) as u32)?;
        reg(0x09, self.ring_ggtt)?;
        reg(0x0b, ((RING_PAGES - 1) * PAGE) as u32 | 1)?;
        // The page table root, afresh each time rather than as last saved.
        let pml4 = self.arena.phys(self.pml4)?;
        reg(0x31, (pml4 >> 32) as u32)?;
        reg(0x33, pml4 as u32)?;

        // Context descriptor: valid, privileged ring, 4-level tables, force a
        // restore (so page table changes are seen); context id 1 on video class 0.
        let descriptor = self.context_ggtt as u64 | 1 | 1 << 2 | 3 << 3 | 1 << 8 | 1u64 << 37 | 1u64 << 61;
        self.mmio.write32(RING_EXECLIST_SQ_CONTENTS + 8, 0);
        self.mmio.write32(RING_EXECLIST_SQ_CONTENTS + 12, 0);
        self.mmio.write32(RING_EXECLIST_SQ_CONTENTS, descriptor as u32);
        self.mmio.write32(RING_EXECLIST_SQ_CONTENTS + 4, (descriptor >> 32) as u32);
        self.mmio.write32(RING_EXECLIST_CONTROL, 1);

        let seqno = self.seqno;
        let finished = |gpu: &Self| gpu.arena.read_u32(gpu.hwsp + HWSP_SEQNO * 4).is_ok_and(|v| v == seqno);
        let done = match &self.irq {
            // Sleep until the engine reports a context switch, then look.
            Some(irq) => {
                let start = Instant::now();
                loop {
                    if finished(self) && self.idle().unwrap_or(false) {
                        break Ok(());
                    }
                    let Some(left) = limit.checked_sub(start.elapsed()) else { break Err(timeout("the batch")) };
                    if let Err(e) = irq.wait(left) {
                        break Err(e);
                    }
                    self.acknowledge_interrupts();
                }
            }
            None => wait_for(limit, "the batch", || finished(self)).and_then(|()| {
                wait_for(Duration::from_millis(200), "the context switch", || self.idle().unwrap_or(false))
            }),
        };
        if let Err(e) = done {
            let detail = format!(
                "{e} (head {:#x}, tail {:#x}, mode {:#x})",
                self.mmio.read32(RING_HEAD),
                self.mmio.read32(RING_TAIL),
                self.mmio.read32(RING_MI_MODE)
            );
            if let Err(reset) = self.recover() {
                // An engine in an unknown state must not be given more work.
                self.dead = true;
                return Err(io::Error::new(io::ErrorKind::TimedOut, format!("{detail}; and the GPU did not reset: {reset}")));
            }
            return Err(io::Error::new(io::ErrorKind::TimedOut, detail));
        }
        self.fresh_context = false;
        if self.seqno == 64 && std::env::var_os("VDEC_DEBUG").is_some() {
            eprintln!("GT frequency while decoding: {} MHz", (self.mmio.read32(RPSTAT) >> 23) * 50 / 3);
        }
        Ok(())
    }
}

impl Drop for Gpu {
    /// Stops the GPU before the memory it uses goes away: a full reset, then
    /// our global GTT entries cleared. Without this, an engine caught in the
    /// middle of a batch would go on reading page tables and writing pictures
    /// in memory that has been returned to the system (direct mode; behind an
    /// IOMMU the kernel revokes the device's access when our handles close).
    /// A process that is killed gets no chance to do this.
    fn drop(&mut self) {
        self.mmio.write32(GDRST, GRDOM_FULL);
        let _ = wait_for(Duration::from_millis(500), "GT reset", || self.mmio.read32(GDRST) & GRDOM_FULL == 0);
        let first = (GGTT_BASE >> 12) as usize;
        for index in first..first + 1 + CONTEXT_PAGES + RING_PAGES {
            self.mmio.write64(GGTT_PTES + index * 8, 0);
        }
        self.mmio.write32(GFX_FLSH_CNTL, 1);
    }
}

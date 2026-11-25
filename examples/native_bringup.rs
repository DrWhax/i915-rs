//! First light for the native driver: with no kernel GPU driver bound, make
//! the video engine execute a batch that writes a value into a buffer.
//!
//! Run as root with i915 unbound and huge pages reserved:
//!   echo 0000:00:10.0 > /sys/bus/pci/drivers/i915/unbind
//!   sysctl vm.nr_hugepages=64
//!   native_bringup /sys/bus/pci/devices/0000:00:10.0

use i915_vdec::native::raw::{Arena, Mmio, PAGE};
use std::time::{Duration, Instant};

const VCS0: usize = 0x1c0000;
const GGTT_PTES: usize = 8 << 20;

fn masked_enable(bit: u32) -> u32 {
    bit << 16 | bit
}
fn masked_disable(bit: u32) -> u32 {
    bit << 16
}

fn wait(what: &str, mut done: impl FnMut() -> bool) -> Result<(), String> {
    let start = Instant::now();
    while !done() {
        if start.elapsed() > Duration::from_secs(2) {
            return Err(format!("timed out waiting for {what}"));
        }
        std::thread::sleep(Duration::from_micros(50));
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let sysfs = std::env::args().nth(1).ok_or("usage: native_bringup /sys/bus/pci/devices/ADDR")?;
    let mmio = Mmio::open(&sysfs)?;
    println!("BAR0 mapped, {} MiB", mmio.len() >> 20);

    // Wake the GT and the video decode power well and keep them awake.
    let forcewake = |mmio: &Mmio| -> Result<(), String> {
        mmio.write32(0xa188, masked_enable(1));
        wait("GT forcewake", || mmio.read32(0x130044) & 1 == 1)?;
        mmio.write32(0xa540, masked_enable(1));
        wait("media forcewake", || mmio.read32(0xd50) & 1 == 1)
    };
    forcewake(&mmio)?;
    mmio.write32(0xa090, 0); // RC6 off
    println!("forcewake held; engine mode {:#x}, MI mode {:#x}", mmio.read32(VCS0 + 0x29c), mmio.read32(VCS0 + 0x9c));

    // Start from a clean GT.
    mmio.write32(0x941c, 1);
    wait("GT reset", || mmio.read32(0x941c) & 1 == 0)?;
    forcewake(&mmio)?;
    mmio.write32(0xa090, 0);

    // Page attribute table as i915 sets it: index 0 and 4..7 write-back.
    for (i, v) in [3u32, 1, 2, 0, 3, 3, 3, 3].into_iter().enumerate() {
        mmio.write32(0x4800 + 4 * i, v);
    }

    let arena = Arena::new(32 << 20)?;
    arena.zero(0, arena.len())?;
    let mut next = 0usize;
    let mut pages = |n: usize| {
        let at = next;
        next += n * PAGE;
        at
    };

    // Global GTT entries for what the engine addresses globally.
    let ggtt_base: u64 = 0x8000_0000;
    let mut ggtt_next = ggtt_base;
    let mut ggtt_map = |offset: usize, n: usize| -> std::io::Result<u64> {
        let addr = ggtt_next;
        for i in 0..n {
            let pte = arena.phys(offset + i * PAGE)? | 1;
            mmio.write64(GGTT_PTES + ((ggtt_next >> 12) as usize) * 8, pte);
            ggtt_next += PAGE as u64;
        }
        Ok(addr)
    };
    let hwsp = pages(1);
    let context = pages(8);
    let ring = pages(4);
    let hwsp_ggtt = ggtt_map(hwsp, 1)?;
    let context_ggtt = ggtt_map(context, 8)?;
    let ring_ggtt = ggtt_map(ring, 4)?;
    mmio.write32(0x101008, 1); // flush GGTT writes
    let _ = mmio.read32(0x101008);

    // Per-process page tables: one of each level, a scratch page behind
    // everything unmapped, and two real pages.
    let scratch = pages(1);
    let (pml4, pdp, pd, pt) = (pages(1), pages(1), pages(1), pages(1));
    let (scratch_pt, scratch_pd, scratch_pdp) = (pages(1), pages(1), pages(1));
    let entry = |offset: usize| -> std::io::Result<u64> { Ok(arena.phys(offset)? | 0b11) };
    let pte = |offset: usize| -> std::io::Result<u64> { Ok(arena.phys(offset)? | 0b11 | 1 << 7) };
    for i in 0..512 {
        arena.write_u64(scratch_pt + i * 8, pte(scratch)?)?;
        arena.write_u64(scratch_pd + i * 8, entry(scratch_pt)?)?;
        arena.write_u64(scratch_pdp + i * 8, entry(scratch_pd)?)?;
        arena.write_u64(pml4 + i * 8, entry(scratch_pdp)?)?;
        arena.write_u64(pdp + i * 8, entry(scratch_pd)?)?;
        arena.write_u64(pd + i * 8, entry(scratch_pt)?)?;
        arena.write_u64(pt + i * 8, pte(scratch)?)?;
    }
    arena.write_u64(pml4, entry(pdp)?)?;
    arena.write_u64(pdp, entry(pd)?)?;
    arena.write_u64(pd, entry(pt)?)?;
    let batch = pages(1);
    let target = pages(1);
    let (batch_va, target_va) = (0x10_0000u64, 0x10_1000u64);
    arena.write_u64(pt + (batch_va as usize >> 12 & 511) * 8, pte(batch)?)?;
    arena.write_u64(pt + (target_va as usize >> 12 & 511) * 8, pte(target)?)?;

    // The batch: store a value at the target's address, then end.
    let words = [0x20 << 23 | 2, target_va as u32 + 16, (target_va >> 32) as u32, 0xc0ffee42u32, 0x0a << 23, 0];
    for (i, w) in words.iter().enumerate() {
        arena.write_u32(batch + i * 4, *w)?;
    }

    // The ring: jump to the batch, then store a completion marker in the
    // status page through the global GTT.
    let seqno_slot = 0x100; // byte offset in the status page
    let ring_words = [
        0x31 << 23 | 1 << 8 | 1,
        batch_va as u32,
        (batch_va >> 32) as u32,
        0, // MI_NOOP
        0x20 << 23 | 1 << 22 | 2,
        hwsp_ggtt as u32 + seqno_slot,
        0,
        1, // the marker value
    ];
    for (i, w) in ring_words.iter().enumerate() {
        arena.write_u32(ring + i * 4, *w)?;
    }
    let tail = (ring_words.len() * 4) as u32;

    // The context image: per-process status page, then the register state.
    let regs = context + PAGE;
    let reg = |index: usize, value: u32| arena.write_u32(regs + index * 4, value);
    let lri = |count: u32| 0x22 << 23 | (2 * count - 1) | 1 << 12 | 1 << 19;
    reg(1, lri(13))?;
    for (i, r) in [0x244u32, 0x34, 0x30, 0x38, 0x3c, 0x168, 0x140, 0x110, 0x1c0, 0x1c4, 0x1c8, 0x180, 0x2b4].into_iter().enumerate() {
        reg(2 + 2 * i, VCS0 as u32 + r)?;
    }
    reg(0x21, lri(9))?;
    for (i, r) in [0x3a8u32, 0x28c, 0x288, 0x284, 0x280, 0x27c, 0x278, 0x274, 0x270].into_iter().enumerate() {
        reg(0x22 + 2 * i, VCS0 as u32 + r)?;
    }
    reg(0x34, 0x0a << 23 | 1)?; // end of the register list
    // Nothing valid to restore the first time: inhibit the engine state restore.
    reg(0x03, masked_enable(1 << 3) | masked_enable(1 << 0))?;
    reg(0x05, 0)?; // ring head
    reg(0x07, tail)?;
    reg(0x09, ring_ggtt as u32)?;
    reg(0x0b, (4 * PAGE as u32 - PAGE as u32) | 1)?;
    let pml4_phys = arena.phys(pml4)?;
    reg(0x31, (pml4_phys >> 32) as u32)?;
    reg(0x33, pml4_phys as u32)?;
    reg(0x61, masked_disable(1 << 8))?; // do not restore a stopped ring

    // Engine: execlists mode, ring running, status page.
    mmio.write32(VCS0 + 0x29c, masked_enable(1 << 3));
    mmio.write32(VCS0 + 0x9c, masked_disable(1 << 8));
    mmio.write32(VCS0 + 0x80, hwsp_ggtt as u32);
    let _ = mmio.read32(VCS0 + 0x80);

    // Submit: context descriptor into port 0, nothing in port 1, load.
    let class_video = 1u64;
    let descriptor = context_ggtt | 1 | 1 << 8 | 3 << 3 | 1 << 2 | (1u64 << 37) | (class_video << 61);
    mmio.write32(VCS0 + 0x518, 0);
    mmio.write32(VCS0 + 0x51c, 0);
    mmio.write32(VCS0 + 0x510, descriptor as u32);
    mmio.write32(VCS0 + 0x514, (descriptor >> 32) as u32);
    mmio.write32(VCS0 + 0x550, 1);

    let done = wait("the batch to run", || arena.read_u32(hwsp + seqno_slot as usize).unwrap_or(0) == 1);
    let status = |name: &str, offset: usize| println!("  {name:<18} {:#010x}", mmio.read32(VCS0 + offset));
    println!("engine state:");
    status("EXECLIST_STATUS_LO", 0x234);
    status("EXECLIST_STATUS_HI", 0x238);
    status("RING_HEAD", 0x34);
    status("RING_TAIL", 0x30);
    status("RING_START", 0x38);
    status("RING_CTL", 0x3c);
    status("ACTHD", 0x74);
    status("BBADDR", 0x140);
    status("IPEHR", 0x68);
    status("EIR", 0xb0);
    status("ESR", 0xb8);
    status("MI_MODE", 0x9c);
    println!("  status page CSB write index {:#x}", arena.read_u32(hwsp + 0x2f * 4)?);
    done?;

    let value = arena.read_u32(target + 16)?;
    println!("target buffer holds {value:#010x}");
    if value == 0xc0ffee42 {
        println!("SUCCESS: the video engine ran our batch with no kernel GPU driver");
        Ok(())
    } else {
        Err("the batch did not write the expected value".into())
    }
}

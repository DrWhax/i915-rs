// SPDX-License-Identifier: MIT

//! The media engines (video decode and video enhancement): power, reset, the
//! global GTT, one logical ring context per engine, execlists submission and
//! completion. No GPU firmware is involved.
//!
//! One batch runs at a time across both engines, each in the address space
//! of the client that submitted it. The context images, the rings and the
//! status pages belong to the driver and are reachable only through the
//! global GTT, which unprivileged batches cannot address.

use kernel::{
    device::Bound,
    dma::Coherent,
    io::{
        io_read,
        io_write,
        poll::read_poll_timeout,
        Io, //
    },
    pci,
    prelude::*,
    time::Delta, //
};

use crate::regs::*;

pub(crate) type Bar0<'a> = pci::Bar<'a, BAR_SIZE>;

/// Index of the register state within the context image, in 32-bit words:
/// it follows a one-page per-process status page.
const CONTEXT_REGS: usize = PAGE / 4;

/// How long a short hardware handshake may take.
const HANDSHAKE: Delta = Delta::from_millis(50);

/// Which engine a batch is for; the values are the user-space interface's.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Which {
    Video = 0,
    Enhance = 1,
    Render = 2,
}

impl Which {
    pub(crate) fn from_user(value: u32) -> Option<Self> {
        match value {
            0 => Some(Self::Video),
            1 => Some(Self::Enhance),
            2 => Some(Self::Render),
            _ => None,
        }
    }
}

/// What differs between the engines.
struct Layout {
    name: &'static str,
    /// The engine's register block.
    base: usize,
    forcewake: usize,
    forcewake_ack: usize,
    tlb_invalidate: usize,
    /// Whether that register takes its bit with a write-enable mask.
    tlb_masked: bool,
    reset_domain: u32,
    context_pages: usize,
    /// Engine class in the context descriptor.
    class: u64,
}

const LAYOUTS: [Layout; 3] = [
    Layout {
        name: "video",
        base: VCS0,
        forcewake: FORCEWAKE_MEDIA_VDBOX0,
        forcewake_ack: FORCEWAKE_ACK_MEDIA_VDBOX0,
        tlb_invalidate: VD_TLB_INV_CR,
        tlb_masked: true,
        reset_domain: GRDOM_MEDIA,
        context_pages: CONTEXT_PAGES,
        class: 1,
    },
    Layout {
        name: "enhancement",
        base: VECS0,
        forcewake: FORCEWAKE_MEDIA_VEBOX0,
        forcewake_ack: FORCEWAKE_ACK_MEDIA_VEBOX0,
        tlb_invalidate: VE_TLB_INV_CR,
        tlb_masked: true,
        reset_domain: GRDOM_VECS,
        context_pages: CONTEXT_PAGES,
        class: 2,
    },
    Layout {
        name: "render",
        base: RCS0,
        forcewake: FORCEWAKE_RENDER,
        forcewake_ack: FORCEWAKE_ACK_RENDER,
        tlb_invalidate: GFX_TLB_INV_CR,
        tlb_masked: false,
        reset_domain: GRDOM_RENDER,
        context_pages: RENDER_CONTEXT_PAGES,
        class: 0,
    },
];

/// One engine's memory and bookkeeping.
struct Ring {
    hwsp: Coherent<[u32]>,
    context: Coherent<[u32]>,
    ring: Coherent<[u32]>,
    /// Global GTT address of the status page; context and ring follow it.
    ggtt: u32,
    /// The client whose batch ran last: the context image carries its state.
    last_client: u64,
    seqno: u32,
    /// True until the context has run once: there is no saved state to restore.
    fresh_context: bool,
}

impl Ring {
    fn context_ggtt(&self) -> u32 {
        self.ggtt + PAGE as u32
    }

    fn ring_ggtt(&self) -> u32 {
        self.context_ggtt() + (self.context.len() * 4) as u32
    }

    fn context_reg(&self, index: usize, value: u32) -> Result {
        io_write!(self.context, [try: CONTEXT_REGS + index], value);
        Ok(())
    }
}

pub(crate) struct Engine<'bound> {
    pdev: &'bound pci::Device<Bound>,
    bar: Bar0<'bound>,
    rings: [Ring; 3],
    /// What every global GTT entry other than ours points at.
    ggtt_scratch: Coherent<[u32]>,
    /// Batches that did not finish, for rationing the log.
    hangs: u64,
    /// Set when the GPU could not be brought back after a hang, or the
    /// driver is being unbound. Nothing runs after that.
    dead: bool,
}

impl<'bound> Engine<'bound> {
    /// Takes over the GPU and brings both engines up.
    pub(crate) fn new(pdev: &'bound pci::Device<Bound>, bar: Bar0<'bound>) -> Result<Self> {
        let dev = pdev.as_ref();
        let words = |pages: usize| Coherent::<u32>::zeroed_slice(dev, pages * PAGE / 4, GFP_KERNEL);
        let ring = |index: usize| -> Result<Ring> {
            // Each engine's pages follow the previous engine's in the global GTT.
            let before: usize = LAYOUTS[..index].iter().map(|l| 1 + l.context_pages + RING_PAGES).sum();
            Ok(Ring {
                hwsp: words(1)?,
                context: words(LAYOUTS[index].context_pages)?,
                ring: words(RING_PAGES)?,
                ggtt: GGTT_BASE + (before * PAGE) as u32,
                last_client: 0,
                seqno: 0,
                fresh_context: true,
            })
        };
        let mut engine =
            Self { pdev, bar, rings: [ring(0)?, ring(1)?, ring(2)?], ggtt_scratch: words(1)?, hangs: 0, dead: false };
        engine.start()?;
        Ok(engine)
    }

    fn rd(&self, reg: usize) -> Result<u32> {
        self.bar.try_read32(reg)
    }

    fn wr(&self, reg: usize, value: u32) -> Result {
        self.bar.try_write32(value, reg)
    }

    /// Polls `reg` until `(value & mask) == want`.
    fn wait_reg(&self, reg: usize, mask: u32, want: u32, limit: Delta) -> Result {
        read_poll_timeout(|| self.rd(reg), |v| v & mask == want, Delta::from_micros(10), limit)?;
        Ok(())
    }

    fn forcewake(&self) -> Result {
        self.wr(FORCEWAKE_GT, masked_enable(1))?;
        self.wait_reg(FORCEWAKE_ACK_GT, 1, 1, HANDSHAKE)?;
        for layout in &LAYOUTS {
            self.wr(layout.forcewake, masked_enable(1))?;
            self.wait_reg(layout.forcewake_ack, 1, 1, HANDSHAKE)?;
        }
        // No render-C6: the engines stay awake while the driver is bound.
        self.wr(RC_CONTROL, 0)?;
        // Ask for the highest GT frequency (the capability is in 50 MHz
        // units, requests in thirds of that); left alone, the GT idles at
        // its lowest. Frequency control runs in the mode i915 uses, so that
        // the request is honoured.
        let max = self.rd(RP_STATE_CAP)? & 0xff;
        const NORMAL_MODE: u32 = 2 << 9;
        const MEDIA_IS_GFX: u32 = 1 << 8;
        const ENABLE: u32 = 1 << 7;
        const UP_BUSY_AVG: u32 = 2 << 3;
        const DOWN_IDLE_AVG: u32 = 2;
        self.wr(RP_IDLE_HYSTERESIS, 0xa)?;
        self.wr(RP_CONTROL, NORMAL_MODE | MEDIA_IS_GFX | ENABLE | UP_BUSY_AVG | DOWN_IDLE_AVG)?;
        self.wr(RPNSWREQ, (max * 3) << 23)
    }

    /// Full bring-up from whatever state the GPU is in.
    fn start(&mut self) -> Result {
        self.forcewake()?;
        self.wr(GDRST, GRDOM_FULL)?;
        self.wait_reg(GDRST, GRDOM_FULL, 0, Delta::from_millis(500))?;
        self.forcewake()?;

        for (i, attribute) in PAT.into_iter().enumerate() {
            self.wr(PAT_INDEX + 4 * i, attribute)?;
        }
        for i in 0..64 {
            let value = MOCS.iter().find(|&&(index, _)| index == i).map_or(MOCS_UNUSED, |&(_, v)| v);
            self.wr(GLOBAL_MOCS + 4 * i, value)?;
        }

        // The global GTT still holds whatever firmware and earlier drivers
        // mapped, by now pointing at memory that belongs to others. Nothing
        // unprivileged can reach it, but nothing should be there to reach
        // either: every entry goes to a page of ours.
        let scratch = self.ggtt_scratch.dma_address() | 1;
        for index in 0..GGTT_ENTRIES {
            self.bar.try_write64(scratch, GGTT_PTES + index * 8)?;
        }

        // Per engine: status page, context, ring, in that order.
        let mut last = (0, 0);
        for (layout, ring) in LAYOUTS.iter().zip(&self.rings) {
            let objects = [
                (ring.hwsp.dma_address(), 1),
                (ring.context.dma_address(), layout.context_pages),
                (ring.ring.dma_address(), RING_PAGES),
            ];
            let mut index = (ring.ggtt >> 12) as usize;
            for (address, pages) in objects {
                for page in 0..pages {
                    let pte = (address + (page * PAGE) as u64) | 1;
                    self.bar.try_write64(pte, GGTT_PTES + index * 8)?;
                    last = (index, pte);
                    index += 1;
                }
            }
        }
        self.flush_ggtt()?;
        // The table must really reach as far as we assume it does.
        if self.bar.try_read64(GGTT_PTES + last.0 * 8)? != last.1 {
            dev_err!(self.pdev, "the global GTT is smaller than this driver assumes\n");
            return Err(ENODEV);
        }

        // Intel workaround 14011060649 (Tiger Lake to Alder Lake): keep a clock
        // in the video engine running that its gating logic stops wrongly.
        self.wr(VDBOX_CGCTL3F10, self.rd(VDBOX_CGCTL3F10)? | 1 << 22)?;

        self.start_engine(Which::Video)?;
        self.start_engine(Which::Enhance)?;
        self.start_engine(Which::Render)
    }

    fn flush_ggtt(&self) -> Result {
        self.wr(GFX_FLSH_CNTL, 1)?;
        self.rd(GFX_FLSH_CNTL).map(|_| ())
    }

    fn zero(memory: &Coherent<[u32]>) -> Result {
        for i in 0..memory.len() {
            io_write!(memory, [try: i], 0);
        }
        Ok(())
    }

    /// Puts an engine in execlists mode with a clean status page and context.
    fn start_engine(&mut self, which: Which) -> Result {
        let base = LAYOUTS[which as usize].base;
        let ring = &self.rings[which as usize];
        Self::zero(&ring.hwsp)?;
        let reset_index = CSB_ENTRIES - 1;
        io_write!(ring.hwsp, [try: HWSP_CSB_WRITE], reset_index);
        io_write!(ring.hwsp, [try: HWSP_SEQNO], ring.seqno);

        self.wr(base + RING_MODE, masked_enable(1 << 3))?;
        self.wr(base + RING_MI_MODE, masked_disable(STOP_RING))?;
        self.wr(base + RING_HWS_PGA, ring.ggtt)?;
        self.rd(base + RING_HWS_PGA)?;
        self.wr(base + RING_CONTEXT_STATUS_PTR, 0xffff << 16 | reset_index << 8 | reset_index)?;
        // No register is open to unprivileged batches.
        for slot in 0..NONPRIV_SLOTS {
            self.wr(base + RING_FORCE_TO_NONPRIV + 4 * slot, 0)?;
        }
        self.init_context(which)
    }

    /// Writes a pristine context image: a per-process status page, then
    /// register state in the layout the engine saves and restores. Done at
    /// start and whenever the client changes, so that no engine state set by
    /// one client's batches is restored for another.
    fn init_context(&mut self, which: Which) -> Result {
        let base = LAYOUTS[which as usize].base as u32;
        let ring = &mut self.rings[which as usize];
        Self::zero(&ring.context)?;
        let load_registers = |count: u32| 0x22 << 23 | (2 * count - 1) | 1 << 12 | 1 << 19;
        ring.context_reg(1, load_registers(13))?;
        let first = [0x244u32, 0x34, 0x30, 0x38, 0x3c, 0x168, 0x140, 0x110, 0x1c0, 0x1c4, 0x1c8, 0x180, 0x2b4];
        for (i, r) in first.into_iter().enumerate() {
            ring.context_reg(2 + 2 * i, base + r)?;
        }
        ring.context_reg(0x21, load_registers(9))?;
        let second = [0x3a8u32, 0x28c, 0x288, 0x284, 0x280, 0x27c, 0x278, 0x274, 0x270];
        for (i, r) in second.into_iter().enumerate() {
            ring.context_reg(0x22 + 2 * i, base + r)?;
        }
        if which == Which::Render {
            // The render engine's image goes on: two more register groups,
            // then state the engine fills in itself when it first saves.
            ring.context_reg(0x34, load_registers(3))?;
            for (i, r) in [0x1b0u32, 0x5a8, 0x5ac].into_iter().enumerate() {
                ring.context_reg(0x35 + 2 * i, base + r)?;
            }
            ring.context_reg(0x41, 0x22 << 23 | 1)?;
            ring.context_reg(0x42, base + 0xc8)?;
        } else {
            ring.context_reg(0x34, 0x0a << 23 | 1)?;
        }
        ring.context_reg(0x61, masked_disable(STOP_RING))?;
        ring.fresh_context = true;
        Ok(())
    }

    /// Resets an engine after a hang and brings it back up.
    fn recover(&mut self, which: Which) -> Result {
        // The enhancement engine shares the scaler with the video engine,
        // and resetting one of them alone needs a handshake over who holds
        // it. A hang there is rare enough to reset everything instead.
        if which == Which::Enhance {
            return self.start();
        }
        if which == Which::Render {
            return self.start();
        }
        let layout = &LAYOUTS[which as usize];
        let engine_reset = (|| -> Result {
            self.wr(layout.base + RING_RESET_CTL, masked_enable(1))?;
            self.wait_reg(layout.base + RING_RESET_CTL, 2, 2, Delta::from_millis(10))?;
            self.wr(GDRST, layout.reset_domain)?;
            self.wait_reg(GDRST, layout.reset_domain, 0, Delta::from_millis(100))?;
            self.wr(layout.base + RING_RESET_CTL, masked_disable(1))?;
            self.forcewake()?;
            self.start_engine(which)
        })();
        match engine_reset {
            Ok(()) => Ok(()),
            // The engine would not reset on its own: reset the whole GT.
            Err(_) => self.start(),
        }
    }

    /// Makes both engines forget every address translation they have
    /// cached. Called with them idle, before memory they could reach is
    /// released and before every batch, so that page table changes always
    /// take effect.
    pub(crate) fn invalidate_tlb(&self) -> Result {
        if self.dead {
            return Ok(());
        }
        for layout in &LAYOUTS {
            self.wr(layout.tlb_invalidate, if layout.tlb_masked { masked_enable(1) } else { 1 })?;
            self.wait_reg(layout.tlb_invalidate, 1, 0, Delta::from_millis(4))?;
        }
        Ok(())
    }

    /// True once the engine has switched our context out and saved it.
    fn idle(ring: &Ring) -> Result<bool> {
        let write = io_read!(ring.hwsp, [try: HWSP_CSB_WRITE]) % CSB_ENTRIES;
        let event = io_read!(ring.hwsp, [try: HWSP_CSB + 2 * write as usize]);
        // The context the engine switched to; all ones means none.
        Ok(event >> 15 & 0x7ff == 0x7ff)
    }

    fn finished(ring: &Ring, seqno: u32) -> Result<bool> {
        Ok(io_read!(ring.hwsp, [try: HWSP_SEQNO]) == seqno && Self::idle(ring)?)
    }

    /// Runs the batch at GPU address `batch` on engine `which`, in the
    /// address space whose top-level page table is at bus address `pml4`,
    /// and waits for it. `ETIMEDOUT` if it did not finish within `limit`;
    /// the engine has then been reset.
    pub(crate) fn execute(&mut self, which: Which, client: u64, pml4: u64, batch: u64, limit: Delta) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        self.invalidate_tlb()?;
        if client != self.rings[which as usize].last_client {
            self.init_context(which)?;
            self.rings[which as usize].last_client = client;
        }
        let layout = &LAYOUTS[which as usize];
        let ring = &mut self.rings[which as usize];
        ring.seqno = ring.seqno.wrapping_add(1);
        let seqno = ring.seqno;
        // The ring: enter the batch without privileges, then leave a
        // completion marker in the status page.
        let words = [
            0x31 << 23 | 1 << 8 | 1,
            batch as u32,
            (batch >> 32) as u32,
            0,
            0x20 << 23 | 1 << 22 | 2,
            ring.ggtt + (HWSP_SEQNO * 4) as u32,
            0,
            seqno,
        ];
        for (i, word) in words.into_iter().enumerate() {
            io_write!(ring.ring, [try: i], word);
        }

        let restore = if ring.fresh_context { masked_enable(1) } else { masked_disable(1) };
        ring.context_reg(0x03, masked_enable(1 << 3) | restore)?;
        ring.context_reg(0x05, 0)?;
        ring.context_reg(0x07, (words.len() * 4) as u32)?;
        ring.context_reg(0x09, ring.ring_ggtt())?;
        ring.context_reg(0x0b, ((RING_PAGES - 1) * PAGE) as u32 | 1)?;
        ring.context_reg(0x31, (pml4 >> 32) as u32)?;
        ring.context_reg(0x33, pml4 as u32)?;

        // Context descriptor: valid, privileged ring, 4-level tables, force a
        // restore (so the page tables are loaded afresh); context id 1; the
        // engine's class.
        let descriptor = ring.context_ggtt() as u64 | 1 | 1 << 2 | 3 << 3 | 1 << 8 | 1u64 << 37 | layout.class << 61;
        let base = layout.base;
        let ring = &self.rings[which as usize];
        self.wr(base + RING_EXECLIST_SQ_CONTENTS + 8, 0)?;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS + 12, 0)?;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS, descriptor as u32)?;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS + 4, (descriptor >> 32) as u32)?;
        self.wr(base + RING_EXECLIST_CONTROL, 1)?;

        let done = read_poll_timeout(|| Self::finished(ring, seqno), |&done| done, Delta::from_micros(50), limit);
        if let Err(e) = done {
            self.hangs += 1;
            // Any client can cause this at will: do not let it fill the log.
            if self.hangs <= 8 || self.hangs.is_power_of_two() {
                dev_warn!(
                    self.pdev,
                    "{} batch did not finish ({:?}): head {:#x} tail {:#x}, resetting\n",
                    layout.name,
                    e,
                    self.rd(base + RING_HEAD).unwrap_or(0),
                    self.rd(base + RING_TAIL).unwrap_or(0)
                );
            }
            if self.recover(which).is_err() {
                self.wedge();
            }
            return Err(ETIMEDOUT);
        }
        self.rings[which as usize].fresh_context = false;
        Ok(())
    }

    /// Verifies that the engines still use the driver's status pages and
    /// settings, and that the completion markers are the ones last asked
    /// for. `EIO` if not.
    pub(crate) fn self_check(&self) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        let mut intact = self.rd(PAT_INDEX + 16)? == PAT[4];
        for (layout, ring) in LAYOUTS.iter().zip(&self.rings) {
            intact &= self.rd(layout.base + RING_HWS_PGA)? == ring.ggtt
                && io_read!(ring.hwsp, [try: HWSP_SEQNO]) == ring.seqno;
        }
        if intact { Ok(()) } else { Err(EIO) }
    }

    /// Last resort when the GPU cannot be reset: forbid it all memory access,
    /// so that nothing it still does can reach memory we release later.
    fn wedge(&mut self) {
        self.dead = true;
        // Whatever the bus-master switch below achieves, nothing the GPU
        // could reach is freed from now on.
        crate::vm::set_wedged();
        let config = self.pdev.config_space();
        const COMMAND: usize = 4;
        const BUS_MASTER: u16 = 1 << 2;
        if let Ok(command) = config.try_read16(COMMAND) {
            let _ = config.try_write16(command & !BUS_MASTER, COMMAND);
        }
        dev_err!(self.pdev, "GPU did not reset; its memory access is now disabled\n");
    }

    /// Stops the GPU for good: called when the driver lets go of the device.
    pub(crate) fn shutdown(&mut self) {
        if self.dead {
            return;
        }
        self.dead = true;
        let stopped = (|| -> Result {
            self.wr(GDRST, GRDOM_FULL)?;
            self.wait_reg(GDRST, GRDOM_FULL, 0, Delta::from_millis(500))?;
            // No global GTT entry may outlive the memory behind it.
            for index in 0..GGTT_ENTRIES {
                self.bar.try_write64(0, GGTT_PTES + index * 8)?;
            }
            self.flush_ggtt()?;
            for layout in &LAYOUTS {
                self.wr(layout.forcewake, masked_disable(1))?;
            }
            self.wr(FORCEWAKE_GT, masked_disable(1))
        })();
        if stopped.is_err() {
            self.dead = false;
            self.wedge();
        }
    }
}

impl Drop for Engine<'_> {
    /// Unbinding stops the GPU explicitly; this covers every other way the
    /// engine can go away (a probe that fails after bring-up, for one), so
    /// that the hardware never keeps pointers to memory that is being freed.
    fn drop(&mut self) {
        self.shutdown();
    }
}

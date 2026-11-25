// SPDX-License-Identifier: MIT

//! The video engine: power, reset, the global GTT, one logical ring context,
//! execlists submission and completion. No GPU firmware is involved.
//!
//! The engine runs one batch at a time, each in the address space of the
//! client that submitted it. The context image, the ring and the status page
//! belong to the driver and are reachable only through the global GTT, which
//! unprivileged batches cannot address.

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

const HWSP_GGTT: u32 = GGTT_BASE;
const CONTEXT_GGTT: u32 = HWSP_GGTT + PAGE as u32;
const RING_GGTT: u32 = CONTEXT_GGTT + (CONTEXT_PAGES * PAGE) as u32;
const GGTT_PAGES: usize = 1 + CONTEXT_PAGES + RING_PAGES;
/// Index of the register state within the context image, in 32-bit words:
/// it follows a one-page per-process status page.
const CONTEXT_REGS: usize = PAGE / 4;

/// How long a short hardware handshake may take.
const HANDSHAKE: Delta = Delta::from_millis(50);

pub(crate) struct Engine<'bound> {
    pdev: &'bound pci::Device<Bound>,
    bar: Bar0<'bound>,
    hwsp: Coherent<[u32]>,
    context: Coherent<[u32]>,
    ring: Coherent<[u32]>,
    /// What every global GTT entry other than ours points at.
    ggtt_scratch: Coherent<[u32]>,
    /// The client whose batch ran last: the context image carries its state.
    last_client: u64,
    /// Batches that did not finish, for rationing the log.
    hangs: u64,
    seqno: u32,
    /// True until the context has run once: there is no saved state to restore.
    fresh_context: bool,
    /// Set when the engine could not be brought back after a hang, or the
    /// driver is being unbound. Nothing runs after that.
    dead: bool,
}

impl<'bound> Engine<'bound> {
    /// Takes over the GPU and brings the video engine up.
    pub(crate) fn new(pdev: &'bound pci::Device<Bound>, bar: Bar0<'bound>) -> Result<Self> {
        let dev = pdev.as_ref();
        let words = |pages: usize| Coherent::<u32>::zeroed_slice(dev, pages * PAGE / 4, GFP_KERNEL);
        let mut engine = Self {
            pdev,
            bar,
            hwsp: words(1)?,
            context: words(CONTEXT_PAGES)?,
            ring: words(RING_PAGES)?,
            ggtt_scratch: words(1)?,
            last_client: 0,
            hangs: 0,
            seqno: 0,
            fresh_context: true,
            dead: false,
        };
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
        self.wr(FORCEWAKE_MEDIA_VDBOX0, masked_enable(1))?;
        self.wait_reg(FORCEWAKE_ACK_MEDIA_VDBOX0, 1, 1, HANDSHAKE)?;
        // No render-C6: the engine stays awake while the driver is bound.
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

        // Global GTT: status page, context, ring, in that order from GGTT_BASE.
        let objects = [
            (self.hwsp.dma_address(), 1),
            (self.context.dma_address(), CONTEXT_PAGES),
            (self.ring.dma_address(), RING_PAGES),
        ];
        let mut index = (GGTT_BASE >> 12) as usize;
        for (address, pages) in objects {
            for page in 0..pages {
                let pte = (address + (page * PAGE) as u64) | 1;
                self.bar.try_write64(pte, GGTT_PTES + index * 8)?;
                index += 1;
            }
        }
        self.flush_ggtt()?;
        // The table must really reach as far as we assume it does.
        let last = (GGTT_BASE >> 12) as usize + GGTT_PAGES - 1;
        let expected = (self.ring.dma_address() + ((RING_PAGES - 1) * PAGE) as u64) | 1;
        if self.bar.try_read64(GGTT_PTES + last * 8)? != expected {
            dev_err!(self.pdev, "the global GTT is smaller than this driver assumes\n");
            return Err(ENODEV);
        }

        self.start_engine()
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

    fn context_reg(&self, index: usize, value: u32) -> Result {
        io_write!(self.context, [try: CONTEXT_REGS + index], value);
        Ok(())
    }

    /// Puts the engine in execlists mode with a clean status page and context.
    fn start_engine(&mut self) -> Result {
        Self::zero(&self.hwsp)?;
        let reset_index = CSB_ENTRIES - 1;
        io_write!(self.hwsp, [try: HWSP_CSB_WRITE], reset_index);
        io_write!(self.hwsp, [try: HWSP_SEQNO], self.seqno);

        // Intel workaround 14011060649 (Tiger Lake to Alder Lake): keep a clock
        // in the video engine running that its gating logic stops wrongly.
        self.wr(VDBOX_CGCTL3F10, self.rd(VDBOX_CGCTL3F10)? | 1 << 22)?;

        self.wr(RING_MODE, masked_enable(1 << 3))?;
        self.wr(RING_MI_MODE, masked_disable(STOP_RING))?;
        self.wr(RING_HWS_PGA, HWSP_GGTT)?;
        self.rd(RING_HWS_PGA)?;
        self.wr(RING_CONTEXT_STATUS_PTR, 0xffff << 16 | reset_index << 8 | reset_index)?;
        // No register is open to unprivileged batches.
        for slot in 0..NONPRIV_SLOTS {
            self.wr(RING_FORCE_TO_NONPRIV + 4 * slot, 0)?;
        }
        self.init_context()
    }

    /// Writes a pristine context image: a per-process status page, then
    /// register state in the layout the engine saves and restores. Done at
    /// start and whenever the client changes, so that no engine state set by
    /// one client's batches is restored for another.
    fn init_context(&mut self) -> Result {
        Self::zero(&self.context)?;
        let load_registers = |count: u32| 0x22 << 23 | (2 * count - 1) | 1 << 12 | 1 << 19;
        self.context_reg(1, load_registers(13))?;
        let first = [0x244u32, 0x34, 0x30, 0x38, 0x3c, 0x168, 0x140, 0x110, 0x1c0, 0x1c4, 0x1c8, 0x180, 0x2b4];
        for (i, r) in first.into_iter().enumerate() {
            self.context_reg(2 + 2 * i, VCS0 as u32 + r)?;
        }
        self.context_reg(0x21, load_registers(9))?;
        let second = [0x3a8u32, 0x28c, 0x288, 0x284, 0x280, 0x27c, 0x278, 0x274, 0x270];
        for (i, r) in second.into_iter().enumerate() {
            self.context_reg(0x22 + 2 * i, VCS0 as u32 + r)?;
        }
        self.context_reg(0x34, 0x0a << 23 | 1)?;
        self.context_reg(0x61, masked_disable(STOP_RING))?;
        self.fresh_context = true;
        Ok(())
    }

    /// Resets the video engine after a hang and brings it back up.
    fn recover(&mut self) -> Result {
        let engine_reset = (|| -> Result {
            self.wr(RING_RESET_CTL, masked_enable(1))?;
            self.wait_reg(RING_RESET_CTL, 2, 2, Delta::from_millis(10))?;
            self.wr(GDRST, GRDOM_MEDIA)?;
            self.wait_reg(GDRST, GRDOM_MEDIA, 0, Delta::from_millis(100))?;
            self.wr(RING_RESET_CTL, masked_disable(1))?;
            self.forcewake()?;
            self.start_engine()
        })();
        match engine_reset {
            Ok(()) => Ok(()),
            // The engine would not reset on its own: reset the whole GT.
            Err(_) => self.start(),
        }
    }

    /// Makes the engine forget every address translation it has cached.
    /// Called with the engine idle, before memory it could reach is released
    /// and before every batch, so that page table changes always take effect.
    pub(crate) fn invalidate_tlb(&self) -> Result {
        if self.dead {
            return Ok(());
        }
        self.wr(VD_TLB_INV_CR, masked_enable(1))?;
        self.wait_reg(VD_TLB_INV_CR, 1, 0, Delta::from_millis(4))
    }

    /// True once the engine has switched our context out and saved it.
    fn idle(&self) -> Result<bool> {
        let write = io_read!(self.hwsp, [try: HWSP_CSB_WRITE]) % CSB_ENTRIES;
        let event = io_read!(self.hwsp, [try: HWSP_CSB + 2 * write as usize]);
        // The context the engine switched to; all ones means none.
        Ok(event >> 15 & 0x7ff == 0x7ff)
    }

    fn finished(&self, seqno: u32) -> Result<bool> {
        Ok(io_read!(self.hwsp, [try: HWSP_SEQNO]) == seqno && self.idle()?)
    }

    /// Runs the batch at GPU address `batch` in the address space whose
    /// top-level page table is at bus address `pml4`, and waits for it.
    /// `ETIMEDOUT` if it did not finish within `limit`; the engine has then
    /// been reset.
    pub(crate) fn execute(&mut self, client: u64, pml4: u64, batch: u64, limit: Delta) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        self.invalidate_tlb()?;
        if client != self.last_client {
            self.init_context()?;
            self.last_client = client;
        }
        self.seqno = self.seqno.wrapping_add(1);
        // The ring: enter the batch without privileges, then leave a
        // completion marker in the status page.
        let ring = [
            0x31 << 23 | 1 << 8 | 1,
            batch as u32,
            (batch >> 32) as u32,
            0,
            0x20 << 23 | 1 << 22 | 2,
            HWSP_GGTT + (HWSP_SEQNO * 4) as u32,
            0,
            self.seqno,
        ];
        for (i, word) in ring.into_iter().enumerate() {
            io_write!(self.ring, [try: i], word);
        }

        let restore = if self.fresh_context { masked_enable(1) } else { masked_disable(1) };
        self.context_reg(0x03, masked_enable(1 << 3) | restore)?;
        self.context_reg(0x05, 0)?;
        self.context_reg(0x07, (ring.len() * 4) as u32)?;
        self.context_reg(0x09, RING_GGTT)?;
        self.context_reg(0x0b, ((RING_PAGES - 1) * PAGE) as u32 | 1)?;
        self.context_reg(0x31, (pml4 >> 32) as u32)?;
        self.context_reg(0x33, pml4 as u32)?;

        // Context descriptor: valid, privileged ring, 4-level tables, force a
        // restore (so the page tables are loaded afresh); context id 1 on
        // video class 0.
        let descriptor = CONTEXT_GGTT as u64 | 1 | 1 << 2 | 3 << 3 | 1 << 8 | 1u64 << 37 | 1u64 << 61;
        self.wr(RING_EXECLIST_SQ_CONTENTS + 8, 0)?;
        self.wr(RING_EXECLIST_SQ_CONTENTS + 12, 0)?;
        self.wr(RING_EXECLIST_SQ_CONTENTS, descriptor as u32)?;
        self.wr(RING_EXECLIST_SQ_CONTENTS + 4, (descriptor >> 32) as u32)?;
        self.wr(RING_EXECLIST_CONTROL, 1)?;

        let seqno = self.seqno;
        let done = read_poll_timeout(|| self.finished(seqno), |&done| done, Delta::from_micros(50), limit);
        if let Err(e) = done {
            self.hangs += 1;
            // Any client can cause this at will: do not let it fill the log.
            if self.hangs <= 8 || self.hangs.is_power_of_two() {
                dev_warn!(
                    self.pdev,
                    "batch did not finish ({:?}): head {:#x} tail {:#x}, resetting the engine\n",
                    e,
                    self.rd(RING_HEAD).unwrap_or(0),
                    self.rd(RING_TAIL).unwrap_or(0)
                );
            }
            if self.recover().is_err() {
                self.wedge();
            }
            return Err(ETIMEDOUT);
        }
        self.fresh_context = false;
        Ok(())
    }

    /// Verifies that the engine still uses the driver's status page and
    /// settings, and that the completion marker is the one last asked for.
    /// `EIO` if not.
    pub(crate) fn self_check(&self) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        let intact = self.rd(RING_HWS_PGA)? == HWSP_GGTT
            && self.rd(PAT_INDEX + 16)? == PAT[4]
            && io_read!(self.hwsp, [try: HWSP_SEQNO]) == self.seqno;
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
            self.wr(FORCEWAKE_MEDIA_VDBOX0, masked_disable(1))?;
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

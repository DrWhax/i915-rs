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
    alloc::kvec::InsertError,
    device::{
        Bound,
        Device, //
    },
    dma::Coherent,
    io::{
        io_read,
        io_write,
        poll::{
            read_poll_timeout,
            read_poll_timeout_atomic, //
        },
        Io, //
    },
    drm::fence::Fence,
    pci,
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{
            ordering::Relaxed,
            Atomic, //
        },
        new_spinlock_irq,
        Arc,
        Mutex,
        SpinLockIrq, //
    },
    time::{
        Delta,
        Instant,
        Monotonic, //
    }, //
};

use crate::{
    gem::Bo,
    regs::*,
    uc::Uc,
    vm::Vm, //
};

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


/// What differs between the engines.
struct Layout {
    name: &'static str,
    /// The engine's register block.
    base: usize,
    forcewake: usize,
    forcewake_ack: usize,
    tlb_invalidate: usize,
    /// The register that invalidates the engine's cache of the tables that
    /// locate compression data.
    aux_invalidate: u32,
    /// Whether that register takes its bit with a write-enable mask.
    tlb_masked: bool,
    reset_domain: u32,
    context_pages: usize,
    /// Engine class in the context descriptor.
    class: u64,
}

/// The engines in the order of [`LAYOUTS`] (and of the lanes).
const LAYOUTS_WHICH: [Which; 3] = [Which::Video, Which::Enhance, Which::Render];

const LAYOUTS: [Layout; 3] = [
    Layout {
        name: "video",
        base: VCS0,
        forcewake: FORCEWAKE_MEDIA_VDBOX0,
        forcewake_ack: FORCEWAKE_ACK_MEDIA_VDBOX0,
        tlb_invalidate: VD_TLB_INV_CR,
        aux_invalidate: 0x4218,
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
        aux_invalidate: 0x4238,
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
        aux_invalidate: 0x4208,
        tlb_masked: false,
        reset_domain: GRDOM_RENDER,
        context_pages: RENDER_CONTEXT_PAGES,
        class: 0,
    },
];

/// HWSP dword index for context `slot`'s completion seqno.
/// Spaced by 2 dwords (8 bytes) because `MI_FLUSH_DW` uses address bit 2 for
/// `GLOBAL_ADDRESS` and therefore requires 8-byte aligned destination addresses.
#[inline]
const fn hwsp_seqno_word(slot: usize) -> usize {
    HWSP_SEQNO + slot * 2
}

/// One engine's memory and bookkeeping.
struct Ring {
    /// (Shared with the interrupt handler: see `Signals`.)
    hwsp: Arc<Coherent<[u32]>>,
    /// Two per-port ring buffers so Port 0 and Port 1 (ELSP dual-port)
    /// execute different contexts concurrently without clobbering each other's rings.
    rings: [Coherent<[u32]>; 2],
    /// Global GTT address of the status page. `CONTEXT_SLOTS` context windows
    /// follow it, then the two rings.
    ggtt: u32,
    context_pages: usize,
    seqno: u32,
    /// Last completion seqno emitted per GGTT context slot (`HWSP[hwsp_seqno_word(slot)]`).
    slot_seqno: [u32; CONTEXT_SLOTS],
}

/// Number of per-engine GGTT context windows kept mapped so alternating
/// contexts (e.g. a 3D client and Wayland compositor) switch without rewriting
/// GGTT PTEs or flushing the GGTT on every frame.
const CONTEXT_SLOTS: usize = 4;

impl Ring {
    fn context_ggtt(&self, slot: usize) -> u32 {
        self.ggtt + ((1 + slot * self.context_pages) * PAGE) as u32
    }

    fn ring_ggtt(&self, ring_idx: usize) -> u32 {
        self.ggtt + ((1 + CONTEXT_SLOTS * self.context_pages + ring_idx * RING_PAGES) * PAGE) as u32
    }
}

/// The state of one context on one engine, as the engine saves and restores
/// it: a per-process status page, then register state in a fixed layout,
/// then (for the render engine) all of its pipeline state.
pub(crate) struct ContextImage {
    which: Which,
    memory: Coherent<[u32]>,
    /// True until the context has run once: there is no saved state to restore.
    fresh: bool,
    /// How many of the context's batches had to be stopped by a reset.
    hung: u32,
    /// Names the sequence of the fences of this context's jobs here. (One
    /// per context and engine, because that is the unit whose jobs are
    /// done in the order they came in.)
    timeline: u64,
}

/// The job a fence of this driver stands for: its number and its engine.
pub(crate) fn job_of(fence_number: u64) -> (u64, usize) {
    (fence_number >> 2, (fence_number & 3) as usize)
}

impl ContextImage {
    pub(crate) fn new(dev: &Device<Bound>, which: Which) -> Result<Self> {
        let layout = &LAYOUTS[which as usize];
        crate::gem::take(layout.context_pages)?;
        let memory = match Coherent::<u32>::zeroed_slice(dev, layout.context_pages * PAGE / 4, GFP_KERNEL_ACCOUNT) {
            Ok(memory) => memory,
            Err(e) => {
                crate::gem::give(layout.context_pages);
                return Err(e.into());
            }
        };
        // (From here on, dropping the image gives the pages back.)
        let image = Self { which, memory, fresh: true, hung: 0, timeline: Fence::new_context() };
        let base = layout.base as u32;
        let load_registers = |count: u32| 0x22 << 23 | (2 * count - 1) | 1 << 12 | 1 << 19;
        image.reg(1, load_registers(13))?;
        let first = [0x244u32, 0x34, 0x30, 0x38, 0x3c, 0x168, 0x140, 0x110, 0x1c0, 0x1c4, 0x1c8, 0x180, 0x2b4];
        for (i, r) in first.into_iter().enumerate() {
            image.reg(2 + 2 * i, base + r)?;
        }
        image.reg(0x21, load_registers(9))?;
        let second = [0x3a8u32, 0x28c, 0x288, 0x284, 0x280, 0x27c, 0x278, 0x274, 0x270];
        for (i, r) in second.into_iter().enumerate() {
            image.reg(0x22 + 2 * i, base + r)?;
        }
        if which == Which::Render {
            // The render engine's image goes on: two more register groups,
            // then state the engine fills in itself when it first saves.
            image.reg(0x34, load_registers(3))?;
            for (i, r) in [0x1b0u32, 0x5a8, 0x5ac].into_iter().enumerate() {
                image.reg(0x35 + 2 * i, base + r)?;
            }
            image.reg(0x41, 0x22 << 23 | 1)?;
            image.reg(0x42, base + 0xc8)?;
        } else {
            image.reg(0x34, 0x0a << 23 | 1)?;
        }
        image.reg(0x61, masked_disable(STOP_RING))?;
        Ok(image)
    }

    pub(crate) fn hung(&self) -> u32 {
        self.hung
    }

    fn reg(&self, index: usize, value: u32) -> Result {
        io_write!(self.memory, [try: CONTEXT_REGS + index], value);
        Ok(())
    }
}

impl Drop for ContextImage {
    fn drop(&mut self) {
        crate::gem::give(LAYOUTS[self.which as usize].context_pages);
    }
}

/// A batch to run: what user space submitted, with everything it needs kept
/// alive until it is done.
pub(crate) struct Job {
    pub(crate) image: Arc<Mutex<ContextImage>>,
    pub(crate) vm: Arc<Mutex<Vm>>,
    /// `Vm::generation()` at submission time, used to skip redundant TLB flushes
    /// when chaining batches on the same context with unchanged page tables.
    pub(crate) vm_gen: u64,
    /// GPU address of the first command.
    pub(crate) batch: u64,
    /// The buffers the client named: kept so that none is freed under the GPU.
    #[allow(dead_code)]
    pub(crate) objects: KVec<ARef<Bo>>,
    /// Signalled when the job is done.
    pub(crate) fence: Fence,
    /// Set if the job is not to run: it then fails with this error when
    /// its turn comes, so that fences still signal in order.
    pub(crate) error: Option<Error>,
    /// The job's number: jobs of one engine run in the order of their numbers.
    pub(crate) number: u64,
    /// Per engine, the number of the last job there that has to be done
    /// before this one starts: jobs that wrote what this one reads, or
    /// that use what this one writes. (On its own engine this only decides
    /// which waiting jobs it may be put ahead of: see `Engine::submit`.)
    pub(crate) after: [u64; 3],
    /// The priority of the job's context: higher goes first.
    pub(crate) priority: i32,
    /// Process (TGID) that submitted this job, for per-client fairness across FDs.
    pub(crate) tgid: i32,
    /// Number of same-TGID jobs already queued/flying when submitted (for fair interleaving).
    pub(crate) depth: u32,
    /// Set once the fence has been signalled (by the interrupt handler,
    /// ahead of the rest of the job's completion).
    pub(crate) signalled: bool,
    /// Per-client cumulative busy-time counters (`[RCS0, VCS0, VECS0]`, ns) for DRM `fdinfo`.
    pub(crate) client_busy: Arc<[Atomic<i64>; 3]>,
}

/// A job the hardware has been given.
struct Flight {
    job: Job,
    /// GGTT context slot (`0..CONTEXT_SLOTS`) this job was emitted for.
    slot: usize,
    /// What the engine leaves in `HWSP[HWSP_SEQNO + slot]` when the job is done.
    seqno: u32,
    /// Whether the interrupt handler was told to signal the job's fence.
    announced: bool,
    /// Monotonic timestamp when this job began executing at the head of Port 0.
    started: Instant<Monotonic>,
}

/// Second context preloaded into ELSP Port 1 behind the context running on Port 0,
/// so hardware switches directly to it without a CPU interrupt round-trip.
#[derive(Clone, Copy)]
struct Port1 {
    /// Index in `Lane::flying` where Port 1's jobs begin (always `>= 1`).
    start_idx: usize,
    slot: usize,
    ring: usize,
    tail: usize,
}

/// The work of one engine. The engines run side by side; a job waits for
/// jobs on other engines only where they share a buffer (see `Job::after`).
struct Lane {
    /// Jobs accepted and not yet given to the hardware, oldest first.
    queue: KVec<Job>,
    /// Jobs the hardware has, oldest first: Port 0's jobs followed by Port 1's
    /// (if `port1` is `Some`).
    flying: KVec<Flight>,
    /// Words of Port 0's ring used by Port 0's jobs in flight.
    tail: usize,
    /// Context images currently mapped into this engine's GGTT context windows,
    /// with LRU timestamps so hot contexts switch with zero GGTT remapping.
    slots: [Option<Arc<Mutex<ContextImage>>>; CONTEXT_SLOTS],
    slot_age: [u64; CONTEXT_SLOTS],
    slot_tick: u64,
    /// GGTT context slot and ring buffer (`0` or `1`) currently active on Port 0.
    active_slot: usize,
    active_ring: usize,
    /// Preloaded ELSP Port 1 context, if a different context is queued behind Port 0.
    port1: Option<Port1>,
    /// `(vm_ptr, vm_gen)` of the last job emitted into the currently active ring,
    /// cleared on context switch, idle, or reset.
    last_vm: Option<(usize, u64)>,
    /// When the engine got to the oldest job in flight.
    started: Instant<Monotonic>,
    /// The engine is to be given a submission only once it has taken note
    /// of the one before, which shows as a new entry in its status buffer:
    /// where that buffer stood, and when, at the last submission, if it is
    /// not known to have been noted yet.
    told: Option<(u32, Instant<Monotonic>)>,
    /// Set when jobs were added to the ring that the engine has not been
    /// told about, because it had not noted the submission before.
    untold: bool,
    /// Whether the engine has run anything since its translations were
    /// last flushed by register: only then can it hold translations to
    /// buffers that were given up since (see `Engine::flush_used`).
    used: bool,
}

/// State shared with the hard-IRQ handler under a `SpinLockIrq`.
struct SignalState {
    waiting: [[Option<(usize, u32, Fence)>; MAX_FLYING]; 3],
    /// Non-completion events (`WATCHDOG | COMMAND_ERROR`) raised in hard-IRQ,
    /// drained by the threaded handler.
    raised: [u32; 3],
    /// True while any lane has queued jobs, untold ring updates, or pending VM reaps.
    needs_pump: bool,
    /// True while GPU interrupts are armed (cleared before suspend/shutdown).
    irq_enabled: bool,
    /// Pending PCH display hotplug event to deliver from the threaded IRQ handler.
    hotplug_pending: bool,
    /// Pipe FIFO underrun mask (`bit i = pipe i`) raised since last drain.
    underrun_mask: u8,
    /// Last `TC_HOTPLUG_CTL` value seen on a DE TC HPD interrupt.
    tc_hpd_ctl: u32,
}

/// Clears what the GPU has raised so that it can interrupt again, and
/// returns `(raised_engines, vblank_pipe_mask, hotplug_fired, underrun_mask, tc_hpd_ctl)`.
/// Safe in hard-IRQ.
fn ack_irq(bar: &Bar0<'_>) -> Result<([u32; 3], u8, bool, u8, u32)> {
    let mut raised = [0; 3];
    let mut vblank_mask = 0u8;
    let mut hotplug = false;
    let mut underrun_mask = 0u8;
    let mut tc_hpd_ctl = 0u32;
    let mstr = bar.try_read32(GFX_MSTR_IRQ)?;
    bar.try_write32(0, GFX_MSTR_IRQ)?;
    if mstr & (1 << 16) != 0 {
        let disp_ctl = bar.try_read32(crate::display::GEN11_DISPLAY_INT_CTL)?;
        bar.try_write32(0, crate::display::GEN11_DISPLAY_INT_CTL)?;
        for (pipe, bit) in [
            (0usize, crate::display::GEN11_DE_PIPE_A_IRQ),
            (1usize, crate::display::GEN11_DE_PIPE_B_IRQ),
            (2usize, crate::display::GEN11_DE_PIPE_C_IRQ),
            (3usize, crate::display::GEN11_DE_PIPE_D_IRQ),
        ] {
            if disp_ctl & bit != 0 {
                let iir_reg = crate::display::GEN8_DE_PIPE_IIR_BASE + pipe * 0x10;
                let iir = bar.try_read32(iir_reg)?;
                if iir != 0 {
                    bar.try_write32(iir, iir_reg)?;
                    if iir & crate::display::GEN8_PIPE_VBLANK != 0 {
                        vblank_mask |= 1u8 << pipe;
                    }
                    if iir & crate::display::GEN8_PIPE_FIFO_UNDERRUN != 0 {
                        underrun_mask |= 1u8 << pipe;
                        // Mask further underruns on this pipe until the next modeset (matches Linux i915).
                        let imr_reg = crate::display::GEN8_DE_PIPE_IMR_BASE + pipe * 0x10;
                        let imr = bar.try_read32(imr_reg)? | crate::display::GEN8_PIPE_FIFO_UNDERRUN;
                        bar.try_write32(imr, imr_reg)?;
                    }
                }
            }
        }
        if disp_ctl & crate::display::GEN11_DE_HPD_IRQ != 0 {
            let hpd_iir = bar.try_read32(crate::display::GEN11_DE_HPD_IIR)?;
            if hpd_iir != 0 {
                bar.try_write32(hpd_iir, crate::display::GEN11_DE_HPD_IIR)?;
                if hpd_iir & crate::display::GEN11_TC_HPD_MASK != 0 {
                    let ctl = bar.try_read32(crate::display::TC_HOTPLUG_CTL)?;
                    bar.try_write32(ctl, crate::display::TC_HOTPLUG_CTL)?;
                    tc_hpd_ctl = ctl;
                    hotplug = true;
                }
            }
        }
        if disp_ctl & crate::display::GEN11_DE_PCH_IRQ != 0 {
            let sde_iir = bar.try_read32(crate::display::SDEIIR)?;
            if sde_iir != 0 {
                bar.try_write32(sde_iir, crate::display::SDEIIR)?;
                if sde_iir & crate::display::SDE_DDI_B_HPD != 0 {
                    let ctl = bar.try_read32(crate::display::SHOTPLUG_CTL_DDI)?;
                    bar.try_write32(ctl, crate::display::SHOTPLUG_CTL_DDI)?;
                    hotplug = true;
                }
                if sde_iir & crate::display::SDE_TC_HPD_MASK != 0 {
                    let ctl = bar.try_read32(crate::display::SHOTPLUG_CTL_TC)?;
                    bar.try_write32(ctl, crate::display::SHOTPLUG_CTL_TC)?;
                    hotplug = true;
                }
            }
        }
        if disp_ctl & crate::display::GEN11_DISPLAY_IRQ_ENABLE != 0 {
            bar.try_write32(crate::display::GEN11_DISPLAY_IRQ_ENABLE, crate::display::GEN11_DISPLAY_INT_CTL)?;
        }
    }
    for group in 0..2 {
        let pending = bar.try_read32(GT_INTR_DW + 4 * group)?;
        for bit in (0..32).filter(|bit| pending >> bit & 1 == 1) {
            // Each source has to be selected, read and written back.
            bar.try_write32(1 << bit, IIR_REG_SELECTOR + 4 * group)?;
            let identity = read_poll_timeout_atomic(
                || bar.try_read32(INTR_IDENTITY_REG + 4 * group),
                |identity| identity >> 31 == 1,
                Delta::from_micros(1),
                100,
            );
            if let Ok(identity) = identity {
                // The low half says what happened, bits 16 to 18 on
                // which class of engine.
                let class = (identity >> 16 & 7) as u64;
                if let Some(lane) = LAYOUTS.iter().position(|layout| layout.class == class) {
                    raised[lane] |= identity & 0xffff;
                }
                bar.try_write32(identity, INTR_IDENTITY_REG + 4 * group)?;
            }
        }
        if pending != 0 {
            bar.try_write32(pending, GT_INTR_DW + 4 * group)?;
        }
    }
    bar.try_write32(1 << 31, GFX_MSTR_IRQ)?;
    Ok((raised, vblank_mask, hotplug, underrun_mask, tc_hpd_ctl))
}

/// What the hard-IRQ handler needs to acknowledge interrupts and signal
/// completed fences immediately without taking the engines' mutex (which may
/// be held across sleeps). When more pipelined jobs remain in flight on the
/// same context and no queued waiters or errors exist, hard-IRQ handles the
/// interrupt completely without waking the IRQ thread.
#[pin_data]
pub(crate) struct Signals<'bound> {
    bar: Arc<Bar0<'bound>>,
    pages: [Arc<Coherent<[u32]>>; 3],
    #[pin]
    state: SpinLockIrq<SignalState>,
}

impl<'bound> Signals<'bound> {
    fn new(bar: Arc<Bar0<'bound>>, pages: [Arc<Coherent<[u32]>>; 3]) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                bar,
                pages,
                state <- new_spinlock_irq!(SignalState {
                    waiting: core::array::from_fn(|_| core::array::from_fn(|_| None)),
                    raised: [0; 3],
                    needs_pump: false,
                    irq_enabled: false,
                    hotplug_pending: false,
                    underrun_mask: 0,
                    tc_hpd_ctl: 0,
                }),
            }),
            GFP_KERNEL,
        )
    }

    /// A job was given to an engine, behind those it already has.
    /// False if there was no room to note it (the fence is then signalled
    /// with the rest of the job's completion).
    fn expect(&self, lane: usize, slot: usize, seqno: u32, fence: &Fence) -> bool {
        let fence = fence.clone();
        let mut st = self.state.lock();
        match st.waiting[lane].iter_mut().find(|place| place.is_none()) {
            Some(place) => {
                *place = Some((slot, seqno, fence));
                true
            }
            None => false,
        }
    }

    /// A job is no longer in flight. True if its fence was still waiting
    /// here, false if the interrupt handler has signalled it.
    fn forget(&self, lane: usize, slot: usize, seqno: u32) -> bool {
        let mut st = self.state.lock();
        let Some(index) = st.waiting[lane]
            .iter()
            .position(|place| place.as_ref().is_some_and(|(sl, s, _)| *sl == slot && *s == seqno))
        else {
            return false;
        };
        st.waiting[lane][index] = None;
        st.waiting[lane][index..].rotate_left(1);
        true
    }

    /// Updates whether the threaded handler must wake to advance queued work.
    fn set_needs_pump(&self, needs: bool) {
        self.state.lock().needs_pump = needs;
    }

    /// Arms interrupts and acknowledges any stale pending bits atomically.
    fn arm(&self) -> Result {
        let mut st = self.state.lock();
        st.irq_enabled = true;
        st.raised = [0; 3];
        ack_irq(&self.bar).map(|_| ())
    }

    /// Disarms GPU interrupts so hard-IRQ will not re-enable `GFX_MSTR_IRQ`.
    fn disarm(&self) -> Result {
        let mut st = self.state.lock();
        st.irq_enabled = false;
        self.bar.try_write32(0, GFX_MSTR_IRQ)
    }

    /// Consumes raised error/watchdog events; if `poll_hw` is true (fallback
    /// from `wait_idle` / `suspend`), also acknowledges hardware interrupts.
    fn take_raised(&self, poll_hw: bool) -> [u32; 3] {
        let mut st = self.state.lock();
        if poll_hw && st.irq_enabled {
            if let Ok((hw, _, hp, underrun, tc_hpd)) = ack_irq(&self.bar) {
                for lane in 0..3 {
                    st.raised[lane] |= hw[lane];
                }
                if hp {
                    st.hotplug_pending = true;
                }
                st.underrun_mask |= underrun;
                st.tc_hpd_ctl |= tc_hpd;
            }
        }
        let raised = st.raised;
        st.raised = [0; 3];
        raised
    }

    /// Consumes pending display events (hotplug, FIFO underrun mask, TC HPD status)
    /// in threaded-IRQ context.
    pub(crate) fn take_display_events(&self) -> (bool, u8, u32) {
        let mut st = self.state.lock();
        (
            core::mem::replace(&mut st.hotplug_pending, false),
            core::mem::replace(&mut st.underrun_mask, 0),
            core::mem::replace(&mut st.tc_hpd_ctl, 0),
        )
    }

    /// Hard-IRQ entry point: acknowledges GPU & display interrupts and signals
    /// finished fences immediately. Returns `(wake_irq_thread, vblank_pipe_mask)`.
    pub(crate) fn on_irq(&self) -> (bool, u8) {
        let mut st = self.state.lock();
        if !st.irq_enabled {
            return (false, 0);
        }
        let (raised, vblank_mask, hotplug, underrun, tc_hpd) =
            ack_irq(&self.bar).unwrap_or(([0; 3], 0, false, 0, 0));
        let mut wake = st.needs_pump;
        if hotplug {
            st.hotplug_pending = true;
            wake = true;
        }
        if underrun != 0 {
            st.underrun_mask |= underrun;
            wake = true;
        }
        if tc_hpd != 0 {
            st.tc_hpd_ctl |= tc_hpd;
            wake = true;
        }
        let mut any_signalled = false;
        let mut any_gt_event = false;
        for lane in 0..self.pages.len() {
            if raised[lane] != 0 {
                any_gt_event = true;
            }
            if raised[lane] & (WATCHDOG | COMMAND_ERROR) != 0 {
                st.raised[lane] |= raised[lane];
                wake = true;
            }
            let had_waiting = st.waiting[lane][0].is_some();
            let page = &*self.pages[lane];
            let mut idx = 0usize;
            while idx < st.waiting[lane].len() {
                let Some((slot, seqno, _)) = st.waiting[lane][idx] else {
                    break;
                };
                let Ok(reached) = (|| -> Result<u32> { Ok(io_read!(page, [try: hwsp_seqno_word(slot)])) })() else {
                    break;
                };
                if (reached.wrapping_sub(seqno) as i32) >= 0 {
                    if let Some((_, _, fence)) = st.waiting[lane][idx].take() {
                        fence.signal(None);
                        any_signalled = true;
                    }
                    st.waiting[lane][idx..].rotate_left(1);
                } else {
                    idx += 1;
                }
            }
            if had_waiting && (st.waiting[lane][0].is_none() || any_signalled) {
                wake = true;
            }
        }
        // Wake on any unexpected/untracked GT completion so nothing can ever stall
        // (pure display vblank IRQs without GT events need not wake the thread).
        if !any_signalled && (any_gt_event || (vblank_mask == 0 && !hotplug)) {
            wake = true;
        }
        (wake, vblank_mask)
    }
}

/// Numbers jobs, across engines and bindings of the driver: buffers
/// remember the numbers of the jobs that use them.
static NUMBER: Atomic<i64> = Atomic::new(0);

/// Total jobs currently queued or flying across all engines, read locklessly
/// on the `execbuffer2` fast path to skip acquiring the engine mutex for quota checks.
static PENDING_TOTAL: Atomic<i32> = Atomic::new(0);

pub(crate) fn pending_total() -> usize {
    PENDING_TOTAL.load(Relaxed).max(0) as usize
}

/// Most jobs given to the hardware ahead of time, and the room in the ring
/// a job may need. Low-priority contexts chain fewer jobs so they yield
/// promptly when normal or high-priority work arrives.
const MAX_FLYING: usize = 32;
const MAX_FLYING_LOW_PRIO: usize = 4;
const PREALLOC_JOBS: usize = 64;
const JOB_WORDS: usize = 80;
/// Words of the ring that jobs may fill before it must drain.
const RING_WORDS: usize = RING_PAGES * PAGE / 4 - 2 * JOB_WORDS;

/// Longest a batch may run before the engine is reset under it.
const BATCH_TIMEOUT: Delta = Delta::from_millis(2_000);

/// Evaluation window for dynamic GPU frequency scaling (RPS).
const RPS_WINDOW_NS: i64 = 25_000_000;
/// Idle gap after which the GPU wakes at its efficient frequency (`RPe`)
/// instead of immediately resuming at previous turbo frequency.
const RPS_IDLE_RESET_NS: i64 = 250_000_000;

/// Dynamic Render P-State (frequency scaling) controller.
/// Frequencies are stored in Gen12 hardware units of 50/3 MHz (16.67 MHz).
struct Rps {
    min: u32,
    eff: u32,
    max: u32,
    soft_min: u32,
    soft_max: u32,
    target: u32,
    requested: u32,
    window_start: Instant<Monotonic>,
    busy_ns: i64,
    active_since: Option<Instant<Monotonic>>,
    idle_since: Instant<Monotonic>,
}

impl Rps {
    fn to_mhz(units: u32) -> u64 {
        ((units as u64) * 50 + 1) / 3
    }

    fn from_mhz(mhz: u64) -> u32 {
        ((mhz.saturating_mul(3) + 25) / 50) as u32
    }

    fn new() -> Self {
        let now = Instant::now();
        Self {
            min: 18,
            eff: 36,
            max: 72,
            soft_min: 18,
            soft_max: 72,
            target: 36,
            requested: 0,
            window_start: now,
            busy_ns: 0,
            active_since: None,
            idle_since: now,
        }
    }

    fn configure(&mut self, cap: u32) {
        let max = (cap & 0xff).max(1) * 3;
        let min = (((cap >> 16) & 0xff) * 3).clamp(3, max);
        let raw_eff = ((cap >> 8) & 0xff) * 3;
        let eff = if raw_eff >= min && raw_eff <= max { raw_eff } else { (min + max) / 2 };
        let now = Instant::now();
        self.min = min;
        self.eff = eff;
        self.max = max;
        self.soft_min = min;
        self.soft_max = max;
        self.target = eff;
        self.requested = 0;
        self.window_start = now;
        self.busy_ns = 0;
        self.active_since = None;
        self.idle_since = now;
    }

    fn apply(&mut self, bar: &Bar0<'_>, freq: u32) {
        let clamped = freq.clamp(self.soft_min, self.soft_max);
        if self.requested != clamped {
            if bar.try_write32(clamped << 23, RPNSWREQ).is_ok() {
                self.requested = clamped;
            }
        }
    }

    /// Called when an engine starts or chains a job while forcewake is held.
    fn on_busy(&mut self, bar: &Bar0<'_>, depth: usize) {
        let now = Instant::now();
        if self.active_since.is_none() {
            if self.idle_since.elapsed().as_nanos() >= RPS_IDLE_RESET_NS {
                self.target = self.eff.clamp(self.soft_min, self.soft_max);
                self.window_start = now;
                self.busy_ns = 0;
            }
            self.active_since = Some(now);
        }
        // Pipelined / queued work immediately boosts to max turbo.
        if depth >= 2 {
            self.target = self.soft_max;
        }
        self.apply(bar, self.target);
    }

    /// Periodic utilization check while engines stay continuously busy.
    fn on_tick(&mut self, bar: &Bar0<'_>) {
        let elapsed = self.window_start.elapsed().as_nanos();
        if elapsed < RPS_WINDOW_NS {
            return;
        }
        let now = Instant::now();
        if let Some(since) = self.active_since.replace(now) {
            self.busy_ns = self.busy_ns.saturating_add(since.elapsed().as_nanos());
        }
        self.evaluate(elapsed, now);
        self.apply(bar, self.target);
    }

    /// Called when all engines have gone idle, right before dropping forcewake.
    fn on_idle(&mut self, bar: &Bar0<'_>) {
        let now = Instant::now();
        let Some(since) = self.active_since.take() else {
            // Woken only for a register read (e.g. `frequency()`): park at soft_min
            // if the GT has been idle past the reset horizon.
            if self.idle_since.elapsed().as_nanos() >= RPS_IDLE_RESET_NS {
                self.target = self.soft_min;
                self.apply(bar, self.soft_min);
            }
            return;
        };
        self.busy_ns = self.busy_ns.saturating_add(since.elapsed().as_nanos());
        self.idle_since = now;
        let elapsed = self.window_start.elapsed().as_nanos();
        if elapsed >= RPS_WINDOW_NS {
            self.evaluate(elapsed, now);
            self.apply(bar, self.target);
        }
    }

    /// Immediately requests max turbo frequency when a client blocks waiting
    /// on an active GPU job (matching Linux i915 `intel_rps_boost`).
    fn boost(&mut self, bar: &Bar0<'_>) {
        self.target = self.soft_max;
        self.apply(bar, self.soft_max);
    }

    fn evaluate(&mut self, window_ns: i64, now: Instant<Monotonic>) {
        let util = (self.busy_ns.saturating_mul(100) / window_ns.max(1)).clamp(0, 100);
        if util >= 35 {
            self.target = self.soft_max;
        } else if util >= 15 {
            self.target = (self.target + 12).min(self.soft_max);
        } else if util < 10 {
            self.target = self.target.saturating_sub(3).max(self.soft_min);
        }
        self.window_start = now;
        self.busy_ns = 0;
    }
}

pub(crate) struct Engine<'bound> {
    pdev: &'bound pci::Device<Bound>,
    bar: Arc<Bar0<'bound>>,
    rings: [Ring; 3],
    /// What every global GTT entry other than ours points at.
    ggtt_scratch: Coherent<[u32]>,
    /// Batches that did not finish, for rationing the log.
    hangs: u64,
    /// Set when the GPU could not be brought back after a hang, or the
    /// driver is being unbound. Nothing runs after that.
    dead: bool,
    lanes: [Lane; 3],
    /// Address spaces with enough given-up buffers that the engines are
    /// brought to a halt to release them (see `Engine::reap`).
    reap: KVec<Arc<Mutex<Vm>>>,
    /// Completed jobs waiting to be dropped outside the engine lock (so
    /// releasing the last reference to a GEM shmem BO never stalls the engine).
    retired_jobs: KVec<Job>,
    /// Whether the engines are to raise interrupts (set once a handler listens).
    interrupts: bool,
    /// Whether the power wells are being held awake.
    woken: bool,
    /// Set while the system sleeps: nothing is given to the GPU.
    asleep: bool,
    /// The state new contexts start from, per engine.
    defaults: [Option<ContextImage>; 3],
    /// Which subslices the GPU has, and which execution units in each.
    subslices: u8,
    units: u16,
    /// Loaded GuC and HuC firmware (if installed).
    uc: Option<Uc>,
    /// Dynamic GPU frequency scaling state.
    rps: Rps,
    /// Cumulative busy time in nanoseconds per engine (`[RCS0, VCS0, VECS0]`).
    engine_busy_ns: [u64; 3],
    signals: Arc<Signals<'bound>>,
}

/// Stops whatever the GPU is doing. For the start of a binding, before the
/// device may access memory again: an earlier driver (or binding of this
/// one) may have left it running with pointers to memory that is long gone.
pub(crate) fn halt(bar: &Bar0<'_>) -> Result {
    bar.try_write32(masked_enable(1), FORCEWAKE_GT)?;
    read_poll_timeout(|| bar.try_read32(FORCEWAKE_ACK_GT), |ack| ack & 1 == 1, Delta::from_micros(10), HANDSHAKE)?;
    bar.try_write32(GRDOM_FULL, GDRST)?;
    read_poll_timeout(|| bar.try_read32(GDRST), |v| v & GRDOM_FULL == 0, Delta::from_micros(10), Delta::from_millis(500))?;
    Ok(())
}

impl<'bound> Engine<'bound> {
    /// Takes over the GPU and brings both engines up.
    pub(crate) fn new(pdev: &'bound pci::Device<Bound>, bar: Bar0<'bound>) -> Result<Self> {
        let dev = pdev.as_ref();
        let words = |pages: usize| Coherent::<u32>::zeroed_slice(dev, pages * PAGE / 4, GFP_KERNEL);
        let ring = |index: usize| -> Result<Ring> {
            // Each engine's pages follow the previous engine's in the global GTT.
            let before: usize = LAYOUTS[..index]
                .iter()
                .map(|l| 1 + CONTEXT_SLOTS * l.context_pages + 2 * RING_PAGES)
                .sum();
            Ok(Ring {
                hwsp: Arc::new(words(1)?, GFP_KERNEL)?,
                rings: [words(RING_PAGES)?, words(RING_PAGES)?],
                ggtt: GGTT_BASE + (before * PAGE) as u32,
                context_pages: LAYOUTS[index].context_pages,
                seqno: 0,
                slot_seqno: [0; CONTEXT_SLOTS],
            })
        };
        let lane = || -> Result<Lane> {
            Ok(Lane {
                queue: KVec::with_capacity(PREALLOC_JOBS, GFP_KERNEL)?,
                flying: KVec::with_capacity(PREALLOC_JOBS, GFP_KERNEL)?,
                tail: 0,
                slots: [const { None }; CONTEXT_SLOTS],
                slot_age: [0; CONTEXT_SLOTS],
                slot_tick: 0,
                active_slot: 0,
                active_ring: 0,
                port1: None,
                last_vm: None,
                told: None,
                untold: false,
                used: true,
                started: Instant::now(),
            })
        };
        let bar = Arc::new(bar, GFP_KERNEL)?;
        let rings = [ring(0)?, ring(1)?, ring(2)?];
        let signals = Signals::new(bar.clone(), [rings[0].hwsp.clone(), rings[1].hwsp.clone(), rings[2].hwsp.clone()])?;
        let uc = match Uc::new(pdev) {
            Ok(uc) => uc,
            Err(e) => {
                dev_warn!(pdev, "could not prepare GuC/HuC firmware ({:?}); continuing without HuC\n", e);
                None
            }
        };
        let mut engine = Self {
            pdev,
            bar,
            rings,
            signals,
            ggtt_scratch: words(1)?,
            hangs: 0,
            dead: false,
            defaults: [None, None, None],
            lanes: [lane()?, lane()?, lane()?],
            reap: KVec::with_capacity(PREALLOC_JOBS, GFP_KERNEL)?,
            retired_jobs: KVec::with_capacity(PREALLOC_JOBS, GFP_KERNEL)?,
            interrupts: false,
            woken: false,
            asleep: false,
            subslices: 0,
            units: 0,
            uc,
            rps: Rps::new(),
            engine_busy_ns: [0; 3],
        };
        engine.start()?;
        engine.rest();
        // The GPU has just been reset and answers: whatever an earlier
        // binding gave up on, nothing is running out of control now.
        crate::vm::clear_wedged();
        Ok(engine)
    }

    pub(crate) fn huc_status(&self) -> i32 {
        i32::from(self.uc.as_ref().is_some_and(Uc::huc_authenticated))
    }

    pub(crate) fn is_tigerlake(&self) -> bool {
        (self.pdev.device_id() & 0xff00) == 0x9a00
    }

    pub(crate) fn bar(&self) -> Arc<Bar0<'bound>> {
        self.bar.clone()
    }

    fn rd(&self, reg: usize) -> Result<u32> {
        self.bar.try_read32(reg)
    }

    fn wr(&self, reg: usize, value: u32) -> Result {
        self.bar.try_write32(value, reg)
    }

    /// Polls `reg` until `(value & mask) == want`.
    fn wait_reg(&self, reg: usize, mask: u32, want: u32, limit: Delta) -> Result {
        // A well that has power answers within a microsecond or two, far
        // sooner than a sleep returns: look without sleeping first. One
        // that has to be powered up takes a hundred times longer, and
        // spinning that long, for every job of a client that submits a few
        // dozen times a second, adds up to a noticeable share of that
        // client's CPU time: then sleep.
        if read_poll_timeout_atomic(|| self.rd(reg), |v| v & mask == want, Delta::from_micros(1), 4).is_ok() {
            return Ok(());
        }
        // (In steps long enough to be real sleeps: the kernel spins through
        // waits of ten microseconds and less.)
        read_poll_timeout(|| self.rd(reg), |v| v & mask == want, Delta::from_micros(25), limit)?;
        Ok(())
    }

    /// Wakes the power wells of the GT (of one engine and what all engines
    /// share, or of everything) and keeps them awake until [`Engine::rest`].
    /// Registers of a well that sleeps read as zero and ignore writes, so
    /// everything that touches an engine happens between the two.
    fn forcewake(&mut self, only: Option<Which>) -> Result {
        let engines = LAYOUTS.iter().enumerate().filter(|(i, _)| only.is_none_or(|which| which as usize == *i));
        let engines = engines.map(|(_, l)| (l.forcewake, l.forcewake_ack));
        let domains = Iterator::chain([(FORCEWAKE_GT, FORCEWAKE_ACK_GT)].into_iter(), engines);
        for (request, ack) in domains {
            if !self.woken {
                // Let the release before this one settle first: its
                // acknowledgement would be taken for the new one. (Carry on
                // if it never does; the wait below then decides.)
                let _ = self.wait_reg(ack, 1, 0, Delta::from_millis(2));
            }
            self.wr(request, masked_enable(1))?;
            self.wait_reg(ack, 1, 1, HANDSHAKE)?;
        }
        self.woken = true;
        Ok(())
    }

    /// Lets the power wells sleep again when the hardware finds them idle,
    /// except those of engines that have jobs.
    fn rest(&mut self) {
        let mut busy = false;
        for (layout, lane) in LAYOUTS.iter().zip(&self.lanes) {
            if lane.flying.is_empty() {
                let _ = self.wr(layout.forcewake, masked_disable(1));
            } else {
                busy = true;
            }
        }
        if !busy {
            if self.woken {
                self.rps.on_idle(&self.bar);
            }
            let _ = self.wr(FORCEWAKE_GT, masked_disable(1));
            self.woken = false;
        }
    }

    /// Runs `f` with one engine awake, or all of them.
    fn awake<T>(&mut self, only: Option<Which>, f: impl FnOnce(&mut Self) -> Result<T>) -> Result<T> {
        self.forcewake(only)?;
        let result = f(self);
        self.rest();
        result
    }

    /// Initialises dynamic GPU frequency scaling (RPS) from `RP_STATE_CAP`:
    /// parks the GT at `RPn` while idle and scales up to `RP0` under load.
    fn set_frequency(&mut self) -> Result {
        let cap = self.rd(RP_STATE_CAP)?;
        self.rps.configure(cap);
        const MEDIA_IS_GFX: u32 = 1 << 15;
        const NORMAL_MODE: u32 = 2 << 9;
        self.wr(RP_CONTROL, MEDIA_IS_GFX | NORMAL_MODE)?;
        self.rps.apply(&self.bar, self.rps.min);
        Ok(())
    }

    /// Boosts GPU frequency to `RP0` while a client is blocked waiting on an
    /// active job (waitboost, matching Linux `intel_rps_boost`).
    pub(crate) fn boost(&mut self) {
        if !self.dead && self.woken && self.lanes.iter().any(|l| !l.flying.is_empty()) {
            self.rps.boost(&self.bar);
        }
    }

    /// Lets the hardware power the GT down when it is idle (render C6) and
    /// gate the power of the render and media blocks separately, with the
    /// timings i915 uses. Besides saving power, this is what lets the GT
    /// reach its highest frequency: with every block held up, the package's
    /// peak-power limit caps it lower.
    fn enable_power_saving(&self) -> Result {
        self.wr(RC_CONTROL, 0)?;
        // Wake-ups allowed per interval, for render and for media.
        self.wr(0xa09c, 54 << 16 | 85)?;
        self.wr(0xa0a0, 150)?;
        // Evaluation interval and idle hysteresis, in units of 1.28 us.
        self.wr(0xa0a8, 125_000)?;
        self.wr(0xa0ac, 25)?;
        for layout in &LAYOUTS {
            self.wr(layout.base + 0x54, 10)?;
        }
        self.wr(0xc3e4, 0xa)?;
        self.wr(0xa0b0, 0)?;
        // Idle for 50 of every 125 ms before entering C6.
        self.wr(0xa0b8, 50_000)?;
        // How long a block has to be idle before its power is gated, for
        // media and render, in units of 1.28 us: 2 ms. (i915 has 77 us
        // here, but then keeps the blocks awake itself for a millisecond
        // after each use. With 77 us and nothing else, the media block
        // powers down between the batches of one video frame and the next,
        // and every batch waits for it to come back.)
        self.wr(0xa0c4, 1600)?;
        self.wr(0xa0c8, 1600)?;
        // Power gating of: render, media, media sampler, and the two
        // halves of the video engine.
        self.wr(PG_ENABLE, 0x1f)?;
        const HARDWARE_CONTROL: u32 = 1 << 31;
        const TIMER_MODE: u32 = 1 << 27;
        const C6: u32 = 1 << 18;
        self.wr(RC_CONTROL, HARDWARE_CONTROL | TIMER_MODE | C6)
    }

    /// Full bring-up from whatever state the GPU is in.
    fn start(&mut self) -> Result {
        self.forcewake(None)?;
        self.wr(RC_CONTROL, 0)?;
        self.wr(PG_ENABLE, 0)?;
        self.wr(GDRST, GRDOM_FULL)?;
        self.wait_reg(GDRST, GRDOM_FULL, 0, Delta::from_millis(500))?;
        self.woken = false;
        self.forcewake(None)?;
        self.set_frequency()?;

        for (i, attribute) in PAT.into_iter().enumerate() {
            self.wr(PAT_INDEX + 4 * i, attribute)?;
        }
        let mocs_unused = if self.is_tigerlake() { MOCS_UNUSED_TGL } else { MOCS_UNUSED };
        for i in 0..64 {
            let value = MOCS.iter().find(|&&(index, _)| index == i).map_or(mocs_unused, |&(_, v)| v);
            self.wr(GLOBAL_MOCS + 4 * i, value)?;
        }

        // The global GTT still holds whatever firmware and earlier drivers
        // mapped, by now pointing at memory that belongs to others. On Tiger
        // Lake, preserve the reserved display scanout region `[0 .. 96 MiB)` so
        // an active UEFI GOP or KMS scanout framebuffer never flashes black
        // across GT reset; every other entry goes to our scratch page.
        let scratch = self.ggtt_scratch.dma_address() | 1;
        let first_clear = if self.is_tigerlake() { crate::display::DISPLAY_GGTT_END_PAGE } else { 0 };
        for index in first_clear..GGTT_ENTRIES {
            self.bar.try_write64(scratch, GGTT_PTES + index * 8)?;
        }
        // (Which leaves no context's image in any engine's windows.)
        for lane in 0..self.lanes.len() {
            self.clear_slots(lane);
        }

        // Per engine: its status page, `CONTEXT_SLOTS` context windows (which
        // stay on the scratch page until a batch runs), and its two port rings.
        let mut last = (0, 0);
        for ring in &self.rings {
            let objects = [
                (ring.hwsp.dma_address(), 1, ring.ggtt),
                (ring.rings[0].dma_address(), RING_PAGES, ring.ring_ggtt(0)),
                (ring.rings[1].dma_address(), RING_PAGES, ring.ring_ggtt(1)),
            ];
            for (address, pages, at) in objects {
                for page in 0..pages {
                    let index = (at >> 12) as usize + page;
                    let pte = (address + (page * PAGE) as u64) | 1;
                    self.bar.try_write64(pte, GGTT_PTES + index * 8)?;
                    last = (index, pte);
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

        // Two more from Intel's list for this generation: no frequency
        // ratio changes on the fly, no clock gating of the render engine's
        // data output.
        self.wr(0x9550, self.rd(0x9550)? | 1 << 9)?;
        self.wr(0x9424, self.rd(0x9424)? & !(1 << 1))?;

        self.read_topology()?;
        if let Some(uc) = &mut self.uc {
            if let Err(e) = uc.load(self.pdev, &self.bar) {
                dev_warn!(self.pdev, "GuC/HuC load failed ({:?}); continuing without HuC\n", e);
            }
        }
        self.start_engine(Which::Video)?;
        self.start_engine(Which::Enhance)?;
        self.start_engine(Which::Render)?;
        for which in [Which::Video, Which::Enhance, Which::Render] {
            self.record_default_state(which)?;
        }
        if self.interrupts {
            self.program_interrupts()?;
        }
        self.enable_power_saving()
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
        for slot in 0..CONTEXT_SLOTS {
            io_write!(ring.hwsp, [try: hwsp_seqno_word(slot)], ring.slot_seqno[slot]);
        }

        self.wr(base + RING_MODE, masked_enable(1 << 3))?;
        self.wr(base + RING_MI_MODE, masked_disable(STOP_RING))?;
        self.wr(base + RING_HWS_PGA, ring.ggtt)?;
        self.rd(base + RING_HWS_PGA)?;
        self.wr(base + RING_CONTEXT_STATUS_PTR, 0xffff << 16 | reset_index << 8 | reset_index)?;
        // No register is open to unprivileged batches.
        // Batches get no access to privileged registers. An unused slot
        // names a register that is harmless to write (as i915 has it).
        for slot in 0..NONPRIV_SLOTS {
            self.wr(base + RING_FORCE_TO_NONPRIV + 4 * slot, (base + RING_NOPID) as u32)?;
        }
        if which == Which::Render {
            self.render_engine_settings()?;
        }
        Ok(())
    }

    /// Points one of an engine's context windows (`slot`) at `image`, or at the scratch page.
    fn map_context(&self, which: Which, slot: usize, image: Option<&ContextImage>) -> Result {
        let ring = &self.rings[which as usize];
        let first = (ring.context_ggtt(slot) >> 12) as usize;
        for page in 0..ring.context_pages {
            let pte = match image {
                Some(image) => image.memory.dma_address() + (page * PAGE) as u64,
                None => self.ggtt_scratch.dma_address(),
            };
            self.bar.try_write64(pte | 1, GGTT_PTES + (first + page) * 8)?;
        }
        self.flush_ggtt()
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
            self.forcewake(None)?;
            self.start_engine(which)?;
            // The reset took the engine's interrupt settings with it.
            if self.interrupts { self.program_interrupts() } else { Ok(()) }
        })();
        match engine_reset {
            Ok(()) => Ok(()),
            // The engine would not reset on its own: reset the whole GT.
            Err(_) => self.start(),
        }
    }

    /// Has one engine, or all, forget its cached translations. The engines
    /// concerned must be awake.
    fn flush_translations(&self, only: Option<Which>) -> Result {
        for (i, layout) in LAYOUTS.iter().enumerate() {
            if only.is_some_and(|which| which as usize != i) {
                continue;
            }
            self.wr(layout.tlb_invalidate, if layout.tlb_masked { masked_enable(1) } else { 1 })?;
            self.wait_reg(layout.tlb_invalidate, 1, 0, Delta::from_millis(4))?;
        }
        Ok(())
    }

    /// Context ID (`1..=CONTEXT_SLOTS`) currently executing on `ring`, or `0x7ff` when idle.
    fn active_ctx(ring: &Ring) -> Result<u32> {
        let write = io_read!(ring.hwsp, [try: HWSP_CSB_WRITE]) % CSB_ENTRIES;
        let event = io_read!(ring.hwsp, [try: HWSP_CSB + 2 * write as usize]);
        Ok(event >> 15 & 0x7ff)
    }

    /// True once the engine has switched our context out and saved it.
    fn idle(ring: &Ring) -> Result<bool> {
        Ok(Self::active_ctx(ring)? == 0x7ff)
    }

    fn finished(ring: &Ring, slot: usize, seqno: u32) -> Result<bool> {
        Ok(io_read!(ring.hwsp, [try: hwsp_seqno_word(slot)]) == seqno && Self::idle(ring)?)
    }

    /// Makes room for one more job, so that accepting it cannot fail.
    pub(crate) fn reserve(&mut self, which: Which) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        // Either list can come to hold every job of the engine.
        let lane = &mut self.lanes[which as usize];
        let jobs = lane.queue.len() + lane.flying.len();
        lane.queue.reserve(jobs + 1 - lane.queue.len(), GFP_KERNEL)?;
        lane.flying.reserve(jobs + 1 - lane.flying.len(), GFP_KERNEL)?;
        self.retired_jobs.reserve(1, GFP_KERNEL)?;
        Ok(())
    }

    /// Pending jobs for `tgid` across all engines, and total pending jobs globally.
    pub(crate) fn pending_counts(&self, tgid: i32) -> (usize, usize) {
        let mut by_tgid = 0usize;
        let mut total = 0usize;
        for lane in &self.lanes {
            total += lane.queue.len() + lane.flying.len();
            by_tgid += lane.queue.iter().filter(|j| j.tgid == tgid).count();
            by_tgid += lane.flying.iter().filter(|f| f.job.tgid == tgid).count();
        }
        (by_tgid, total)
    }

    /// Moves up to `out.len()` retired jobs into `out` so the caller can drop
    /// them (and any last GEM BO references) after releasing `engine.lock()`.
    /// Returns `true` if more retired jobs remain to be drained.
    pub(crate) fn take_retired(&mut self, out: &mut [Option<Job>]) -> bool {
        for slot in out.iter_mut() {
            *slot = self.retired_jobs.pop();
            if slot.is_none() {
                break;
            }
        }
        !self.retired_jobs.is_empty()
    }

    /// A number and a fence for the next job of the context whose image
    /// is `image`. The fence carries the number and the engine (see
    /// [`job_of`]).
    pub(crate) fn new_fence(&mut self, image: &ContextImage) -> Result<(Fence, u64)> {
        let number = (NUMBER.fetch_add(1, Relaxed) + 1) as u64;
        Ok((Fence::new(image.timeline, number << 2 | image.which as u64)?, number))
    }

    /// What the interrupt handler signals finished jobs with.
    pub(crate) fn signals(&self) -> Arc<Signals<'bound>> {
        self.signals.clone()
    }

    /// Accepts a job (after [`Engine::reserve`]). Its fence signals when it
    /// is done.
    ///
    /// Higher-priority jobs always move ahead of lower-priority ones; at equal
    /// priority, jobs are interleaved fairly by process (`tgid`) based on how
    /// many jobs that process already has queued/flying on the lane, preventing
    /// a multi-FD flood from starving other processes. Dependencies (`after`
    /// and same-VM ordering) are always preserved.
    pub(crate) fn submit(&mut self, which: Which, mut job: Job) {
        let lane = &mut self.lanes[which as usize];
        let depth = lane.queue.iter().filter(|j| j.tgid == job.tgid).count()
            + lane.flying.iter().filter(|f| f.job.tgid == job.tgid).count();
        job.depth = depth as u32;
        let queue = &mut lane.queue;
        let follows = job.after.iter().copied().max().unwrap_or(0);
        let mut at = queue.len();
        while at > 0 {
            let ahead = &queue[at - 1];
            let higher = job.priority > ahead.priority
                || (job.priority == ahead.priority && job.depth < ahead.depth);
            if !higher || Arc::ptr_eq(&ahead.vm, &job.vm) || ahead.number <= follows {
                break;
            }
            at -= 1;
        }
        // (Room was made for it: see `reserve`.)
        PENDING_TOTAL.fetch_add(1, Relaxed);
        if let Err(refused) = queue.insert_within_capacity(at, job) {
            match refused {
                InsertError::OutOfCapacity(job) | InsertError::IndexOutOfBounds(job) => self.fail(job, ENOMEM),
            }
        }
        self.pump();
    }

    /// True while an engine has a job numbered `number` or lower that is
    /// not done.
    fn outstanding(&self, lane: usize, number: u64) -> bool {
        let lane = &self.lanes[lane];
        lane.flying.iter().any(|flight| flight.job.number <= number) || lane.queue.iter().any(|job| job.number <= number)
    }

    /// Moves the work along: completes jobs the GPU is done with (or has
    /// been at for too long) and gives it more. Called when a job is
    /// accepted, when the GPU interrupts, and by those who wait for a job.
    pub(crate) fn pump(&mut self) {
        loop {
            let mut progress = false;
            for lane in 0..self.lanes.len() {
                progress |= self.land(lane);
            }
            progress |= self.reap();
            for lane in 0..self.lanes.len() {
                progress |= self.tell(lane);
                progress |= self.feed(lane);
            }
            if !progress {
                let needs = !self.reap.is_empty()
                    || self.lanes.iter().any(|l| !l.queue.is_empty() || l.untold);
                self.signals.set_needs_pump(needs);
                return;
            }
        }
    }

    /// Completes the jobs in flight that the engine is done with.
    fn land(&mut self, lane: usize) -> bool {
        let mut progress = false;
        loop {
            let Some(head) = self.lanes[lane].flying.first() else { return progress };
            let ring = &self.rings[lane];
            // Done when the engine has left the job's marker (or a later
            // one) in its status page; the last job of Port 0 only once the
            // engine has switched off Port 0 (onto Port 1 or idle).
            let has_port1 = self.lanes[lane].port1.is_some();
            let last_of_port0 = match self.lanes[lane].port1 {
                Some(p1) => p1.start_idx == 1,
                None => self.lanes[lane].flying.len() == 1,
            };
            let port0_ctx_id = head.slot as u32 + 1;
            let slot = head.slot;
            let seqno = head.seqno;
            let done = (|| -> Result<bool> {
                let reached = io_read!(ring.hwsp, [try: hwsp_seqno_word(slot)]);
                if (reached.wrapping_sub(seqno) as i32) < 0 {
                    return Ok(false);
                }
                if !last_of_port0 {
                    return Ok(true);
                }
                // Wait a few microseconds for the hardware to finish saving Port 0's
                // context image (and switch to Port 1 or idle).
                if has_port1 {
                    Ok(read_poll_timeout_atomic(
                        || Self::active_ctx(ring).map(|c| c != port0_ctx_id),
                        |&switched| switched,
                        Delta::from_micros(1),
                        200,
                    )
                    .is_ok())
                } else {
                    Ok(read_poll_timeout_atomic(|| Self::idle(ring), |&idle| idle, Delta::from_micros(1), 200).is_ok())
                }
            })();
            match done {
                Ok(true) => self.complete(lane, None),
                Ok(false) if self.lanes[lane].started.elapsed().as_nanos() < BATCH_TIMEOUT.as_nanos() => return progress,
                _ => self.hang(lane),
            }
            progress = true;
        }
    }

    /// Gives the hardware the next job of an engine, if it can take it now.
    fn feed(&mut self, lane: usize) -> bool {
        // (Nothing starts while the engines are being brought to a halt.)
        if self.dead || self.asleep || !self.reap.is_empty() {
            return false;
        }
        let Some(job) = self.lanes[lane].queue.first() else { return false };
        // Jobs on other engines that this one is to follow.
        if (0..self.lanes.len()).any(|other| other != lane && self.outstanding(other, job.after[other])) {
            return false;
        }
        let flying = !self.lanes[lane].flying.is_empty();
        // A job that is not to run fails when its turn has come: when the
        // jobs before it are done. So does that of a client whose batches
        // keep hanging (it has had its share of everyone's time) or which
        // has closed the device (nobody is left to care).
        let doomed = job.error.or_else(|| {
            let vm = job.vm.lock();
            if vm.banned() {
                Some(EIO)
            } else if vm.abandoned() {
                Some(ECANCELED)
            } else {
                None
            }
        });
        if let Some(error) = doomed {
            if flying {
                return false;
            }
            if let Ok(job) = self.lanes[lane].queue.remove(0) {
                self.fail(job, error);
            }
            return true;
        }
        if !flying {
            if let Ok(job) = self.lanes[lane].queue.remove(0) {
                self.begin(lane, job);
            }
            return true;
        }
        // If ELSP Port 1 is already occupied, wait for Port 0 to finish and promote Port 1.
        if self.lanes[lane].port1.is_some() {
            return false;
        }
        // Mid-batch priority preemption: if a higher-priority job from another
        // independent VM arrives while a lower-priority context runs in Port 0,
        // preempt Port 0 via ELSP (Port 0 = urgent job, Port 1 = preempted context
        // which hardware saves and resumes automatically once the urgent job finishes).
        let head_prio = self.lanes[lane].flying[0].job.priority;
        let job_prio = job.priority;
        let same = self.lanes[lane].flying.last().is_some_and(|last| Arc::ptr_eq(&last.job.image, &job.image));
        let can_preempt = job_prio > head_prio
            && !self.lanes[lane].untold
            && !self.lanes[lane]
                .flying
                .iter()
                .any(|f| Arc::ptr_eq(&f.job.vm, &job.vm) || f.job.number <= job.after[lane]);
        if can_preempt && self.noted(lane) {
            let Ok(job) = self.lanes[lane].queue.remove(0) else { return false };
            return match self.preempt_port0(lane, job) {
                Ok(()) => true,
                Err(job) => {
                    let _ = self.lanes[lane].queue.insert_within_capacity(0, job);
                    false
                }
            };
        }
        // The engine is at work on Port 0. A job of the same context follows in
        // Port 0's ring; a job of a different context is preloaded into ELSP Port 1
        // so the hardware switches directly without an IRQ/CPU bubble.
        let max_flying = if job_prio < 0 { MAX_FLYING_LOW_PRIO } else { MAX_FLYING };
        if self.lanes[lane].flying.len() >= max_flying {
            return false;
        }
        if same {
            if self.lanes[lane].tail + JOB_WORDS > RING_WORDS {
                return false;
            }
            let slot = self.lanes[lane].active_slot;
            let Ok(job) = self.lanes[lane].queue.remove(0) else { return false };
            return match self.follow(lane, &job) {
                Ok(seqno) => {
                    let announced = self.signals.expect(lane, slot, seqno, &job.fence);
                    if let Err(refused) = self.lanes[lane].flying.push_within_capacity(Flight {
                        job,
                        slot,
                        seqno,
                        announced,
                        started: Instant::now(),
                    }) {
                        core::mem::forget(refused);
                    }
                    true
                }
                Err(_) => {
                    let _ = self.lanes[lane].queue.insert_within_capacity(0, job);
                    false
                }
            };
        }
        // Different context: preload into ELSP Port 1 once hardware noted the prior submission.
        if !self.noted(lane) {
            return false;
        }
        let Ok(job) = self.lanes[lane].queue.remove(0) else { return false };
        match self.preload_port1(lane, job) {
            Ok(()) => true,
            Err(job) => {
                let _ = self.lanes[lane].queue.insert_within_capacity(0, job);
                false
            }
        }
    }

    /// Preempts the lower-priority context running in ELSP Port 0 with `job`:
    /// submits `job` in Port 0 and demotes the preempted context to Port 1 so
    /// hardware saves its mid-batch state and resumes it automatically once
    /// `job` completes.
    fn preempt_port0(&mut self, lane: usize, job: Job) -> core::result::Result<(), Job> {
        let which = LAYOUTS_WHICH[lane];
        let old_slot = self.lanes[lane].active_slot;
        let old_ring = self.lanes[lane].active_ring;
        let old_tail = self.lanes[lane].tail;
        let ring_b = 1 - old_ring;
        let (slot_b, remap) = self.pick_slot(lane, &job.image, Some(old_slot));
        let depth = 1 + self.lanes[lane].flying.len() + self.lanes[lane].queue.len();
        self.rps.on_busy(&self.bar, depth);
        let prepared = (|| -> Result<(u32, usize)> {
            let pml4 = job.vm.lock().pml4();
            let mut image = job.image.lock();
            if let (true, Some(default)) = (image.fresh, &self.defaults[lane]) {
                for i in 0..default.memory.len() {
                    let word = io_read!(default.memory, [try: i]);
                    io_write!(image.memory, [try: i], word);
                }
                image.fresh = false;
            }
            if remap {
                self.map_context(which, slot_b, Some(&image))?;
            }
            let settings = if which == Which::Render && image.fresh { Some(self.render_context_settings()?) } else { None };
            let (words, count, seqno) = self.commands(which, slot_b, settings, Some(job.batch), true)?;
            let ring = &self.rings[which as usize];
            for (i, word) in words[..count].iter().enumerate() {
                io_write!(ring.rings[ring_b], [try: i], *word);
            }
            let restore = if image.fresh { masked_enable(1) } else { masked_disable(1) };
            image.reg(0x03, masked_enable(1 << 3) | restore)?;
            image.reg(0x05, 0)?;
            image.reg(0x07, (count * 4) as u32)?;
            image.reg(0x09, ring.ring_ggtt(ring_b))?;
            image.reg(0x0b, ((RING_PAGES - 1) * PAGE) as u32 | 1)?;
            image.reg(0x31, (pml4 >> 32) as u32)?;
            image.reg(0x33, pml4 as u32)?;
            self.submit_ports(which, (slot_b, true), Some((old_slot, false)))?;
            Ok((seqno, count))
        })();
        match prepared {
            Ok((seqno, words)) => {
                let now = Instant::now();
                self.lanes[lane].used = true;
                self.lanes[lane].active_slot = slot_b;
                self.lanes[lane].active_ring = ring_b;
                self.lanes[lane].tail = words;
                self.lanes[lane].started = now;
                self.lanes[lane].port1 = Some(Port1 { start_idx: 1, slot: old_slot, ring: old_ring, tail: old_tail });
                self.lanes[lane].last_vm = None;
                self.park_slot(lane, slot_b, Some(job.image.clone()));
                let announced = self.signals.expect(lane, slot_b, seqno, &job.fence);
                if let Err(refused) = self.lanes[lane].flying.insert_within_capacity(
                    0,
                    Flight { job, slot: slot_b, seqno, announced, started: now },
                ) {
                    core::mem::forget(refused);
                }
                Ok(())
            }
            Err(_) => {
                if remap && !self.dead {
                    let _ = self.map_context(which, slot_b, None);
                    self.park_slot(lane, slot_b, None);
                }
                Err(job)
            }
        }
    }

    /// Preloads a job of a different context into ELSP Port 1 behind Port 0.
    fn preload_port1(&mut self, lane: usize, job: Job) -> core::result::Result<(), Job> {
        let which = LAYOUTS_WHICH[lane];
        let active_slot = self.lanes[lane].active_slot;
        let ring1 = 1 - self.lanes[lane].active_ring;
        let vm_key = core::ptr::from_ref(&*job.vm) as usize;
        let vm_gen = job.vm_gen;
        let (slot1, remap) = self.pick_slot(lane, &job.image, Some(active_slot));
        let depth = 1 + self.lanes[lane].flying.len() + self.lanes[lane].queue.len();
        self.rps.on_busy(&self.bar, depth);
        let prepared = (|| -> Result<(u32, usize)> {
            let pml4 = job.vm.lock().pml4();
            let mut image = job.image.lock();
            if let (true, Some(default)) = (image.fresh, &self.defaults[lane]) {
                for i in 0..default.memory.len() {
                    let word = io_read!(default.memory, [try: i]);
                    io_write!(image.memory, [try: i], word);
                }
                image.fresh = false;
            }
            if remap {
                self.map_context(which, slot1, Some(&image))?;
            }
            let settings = if which == Which::Render && image.fresh { Some(self.render_context_settings()?) } else { None };
            let (words, count, seqno) = self.commands(which, slot1, settings, Some(job.batch), true)?;
            let ring = &self.rings[which as usize];
            for (i, word) in words[..count].iter().enumerate() {
                io_write!(ring.rings[ring1], [try: i], *word);
            }
            let restore = if image.fresh { masked_enable(1) } else { masked_disable(1) };
            image.reg(0x03, masked_enable(1 << 3) | restore)?;
            image.reg(0x05, 0)?;
            image.reg(0x07, (count * 4) as u32)?;
            image.reg(0x09, ring.ring_ggtt(ring1))?;
            image.reg(0x0b, ((RING_PAGES - 1) * PAGE) as u32 | 1)?;
            image.reg(0x31, (pml4 >> 32) as u32)?;
            image.reg(0x33, pml4 as u32)?;
            self.submit_ports(which, (active_slot, false), Some((slot1, true)))?;
            Ok((seqno, count))
        })();
        match prepared {
            Ok((seqno, words)) => {
                let start_idx = self.lanes[lane].flying.len();
                self.lanes[lane].used = true;
                self.lanes[lane].port1 = Some(Port1 { start_idx, slot: slot1, ring: ring1, tail: words });
                self.lanes[lane].last_vm = Some((vm_key, vm_gen));
                self.park_slot(lane, slot1, Some(job.image.clone()));
                let announced = self.signals.expect(lane, slot1, seqno, &job.fence);
                if let Err(refused) = self.lanes[lane].flying.push_within_capacity(Flight {
                    job,
                    slot: slot1,
                    seqno,
                    announced,
                    started: Instant::now(),
                }) {
                    core::mem::forget(refused);
                }
                Ok(())
            }
            Err(_) => {
                if remap && !self.dead {
                    let _ = self.map_context(which, slot1, None);
                    self.park_slot(lane, slot1, None);
                }
                Err(job)
            }
        }
    }

    /// Starts `job` on an engine that has nothing in flight.
    fn begin(&mut self, lane: usize, job: Job) {
        let which = LAYOUTS_WHICH[lane];
        let idle = self.lanes.iter().all(|lane| lane.flying.is_empty());
        let vm_key = core::ptr::from_ref(&*job.vm) as usize;
        let vm_gen = job.vm_gen;
        let (slot, remap) = self.pick_slot(lane, &job.image, None);
        let ring_idx = 0;
        let started = (|| -> Result<(u32, usize)> {
            let pml4 = {
                let mut vm = job.vm.lock();
                if idle && vm.has_retired() {
                    // Every engine is idle. With their translations gone,
                    // the buffers the client gave up can be released.
                    self.flush_used()?;
                    vm.reap();
                }
                vm.pml4()
            };
            let mut image = job.image.lock();
            self.forcewake(Some(which))?;
            let depth = 1 + self.lanes[lane].queue.len();
            self.rps.on_busy(&self.bar, depth);
            // A context without state of its own starts from the state
            // recorded when the engine was brought up, not from whatever
            // the context before it left in the engine: clients assume a
            // clean start, and are not to see each other's state.
            if let (true, Some(default)) = (image.fresh, &self.defaults[lane]) {
                for i in 0..default.memory.len() {
                    let word = io_read!(default.memory, [try: i]);
                    io_write!(image.memory, [try: i], word);
                }
                image.fresh = false;
            }
            self.launch(&mut image, pml4, Some(job.batch), slot, ring_idx, remap, true)
        })();
        match started {
            Ok((seqno, words)) => {
                self.lanes[lane].used = true;
                self.lanes[lane].tail = words;
                self.lanes[lane].started = Instant::now();
                self.lanes[lane].active_slot = slot;
                self.lanes[lane].active_ring = ring_idx;
                self.lanes[lane].port1 = None;
                self.lanes[lane].last_vm = Some((vm_key, vm_gen));
                self.park_slot(lane, slot, Some(job.image.clone()));
                let announced = self.signals.expect(lane, slot, seqno, &job.fence);
                if let Err(refused) = self.lanes[lane].flying.push_within_capacity(Flight {
                    job,
                    slot,
                    seqno,
                    announced,
                    started: Instant::now(),
                }) {
                    core::mem::forget(refused);
                }
            }
            Err(e) => {
                // The engine must not be left looking at an image that may
                // be freed.
                if !self.dead {
                    let _ = self.map_context(which, slot, None);
                }
                self.park_slot(lane, slot, None);
                self.lanes[lane].port1 = None;
                self.lanes[lane].last_vm = None;
                self.fail(job, e);
                self.settle();
            }
        }
    }

    /// Has `job` follow the jobs in flight, which are of its context: its
    /// commands go into the ring behind theirs, and the engine is told
    /// that the ring has grown.
    fn follow(&mut self, lane: usize, job: &Job) -> Result<u32> {
        let which = LAYOUTS_WHICH[lane];
        let depth = 1 + self.lanes[lane].flying.len() + self.lanes[lane].queue.len();
        self.rps.on_busy(&self.bar, depth);
        let slot = self.lanes[lane].active_slot;
        let vm_key = core::ptr::from_ref(&*job.vm) as usize;
        let tlb_dirty = self.lanes[lane].last_vm != Some((vm_key, job.vm_gen));
        let (words, count, seqno) = self.commands(which, slot, None, Some(job.batch), tlb_dirty)?;
        let at = self.lanes[lane].tail;
        let ring_idx = self.lanes[lane].active_ring;
        let ring = &self.rings[lane];
        for (i, word) in words[..count].iter().enumerate() {
            io_write!(ring.rings[ring_idx], [try: at + i], *word);
        }
        // The engine reads the end of the ring from the context image when
        // the context is submitted again; it never writes it.
        job.image.lock().reg(0x07, ((at + count) * 4) as u32)?;
        self.lanes[lane].tail = at + count;
        self.lanes[lane].last_vm = Some((vm_key, job.vm_gen));
        // The engine learns of it now, or, if it has yet to note the
        // submission before, when it has (see `tell`).
        let slot = self.lanes[lane].active_slot;
        if self.noted(lane) {
            self.submit_ports(which, (slot, false), None)?;
        } else {
            self.lanes[lane].untold = true;
        }
        Ok(seqno)
    }

    /// Ends a job that will not run (any more) with `error`. It is the
    /// oldest of its engine.
    fn fail(&mut self, job: Job, error: Error) {
        PENDING_TOTAL.fetch_add(-1, Relaxed);
        job.vm.lock().job_done();
        if !job.signalled {
            job.fence.signal(Some(error));
        }
        self.discard(job);
    }

    /// Defers releasing a job's buffers until after `engine.lock()` is dropped,
    /// unless a GPU that could not be reset may still be using them.
    fn discard(&mut self, job: Job) {
        if crate::vm::wedged() {
            core::mem::forget(job);
        } else if let Err(job) = self.retired_jobs.push_within_capacity(job) {
            drop(job);
        }
    }

    /// Completes the oldest job in flight, as failed if `error` is given.
    fn complete(&mut self, lane: usize, error: Option<Error>) {
        let Ok(flight) = self.lanes[lane].flying.remove(0) else { return };
        PENDING_TOTAL.fetch_add(-1, Relaxed);
        let elapsed = flight.started.elapsed().as_nanos().max(0);
        let mut job = flight.job;
        job.client_busy[lane].fetch_add(elapsed, Relaxed);
        self.engine_busy_ns[lane] = self.engine_busy_ns[lane].saturating_add(elapsed as u64);
        job.signalled |= flight.announced && !self.signals.forget(lane, flight.slot, flight.seqno);
        let ended = self.lanes[lane].flying.is_empty();
        if error.is_some() {
            let mut image = job.image.lock();
            // After a failure, what the engine saved is not to be trusted.
            image.fresh = true;
            image.hung += 1;
        }
        if ended {
            // (The engine stays awake and the context's image in its window
            // for a moment: see `settle`.)
            self.lanes[lane].tail = 0;
            self.lanes[lane].port1 = None;
        } else {
            let now = Instant::now();
            if let Some(next) = self.lanes[lane].flying.first_mut() {
                next.started = now;
            }
            if let Some(p1) = self.lanes[lane].port1 {
                if p1.start_idx <= 1 {
                    // Port 0 drained; hardware has switched directly to Port 1.
                    self.lanes[lane].active_slot = p1.slot;
                    self.lanes[lane].active_ring = p1.ring;
                    self.lanes[lane].tail = p1.tail;
                    self.lanes[lane].port1 = None;
                } else {
                    self.lanes[lane].port1 = Some(Port1 { start_idx: p1.start_idx - 1, ..p1 });
                }
            }
            self.lanes[lane].started = now;
            self.rps.on_tick(&self.bar);
        }
        // Buffers the client closed while the job was pending go now, and
        // before anyone learns that the job is done.
        let crowded = {
            let mut vm = job.vm.lock();
            if error.is_some() {
                vm.note_hang();
            }
            vm.job_done();
            vm.wants_reap()
        };
        if crowded && self.reap.push_within_capacity(job.vm.clone()).is_err() {
            // (Then its buffers wait for a moment when everything is idle.)
            job.vm.lock().reaped();
        }
        // (A job the interrupt handler has signalled got to its end, whatever
        // became of the engine afterwards.)
        if !job.signalled {
            job.fence.signal(error);
        }
        self.discard(job);
    }

    /// Has every engine that has run anything since it last did so forget
    /// the translations it has cached. All engines must be idle. An engine
    /// that has not run since holds none that matter, and is left asleep:
    /// waking the media engines for nothing costs the render engine speed.
    fn flush_used(&mut self) -> Result {
        for lane in 0..self.lanes.len() {
            if self.lanes[lane].used {
                let which = LAYOUTS_WHICH[lane];
                self.forcewake(Some(which))?;
                self.flush_translations(Some(which))?;
                self.lanes[lane].used = false;
            }
        }
        Ok(())
    }

    /// Finds `image` in this lane's GGTT context slots, or selects an empty/LRU
    /// slot to map it into (never evicting `exclude`). Returns `(slot, needs_remap)`.
    fn pick_slot(&self, lane: usize, image: &Arc<Mutex<ContextImage>>, exclude: Option<usize>) -> (usize, bool) {
        let l = &self.lanes[lane];
        for (i, slot) in l.slots.iter().enumerate() {
            if exclude != Some(i) && slot.as_ref().is_some_and(|parked| Arc::ptr_eq(parked, image)) {
                return (i, false);
            }
        }
        if let Some(empty) = l.slots.iter().enumerate().find_map(|(i, s)| (exclude != Some(i) && s.is_none()).then_some(i)) {
            return (empty, true);
        }
        let mut best = if exclude == Some(0) { 1 } else { 0 };
        for i in 0..CONTEXT_SLOTS {
            if exclude != Some(i) && l.slot_age[i] < l.slot_age[best] {
                best = i;
            }
        }
        (best, true)
    }

    /// Records which context's image a GGTT window slot shows.
    fn park_slot(&mut self, lane: usize, slot: usize, image: Option<Arc<Mutex<ContextImage>>>) {
        let l = &mut self.lanes[lane];
        l.slot_tick = l.slot_tick.wrapping_add(1);
        l.slot_age[slot] = if image.is_some() { l.slot_tick } else { 0 };
        if let Some(old) = core::mem::replace(&mut l.slots[slot], image) {
            if crate::vm::wedged() {
                core::mem::forget(old);
            }
        }
    }

    /// Clears all GGTT context window slots for `lane`.
    fn clear_slots(&mut self, lane: usize) {
        for slot in 0..CONTEXT_SLOTS {
            self.park_slot(lane, slot, None);
        }
        self.lanes[lane].last_vm = None;
    }

    /// True if the engines have nothing to do but are still awake. See
    /// [`Engine::settle`].
    pub(crate) fn lingering(&self) -> bool {
        !self.dead && self.woken && self.lanes.iter().all(|lane| lane.flying.is_empty())
    }

    /// Lets engines without jobs sleep. The image of the context that ran
    /// last stays in each engine's window (the lane keeps it alive): the
    /// next job is most often of the same context, and showing an image
    /// costs a write for each of its pages and a flush, which a client
    /// that submits a frame at a time would pay twice for every job.
    pub(crate) fn settle(&mut self) {
        self.rest();
    }

    /// Releases the buffers that clients have given up, for the address
    /// spaces that have gathered many: possible only with every engine
    /// idle, so nothing new starts until they are (see `feed`).
    fn reap(&mut self) -> bool {
        if self.reap.is_empty() || self.lanes.iter().any(|lane| !lane.flying.is_empty()) {
            return false;
        }
        let flushed = self.dead || self.flush_used().is_ok();
        while let Some(vm) = self.reap.pop() {
            let mut vm = vm.lock();
            if flushed {
                vm.reap();
            }
            vm.reaped();
        }
        self.rest();
        true
    }

    /// Releases retired buffers of `vm` right away if all engines are idle
    /// (after invalidating GPU TLBs), or queues `vm` for the next idle reap.
    pub(crate) fn reap_vm(&mut self, vm: &Arc<Mutex<Vm>>) {
        if self.dead || self.asleep {
            return;
        }
        if self.lanes.iter().all(|lane| lane.flying.is_empty()) {
            let mut v = vm.lock();
            if v.has_retired() && self.flush_used().is_ok() {
                v.reap();
            }
            v.reaped();
            drop(v);
            self.rest();
        } else if vm.lock().mark_reap() && self.reap.push_within_capacity(vm.clone()).is_err() {
            vm.lock().reaped();
        }
    }

    /// Puts the jobs in flight back at the head of the queue, in order:
    /// the engine is about to forget them.
    fn recall(&mut self, lane: usize) {
        while let Some(mut flight) = self.lanes[lane].flying.pop() {
            flight.job.signalled |= flight.announced && !self.signals.forget(lane, flight.slot, flight.seqno);
            // (Either list has room for every job of the engine.)
            if let Err(refused) = self.lanes[lane].queue.insert_within_capacity(0, flight.job) {
                core::mem::forget(refused);
            }
        }
        self.lanes[lane].tail = 0;
        self.lanes[lane].port1 = None;
        self.lanes[lane].told = None;
        self.lanes[lane].untold = false;
    }

    /// Stops the oldest job in flight on an engine, which has been at it
    /// for too long (or has made the engine stop).
    fn hang(&mut self, lane: usize) {
        let which = LAYOUTS_WHICH[lane];
        if self.lanes[lane].flying.is_empty() {
            return;
        }
        let Ok(mut flight) = self.lanes[lane].flying.remove(0) else { return };
        // (Before the reset below, which leaves the status page saying that
        // everything is done: the interrupt handler must not take this job
        // for one that finished.)
        flight.job.signalled |= flight.announced && !self.signals.forget(lane, flight.slot, flight.seqno);
        flight.announced = false;
        let layout = &LAYOUTS[lane];
        self.hangs += 1;
        // Any client can cause this at will: do not let it fill the log.
        if self.hangs <= 8 || self.hangs.is_power_of_two() {
            dev_warn!(
                self.pdev,
                "{} batch did not finish: head {:#x} tail {:#x} acthd {:#x}_{:08x} ipehr {:#x} eir {:#x} port1={} batch={:#x}, resetting\n",
                layout.name,
                self.rd(layout.base + RING_HEAD).unwrap_or(0),
                self.rd(layout.base + RING_TAIL).unwrap_or(0),
                self.rd(layout.base + 0x5c).unwrap_or(0),
                self.rd(layout.base + 0x74).unwrap_or(0),
                self.rd(layout.base + 0x68).unwrap_or(0),
                self.rd(layout.base + RING_EIR).unwrap_or(0),
                self.lanes[lane].port1.is_some(),
                flight.job.batch,
            );
        }
        // The jobs behind it start over once the engine is back. Only the
        // video engine can be reset alone; otherwise all engines forget
        // what they were given.
        for other in 0..self.lanes.len() {
            if other == lane || which != Which::Video {
                self.recall(other);
            }
        }
        if self.forcewake(None).and_then(|()| self.recover(which)).is_err() {
            self.wedge();
        }
        // The reset emptied the context windows of the engines it covered.
        for other in 0..self.lanes.len() {
            if other == lane || which != Which::Video {
                if which == Which::Video && !self.dead {
                    for slot in 0..CONTEXT_SLOTS {
                        let _ = self.map_context(which, slot, None);
                    }
                }
                self.clear_slots(other);
            }
        }
        // The culprit goes back as the only one in flight, to be completed
        // as failed.
        if let Err(refused) = self.lanes[lane].flying.insert_within_capacity(0, flight) {
            core::mem::forget(refused);
        }
        self.complete(lane, Some(EIO));
        // (No interrupt may follow to do this.)
        if self.lanes.iter().all(|lane| lane.flying.is_empty()) {
            self.settle();
        }
    }

    /// Ends every job, in flight or waiting, with `error`.
    fn fail_all(&mut self, error: Error) {
        for lane in 0..self.lanes.len() {
            self.recall(lane);
            while let Ok(job) = self.lanes[lane].queue.remove(0) {
                self.fail(job, error);
            }
        }
        while let Some(vm) = self.reap.pop() {
            vm.lock().reaped();
        }
        for lane in 0..self.lanes.len() {
            self.clear_slots(lane);
        }
    }

    /// Has the engines interrupt when a job is done (or has gone wrong). To
    /// be called once a handler is listening.
    pub(crate) fn enable_interrupts(&mut self) -> Result {
        self.interrupts = true;
        self.awake(None, |engine| engine.program_interrupts())
    }

    fn program_interrupts(&self) -> Result {
        // (Not when they switch contexts: see `land`.)
        const EVENTS: u32 = JOB_DONE | WATCHDOG | COMMAND_ERROR;
        for layout in &LAYOUTS {
            self.wr(layout.base + RING_IMR, !EVENTS)?;
            // Report invalid instructions (and nothing else) as errors.
            self.wr(layout.base + RING_EIR, !0)?;
            self.wr(layout.base + RING_EMR, !1)?;
        }
        // One enable and one mask register per pair of engine classes; the
        // first engine of each pair has the upper half.
        self.wr(RENDER_COPY_INTR_ENABLE, EVENTS << 16)?;
        self.wr(VCS_VECS_INTR_ENABLE, EVENTS << 16 | EVENTS)?;
        for mask in [RCS0_INTR_MASK, VCS0_INTR_MASK, VECS0_INTR_MASK] {
            self.wr(mask, !(EVENTS << 16))?;
        }
        // Whatever was raised before now (by a driver bound before this
        // one, or before a reset) goes unanswered, and the GPU signals only
        // when something is newly raised: clear it, or no interrupt ever
        // comes. This also switches interrupts on.
        self.signals.arm()
    }

    /// Moves the work along after a GPU interrupt (or fallback poll if `poll_hw`
    /// is true, e.g. from `wait_idle` / `suspend`).
    pub(crate) fn interrupt(&mut self, poll_hw: bool) {
        if self.dead {
            return;
        }
        let raised = self.signals.take_raised(poll_hw);
        // Complete what is done before looking at the rest: a watchdog may
        // have gone off for a job that then finished, and must not be held
        // against the job after it.
        self.pump();
        let mut stopped = false;
        for lane in 0..self.lanes.len() {
            if self.lanes[lane].flying.is_empty() {
                continue;
            }
            let overdue = self.lanes[lane].started.elapsed().as_nanos() >= BATCH_TIMEOUT.as_nanos() / 10 * 9;
            // An engine that met an invalid instruction has stopped for good
            // (and with it its watchdog): there is nothing to wait for.
            let halted = raised[lane] & COMMAND_ERROR != 0
                && self.rd(LAYOUTS[lane].base + RING_EIR).is_ok_and(|errors| errors & 1 != 0);
            if (raised[lane] & WATCHDOG != 0 && overdue) || halted {
                self.hang(lane);
                stopped = true;
            }
        }
        if stopped {
            self.pump();
        }
    }

    /// Records the state new contexts of an engine start from: that of a
    /// context which ran nothing, on an engine fresh out of reset.
    fn record_default_state(&mut self, which: Which) -> Result {
        self.defaults[which as usize] = None;
        let mut image = ContextImage::new(self.pdev.as_ref(), which)?;
        // No batch, so nothing is looked up in the address space: a page of
        // absent entries serves as its top-level table.
        let nothing = self.ggtt_scratch.dma_address();
        if let Err(e) = self.run(&mut image, nothing, None, Delta::from_millis(500)) {
            // The engine may still be writing to the image: it is never freed.
            core::mem::forget(image);
            return Err(e);
        }
        self.defaults[which as usize] = Some(image);
        Ok(())
    }

    /// Runs `batch` (or nothing) in context `image` and waits for the engine
    /// to have saved the context again. `ETIMEDOUT` if that takes longer
    /// than `limit`; the engine is then left as it is.
    fn run(&mut self, image: &mut ContextImage, pml4: u64, batch: Option<u64>, limit: Delta) -> Result {
        let which = image.which;
        let (seqno, _) = self.launch(image, pml4, batch, 0, 0, true, true)?;
        let ring = &self.rings[which as usize];
        // Most batches finish within tens of microseconds, less than a sleep
        // takes: look without sleeping for that long first.
        let done = read_poll_timeout_atomic(|| Self::finished(ring, 0, seqno), |&done| done, Delta::from_micros(2), 40)
            .or_else(|_| read_poll_timeout(|| Self::finished(ring, 0, seqno), |&done| done, Delta::from_micros(50), limit));
        done.map_err(|_| ETIMEDOUT)?;
        image.fresh = false;
        // The image belongs to its context again, which may free it.
        self.map_context(which, 0, None)
    }

    /// The commands for one job, which run with privileges: enter the
    /// batch without privileges, then leave a completion marker in the
    /// status page and interrupt. Returns them with their number and the
    /// marker. Around a render batch go the cache invalidations and flushes
    /// that i915 emits there and that Mesa's drivers count on: without the
    /// flush, what a batch drew can still sit in the GPU's caches when the
    /// next reader looks at the buffer.
    fn commands(
        &mut self,
        which: Which,
        slot: usize,
        settings: Option<[(u32, u32); 6]>,
        batch: Option<u64>,
        tlb_dirty: bool,
    ) -> Result<([u32; JOB_WORDS], usize, u32)> {
        let layout = &LAYOUTS[which as usize];
        let ring = &mut self.rings[which as usize];
        ring.seqno = ring.seqno.wrapping_add(1);
        let seqno = ring.seqno;
        ring.slot_seqno[slot] = seqno;
        let mut words = [0u32; JOB_WORDS];
        let mut count = 0;
        let mut emit = |chunk: &[u32]| {
            words[count..count + chunk.len()].copy_from_slice(chunk);
            count += chunk.len();
        };
        if let Some(settings) = settings {
            emit(&[0x22 << 23 | (2 * settings.len() as u32 - 1)]);
            for (register, value) in settings {
                emit(&[register, value]);
            }
            emit(&[0]); // commands end on a 64-bit boundary
        }
        const PIPE_CONTROL: u32 = 0x7a00_0004;
        const CS_STALL: u32 = 1 << 20;
        const TLB_INVALIDATE: u32 = 1 << 18;
        const STORE_DATA_INDEX: u32 = 1 << 21;
        const QW_WRITE: u32 = 1 << 14;
        // The engine reads commands ahead of executing them. It must not
        // read the batch before it has forgotten its cached translations,
        // or it reads whatever used to be at the batch's address: reading
        // ahead is off until the flush is done.
        const READ_AHEAD_OFF: u32 = 0x05 << 23 | 1 << 8 | 1;
        const READ_AHEAD_ON: u32 = 0x05 << 23 | 1 << 8;
        if which == Which::Render {
            // On Gen12 Aux CCS platforms, invalidating the Aux table requires
            // quiescing prior memory traffic with a full cache flush first
            // (matches Linux `gen12_emit_flush_rcs`).
            let quiesce = 1 << 28 | 1 << 13 | 1 << 12 | 1 << 7 | 1 << 5 | 1 << 0;
            emit(&[PIPE_CONTROL | 1 << 9, quiesce | CS_STALL | STORE_DATA_INDEX | QW_WRITE, 0x34 * 4, 0, 0, 0]);
        }
        let disable_preparser = which == Which::Render || tlb_dirty;
        if disable_preparser {
            emit(&[READ_AHEAD_OFF, 0]);
        }
        if which == Which::Render {
            // Invalidate the caches of commands, instructions, textures,
            // vertices, constants and state (plus TLB when page tables changed);
            // the engine notes completion in a scratch slot of the context's status page.
            let tlb = if tlb_dirty { TLB_INVALIDATE } else { 0 };
            let invalidate = 1 << 29 | tlb | 1 << 11 | 1 << 10 | 1 << 4 | 1 << 3 | 1 << 2;
            emit(&[PIPE_CONTROL, invalidate | CS_STALL | STORE_DATA_INDEX | QW_WRITE, 0x34 * 4, 0, 0, 0, 0, 0]);
        } else if tlb_dirty {
            // The media engines' flush: forget cached translations (the
            // client may have placed buffers since the job before), noting
            // completion in the same scratch slot.
            let video = if which == Which::Video { 1 << 7 } else { 0 };
            emit(&[0x26 << 23 | 1 << 21 | TLB_INVALIDATE | 1 << 14 | video | 2, 0x34 * 4, 0, 0]);
        }
        // Have the engine drop what it cached of the tables that locate
        // compression data, and wait until it has.
        if disable_preparser {
            let aux = layout.aux_invalidate;
            emit(&[0x22 << 23 | 1 << 17 | 1, aux, 1]);
            emit(&[0x1c << 23 | 1 << 16 | 1 << 15 | 4 << 12 | 3, 0, aux, 0, 0]);
            emit(&[READ_AHEAD_ON, 0]);
        }
        if let Some(batch) = batch {
            // The engine's watchdog runs while the batch and its post-batch
            // flush drain, and interrupts if either stalls past the limit
            // (see `Engine::interrupt`). Batches cannot reach its registers.
            let base = layout.base as u32;
            let ticks = (BATCH_TIMEOUT.as_millis() as u32) * (WATCHDOG_HZ / 1000);
            emit(&[0x22 << 23 | 3, base + RING_WATCHDOG_THRESHOLD as u32, ticks, base + RING_WATCHDOG_CONTROL as u32, 0, 0]);
            emit(&[0x31 << 23 | 1 << 8 | 1, batch as u32, (batch >> 32) as u32, 0]);
        }
        if which == Which::Render {
            // Flush the tile, L3, render target, depth and data caches with post-sync write.
            let flush = 1 << 28 | 1 << 27 | 1 << 13 | 1 << 12 | 1 << 7 | 1 << 5 | 1 << 0;
            emit(&[PIPE_CONTROL | 1 << 9, flush | CS_STALL | STORE_DATA_INDEX | QW_WRITE, 0x34 * 4, 0, 0, 0]);
        }
        if batch.is_some() {
            let base = layout.base as u32;
            emit(&[0x22 << 23 | 1, base + RING_WATCHDOG_CONTROL as u32, 1, 0]);
        }
        // The job's marker in the status page. A media engine writes it as
        // part of a flush, so that it stands there only once everything
        // the batch set in motion has reached memory: the video pipelines
        // work on after the commands that started them are done with, and
        // whoever waits for the job reads the picture next.
        let seqno_addr = ring.ggtt + (hwsp_seqno_word(slot) * 4) as u32;
        if which == Which::Render {
            emit(&[0x20 << 23 | 1 << 22 | 2, seqno_addr, 0, seqno]);
        } else {
            const STORE: u32 = 1 << 14;
            const GLOBAL_ADDRESS: u32 = 1 << 2;
            emit(&[0x26 << 23 | STORE | 2, seqno_addr | GLOBAL_ADDRESS, 0, seqno]);
        }
        // The job is done: interrupt.
        emit(&[0x02 << 23, 0]);
        Ok((words, count, seqno))
    }

    /// Submits one or two contexts to an engine's ELSP submit queue (`port0`,
    /// optional `port1` preloaded to run immediately after `port0` finishes).
    fn submit_ports(&mut self, which: Which, port0: (usize, bool), port1: Option<(usize, bool)>) -> Result {
        let layout = &LAYOUTS[which as usize];
        let ring = &self.rings[which as usize];
        let desc = |(slot, restore): (usize, bool)| -> u64 {
            let force = if restore { 1 << 2 } else { 0 };
            let ctx_id = (slot as u64) + 1;
            ring.context_ggtt(slot) as u64 | 1 | force | 3 << 3 | 1 << 8 | ctx_id << 37 | layout.class << 61
        };
        let d0 = desc(port0);
        let d1 = port1.map_or(0, desc);
        let base = layout.base;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS + 8, d1 as u32)?;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS + 12, (d1 >> 32) as u32)?;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS, d0 as u32)?;
        self.wr(base + RING_EXECLIST_SQ_CONTENTS + 4, (d0 >> 32) as u32)?;
        let stood = io_read!(ring.hwsp, [try: HWSP_CSB_WRITE]);
        self.wr(base + RING_EXECLIST_CONTROL, 1)?;
        self.lanes[which as usize].told = Some((stood, Instant::now()));
        self.lanes[which as usize].untold = false;
        Ok(())
    }

    /// True if the engine has taken note of the last submission.
    fn noted(&mut self, lane: usize) -> bool {
        let Some((stood, when)) = self.lanes[lane].told else { return true };
        let hwsp = &self.rings[lane].hwsp;
        let Ok(now) = (|| -> Result<u32> { Ok(io_read!(hwsp, [try: HWSP_CSB_WRITE])) })() else { return true };
        // (The status buffer has few entries and its position could come
        // round to where it stood: after a millisecond the submission is
        // taken as noted regardless.)
        if now != stood || when.elapsed().as_nanos() > 1_000_000 {
            self.lanes[lane].told = None;
            return true;
        }
        false
    }

    /// Tells the engine about jobs that were added to the ring while it had
    /// not yet noted the submission before.
    fn tell(&mut self, lane: usize) -> bool {
        if !self.lanes[lane].untold || self.lanes[lane].flying.is_empty() || !self.noted(lane) {
            return false;
        }
        let slot = self.lanes[lane].active_slot;
        let port1 = self.lanes[lane].port1.map(|p1| (p1.slot, true));
        if self.submit_ports(LAYOUTS_WHICH[lane], (slot, false), port1).is_err() {
            self.lanes[lane].untold = false;
        }
        true
    }

    /// Hands `batch` (or nothing) to the engine `image` is for, which has
    /// nothing to do, to run in context `image` and the address space whose
    /// top-level page table is at bus address `pml4`. Returns the number
    /// the engine will leave in its status page when it is done, and how
    /// much of the ring is used. The engine must be awake, and its context
    /// window `slot` show the image unless `remap`.
    fn launch(
        &mut self,
        image: &mut ContextImage,
        pml4: u64,
        batch: Option<u64>,
        slot: usize,
        ring_idx: usize,
        remap: bool,
        tlb_dirty: bool,
    ) -> Result<(u32, usize)> {
        let which = image.which;
        // (The engine forgets the translations it has cached at the start
        // of every job when `tlb_dirty`: see `commands`.)
        if remap {
            self.map_context(which, slot, Some(image))?;
        }
        // A render context that starts without state (the one the default
        // state is recorded from) gets the settings every render context
        // must have (see `render_context_settings`).
        let settings = if which == Which::Render && image.fresh { Some(self.render_context_settings()?) } else { None };
        let (words, count, seqno) = self.commands(which, slot, settings, batch, tlb_dirty)?;
        let ring = &self.rings[which as usize];
        for (i, word) in words[..count].iter().enumerate() {
            io_write!(ring.rings[ring_idx], [try: i], *word);
        }

        let restore = if image.fresh { masked_enable(1) } else { masked_disable(1) };
        image.reg(0x03, masked_enable(1 << 3) | restore)?;
        image.reg(0x05, 0)?;
        image.reg(0x07, (count * 4) as u32)?;
        image.reg(0x09, ring.ring_ggtt(ring_idx))?;
        image.reg(0x0b, ((RING_PAGES - 1) * PAGE) as u32 | 1)?;
        image.reg(0x31, (pml4 >> 32) as u32)?;
        image.reg(0x33, pml4 as u32)?;
        self.submit_ports(which, (slot, true), None)?;
        Ok((seqno, count))
    }

    /// The frequency the GPU is running at, in MHz.
    pub(crate) fn frequency(&mut self) -> Result<u32> {
        if self.dead {
            return Err(ENODEV);
        }
        // The status register counts in units of 50/3 MHz from bit 23.
        self.awake(Some(Which::Render), |engine| {
            if engine.lanes.iter().all(|l| l.flying.is_empty())
                && engine.rps.idle_since.elapsed().as_nanos() >= RPS_IDLE_RESET_NS
            {
                engine.rps.target = engine.rps.min;
                engine.rps.apply(&engine.bar, engine.rps.min);
            }
            Ok((engine.rd(RPSTAT)? >> 23) * 50 / 3)
        })
    }

    /// Milliseconds the GT has spent powered down (in render C6) since it
    /// was last reset. Read without waking it.
    pub(crate) fn c6_residency(&self) -> Result<u32> {
        // The counter ticks every 1.28 us.
        Ok((self.rd(C6_RESIDENCY)? as u64 * 128 / 100_000) as u32)
    }

    /// Reads one sysfs telemetry attribute (matching `drm_kms.c` IDs 0..=11).
    pub(crate) fn telemetry_read(&mut self, attr_id: u32) -> u64 {
        match attr_id {
            // 0: gt_cur_freq_mhz (requested)
            0 => Rps::to_mhz(self.rps.requested.max(self.rps.soft_min)),
            // 1: gt_act_freq_mhz (live actual; avoid forcewaking when deeply idle in RC6)
            1 => {
                if !self.woken && self.lanes.iter().all(|l| l.flying.is_empty()) {
                    let raw = self.rd(RPSTAT).unwrap_or(0) >> 23;
                    if raw > 0 {
                        Rps::to_mhz(raw)
                    } else {
                        Rps::to_mhz(self.rps.soft_min)
                    }
                } else {
                    self.frequency().map(u64::from).unwrap_or_else(|_| Rps::to_mhz(self.rps.soft_min))
                }
            }
            // 2: gt_min_freq_mhz
            2 => Rps::to_mhz(self.rps.soft_min),
            // 3: gt_max_freq_mhz
            3 => Rps::to_mhz(self.rps.soft_max),
            // 4: gt_boost_freq_mhz
            4 => Rps::to_mhz(self.rps.soft_max),
            // 5: gt_RP0_freq_mhz
            5 => Rps::to_mhz(self.rps.max),
            // 6: gt_RP1_freq_mhz
            6 => Rps::to_mhz(self.rps.eff),
            // 7: gt_RPn_freq_mhz
            7 => Rps::to_mhz(self.rps.min),
            // 8: rc6_residency_ms
            8 => self.c6_residency().map(u64::from).unwrap_or(0),
            // 9..=11: gt_busy_{render,video,enhance}_ns
            9 => self.engine_busy_ns[Which::Render as usize],
            10 => self.engine_busy_ns[Which::Video as usize],
            11 => self.engine_busy_ns[Which::Enhance as usize],
            _ => 0,
        }
    }

    /// Writes a writable sysfs telemetry attribute (`2 = gt_min_freq_mhz`, `3 = gt_max_freq_mhz`).
    pub(crate) fn telemetry_write(&mut self, attr_id: u32, mhz: u64) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        let units = Rps::from_mhz(mhz);
        match attr_id {
            2 => {
                if units < self.rps.min || units > self.rps.soft_max {
                    return Err(EINVAL);
                }
                self.rps.soft_min = units;
                self.rps.target = self.rps.target.max(units);
                if self.woken {
                    self.rps.apply(&self.bar, self.rps.target);
                }
                Ok(())
            }
            3 => {
                if units < self.rps.soft_min || units > self.rps.max {
                    return Err(EINVAL);
                }
                self.rps.soft_max = units;
                self.rps.target = self.rps.target.min(units);
                if self.woken {
                    self.rps.apply(&self.bar, self.rps.target);
                }
                Ok(())
            }
            _ => Err(EINVAL),
        }
    }

    /// The GPU's subslices and the execution units in each, as bit masks.
    pub(crate) fn topology(&self) -> (u8, u16) {
        (self.subslices, self.units)
    }

    /// Reads what the GPU is fused to have.
    fn read_topology(&mut self) -> Result {
        self.subslices = (self.rd(GEOMETRY_DSS_ENABLE)? & 0x3f) as u8;
        // One fuse bit disables a pair of execution units.
        let fuse = !self.rd(EU_DISABLE)? as u8;
        self.units = (0..8).filter(|pair| fuse & 1 << pair != 0).fold(0, |units, pair| units | 3 << (2 * pair));
        Ok(())
    }

    /// Registers that are part of a render context's state and must hold
    /// these values in every one of them: Intel's workarounds for this GPU
    /// generation (the list i915 applies to Alder Lake-N).
    fn render_context_settings(&self) -> Result<[(u32, u32); 6]> {
        Ok([
            // No colour pipe optimisation that is wrong with coarse pixel shading.
            (0x7304, masked_enable(1 << 9)),
            // Preempt compute work between thread groups, not mid-thread.
            (0x2580, 6 << 16 | 2),
            // Timers of the tessellation and geometry stages.
            (0x6604, 224 << 24 | 4 << 16),
            // No depth-test shortcut that gives wrong results.
            (0x7018, masked_enable(1 << 13)),
            // No load balancing calculation in the thread dispatcher.
            (0x7300, masked_enable(1 << 6)),
            // Do not wait for depth stalls: needed for fast clears to be fast.
            (0x5584, self.rd(0x5584)? | 1 << 5),
        ])
    }

    /// Settings of the render engine that are not per context, from the
    /// same list, and the registers batches may access although they are
    /// privileged: Mesa's drivers depend on both.
    fn render_engine_settings(&self) -> Result {
        // Sampler: indirect state through its own base address; small pools.
        self.wr(0xe18c, masked_enable(1 << 0 | 1 << 15))?;
        self.wr(0xb004, self.rd(0xb004)? & !(1 << 7))?;
        // Clock gating that must stay off in the fixed-function units.
        self.wr(0x20ec, masked_enable(1 << 1))?;
        self.wr(0x20a0, self.rd(0x20a0)? | 1 << 19)?;
        // Execution units: no early reads, no held push constants (which
        // would corrupt them), no pushed thread dispatch.
        self.wr(0xe4f4, masked_enable(1 << 14 | 1 << 8))?;
        self.wr(0xe48c, masked_enable(1 << 9))?;
        // No power-down while waiting for events; no idle messages.
        self.wr(RCS0 + 0x50, masked_enable(1 << 7 | 1 << 12))?;
        // Preemption control lives in each context.
        self.wr(0x20e0, masked_enable(1 << 14))?;

        // How surfaces use the L3 cache, by the cache-policy index that a
        // surface names (two indices per register): i915's table for Gen12.
        // Unused entries default to WB on ADL-N and UC (I915_MOCS_PTE) on TGL.
        const WB: u32 = 0x30;
        const UC: u32 = 0x10;
        let unused = if self.is_tigerlake() { UC } else { WB };
        let mut table = [(unused, unused); 32];
        table[1] = (WB, UC);
        table[2] = (WB, UC);
        for entry in &mut table[3..9] {
            *entry = (UC, WB);
        }
        for entry in &mut table[9..12] {
            *entry = (WB, WB);
        }
        table[24] = (WB, WB);
        table[25] = (UC, UC);
        table[30] = (UC, WB);
        table[31] = (UC, UC);
        for (i, (even, odd)) in table.into_iter().enumerate() {
            self.wr(L3_CACHE_POLICY + 4 * i, even | odd << 16)?;
        }

        // Batches may read the four pixel-shader statistics registers and
        // write three registers of tuning bits.
        const READ_ONLY: u32 = 1 << 28;
        const FOUR_REGISTERS: u32 = 1;
        let allowed = [0x2348 | READ_ONLY | FOUR_REGISTERS, 0x7010, 0x7018, 0x7304];
        for (slot, register) in allowed.into_iter().enumerate() {
            self.wr(RCS0 + RING_FORCE_TO_NONPRIV + 4 * slot, register)?;
        }
        Ok(())
    }

    /// Reads the engine's running counter of time (for user-space queries).
    pub(crate) fn timestamp(&mut self, which: Which) -> Result<u64> {
        if self.dead {
            return Err(ENODEV);
        }
        let base = LAYOUTS[which as usize].base;
        self.awake(Some(which), |engine| Ok(engine.rd(base + 0x358)? as u64 | (engine.rd(base + 0x35c)? as u64) << 32))
    }

    /// Verifies that the engines still use the driver's status pages and
    /// settings, and that the completion markers are the ones last asked
    /// for. `EIO` if not.
    pub(crate) fn self_check(&mut self) -> Result {
        if self.dead {
            return Err(ENODEV);
        }
        self.pump();
        self.awake(None, |engine| engine.check())
    }

    fn check(&self) -> Result {
        let mut intact = self.rd(PAT_INDEX + 16)? == PAT[4];
        for ((layout, ring), lane) in LAYOUTS.iter().zip(&self.rings).zip(&self.lanes) {
            intact &= self.rd(layout.base + RING_HWS_PGA)? == ring.ggtt;
            // (An engine at work has not left its last completion marker yet.)
            if lane.flying.is_empty() {
                for slot in 0..CONTEXT_SLOTS {
                    intact &= io_read!(ring.hwsp, [try: hwsp_seqno_word(slot)]) == ring.slot_seqno[slot];
                }
            }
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
        // Nobody is to wait for jobs that will never run; their memory stays.
        self.fail_all(EIO);
    }

    /// Stops the GPU for good: called when the driver lets go of the device.
    /// The system is going to sleep: lets the jobs the engines have finish
    /// (those that take too long are stopped as always), and leaves the GPU
    /// reset and at rest. It may lose power after this. Jobs still waiting
    /// for an engine wait until [`Engine::resume`].
    pub(crate) fn suspend(&mut self) -> Result {
        if self.dead {
            return Ok(());
        }
        self.asleep = true;
        let patience = BATCH_TIMEOUT.as_millis() + 1_000;
        let started = Instant::<Monotonic>::now();
        loop {
            // (As the interrupt handler would: its thread waits for the
            // lock that is held here.)
            self.interrupt(true);
            if self.dead || self.lanes.iter().all(|lane| lane.flying.is_empty()) {
                break;
            }
            if started.elapsed().as_millis() > patience {
                self.asleep = false;
                self.pump();
                return Err(EBUSY);
            }
            kernel::time::delay::fsleep(Delta::from_millis(1));
        }
        if self.dead {
            return Ok(());
        }
        let stopped = (|| -> Result {
            self.forcewake(None)?;
            self.signals.disarm()?;
            self.wr(RC_CONTROL, 0)?;
            self.wr(PG_ENABLE, 0)?;
            self.wr(GDRST, GRDOM_FULL)?;
            self.wait_reg(GDRST, GRDOM_FULL, 0, Delta::from_millis(500))
        })();
        self.rest();
        if stopped.is_err() {
            self.wedge();
        }
        Ok(())
    }

    /// The system is awake again. The GPU may have lost everything it
    /// held (its registers, the global translation table): it is brought
    /// up as when the driver was bound. What lives in memory survived: the
    /// contexts' images, the address spaces, the buffers.
    pub(crate) fn resume(&mut self) -> Result {
        if self.dead {
            return Ok(());
        }
        self.woken = false;
        if self.start().is_err() {
            self.wedge();
            return Err(EIO);
        }
        self.rest();
        self.asleep = false;
        self.pump();
        Ok(())
    }

    pub(crate) fn shutdown(&mut self) {
        if self.dead {
            return;
        }
        self.dead = true;
        let stopped = (|| -> Result {
            self.forcewake(None)?;
            let _ = self.signals.disarm();
            self.wr(RC_CONTROL, 0)?;
            self.wr(PG_ENABLE, 0)?;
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
        // The GPU has stopped: what was running or waiting never completes.
        self.fail_all(ENODEV);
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

/// Runs `f` with `engine` locked, then drops any completed jobs (and their
/// last GEM buffer references) outside the engine mutex.
pub(crate) fn with_engine<R>(mutex: &Mutex<Engine<'_>>, f: impl FnOnce(&mut Engine<'_>) -> R) -> R {
    let mut retired = [const { None }; 16];
    let (res, mut more) = {
        let mut engine = mutex.lock();
        let res = f(&mut engine);
        let more = engine.take_retired(&mut retired);
        (res, more)
    };
    for slot in &mut retired {
        drop(slot.take());
    }
    while more {
        more = mutex.lock().take_retired(&mut retired);
        for slot in &mut retired {
            drop(slot.take());
        }
    }
    res
}

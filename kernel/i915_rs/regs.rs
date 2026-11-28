// SPDX-License-Identifier: MIT

//! Registers and layouts of the Gen12 video engine, from Intel's public
//! documentation and the i915 driver.

/// Size of BAR 0: registers in the lower half, the global GTT in the upper.
pub(crate) const BAR_SIZE: usize = 16 << 20;

/// Register blocks of the engines this driver runs.
pub(crate) const RCS0: usize = 0x2000;
pub(crate) const BCS0: usize = 0x22000;
pub(crate) const VCS0: usize = 0x1c0000;
pub(crate) const VECS0: usize = 0x1c8000;
// Registers every engine has, as offsets from its block.
pub(crate) const RING_TAIL: usize = 0x30;
pub(crate) const RING_HEAD: usize = 0x34;
pub(crate) const RING_HWS_PGA: usize = 0x80;
pub(crate) const RING_MI_MODE: usize = 0x9c;
pub(crate) const RING_RESET_CTL: usize = 0xd0;
pub(crate) const RING_MODE: usize = 0x29c;
pub(crate) const RING_CONTEXT_STATUS_PTR: usize = 0x3a0;
pub(crate) const RING_EXECLIST_SQ_CONTENTS: usize = 0x510;
pub(crate) const RING_EXECLIST_CONTROL: usize = 0x550;
/// Twelve slots naming registers that unprivileged batches may write.
pub(crate) const RING_FORCE_TO_NONPRIV: usize = 0x4d0;
pub(crate) const RING_NOPID: usize = 0x94;
pub(crate) const NONPRIV_SLOTS: usize = 12;
/// Clock gating control of the video engine; bit 22 keeps one unit's clock on.
pub(crate) const VDBOX_CGCTL3F10: usize = VCS0 + 0x3f10;
pub(crate) const STOP_RING: u32 = 1 << 8;

pub(crate) const FORCEWAKE_GT: usize = 0xa188;
pub(crate) const FORCEWAKE_ACK_GT: usize = 0x130044;
pub(crate) const FORCEWAKE_MEDIA_VDBOX0: usize = 0xa540;
pub(crate) const FORCEWAKE_ACK_MEDIA_VDBOX0: usize = 0xd50;
pub(crate) const FORCEWAKE_RENDER: usize = 0xa278;
pub(crate) const FORCEWAKE_ACK_RENDER: usize = 0xd84;
pub(crate) const FORCEWAKE_MEDIA_VEBOX0: usize = 0xa560;
pub(crate) const FORCEWAKE_ACK_MEDIA_VEBOX0: usize = 0xd70;
pub(crate) const RC_CONTROL: usize = 0xa090;
/// Time spent in render C6, in units of 1.28 us.
pub(crate) const C6_RESIDENCY: usize = 0x138108;
/// Which blocks may have their power gated when idle.
pub(crate) const PG_ENABLE: usize = 0xa210;
/// Frequency: software request, control, and the capability register.
pub(crate) const RPNSWREQ: usize = 0xa008;
pub(crate) const RPSTAT: usize = 0xa01c;
pub(crate) const RP_CONTROL: usize = 0xa024;
pub(crate) const RP_STATE_CAP: usize = 0x145998;
pub(crate) const GDRST: usize = 0x941c;
pub(crate) const GRDOM_FULL: u32 = 1 << 0;
pub(crate) const GRDOM_RENDER: u32 = 1 << 1;
pub(crate) const GRDOM_BLT: u32 = 1 << 2;
pub(crate) const GRDOM_MEDIA: u32 = 1 << 5;
pub(crate) const GRDOM_VECS: u32 = 1 << 13;
pub(crate) const PAT_INDEX: usize = 0x4800;
pub(crate) const GFX_FLSH_CNTL: usize = 0x101008;
pub(crate) const GLOBAL_MOCS: usize = 0x4000;
/// The render engine's L3 cache policies, 32 registers of two each.
pub(crate) const L3_CACHE_POLICY: usize = 0xb020;
/// Translation cache invalidation, one register per engine class; bit n is engine n.
/// Fuses: disabled pairs of execution units, enabled subslices.
pub(crate) const EU_DISABLE: usize = 0x9134;
pub(crate) const GEOMETRY_DSS_ENABLE: usize = 0x913c;
pub(crate) const GFX_TLB_INV_CR: usize = 0xced8;
pub(crate) const VD_TLB_INV_CR: usize = 0xcedc;
pub(crate) const VE_TLB_INV_CR: usize = 0xcee0;
pub(crate) const BLT_TLB_INV_CR: usize = 0xcee4;

/// Memory object control table for Gen12 (Tiger Lake / Alder Lake-N), as i915
/// programs it: `(index, value)`. Unused entries get `MOCS_UNUSED_TGL` (`0x00`,
/// `I915_MOCS_PTE`) on Tiger Lake and `MOCS_UNUSED` (`0x37`, index 2) on ADL-N.
pub(crate) const MOCS: [(usize, u32); 28] = [
    (2, 0x37), (3, 0x05), (4, 0x05), (5, 0x37), (6, 0x17), (7, 0x17), (8, 0x27), (9, 0x27),
    (10, 0x77), (11, 0x77), (12, 0x57), (13, 0x57), (14, 0x67), (15, 0x67), (16, 0x4005),
    (17, 0x4005), (18, 0x60037), (19, 0x737), (20, 0x337), (21, 0x137), (22, 0x3b7), (23, 0x7b7),
    (48, 0x37), (49, 0x05), (50, 0x37), (51, 0x05), (60, 0x37), (61, 0x05),
];
/// Unused MOCS fill value on Alder Lake-N (index 2: WB L3+LLC).
pub(crate) const MOCS_UNUSED: u32 = 0x37;
/// Unused MOCS fill value on Tiger Lake (index 1: I915_MOCS_PTE).
pub(crate) const MOCS_UNUSED_TGL: u32 = 0x00;

/// Page attribute table as i915 programs it for this generation.
pub(crate) const PAT: [u32; 8] = [3, 1, 2, 0, 3, 3, 3, 3];

/// Where the global GTT's entries sit in BAR 0, and where in the global
/// address space the driver puts its three objects (far from anything
/// firmware set up).
pub(crate) const GGTT_PTES: usize = 8 << 20;
pub(crate) const GGTT_BASE: u32 = 0x8000_0000;
/// Entries in the global GTT: the upper half of BAR 0, eight bytes each.
pub(crate) const GGTT_ENTRIES: usize = (BAR_SIZE - GGTT_PTES) / 8;

pub(crate) const PAGE: usize = 4096;
/// Pages of a context image: a status page, then the engine's state, which
/// is far larger for the render engine than for the media engines.
pub(crate) const CONTEXT_PAGES: usize = 8;
pub(crate) const RENDER_CONTEXT_PAGES: usize = 15;
pub(crate) const RING_PAGES: usize = 4;

/// Status page slots (in 32-bit words): completion marker, and the context
/// status buffer with its write index.
pub(crate) const HWSP_SEQNO: usize = 0x40;
pub(crate) const HWSP_CSB: usize = 0x10;
pub(crate) const HWSP_CSB_WRITE: usize = 0x2f;
pub(crate) const CSB_ENTRIES: u32 = 12;

pub(crate) const PTE_PRESENT_RW: u64 = 0b11;
/// Page attribute index 4: write-back.
pub(crate) const PTE_CACHED: u64 = 1 << 7;
/// In an entry of the second-lowest level: it maps 2 MiB itself instead of
/// pointing at a table.
pub(crate) const PDE_HUGE: u64 = 1 << 7;
pub(crate) const HUGE: u64 = 2 << 20;

/// Value for a "masked" register that sets `bit`: the upper half selects
/// which of the lower bits the write changes.
pub(crate) const fn masked_enable(bit: u32) -> u32 {
    bit << 16 | bit
}

/// Value for a "masked" register that clears `bit`.
pub(crate) const fn masked_disable(bit: u32) -> u32 {
    bit << 16
}

/// Interrupts. Per engine, which events may raise one (a clear bit lets the
/// event through); then, for the GT as a whole: the master switch, what is
/// pending (two groups of sources), and the registers by which one source
/// at a time is selected, identified and acknowledged.
pub(crate) const RING_IMR: usize = 0xa8;
/// Raised by a command that the driver puts behind every job.
pub(crate) const JOB_DONE: u32 = 1 << 0;
pub(crate) const GFX_MSTR_IRQ: usize = 0x190010;
pub(crate) const GT_INTR_DW: usize = 0x190018;
pub(crate) const RENDER_COPY_INTR_ENABLE: usize = 0x190030;
pub(crate) const VCS_VECS_INTR_ENABLE: usize = 0x190034;
pub(crate) const INTR_IDENTITY_REG: usize = 0x190060;
pub(crate) const IIR_REG_SELECTOR: usize = 0x190070;
pub(crate) const RCS0_INTR_MASK: usize = 0x190090;
pub(crate) const BCS0_INTR_MASK: usize = 0x1900a0;
pub(crate) const VCS0_INTR_MASK: usize = 0x1900a8;
pub(crate) const VECS0_INTR_MASK: usize = 0x1900d0;

/// Each engine's watchdog: a counter that runs while the engine executes
/// and raises an interrupt when it reaches the threshold. Writing 0 to the
/// control register starts it, writing 1 stops it.
pub(crate) const RING_WATCHDOG_CONTROL: usize = 0x178;
pub(crate) const RING_WATCHDOG_THRESHOLD: usize = 0x17c;
pub(crate) const WATCHDOG: u32 = 1 << 6;
/// Ticks per second of the watchdog counters: an eighth of the engines'
/// 19.2 MHz timestamp clock (measured: 7.2 million ticks in three seconds).
pub(crate) const WATCHDOG_HZ: u32 = 2_400_000;

/// Each engine's error registers: what has gone wrong (write ones to clear)
/// and which errors are masked. Bit 0 is an invalid instruction, on which
/// the engine stops; the engine then raises `COMMAND_ERROR`.
pub(crate) const RING_EIR: usize = 0xb0;
pub(crate) const RING_EMR: usize = 0xb4;
pub(crate) const COMMAND_ERROR: u32 = 1 << 3;

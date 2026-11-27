// SPDX-License-Identifier: MIT

//! Pure-Rust Intel Gen12 (Tiger Lake) eDP-1 display driver:
//! - Hardware state readback & zero-flicker boot mode inheritance
//! - Full cold eDP-1 bringup (power wells, PPS, DPLL0, Combo PHY A, DP AUX link
//!   training, Transcoder A, Pipe A watermarks/DDB, PCH PWM backlight)
//! - Native DP AUX CH A + I2C-over-AUX EDID reader
//! - Ping-pong GGTT scanout mapping supporting Linear, X-tiled, and Y-tiled BOs
//! - Hardware Pipe A vblank interrupts and `/sys/class/backlight/intel_backlight`

use kernel::{
    device::{
        Bound,
        Device, //
    },
    drm::{
        gem::BaseObject,
        kms::{
            DisplayCallbacks,
            ModeTiming,
            ScanoutPlane,
            MOD_INTEL_X_TILED,
            MOD_INTEL_Y_TILED, //
        }, //
    },
    io::Io,
    new_mutex,
    new_spinlock_irq,
    pci,
    prelude::*,
    sync::{
        aref::ARef,
        Arc,
        Mutex,
        SpinLockIrq, //
    },
    time::{
        delay::fsleep,
        Delta, //
    }, //
};

use crate::{
    engine::Bar0,
    gem::Bo,
    regs::{
        GFX_FLSH_CNTL,
        GGTT_PTES,
        PAGE, //
    }, //
};

// Display GGTT reservation:
//   [0x0000_0000 .. 0x0100_0000) : 16 MiB preserved for UEFI GOP until first KMS flip
//   [0x0100_0000 .. 0x0340_0000) : 36 MiB scanout ping-pong slot 0
//   [0x0340_0000 .. 0x0580_0000) : 36 MiB scanout ping-pong slot 1
pub(crate) const DISPLAY_GGTT_END_PAGE: usize = 0x0600_0000 >> 12;
const SCANOUT_SLOTS: [u32; 2] = [0x0100_0000, 0x0340_0000];
const SCANOUT_SLOT_BYTES: usize = 36 << 20;

// Power wells & clocks.
const PWR_WELL_CTL2: usize = 0x45404;
const ICL_PWR_WELL_CTL_AUX2: usize = 0x45444;
const ICL_PWR_WELL_CTL_DDI2: usize = 0x45454;
const DPLL0_ENABLE: usize = 0x46010;
const TRANS_CLK_SEL_A: usize = 0x46140;
const DPCLKA_CFGCR0: usize = 0x164280;
const TGL_DPLL0_CFGCR0: usize = 0x164284;
const TGL_DPLL0_CFGCR1: usize = 0x164288;

// Display interrupts.
pub(crate) const GEN11_DISPLAY_INT_CTL: usize = 0x44200;
pub(crate) const GEN11_DISPLAY_IRQ_ENABLE: u32 = 1 << 31;
pub(crate) const GEN11_DE_PIPE_A_IRQ: u32 = 1 << 16;
pub(crate) const GEN8_DE_PIPE_IMR_A: usize = 0x44404;
pub(crate) const GEN8_DE_PIPE_IIR_A: usize = 0x44408;
pub(crate) const GEN8_DE_PIPE_IER_A: usize = 0x4440c;
pub(crate) const GEN8_PIPE_VBLANK: u32 = 1 << 0;

// Combo PHY A & DDI A.
const PORT_CL_DW10_A: usize = 0x162028;
const PORT_TX_DW2_GRP_A: usize = 0x162688;
const PORT_TX_DW4_GRP_A: usize = 0x162690;
const PORT_TX_DW5_GRP_A: usize = 0x162694;
const PORT_TX_DW7_GRP_A: usize = 0x16269c;
const PORT_TX_DW8_GRP_A: usize = 0x1626a0;
const DDI_BUF_CTL_A: usize = 0x64000;
const DPA_AUX_CH_CTL: usize = 0x64010;
const DPA_AUX_CH_DATA1: usize = 0x64014;

// Transcoder A & Pipe A.
const TRANS_HTOTAL_A: usize = 0x60000;
const TRANS_HBLANK_A: usize = 0x60004;
const TRANS_HSYNC_A: usize = 0x60008;
const TRANS_VTOTAL_A: usize = 0x6000c;
const TRANS_VBLANK_A: usize = 0x60010;
const TRANS_VSYNC_A: usize = 0x60014;
const PIPE_SRCSZ_A: usize = 0x6001c;
const TRANS_DATA_M1_A: usize = 0x60030;
const TRANS_DATA_N1_A: usize = 0x60034;
const TRANS_LINK_M1_A: usize = 0x60040;
const TRANS_LINK_N1_A: usize = 0x60044;
const TRANS_DDI_FUNC_CTL_A: usize = 0x60400;
const TRANS_MSA_MISC_A: usize = 0x60410;
const TGL_DP_TP_CTL_A: usize = 0x60540;
const TGL_DP_TP_STATUS_A: usize = 0x60544;
const TRANS_CONF_A: usize = 0x70008;
const PIPE_MISC_A: usize = 0x70030;
const PIPE_FRMCOUNT_A: usize = 0x70040;
const PIPE_GAMMA_MODE_A: usize = 0x70480;

// Primary Plane 1A.
const PLANE_CTL_1_A: usize = 0x70180;
const PLANE_STRIDE_1_A: usize = 0x70188;
const PLANE_POS_1_A: usize = 0x7018c;
const PLANE_SIZE_1_A: usize = 0x70190;
const PLANE_SURF_1_A: usize = 0x7019c;
const PLANE_OFFSET_1_A: usize = 0x701a4;
const PLANE_COLOR_CTL_1_A: usize = 0x701cc;
const PLANE_WM_1_A_0: usize = 0x70240;
const PLANE_WM_TRANS_1_A: usize = 0x70268;
const PLANE_BUF_CFG_1_A: usize = 0x7027c;

// Panel Power Sequencer & PCH eDP Backlight PWM.
const PP_STATUS: usize = 0xc7200;
const PP_CONTROL: usize = 0xc7204;
const BXT_BLC_PWM_CTL1: usize = 0xc8250;
const BXT_BLC_PWM_FREQ1: usize = 0xc8254;
const BXT_BLC_PWM_DUTY1: usize = 0xc8258;

// DP AUX bitfields.
const AUX_SEND_BUSY: u32 = 1 << 31;
const AUX_DONE: u32 = 1 << 30;
const AUX_TIMEOUT_ERR: u32 = 1 << 28;
const AUX_TIMEOUT_MAX: u32 = 3 << 26;
const AUX_RECV_ERR: u32 = 1 << 25;

// DP_TP_CTL bitfields.
const DP_TP_ENABLE: u32 = 1 << 31;
const DP_TP_ENHANCED: u32 = 1 << 18;
const DP_TP_PAT1: u32 = 0 << 8;
const DP_TP_PAT2: u32 = 1 << 8;
const DP_TP_IDLE: u32 = 2 << 8;
const DP_TP_NORMAL: u32 = 3 << 8;

/// Saved/fallback backlight settings and active scanout buffer state.
struct DisplayInner {
    // SAFETY invariant: `bar` and `pdev` are only ever dereferenced while `Some`
    // in `DisplayBridge::inner`, which `DisplayBridge::detach` clears under its
    // mutex before the PCI device binding `'bound` ends.
    bar: Arc<Bar0<'static>>,
    pdev: *const pci::Device<Bound>,
    fallback: ModeTiming,
    pwm_freq: u32,
    pwm_duty: u32,
    next_slot: usize,
    active_bo: Option<ARef<Bo>>,
    prev_bo: Option<ARef<Bo>>,
    last_plane: Option<LastPlane>,
    pipe_enabled: bool,
    cached_edid: Option<[u8; 128]>,
}

#[derive(Clone)]
struct LastPlane {
    bo: ARef<Bo>,
    width: u32,
    height: u32,
    pitch: u32,
    modifier: u64,
    src_x: u32,
    src_y: u32,
}

// SAFETY: `DisplayInner` is exclusively accessed under `DisplayBridge`'s mutex,
// and `pdev` is only used while the PCI device is bound (cleared by `detach`).
unsafe impl Send for DisplayInner {}

impl DisplayInner {
    fn rd(&self, reg: usize) -> u32 {
        self.bar.try_read32(reg).unwrap_or(0)
    }

    fn wr(&self, reg: usize, val: u32) {
        let _ = self.bar.try_write32(val, reg);
    }

    fn wait_bits(&self, reg: usize, mask: u32, want: u32, timeout_ms: u32) -> bool {
        for _ in 0..(timeout_ms * 10) {
            if (self.rd(reg) & mask) == want {
                return true;
            }
            fsleep(Delta::from_micros(100));
        }
        (self.rd(reg) & mask) == want
    }

    fn pdev(&self) -> &Device<Bound> {
        // SAFETY: `self` only exists while `DisplayBridge` is attached (inside `'bound`).
        unsafe { (*self.pdev).as_ref() }
    }

    /// Reads live Pipe A timings if already active, else returns 1920x1080@60Hz.
    fn detect_initial_mode(&mut self) {
        let conf = self.rd(TRANS_CONF_A);
        let freq = self.rd(BXT_BLC_PWM_FREQ1);
        let duty = self.rd(BXT_BLC_PWM_DUTY1);
        if freq > 0 && freq != 0xffff_ffff {
            self.pwm_freq = freq;
            self.pwm_duty = if duty > 0 && duty <= freq { duty } else { freq / 2 };
        }
        if conf & (1 << 31) != 0 {
            let ht = self.rd(TRANS_HTOTAL_A);
            let hs = self.rd(TRANS_HSYNC_A);
            let vt = self.rd(TRANS_VTOTAL_A);
            let vs = self.rd(TRANS_VSYNC_A);
            let hdisplay = ((ht & 0x1fff) + 1) as u16;
            let htotal = (((ht >> 16) & 0x1fff) + 1) as u16;
            let hsync_start = ((hs & 0x1fff) + 1) as u16;
            let hsync_end = (((hs >> 16) & 0x1fff) + 1) as u16;
            let vdisplay = ((vt & 0x1fff) + 1) as u16;
            let vtotal = (((vt >> 16) & 0x1fff) + 1) as u16;
            let vsync_start = ((vs & 0x1fff) + 1) as u16;
            let vsync_end = (((vs >> 16) & 0x1fff) + 1) as u16;
            if hdisplay >= 640 && vdisplay >= 480 && htotal > hdisplay && vtotal > vdisplay {
                let clock_khz = (htotal as u32 * vtotal as u32 * 60) / 1000;
                self.fallback = ModeTiming {
                    clock_khz,
                    hdisplay,
                    hsync_start,
                    hsync_end,
                    htotal,
                    vdisplay,
                    vsync_start,
                    vsync_end,
                    vtotal,
                    width_mm: 293,
                    height_mm: 165,
                };
                self.pipe_enabled = true;
            }
        }
    }

    fn ensure_aux_power(&self) {
        // Ensure PG1/2/3 and AUX A power well are awake for DP AUX transfers.
        let pw = self.rd(PWR_WELL_CTL2);
        if (pw & 0x3f) != 0x3f {
            self.wr(PWR_WELL_CTL2, pw | 0x2a);
            let _ = self.wait_bits(PWR_WELL_CTL2, 0x15, 0x15, 50);
        }
        let aux_pw = self.rd(ICL_PWR_WELL_CTL_AUX2);
        if (aux_pw & 0x3) != 0x3 {
            self.wr(ICL_PWR_WELL_CTL_AUX2, aux_pw | 0x2);
            let _ = self.wait_bits(ICL_PWR_WELL_CTL_AUX2, 0x1, 0x1, 20);
        }
        // If panel power is off, force AUX VDD temporarily so EDID/DPCD work.
        if (self.rd(PP_STATUS) & (1 << 31)) == 0 {
            let pp = self.rd(PP_CONTROL);
            if (pp & (1 << 3)) == 0 {
                self.wr(PP_CONTROL, pp | (1 << 3));
                fsleep(Delta::from_millis(50));
            }
        }
    }

    /// Performs one raw DP AUX CH A transaction (`msg` up to 20 bytes), returning
    /// the number of reply bytes written into `reply`.
    fn aux_xfer(&self, msg: &[u8], reply: &mut [u8; 20]) -> Option<usize> {
        if msg.is_empty() || msg.len() > 20 {
            return None;
        }
        self.ensure_aux_power();
        // Wait for any previous transaction to finish.
        if !self.wait_bits(DPA_AUX_CH_CTL, AUX_SEND_BUSY, 0, 10) {
            return None;
        }
        for i in 0..5 {
            let mut word = 0u32;
            for b in 0..4 {
                let idx = i * 4 + b;
                if idx < msg.len() {
                    word |= (msg[idx] as u32) << (24 - 8 * b);
                }
            }
            self.wr(DPA_AUX_CH_DATA1 + i * 4, word);
        }
        // Sync pulses = 18 (17), FW sync pulses = 18 (17) -> 0x23f; clear sticky status bits.
        let ctl = AUX_SEND_BUSY
            | AUX_DONE
            | AUX_TIMEOUT_ERR
            | AUX_RECV_ERR
            | AUX_TIMEOUT_MAX
            | ((msg.len() as u32) << 20)
            | (17 << 5)
            | 17;
        self.wr(DPA_AUX_CH_CTL, ctl);

        if !self.wait_bits(DPA_AUX_CH_CTL, AUX_SEND_BUSY, 0, 20) {
            return None;
        }
        let status = self.rd(DPA_AUX_CH_CTL);
        // Clear done/error sticky bits.
        self.wr(DPA_AUX_CH_CTL, status & (AUX_DONE | AUX_TIMEOUT_ERR | AUX_RECV_ERR));
        if (status & (AUX_TIMEOUT_ERR | AUX_RECV_ERR)) != 0 || (status & AUX_DONE) == 0 {
            return None;
        }
        let recv_len = ((status >> 20) & 0x1f) as usize;
        let count = recv_len.min(20);
        for i in 0..5 {
            let word = self.rd(DPA_AUX_CH_DATA1 + i * 4);
            for b in 0..4 {
                let idx = i * 4 + b;
                if idx < count {
                    reply[idx] = ((word >> (24 - 8 * b)) & 0xff) as u8;
                }
            }
        }
        Some(count)
    }

    fn dpcd_read(&self, addr: u32, out: &mut [u8]) -> bool {
        if out.is_empty() || out.len() > 16 {
            return false;
        }
        let cmd = [
            0x90 | ((addr >> 16) & 0x0f) as u8,
            ((addr >> 8) & 0xff) as u8,
            (addr & 0xff) as u8,
            (out.len() - 1) as u8,
        ];
        let mut reply = [0u8; 20];
        for _ in 0..8 {
            if let Some(n) = self.aux_xfer(&cmd, &mut reply) {
                if n >= 1 + out.len() && (reply[0] & 0x30) == 0 {
                    out.copy_from_slice(&reply[1..1 + out.len()]);
                    return true;
                }
            }
            fsleep(Delta::from_micros(500));
        }
        false
    }

    fn dpcd_write(&self, addr: u32, data: &[u8]) -> bool {
        if data.is_empty() || data.len() > 16 {
            return false;
        }
        let mut msg = [0u8; 20];
        msg[0] = 0x80 | ((addr >> 16) & 0x0f) as u8;
        msg[1] = ((addr >> 8) & 0xff) as u8;
        msg[2] = (addr & 0xff) as u8;
        msg[3] = (data.len() - 1) as u8;
        msg[4..4 + data.len()].copy_from_slice(data);
        let mut reply = [0u8; 20];
        for _ in 0..8 {
            if let Some(n) = self.aux_xfer(&msg[..4 + data.len()], &mut reply) {
                if n >= 1 && (reply[0] & 0x30) == 0 {
                    return true;
                }
            }
            fsleep(Delta::from_micros(500));
        }
        false
    }

    /// Reads 128-byte EDID over I2C-over-AUX (I2C address 0x50).
    fn read_edid_aux(&mut self, out: &mut [u8; 128]) -> bool {
        if let Some(cached) = self.cached_edid {
            *out = cached;
            return true;
        }
        let mut reply = [0u8; 20];
        // Write EDID offset 0x00 with MOT=1 (cmd 0x40).
        let set_off = [0x40u8, 0x00, 0x50, 0x00, 0x00];
        let mut ok = false;
        for _ in 0..8 {
            if let Some(n) = self.aux_xfer(&set_off, &mut reply) {
                if n >= 1 && (reply[0] & 0x30) == 0 {
                    ok = true;
                    break;
                }
            }
            fsleep(Delta::from_millis(1));
        }
        if !ok {
            return false;
        }
        let mut buf = [0u8; 128];
        let mut pos = 0usize;
        while pos < 128 {
            let chunk = (128 - pos).min(16);
            // I2C read with MOT=1 until last chunk.
            let hdr = if pos + chunk < 128 { 0x50u8 } else { 0x10u8 };
            let req = [hdr, 0x00, 0x50, (chunk - 1) as u8];
            let mut got = false;
            for _ in 0..10 {
                if let Some(n) = self.aux_xfer(&req, &mut reply) {
                    if n >= 2 && (reply[0] & 0x30) == 0 {
                        let copied = (n - 1).min(chunk);
                        buf[pos..pos + copied].copy_from_slice(&reply[1..1 + copied]);
                        pos += copied;
                        got = true;
                        break;
                    }
                }
                fsleep(Delta::from_millis(1));
            }
            if !got {
                return false;
            }
        }
        // Validate EDID header & checksum.
        const EDID_HDR: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];
        let sum = buf.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        if buf[..8] != EDID_HDR || sum != 0 {
            return false;
        }
        self.cached_edid = Some(buf);
        *out = buf;
        true
    }

    fn program_watermarks_and_ddb(&self) {
        // Ensure DBUF Slice 1 (blocks 0..1023) is powered on and assign it to Plane 1A.
        let dbuf_s1 = self.rd(0x45008);
        if (dbuf_s1 & (1 << 30)) == 0 {
            self.wr(0x45008, dbuf_s1 | (1 << 31));
            let _ = self.wait_bits(0x45008, 1 << 30, 1 << 30, 10);
        }
        // Pipe A Plane 1A DDB in Slice 1: start=0, end=1023 (1024 blocks).
        self.wr(PLANE_BUF_CFG_1_A, 0x03ff_0000);
        const WMS: [u32; 8] = [
            0x8000_4010,
            0x8001_0041,
            0x8001_0041,
            0x8001_0041,
            0x8001_0041,
            0x8001_4051,
            0x8002_0081,
            0x8002_0081,
        ];
        for (i, &wm) in WMS.iter().enumerate() {
            self.wr(PLANE_WM_1_A_0 + i * 4, wm);
        }
        self.wr(PLANE_WM_TRANS_1_A, 0x8000_001e);
        self.wr(PLANE_COLOR_CTL_1_A, 0x0000_2000);
    }

    fn enable_backlight_hw(&self) {
        let freq = self.pwm_freq.max(1000);
        let duty = self.pwm_duty.clamp(freq / 20, freq);
        self.wr(BXT_BLC_PWM_FREQ1, freq);
        self.wr(BXT_BLC_PWM_DUTY1, duty);
        self.wr(BXT_BLC_PWM_CTL1, 1 << 31);
        // Ensure panel backlight enable bit in PP_CONTROL is set.
        let pp = self.rd(PP_CONTROL);
        self.wr(PP_CONTROL, (pp & !(1 << 3)) | 0x07);
    }

    fn disable_backlight_hw(&self) {
        let pp = self.rd(PP_CONTROL);
        self.wr(PP_CONTROL, pp & !(1 << 2));
        self.wr(BXT_BLC_PWM_CTL1, 0);
    }

    /// Brings up Pipe A + DDI A + eDP-1 (inherits live GOP state if already active,
    /// or executes full Tiger Lake DPLL0 + Combo PHY A + DP Link Training + Transcoder A).
    fn enable_pipe(&mut self, mode: &ModeTiming) {
        self.fallback = *mode;
        // Fast path: Pipe A / Transcoder A / DDI A are already active (e.g. UEFI GOP).
        if (self.rd(TRANS_CONF_A) & (1 << 31)) != 0
            && (self.rd(DDI_BUF_CTL_A) & (1 << 31)) != 0
            && (self.rd(PP_STATUS) & (1 << 31)) != 0
        {
            self.program_watermarks_and_ddb();
            self.enable_backlight_hw();
            self.pipe_enabled = true;
            return;
        }

        // Cold bringup path (after unbinding C i915, DPMS off/on, or S0ix/S3 resume).
        // 1. Power wells: PG1/2/3, AUX A, DDI A IO.
        let pw = self.rd(PWR_WELL_CTL2);
        self.wr(PWR_WELL_CTL2, pw | 0x2a);
        let _ = self.wait_bits(PWR_WELL_CTL2, 0x15, 0x15, 50);
        self.wr(ICL_PWR_WELL_CTL_AUX2, self.rd(ICL_PWR_WELL_CTL_AUX2) | 0x2);
        let _ = self.wait_bits(ICL_PWR_WELL_CTL_AUX2, 0x1, 0x1, 20);
        self.wr(ICL_PWR_WELL_CTL_DDI2, self.rd(ICL_PWR_WELL_CTL_DDI2) | 0x2);
        let _ = self.wait_bits(ICL_PWR_WELL_CTL_DDI2, 0x1, 0x1, 20);

        // 2. Panel Power ON (keep backlight off until link is up).
        let pp = self.rd(PP_CONTROL);
        self.wr(PP_CONTROL, (pp & !(1 << 2)) | 0x03 | (1 << 3));
        let _ = self.wait_bits(PP_STATUS, 1 << 31, 1 << 31, 500);
        fsleep(Delta::from_millis(20));

        // 3. Configure & lock DPLL0 for 2.7 Gbps HBR (refclk 38.4 MHz).
        if (self.rd(DPLL0_ENABLE) & (1 << 30)) == 0 {
            self.wr(DPLL0_ENABLE, self.rd(DPLL0_ENABLE) | (1 << 27));
            let _ = self.wait_bits(DPLL0_ENABLE, 1 << 26, 1 << 26, 10);
            self.wr(TGL_DPLL0_CFGCR0, 0x00e0_01a5);
            self.wr(TGL_DPLL0_CFGCR1, 0x0000_0088);
            self.wr(DPLL0_ENABLE, (1 << 31) | (1 << 27));
            let _ = self.wait_bits(DPLL0_ENABLE, 1 << 30, 1 << 30, 10);
        }
        // Route DDI A clock to DPLL0 and ungate DDI A clock (clear bit 10 and bits 1:0).
        let dpclka = self.rd(DPCLKA_CFGCR0);
        self.wr(DPCLKA_CFGCR0, (dpclka & !((1 << 10) | 0x3)) | 0x0);

        // 4. Transcoder A clock select -> DDI A; configure TRANS_DDI_FUNC_CTL (disabled for now).
        self.wr(TRANS_CLK_SEL_A, 0x1000_0000);
        let func_ctl = (1 << 27) | (2 << 24) | (1 << 1); // DDI A, DP_SST, 8bpc, 2 lanes
        self.wr(TRANS_DDI_FUNC_CTL_A, func_ctl);

        // 5. Combo PHY A voltage swing & power up lanes 0..1.
        self.wr(PORT_TX_DW2_GRP_A, 0x0000_9098);
        self.wr(PORT_TX_DW4_GRP_A, 0x0028_003f);
        self.wr(PORT_TX_DW5_GRP_A, 0xa029_0030);
        self.wr(PORT_TX_DW7_GRP_A, 0x3200_0000);
        self.wr(PORT_TX_DW8_GRP_A, 0xb003_35dc);
        self.wr(PORT_CL_DW10_A, 0x0003_00c0);

        // 6. Wake eDP sink (D0) & configure 2.7 Gbps (0x0a), 2 lanes enhanced framing (0x82).
        let _ = self.dpcd_write(0x600, &[0x01]);
        fsleep(Delta::from_millis(5));
        let _ = self.dpcd_write(0x100, &[0x0a, 0x82]);

        // 7. DP Link Training: TP1 (Clock Recovery) -> TP2 (Channel EQ) -> Idle -> Normal.
        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_PAT1);
        // Enable DDI A buffer (2 lanes: bits 3:1 = 1).
        self.wr(DDI_BUF_CTL_A, (1 << 31) | (1 << 1) | 1);
        fsleep(Delta::from_micros(600));

        // TP1: ask sink for Training Pattern 1 (scrambling disabled) + vswing/pre-emph 0.
        let _ = self.dpcd_write(0x102, &[0x21, 0x00, 0x00]);
        let mut status = [0u8; 6];
        for _ in 0..5 {
            fsleep(Delta::from_millis(2));
            if self.dpcd_read(0x202, &mut status) && (status[0] & 0x11) == 0x11 {
                break;
            }
            // Apply sink's requested swing/pre-emphasis if any.
            let adj = status[4];
            let l0 = adj & 0x0f;
            let l1 = (adj >> 4) & 0x0f;
            let _ = self.dpcd_write(0x103, &[l0, l1]);
        }

        // TP2: Channel Equalization.
        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_PAT2);
        let _ = self.dpcd_write(0x102, &[0x22]);
        for _ in 0..5 {
            fsleep(Delta::from_millis(2));
            if self.dpcd_read(0x202, &mut status)
                && (status[0] & 0x77) == 0x77
                && (status[2] & 0x01) != 0
            {
                break;
            }
        }

        // End link training: Idle -> Normal video stream.
        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_IDLE);
        let _ = self.wait_bits(TGL_DP_TP_STATUS_A, 1 << 25, 1 << 25, 10);
        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_NORMAL);
        let _ = self.dpcd_write(0x102, &[0x00]);

        // 8. Program Transcoder A timings and M/N values for 2.7 Gbps x 2 lanes x 24 bpp.
        let h_act = (mode.hdisplay as u32).saturating_sub(1);
        let h_tot = (mode.htotal as u32).saturating_sub(1);
        let h_ss = (mode.hsync_start as u32).saturating_sub(1);
        let h_se = (mode.hsync_end as u32).saturating_sub(1);
        let v_act = (mode.vdisplay as u32).saturating_sub(1);
        let v_tot = (mode.vtotal as u32).saturating_sub(1);
        let v_ss = (mode.vsync_start as u32).saturating_sub(1);
        let v_se = (mode.vsync_end as u32).saturating_sub(1);

        self.wr(TRANS_HTOTAL_A, (h_tot << 16) | h_act);
        self.wr(TRANS_HBLANK_A, (h_tot << 16) | h_act);
        self.wr(TRANS_HSYNC_A, (h_se << 16) | h_ss);
        self.wr(TRANS_VTOTAL_A, (v_tot << 16) | v_act);
        self.wr(TRANS_VBLANK_A, (v_tot << 16) | v_act);
        self.wr(TRANS_VSYNC_A, (v_se << 16) | v_ss);
        self.wr(PIPE_SRCSZ_A, (h_act << 16) | v_act);

        // Compute Data M/N (bytes/s vs link bytes/s = 2 * 270000 kHz) and Link M/N.
        let pclk = mode.clock_khz.max(25_000) as u64;
        let link_clk = 270_000u64;
        let data_n = 0x0080_0000u64;
        let data_m = ((pclk * 3 * data_n) / (link_clk * 2)).min(data_n - 1) as u32;
        let link_n = 0x0008_0000u64;
        let link_m = ((pclk * link_n) / link_clk).min(link_n - 1) as u32;
        self.wr(TRANS_DATA_M1_A, (63 << 25) | data_m);
        self.wr(TRANS_DATA_N1_A, data_n as u32);
        self.wr(TRANS_LINK_M1_A, link_m);
        self.wr(TRANS_LINK_N1_A, link_n as u32);

        self.wr(TRANS_MSA_MISC_A, 0x0000_0021);
        self.wr(PIPE_MISC_A, 0x0080_0100);
        self.wr(PIPE_GAMMA_MODE_A, 0);
        self.wr(TRANS_DDI_FUNC_CTL_A, func_ctl | (1 << 31));
        self.wr(TRANS_CONF_A, 1 << 31);
        let _ = self.wait_bits(TRANS_CONF_A, 1 << 30, 1 << 30, 50);

        // 9. Program Pipe A DDB & Watermarks and turn on Backlight PWM.
        self.program_watermarks_and_ddb();
        self.enable_backlight_hw();
        self.pipe_enabled = true;
        dev_info!(
            self.pdev(),
            "eDP-1 cold bringup: cdclk={:#x} dbuf={:#x} pw={:#x} dpll0={:#x} tp={:#x} trans={:#x} dpcd_st={:02x},{:02x},{:02x}\n",
            self.rd(0x46000),
            self.rd(0x45008),
            self.rd(PWR_WELL_CTL2),
            self.rd(DPLL0_ENABLE),
            self.rd(TGL_DP_TP_STATUS_A),
            self.rd(TRANS_CONF_A),
            status[0],
            status[1],
            status[2],
        );
    }

    fn disable_pipe(&mut self) {
        self.disable_backlight_hw();
        // Disable Plane 1A and wait one frame before turning off Transcoder A.
        self.wr(PLANE_CTL_1_A, 0);
        self.wr(PLANE_SURF_1_A, 0);
        fsleep(Delta::from_millis(20));

        if (self.rd(TRANS_CONF_A) & (1 << 31)) != 0 {
            self.wr(TRANS_CONF_A, 0);
            let _ = self.wait_bits(TRANS_CONF_A, 1 << 30, 0, 50);
        }
        self.wr(TRANS_DDI_FUNC_CTL_A, self.rd(TRANS_DDI_FUNC_CTL_A) & !(1 << 31));
        self.wr(TGL_DP_TP_CTL_A, 0);
        self.wr(DDI_BUF_CTL_A, self.rd(DDI_BUF_CTL_A) & !(1 << 31));
        let _ = self.wait_bits(DDI_BUF_CTL_A, 1 << 7, 1 << 7, 10);
        self.wr(TRANS_CLK_SEL_A, 0);
        self.wr(PP_CONTROL, self.rd(PP_CONTROL) & !0x0d);
        self.pipe_enabled = false;
        self.active_bo = None;
        self.prev_bo = None;
    }

    fn map_scanout_ggtt(&self, bo: &Bo, ggtt_base: u32) -> Result {
        let size = bo.size();
        if size == 0 || size > SCANOUT_SLOT_BYTES {
            return Err(EINVAL);
        }
        let pages = size.div_ceil(PAGE);
        bo.pin(pages)?;
        let sgt = bo.sg_table(self.pdev())?;
        let first_page = (ggtt_base >> 12) as usize;
        let mut written = 0usize;
        for entry in sgt.iter() {
            let mut bus = entry.dma_address();
            let mut rem = entry.dma_len();
            while rem > 0 && written < pages {
                self.bar.try_write64(bus | 1, GGTT_PTES + (first_page + written) * 8)?;
                bus += PAGE as u64;
                rem = rem.saturating_sub(PAGE as u64);
                written += 1;
            }
        }
        self.wr(GFX_FLSH_CNTL, 1);
        let _ = self.rd(GFX_FLSH_CNTL);
        Ok(())
    }

    fn clear_scanout_ggtt(&self) {
        for &slot in &SCANOUT_SLOTS {
            let first = (slot >> 12) as usize;
            let pages = SCANOUT_SLOT_BYTES / PAGE;
            for i in 0..pages {
                let _ = self.bar.try_write64(0, GGTT_PTES + (first + i) * 8);
            }
        }
        self.wr(GFX_FLSH_CNTL, 1);
        let _ = self.rd(GFX_FLSH_CNTL);
    }

    fn program_plane(&mut self, lp: &LastPlane) -> Result {
        let slot_idx = self.next_slot & 1;
        let ggtt = SCANOUT_SLOTS[slot_idx];
        self.map_scanout_ggtt(&lp.bo, ggtt)?;
        self.next_slot ^= 1;

        // When legacy ADDFB/ADDFB2 omits explicit format modifiers (modifier == 0),
        // honor the BO's GEM tiling mode set via `DRM_I915_GEM_SET_TILING`.
        let effective_mod = if lp.modifier != 0 {
            lp.modifier
        } else {
            match lp.bo.tiling() {
                1 => MOD_INTEL_X_TILED,
                2 => MOD_INTEL_Y_TILED,
                _ => 0,
            }
        };
        let (tile_bits, stride_unit) = match effective_mod {
            MOD_INTEL_X_TILED => (1u32 << 10, 512u32),
            MOD_INTEL_Y_TILED => ((4u32 << 10) | (1u32 << 13), 128u32),
            _ => (0u32, 64u32),
        };
        let stride_units = lp.pitch.div_ceil(stride_unit).max(1);
        let w = lp.width.min(self.fallback.hdisplay as u32).max(1);
        let h = lp.height.min(self.fallback.vdisplay as u32).max(1);

        // XRGB8888 (format 4 in bits 27:24), plane enabled (bit 31).
        let ctl = (1u32 << 31) | (4u32 << 24) | tile_bits;
        self.wr(PLANE_STRIDE_1_A, stride_units);
        self.wr(PLANE_POS_1_A, 0);
        self.wr(PLANE_SIZE_1_A, ((h - 1) << 16) | (w - 1));
        self.wr(PLANE_OFFSET_1_A, (lp.src_y << 16) | lp.src_x);
        self.wr(PLANE_CTL_1_A, ctl);
        // Writing PLANE_SURF arms the atomic double-buffered plane flip on next vblank.
        self.wr(PLANE_SURF_1_A, ggtt);

        self.prev_bo = self.active_bo.replace(lp.bo.clone());
        Ok(())
    }
}

/// IRQ-safe MMIO handle for `enable_vblank`, `disable_vblank`, and
/// `vblank_counter`, which DRM core invokes under `event_lock` / `vblank_time_lock`
/// spinlocks and from hard-IRQ (`drm_crtc_handle_vblank`).
struct IrqBar {
    bar: Option<Arc<Bar0<'static>>>,
    pipe_enabled: bool,
    vblank_enabled: bool,
}

impl IrqBar {
    fn arm_vblank_hw(&self) {
        if let Some(bar) = &self.bar {
            let _ = bar.try_write32(GEN8_PIPE_VBLANK, GEN8_DE_PIPE_IIR_A);
            let ier = bar.try_read32(GEN8_DE_PIPE_IER_A).unwrap_or(0) | GEN8_PIPE_VBLANK;
            let _ = bar.try_write32(ier, GEN8_DE_PIPE_IER_A);
            let imr = bar.try_read32(GEN8_DE_PIPE_IMR_A).unwrap_or(0) & !GEN8_PIPE_VBLANK;
            let _ = bar.try_write32(imr, GEN8_DE_PIPE_IMR_A);
            let _ = bar.try_write32(GEN11_DISPLAY_IRQ_ENABLE, GEN11_DISPLAY_INT_CTL);
        }
    }

    fn disable_vblank_hw(&self) {
        if let Some(bar) = &self.bar {
            let imr = bar.try_read32(GEN8_DE_PIPE_IMR_A).unwrap_or(0) | GEN8_PIPE_VBLANK;
            let _ = bar.try_write32(imr, GEN8_DE_PIPE_IMR_A);
            let _ = bar.try_write32(GEN8_PIPE_VBLANK, GEN8_DE_PIPE_IIR_A);
        }
    }
}

/// Thread-safe, `'static` bridge passed to `kernel::drm::kms::SinglePipeKms`.
/// Detached cleanly in `VdecPciDriver::unbind` before `'bound` ends.
pub(crate) struct DisplayBridge {
    inner: Arc<Mutex<Option<DisplayInner>>>,
    irq: Arc<SpinLockIrq<IrqBar>>,
}

impl DisplayBridge {
    /// Creates a new Tiger Lake eDP-1 display controller bound to `pdev` and `bar`.
    ///
    /// # Safety
    /// Caller MUST call [`DisplayBridge::detach`] before `'bound` ends (i.e.
    /// inside `unbind` / `Drop` of `VdecData` before `bar` or `pdev` goes away).
    pub(crate) unsafe fn new<'bound>(
        pdev: &'bound pci::Device<Bound>,
        bar: Arc<Bar0<'bound>>,
    ) -> Result<Self> {
        // SAFETY: `DisplayBridge::detach` drops `DisplayInner` and clears
        // `self.irq` under their locks before `'bound` ends.
        let bar_static: Arc<Bar0<'static>> = unsafe { core::mem::transmute(bar) };
        let irq_bar = bar_static.clone();
        let mut inner = DisplayInner {
            bar: bar_static,
            pdev: pdev as *const pci::Device<Bound>,
            fallback: ModeTiming {
                clock_khz: 152_840,
                hdisplay: 1920,
                hsync_start: 1968,
                hsync_end: 2000,
                htotal: 2250,
                vdisplay: 1080,
                vsync_start: 1083,
                vsync_end: 1089,
                vtotal: 1132,
                width_mm: 293,
                height_mm: 165,
            },
            pwm_freq: 91_428,
            pwm_duty: 45_714,
            next_slot: 0,
            active_bo: None,
            prev_bo: None,
            last_plane: None,
            pipe_enabled: false,
            cached_edid: None,
        };
        inner.detect_initial_mode();
        let initially_enabled = inner.pipe_enabled;
        let inner = Arc::pin_init(new_mutex!(Some(inner)), GFP_KERNEL)?;
        let irq = Arc::pin_init(
            new_spinlock_irq!(IrqBar {
                bar: Some(irq_bar),
                pipe_enabled: initially_enabled,
                vblank_enabled: false,
            }),
            GFP_KERNEL,
        )?;
        Ok(Self { inner, irq })
    }

    /// Cleanly suspends display output before S0ix/S3 sleep (keeps `last_plane`
    /// so [`resume`] can immediately restore the screen).
    pub(crate) fn suspend(&self) {
        {
            let mut irq = self.irq.lock();
            irq.pipe_enabled = false;
            irq.disable_vblank_hw();
        }
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            if d.pipe_enabled {
                d.disable_pipe();
            }
        }
    }

    /// Restores eDP-1 output and active scanout plane after S0ix/S3 resume.
    pub(crate) fn resume(&self) {
        let mut restored = false;
        {
            let mut guard = self.inner.lock();
            if let Some(d) = (&mut *guard).as_mut() {
                let mode = d.fallback;
                if let Some(lp) = d.last_plane.clone() {
                    d.enable_pipe(&mode);
                    let _ = d.program_plane(&lp);
                    restored = true;
                }
            }
        }
        if restored {
            let mut irq = self.irq.lock();
            irq.pipe_enabled = true;
            if irq.vblank_enabled {
                irq.arm_vblank_hw();
            }
        }
    }

    /// Disables Plane 1A, clears scanout GGTT slots, drops all held BO refs,
    /// and detaches BAR0 / PCI device references before `'bound` ends.
    pub(crate) fn detach(&self) {
        {
            let mut irq = self.irq.lock();
            irq.pipe_enabled = false;
            irq.vblank_enabled = false;
            irq.disable_vblank_hw();
            irq.bar = None;
        }
        let mut guard = self.inner.lock();
        if let Some(mut d) = guard.take() {
            d.wr(PLANE_CTL_1_A, 0);
            d.wr(PLANE_SURF_1_A, 0);
            fsleep(Delta::from_millis(20));
            d.clear_scanout_ggtt();
            d.active_bo = None;
            d.prev_bo = None;
            d.last_plane = None;
        }
    }
}

impl DisplayCallbacks for DisplayBridge {
    type Object = Bo;

    fn read_edid(&self, out: &mut [u8; 128]) -> bool {
        let mut guard = self.inner.lock();
        match (&mut *guard).as_mut() {
            Some(d) => d.read_edid_aux(out),
            None => false,
        }
    }

    fn fallback_mode(&self) -> ModeTiming {
        let guard = self.inner.lock();
        match (&*guard).as_ref() {
            Some(d) => d.fallback,
            None => ModeTiming {
                clock_khz: 152_840,
                hdisplay: 1920,
                hsync_start: 1968,
                hsync_end: 2000,
                htotal: 2250,
                vdisplay: 1080,
                vsync_start: 1083,
                vsync_end: 1089,
                vtotal: 1132,
                width_mm: 293,
                height_mm: 165,
            },
        }
    }

    fn enable_pipe(&self, mode: &ModeTiming) {
        {
            let mut guard = self.inner.lock();
            if let Some(d) = (&mut *guard).as_mut() {
                d.enable_pipe(mode);
            }
        }
        let mut irq = self.irq.lock();
        irq.pipe_enabled = true;
        if irq.vblank_enabled {
            irq.arm_vblank_hw();
        }
    }

    fn disable_pipe(&self) {
        {
            let mut irq = self.irq.lock();
            irq.pipe_enabled = false;
            irq.disable_vblank_hw();
        }
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            d.disable_pipe();
        }
    }

    fn update_plane(&self, plane: Option<ScanoutPlane<'_, Bo>>) {
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        match plane {
            Some(p) => {
                let lp = LastPlane {
                    bo: ARef::from(p.obj),
                    width: p.width,
                    height: p.height,
                    pitch: p.pitch,
                    modifier: p.modifier,
                    src_x: p.src_x,
                    src_y: p.src_y,
                };
                if d.program_plane(&lp).is_ok() {
                    d.last_plane = Some(lp);
                }
            }
            None => {
                d.wr(PLANE_CTL_1_A, 0);
                d.wr(PLANE_SURF_1_A, 0);
                d.active_bo = None;
                d.last_plane = None;
            }
        }
    }

    fn enable_vblank(&self) -> Result {
        let mut irq = self.irq.lock();
        irq.vblank_enabled = true;
        if irq.pipe_enabled {
            irq.arm_vblank_hw();
        }
        Ok(())
    }

    fn disable_vblank(&self) {
        let mut irq = self.irq.lock();
        irq.vblank_enabled = false;
        irq.disable_vblank_hw();
    }

    fn vblank_counter(&self) -> u32 {
        let irq = self.irq.lock();
        match &irq.bar {
            Some(bar) => bar.try_read32(PIPE_FRMCOUNT_A).unwrap_or(0),
            None => 0,
        }
    }

    fn get_backlight(&self) -> (u32, u32) {
        let guard = self.inner.lock();
        match (&*guard).as_ref() {
            Some(d) => (d.pwm_duty, d.pwm_freq),
            None => (0, 0),
        }
    }

    fn set_backlight(&self, value: u32) {
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            d.pwm_duty = value.min(d.pwm_freq);
            if d.pipe_enabled {
                d.wr(BXT_BLC_PWM_DUTY1, d.pwm_duty);
            }
        }
    }
}

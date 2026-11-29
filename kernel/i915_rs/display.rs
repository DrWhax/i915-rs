// SPDX-License-Identifier: MIT

//! Pure-Rust Intel Gen12 (Tiger Lake) multi-pipe display driver:
//! - Pipe 0 (Pipe A / DDI A / DPLL0 / DBUF Slice 0): `eDP-1` internal panel
//!   - Live DP AUX CH A 128-byte EDID + DPCD link training (2.7 Gbps HBR x 2)
//!   - Zero-flicker boot mode inheritance & PCH PWM backlight
//! - Pipe 1 (Pipe B / DDI B / DPLL1 / DBUF Slice 1): `HDMI-A-1` external output
//!   - Live PCH GMBUS I2C 128/256-byte EDID reader (including CEA-861 block)
//!   - General Combo PHY WRPLL / DPLL1 clock synthesizer (incl. TGL WA #22010492432)
//!   - Live PCH HPD detection & hotplug interrupts (`SHOTPLUG_CTL_DDI` / `SDEISR`)
//! - Pipe 2 (Pipe C / DDI TC1-TC2 / Dekel PHY / DKL PLL / DBUF Slice 1): `DP-1` USB-C DP Alt-Mode
//!   - PCODE TC-cold unblock + dynamic CDCLK 307.2 MHz scaling for 4K@60 (533 MHz)
//!   - FIA lane/ownership handshake (`DFLEXDPPMS`, `DFLEXDPCSSS`, `DFLEXDPSP`, `DFLEXDPMLE1`)
//!   - Dekel PHY `HIP_INDEX_REG0` banked PLL (RBR/HBR/HBR2/HBR3), DP mode, & vswing tables
//!   - Live TC DP AUX 256-byte EDID + dynamic DPCD link training (TP1/TP2/TPS3) & TC HPD IRQs
//! - Per-pipe ping-pong GGTT scanout (Linear, X-tiled, Y-tiled, legacy `SET_TILING`)
//! - Lockless-from-Mutex `SpinLockIrq` hardware vblank IRQs for all 3 pipes
//! - Full bare-metal S0ix/S3 suspend & resume restoration

use kernel::{
    device::{
        Bound,
        Device, //
    },
    drm::{
        gem::BaseObject,
        kms::{
            CursorPlane,
            DisplayCallbacks,
            ModeTiming,
            ScanoutPlane,
            FORMAT_ARGB8888,
            FORMAT_NV12,
            FORMAT_P010,
            FORMAT_XRGB2101010,
            FORMAT_YUYV,
            MODE_FLAG_PHSYNC,
            MODE_FLAG_PVSYNC,
            MOD_INTEL_X_TILED,
            MOD_INTEL_Y_TILED,
            MOD_INTEL_Y_TILED_GEN12_RC_CCS,
            NUM_PIPES, //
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
    dmc::{
        Dmc,
        TGL_DMC_DEBUG_DC5_COUNT,
        TGL_DMC_DEBUG_DC6_COUNT, //
    },
    engine::Bar0,
    gem::Bo,
    regs::{
        GFX_FLSH_CNTL,
        GGTT_PTES,
        PAGE, //
    }, //
};

// Display GGTT reservation (960 MiB at low GGTT, well below GT `GGTT_BASE = 0x8000_0000`):
//   [0x0000_0000 .. 0x0100_0000) : 16 MiB preserved for UEFI GOP until first KMS flip
//   [0x0100_0000 .. 0x0900_0000) : Pipe A (eDP-1) primary ping-pong slots (2 x 64 MiB)
//   [0x0900_0000 .. 0x1100_0000) : Pipe B (HDMI-A-1) primary ping-pong slots (2 x 64 MiB)
//   [0x1100_0000 .. 0x1900_0000) : Pipe C (DP-1 USB-C TC1) primary ping-pong slots (2 x 64 MiB)
//   [0x1900_0000 .. 0x2100_0000) : Pipe D (DP-2 USB-C TC2) primary ping-pong slots (2 x 64 MiB)
//   [0x2100_0000 .. 0x2140_0000) : Cursor ping-pong slots (4 pipes x 2 x 512 KiB)
//   [0x2140_0000 .. 0x3940_0000) : Overlay plane ping-pong slots (4 pipes x 2 x 48 MiB)
//   [0x3940_0000 .. 0x3c00_0000) : FBC compressed framebuffer (44 MiB)
pub(crate) const DISPLAY_GGTT_END_PAGE: usize = 0x3c00_0000 >> 12;
const SCANOUT_SLOTS: [[u32; 2]; NUM_PIPES] = [
    [0x0100_0000, 0x0500_0000],
    [0x0900_0000, 0x0d00_0000],
    [0x1100_0000, 0x1500_0000],
    [0x1900_0000, 0x1d00_0000],
];
const SCANOUT_SLOT_BYTES: usize = 64 << 20;
// Hardware cursor ping-pong slots inside `[0x2100_0000 .. 0x2140_0000)` (512 KiB each, fits 256x256x4).
const CURSOR_SLOTS: [[u32; 2]; NUM_PIPES] = [
    [0x2100_0000, 0x2108_0000],
    [0x2110_0000, 0x2118_0000],
    [0x2120_0000, 0x2128_0000],
    [0x2130_0000, 0x2138_0000],
];
const CURSOR_SLOT_BYTES: usize = 512 << 10;
// Hardware overlay plane ping-pong slots inside `[0x2140_0000 .. 0x3940_0000)` (48 MiB each).
const OVERLAY_SLOTS: [[u32; 2]; NUM_PIPES] = [
    [0x2140_0000, 0x2440_0000],
    [0x2740_0000, 0x2a40_0000],
    [0x2d40_0000, 0x3040_0000],
    [0x3340_0000, 0x3640_0000],
];
const OVERLAY_SLOT_BYTES: usize = 48 << 20;

// Power wells, DBUF slices, MBUS/IPC, DC state, CDCLK, PCODE mailbox, & clocks.
const DISP_ARB_CTL2: usize = 0x45004;
const DISP_IPC_ENABLE: u32 = 1 << 3;
const DBUF_CTL_S0: usize = 0x45008;
const DBUF_CTL_S1: usize = 0x44fe8;
const DBUF_TRACKER_STATE_SERVICE_MASK: u32 = 0x1f << 19;
const DBUF_TRACKER_STATE_SERVICE_8: u32 = 8 << 19;
const MBUS_ABOX0_CTL: usize = 0x45038;
const MBUS_ABOX1_CTL: usize = 0x45048;
const MBUS_ABOX2_CTL: usize = 0x4504c;
const MBUS_ABOX_CTL_MASK: u32 = (0x3 << 20) | (0xf << 16) | (0x1f << 8) | 0x1f;
const MBUS_ABOX_CTL_TGL: u32 = (1 << 20) | (1 << 16) | (16 << 8) | 16;
const DC_STATE_EN: usize = 0x45504;
const DC_STATE_DISABLE: u32 = 0;
const DC_STATE_EN_UPTO_DC5: u32 = 1;
const DC_STATE_EN_UPTO_DC6: u32 = 2;
const DC_STATE_MASK_TGL: u32 = 0x0b; // DC3CO/DC5/DC6 (bits 1:0) | DC9 (bit 3)
const DC_STATE_RO_MASK_TGL: u32 = 1 << 29; // DC_STATE_DC3CO_STATUS
const UTIL_PIN_CTL: usize = 0x48400;
const PWR_WELL_CTL1: usize = 0x45400;
const PWR_WELL_CTL2: usize = 0x45404;
const ICL_PWR_WELL_CTL_AUX1: usize = 0x45440;
const ICL_PWR_WELL_CTL_AUX2: usize = 0x45444;
const ICL_PWR_WELL_CTL_DDI1: usize = 0x45450;
const ICL_PWR_WELL_CTL_DDI2: usize = 0x45454;
const PW1_REQ: u32 = 0x002;
const PW1_STATE: u32 = 0x001;
const PW2_REQ: u32 = 0x008;
const PW2_STATE: u32 = 0x004;
const PW3_REQ: u32 = 0x020;
const PW3_STATE: u32 = 0x010;
const PW4_REQ: u32 = 0x080;
const PW4_STATE: u32 = 0x040;
const PW5_REQ: u32 = 0x200;
const PW5_STATE: u32 = 0x100;
const CDCLK_CTL: usize = 0x46000;
const CDCLK_PLL_ENABLE: usize = 0x46070;
const DPLL0_ENABLE: usize = 0x46010;
const DPLL1_ENABLE: usize = 0x46014;
const TBT_PLL_ENABLE: usize = 0x46020;
const MG_PLL1_ENABLE: usize = 0x46030;
const DDI_CLK_SEL_TC1: usize = 0x4610c;
const DDI_CLK_SEL_TBT_162: u32 = 0xc << 28;
const DDI_CLK_SEL_TBT_270: u32 = 0xd << 28;
const DDI_CLK_SEL_TBT_540: u32 = 0xe << 28;
const DDI_CLK_SEL_TBT_810: u32 = 0xf << 28;
const TRANS_CLK_SEL_A: usize = 0x46140;
const TRANS_CLK_SEL_B: usize = 0x46144;
const DPCLKA_CFGCR0: usize = 0x164280;
const TGL_DPLL0_CFGCR0: usize = 0x164284;
const TGL_DPLL0_CFGCR1: usize = 0x164288;
const TGL_DPLL1_CFGCR0: usize = 0x16428c;
const TGL_DPLL1_CFGCR1: usize = 0x164290;
const GEN6_PCODE_MAILBOX: usize = 0x138124;
const GEN6_PCODE_DATA: usize = 0x138128;
const GEN6_PCODE_DATA1: usize = 0x13812c;
const GEN9_PCODE_READ_MEM_LATENCY: u32 = 0x6;
const SKL_PCODE_CDCLK_CONTROL: u32 = 0x7;
const GEN12_PCODE_READ_SAGV_BLOCK_TIME_US: u32 = 0x23;
const TGL_PCODE_TCCOLD: u32 = 0x26;

// Display, DE HPD (TC), & PCH hotplug interrupts.
pub(crate) const GEN11_DISPLAY_INT_CTL: usize = 0x44200;
pub(crate) const GEN11_DISPLAY_IRQ_ENABLE: u32 = 1 << 31;
pub(crate) const GEN11_DE_PCH_IRQ: u32 = 1 << 23;
pub(crate) const GEN11_DE_HPD_IRQ: u32 = 1 << 21;
pub(crate) const GEN11_DE_PIPE_D_IRQ: u32 = 1 << 19;
pub(crate) const GEN11_DE_PIPE_C_IRQ: u32 = 1 << 18;
pub(crate) const GEN11_DE_PIPE_B_IRQ: u32 = 1 << 17;
pub(crate) const GEN11_DE_PIPE_A_IRQ: u32 = 1 << 16;
pub(crate) const GEN8_DE_PIPE_IMR_BASE: usize = 0x44404;
pub(crate) const GEN8_DE_PIPE_IIR_BASE: usize = 0x44408;
pub(crate) const GEN8_DE_PIPE_IER_BASE: usize = 0x4440c;
pub(crate) const GEN8_PIPE_VBLANK: u32 = 1 << 0;
pub(crate) const GEN8_PIPE_FIFO_UNDERRUN: u32 = 1 << 31;
pub(crate) const GEN11_DE_HPD_ISR: usize = 0x44470;
pub(crate) const GEN11_DE_HPD_IMR: usize = 0x44474;
pub(crate) const GEN11_DE_HPD_IIR: usize = 0x44478;
pub(crate) const GEN11_DE_HPD_IER: usize = 0x4447c;
pub(crate) const TC_HOTPLUG_CTL: usize = 0x44038;
pub(crate) const GEN11_TC_HPD_MASK: u32 = 0x3f << 16;
pub(crate) const SDEISR: usize = 0xc4000;
pub(crate) const SDEIMR: usize = 0xc4004;
pub(crate) const SDEIIR: usize = 0xc4008;
pub(crate) const SDEIER: usize = 0xc400c;
pub(crate) const SHOTPLUG_CTL_DDI: usize = 0xc4030;
pub(crate) const SHOTPLUG_CTL_TC: usize = 0xc4034;
pub(crate) const SDE_DDI_B_HPD: u32 = 1 << 17;
pub(crate) const SDE_TC_HPD_MASK: u32 = 0x3f << 24;

// Tiger Lake FIA1 (TC1 = index 0, TC2 = index 1) & Dekel PHY (TC1 = 0x168000, TC2 = 0x169000).
const FIA1_DFLEXDPPMS: usize = 0x163890;
const FIA1_DFLEXDPCSSS: usize = 0x163894;
const FIA1_DFLEXDPSP: usize = 0x1638a0;
const FIA1_DFLEXDPMLE1: usize = 0x1638c0;
const HIP_INDEX_REG0: usize = 0x1010a0;
const DKL_PHY1_BASE: usize = 0x168000;
const DKL_DP_MODE_LN0: usize = 0x00a0;
const DKL_DP_MODE_LN1: usize = 0x10a0;
const DKL_TX_DPCNTL0_LN0: usize = 0x02c0;
const DKL_TX_DPCNTL1_LN0: usize = 0x02c4;
const DKL_TX_DPCNTL2_LN0: usize = 0x02c8;
const DKL_TX_PMD_LANE_SUS_LN0: usize = 0x0d00;
const DKL_CLKTOP2_HSCLKCTL: usize = 0x20d4;
const DKL_CLKTOP2_CORECLKCTL1: usize = 0x20d8;
const DKL_REFCLKIN_CTL: usize = 0x212c;
const DKL_PLL_DIV0: usize = 0x2200;
const DKL_PLL_DIV1: usize = 0x2204;
const DKL_PLL_SSC: usize = 0x2210;
const DKL_PLL_BIAS: usize = 0x2214;
const DKL_PLL_TDC_COLDST_BIAS: usize = 0x2218;
const DDI_BUF_CTL_TC1: usize = 0x64300;
const DP_AUX_CTL_TC1: usize = 0x64310;

// PCH GMBUS (I2C for HDMI EDID / SCDC).
const GMBUS0: usize = 0xc5100;
const GMBUS1: usize = 0xc5104;
const GMBUS2: usize = 0xc5108;
const GMBUS3: usize = 0xc510c;
const GMBUS5: usize = 0xc5120;
const GMBUS_PIN_DDI_B: u32 = 2;
const GMBUS_SW_CLR_INT: u32 = 1 << 31;
const GMBUS_SW_RDY: u32 = 1 << 30;
const GMBUS_CYCLE_WAIT: u32 = 1 << 25;
const GMBUS_CYCLE_INDEX: u32 = 2 << 25;
const GMBUS_CYCLE_STOP: u32 = 4 << 25;
const GMBUS_INUSE: u32 = 1 << 15;
const GMBUS_HW_WAIT_PHASE: u32 = 1 << 14;
const GMBUS_HW_RDY: u32 = 1 << 11;
const GMBUS_SATOER: u32 = 1 << 10;
const GMBUS_ACTIVE: u32 = 1 << 9;

// Combo PHY A (0x162000) & Combo PHY B (0x6c000), plus DDI A/B.
const PORT_CL_DW10_A: usize = 0x162028;
const PORT_TX_DW2_GRP_A: usize = 0x162688;
const PORT_TX_DW4_GRP_A: usize = 0x162690;
const PORT_TX_DW5_GRP_A: usize = 0x162694;
const PORT_TX_DW7_GRP_A: usize = 0x16269c;
const PORT_TX_DW8_GRP_A: usize = 0x1626a0;
const PORT_CL_DW10_B: usize = 0x6c028;
const PORT_TX_DW2_GRP_B: usize = 0x6c688;
const PORT_TX_DW4_GRP_B: usize = 0x6c690;
const PORT_TX_DW5_GRP_B: usize = 0x6c694;
const PORT_TX_DW7_GRP_B: usize = 0x6c69c;
const PORT_TX_DW8_GRP_B: usize = 0x6c6a0;
const DDI_BUF_CTL_A: usize = 0x64000;
const DDI_BUF_CTL_B: usize = 0x64100;
const DPA_AUX_CH_CTL: usize = 0x64010;

// Per-pipe Transcoder / Pipe / Plane register offsets (Pipe B = Pipe A + 0x1000).
const fn pipe_reg(base_a: usize, pipe: usize) -> usize {
    base_a + pipe * 0x1000
}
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
// Hardware Degamma LUT, 3x3 Pipe CSC (CTM), & Gamma LUT registers on Gen12.
const LGC_PALETTE_A: usize = 0x4a000;
const GAMMA_MODE_A: usize = 0x4a480;
const PRE_CSC_GAMC_INDEX_A: usize = 0x4a484;
const PRE_CSC_GAMC_DATA_A: usize = 0x4a488;
const PRE_CSC_GAMC_AUTO_INCREMENT: u32 = 1 << 10;
const PRE_CSC_GAMMA_ENABLE: u32 = 1 << 31;
const POST_CSC_GAMMA_ENABLE: u32 = 1 << 30;
// 3x3 Pipe Color Transformation Matrix (stride 0x100 per pipe).
const PIPE_CSC_COEFF_RY_GY_A: usize = 0x49010;
const PIPE_CSC_COEFF_BY_A: usize = 0x49014;
const PIPE_CSC_COEFF_RU_GU_A: usize = 0x49018;
const PIPE_CSC_COEFF_BU_A: usize = 0x4901c;
const PIPE_CSC_COEFF_RV_GV_A: usize = 0x49020;
const PIPE_CSC_COEFF_BV_A: usize = 0x49024;
const PIPE_CSC_MODE_A: usize = 0x49028;
const PIPE_CSC_PREOFF_HI_A: usize = 0x49030;
const PIPE_CSC_PREOFF_ME_A: usize = 0x49034;
const PIPE_CSC_PREOFF_LO_A: usize = 0x49038;
const PIPE_CSC_POSTOFF_HI_A: usize = 0x49040;
const PIPE_CSC_POSTOFF_ME_A: usize = 0x49044;
const PIPE_CSC_POSTOFF_LO_A: usize = 0x49048;
const ICL_CSC_ENABLE: u32 = 1 << 31;
// Video DIP (HDMI AVI, VDSC PPS SDP, & CTA-861.3 HDR DRM InfoFrame; stride 0x1000 per pipe).
const HSW_VIDEO_DIP_CTL_A: usize = 0x60200;
const HSW_VIDEO_DIP_CTL_B: usize = 0x61200;
const HSW_VIDEO_DIP_AVI_DATA_B: usize = 0x61220;
const ICL_VIDEO_DIP_PPS_DATA_A: usize = 0x60350;
const GLK_VIDEO_DIP_DRM_DATA_A: usize = 0x60440;
const VIDEO_DIP_ENABLE_AVI_HSW: u32 = 1 << 12;
const VIDEO_DIP_ENABLE_VSC_HSW: u32 = 1 << 20;
const VIDEO_DIP_ENABLE_PPS_ICL: u32 = 1 << 24;
const VIDEO_DIP_ENABLE_DRM_GLK: u32 = 1 << 28;
// Frame Buffer Compression (Pipe A / eDP-1, stolen memory CFB).
const GUC_WOPCM_SIZE: usize = 0xc050;
const ILK_DPFC_CB_BASE_A: usize = 0x43200;
const ILK_DPFC_CONTROL_A: usize = 0x43208;
const ILK_DPFC_CHICKEN_A: usize = 0x43224;
const GLK_FBC_STRIDE_A: usize = 0x43228;
const DPFC_CTL_EN: u32 = 1 << 31;
const DPFC_NUKE_ON_ANY_MODIFICATION: u32 = 1 << 23;
const DPFC_CHICKEN_COMP_DUMMY_PIXEL: u32 = 1 << 14;
const FBC_CFB_STOLEN_OFFSET: u32 = 0x0100_0000;
const FBC_CFB_MAX_BYTES: u64 = 16 << 20;
// eDP Panel Self Refresh (PSR1 on Transcoder A / eDP-1).
const EDP_PSR_CTL_A: usize = 0x60800;
const EDP_PSR_STATUS_A: usize = 0x60840;
const EDP_PSR_DEBUG_A: usize = 0x60860;
const EDP_PSR_ENABLE: u32 = 1 << 31;
const EDP_PSR_STATUS_STATE_MASK: u32 = 0x7 << 29;
const EDP_PSR_DEBUG_MASK_TGL: u32 = (1 << 28) | (1 << 27) | (1 << 26) | (1 << 25);
// VESA Display Stream Compression (VDSC on Pipes B/C/D; stride 0x200 from Pipe B).
const ICL_PIPE_DSS_CTL1_PB: usize = 0x78200;
const ICL_PIPE_DSS_CTL2_PB: usize = 0x78204;
const ICL_DSC0_RC_RANGE_PARAM_0_PB: usize = 0x78208;
const ICL_DSC1_RC_RANGE_PARAM_0_PB: usize = 0x78308;
const ICL_DSC0_RC_BUF_THRESH_0_PB: usize = 0x78254;
const ICL_DSC1_RC_BUF_THRESH_0_PB: usize = 0x78354;
const ICL_DSC0_PPS_0_PB: usize = 0x78270;
const ICL_DSC1_PPS_0_PB: usize = 0x78370;
const DSS_JOINER_ENABLE: u32 = 1 << 30;
const DSS_VDSC0_ENABLE: u32 = 1 << 31;
const DSS_VDSC1_ENABLE: u32 = 1 << 15;
const DP_TP_FEC_ENABLE: u32 = 1 << 30;
// Variable Refresh Rate (VRR / Adaptive Sync; stride 0x1000 per pipe).
const TRANS_VRR_CTL_A: usize = 0x60420;
const TRANS_VRR_VMAX_A: usize = 0x60424;
const TRANS_VRR_VMIN_A: usize = 0x60434;
const TRANS_VRR_FLIPLINE_A: usize = 0x60438;
const TRANS_PUSH_A: usize = 0x60a70;
const VRR_CTL_VRR_ENABLE: u32 = 1 << 31;
const VRR_CTL_IGN_MAX_SHIFT: u32 = 1 << 30;
const VRR_CTL_FLIP_LINE_EN: u32 = 1 << 29;
const VRR_CTL_PIPELINE_FULL_OVERRIDE: u32 = 1 << 0;
const TRANS_PUSH_EN: u32 = 1 << 31;
const TRANS_PUSH_SEND: u32 = 1 << 30;

// Gen12 Display Audio registers (per-transcoder stride 0x100 from 0x65000).
const HSW_AUD_CONFIG_A: usize = 0x65000;
const HSW_AUD_M_CTS_ENABLE_A: usize = 0x65028;
const HSW_AUD_PIN_ELD_CP_VLD: usize = 0x650c0;
const AUD_FREQ_CNTRL: usize = 0x65900;
const AUD_CONFIG_BE: usize = 0x65ef0;
const HSW_AUD_CHICKENBIT: usize = 0x65f10;
const AUD_PIN_BUF_CTL: usize = 0x48414;
const AUD_PIN_BUF_ENABLE: u32 = 1 << 31;
const SKL_AUD_CODEC_WAKE_SIGNAL: u32 = 1 << 15;
const AUD_FREQ_GEN12: u32 = (2 << 14) | (1 << 4);
const AUD_FREQ_TGL_BROKEN: u32 = (2 << 14) | (2 << 11) | (1 << 4);
const AUD_CONFIG_N_VALUE_INDEX: u32 = 1 << 29;
const AUD_CONFIG_N_PROG_ENABLE: u32 = 1 << 28;
const AUD_CONFIG_UPPER_N_MASK: u32 = 0xff << 20;
const AUD_CONFIG_LOWER_N_MASK: u32 = 0xfff << 4;
const AUD_CONFIG_PIXEL_CLOCK_HDMI_MASK: u32 = 0xf << 16;
const AUD_M_CTS_M_VALUE_INDEX: u32 = 1 << 21;
const AUD_M_CTS_M_PROG_ENABLE: u32 = 1 << 20;

// Hardware Cursor plane (Pipe A = 0x70080.., Pipe B = 0x71080.., Pipe C = 0x72080..).
const CUR_CTL_A: usize = 0x70080;
const CUR_BASE_A: usize = 0x70084;
const CUR_POS_A: usize = 0x70088;
const CUR_WM_A_0: usize = 0x70140;
const CUR_WM_TRANS_A: usize = 0x70168;
const CUR_BUF_CFG_A: usize = 0x7017c;
const MCURSOR_PIPE_GAMMA_ENABLE: u32 = 1 << 26;
const MCURSOR_MODE_64_ARGB_AX: u32 = 0x27;
const MCURSOR_MODE_128_ARGB_AX: u32 = 0x22;
const MCURSOR_MODE_256_ARGB_AX: u32 = 0x23;

// Primary Plane 1 (Pipe A = 0x70180.., Pipe B = 0x71180..).
const PLANE_CTL_1_A: usize = 0x70180;
const PLANE_STRIDE_1_A: usize = 0x70188;
const PLANE_POS_1_A: usize = 0x7018c;
const PLANE_SIZE_1_A: usize = 0x70190;
const PLANE_SURF_1_A: usize = 0x7019c;
const PLANE_OFFSET_1_A: usize = 0x701a4;
const PLANE_AUX_DIST_1_A: usize = 0x701c0;
const PLANE_AUX_OFFSET_1_A: usize = 0x701c4;
const PLANE_COLOR_CTL_1_A: usize = 0x701cc;
const PLANE_WM_1_A_0: usize = 0x70240;
const PLANE_WM_TRANS_1_A: usize = 0x70268;
const PLANE_BUF_CFG_1_A: usize = 0x7027c;

// Overlay Plane 2 (HDR plane, stride 0x100 from Plane 1 -> 0x70280 + pipe*0x1000)
// and linked Planar Y-Plane 6 (0x70680 + pipe*0x1000 for NV12 / P010).
const PLANE_CTL_2_A: usize = 0x70280;
const PLANE_STRIDE_2_A: usize = 0x70288;
const PLANE_POS_2_A: usize = 0x7028c;
const PLANE_SIZE_2_A: usize = 0x70290;
const PLANE_SURF_2_A: usize = 0x7029c;
const PLANE_OFFSET_2_A: usize = 0x702a4;
const PLANE_AUX_DIST_2_A: usize = 0x702c0;
const PLANE_AUX_OFFSET_2_A: usize = 0x702c4;
const PLANE_CUS_CTL_2_A: usize = 0x702c8;
const PLANE_COLOR_CTL_2_A: usize = 0x702cc;
const PLANE_WM_2_A_0: usize = 0x70340;
const PLANE_WM_TRANS_2_A: usize = 0x70368;
const PLANE_BUF_CFG_2_A: usize = 0x7037c;

const PLANE_CTL_6_A: usize = 0x70680;
const PLANE_STRIDE_6_A: usize = 0x70688;
const PLANE_POS_6_A: usize = 0x7068c;
const PLANE_SIZE_6_A: usize = 0x70690;
const PLANE_SURF_6_A: usize = 0x7069c;
const PLANE_OFFSET_6_A: usize = 0x706a4;
const PLANE_COLOR_CTL_6_A: usize = 0x706cc;
const PLANE_WM_6_A_0: usize = 0x70740;
const PLANE_WM_TRANS_6_A: usize = 0x70768;
const PLANE_BUF_CFG_6_A: usize = 0x7077c;

const PLANE_CTL_YUV420_Y_PLANE: u32 = 1 << 19;
const PLANE_CTL_RENDER_DECOMPRESSION_ENABLE: u32 = 1 << 15;
const PLANE_CTL_CLEAR_COLOR_DISABLE: u32 = 1 << 13;
const PLANE_CTL_ASYNC_FLIP: u32 = 1 << 9;
const PLANE_CUS_ENABLE: u32 = 1 << 31;
const PLANE_CUS_Y_PLANE_6_ICL: u32 = 0 << 30;
const PLANE_CUS_VPHASE_SIGN_NEGATIVE: u32 = 1 << 15;
const PLANE_CUS_VPHASE_0_25: u32 = 1 << 12;
const PLANE_COLOR_YUV_RANGE_CORRECTION_DISABLE: u32 = 1 << 28;
const PLANE_COLOR_CSC_YUV601_TO_RGB: u32 = 1 << 17;
const PLANE_COLOR_CSC_YUV709_TO_RGB: u32 = 2 << 17;
const PLANE_COLOR_CSC_YUV2020_TO_RGB: u32 = 3 << 17;
const PLANE_COLOR_PLANE_GAMMA_DISABLE: u32 = 1 << 13;
const PLANE_COLOR_ALPHA_DISABLE: u32 = 0 << 4;
const PLANE_COLOR_ALPHA_SW_PREMULTIPLY: u32 = 2 << 4;
const PLANE_COLOR_ALPHA_HW_PREMULTIPLY: u32 = 3 << 4;

// Gen12 Pipe Scaler 1 (stride 0x800 per pipe).
const PS_WIN_POS_1A: usize = 0x68170;
const PS_WIN_SZ_1A: usize = 0x68174;
const PS_CTRL_1A: usize = 0x68180;
const PS_VPHASE_1A: usize = 0x68188;
const PS_HPHASE_1A: usize = 0x6818c;
const PS_SCALER_EN: u32 = 1 << 31;
const PS_BINDING_PLANE_2: u32 = 2 << 25;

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
const DP_TP_PAT3: u32 = 4 << 8;
const DP_TP_PAT4: u32 = 5 << 8;

/// Computed Dekel PHY DP PLL register values for Tiger Lake (38.4 MHz refclk).
struct DklPllVals {
    refclkin_ctl: u32,
    coreclkctl1: u32,
    hsclkctl: u32,
    div0: u32,
    div1: u32,
    ssc: u32,
    bias: u32,
    tdc_coldst_bias: u32,
}

/// Computes Tiger Lake Dekel PHY PLL parameters for DP link rate `rate_khz`
/// (`162_000`, `270_000`, `540_000`, or `810_000` kHz; exact port of Linux `icl_calc_mg_pll_state`).
fn calc_dkl_dp_pll(rate_khz: u32) -> Option<DklPllVals> {
    const REF_KHZ: u64 = 38_400;
    const DCO_KHZ: u64 = 8_100_000;
    const DIV1_VALS: [u32; 4] = [7, 5, 3, 2];

    let mut chosen = None;
    'outer: for &div1 in &DIV1_VALS {
        for div2 in (1u32..=10).rev() {
            if (div1 as u64) * (div2 as u64) * (rate_khz as u64) * 5 == DCO_KHZ {
                chosen = Some((div1, div2));
                break 'outer;
            }
        }
    }
    let (div1, div2) = chosen?;
    let (a_divratio, tlinedrv) = if div2 >= 2 { (10u32, 1u32) } else { (5u32, 0u32) };
    let hsdiv = match div1 {
        2 => 0u32 << 12,
        3 => 1u32 << 12,
        5 => 2u32 << 12,
        7 => 3u32 << 12,
        _ => return None,
    };

    let m1div = 2u64;
    let m2div_int = (DCO_KHZ / (REF_KHZ * m1div)) as u32;
    let m2div_rem = DCO_KHZ % (REF_KHZ * m1div);
    let m2div_frac = ((m2div_rem << 22) / (REF_KHZ * m1div)) as u32;

    // 38.4 MHz refclk parameters.
    let iref_ndiv = 2u32;
    let iref_trim = 28u32;
    let tdc_targetcnt = ((2u64 * 1000 * 100_000 * 10) / (132 * REF_KHZ) + 5) / 10;
    let feedfwgain = if m2div_rem > 0 {
        (m1div * 1_000_000 * 100 / (DCO_KHZ * 3 / 10)) as u32
    } else {
        0
    };
    let (prop_coeff, int_coeff) = (4u32, 8u32);

    Some(DklPllVals {
        refclkin_ctl: 1 << 8,
        coreclkctl1: a_divratio << 8,
        hsclkctl: (tlinedrv << 14) | hsdiv | (div2 << 8),
        div0: (int_coeff << 16) | (prop_coeff << 12) | ((m1div as u32) << 8) | m2div_int,
        div1: (iref_trim << 16) | (tdc_targetcnt as u32),
        ssc: (iref_ndiv << 29) | (4 << 11),
        bias: (if m2div_frac != 0 { 1 << 30 } else { 0 }) | (m2div_frac << 8),
        tdc_coldst_bias: feedfwgain,
    })
}

/// Tiger Lake Dekel PHY DP vswing/pre-emphasis table (`(vswing, preshoot, de_emphasis)`).
const TGL_DKL_DP_HBR_TRANS: [(u32, u32, u32); 10] = [
    (0x7, 0x0, 0x00), // VS 0, PE 0
    (0x5, 0x0, 0x05), // VS 0, PE 1
    (0x2, 0x0, 0x0b), // VS 0, PE 2
    (0x0, 0x0, 0x18), // VS 0, PE 3
    (0x5, 0x0, 0x00), // VS 1, PE 0
    (0x2, 0x0, 0x08), // VS 1, PE 1
    (0x0, 0x0, 0x14), // VS 1, PE 2
    (0x2, 0x0, 0x00), // VS 2, PE 0
    (0x0, 0x0, 0x0b), // VS 2, PE 1
    (0x0, 0x0, 0x00), // VS 3, PE 0
];

const TGL_DKL_DP_HBR2_TRANS: [(u32, u32, u32); 10] = [
    (0x7, 0x0, 0x00),
    (0x5, 0x0, 0x05),
    (0x2, 0x0, 0x0b),
    (0x0, 0x0, 0x19),
    (0x5, 0x0, 0x00),
    (0x2, 0x0, 0x08),
    (0x0, 0x0, 0x14),
    (0x2, 0x0, 0x00),
    (0x0, 0x0, 0x0b),
    (0x0, 0x0, 0x00),
];

fn dp_vs_pe_index(vs: u8, pe: u8) -> usize {
    let vs = vs.min(3);
    let pe = pe.min(3 - vs);
    match vs {
        0 => pe as usize,
        1 => 4 + pe as usize,
        2 => 7 + pe as usize,
        _ => 9,
    }
}

/// Computes Tiger Lake Combo PHY HDMI DPLL `(cfgcr0, cfgcr1)` for `clock_khz`
/// (exact port of Linux `icl_calc_wrpll` + Display WA #22010492432 for 38.4 MHz refclk).
fn calc_tgl_hdmi_dpll(clock_khz: u32) -> Option<(u32, u32)> {
    // 38.4 MHz XTAL is divided by 2 internally by the Combo PHY DPLL.
    const REF_KHZ: u64 = 19_200;
    const DCO_MIN: u64 = 7_998_000;
    const DCO_MAX: u64 = 10_000_000;
    const DCO_MID: u64 = (DCO_MIN + DCO_MAX) / 2;
    const DIVIDERS: [u32; 46] = [
        2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 24, 28, 30, 32, 36, 40, 42, 44, 48, 50, 52, 54, 56, 60,
        64, 66, 68, 70, 72, 76, 78, 80, 84, 88, 90, 92, 96, 98, 100, 102, 3, 5, 7, 9, 15, 21,
    ];

    let afe_clock = (clock_khz as u64) * 5;
    let mut best_div = 0u32;
    let mut best_dco = 0u64;
    let mut best_cent = u64::MAX;

    for &div in &DIVIDERS {
        let dco = afe_clock * (div as u64);
        if (DCO_MIN..=DCO_MAX).contains(&dco) {
            let cent = dco.abs_diff(DCO_MID);
            if cent < best_cent {
                best_cent = cent;
                best_div = div;
                best_dco = dco;
            }
        }
    }
    if best_div == 0 {
        return None;
    }

    let (pdiv, qdiv, kdiv) = if best_div % 2 == 0 {
        if best_div == 2 {
            (2u32, 1u32, 1u32)
        } else if best_div % 4 == 0 {
            (2, best_div / 4, 2)
        } else if best_div % 6 == 0 {
            (3, best_div / 6, 2)
        } else if best_div % 5 == 0 {
            (5, best_div / 10, 2)
        } else {
            (7, best_div / 14, 2)
        }
    } else if matches!(best_div, 3 | 5 | 7) {
        (best_div, 1, 1)
    } else {
        (best_div / 3, 1, 3)
    };

    let pdiv_enc = match pdiv {
        2 => 1u32,
        3 => 2,
        5 => 4,
        7 => 8,
        _ => return None,
    };
    let kdiv_enc = match kdiv {
        1 => 1u32,
        2 => 2,
        3 => 4,
        _ => return None,
    };
    let qdiv_mode = if qdiv == 1 { 0u32 } else { 1u32 };

    let dco_q15 = (best_dco << 15) / REF_KHZ;
    let dco_int = (dco_q15 >> 15) as u32 & 0x3ff;
    let raw_frac = (dco_q15 & 0x7fff) as u32;
    // Display WA #22010492432 (TGL with 38.4 MHz refclk): halve fractional divider.
    let dco_frac = raw_frac.div_ceil(2) & 0x7fff;

    let cfgcr0 = (dco_frac << 10) | dco_int;
    let cfgcr1 = (qdiv << 10) | (qdiv_mode << 9) | (kdiv_enc << 6) | (pdiv_enc << 2);
    Some((cfgcr0, cfgcr1))
}

#[derive(Clone)]
struct LastPlane {
    bo: ARef<Bo>,
    aux_bo: Option<ARef<Bo>>,
    offset: u32,
    aux_offset: u32,
    aux_pitch: u32,
    width: u32,
    height: u32,
    pitch: u32,
    format: u32,
    modifier: u64,
    src_x: u32,
    src_y: u32,
    src_w: u32,
    src_h: u32,
    dst_x: i32,
    dst_y: i32,
    dst_w: u32,
    dst_h: u32,
    color_encoding: u32,
    color_range: u32,
    blend_mode: u16,
    async_flip: bool,
}

#[derive(Clone)]
struct LastCursor {
    bo: ARef<Bo>,
    width: u32,
    height: u32,
    x: i32,
    y: i32,
}

struct PipeState {
    mode: ModeTiming,
    next_slot: usize,
    active_bo: Option<ARef<Bo>>,
    prev_bo: Option<ARef<Bo>>,
    active_aux_bo: Option<ARef<Bo>>,
    prev_aux_bo: Option<ARef<Bo>>,
    last_plane: Option<LastPlane>,
    overlay_next_slot: usize,
    active_overlay_bo: Option<ARef<Bo>>,
    prev_overlay_bo: Option<ARef<Bo>>,
    active_overlay_aux_bo: Option<ARef<Bo>>,
    prev_overlay_aux_bo: Option<ARef<Bo>>,
    last_overlay: Option<LastPlane>,
    overlay_active: bool,
    overlay_planar: bool,
    cursor_next_slot: usize,
    cursor_ggtt: u32,
    active_cursor_bo: Option<ARef<Bo>>,
    prev_cursor_bo: Option<ARef<Bo>>,
    last_cursor: Option<LastCursor>,
    degamma_lut: Option<KBox<[u16; 33]>>,
    ctm: Option<KBox<[u64; 9]>>,
    gamma_lut: Option<KBox<[u32; 256]>>,
    hdr_metadata: Option<[u8; 26]>,
    vrr_range: Option<(u16, u16)>,
    vrr_enabled: bool,
    dsc_enabled: bool,
    tbt_mode: bool,
    mst_capable: bool,
    has_audio: bool,
    enabled: bool,
}

impl PipeState {
    fn new(mode: ModeTiming) -> Self {
        Self {
            mode,
            next_slot: 0,
            active_bo: None,
            prev_bo: None,
            active_aux_bo: None,
            prev_aux_bo: None,
            last_plane: None,
            overlay_next_slot: 0,
            active_overlay_bo: None,
            prev_overlay_bo: None,
            active_overlay_aux_bo: None,
            prev_overlay_aux_bo: None,
            last_overlay: None,
            overlay_active: false,
            overlay_planar: false,
            cursor_next_slot: 0,
            cursor_ggtt: 0,
            active_cursor_bo: None,
            prev_cursor_bo: None,
            last_cursor: None,
            degamma_lut: None,
            ctm: None,
            gamma_lut: None,
            hdr_metadata: None,
            vrr_range: None,
            vrr_enabled: false,
            dsc_enabled: false,
            tbt_mode: false,
            mst_capable: false,
            has_audio: false,
            enabled: false,
        }
    }
}

/// Hardware state protected by `DisplayBridge`'s sleeping mutex (modeset, EDID,
/// plane GGTT updates, backlight).
struct DisplayInner {
    bar: Arc<Bar0<'static>>,
    pdev: *const pci::Device<Bound>,
    pipes: [PipeState; NUM_PIPES],
    pwm_freq: u32,
    pwm_duty: u32,
    cached_edp_edid: Option<[u8; 128]>,
    wm_latency_us: [u16; 8],
    sagv_block_time_us: u32,
    audio_freq_cntrl: u32,
    audio_rate: [i32; NUM_PIPES],
    audio_power_refs: u32,
    dmc: Option<Dmc>,
    dmc_loaded: bool,
    fbc_cfb_ready: bool,
    fbc_active: bool,
    fbc_dims: (u32, u32, u32),
    psr_supported: bool,
    psr_enabled: bool,
    psr_active: bool,
}

// SAFETY: `DisplayInner` is exclusively accessed under `DisplayBridge`'s mutex,
// and `pdev` is only used while the PCI device is bound (cleared by `detach`).
unsafe impl Send for DisplayInner {}

const DEFAULT_EDP_MODE: ModeTiming = ModeTiming {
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
    flags: 0,
};

const DEFAULT_HDMI_MODE: ModeTiming = ModeTiming {
    clock_khz: 148_500,
    hdisplay: 1920,
    hsync_start: 2008,
    hsync_end: 2052,
    htotal: 2200,
    vdisplay: 1080,
    vsync_start: 1084,
    vsync_end: 1089,
    vtotal: 1125,
    width_mm: 530,
    height_mm: 300,
    flags: MODE_FLAG_PHSYNC | MODE_FLAG_PVSYNC,
};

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

    /// Reads live Pipe A timings/backlight if already active, and arms DDI B PCH HPD.
    fn detect_initial_state(&mut self) {
        let freq = self.rd(BXT_BLC_PWM_FREQ1);
        let duty = self.rd(BXT_BLC_PWM_DUTY1);
        if freq > 0 && freq != 0xffff_ffff {
            self.pwm_freq = freq;
            self.pwm_duty = if duty > 0 && duty <= freq { duty } else { freq / 2 };
        }
        if (self.rd(TRANS_CONF_A) & (1 << 31)) != 0 {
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
                self.pipes[0].mode = ModeTiming {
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
                    flags: 0,
                };
                self.pipes[0].enabled = true;
            }
        }
        // Ensure CDCLK is locked at 307.2 MHz before any modeset so 4K@60 (533 MHz)
        // never needs a live CDCLK PLL change. If UEFI GOP left Pipe A running at a
        // lower CDCLK, cleanly disable Pipe A first so all pipes are off per BSpec.
        if (self.rd(CDCLK_CTL) & 0x7ff) < 0x264 {
            if (self.rd(TRANS_CONF_A) & (1 << 31)) != 0 {
                self.disable_pipe(0);
            }
            self.ensure_cdclk_for(533_250);
        }
        // Disable DC5/DC6/DC9 states during init and take over any BIOS power well
        // requests in `PWR_WELL_CTL1` / `AUX1` / `DDI1` so the driver owns gating.
        self.disable_dc_states();
        self.takeover_bios_power_wells();
        // Load Tiger Lake DMC firmware (`i915/tgl_dmc_ver2_12.bin`) so hardware
        // can save/restore display state across DC5/DC6 and reach Package C9/C10.
        // SAFETY: `self.pdev` is bound for the lifetime of `DisplayInner`.
        self.dmc = Dmc::load(unsafe { &*self.pdev });
        if let Some(ref dmc) = self.dmc {
            self.dmc_loaded = dmc.upload(&self.bar, self.pdev());
            if self.dmc_loaded {
                let (maj, min) = dmc.version();
                dev_info!(
                    self.pdev(),
                    "DMC v{}.{} loaded (dc5_cnt={} dc6_cnt={})\n",
                    maj,
                    min,
                    self.rd(TGL_DMC_DEBUG_DC5_COUNT),
                    self.rd(TGL_DMC_DEBUG_DC6_COUNT),
                );
            }
        }
        // Gen12 Tiger Lake core display arbiter setup (`icl_display_core_init`):
        // - DBUF tracker state service = 8 on both slices (`gen12_dbuf_slices_config`)
        // - MBUS ABOX0/1/2 credits (`icl_mbus_init`)
        // - Isochronous Priority Control (`DISP_IPC_ENABLE`) so transition WMs work
        self.init_gen12_mbus_and_ipc();
        // Read hardware DRAM watermark latencies & SAGV block time from PCODE.
        self.read_wm_latencies();
        // Preserve BIOS AUD_FREQ_CNTRL unless it holds the known-broken TGL value (0x9010).
        let aud_init = self.rd(AUD_FREQ_CNTRL);
        self.audio_freq_cntrl = if aud_init == 0 || aud_init == AUD_FREQ_TGL_BROKEN {
            AUD_FREQ_GEN12
        } else {
            aud_init
        };
        // Check PCI GMCH_CTRL (0x50) stolen memory size vs WOPCM so Pipe A FBC CFB
        // `[16 MiB .. 32 MiB)` sits strictly above any 16 MiB GOP FB and below WOPCM.
        // SAFETY: `self.pdev` is bound for the lifetime of `DisplayInner`.
        let gmch = unsafe { (*self.pdev).config_space() }.try_read16(0x50).unwrap_or(0);
        let gms = (gmch >> 8) & 0xff;
        let dsm_bytes = if (1..=16).contains(&gms) {
            (gms as u64) * (32 << 20)
        } else {
            0
        };
        let wopcm_reg = self.rd(GUC_WOPCM_SIZE);
        let wopcm_reserve = if (wopcm_reg & 1) != 0 {
            ((wopcm_reg & !0xfff) as u64).max(8 << 20)
        } else {
            8 << 20
        };
        let cfb_end = (FBC_CFB_STOLEN_OFFSET as u64) + FBC_CFB_MAX_BYTES;
        self.fbc_cfb_ready = dsm_bytes >= (64 << 20) && cfb_end <= dsm_bytes.saturating_sub(wopcm_reserve);
        // Probe eDP-1 panel for PSR1 capability (DPCD 0x070 >= 1 & 0x071 setup time <= vblank).
        // Kept disabled by default (`psr_enabled = false`) until DRM frontbuffer `dirtyfb`
        // tracking is wired so single-buffered Plymouth/fbdev consoles can never freeze.
        let mut psr_dpcd = [0u8; 2];
        if self.dpcd_read(0x070, &mut psr_dpcd) && psr_dpcd[0] >= 1 {
            let setup_idx = ((psr_dpcd[1] >> 1) & 0x7) as u32;
            let setup_us = 330u32.saturating_sub(setup_idx * 55);
            let m = &self.pipes[0].mode;
            let vblank_lines = (m.vtotal.saturating_sub(m.vdisplay) as u64).max(1);
            let vblank_us = (vblank_lines * (m.htotal as u64).max(1) * 1000)
                / (m.clock_khz as u64).max(25_000);
            self.psr_supported = (setup_us as u64) <= vblank_us;
        }
        dev_info!(
            self.pdev(),
            "Gen12 display features: fbc_cfb={} (gms={} dsm={}MiB) edp_psr1_cap={} psr_en={}\n",
            self.fbc_cfb_ready,
            gms,
            dsm_bytes >> 20,
            self.psr_supported,
            self.psr_enabled,
        );
        // Enable PCH HPD (DDI B / TC) and DE HPD (TC1/TC2) detection.
        // Keep `DC_STATE_EN = 0` during probe (matching Linux i915's `POWER_DOMAIN_INIT`
        // wakeref) so early KMS/fbdev/Plymouth bringup never races with DC6 entry.
        self.enable_hpd_irqs();
    }

    /// Programs Tiger Lake `MBUS_ABOX_CTL(0..2)` credits, `DBUF_CTL_S0/S1` tracker
    /// service = 8, and `DISP_ARB_CTL2` IPC enable (exact Linux `icl_display_core_init`).
    fn init_gen12_mbus_and_ipc(&self) {
        for reg in [DBUF_CTL_S0, DBUF_CTL_S1] {
            let cur = self.rd(reg);
            self.wr(reg, (cur & !DBUF_TRACKER_STATE_SERVICE_MASK) | DBUF_TRACKER_STATE_SERVICE_8);
        }
        for reg in [MBUS_ABOX0_CTL, MBUS_ABOX1_CTL, MBUS_ABOX2_CTL] {
            let cur = self.rd(reg);
            self.wr(reg, (cur & !MBUS_ABOX_CTL_MASK) | MBUS_ABOX_CTL_TGL);
        }
        let arb2 = self.rd(DISP_ARB_CTL2);
        self.wr(DISP_ARB_CTL2, arb2 | DISP_IPC_ENABLE);
    }

    /// Arms the FIFO underrun interrupt on `pipe` so any starvation is logged in `dmesg`.
    fn arm_pipe_underrun_irq(&self, pipe: usize) {
        if pipe >= NUM_PIPES {
            return;
        }
        let off = pipe * 0x10;
        self.wr(GEN8_DE_PIPE_IIR_BASE + off, GEN8_PIPE_FIFO_UNDERRUN);
        let ier = self.rd(GEN8_DE_PIPE_IER_BASE + off) | GEN8_PIPE_FIFO_UNDERRUN;
        self.wr(GEN8_DE_PIPE_IER_BASE + off, ier);
        let imr = self.rd(GEN8_DE_PIPE_IMR_BASE + off) & !GEN8_PIPE_FIFO_UNDERRUN;
        self.wr(GEN8_DE_PIPE_IMR_BASE + off, imr);
    }

    /// Reads Gen12 memory watermark latencies (levels 0..7) and SAGV block time from PCODE.
    fn read_wm_latencies(&mut self) {
        const FALLBACK: [u16; 8] = [4, 15, 30, 50, 75, 100, 120, 150];
        let mut lat = [0u16; 8];
        let mut ok = false;
        if let Some((w0, _)) = self.pcode_rw(GEN9_PCODE_READ_MEM_LATENCY, 0, 0) {
            lat[0] = (w0 & 0xff) as u16;
            lat[1] = ((w0 >> 8) & 0xff) as u16;
            lat[2] = ((w0 >> 16) & 0xff) as u16;
            lat[3] = ((w0 >> 24) & 0xff) as u16;
            ok = true;
        }
        if let Some((w1, _)) = self.pcode_rw(GEN9_PCODE_READ_MEM_LATENCY, 1, 0) {
            lat[4] = (w1 & 0xff) as u16;
            lat[5] = ((w1 >> 8) & 0xff) as u16;
            lat[6] = ((w1 >> 16) & 0xff) as u16;
            lat[7] = ((w1 >> 24) & 0xff) as u16;
        }
        if !ok || (lat[0] == 0 && lat[1] == 0 && lat[2] == 0) {
            self.wm_latency_us = FALLBACK;
        } else {
            // Intel Gen12 spec: if level 0 is reported as 0 us, add 2 us to all active levels.
            if lat[0] == 0 {
                lat[0] = 2;
                for l in &mut lat[1..] {
                    if *l > 0 {
                        *l = l.saturating_add(2);
                    }
                }
            }
            // Enforce monotonic latencies and a safe 4 us floor on WM0.
            lat[0] = lat[0].max(4);
            for i in 1..8 {
                if lat[i] > 0 && lat[i] < lat[i - 1] {
                    lat[i] = lat[i - 1];
                }
            }
            self.wm_latency_us = lat;
        }
        self.sagv_block_time_us = self
            .pcode_rw(GEN12_PCODE_READ_SAGV_BLOCK_TIME_US, 0, 0)
            .map(|(v, _)| v.min(500))
            .unwrap_or(30);
        dev_info!(
            self.pdev(),
            "Gen12 display WM latencies={}us..{}us sagv_block={}us abox0={:#x} ipc={:#x}\n",
            self.wm_latency_us[0],
            self.wm_latency_us[7],
            self.sagv_block_time_us,
            self.rd(MBUS_ABOX0_CTL),
            self.rd(DISP_ARB_CTL2),
        );
    }

    fn enable_hpd_irqs(&self) {
        // PCH DDI B (HDMI-A-1) HPD.
        let ctl = self.rd(SHOTPLUG_CTL_DDI);
        self.wr(SHOTPLUG_CTL_DDI, (ctl & !(0x3 << 4)) | (0x8 << 4) | (0x3 << 4));
        // PCH TC1..TC4 HPD.
        let tc_pch = self.rd(SHOTPLUG_CTL_TC);
        self.wr(SHOTPLUG_CTL_TC, tc_pch | 0x8888);
        self.wr(SDEIIR, SDE_DDI_B_HPD | SDE_TC_HPD_MASK);
        let ier = self.rd(SDEIER) | SDE_DDI_B_HPD | (0x3 << 24);
        self.wr(SDEIER, ier);
        let imr = self.rd(SDEIMR) & !(SDE_DDI_B_HPD | (0x3 << 24));
        self.wr(SDEIMR, imr);
        // DE TC1..TC2 HPD (DP Alt-Mode).
        let tc_de = self.rd(TC_HOTPLUG_CTL);
        self.wr(TC_HOTPLUG_CTL, tc_de | 0x8888);
        self.wr(GEN11_DE_HPD_IIR, GEN11_TC_HPD_MASK);
        let hpd_ier = self.rd(GEN11_DE_HPD_IER) | (0x3 << 16);
        self.wr(GEN11_DE_HPD_IER, hpd_ier);
        let hpd_imr = self.rd(GEN11_DE_HPD_IMR) & !(0x3 << 16);
        self.wr(GEN11_DE_HPD_IMR, hpd_imr);
        self.wr(GEN11_DISPLAY_INT_CTL, GEN11_DISPLAY_IRQ_ENABLE);
    }

    /// Executes a synchronous PCODE mailbox transaction (`GEN6_PCODE_MAILBOX`).
    fn pcode_rw(&self, cmd: u32, data0: u32, data1: u32) -> Option<(u32, u32)> {
        if !self.wait_bits(GEN6_PCODE_MAILBOX, 1 << 31, 0, 5) {
            return None;
        }
        self.wr(GEN6_PCODE_DATA, data0);
        self.wr(GEN6_PCODE_DATA1, data1);
        self.wr(GEN6_PCODE_MAILBOX, (1 << 31) | cmd);
        if !self.wait_bits(GEN6_PCODE_MAILBOX, 1 << 31, 0, 10) {
            return None;
        }
        if (self.rd(GEN6_PCODE_MAILBOX) & 0xff) != 0 {
            return None;
        }
        Some((self.rd(GEN6_PCODE_DATA), self.rd(GEN6_PCODE_DATA1)))
    }

    /// Blocks Tiger Lake TC-cold power state via PCODE (`TGL_PCODE_TCCOLD = 0x26`)
    /// so FIA and Dekel PHY registers are awake and accessible.
    fn tc_cold_block(&self) -> bool {
        for _ in 0..3 {
            if let Some((low, _)) = self.pcode_rw(TGL_PCODE_TCCOLD, 0, 0) {
                if (low & 1) == 0 {
                    return true;
                }
            }
            fsleep(Delta::from_millis(1));
        }
        false
    }

    /// Unblocks Tiger Lake TC-cold via PCODE when no Type-C display is active so
    /// the SoC can reach deep Package C9/C10 states.
    fn tc_cold_unblock(&self) {
        for _ in 0..3 {
            if self.pcode_rw(TGL_PCODE_TCCOLD, 1, 0).is_some() {
                return;
            }
            fsleep(Delta::from_millis(1));
        }
    }

    /// Unblocks TC-cold if neither Type-C pipe (Pipe C / Pipe D) is currently active.
    fn sync_tc_cold(&self) {
        if !self.pipes[2].enabled && !self.pipes[3].enabled {
            self.tc_cold_unblock();
        }
    }

    /// Writes `DC_STATE_EN` (`0x45504`) with Linux i915's `gen9_write_dc_state`
    /// verify/retry loop so DMC transitions always stick cleanly.
    fn write_dc_state(&self, target: u32) {
        let cur = self.rd(DC_STATE_EN);
        let want = (cur & !DC_STATE_MASK_TGL) | (target & DC_STATE_MASK_TGL);
        self.wr(DC_STATE_EN, want);
        let mut rewrites = 0u32;
        let mut rereads = 0u32;
        while rewrites < 100 {
            let v = self.rd(DC_STATE_EN);
            if (v & !DC_STATE_RO_MASK_TGL) != (want & !DC_STATE_RO_MASK_TGL) {
                self.wr(DC_STATE_EN, want);
                rewrites += 1;
                rereads = 0;
            } else {
                rereads += 1;
                if rereads > 5 {
                    break;
                }
            }
        }
    }

    /// Synchronously disables DC5/DC6/DC9 states before touching display power
    /// wells, AUX, GMBUS, CDCLK, or modeset registers, and restores display core
    /// arbiter/HPD registers if the hardware had entered DC5/DC6.
    fn disable_dc_states(&self) {
        if (self.rd(DC_STATE_EN) & DC_STATE_MASK_TGL) != 0 {
            self.write_dc_state(DC_STATE_DISABLE);
            self.init_gen12_mbus_and_ipc();
            self.enable_hpd_irqs();
        }
    }

    /// Transfers any UEFI/BIOS power-well requests (`PWR_WELL_CTL1` / `AUX1` / `DDI1`)
    /// to the driver request registers (`*2`) so unused wells can actually power down.
    fn takeover_bios_power_wells(&self) {
        const MAIN_REQS: u32 = PW1_REQ | PW2_REQ | PW3_REQ | PW4_REQ | PW5_REQ;
        const PORT_REQS: u32 = 0x02aa; // A, B, C, TC1, TC2 request bits
        for (bios_reg, drv_reg, mask) in [
            (PWR_WELL_CTL1, PWR_WELL_CTL2, MAIN_REQS),
            (ICL_PWR_WELL_CTL_DDI1, ICL_PWR_WELL_CTL_DDI2, PORT_REQS),
            (ICL_PWR_WELL_CTL_AUX1, ICL_PWR_WELL_CTL_AUX2, PORT_REQS),
        ] {
            let bios = self.rd(bios_reg);
            let active = bios & mask;
            if active != 0 {
                let drv = self.rd(drv_reg);
                if (drv & active) != active {
                    self.wr(drv_reg, drv | active);
                }
                self.wr(bios_reg, bios & !active);
            }
        }
        // Keep PW_1 requested (`always_on = true` on TGL; DMC saves/restores it in DC5/DC6).
        let pw = self.rd(PWR_WELL_CTL2);
        if (pw & PW1_REQ) == 0 {
            self.wr(PWR_WELL_CTL2, pw | PW1_REQ);
            let _ = self.wait_bits(PWR_WELL_CTL2, PW1_STATE, PW1_STATE, 20);
        }
    }

    /// Dynamically gates unused PG2/PG3/PG4/PG5, DDI IO, and AUX power wells and
    /// enables DC5/DC6 when DMC firmware is loaded and PG3..PG5 are all off.
    fn sync_power_wells_and_dc(&self) {
        let pipe_a = self.pipes[0].enabled;
        let pipe_b = self.pipes[1].enabled;
        let pipe_c = self.pipes[2].enabled;
        let pipe_d = self.pipes[3].enabled;
        let need_pw5 = pipe_d;
        let need_pw4 = need_pw5 || pipe_c;
        let need_pw3 = need_pw4 || pipe_b || self.audio_power_refs > 0;
        let need_pw2 = need_pw3;

        // Release all transient AUX power wells (re-acquired on demand per transaction).
        let aux = self.rd(ICL_PWR_WELL_CTL_AUX2);
        const AUX_REQS: u32 = 0x02aa; // AUX A, B, C, TC1, TC2
        if (aux & AUX_REQS) != 0 {
            self.wr(ICL_PWR_WELL_CTL_AUX2, aux & !AUX_REQS);
            let _ = self.wait_bits(ICL_PWR_WELL_CTL_AUX2, 0x0155, 0, 20);
        }

        // Keep only DDI IO power wells for active pipes.
        let mut ddi_keep = 0u32;
        if pipe_a {
            ddi_keep |= 0x002; // DDI_IO_A
        }
        if pipe_b {
            ddi_keep |= 0x008; // DDI_IO_B
        }
        if pipe_c {
            ddi_keep |= 1 << 7; // DDI_IO_TC1
        }
        if pipe_d {
            ddi_keep |= 1 << 9; // DDI_IO_TC2
        }
        const DDI_REQS: u32 = 0x02aa;
        let ddi = self.rd(ICL_PWR_WELL_CTL_DDI2);
        let ddi_drop = (ddi & DDI_REQS) & !ddi_keep;
        if ddi_drop != 0 {
            self.wr(ICL_PWR_WELL_CTL_DDI2, ddi & !ddi_drop);
            let _ = self.wait_bits(ICL_PWR_WELL_CTL_DDI2, ddi_drop >> 1, 0, 20);
        }

        // Power down PG5 -> PG4 -> PG3 -> PG2 in top-down dependency order.
        let wells = [
            (need_pw5, PW5_REQ, PW5_STATE),
            (need_pw4, PW4_REQ, PW4_STATE),
            (need_pw3, PW3_REQ, PW3_STATE),
            (need_pw2, PW2_REQ, PW2_STATE),
        ];
        for (needed, req, st) in wells {
            if !needed {
                let pw = self.rd(PWR_WELL_CTL2);
                if (pw & req) != 0 {
                    self.wr(PWR_WELL_CTL2, pw & !req);
                    let _ = self.wait_bits(PWR_WELL_CTL2, st, 0, 20);
                }
            }
        }

        self.sync_tc_cold();

        // Enable DC5/DC6 only when DMC firmware is loaded, PG3/PG4/PG5 and AUX are
        // confirmed OFF in hardware (`assert_can_enable_dc5` invariant on Gen12), AND
        // either all pipes are off (DPMS blank / S0ix) or Pipe A is in PSR.
        // While Pipe A is actively scanning without PSR, hardware stays in DC0 anyway,
        // so keeping `DC_STATE_EN = 0` avoids any unnecessary DMC transitions mid-scanout.
        let high_pg_off = (self.rd(PWR_WELL_CTL2) & (PW3_STATE | PW4_STATE | PW5_STATE)) == 0;
        let aux_off = (self.rd(ICL_PWR_WELL_CTL_AUX2) & 0x0155) == 0;
        let dc_eligible = !pipe_b && !pipe_c && !pipe_d && (!pipe_a || self.psr_active);
        if self.dmc_loaded && dc_eligible && !need_pw3 && high_pg_off && aux_off {
            // Match `assert_can_enable_dc6`: UTIL_PIN must not be in PWM mode.
            let util_pwm = (self.rd(UTIL_PIN_CTL) & ((1 << 31) | (0xf << 24))) == (1 << 31);
            let target = if util_pwm { DC_STATE_EN_UPTO_DC5 } else { DC_STATE_EN_UPTO_DC6 };
            if (self.rd(DC_STATE_EN) & DC_STATE_MASK_TGL) != target {
                self.write_dc_state(target);
            }
        } else {
            self.disable_dc_states();
        }
    }

    /// Programs Tiger Lake CDCLK PLL (38.4 MHz refclk) to one of the standard BSpec tiers:
    /// `172_800`, `307_200`, `556_800`, or `652_800` kHz.
    ///
    /// Intel BSpec strictly forbids disabling `CDCLK_PLL_ENABLE` while any pipe is active,
    /// so this only changes the PLL when all 4 transcoders are disabled.
    fn set_cdclk_khz(&self, target_khz: u32) {
        let (ratio, dec, voltage, label_khz): (u32, u32, u32, u32) = if target_khz <= 172_800 {
            (9, 0x158, 0, 172_800)
        } else if target_khz <= 307_200 {
            (16, 0x264, 1, 307_200)
        } else if target_khz <= 556_800 {
            (29, 0x458, 2, 556_800)
        } else {
            (34, 0x518, 3, 652_800)
        };
        if (self.rd(CDCLK_CTL) & 0x7ff) == dec && (self.rd(CDCLK_PLL_ENABLE) & (1 << 30)) != 0 {
            return;
        }
        self.disable_dc_states();
        let any_pipe_on = ((self.rd(TRANS_CONF_A)
            | self.rd(pipe_reg(TRANS_CONF_A, 1))
            | self.rd(pipe_reg(TRANS_CONF_A, 2))
            | self.rd(pipe_reg(TRANS_CONF_A, 3)))
            & (1 << 31))
            != 0;
        if any_pipe_on {
            dev_warn!(
                self.pdev(),
                "CDCLK: skipping PLL change to {} kHz while a pipe is active (ctl={:#x})\n",
                label_khz,
                self.rd(CDCLK_CTL),
            );
            return;
        }
        let mut ready = false;
        for _ in 0..30 {
            if let Some((d, _)) = self.pcode_rw(SKL_PCODE_CDCLK_CONTROL, 0x3, 0) {
                if (d & 1) != 0 {
                    ready = true;
                    break;
                }
            }
            fsleep(Delta::from_micros(100));
        }
        if !ready {
            dev_warn!(self.pdev(), "CDCLK: PCODE prepare-for-change timed out\n");
            return;
        }
        let pll = self.rd(CDCLK_PLL_ENABLE);
        if (pll & 0xff) != ratio || (pll & (1 << 30)) == 0 {
            if (pll & (1 << 31)) != 0 {
                self.wr(CDCLK_PLL_ENABLE, pll & !(1 << 31));
                let _ = self.wait_bits(CDCLK_PLL_ENABLE, 1 << 30, 0, 5);
            }
            self.wr(CDCLK_PLL_ENABLE, ratio);
            self.wr(CDCLK_PLL_ENABLE, (1 << 31) | ratio);
            let _ = self.wait_bits(CDCLK_PLL_ENABLE, 1 << 30, 1 << 30, 5);
        }
        self.wr(CDCLK_CTL, 0x0038_0000 | dec);
        let _ = self.pcode_rw(SKL_PCODE_CDCLK_CONTROL, voltage, 0);
        dev_info!(
            self.pdev(),
            "CDCLK set to {} kHz (ctl={:#x} pll={:#x} v={})\n",
            label_khz,
            self.rd(CDCLK_CTL),
            self.rd(CDCLK_PLL_ENABLE),
            voltage,
        );
    }

    /// Raises Tiger Lake CDCLK if needed for `clock_khz` (`<= 340 MHz` -> 172.8 MHz,
    /// `<= 610 MHz` -> 307.2 MHz, `<= 1110 MHz` -> 556.8 MHz, else 652.8 MHz).
    fn ensure_cdclk_for(&self, clock_khz: u32) {
        let needed_dec = if clock_khz <= 340_000 {
            0x158u32
        } else if clock_khz <= 610_000 {
            0x264u32
        } else if clock_khz <= 1_110_000 {
            0x458u32
        } else {
            0x518u32
        };
        if (self.rd(CDCLK_CTL) & 0x7ff) >= needed_dec
            && (self.rd(CDCLK_PLL_ENABLE) & (1 << 30)) != 0
        {
            return;
        }
        let target_khz = match needed_dec {
            0x158 => 172_800,
            0x264 => 307_200,
            0x458 => 556_800,
            _ => 652_800,
        };
        self.set_cdclk_khz(target_khz);
    }

    /// Steps CDCLK down to `172.8 MHz` (voltage level 0) whenever all pipes are disabled.
    fn maybe_downclock_cdclk(&self) {
        if self.pipes.iter().all(|p| !p.enabled) {
            self.set_cdclk_khz(172_800);
        }
    }

    fn ensure_tc_power(&self, tc: usize) {
        self.ensure_core_power_wells();
        let req = 1u32 << (7 + 2 * tc);
        let st = 1u32 << (6 + 2 * tc);
        let aux_pw = self.rd(ICL_PWR_WELL_CTL_AUX2);
        if (aux_pw & st) == 0 {
            self.wr(ICL_PWR_WELL_CTL_AUX2, aux_pw | req);
            let _ = self.wait_bits(ICL_PWR_WELL_CTL_AUX2, st, st, 20);
        }
        let ddi_pw = self.rd(ICL_PWR_WELL_CTL_DDI2);
        if (ddi_pw & st) == 0 {
            self.wr(ICL_PWR_WELL_CTL_DDI2, ddi_pw | req);
            let _ = self.wait_bits(ICL_PWR_WELL_CTL_DDI2, st, st, 20);
        }
    }

    /// Checks whether a specific Tiger Lake USB-C port (`tc`: `0` = TC1, `1` = TC2)
    /// is currently connected in DP-Alt, Thunderbolt (TBT), or Legacy mode.
    fn tc_port_connected(&self, tc: usize) -> bool {
        if tc >= 2 {
            return false;
        }
        self.tc_cold_block();
        let dpsp = self.rd(FIA1_DFLEXDPSP);
        if dpsp != 0xffff_ffff {
            // Live state bits [7:5] for TC1, [15:13] for TC2: bit 0 = DP-Alt, bit 1 = TBT, bit 2 = Legacy.
            let live = (dpsp >> (8 * tc + 5)) & 0x7;
            if live != 0 {
                return true;
            }
        }
        (self.rd(GEN11_DE_HPD_ISR) & (1 << (16 + tc))) != 0
    }

    /// Performs Tiger Lake FIA connect handshake for `tc` (`0` = TC1, `1` = TC2).
    /// Returns `(fia_lane_mask, max_lanes, is_tbt)` on success.
    fn tc_phy_connect(&self, tc: usize) -> Option<(u32, u32, bool)> {
        self.tc_cold_block();
        self.ensure_tc_power(tc);
        let dpsp = self.rd(FIA1_DFLEXDPSP);
        let live = if dpsp != 0xffff_ffff { (dpsp >> (8 * tc + 5)) & 0x7 } else { 0 };
        // Thunderbolt (TBT) tunnel mode: bit 1 set without DP-Alt/Legacy ownership.
        if (live & 0x5) == 0 && (live & 0x2) != 0 {
            return Some((0xf, 4, true));
        }
        let bit = 1u32 << tc;
        if !self.wait_bits(FIA1_DFLEXDPPMS, bit, bit, 20) {
            return None;
        }
        // Clear safe mode so display owns the Type-C PHY.
        self.wr(FIA1_DFLEXDPCSSS, self.rd(FIA1_DFLEXDPCSSS) | bit);
        let dpsp = self.rd(FIA1_DFLEXDPSP);
        let lane_mask = (dpsp >> (8 * tc)) & 0xf;
        let max_lanes = lane_mask.count_ones().min(4);
        if max_lanes == 0 {
            return None;
        }
        Some((lane_mask, max_lanes, false))
    }

    /// Locks the shared Tiger Lake Thunderbolt (TBT) PLL and selects `DDI_CLK_SEL_TBT_*` for `tc`.
    fn program_tbt_pll(&self, tc: usize, rate_khz: u32) -> bool {
        if (self.rd(TBT_PLL_ENABLE) & (1 << 30)) == 0 {
            self.wr(TBT_PLL_ENABLE, self.rd(TBT_PLL_ENABLE) | (1 << 27));
            let _ = self.wait_bits(TBT_PLL_ENABLE, 1 << 26, 1 << 26, 10);
            self.wr(TBT_PLL_ENABLE, (1 << 31) | (1 << 27));
        }
        let locked = self.wait_bits(TBT_PLL_ENABLE, 1 << 30, 1 << 30, 10);
        let clk_sel = match rate_khz {
            162_000 => DDI_CLK_SEL_TBT_162,
            270_000 => DDI_CLK_SEL_TBT_270,
            540_000 => DDI_CLK_SEL_TBT_540,
            _ => DDI_CLK_SEL_TBT_810,
        };
        self.wr(DDI_CLK_SEL_TC1 + tc * 4, clk_sel);
        let clk_off = 1u32 << (12 + tc);
        self.wr(DPCLKA_CFGCR0, self.rd(DPCLKA_CFGCR0) & !clk_off);
        locked
    }

    fn dkl_set_hip(&self, tc: usize, phy_off: usize) {
        let bank = ((phy_off >> 12) & 0xf) as u32;
        let shift = 8 * (tc % 4);
        self.wr(HIP_INDEX_REG0, bank << shift);
    }

    fn dkl_rd(&self, tc: usize, phy_off: usize) -> u32 {
        self.dkl_set_hip(tc, phy_off);
        self.rd(DKL_PHY1_BASE + tc * 0x1000 + (phy_off & 0xfff))
    }

    fn dkl_wr(&self, tc: usize, phy_off: usize, val: u32) {
        self.dkl_set_hip(tc, phy_off);
        self.wr(DKL_PHY1_BASE + tc * 0x1000 + (phy_off & 0xfff), val);
    }

    fn dkl_rmw(&self, tc: usize, phy_off: usize, clear: u32, set: u32) {
        let cur = self.dkl_rd(tc, phy_off);
        self.dkl_wr(tc, phy_off, (cur & !clear) | set);
    }

    fn program_dkl_pll(&self, tc: usize, rate_khz: u32) -> bool {
        let Some(p) = calc_dkl_dp_pll(rate_khz) else {
            return false;
        };
        let en_reg = MG_PLL1_ENABLE + tc * 4;
        if (self.rd(en_reg) & (1 << 31)) != 0 {
            self.wr(en_reg, self.rd(en_reg) & !(1 << 31));
            let _ = self.wait_bits(en_reg, 1 << 30, 0, 10);
        }
        self.wr(en_reg, self.rd(en_reg) | (1 << 27));
        let _ = self.wait_bits(en_reg, 1 << 26, 1 << 26, 10);

        self.dkl_rmw(tc, DKL_REFCLKIN_CTL, 0x7 << 8, p.refclkin_ctl);
        self.dkl_rmw(tc, DKL_CLKTOP2_CORECLKCTL1, 0xff << 8, p.coreclkctl1);
        self.dkl_rmw(tc, DKL_CLKTOP2_HSCLKCTL, (1 << 16) | (0x3 << 14) | (0x3 << 12) | (0xf << 8), p.hsclkctl);
        self.dkl_rmw(tc, DKL_PLL_DIV0, (0x1f << 16) | (0xf << 12) | (0xf << 8) | 0xff, p.div0);
        self.dkl_rmw(tc, DKL_PLL_DIV1, (0x1f << 16) | 0xff, p.div1);
        self.dkl_rmw(tc, DKL_PLL_SSC, (0x7 << 29) | (0xff << 16) | (0x7 << 11) | (1 << 9), p.ssc);
        self.dkl_rmw(tc, DKL_PLL_BIAS, (1 << 30) | (0x3f_ffff << 8), p.bias);
        self.dkl_rmw(tc, DKL_PLL_TDC_COLDST_BIAS, 0xffff, p.tdc_coldst_bias);

        self.wr(en_reg, (1 << 31) | (1 << 27));
        let locked = self.wait_bits(en_reg, 1 << 30, 1 << 30, 10);
        // Route DDI TC clock select to MG/DKL PLL and ungate `ICL_DPCLKA_CFGCR0_TC_CLK_OFF(tc)`.
        self.wr(DDI_CLK_SEL_TC1 + tc * 4, 0x8000_0000);
        let clk_off = 1u32 << (12 + tc);
        self.wr(DPCLKA_CFGCR0, self.rd(DPCLKA_CFGCR0) & !clk_off);
        locked
    }

    fn program_dkl_dp_mode(&self, tc: usize, lanes: u32) {
        let mode_bit = if lanes <= 1 { 1u32 << 6 } else { 1u32 << 7 };
        let ln0 = (self.dkl_rd(tc, DKL_DP_MODE_LN0) & !(0x3 << 6)) | mode_bit;
        let ln1 = (self.dkl_rd(tc, DKL_DP_MODE_LN1) & !(0x3 << 6)) | mode_bit;
        self.dkl_wr(tc, DKL_DP_MODE_LN0, ln0);
        self.dkl_wr(tc, DKL_DP_MODE_LN1, ln1);
        // TGL WA_14018221282: verify & rewrite if readback mismatches.
        if self.dkl_rd(tc, DKL_DP_MODE_LN0) != ln0 || self.dkl_rd(tc, DKL_DP_MODE_LN1) != ln1 {
            self.dkl_wr(tc, DKL_DP_MODE_LN0, ln0);
            self.dkl_wr(tc, DKL_DP_MODE_LN1, ln1);
        }
    }

    fn set_dkl_vswing(&self, tc: usize, rate_khz: u32, levels: [usize; 4]) {
        let table = if rate_khz >= 540_000 { &TGL_DKL_DP_HBR2_TRANS } else { &TGL_DKL_DP_HBR_TRANS };
        const MASK: u32 = (0x1f << 13) | (0x1f << 8) | 0x7;
        for ln in 0..2 {
            let off = ln * 0x1000;
            self.dkl_wr(tc, DKL_TX_PMD_LANE_SUS_LN0 + off, 0);
            let (vs0, ps0, de0) = table[levels[2 * ln].min(9)];
            let (vs1, ps1, de1) = table[levels[2 * ln + 1].min(9)];
            self.dkl_rmw(tc, DKL_TX_DPCNTL0_LN0 + off, MASK, (ps0 << 13) | (de0 << 8) | vs0);
            self.dkl_rmw(tc, DKL_TX_DPCNTL1_LN0 + off, MASK, (ps1 << 13) | (de1 << 8) | vs1);
            self.dkl_rmw(tc, DKL_TX_DPCNTL2_LN0 + off, 1 << 2, 0);
        }
    }

    fn ensure_core_power_wells(&self) {
        self.disable_dc_states();
        // Enable PG1 (bits 1:0), PG2 (3:2), PG3 (5:4, Pipe B), and PG4 (7:6, Pipe C).
        let pw = self.rd(PWR_WELL_CTL2);
        if (pw & 0xff) != 0xff {
            self.wr(PWR_WELL_CTL2, pw | 0xaa);
            let _ = self.wait_bits(PWR_WELL_CTL2, 0x55, 0x55, 50);
        }
    }

    fn ensure_pipe_d_power_well(&self) {
        self.ensure_core_power_wells();
        // Enable PG5 (bits 9:8, Pipe D / Transcoder D).
        let pw = self.rd(PWR_WELL_CTL2);
        if (pw & 0x100) == 0 {
            self.wr(PWR_WELL_CTL2, pw | 0x200);
            let _ = self.wait_bits(PWR_WELL_CTL2, 0x100, 0x100, 50);
        }
    }

    fn ensure_aux_a_power(&self) {
        self.ensure_core_power_wells();
        let aux_pw = self.rd(ICL_PWR_WELL_CTL_AUX2);
        if (aux_pw & 0x3) != 0x3 {
            self.wr(ICL_PWR_WELL_CTL_AUX2, aux_pw | 0x2);
            let _ = self.wait_bits(ICL_PWR_WELL_CTL_AUX2, 0x1, 0x1, 20);
        }
        if (self.rd(PP_STATUS) & (1 << 31)) == 0 {
            let pp = self.rd(PP_CONTROL);
            if (pp & (1 << 3)) == 0 {
                self.wr(PP_CONTROL, pp | (1 << 3));
                fsleep(Delta::from_millis(50));
            }
        }
    }

    /// Raw DP AUX transaction on any channel (`ctl_reg`, `data_reg = ctl_reg + 4`, up to 20 bytes).
    fn aux_xfer_regs(&self, ctl_reg: usize, msg: &[u8], reply: &mut [u8; 20]) -> Option<usize> {
        if msg.is_empty() || msg.len() > 20 {
            return None;
        }
        let data_reg = ctl_reg + 4;
        if !self.wait_bits(ctl_reg, AUX_SEND_BUSY, 0, 10) {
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
            self.wr(data_reg + i * 4, word);
        }
        let ctl = AUX_SEND_BUSY
            | AUX_DONE
            | AUX_TIMEOUT_ERR
            | AUX_RECV_ERR
            | AUX_TIMEOUT_MAX
            | ((msg.len() as u32) << 20)
            | (17 << 5)
            | 17;
        self.wr(ctl_reg, ctl);

        if !self.wait_bits(ctl_reg, AUX_SEND_BUSY, 0, 20) {
            return None;
        }
        let status = self.rd(ctl_reg);
        self.wr(ctl_reg, status & (AUX_DONE | AUX_TIMEOUT_ERR | AUX_RECV_ERR));
        if (status & (AUX_TIMEOUT_ERR | AUX_RECV_ERR)) != 0 || (status & AUX_DONE) == 0 {
            return None;
        }
        let count = (((status >> 20) & 0x1f) as usize).min(20);
        for i in 0..5 {
            let word = self.rd(data_reg + i * 4);
            for b in 0..4 {
                let idx = i * 4 + b;
                if idx < count {
                    reply[idx] = ((word >> (24 - 8 * b)) & 0xff) as u8;
                }
            }
        }
        Some(count)
    }

    fn dpcd_read_ch(&self, ctl_reg: usize, addr: u32, out: &mut [u8]) -> bool {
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
            if let Some(n) = self.aux_xfer_regs(ctl_reg, &cmd, &mut reply) {
                if n >= 1 + out.len() && (reply[0] & 0x30) == 0 {
                    out.copy_from_slice(&reply[1..1 + out.len()]);
                    return true;
                }
            }
            fsleep(Delta::from_micros(500));
        }
        false
    }

    fn dpcd_write_ch(&self, ctl_reg: usize, addr: u32, data: &[u8]) -> bool {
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
            if let Some(n) = self.aux_xfer_regs(ctl_reg, &msg[..4 + data.len()], &mut reply) {
                if n >= 1 && (reply[0] & 0x30) == 0 {
                    return true;
                }
            }
            fsleep(Delta::from_micros(500));
        }
        false
    }

    fn dpcd_read(&self, addr: u32, out: &mut [u8]) -> bool {
        self.ensure_aux_a_power();
        self.dpcd_read_ch(DPA_AUX_CH_CTL, addr, out)
    }

    fn dpcd_write(&self, addr: u32, data: &[u8]) -> bool {
        self.ensure_aux_a_power();
        self.dpcd_write_ch(DPA_AUX_CH_CTL, addr, data)
    }

    /// Reads one 128-byte EDID block at `offset` (`0x00` or `0x80`) over I2C-over-AUX.
    fn read_edid_block_aux(&self, ctl_reg: usize, offset: u8, buf: &mut [u8; 128]) -> bool {
        let mut reply = [0u8; 20];
        let set_off = [0x40u8, 0x00, 0x50, 0x00, offset];
        let mut ok = false;
        for _ in 0..8 {
            if let Some(n) = self.aux_xfer_regs(ctl_reg, &set_off, &mut reply) {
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
        let mut pos = 0usize;
        while pos < 128 {
            let chunk = (128 - pos).min(16);
            let hdr = if pos + chunk < 128 { 0x50u8 } else { 0x10u8 };
            let req = [hdr, 0x00, 0x50, (chunk - 1) as u8];
            let mut got = false;
            for _ in 0..10 {
                if let Some(n) = self.aux_xfer_regs(ctl_reg, &req, &mut reply) {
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
        buf.iter().fold(0u8, |acc, &b| acc.wrapping_add(b)) == 0
    }

    /// Parses EDID 1.4 Display Range Limits descriptor (`0x00 0x00 0x00 0xfd`) for VRR `(min_hz, max_hz)`.
    fn edid_vrr_range(edid: &[u8]) -> Option<(u16, u16)> {
        if edid.len() < 128 {
            return None;
        }
        // Only treat continuous-frequency monitors (EDID 1.4 byte 24 bit 0) as VRR-capable.
        if (edid[24] & 0x01) == 0 {
            return None;
        }
        for i in 0..4 {
            let off = 54 + i * 18;
            if edid[off] == 0 && edid[off + 1] == 0 && edid[off + 2] == 0 && edid[off + 3] == 0xfd {
                let flags = edid[off + 4];
                let min_v = edid[off + 5] as u16 + if (flags & 0x01) != 0 { 255 } else { 0 };
                let max_v = edid[off + 6] as u16 + if (flags & 0x02) != 0 { 255 } else { 0 };
                if min_v >= 24 && max_v > min_v && max_v <= 500 {
                    return Some((min_v, max_v));
                }
            }
        }
        None
    }

    /// Reads 128-byte EDID over DP AUX CH A (eDP-1).
    fn read_edid_aux(&mut self, out: &mut [u8; 256]) -> usize {
        if let Some(cached) = self.cached_edp_edid {
            out[..128].copy_from_slice(&cached);
            self.pipes[0].vrr_range = Self::edid_vrr_range(&cached);
            return 128;
        }
        self.ensure_aux_a_power();
        let mut buf = [0u8; 128];
        const EDID_HDR: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];
        if !self.read_edid_block_aux(DPA_AUX_CH_CTL, 0x00, &mut buf) || buf[..8] != EDID_HDR {
            return 0;
        }
        self.cached_edp_edid = Some(buf);
        self.pipes[0].vrr_range = Self::edid_vrr_range(&buf);
        out[..128].copy_from_slice(&buf);
        128
    }

    /// Returns `true` if the CEA-861 EDID extension block advertises Basic Audio
    /// or contains a Short Audio Descriptor (Audio Data Block, tag 1).
    fn edid_has_audio(edid: &[u8]) -> bool {
        if edid.len() < 256 || edid[128] != 0x02 {
            return false;
        }
        let ext = &edid[128..256];
        // Byte 3 bit 6 = Basic Audio supported.
        if (ext[3] & 0x40) != 0 {
            return true;
        }
        let dtd_off = (ext[2] as usize).min(127);
        let mut pos = 4usize;
        while pos < dtd_off {
            let hdr = ext[pos];
            let tag = (hdr >> 5) & 0x7;
            let len = (hdr & 0x1f) as usize;
            if tag == 1 && len > 0 {
                return true;
            }
            pos = pos.saturating_add(1 + len);
        }
        false
    }

    /// Reads 128 or 256 bytes of EDID over USB-C Type-C DP AUX for `tc` (`0` = TC1, `1` = TC2).
    fn read_edid_tc_dp(&mut self, tc: usize, out: &mut [u8; 256]) -> usize {
        if !self.tc_port_connected(tc) || self.tc_phy_connect(tc).is_none() {
            return 0;
        }
        let ctl_reg = DP_AUX_CTL_TC1 + tc * 0x100;
        const EDID_HDR: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];
        let mut blk0 = [0u8; 128];
        if !self.read_edid_block_aux(ctl_reg, 0x00, &mut blk0) || blk0[..8] != EDID_HDR {
            return 0;
        }
        out[..128].copy_from_slice(&blk0);
        let mut len = 128usize;
        if blk0[126] >= 1 {
            let mut blk1 = [0u8; 128];
            if self.read_edid_block_aux(ctl_reg, 0x80, &mut blk1) {
                out[128..256].copy_from_slice(&blk1);
                len = 256;
            }
        }
        if 2 + tc < NUM_PIPES {
            self.pipes[2 + tc].has_audio = Self::edid_has_audio(&out[..len]);
            self.pipes[2 + tc].vrr_range = Self::edid_vrr_range(&out[..len]);
        }
        len
    }

    /// Clears a wedged or NAK'd GMBUS controller back to idle.
    fn gmbus_reset(&self) {
        self.wr(GMBUS1, GMBUS_SW_CLR_INT);
        self.wr(GMBUS1, 0);
        self.wr(GMBUS0, 0);
        self.wr(GMBUS2, GMBUS_INUSE);
    }

    /// Performs a PCH GMBUS I2C indexed read (`len` bytes from `addr` at `offset`) on `pin`.
    /// Follows Intel's two-phase sequence: `INDEX | WAIT` transfer -> wait `HW_WAIT_PHASE` -> `STOP`.
    fn gmbus_read(&self, pin: u32, addr: u8, offset: u8, out: &mut [u8]) -> bool {
        if out.is_empty() || out.len() > 256 {
            return false;
        }
        self.ensure_core_power_wells();
        self.gmbus_reset();
        self.wr(GMBUS5, 0);
        self.wr(GMBUS0, pin); // 100 kHz = 0 << 8

        let cmd = GMBUS_SW_RDY
            | GMBUS_CYCLE_INDEX
            | GMBUS_CYCLE_WAIT
            | ((out.len() as u32) << 16)
            | ((offset as u32) << 8)
            | ((addr as u32) << 1)
            | 1; // READ
        self.wr(GMBUS1, cmd);

        let mut pos = 0usize;
        while pos < out.len() {
            let mut ready = false;
            for _ in 0..500 {
                let st = self.rd(GMBUS2);
                if (st & GMBUS_SATOER) != 0 {
                    self.gmbus_reset();
                    return false;
                }
                if (st & GMBUS_HW_RDY) != 0 {
                    ready = true;
                    break;
                }
                fsleep(Delta::from_micros(100));
            }
            if !ready {
                self.gmbus_reset();
                return false;
            }
            let word = self.rd(GMBUS3);
            for b in 0..4 {
                if pos < out.len() {
                    out[pos] = ((word >> (8 * b)) & 0xff) as u8;
                    pos += 1;
                }
            }
        }
        let _ = self.wait_bits(GMBUS2, GMBUS_HW_WAIT_PHASE, GMBUS_HW_WAIT_PHASE, 20);
        self.wr(GMBUS1, GMBUS_CYCLE_STOP | GMBUS_SW_RDY);
        let _ = self.wait_bits(GMBUS2, GMBUS_ACTIVE, 0, 20);
        self.wr(GMBUS0, 0);
        self.wr(GMBUS2, GMBUS_INUSE);
        true
    }

    /// Writes a single register over PCH GMBUS I2C (used for HDMI 2.0 SCDC scrambling >340 MHz).
    fn gmbus_write_byte(&self, pin: u32, addr: u8, reg: u8, val: u8) -> bool {
        self.ensure_core_power_wells();
        self.gmbus_reset();
        self.wr(GMBUS5, 0);
        self.wr(GMBUS0, pin);
        self.wr(GMBUS3, val as u32);
        let cmd = GMBUS_SW_RDY
            | GMBUS_CYCLE_INDEX
            | GMBUS_CYCLE_WAIT
            | (1u32 << 16)
            | ((reg as u32) << 8)
            | ((addr as u32) << 1);
        self.wr(GMBUS1, cmd);
        let ok = self.wait_bits(GMBUS2, GMBUS_HW_WAIT_PHASE, GMBUS_HW_WAIT_PHASE, 20)
            && (self.rd(GMBUS2) & GMBUS_SATOER) == 0;
        if ok {
            self.wr(GMBUS1, GMBUS_CYCLE_STOP | GMBUS_SW_RDY);
            let _ = self.wait_bits(GMBUS2, GMBUS_ACTIVE, 0, 20);
            self.wr(GMBUS0, 0);
            self.wr(GMBUS2, GMBUS_INUSE);
        } else {
            self.gmbus_reset();
        }
        ok
    }

    /// Checks live connection status of `HDMI-A-1` (DDI B HPD pin + GMBUS fallback).
    fn hdmi_b_connected(&self) -> bool {
        if (self.rd(SDEISR) & SDE_DDI_B_HPD) != 0 {
            return true;
        }
        let mut hdr = [0u8; 8];
        const EDID_HDR: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];
        self.gmbus_read(GMBUS_PIN_DDI_B, 0x50, 0x00, &mut hdr) && hdr == EDID_HDR
    }

    /// Reads 128 or 256 bytes of EDID from `HDMI-A-1` over PCH GMBUS Pin 2 (DDI B).
    fn read_edid_hdmi_b(&mut self, out: &mut [u8; 256]) -> usize {
        const EDID_HDR: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];
        let mut blk0 = [0u8; 128];
        if !self.gmbus_read(GMBUS_PIN_DDI_B, 0x50, 0x00, &mut blk0) {
            return 0;
        }
        let sum0 = blk0.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        if blk0[..8] != EDID_HDR || sum0 != 0 {
            return 0;
        }
        out[..128].copy_from_slice(&blk0);
        let mut len = 128usize;
        if blk0[126] >= 1 {
            let mut blk1 = [0u8; 128];
            if self.gmbus_read(GMBUS_PIN_DDI_B, 0x50, 0x80, &mut blk1) {
                let sum1 = blk1.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
                if sum1 == 0 {
                    out[128..256].copy_from_slice(&blk1);
                    len = 256;
                }
            }
        }
        self.pipes[1].has_audio = Self::edid_has_audio(&out[..len]);
        len
    }

    /// Programs Gen12 Y-tiled watermarks (levels 0..7 + transition WM) for one plane.
    fn program_plane_wms(
        &self,
        pipe: usize,
        wm_base: usize,
        wm_trans_reg: usize,
        ddb_blocks: u32,
        bpp_bytes: u32,
    ) {
        if ddb_blocks < 8 {
            for i in 0..8usize {
                self.wr(wm_base + i * 4, 0);
            }
            self.wr(wm_trans_reg, 0);
            return;
        }
        let mode = &self.pipes[pipe].mode;
        let hdisp = (mode.hdisplay as u32).max(640);
        let htot = (mode.htotal as u32).max(hdisp + 16);
        let clk_khz = mode.clock_khz.max(25_000);
        let blocks_per_line = (hdisp * bpp_bytes).div_ceil(512).max(1);
        let y_min_lines = 4u32;
        let y_tile_min = y_min_lines * blocks_per_line;

        let calc_level = |lat_us: u32, prev_b: u32, prev_l: u32| -> Option<(u32, u32)> {
            let raw_lines = ((lat_us as u64) * (clk_khz as u64)).div_ceil((htot as u64) * 1000).max(1) as u32;
            let y_lines = raw_lines.div_ceil(y_min_lines) * y_min_lines;
            let blocks = (y_lines * blocks_per_line + 1).max(prev_b);
            let lines = y_lines.max(prev_l);
            let extra_lines = if (lines % y_min_lines) == 0 {
                y_min_lines
            } else {
                y_min_lines * 2 - (lines % y_min_lines)
            };
            let min_ddb_alloc = ((lines + extra_lines) * blocks_per_line).max(blocks) + 1;
            if lines <= 31 && min_ddb_alloc <= ddb_blocks && blocks < ddb_blocks {
                Some((blocks, lines))
            } else {
                None
            }
        };

        let mut prev_blocks = 0u32;
        let mut prev_lines = 0u32;
        let mut wm0_blocks = y_tile_min + 1;
        let mut wm_regs = [0u32; 8];
        for level in 0..8usize {
            let lat_us = self.wm_latency_us[level] as u32;
            if level > 0 && lat_us == 0 {
                wm_regs[level] = 0;
                continue;
            }
            let chosen = if level == 0 && self.sagv_block_time_us > 0 {
                calc_level(lat_us.max(4) + self.sagv_block_time_us, 0, 0)
                    .or_else(|| calc_level(lat_us.max(4), 0, 0))
            } else {
                calc_level(lat_us.max(4), prev_blocks, prev_lines)
            };
            if let Some((blocks, lines)) = chosen {
                wm_regs[level] = (1u32 << 31) | ((lines & 0x1fff) << 14) | (blocks & 0xfff);
                prev_blocks = blocks;
                prev_lines = lines;
                if level == 0 {
                    wm0_blocks = blocks;
                }
            } else if level == 0 {
                // BSpec requires WM0 to always remain enabled on active planes; clamp to DDB floor.
                let fb_blocks = (y_tile_min + 1).min(ddb_blocks - 1).max(1);
                wm_regs[0] = (1u32 << 31) | ((y_min_lines & 0x1fff) << 14) | (fb_blocks & 0xfff);
                prev_blocks = fb_blocks;
                prev_lines = y_min_lines;
                wm0_blocks = fb_blocks;
            } else {
                wm_regs[level] = 0;
            }
        }
        for (i, &wm) in wm_regs.iter().enumerate() {
            self.wr(wm_base + i * 4, wm);
        }

        let trans_blocks = (wm0_blocks.saturating_sub(1)).max(2 * y_tile_min) + 14 + 1;
        let wm_trans = if trans_blocks + 1 <= ddb_blocks {
            (1u32 << 31) | (trans_blocks & 0xfff)
        } else {
            0
        };
        self.wr(wm_trans_reg, wm_trans);
    }

    fn program_pipe_watermarks_and_ddb(&self, pipe: usize) {
        // Intel TGL 4-pipe DBUF allocation (matches Linux `tgl_allowed_dbufs`):
        // - Slice 0 (blocks 0..1023): Pipe A (0..511) & Pipe B (512..1023)
        // - Slice 1 (blocks 1024..2047):
        //     * When Pipe D is off: Pipe C gets the full Slice 1 (1008 non-cursor + 16 cur)
        //     * When Pipe D is active: Pipe C (1024..1535) & Pipe D (1536..2047) split Slice 1.
        let (base, total_non_cur, cur_ddb) = if pipe < 2 {
            let s0 = (self.rd(DBUF_CTL_S0) & !DBUF_TRACKER_STATE_SERVICE_MASK)
                | DBUF_TRACKER_STATE_SERVICE_8;
            self.wr(DBUF_CTL_S0, s0 | (1 << 31));
            let _ = self.wait_bits(DBUF_CTL_S0, 1 << 30, 1 << 30, 10);
            if pipe == 0 {
                (0x0000u32, 496u32, 0x01ff_01f0u32)
            } else {
                (0x0200u32, 496u32, 0x03ff_03f0u32)
            }
        } else {
            let s1 = (self.rd(DBUF_CTL_S1) & !DBUF_TRACKER_STATE_SERVICE_MASK)
                | DBUF_TRACKER_STATE_SERVICE_8;
            self.wr(DBUF_CTL_S1, s1 | (1 << 31));
            let _ = self.wait_bits(DBUF_CTL_S1, 1 << 30, 1 << 30, 10);
            if pipe == 2 && !self.pipes[3].enabled {
                (0x0400u32, 1008u32, 0x07ff_07f0u32)
            } else if pipe == 2 {
                (0x0400u32, 496u32, 0x05ff_05f0u32)
            } else {
                (0x0600u32, 496u32, 0x07ff_07f0u32)
            }
        };

        let pack_ddb = |start: u32, count: u32| -> u32 {
            if count == 0 { 0 } else { ((start + count - 1) << 16) | start }
        };

        let (pri_blocks, ovl_blocks, y_blocks) = if !self.pipes[pipe].overlay_active {
            (total_non_cur, 0u32, 0u32)
        } else if self.pipes[pipe].overlay_planar {
            let pri = (total_non_cur * 52) / 100;
            let ovl = (total_non_cur * 20) / 100;
            (pri, ovl, total_non_cur - pri - ovl)
        } else {
            let pri = (total_non_cur * 58) / 100;
            (pri, total_non_cur - pri, 0u32)
        };

        self.wr(pipe_reg(PLANE_BUF_CFG_1_A, pipe), pack_ddb(base, pri_blocks));
        self.wr(pipe_reg(PLANE_BUF_CFG_2_A, pipe), pack_ddb(base + pri_blocks, ovl_blocks));
        self.wr(pipe_reg(PLANE_BUF_CFG_6_A, pipe), pack_ddb(base + pri_blocks + ovl_blocks, y_blocks));
        self.wr(pipe_reg(CUR_BUF_CFG_A, pipe), cur_ddb);

        self.program_plane_wms(
            pipe,
            pipe_reg(PLANE_WM_1_A_0, pipe),
            pipe_reg(PLANE_WM_TRANS_1_A, pipe),
            pri_blocks,
            4,
        );
        self.program_plane_wms(
            pipe,
            pipe_reg(PLANE_WM_2_A_0, pipe),
            pipe_reg(PLANE_WM_TRANS_2_A, pipe),
            ovl_blocks,
            if self.pipes[pipe].overlay_planar { 2 } else { 4 },
        );
        self.program_plane_wms(
            pipe,
            pipe_reg(PLANE_WM_6_A_0, pipe),
            pipe_reg(PLANE_WM_TRANS_6_A, pipe),
            y_blocks,
            2,
        );
        self.wr(pipe_reg(PLANE_COLOR_CTL_1_A, pipe), PLANE_COLOR_PLANE_GAMMA_DISABLE);

        // Cursor watermarks (max 12 blocks < 16-block cursor DBUF allocation).
        const CUR_WMS: [u32; 8] = [
            0x8000_4004,
            0x8000_8008,
            0x8000_8008,
            0x8000_c00c,
            0x8000_c00c,
            0x8000_c00c,
            0x8000_c00c,
            0x8000_c00c,
        ];
        let cur_wm_base = pipe_reg(CUR_WM_A_0, pipe);
        for (i, &wm) in CUR_WMS.iter().enumerate() {
            self.wr(cur_wm_base + i * 4, wm);
        }
        self.wr(pipe_reg(CUR_WM_TRANS_A, pipe), 0x8000_0004);
    }

    fn update_gamma_mode(&self, pipe: usize) {
        let mut mode = 0u32;
        if self.pipes[pipe].degamma_lut.is_some() {
            mode |= PRE_CSC_GAMMA_ENABLE;
        }
        if self.pipes[pipe].gamma_lut.is_some() {
            mode |= POST_CSC_GAMMA_ENABLE;
        }
        self.wr(GAMMA_MODE_A + pipe * 0x800, mode);
    }

    /// Programs or bypasses the 33-entry 16-bit hardware Degamma LUT (`PRE_CSC_GAMC`) for `pipe`.
    fn apply_degamma_lut(&self, pipe: usize, lut: Option<&[u16; 33]>) {
        if let Some(table) = lut {
            let idx_reg = PRE_CSC_GAMC_INDEX_A + pipe * 0x800;
            let data_reg = PRE_CSC_GAMC_DATA_A + pipe * 0x800;
            // Reset index to 0 before setting auto-increment (Intel GLK/ICL/TGL hardware quirk).
            self.wr(idx_reg, 0);
            self.wr(idx_reg, PRE_CSC_GAMC_AUTO_INCREMENT);
            for &entry in table.iter() {
                self.wr(data_reg, entry as u32);
            }
            // Clamp all 3 extended range entries (> 1.0) at 1.0 (`0x10000` in 0.16 fixed point;
            // ICL/TGL PRE_CSC_GAMC has 33 normal + 3 extended = 36 total entries).
            self.wr(data_reg, 0x1_0000);
            self.wr(data_reg, 0x1_0000);
            self.wr(data_reg, 0x1_0000);
            self.wr(idx_reg, 0);
        }
        self.update_gamma_mode(pipe);
    }

    /// Converts a DRM S31.32 CTM coefficient to Intel ILK/Gen12 16-bit floating CSC encoding
    /// (exact port of Linux `ilk_csc_convert_ctm`).
    fn encode_csc_coeff(input: u64) -> u16 {
        const CTM_COEFF_0_125: u64 = 1u64 << 29;
        const CTM_COEFF_0_25: u64 = 1u64 << 30;
        const CTM_COEFF_0_5: u64 = 1u64 << 31;
        const CTM_COEFF_1_0: u64 = 1u64 << 32;
        const CTM_COEFF_2_0: u64 = 1u64 << 33;
        const CTM_COEFF_4_0: u64 = 1u64 << 34;

        let fp = |coeff: u64, fbits: u32| -> u16 {
            let v = (coeff >> (32 - fbits - 3)) + 4;
            (v.min(0xfff) as u16) & 0xff8
        };

        let abs = (input & ((1u64 << 63) - 1)).min(CTM_COEFF_4_0 - 1);
        let sign = if (input >> 63) != 0 { 1u16 << 15 } else { 0 };
        let mag = if abs < CTM_COEFF_0_125 {
            (3 << 12) | fp(abs, 12)
        } else if abs < CTM_COEFF_0_25 {
            (2 << 12) | fp(abs, 11)
        } else if abs < CTM_COEFF_0_5 {
            (1 << 12) | fp(abs, 10)
        } else if abs < CTM_COEFF_1_0 {
            fp(abs, 9)
        } else if abs < CTM_COEFF_2_0 {
            (7 << 12) | fp(abs, 8)
        } else {
            (6 << 12) | fp(abs, 7)
        };
        sign | mag
    }

    /// Programs or bypasses the 3x3 hardware Pipe CSC matrix (`PIPE_CSC_COEFF_*`) for `pipe`.
    fn apply_ctm(&self, pipe: usize, ctm: Option<&[u64; 9]>) {
        let off = pipe * 0x100;
        match ctm {
            Some(m) => {
                let mut c = [0u16; 9];
                for i in 0..9 {
                    c[i] = Self::encode_csc_coeff(m[i]);
                }
                self.wr(PIPE_CSC_COEFF_RY_GY_A + off, ((c[0] as u32) << 16) | (c[1] as u32));
                self.wr(PIPE_CSC_COEFF_BY_A + off, (c[2] as u32) << 16);
                self.wr(PIPE_CSC_COEFF_RU_GU_A + off, ((c[3] as u32) << 16) | (c[4] as u32));
                self.wr(PIPE_CSC_COEFF_BU_A + off, (c[5] as u32) << 16);
                self.wr(PIPE_CSC_COEFF_RV_GV_A + off, ((c[6] as u32) << 16) | (c[7] as u32));
                self.wr(PIPE_CSC_COEFF_BV_A + off, (c[8] as u32) << 16);
                self.wr(PIPE_CSC_PREOFF_HI_A + off, 0);
                self.wr(PIPE_CSC_PREOFF_ME_A + off, 0);
                self.wr(PIPE_CSC_PREOFF_LO_A + off, 0);
                self.wr(PIPE_CSC_POSTOFF_HI_A + off, 0);
                self.wr(PIPE_CSC_POSTOFF_ME_A + off, 0);
                self.wr(PIPE_CSC_POSTOFF_LO_A + off, 0);
                self.wr(PIPE_CSC_MODE_A + off, ICL_CSC_ENABLE);
            }
            None => {
                self.wr(PIPE_CSC_MODE_A + off, 0);
            }
        }
    }

    /// Programs or bypasses the 256-entry 8-bit hardware Gamma LUT (`LGC_PALETTE`) for `pipe`.
    fn apply_gamma_lut(&self, pipe: usize, lut: Option<&[u32; 256]>) {
        if let Some(table) = lut {
            let pal_base = LGC_PALETTE_A + pipe * 0x800;
            for (i, &entry) in table.iter().enumerate() {
                self.wr(pal_base + i * 4, entry & 0x00ff_ffff);
            }
        }
        self.update_gamma_mode(pipe);
    }

    /// Programs or disables CTA-861.3 Static HDR Metadata InfoFrame / DP GMP SDP on `pipe`.
    fn apply_hdr_metadata(&self, pipe: usize, payload: Option<&[u8; 26]>) {
        if pipe == 0 || pipe >= NUM_PIPES {
            return;
        }
        let dip_ctl = pipe_reg(HSW_VIDEO_DIP_CTL_A, pipe);
        let ctl = self.rd(dip_ctl);
        self.wr(dip_ctl, ctl & !VIDEO_DIP_ENABLE_DRM_GLK);
        if let Some(pb) = payload {
            let mut frame = [0u8; 32];
            if pipe == 1 {
                // HDMI Dynamic Range and Mastering InfoFrame (Type 0x87, Version 1, Length 26).
                frame[0] = 0x87;
                frame[1] = 0x01;
                frame[2] = 26;
                frame[3] = 0x00;
                let sum = frame[0]
                    .wrapping_add(frame[1])
                    .wrapping_add(frame[2])
                    .wrapping_add(pb.iter().fold(0u8, |acc, &b| acc.wrapping_add(b)));
                frame[4] = 0u8.wrapping_sub(sum);
                frame[5..31].copy_from_slice(pb);
            } else {
                // DisplayPort 1.4 Dynamic Range and Mastering SDP (HB0=0, HB1=0x87, HB2=0x1d, HB3=0x13).
                frame[0] = 0x00;
                frame[1] = 0x87;
                frame[2] = 0x1d;
                frame[3] = 0x13;
                frame[4] = 0x01; // Version 1
                frame[5] = 26; // Length 26
                frame[6..32].copy_from_slice(pb);
            }
            let data_reg = pipe_reg(GLK_VIDEO_DIP_DRM_DATA_A, pipe);
            for i in 0..8 {
                let word = u32::from_le_bytes([
                    frame[i * 4],
                    frame[i * 4 + 1],
                    frame[i * 4 + 2],
                    frame[i * 4 + 3],
                ]);
                self.wr(data_reg + i * 4, word);
            }
            self.wr(dip_ctl, (ctl & !VIDEO_DIP_ENABLE_DRM_GLK) | VIDEO_DIP_ENABLE_DRM_GLK);
            let _ = self.rd(dip_ctl);
        }
    }

    /// Enables or disables Tiger Lake Variable Refresh Rate (VRR / Adaptive Sync) on `pipe`.
    fn apply_vrr(&self, pipe: usize, enabled: bool) {
        if pipe == 1 || pipe >= NUM_PIPES {
            return;
        }
        let ctl_reg = pipe_reg(TRANS_VRR_CTL_A, pipe);
        let push_reg = pipe_reg(TRANS_PUSH_A, pipe);
        if !enabled {
            self.wr(ctl_reg, 0);
            self.wr(push_reg, 0);
            return;
        }
        let Some((min_hz, _max_hz)) = self.pipes[pipe].vrr_range else {
            return;
        };
        let mode = &self.pipes[pipe].mode;
        let htot = (mode.htotal as u64).max(1);
        let vtot = (mode.vtotal as u32).max(mode.vdisplay as u32 + 4);
        let vmin = vtot.saturating_sub(1);
        let denom = htot.saturating_mul((min_hz as u64).max(1)).max(1);
        let max_vtotal = (((mode.clock_khz as u64) * 1000) / denom)
            .clamp(vtot as u64, 65_535) as u32;
        let vmax = max_vtotal.saturating_sub(1);
        let pipeline_full = (vtot.saturating_sub(mode.vdisplay as u32)).clamp(2, 255);

        self.wr(pipe_reg(TRANS_VRR_VMIN_A, pipe), vmin);
        self.wr(pipe_reg(TRANS_VRR_VMAX_A, pipe), vmax);
        self.wr(pipe_reg(TRANS_VRR_FLIPLINE_A, pipe), vmin);
        self.wr(push_reg, TRANS_PUSH_EN);
        self.wr(
            ctl_reg,
            VRR_CTL_VRR_ENABLE
                | VRR_CTL_IGN_MAX_SHIFT
                | VRR_CTL_FLIP_LINE_EN
                | ((pipeline_full & 0xff) << 3)
                | VRR_CTL_PIPELINE_FULL_OVERRIDE,
        );
    }

    /// Disables Pipe A Frame Buffer Compression cleanly.
    fn disable_fbc(&mut self) {
        if self.fbc_active {
            self.wr(ILK_DPFC_CONTROL_A, 0);
            self.wr(GLK_FBC_STRIDE_A, 0);
            self.fbc_active = false;
            self.fbc_dims = (0, 0, 0);
        }
    }

    /// Enables or disables Pipe A FBC based on active primary plane format, tiling, and overlay state.
    fn update_fbc_pipe_a(&mut self, lp: &LastPlane) {
        let (_, _, is_ccs) = Self::resolve_tiling(&lp.bo, lp.modifier);
        let tiled = lp.modifier == MOD_INTEL_X_TILED
            || lp.modifier == MOD_INTEL_Y_TILED
            || (lp.modifier == 0 && matches!(lp.bo.tiling(), 1 | 2));
        let eligible = self.fbc_cfb_ready
            && self.pipes[0].enabled
            && !self.pipes[0].overlay_active
            && !lp.bo.is_dumb()
            && tiled
            && !is_ccs
            && lp.format != FORMAT_XRGB2101010
            && lp.width <= 2560
            && lp.height <= 1440;
        if !eligible {
            self.disable_fbc();
            return;
        }
        let dims = (lp.width, lp.height, lp.pitch);
        if self.fbc_active {
            if self.fbc_dims == dims {
                // BSpec forbids modifying `ILK_DPFC_CB_BASE` while FBC is enabled;
                // hardware automatically nukes/recompresses on `PLANE_SURF_1_A` flips.
                return;
            }
            self.disable_fbc();
        }
        let chicken = self.rd(ILK_DPFC_CHICKEN_A);
        self.wr(
            ILK_DPFC_CHICKEN_A,
            chicken | DPFC_CHICKEN_COMP_DUMMY_PIXEL | DPFC_NUKE_ON_ANY_MODIFICATION,
        );
        self.wr(ILK_DPFC_CB_BASE_A, FBC_CFB_STOLEN_OFFSET);
        self.wr(GLK_FBC_STRIDE_A, 0);
        self.wr(ILK_DPFC_CONTROL_A, DPFC_CTL_EN);
        self.fbc_active = true;
        self.fbc_dims = dims;
    }

    /// Enables eDP PSR1 on Transcoder A if explicitly enabled, panel supports PSR1, and VRR is off.
    fn enable_edp_psr1(&mut self) {
        if !self.psr_enabled
            || !self.psr_supported
            || !self.pipes[0].enabled
            || self.pipes[0].vrr_enabled
            || self.psr_active
        {
            return;
        }
        if !self.dpcd_write(0x170, &[0x01]) {
            return;
        }
        let dip_ctl = self.rd(HSW_VIDEO_DIP_CTL_A);
        self.wr(HSW_VIDEO_DIP_CTL_A, dip_ctl | VIDEO_DIP_ENABLE_VSC_HSW);
        // Mask LPSP/MEMUP/HPD/MAX_SLEEP while keeping HW flip/cursor exit unmasked.
        self.wr(EDP_PSR_DEBUG_A, EDP_PSR_DEBUG_MASK_TGL);
        self.wr(EDP_PSR_CTL_A, EDP_PSR_ENABLE | 6);
        self.psr_active = true;
    }

    /// Disables eDP PSR1 on Transcoder A and waits for PSR state machine to return to idle.
    fn disable_edp_psr1(&mut self) {
        if !self.psr_active {
            return;
        }
        self.wr(EDP_PSR_CTL_A, 0);
        let _ = self.wait_bits(EDP_PSR_STATUS_A, EDP_PSR_STATUS_STATE_MASK, 0, 50);
        let dip_ctl = self.rd(HSW_VIDEO_DIP_CTL_A);
        self.wr(HSW_VIDEO_DIP_CTL_A, dip_ctl & !VIDEO_DIP_ENABLE_VSC_HSW);
        let _ = self.dpcd_write(0x170, &[0x00]);
        self.psr_active = false;
    }

    /// Configures Tiger Lake dual-engine VESA DSC 1.1 (8 bpc, 8 bpp, 2 slices) on Pipe B/C/D
    /// using exact Gen12 `ICL_DSC0/1_PPS_*`, `RC_BUF_THRESH_*`, and `RC_RANGE_PARAMETERS_*`
    /// layouts, and transmits the 128-byte DSC PPS Secondary Data Packet over DisplayPort.
    fn enable_vdsc(&mut self, pipe: usize, aux_ctl: usize, mode: &ModeTiming) {
        if pipe == 0 || pipe >= NUM_PIPES {
            return;
        }
        let pic_w = mode.hdisplay as u32;
        let pic_h = mode.vdisplay as u32;
        let half_w = (pic_w / 2).max(16);
        let slice_w = half_w; // 2 slices per line -> 1 slice per VDSC engine
        let slice_h = if pic_h % 8 == 0 { 8u32 } else { 4u32 };
        let bpp_x16 = 8u32 << 4; // 8.0 bpp (3:1 visual-lossless compression)
        let chunk_size = slice_w; // 8 bpp -> 1 byte per pixel
        let init_xmit_delay = 512u32;
        let init_dec_delay = 526u32;
        let init_scale_val = 32u32;
        let scale_dec_int = (slice_w / 3).div_ceil(16).max(1);
        let first_line_bpg_ofs = 12u32;
        let nfl_bpg_ofs = (first_line_bpg_ofs << 11).div_ceil(slice_h.saturating_sub(1).max(1));
        let slice_bpg_ofs = ((6144u32 - 2048) << 11).div_ceil((slice_w * slice_h).max(1));
        let init_offset = 6144u32;
        let final_offset = 4336u32;
        let rc_model_size = 8192u32;
        let final_scale = (8 * rc_model_size) / (rc_model_size - final_offset);
        let scale_inc_int = if final_scale > 9 {
            ((final_offset << 11) / ((nfl_bpg_ofs + slice_bpg_ofs) * (final_scale - 9))).min(0xffff)
        } else {
            0
        };

        // Standard VESA DSC 1.1 8 bpc / 8 bpp rate-control tables.
        const RC_BUF_THRESH: [u8; 14] = [14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126];
        const RC_RANGES: [(u8, u8, i8); 15] = [
            (0, 4, 2),
            (0, 4, 0),
            (1, 5, 0),
            (1, 6, -2),
            (3, 7, -4),
            (3, 7, -6),
            (3, 7, -8),
            (3, 8, -8),
            (3, 9, -8),
            (3, 10, -10),
            (5, 11, -10),
            (5, 12, -12),
            (5, 13, -12),
            (7, 13, -12),
            (13, 15, -12),
        ];

        // Build standard 128-byte VESA DSC 1.1 PPS packet.
        let mut pps = [0u8; 128];
        pps[0] = 0x11; // DSC v1.1
        pps[3] = (8 << 4) | 9; // 8 bpc, 9-bit linebuf
        pps[4] = 0x30 | ((bpp_x16 >> 8) as u8 & 0x03); // block_pred_en | convert_rgb
        pps[5] = (bpp_x16 & 0xff) as u8;
        pps[6..8].copy_from_slice(&(pic_h as u16).to_be_bytes());
        pps[8..10].copy_from_slice(&(pic_w as u16).to_be_bytes());
        pps[10..12].copy_from_slice(&(slice_h as u16).to_be_bytes());
        pps[12..14].copy_from_slice(&(slice_w as u16).to_be_bytes());
        pps[14..16].copy_from_slice(&(chunk_size as u16).to_be_bytes());
        pps[16..18].copy_from_slice(&(init_xmit_delay as u16).to_be_bytes());
        pps[18..20].copy_from_slice(&(init_dec_delay as u16).to_be_bytes());
        pps[21] = init_scale_val as u8;
        pps[22..24].copy_from_slice(&(scale_inc_int as u16).to_be_bytes());
        pps[24..26].copy_from_slice(&(scale_dec_int as u16).to_be_bytes());
        pps[27] = first_line_bpg_ofs as u8;
        pps[28..30].copy_from_slice(&(nfl_bpg_ofs as u16).to_be_bytes());
        pps[30..32].copy_from_slice(&(slice_bpg_ofs as u16).to_be_bytes());
        pps[32..34].copy_from_slice(&(init_offset as u16).to_be_bytes());
        pps[34..36].copy_from_slice(&(final_offset as u16).to_be_bytes());
        pps[36] = 3; // flatness_min_qp
        pps[37] = 12; // flatness_max_qp
        pps[38..40].copy_from_slice(&(rc_model_size as u16).to_be_bytes());
        pps[40] = 6; // rc_edge_factor
        pps[41] = 11; // rc_quant_incr_limit0
        pps[42] = 11; // rc_quant_incr_limit1
        pps[43] = 0x33; // rc_tgt_offset_hi=3, lo=3
        pps[44..58].copy_from_slice(&RC_BUF_THRESH);
        for (i, &(min_q, max_q, bpg)) in RC_RANGES.iter().enumerate() {
            let wire: u16 = (((min_q as u16) & 0x1f) << 11)
                | (((max_q as u16) & 0x1f) << 6)
                | ((bpg as u8 as u16) & 0x3f);
            pps[58 + i * 2..60 + i * 2].copy_from_slice(&wire.to_be_bytes());
        }

        // Enable sink DSC via DPCD 0x160.
        let _ = self.dpcd_write_ch(aux_ctl, 0x160, &[0x01]);

        // Program both Tiger Lake VDSC engines (VDSC0 + VDSC1) on Pipe B/C/D per `intel_vdsc.c`.
        let pipe_off = (pipe - 1) * 0x200;
        let write_pps = |idx: usize, val: u32| {
            self.wr(ICL_DSC0_PPS_0_PB + pipe_off + idx * 4, val);
            self.wr(ICL_DSC1_PPS_0_PB + pipe_off + idx * 4, val);
        };
        // PPS 0..10 + PPS 16
        write_pps(0, 1 | (1 << 4) | (8 << 8) | (9 << 12) | (1 << 16) | (1 << 17));
        write_pps(1, bpp_x16 & 0x3ff);
        write_pps(2, (half_w << 16) | (pic_h & 0xffff));
        write_pps(3, (slice_w << 16) | (slice_h & 0xffff));
        write_pps(4, (init_dec_delay << 16) | (init_xmit_delay & 0x3ff));
        write_pps(5, ((scale_dec_int & 0xfff) << 16) | (scale_inc_int & 0xffff));
        write_pps(6, (init_scale_val & 0x3f) | ((first_line_bpg_ofs & 0x1f) << 8) | (3 << 16) | (12 << 24));
        write_pps(7, (nfl_bpg_ofs << 16) | (slice_bpg_ofs & 0xffff));
        write_pps(8, (init_offset << 16) | (final_offset & 0xffff));
        write_pps(9, (rc_model_size & 0xffff) | (6 << 16));
        write_pps(10, 11 | (11 << 8) | (3 << 16) | (3 << 20));
        let slice_rows = (pic_h / slice_h).min(0xfff);
        write_pps(16, (chunk_size & 0xffff) | (1 << 16) | (slice_rows << 20));

        // Program `ICL_DSC0/1_RC_BUF_THRESH_0/1` (4 dwords, 14 threshold bytes).
        let mut thresh_dw = [0u32; 4];
        for (i, &t) in RC_BUF_THRESH.iter().enumerate() {
            thresh_dw[i / 4] |= (t as u32) << ((i % 4) * 8);
        }
        for (i, &w) in thresh_dw.iter().enumerate() {
            self.wr(ICL_DSC0_RC_BUF_THRESH_0_PB + pipe_off + i * 4, w);
            self.wr(ICL_DSC1_RC_BUF_THRESH_0_PB + pipe_off + i * 4, w);
        }

        // Program `ICL_DSC0/1_RC_RANGE_PARAMETERS_0..3` (8 dwords, 15 range entries).
        let mut range_dw = [0u32; 8];
        for (i, &(min_q, max_q, bpg)) in RC_RANGES.iter().enumerate() {
            let entry = (((bpg as u8 as u32) & 0x3f) << 10)
                | (((max_q as u32) & 0x1f) << 5)
                | ((min_q as u32) & 0x1f);
            range_dw[i / 2] |= entry << ((i % 2) * 16);
        }
        for (i, &w) in range_dw.iter().enumerate() {
            self.wr(ICL_DSC0_RC_RANGE_PARAM_0_PB + pipe_off + i * 4, w);
            self.wr(ICL_DSC1_RC_RANGE_PARAM_0_PB + pipe_off + i * 4, w);
        }

        // Transmit 4-byte DP SDP header [0x00, 0x10, 0x7f, 0x00] + 128-byte PPS via DIP.
        let dip_ctl = pipe_reg(HSW_VIDEO_DIP_CTL_A, pipe);
        let pps_data = pipe_reg(ICL_VIDEO_DIP_PPS_DATA_A, pipe);
        let ctl = self.rd(dip_ctl);
        self.wr(dip_ctl, ctl & !VIDEO_DIP_ENABLE_PPS_ICL);
        self.wr(pps_data, u32::from_le_bytes([0x00, 0x10, 0x7f, 0x00]));
        for i in 0..32usize {
            let word = u32::from_le_bytes([
                pps[i * 4],
                pps[i * 4 + 1],
                pps[i * 4 + 2],
                pps[i * 4 + 3],
            ]);
            self.wr(pps_data + (i + 1) * 4, word);
        }
        self.wr(dip_ctl, (ctl & !VIDEO_DIP_ENABLE_PPS_ICL) | VIDEO_DIP_ENABLE_PPS_ICL);

        self.wr(ICL_PIPE_DSS_CTL1_PB + pipe_off, DSS_JOINER_ENABLE);
        self.wr(ICL_PIPE_DSS_CTL2_PB + pipe_off, DSS_VDSC0_ENABLE | DSS_VDSC1_ENABLE);
        self.pipes[pipe].dsc_enabled = true;
    }

    fn disable_vdsc(&mut self, pipe: usize) {
        if pipe == 0 || pipe >= NUM_PIPES || !self.pipes[pipe].dsc_enabled {
            return;
        }
        let pipe_off = (pipe - 1) * 0x200;
        self.wr(ICL_PIPE_DSS_CTL2_PB + pipe_off, 0);
        self.wr(ICL_PIPE_DSS_CTL1_PB + pipe_off, 0);
        let dip_ctl = pipe_reg(HSW_VIDEO_DIP_CTL_A, pipe);
        let ctl = self.rd(dip_ctl);
        self.wr(dip_ctl, ctl & !VIDEO_DIP_ENABLE_PPS_ICL);
        if pipe >= 2 {
            let aux_ctl = DP_AUX_CTL_TC1 + (pipe - 2) * 0x100;
            let _ = self.dpcd_write_ch(aux_ctl, 0x160, &[0x00]);
            let _ = self.dpcd_write_ch(aux_ctl, 0x120, &[0x00]);
        }
        self.pipes[pipe].dsc_enabled = false;
    }

    /// Emits a standard HDMI AVI InfoFrame (Version 2, RGB Full Range, 16:9) on Pipe B.
    ///
    /// Intel HSW+ `HSW_TVIDEO_DIP_AVI_DATA` expects a 4-byte header `[type, ver, len, ecc=0]`
    /// followed by `[checksum, PB1..PB13]` and requires writing all 8 dwords (32 bytes) so
    /// hardware calculates the packet ECC cleanly.
    fn program_hdmi_avi_infoframe(&self, mode: &ModeTiming) {
        let mut frame = [0u8; 32];
        frame[0] = 0x82; // HB0: HDMI InfoFrame type = AVI
        frame[1] = 0x02; // HB1: Version 2
        frame[2] = 0x0d; // HB2: Length = 13 bytes
        frame[3] = 0x00; // ECC placeholder (hardware computes)
        // PB1 (frame[5]): RGB (Y=00), Active Format valid (A=1 -> 0x10), no bar/scan
        frame[5] = 0x10;
        // PB2 (frame[6]): Colorimetry=0, Picture Aspect Ratio=16:9 (0x20) or 4:3 (0x10), Active=same (0x08)
        let ar = if (mode.hdisplay as u32) * 3 > (mode.vdisplay as u32) * 4 { 0x20 } else { 0x10 };
        frame[6] = ar | 0x08;
        // PB3 (frame[7]): RGB Quantization Range = Full Range (Q=10 -> 0x08)
        frame[7] = 0x08;
        // PB0 (frame[4]): checksum so (HB0 + HB1 + HB2 + PB0 + PB1..PB13) == 0 (mod 256)
        let sum = frame[0]
            .wrapping_add(frame[1])
            .wrapping_add(frame[2])
            .wrapping_add(frame[5..18].iter().fold(0u8, |acc, &b| acc.wrapping_add(b)));
        frame[4] = 0u8.wrapping_sub(sum);

        let ctl = self.rd(HSW_VIDEO_DIP_CTL_B);
        self.wr(HSW_VIDEO_DIP_CTL_B, ctl & !VIDEO_DIP_ENABLE_AVI_HSW);
        for i in 0..8 {
            let word = u32::from_le_bytes([
                frame[i * 4],
                frame[i * 4 + 1],
                frame[i * 4 + 2],
                frame[i * 4 + 3],
            ]);
            self.wr(HSW_VIDEO_DIP_AVI_DATA_B + i * 4, word);
        }
        self.wr(HSW_VIDEO_DIP_CTL_B, (ctl & !VIDEO_DIP_ENABLE_AVI_HSW) | VIDEO_DIP_ENABLE_AVI_HSW);
        let _ = self.rd(HSW_VIDEO_DIP_CTL_B);
    }

    fn hdmi_audio_pixel_clock_bits(clock_khz: u32) -> u32 {
        let idx = match clock_khz {
            25_175 => 0,
            25_200 => 1,
            27_000 => 2,
            27_027 => 3,
            54_000 => 4,
            54_054 => 5,
            74_176 => 6,
            74_250 => 7,
            148_352 => 8,
            148_500 => 9,
            296_703 => 10,
            297_000 => 11,
            593_407 => 12,
            594_000 => 13,
            _ => 1, // BSpec default (25.2 MHz)
        };
        idx << 16
    }

    fn hdmi_audio_n_24bpp(clock_khz: u32, rate: i32) -> u32 {
        match (clock_khz, rate) {
            (74_176 | 148_352, 32_000) => 11_648,
            (74_176 | 148_352, 44_100) => 17_836,
            (74_176 | 148_352, 48_000) => 11_648,
            (74_176 | 148_352, 88_200) => 35_672,
            (74_176 | 148_352, 96_000) => 23_296,
            (74_176 | 148_352, 176_400) => 71_344,
            (74_176 | 148_352, 192_000) => 46_592,
            (296_703 | 593_407, 32_000) => 5_824,
            (296_703 | 593_407, 44_100) => 8_918,
            (296_703 | 593_407, 48_000) => 5_824,
            (296_703 | 593_407, 88_200) => 17_836,
            (296_703 | 593_407, 96_000) => 11_648,
            (296_703 | 593_407, 176_400) => 35_672,
            (296_703 | 593_407, 192_000) => 23_296,
            (74_250 | 148_500 | 297_000 | 594_000, 32_000) => 4_096,
            (74_250 | 148_500 | 297_000 | 594_000, 44_100) => 6_272,
            (74_250 | 148_500 | 297_000 | 594_000, 48_000) => 6_144,
            (74_250 | 148_500 | 297_000 | 594_000, 88_200) => 12_544,
            (74_250 | 148_500 | 297_000 | 594_000, 96_000) => 12_288,
            (74_250 | 148_500 | 297_000 | 594_000, 176_400) => 25_088,
            (74_250 | 148_500 | 297_000 | 594_000, 192_000) => 24_576,
            _ => 0,
        }
    }

    fn update_pipe_audio_config(&self, pipe: usize) {
        if pipe == 0 || pipe >= NUM_PIPES {
            return;
        }
        let aud_cfg = HSW_AUD_CONFIG_A + pipe * 0x100;
        if pipe >= 2 {
            // DisplayPort (USB-C TC1/TC2): let HW calculate Maud/Naud automatically.
            let mut val = self.rd(aud_cfg);
            val &= !(AUD_CONFIG_PIXEL_CLOCK_HDMI_MASK
                | AUD_CONFIG_UPPER_N_MASK
                | AUD_CONFIG_LOWER_N_MASK
                | AUD_CONFIG_N_PROG_ENABLE);
            val |= AUD_CONFIG_N_VALUE_INDEX;
            self.wr(aud_cfg, val);
        } else {
            // HDMI (Pipe B / DDI B): configure pixel clock & N (or auto-N), auto-CTS.
            let clk = self.pipes[pipe].mode.clock_khz;
            let rate = self.audio_rate[pipe];
            let mut val = self.rd(aud_cfg);
            val &= !(AUD_CONFIG_N_VALUE_INDEX
                | AUD_CONFIG_PIXEL_CLOCK_HDMI_MASK
                | AUD_CONFIG_N_PROG_ENABLE
                | AUD_CONFIG_UPPER_N_MASK
                | AUD_CONFIG_LOWER_N_MASK);
            val |= Self::hdmi_audio_pixel_clock_bits(clk);
            let n = Self::hdmi_audio_n_24bpp(clk, rate);
            if n != 0 {
                val |= (((n >> 12) & 0xff) << 20) | ((n & 0xfff) << 4) | AUD_CONFIG_N_PROG_ENABLE;
            }
            self.wr(aud_cfg, val);
            let m_cts = HSW_AUD_M_CTS_ENABLE_A + pipe * 0x100;
            let cur = self.rd(m_cts);
            self.wr(m_cts, cur & !(AUD_M_CTS_M_PROG_ENABLE | AUD_M_CTS_M_VALUE_INDEX));
        }
    }

    /// Enables Gen12 HDA display audio codec on `pipe` (Pipe 1 = HDMI-A-1, Pipe 2/3 = DP-1/DP-2 USB-C).
    fn enable_pipe_audio(&self, pipe: usize) {
        if pipe == 0 || pipe >= NUM_PIPES {
            return;
        }
        self.wr(AUD_FREQ_CNTRL, self.audio_freq_cntrl);
        self.wr(AUD_PIN_BUF_CTL, self.rd(AUD_PIN_BUF_CTL) | AUD_PIN_BUF_ENABLE);
        if pipe >= 2 {
            // TGL HBLANK_EARLY_ENABLE for DP audio on transcoder C/D.
            let be = self.rd(AUD_CONFIG_BE);
            self.wr(AUD_CONFIG_BE, be | (1u32 << (24 + pipe)));
        }
        // Enable audio presence detect, wait one vblank, clear hardware ELD valid (delivered via acomp).
        let out_en = (1u32 << 2) << (pipe * 4);
        let eld_vld = (1u32 << 0) << (pipe * 4);
        self.wr(HSW_AUD_PIN_ELD_CP_VLD, self.rd(HSW_AUD_PIN_ELD_CP_VLD) | out_en);
        fsleep(Delta::from_millis(18));
        self.wr(HSW_AUD_PIN_ELD_CP_VLD, self.rd(HSW_AUD_PIN_ELD_CP_VLD) & !eld_vld);
        self.update_pipe_audio_config(pipe);
    }

    /// Disables Gen12 HDA display audio codec on `pipe` before disabling its transcoder.
    fn disable_pipe_audio(&self, pipe: usize) {
        if pipe == 0 || pipe >= NUM_PIPES {
            return;
        }
        let aud_cfg = HSW_AUD_CONFIG_A + pipe * 0x100;
        let mut val = self.rd(aud_cfg);
        val &= !(AUD_CONFIG_N_VALUE_INDEX | AUD_CONFIG_UPPER_N_MASK | AUD_CONFIG_LOWER_N_MASK);
        val |= AUD_CONFIG_N_PROG_ENABLE | if pipe >= 2 { AUD_CONFIG_N_VALUE_INDEX } else { 0 };
        self.wr(aud_cfg, val);

        let eld_vld = (1u32 << 0) << (pipe * 4);
        let out_en = (1u32 << 2) << (pipe * 4);
        self.wr(HSW_AUD_PIN_ELD_CP_VLD, self.rd(HSW_AUD_PIN_ELD_CP_VLD) & !eld_vld);
        fsleep(Delta::from_millis(34));
        self.wr(HSW_AUD_PIN_ELD_CP_VLD, self.rd(HSW_AUD_PIN_ELD_CP_VLD) & !out_en);
        if pipe >= 2 {
            let be = self.rd(AUD_CONFIG_BE);
            self.wr(AUD_CONFIG_BE, be & !(1u32 << (24 + pipe)));
        }
    }

    fn enable_backlight_hw(&self) {
        let freq = self.pwm_freq.max(1000);
        // Allow smooth dimming down to 1% while preserving explicit 0 (backlight off).
        let duty = if self.pwm_duty == 0 {
            0
        } else {
            self.pwm_duty.clamp(freq / 100, freq)
        };
        self.wr(BXT_BLC_PWM_FREQ1, freq);
        self.wr(BXT_BLC_PWM_DUTY1, duty);
        self.wr(BXT_BLC_PWM_CTL1, 1 << 31);
        let pp = self.rd(PP_CONTROL);
        self.wr(PP_CONTROL, (pp & !(1 << 3)) | 0x07);
    }

    fn disable_backlight_hw(&self) {
        let pp = self.rd(PP_CONTROL);
        self.wr(PP_CONTROL, pp & !(1 << 2));
        self.wr(BXT_BLC_PWM_CTL1, 0);
    }

    /// Pipe 0: Brings up Pipe A + DDI A + eDP-1 (boot-mode inherit or cold bringup).
    fn enable_edp_pipe_a(&mut self, mode: &ModeTiming) {
        self.disable_dc_states();
        self.pipes[0].mode = *mode;
        if (self.rd(TRANS_CONF_A) & (1 << 31)) != 0
            && (self.rd(DDI_BUF_CTL_A) & (1 << 31)) != 0
            && (self.rd(PP_STATUS) & (1 << 31)) != 0
        {
            self.program_pipe_watermarks_and_ddb(0);
            self.enable_backlight_hw();
            self.pipes[0].enabled = true;
            self.enable_edp_psr1();
            return;
        }

        // 1. Power wells: PG1/2/3, AUX A, DDI A IO.
        self.ensure_core_power_wells();
        self.wr(ICL_PWR_WELL_CTL_AUX2, self.rd(ICL_PWR_WELL_CTL_AUX2) | 0x2);
        let _ = self.wait_bits(ICL_PWR_WELL_CTL_AUX2, 0x1, 0x1, 20);
        self.wr(ICL_PWR_WELL_CTL_DDI2, self.rd(ICL_PWR_WELL_CTL_DDI2) | 0x2);
        let _ = self.wait_bits(ICL_PWR_WELL_CTL_DDI2, 0x1, 0x1, 20);

        // 2. Panel Power ON.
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
        let dpclka = self.rd(DPCLKA_CFGCR0);
        self.wr(DPCLKA_CFGCR0, dpclka & !((1 << 10) | 0x3));

        // 4. Transcoder A clock select -> DDI A; configure TRANS_DDI_FUNC_CTL_A.
        self.wr(TRANS_CLK_SEL_A, 0x1000_0000);
        let func_ctl = (1 << 27) | (2 << 24) | (1 << 1);
        self.wr(TRANS_DDI_FUNC_CTL_A, func_ctl);

        // 5. Combo PHY A voltage swing & power up lanes 0..1.
        self.wr(PORT_TX_DW2_GRP_A, 0x0000_9098);
        self.wr(PORT_TX_DW4_GRP_A, 0x0028_003f);
        self.wr(PORT_TX_DW5_GRP_A, 0xa029_0030);
        self.wr(PORT_TX_DW7_GRP_A, 0x3200_0000);
        self.wr(PORT_TX_DW8_GRP_A, 0xb003_35dc);
        self.wr(PORT_CL_DW10_A, 0x0003_00c0);

        // 6. Wake eDP sink (D0) & set 2.7 Gbps (0x0a), 2 lanes enhanced framing (0x82).
        let _ = self.dpcd_write(0x600, &[0x01]);
        fsleep(Delta::from_millis(5));
        let _ = self.dpcd_write(0x100, &[0x0a, 0x82]);

        // 7. DP Link Training: TP1 -> TP2 -> Idle -> Normal.
        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_PAT1);
        self.wr(DDI_BUF_CTL_A, (1 << 31) | (1 << 1) | 1);
        fsleep(Delta::from_micros(600));

        let _ = self.dpcd_write(0x102, &[0x21, 0x00, 0x00]);
        let mut status = [0u8; 6];
        for _ in 0..5 {
            fsleep(Delta::from_millis(2));
            if self.dpcd_read(0x202, &mut status) && (status[0] & 0x11) == 0x11 {
                break;
            }
            let adj = status[4];
            let _ = self.dpcd_write(0x103, &[adj & 0x0f, (adj >> 4) & 0x0f]);
        }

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

        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_IDLE);
        let _ = self.wait_bits(TGL_DP_TP_STATUS_A, 1 << 25, 1 << 25, 10);
        self.wr(TGL_DP_TP_CTL_A, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_NORMAL);
        let _ = self.dpcd_write(0x102, &[0x00]);

        // 8. Transcoder A timings & M/N.
        self.program_transcoder_timings(0, mode);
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
        self.apply_degamma_lut(0, self.pipes[0].degamma_lut.as_deref());
        self.apply_ctm(0, self.pipes[0].ctm.as_deref());
        self.apply_gamma_lut(0, self.pipes[0].gamma_lut.as_deref());
        self.program_pipe_watermarks_and_ddb(0);
        self.wr(TRANS_DDI_FUNC_CTL_A, func_ctl | (1 << 31));
        self.wr(TRANS_CONF_A, 1 << 31);
        let _ = self.wait_bits(TRANS_CONF_A, 1 << 30, 1 << 30, 50);
        self.apply_vrr(0, self.pipes[0].vrr_enabled);

        self.enable_backlight_hw();
        self.pipes[0].enabled = true;
        self.enable_edp_psr1();
        dev_info!(
            self.pdev(),
            "eDP-1 bringup: {}x{}@{}kHz dpll0={:#x} trans={:#x} dpcd={:02x},{:02x},{:02x}\n",
            mode.hdisplay,
            mode.vdisplay,
            mode.clock_khz,
            self.rd(DPLL0_ENABLE),
            self.rd(TRANS_CONF_A),
            status[0],
            status[1],
            status[2],
        );
    }

    /// Pipe 1: Brings up Pipe B + DDI B + DPLL1 + Combo PHY B for HDMI-A-1.
    fn enable_hdmi_pipe_b(&mut self, mode: &ModeTiming) {
        self.pipes[1].mode = *mode;

        let Some((cfgcr0, cfgcr1)) = calc_tgl_hdmi_dpll(mode.clock_khz) else {
            dev_warn!(self.pdev(), "HDMI-A-1: unsupported pixel clock {} kHz\n", mode.clock_khz);
            return;
        };

        // 1. Power wells: PG1/2/3 + DDI B IO power well (index 1 -> req bit 3, state bit 2).
        self.ensure_core_power_wells();
        self.wr(ICL_PWR_WELL_CTL_DDI2, self.rd(ICL_PWR_WELL_CTL_DDI2) | 0x8);
        let _ = self.wait_bits(ICL_PWR_WELL_CTL_DDI2, 0x4, 0x4, 20);

        // 2. Disable DPLL1 if previously running at a different clock, then lock for `mode.clock_khz`.
        if (self.rd(DPLL1_ENABLE) & (1 << 31)) != 0 {
            self.wr(DPLL1_ENABLE, self.rd(DPLL1_ENABLE) & !(1 << 31));
            let _ = self.wait_bits(DPLL1_ENABLE, 1 << 30, 0, 10);
        }
        self.wr(DPLL1_ENABLE, self.rd(DPLL1_ENABLE) | (1 << 27));
        let _ = self.wait_bits(DPLL1_ENABLE, 1 << 26, 1 << 26, 10);
        self.wr(TGL_DPLL1_CFGCR0, cfgcr0);
        self.wr(TGL_DPLL1_CFGCR1, cfgcr1);
        self.wr(DPLL1_ENABLE, (1 << 31) | (1 << 27));
        let _ = self.wait_bits(DPLL1_ENABLE, 1 << 30, 1 << 30, 10);

        // 3. Route DDI B clock to DPLL1 (bits 3:2 = 0b01) and ungate DDI B clock (clear bit 11).
        let dpclka = self.rd(DPCLKA_CFGCR0);
        self.wr(DPCLKA_CFGCR0, (dpclka & !((1 << 11) | (0x3 << 2))) | (1 << 2));

        // 4. Transcoder B clock select -> DDI B (`TGL_TRANS_CLK_SEL_PORT(1) = 2 << 28`).
        self.wr(TRANS_CLK_SEL_B, 0x2000_0000);

        // 5. HDMI 2.0 SCDC scrambling if > 340 MHz (e.g. 4K@60).
        let high_tmds = mode.clock_khz > 340_000;
        if high_tmds {
            let _ = self.gmbus_write_byte(GMBUS_PIN_DDI_B, 0x54, 0x20, 0x03);
        }

        // 6. Combo PHY B TX swing & power up all 4 TMDS lanes (clear PWR_DOWN_LN bits 7:4).
        self.wr(PORT_TX_DW2_GRP_B, 0x0000_9098);
        self.wr(PORT_TX_DW4_GRP_B, 0x0028_003f);
        self.wr(PORT_TX_DW5_GRP_B, 0xa029_0030);
        self.wr(PORT_TX_DW7_GRP_B, 0x3200_0000);
        self.wr(PORT_TX_DW8_GRP_B, 0xb003_35dc);
        let cl10 = self.rd(PORT_CL_DW10_B);
        self.wr(PORT_CL_DW10_B, cl10 & !(0xf << 4));

        // 7. Program Transcoder B timings, DDB/watermarks, sync polarity, AVI InfoFrame, and enable Transcoder B + DDI B.
        self.program_transcoder_timings(1, mode);
        self.wr(pipe_reg(PIPE_MISC_A, 1), 0x0080_0100);
        self.apply_degamma_lut(1, self.pipes[1].degamma_lut.as_deref());
        self.apply_ctm(1, self.pipes[1].ctm.as_deref());
        self.apply_gamma_lut(1, self.pipes[1].gamma_lut.as_deref());
        self.program_pipe_watermarks_and_ddb(1);

        let mut func_ctl = (1u32 << 31) | (2u32 << 27); // ENABLE | DDI B | HDMI (0 << 24) | 8bpc
        if (mode.flags & MODE_FLAG_PHSYNC) != 0 {
            func_ctl |= 1 << 16;
        }
        if (mode.flags & MODE_FLAG_PVSYNC) != 0 {
            func_ctl |= 1 << 17;
        }
        if high_tmds {
            func_ctl |= (1 << 4) | (1 << 0); // HIGH_TMDS_CHAR_RATE | HDMI_SCRAMBLING
        }
        self.wr(pipe_reg(TRANS_DDI_FUNC_CTL_A, 1), func_ctl);
        self.program_hdmi_avi_infoframe(mode);
        self.apply_hdr_metadata(1, self.pipes[1].hdr_metadata.as_ref());
        self.wr(pipe_reg(TRANS_CONF_A, 1), 1 << 31);
        let _ = self.wait_bits(pipe_reg(TRANS_CONF_A, 1), 1 << 30, 1 << 30, 50);
        self.wr(DDI_BUF_CTL_B, 1 << 31);

        // 8. Mark Pipe B active and enable HDMI audio only if the sink advertises audio.
        self.pipes[1].enabled = true;
        if self.pipes[1].has_audio {
            self.enable_pipe_audio(1);
        }
        dev_info!(
            self.pdev(),
            "HDMI-A-1 bringup: {}x{}@{}kHz cfg0={:#x} cfg1={:#x} dpll1={:#x} transB={:#x} audio={}\n",
            mode.hdisplay,
            mode.vdisplay,
            mode.clock_khz,
            cfgcr0,
            cfgcr1,
            self.rd(DPLL1_ENABLE),
            self.rd(pipe_reg(TRANS_CONF_A, 1)),
            self.pipes[1].has_audio,
        );
    }

    /// Pipe 2 (`DP-1` / TC1) or Pipe 3 (`DP-2` / TC2): Brings up Pipe C/D + DDI TC1/TC2 + Dekel PHY + DKL PLL.
    fn enable_tc_dp_pipe(&mut self, pipe: usize, tc: usize, mode: &ModeTiming) {
        self.pipes[pipe].mode = *mode;
        if pipe == 3 {
            self.ensure_pipe_d_power_well();
            // If Pipe C is already active using all of Slice 1, shrink Pipe C to its
            // lower half (1024..1535) and wait one vblank to latch before Pipe D takes 1536..2047.
            if self.pipes[2].enabled {
                self.pipes[3].enabled = true;
                self.program_pipe_watermarks_and_ddb(2);
                let surf = self.rd(pipe_reg(PLANE_SURF_1_A, 2));
                self.wr(pipe_reg(PLANE_SURF_1_A, 2), surf);
                let cbase = self.rd(pipe_reg(CUR_BASE_A, 2));
                self.wr(pipe_reg(CUR_BASE_A, 2), cbase);
                fsleep(Delta::from_millis(20));
                self.pipes[3].enabled = false;
            }
        }
        if !self.tc_port_connected(tc) {
            dev_warn!(self.pdev(), "DP-{} (USB-C TC{}): port not connected\n", tc + 1, tc + 1);
            return;
        }
        let Some((fia_lane_mask, fia_max_lanes, is_tbt)) = self.tc_phy_connect(tc) else {
            dev_warn!(self.pdev(), "DP-{} (USB-C TC{}): FIA connect failed\n", tc + 1, tc + 1);
            return;
        };
        self.pipes[pipe].tbt_mode = is_tbt;

        // 1. Raise CDCLK if needed for pixel clock (307.2 MHz for 4K@60, 556.8 MHz for 4K@100).
        self.ensure_cdclk_for(mode.clock_khz);

        // 2. Read LTTPR common caps (0xF0000..0xF0005); if an on-board TGL USB-C retimer
        //    (e.g. Burnside Bridge) was left in non-transparent mode (0xAA), switch it to
        //    transparent mode (0x55) so standard DPTX->DPRX link training locks end-to-end.
        let aux_ctl = DP_AUX_CTL_TC1 + tc * 0x100;
        let mut lttpr = [0u8; 6];
        if self.dpcd_read_ch(aux_ctl, 0xf0000, &mut lttpr) && lttpr[0] >= 0x14 && lttpr[2] != 0 {
            let _ = self.dpcd_write_ch(aux_ctl, 0xf0003, &[0x55]);
            fsleep(Delta::from_millis(2));
        }

        // Read sink DPCD capabilities (0x000..0x00f, MST cap 0x021, DSC cap 0x060, FEC cap 0x090).
        let mut dpcd = [0u8; 16];
        let _ = self.dpcd_write_ch(aux_ctl, 0x600, &[0x01]);
        fsleep(Delta::from_millis(5));
        let have_dpcd = self.dpcd_read_ch(aux_ctl, 0x000, &mut dpcd);
        let mut mst_cap = [0u8; 1];
        self.pipes[pipe].mst_capable = self.dpcd_read_ch(aux_ctl, 0x021, &mut mst_cap) && (mst_cap[0] & 0x01) != 0;
        let mut dsc_cap = [0u8; 2];
        let mut fec_cap = [0u8; 1];
        // DP 1.4 SST requires sink FEC (DPCD 0x090 bit 0) alongside DSC (DPCD 0x060 bit 0).
        let dsc_supported = self.dpcd_read_ch(aux_ctl, 0x060, &mut dsc_cap)
            && (dsc_cap[0] & 0x01) != 0
            && self.dpcd_read_ch(aux_ctl, 0x090, &mut fec_cap)
            && (fec_cap[0] & 0x01) != 0;

        let sink_max_rate_byte = if have_dpcd && dpcd[1] >= 0x06 { dpcd[1] } else { 0x14 };
        let sink_max_lanes = if have_dpcd && (dpcd[2] & 0x1f) >= 1 {
            ((dpcd[2] & 0x1f) as u32).min(4)
        } else {
            fia_max_lanes
        };
        let tps3_ok = have_dpcd && (dpcd[2] & (1 << 6)) != 0;
        let tps4_ok = have_dpcd && (dpcd[3] & (1 << 7)) != 0;
        let rd_int_raw = if have_dpcd { (dpcd[14] & 0x7f) as u32 } else { 1 };
        let eq_wait_ms = (rd_int_raw * 4).clamp(4, 16);
        let max_lanes = sink_max_lanes.min(fia_max_lanes).max(1);

        // Pick lowest standard DP link rate & lane count fitting uncompressed 24 bpp (3 B/px);
        // if uncompressed exceeds link bandwidth and sink supports DSC + FEC, engage 8 bpp VDSC.
        let req_bw_kbps = (mode.clock_khz as u64) * 3;
        const RATES: [(u8, u32); 4] = [
            (0x06, 162_000),
            (0x0a, 270_000),
            (0x14, 540_000),
            (0x1e, 810_000),
        ];
        let mut chosen: Option<(u8, u32, u32)> = None;
        'pick: for &lanes in &[max_lanes.min(2), max_lanes] {
            if lanes == 0 {
                continue;
            }
            for &(rbyte, rkhz) in &RATES {
                if rbyte <= sink_max_rate_byte && (rkhz as u64) * (lanes as u64) * 8 / 10 >= req_bw_kbps {
                    chosen = Some((rbyte, rkhz, lanes));
                    break 'pick;
                }
            }
        }
        let mut use_dsc = false;
        if chosen.is_none() && dsc_supported && mode.hdisplay >= 1920 {
            // 8 bpp = 1 B/px plus ~2.4% DP 1.4 FEC overhead (~3% margin).
            let dsc_bw_kbps = (mode.clock_khz as u64) * 103 / 100;
            'pick_dsc: for &lanes in &[max_lanes.min(2), max_lanes] {
                if lanes == 0 {
                    continue;
                }
                for &(rbyte, rkhz) in &RATES {
                    if rbyte <= sink_max_rate_byte && (rkhz as u64) * (lanes as u64) * 8 / 10 >= dsc_bw_kbps {
                        chosen = Some((rbyte, rkhz, lanes));
                        use_dsc = true;
                        break 'pick_dsc;
                    }
                }
            }
        }
        let (rate_byte, link_clk, lanes) = chosen.unwrap_or((sink_max_rate_byte.min(0x1e), 540_000, max_lanes));

        // 3. Enable FIA lanes (DP-Alt/Legacy) and lock Dekel PHY PLL or Thunderbolt TBT PLL.
        let pll_locked = if is_tbt {
            self.program_tbt_pll(tc, link_clk)
        } else {
            let shift = 4 * tc;
            let mle_lanes = if lanes >= 4 {
                0xfu32
            } else if lanes == 2 {
                if (fia_lane_mask & 0x3) == 0x3 { 0x3 } else { fia_lane_mask & 0xf }
            } else {
                fia_lane_mask & fia_lane_mask.wrapping_neg()
            };
            let mle = self.rd(FIA1_DFLEXDPMLE1);
            self.wr(FIA1_DFLEXDPMLE1, (mle & !(0xf << shift)) | (mle_lanes << shift));
            let ok = self.program_dkl_pll(tc, link_clk);
            self.program_dkl_dp_mode(tc, lanes);
            ok
        };

        // 5. Route Transcoder C/D clock -> DDI TC(tc) (`(4 + tc) << 28`) & configure `TRANS_DDI_FUNC_CTL`.
        self.wr(TRANS_CLK_SEL_A + pipe * 4, ((4 + tc) as u32) << 28);
        let mut func_ctl = (((4 + tc) as u32) << 27) | (2u32 << 24) | ((lanes - 1) << 1); // 8 bpc DP SST
        if (mode.flags & MODE_FLAG_PHSYNC) != 0 {
            func_ctl |= 1 << 16;
        }
        if (mode.flags & MODE_FLAG_PVSYNC) != 0 {
            func_ctl |= 1 << 17;
        }
        self.wr(pipe_reg(TRANS_DDI_FUNC_CTL_A, pipe), func_ctl);

        // 6. Initial Dekel PHY vswing (level 0 on all lanes; skipped in TBT tunnel mode).
        let mut lane_vs = [0u8; 4];
        let mut lane_pe = [0u8; 4];
        if !is_tbt {
            self.set_dkl_vswing(tc, link_clk, [0; 4]);
        }

        // 7. DP Link Training on Pipe `pipe` / DDI TC(tc): TP1 (CR) -> TP2/TPS3 (EQ) -> Idle -> Normal.
        let tp_ctl = pipe_reg(TGL_DP_TP_CTL_A, pipe);
        let tp_status = pipe_reg(TGL_DP_TP_STATUS_A, pipe);
        let ddi_buf = DDI_BUF_CTL_TC1 + tc * 0x100;
        self.wr(tp_ctl, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_PAT1);
        let _ = self.rd(tp_ctl);

        // TGL Type-C DP requires >= 100 ns lane stagger delay (`ceil(port_clock / 10_000)` symbols).
        let stagger = link_clk.div_ceil(10_000).min(0xff);
        self.wr(ddi_buf, (1 << 31) | (stagger << 8) | ((lanes - 1) << 1));
        let _ = self.rd(ddi_buf);
        let _ = self.wait_bits(ddi_buf, 1 << 7, 0, 5);
        fsleep(Delta::from_micros(600));

        let _ = self.dpcd_write_ch(aux_ctl, 0x107, &[0x00, 0x01]);
        let _ = self.dpcd_write_ch(aux_ctl, 0x100, &[rate_byte, 0x80 | (lanes as u8)]);

        let mut train_set = [0u8; 5];
        train_set[0] = 0x21; // TP1, scrambling disabled
        let _ = self.dpcd_write_ch(aux_ctl, 0x102, &train_set[..1 + lanes as usize]);

        let cr_done = |st: &[u8; 6], n: u32| -> bool {
            let l01 = (st[0] & 0x11) == 0x11;
            match n {
                1 => (st[0] & 0x01) == 0x01,
                2 => l01,
                _ => l01 && (st[1] & 0x11) == 0x11,
            }
        };
        let eq_done = |st: &[u8; 6], n: u32| -> bool {
            let align = (st[2] & 0x01) != 0;
            let l01 = (st[0] & 0x77) == 0x77;
            align
                && match n {
                    1 => (st[0] & 0x07) == 0x07,
                    2 => l01,
                    _ => l01 && (st[1] & 0x77) == 0x77,
                }
        };
        let apply_adjust = |this: &Self, st: &[u8; 6], vs: &mut [u8; 4], pe: &mut [u8; 4], out_lanes: &mut [u8; 4]| {
            let mut lvls = [0usize; 4];
            for l in 0..4 {
                let adj = if l < 2 { st[4] } else { st[5] };
                let sh = if (l & 1) == 0 { 0 } else { 4 };
                vs[l] = (adj >> sh) & 0x3;
                pe[l] = (adj >> (sh + 2)) & 0x3;
                lvls[l] = dp_vs_pe_index(vs[l], pe[l]);
                out_lanes[l] = vs[l]
                    | (if vs[l] >= 3 { 1 << 2 } else { 0 })
                    | (pe[l] << 3)
                    | (if pe[l] >= 3 { 1 << 5 } else { 0 });
            }
            if !is_tbt {
                this.set_dkl_vswing(tc, link_clk, lvls);
            }
        };

        let mut dpcd_lanes = [0u8; 4];
        let mut status = [0u8; 6];
        for _ in 0..5 {
            fsleep(Delta::from_millis(2));
            if self.dpcd_read_ch(aux_ctl, 0x202, &mut status) && cr_done(&status, lanes) {
                break;
            }
            apply_adjust(self, &status, &mut lane_vs, &mut lane_pe, &mut dpcd_lanes);
            let _ = self.dpcd_write_ch(aux_ctl, 0x103, &dpcd_lanes[..lanes as usize]);
        }

        let (eq_pat_hw, eq_pat_dpcd) = if link_clk >= 810_000 && tps4_ok {
            (DP_TP_PAT4, 0x07u8)
        } else if link_clk >= 540_000 && tps3_ok {
            (DP_TP_PAT3, 0x23u8)
        } else {
            (DP_TP_PAT2, 0x22u8)
        };
        apply_adjust(self, &status, &mut lane_vs, &mut lane_pe, &mut dpcd_lanes);
        self.wr(tp_ctl, DP_TP_ENABLE | DP_TP_ENHANCED | eq_pat_hw);
        let _ = self.rd(tp_ctl);
        let mut eq_cmd = [0u8; 5];
        eq_cmd[0] = eq_pat_dpcd;
        eq_cmd[1..5].copy_from_slice(&dpcd_lanes);
        let _ = self.dpcd_write_ch(aux_ctl, 0x102, &eq_cmd[..1 + lanes as usize]);
        for _ in 0..6 {
            fsleep(Delta::from_millis(eq_wait_ms as i64));
            if self.dpcd_read_ch(aux_ctl, 0x202, &mut status) && eq_done(&status, lanes) {
                break;
            }
            apply_adjust(self, &status, &mut lane_vs, &mut lane_pe, &mut dpcd_lanes);
            let _ = self.dpcd_write_ch(aux_ctl, 0x103, &dpcd_lanes[..lanes as usize]);
        }

        self.wr(tp_ctl, DP_TP_ENABLE | DP_TP_ENHANCED | DP_TP_IDLE);
        let _ = self.wait_bits(tp_status, 1 << 25, 1 << 25, 10);
        let fec_bit = if use_dsc {
            let _ = self.dpcd_write_ch(aux_ctl, 0x120, &[0x01]);
            DP_TP_FEC_ENABLE
        } else {
            0
        };
        self.wr(tp_ctl, DP_TP_ENABLE | DP_TP_ENHANCED | fec_bit | DP_TP_NORMAL);
        let _ = self.dpcd_write_ch(aux_ctl, 0x102, &[0x00]);

        // 8. Transcoder C/D timings, VDSC (if needed), DDB/watermarks, M/N, and enable Transcoder.
        self.program_transcoder_timings(pipe, mode);
        let bytes_per_px = if use_dsc { 1u64 } else { 3u64 };
        let pclk = mode.clock_khz.max(25_000) as u64;
        let data_n = 0x0080_0000u64;
        let data_m = ((pclk * bytes_per_px * data_n) / ((link_clk as u64) * (lanes as u64))).min(data_n - 1) as u32;
        let link_n = 0x0008_0000u64;
        let link_m = ((pclk * link_n) / (link_clk as u64)).min(link_n - 1) as u32;
        self.wr(pipe_reg(TRANS_DATA_M1_A, pipe), (63 << 25) | data_m);
        self.wr(pipe_reg(TRANS_DATA_N1_A, pipe), data_n as u32);
        self.wr(pipe_reg(TRANS_LINK_M1_A, pipe), link_m);
        self.wr(pipe_reg(TRANS_LINK_N1_A, pipe), link_n as u32);

        self.wr(pipe_reg(TRANS_MSA_MISC_A, pipe), 0x0000_0021); // 8 bpc RGB, sync clock
        self.wr(pipe_reg(PIPE_MISC_A, pipe), 0x0080_0100);
        self.apply_degamma_lut(pipe, self.pipes[pipe].degamma_lut.as_deref());
        self.apply_ctm(pipe, self.pipes[pipe].ctm.as_deref());
        self.apply_gamma_lut(pipe, self.pipes[pipe].gamma_lut.as_deref());
        self.apply_hdr_metadata(pipe, self.pipes[pipe].hdr_metadata.as_ref());
        if use_dsc {
            self.enable_vdsc(pipe, aux_ctl, mode);
        }
        self.program_pipe_watermarks_and_ddb(pipe);
        self.wr(pipe_reg(TRANS_DDI_FUNC_CTL_A, pipe), func_ctl | (1 << 31));
        self.wr(pipe_reg(TRANS_CONF_A, pipe), 1 << 31);
        let _ = self.wait_bits(pipe_reg(TRANS_CONF_A, pipe), 1 << 30, 1 << 30, 50);
        self.apply_vrr(pipe, self.pipes[pipe].vrr_enabled);

        self.pipes[pipe].enabled = true;
        self.arm_pipe_underrun_irq(pipe);
        if self.pipes[pipe].has_audio {
            self.enable_pipe_audio(pipe);
        } else {
            // Ensure HBLANK_EARLY_ENABLE is cleared on non-audio DP sinks (critical for tight-HBLANK 4K@60).
            let be = self.rd(AUD_CONFIG_BE);
            self.wr(AUD_CONFIG_BE, be & !(1u32 << (24 + pipe)));
        }
        dev_info!(
            self.pdev(),
            "DP-{} (USB-C TC{}) bringup: {}x{}@{}kHz link={}kHzx{} pll={} dsc={} tbt={} mst={} trans={:#x} wm0={:#x} wmt={:#x} ddb={:#x} audio={} dpcd={:02x},{:02x},{:02x}\n",
            tc + 1,
            tc + 1,
            mode.hdisplay,
            mode.vdisplay,
            mode.clock_khz,
            link_clk,
            lanes,
            pll_locked,
            use_dsc,
            is_tbt,
            self.pipes[pipe].mst_capable,
            self.rd(pipe_reg(TRANS_CONF_A, pipe)),
            self.rd(pipe_reg(PLANE_WM_1_A_0, pipe)),
            self.rd(pipe_reg(PLANE_WM_TRANS_1_A, pipe)),
            self.rd(pipe_reg(PLANE_BUF_CFG_1_A, pipe)),
            self.pipes[pipe].has_audio,
            status[0],
            status[1],
            status[2],
        );
    }

    fn program_transcoder_timings(&self, pipe: usize, mode: &ModeTiming) {
        let h_act = (mode.hdisplay as u32).saturating_sub(1);
        let h_tot = (mode.htotal as u32).saturating_sub(1);
        let h_ss = (mode.hsync_start as u32).saturating_sub(1);
        let h_se = (mode.hsync_end as u32).saturating_sub(1);
        let v_act = (mode.vdisplay as u32).saturating_sub(1);
        let v_tot = (mode.vtotal as u32).saturating_sub(1);
        let v_ss = (mode.vsync_start as u32).saturating_sub(1);
        let v_se = (mode.vsync_end as u32).saturating_sub(1);

        self.wr(pipe_reg(TRANS_HTOTAL_A, pipe), (h_tot << 16) | h_act);
        self.wr(pipe_reg(TRANS_HBLANK_A, pipe), (h_tot << 16) | h_act);
        self.wr(pipe_reg(TRANS_HSYNC_A, pipe), (h_se << 16) | h_ss);
        self.wr(pipe_reg(TRANS_VTOTAL_A, pipe), (v_tot << 16) | v_act);
        self.wr(pipe_reg(TRANS_VBLANK_A, pipe), (v_tot << 16) | v_act);
        self.wr(pipe_reg(TRANS_VSYNC_A, pipe), (v_se << 16) | v_ss);
        self.wr(pipe_reg(PIPE_SRCSZ_A, pipe), (h_act << 16) | v_act);
    }

    fn disable_pipe(&mut self, pipe: usize) {
        self.disable_dc_states();
        if pipe == 0 {
            self.disable_edp_psr1();
            self.disable_fbc();
            self.disable_backlight_hw();
        } else if self.pipes[pipe].enabled && self.pipes[pipe].has_audio {
            self.disable_pipe_audio(pipe);
        }
        self.disable_cursor(pipe);
        self.disable_overlay(pipe);
        self.apply_vrr(pipe, false);
        self.apply_hdr_metadata(pipe, None);
        self.disable_vdsc(pipe);
        self.wr(pipe_reg(PLANE_CTL_1_A, pipe), 0);
        self.wr(pipe_reg(PLANE_SURF_1_A, pipe), 0);
        fsleep(Delta::from_millis(20));

        let trans_conf = pipe_reg(TRANS_CONF_A, pipe);
        if (self.rd(trans_conf) & (1 << 31)) != 0 {
            self.wr(trans_conf, 0);
            let _ = self.wait_bits(trans_conf, 1 << 30, 0, 50);
        }
        let func = pipe_reg(TRANS_DDI_FUNC_CTL_A, pipe);
        self.wr(func, self.rd(func) & !(1 << 31));

        if pipe == 0 {
            self.wr(TGL_DP_TP_CTL_A, 0);
            self.wr(DDI_BUF_CTL_A, self.rd(DDI_BUF_CTL_A) & !(1 << 31));
            let _ = self.wait_bits(DDI_BUF_CTL_A, 1 << 7, 1 << 7, 10);
            self.wr(TRANS_CLK_SEL_A, 0);
            self.wr(PP_CONTROL, self.rd(PP_CONTROL) & !0x0d);
        } else if pipe == 1 {
            self.wr(DDI_BUF_CTL_B, self.rd(DDI_BUF_CTL_B) & !(1 << 31));
            let _ = self.wait_bits(DDI_BUF_CTL_B, 1 << 7, 1 << 7, 10);
            self.wr(TRANS_CLK_SEL_B, 0);
            self.wr(DPCLKA_CFGCR0, self.rd(DPCLKA_CFGCR0) | (1 << 11));
            if (self.rd(DPLL1_ENABLE) & (1 << 31)) != 0 {
                self.wr(DPLL1_ENABLE, self.rd(DPLL1_ENABLE) & !(1 << 31));
                let _ = self.wait_bits(DPLL1_ENABLE, 1 << 30, 0, 10);
            }
        } else if pipe == 2 || pipe == 3 {
            let tc = pipe - 2;
            self.wr(pipe_reg(TGL_DP_TP_CTL_A, pipe), 0);
            let ddi_buf = DDI_BUF_CTL_TC1 + tc * 0x100;
            self.wr(ddi_buf, self.rd(ddi_buf) & !(1 << 31));
            let _ = self.wait_bits(ddi_buf, 1 << 7, 1 << 7, 10);
            self.wr(TRANS_CLK_SEL_A + pipe * 4, 0);
            // Gate TC clock in `DPCLKA_CFGCR0` before clearing `DDI_CLK_SEL_TC`.
            self.wr(DPCLKA_CFGCR0, self.rd(DPCLKA_CFGCR0) | (1u32 << (12 + tc)));
            self.wr(DDI_CLK_SEL_TC1 + tc * 4, 0);
            if !self.pipes[pipe].tbt_mode {
                let pll_en = MG_PLL1_ENABLE + tc * 4;
                if (self.rd(pll_en) & (1 << 31)) != 0 {
                    self.wr(pll_en, self.rd(pll_en) & !(1 << 31));
                    let _ = self.wait_bits(pll_en, 1 << 30, 0, 10);
                }
                // Return Type-C PHY back to safe mode.
                let bit = 1u32 << tc;
                self.wr(FIA1_DFLEXDPCSSS, self.rd(FIA1_DFLEXDPCSSS) & !bit);
            }
        }
        self.pipes[pipe].enabled = false;
        self.pipes[pipe].tbt_mode = false;
        self.pipes[pipe].active_bo = None;
        self.pipes[pipe].prev_bo = None;
        self.pipes[pipe].active_aux_bo = None;
        self.pipes[pipe].prev_aux_bo = None;
        self.pipes[pipe].active_overlay_bo = None;
        self.pipes[pipe].prev_overlay_bo = None;
        self.pipes[pipe].active_overlay_aux_bo = None;
        self.pipes[pipe].prev_overlay_aux_bo = None;
        self.pipes[pipe].active_cursor_bo = None;
        self.pipes[pipe].prev_cursor_bo = None;
        self.pipes[pipe].cursor_ggtt = 0;
    }

    fn map_ggtt_slot(&self, bo: &Bo, ggtt_base: u32, max_bytes: usize) -> Result {
        let size = bo.size();
        if size == 0 || size > max_bytes {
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

    /// Maps `bo` at `ggtt_base` and optionally a distinct `aux_bo` right after it within `max_bytes`.
    fn map_ggtt_slot_pair(
        &self,
        bo: &Bo,
        aux_bo: Option<&Bo>,
        ggtt_base: u32,
        max_bytes: usize,
    ) -> Result<(u32, u32)> {
        let main_size = bo.size();
        if main_size == 0 || main_size > max_bytes {
            return Err(EINVAL);
        }
        let main_aligned = main_size.div_ceil(PAGE) * PAGE;
        match aux_bo {
            Some(aux) if !core::ptr::eq(bo, aux) => {
                let aux_size = aux.size();
                if aux_size == 0 || main_aligned.saturating_add(aux_size) > max_bytes {
                    return Err(EINVAL);
                }
                self.map_ggtt_slot(bo, ggtt_base, main_aligned)?;
                let aux_ggtt = ggtt_base + main_aligned as u32;
                self.map_ggtt_slot(aux, aux_ggtt, max_bytes - main_aligned)?;
                Ok((ggtt_base, aux_ggtt))
            }
            _ => {
                self.map_ggtt_slot(bo, ggtt_base, max_bytes)?;
                Ok((ggtt_base, ggtt_base))
            }
        }
    }

    fn clear_scanout_ggtt(&self) {
        for pair in &SCANOUT_SLOTS {
            for &slot in pair {
                let first = (slot >> 12) as usize;
                let pages = SCANOUT_SLOT_BYTES / PAGE;
                for i in 0..pages {
                    let _ = self.bar.try_write64(0, GGTT_PTES + (first + i) * 8);
                }
            }
        }
        for pair in &CURSOR_SLOTS {
            for &slot in pair {
                let first = (slot >> 12) as usize;
                let pages = CURSOR_SLOT_BYTES / PAGE;
                for i in 0..pages {
                    let _ = self.bar.try_write64(0, GGTT_PTES + (first + i) * 8);
                }
            }
        }
        for pair in &OVERLAY_SLOTS {
            for &slot in pair {
                let first = (slot >> 12) as usize;
                let pages = OVERLAY_SLOT_BYTES / PAGE;
                for i in 0..pages {
                    let _ = self.bar.try_write64(0, GGTT_PTES + (first + i) * 8);
                }
            }
        }
        self.wr(GFX_FLSH_CNTL, 1);
        let _ = self.rd(GFX_FLSH_CNTL);
    }

    fn resolve_tiling(bo: &Bo, modifier: u64) -> (u32, u32, bool) {
        let effective_mod = if modifier != 0 {
            modifier
        } else {
            match bo.tiling() {
                1 => MOD_INTEL_X_TILED,
                2 => MOD_INTEL_Y_TILED,
                _ => 0,
            }
        };
        match effective_mod {
            MOD_INTEL_X_TILED => (1u32 << 10, 512u32, false),
            MOD_INTEL_Y_TILED => ((4u32 << 10) | PLANE_CTL_CLEAR_COLOR_DISABLE, 128u32, false),
            MOD_INTEL_Y_TILED_GEN12_RC_CCS => (
                (4u32 << 10) | PLANE_CTL_RENDER_DECOMPRESSION_ENABLE | PLANE_CTL_CLEAR_COLOR_DISABLE,
                128u32,
                true,
            ),
            _ => (0u32, 64u32, false),
        }
    }

    fn program_plane(&mut self, pipe: usize, lp: &LastPlane) -> Result {
        self.disable_dc_states();
        let slot_idx = self.pipes[pipe].next_slot & 1;
        let ggtt = SCANOUT_SLOTS[pipe][slot_idx];
        let (main_base, aux_base) = self.map_ggtt_slot_pair(
            &lp.bo,
            lp.aux_bo.as_deref(),
            ggtt,
            SCANOUT_SLOT_BYTES,
        )?;
        self.pipes[pipe].next_slot ^= 1;

        let (tile_bits, stride_unit, is_ccs) = Self::resolve_tiling(&lp.bo, lp.modifier);
        let fmt_bits = if lp.format == FORMAT_XRGB2101010 {
            2u32 << 24 // PLANE_CTL_FORMAT_XRGB_2101010
        } else {
            4u32 << 24 // PLANE_CTL_FORMAT_XRGB_8888
        };
        let stride_units = lp.pitch.div_ceil(stride_unit).max(1);
        let max_w = self.pipes[pipe].mode.hdisplay as u32;
        let max_h = self.pipes[pipe].mode.vdisplay as u32;
        let w = lp.dst_w.min(lp.width).min(max_w).max(1);
        let h = lp.dst_h.min(lp.height).min(max_h).max(1);

        let main_surf = (main_base.wrapping_add(lp.offset)) & !0xfff;
        let (aux_dist, ccs_ok) = if is_ccs {
            let aux_surf = (aux_base.wrapping_add(lp.aux_offset)) & !0xfff;
            if aux_surf > main_surf {
                ((aux_surf - main_surf) & !0xfff, true)
            } else {
                (0, false)
            }
        } else {
            (0, false)
        };
        let eff_tile = if is_ccs && !ccs_ok {
            tile_bits & !PLANE_CTL_RENDER_DECOMPRESSION_ENABLE
        } else {
            tile_bits
        };

        let ctl = (1u32 << 31)
            | fmt_bits
            | eff_tile
            | if lp.async_flip { PLANE_CTL_ASYNC_FLIP } else { 0 };
        if lp.async_flip {
            if pipe == 0 {
                self.disable_fbc();
            }
            self.wr(pipe_reg(PLANE_AUX_DIST_1_A, pipe), aux_dist);
            self.wr(pipe_reg(PLANE_CTL_1_A, pipe), ctl);
            self.wr(pipe_reg(PLANE_SURF_1_A, pipe), main_surf);
        } else {
            self.wr(pipe_reg(PLANE_STRIDE_1_A, pipe), stride_units);
            self.wr(pipe_reg(PLANE_POS_1_A, pipe), 0);
            self.wr(pipe_reg(PLANE_SIZE_1_A, pipe), ((h - 1) << 16) | (w - 1));
            self.wr(pipe_reg(PLANE_OFFSET_1_A, pipe), (lp.src_y << 16) | lp.src_x);
            self.wr(pipe_reg(PLANE_AUX_DIST_1_A, pipe), aux_dist);
            self.wr(pipe_reg(PLANE_AUX_OFFSET_1_A, pipe), 0);
            self.wr(pipe_reg(PLANE_CTL_1_A, pipe), ctl);
            self.wr(pipe_reg(PLANE_SURF_1_A, pipe), main_surf);
            if self.pipes[pipe].vrr_enabled {
                self.wr(pipe_reg(TRANS_PUSH_A, pipe), TRANS_PUSH_EN | TRANS_PUSH_SEND);
            }
        }

        let prev = self.pipes[pipe].active_bo.replace(lp.bo.clone());
        self.pipes[pipe].prev_bo = prev;
        let prev_aux = core::mem::replace(&mut self.pipes[pipe].active_aux_bo, lp.aux_bo.clone());
        self.pipes[pipe].prev_aux_bo = prev_aux;
        if pipe == 0 && !lp.async_flip {
            self.update_fbc_pipe_a(lp);
        }
        Ok(())
    }

    /// Programs Hardware Overlay Plane 2 (with optional linked Planar Y-Plane 6 for NV12/P010
    /// and Gen12 Pipe Scaler 1 when `dst != src`).
    fn program_overlay(&mut self, pipe: usize, lp: &LastPlane) -> Result {
        if pipe == 0 {
            self.disable_fbc();
        }
        let is_planar = matches!(lp.format, FORMAT_NV12 | FORMAT_P010);
        let is_yuv = is_planar || lp.format == FORMAT_YUYV;
        let was_active = self.pipes[pipe].overlay_active;
        let ddb_changed = !was_active || self.pipes[pipe].overlay_planar != is_planar;
        if ddb_changed && self.pipes[pipe].enabled {
            // BSpec DDB split sequencing: if switching overlay layout while active, disable
            // overlay planes and wait one vblank before reassigning blocks; then shrink Primary
            // DDB and wait one vblank so Primary releases blocks before Overlay starts scanning.
            if was_active {
                self.wr(pipe_reg(PLANE_CTL_2_A, pipe), 0);
                self.wr(pipe_reg(PLANE_SURF_2_A, pipe), 0);
                self.wr(pipe_reg(PLANE_CTL_6_A, pipe), 0);
                self.wr(pipe_reg(PLANE_SURF_6_A, pipe), 0);
                fsleep(Delta::from_millis(20));
            }
            self.pipes[pipe].overlay_active = true;
            self.pipes[pipe].overlay_planar = is_planar;
            self.program_pipe_watermarks_and_ddb(pipe);
            let pri_surf = self.rd(pipe_reg(PLANE_SURF_1_A, pipe));
            if pri_surf != 0 {
                self.wr(pipe_reg(PLANE_SURF_1_A, pipe), pri_surf);
                fsleep(Delta::from_millis(20));
            }
        } else {
            self.pipes[pipe].overlay_active = true;
            self.pipes[pipe].overlay_planar = is_planar;
            if ddb_changed {
                self.program_pipe_watermarks_and_ddb(pipe);
            }
        }

        let slot_idx = self.pipes[pipe].overlay_next_slot & 1;
        let ggtt = OVERLAY_SLOTS[pipe][slot_idx];
        let (main_base, aux_base) = self.map_ggtt_slot_pair(
            &lp.bo,
            lp.aux_bo.as_deref(),
            ggtt,
            OVERLAY_SLOT_BYTES,
        )?;
        self.pipes[pipe].overlay_next_slot ^= 1;

        let (tile_bits, stride_unit, is_ccs) = Self::resolve_tiling(&lp.bo, lp.modifier);
        let fmt_bits = match lp.format {
            FORMAT_YUYV => 0u32 << 24,
            FORMAT_NV12 => 1u32 << 24,
            FORMAT_XRGB2101010 => 2u32 << 24,
            FORMAT_P010 => 3u32 << 24,
            _ => 4u32 << 24,
        };

        let max_w = (self.pipes[pipe].mode.hdisplay as u32).max(1);
        let max_h = (self.pipes[pipe].mode.vdisplay as u32).max(1);
        let src_w = lp.src_w.min(lp.width).max(2);
        let src_h = lp.src_h.min(lp.height).max(2);
        let dst_x = lp.dst_x.max(0) as u32;
        let dst_y = lp.dst_y.max(0) as u32;
        let dst_w = lp.dst_w.min(max_w.saturating_sub(dst_x)).max(2);
        let dst_h = lp.dst_h.min(max_h.saturating_sub(dst_y)).max(2);

        let mut color_ctl = PLANE_COLOR_PLANE_GAMMA_DISABLE;
        if is_yuv {
            color_ctl |= match lp.color_encoding {
                1 => PLANE_COLOR_CSC_YUV709_TO_RGB,
                2 => PLANE_COLOR_CSC_YUV2020_TO_RGB,
                _ => PLANE_COLOR_CSC_YUV601_TO_RGB,
            };
            if lp.color_range == 1 {
                color_ctl |= PLANE_COLOR_YUV_RANGE_CORRECTION_DISABLE;
            }
        } else if lp.format == FORMAT_ARGB8888 {
            color_ctl |= match lp.blend_mode {
                0 => PLANE_COLOR_ALPHA_SW_PREMULTIPLY,
                1 => PLANE_COLOR_ALPHA_HW_PREMULTIPLY,
                _ => PLANE_COLOR_ALPHA_DISABLE,
            };
        }

        // Enable Gen12 Pipe Scaler 1 if overlay destination differs from source dimensions.
        let need_scale = dst_w != src_w || dst_h != src_h;
        let ps_off = pipe * 0x800;
        if need_scale {
            self.wr(PS_CTRL_1A + ps_off, PS_SCALER_EN | PS_BINDING_PLANE_2);
            self.wr(PS_VPHASE_1A + ps_off, 0);
            self.wr(PS_HPHASE_1A + ps_off, 0);
            self.wr(PS_WIN_POS_1A + ps_off, (dst_x << 16) | dst_y);
            self.wr(PS_WIN_SZ_1A + ps_off, (dst_w << 16) | dst_h);
        } else {
            self.wr(PS_CTRL_1A + ps_off, 0);
            self.wr(PS_WIN_SZ_1A + ps_off, 0);
        }

        if is_planar {
            let y_w = (src_w & !1).max(2);
            let y_h = (src_h & !1).max(2);
            let uv_w = (y_w / 2).max(1);
            let uv_h = (y_h / 2).max(1);
            let y_stride = lp.pitch.div_ceil(stride_unit).max(1);
            let uv_pitch = if lp.aux_pitch > 0 { lp.aux_pitch } else { lp.pitch };
            let uv_stride = uv_pitch.div_ceil(stride_unit).max(1);
            let y_surf = main_base.wrapping_add(lp.offset) & !0xfff;
            let uv_surf = aux_base.wrapping_add(lp.aux_offset) & !0xfff;

            // Linked Plane 6 carries the full-resolution Y plane (`PLANE_CTL_YUV420_Y_PLANE`).
            let y_ctl = (1u32 << 31) | fmt_bits | PLANE_CTL_YUV420_Y_PLANE | (tile_bits & !PLANE_CTL_RENDER_DECOMPRESSION_ENABLE);
            self.wr(pipe_reg(PLANE_STRIDE_6_A, pipe), y_stride);
            self.wr(pipe_reg(PLANE_POS_6_A, pipe), 0);
            self.wr(pipe_reg(PLANE_SIZE_6_A, pipe), ((y_h - 1) << 16) | (y_w - 1));
            self.wr(pipe_reg(PLANE_OFFSET_6_A, pipe), ((lp.src_y & !1) << 16) | (lp.src_x & !1));
            self.wr(pipe_reg(PLANE_COLOR_CTL_6_A, pipe), PLANE_COLOR_PLANE_GAMMA_DISABLE);
            self.wr(pipe_reg(PLANE_CTL_6_A, pipe), y_ctl);
            self.wr(pipe_reg(PLANE_SURF_6_A, pipe), y_surf);

            // Overlay Plane 2 (HDR plane with CUS) carries the half-resolution UV plane.
            let uv_ctl = (1u32 << 31) | fmt_bits | (tile_bits & !PLANE_CTL_RENDER_DECOMPRESSION_ENABLE);
            let cus_ctl = PLANE_CUS_ENABLE
                | PLANE_CUS_Y_PLANE_6_ICL
                | PLANE_CUS_VPHASE_SIGN_NEGATIVE
                | PLANE_CUS_VPHASE_0_25;
            self.wr(pipe_reg(PLANE_STRIDE_2_A, pipe), uv_stride);
            self.wr(
                pipe_reg(PLANE_POS_2_A, pipe),
                if need_scale { 0 } else { (dst_y << 16) | dst_x },
            );
            self.wr(pipe_reg(PLANE_SIZE_2_A, pipe), ((uv_h - 1) << 16) | (uv_w - 1));
            self.wr(pipe_reg(PLANE_OFFSET_2_A, pipe), ((lp.src_y / 2) << 16) | (lp.src_x / 2));
            self.wr(pipe_reg(PLANE_AUX_DIST_2_A, pipe), 0);
            self.wr(pipe_reg(PLANE_AUX_OFFSET_2_A, pipe), 0);
            self.wr(pipe_reg(PLANE_CUS_CTL_2_A, pipe), cus_ctl);
            self.wr(pipe_reg(PLANE_COLOR_CTL_2_A, pipe), color_ctl);
            self.wr(pipe_reg(PLANE_CTL_2_A, pipe), uv_ctl);
            self.wr(pipe_reg(PLANE_SURF_2_A, pipe), uv_surf);
        } else {
            // Ensure linked Y plane 6 and CUS are off for single-plane RGB/YUYV overlay.
            self.wr(pipe_reg(PLANE_CTL_6_A, pipe), 0);
            self.wr(pipe_reg(PLANE_SURF_6_A, pipe), 0);
            self.wr(pipe_reg(PLANE_CUS_CTL_2_A, pipe), 0);

            let stride_units = lp.pitch.div_ceil(stride_unit).max(1);
            let main_surf = main_base.wrapping_add(lp.offset) & !0xfff;
            let (aux_dist, ccs_ok) = if is_ccs && !is_yuv {
                let aux_surf = aux_base.wrapping_add(lp.aux_offset) & !0xfff;
                if aux_surf > main_surf {
                    ((aux_surf - main_surf) & !0xfff, true)
                } else {
                    (0, false)
                }
            } else {
                (0, false)
            };
            let eff_tile = if is_ccs && !ccs_ok {
                tile_bits & !PLANE_CTL_RENDER_DECOMPRESSION_ENABLE
            } else {
                tile_bits
            };
            let ctl = (1u32 << 31) | fmt_bits | eff_tile;
            self.wr(pipe_reg(PLANE_STRIDE_2_A, pipe), stride_units);
            self.wr(
                pipe_reg(PLANE_POS_2_A, pipe),
                if need_scale { 0 } else { (dst_y << 16) | dst_x },
            );
            self.wr(pipe_reg(PLANE_SIZE_2_A, pipe), ((src_h - 1) << 16) | (src_w - 1));
            self.wr(pipe_reg(PLANE_OFFSET_2_A, pipe), (lp.src_y << 16) | lp.src_x);
            self.wr(pipe_reg(PLANE_AUX_DIST_2_A, pipe), aux_dist);
            self.wr(pipe_reg(PLANE_AUX_OFFSET_2_A, pipe), 0);
            self.wr(pipe_reg(PLANE_COLOR_CTL_2_A, pipe), color_ctl);
            self.wr(pipe_reg(PLANE_CTL_2_A, pipe), ctl);
            self.wr(pipe_reg(PLANE_SURF_2_A, pipe), main_surf);
        }

        if self.pipes[pipe].vrr_enabled {
            self.wr(pipe_reg(TRANS_PUSH_A, pipe), TRANS_PUSH_EN | TRANS_PUSH_SEND);
        }

        let prev = self.pipes[pipe].active_overlay_bo.replace(lp.bo.clone());
        self.pipes[pipe].prev_overlay_bo = prev;
        let prev_aux = core::mem::replace(&mut self.pipes[pipe].active_overlay_aux_bo, lp.aux_bo.clone());
        self.pipes[pipe].prev_overlay_aux_bo = prev_aux;
        Ok(())
    }

    fn disable_overlay(&mut self, pipe: usize) {
        let was_active = self.pipes[pipe].overlay_active;
        let ps_off = pipe * 0x800;
        self.wr(PS_CTRL_1A + ps_off, 0);
        self.wr(PS_WIN_SZ_1A + ps_off, 0);
        self.wr(pipe_reg(PLANE_CUS_CTL_2_A, pipe), 0);
        self.wr(pipe_reg(PLANE_CTL_2_A, pipe), 0);
        self.wr(pipe_reg(PLANE_SURF_2_A, pipe), 0);
        self.wr(pipe_reg(PLANE_CTL_6_A, pipe), 0);
        self.wr(pipe_reg(PLANE_SURF_6_A, pipe), 0);
        self.pipes[pipe].overlay_active = false;
        self.pipes[pipe].overlay_planar = false;
        self.pipes[pipe].active_overlay_bo = None;
        self.pipes[pipe].active_overlay_aux_bo = None;
        if was_active && self.pipes[pipe].enabled {
            // Wait one vblank so Overlay planes finish scanning out and release DDB blocks
            // before expanding Primary DDB into the reclaimed range.
            fsleep(Delta::from_millis(20));
            self.program_pipe_watermarks_and_ddb(pipe);
            let pri_surf = self.rd(pipe_reg(PLANE_SURF_1_A, pipe));
            if pri_surf != 0 {
                self.wr(pipe_reg(PLANE_SURF_1_A, pipe), pri_surf);
            }
        }
    }

    fn program_cursor(&mut self, pipe: usize, lc: &LastCursor) -> Result {
        let mode = match (lc.width, lc.height) {
            (64, 64) => MCURSOR_MODE_64_ARGB_AX,
            (128, 128) => MCURSOR_MODE_128_ARGB_AX,
            (256, 256) => MCURSOR_MODE_256_ARGB_AX,
            _ => return Err(EINVAL),
        };
        // Fast path: if the cursor BO is unchanged, skip GGTT remapping and only update POS/BASE.
        let same_bo = self.pipes[pipe]
            .active_cursor_bo
            .as_ref()
            .is_some_and(|cur| core::ptr::eq(&**cur, &*lc.bo))
            && self.pipes[pipe].cursor_ggtt != 0;
        let ggtt = if same_bo {
            self.pipes[pipe].cursor_ggtt
        } else {
            let slot_idx = self.pipes[pipe].cursor_next_slot & 1;
            let addr = CURSOR_SLOTS[pipe][slot_idx];
            self.map_ggtt_slot(&lc.bo, addr, CURSOR_SLOT_BYTES)?;
            self.pipes[pipe].cursor_next_slot ^= 1;
            self.pipes[pipe].cursor_ggtt = addr;
            let prev = self.pipes[pipe].active_cursor_bo.replace(lc.bo.clone());
            self.pipes[pipe].prev_cursor_bo = prev;
            addr
        };
        let x_enc = if lc.x < 0 {
            (1u32 << 15) | (lc.x.unsigned_abs() & 0x7fff)
        } else {
            (lc.x as u32) & 0x7fff
        };
        let y_enc = if lc.y < 0 {
            (1u32 << 31) | ((lc.y.unsigned_abs() & 0x7fff) << 16)
        } else {
            ((lc.y as u32) & 0x7fff) << 16
        };
        self.wr(pipe_reg(CUR_CTL_A, pipe), MCURSOR_PIPE_GAMMA_ENABLE | mode);
        self.wr(pipe_reg(CUR_POS_A, pipe), y_enc | x_enc);
        self.wr(pipe_reg(CUR_BASE_A, pipe), ggtt);
        Ok(())
    }

    fn disable_cursor(&mut self, pipe: usize) {
        self.wr(pipe_reg(CUR_CTL_A, pipe), 0);
        self.wr(pipe_reg(CUR_BASE_A, pipe), 0);
        self.pipes[pipe].active_cursor_bo = None;
        self.pipes[pipe].cursor_ggtt = 0;
    }
}

/// IRQ-safe MMIO handle for `enable_vblank`, `disable_vblank`, and
/// `vblank_counter`, which DRM core invokes under `event_lock` / `vblank_time_lock`
/// spinlocks and from hard-IRQ (`drm_crtc_handle_vblank`).
struct IrqBar {
    bar: Option<Arc<Bar0<'static>>>,
    pipe_enabled: [bool; NUM_PIPES],
    vblank_enabled: [bool; NUM_PIPES],
}

impl IrqBar {
    fn arm_vblank_hw(&self, pipe: usize) {
        if let Some(bar) = &self.bar {
            let off = pipe * 0x10;
            let _ = bar.try_write32(GEN8_PIPE_VBLANK, GEN8_DE_PIPE_IIR_BASE + off);
            let ier = bar.try_read32(GEN8_DE_PIPE_IER_BASE + off).unwrap_or(0) | GEN8_PIPE_VBLANK;
            let _ = bar.try_write32(ier, GEN8_DE_PIPE_IER_BASE + off);
            let imr = bar.try_read32(GEN8_DE_PIPE_IMR_BASE + off).unwrap_or(0) & !GEN8_PIPE_VBLANK;
            let _ = bar.try_write32(imr, GEN8_DE_PIPE_IMR_BASE + off);
            let _ = bar.try_write32(GEN11_DISPLAY_IRQ_ENABLE, GEN11_DISPLAY_INT_CTL);
        }
    }

    fn disable_vblank_hw(&self, pipe: usize) {
        if let Some(bar) = &self.bar {
            let off = pipe * 0x10;
            let imr = bar.try_read32(GEN8_DE_PIPE_IMR_BASE + off).unwrap_or(0) | GEN8_PIPE_VBLANK;
            let _ = bar.try_write32(imr, GEN8_DE_PIPE_IMR_BASE + off);
            let _ = bar.try_write32(GEN8_PIPE_VBLANK, GEN8_DE_PIPE_IIR_BASE + off);
        }
    }
}

/// Thread-safe, `'static` bridge passed to `kernel::drm::kms::DualPipeKms`.
/// Detached cleanly in `I915RsPciDriver::unbind` before `'bound` ends.
pub(crate) struct DisplayBridge {
    inner: Arc<Mutex<Option<DisplayInner>>>,
    irq: Arc<SpinLockIrq<IrqBar>>,
}

impl DisplayBridge {
    /// Creates a new Tiger Lake dual-pipe (`eDP-1` + `HDMI-A-1`) display controller.
    ///
    /// # Safety
    /// Caller MUST call [`DisplayBridge::detach`] before `'bound` ends.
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
            pipes: [
                PipeState::new(DEFAULT_EDP_MODE),
                PipeState::new(DEFAULT_HDMI_MODE),
                PipeState::new(DEFAULT_HDMI_MODE),
                PipeState::new(DEFAULT_HDMI_MODE),
            ],
            pwm_freq: 91_428,
            pwm_duty: 45_714,
            cached_edp_edid: None,
            wm_latency_us: [4, 15, 30, 50, 75, 100, 120, 150],
            sagv_block_time_us: 30,
            audio_freq_cntrl: AUD_FREQ_GEN12,
            audio_rate: [0; NUM_PIPES],
            audio_power_refs: 0,
            dmc: None,
            dmc_loaded: false,
            fbc_cfb_ready: false,
            fbc_active: false,
            fbc_dims: (0, 0, 0),
            psr_supported: false,
            psr_enabled: false,
            psr_active: false,
        };
        inner.detect_initial_state();
        let init_en = [
            inner.pipes[0].enabled,
            inner.pipes[1].enabled,
            inner.pipes[2].enabled,
            inner.pipes[3].enabled,
        ];
        let inner = Arc::pin_init(new_mutex!(Some(inner)), GFP_KERNEL)?;
        let irq = Arc::pin_init(
            new_spinlock_irq!(IrqBar {
                bar: Some(irq_bar),
                pipe_enabled: init_en,
                vblank_enabled: [false; NUM_PIPES],
            }),
            GFP_KERNEL,
        )?;
        Ok(Self { inner, irq })
    }

    /// Cleanly suspends active display pipes before S0ix/S3 sleep.
    pub(crate) fn suspend(&self) {
        {
            let mut irq = self.irq.lock();
            for p in 0..NUM_PIPES {
                irq.pipe_enabled[p] = false;
                irq.disable_vblank_hw(p);
            }
        }
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            for p in 0..NUM_PIPES {
                if d.pipes[p].enabled {
                    d.disable_pipe(p);
                }
            }
            d.maybe_downclock_cdclk();
            d.sync_power_wells_and_dc();
        }
    }

    /// Logs a display FIFO underrun reported by hard-IRQ (called in threaded-IRQ context).
    pub(crate) fn log_underrun(&self, pipe_mask: u8) {
        let guard = self.inner.lock();
        if let Some(d) = (&*guard).as_ref() {
            dev_warn!(
                d.pdev(),
                "Display FIFO underrun on pipe mask {:#x} (dbuf0={:#x} dbuf1={:#x} abox0={:#x} abox1={:#x} arb2={:#x})\n",
                pipe_mask,
                d.rd(DBUF_CTL_S0),
                d.rd(DBUF_CTL_S1),
                d.rd(MBUS_ABOX0_CTL),
                d.rd(MBUS_ABOX1_CTL),
                d.rd(DISP_ARB_CTL2),
            );
        }
    }

    /// Logs a Type-C HPD interrupt and checks/retrains active TC DP links if sync was lost.
    pub(crate) fn log_tc_hpd(&self, tc_hpd_ctl: u32) {
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else {
            return;
        };
        dev_info!(d.pdev(), "TC HPD event: ctl={:#x}\n", tc_hpd_ctl);
        d.disable_dc_states();
        for tc in 0..2usize {
            let pipe = 2 + tc;
            if !d.pipes[pipe].enabled || !d.tc_port_connected(tc) {
                continue;
            }
            let aux_ctl = DP_AUX_CTL_TC1 + tc * 0x100;
            let mut st = [0u8; 6];
            if d.dpcd_read_ch(aux_ctl, 0x202, &mut st) {
                let aligned = (st[2] & 0x01) != 0;
                let lanes_ok = (st[0] & 0x77) == 0x77;
                if !aligned || !lanes_ok {
                    dev_warn!(
                        d.pdev(),
                        "DP-{} (TC{}) link lost on HPD (dpcd={:02x},{:02x},{:02x}); retraining\n",
                        tc + 1,
                        tc + 1,
                        st[0],
                        st[1],
                        st[2],
                    );
                    let mode = d.pipes[pipe].mode;
                    let lp = d.pipes[pipe].last_plane.clone();
                    let lo = d.pipes[pipe].last_overlay.clone();
                    let lc = d.pipes[pipe].last_cursor.clone();
                    d.disable_pipe(pipe);
                    d.enable_tc_dp_pipe(pipe, tc, &mode);
                    if let Some(lp) = lp {
                        let _ = d.program_plane(pipe, &lp);
                    }
                    if let Some(lo) = lo {
                        let _ = d.program_overlay(pipe, &lo);
                    }
                    if let Some(lc) = lc {
                        let _ = d.program_cursor(pipe, &lc);
                    }
                }
            }
        }
        d.sync_power_wells_and_dc();
    }

    /// Restores active display pipes (`eDP-1`, `HDMI-A-1`, `DP-1` USB-C) and HPD after S0ix/S3 resume.
    pub(crate) fn resume(&self) {
        let mut restored = [false; NUM_PIPES];
        {
            let mut guard = self.inner.lock();
            if let Some(d) = (&mut *guard).as_mut() {
                d.disable_dc_states();
                d.takeover_bios_power_wells();
                if let Some(ref dmc) = d.dmc {
                    d.dmc_loaded = dmc.upload(&d.bar, d.pdev());
                }
                d.init_gen12_mbus_and_ipc();
                d.enable_hpd_irqs();
                // Proactively restore CDCLK to at least 307.2 MHz (533.25 MHz pixel clock tier)
                // before enabling any pipe so hotplugging 4K@60 later never needs all pipes off.
                let max_clk = d
                    .pipes
                    .iter()
                    .filter(|p| p.last_plane.is_some())
                    .map(|p| p.mode.clock_khz)
                    .max()
                    .unwrap_or(0)
                    .max(533_250);
                d.ensure_cdclk_for(max_clk);
                for p in 0..NUM_PIPES {
                    if let Some(lp) = d.pipes[p].last_plane.clone() {
                        let mode = d.pipes[p].mode;
                        if p == 0 {
                            d.enable_edp_pipe_a(&mode);
                        } else if p == 1 && d.hdmi_b_connected() {
                            d.enable_hdmi_pipe_b(&mode);
                        } else if (p == 2 || p == 3) && d.tc_port_connected(p - 2) {
                            d.enable_tc_dp_pipe(p, p - 2, &mode);
                        }
                        if d.pipes[p].enabled {
                            let _ = d.program_plane(p, &lp);
                            if let Some(lo) = d.pipes[p].last_overlay.clone() {
                                let _ = d.program_overlay(p, &lo);
                            }
                            if let Some(lc) = d.pipes[p].last_cursor.clone() {
                                let _ = d.program_cursor(p, &lc);
                            }
                            restored[p] = true;
                        }
                    }
                }
                d.sync_power_wells_and_dc();
            }
        }
        let mut irq = self.irq.lock();
        for p in 0..NUM_PIPES {
            if restored[p] {
                irq.pipe_enabled[p] = true;
                if irq.vblank_enabled[p] {
                    irq.arm_vblank_hw(p);
                }
            }
        }
    }

    /// Disables all planes, clears scanout GGTT slots, drops held BO refs, and
    /// detaches BAR0 / PCI references before `'bound` ends.
    pub(crate) fn detach(&self) {
        {
            let mut irq = self.irq.lock();
            for p in 0..NUM_PIPES {
                irq.pipe_enabled[p] = false;
                irq.vblank_enabled[p] = false;
                irq.disable_vblank_hw(p);
            }
            irq.bar = None;
        }
        let mut guard = self.inner.lock();
        if let Some(mut d) = guard.take() {
            d.disable_dc_states();
            for p in 0..NUM_PIPES {
                let ps_off = p * 0x800;
                d.wr(PS_CTRL_1A + ps_off, 0);
                d.wr(PS_WIN_SZ_1A + ps_off, 0);
                d.wr(pipe_reg(CUR_CTL_A, p), 0);
                d.wr(pipe_reg(CUR_BASE_A, p), 0);
                d.wr(pipe_reg(PLANE_CUS_CTL_2_A, p), 0);
                d.wr(pipe_reg(PLANE_CTL_2_A, p), 0);
                d.wr(pipe_reg(PLANE_SURF_2_A, p), 0);
                d.wr(pipe_reg(PLANE_CTL_6_A, p), 0);
                d.wr(pipe_reg(PLANE_SURF_6_A, p), 0);
                d.wr(pipe_reg(PLANE_CTL_1_A, p), 0);
                d.wr(pipe_reg(PLANE_SURF_1_A, p), 0);
            }
            fsleep(Delta::from_millis(20));
            d.clear_scanout_ggtt();
            for p in 0..NUM_PIPES {
                d.pipes[p].active_bo = None;
                d.pipes[p].prev_bo = None;
                d.pipes[p].active_aux_bo = None;
                d.pipes[p].prev_aux_bo = None;
                d.pipes[p].last_plane = None;
                d.pipes[p].active_overlay_bo = None;
                d.pipes[p].prev_overlay_bo = None;
                d.pipes[p].active_overlay_aux_bo = None;
                d.pipes[p].prev_overlay_aux_bo = None;
                d.pipes[p].last_overlay = None;
                d.pipes[p].active_cursor_bo = None;
                d.pipes[p].prev_cursor_bo = None;
                d.pipes[p].last_cursor = None;
            }
        }
    }
}

impl DisplayCallbacks for DisplayBridge {
    type Object = Bo;

    fn is_connected(&self, pipe: usize) -> bool {
        if pipe == 0 {
            return true;
        }
        let guard = self.inner.lock();
        match (&*guard).as_ref() {
            Some(d) if pipe == 1 => d.hdmi_b_connected(),
            Some(d) if pipe == 2 || pipe == 3 => {
                let conn = d.tc_port_connected(pipe - 2);
                if !conn {
                    d.sync_tc_cold();
                }
                conn
            }
            _ => false,
        }
    }

    fn read_edid(&self, pipe: usize, out: &mut [u8; 256]) -> usize {
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else {
            return 0;
        };
        let n = match pipe {
            0 => d.read_edid_aux(out),
            1 => d.read_edid_hdmi_b(out),
            2 | 3 => d.read_edid_tc_dp(pipe - 2, out),
            _ => 0,
        };
        // Only gate power wells / arm DC states once at least one pipe has been
        // configured (avoiding DC6 cycles during early KMS/fbdev probe).
        if d.pipes.iter().any(|p| p.enabled) {
            d.sync_power_wells_and_dc();
        }
        n
    }

    fn fallback_mode(&self, pipe: usize) -> Option<ModeTiming> {
        let guard = self.inner.lock();
        match (&*guard).as_ref() {
            Some(d) if pipe < NUM_PIPES => {
                let ok = match pipe {
                    0 => true,
                    1 => d.hdmi_b_connected(),
                    2 | 3 => d.tc_port_connected(pipe - 2),
                    _ => false,
                };
                if ok { Some(d.pipes[pipe].mode) } else { None }
            }
            _ if pipe == 0 => Some(DEFAULT_EDP_MODE),
            _ => None,
        }
    }

    fn enable_pipe(&self, pipe: usize, mode: &ModeTiming) {
        if pipe >= NUM_PIPES {
            return;
        }
        {
            let mut guard = self.inner.lock();
            if let Some(d) = (&mut *guard).as_mut() {
                match pipe {
                    0 => d.enable_edp_pipe_a(mode),
                    1 => d.enable_hdmi_pipe_b(mode),
                    2 | 3 => d.enable_tc_dp_pipe(pipe, pipe - 2, mode),
                    _ => {}
                }
                d.sync_power_wells_and_dc();
            }
        }
        let mut irq = self.irq.lock();
        irq.pipe_enabled[pipe] = true;
        if irq.vblank_enabled[pipe] {
            irq.arm_vblank_hw(pipe);
        }
    }

    fn disable_pipe(&self, pipe: usize) {
        if pipe >= NUM_PIPES {
            return;
        }
        {
            let mut irq = self.irq.lock();
            irq.pipe_enabled[pipe] = false;
            irq.disable_vblank_hw(pipe);
        }
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            d.disable_pipe(pipe);
            d.maybe_downclock_cdclk();
            d.sync_power_wells_and_dc();
        }
    }

    fn update_plane(&self, pipe: usize, plane: Option<ScanoutPlane<'_, Bo>>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        match plane {
            Some(p) => {
                let lp = LastPlane {
                    bo: ARef::from(p.obj),
                    aux_bo: p.aux_obj.map(ARef::from),
                    offset: p.offset,
                    aux_offset: p.aux_offset,
                    aux_pitch: p.aux_pitch,
                    width: p.width,
                    height: p.height,
                    pitch: p.pitch,
                    format: p.format,
                    modifier: p.modifier,
                    src_x: p.src_x,
                    src_y: p.src_y,
                    src_w: p.src_w,
                    src_h: p.src_h,
                    dst_x: p.dst_x,
                    dst_y: p.dst_y,
                    dst_w: p.dst_w,
                    dst_h: p.dst_h,
                    color_encoding: p.color_encoding,
                    color_range: p.color_range,
                    blend_mode: p.blend_mode,
                    async_flip: p.async_flip,
                };
                if d.program_plane(pipe, &lp).is_ok() {
                    let mut saved = lp;
                    saved.async_flip = false;
                    d.pipes[pipe].last_plane = Some(saved);
                }
            }
            None => {
                d.wr(pipe_reg(PLANE_CTL_1_A, pipe), 0);
                d.wr(pipe_reg(PLANE_SURF_1_A, pipe), 0);
                d.pipes[pipe].active_bo = None;
                d.pipes[pipe].active_aux_bo = None;
                d.pipes[pipe].last_plane = None;
            }
        }
    }

    fn update_overlay(&self, pipe: usize, plane: Option<ScanoutPlane<'_, Bo>>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        match plane {
            Some(p) => {
                let lp = LastPlane {
                    bo: ARef::from(p.obj),
                    aux_bo: p.aux_obj.map(ARef::from),
                    offset: p.offset,
                    aux_offset: p.aux_offset,
                    aux_pitch: p.aux_pitch,
                    width: p.width,
                    height: p.height,
                    pitch: p.pitch,
                    format: p.format,
                    modifier: p.modifier,
                    src_x: p.src_x,
                    src_y: p.src_y,
                    src_w: p.src_w,
                    src_h: p.src_h,
                    dst_x: p.dst_x,
                    dst_y: p.dst_y,
                    dst_w: p.dst_w,
                    dst_h: p.dst_h,
                    color_encoding: p.color_encoding,
                    color_range: p.color_range,
                    blend_mode: p.blend_mode,
                    async_flip: false,
                };
                if d.program_overlay(pipe, &lp).is_ok() {
                    d.pipes[pipe].last_overlay = Some(lp);
                }
            }
            None => {
                d.disable_overlay(pipe);
                d.pipes[pipe].last_overlay = None;
            }
        }
    }

    fn update_cursor(&self, pipe: usize, cursor: Option<CursorPlane<'_, Bo>>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        match cursor {
            Some(c) => {
                let lc = LastCursor {
                    bo: ARef::from(c.obj),
                    width: c.width,
                    height: c.height,
                    x: c.x,
                    y: c.y,
                };
                if d.program_cursor(pipe, &lc).is_ok() {
                    d.pipes[pipe].last_cursor = Some(lc);
                }
            }
            None => {
                d.disable_cursor(pipe);
                d.pipes[pipe].last_cursor = None;
            }
        }
    }

    fn set_degamma_lut(&self, pipe: usize, lut: Option<&[u16; 33]>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        d.pipes[pipe].degamma_lut = lut.and_then(|t| KBox::new(*t, GFP_KERNEL).ok());
        if d.pipes[pipe].enabled {
            d.apply_degamma_lut(pipe, lut);
        }
    }

    fn set_ctm(&self, pipe: usize, ctm: Option<&[u64; 9]>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        d.pipes[pipe].ctm = ctm.and_then(|m| KBox::new(*m, GFP_KERNEL).ok());
        if d.pipes[pipe].enabled {
            d.apply_ctm(pipe, ctm);
        }
    }

    fn set_gamma_lut(&self, pipe: usize, lut: Option<&[u32; 256]>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        d.pipes[pipe].gamma_lut = lut.and_then(|t| KBox::new(*t, GFP_KERNEL).ok());
        if d.pipes[pipe].enabled {
            d.apply_gamma_lut(pipe, lut);
        }
    }

    fn set_hdr_metadata(&self, pipe: usize, payload: Option<&[u8; 26]>) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        let next = payload.copied();
        if d.pipes[pipe].hdr_metadata == next {
            return;
        }
        d.pipes[pipe].hdr_metadata = next;
        if d.pipes[pipe].enabled {
            d.apply_hdr_metadata(pipe, payload);
        }
    }

    fn set_vrr(&self, pipe: usize, enabled: bool) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else { return };
        if d.pipes[pipe].vrr_enabled == enabled {
            return;
        }
        d.pipes[pipe].vrr_enabled = enabled;
        if d.pipes[pipe].enabled {
            if pipe == 0 && enabled {
                d.disable_edp_psr1();
            }
            d.apply_vrr(pipe, enabled);
            if pipe == 0 && !enabled {
                d.enable_edp_psr1();
            }
        }
    }

    fn vrr_range(&self, pipe: usize) -> Option<(u16, u16)> {
        if pipe >= NUM_PIPES {
            return None;
        }
        let guard = self.inner.lock();
        (&*guard).as_ref().and_then(|d| d.pipes[pipe].vrr_range)
    }

    fn enable_vblank(&self, pipe: usize) -> Result {
        if pipe >= NUM_PIPES {
            return Err(EINVAL);
        }
        let mut irq = self.irq.lock();
        irq.vblank_enabled[pipe] = true;
        if irq.pipe_enabled[pipe] {
            irq.arm_vblank_hw(pipe);
        }
        Ok(())
    }

    fn disable_vblank(&self, pipe: usize) {
        if pipe >= NUM_PIPES {
            return;
        }
        let mut irq = self.irq.lock();
        irq.vblank_enabled[pipe] = false;
        irq.disable_vblank_hw(pipe);
    }

    fn vblank_counter(&self, pipe: usize) -> u32 {
        if pipe >= NUM_PIPES {
            return 0;
        }
        let irq = self.irq.lock();
        match &irq.bar {
            Some(bar) => bar.try_read32(pipe_reg(PIPE_FRMCOUNT_A, pipe)).unwrap_or(0),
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
            if d.pipes[0].enabled {
                d.wr(BXT_BLC_PWM_DUTY1, d.pwm_duty);
            }
        }
    }

    fn audio_get_power(&self) {
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            d.audio_power_refs = d.audio_power_refs.saturating_add(1);
            d.ensure_core_power_wells();
            d.wr(AUD_FREQ_CNTRL, d.audio_freq_cntrl);
            d.wr(AUD_PIN_BUF_CTL, d.rd(AUD_PIN_BUF_CTL) | AUD_PIN_BUF_ENABLE);
        }
    }

    fn audio_put_power(&self) {
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            d.audio_power_refs = d.audio_power_refs.saturating_sub(1);
            d.sync_power_wells_and_dc();
        }
    }

    fn audio_codec_wake_override(&self, enable: bool) {
        let mut guard = self.inner.lock();
        if let Some(d) = (&mut *guard).as_mut() {
            d.ensure_core_power_wells();
            d.wr(AUD_FREQ_CNTRL, d.audio_freq_cntrl);
            d.wr(AUD_PIN_BUF_CTL, d.rd(AUD_PIN_BUF_CTL) | AUD_PIN_BUF_ENABLE);
            let cur = d.rd(HSW_AUD_CHICKENBIT);
            d.wr(HSW_AUD_CHICKENBIT, cur & !SKL_AUD_CODEC_WAKE_SIGNAL);
            fsleep(Delta::from_millis(1));
            if enable {
                let cur = d.rd(HSW_AUD_CHICKENBIT);
                d.wr(HSW_AUD_CHICKENBIT, cur | SKL_AUD_CODEC_WAKE_SIGNAL);
                fsleep(Delta::from_millis(1));
            } else {
                d.sync_power_wells_and_dc();
            }
        }
    }

    fn audio_get_cdclk_khz(&self) -> i32 {
        let guard = self.inner.lock();
        if let Some(d) = (&*guard).as_ref() {
            let dec = d.rd(CDCLK_CTL) & 0x7ff;
            return match dec {
                0x518.. => 652_800,
                0x458.. => 556_800,
                0x264.. => 307_200,
                0x158.. => 172_800,
                _ => ((dec + 2) * 500) as i32,
            };
        }
        307_200
    }

    fn audio_sync_rate(&self, port: i32, _pipe: i32, rate: i32) -> i32 {
        let mut guard = self.inner.lock();
        let Some(d) = (&mut *guard).as_mut() else {
            return -19; // -ENODEV
        };
        let target_pipe = match port {
            1 if d.pipes[1].enabled => Some(1usize),
            3 if d.pipes[2].enabled => Some(2usize),
            4 if d.pipes[3].enabled => Some(3usize),
            _ => None,
        };
        let Some(p) = target_pipe else {
            return -19; // -ENODEV
        };
        d.audio_rate[p] = rate;
        d.update_pipe_audio_config(p);
        0
    }

    fn audio_port_for_pipe(&self, pipe: usize) -> i32 {
        let guard = self.inner.lock();
        let Some(d) = (&*guard).as_ref() else {
            return -1;
        };
        match pipe {
            1 if d.pipes[1].enabled && d.pipes[1].has_audio => 1, // PORT_B (HDMI-A-1)
            2 if d.pipes[2].enabled && d.pipes[2].has_audio => 3, // PORT_TC1 (DP-1)
            3 if d.pipes[3].enabled && d.pipes[3].has_audio => 4, // PORT_TC2 (DP-2)
            _ => -1,
        }
    }
}

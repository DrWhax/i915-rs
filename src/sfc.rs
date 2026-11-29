//! Scaling and format conversion of decoded pictures on the video
//! enhancement engine: a picture passes through VEBOX (with every one of its
//! filters off) into the scaler and format converter (SFC), which writes it
//! at another size and, if asked, as RGB.
//!
//! The decoder can only write Y-tiled NV12. The converter can write RGB as
//! plain (linear) rows, which is what other devices and the CPU want, so a
//! picture can leave the GPU that way without a CPU pass over its pixels.
//! NV12 output has to be Y-tiled: written linearly, parts of the picture
//! never arrive (seen on Alder Lake-N, whatever the pitch).
//!
//! Command layouts and constants follow iHD: the tables below are what it
//! sends, word for word, and the generated commands are compared with its
//! captures in the tests.

use crate::batch::Batch;
use crate::drm::{Bo, Context, Device, Engine};
use crate::error::{Error, Result};
use crate::mfx;
use crate::surface::Nv12Layout;

const TIMEOUT_NS: i64 = 5_000_000_000;

/// Memory attributes (cache policy index, shifted) as iHD uses them here.
const ATTR_PICTURE: u32 = 2 << 1;
const ATTR_OUTPUT: u32 = 3 << 1;
const ATTR_LINE_BUFFER: u32 = 7 << 1;

/// Offsets of the state blocks within the VEBOX state buffer. All of them
/// stay zero: no VEBOX filter is in use.
const STATE_BLOCKS: [u64; 5] = [0, 0x1000, 0x2000, 0x4000, 0x5000];
const STATE_LAST_BLOCK: u64 = 0x6000;
const STATE_BYTES: u64 = 0x8000;

/// SFC_AVS_STATE: sharpness and transition settings of the adaptive scaler.
const AVS_STATE: [u32; 4] = [
    0x75020002, 0xff000045, 0x00070014, 0x00000004,
];
/// SFC_AVS_LUMA_COEFF_TABLE: the 32-phase polyphase filter for luma.
/// iHD sends the same table for every size and ratio captured (1:1 and upscaling).
const AVS_LUMA_COEFFICIENTS: [u32; 129] = [
    0x7505007f, 0x00000000, 0x40400000, 0x00000000, 0x00000000, 0x0101ffff, 0x4040fefe, 0xffff0202,
    0x00000101, 0x0202ffff, 0x4141fcfc, 0xfefe0404, 0xffff0101, 0x0303ffff, 0x3f3ffbfb, 0xfdfd0606,
    0xffff0202, 0x0303fefe, 0x4040f9f9, 0xfcfc0909, 0xffff0202, 0x0404fefe, 0x3f3ff8f8, 0xfbfb0b0b,
    0xfefe0303, 0x0505fdfd, 0x3e3ef7f7, 0xfafa0e0e, 0xfefe0303, 0x0505fdfd, 0x3d3df5f5, 0xf9f91111,
    0xfefe0404, 0x0606fdfd, 0x3b3bf5f5, 0xf8f81414, 0xfdfd0404, 0x0606fcfc, 0x3b3bf4f4, 0xf7f71616,
    0xfdfd0505, 0x0707fcfc, 0x3939f3f3, 0xf6f61919, 0xfdfd0505, 0x0707fcfc, 0x3737f3f3, 0xf5f51c1c,
    0xfcfc0606, 0x0707fcfc, 0x3535f2f2, 0xf5f51f1f, 0xfcfc0606, 0x0707fcfc, 0x3232f2f2, 0xf4f42222,
    0xfcfc0707, 0x0707fcfc, 0x3030f2f2, 0xf3f32525, 0xfcfc0707, 0x0707fcfc, 0x2d2df2f2, 0xf3f32828,
    0xfcfc0707, 0x0707fcfc, 0x2929f3f3, 0xf3f32b2b, 0xfcfc0707, 0x0707fcfc, 0x2828f3f3, 0xf2f22d2d,
    0xfcfc0707, 0x0707fcfc, 0x2525f3f3, 0xf2f23030, 0xfcfc0707, 0x0707fcfc, 0x2222f4f4, 0xf2f23232,
    0xfcfc0707, 0x0606fcfc, 0x1f1ff5f5, 0xf2f23535, 0xfcfc0707, 0x0606fcfc, 0x1c1cf5f5, 0xf3f33737,
    0xfcfc0707, 0x0505fdfd, 0x1919f6f6, 0xf3f33939, 0xfcfc0707, 0x0505fdfd, 0x1616f7f7, 0xf4f43b3b,
    0xfcfc0606, 0x0404fdfd, 0x1414f8f8, 0xf5f53b3b, 0xfdfd0606, 0x0404fefe, 0x1111f9f9, 0xf5f53d3d,
    0xfdfd0505, 0x0303fefe, 0x0e0efafa, 0xf7f73e3e, 0xfdfd0505, 0x0303fefe, 0x0b0bfbfb, 0xf8f83f3f,
    0xfefe0404, 0x0202ffff, 0x0909fcfc, 0xf9f94040, 0xfefe0303, 0x0202ffff, 0x0606fdfd, 0xfbfb3f3f,
    0xffff0303, 0x0101ffff, 0x0404fefe, 0xfcfc4141, 0xffff0202, 0x01010000, 0x0202ffff, 0xfefe4040,
    0xffff0101,
];
/// SFC_AVS_CHROMA_COEFF_TABLE: the same for chroma.
const AVS_CHROMA_COEFFICIENTS: [u32; 65] = [
    0x7506003f, 0x40400000, 0x00000000, 0x4040feff, 0x00000201, 0x403ffdfe, 0xff000403, 0x3f3efcfd,
    0xff000605, 0x403efafc, 0xfe000806, 0x403cf9fc, 0xfd000a08, 0x3e3cf8fb, 0xfdff0d0a, 0x3d39f8fb,
    0xfcff0f0d, 0x3c37f7fb, 0xfbff120f, 0x3935f7fb, 0xfbff1511, 0x3833f6fb, 0xfafe1814, 0x3531f6fb,
    0xfafe1b16, 0x332ef6fb, 0xf9fe1e19, 0x322cf6fb, 0xf8fd201c, 0x2f29f6fb, 0xf8fd231f, 0x2c27f7fc,
    0xf7fc2621, 0x2924f7fc, 0xf7fc2924, 0x2621f7fc, 0xf7fc2c27, 0x231ff8fd, 0xf6fb2f29, 0x201cf8fd,
    0xf6fb322c, 0x1e19f9fe, 0xf6fb332e, 0x1b16fafe, 0xf6fb3531, 0x1814fafe, 0xf6fb3833, 0x1511fbff,
    0xf7fb3935, 0x120ffbff, 0xf7fb3c37, 0x0f0dfcff, 0xf8fb3d39, 0x0d0afdff, 0xf8fb3e3c, 0x0a08fd00,
    0xf9fc403c, 0x0806fe00, 0xfafc403e, 0x0605ff00, 0xfcfd3f3e, 0x0403ff00, 0xfdfe403f, 0x02010000,
    0xfeff4040,
];
/// SFC_IEF_STATE: edge enhancement off, and the matrix that turns limited-range
/// BT.601 YCbCr into full-range RGB.
const IEF_AND_COLOUR_CONVERSION: [u32; 24] = [
    0x75030016, 0x00008040, 0x0001d100, 0x039f4f65, 0x9a6e4000, 0x006c9180, 0xfffe2f2e, 0x00000ce4,
    0xd82e0640, 0x8285ecec, 0xfffb8282, 0x00000000, 0xfa117000, 0xa38fec96, 0x01008cc8, 0x003a6871,
    0x00002541, 0x00950662, 0x03981e6f, 0x010244a8, 0x00000000, 0x000007c0, 0x00000600, 0x00000600,
];

/// What the converter reads from the Y-tiled source surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputFormat {
    /// 8-bit 4:2:0 semi-planar (NV12); `layout.width` is in samples (bytes).
    Nv12,
    /// 10-bit 4:2:0 semi-planar (P010, 16-bit LE samples in the high 10 bits);
    /// `layout.width` is in bytes (`coded_width * 2`).
    P010,
}

/// Color balance (Procamp) parameters for VEBOX IECP.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColorBalance {
    /// Brightness offset (-100.0..=100.0, neutral 0.0).
    pub brightness: f32,
    /// Contrast multiplier (0.0..=10.0, neutral 1.0).
    pub contrast: f32,
    /// Hue rotation in degrees (-180.0..=180.0, neutral 0.0).
    pub hue: f32,
    /// Saturation multiplier (0.0..=10.0, neutral 1.0).
    pub saturation: f32,
}

impl Default for ColorBalance {
    fn default() -> Self {
        Self { brightness: 0.0, contrast: 1.0, hue: 0.0, saturation: 1.0 }
    }
}

/// Input color matrix standard for YUV->RGB conversion in SFC.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ColorStandard {
    #[default]
    Bt601,
    Bt709,
    Bt2020,
}

/// Hardware deinterlacing request on VEBOX.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deinterlace {
    /// True if bottom field is first in the interlaced frame.
    pub bottom_field_first: bool,
    /// True to output the bottom field (second field); false for top field (first field).
    pub bottom_field: bool,
}

/// Optional VEBOX / SFC video post-processing filters.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Filters {
    /// Spatial denoise strength (0.0 = off, up to 64.0).
    pub denoise: f32,
    /// Hardware deinterlacing (edge-directed / bob DI on VEBOX).
    pub deinterlace: Option<Deinterlace>,
    /// SFC IEF sharpening strength (0.0 = off, up to 64.0).
    pub sharpness: f32,
    /// VEBOX IECP Procamp color balance (brightness/contrast/hue/saturation).
    pub color_balance: Option<ColorBalance>,
    /// Input YUV color standard for YUV->RGB CSC.
    pub color_standard: ColorStandard,
}

impl Filters {
    pub fn uses_vebox_state(&self) -> bool {
        self.denoise > 0.0 || self.deinterlace.is_some() || self.color_balance.is_some()
    }
}

/// Writes Gen12 VEBOX_DNDI_STATE (offset 0x0000) and VEBOX_IECP_STATE.ProcampState
/// (offset 0x1000 + 71*4 = 0x111c) into a 32 KiB VEBOX state buffer.
fn build_vebox_state_bytes(f: &Filters) -> Vec<u8> {
    let mut buf = vec![0u8; STATE_BYTES as usize];
    let put = |buf: &mut [u8], byte_off: usize, val: u32| {
        buf[byte_off..byte_off + 4].copy_from_slice(&val.to_le_bytes());
    };

    if f.denoise > 0.0 || f.deinterlace.is_some() {
        let mut dw = [0u32; 49];
        // Gen12 VEBOX_DNDI_STATE hardware defaults (from mhw_vebox_hwcmd_g12_X).
        dw[1] = 8 << 28; // DenoiseHistoryIncrease = 8
        dw[2] = 32 << 5; // InitialDenoiseHistory = 32
        dw[6] = 80 << 10; // BlockNoiseEstimateEdgeThreshold = 80

        if f.denoise > 0.0 {
            let s = f.denoise.clamp(0.0, 64.0) / 64.0;
            let lerp = |a: f32, b: f32| (a + (b - a) * s).round() as u32;
            if f.deinterlace.is_none() {
                dw[3] |= 1 << 10; // ProgressiveDn = 1
            }
            dw[6] |= 1; // ChromaDenoiseEnable = 1

            let wr = [
                16u32,
                lerp(9.0, 15.0),
                lerp(2.0, 13.0),
                lerp(0.0, 10.0),
                lerp(0.0, 7.0),
                lerp(0.0, 4.0),
            ];
            let prt = [
                lerp(32.0, 384.0),
                lerp(64.0, 576.0),
                lerp(128.0, 896.0),
                lerp(128.0, 1280.0),
                lerp(128.0, 1920.0),
                lerp(128.0, 2560.0),
            ];
            let pack_wr = |w: [u32; 6]| {
                (w[0] & 0x1f)
                    | ((w[1] & 0x1f) << 5)
                    | ((w[2] & 0x1f) << 10)
                    | ((w[3] & 0x1f) << 15)
                    | ((w[4] & 0x1f) << 20)
                    | ((w[5] & 0x1f) << 25)
            };
            // Spatial 5x5 distance weights: wd20=10, wd21=10, wd22=8; wd00=12, wd01=12, wd02=10, wd10=12, wd11=11, wd12=10.
            let wd_hi = 10u32 | (10 << 5) | (8 << 10);
            let wd_lo = 12u32 | (12 << 5) | (10 << 10) | (12 << 15) | (11 << 20) | (10 << 25);

            // Luma (DW9..DW15), Chroma U (DW16..DW22), Chroma V (DW23..DW29) share the same layout.
            for base in [9usize, 16, 23] {
                dw[base] = pack_wr(wr);
                dw[base + 1] = 512 | (2048 << 16); // Thmin=512, Thmax=2048
                dw[base + 2] = 256 | ((prt[5] & 0x1fff) << 16); // DynThmin=256, Prt5
                dw[base + 3] = (prt[3] & 0x1fff) | ((prt[4] & 0x1fff) << 16);
                dw[base + 4] = (prt[1] & 0x1fff) | ((prt[2] & 0x1fff) << 16);
                dw[base + 5] = wd_hi | ((prt[0] & 0x1fff) << 16);
                dw[base + 6] = wd_lo;
            }
        }

        // Deinterlacing edge-directed / Sobel defaults (DW30..DW48).
        dw[30] = 480 | (1024 << 16);
        dw[31] = 2400 | (480 << 12) | (6 << 24); // SmallSobelCountThreshold=6
        dw[32] = 480 | (6 << 12) | (40 << 18); // LargeSobelCount=6, MedianSobelCount=40
        dw[33] = 1440;
        dw[34] = 5 | (9 << 8) | (2 << 24);
        dw[36] = 4 | (6 << 16) | (4 << 20);
        dw[37] = 255 | (5 << 8) | (255 << 16) | (5 << 24);
        if let Some(di) = f.deinterlace {
            // DW38 bit 3: DnDiTopFirst (1 = top field first, 0 = bottom field first).
            let top_first = !di.bottom_field_first;
            dw[38] = (top_first as u32) << 3;
        }
        dw[39] = 5 | (10 << 4);
        dw[44] = 32 | (64 << 8) | (128 << 16) | (255 << 24);
        dw[45] = 100 | (30 << 7) | (4 << 13) | (4 << 16) | (1500 << 20);
        dw[46] = 4 | (4 << 3) | (6 << 6) | (6 << 9) | (8 << 12) | (15 << 16) | (200 << 21);
        dw[47] = 67108863;
        dw[48] = 32 | (50 << 6) | (3 << 12) | (4 << 16);

        for (i, &w) in dw.iter().enumerate() {
            put(&mut buf, i * 4, w);
        }
    }

    if let Some(cb) = f.color_balance {
        // VEBOX_PROCAMP_STATE starts at DWORD 71 (byte offset 284 = 0x11c) inside VEBOX_IECP_STATE (0x1000).
        let off = STATE_BLOCKS[1] as usize + 71 * 4;
        let bright = ((cb.brightness.clamp(-100.0, 100.0) * 16.0).round() as i32) & 0xfff;
        let contrast = ((cb.contrast.clamp(0.0, 10.0) * 128.0).round() as u32) & 0x7ff;
        let sat = cb.saturation.clamp(0.0, 10.0);
        let rad = cb.hue.clamp(-180.0, 180.0).to_radians();
        let cs = cb.contrast.clamp(0.0, 10.0) * sat;
        let sin_cs = (cs * rad.sin() * 256.0).round().clamp(-32768.0, 32767.0) as i16 as u16 as u32;
        let cos_cs = (cs * rad.cos() * 256.0).round().clamp(-32768.0, 32767.0) as i16 as u16 as u32;
        put(&mut buf, off, 1 | ((bright as u32) << 1) | (contrast << 17));
        put(&mut buf, off + 4, sin_cs | (cos_cs << 16));
    }

    buf
}

/// Encodes a signed S2.10 fixed-point 13-bit CSC matrix coefficient for SFC_IEF_STATE.
fn csc_s2_10(v: f32) -> u32 {
    ((v * 1024.0).round().clamp(-4096.0, 4095.0) as i32 as u32) & 0x1fff
}

/// Builds SFC_IEF_STATE with optional sharpening and YUV->RGB CSC matrix.
fn build_sfc_ief_state(sharpness: f32, csc: bool, standard: ColorStandard) -> [u32; 24] {
    let mut ief = IEF_AND_COLOUR_CONVERSION;
    if sharpness > 0.0 {
        let gain = ((sharpness.clamp(0.0, 64.0) / 64.0) * 44.0).round() as u32;
        // Gen12 SFC_IEF_STATE defaults: WeakEdge=1, StrongEdge=8, R3X=5, R3C=5,
        // GlobalNoiseEst=255, NonEdge=1, Regular=2, StrongEdge=7, R5X=7, R5CX=7, R5C=7.
        ief[1] = (gain & 0x3f) | (1 << 6) | (8 << 12) | (5 << 18) | (5 << 23);
        ief[2] = 255 | (1 << 8) | (2 << 11) | (7 << 14) | (7 << 17) | (7 << 22) | (7 << 27);
    }
    if csc {
        // Limited-range YCbCr -> full-range RGB matrices (BT.601, BT.709, BT.2020).
        // SFC_IEF_STATE DW16..DW20 pack C0..C8 (13-bit S2.10 each); DW21..DW23 hold OffsetIn = (-16, -128, -128).
        let (c0, c1, c2, c3, c4, c5, c6, c7, c8) = match standard {
            ColorStandard::Bt601 => (1.16438, 0.0, 1.59603, 1.16438, -0.39176, -0.81297, 1.16438, 2.01723, 0.0),
            ColorStandard::Bt709 => (1.16438, 0.0, 1.79274, 1.16438, -0.21325, -0.53291, 1.16438, 2.11240, 0.0),
            ColorStandard::Bt2020 => (1.16438, 0.0, 1.67867, 1.16438, -0.18733, -0.65042, 1.16438, 2.14177, 0.0),
        };
        ief[16] = 1 | (csc_s2_10(c0) << 3) | (csc_s2_10(c1) << 16);
        ief[17] = csc_s2_10(c2) | (csc_s2_10(c3) << 13);
        ief[18] = csc_s2_10(c4) | (csc_s2_10(c5) << 13);
        ief[19] = csc_s2_10(c6) | (csc_s2_10(c7) << 13);
        ief[20] = csc_s2_10(c8);
    } else {
        // Disable CSC transform when writing YUV output with sharpening only.
        ief[16] &= !1;
    }
    ief
}

/// What the converter writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// Four bytes per pixel in memory order blue, green, red, alpha.
    Bgra,
    /// 8-bit luma rows, then rows of interleaved chroma starting at luma
    /// row `chroma_row`.
    Nv12 { chroma_row: u32 },
    /// 10-bit luma rows (16-bit LE samples in the high 10 bits), then rows of
    /// interleaved chroma starting at luma row `chroma_row`.
    P010 { chroma_row: u32 },
}

/// A destination surface of `pitch` bytes per row.
pub struct Target<'a> {
    pub buffer: &'a Bo,
    pub width: u32,
    pub height: u32,
    pub pitch: u32,
    pub output: Output,
    /// Y-tiled (the layout the decoder also writes) instead of plain rows.
    pub tiled: bool,
}

impl Target<'_> {
    /// Bytes the surface occupies.
    pub fn bytes(&self) -> u64 {
        let rows = match self.output {
            Output::Bgra => self.height,
            Output::Nv12 { chroma_row } | Output::P010 { chroma_row } => chroma_row + self.height.div_ceil(2),
        };
        self.pitch as u64 * rows as u64
    }
}

/// Working buffers of the scaler, sized for one input and output height.
pub struct Scratch {
    state: Bo,
    avs_lines: Bo,
    ief_lines: Bo,
    statistics: Bo,
    histogram: Bo,
    key: (u32, u32, u32),
}

impl Scratch {
    /// Buffers for pictures of `layout` scaled to `out_height` rows.
    pub fn new(dev: &Device, layout: &Nv12Layout, out_height: u32) -> Result<Self> {
        // The VEBOX state must read as zeros, and buffers may be recycled.
        let state = dev.create_bo(STATE_BYTES)?;
        state.map()?.write(0, &vec![0u8; STATE_BYTES as usize])?;
        // Per row of the picture: up to 80 bytes for 10-bit AVS scaling, 32 for IEF.
        let avs_lines = dev.create_bo((layout.height as u64 * 80).max(4096))?;
        let ief_lines = dev.create_bo((out_height as u64 * 32).max(4096))?;
        // VEBOX statistics, which it writes whether wanted or not: a row of
        // 64-aligned width per four picture rows, and a fixed-size tail.
        let stats = layout.width.next_multiple_of(64) as u64 * (layout.height.div_ceil(4) as u64 + 64);
        let statistics = dev.create_bo(stats.max(1 << 16))?;
        let histogram = dev.create_bo(1 << 16)?;
        Ok(Self { state, avs_lines, ief_lines, statistics, histogram, key: (layout.width, layout.height, out_height) })
    }

    pub fn fits(&self, layout: &Nv12Layout, out_height: u32) -> bool {
        self.key == (layout.width, layout.height, out_height)
    }
}

/// Address words with attribute bits in the low word.
fn address<'a>(b: &mut Batch<'a>, bo: &'a Bo, offset: u64, attributes: u32, write: bool) -> Result<[u32; 2]> {
    let [low, high] = b.addr(bo, offset, write)?;
    Ok([low | attributes, high])
}

/// Emits the commands that read the top-left `width` x `height` samples of
/// the Y-tiled NV12 picture `source` (laid out as `layout`) and write them,
/// scaled to the target's size, into `target`.
pub fn build<'a>(
    b: &mut Batch<'a>,
    source: &'a Bo,
    layout: &Nv12Layout,
    visible: (u32, u32),
    target: &Target<'a>,
    scratch: &'a Scratch,
) -> Result<()> {
    build_with_format(b, source, layout, InputFormat::Nv12, visible, target, scratch)
}

/// Like [`build`], with explicit source pixel format (`Nv12` or `P010`).
pub fn build_with_format<'a>(
    b: &mut Batch<'a>,
    source: &'a Bo,
    layout: &Nv12Layout,
    input: InputFormat,
    visible: (u32, u32),
    target: &Target<'a>,
    scratch: &'a Scratch,
) -> Result<()> {
    build_with_filters(b, source, layout, input, visible, target, scratch, None, &Filters::default())
}

/// Full VEBOX + SFC command builder with optional hardware filters (denoise,
/// deinterlacing, sharpening, color balance/procamp, and color standard).
/// When `filters.uses_vebox_state()` is true, pass a populated `state_bo`.
pub fn build_with_filters<'a>(
    b: &mut Batch<'a>,
    source: &'a Bo,
    layout: &Nv12Layout,
    input: InputFormat,
    (width, height): (u32, u32),
    target: &Target<'a>,
    scratch: &'a Scratch,
    state_bo: Option<&'a Bo>,
    filters: &Filters,
) -> Result<()> {
    let in_sample_bytes = match input {
        InputFormat::Nv12 => 1u32,
        InputFormat::P010 => 2u32,
    };
    if width < 16 || height < 16 || width * in_sample_bytes > layout.width || height > layout.height || width > 4096 || height > 4096 {
        return Err(Error::Invalid("source size"));
    }
    if target.width < 16 || target.height < 16 || target.width > 4096 || target.height > 4096 {
        return Err(Error::Unsupported("output size"));
    }
    // The scaler works between one eighth and eight times the size.
    let in_range = |from: u32, to: u32| to * 8 >= from && to <= from * 8;
    if !in_range(width, target.width) || !in_range(height, target.height) {
        return Err(Error::Unsupported("scaling ratio"));
    }
    let bytes_per_pixel = match target.output {
        Output::Bgra => 4,
        Output::Nv12 { .. } => 1,
        Output::P010 { .. } => 2,
    };
    if target.pitch < target.width * bytes_per_pixel || target.pitch > 1 << 17 || target.buffer.size() < target.bytes() {
        return Err(Error::Invalid("output surface too small"));
    }
    if let Output::Nv12 { chroma_row } | Output::P010 { chroma_row } = target.output {
        if chroma_row < target.height || chroma_row > 0xffff {
            return Err(Error::Invalid("output chroma position"));
        }
        if !target.tiled {
            return Err(Error::Unsupported("linear YUV output"));
        }
    }
    if target.tiled && (!target.pitch.is_multiple_of(128) || !target.buffer.size().is_multiple_of(4096)) {
        return Err(Error::Invalid("tiled output surface"));
    }
    if source.size() < layout.size() || !scratch.fits(layout, target.height) {
        return Err(Error::Invalid("source or working buffers do not match"));
    }
    let scaled = (width, height) != (target.width, target.height);
    let size = |w: u32, h: u32| (w - 1) | (h - 1) << 16;
    let vebox_state_bo = state_bo.unwrap_or(&scratch.state);

    mfx::flush(b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);

    // VEBOX_STATE DW1: GlobalIecpEnable (bit 2), DisableEncoderStatistics (bit 17),
    // DiOutputFrames (bits 8..9), StateSurfaceControlBits (0x0c00_0000).
    let mut dw1 = 0x0c02_0204u32;
    if filters.denoise > 0.0 {
        // DnEnable (bit 3) | DnDiFirstFrame (bit 5) | DisableTemporalDenoiseFilter (bit 18).
        dw1 |= (1 << 3) | (1 << 5) | (1 << 18);
    }
    if let Some(di) = filters.deinterlace {
        // DiEnable (bit 4) | DnDiFirstFrame (bit 5).
        // DiOutputFrames (bits 8..9): 2 = current frame (first field), 1 = second field.
        dw1 &= !(0x3 << 8);
        let second_field = di.bottom_field != di.bottom_field_first;
        let out_sel = if second_field { 1u32 } else { 2u32 };
        dw1 |= (1 << 4) | (1 << 5) | (out_sel << 8);
    }
    // When IECP Procamp or DI/DN runs on 4:2:0, enable VEBOX chroma up/downsampling so
    // chroma samples pass cleanly through the active VEBOX filters.
    let chroma_dw18 = if filters.uses_vebox_state() { 0x0000_0000 } else { 0x0000_0c00 };
    let mut state = vec![0x7402_0011, dw1];
    for block in STATE_BLOCKS {
        state.extend(b.addr(vebox_state_bo, block, false)?);
    }
    state.extend([0, 0]);
    state.extend(b.addr(vebox_state_bo, STATE_LAST_BLOCK, false)?);
    state.extend([0, 0, chroma_dw18]);
    b.emit(&state);

    // VEBOX_SURFACE_STATE for the input: Y-tiled NV12 (4) or P010 (12).
    const TILED_Y: u32 = 0b11;
    const INTERLEAVED_CHROMA: u32 = 1 << 20;
    const PLANAR_420_8: u32 = 4 << 27;
    const PLANAR_420_16: u32 = 12 << 27;
    let in_format = match input {
        InputFormat::Nv12 => PLANAR_420_8,
        InputFormat::P010 => PLANAR_420_16,
    };
    b.emit(&[
        0x7400_0007,
        0,
        (width - 1) << 4 | (height - 1) << 18,
        TILED_Y | (layout.pitch - 1) << 3 | INTERLEAVED_CHROMA | in_format,
        layout.aligned_height,
        0,
        0,
        0x0001_ffff,
        0,
    ]);

    // SFC_LOCK: the scaler takes its input from VEBOX.
    b.emit(&[0x7500_0000, 1]);

    // SFC_STATE.
    let (format, swap_and_siting, convert, tiling) = match target.output {
        // RGBA with the channels swapped: blue first in memory.
        Output::Bgra => (1u32, 1 << 5, 1u32 << 19, 0u32),
        // Chroma sited as in the input (vertically centred); chroma rows interleaved.
        Output::Nv12 { .. } => (4, 4 << 8, 0, 1 << 27),
        // Gen12 SFC P010/P016 output format type = 9 (10-bit 4:2:0 semi-planar).
        Output::P010 { .. } => (9, 4 << 8, 0, 1 << 27),
    };
    const IEF_ENABLE: u32 = 1 << 0;
    const POLYPHASE: u32 = 1 << 4;
    const SCALING: u32 = 1 << 7;
    const NO_ADAPTIVE_FILTER: u32 = 0b11 << 8;
    const CHROMA_UPSAMPLING: u32 = 1 << 12;
    let ief_bit = if filters.sharpness > 0.0 { IEF_ENABLE } else { 0 };
    // Input size over output size with 19 fractional bits, and the phase of
    // the first output sample, half the difference from one.
    let factor = |from: u32, to: u32| ((from as u64) << 19) / to as u64;
    let phase = |f: u64| (((f as i64 - (1 << 19)) / 2) as u32 & 0x00ff_ffff) << 5;
    let (fx, fy) = (factor(width, target.width), factor(height, target.height));
    let mut sfc = vec![0u32; 50];
    sfc[0] = 0x7501_0030;
    sfc[1] = 0x11; // VEBOX-to-SFC mode, 4:2:0 input
    sfc[2] = size(width, height);
    sfc[3] = format | swap_and_siting;
    sfc[4] = ief_bit | POLYPHASE | CHROMA_UPSAMPLING | convert | if scaled { SCALING } else { NO_ADAPTIVE_FILTER };
    sfc[5] = size(width, height);
    sfc[7] = size(target.width, target.height);
    sfc[8] = size(target.width, target.height);
    sfc[11] = 0x3ff;
    sfc[13] = 0x3ff; // alpha
    sfc[14] = (fy as u32) << 5;
    sfc[15] = (fx as u32) << 5;
    sfc[17..19].copy_from_slice(&address(b, target.buffer, 0, 0, true)?);
    sfc[19] = ATTR_OUTPUT;
    sfc[20..22].copy_from_slice(&address(b, &scratch.avs_lines, 0, 0, true)?);
    sfc[22] = ATTR_LINE_BUFFER;
    sfc[23..25].copy_from_slice(&address(b, &scratch.ief_lines, 0, 0, true)?);
    sfc[25] = ATTR_LINE_BUFFER;
    sfc[29] = (target.pitch - 1) << 3 | tiling | format << 28 | if target.tiled { TILED_Y } else { 0 };
    if let Output::Nv12 { chroma_row } | Output::P010 { chroma_row } = target.output {
        sfc[30] = chroma_row;
    }
    if scaled {
        sfc[36] = phase(fx);
        sfc[37] = phase(fy);
    }
    b.emit(&sfc);

    b.emit(&AVS_STATE);
    b.emit(&AVS_LUMA_COEFFICIENTS);
    b.emit(&AVS_CHROMA_COEFFICIENTS);
    if target.output == Output::Bgra || filters.sharpness > 0.0 {
        let ief = build_sfc_ief_state(filters.sharpness, target.output == Output::Bgra, filters.color_standard);
        b.emit(&ief);
    }
    b.emit(&[0x7504_0000, 0]); // SFC_FRAME_START

    // VEB_DI_IECP: run the picture through.
    let mut run = vec![0u32; 24];
    run[0] = 0x7403_0016;
    run[1] = width - 1; // columns 0 to width - 1
    run[2..4].copy_from_slice(&address(b, source, 0, ATTR_PICTURE, false)?);
    run[16..18].copy_from_slice(&address(b, &scratch.statistics, 0, ATTR_PICTURE, true)?);
    run[20..22].copy_from_slice(&address(b, &scratch.histogram, 0, ATTR_PICTURE, true)?);
    b.emit(&run);

    mfx::flush(b, 0);
    Ok(())
}

/// Scales and converts an NV12 picture, and waits for the result.
pub fn convert(
    dev: &Device,
    ctx: &Context,
    source: &Bo,
    layout: &Nv12Layout,
    visible: (u32, u32),
    target: &Target,
    scratch: &Scratch,
) -> Result<()> {
    convert_with_filters(dev, ctx, source, layout, InputFormat::Nv12, visible, target, scratch, &Filters::default())
}

/// Scales and converts an NV12 or P010 picture, and waits for the result.
pub fn convert_with_format(
    dev: &Device,
    ctx: &Context,
    source: &Bo,
    layout: &Nv12Layout,
    input: InputFormat,
    visible: (u32, u32),
    target: &Target,
    scratch: &Scratch,
) -> Result<()> {
    convert_with_filters(dev, ctx, source, layout, input, visible, target, scratch, &Filters::default())
}

/// Scales, filters (denoise / deinterlace / sharpen / color balance), and converts
/// an NV12 or P010 picture on VEBOX + SFC, waiting for completion.
pub fn convert_with_filters(
    dev: &Device,
    ctx: &Context,
    source: &Bo,
    layout: &Nv12Layout,
    input: InputFormat,
    visible: (u32, u32),
    target: &Target,
    scratch: &Scratch,
    filters: &Filters,
) -> Result<()> {
    let custom_state = if filters.uses_vebox_state() {
        let bo = dev.create_bo(STATE_BYTES)?;
        bo.map()?.write(0, &build_vebox_state_bytes(filters))?;
        Some(bo)
    } else {
        None
    };
    let mut batch = Batch::new();
    build_with_filters(&mut batch, source, layout, input, visible, target, scratch, custom_state.as_ref(), filters)?;
    batch.run_on(dev, ctx, Engine::Enhance, TIMEOUT_NS)
}

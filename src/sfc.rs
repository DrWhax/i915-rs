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
    (width, height): (u32, u32),
    target: &Target<'a>,
    scratch: &'a Scratch,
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

    mfx::flush(b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);

    // VEBOX_STATE: only the pass-through pipe is on (global IECP enable with
    // every IECP block zero); the state blocks are read from zeroed memory.
    let mut state = vec![0x7402_0011, 0x0c02_0204];
    for block in STATE_BLOCKS {
        state.extend(b.addr(&scratch.state, block, false)?);
    }
    state.extend([0, 0]);
    state.extend(b.addr(&scratch.state, STATE_LAST_BLOCK, false)?);
    state.extend([0, 0, 0x0000_0c00]); // chroma up- and downsampling bypassed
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
    const POLYPHASE: u32 = 1 << 4;
    const SCALING: u32 = 1 << 7;
    const NO_ADAPTIVE_FILTER: u32 = 0b11 << 8;
    const CHROMA_UPSAMPLING: u32 = 1 << 12;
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
    sfc[4] = POLYPHASE | CHROMA_UPSAMPLING | convert | if scaled { SCALING } else { NO_ADAPTIVE_FILTER };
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
    if target.output == Output::Bgra {
        b.emit(&IEF_AND_COLOUR_CONVERSION);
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
    convert_with_format(dev, ctx, source, layout, InputFormat::Nv12, visible, target, scratch)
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
    let mut batch = Batch::new();
    build_with_format(&mut batch, source, layout, input, visible, target, scratch)?;
    batch.run_on(dev, ctx, Engine::Enhance, TIMEOUT_NS)
}

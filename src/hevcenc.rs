//! HEVC encoding on the hardware's fixed-function encoder ("VDEnc" with
//! the HCP pipeline packing the bitstream): 8-bit 4:2:0, intra frames and
//! frames predicted from the one before, a constant quantiser.
//!
//! The headers come from the caller, who also chose the coding parameters
//! they announce; the hardware settings here are the ones iHD's low-power
//! encoder uses for the choices ffmpeg makes (64x64 coding tree blocks,
//! 8x8 minimum coding blocks, 4x4 to 32x32 transforms, asymmetric
//! partitions, sample adaptive offset, no tiles), captured from its command
//! streams. A caller with other choices is refused.

use crate::batch::Batch;
use crate::drm::{Bo, Context, Device, Engine};
use crate::error::{Error, Result};
use crate::hevcenc_tables as tables;
use crate::surface::Nv12Layout;

const TIMEOUT_NS: i64 = 5_000_000_000;
const MFX_WAIT: u32 = 0x6800_0100;
const ROWSTORE_CACHE: u32 = 1 << 12;
const ATTR_SURFACE: u32 = 0x6;
const ATTR_BUFFER: u32 = 0xa;
/// Where in the encoder's block records the packing stage starts reading.
const RECORDS_START: u64 = 0x8000;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

pub const MIN_SIZE: u32 = 128;
pub const MAX_SIZE: u32 = 4096;

/// One picture's buffers: the reconstruction, its copies at a quarter and
/// an eighth of the size (which the motion search starts from), and its
/// motion vectors.
pub struct Reconstruction {
    full: Bo,
    quarter: Bo,
    eighth: Bo,
    motion: Bo,
}

/// A piece of stream that goes in front of what the hardware encodes: a
/// NAL unit, or (last) the slice header; with start code, and with
/// emulation prevention bytes where it needs them.
pub struct Header {
    pub data: Vec<u8>,
    pub bits: usize,
    pub slice: bool,
}

pub struct FrameSettings<'a> {
    pub intra: bool,
    pub qp: u32,
    /// The picture's order count, and the reference's.
    pub poc: i32,
    pub reference_poc: i32,
    /// Whether the slice header allows motion vectors predicted from the
    /// reference's, and whether the reference has any (is not intra).
    pub temporal_mvp: bool,
    pub reference_intra: bool,
    pub headers: &'a [Header],
}

pub struct HevcEncoder {
    dev: Device,
    ctx: Context,
    size: (u32, u32),
    layout: Nv12Layout,
    quarter: Nv12Layout,
    eighth: Nv12Layout,
    source: Bo,
    rows: [Bo; 3],
    columns: [Bo; 3],
    /// Buffers the hardware reports into or passes work through.
    reports: [Bo; 4],
    packing: Bo,
    records: Bo,
    statistics: Bo,
    small: [Bo; 2],
    output: Bo,
    status: Bo,
    tiled: Vec<u8>,
}

impl HevcEncoder {
    pub fn new(dev: Device, width: u32, height: u32) -> Result<Self> {
        if !(MIN_SIZE..=MAX_SIZE).contains(&width) || !(MIN_SIZE..=MAX_SIZE).contains(&height) || width % 2 != 0 || height % 2 != 0 {
            return Err(Error::Unsupported("HEVC encoding of this frame size"));
        }
        // Whole 8x8 blocks.
        let (w, h) = (width.next_multiple_of(8), height.next_multiple_of(8));
        let layout = Nv12Layout::new(w, h);
        let quarter = Nv12Layout::new((w / 4).next_multiple_of(16), (h / 4).next_multiple_of(64));
        // (An eighth of the width; described with the rows of the quarter size.)
        let eighth = Nv12Layout::new((w / 8).next_multiple_of(8), quarter.height);
        let ctbs = (w.div_ceil(64) * h.div_ceil(64)) as u64;
        let ctx = dev.create_context()?;
        let rows = || dev.create_bo(w.next_multiple_of(64) as u64 * 128 + 16384);
        let columns = || dev.create_bo(h.next_multiple_of(64) as u64 * 160 + 16384);
        Ok(Self {
            size: (width, height),
            source: dev.create_bo(layout.size())?,
            rows: [rows()?, rows()?, rows()?],
            columns: [columns()?, columns()?, columns()?],
            reports: [dev.create_bo(ctbs * 1100 + 65536)?, dev.create_bo(ctbs * 1100 + 65536)?, dev.create_bo(16384)?, dev.create_bo(ctbs * 256 + 16384)?],
            packing: dev.create_bo(ctbs * 8192 + (2 << 20))?,
            records: dev.create_bo(ctbs * 6144 + 65536 + RECORDS_START)?,
            statistics: dev.create_bo(ctbs * 512 + 16384)?,
            small: [dev.create_bo(16384)?, dev.create_bo(16384)?],
            output: dev.create_bo(2 * layout.size() + RECORDS_START)?,
            status: dev.create_bo(4096)?,
            layout,
            quarter,
            eighth,
            tiled: Vec::new(),
            ctx,
            dev,
        })
    }

    /// The frame size the encoder was made for.
    pub fn size(&self) -> (u32, u32) {
        self.size
    }

    /// Buffers for one frame's reconstruction.
    pub fn reconstruction(&self) -> Result<Reconstruction> {
        let (l, q, e) = (&self.layout, &self.quarter, &self.eighth);
        let motion_units = (l.width.div_ceil(64) * l.height.div_ceil(16)).next_multiple_of(2);
        Ok(Reconstruction {
            full: self.dev.create_bo(l.size())?,
            quarter: self.dev.create_bo(q.size())?,
            eighth: self.dev.create_bo(e.pitch as u64 * (q.aligned_height as u64 * 3 / 2))?,
            motion: self.dev.create_bo(motion_units as u64 * 64 * 2)?,
        })
    }

    /// Puts the frame into the source surface, tiled, extended to whole
    /// 8x8 blocks by repeating its last column and row.
    fn upload(&mut self, nv12: &[u8]) -> Result<()> {
        let (w, h) = (self.size.0 as usize, self.size.1 as usize);
        if nv12.len() != w * h * 3 / 2 {
            return Err(Error::Invalid("frame of the wrong size"));
        }
        let l = &self.layout;
        let (pitch, tiles_per_row) = (l.pitch as usize, l.pitch as usize / 128);
        self.tiled.clear();
        self.tiled.resize(l.size() as usize, 0);
        let mut row = vec![0u8; pitch];
        let planes = [(0, l.height as usize, 0, h, 0), (l.aligned_height as usize, l.height as usize / 2, w * h, h / 2, 1)];
        for (first_row, rows, at, have, chroma) in planes {
            for y in 0..rows {
                let from = at + y.min(have - 1) * w;
                row[..w].copy_from_slice(&nv12[from..from + w]);
                for x in w..l.width as usize {
                    row[x] = row[x - 1 - chroma];
                }
                let surface_row = first_row + y;
                let band = surface_row / 32 * tiles_per_row * 4096;
                for (x, chunk) in row[..l.width as usize].chunks(16).enumerate() {
                    let to = band + x / 8 * 4096 + x % 8 * 512 + surface_row % 32 * 16;
                    self.tiled[to..to + chunk.len()].copy_from_slice(chunk);
                }
            }
        }
        self.source.map()?.write(0, &self.tiled)?;
        Ok(())
    }

    /// Encodes one frame as `settings` say, with the headers given put in
    /// front: into `current`, predicting from `previous` (which an intra
    /// frame does not need). Returns the stream written.
    pub fn encode_stateless(&mut self, nv12: &[u8], settings: &FrameSettings, current: &Reconstruction, previous: Option<&Reconstruction>) -> Result<Vec<u8>> {
        if !(1..=51).contains(&settings.qp) {
            return Err(Error::Invalid("HEVC quantiser"));
        }
        let intra = settings.intra;
        let previous = match (intra, previous) {
            (true, _) => None,
            (false, Some(previous)) => Some(previous),
            (false, None) => return Err(Error::Invalid("predicted frame without a reference")),
        };
        if settings.headers.iter().filter(|h| h.slice).count() != 1 || !settings.headers.last().is_some_and(|h| h.slice) {
            return Err(Error::Invalid("a frame is one slice, with its header last"));
        }
        if settings.headers.iter().any(|h| h.bits == 0 || h.bits > h.data.len() * 8 || h.data.len() > 1 << 16) {
            return Err(Error::Invalid("header length"));
        }
        self.upload(nv12)?;
        let qp = settings.qp;
        let (l, q, e) = (self.layout, self.quarter, self.eighth);
        let by_qp = if intra { &tables::BY_QP_INTRA[qp as usize] } else { &tables::BY_QP_PREDICTED[qp as usize] };
        let dims = |width: u32, height: u32| (height - 1) << 18 | (width - 1) << 4;
        let pitch_bits = |pitch: u32| (pitch - 1) << 3 | 3;
        let extent = (l.height - 1) << 16 | (l.width - 1);

        fn put<'a>(b: &mut Batch<'a>, w: &mut [u32], at: usize, bo: &'a Bo, write: bool, attr: Option<u32>) -> Result<()> {
            let [lo, hi] = b.addr(bo, 0, write)?;
            (w[at], w[at + 1]) = (lo, hi);
            if let Some(attr) = attr {
                w[at + 2] = attr;
            }
            Ok(())
        }
        let mut batch = Batch::new();
        let b = &mut batch;
        b.emit(&[0x1d << 23, 0x0300_0300]); // wake the power wells of both pipelines
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
        b.emit(&[header(0x708b_0000, 2), 2]);
        b.emit(&[header(0x738a_0000, 3), 1, 0]);
        b.emit(&[MFX_WAIT, header(0x7380_0000, 7), 0x1c05, 0, 0, 0, 0, 0, MFX_WAIT]);
        // HCP_SURFACE_STATE: source, reconstruction, references.
        for id in [1, 0, 5] {
            b.emit(&[header(0x7381_0000, 5), id << 28 | (l.pitch - 1), 0x2000_0000 | l.aligned_height, l.aligned_height << 16, 0]);
        }

        // HCP_PIPE_BUF_ADDR_STATE.
        let mut w = [0u32; 121];
        w[0] = header(0x7382_0000, 121);
        put(b, &mut w, 1, &current.full, true, Some(ATTR_SURFACE))?;
        (w[4], w[6]) = (0x4000, ROWSTORE_CACHE);
        put(b, &mut w, 7, &self.rows[0], true, Some(ATTR_BUFFER))?;
        put(b, &mut w, 10, &self.columns[0], true, Some(ATTR_BUFFER))?;
        w[15] = ROWSTORE_CACHE;
        put(b, &mut w, 16, &self.rows[1], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 19, &self.columns[1], true, Some(ATTR_SURFACE))?;
        (w[22], w[24]) = (0x14000, ROWSTORE_CACHE);
        put(b, &mut w, 25, &self.rows[2], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 28, &self.columns[2], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 31, &current.motion, true, Some(ATTR_SURFACE))?;
        if let Some(previous) = previous {
            put(b, &mut w, 37, &previous.full, false, None)?;
            put(b, &mut w, 66, &previous.motion, false, None)?;
        }
        w[53] = ATTR_BUFFER;
        put(b, &mut w, 54, &self.source, false, Some(ATTR_SURFACE))?;
        put(b, &mut w, 57, &self.reports[0], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 60, &self.reports[1], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 63, &self.reports[2], true, Some(ATTR_SURFACE))?;
        w[82] = ATTR_SURFACE;
        (w[95], w[97]) = (0x1c000, ROWSTORE_CACHE);
        put(b, &mut w, 98, &self.reports[3], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 101, &self.packing, true, Some(ATTR_BUFFER))?;
        b.emit(&w);

        // HCP_IND_OBJ_BASE_ADDR_STATE: the encoder's block records in, the stream out.
        let mut w = [0u32; 29];
        w[0] = header(0x7383_0000, 29);
        let [lo, hi] = b.addr(&self.records, RECORDS_START, true)?;
        (w[6], w[7], w[8]) = (lo, hi, ATTR_SURFACE);
        put(b, &mut w, 9, &self.output, true, Some(ATTR_BUFFER))?;
        let [lo, hi] = b.bound(&self.output, self.output.size() - RECORDS_START)?;
        (w[12], w[13]) = (lo, hi);
        b.emit(&w);
        for command in tables::FQM.iter() {
            b.emit(command);
        }
        for command in tables::QM.iter() {
            b.emit(command);
        }

        // VDENC_PIPE_MODE_SELECT and its surfaces: source, reference, and
        // the reference at an eighth and a quarter of the size.
        b.emit(&[header(0x7080_0000, 6), 0x0122_8080, 0x002b_030a, 0x0401_0303, 0, 0]);
        b.emit(&[header(0x7081_0000, 6), 0, dims(l.width, l.height) | 8, 0x2070_0000 | pitch_bits(l.pitch), l.aligned_height, l.aligned_height]);
        b.emit(&[header(0x7082_0000, 6), 0, dims(l.width, l.height), 0x2000_0000 | pitch_bits(l.pitch), l.aligned_height, l.aligned_height]);
        b.emit(&[
            header(0x7083_0000, 10),
            0,
            dims(e.width, q.aligned_height),
            0x2000_0000 | pitch_bits(e.pitch),
            q.aligned_height,
            q.aligned_height,
            dims(q.width, q.aligned_height),
            0x2000_0000 | pitch_bits(q.pitch),
            q.aligned_height,
            q.aligned_height,
        ]);
        // VDENC_PIPE_BUF_ADDR_STATE.
        let mut w = [0u32; 71];
        w[0] = header(0x7084_0000, 71);
        put(b, &mut w, 10, &self.source, false, Some(ATTR_SURFACE))?;
        (w[16], w[18]) = (0x1c800, ROWSTORE_CACHE);
        match previous {
            Some(previous) => {
                put(b, &mut w, 1, &previous.eighth, false, Some(ATTR_BUFFER))?;
                put(b, &mut w, 19, &previous.motion, false, Some(ATTR_BUFFER))?;
                put(b, &mut w, 22, &previous.full, false, Some(ATTR_BUFFER))?;
                put(b, &mut w, 37, &previous.quarter, false, Some(ATTR_BUFFER))?;
            }
            None => put(b, &mut w, 19, &current.motion, true, Some(ATTR_BUFFER))?,
        }
        put(b, &mut w, 34, &self.statistics, true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 46, &self.records, true, Some(ATTR_BUFFER))?;
        put(b, &mut w, 49, &current.eighth, true, Some(ATTR_BUFFER))?;
        put(b, &mut w, 52, &current.quarter, true, Some(ATTR_BUFFER))?;
        w[61] = 0xc0;
        put(b, &mut w, 62, &self.small[0], true, Some(ATTR_BUFFER))?;
        put(b, &mut w, 65, &self.small[1], true, None)?;
        b.emit(&w);

        // The encoder's two settings commands and the picture state, as
        // captured, with the frame's size, quantiser and distances.
        let mut w = if intra { tables::CMD1_INTRA } else { tables::CMD1_PREDICTED };
        w[14] = by_qp[0];
        b.emit(&w);
        let mut w = if intra { tables::PIC_STATE_INTRA } else { tables::PIC_STATE_PREDICTED };
        // (Size in 8x8 blocks; bit 15, which iHD sets, stays.)
        w[1] = (w[1] & 0x8000) | (l.height / 8 - 1) << 16 | (l.width / 8 - 1);
        w[19] = (w[19] & !0xff00) | qp << 8;
        b.emit(&w);
        let mut w = if intra { tables::CMD2_INTRA } else { tables::CMD2_PREDICTED };
        w[1] = extent;
        (w[6], w[26], w[27]) = (by_qp[1], by_qp[2], by_qp[3]);
        if !intra {
            // Distances in output order: to the reference, and from the
            // start of the sequence, each as a signed byte.
            let byte = |v: i32| v.clamp(-128, 127) as u8 as u32;
            let (d, n) = (byte(settings.poc.wrapping_sub(settings.reference_poc)), byte(settings.poc));
            w[3] = d | d << 8 | n << 16 | n << 24;
            w[4] = (w[4] & 0xffff_0000) | n | n << 8;
        }
        b.emit(&w);
        b.emit(if intra { &tables::RDOQ_INTRA } else { &tables::RDOQ_PREDICTED });
        if !intra {
            // HCP_REF_IDX_STATE for both lists: the one reference.
            let distance = settings.poc.wrapping_sub(settings.reference_poc).clamp(-128, 127) as u8 as u32;
            for list in 0..2 {
                let mut w = [0u32; 18];
                (w[0], w[1], w[2]) = (header(0x7392_0000, 18), list, distance | 1 << 15);
                b.emit(&w);
            }
        }
        // HCP_SLICE_STATE: one slice.
        let mut w = if intra { tables::SLICE_STATE_INTRA } else { tables::SLICE_STATE_PREDICTED };
        let temporal = !intra && settings.temporal_mvp && !settings.reference_intra;
        w[3] = (w[3] & 0x1f) | qp << 6 | (temporal as u32) << 5;
        (w[9], w[10]) = (by_qp[4], by_qp[5]);
        b.emit(&w);

        // The headers. (Escaped already: the hardware is to look for
        // start codes to escape only behind the slice header.)
        const LAST_HEADER: u32 = 1 << 2;
        const ESCAPE: u32 = 1 << 3;
        for h in settings.headers {
            let flags = if h.slice { LAST_HEADER | ESCAPE | (h.bits.div_ceil(8) as u32).min(15) << 4 } else { 0 };
            insert(b, &h.data, h.bits, flags);
        }

        b.emit(&[header(0x7088_0000, 3), 0x1_0001, 0x1_0001]);
        let mut w = if intra { tables::WALKER_INTRA } else { tables::WALKER_PREDICTED };
        w[2] = l.width.div_ceil(64) << 16 | l.height.div_ceil(64);
        w[5] = extent;
        w[12..16].copy_from_slice(&by_qp[6..10]);
        b.emit(&w);
        b.emit(&[header(0x7780_0000, 2), 0x2_001a]);
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
        b.emit(&[header(0x7780_0000, 2), 0x1_0011]);
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
        // How many bytes were written (a register of the engine).
        const STREAM_BYTES: u32 = 0x28a0;
        let [lo, hi] = b.addr(&self.status, 0, true)?;
        b.emit(&[0x24 << 23 | 1 << 19 | 2, STREAM_BYTES, lo, hi]);
        batch.run_on(&self.dev, &self.ctx, Engine::Video, TIMEOUT_NS)?;

        let mut count = [0u8; 4];
        self.status.map()?.read(0, &mut count)?;
        let count = u32::from_le_bytes(count) as usize;
        if count == 0 || count as u64 > self.output.size() {
            return Err(Error::Invalid("the encoder wrote no stream"));
        }
        let mut stream = vec![0u8; count];
        self.output.map()?.read(0, &mut stream)?;
        Ok(stream)
    }
}

/// HCP_PAK_INSERT_OBJECT: `bits` bits of `data` go into the stream.
fn insert(b: &mut Batch, data: &[u8], bits: usize, flags: u32) {
    let words = bits.div_ceil(32);
    let in_last = bits - (words - 1) * 32;
    b.emit(&[header(0x73a2_0000, words as u32 + 2), flags | (in_last as u32) << 8]);
    for chunk in data[..bits.div_ceil(8)].chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        b.emit(&[u32::from_le_bytes(word)]);
    }
}

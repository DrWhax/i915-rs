//! H.264 encoding on the hardware's fixed-function encoder ("VDEnc" with
//! the MFX pipeline packing the bitstream): High profile, CABAC, one
//! reference, intra and predicted frames, a constant quantiser.
//!
//! The commands and their values are laid out as captured from iHD's
//! low-power encoder for the same settings (see `tools/ihd-dump`); the
//! tuning values that depend on the quantiser are in `tables`.

pub mod headers;
mod tables;

use crate::batch::Batch;
use crate::drm::{Bo, Context, Device, Map, Waiter};
use crate::error::{Error, Result};
use crate::surface::{Nv12Layout, TileWrite};
use headers::Stream;

const TIMEOUT_NS: i64 = 5_000_000_000;
const MFX_WAIT: u32 = 0x6800_0100;
/// Attribute bit selecting the engine's internal row-store cache instead of a buffer.
const ROWSTORE_CACHE: u32 = 1 << 12;
const ATTR_SURFACE: u32 = 0x6;
const ATTR_REFERENCE: u32 = 0xa;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

/// The size limits of the encoder.
pub const MIN_SIZE: u32 = 32;
pub const MAX_WIDTH: u32 = 4096;
pub const MAX_HEIGHT: u32 = 4096;

/// One picture's buffers: the reconstruction that the next frame predicts
/// from, and the quarter-size copy the motion search starts from.
pub struct Reconstruction {
    full: Bo,
    quarter: Bo,
}

/// A piece of stream that goes in front of what the hardware encodes.
pub struct Header {
    pub data: Vec<u8>,
    /// How many bits of `data` count.
    pub bits: usize,
    /// A slice header: the slice data follows it directly. (Else a whole
    /// NAL unit: a parameter set, a message.) Either comes with its start
    /// code and with emulation prevention bytes where it needs them.
    pub slice: bool,
}

/// What one frame is to be: for [`H264Encoder::encode_stateless`].
pub struct FrameSettings<'a> {
    /// Without reference to another frame (an I slice).
    pub intra: bool,
    pub qp: u32,
    pub headers: &'a [Header],
}

/// An encoded frame submitted to the GPU, awaiting completion.
pub struct Pending {
    output: Bo,
    status: Bo,
}

impl Pending {
    /// A `Send` waiter for the GPU work behind this frame, or `None` if no
    /// blocking wait is needed.
    pub fn waiter(&self) -> Option<Waiter> {
        self.status.waiter()
    }
}

pub struct H264Encoder {
    dev: Device,
    ctx: Context,
    stream: Stream,
    qp: u32,
    keyint: u32,
    /// Geometry in macroblocks, and of the surfaces.
    mbs: (u32, u32),
    layout: Nv12Layout,
    quarter: Nv12Layout,
    /// The last submitted frame's reconstruction, predicted from by the next.
    previous: Option<Reconstruction>,
    /// Small buffers the hardware reports into.
    scratch: [Bo; 4],
    /// Frames since the last IDR frame, and how many of those there were.
    since_idr: u32,
    idr_count: u32,
}

/// H.264 level for a frame size at up to 30 (for the larger sizes 60)
/// frames a second, and the vertical motion vector range that goes with it.
fn level_for(mbs: u32) -> (u8, u32) {
    match mbs {
        0..=396 => (13, 128),
        397..=1620 => (30, 256),
        1621..=3600 => (31, 512),
        3601..=8192 => (40, 512),
        8193..=22080 => (51, 512),
        _ => (52, 512),
    }
}

impl H264Encoder {
    /// An encoder for frames of `width` x `height` at quantiser `qp` (1 to
    /// 51; lower is better and larger), with an IDR frame every `keyint` frames.
    pub fn new(dev: Device, width: u32, height: u32, qp: u32, keyint: u32, frame_rate: (u32, u32)) -> Result<Self> {
        let ctx = dev.create_context()?;
        Self::with_context(dev, ctx, width, height, qp, keyint, frame_rate)
    }

    /// Like [`H264Encoder::new`], submitting onto a caller-owned `ctx` (to
    /// share the engine ring with a decoder without context switches).
    pub fn with_context(dev: Device, ctx: Context, width: u32, height: u32, qp: u32, keyint: u32, frame_rate: (u32, u32)) -> Result<Self> {
        if !(MIN_SIZE..=MAX_WIDTH).contains(&width) || !(MIN_SIZE..=MAX_HEIGHT).contains(&height) || width % 2 != 0 || height % 2 != 0 {
            return Err(Error::Unsupported("H.264 encoding of this frame size"));
        }
        if !(1..=51).contains(&qp) || keyint == 0 || frame_rate.0 == 0 || frame_rate.1 == 0 {
            return Err(Error::Invalid("H.264 encoder settings"));
        }
        let mbs = (width.div_ceil(16), height.div_ceil(16));
        let layout = Nv12Layout::new(mbs.0 * 16, mbs.1 * 16);
        // A quarter each way, in whole macroblocks, with rows to a multiple of 64.
        let quarter = Nv12Layout::new((mbs.0 * 4).next_multiple_of(16), (mbs.1 * 4).next_multiple_of(64));
        let small = || dev.create_bo(16384);
        Ok(Self {
            stream: Stream { width, height, level_idc: level_for(mbs.0 * mbs.1).0, frame_rate },
            qp,
            keyint,
            mbs,
            previous: None,
            scratch: [small()?, small()?, small()?, small()?],
            layout,
            quarter,
            since_idr: 0,
            idr_count: 0,
            ctx,
            dev,
        })
    }

    /// Buffers for one frame's reconstruction, to pass to
    /// [`H264Encoder::encode_stateless`] or [`H264Encoder::submit_surface`].
    pub fn reconstruction(&self) -> Result<Reconstruction> {
        Ok(Reconstruction { full: self.dev.create_bo(self.layout.size())?, quarter: self.dev.create_bo(self.quarter.size())? })
    }

    /// The frame size the encoder was made for.
    pub fn size(&self) -> (u32, u32) {
        (self.stream.width, self.stream.height)
    }

    /// The Y-tiled surface layout the encoder expects.
    pub fn layout(&self) -> Nv12Layout {
        self.layout
    }

    /// Asks for the next frame to be an IDR frame.
    pub fn force_idr(&mut self) {
        self.since_idr = 0;
    }

    /// Uploads plain NV12 into a pooled Y-tiled GPU buffer.
    fn upload(&self, nv12: &[u8]) -> Result<Bo> {
        let bo = self.dev.create_bo(self.layout.size())?;
        let mut map = bo.map()?;
        let ok = self.layout.tile_nv12(self.stream.width, self.stream.height, nv12, |op| match op {
            TileWrite::Gather(band, src) => map.gather(band, src),
            TileWrite::Raw(off, bytes) => map.write(off, bytes),
        })?;
        if !ok {
            return Err(Error::Invalid("frame of the wrong size"));
        }
        drop(map);
        Ok(bo)
    }

    /// Queues one frame (NV12) on the GPU and returns a [`Pending`] handle;
    /// collect the stream with [`H264Encoder::finish`]. Multiple frames may
    /// be in flight at once.
    pub fn submit(&mut self, nv12: &[u8]) -> Result<Pending> {
        let source = self.upload(nv12)?;
        let idr = self.since_idr == 0;
        let mut headers = Vec::new();
        if idr {
            let mut sets = headers::sps(&self.stream);
            sets.extend(headers::pps());
            headers.push(Header { bits: sets.len() * 8, data: sets, slice: false });
        }
        let slice = headers::slice_header(idr.then_some(self.idr_count & 0xffff), self.since_idr, self.qp as i32);
        headers.push(Header { bits: slice.len() * 8, data: slice, slice: true });
        let settings = FrameSettings { intra: idr, qp: self.qp, headers: &headers };
        // Allocate a fresh reconstruction for the new frame (the pool reuses
        // buffers once no queued frame reads them), keeping `previous` alive
        // for any batch still reading it.
        let current = self.reconstruction()?;
        let previous = self.previous.as_ref();
        let pending = self.submit_surface(&source, &self.layout, &settings, &current, (!idr).then_some(previous).flatten())?;
        self.previous = Some(current);
        self.since_idr += 1;
        if idr {
            self.idr_count += 1;
        }
        if self.since_idr >= self.keyint {
            self.since_idr = 0;
        }
        Ok(pending)
    }

    /// Waits for a submitted frame and hands its bitstream bytes to `read`.
    pub fn finish_with<R>(&self, pending: Pending, read: impl FnOnce(&Map, usize) -> Result<R>) -> Result<R> {
        if !pending.status.wait(TIMEOUT_NS)? {
            self.dev.stop_reuse();
            return Err(Error::Io(std::io::Error::new(std::io::ErrorKind::TimedOut, "GPU did not finish the batch")));
        }
        self.ctx.check()?;
        let mut count = [0u8; 4];
        pending.status.map()?.read(0, &mut count)?;
        let count = u32::from_le_bytes(count) as usize;
        if count == 0 || count as u64 > pending.output.size() {
            return Err(Error::Invalid("the encoder wrote no stream"));
        }
        let map = pending.output.map()?;
        read(&map, count)
    }

    /// Waits for a submitted frame and returns its Annex B access unit.
    pub fn finish(&self, pending: Pending) -> Result<Vec<u8>> {
        self.finish_with(pending, |map, count| {
            let mut stream = vec![0u8; count];
            map.read(0, &mut stream)?;
            Ok(stream)
        })
    }

    /// Encodes one frame (NV12: the luma rows, then the interleaved chroma
    /// rows) and returns its part of the stream: an access unit in Annex B
    /// form, with the parameter sets in front of every IDR frame.
    pub fn encode(&mut self, nv12: &[u8]) -> Result<Vec<u8>> {
        let pending = self.submit(nv12)?;
        self.finish(pending)
    }

    /// Encodes one frame as `settings` say, with the headers given put in
    /// front: into `current`, predicting from `previous` (which an intra
    /// frame does not need). Returns the stream written.
    pub fn encode_stateless(&mut self, nv12: &[u8], settings: &FrameSettings, current: &Reconstruction, previous: Option<&Reconstruction>) -> Result<Vec<u8>> {
        let source = self.upload(nv12)?;
        let pending = self.submit_surface(&source, &self.layout, settings, current, previous)?;
        self.finish(pending)
    }

    /// Queues one frame directly from a Y-tiled NV12 GPU buffer `source`
    /// laid out as `source_layout`, without waiting for the GPU.
    pub fn submit_surface(
        &self,
        source: &Bo,
        source_layout: &Nv12Layout,
        settings: &FrameSettings,
        current: &Reconstruction,
        previous: Option<&Reconstruction>,
    ) -> Result<Pending> {
        if !(1..=51).contains(&settings.qp) {
            return Err(Error::Invalid("H.264 quantiser"));
        }
        let idr = settings.intra;
        let previous = match (idr, previous) {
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
        if source_layout.pitch < self.layout.width || source_layout.aligned_height < self.layout.height || source.size() < source_layout.size() {
            return Err(Error::Invalid("source surface too small"));
        }
        // (Twice the picture's size, as iHD allows for.)
        let output = self.dev.create_bo(2 * self.layout.size())?;
        let status = self.dev.create_bo(4096)?;
        let qp = settings.qp as usize;
        let (mbs_wide, mbs_high) = self.mbs;
        let (l, q, s) = (self.layout, self.quarter, *source_layout);
        let dims = |width: u32, height: u32| (height - 1) << 18 | (width - 1) << 4;
        let pitch_bits = |pitch: u32| (pitch - 1) << 3 | 3;

        let mut batch = Batch::new();
        let b = &mut batch;
        b.emit(&[0x1d << 23, 0x0300_0200]); // wake the MFX power well
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
        b.emit(&[MFX_WAIT, header(0x7000_0000, 5), 0x222d2, 0, 0, 0, MFX_WAIT]);
        // MFX_SURFACE_STATE: reconstruction, source, quarter-size reconstruction.
        b.emit(&[header(0x7001_0000, 6), 0, dims(l.width, l.aligned_height), 0x4800_0000 | pitch_bits(l.pitch), l.aligned_height, l.aligned_height]);
        b.emit(&[header(0x7001_0000, 6), 4, dims(l.width, l.height), 0x4800_0000 | pitch_bits(s.pitch), s.aligned_height, s.aligned_height]);
        b.emit(&[header(0x7001_0000, 6), 5, dims(q.width, q.aligned_height), 0x4800_0000 | pitch_bits(q.pitch), q.aligned_height, q.aligned_height]);

        // MFX_PIPE_BUF_ADDR_STATE.
        let mut w = [0u32; 68];
        w[0] = header(0x7002_0000, 68);
        fn put<'a>(b: &mut Batch<'a>, w: &mut [u32], at: usize, bo: &'a Bo, write: bool, attr: Option<u32>) -> Result<()> {
            let [lo, hi] = b.addr(bo, 0, write)?;
            (w[at], w[at + 1]) = (lo, hi);
            if let Some(attr) = attr {
                w[at + 2] = attr;
            }
            Ok(())
        }
        put(b, &mut w, 1, &current.full, true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 4, &current.full, true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 7, source, false, Some(ATTR_SURFACE))?;
        put(b, &mut w, 10, &self.scratch[0], true, Some(ATTR_SURFACE))?;
        (w[13], w[15]) = (0x8000, ROWSTORE_CACHE);
        (w[16], w[18]) = (0xc000, ROWSTORE_CACHE);
        if let Some(previous) = previous {
            put(b, &mut w, 19, &previous.full, false, None)?;
        }
        w[51] = ATTR_REFERENCE;
        put(b, &mut w, 52, &self.scratch[1], true, Some(ATTR_SURFACE))?;
        put(b, &mut w, 62, &current.quarter, true, Some(0x4))?;
        put(b, &mut w, 65, &self.scratch[2], true, Some(0xc))?;
        b.emit(&w);

        // MFX_IND_OBJ_BASE_ADDR_STATE: where the stream is written, and how far it may go.
        let mut w = [0u32; 26];
        w[0] = header(0x7003_0000, 26);
        put(b, &mut w, 21, &output, true, Some(ATTR_REFERENCE))?;
        let [lo, hi] = b.bound(&output, output.size())?;
        (w[24], w[25]) = (lo, hi);
        b.emit(&w);
        // MFX_BSP_BUF_BASE_ADDR_STATE: both row stores in the cache.
        b.emit(&[header(0x7004_0000, 10), 0, 0, ROWSTORE_CACHE, 0x4000, 0, ROWSTORE_CACHE, 0, 0, 0]);

        // VDENC_PIPE_MODE_SELECT, then its surfaces: source, reference, quarter-size reference.
        b.emit(&[header(0x7080_0000, 6), 0x0122_00a2, 0x002b_030a, 0x0700_0303, 0, 0]);
        b.emit(&[header(0x7081_0000, 6), 0, dims(l.width, l.height) | 8, 0x2070_0000 | pitch_bits(s.pitch), s.aligned_height, s.aligned_height]);
        b.emit(&[header(0x7082_0000, 6), 0, dims(l.width, l.aligned_height), 0x2000_0000 | pitch_bits(l.pitch), l.aligned_height, l.aligned_height]);
        b.emit(&[header(0x7083_0000, 10), 0, dims(q.width, q.aligned_height), 0x2000_0000 | pitch_bits(q.pitch), q.aligned_height, q.aligned_height, 0, 3, 0, 0]);
        // VDENC_PIPE_BUF_ADDR_STATE.
        let mut w = [0u32; 71];
        w[0] = header(0x7084_0000, 71);
        if let Some(previous) = previous {
            put(b, &mut w, 1, &previous.quarter, false, Some(ATTR_REFERENCE))?;
            put(b, &mut w, 22, &previous.full, false, Some(ATTR_REFERENCE))?;
        }
        put(b, &mut w, 10, source, false, Some(ATTR_SURFACE))?;
        (w[16], w[18]) = (0x14000, ROWSTORE_CACHE);
        put(b, &mut w, 34, &self.scratch[3], true, Some(ATTR_SURFACE))?;
        w[61] = 0xc0;
        b.emit(&w);
        // VDENC_CONST_QPT_STATE.
        b.emit(&[header(0x7086_0000, 61)]);
        b.emit(if idr { &tables::CONST_QPT_INTRA } else { &tables::CONST_QPT_PREDICTED });

        // MFX_AVC_IMG_STATE.
        let mut w = [0u32; 21];
        w[0] = header(0x7100_0000, 21);
        w[1] = mbs_wide * mbs_high;
        w[2] = (mbs_high - 1) << 16 | (mbs_wide - 1);
        (w[3], w[4], w[5], w[6]) = (0x2000, 0x159c, 0x0800_008f, 0x0fff_0a8c);
        (w[10], w[11], w[17]) = (0xffff_c000, 0x8000_0000, 0x100);
        b.emit(&w);
        // VDENC_IMG_STATE: iHD's settings for an intra or a predicted
        // frame, with the frame's size and what depends on the quantiser.
        const IMG_INTRA: [u32; 35] = [
            0x7085_0021, 0xc0, 0, 0, 0x708a_0000, 0x1_0000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x4_0c24, 0, 0xffff_0000, 0, 0, 0, 0, 0x2000, 0,
            0, 0, 0, 0, 0x0f00_0a33, 0,
        ];
        const IMG_PREDICTED: [u32; 35] = [
            0x7085_0021, 0xc0, 0x20_0000, 0, 0x70ae_3000, 0x2003_0000, 0, 0, 0x60, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x4_0c24, 0, 0xffff_0000, 0, 0, 0, 0,
            0x2000, 0x0501_0000, 0, 0, 0x0320_0000, 0x0960_0640, 0x0f00_0a33, 0x0640_0000,
        ];
        let mut w = if idr { IMG_INTRA } else { IMG_PREDICTED };
        w[3] = mbs_wide << 16;
        w[5] |= mbs_high - 1;
        w[6] = mbs_high - 1;
        w[27] |= level_for(mbs_wide * mbs_high).1 * 4 << 16;
        let slice_rounding;
        if idr {
            let t = &tables::INTRA[qp];
            (w[9], w[14]) = (t[0], t[1]);
            slice_rounding = t[2];
        } else {
            let t = &tables::PREDICTED[qp];
            w[9..15].copy_from_slice(&t[..6]);
            w[29] = t[6];
            slice_rounding = t[7];
        }
        b.emit(&w);

        // Flat quantisation matrices: MFX_QM_STATE and MFX_FQM_STATE, four each.
        // (The first two of each are the 4x4 matrices, three of 16 entries;
        // the others the 8x8 ones.)
        for id in 0..4usize {
            let mut w = [0u32; 18];
            (w[0], w[1]) = (header(0x7007_0000, 18), id as u32);
            w[2..if id < 2 { 14 } else { 18 }].fill(0x1010_1010);
            b.emit(&w);
        }
        for id in 0..4usize {
            let mut w = [0u32; 34];
            (w[0], w[1]) = (header(0x7008_0000, 34), id as u32);
            w[2..if id < 2 { 26 } else { 34 }].fill(0x1000_1000);
            b.emit(&w);
        }
        if !idr {
            // MFX_AVC_REF_IDX_STATE: list 0 is the frame before.
            let mut w = [0x8080_8080u32; 10];
            (w[0], w[1], w[2]) = (header(0x7104_0000, 10), 0, 0x8080_8000);
            b.emit(&w);
        }
        // MFX_AVC_SLICE_STATE: one slice for the whole picture.
        let (slice_type, references) = if idr { (2, 0) } else { (0, 1 << 16) };
        b.emit(&[header(0x7103_0000, 11), slice_type, references, settings.qp << 16, 0, mbs_high << 16, 0xb3000, 0, 0, slice_rounding, 0]);

        // The headers, which the hardware puts in front of what it encodes.
        // They are escaped already: in a slice header the hardware is to
        // start looking for start codes to escape only behind it. (The
        // leading zero byte of a slice header's start code goes in by
        // itself, as iHD has it.)
        const KEEP_AS_IS: u32 = 1 << 15;
        const LAST_HEADER: u32 = 1 << 2;
        const ESCAPE: u32 = 1 << 3;
        const SLICE_HEADER: u32 = 1 << 14;
        for h in settings.headers {
            if !h.slice {
                insert(b, &h.data, h.bits, KEEP_AS_IS);
                continue;
            }
            let (data, bits) = match h.data.strip_prefix(&[0, 0, 0, 1]) {
                Some(_) => (&h.data[1..], h.bits - 8),
                None => (&h.data[..], h.bits),
            };
            insert(b, &[0], 8, 0);
            insert(b, data, bits, LAST_HEADER | ESCAPE | SLICE_HEADER | (bits.div_ceil(8) as u32 + 1).min(15) << 4);
        }

        // VDENC_WEIGHTSOFFSETS_STATE, VDENC_WALKER_STATE, and go.
        b.emit(&[header(0x7088_0000, 3), 0x1_0001, 1]);
        let mut w = [0u32; 27];
        w[0] = header(0x7087_0000, 27);
        (w[2], w[5], w[14], w[16]) = (mbs_high, mbs_wide * 16 - 1, 0x3f40_0000, 0x3f_3f3f);
        b.emit(&w);
        b.emit(&[header(0x7780_0000, 2), 0x2_001a]);
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
        // How many bytes were written (a register of the engine, read
        // relative to the engine's own register block).
        const STREAM_BYTES: u32 = 0x8a0;
        let [lo, hi] = b.addr(&status, 0, true)?;
        b.emit(&[0x24 << 23 | 1 << 19 | 2, STREAM_BYTES, lo, hi]);
        batch.submit(&self.dev, &self.ctx)?;
        Ok(Pending { output, status })
    }
}

/// MFX_PAK_INSERT_OBJECT: `bits` bits of `data` go into the stream as they
/// are (or with start codes escaped, if `flags` say so).
fn insert(b: &mut Batch, data: &[u8], bits: usize, flags: u32) {
    let words = bits.div_ceil(32);
    let in_last = bits - (words - 1) * 32;
    b.emit(&[header(0x7048_0000, words as u32 + 2), flags | (in_last as u32) << 8]);
    for chunk in data[..bits.div_ceil(8)].chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        b.emit(&[u32::from_le_bytes(word)]);
    }
}

//! AV1 stream (IVF or bare OBUs) in, NV12 or P010 frames out. 4:2:0, 8 or 10 bit.

use crate::av1::film_grain;
use crate::av1::frame::{
    parse_frame_header, parse_tile_group, relative_dist, sb_dims, FrameHeader, FrameType, RefInfo, NUM_REF_FRAMES,
    PRIMARY_REF_NONE, REFS_PER_FRAME,
};
use crate::av1::seq::SequenceHeader;
use crate::av1::{self, Obu};
use crate::avp::{self, PipeBuffers, RowStore};
use crate::batch::Batch;
use crate::decoder::{Frame, Trace};
use crate::drm::{Bo, Context, Device};
use crate::error::{Error, Result};
use crate::mfx;
use crate::surface::{Detile, Nv12Layout};
use std::rc::Rc;

/// Frames ready for collection at which `push` pauses decoding.
const MAX_READY: usize = 4;
const TIMEOUT_NS: i64 = 5_000_000_000;
const CDF_SIZE: u64 = 16384;
/// Upper bound on the tile data of one frame.
const MAX_FRAME_BYTES: usize = 64 << 20;
/// Default CDF tables in the hardware's layout, by quantiser range. Extracted
/// from iHD (tools/extract-cdf.py); they hold the AV1 specification's defaults.
static DEFAULT_CDFS: [&[u8]; 4] = [
    include_bytes!("av1/cdf/default0.bin"),
    include_bytes!("av1/cdf/default1.bin"),
    include_bytes!("av1/cdf/default2.bin"),
    include_bytes!("av1/cdf/default3.bin"),
];

/// A decoded frame and the hardware state later frames may inherit from it.
struct Picture {
    surface: Bo,
    /// Surface geometry, with widths in bytes (two per sample above 8 bits).
    layout: Nv12Layout,
    bit_depth: u8,
    /// Motion vectors, for temporal prediction in later frames.
    mv: Bo,
    /// The CDFs a frame using this one as primary reference starts from.
    saved_cdf: Rc<Bo>,
    /// The segment map later frames may read, if any.
    segment_map: Option<Rc<Bo>>,
    upscaled_width: u32,
    height: u32,
    mi_cols: u32,
    mi_rows: u32,
    order_hint: u8,
    /// Order hints of the references this frame used; zero for intra frames.
    ref_order_hints: [u8; REFS_PER_FRAME],
    intra: bool,
    segmentation_enabled: bool,
}

/// A frame decoded by [`Av1Decoder::decode_stateless`], to pass back as a
/// reference for later frames and to read.
#[derive(Clone)]
pub struct Decoded(Rc<Picture>);

impl Decoded {
    /// Width and height of the picture in samples.
    pub fn size(&self) -> (u32, u32) {
        (self.0.upscaled_width, self.0.height)
    }

    pub fn bit_depth(&self) -> u8 {
        self.0.bit_depth
    }

    /// The buffer that held the picture, if nothing else refers to the
    /// picture any more: to decode a later picture into (see `reuse` of
    /// [`Av1Decoder::decode_stateless`]).
    pub fn into_surface(self) -> Option<Bo> {
        Rc::try_unwrap(self.0).ok().map(|picture| picture.surface)
    }

    /// The buffer holding the picture and its layout (Y-tiled NV12, with
    /// widths in bytes: two per sample above 8 bits). Film grain is not in it.
    pub fn surface(&self) -> (&Bo, &Nv12Layout) {
        (&self.0.surface, &self.0.layout)
    }
}

/// One tile of a frame for [`Av1Decoder::decode_stateless`].
pub struct StatelessTile {
    /// Position in the frame: row times number of columns plus column.
    pub number: u32,
    /// Which tile group it came in, where in that group, and whether last.
    pub group: u32,
    pub index_in_group: u32,
    pub last_in_group: bool,
    /// The tile's coded bytes, without a size field.
    pub data: Vec<u8>,
}

/// Working buffers shared by all frames of one size.
struct Scratch {
    key: (u32, u32, usize),
    /// In the order `scratch_buffers` hands them out.
    buffers: Vec<Bo>,
}

/// One tile of the frame being collected.
struct PendingTile {
    number: u32,
    group: u32,
    index_in_group: u32,
    last_in_group: bool,
    /// The tile's bytes as they sit in the tile group, including the size
    /// field in front of them (`lead` bytes; none for a group's last tile).
    data: Vec<u8>,
    lead: usize,
}

/// Buffers of the dummy frame decoded ahead of every real one.
struct Dummy {
    surface: Bo,
    layout: Nv12Layout,
    mv: Bo,
    cdf_write: Bo,
    bitstream: Bo,
}

pub struct Av1Decoder {
    dev: Device,
    ctx: Context,
    default_cdfs: Vec<Rc<Bo>>,
    dummy: Dummy,
    seq: Option<SequenceHeader>,
    ref_info: [Option<RefInfo>; NUM_REF_FRAMES],
    slots: [Option<Rc<Picture>>; NUM_REF_FRAMES],
    scratch: Option<Scratch>,
    header: Option<FrameHeader>,
    tiles: Vec<PendingTile>,
    tile_groups: u32,
    /// Whether frames of the OBU being handled belong to the layer that is output.
    output_layer: bool,
    dropped: usize,
    output: Vec<Frame>,
    /// Working memory for reading pictures back, and picture buffers the
    /// caller is done with (see `recycle`).
    detile: Detile,
    spare: Vec<Vec<u8>>,
    /// See `set_pipelined`.
    pipelined: bool,
    /// The picture decoded last, not yet read back (when pipelined).
    deferred: Option<(Rc<Picture>, Option<crate::av1::frame::FilmGrain>)>,
    /// OBUs fed but not yet decoded, and how far into them we are. Decoding
    /// pauses when enough frames are waiting to be collected, so that a
    /// small input cannot pile up output without bound.
    backlog: Vec<u8>,
    backlog_at: usize,
    /// The picture `decode_frame` produced last.
    last: Option<Rc<Picture>>,
    /// A buffer to decode the next picture into, if it is large enough.
    reuse: Option<Bo>,
    trace: Option<Vec<Trace>>,
}

fn unsupported(seq: &SequenceHeader) -> Option<&'static str> {
    if seq.profile != 0 || seq.mono_chrome || !seq.subsampling_x || !seq.subsampling_y {
        Some("AV1 other than 4:2:0 main profile")
    } else if seq.bit_depth > 10 {
        Some("AV1 bit depth above 10")
    } else {
        None
    }
}

/// Whether a global motion model can be used for warping (the shear
/// parameter check of the AV1 specification, 7.11.3.6).
fn warp_valid(m: &[i32; 6]) -> bool {
    const PREC: u32 = 16;
    let round = |x: i64, n: u32| if n == 0 { x } else if x < 0 { -((-x + (1 << (n - 1))) >> n) } else { (x + (1 << (n - 1))) >> n };
    let clip16 = |x: i64| x.clamp(i16::MIN as i64, i16::MAX as i64);
    if m[2] <= 0 {
        return false;
    }
    let d = m[2] as u32;
    let mut shift = 31 - d.leading_zeros();
    let e = (d - (1 << shift)) as i64;
    let f = if shift > 8 { round(e, shift - 8) } else { e << (8 - shift) };
    shift += 14;
    let divf = ((1i64 << 22) + (256 + f) / 2) / (256 + f);
    let alpha = clip16(m[2] as i64 - (1 << PREC));
    let beta = clip16(m[3] as i64);
    let v = (m[4] as i64) << PREC;
    let w = m[3] as i64 * m[4] as i64;
    let gamma = clip16(round(v * divf, shift));
    let delta = clip16(m[5] as i64 - round(w * divf, shift) - (1 << PREC));
    let reduce = |x: i64| round(x, 6) << 6;
    let (alpha, beta, gamma, delta) = (reduce(alpha), reduce(beta), reduce(gamma), reduce(delta));
    4 * alpha.abs() + 7 * beta.abs() < (1 << PREC) && 4 * gamma.abs() + 4 * delta.abs() < (1 << PREC)
}

/// Super-resolution filter step and per-tile-column start position for one plane.
fn superres_steps(h: &FrameHeader, sb_log2_mi: u32, chroma: bool) -> (u32, Vec<u32>) {
    let ss = chroma as u32;
    let round = |v: u32| (v + ss) >> ss;
    let (down, up) = (round(h.frame_width) as i64, round(h.upscaled_width) as i64);
    let step = ((down << 14) + up / 2) / up;
    let err = up * step - (down << 14);
    let mut x0 = ((-((up - down) << 13) + up / 2) / up + 128 - err / 2) & 16383;
    let cols = h.tiles.cols();
    let mut starts = Vec::with_capacity(cols);
    for col in 0..cols {
        starts.push(x0 as u32);
        let mi_end = ((h.tiles.col_starts_sb[col + 1] as i64) << sb_log2_mi).min(h.mi_cols() as i64);
        let down_x1 = mi_end << (2 - ss);
        let down_x0 = ((h.tiles.col_starts_sb[col] as i64) << sb_log2_mi) << (2 - ss);
        let up_x0 = down_x0 * h.superres_denom as i64 / 8;
        let up_x1 = if col == cols - 1 { up } else { down_x1 * h.superres_denom as i64 / 8 };
        x0 += (up_x1 - up_x0) * step - ((down_x1 - down_x0) << 14);
    }
    (step as u32, starts)
}

impl Av1Decoder {
    pub fn new(dev: Device) -> Result<Self> {
        let ctx = dev.create_context()?;
        Self::with_context(dev, ctx)
    }

    /// Like [`Av1Decoder::new`], submitting onto a caller-owned `ctx`.
    pub fn with_context(dev: Device, ctx: Context) -> Result<Self> {
        let mut default_cdfs = Vec::new();
        for table in DEFAULT_CDFS {
            let bo = dev.create_bo(CDF_SIZE)?;
            bo.map()?.write(0, table)?;
            default_cdfs.push(Rc::new(bo));
        }
        let layout = Nv12Layout::new(16, 16);
        let dummy = Dummy {
            surface: dev.create_bo(layout.size())?,
            layout,
            mv: dev.create_bo(4096)?,
            cdf_write: dev.create_bo(CDF_SIZE)?,
            bitstream: dev.create_bo(4096)?,
        };
        dummy.bitstream.map()?.write(0, &av1::dummy::BITSTREAM)?;
        Ok(Self {
            dev,
            ctx,
            default_cdfs,
            dummy,
            seq: None,
            ref_info: Default::default(),
            slots: Default::default(),
            scratch: None,
            header: None,
            tiles: Vec::new(),
            tile_groups: 0,
            output_layer: true,
            dropped: 0,
            output: Vec::new(),
            backlog: Vec::new(),
            backlog_at: 0,
            last: None,
            reuse: None,
            detile: Detile::default(),
            spare: Vec::new(),
            pipelined: false,
            deferred: None,
            trace: None,
        })
    }

    /// Starts recording every submitted batch; see [`Av1Decoder::take_trace`].
    pub fn enable_trace(&mut self) {
        self.trace = Some(Vec::new());
    }

    /// Batches recorded since the last call, in decode order.
    pub fn take_trace(&mut self) -> Vec<Trace> {
        self.trace.as_mut().map(std::mem::take).unwrap_or_default()
    }

    /// Decodes a complete stream (IVF or bare OBUs) and returns the shown
    /// frames in order. Everything is held in memory at once: for streams of
    /// unknown size use [`Av1Decoder::push`].
    pub fn decode(&mut self, file: &[u8]) -> Result<Vec<Frame>> {
        let mut frames = Vec::new();
        for chunk in av1::chunks(file)? {
            frames.extend(self.push(chunk)?);
            while self.has_backlog() {
                frames.extend(self.push(&[])?);
            }
        }
        if self.header.take().is_some() {
            self.dropped += 1; // the stream ended inside a frame
        }
        Ok(frames)
    }

    /// Feeds whole OBUs (for instance one temporal unit) and returns frames
    /// they show, a few at a time: while [`Av1Decoder::has_backlog`] says so,
    /// call again (with no data) to get the rest before feeding more. AV1
    /// needs no output reordering.
    ///
    /// A frame the stream does not let us decode (damaged, or referring to
    /// frames we never saw, as after joining midway) is dropped and counted;
    /// only failures of the device or unsupported features are errors.
    pub fn push(&mut self, obus: &[u8]) -> Result<Vec<Frame>> {
        if !obus.is_empty() {
            // A caller that feeds more without collecting gets everything at once.
            self.work_off_backlog(usize::MAX)?;
            self.backlog = obus.to_vec();
            self.backlog_at = 0;
        }
        self.work_off_backlog(MAX_READY)?;
        Ok(std::mem::take(&mut self.output))
    }

    /// True while OBUs of the last chunk are waiting to be decoded because
    /// enough frames were ready: call `push(&[])` to continue.
    pub fn has_backlog(&self) -> bool {
        self.backlog_at < self.backlog.len()
    }

    /// Decodes OBUs from the backlog until `limit` frames are ready.
    fn work_off_backlog(&mut self, limit: usize) -> Result<()> {
        let backlog = std::mem::take(&mut self.backlog);
        let mut at = self.backlog_at;
        let mut outcome = Ok(());
        while at < backlog.len() && self.output.len() < limit {
            let result = match av1::obus(&backlog[at..]).next() {
                Some(Ok(obu)) => {
                    // The payload is a slice of `backlog`: its end is how far we have come.
                    at = obu.payload.as_ptr() as usize + obu.payload.len() - backlog.as_ptr() as usize;
                    self.obu(obu)
                }
                Some(Err(e)) => Err(e),
                None => {
                    at = backlog.len();
                    break;
                }
            };
            match result {
                Err(Error::Invalid(_) | Error::Truncated) => {
                    // Whatever was being collected is unusable; what follows
                    // in this chunk cannot be delimited reliably either.
                    self.dropped += 1;
                    self.header = None;
                    self.tiles.clear();
                    at = backlog.len();
                }
                Err(e) => {
                    outcome = Err(e);
                    at = backlog.len();
                }
                Ok(()) => {}
            }
        }
        if at < backlog.len() {
            self.backlog = backlog;
            self.backlog_at = at;
        } else {
            self.backlog_at = 0;
        }
        outcome
    }

    /// Decodes one frame from a header the caller has already parsed, with
    /// the references the caller holds: what a stateless interface such as
    /// VA-API provides. `slots` are the eight reference slots as they stand
    /// before this frame; `tiles` are all its tiles in order. The header's
    /// reference order hints are taken from the slots, and nothing is queued
    /// for output: use [`Av1Decoder::read`] on the result.
    ///
    /// The header is as untrusted as a bitstream, and is checked like one.
    /// The picture goes into `reuse` if that is given and large enough:
    /// a caller that shows pictures by handing out their buffers can thus
    /// keep one buffer per place it shows them in.
    pub fn decode_stateless(
        &mut self,
        seq: &SequenceHeader,
        header: &FrameHeader,
        tiles: Vec<StatelessTile>,
        slots: [Option<&Decoded>; NUM_REF_FRAMES],
        reuse: Option<Bo>,
    ) -> Result<Decoded> {
        if let Some(why) = unsupported(seq) {
            return Err(Error::Unsupported(why));
        }
        let count = header.tiles.cols().checked_mul(header.tiles.rows()).filter(|&n| n > 0 && n <= 4096);
        if count != Some(tiles.len()) || tiles.iter().enumerate().any(|(i, t)| t.number as usize != i) {
            return Err(Error::Invalid("tiles missing or out of order"));
        }
        // The tile grid must cover the frame exactly, as a parsed one does.
        let (sb_cols, sb_rows) = sb_dims(seq, header.mi_cols(), header.mi_rows());
        let covers = |starts: &[u32], total: u32| {
            starts.first() == Some(&0) && starts.last() == Some(&total) && starts.windows(2).all(|w| w[1] > w[0])
        };
        if !covers(&header.tiles.col_starts_sb, sb_cols) || !covers(&header.tiles.row_starts_sb, sb_rows) {
            return Err(Error::Invalid("tile layout"));
        }
        if tiles.iter().map(|t| t.data.len()).sum::<usize>() > MAX_FRAME_BYTES {
            return Err(Error::Invalid("frame too large"));
        }
        if header.primary_ref_frame != PRIMARY_REF_NONE && header.primary_ref_frame as usize >= REFS_PER_FRAME {
            return Err(Error::Invalid("primary reference"));
        }
        if header.ref_frame_idx.iter().any(|&slot| slot as usize >= NUM_REF_FRAMES) {
            return Err(Error::Invalid("reference slot"));
        }
        self.seq = Some(seq.clone());
        self.ref_info = Default::default();
        for (ours, theirs) in self.slots.iter_mut().zip(slots) {
            *ours = theirs.map(|d| d.0.clone());
        }
        let mut h = header.clone();
        h.show_frame = false;
        h.refresh_frame_flags = 0;
        for (hint, &slot) in h.order_hints.iter_mut().zip(&h.ref_frame_idx) {
            *hint = self.slots.get(slot as usize).and_then(|s| s.as_ref()).map_or(0, |p| p.order_hint);
        }
        if !h.is_intra() && h.reference_select {
            h.skip_mode_frames = crate::av1::frame::skip_mode_frames(seq, h.order_hint, &h.order_hints);
        } else {
            h.skip_mode_frames = None;
        }
        h.skip_mode_present &= h.skip_mode_frames.is_some();
        let pending: Vec<PendingTile> = tiles
            .into_iter()
            .map(|t| PendingTile {
                number: t.number,
                group: t.group,
                index_in_group: t.index_in_group,
                last_in_group: t.last_in_group,
                data: t.data,
                lead: 0,
            })
            .collect();
        self.last = None;
        self.reuse = reuse;
        let decoded = self.decode_frame(&h, &pending);
        self.reuse = None;
        self.slots = Default::default();
        decoded?;
        self.last.take().map(Decoded).ok_or(Error::Invalid("no picture"))
    }

    /// Takes back a frame the caller is done with, to reuse its memory for
    /// a later one. Optional, and worth it: frames are large.
    pub fn recycle(&mut self, frame: Frame) {
        if self.spare.len() < 8 {
            self.spare.push(frame.nv12);
        }
    }

    /// Reads a picture from [`Av1Decoder::decode_stateless`] back, with film
    /// grain added if `grain` is given.
    pub fn read(&mut self, picture: &Decoded, grain: Option<&crate::av1::frame::FilmGrain>) -> Result<Frame> {
        self.output_layer = true;
        self.emit(&picture.0, grain)?;
        self.output.pop().ok_or(Error::Invalid("no picture"))
    }

    /// How many frames or chunks were skipped as undecodable so far.
    pub fn dropped(&self) -> usize {
        self.dropped
    }

    fn obu(&mut self, obu: Obu) -> Result<()> {
        // With scalability, decode operating point 0: drop OBUs of layers it
        // does not include.
        let idc = self.seq.as_ref().map_or(0, |s| s.operating_points[0].0);
        if obu.kind != av1::OBU_SEQUENCE_HEADER && obu.has_extension && idc != 0 {
            let in_temporal = idc >> obu.temporal_id & 1 == 1;
            let in_spatial = idc >> (obu.spatial_id + 8) & 1 == 1;
            if !in_temporal || !in_spatial {
                return Ok(());
            }
        }
        // Only the highest spatial layer is output.
        self.output_layer = idc == 0 || (idc >> 8) >> obu.spatial_id <= 1;
        match obu.kind {
            av1::OBU_SEQUENCE_HEADER => {
                let seq = SequenceHeader::parse(obu.payload)?;
                if let Some(why) = unsupported(&seq) {
                    return Err(Error::Unsupported(why));
                }
                if self.seq.as_ref().is_some_and(|current| *current != seq) {
                    // A new coded video sequence. A frame header waiting for
                    // its tiles was parsed under the old one, and so were the
                    // references: nothing of either may be used any more.
                    if self.header.take().is_some() {
                        self.dropped += 1;
                    }
                    self.tiles.clear();
                    self.ref_info = Default::default();
                    self.slots = Default::default();
                }
                self.seq = Some(seq);
            }
            av1::OBU_FRAME_HEADER | av1::OBU_REDUNDANT_FRAME_HEADER | av1::OBU_FRAME => {
                if self.header.is_some() {
                    // A repeat of the header of the frame being collected.
                    return if obu.kind == av1::OBU_FRAME { Err(Error::Invalid("frame OBU inside a frame")) } else { Ok(()) };
                }
                let seq = self.seq.as_ref().ok_or(Error::Invalid("frame before sequence header"))?;
                let h = parse_frame_header(obu.payload, seq, &self.ref_info, obu.temporal_id, obu.spatial_id)?;
                if h.show_existing_frame {
                    return self.show_existing(&h);
                }
                let start = h.header_bits.div_ceil(8) * 8;
                self.header = Some(h);
                self.tiles.clear();
                self.tile_groups = 0;
                if obu.kind == av1::OBU_FRAME {
                    self.tile_group(obu.payload, start)?;
                }
            }
            av1::OBU_TILE_GROUP => self.tile_group(obu.payload, 0)?,
            av1::OBU_TEMPORAL_DELIMITER => {
                // A frame cannot span temporal units: one still waiting for
                // tiles is lost, and must not swallow the next frame's header.
                if self.header.take().is_some() {
                    self.dropped += 1;
                }
                self.tiles.clear();
            }
            _ => {}
        }
        Ok(())
    }

    fn tile_group(&mut self, payload: &[u8], start: usize) -> Result<()> {
        let h = self.header.as_ref().ok_or(Error::Invalid("tile group without a frame header"))?;
        let tiles = parse_tile_group(payload, start, &h.tiles)?;
        let count = (h.tiles.cols() * h.tiles.rows()) as u32;
        let expected = self.tiles.last().map_or(0, |t| t.number + 1);
        if tiles.first().map(|t| t.number) != Some(expected) {
            return Err(Error::Invalid("tiles out of order"));
        }
        let total: usize = self.tiles.iter().map(|t| t.data.len()).sum();
        if total + payload.len() > MAX_FRAME_BYTES {
            return Err(Error::Invalid("frame too large"));
        }
        let n = tiles.len();
        let size_bytes = h.tiles.tile_size_bytes as usize;
        for (i, t) in tiles.into_iter().enumerate() {
            let lead = if i + 1 == n { 0 } else { size_bytes };
            self.tiles.push(PendingTile {
                number: t.number,
                group: self.tile_groups,
                index_in_group: i as u32,
                last_in_group: i + 1 == n,
                data: payload[t.offset - lead..t.offset + t.len].to_vec(),
                lead,
            });
        }
        self.tile_groups += 1;
        if self.tiles.len() as u32 == count {
            let h = self.header.take().expect("checked above");
            let tiles = std::mem::take(&mut self.tiles);
            self.decode_frame(&h, &tiles)?;
        }
        Ok(())
    }

    fn show_existing(&mut self, h: &FrameHeader) -> Result<()> {
        let idx = h.frame_to_show_map_idx as usize;
        let picture = self.slots[idx].clone().ok_or(Error::Invalid("show_existing_frame of an empty slot"))?;
        self.show(&picture, h.film_grain.as_ref())?;
        if h.refresh_frame_flags != 0 {
            // A shown key frame takes over every reference slot.
            let info = self.ref_info[idx].clone();
            for i in 0..NUM_REF_FRAMES {
                self.slots[i] = Some(picture.clone());
                self.ref_info[i] = info.clone();
            }
        }
        Ok(())
    }

    /// Reads a picture back and queues it for output, with film grain added
    /// if the frame header asks for it.
    /// Puts a picture out: read back now, or, when pipelined, once the
    /// picture after it has been handed to the GPU.
    fn show(&mut self, p: &Rc<Picture>, grain: Option<&crate::av1::frame::FilmGrain>) -> Result<()> {
        if !self.pipelined {
            return self.emit(p, grain);
        }
        // (Whether a picture is of the layer that is put out is a matter of
        // the moment it is shown, not of when it is read.)
        if !self.output_layer {
            return Ok(());
        }
        match self.deferred.replace((p.clone(), grain.cloned())) {
            Some((previous, grain)) => self.read_back(&previous, grain.as_ref()),
            None => Ok(()),
        }
    }

    /// The frames that are still to come when the input has ended (when
    /// pipelined, the last one).
    pub fn flush(&mut self) -> Result<Vec<Frame>> {
        if let Some((previous, grain)) = self.deferred.take() {
            self.read_back(&previous, grain.as_ref())?;
        }
        Ok(std::mem::take(&mut self.output))
    }

    /// After an error from [`Av1Decoder::push`]: the pictures that were
    /// decoded and were only waiting to be read back or collected.
    pub fn salvage(&mut self) -> Vec<Frame> {
        if let Some((previous, grain)) = self.deferred.take() {
            let _ = self.read_back(&previous, grain.as_ref());
        }
        std::mem::take(&mut self.output)
    }

    /// Lets the GPU decode a picture while the CPU reads the one before it
    /// back, instead of doing one after the other: faster wherever reading
    /// back takes a good part of the time. Each frame then comes out one
    /// picture later than it otherwise would, the last one from
    /// [`Av1Decoder::flush`]. Not for [`Av1Decoder::decode_stateless`].
    pub fn set_pipelined(&mut self, on: bool) {
        self.pipelined = on;
    }

    fn emit(&mut self, p: &Picture, grain: Option<&crate::av1::frame::FilmGrain>) -> Result<()> {
        if !self.output_layer {
            return Ok(());
        }
        self.read_back(p, grain)
    }

    /// Reads a picture back and queues it for output.
    fn read_back(&mut self, p: &Picture, grain: Option<&crate::av1::frame::FilmGrain>) -> Result<()> {
        let (w, h) = (p.upscaled_width, p.height);
        let bytes_per_sample = if p.bit_depth > 8 { 2 } else { 1 };
        let crop = [0, p.layout.width - w * bytes_per_sample, 0, p.layout.height - h];
        // Into a buffer the caller gave back, if there is one: a fresh one
        // of this size costs a page fault for every page.
        let mut nv12 = self.spare.pop().unwrap_or_default();
        let map = p.surface.map()?;
        // Straight from the surface into the frame where the cropping
        // allows, else by way of working memory.
        let done = match p.layout.detile_direct(p.surface.size(), |band, out| map.scatter(band, out), crop, &mut nv12)? {
            Some(done) => done,
            None => {
                nv12.clear();
                let read = |at: usize, into: &mut [u8]| map.read(at, into);
                p.layout.detile(p.surface.size(), read, crop, bytes_per_sample, &mut self.detile, &mut nv12)?
            }
        };
        if !done {
            return Err(Error::Invalid("bad frame size"));
        }
        drop(map);
        if self.pipelined {
            // (Without waiting for each batch, this is where a batch that
            // had to be stopped is noticed.)
            self.ctx.check()?;
        }
        if let Some(g) = grain {
            // Grain works on sample values per plane; P010 keeps them in the high bits.
            let shift = if p.bit_depth > 8 { 16 - p.bit_depth as u32 } else { 0 };
            let samples: Vec<u16> = if p.bit_depth > 8 {
                nv12.as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes(*c) >> shift).collect()
            } else {
                nv12.iter().map(|&b| b as u16).collect()
            };
            let (luma, chroma) = samples.split_at((w * h) as usize);
            let mut y = luma.to_vec();
            let mut u: Vec<u16> = chroma.iter().step_by(2).copied().collect();
            let mut v: Vec<u16> = chroma.iter().skip(1).step_by(2).copied().collect();
            film_grain::apply(g, p.bit_depth, w as usize, h as usize, &mut y, &mut u, &mut v);
            let interleaved = y.into_iter().chain(u.into_iter().zip(v).flat_map(|(a, b)| [a, b]));
            nv12 = if p.bit_depth > 8 {
                interleaved.flat_map(|s| (s << shift).to_le_bytes()).collect()
            } else {
                interleaved.map(|s| s as u8).collect()
            };
        }
        self.output.push(Frame { width: w, height: h, bit_depth: p.bit_depth, nv12 });
        Ok(())
    }

    /// Working buffers for frames of this size, created on first use.
    fn scratch(&mut self, sb_cols: u32, sb_rows: u32, tiles: usize) -> Result<()> {
        let key = (sb_cols, sb_rows, tiles);
        if self.scratch.as_ref().is_some_and(|s| s.key == key) {
            return Ok(());
        }
        // Generous for every buffer kind: iHD's per-superblock sizes peak at
        // 58 cache lines, per-tile ones at 7, plus its fixed extras.
        let size = (((sb_cols + sb_rows + 2) * 58) as u64 + tiles as u64 * 8) * 64 + 8192;
        let buffers = (0..SCRATCH_COUNT).map(|_| self.dev.create_bo(size)).collect::<std::io::Result<Vec<_>>>()?;
        self.scratch = Some(Scratch { key, buffers });
        Ok(())
    }

    fn decode_frame(&mut self, h: &FrameHeader, tiles: &[PendingTile]) -> Result<()> {
        let seq = self.seq.clone().ok_or(Error::Invalid("frame before sequence header"))?;
        let seq = &seq;
        if h.frame_width < 16 || h.frame_height < 16 {
            return Err(Error::Unsupported("AV1 frames smaller than 16x16"));
        }
        if h.upscaled_width > 16384 || h.frame_height > 16384 || h.upscaled_width as u64 * h.frame_height as u64 > 8192 * 8192 {
            return Err(Error::Unsupported("AV1 frames larger than 8192x8192"));
        }
        let intra = h.is_intra();
        let key = h.frame_type == FrameType::Key;
        let inter_hints = !intra && seq.enable_order_hint;
        let (mi_cols, mi_rows) = (h.mi_cols(), h.mi_rows());
        let (sb_cols, sb_rows) = sb_dims(seq, mi_cols, mi_rows);
        let sb_log2_mi = if seq.use_128x128_superblock { 5 } else { 4 };

        // The seven references. Intra-only frames name none; iHD then
        // programs whatever slot 0 holds, and so do we.
        let refs: Vec<Option<Rc<Picture>>> =
            if key { vec![None; 7] } else { h.ref_frame_idx.iter().map(|&i| self.slots[i as usize].clone()).collect() };
        if !intra && refs.iter().any(|r| r.is_none()) {
            return Err(Error::Invalid("inter frame refers to an empty reference slot"));
        }
        if refs.iter().flatten().any(|r| r.bit_depth != seq.bit_depth) {
            return Err(Error::Invalid("reference frame with a different bit depth"));
        }
        let primary = if h.primary_ref_frame == PRIMARY_REF_NONE { None } else { refs[h.primary_ref_frame as usize].clone() };

        // Buffers of the new picture.
        let ten_bit = seq.bit_depth > 8;
        let bytes_per_sample = if ten_bit { 2 } else { 1 };
        let layout =
            Nv12Layout::new(h.upscaled_width.next_multiple_of(8) * bytes_per_sample, h.frame_height.next_multiple_of(8));
        // (A buffer the caller wants the picture in, if it is large enough.)
        let surface = match self.reuse.take() {
            Some(buffer) if buffer.size() >= layout.size() => buffer,
            _ => self.dev.create_bo(layout.size())?,
        };
        let (up_sb_cols, up_sb_rows) = sb_dims(seq, 2 * ((h.upscaled_width + 7) >> 3), mi_rows);
        let sbs = ((up_sb_cols + 1) * (up_sb_rows + 1)) as u64;
        let per_sb = if seq.use_128x128_superblock { 4 } else { 1 };
        let mv = self.dev.create_bo(sbs * per_sb * 4 * 64)?;
        let segment_write = Rc::new(self.dev.create_bo(sbs * per_sb * 2 * 64)?);
        let cdf_write = Rc::new(self.dev.create_bo(CDF_SIZE)?);
        let intrabc = if h.allow_intrabc { Some(self.dev.create_bo(layout.size())?) } else { None };
        self.scratch(up_sb_cols.max(sb_cols), sb_rows, tiles.len())?;
        let scratch = &self.scratch.as_ref().expect("just created").buffers;

        // CDFs: start from the defaults or from the primary reference's.
        let cdf_init = match &primary {
            Some(p) => p.saved_cdf.clone(),
            None => {
                let range = match h.base_q_idx {
                    0..=20 => 0,
                    21..=60 => 1,
                    61..=120 => 2,
                    _ => 3,
                };
                self.default_cdfs[range].clone()
            }
        };
        let saved_cdf = if h.disable_frame_end_update_cdf { cdf_init.clone() } else { cdf_write.clone() };

        // Segment map: which buffer is read, written and left for later frames.
        let seg = &h.segmentation;
        let primary_map = primary.as_ref().filter(|p| p.mi_cols == mi_cols && p.mi_rows == mi_rows && p.segmentation_enabled).and_then(|p| p.segment_map.clone());
        let wants_previous = seg.enabled && (seg.temporal_update || !seg.update_map);
        let segment_read = if wants_previous { primary_map.clone() } else { None };
        let writes_map = seg.enabled && seg.update_map;
        let segment_map = if writes_map {
            Some(segment_write.clone())
        } else if seg.enabled {
            primary_map.clone()
        } else {
            None
        };

        // Bitstream: the tiles back to back.
        let mut data = Vec::new();
        let mut spans = Vec::new();
        for t in tiles {
            spans.push(((data.len() + t.lead) as u32, (t.data.len() - t.lead) as u32));
            data.extend_from_slice(&t.data);
        }
        let bitstream = self.dev.create_bo(data.len() as u64)?;
        bitstream.map()?.write(0, &data)?;

        // Order-hint derived state.
        let ref_hint = |i: usize| refs[i].as_ref().map_or(0, |r| r.order_hint);
        let mut pic = avp::Pic {
            width: h.frame_width,
            height: h.frame_height,
            ten_bit,
            sb128: seq.use_128x128_superblock,
            enable_order_hint: seq.enable_order_hint,
            order_hint_bits: seq.order_hint_bits,
            enable_filter_intra: seq.enable_filter_intra,
            enable_intra_edge_filter: seq.enable_intra_edge_filter,
            enable_dual_filter: seq.enable_dual_filter,
            enable_interintra_compound: seq.enable_interintra_compound,
            enable_masked_compound: seq.enable_masked_compound,
            enable_jnt_comp: seq.enable_jnt_comp,
            allow_screen_content_tools: h.allow_screen_content_tools,
            force_integer_mv: h.force_integer_mv,
            allow_warped_motion: h.allow_warped_motion,
            use_cdef: !(h.coded_lossless || h.allow_intrabc || !seq.enable_cdef),
            use_superres: h.use_superres,
            use_loop_restoration: h.lr_type.iter().any(|&t| t != 0),
            frame_type: h.frame_type as u32,
            error_resilient_mode: h.error_resilient_mode,
            allow_intrabc: h.allow_intrabc,
            primary_ref_frame: h.primary_ref_frame,
            segmentation_enabled: seg.enabled,
            segmentation_update_map: seg.update_map,
            segmentation_temporal_update: seg.temporal_update,
            seg_id_pre_skip: seg.seg_id_pre_skip,
            last_active_seg_id: seg.last_active_seg_id,
            delta_q_present: h.delta_q_present,
            delta_q_res: h.delta_q_res,
            coded_lossless: h.coded_lossless,
            segment_map_is_zero: wants_previous && segment_read.is_none(),
            segment_id_stream_in: segment_read.is_some(),
            segment_id_stream_out: writes_map,
            base_q_idx: h.base_q_idx,
            delta_q: [h.delta_q_y_dc, h.delta_q_u_dc, h.delta_q_u_ac, h.delta_q_v_dc, h.delta_q_v_ac],
            allow_high_precision_mv: h.allow_high_precision_mv,
            reference_select: h.reference_select,
            interpolation_filter: h.interpolation_filter,
            is_motion_mode_switchable: h.is_motion_mode_switchable,
            use_ref_frame_mvs: h.use_ref_frame_mvs,
            order_hint: h.order_hint,
            reduced_tx_set: h.reduced_tx_set,
            tx_mode: h.tx_mode,
            skip_mode_present: h.skip_mode_present,
            // iHD's values when skip mode is unavailable: 0 if it cannot apply
            // at all, 1 (LAST) if no suitable pair of references exists.
            skip_mode_frames: match h.skip_mode_frames {
                Some([a, b]) => [a + 1, b + 1],
                None if inter_hints && h.reference_select => [1, 1],
                None => [0, 0],
            },
            ..Default::default()
        };
        let mut saved_hints = [[0u8; 7]; 7];
        let mut projection_mask = 0u8;
        let mut ref_order_hints = [0u8; REFS_PER_FRAME];
        if inter_hints {
            for i in 0..REFS_PER_FRAME {
                let r = refs[i].as_ref().expect("checked above");
                ref_order_hints[i] = r.order_hint;
                saved_hints[i] = r.ref_order_hints;
                let dist = relative_dist(seq, r.order_hint, h.order_hint);
                pic.sign_bias |= ((dist > 0) as u8) << (i + 1);
                pic.ref_frame_side |= ((dist > 0 || r.order_hint == h.order_hint) as u8) << (i + 1);
            }
            pic.ref_order_hints = ref_order_hints;

            // Which references' motion fields the hardware may project (7.9.1),
            // at most three.
            const LAST: usize = 0;
            const LAST2: usize = 1;
            const GOLDEN: usize = 3;
            const BWDREF: usize = 4;
            const ALTREF2: usize = 5;
            const ALTREF: usize = 6;
            let mut budget = 2i32;
            let mut project = |i: usize| {
                let r = refs[i].as_ref().expect("checked above");
                let ok = !r.intra && r.mi_cols == mi_cols && r.mi_rows == mi_rows;
                projection_mask |= (ok as u8) << i;
                ok
            };
            if refs[LAST].as_ref().expect("checked above").ref_order_hints[ALTREF] != ref_hint(GOLDEN) {
                project(LAST);
            }
            budget -= 1;
            for i in [BWDREF, ALTREF2] {
                if relative_dist(seq, ref_hint(i), h.order_hint) > 0 && project(i) {
                    budget -= 1;
                }
            }
            if relative_dist(seq, ref_hint(ALTREF), h.order_hint) > 0 && budget >= 0 && project(ALTREF) {
                budget -= 1;
            }
            if budget >= 0 {
                project(LAST2);
            }
        }
        if !intra {
            let sizes: [(u32, u32); 7] = std::array::from_fn(|i| {
                let r = refs[i].as_ref().expect("checked above");
                (r.upscaled_width, r.height)
            });
            // A reference may be at most twice as large and sixteen times as small.
            let in_range = |r: u32, c: u32| 2 * c >= r && c <= 16 * r;
            if sizes.iter().any(|&(w, hh)| !in_range(w, h.frame_width) || !in_range(hh, h.frame_height)) {
                return Err(Error::Invalid("reference frame size out of scaling range"));
            }
            pic.ref_sizes = Some(sizes);
        }
        // Global motion in the hardware's form: offsets from identity, halved,
        // translations reduced to the motion vector precision.
        for (i, g) in h.gm.iter().enumerate() {
            let mut m = g.params;
            if g.kind >= 2 {
                m[2] = (m[2] - (1 << 16)) >> 1;
                m[3] >>= 1;
            }
            if g.kind == 3 {
                m[4] >>= 1;
                m[5] = (m[5] - (1 << 16)) >> 1;
            } else {
                m[4] = -m[3];
                m[5] = m[2];
            }
            if g.kind >= 1 {
                let shift = if g.kind == 1 { 13 + !h.allow_high_precision_mv as u32 } else { 10 };
                m[0] >>= shift;
                m[1] >>= shift;
            }
            pic.gm_type[i] = g.kind;
            pic.gm_invalid[i] = !intra && !warp_valid(&g.params);
            pic.gm_params[i] = m.map(|v| v as i16);
        }

        // Buffer addresses.
        // Key frames have no references; iHD points the slots at the frame itself.
        let fallback = refs.iter().flatten().next();
        let mut references = [Some(&surface); 8];
        let mut collocated_mv = [if key { None } else { Some(&mv) }; 8];
        if !key {
            for i in 0..REFS_PER_FRAME {
                let r = refs[i].as_ref().or(fallback);
                references[i + 1] = Some(r.map_or(&surface, |r| &r.surface));
                collocated_mv[i + 1] = Some(r.map_or(&mv, |r| &r.mv));
            }
        }
        let s = |i: usize| &scratch[i];
        let buffers = PipeBuffers {
            references,
            decoded: &surface,
            intrabc: intrabc.as_ref(),
            cdf_init: &cdf_init,
            cdf_write: if h.disable_frame_end_update_cdf { None } else { Some(&cdf_write) },
            segment_id_read: segment_read.as_deref(),
            segment_id_write: if writes_map { Some(&segment_write) } else { None },
            collocated_mv,
            current_mv: &mv,
            // Line row stores live in the engine's internal cache, at the
            // positions iHD assigns.
            bsd_line: RowStore::Cache(0),
            bsd_tile_line: s(0),
            intra_pred_line: RowStore::Cache(384),
            intra_pred_tile_line: s(1),
            spatial_mv_line: RowStore::Cache(128),
            spatial_mv_tile_line: s(2),
            lr_meta_tile_column: s(3),
            lr_tile_line: [s(4), s(5), s(6)],
            deblock_line: [RowStore::Cache(640), RowStore::Cache(1344), RowStore::Cache(1536)],
            deblock_tile_line: [s(7), s(8), s(9)],
            deblock_tile_column: [s(10), s(11), s(12)],
            cdef_line: RowStore::Cache(1728),
            cdef_tile_line: s(13),
            cdef_tile_column: s(14),
            cdef_meta_tile_line: s(15),
            cdef_meta_tile_column: s(16),
            cdef_top_left_corner: s(17),
            superres_tile_column: [s(18), s(19), s(20)],
            lr_tile_column: [s(21), s(22), s(23)],
            frame_status: s(24),
            block_data_streamout: s(25),
        };

        // Segment states: one when segmentation is off, else all eight.
        let segments: Vec<avp::Segment> = (0..if seg.enabled { 8 } else { 1 })
            .map(|i| {
                let on = |f: usize| seg.enabled && seg.feature_enabled[i][f];
                let data = |f: usize| if on(f) { seg.feature_data[i][f] as i32 } else { 0 };
                avp::Segment {
                    id: i as u32,
                    feature_mask: (0..8).fold(0, |m, f| m | (on(f) as u32) << f),
                    delta_qindex: data(0),
                    skip: data(6) != 0,
                    global_mv: data(7) != 0,
                    lossless: h.lossless[i],
                    qm_level: if h.using_qmatrix && !h.lossless[i] { h.qm } else { [15; 3] },
                    delta_lf: [data(1), data(2), data(3), data(4)],
                    ref_frame: data(5) as u32,
                }
            })
            .collect();

        let any_lr = h.lr_type.iter().any(|&t| t != 0);
        let superres = h.use_superres.then(|| (superres_steps(h, sb_log2_mi, false), superres_steps(h, sb_log2_mi, true)));
        let filter = |col: usize| avp::InloopFilter {
            level: h.loop_filter_level,
            sharpness: h.loop_filter_sharpness,
            mode_ref_delta_enabled: h.loop_filter_delta_enabled,
            delta_lf_res: h.delta_lf_res,
            delta_lf_multi: h.delta_lf_multi,
            delta_lf_present: h.delta_lf_present,
            ref_deltas: h.lf_deltas.ref_deltas,
            mode_deltas: h.lf_deltas.mode_deltas,
            cdef_y_strength: h.cdef_y_strength,
            cdef_uv_strength: h.cdef_uv_strength,
            cdef_bits: h.cdef_bits,
            cdef_damping_minus_3: h.cdef_damping_minus_3,
            upscaled_width: h.upscaled_width,
            superres_denom: h.superres_denom,
            lr_type: h.lr_type,
            lr_unit_size: if any_lr { h.lr_unit_shift + 1 } else { 0 },
            lr_uv_same_size: (h.lr_type[1] != 0 || h.lr_type[2] != 0) && h.lr_uv_shift == 0,
            luma_step: superres.as_ref().map_or(0, |(l, _)| l.0),
            luma_x0: superres.as_ref().map_or(0, |(l, _)| l.1[col]),
            chroma_step: superres.as_ref().map_or(0, |(_, c)| c.0),
            chroma_x0: superres.as_ref().map_or(0, |(_, c)| c.1[col]),
        };

        let mut batch = Batch::new();
        avp::force_wakeup(&mut batch);
        mfx::flush(&mut batch, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);

        // The dummy frame, with the real frame's working buffers.
        let d = &self.dummy;
        avp::vd_control_initialize(&mut batch);
        avp::pipe_mode_select(&mut batch);
        avp::surface_state(&mut batch, 0, d.layout.pitch, d.layout.aligned_height, false);
        avp::pipe_buf_addr(
            &mut batch,
            &PipeBuffers {
                references: [None; 8],
                decoded: &d.surface,
                intrabc: None,
                cdf_init: &self.default_cdfs[3],
                cdf_write: Some(&d.cdf_write),
                segment_id_read: None,
                segment_id_write: None,
                collocated_mv: [None; 8],
                current_mv: &d.mv,
                ..buffers
            },
        )?;
        avp::ind_obj_base_addr(&mut batch, &d.bitstream, av1::dummy::BITSTREAM.len() as u64)?;
        batch.emit(&av1::dummy::COMMANDS);
        let (cols, rows) = (h.tiles.cols(), h.tiles.rows());
        for (t, &(offset, len)) in tiles.iter().zip(&spans) {
            // The hardware wants the whole picture state ahead of every tile.
            avp::vd_control_initialize(&mut batch);
            avp::pipe_mode_select(&mut batch);
            avp::surface_state(&mut batch, 0, layout.pitch, layout.aligned_height, ten_bit);
            if !intra {
                avp::surface_state(&mut batch, 6, layout.pitch, layout.aligned_height, ten_bit);
                for (i, r) in refs.iter().enumerate() {
                    let r = r.as_ref().expect("checked above");
                    avp::surface_state(&mut batch, 7 + i as u32, r.layout.pitch, r.layout.aligned_height, r.bit_depth > 8);
                }
            }
            if h.allow_intrabc {
                avp::surface_state(&mut batch, 14, layout.pitch, layout.aligned_height, ten_bit);
            }
            avp::pipe_buf_addr(&mut batch, &buffers)?;
            avp::ind_obj_base_addr(&mut batch, &bitstream, data.len() as u64)?;
            avp::pic_state(&mut batch, &pic);
            avp::inter_pred_state(&mut batch, &saved_hints, projection_mask);
            for segment in &segments {
                avp::segment_state(&mut batch, segment);
            }

            let (col, row) = (t.number as usize % cols, t.number as usize / cols);
            avp::inloop_filter_state(&mut batch, &filter(col));
            avp::tile_coding(
                &mut batch,
                &avp::TileCoding {
                    tile_id: t.number,
                    index_in_group: t.index_in_group,
                    tile_group_id: t.group,
                    col_sb: h.tiles.col_starts_sb[col],
                    row_sb: h.tiles.row_starts_sb[row],
                    width_sb: h.tiles.col_starts_sb[col + 1] - h.tiles.col_starts_sb[col],
                    height_sb: h.tiles.row_starts_sb[row + 1] - h.tiles.row_starts_sb[row],
                    last_in_column: row == rows - 1,
                    last_in_row: col == cols - 1,
                    first_in_group: t.index_in_group == 0,
                    last_in_group: t.last_in_group,
                    last_in_frame: col == cols - 1 && row == rows - 1,
                    disable_cdf_update: h.disable_cdf_update,
                    disable_frame_context_update: h.disable_frame_end_update_cdf || t.number != h.tiles.context_update_tile_id,
                    tile_columns: cols as u32,
                    tile_rows: rows as u32,
                },
            );
            avp::bsd_object(&mut batch, offset, len);
        }
        avp::vd_control_flush(&mut batch);
        avp::vd_pipeline_flush(&mut batch);
        mfx::flush(&mut batch, 0);
        if let Some(trace) = &mut self.trace {
            trace.push(Trace { words: batch.words().to_vec(), buffers: batch.buffers() });
        }
        if self.pipelined {
            batch.submit(&self.dev, &self.ctx)?;
        } else {
            batch.run(&self.dev, &self.ctx, TIMEOUT_NS)?;
        }

        let picture = Rc::new(Picture {
            surface,
            layout,
            bit_depth: seq.bit_depth,
            mv,
            saved_cdf,
            segment_map,
            upscaled_width: h.upscaled_width,
            height: h.frame_height,
            mi_cols,
            mi_rows,
            order_hint: h.order_hint,
            ref_order_hints,
            intra,
            segmentation_enabled: seg.enabled,
        });
        self.last = Some(picture.clone());
        if h.show_frame {
            self.show(&picture, h.film_grain.as_ref())?;
        }
        let info = h.ref_info();
        for i in 0..NUM_REF_FRAMES {
            if h.refresh_frame_flags >> i & 1 == 1 {
                self.slots[i] = Some(picture.clone());
                self.ref_info[i] = Some(info.clone());
            }
        }
        Ok(())
    }
}

/// Number of working buffers `decode_frame` hands to the hardware.
const SCRATCH_COUNT: usize = 26;

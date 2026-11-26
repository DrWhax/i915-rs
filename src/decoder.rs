//! H.264 Annex B stream in, NV12 frames out.

use crate::avc::{self, PictureBuffers, Reference, Slice};
use crate::dpb::RefPic;
use crate::h264::Structure;
use crate::batch::Batch;
use crate::drm::{Bo, Context, Device};
use crate::dpb::Dpb;
use crate::error::{Error, Result};
use crate::h264::{self, Pps, SliceHeader, Sps};
use crate::mfx;
use crate::surface::{Detile, Nv12Layout};
use std::rc::Rc;

const TIMEOUT_NS: i64 = 5_000_000_000;
/// Upper bound on the slice data of one picture.
const MAX_PICTURE_BYTES: usize = 64 << 20;
/// Pictures ready for collection at which `push` pauses decoding.
const MAX_READY: usize = 4;
const MAX_PPS_BYTES: usize = 64 << 10;

/// A decoded picture: `width` x `height` luma samples followed by interleaved
/// chroma (NV12), half the size each way, rounded up. With `bit_depth` above
/// 8, samples are 16-bit little-endian with the value in the high bits (P010).
pub struct Frame {
    pub width: u32,
    pub height: u32,
    pub bit_depth: u8,
    pub nv12: Vec<u8>,
}

impl Frame {
    /// The frame as planar Y, U, V (I420). Above 8 bits, samples are 16-bit
    /// little-endian with the value in the low bits, as Y4M and most tools expect.
    pub fn to_planar(&self) -> Vec<u8> {
        let wide = self.bit_depth > 8;
        let samples: Vec<u16> = if wide {
            self.nv12.as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes(*c) >> (16 - self.bit_depth)).collect()
        } else {
            self.nv12.iter().map(|&b| b as u16).collect()
        };
        let (luma, chroma) = samples.split_at((self.width * self.height) as usize);
        let planes = luma.iter().chain(chroma.iter().step_by(2)).chain(chroma.iter().skip(1).step_by(2));
        if wide {
            planes.flat_map(|s| s.to_le_bytes()).collect()
        } else {
            planes.map(|&s| s as u8).collect()
        }
    }
}

/// The command words of one submitted batch and the buffers it used, as
/// (GPU address, size). For comparing against captures of other drivers.
pub struct Trace {
    pub words: Vec<u32>,
    pub buffers: Vec<(u64, u64)>,
}

/// A decode target with the motion vector buffer that goes with it.
struct Surface {
    layout: Nv12Layout,
    picture: Bo,
    dmv: Bo,
}

/// A reference picture in the DPB.
#[derive(Clone)]
struct Stored {
    surface: Rc<Surface>,
    /// Picture ID. The hardware records these in motion vector buffers to
    /// name the pictures a co-located block referred to, so an ID must not be
    /// reused while such a buffer can still be read.
    id: u16,
    /// IDs of the pictures this one referenced, which its motion vector
    /// buffer may therefore mention.
    referenced_ids: Vec<u16>,
}

/// A frame whose first field is decoded and whose second is awaited.
struct Pair {
    surface: Rc<Surface>,
    id: u16,
    /// Output position: (sequence, picture order count).
    key: (u64, i32),
    crop: [u32; 4],
    display: (u32, u32),
    /// Which field has been decoded.
    field: Structure,
}

/// A decoded picture that is to be read back and put out.
struct Deferred {
    surface: Rc<Surface>,
    crop: [u32; 4],
    display: (u32, u32),
    key: (u64, i32),
    lone_field: Option<Structure>,
}

pub struct Decoder {
    dev: Device,
    ctx: Context,
    sps: Vec<Option<Sps>>,
    pps: Vec<Option<Pps>>,
    /// Slices of the picture being collected: header and NAL unit.
    pending: Vec<(SliceHeader, Vec<u8>)>,
    dpb: Dpb<Stored>,
    next_id: u16,
    pair: Option<Pair>,
    pool: Vec<Rc<Surface>>,
    /// Coded video sequence counter, for output ordering.
    sequence: u64,
    /// Decoded pictures waiting for their turn in output order, with their
    /// (sequence, picture order count).
    output: Vec<((u64, i32), Frame)>,
    /// Working memory for reading pictures back, and picture buffers the
    /// caller is done with (see `recycle`).
    detile: Detile,
    spare: Vec<Vec<u8>>,
    /// See `set_pipelined`.
    pipelined: bool,
    /// The picture decoded last, not yet read back (when pipelined).
    deferred: Option<Deferred>,
    /// Frames to hold back before the lowest one is certain to be next.
    reorder_depth: usize,
    /// Frames whose turn has come.
    ready: Vec<Frame>,
    /// Input not yet split into complete NAL units: at most one start code,
    /// at its very beginning.
    buffer: Vec<u8>,
    /// Complete NAL units not yet decoded, and how far into them we are.
    /// Decoding pauses when enough pictures are waiting to be collected, so
    /// that a small input cannot pile up output without bound.
    backlog: Vec<u8>,
    backlog_at: usize,
    /// A recovery point SEI seen since the last picture: its frame count.
    recovery_sei: Option<u32>,
    /// While recovering: the frame_num at which output becomes correct.
    awaiting_frame_num: Option<u32>,
    /// Output position of the picture from which frames are shown; `None`
    /// until the first random access point has been reached.
    output_from: Option<(u64, i32)>,
    /// The frame being decoded is the one output resumes from.
    recovering_frame: bool,
    /// Pictures and NAL units skipped because the stream was damaged or
    /// incomplete at that point.
    dropped: usize,
    trace: Option<Vec<Trace>>,
}

impl Decoder {
    pub fn new(dev: Device) -> Result<Self> {
        let ctx = dev.create_context()?;
        Ok(Self {
            dev,
            ctx,
            sps: vec![None; 32],
            pps: vec![None; 256],
            pending: Vec::new(),
            dpb: Dpb::default(),
            next_id: 0,
            pair: None,
            pool: Vec::new(),
            sequence: 0,
            output: Vec::new(),
            detile: Detile::default(),
            spare: Vec::new(),
            pipelined: false,
            deferred: None,
            reorder_depth: 16,
            ready: Vec::new(),
            buffer: Vec::new(),
            backlog: Vec::new(),
            backlog_at: 0,
            recovery_sei: None,
            awaiting_frame_num: None,
            output_from: None,
            recovering_frame: false,
            dropped: 0,
            trace: None,
        })
    }

    /// Starts recording every submitted batch; see [`Decoder::take_trace`].
    pub fn enable_trace(&mut self) {
        self.trace = Some(Vec::new());
    }

    /// Batches recorded since the last call, in decode order.
    pub fn take_trace(&mut self) -> Vec<Trace> {
        self.trace.as_mut().map(std::mem::take).unwrap_or_default()
    }

    /// Decodes a complete Annex B stream and returns its pictures in output
    /// order. Everything is held in memory at once: for streams of unknown
    /// size use [`Decoder::push`].
    pub fn decode(&mut self, stream: &[u8]) -> Result<Vec<Frame>> {
        let mut frames = self.push(stream)?;
        frames.extend(self.flush()?);
        Ok(frames)
    }

    /// How many pictures or NAL units were skipped as undecodable so far.
    pub fn dropped(&self) -> usize {
        self.dropped
    }

    /// Lets the GPU decode a picture while the CPU reads the one before it
    /// back, instead of doing one after the other: faster wherever reading
    /// back takes a good part of the time. Each frame then comes out one
    /// picture later than it otherwise would, the last one from
    /// [`Decoder::flush`].
    pub fn set_pipelined(&mut self, on: bool) {
        self.pipelined = on;
    }

    /// After an error from [`Decoder::push`] or [`Decoder::flush`]: the
    /// pictures that were decoded and were only waiting to be read back or
    /// collected. (Decoding can go on afterwards as well.)
    pub fn salvage(&mut self) -> Vec<Frame> {
        let _ = self.drain();
        std::mem::take(&mut self.ready)
    }

    /// Takes back a frame the caller is done with, to reuse its memory for
    /// a later one. Optional, and worth it: frames are large.
    pub fn recycle(&mut self, frame: Frame) {
        if self.spare.len() < 8 {
            self.spare.push(frame.nv12);
        }
    }

    /// Feeds the next bytes of an Annex B stream, cut anywhere. Returns
    /// pictures that are now certain to be next in output order, a few at a
    /// time: while [`Decoder::has_backlog`] says so, call again (with no
    /// data) to get the rest before feeding more.
    pub fn push(&mut self, data: &[u8]) -> Result<Vec<Frame>> {
        // Only the new bytes can hold a start code we have not seen.
        let from = self.buffer.len().saturating_sub(2);
        // (Checked before the bytes are taken in, so that one oversized
        // call cannot make the buffer grow without bound either.)
        if self.buffer.len().saturating_add(data.len()) > 2 * MAX_PICTURE_BYTES
            || self.backlog.len() - self.backlog_at > 4 * MAX_PICTURE_BYTES
        {
            return Err(Error::Invalid("NAL unit too large, or input fed without collecting the output"));
        }
        self.buffer.extend_from_slice(data);
        // Everything before the last start code is complete NAL units.
        if let Some(found) = self.buffer[from..].windows(3).rposition(|w| w == [0, 0, 1]) {
            let rest = self.buffer.split_off(from + found);
            let complete = std::mem::replace(&mut self.buffer, rest);
            self.backlog.drain(..self.backlog_at);
            self.backlog_at = 0;
            self.backlog.extend_from_slice(&complete);
        }
        self.work_off_backlog(MAX_READY)?;
        Ok(std::mem::take(&mut self.ready))
    }

    /// True while complete NAL units are waiting to be decoded because
    /// enough pictures were ready: call `push(&[])` to continue.
    pub fn has_backlog(&self) -> bool {
        self.backlog_at < self.backlog.len()
    }

    /// Decodes NAL units from the backlog until `limit` pictures are ready.
    fn work_off_backlog(&mut self, limit: usize) -> Result<()> {
        let backlog = std::mem::take(&mut self.backlog);
        let mut at = self.backlog_at;
        let mut result = Ok(());
        while at < backlog.len() && self.ready.len() < limit {
            let Some(nal) = h264::nal_units(&backlog[at..]).next() else {
                at = backlog.len();
                break;
            };
            // The unit is a slice of `backlog`: where it ends is how far we have come.
            let end = nal.as_ptr() as usize + nal.len() - backlog.as_ptr() as usize;
            result = self.nal(nal);
            at = end;
            if result.is_err() {
                break;
            }
        }
        self.backlog = backlog;
        self.backlog_at = at;
        if at >= self.backlog.len() {
            self.backlog.clear();
            self.backlog_at = 0;
        }
        result
    }

    /// Ends the stream: decodes what is buffered and returns all remaining pictures.
    pub fn flush(&mut self) -> Result<Vec<Frame>> {
        self.work_off_backlog(usize::MAX)?;
        let rest = std::mem::take(&mut self.buffer);
        for nal in h264::nal_units(&rest) {
            self.nal(nal)?;
        }
        self.finish_picture(true)?;
        self.drain()?;
        // A lone field at the very end is half a frame; like ffmpeg, leave it out.
        self.pair = None;
        self.release(0, u64::MAX);
        Ok(std::mem::take(&mut self.ready))
    }

    /// Moves waiting pictures to the ready list, lowest first, until at most
    /// `keep` are left; pictures of sequences before `sequence` always go.
    fn release(&mut self, keep: usize, sequence: u64) {
        loop {
            let Some(next) = (0..self.output.len()).min_by_key(|&i| self.output[i].0) else { return };
            if self.output.len() <= keep && self.output[next].0 .0 >= sequence {
                return;
            }
            self.ready.push(self.output.remove(next).1);
        }
    }

    /// Handles one NAL unit; a damaged one is skipped and counted.
    fn nal(&mut self, nal: &[u8]) -> Result<()> {
        match self.nal_strict(nal) {
            Err(Error::Invalid(_) | Error::Truncated) => {
                self.dropped += 1;
                Ok(())
            }
            other => other,
        }
    }

    fn nal_strict(&mut self, nal: &[u8]) -> Result<()> {
        match nal[0] & 0x1f {
            h264::NAL_SPS => {
                self.finish_picture(false)?;
                let sps = Sps::parse(&nal[1..])?;
                let id = sps.id as usize;
                self.sps[id] = Some(sps);
            }
            h264::NAL_PPS => {
                self.finish_picture(false)?;
                // A picture parameter set is a few hundred bytes at most, and
                // one with scaling lists is kept whole.
                if nal.len() > MAX_PPS_BYTES {
                    return Err(Error::Invalid("picture parameter set too large"));
                }
                let pps = Pps::parse(&nal[1..])?;
                let id = pps.id as usize;
                self.pps[id] = Some(pps);
            }
            h264::NAL_SLICE | h264::NAL_IDR => {
                let header = SliceHeader::parse(nal, |id| self.params(id))?;
                if self.pending.last().is_some_and(|(prev, _)| header.starts_new_picture(prev)) {
                    self.finish_picture(false)?;
                }
                let total: usize = self.pending.iter().map(|(_, n)| n.len()).sum();
                if total + nal.len() > MAX_PICTURE_BYTES {
                    return Err(Error::Invalid("picture too large"));
                }
                self.pending.push((header, nal.to_vec()));
            }
            h264::NAL_SEI => {
                if let Some(count) = h264::recovery_point(&nal[1..]) {
                    self.recovery_sei = Some(count);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn params(&self, pps_id: u8) -> Option<(&Sps, &Pps)> {
        let pps = self.pps[pps_id as usize].as_ref()?;
        let sps = self.sps[pps.sps_id as usize].as_ref()?;
        Some((sps, pps))
    }

    /// A surface nobody else holds, reusing an idle one when possible.
    fn acquire_surface(&mut self, layout: Nv12Layout, dmv_size: u64) -> Result<Rc<Surface>> {
        self.pool.retain(|s| s.layout == layout);
        if let Some(s) = self.pool.iter().find(|s| Rc::strong_count(s) == 1) {
            return Ok(s.clone());
        }
        let s = Rc::new(Surface {
            layout,
            picture: self.dev.create_bo(layout.size())?,
            dmv: self.dev.create_bo(dmv_size)?,
        });
        self.pool.push(s.clone());
        Ok(s)
    }

    /// A picture ID that no motion vector buffer still in use can mention.
    fn fresh_id(&mut self) -> u16 {
        loop {
            let id = self.next_id;
            // 0xffff marks an unused frame store.
            self.next_id = if id >= 0xfffe { 0 } else { id + 1 };
            let taken =
                self.dpb.refs().iter().flat_map(|r| &r.data).any(|d| d.id == id || d.referenced_ids.contains(&id));
            if !taken {
                return id;
            }
        }
    }

    /// Reads a finished frame back and queues it for output. `lone_field`
    /// names the only field decoded, if the frame's other field never came:
    /// its lines are then filled from the decoded one, so that no stale
    /// memory is shown.
    fn emit(
        &mut self,
        surface: &Rc<Surface>,
        crop: [u32; 4],
        display: (u32, u32),
        key: (u64, i32),
        lone_field: Option<Structure>,
    ) -> Result<()> {
        if std::mem::take(&mut self.recovering_frame) {
            self.output_from = Some(key);
        }
        // After joining a stream midway, nothing ahead of the recovery point
        // in output order is shown: it could not be decoded correctly.
        if self.output_from.is_none_or(|from| key < from) {
            return Ok(());
        }
        let this = Deferred { surface: surface.clone(), crop, display, key, lone_field };
        if !self.pipelined {
            return self.read_back(this);
        }
        // The picture was only just handed to the GPU. Reading it now would
        // mean waiting for it; instead the picture before it is read, which
        // has had the time, and this one when the next has been handed over.
        match self.deferred.replace(this) {
            Some(previous) => self.read_back(previous),
            None => Ok(()),
        }
    }

    /// Reads the picture that is still waiting to be read, if any.
    fn drain(&mut self) -> Result<()> {
        match self.deferred.take() {
            Some(previous) => self.read_back(previous),
            None => Ok(()),
        }
    }

    /// Reads a decoded picture back and queues it for output.
    fn read_back(&mut self, picture: Deferred) -> Result<()> {
        let Deferred { surface, crop, display, key, lone_field } = picture;
        let surface = &*surface;
        // Into a buffer the caller gave back, if there is one: a fresh one
        // of this size costs a page fault for every page.
        let mut nv12 = self.spare.pop().unwrap_or_default();
        let map = surface.picture.map()?;
        // Straight from the surface into the frame where the cropping
        // allows, else by way of working memory.
        let done = match surface.layout.detile_direct(surface.picture.size(), |band, out| map.scatter(band, out), crop, &mut nv12)? {
            Some(done) => done,
            None => {
                nv12.clear();
                let read = |at: usize, into: &mut [u8]| map.read(at, into);
                surface.layout.detile(surface.picture.size(), read, crop, 1, &mut self.detile, &mut nv12)?
            }
        };
        if !done {
            return Err(Error::Invalid("bad cropping"));
        }
        drop(map);
        if self.pipelined {
            // (Without waiting for each batch, this is where a batch that
            // had to be stopped is noticed.)
            self.ctx.check()?;
        }
        if let Some(field) = lone_field {
            let (w, h) = (display.0 as usize, display.1 as usize);
            let have_top = field == Structure::Top;
            let fill = |plane: &mut [u8], rows: usize| {
                for y in (0..rows).filter(|y| (y % 2 == 1) == have_top) {
                    // Copy the neighbouring line of the decoded field.
                    let from = if have_top { y - 1 } else { (y + 1).min(rows.saturating_sub(2) | 1) };
                    if from < rows {
                        plane.copy_within(from * w..from * w + w, y * w);
                    }
                }
            };
            let (luma, chroma) = nv12.split_at_mut(w * h);
            fill(luma, h);
            fill(chroma, h / 2);
        }
        self.output.push((key, Frame { width: display.0, height: display.1, bit_depth: 8, nv12 }));
        self.release(self.reorder_depth, key.0);
        Ok(())
    }

    /// Outputs a frame whose second field never came.
    fn flush_pair(&mut self) -> Result<()> {
        match self.pair.take() {
            Some(p) => self.emit(&p.surface, p.crop, p.display, p.key, Some(p.field)),
            None => Ok(()),
        }
    }

    /// Decodes the collected slices as one picture. `end_of_stream` is false
    /// when another NAL unit follows.
    /// Decodes the collected slices as one picture. A picture the stream does
    /// not let us decode (damaged, or missing its references) is dropped and
    /// counted; only failures of the device or unsupported features are errors.
    fn finish_picture(&mut self, end_of_stream: bool) -> Result<()> {
        match self.decode_picture(end_of_stream) {
            Err(Error::Invalid(_) | Error::Truncated) => {
                self.dropped += 1;
                Ok(())
            }
            other => other,
        }
    }

    fn decode_picture(&mut self, end_of_stream: bool) -> Result<()> {
        let mut pending = std::mem::take(&mut self.pending);
        // Zero bytes after the last slice belong to the next start code.
        // (At the end of the stream ffmpeg keeps them, so we do too.)
        if let Some((_, nal)) = pending.last_mut().filter(|_| !end_of_stream) {
            nal.truncate(nal.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1));
        }
        let Some((first, _)) = pending.first() else { return Ok(()) };
        let (sps, pps) = self.params(first.pps_id).ok_or(Error::Invalid("missing parameter set"))?;
        let (sps, pps) = (sps.clone(), pps.clone());

        self.reorder_depth = sps.reorder_depth();
        let layout = Nv12Layout::new(sps.width_mbs * 16, sps.height_mbs() * 16);
        // 64 bytes per macroblock. The hardware lays rows out in pairs, so an
        // odd number of rows still needs room for the missing partner row.
        let dmv_size = (sps.width_mbs * sps.height_mbs().next_multiple_of(2) * 64) as u64;

        // A stream joined midway starts at its first intra picture, or at a
        // recovery point: a picture from which the stream promises correct
        // output after a stated number of frames (used with intra refresh).
        let recovery_sei = self.recovery_sei.take();
        let max_frame_num = 1u32 << sps.log2_max_frame_num;
        let mut recovers_here = first.idr;
        if !self.dpb.started() && !first.idr {
            let all_intra = pending.iter().all(|(h, _)| h.slice_type == h264::SliceType::I);
            let count = match (all_intra, recovery_sei) {
                (true, _) => 0,
                (false, Some(count)) => count,
                (false, None) => return Err(Error::Invalid("picture before the first random access point")),
            };
            self.dpb.start_at_intra(first);
            self.sequence += 1;
            if !all_intra {
                // Its predictions need some reference; any picture will do
                // until the refresh has replaced everything.
                let stand_in = Stored { surface: self.acquire_surface(layout, dmv_size)?, id: self.fresh_id(), referenced_ids: Vec::new() };
                // It is never decoded into but can be predicted from, and so
                // reach the output: it must not show what a recycled buffer held.
                {
                    let blank = vec![0u8; 1 << 20];
                    let mut map = stand_in.surface.picture.map()?;
                    let size = stand_in.surface.picture.size() as usize;
                    for at in (0..size).step_by(blank.len()) {
                        map.write(at, &blank[..blank.len().min(size - at)])?;
                    }
                }
                self.dpb.insert_stand_in((first.frame_num + max_frame_num - 1) % max_frame_num, stand_in);
            }
            self.awaiting_frame_num = Some((first.frame_num + count) % max_frame_num);
        }
        if self.awaiting_frame_num == Some(first.frame_num) {
            self.awaiting_frame_num = None;
            recovers_here = true;
        }
        // Every surface the hardware is about to be pointed at must have the
        // geometry it is told: the size can change only at an IDR picture,
        // and never between the two fields of a frame.
        if self.pair.as_ref().is_some_and(|p| p.surface.layout != layout) {
            self.flush_pair()?;
        }
        let stale = |stored: &Stored| stored.surface.layout != layout || stored.surface.dmv.size() < dmv_size;
        if !first.idr && self.dpb.refs().iter().filter_map(|r| r.data.as_ref()).any(stale) {
            return Err(Error::Invalid("picture size changed without an IDR picture"));
        }
        let current = self.dpb.begin_picture(&sps, first)?;
        if first.idr && !current.second_field {
            self.awaiting_frame_num = None;
        }
        if !current.second_field {
            self.flush_pair()?;
            if first.idr {
                self.sequence += 1;
            }
            if first.idr {
                self.output_from = Some((self.sequence, i32::MIN));
            } else if recovers_here {
                // Its output position is known once the whole frame is in.
                self.recovering_frame = true;
            }
        }

        let (target, id) = match (&self.pair, current.second_field) {
            (Some(p), true) if p.surface.layout == layout => (p.surface.clone(), p.id),
            (Some(_), true) => return Err(Error::Invalid("second field of another size than the first")),
            (None, true) => return Err(Error::Invalid("second field without a first")),
            (_, false) => (self.acquire_surface(layout, dmv_size)?, self.fresh_id()),
        };
        let dmv_unused = self.dev.create_bo(dmv_size)?;
        let deblock_rows =
            if sps.frame_mbs_only { None } else { Some(self.dev.create_bo(sps.width_mbs as u64 * 256)?) };

        // Frame stores, and for each DPB entry the store it landed in.
        let order = self.dpb.store_order(first, &sps);
        let dpb_refs = self.dpb.refs();
        let refs: Vec<Reference> = order
            .iter()
            .filter_map(|&i| {
                let r = &dpb_refs[i];
                let stored = r.data.as_ref()?;
                Some(Reference {
                    surface: &stored.surface.picture,
                    dmv: &stored.surface.dmv,
                    poc: {
                        // Counts of the fields held for reference; while the second
                        // field of this very frame is decoded, its count shows too.
                        let mut fields = r.short | r.long;
                        let mut poc = r.poc;
                        if current.second_field && stored.id == id && first.nal_ref_idc != 0 {
                            fields |= current.structure.mask();
                            poc[(current.structure == Structure::Bottom) as usize] = current.order();
                        }
                        [if fields & 1 != 0 { poc[0] } else { 0 }, if fields & 2 != 0 { poc[1] } else { 0 }]
                    },
                    id: stored.id,
                })
            })
            .collect();
        // Lists may name non-existing frames, which have no store; a conforming
        // stream never predicts from them, so any valid store will do.
        let entry = |p: RefPic| {
            let store = order.iter().position(|&i| i == p.index).unwrap_or(0) as u8;
            let long_term = dpb_refs[p.index].long & p.structure.mask() != 0;
            avc::ref_entry(store, p.structure, long_term)
        };

        let mut data = Vec::new();
        let mut slices = Vec::new();
        for (header, nal) in &pending {
            let lists = self.dpb.ref_lists(&sps, header, &current)?;
            slices.push(Slice {
                header,
                offset: data.len() as u32,
                len: nal.len() as u32,
                ref_lists: lists.map(|l| l.into_iter().map(entry).collect()),
            });
            data.extend_from_slice(nal);
        }
        let bitstream = self.dev.create_bo(data.len() as u64)?;
        bitstream.map()?.write(0, &data)?;

        let bufs = PictureBuffers {
            dest: &target.picture,
            bitstream: &bitstream,
            // Non-reference pictures never serve as co-located pictures.
            dmv_current: if first.nal_ref_idc == 0 { &dmv_unused } else { &target.dmv },
            dmv_unused: &dmv_unused,
            deblock_rows: deblock_rows.as_ref(),
        };
        let mut batch = Batch::new();
        mfx::force_wakeup(&mut batch);
        mfx::flush(&mut batch, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
        // As iHD passes them on: a top field gives its count twice.
        let poc = match current.structure {
            Structure::Top => [current.poc[0]; 2],
            _ => current.poc,
        };
        avc::build_picture(&mut batch, &sps, &pps, poc, &refs, &slices, &bufs, &layout)?;
        mfx::flush(&mut batch, 0);
        mfx::flush(&mut batch, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
        if let Some(trace) = &mut self.trace {
            trace.push(Trace { words: batch.words().to_vec(), buffers: batch.buffers() });
        }
        if self.pipelined {
            batch.submit(&self.dev, &self.ctx)?;
        } else {
            batch.run(&self.dev, &self.ctx, TIMEOUT_NS)?;
        }

        let referenced_ids = refs.iter().map(|r| r.id).collect();
        drop(refs);
        let stored = Stored { surface: target.clone(), id, referenced_ids };
        let reset = self.dpb.end_picture(&sps, first, &current, stored)?;

        let first_key = self.pair.take().map(|p| p.key);
        let key = match first_key {
            Some((sequence, poc)) if current.second_field => (sequence, poc.min(current.order())),
            _ => (self.sequence, current.order()),
        };
        if current.structure != Structure::Frame && !current.second_field {
            self.pair = Some(Pair {
                surface: target,
                id,
                key,
                crop: sps.crop,
                display: sps.display_size(),
                field: current.structure,
            });
        } else {
            self.emit(&target, sps.crop, sps.display_size(), key, None)?;
        }
        if reset {
            self.sequence += 1;
        }
        Ok(())
    }
}

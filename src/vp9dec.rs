//! VP9 frames in, NV12 (Profile 0, 8-bit) or P010 (Profile 2, 10-bit) frames out.
//!
//! The hardware decodes a frame from its compressed header on, and keeps
//! the probability tables up to date as the frames ask for; what is done
//! here is everything the uncompressed header implies: which pictures are
//! references, which tables a frame starts from, the loop filter levels
//! and quantiser steps of its segments.

use crate::batch::Batch;
use crate::decoder::Frame;
use crate::drm::{Bo, Context, Device};
use crate::error::{Error, Result};
use crate::hcp::{self, PipeBuffers, Vp9Pic, Vp9Reference, Vp9Segment};
use crate::surface::{Detile, Nv12Layout};
use crate::vp9::tables::{AC_Q, AC_Q_10, DC_Q, DC_Q_10, MODE_PROBS, MODE_PROBS_LEN, PROB_DEFAULT, PROB_INTRA, PROB_SIZE, SEGMENT_PROBS};
use crate::vp9::{
    self, parse_frame_header, FrameHeader, FEATURE_FILTER, FEATURE_QUANTISER, FEATURE_REFERENCE, FEATURE_SKIP, REFS, REF_SLOTS,
    SEGMENTS,
};
use std::rc::Rc;

const TIMEOUT_NS: i64 = 5_000_000_000;
/// Frame contexts: sets of probability tables a stream switches between.
const CONTEXTS: usize = 4;
const MAX_DIMENSION: u32 = 8192;

/// A decoded frame, kept while it is a reference or waits to be read.
struct Picture {
    surface: Bo,
    layout: Nv12Layout,
    width: u32,
    height: u32,
    bit_depth: u8,
}

/// A frame decoded by [`Vp9Decoder::decode_stateless`], to pass back as a
/// reference for later frames and to read.
#[derive(Clone)]
pub struct Decoded(Rc<Picture>);

impl Decoded {
    pub fn size(&self) -> (u32, u32) {
        (self.0.width, self.0.height)
    }

    pub fn bit_depth(&self) -> u8 {
        self.0.bit_depth
    }

    /// The buffer and its layout, if nothing else refers to the picture.
    pub fn into_surface(self) -> Option<Bo> {
        Rc::try_unwrap(self.0).ok().map(|p| p.surface)
    }

    pub fn surface(&self) -> (&Bo, &Nv12Layout) {
        (&self.0.surface, &self.0.layout)
    }
}

/// Everything about a frame that the hardware is told, for
/// [`Vp9Decoder::decode_stateless`]: what the uncompressed header says, and
/// what follows from it and from the frames before for each segment.
#[derive(Clone, Debug)]
pub struct Vp9Params {
    pub profile: u8,
    pub bit_depth: u8,
    pub width: u32,
    pub height: u32,
    pub key_frame: bool,
    pub intra_only: bool,
    pub show_frame: bool,
    pub error_resilient_mode: bool,
    pub reset_frame_context: u8,
    pub frame_context_idx: u8,
    pub refresh_frame_context: bool,
    pub frame_parallel_decoding_mode: bool,
    pub allow_high_precision_mv: bool,
    /// 0 regular, 1 smooth, 2 sharp, 3 bilinear, 4 chosen per block.
    pub interpolation_filter: u8,
    pub ref_frame_sign_bias: [bool; REFS],
    pub filter_level: u8,
    pub sharpness: u8,
    pub lossless: bool,
    pub segmentation_enabled: bool,
    pub segmentation_update_map: bool,
    pub segmentation_temporal_update: bool,
    pub tree_probs: [u8; 7],
    pub pred_probs: [u8; 3],
    pub tile_cols_log2: u8,
    pub tile_rows_log2: u8,
    pub uncompressed_size: usize,
    pub compressed_size: usize,
    pub segments: [Vp9Segment; SEGMENTS],
}

impl Vp9Params {
    fn intra(&self) -> bool {
        self.key_frame || self.intra_only
    }
}

/// One frame context: the tables are in a buffer the hardware reads and
/// rewrites; this is what is known about its contents.
struct ProbContext {
    buffer: Bo,
    /// The buffer is to be given the default tables before its next use.
    reset: bool,
    /// The part that intra frames need different (and fixed) currently
    /// holds their version; `inter` is what was there, to put back.
    intra: bool,
    inter: Box<[u8; MODE_PROBS_LEN]>,
}

/// Working buffers that depend on the frame size and bit depth.
struct Scratch {
    key: (u32, u32, bool),
    deblock: [Bo; 3],
    metadata: [Bo; 3],
    decoder: [Bo; 2],
    segment_ids: Bo,
}

/// What a frame leaves behind for the next one's header fields.
#[derive(Clone, Copy, Default)]
struct Last {
    width: u32,
    height: u32,
    intra: bool,
    inter_frame: bool,
    shown: bool,
}

pub struct Vp9Decoder {
    dev: Device,
    ctx: Context,
    slots: [Option<Rc<Picture>>; REF_SLOTS],
    contexts: Vec<ProbContext>,
    scratch: Option<Scratch>,
    /// Motion vectors of the frame decoded last, with the frame's size in superblocks.
    motion: Option<(Bo, (u32, u32))>,
    last: Last,
    /// Loop filter deltas by reference and by mode, and segment features:
    /// both persist from frame to frame until changed or reset.
    ref_deltas: [i8; 4],
    mode_deltas: [i8; 2],
    features_absolute: bool,
    features: [[Option<i16>; 4]; SEGMENTS],
    dropped: usize,
    output: Vec<Frame>,
    detile: Detile,
    spare: Vec<Vec<u8>>,
    pipelined: bool,
    deferred: Option<Rc<Picture>>,
}

impl Vp9Decoder {
    pub fn new(dev: Device) -> Result<Self> {
        let ctx = dev.create_context()?;
        Self::with_context(dev, ctx)
    }

    /// Like [`Vp9Decoder::new`], submitting onto a caller-owned `ctx`.
    pub fn with_context(dev: Device, ctx: Context) -> Result<Self> {
        let mut contexts = Vec::new();
        for _ in 0..CONTEXTS {
            contexts.push(ProbContext {
                buffer: dev.create_bo(4096)?,
                reset: true,
                intra: false,
                inter: Box::new([0; MODE_PROBS_LEN]),
            });
        }
        Ok(Self {
            dev,
            ctx,
            slots: Default::default(),
            contexts,
            scratch: None,
            motion: None,
            last: Last::default(),
            ref_deltas: [1, 0, -1, -1],
            mode_deltas: [0; 2],
            features_absolute: false,
            features: [[None; 4]; SEGMENTS],
            dropped: 0,
            output: Vec::new(),
            detile: Detile::default(),
            spare: Vec::new(),
            pipelined: false,
            deferred: None,
        })
    }

    /// Decodes a whole IVF file.
    pub fn decode(&mut self, file: &[u8]) -> Result<Vec<Frame>> {
        let mut out = Vec::new();
        for chunk in crate::av1::chunks(file)? {
            out.extend(self.push(chunk)?);
        }
        out.extend(self.flush()?);
        Ok(out)
    }

    /// Decodes one frame of the container (which may pack several VP9
    /// frames) and returns the pictures that are ready. A frame that is
    /// damaged or cannot be decoded is skipped and counted.
    pub fn push(&mut self, chunk: &[u8]) -> Result<Vec<Frame>> {
        for frame in vp9::frames(chunk)? {
            match self.frame(frame) {
                Ok(()) => {}
                Err(Error::Invalid(_) | Error::Truncated) => self.dropped += 1,
                Err(e) => return Err(e),
            }
        }
        Ok(std::mem::take(&mut self.output))
    }

    /// The frames still to come when the input has ended (when pipelined,
    /// the last one).
    pub fn flush(&mut self) -> Result<Vec<Frame>> {
        if let Some(previous) = self.deferred.take() {
            self.read_back(&previous)?;
        }
        Ok(std::mem::take(&mut self.output))
    }

    /// After an error from [`Vp9Decoder::push`]: the pictures that were
    /// decoded and were only waiting to be read back or collected.
    pub fn salvage(&mut self) -> Vec<Frame> {
        if let Some(previous) = self.deferred.take() {
            let _ = self.read_back(&previous);
        }
        std::mem::take(&mut self.output)
    }

    /// Lets the GPU decode a picture while the CPU reads the one before it
    /// back (see [`crate::decoder::Decoder::set_pipelined`]).
    pub fn set_pipelined(&mut self, on: bool) {
        self.pipelined = on;
    }

    /// Takes back a frame the caller is done with, to reuse its memory.
    pub fn recycle(&mut self, frame: Frame) {
        if self.spare.len() < 8 {
            self.spare.push(frame.nv12);
        }
    }

    pub fn dropped(&self) -> usize {
        self.dropped
    }

    fn frame(&mut self, data: &[u8]) -> Result<()> {
        // (A lone zero byte stands for a frame the encoder dropped.)
        if data == [0] {
            return Ok(());
        }
        let sizes = std::array::from_fn(|i| self.slots[i].as_ref().map(|p| (p.width, p.height)));
        let h = parse_frame_header(data, &sizes)?;
        if let Some(slot) = h.show_existing_frame {
            let picture = self.slots[slot as usize].clone().ok_or(Error::Invalid("VP9 shows an empty reference slot"))?;
            // (Nothing else changes: the next frame still relates to the
            // frame decoded last, shown or not.)
            return self.show(&picture);
        }
        self.decode_frame(&h, data)
    }

    fn show(&mut self, picture: &Rc<Picture>) -> Result<()> {
        if !self.pipelined {
            return self.read_back(picture);
        }
        match self.deferred.replace(picture.clone()) {
            Some(previous) => self.read_back(&previous),
            None => Ok(()),
        }
    }

    fn read_back(&mut self, p: &Picture) -> Result<()> {
        let sample = if p.bit_depth > 8 { 2 } else { 1 };
        let crop = [0, p.layout.width - p.width * sample, 0, p.layout.height - p.height];
        let mut nv12 = self.spare.pop().unwrap_or_default();
        let map = p.surface.map()?;
        let done = match p.layout.detile_direct(p.surface.size(), |band, out| map.scatter(band, out), crop, &mut nv12)? {
            Some(done) => done,
            None => {
                nv12.clear();
                let read = |at: usize, into: &mut [u8]| map.read(at, into);
                p.layout.detile(p.surface.size(), read, crop, sample, &mut self.detile, &mut nv12)?
            }
        };
        if !done {
            return Err(Error::Invalid("bad frame size"));
        }
        drop(map);
        if self.pipelined {
            self.ctx.check()?;
        }
        self.output.push(Frame { width: p.width, height: p.height, bit_depth: p.bit_depth, nv12 });
        Ok(())
    }

    fn scratch(&mut self, sb_cols: u32, sb_rows: u32, ten_bit: bool) -> Result<()> {
        let key = (sb_cols, sb_rows, ten_bit);
        if self.scratch.as_ref().is_some_and(|s| s.key == key) {
            return Ok(());
        }
        // Sizes in cache lines per superblock column or row, as iHD has them
        // (MhwVdboxHcpInterfaceG12::GetVp9BufferSize).
        let lines = |count: u32, per: u32| self.dev.create_bo((count * per * 64) as u64);
        let (dblk_row, dblk_col) = if ten_bit { (36, 34) } else { (18, 17) };
        let segment_ids = self.dev.create_bo((sb_cols * sb_rows * 64) as u64)?;
        segment_ids.map()?.write(0, &vec![0; (sb_cols * sb_rows * 64) as usize])?;
        self.scratch = Some(Scratch {
            key,
            deblock: [lines(sb_cols, dblk_row)?, lines(sb_cols, dblk_row)?, lines(sb_rows, dblk_col)?],
            metadata: [lines(sb_cols, 5)?, lines(sb_cols, 5)?, lines(sb_rows, 5)?],
            decoder: [lines(sb_cols, 1)?, lines(sb_cols, 1)?],
            segment_ids,
        });
        Ok(())
    }

    /// Brings the tables of frame context `index` into the state a frame
    /// needs them in.
    fn prepare_probabilities(&mut self, index: usize, h: &Vp9Params) -> Result<()> {
        let context = &mut self.contexts[index];
        if context.reset {
            context.buffer.map()?.write(0, &PROB_DEFAULT[..])?;
            context.inter.copy_from_slice(&PROB_DEFAULT[MODE_PROBS..MODE_PROBS + MODE_PROBS_LEN]);
            context.reset = false;
            context.intra = false;
        }
        if h.intra() && !context.intra {
            // The mode probabilities of this context stay as they are
            // through an intra frame, which uses fixed ones: set them aside.
            context.buffer.map()?.read(MODE_PROBS, &mut context.inter[..])?;
            context.buffer.map()?.write(MODE_PROBS, &PROB_INTRA[..])?;
            context.intra = true;
        } else if !h.intra() && context.intra {
            context.buffer.map()?.write(MODE_PROBS, &context.inter[..])?;
            context.intra = false;
        }
        if h.segmentation_enabled && h.segmentation_update_map {
            let mut probs = [0u8; 10];
            probs[..7].copy_from_slice(&h.tree_probs);
            probs[7..].copy_from_slice(&h.pred_probs);
            context.buffer.map()?.write(SEGMENT_PROBS, &probs)?;
        }
        Ok(())
    }

    fn decode_frame(&mut self, h: &FrameHeader, data: &[u8]) -> Result<()> {
        let intra = h.intra();
        let mut refs: Vec<Decoded> = Vec::new();
        if !intra {
            for i in 0..REFS {
                let r = self.slots[h.ref_frame_idx[i] as usize].clone().ok_or(Error::Invalid("VP9 inter frame refers to an empty slot"))?;
                refs.push(Decoded(r));
            }
        }
        let bit_depth = if intra { h.bit_depth } else { refs[0].bit_depth() };
        let supported = (h.profile == 0 && bit_depth == 8) || (h.profile == 2 && bit_depth == 10);
        if !supported || h.subsampling != (true, true) {
            return Err(Error::Unsupported("VP9 other than profile 0 (8-bit 4:2:0) or profile 2 (10-bit 4:2:0)"));
        }

        // Loop filter deltas and segment features persist from frame to
        // frame; frames that do not build on earlier ones start them over.
        if intra || h.error_resilient_mode {
            self.ref_deltas = [1, 0, -1, -1];
            self.mode_deltas = [0; 2];
            self.features_absolute = false;
            self.features = [[None; 4]; SEGMENTS];
        }
        for (delta, update) in self.ref_deltas.iter_mut().zip(h.loop_filter.ref_delta_updates) {
            *delta = update.unwrap_or(*delta);
        }
        for (delta, update) in self.mode_deltas.iter_mut().zip(h.loop_filter.mode_delta_updates) {
            *delta = update.unwrap_or(*delta);
        }
        if let Some((absolute, features)) = h.segmentation.update_data {
            self.features_absolute = absolute;
            self.features = features;
        }

        let params = Vp9Params {
            profile: h.profile,
            bit_depth,
            width: h.width,
            height: h.height,
            key_frame: h.key_frame,
            intra_only: h.intra_only,
            show_frame: h.show_frame,
            error_resilient_mode: h.error_resilient_mode,
            reset_frame_context: h.reset_frame_context,
            frame_context_idx: h.frame_context_idx,
            refresh_frame_context: h.refresh_frame_context,
            frame_parallel_decoding_mode: h.frame_parallel_decoding_mode,
            allow_high_precision_mv: h.allow_high_precision_mv,
            interpolation_filter: h.interpolation_filter,
            ref_frame_sign_bias: h.ref_frame_sign_bias,
            filter_level: h.loop_filter.level,
            sharpness: h.loop_filter.sharpness,
            lossless: h.lossless(),
            segmentation_enabled: h.segmentation.enabled,
            segmentation_update_map: h.segmentation.update_map,
            segmentation_temporal_update: h.segmentation.temporal_update,
            tree_probs: h.segmentation.tree_probs,
            pred_probs: h.segmentation.pred_probs,
            tile_cols_log2: h.tile_cols_log2,
            tile_rows_log2: h.tile_rows_log2,
            uncompressed_size: h.uncompressed_size,
            compressed_size: h.compressed_size,
            segments: std::array::from_fn(|id| self.segment(h, id, bit_depth)),
        };
        let references = match refs.as_slice() {
            [last, golden, alternate] => Some([last, golden, alternate]),
            _ => None,
        };
        let picture = self.decode_stateless(&params, data, references, None)?.0;
        for (i, slot) in self.slots.iter_mut().enumerate() {
            if h.refresh_frame_flags >> i & 1 == 1 {
                *slot = Some(picture.clone());
            }
        }
        if h.show_frame {
            self.show(&picture)?;
        }
        Ok(())
    }

    /// Reads a picture from [`Vp9Decoder::decode_stateless`] back.
    pub fn read(&mut self, picture: &Decoded) -> Result<Frame> {
        self.read_back(&picture.0)?;
        self.output.pop().ok_or(Error::Invalid("no picture"))
    }

    /// Decodes one frame from `data` (the whole frame, uncompressed header
    /// included) as `p` describes it, predicting from `references` (last,
    /// golden, alternate; none for intra frames), into `reuse` if that is
    /// given and large enough. The frames must come in decoding order: the
    /// probability tables, the segment map and the motion vectors that a
    /// frame inherits are kept here. Every value in `p` is checked: it may
    /// come from an application rather than from a parsed header.
    pub fn decode_stateless(&mut self, p: &Vp9Params, data: &[u8], references: Option<[&Decoded; REFS]>, reuse: Option<Bo>) -> Result<Decoded> {
        let supported = (p.profile == 0 && p.bit_depth == 8) || (p.profile == 2 && p.bit_depth == 10);
        if !supported {
            return Err(Error::Unsupported("VP9 other than profile 0 (8-bit 4:2:0) or profile 2 (10-bit 4:2:0)"));
        }
        let ten_bit = p.bit_depth > 8;
        if p.width == 0 || p.height == 0 || p.width > MAX_DIMENSION || p.height > MAX_DIMENSION {
            return Err(Error::Unsupported("VP9 frames larger than 8192x8192"));
        }
        if p.uncompressed_size == 0 || p.compressed_size == 0 || p.uncompressed_size + p.compressed_size > data.len() || p.uncompressed_size > 255 {
            return Err(Error::Invalid("VP9 header sizes"));
        }
        if data.len() > 64 << 20 {
            return Err(Error::Invalid("VP9 frame too large"));
        }
        if p.interpolation_filter > vp9::FILTER_SWITCHABLE || p.frame_context_idx as usize >= CONTEXTS || p.reset_frame_context > 3 {
            return Err(Error::Invalid("VP9 frame parameters"));
        }
        if p.filter_level > 63 || p.sharpness > 7 || p.key_frame && p.intra_only {
            return Err(Error::Invalid("VP9 frame parameters"));
        }
        let intra = p.intra();
        let (width, height) = (p.width.next_multiple_of(8), p.height.next_multiple_of(8));
        let (sb_cols, sb_rows) = (width.div_ceil(64), height.div_ceil(64));
        // Tiles are at least 4 and at most 64 superblocks wide.
        let (mut min_log2, mut max_log2) = (0, 1);
        while (64u32 << min_log2) < sb_cols {
            min_log2 += 1;
        }
        while (sb_cols >> max_log2) >= 4 {
            max_log2 += 1;
        }
        if (p.tile_cols_log2 as u32) < min_log2 || p.tile_cols_log2 as u32 > (max_log2 - 1).max(min_log2) || p.tile_rows_log2 > 2 {
            return Err(Error::Invalid("VP9 tile layout"));
        }
        for segment in &p.segments {
            let levels_fit = segment.filter_levels.iter().flatten().all(|&level| level <= 63);
            if !levels_fit || segment.reference.is_some_and(|r| r > 3) {
                return Err(Error::Invalid("VP9 segment parameters"));
            }
        }

        // The references, each no more than twice as large and no less
        // than a sixteenth of the frame, each way.
        let refs: Vec<Rc<Picture>> = match (intra, references) {
            (true, _) => Vec::new(),
            (false, Some(references)) => references.iter().map(|r| r.0.clone()).collect(),
            (false, None) => return Err(Error::Invalid("VP9 inter frame without references")),
        };
        for r in &refs {
            let fits = 2 * p.width >= r.width && 2 * p.height >= r.height && p.width <= 16 * r.width && p.height <= 16 * r.height;
            if !fits {
                return Err(Error::Invalid("VP9 reference of a size that cannot be scaled"));
            }
            if r.bit_depth != p.bit_depth {
                return Err(Error::Invalid("VP9 reference bit depth mismatch"));
            }
        }

        // Frames that do not build on earlier ones start the probability
        // tables over: all of them, or the one the frame names.
        if intra || p.error_resilient_mode {
            if p.key_frame || p.error_resilient_mode || p.reset_frame_context == 3 {
                for context in &mut self.contexts {
                    context.reset = true;
                }
            } else if p.reset_frame_context == 2 {
                self.contexts[p.frame_context_idx as usize].reset = true;
            }
        }
        let context = if intra || p.error_resilient_mode { 0 } else { p.frame_context_idx as usize };

        // Buffers.
        let sample = if ten_bit { 2 } else { 1 };
        let layout = Nv12Layout::new(width * sample, height);
        let surface = match reuse {
            Some(buffer) if buffer.size() >= layout.size() => buffer,
            _ => self.dev.create_bo(layout.size())?,
        };
        let motion = self.dev.create_bo((sb_cols * sb_rows * 9 * 64) as u64)?;
        self.scratch(sb_cols, sb_rows, ten_bit)?;
        if intra || p.error_resilient_mode {
            // The segment map starts over as well: all blocks in segment 0.
            let scratch = self.scratch.as_ref().expect("just created");
            scratch.segment_ids.map()?.write(0, &vec![0; (sb_cols * sb_rows * 64) as usize])?;
        }
        self.prepare_probabilities(context, p)?;
        let bitstream = self.dev.create_bo(data.len().next_multiple_of(4096) as u64)?;
        bitstream.map()?.write(0, data)?;

        // Motion vectors of the frame before: usable if that one was an
        // inter frame of the same size that was shown.
        let last = self.last;
        let same_size = last.width == p.width && last.height == p.height;
        let motion_before = match &self.motion {
            Some((buffer, size)) if !p.error_resilient_mode && !intra && same_size && !last.intra && last.shown && *size == (sb_cols, sb_rows) => {
                Some(buffer)
            }
            _ => None,
        };

        let scratch = self.scratch.as_ref().expect("just created");
        let mut batch = Batch::new();
        hcp::force_wakeup(&mut batch);
        hcp::vd_control_initialize(&mut batch);
        hcp::pipe_mode_select_vp9(&mut batch);
        hcp::surface_state(&mut batch, hcp::SURFACE_DECODED, layout.pitch, layout.aligned_height, ten_bit);
        for (r, id) in refs.iter().zip([hcp::SURFACE_LAST, hcp::SURFACE_GOLDEN, hcp::SURFACE_ALTERNATE]) {
            hcp::surface_state(&mut batch, id, r.layout.pitch, r.layout.aligned_height, r.bit_depth > 8);
        }
        let reference_buffers = match refs.as_slice() {
            [last, golden, alternate] => [&last.surface, &golden.surface, &alternate.surface],
            _ => [&surface; 3],
        };
        hcp::pipe_buf_addr(
            &mut batch,
            &PipeBuffers {
                decoded: &surface,
                deblock: [&scratch.deblock[0], &scratch.deblock[1], &scratch.deblock[2]],
                metadata: [&scratch.metadata[0], &scratch.metadata[1], &scratch.metadata[2]],
                decoder: [&scratch.decoder[0], &scratch.decoder[1]],
                motion: &motion,
                motion_before,
                references: reference_buffers,
                probabilities: &self.contexts[context].buffer,
                segment_ids: &scratch.segment_ids,
            },
        )?;
        hcp::ind_obj_base_addr(&mut batch, &bitstream, data.len() as u64)?;
        let segments = if p.segmentation_enabled { SEGMENTS } else { 1 };
        for (id, segment) in p.segments.iter().enumerate().take(segments) {
            let mut segment = *segment;
            if p.filter_level == 0 {
                // A frame level of zero switches the loop filter off for the
                // whole frame, whatever the deltas would make of it. (The
                // hardware goes by the levels given here.)
                segment.filter_levels = [[0; 2]; 4];
            }
            hcp::vp9_segment_state(&mut batch, id as u32, &segment);
        }
        let reference = |i: usize| Vp9Reference { width: refs[i].width, height: refs[i].height, sign_bias: p.ref_frame_sign_bias[i] };
        hcp::vp9_pic_state(
            &mut batch,
            &Vp9Pic {
                width,
                height,
                coded_width: p.width,
                coded_height: p.height,
                key_frame: p.key_frame,
                intra_only: p.intra_only,
                adapt_probabilities: !p.error_resilient_mode && !p.frame_parallel_decoding_mode,
                allow_high_precision_mv: p.allow_high_precision_mv,
                interpolation_filter: p.interpolation_filter,
                references: if intra { None } else { Some([reference(0), reference(1), reference(2)]) },
                use_motion_before: motion_before.is_some(),
                after_inter_frame: last.inter_frame,
                refresh_frame_context: p.refresh_frame_context && !p.error_resilient_mode,
                error_resilient_mode: p.error_resilient_mode,
                frame_parallel_decoding_mode: p.frame_parallel_decoding_mode || p.error_resilient_mode,
                filter_level: p.filter_level,
                sharpness: p.sharpness,
                segmentation_enabled: p.segmentation_enabled,
                segmentation_update_map: p.segmentation_enabled && p.segmentation_update_map,
                segmentation_temporal_update: p.segmentation_enabled && p.segmentation_update_map && p.segmentation_temporal_update,
                lossless: p.lossless,
                tile_cols_log2: p.tile_cols_log2,
                tile_rows_log2: p.tile_rows_log2,
                uncompressed_header_bytes: p.uncompressed_size as u32,
                compressed_header_bytes: p.compressed_size as u32,
                profile: p.profile,
                bit_depth: p.bit_depth,
            },
        );
        hcp::bsd_object(&mut batch, p.uncompressed_size as u32, (data.len() - p.uncompressed_size) as u32);
        hcp::finish(&mut batch);
        if self.pipelined {
            batch.submit(&self.dev, &self.ctx)?;
        } else {
            batch.run(&self.dev, &self.ctx, TIMEOUT_NS)?;
        }

        self.motion = Some((motion, (sb_cols, sb_rows)));
        self.last = Last { width: p.width, height: p.height, intra, inter_frame: !p.key_frame, shown: p.show_frame };
        Ok(Decoded(Rc::new(Picture { surface, layout, width: p.width, height: p.height, bit_depth: p.bit_depth })))
    }

    /// What the hardware is told about segment `id`: its loop filter levels
    /// and quantiser steps, from the frame's values and the segment's features.
    fn segment(&self, h: &FrameHeader, id: usize, bit_depth: u8) -> Vp9Segment {
        let features = if h.segmentation.enabled { self.features[id] } else { [None; 4] };
        let adjusted = |base: u8, feature: Option<i16>, max: i32| -> i32 {
            match feature {
                Some(value) if self.features_absolute => value as i32,
                Some(value) => base as i32 + value as i32,
                None => base as i32,
            }
            .clamp(0, max)
        };

        let level = adjusted(h.loop_filter.level, features[FEATURE_FILTER], 63);
        let mut filter_levels = [[level as u8; 2]; 4];
        if level == 0 {
            filter_levels = [[0; 2]; 4];
        } else if h.loop_filter.delta_enabled {
            let shift = level >> 5;
            let clamp = |v: i32| v.clamp(0, 63) as u8;
            // Intra blocks have no mode to distinguish.
            filter_levels[0] = [clamp(level + ((self.ref_deltas[0] as i32) << shift)); 2];
            for reference in 1..4 {
                for mode in 0..2 {
                    let delta = self.ref_deltas[reference] as i32 + self.mode_deltas[mode] as i32;
                    filter_levels[reference][mode] = clamp(level + (delta << shift));
                }
            }
        }

        let q = adjusted(h.base_q_idx, features[FEATURE_QUANTISER], 255);
        let index = |delta: i8| (q + delta as i32).clamp(0, 255) as usize;
        let (dc_q, ac_q) = if bit_depth > 8 { (&DC_Q_10, &AC_Q_10) } else { (&DC_Q, &AC_Q) };
        let quantisers = [dc_q[index(h.delta_q_y_dc)], ac_q[index(0)], dc_q[index(h.delta_q_uv_dc)], ac_q[index(h.delta_q_uv_ac)]];

        Vp9Segment {
            skip: features[FEATURE_SKIP].is_some(),
            reference: features[FEATURE_REFERENCE].map(|r| r as u8),
            filter_levels,
            quantisers,
        }
    }
}

const _: () = assert!(PROB_SIZE <= 4096);

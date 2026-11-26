//! VP9 frames in, NV12 frames out. Profile 0 (8 bit, 4:2:0).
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
use crate::vp9::tables::{AC_Q, DC_Q, MODE_PROBS, MODE_PROBS_LEN, PROB_DEFAULT, PROB_INTRA, PROB_SIZE, SEGMENT_PROBS};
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

/// Working buffers that depend on the frame size only.
struct Scratch {
    key: (u32, u32),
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
        let crop = [0, p.layout.width - p.width, 0, p.layout.height - p.height];
        let mut nv12 = self.spare.pop().unwrap_or_default();
        let map = p.surface.map()?;
        let done = match p.layout.detile_direct(p.surface.size(), |band, out| map.scatter(band, out), crop, &mut nv12)? {
            Some(done) => done,
            None => {
                nv12.clear();
                let read = |at: usize, into: &mut [u8]| map.read(at, into);
                p.layout.detile(p.surface.size(), read, crop, 1, &mut self.detile, &mut nv12)?
            }
        };
        if !done {
            return Err(Error::Invalid("bad frame size"));
        }
        drop(map);
        if self.pipelined {
            self.ctx.check()?;
        }
        self.output.push(Frame { width: p.width, height: p.height, bit_depth: 8, nv12 });
        Ok(())
    }

    fn scratch(&mut self, sb_cols: u32, sb_rows: u32) -> Result<()> {
        let key = (sb_cols, sb_rows);
        if self.scratch.as_ref().is_some_and(|s| s.key == key) {
            return Ok(());
        }
        // Sizes in cache lines per superblock column or row, as iHD has them.
        let lines = |count: u32, per: u32| self.dev.create_bo((count * per * 64) as u64);
        let segment_ids = self.dev.create_bo((sb_cols * sb_rows * 64) as u64)?;
        segment_ids.map()?.write(0, &vec![0; (sb_cols * sb_rows * 64) as usize])?;
        self.scratch = Some(Scratch {
            key,
            deblock: [lines(sb_cols, 18)?, lines(sb_cols, 18)?, lines(sb_rows, 17)?],
            metadata: [lines(sb_cols, 5)?, lines(sb_cols, 5)?, lines(sb_rows, 5)?],
            decoder: [lines(sb_cols, 1)?, lines(sb_cols, 1)?],
            segment_ids,
        });
        Ok(())
    }

    /// Brings the tables of frame context `index` into the state a frame
    /// needs them in.
    fn prepare_probabilities(&mut self, index: usize, h: &FrameHeader) -> Result<()> {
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
        let seg = &h.segmentation;
        if seg.enabled && seg.update_map {
            let mut probs = [0u8; 10];
            probs[..7].copy_from_slice(&seg.tree_probs);
            probs[7..].copy_from_slice(&seg.pred_probs);
            context.buffer.map()?.write(SEGMENT_PROBS, &probs)?;
        }
        Ok(())
    }

    fn decode_frame(&mut self, h: &FrameHeader, data: &[u8]) -> Result<()> {
        if h.profile != 0 || h.bit_depth != 8 || h.subsampling != (true, true) {
            return Err(Error::Unsupported("VP9 other than profile 0 (8 bit, 4:2:0)"));
        }
        if h.width > MAX_DIMENSION || h.height > MAX_DIMENSION {
            return Err(Error::Unsupported("VP9 frames larger than 8192x8192"));
        }
        if h.compressed_size == 0 || h.uncompressed_size + h.compressed_size > data.len() {
            return Err(Error::Invalid("VP9 compressed header size"));
        }
        let intra = h.intra();
        let (width, height) = (h.width.next_multiple_of(8), h.height.next_multiple_of(8));
        let (sb_cols, sb_rows) = (width.div_ceil(64), height.div_ceil(64));

        // The references, each no more than twice as large and no less
        // than a sixteenth of the frame, each way.
        let mut refs: Vec<Rc<Picture>> = Vec::new();
        if !intra {
            for i in 0..REFS {
                let r = self.slots[h.ref_frame_idx[i] as usize].clone().ok_or(Error::Invalid("VP9 inter frame refers to an empty slot"))?;
                let fits = 2 * h.width >= r.width && 2 * h.height >= r.height && h.width <= 16 * r.width && h.height <= 16 * r.height;
                if !fits {
                    return Err(Error::Invalid("VP9 reference of a size that cannot be scaled"));
                }
                refs.push(r);
            }
        }

        // Frames that do not build on earlier ones start everything over.
        if intra || h.error_resilient_mode {
            self.ref_deltas = [1, 0, -1, -1];
            self.mode_deltas = [0; 2];
            self.features_absolute = false;
            self.features = [[None; 4]; SEGMENTS];
            if h.key_frame || h.error_resilient_mode || h.reset_frame_context == 3 {
                for context in &mut self.contexts {
                    context.reset = true;
                }
            } else if h.reset_frame_context == 2 {
                self.contexts[h.frame_context_idx as usize].reset = true;
            }
        }
        let context = if intra || h.error_resilient_mode { 0 } else { h.frame_context_idx as usize };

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

        // Buffers.
        let layout = Nv12Layout::new(width, height);
        let surface = self.dev.create_bo(layout.size())?;
        let motion = self.dev.create_bo((sb_cols * sb_rows * 9 * 64) as u64)?;
        self.scratch(sb_cols, sb_rows)?;
        if intra || h.error_resilient_mode {
            // The segment map starts over as well: all blocks in segment 0.
            let scratch = self.scratch.as_ref().expect("just created");
            scratch.segment_ids.map()?.write(0, &vec![0; (sb_cols * sb_rows * 64) as usize])?;
        }
        self.prepare_probabilities(context, h)?;
        if data.len() > 64 << 20 {
            return Err(Error::Invalid("VP9 frame too large"));
        }
        let bitstream = self.dev.create_bo(data.len().next_multiple_of(4096) as u64)?;
        bitstream.map()?.write(0, data)?;

        // Motion vectors of the frame before: usable if that one was an
        // inter frame of the same size that was shown.
        let last = self.last;
        let same_size = last.width == h.width && last.height == h.height;
        let motion_before = match &self.motion {
            Some((buffer, size)) if !h.error_resilient_mode && !intra && same_size && !last.intra && last.shown && *size == (sb_cols, sb_rows) => {
                Some(buffer)
            }
            _ => None,
        };

        let scratch = self.scratch.as_ref().expect("just created");
        let mut batch = Batch::new();
        hcp::force_wakeup(&mut batch);
        hcp::vd_control_initialize(&mut batch);
        hcp::pipe_mode_select_vp9(&mut batch);
        hcp::surface_state(&mut batch, hcp::SURFACE_DECODED, layout.pitch, layout.aligned_height);
        for (r, id) in refs.iter().zip([hcp::SURFACE_LAST, hcp::SURFACE_GOLDEN, hcp::SURFACE_ALTERNATE]) {
            hcp::surface_state(&mut batch, id, r.layout.pitch, r.layout.aligned_height);
        }
        let references = match refs.as_slice() {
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
                references,
                probabilities: &self.contexts[context].buffer,
                segment_ids: &scratch.segment_ids,
            },
        )?;
        hcp::ind_obj_base_addr(&mut batch, &bitstream, data.len() as u64)?;
        let segments = if h.segmentation.enabled { SEGMENTS } else { 1 };
        for id in 0..segments {
            hcp::vp9_segment_state(&mut batch, id as u32, &self.segment(h, id));
        }
        let reference = |i: usize| Vp9Reference { width: refs[i].width, height: refs[i].height, sign_bias: h.ref_frame_sign_bias[i] };
        hcp::vp9_pic_state(
            &mut batch,
            &Vp9Pic {
                width,
                height,
                coded_width: h.width,
                coded_height: h.height,
                key_frame: h.key_frame,
                intra_only: h.intra_only,
                adapt_probabilities: !h.error_resilient_mode && !h.frame_parallel_decoding_mode,
                allow_high_precision_mv: h.allow_high_precision_mv,
                interpolation_filter: h.interpolation_filter,
                references: if intra { None } else { Some([reference(0), reference(1), reference(2)]) },
                use_motion_before: motion_before.is_some(),
                after_inter_frame: last.inter_frame,
                refresh_frame_context: h.refresh_frame_context,
                error_resilient_mode: h.error_resilient_mode,
                frame_parallel_decoding_mode: h.frame_parallel_decoding_mode,
                filter_level: h.loop_filter.level,
                sharpness: h.loop_filter.sharpness,
                segmentation_enabled: h.segmentation.enabled,
                segmentation_update_map: h.segmentation.update_map,
                segmentation_temporal_update: h.segmentation.temporal_update,
                lossless: h.lossless(),
                tile_cols_log2: h.tile_cols_log2,
                tile_rows_log2: h.tile_rows_log2,
                uncompressed_header_bytes: h.uncompressed_size as u32,
                compressed_header_bytes: h.compressed_size as u32,
            },
        );
        hcp::bsd_object(&mut batch, h.uncompressed_size as u32, (data.len() - h.uncompressed_size) as u32);
        hcp::finish(&mut batch);
        if self.pipelined {
            batch.submit(&self.dev, &self.ctx)?;
        } else {
            batch.run(&self.dev, &self.ctx, TIMEOUT_NS)?;
        }

        let picture = Rc::new(Picture { surface, layout, width: h.width, height: h.height });
        self.motion = Some((motion, (sb_cols, sb_rows)));
        self.last = Last { width: h.width, height: h.height, intra, inter_frame: !h.key_frame, shown: h.show_frame };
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

    /// What the hardware is told about segment `id`: its loop filter levels
    /// and quantiser steps, from the frame's values and the segment's features.
    fn segment(&self, h: &FrameHeader, id: usize) -> Vp9Segment {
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
        let quantisers = [DC_Q[index(h.delta_q_y_dc)], AC_Q[index(0)], DC_Q[index(h.delta_q_uv_dc)], AC_Q[index(h.delta_q_uv_ac)]];

        Vp9Segment {
            skip: features[FEATURE_SKIP].is_some(),
            reference: features[FEATURE_REFERENCE].map(|r| r as u8),
            filter_levels,
            quantisers,
        }
    }
}

const _: () = assert!(PROB_SIZE <= 4096);

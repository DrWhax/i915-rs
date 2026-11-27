//! HEVC Annex B byte stream in, NV12 or P010 frames out: the Main and
//! Main 10 profiles.
//!
//! This is the part of an HEVC decoder that the hardware does not do: it
//! parses parameter sets and slice headers, works out each picture's place
//! in output order, keeps the decoded pictures that later ones predict
//! from, builds the reference lists, and puts pictures out in order.

use crate::decoder::Frame;
use crate::drm::Device;
use crate::error::{Error, Result};
use crate::h264;
use crate::hcp::{HevcPic, HevcSliceState, HevcWeight};
use crate::hevc::{self, NalHeader, Pps, SliceHeader, Sps, NAL_AUD, NAL_CRA, NAL_EOB, NAL_EOS, NAL_PPS, NAL_SPS, SLICE_B, SLICE_I};
use crate::hevcdec::{Decoded, HevcDecoder, HevcParams, HevcReference, HevcSlice, MAX_REFERENCES};
use std::rc::Rc;

/// Largest NAL unit taken in.
const MAX_NAL_BYTES: usize = 64 << 20;
/// Stop decoding once this many pictures are ready to hand out (back-pressure
/// matching H.264 and AV1 stream decoders).
const MAX_READY: usize = 4;

#[derive(Clone, Copy, PartialEq)]
enum Marking {
    Unused,
    ShortTerm,
    LongTerm,
}

/// A picture in the decoded picture buffer.
struct Stored {
    picture: Decoded,
    poc: i32,
    marking: Marking,
    /// Still to be put out.
    wanted: bool,
    crop: [u32; 4],
}

/// The slice segments of the picture being collected.
struct Pending {
    nal: NalHeader,
    sps: Rc<Sps>,
    pps: Rc<Pps>,
    /// Each segment's header and where its NAL unit is in `data`.
    slices: Vec<(SliceHeader, usize, usize)>,
    data: Vec<u8>,
}

pub struct HevcStreamDecoder {
    hw: HevcDecoder,
    /// Parameter sets by id; sequence parameter sets with their bytes,
    /// to tell a repeated one from a new one.
    sps: Vec<Option<(Rc<Sps>, Vec<u8>)>>,
    pps: Vec<Option<Rc<Pps>>>,
    pending: Option<Pending>,
    dpb: Vec<Stored>,
    /// Count LSBs and upper part of the last picture of temporal layer 0
    /// that other pictures can be counted from.
    anchor: (u32, i32),
    /// The next random access picture starts a new sequence (true at the
    /// start, after an end-of-sequence unit, and when the stream changes
    /// its sequence parameters).
    fresh: bool,
    /// An end-of-sequence unit came since the last picture.
    after_end: bool,
    /// Size of the picture decoded last.
    last_size: (u32, u32),
    /// No random access picture has been decoded yet.
    waiting: bool,
    /// Leading pictures of the current random access point that depend on
    /// what came before it are to be skipped.
    skip_rasl: bool,
    /// Pictures put out but not read back yet (see `set_pipelined`).
    unread: Vec<(Decoded, [u32; 4])>,
    pipelined: bool,
    output: Vec<Frame>,
    dropped: usize,
    buffer: Vec<u8>,
    /// Complete NAL units waiting to be decoded when `output` already holds
    /// enough pictures (`MAX_READY`).
    backlog: Vec<u8>,
    backlog_at: usize,
}

impl HevcStreamDecoder {
    pub fn new(dev: Device) -> Result<Self> {
        Ok(Self {
            hw: HevcDecoder::new(dev)?,
            sps: vec![None; 16],
            pps: vec![None; 64],
            pending: None,
            dpb: Vec::new(),
            anchor: (0, 0),
            fresh: true,
            after_end: false,
            last_size: (0, 0),
            waiting: true,
            skip_rasl: false,
            unread: Vec::new(),
            pipelined: false,
            output: Vec::new(),
            dropped: 0,
            buffer: Vec::new(),
            backlog: Vec::new(),
            backlog_at: 0,
        })
    }

    /// Decodes a whole stream.
    pub fn decode(&mut self, stream: &[u8]) -> Result<Vec<Frame>> {
        let mut frames = self.push(stream)?;
        while self.has_backlog() {
            frames.extend(self.push(&[])?);
        }
        frames.extend(self.flush()?);
        Ok(frames)
    }

    /// Lets the GPU decode a picture while the CPU reads earlier ones back
    /// (see [`crate::decoder::Decoder::set_pipelined`]).
    pub fn set_pipelined(&mut self, on: bool) {
        self.pipelined = on;
        self.hw.set_pipelined(on);
    }

    /// Takes back a frame the caller is done with, to reuse its memory.
    pub fn recycle(&mut self, frame: Frame) {
        self.hw.recycle(frame);
    }

    /// Pictures skipped because they were damaged or could not be decoded.
    pub fn dropped(&self) -> usize {
        self.dropped
    }

    /// Feeds the next bytes of the stream, cut anywhere; returns a few ready
    /// pictures at a time. While [`HevcStreamDecoder::has_backlog`] is true,
    /// call `push(&[])` to drain remaining decoded pictures before feeding more.
    pub fn push(&mut self, data: &[u8]) -> Result<Vec<Frame>> {
        if self.buffer.len().saturating_add(data.len()) > MAX_NAL_BYTES
            || self.backlog.len().saturating_sub(self.backlog_at) > 4 * MAX_NAL_BYTES
        {
            self.buffer.clear();
            return Err(Error::Invalid("HEVC NAL unit too large, or input fed without collecting output"));
        }
        // Everything up to the last start code is whole NAL units. (Only
        // the new bytes can hold a start code not seen before.)
        let from = self.buffer.len().saturating_sub(2);
        self.buffer.extend_from_slice(data);
        if let Some(last) = self.buffer[from..].windows(3).rposition(|w| w == [0, 0, 1]).map(|at| from + at) {
            let rest = self.buffer.split_off(last);
            let complete = std::mem::replace(&mut self.buffer, rest);
            self.backlog.drain(..self.backlog_at);
            self.backlog_at = 0;
            self.backlog.extend_from_slice(&complete);
        }
        self.work_off_backlog(MAX_READY)?;
        Ok(std::mem::take(&mut self.output))
    }

    /// True while complete NAL units are waiting to be decoded because enough
    /// pictures were ready: call `push(&[])` to continue.
    pub fn has_backlog(&self) -> bool {
        self.backlog_at < self.backlog.len()
    }

    /// Decodes NAL units from the backlog until `limit` pictures are ready.
    fn work_off_backlog(&mut self, limit: usize) -> Result<()> {
        let backlog = std::mem::take(&mut self.backlog);
        let mut at = self.backlog_at;
        let mut result = Ok(());
        while at < backlog.len() && self.output.len() < limit {
            let Some(nal) = h264::nal_units(&backlog[at..]).next() else {
                at = backlog.len();
                break;
            };
            let end = nal.as_ptr() as usize + nal.len() - backlog.as_ptr() as usize;
            result = self.nal(nal);
            at = end;
            if result.is_err() {
                break;
            }
        }
        self.backlog = backlog;
        self.backlog_at = at;
        if self.backlog_at == self.backlog.len() {
            self.backlog.clear();
            self.backlog_at = 0;
        }
        result
    }

    /// The pictures still to come when the input has ended.
    pub fn flush(&mut self) -> Result<Vec<Frame>> {
        self.work_off_backlog(usize::MAX)?;
        let rest = std::mem::take(&mut self.buffer);
        for nal in h264::nal_units(&rest) {
            self.nal(nal)?;
        }
        self.finish_picture()?;
        self.put_out_all();
        self.read_back()?;
        Ok(std::mem::take(&mut self.output))
    }

    /// After an error: the pictures that were only waiting to be read back.
    pub fn salvage(&mut self) -> Vec<Frame> {
        let _ = self.read_back();
        std::mem::take(&mut self.output)
    }

    /// Handles one NAL unit; a damaged one is skipped and counted.
    fn nal(&mut self, nal: &[u8]) -> Result<()> {
        match self.nal_strict(nal) {
            Err(Error::Invalid(_) | Error::Truncated) => {
                self.dropped += 1;
                self.pending = None;
                Ok(())
            }
            other => other,
        }
    }

    fn nal_strict(&mut self, nal: &[u8]) -> Result<()> {
        let header = NalHeader::parse(nal)?;
        if header.layer != 0 {
            return Ok(());
        }
        if !header.is_slice() {
            // Anything else ends the picture that was being collected.
            self.finish_picture()?;
            match header.kind {
                NAL_SPS => {
                    let sps = Sps::parse(nal)?;
                    let id = sps.id as usize;
                    // The same one again changes nothing. A different one
                    // begins a new sequence (as ffmpeg takes it, too, even
                    // without an end-of-sequence unit before it).
                    if self.sps[id].as_ref().is_none_or(|(_, bytes)| bytes != nal) {
                        if self.sps[id].is_some() {
                            self.fresh = true;
                        }
                        self.sps[id] = Some((Rc::new(sps), nal.to_vec()));
                    }
                }
                NAL_PPS => {
                    let pps = Pps::parse(nal)?;
                    let id = pps.id as usize;
                    self.pps[id] = Some(Rc::new(pps));
                }
                NAL_EOS | NAL_EOB => {
                    self.fresh = true;
                    self.after_end = true;
                }
                NAL_AUD => {}
                _ => {}
            }
            return Ok(());
        }
        let pps_id = hevc::slice_pps_id(nal, header)? as usize;
        let pps = self.pps[pps_id].clone().ok_or(Error::Invalid("HEVC slice refers to a missing picture parameter set"))?;
        let sps = self.sps[pps.sps_id as usize].as_ref().map(|(sps, _)| sps.clone()).ok_or(Error::Invalid("HEVC slice refers to a missing sequence parameter set"))?;
        // (A dependent segment continues the slice before it.)
        let previous = self.pending.as_ref().and_then(|p| p.slices.last()).map(|(h, _, _)| h.clone());
        let h = hevc::parse_slice_header(nal, header, &sps, &pps, previous.as_ref())?;
        if h.first_in_picture {
            self.finish_picture()?;
            self.pending = Some(Pending { nal: header, sps, pps, slices: Vec::new(), data: Vec::new() });
        }
        let pending = self.pending.as_mut().ok_or(Error::Invalid("HEVC slice segment without the start of its picture"))?;
        if pending.data.len() + nal.len() > MAX_NAL_BYTES || pending.slices.len() >= 600 {
            return Err(Error::Invalid("HEVC picture too large"));
        }
        let at = pending.data.len();
        pending.data.extend_from_slice(nal);
        pending.slices.push((h, at, nal.len()));
        Ok(())
    }

    /// Decodes the picture collected, if any. A picture that cannot be
    /// decoded is skipped and counted.
    fn finish_picture(&mut self) -> Result<()> {
        let Some(pending) = self.pending.take() else { return Ok(()) };
        match self.decode_picture(&pending) {
            Err(Error::Invalid(_) | Error::Truncated) => {
                self.dropped += 1;
                Ok(())
            }
            other => other,
        }
    }

    fn decode_picture(&mut self, pending: &Pending) -> Result<()> {
        let (nal, sps, pps) = (pending.nal, &*pending.sps, &*pending.pps);
        let first = &pending.slices[0].0;
        // (Profile 3 is Main Still Picture.)
        if sps.chroma_format_idc != 1 || sps.profile > 3 {
            return Err(Error::Unsupported("HEVC other than the Main and Main 10 profiles"));
        }

        // Random access: a sequence starts at an IDR or BLA picture, and
        // at a CRA picture that is first in the stream or follows the end
        // of a sequence. The leading pictures of such a CRA or BLA picture
        // that predict from before it cannot be decoded and are skipped.
        let starts_sequence = nal.is_irap() && (nal.is_idr() || nal.is_bla() || self.fresh);
        if nal.is_irap() {
            self.skip_rasl = starts_sequence && !nal.is_idr();
            self.waiting = false;
        }
        if self.waiting || (nal.is_rasl() && self.skip_rasl) {
            return Ok(());
        }
        self.fresh = false;
        let after_end = std::mem::take(&mut self.after_end);
        let same_size = std::mem::replace(&mut self.last_size, (sps.width, sps.height)) == (sps.width, sps.height);

        // The picture's place in output order.
        let max_lsb = 1i32 << sps.log2_max_poc_lsb;
        let lsb = first.poc_lsb as i32;
        let msb = if starts_sequence {
            0
        } else {
            let (before_lsb, before_msb) = (self.anchor.0 as i32, self.anchor.1);
            if lsb < before_lsb && before_lsb - lsb >= max_lsb / 2 {
                before_msb.wrapping_add(max_lsb)
            } else if lsb > before_lsb && lsb - before_lsb > max_lsb / 2 {
                before_msb.wrapping_sub(max_lsb)
            } else {
                before_msb
            }
        };
        let poc = msb.wrapping_add(lsb);
        if nal.temporal_id == 0 && !nal.is_rasl() && !nal.is_radl() && !nal.is_sublayer_non_reference() {
            self.anchor = (first.poc_lsb, msb);
        }

        if starts_sequence {
            // Nothing from before is predicted from any more; what is
            // still to be shown goes out first (or not at all, if the
            // stream says so).
            // (For a CRA picture the stream's flag does not count, but one
            // that follows the end of a sequence behaves as if it were set;
            // and pictures of another size are always shown.)
            let discard = if nal.kind == NAL_CRA { after_end } else { first.no_output_of_prior_pics && same_size };
            if discard {
                for stored in &mut self.dpb {
                    stored.wanted = false;
                }
            }
            self.put_out_all();
            self.dpb.clear();
        }

        // The reference picture set: which stored pictures this one may
        // predict from (before it, after it, long-term), and which are
        // merely kept for later pictures. All others are let go.
        let mut before = Vec::new();
        let mut after = Vec::new();
        let mut long = Vec::new();
        let mut kept = vec![false; self.dpb.len()];
        if !nal.is_idr() {
            let bit_depth = sps.bit_depth_luma as u8;
            for (list, deltas) in [(&mut before, &first.short_term.before), (&mut after, &first.short_term.after)] {
                for &(delta, used) in deltas {
                    let target = poc.wrapping_add(delta);
                    let found = self.dpb.iter().position(|s| s.marking == Marking::ShortTerm && s.poc == target);
                    match (found, used) {
                        (Some(i), _) => {
                            kept[i] = true;
                            if used {
                                list.push(i);
                            }
                        }
                        (None, true) => {
                            // Never sent (or lost): a grey picture stands in.
                            let picture = self.hw.blank(sps.width, sps.height, bit_depth)?;
                            self.dpb.push(Stored { picture, poc: target, marking: Marking::ShortTerm, wanted: false, crop: [0; 4] });
                            kept.push(true);
                            list.push(self.dpb.len() - 1);
                        }
                        (None, false) => {}
                    }
                }
            }
            for lt in &first.long_term {
                let (target, exact) = match lt.msb_cycle {
                    Some(cycle) => (poc.wrapping_sub((cycle as i32).wrapping_mul(max_lsb)).wrapping_sub(poc & (max_lsb - 1)).wrapping_add(lt.poc_lsb as i32), true),
                    None => (lt.poc_lsb as i32, false),
                };
                let matches = |s: &Stored| s.marking != Marking::Unused && if exact { s.poc == target } else { s.poc & (max_lsb - 1) == target };
                let found = self.dpb.iter().position(matches);
                let index = match (found, lt.used) {
                    (Some(i), _) => i,
                    (None, true) => {
                        let picture = self.hw.blank(sps.width, sps.height, bit_depth)?;
                        self.dpb.push(Stored { picture, poc: target, marking: Marking::LongTerm, wanted: false, crop: [0; 4] });
                        kept.push(true);
                        self.dpb.len() - 1
                    }
                    (None, false) => continue,
                };
                kept[index] = true;
                self.dpb[index].marking = Marking::LongTerm;
                if lt.used {
                    long.push(index);
                }
            }
        }
        for (stored, kept) in self.dpb.iter_mut().zip(&kept) {
            if !kept {
                stored.marking = Marking::Unused;
            }
        }

        // The pictures the hardware is given: every one in use, once.
        let mut places: Vec<usize> = Vec::new();
        for &i in before.iter().chain(&after).chain(&long) {
            if !places.contains(&i) {
                places.push(i);
            }
        }
        if places.len() > MAX_REFERENCES {
            return Err(Error::Unsupported("HEVC pictures with more than eight references"));
        }
        if places.iter().any(|&i| self.dpb[i].picture.size() != (sps.width, sps.height)) {
            return Err(Error::Invalid("HEVC reference of another size"));
        }

        // The slices, each with its reference picture lists: the pictures
        // before, then those after, then the long-term ones (for list 1,
        // those after first), repeated to the length asked for, and then
        // reordered if the slice says so.
        let mut slices = Vec::with_capacity(pending.slices.len());
        for (h, at, len) in &pending.slices {
            let mut lists: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
            let mut weights: [Vec<HevcWeight>; 2] = [Vec::new(), Vec::new()];
            let mut low_delay = true;
            let count = match h.slice_type {
                SLICE_I => 0,
                SLICE_B => 2,
                _ => 1,
            };
            for l in 0..count {
                let order: Vec<usize> =
                    if l == 0 { before.iter().chain(&after).chain(&long).copied().collect() } else { after.iter().chain(&before).chain(&long).copied().collect() };
                if order.is_empty() {
                    return Err(Error::Invalid("HEVC inter slice without reference pictures"));
                }
                let wanted = h.num_ref_idx_active[l] as usize;
                for i in 0..wanted {
                    let entry = match &h.list_entries[l] {
                        Some(entries) => *entries.get(i).ok_or(Error::Invalid("HEVC reference list reordering"))? as usize,
                        None => i,
                    };
                    let longer = order.len().max(wanted);
                    if entry >= longer {
                        return Err(Error::Invalid("HEVC reference list reordering"));
                    }
                    let index = order[entry % order.len()];
                    low_delay &= self.dpb[index].poc < poc;
                    let place = places.iter().position(|&p| p == index).ok_or(Error::Invalid("HEVC reference list"))?;
                    lists[l].push(place as u8);
                }
                weights[l] = h.weights[l].iter().map(|w| HevcWeight { luma: w.luma, chroma: w.chroma }).collect();
            }
            let state = HevcSliceState {
                start: (0, 0),
                next: (0, 0),
                slice_start: (0, 0),
                slice_type: h.slice_type,
                last: false,
                dependent: h.dependent,
                temporal_mvp: h.temporal_mvp,
                qp: pps.init_qp + h.qp_delta,
                cb_qp_offset: h.cb_qp_offset,
                cr_qp_offset: h.cr_qp_offset,
                deblocking_disabled: h.deblocking_disabled,
                tc_offset_div2: h.tc_offset_div2,
                beta_offset_div2: h.beta_offset_div2,
                loop_filter_across_slices: h.loop_filter_across_slices,
                sao_luma: h.sao_luma,
                sao_chroma: h.sao_chroma,
                mvd_l1_zero: h.mvd_l1_zero,
                low_delay,
                collocated_from_l0: h.collocated_from_l0,
                luma_log2_weight_denom: h.luma_log2_weight_denom,
                chroma_log2_weight_denom: h.chroma_log2_weight_denom,
                cabac_init: h.cabac_init,
                max_merge_idx: h.max_merge_idx,
                collocated_ref_idx: h.collocated_ref_idx,
                header_bytes: h.header_bytes as u32,
            };
            slices.push(HevcSlice { data_offset: *at, data_len: *len, state, address: h.address, lists, weights });
        }

        let (tile_columns, tile_rows) = pps.tile_layout(sps)?;
        let scaling = match (sps.scaling_list_enabled, &pps.scaling, &sps.scaling) {
            (false, ..) => None,
            (true, Some(lists), _) | (true, None, Some(lists)) => Some(lists.clone()),
            (true, None, None) => Some(hevc::default_scaling_lists()),
        };
        let params = HevcParams {
            width: sps.width,
            height: sps.height,
            chroma_format_idc: sps.chroma_format_idc,
            pic: HevcPic {
                width_min_cbs: sps.width >> sps.log2_min_cb,
                height_min_cbs: sps.height >> sps.log2_min_cb,
                log2_min_cb: sps.log2_min_cb,
                log2_ctb: sps.log2_ctb,
                log2_min_tb: sps.log2_min_tb,
                log2_max_tb: sps.log2_max_tb,
                log2_min_pcm: sps.log2_min_pcm,
                log2_max_pcm: sps.log2_max_pcm,
                sample_adaptive_offset: sps.sample_adaptive_offset,
                pcm: sps.pcm,
                cu_qp_delta: pps.cu_qp_delta,
                diff_cu_qp_delta_depth: pps.diff_cu_qp_delta_depth,
                pcm_loop_filter_disabled: sps.pcm_loop_filter_disabled,
                constrained_intra_pred: pps.constrained_intra_pred,
                log2_parallel_merge_level_minus2: pps.log2_parallel_merge_level_minus2,
                sign_data_hiding: pps.sign_data_hiding,
                loop_filter_across_tiles: pps.loop_filter_across_tiles,
                entropy_coding_sync: pps.entropy_coding_sync,
                tiles: pps.tiles,
                weighted_pred: pps.weighted_pred,
                weighted_bipred: pps.weighted_bipred,
                transform_skip: pps.transform_skip,
                amp: sps.amp,
                transquant_bypass: pps.transquant_bypass,
                strong_intra_smoothing: sps.strong_intra_smoothing,
                cb_qp_offset: pps.cb_qp_offset,
                cr_qp_offset: pps.cr_qp_offset,
                max_transform_hierarchy_depth_intra: sps.max_transform_hierarchy_depth_intra,
                max_transform_hierarchy_depth_inter: sps.max_transform_hierarchy_depth_inter,
                pcm_bit_depth_luma_minus1: sps.pcm_bit_depth_luma_minus1,
                pcm_bit_depth_chroma_minus1: sps.pcm_bit_depth_chroma_minus1,
                bit_depth_luma: sps.bit_depth_luma,
                bit_depth_chroma: sps.bit_depth_chroma,
            },
            tile_columns,
            tile_rows,
            scaling,
            poc,
        };
        let references: Vec<HevcReference> = places
            .iter()
            .map(|&i| HevcReference { picture: &self.dpb[i].picture, poc: self.dpb[i].poc, long_term: self.dpb[i].marking == Marking::LongTerm })
            .collect();
        let decoded = self.hw.decode_stateless(&params, &references, &slices, &pending.data, None)?;
        drop(references);
        // The GPU is at work on this picture: time to read earlier ones.
        self.read_back()?;

        self.dpb.push(Stored { picture: decoded, poc, marking: Marking::ShortTerm, wanted: first.pic_output, crop: sps.crop });
        // Pictures go out in output order, held back only as long as a
        // picture still to be decoded may come before them, or until
        // there are more than the stream says it keeps.
        loop {
            let waiting = self.dpb.iter().filter(|s| s.wanted).count();
            self.dpb.retain(|s| s.wanted || s.marking != Marking::Unused);
            if waiting > sps.max_num_reorder as usize || (waiting > 0 && self.dpb.len() > sps.max_dec_pic_buffering as usize) {
                self.put_out_one();
            } else {
                break;
            }
        }
        if !self.pipelined {
            self.read_back()?;
        }
        Ok(())
    }

    /// Puts out the stored picture that is next in output order.
    fn put_out_one(&mut self) {
        if let Some(next) = self.dpb.iter_mut().filter(|s| s.wanted).min_by_key(|s| s.poc) {
            next.wanted = false;
            self.unread.push((next.picture.clone(), next.crop));
        }
    }

    fn put_out_all(&mut self) {
        while self.dpb.iter().any(|s| s.wanted) {
            self.put_out_one();
        }
    }

    /// Reads the pictures that were put out back into frames.
    fn read_back(&mut self) -> Result<()> {
        for (picture, crop) in std::mem::take(&mut self.unread) {
            self.output.push(self.hw.read(&picture, crop)?);
        }
        Ok(())
    }
}

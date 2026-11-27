//! HEVC pictures decoded from parsed parameters: the Main and Main 10
//! profiles (4:2:0, 8 or 10 bits).
//!
//! This is the part of an HEVC decoder that talks to the hardware. It is
//! given what the parameter sets and slice headers of a picture say, the
//! pictures it predicts from and the slice data, and turns that into
//! commands. Every value is checked first: the parameters may come from an
//! application (through the VA driver) rather than from a parser of ours.

use crate::batch::Batch;
use crate::decoder::Frame;
use crate::drm::{Bo, Context, Device};
use crate::error::{Error, Result};
use crate::hcp::{self, HevcBuffers, HevcListEntry, HevcPic, HevcSliceState, HevcWeight};
use crate::surface::{Detile, Nv12Layout};
use std::rc::Rc;

const TIMEOUT_NS: i64 = 5_000_000_000;
const MAX_DIMENSION: u32 = 8192;
/// Reference pictures the hardware takes for one picture.
pub const MAX_REFERENCES: usize = 8;
/// Entries of a reference picture list.
pub const MAX_LIST: usize = 15;
const MAX_SLICES: usize = 600;

struct Picture {
    surface: Bo,
    layout: Nv12Layout,
    /// Motion vectors, for temporal prediction in later pictures.
    motion: Bo,
    width: u32,
    height: u32,
    bit_depth: u8,
}

/// A decoded picture, to pass back as a reference and to read.
#[derive(Clone)]
pub struct Decoded(Rc<Picture>);

impl Decoded {
    pub fn size(&self) -> (u32, u32) {
        (self.0.width, self.0.height)
    }

    pub fn bit_depth(&self) -> u8 {
        self.0.bit_depth
    }

    /// The buffer and its layout (widths in bytes: two per sample above 8 bits).
    pub fn surface(&self) -> (&Bo, &Nv12Layout) {
        (&self.0.surface, &self.0.layout)
    }
}

/// Scaling lists in raster order, by size and then by matrix (intra Y, Cb,
/// Cr, inter Y, Cb, Cr; for 32x32 intra and inter), with the DC factors of
/// the two larger sizes.
#[derive(Clone)]
pub struct ScalingLists {
    pub l4: [[u8; 16]; 6],
    pub l8: [[u8; 64]; 6],
    pub l16: [[u8; 64]; 6],
    pub l32: [[u8; 64]; 2],
    pub dc16: [u8; 6],
    pub dc32: [u8; 2],
}

/// What the parameter sets say about a picture.
pub struct HevcParams {
    pub width: u32,
    pub height: u32,
    pub chroma_format_idc: u32,
    pub pic: HevcPic,
    /// Widths of the tile columns and heights of the tile rows, in coding
    /// tree blocks (one entry each if there are no tiles).
    pub tile_columns: Vec<u32>,
    pub tile_rows: Vec<u32>,
    pub scaling: Option<ScalingLists>,
    /// The picture's place in output order.
    pub poc: i32,
}

pub struct HevcReference<'a> {
    pub picture: &'a Decoded,
    pub poc: i32,
    pub long_term: bool,
}

/// One slice segment: where its NAL unit is in the data, and what its
/// header says.
pub struct HevcSlice {
    pub data_offset: usize,
    pub data_len: usize,
    pub state: HevcSliceState,
    /// The first coding tree block, counting in raster order.
    pub address: u32,
    /// The reference picture lists, as indices into the references given.
    pub lists: [Vec<u8>; 2],
    pub weights: [Vec<HevcWeight>; 2],
}

struct Scratch {
    key: (u32, u32, bool),
    deblock: [Bo; 3],
    metadata: [Bo; 3],
    offset_filter: [Bo; 3],
    offset_filter_rows: Bo,
}

pub struct HevcDecoder {
    dev: Device,
    ctx: Context,
    scratch: Option<Scratch>,
    detile: Detile,
    spare: Vec<Vec<u8>>,
    pipelined: bool,
}

fn invalid<T>(what: &'static str) -> Result<T> {
    Err(Error::Invalid(what))
}

impl HevcDecoder {
    pub fn new(dev: Device) -> Result<Self> {
        let ctx = dev.create_context()?;
        Ok(Self::with_context(dev, ctx))
    }

    pub fn with_context(dev: Device, ctx: Context) -> Self {
        Self { dev, ctx, scratch: None, detile: Detile::default(), spare: Vec::new(), pipelined: false }
    }

    /// Has [`HevcDecoder::decode_stateless`] return once a picture is handed
    /// to the GPU instead of when it is decoded. Reading a picture waits
    /// for it, and tells if a batch had to be stopped.
    pub fn set_pipelined(&mut self, on: bool) {
        self.pipelined = on;
    }

    /// A picture of one flat mid-grey, with motion vectors that say nothing:
    /// what stands in for a reference picture that a stream refers to but
    /// never sent.
    pub fn blank(&mut self, width: u32, height: u32, bit_depth: u8) -> Result<Decoded> {
        if width == 0 || height == 0 || width > MAX_DIMENSION || height > MAX_DIMENSION {
            return invalid("HEVC picture size");
        }
        let ten_bit = bit_depth > 8;
        let layout = Nv12Layout::new(width * if ten_bit { 2 } else { 1 }, height);
        let surface = self.dev.create_bo(layout.size())?;
        // (As 16-bit samples the value is 0x8000: half of the range in
        // the upper ten bits.)
        let grey: Vec<u8> = if ten_bit { [0x00, 0x80].repeat(layout.size() as usize / 2) } else { vec![0x80; layout.size() as usize] };
        surface.map()?.write(0, &grey)?;
        let motion_units = (width.div_ceil(64) * height.div_ceil(16)).next_multiple_of(2);
        let motion = self.dev.create_bo(motion_units as u64 * 64 * 2)?;
        motion.map()?.write(0, &vec![0; motion_units as usize * 64 * 2])?;
        Ok(Decoded(Rc::new(Picture { surface, layout, motion, width, height, bit_depth })))
    }

    /// Takes back a frame the caller is done with, to reuse its memory.
    pub fn recycle(&mut self, frame: Frame) {
        if self.spare.len() < 8 {
            self.spare.push(frame.nv12);
        }
    }

    /// Reads a decoded picture back, cropped to `width` x `height` (the
    /// part that is to be shown) from `left`, `top`.
    pub fn read(&mut self, picture: &Decoded, crop: [u32; 4]) -> Result<Frame> {
        let p = &picture.0;
        let [left, right, top, bottom] = crop;
        if left + right >= p.width || top + bottom >= p.height {
            return invalid("HEVC cropping");
        }
        let sample = if p.bit_depth > 8 { 2 } else { 1 };
        let crop = [left * sample, p.layout.width - (p.width - right) * sample, top, p.layout.height - p.height + bottom];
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
            return invalid("HEVC picture size");
        }
        drop(map);
        if self.pipelined {
            self.ctx.check()?;
        }
        Ok(Frame { width: p.width - left - right, height: p.height - top - bottom, bit_depth: p.bit_depth, nv12 })
    }

    fn scratch(&mut self, width: u32, height: u32, ten_bit: bool) -> Result<()> {
        let key = (width, height, ten_bit);
        if self.scratch.as_ref().is_some_and(|s| s.key == key) {
            return Ok(());
        }
        // Generous for every buffer: iHD's sizes come to at most 64 bytes
        // per column of pixels for the row buffers and 80 per row for the
        // column buffers.
        // (Twice that for ten-bit samples.)
        let wide = if ten_bit { 2 } else { 1 };
        let rows = || self.dev.create_bo(width.next_multiple_of(64) as u64 * 128 * wide + 16384);
        let columns = || self.dev.create_bo(height.next_multiple_of(64) as u64 * 160 * wide + 16384);
        self.scratch = Some(Scratch {
            key,
            deblock: [rows()?, rows()?, columns()?],
            metadata: [rows()?, rows()?, columns()?],
            offset_filter: [rows()?, rows()?, columns()?],
            offset_filter_rows: rows()?,
        });
        Ok(())
    }

    /// Decodes one picture from its slice segments, which lie in `data` in
    /// decoding order, predicting from `references`.
    pub fn decode_stateless(
        &mut self,
        p: &HevcParams,
        references: &[HevcReference],
        slices: &[HevcSlice],
        data: &[u8],
        reuse: Option<Bo>,
    ) -> Result<Decoded> {
        let pic = &p.pic;
        let depth_fits = pic.bit_depth_luma == pic.bit_depth_chroma && (pic.bit_depth_luma == 8 || pic.bit_depth_luma == 10);
        if !depth_fits || p.chroma_format_idc != 1 {
            return Err(Error::Unsupported("HEVC other than 4:2:0 with 8 or 10 bits"));
        }
        let ten_bit = pic.bit_depth_luma > 8;
        // Block sizes, as the specification bounds them.
        if !(3..=6).contains(&pic.log2_min_cb) || !(4..=6).contains(&pic.log2_ctb) || pic.log2_min_cb > pic.log2_ctb {
            return invalid("HEVC coding block sizes");
        }
        if !(2..=5).contains(&pic.log2_min_tb) || pic.log2_max_tb < pic.log2_min_tb || pic.log2_max_tb > 5 || pic.log2_min_tb >= pic.log2_min_cb {
            return invalid("HEVC transform block sizes");
        }
        if pic.pcm && (!(3..=5).contains(&pic.log2_min_pcm) || pic.log2_max_pcm < pic.log2_min_pcm || pic.log2_max_pcm > 5.min(pic.log2_ctb)) {
            return invalid("HEVC PCM block sizes");
        }
        let min_cb = 1u32 << pic.log2_min_cb;
        if p.width > MAX_DIMENSION || p.height > MAX_DIMENSION {
            return Err(Error::Unsupported("HEVC pictures larger than 8192x8192"));
        }
        if p.width == 0 || p.height == 0 || p.width % min_cb != 0 || p.height % min_cb != 0 {
            return invalid("HEVC picture size");
        }
        if pic.width_min_cbs != p.width / min_cb || pic.height_min_cbs != p.height / min_cb {
            return invalid("HEVC picture size");
        }
        if !(-12..=12).contains(&pic.cb_qp_offset) || !(-12..=12).contains(&pic.cr_qp_offset) {
            return invalid("HEVC chroma quantiser offsets");
        }
        if pic.max_transform_hierarchy_depth_intra > 4 || pic.max_transform_hierarchy_depth_inter > 4 || pic.diff_cu_qp_delta_depth > 3 {
            return invalid("HEVC picture parameters");
        }
        if pic.log2_parallel_merge_level_minus2 + 2 > pic.log2_ctb {
            return invalid("HEVC merge level");
        }
        let ctb = 1u32 << pic.log2_ctb;
        let (ctb_cols, ctb_rows) = (p.width.div_ceil(ctb), p.height.div_ceil(ctb));
        if p.tile_columns.is_empty() || p.tile_columns.len() > 20 || p.tile_rows.is_empty() || p.tile_rows.len() > 22 {
            return invalid("HEVC tile layout");
        }
        if p.tile_columns.contains(&0) || p.tile_rows.contains(&0) {
            return invalid("HEVC tile layout");
        }
        if p.tile_columns.iter().sum::<u32>() != ctb_cols || p.tile_rows.iter().sum::<u32>() != ctb_rows {
            return invalid("HEVC tile layout");
        }
        if pic.tiles != (p.tile_columns.len() > 1 || p.tile_rows.len() > 1) {
            return invalid("HEVC tile layout");
        }
        if references.len() > MAX_REFERENCES {
            return Err(Error::Unsupported("HEVC pictures with more than eight references"));
        }
        if references.iter().any(|r| r.picture.size() != (p.width, p.height) || r.picture.bit_depth() as u32 != pic.bit_depth_luma) {
            return invalid("HEVC reference of another size");
        }
        if slices.is_empty() || slices.len() > MAX_SLICES || data.len() > 64 << 20 {
            return invalid("HEVC slices");
        }

        // The slice segments: in order, inside the data, with reference
        // lists that name pictures that are there.
        let ctbs = ctb_cols * ctb_rows;
        for (i, slice) in slices.iter().enumerate() {
            let s = &slice.state;
            if slice.data_offset.checked_add(slice.data_len).is_none_or(|end| end > data.len()) || slice.data_len == 0 {
                return invalid("HEVC slice data outside its buffer");
            }
            if s.header_bytes as usize >= slice.data_len {
                return invalid("HEVC slice header length");
            }
            let first = i == 0;
            // (In decoding order, which with tiles is not the order of the
            // addresses; but no two segments start in one place.)
            if slice.address >= ctbs || (first && slice.address != 0) || slices[..i].iter().any(|earlier| earlier.address == slice.address) {
                return invalid("HEVC slice address");
            }
            if s.slice_type > 2 || (first && s.dependent) {
                return invalid("HEVC slice type");
            }
            if !(-26..=51).contains(&s.qp) || !(-12..=12).contains(&s.cb_qp_offset) || !(-12..=12).contains(&s.cr_qp_offset) {
                return invalid("HEVC slice quantiser");
            }
            if !(-6..=6).contains(&s.tc_offset_div2) || !(-6..=6).contains(&s.beta_offset_div2) {
                return invalid("HEVC deblocking offsets");
            }
            if s.luma_log2_weight_denom > 7 || s.chroma_log2_weight_denom > 7 || s.max_merge_idx > 4 {
                return invalid("HEVC slice parameters");
            }
            let lists = match s.slice_type {
                0 => 2,
                1 => 1,
                _ => 0,
            };
            for (l, list) in slice.lists.iter().enumerate() {
                if (l < lists) == list.is_empty() || list.len() > MAX_LIST {
                    return invalid("HEVC reference picture list length");
                }
                if list.iter().any(|&r| r as usize >= references.len()) {
                    return invalid("HEVC reference picture list entry");
                }
                if !slice.weights[l].is_empty() && slice.weights[l].len() != list.len() {
                    return invalid("HEVC prediction weights");
                }
            }
            if lists > 0 {
                let collocated = if lists == 1 || s.collocated_from_l0 { &slice.lists[0] } else { &slice.lists[1] };
                if s.temporal_mvp && s.collocated_ref_idx as usize >= collocated.len() {
                    return invalid("HEVC collocated picture");
                }
            }
        }

        // Buffers.
        let layout = Nv12Layout::new(p.width * if ten_bit { 2 } else { 1 }, p.height);
        let surface = match reuse {
            Some(buffer) if buffer.size() >= layout.size() => buffer,
            _ => self.dev.create_bo(layout.size())?,
        };
        let motion_units = (p.width.div_ceil(64) * p.height.div_ceil(16)).next_multiple_of(2);
        let motion = self.dev.create_bo(motion_units as u64 * 64 * 2)?;
        self.scratch(p.width, p.height, ten_bit)?;
        let bitstream = self.dev.create_bo(data.len().next_multiple_of(4096) as u64)?;
        bitstream.map()?.write(0, data)?;

        let scratch = self.scratch.as_ref().expect("just created");
        let mut batch = Batch::new();
        hcp::force_wakeup(&mut batch);
        hcp::vd_control_initialize(&mut batch);
        hcp::pipe_mode_select_hevc(&mut batch);
        hcp::surface_state(&mut batch, hcp::SURFACE_DECODED, layout.pitch, layout.aligned_height, ten_bit);
        hcp::surface_state(&mut batch, hcp::SURFACE_REFERENCES, layout.pitch, layout.aligned_height, ten_bit);
        let reference_buffers: Vec<(&Bo, &Bo)> = references.iter().map(|r| (&r.picture.0.surface, &r.picture.0.motion)).collect();
        hcp::pipe_buf_addr_hevc(
            &mut batch,
            &HevcBuffers {
                decoded: &surface,
                deblock: [&scratch.deblock[0], &scratch.deblock[1], &scratch.deblock[2]],
                metadata: [&scratch.metadata[0], &scratch.metadata[1], &scratch.metadata[2]],
                offset_filter: [&scratch.offset_filter[0], &scratch.offset_filter[1], &scratch.offset_filter[2]],
                offset_filter_rows: &scratch.offset_filter_rows,
                motion: &motion,
                references: &reference_buffers,
            },
        )?;
        hcp::ind_obj_base_addr(&mut batch, &bitstream, data.len() as u64)?;

        // Scaling lists: the stream's, or all factors 16.
        const FLAT: [u8; 64] = [16; 64];
        for size in 0..4u32 {
            for matrix in 0..if size == 3 { 2 } else { 6 } {
                let (inter, component) = if size == 3 { (matrix == 1, 0) } else { (matrix >= 3, matrix % 3) };
                let (dc, list): (u8, &[u8]) = match (&p.scaling, size) {
                    (None, 0) => (0, &FLAT[..16]),
                    (None, 1) => (0, &FLAT),
                    (None, _) => (16, &FLAT),
                    (Some(s), 0) => (0, &s.l4[matrix]),
                    (Some(s), 1) => (0, &s.l8[matrix]),
                    (Some(s), 2) => (s.dc16[matrix], &s.l16[matrix]),
                    (Some(s), _) => (s.dc32[matrix], &s.l32[matrix]),
                };
                hcp::qm_state(&mut batch, size, inter, component as u32, dc, list);
            }
        }
        hcp::hevc_pic_state(&mut batch, pic);
        let starts = |sizes: &[u32]| -> Vec<u32> {
            sizes.iter().scan(0, |at, &size| {
                let start = *at;
                *at += size;
                Some(start)
            })
            .collect()
        };
        let (column_starts, row_starts) = (starts(&p.tile_columns), starts(&p.tile_rows));
        if pic.tiles {
            hcp::hevc_tile_state(&mut batch, &column_starts, &row_starts);
        }

        let position = |address: u32| (address % ctb_cols, address / ctb_cols);
        let mut slice_start = (0, 0);
        for (i, slice) in slices.iter().enumerate() {
            let next = slices.get(i + 1);
            if !slice.state.dependent {
                slice_start = position(slice.address);
            }
            // The hardware is told where among its references the
            // collocated picture is, not where in the slice's list.
            let collocated = match slice.state.slice_type {
                2 => None,
                _ if !slice.state.temporal_mvp => None,
                1 => slice.lists[0].get(slice.state.collocated_ref_idx as usize),
                _ if slice.state.collocated_from_l0 => slice.lists[0].get(slice.state.collocated_ref_idx as usize),
                _ => slice.lists[1].get(slice.state.collocated_ref_idx as usize),
            };
            let state = HevcSliceState {
                collocated_ref_idx: collocated.map_or(0, |&place| place as u32),
                low_delay: slice.state.slice_type != 2 && slice.state.low_delay,
                start: position(slice.address),
                next: next.map_or((0, 0), |n| position(n.address)),
                slice_start,
                last: next.is_none(),
                ..copy_state(&slice.state)
            };
            hcp::hevc_slice_state(&mut batch, &state);
            let entries = |list: &[u8]| -> Vec<HevcListEntry> {
                list.iter()
                    .map(|&r| {
                        let reference = &references[r as usize];
                        HevcListEntry {
                            place: r as u32,
                            distance: p.poc.wrapping_sub(reference.poc).clamp(-128, 127) as i8,
                            long_term: reference.long_term,
                        }
                    })
                    .collect()
            };
            let lists = match slice.state.slice_type {
                0 => 2,
                // (iHD sends list 0 for intra slices as well, empty.)
                _ => 1,
            };
            for l in 0..lists {
                hcp::hevc_ref_idx_state(&mut batch, l as u32, &entries(&slice.lists[l]));
            }
            let weighted = (slice.state.slice_type == 1 && pic.weighted_pred) || (slice.state.slice_type == 0 && pic.weighted_bipred);
            if weighted {
                for l in 0..lists {
                    hcp::hevc_weightoffset_state(&mut batch, l as u32, &slice.weights[l]);
                }
            }
            hcp::bsd_object(&mut batch, slice.data_offset as u32, slice.data_len as u32);
        }
        hcp::finish(&mut batch);
        if self.pipelined {
            batch.submit(&self.dev, &self.ctx)?;
        } else {
            batch.run(&self.dev, &self.ctx, TIMEOUT_NS)?;
        }
        Ok(Decoded(Rc::new(Picture { surface, layout, motion, width: p.width, height: p.height, bit_depth: pic.bit_depth_luma as u8 })))
    }
}

/// The fields of a slice state that the caller sets (the others follow
/// from the slice's place among the others).
fn copy_state(s: &HevcSliceState) -> HevcSliceState {
    HevcSliceState {
        start: (0, 0),
        next: (0, 0),
        slice_start: (0, 0),
        slice_type: s.slice_type,
        last: false,
        dependent: s.dependent,
        temporal_mvp: s.temporal_mvp,
        qp: s.qp,
        cb_qp_offset: s.cb_qp_offset,
        cr_qp_offset: s.cr_qp_offset,
        deblocking_disabled: s.deblocking_disabled,
        tc_offset_div2: s.tc_offset_div2,
        beta_offset_div2: s.beta_offset_div2,
        loop_filter_across_slices: s.loop_filter_across_slices,
        sao_luma: s.sao_luma,
        sao_chroma: s.sao_chroma,
        mvd_l1_zero: s.mvd_l1_zero,
        low_delay: s.low_delay,
        collocated_from_l0: s.collocated_from_l0,
        luma_log2_weight_denom: s.luma_log2_weight_denom,
        chroma_log2_weight_denom: s.chroma_log2_weight_denom,
        cabac_init: s.cabac_init,
        max_merge_idx: s.max_merge_idx,
        collocated_ref_idx: s.collocated_ref_idx,
        header_bytes: s.header_bytes,
    }
}

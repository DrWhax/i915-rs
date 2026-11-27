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
use crate::brc::{self, BrcParams, RateControl};
use crate::drm::{Bo, Context, Device, Map, Waiter};
use crate::error::{Error, Result};
use crate::hevcenc_tables as tables;
use crate::surface::{Nv12Layout, TileWrite};

#[path = "hevcenc_headers.rs"]
pub mod headers;

const HUC_FW_HEVC_BRC_INIT: u32 = 0x8;
const HUC_FW_HEVC_BRC_UPDATE: u32 = 0x9;
const STREAM_BYTES_REG: u32 = 0x28a0;
const SLBB_PIC_OFF: usize = 0x28;
const SLBB_SLICE_OFF: usize = 0x218;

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

/// One reference picture passed to [`HevcEncoder::submit_surface_refs`].
#[derive(Clone, Copy)]
pub struct Reference<'a> {
    pub reconstruction: &'a Reconstruction,
    pub poc: i32,
    pub intra: bool,
}

pub struct FrameSettings<'a> {
    pub intra: bool,
    pub qp: u32,
    /// The picture's order count, and the reference's (used by `submit_surface`).
    pub poc: i32,
    pub reference_poc: i32,
    /// Whether the slice header allows motion vectors predicted from the
    /// reference's, and whether the reference has any (is not intra).
    pub temporal_mvp: bool,
    pub reference_intra: bool,
    /// Whether temporal MVP takes its collocated picture from list 0 (`true`)
    /// or list 1 (`false`).
    pub collocated_from_l0: bool,
    pub headers: &'a [Header],
}

/// An encoded HEVC frame submitted to the GPU, awaiting completion.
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

struct HevcBrc {
    params: BrcParams,
    needs_init: bool,
    frame_num: u32,
    history: Bo,
    const_intra: Bo,
    const_inter: Bo,
    bytecount: Bo,
    scratch6: Bo,
    scratch9: Bo,
    scratch10: Bo,
    scratch11: Bo,
    dmem_out: Bo,
}

pub struct HevcEncoder {
    dev: Device,
    ctx: Context,
    size: (u32, u32),
    coded: (u32, u32),
    bit_depth: u8,
    layout: Nv12Layout,
    quarter: Nv12Layout,
    eighth: Nv12Layout,
    rows: [Bo; 3],
    columns: [Bo; 3],
    /// Buffers the hardware reports into or passes work through.
    reports: [Bo; 4],
    packing: Bo,
    records: Bo,
    statistics: Bo,
    small: [Bo; 2],
    /// Optional HuC bitrate control state (CBR / VBR).
    brc: Option<HevcBrc>,
    /// Distance between anchor frames (`1` = no B-frames, `3` = 2 B-frames between anchors).
    ip_period: u32,
    /// Standalone encoder state (used by `submit` / `encode`).
    qp: u32,
    keyint: u32,
    frame_rate: (u32, u32),
    previous: Option<Reconstruction>,
    since_idr: u32,
}

impl HevcEncoder {
    pub fn new(dev: Device, width: u32, height: u32) -> Result<Self> {
        let ctx = dev.create_context()?;
        Self::with_context(dev, ctx, width, height)
    }

    /// Creates a 10-bit HEVC Main 10 encoder (expecting P010 input).
    pub fn new_10bit(dev: Device, width: u32, height: u32) -> Result<Self> {
        let ctx = dev.create_context()?;
        Self::with_context_bit_depth(dev, ctx, width, height, 10)
    }

    /// Like [`HevcEncoder::new`], submitting onto a caller-owned `ctx`.
    pub fn with_context(dev: Device, ctx: Context, width: u32, height: u32) -> Result<Self> {
        Self::with_context_bit_depth(dev, ctx, width, height, 8)
    }

    /// Like [`HevcEncoder::with_context`], selecting 8-bit Main (`8`) or
    /// 10-bit Main 10 (`10`).
    pub fn with_context_bit_depth(dev: Device, ctx: Context, width: u32, height: u32, bit_depth: u8) -> Result<Self> {
        if !(MIN_SIZE..=MAX_SIZE).contains(&width) || !(MIN_SIZE..=MAX_SIZE).contains(&height) || width % 2 != 0 || height % 2 != 0 {
            return Err(Error::Unsupported("HEVC encoding of this frame size"));
        }
        if bit_depth != 8 && bit_depth != 10 {
            return Err(Error::Unsupported("HEVC encoding bit depth other than 8 or 10"));
        }
        let ten_bit = bit_depth > 8;
        let sample_bytes = if ten_bit { 2u32 } else { 1 };
        // Whole 8x8 blocks.
        let (w, h) = (width.next_multiple_of(8), height.next_multiple_of(8));
        let layout = Nv12Layout::new(w * sample_bytes, h);
        // Quarter and eighth downscaled reference surfaces stay 8-bit even for Main 10.
        let quarter = Nv12Layout::new((w / 4).next_multiple_of(16), (h / 4).next_multiple_of(64));
        // (An eighth of the width; described with the rows of the quarter size.)
        let eighth = Nv12Layout::new((w / 8).next_multiple_of(8), quarter.height);
        let ctbs = (w.div_ceil(64) * h.div_ceil(64)) as u64;
        let wide = sample_bytes as u64;
        let rows = || dev.create_bo(w.next_multiple_of(64) as u64 * 128 * wide + 16384);
        let columns = || dev.create_bo(h.next_multiple_of(64) as u64 * 160 * wide + 16384);
        Ok(Self {
            size: (width, height),
            coded: (w, h),
            bit_depth,
            rows: [rows()?, rows()?, rows()?],
            columns: [columns()?, columns()?, columns()?],
            reports: [dev.create_bo(ctbs * 1100 + 65536)?, dev.create_bo(ctbs * 1100 + 65536)?, dev.create_bo(16384)?, dev.create_bo(ctbs * 256 + 16384)?],
            packing: dev.create_bo(ctbs * 8192 + (2 << 20))?,
            records: dev.create_bo(ctbs * 6144 + 65536 + RECORDS_START)?,
            statistics: dev.create_bo(ctbs * 512 + 16384)?,
            small: [dev.create_bo(16384)?, dev.create_bo(16384)?],
            brc: None,
            ip_period: 1,
            qp: 26,
            keyint: 30,
            frame_rate: (30, 1),
            previous: None,
            since_idr: 0,
            layout,
            quarter,
            eighth,
            ctx,
            dev,
        })
    }

    /// Sets the quantiser (1..=51) used by standalone [`HevcEncoder::submit`] / [`HevcEncoder::encode`].
    pub fn set_qp(&mut self, qp: u32) -> Result<()> {
        if !(1..=51).contains(&qp) {
            return Err(Error::Invalid("HEVC quantiser"));
        }
        self.qp = qp;
        Ok(())
    }

    /// Sets the IDR interval (frames) used by standalone [`HevcEncoder::submit`] / [`HevcEncoder::encode`].
    pub fn set_keyint(&mut self, keyint: u32) -> Result<()> {
        if keyint == 0 {
            return Err(Error::Invalid("HEVC keyint"));
        }
        self.keyint = keyint;
        Ok(())
    }

    /// Sets the frame rate `(num, den)` written into standalone VUI headers.
    pub fn set_frame_rate(&mut self, frame_rate: (u32, u32)) -> Result<()> {
        if frame_rate.0 == 0 || frame_rate.1 == 0 {
            return Err(Error::Invalid("HEVC frame rate"));
        }
        self.frame_rate = frame_rate;
        Ok(())
    }

    /// Asks for the next standalone frame to be an IDR frame.
    pub fn force_idr(&mut self) {
        self.since_idr = 0;
    }

    /// Sets the anchor-to-anchor interval (`1` = no B-frames, `1 + num_b` when
    /// encoding B-frames) so HuC bitrate control budgets B-frames properly.
    pub fn set_ip_period(&mut self, ip_period: u32) {
        let ip_period = ip_period.max(1);
        if self.ip_period != ip_period {
            self.ip_period = ip_period;
            if let Some(brc) = &mut self.brc {
                brc.needs_init = true;
            }
        }
    }

    /// Configures hardware bitrate control (CQP, CBR, or VBR). CBR and VBR
    /// require authenticated HuC firmware (`Device::huc_status() == true`).
    pub fn set_rate_control(&mut self, rc: RateControl, frame_rate: (u32, u32), keyint: u32) -> Result<()> {
        let resolved = rc.resolve(frame_rate, keyint)?;
        self.frame_rate = frame_rate;
        self.keyint = keyint;
        let Some(params) = resolved else {
            if let RateControl::Cqp(qp) = rc {
                self.qp = qp;
            }
            self.brc = None;
            return Ok(());
        };
        if !self.dev.huc_status() {
            return Err(Error::Unsupported("HuC firmware not authenticated for hardware bitrate control"));
        }
        if let Some(brc) = &mut self.brc {
            if brc.params == params {
                return Ok(());
            }
            brc.params = params;
            brc.needs_init = true;
            brc.frame_num = 0;
            brc.history = zeroed_bo(&self.dev, 8192)?;
            brc.bytecount = zeroed_bo(&self.dev, 4096)?;
            return Ok(());
        }
        let const_intra = zeroed_bo(&self.dev, 4096)?;
        const_intra.map()?.write(0, &brc::tables::HEVC_CONST_INTRA)?;
        let const_inter = zeroed_bo(&self.dev, 4096)?;
        const_inter.map()?.write(0, &brc::tables::HEVC_CONST_INTER)?;
        self.brc = Some(HevcBrc {
            params,
            needs_init: true,
            frame_num: 0,
            history: zeroed_bo(&self.dev, 8192)?,
            const_intra,
            const_inter,
            bytecount: zeroed_bo(&self.dev, 4096)?,
            scratch6: self.dev.create_bo(16384)?,
            scratch9: self.dev.create_bo(131072)?,
            scratch10: self.dev.create_bo(65536)?,
            scratch11: self.dev.create_bo(4 << 20)?,
            dmem_out: self.dev.create_bo(4096)?,
        });
        Ok(())
    }

    /// The frame size the encoder was made for.
    pub fn size(&self) -> (u32, u32) {
        self.size
    }

    /// The bit depth the encoder was made for (`8` or `10`).
    pub fn bit_depth(&self) -> u8 {
        self.bit_depth
    }

    /// Buffers for one frame's reconstruction.
    pub fn reconstruction(&self) -> Result<Reconstruction> {
        let (l, q, e) = (&self.layout, &self.quarter, &self.eighth);
        let motion_units = (self.coded.0.div_ceil(64) * self.coded.1.div_ceil(16)).next_multiple_of(2);
        Ok(Reconstruction {
            full: self.dev.create_bo(l.size())?,
            quarter: self.dev.create_bo(q.size())?,
            eighth: self.dev.create_bo(e.pitch as u64 * (q.aligned_height as u64 * 3 / 2))?,
            motion: self.dev.create_bo(motion_units as u64 * 64 * 2)?,
        })
    }

    /// Uploads plain NV12 (8-bit) or P010 (10-bit) into a pooled Y-tiled GPU buffer.
    fn upload(&self, pixels: &[u8]) -> Result<Bo> {
        let bo = self.dev.create_bo(self.layout.size())?;
        let mut map = bo.map()?;
        let ok = if self.bit_depth > 8 {
            self.layout.tile_p010(self.size.0, self.size.1, pixels, |op| match op {
                TileWrite::Gather(band, src) => map.gather(band, src),
                TileWrite::Raw(off, bytes) => map.write(off, bytes),
            })?
        } else {
            self.layout.tile_nv12(self.size.0, self.size.1, pixels, |op| match op {
                TileWrite::Gather(band, src) => map.gather(band, src),
                TileWrite::Raw(off, bytes) => map.write(off, bytes),
            })?
        };
        if !ok {
            return Err(Error::Invalid("frame of the wrong size"));
        }
        drop(map);
        Ok(bo)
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

    /// Queues one standalone NV12 frame on the GPU with auto-generated VPS/SPS/PPS
    /// and slice headers; collect its bitstream with [`HevcEncoder::finish`].
    pub fn submit(&mut self, nv12: &[u8]) -> Result<Pending> {
        let source = self.upload(nv12)?;
        let intra = self.since_idr == 0;
        let brc = self.brc.is_some();
        let qp = if brc { 26 } else { self.qp };
        let mut hdrs = Vec::new();
        if intra {
            let stream = headers::Stream {
                width: self.size.0,
                height: self.size.1,
                bit_depth: self.bit_depth,
                frame_rate: self.frame_rate,
                cu_qp_delta: brc,
            };
            let mut sets = headers::vps(&stream);
            sets.extend(headers::sps(&stream));
            sets.extend(headers::pps(&stream));
            hdrs.push(Header { bits: sets.len() * 8, data: sets, slice: false });
        }
        let poc = self.since_idr as i32;
        let reference_intra = self.since_idr == 1;
        let temporal_mvp = !intra && !reference_intra;
        let (slice_data, slice_bits) = headers::slice_header(intra, self.since_idr, qp as i32, temporal_mvp);
        hdrs.push(Header { data: slice_data, bits: slice_bits, slice: true });
        let settings = FrameSettings {
            intra,
            qp,
            poc,
            reference_poc: poc - 1,
            temporal_mvp,
            reference_intra,
            collocated_from_l0: true,
            headers: &hdrs,
        };
        let layout = self.layout;
        let current = self.reconstruction()?;
        let previous = self.previous.take();
        let res = self.submit_surface(&source, &layout, &settings, &current, (!intra).then_some(previous.as_ref()).flatten());
        match res {
            Ok(pending) => {
                self.previous = Some(current);
                self.since_idr += 1;
                if self.since_idr >= self.keyint {
                    self.since_idr = 0;
                }
                Ok(pending)
            }
            Err(e) => {
                self.previous = previous;
                Err(e)
            }
        }
    }

    /// Encodes one standalone NV12 frame and returns its HEVC Annex B access unit.
    pub fn encode(&mut self, nv12: &[u8]) -> Result<Vec<u8>> {
        let pending = self.submit(nv12)?;
        self.finish(pending)
    }

    /// Encodes one frame as `settings` say, with the headers given put in
    /// front: into `current`, predicting from `previous` (which an intra
    /// frame does not need). Returns the stream written.
    pub fn encode_stateless(&mut self, nv12: &[u8], settings: &FrameSettings, current: &Reconstruction, previous: Option<&Reconstruction>) -> Result<Vec<u8>> {
        let source = self.upload(nv12)?;
        let layout = self.layout;
        let pending = self.submit_surface(&source, &layout, settings, current, previous)?;
        self.finish_with(pending, |map, count| {
            let mut stream = vec![0u8; count];
            map.read(0, &mut stream)?;
            Ok(stream)
        })
    }

    /// Queues one frame directly from a Y-tiled NV12/P010 GPU buffer `source`
    /// laid out as `source_layout`, predicting from a single `previous`
    /// reconstruction (in both lists), without waiting for the GPU.
    pub fn submit_surface(
        &mut self,
        source: &Bo,
        source_layout: &Nv12Layout,
        settings: &FrameSettings,
        current: &Reconstruction,
        previous: Option<&Reconstruction>,
    ) -> Result<Pending> {
        let one = previous.map(|r| [Reference { reconstruction: r, poc: settings.reference_poc, intra: settings.reference_intra }]);
        let refs: &[Reference] = match &one {
            Some(a) => a,
            None => &[],
        };
        self.submit_surface_refs(source, source_layout, settings, current, refs, refs)
    }

    /// Queues one frame directly from a Y-tiled NV12/P010 GPU buffer `source`
    /// with explicit L0 and L1 reference lists (supporting true bi-directional
    /// B-frames and multi-reference prediction), without waiting for the GPU.
    pub fn submit_surface_refs<'r>(
        &mut self,
        source: &Bo,
        source_layout: &Nv12Layout,
        settings: &FrameSettings,
        current: &Reconstruction,
        l0: &[Reference<'r>],
        l1: &[Reference<'r>],
    ) -> Result<Pending> {
        if !(1..=51).contains(&settings.qp) {
            return Err(Error::Invalid("HEVC quantiser"));
        }
        let intra = settings.intra;
        let (l0, l1) = if intra {
            (&[][..], &[][..])
        } else {
            if l0.is_empty() || l1.is_empty() {
                return Err(Error::Invalid("predicted frame without a reference"));
            }
            (l0, l1)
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

        // Deduplicate references into HCP's 8 reference slots (`0..8`) and
        // record `(slot, delta_poc)` for each list entry.
        let mut unique_refs: Vec<Reference<'r>> = Vec::new();
        let mut slot_of = |r: Reference<'r>| -> u8 {
            if let Some(i) = unique_refs.iter().position(|u| std::ptr::eq(u.reconstruction, r.reconstruction)) {
                i as u8
            } else {
                let i = unique_refs.len();
                if i < 8 {
                    unique_refs.push(r);
                    i as u8
                } else {
                    0
                }
            }
        };
        let byte_delta = |poc: i32, ref_poc: i32| poc.wrapping_sub(ref_poc).clamp(-128, 127) as i8;
        let l0_entries: Vec<(u8, i8)> = l0.iter().take(15).map(|&r| (slot_of(r), byte_delta(settings.poc, r.poc))).collect();
        let l1_entries: Vec<(u8, i8)> = l1.iter().take(15).map(|&r| (slot_of(r), byte_delta(settings.poc, r.poc))).collect();

        let low_delay = intra || l0.iter().chain(l1.iter()).all(|r| r.poc < settings.poc);
        let true_b = !intra && !low_delay;
        let col_from_l0 = settings.collocated_from_l0 || l1.is_empty();
        let (col_ref, col_slot) = if intra {
            (None, 0u8)
        } else if col_from_l0 {
            (Some(l0[0]), l0_entries[0].0)
        } else {
            (Some(l1[0]), l1_entries[0].0)
        };

        let output = self.dev.create_bo(2 * self.layout.size() + RECORDS_START)?;
        let status = self.dev.create_bo(4096)?;
        let qp = settings.qp;
        let ten_bit = self.bit_depth > 8;
        let (coded_w, coded_h) = self.coded;
        let (l, q, e, s) = (self.layout, self.quarter, self.eighth, *source_layout);
        let by_qp = if intra { &tables::BY_QP_INTRA[qp as usize] } else { &tables::BY_QP_PREDICTED[qp as usize] };
        let extent = (coded_h - 1) << 16 | (coded_w - 1);

        // Build CMD1, HCP_PIC_STATE, CMD2, HCP_SLICE_STATE, and headers once:
        // emitted inline for CQP, or placed into `slbb_in` for HuC BRC to patch.
        let mut cmd1 = if intra { tables::CMD1_INTRA } else { tables::CMD1_PREDICTED };
        cmd1[14] = by_qp[0];
        let mut pic_state = if intra { tables::PIC_STATE_INTRA } else { tables::PIC_STATE_PREDICTED };
        pic_state[1] = (pic_state[1] & 0x8000) | (coded_h / 8 - 1) << 16 | (coded_w / 8 - 1);
        pic_state[19] = (pic_state[19] & !0xff00) | qp << 8;
        if ten_bit {
            // bit_depth_luma_minus8 = 2 (bits 25:24), bit_depth_chroma_minus8 = 2 (bits 29:28)
            pic_state[5] = 0x1200_4800;
            pic_state[6] = 0x9000;
            pic_state[35] = 0x0220_0000;
        }
        let mut cmd2 = if intra { tables::CMD2_INTRA } else { tables::CMD2_PREDICTED };
        cmd2[1] = extent;
        (cmd2[6], cmd2[26], cmd2[27]) = (by_qp[1], by_qp[2], by_qp[3]);
        if !intra {
            let byte = |v: i32| v.clamp(-128, 127) as u8 as u32;
            let n = byte(settings.poc);
            let d0 = l0_entries[0].1 as u8 as u32;
            let d1 = l1_entries[0].1 as u8 as u32;
            let d2 = l0_entries.get(1).map_or(n, |e| e.1 as u8 as u32);
            let d3 = l0_entries.get(2).map_or(n, |e| e.1 as u8 as u32);
            let d4 = l1_entries.get(1).map_or(n, |e| e.1 as u8 as u32);
            let d5 = l1_entries.get(2).map_or(n, |e| e.1 as u8 as u32);
            cmd2[3] = d0 | d1 << 8 | d2 << 16 | d3 << 24;
            cmd2[4] = (cmd2[4] & 0xffff_0000) | d4 | d5 << 8;
            if true_b {
                // Gen12 VDEnc bi-directional B-frame mode (captured from iHD).
                cmd2[2] = 0x4065_aff3;
                cmd2[7] = 0x0006_2003;
                cmd2[8] = 0x5455_5555;
                cmd2[9] = 0x4384_5555;
                cmd2[11] = 0x8107_0700;
                cmd2[17] = 0x0000_2710;
            }
        }
        let mut slice_state = if intra { tables::SLICE_STATE_INTRA } else { tables::SLICE_STATE_PREDICTED };
        let temporal = !intra && settings.temporal_mvp && !col_ref.is_some_and(|r| r.intra);
        slice_state[3] = (slice_state[3] & 0x1f) | qp << 6 | (temporal as u32) << 5;
        if !intra {
            // Update LowDelayMode (bit 14), CollocatedFromL0 (bit 15), and CollocatedRefIdx (bits 28:26).
            slice_state[4] &= !(1 << 14 | 1 << 15 | 7 << 26);
            slice_state[4] |= (low_delay as u32) << 14 | (col_from_l0 as u32) << 15 | (col_slot as u32 & 7) << 26;
        }
        (slice_state[9], slice_state[10]) = (by_qp[4], by_qp[5]);

        let brc_frame = if let Some(brc) = &self.brc {
            // In BRC mode ffmpeg sets `cu_qp_delta_enabled_flag = 1` and
            // `diff_cu_qp_delta_depth = 3` in the PPS; mirror that in HCP_PIC_STATE dw4.
            pic_state[4] |= 0xe0;
            cmd2[16] = 0x0f00_0000 | ((brc.params.max_qp as u32) << 8) | (brc.params.min_qp as u32);
            let mut slbb_bytes = vec![0u8; 8192];
            let write_words = |buf: &mut [u8], byte_off: usize, words: &[u32]| {
                for (i, &w) in words.iter().enumerate() {
                    let at = byte_off + i * 4;
                    buf[at..at + 4].copy_from_slice(&w.to_le_bytes());
                }
            };
            // +0x00: HCP_PIPE_MODE_SELECT (0x1e05 = BRC enabled) + MI_BB_END
            write_words(&mut slbb_bytes, 0x00, &[MFX_WAIT, header(0x7380_0000, 7), 0x1e05, 0, 0, 0, 0, 0, MFX_WAIT, 0x0500_0000]);
            // +0x28: VDENC_CMD1 (31 dw) + HCP_PIC_STATE (41 dw) + VDENC_CMD2 (51 dw) + MI_BB_END (1 dw)
            write_words(&mut slbb_bytes, SLBB_PIC_OFF, &cmd1);
            write_words(&mut slbb_bytes, SLBB_PIC_OFF + cmd1.len() * 4, &pic_state);
            write_words(&mut slbb_bytes, SLBB_PIC_OFF + (cmd1.len() + pic_state.len()) * 4, &cmd2);
            write_words(&mut slbb_bytes, SLBB_PIC_OFF + (cmd1.len() + pic_state.len() + cmd2.len()) * 4, &[0x0500_0000]);
            // +0x218: HCP_SLICE_STATE + HCP_PAK_INSERT_OBJECT (headers) + VDENC_WEIGHTSOFFSETS_STATE + MI_BB_END
            let mut slice_words = Vec::with_capacity(64);
            slice_words.extend_from_slice(&slice_state);
            const LAST_HEADER: u32 = 1 << 2;
            const ESCAPE: u32 = 1 << 3;
            for h in settings.headers {
                let flags = if h.slice { LAST_HEADER | ESCAPE | (h.bits.div_ceil(8) as u32).min(15) << 4 } else { 0 };
                push_insert(&mut slice_words, &h.data, h.bits, flags);
            }
            slice_words.extend_from_slice(&[header(0x7088_0000, 3), 0x1_0001, 0x1_0001, 0x0500_0000]);
            let slbb_end = SLBB_SLICE_OFF + slice_words.len() * 4;
            if slbb_end > slbb_bytes.len() {
                return Err(Error::Invalid("HEVC headers exceed HuC 2nd-level batch buffer"));
            }
            write_words(&mut slbb_bytes, SLBB_SLICE_OFF, &slice_words);

            let slbb_in = zeroed_bo(&self.dev, 81920)?;
            slbb_in.map()?.write(0, &slbb_bytes)?;
            let slbb_out = zeroed_bo(&self.dev, 81920)?;

            let init_dmem = if brc.needs_init {
                let bo = zeroed_bo(&self.dev, 4096)?;
                bo.map()?.write(0, &build_hevc_init_dmem(&brc.params, self.size.0, self.size.1, self.bit_depth, self.ip_period))?;
                Some(bo)
            } else {
                None
            };
            let upd_len = (slbb_end.max(0x5d4) as u16) as u32;
            let frame_type = if intra { 2u8 } else if true_b { 1 } else { 0 };
            let ref0_poc = l0.first().filter(|r| !r.intra).map(|r| r.poc);
            let ref1_poc = if true_b { l1.first().filter(|r| !r.intra).map(|r| r.poc) } else { ref0_poc };
            let upd_p0 = zeroed_bo(&self.dev, 4096)?;
            upd_p0.map()?.write(
                0,
                &build_hevc_update_dmem(
                    &brc.params,
                    brc.frame_num + 1,
                    frame_type,
                    settings.poc,
                    ref0_poc,
                    ref1_poc,
                    self.size.0,
                    self.size.1,
                    upd_len,
                    0,
                ),
            )?;
            let upd_p1 = zeroed_bo(&self.dev, 4096)?;
            upd_p1.map()?.write(
                0,
                &build_hevc_update_dmem(
                    &brc.params,
                    brc.frame_num + 1,
                    frame_type,
                    settings.poc,
                    ref0_poc,
                    ref1_poc,
                    self.size.0,
                    self.size.1,
                    upd_len,
                    1,
                ),
            )?;
            Some((init_dmem, upd_p0, upd_p1, slbb_in, slbb_out))
        } else {
            None
        };

        fn put<'a>(b: &mut Batch<'a>, w: &mut [u32], at: usize, bo: &'a Bo, write: bool, attr: Option<u32>) -> Result<()> {
            let [lo, hi] = b.addr(bo, 0, write)?;
            (w[at], w[at + 1]) = (lo, hi);
            if let Some(attr) = attr {
                w[at + 2] = attr;
            }
            Ok(())
        }

        struct PassCtx<'a> {
            intra: bool,
            true_b: bool,
            ten_bit: bool,
            coded: (u32, u32),
            extent: u32,
            l: Nv12Layout,
            q: Nv12Layout,
            e: Nv12Layout,
            s: Nv12Layout,
            by_qp: &'a [u32; 10],
            source: &'a Bo,
            current: &'a Reconstruction,
            unique_refs: &'a [Reference<'a>],
            l0: &'a [Reference<'a>],
            l1: &'a [Reference<'a>],
            col_ref: Option<Reference<'a>>,
            l0_entries: &'a [(u8, i8)],
            l1_entries: &'a [(u8, i8)],
            rows: &'a [Bo; 3],
            columns: &'a [Bo; 3],
            reports: &'a [Bo; 4],
            packing: &'a Bo,
            records: &'a Bo,
            statistics: &'a Bo,
            small: &'a [Bo; 2],
            output: &'a Bo,
            status: &'a Bo,
            cmd1: &'a [u32; 31],
            pic_state: &'a [u32; 41],
            cmd2: &'a [u32; 51],
            slice_state: &'a [u32; 13],
            headers: &'a [Header],
        }

        fn emit_encode_pass<'a>(c: &PassCtx<'a>, b: &mut Batch<'a>, slbb: Option<&'a Bo>) -> Result<()> {
            let (l, q, e, s) = (c.l, c.q, c.e, c.s);
            let (coded_w, coded_h) = c.coded;
            let dims = |width: u32, height: u32| (height - 1) << 18 | (width - 1) << 4;
            let pitch_bits = |pitch: u32| (pitch - 1) << 3 | 3;
            let pipe_mode = if slbb.is_some() { 0x1e05 } else { 0x1c05 };

            b.emit(&[header(0x708b_0000, 2), 2]);
            b.emit(&[header(0x738a_0000, 3), 1, 0]);
            b.emit(&[MFX_WAIT, header(0x7380_0000, 7), pipe_mode, 0, 0, 0, 0, 0, MFX_WAIT]);
            // HCP_SURFACE_STATE: source, reconstruction, references.
            let src_fmt = if c.ten_bit { 0x6800_0000 } else { 0x2000_0000 };
            let rec_fmt = if c.ten_bit { 0x1800_0000 } else { 0x2000_0000 };
            for (id, pitch, chroma_row, fmt) in [
                (1, s.pitch, s.aligned_height, src_fmt),
                (0, l.pitch, l.aligned_height, rec_fmt),
                (5, l.pitch, l.aligned_height, rec_fmt),
            ] {
                b.emit(&[header(0x7381_0000, 5), id << 28 | (pitch - 1), fmt | chroma_row, chroma_row << 16, 0]);
            }

            // HCP_PIPE_BUF_ADDR_STATE.
            let mut w = [0u32; 121];
            w[0] = header(0x7382_0000, 121);
            put(b, &mut w, 1, &c.current.full, true, Some(ATTR_SURFACE))?;
            (w[4], w[6]) = (0x4000, ROWSTORE_CACHE);
            put(b, &mut w, 7, &c.rows[0], true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 10, &c.columns[0], true, Some(ATTR_BUFFER))?;
            w[15] = ROWSTORE_CACHE;
            put(b, &mut w, 16, &c.rows[1], true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 19, &c.columns[1], true, Some(ATTR_SURFACE))?;
            (w[22], w[24]) = (0x14000, ROWSTORE_CACHE);
            put(b, &mut w, 25, &c.rows[2], true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 28, &c.columns[2], true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 31, &c.current.motion, true, Some(ATTR_SURFACE))?;
            for (slot, r) in c.unique_refs.iter().take(8).enumerate() {
                put(b, &mut w, 37 + 2 * slot, &r.reconstruction.full, false, None)?;
                put(b, &mut w, 66 + 2 * slot, &r.reconstruction.motion, false, None)?;
            }
            w[53] = ATTR_BUFFER;
            put(b, &mut w, 54, c.source, false, Some(ATTR_SURFACE))?;
            put(b, &mut w, 57, &c.reports[0], true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 60, &c.reports[1], true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 63, &c.reports[2], true, Some(ATTR_SURFACE))?;
            w[82] = ATTR_SURFACE;
            (w[95], w[97]) = (0x1c000, ROWSTORE_CACHE);
            put(b, &mut w, 98, &c.reports[3], true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 101, c.packing, true, Some(ATTR_BUFFER))?;
            b.emit(&w);

            // HCP_IND_OBJ_BASE_ADDR_STATE: the encoder's block records in, the stream out.
            let mut w = [0u32; 29];
            w[0] = header(0x7383_0000, 29);
            let [lo, hi] = b.addr(c.records, RECORDS_START, true)?;
            (w[6], w[7], w[8]) = (lo, hi, ATTR_SURFACE);
            put(b, &mut w, 9, c.output, true, Some(ATTR_BUFFER))?;
            let [lo, hi] = b.bound(c.output, c.output.size() - RECORDS_START)?;
            (w[12], w[13]) = (lo, hi);
            b.emit(&w);
            for command in tables::FQM.iter() {
                b.emit(command);
            }
            for command in tables::QM.iter() {
                b.emit(command);
            }

            // VDENC_PIPE_MODE_SELECT and its surfaces.
            let vdenc_mode = (if c.ten_bit { 0x0122_a080 } else { 0x0122_8080 }) | if c.true_b { 1 << 18 } else { 0 };
            let vdenc_src_fmt = if c.ten_bit { 0x6870_0000 } else { 0x2070_0000 };
            b.emit(&[header(0x7080_0000, 6), vdenc_mode, 0x002b_030a, 0x0401_0303, 0, 0]);
            b.emit(&[header(0x7081_0000, 6), 0, dims(coded_w, coded_h) | 8, vdenc_src_fmt | pitch_bits(s.pitch), s.aligned_height, s.aligned_height]);
            b.emit(&[header(0x7082_0000, 6), 0, dims(coded_w, coded_h), 0x2000_0000 | pitch_bits(l.pitch), l.aligned_height, l.aligned_height]);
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
            put(b, &mut w, 10, c.source, false, Some(ATTR_SURFACE))?;
            (w[16], w[18]) = (0x1c800, ROWSTORE_CACHE);
            if !c.intra {
                // Up to 3 downscaled (1/8 and 1/4) reference surfaces: L0[0], then
                // L1[0] (for true B), then additional distinct references.
                let mut ds: Vec<&'a Reconstruction> = Vec::with_capacity(3);
                let mut push_ds = |r: &'a Reconstruction| {
                    if ds.len() < 3 && !ds.iter().any(|&p| std::ptr::eq(p, r)) {
                        ds.push(r);
                    }
                };
                if let Some(r) = c.l0.first() {
                    push_ds(r.reconstruction);
                }
                if c.true_b {
                    if let Some(r) = c.l1.first() {
                        push_ds(r.reconstruction);
                    }
                }
                for r in c.l0.iter().skip(1).chain(c.l1.iter()) {
                    push_ds(r.reconstruction);
                }
                for (i, r) in ds.iter().enumerate() {
                    put(b, &mut w, 1 + 3 * i, &r.eighth, false, Some(ATTR_BUFFER))?;
                    put(b, &mut w, 37 + 3 * i, &r.quarter, false, Some(ATTR_BUFFER))?;
                }
                if let Some(col) = c.col_ref {
                    put(b, &mut w, 19, &col.reconstruction.motion, false, Some(ATTR_BUFFER))?;
                }
                // FwdRef0/1/2 at dw22, dw25, dw28; BwdRef0 at dw31.
                for (i, r) in c.l0.iter().take(3).enumerate() {
                    put(b, &mut w, 22 + 3 * i, &r.reconstruction.full, false, Some(ATTR_BUFFER))?;
                }
                if c.true_b {
                    if let Some(r) = c.l1.first() {
                        put(b, &mut w, 31, &r.reconstruction.full, false, Some(ATTR_BUFFER))?;
                    }
                }
            } else {
                put(b, &mut w, 19, &c.current.motion, true, Some(ATTR_BUFFER))?;
            }
            put(b, &mut w, 34, c.statistics, true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 46, c.records, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 49, &c.current.eighth, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 52, &c.current.quarter, true, Some(ATTR_BUFFER))?;
            w[61] = 0xc0;
            put(b, &mut w, 62, &c.small[0], true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 65, &c.small[1], true, None)?;
            b.emit(&w);

            if let Some(slbb_bo) = slbb {
                brc::emit_bb_start_2nd(b, slbb_bo, SLBB_PIC_OFF as u64)?;
            } else {
                b.emit(c.cmd1);
                b.emit(c.pic_state);
                b.emit(c.cmd2);
            }
            let rdoq = match (c.ten_bit, c.intra) {
                (true, true) => &tables::RDOQ10_INTRA,
                (true, false) => &tables::RDOQ10_PREDICTED,
                (false, true) => &tables::RDOQ_INTRA,
                (false, false) => &tables::RDOQ_PREDICTED,
            };
            b.emit(rdoq);
            if !c.intra {
                // HCP_REF_IDX_STATE for list 0 and list 1.
                for (list, entries) in [(0u32, c.l0_entries), (1u32, c.l1_entries)] {
                    let mut w = [0u32; 18];
                    w[0] = header(0x7392_0000, 18);
                    w[1] = list | ((entries.len().saturating_sub(1) as u32 & 0xf) << 1);
                    for (i, &(slot, dist)) in entries.iter().take(15).enumerate() {
                        w[2 + i] = (dist as u8 as u32) | ((slot as u32 & 7) << 8) | (1 << 15);
                    }
                    b.emit(&w);
                }
            }
            if let Some(slbb_bo) = slbb {
                brc::emit_bb_start_2nd(b, slbb_bo, SLBB_SLICE_OFF as u64)?;
            } else {
                b.emit(c.slice_state);
                const LAST_HEADER: u32 = 1 << 2;
                const ESCAPE: u32 = 1 << 3;
                for h in c.headers {
                    let flags = if h.slice { LAST_HEADER | ESCAPE | (h.bits.div_ceil(8) as u32).min(15) << 4 } else { 0 };
                    insert(b, &h.data, h.bits, flags);
                }
                b.emit(&[header(0x7088_0000, 3), 0x1_0001, 0x1_0001]);
            }

            let mut w = if c.intra { tables::WALKER_INTRA } else { tables::WALKER_PREDICTED };
            w[2] = coded_w.div_ceil(64) << 16 | coded_h.div_ceil(64);
            w[5] = c.extent;
            w[12..16].copy_from_slice(&c.by_qp[6..10]);
            b.emit(&w);
            b.emit(&[header(0x7780_0000, 2), 0x2_001a]);
            b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
            b.emit(&[header(0x7780_0000, 2), 0x1_0011]);
            b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
            brc::emit_store_reg(b, STREAM_BYTES_REG, c.status, 0)?;
            Ok(())
        }

        let pctx = PassCtx {
            intra,
            true_b,
            ten_bit,
            coded: self.coded,
            extent,
            l,
            q,
            e,
            s,
            by_qp,
            source,
            current,
            unique_refs: &unique_refs,
            l0,
            l1,
            col_ref,
            l0_entries: &l0_entries,
            l1_entries: &l1_entries,
            rows: &self.rows,
            columns: &self.columns,
            reports: &self.reports,
            packing: &self.packing,
            records: &self.records,
            statistics: &self.statistics,
            small: &self.small,
            output: &output,
            status: &status,
            cmd1: &cmd1,
            pic_state: &pic_state,
            cmd2: &cmd2,
            slice_state: &slice_state,
            headers: settings.headers,
        };

        let mut batch = Batch::new();
        let b = &mut batch;
        b.emit(&[0x1d << 23, 0x0300_0300]); // wake the power wells of both pipelines
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);

        if let (Some(brc), Some((init_dmem, upd_p0, upd_p1, slbb_in, slbb_out))) = (self.brc.as_ref(), brc_frame.as_ref()) {
            if let Some(init_bo) = init_dmem {
                brc::emit_huc(b, HUC_FW_HEVC_BRC_INIT, init_bo, 0xc0, &[(0, &brc.history, true)])?;
            }
            let const_bo = if intra { &brc.const_intra } else { &brc.const_inter };
            let huc_surfaces = [
                (0, &brc.history, true),
                (1, &self.statistics, true),
                (2, &self.reports[3], true),
                (3, slbb_in, false),
                (4, const_bo, false),
                (5, slbb_out, true),
                (6, &brc.scratch6, true),
                (7, &self.reports[1], true),
                (8, &brc.bytecount, true),
                (9, &brc.scratch9, true),
                (10, &brc.scratch10, true),
                (11, &brc.scratch11, true),
                (15, &brc.dmem_out, true),
            ];
            // Pass 0: HuC BRC Update + HCP/VDEnc encode + store bitstream byte count
            // into `brc.bytecount` (reg[8]), then run Pass 1 HuC Update so HuC records
            // this frame's actual byte count into `brc.history` for subsequent frames.
            brc::emit_huc(b, HUC_FW_HEVC_BRC_UPDATE, upd_p0, 0xc0, &huc_surfaces)?;
            emit_encode_pass(&pctx, b, Some(slbb_out))?;
            brc::emit_store_reg(b, STREAM_BYTES_REG, &brc.bytecount, 0)?;
            b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
            brc::emit_huc(b, HUC_FW_HEVC_BRC_UPDATE, upd_p1, 0xc0, &huc_surfaces)?;
        } else {
            emit_encode_pass(&pctx, b, None)?;
        }

        batch.submit(&self.dev, &self.ctx)?;
        if let Some(brc) = &mut self.brc {
            brc.needs_init = false;
            brc.frame_num = brc.frame_num.wrapping_add(1);
        }
        Ok(Pending { output, status })
    }
}

fn zeroed_bo(dev: &Device, size: u64) -> Result<Bo> {
    let bo = dev.create_bo(size)?;
    let zeros = vec![0u8; size as usize];
    bo.map()?.write(0, &zeros)?;
    Ok(bo)
}

fn build_hevc_init_dmem(p: &BrcParams, width: u32, height: u32, bit_depth: u8, ip_period: u32) -> [u8; 192] {
    let mut d = [0u8; 192];
    let fps_int = (p.frame_rate.0 / p.frame_rate.1).max(1);
    let max_frame = ((width as u64 * height as u64 * 3 / 4).clamp(65536, 2_000_000)) as u32;
    brc::put_u32(&mut d, 0x04, max_frame);
    brc::put_u32(&mut d, 0x08, p.init_fullness);
    brc::put_u32(&mut d, 0x0c, p.buf_size);
    brc::put_u32(&mut d, 0x10, p.target_bitrate);
    brc::put_u32(&mut d, 0x14, p.max_bitrate);
    brc::put_u32(&mut d, 0x1c, p.frame_rate.0);
    brc::put_u32(&mut d, 0x20, p.frame_rate.1);
    let ip = ip_period.max(1);
    let (gop_p, gop_b, b_flag) = if ip > 1 {
        let gp = (p.keyint / ip).max(1);
        let gb = gp * (ip - 1);
        (gp, gb, 1u32)
    } else {
        (p.keyint.saturating_sub(1), 0, 0)
    };
    brc::put_u32(&mut d, 0x2c, (gop_p << 16) | if p.is_vbr { 2 } else { 1 });
    brc::put_u32(&mut d, 0x30, (width << 16) | (gop_b & 0xffff));
    brc::put_u32(&mut d, 0x34, height);
    brc::put_u32(&mut d, 0x38, ((p.max_qp as u32) << 24) | ((p.min_qp as u32) << 16));
    let bd = bit_depth as u32;
    brc::put_u32(&mut d, 0x3c, (bd << 16) | (bd << 8) | b_flag);
    for (i, &w) in brc::dev_thresh(p.buf_size, p.max_bitrate).iter().enumerate() {
        brc::put_u32(&mut d, 0x44 + i * 4, w);
    }
    brc::put_u32(&mut d, 0x5c, 0x7850_3c28);
    brc::put_u32(&mut d, 0x60, 0x7850_3c23);
    brc::put_u32(&mut d, 0x64, 0x735a_3c28);
    brc::put_u32(&mut d, 0x6c, 0x0000_1820);
    brc::put_u32(&mut d, 0x70, 0x0804_0000);
    brc::put_u32(&mut d, 0x74, 0x1814_100c);
    brc::put_u32(&mut d, 0x78, 0x0c08_041c);
    brc::put_u32(&mut d, 0x7c, 0x1c18_1410);
    brc::put_u32(&mut d, 0x80, 0x100c_0804);
    brc::put_u32(&mut d, 0x84, 0x001c_1814);
    brc::put_u32(&mut d, 0x88, 0x0200_0000);
    brc::put_u32(&mut d, 0x8c, 1);
    brc::put_u32(&mut d, 0x94, fps_int);
    brc::put_u32(&mut d, 0x98, 0x78);
    brc::put_u32(&mut d, 0x9c, max_frame);
    brc::put_u32(&mut d, 0xa8, 0x0100);
    brc::put_u32(&mut d, 0xac, 0x0101);
    d
}

#[allow(clippy::too_many_arguments)]
fn build_hevc_update_dmem(
    p: &BrcParams,
    frame_num: u32,
    frame_type: u8,
    poc: i32,
    ref0_poc: Option<i32>,
    ref1_poc: Option<i32>,
    width: u32,
    height: u32,
    slbb_size: u32,
    pass: u8,
) -> [u8; 192] {
    let mut d = [0u8; 192];
    brc::put_u32(&mut d, 0x00, p.init_fullness);
    brc::put_u32(&mut d, 0x04, frame_num);
    brc::put_u32(&mut d, 0x48, 0x0032_000a);
    brc::put_u32(&mut d, 0x4c, 0x0096_0064);
    brc::put_u32(&mut d, 0x50, slbb_size << 16);
    brc::put_u32(&mut d, 0x54, (0x0148 << 16) | 0x00a4);
    brc::put_u32(&mut d, 0x58, (0xffff << 16) | (SLBB_PIC_OFF as u32));
    let cur_p = ((poc as u32) & 0x3f) << 10;
    let r0_p = ref0_poc.map_or(0, |r| ((r as u32) & 0x3f) << 10);
    let r1_p = ref1_poc.map_or(0, |r| ((r as u32) & 0x3f) << 10);
    brc::put_u32(&mut d, 0x5c, (r0_p << 16) | cur_p);
    brc::put_u32(&mut d, 0x60, r1_p);
    let ctbs = width.div_ceil(64) * height.div_ceil(64);
    let cu_scale = (ctbs / 7).clamp(30, 120);
    brc::put_u32(&mut d, 0x68, ((frame_type as u32) << 24) | (1 << 16) | cu_scale);
    brc::put_u32(&mut d, 0x6c, 0x1e01_0101);
    brc::put_u32(&mut d, 0x70, 0x4b28_0200);
    brc::put_u32(&mut d, 0x74, 0xa07d_6761);
    brc::put_u32(&mut d, 0x78, 0x0301_0100);
    brc::put_u32(&mut d, 0x7c, 0x0528_0102);
    brc::put_u32(&mut d, 0x80, 0xfd01_0305);
    brc::put_u32(&mut d, 0x84, 0x0100_fffe);
    brc::put_u32(&mut d, 0x88, 0x6000_0302);
    brc::put_u32(&mut d, 0x8c, 0x0000_40c0 | ((pass as u32) << 16));
    brc::put_u32(&mut d, 0x9c, 0x0600_0000);
    brc::put_u32(&mut d, 0xa4, 0x0000_fb04);
    d
}

/// Appends one `HCP_PAK_INSERT_OBJECT` command to `words`.
fn push_insert(words: &mut Vec<u32>, data: &[u8], bits: usize, flags: u32) {
    let nwords = bits.div_ceil(32);
    let in_last = bits - (nwords - 1) * 32;
    words.push(header(0x73a2_0000, nwords as u32 + 2));
    words.push(flags | (in_last as u32) << 8);
    for chunk in data[..bits.div_ceil(8)].chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        words.push(u32::from_le_bytes(word));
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

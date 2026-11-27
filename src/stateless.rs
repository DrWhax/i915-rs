//! Decoding one picture at a time from parameters the caller has already
//! parsed and with references the caller manages: what a "stateless" decode
//! interface such as VA-API hands a driver. The streaming decoders in
//! [`crate::decoder`] and [`crate::av1dec`] do their own parsing and
//! reference management; this module is for callers that have done both.
//!
//! Everything arriving here is as untrusted as a bitstream: the caller's
//! parameters come from an application's own parser.

use crate::avc::{self, PictureBuffers, Reference, Slice};
use crate::batch::Batch;
use crate::drm::{Bo, Context, Device};
use crate::error::{Error, Result};
use crate::h264::{Pps, SliceHeader, Sps, Structure};
use crate::mfx;
use crate::surface::Nv12Layout;

const TIMEOUT_NS: i64 = 5_000_000_000;
/// Upper bound on the slice data of one picture.
const MAX_PICTURE_BYTES: usize = 64 << 20;

/// A decode target that can later serve as a reference.
pub struct Surface {
    pub layout: Nv12Layout,
    picture: Bo,
    /// Motion vectors of the picture last decoded into it (H.264).
    dmv: Bo,
}

impl Surface {
    /// A surface for pictures of `width` x `height` luma samples, both
    /// rounded up to whole macroblocks.
    pub fn new(dev: &Device, width: u32, height: u32) -> Result<Self> {
        if width == 0 || height == 0 || width > 4096 || height > 4096 {
            return Err(Error::Unsupported("surface size"));
        }
        let (width, height) = (width.next_multiple_of(16), height.next_multiple_of(16));
        let layout = Nv12Layout::new(width, height);
        // 64 bytes per macroblock; the hardware lays rows out in pairs.
        let dmv_size = (width / 16 * (height / 16).next_multiple_of(2) * 64) as u64;
        Ok(Self { layout, picture: dev.create_bo(layout.size())?, dmv: dev.create_bo(dmv_size)? })
    }

    /// The buffer holding the picture, Y-tiled NV12 as `layout` describes.
    pub fn picture(&self) -> &Bo {
        &self.picture
    }

    /// The top-left `width` x `height` samples as NV12 (rows of luma, then
    /// rows of interleaved chroma), or None if the surface is smaller.
    pub fn read_nv12(&self, width: u32, height: u32) -> Result<Option<Vec<u8>>> {
        let (Some(right), Some(bottom)) = (self.layout.width.checked_sub(width), self.layout.height.checked_sub(height))
        else {
            return Ok(None);
        };
        let mut out = Vec::new();
        let map = self.picture.map()?;
        let read = |at: usize, into: &mut [u8]| map.read(at, into);
        let crop = [0, right, 0, bottom];
        let done = self.layout.detile(self.picture.size(), read, crop, 1, &mut crate::surface::Detile::default(), &mut out)?;
        Ok(done.then_some(out))
    }
}

/// A reference frame for the picture being decoded.
pub struct H264Reference<'a> {
    pub surface: &'a Surface,
    /// Top and bottom field order counts; 0 for a field not decoded.
    pub poc: [i32; 2],
    /// Identifies the surface among the references of this picture.
    pub id: u16,
}

/// An entry of a slice's reference list: an index into the picture's
/// references, which part of that frame it is, and whether it is long-term.
#[derive(Clone, Copy)]
pub struct H264ListEntry {
    pub reference: u8,
    pub structure: Structure,
    pub long_term: bool,
}

pub struct H264Slice<'a> {
    /// The slice NAL unit, from its header byte on, without a start code.
    pub nal: &'a [u8],
    /// Its final reference lists 0 and 1, each as long as the slice's
    /// active reference count for that list.
    pub lists: [Vec<H264ListEntry>; 2],
}

/// Decodes one H.264 picture (a frame or a field) into `target`.
///
/// `sps` and `pps` carry what the caller knows of the parameter sets; the
/// slice headers are parsed here, from the slice data itself. The default
/// reference counts of the picture parameter set, which a stateless
/// interface does not pass on, are taken from the lengths of each slice's
/// lists: where a slice header does not override them, they are the same.
#[allow(clippy::too_many_arguments)]
pub fn decode_h264(
    dev: &Device,
    ctx: &Context,
    sps: &Sps,
    pps: &Pps,
    target: &Surface,
    poc: [i32; 2],
    references: &[H264Reference],
    slices: &[H264Slice],
) -> Result<()> {
    decode_h264_inner(dev, ctx, sps, pps, target, poc, references, slices, false)
}

/// Like [`decode_h264`], but returns as soon as the batch is queued on the
/// video engine without waiting for it to finish.
#[allow(clippy::too_many_arguments)]
pub fn decode_h264_async(
    dev: &Device,
    ctx: &Context,
    sps: &Sps,
    pps: &Pps,
    target: &Surface,
    poc: [i32; 2],
    references: &[H264Reference],
    slices: &[H264Slice],
) -> Result<()> {
    decode_h264_inner(dev, ctx, sps, pps, target, poc, references, slices, true)
}

#[allow(clippy::too_many_arguments)]
fn decode_h264_inner(
    dev: &Device,
    ctx: &Context,
    sps: &Sps,
    pps: &Pps,
    target: &Surface,
    poc: [i32; 2],
    references: &[H264Reference],
    slices: &[H264Slice],
    pipelined: bool,
) -> Result<()> {
    let layout = Nv12Layout::new(sps.width_mbs * 16, sps.height_mbs() * 16);
    if target.layout != layout || references.iter().any(|r| r.surface.layout != layout) {
        return Err(Error::Invalid("a surface does not have the size of the picture"));
    }
    if references.len() > 16 {
        return Err(Error::Invalid("more than 16 reference frames"));
    }
    if slices.iter().map(|s| s.nal.len()).sum::<usize>() > MAX_PICTURE_BYTES {
        return Err(Error::Invalid("picture too large"));
    }

    let mut headers = Vec::with_capacity(slices.len());
    for slice in slices {
        let mut pps = pps.clone();
        let count = |list: &Vec<H264ListEntry>| u8::try_from(list.len().clamp(1, 32)).unwrap_or(32);
        pps.num_ref_idx_default = [count(&slice.lists[0]), count(&slice.lists[1])];
        headers.push(SliceHeader::parse(slice.nal, |_| Some((sps, &pps)))?);
    }
    let first = headers.first().ok_or(Error::Invalid("picture without slices"))?;

    let refs: Vec<Reference> = references
        .iter()
        .map(|r| Reference { surface: &r.surface.picture, dmv: &r.surface.dmv, poc: r.poc, id: r.id })
        .collect();

    let mut data = Vec::new();
    let mut built = Vec::with_capacity(slices.len());
    for (slice, header) in slices.iter().zip(&headers) {
        let entries = |list: &Vec<H264ListEntry>| -> Result<Vec<u8>> {
            list.iter()
                .map(|e| {
                    if (e.reference as usize) < references.len() {
                        Ok(avc::ref_entry(e.reference, e.structure, e.long_term))
                    } else {
                        Err(Error::Invalid("reference list names a frame that was not given"))
                    }
                })
                .collect()
        };
        built.push(Slice {
            header,
            offset: data.len() as u32,
            len: slice.nal.len() as u32,
            ref_lists: [entries(&slice.lists[0])?, entries(&slice.lists[1])?],
        });
        data.extend_from_slice(slice.nal);
    }
    let bitstream = dev.create_bo(data.len().max(1) as u64)?;
    bitstream.map()?.write(0, &data)?;

    let dmv_unused = dev.create_bo(target.dmv.size())?;
    let deblock_rows = if sps.frame_mbs_only { None } else { Some(dev.create_bo(sps.width_mbs as u64 * 256)?) };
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
    // As the hardware wants them: a top field gives its count twice.
    let poc = match first.structure {
        Structure::Top => [poc[0]; 2],
        _ => poc,
    };
    avc::build_picture(&mut batch, sps, pps, poc, &refs, &built, &bufs, &layout)?;
    mfx::flush(&mut batch, 0);
    mfx::flush(&mut batch, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    if pipelined {
        batch.submit(dev, ctx)
    } else {
        batch.run(dev, ctx, TIMEOUT_NS)
    }
}

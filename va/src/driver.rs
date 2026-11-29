//! The driver proper, in safe Rust: configurations, surfaces, buffers,
//! images, and turning a picture's VA parameter buffers into a decode.
//!
//! Everything an application passes in is treated as hostile input: sizes are
//! checked, identifiers are looked up, and the picture parameters go through
//! the same validation as a bitstream would (slice headers are parsed here,
//! from the slice data, rather than believed).

#![allow(non_upper_case_globals)]

use crate::ffi;
use crate::mem::{read, Shared};
use i915_rs::av1::frame::FilmGrain;
use i915_rs::av1dec::{Av1Decoder, Decoded, StatelessTile};
use i915_rs::drm::{Bo, Context, Device, Map, Waiter};
use i915_rs::h264::{Pps, ScalingLists, Sps, Structure};
use i915_rs::sfc::{self, Output, Scratch};
use i915_rs::stateless::{self, H264ListEntry, H264Reference, H264Slice, Surface};
use i915_rs::surface::{Detile, Nv12Layout, TileWrite};
use std::collections::HashMap;
use std::rc::Rc;

/// The one entry point each profile has: decoding, or processing.
pub fn entrypoint_of(profile: ffi::VAProfile) -> ffi::VAEntrypoint {
    if profile == PROCESSING {
        ffi::VAEntrypoint_VAEntrypointVideoProc
    } else {
        ffi::VAEntrypoint_VAEntrypointVLD
    }
}

/// The entry point for encoding, for the profiles that have one.
pub fn encode_entrypoint_of(profile: ffi::VAProfile) -> Option<ffi::VAEntrypoint> {
    if profile == ffi::VAProfile_VAProfileH264High
        || profile == ffi::VAProfile_VAProfileHEVCMain
        || profile == ffi::VAProfile_VAProfileHEVCMain10
        || profile == ffi::VAProfile_VAProfileVP9Profile0
    {
        Some(ffi::VAEntrypoint_VAEntrypointEncSliceLP)
    } else if profile == ffi::VAProfile_VAProfileJPEGBaseline {
        Some(ffi::VAEntrypoint_VAEntrypointEncPicture)
    } else {
        None
    }
}

/// A VA status code other than success.
pub type Status = u32;
pub type Outcome<T> = Result<T, Status>;

/// The pseudo-profile of video processing (scaling and format conversion).
pub const PROCESSING: ffi::VAProfile = ffi::VAProfile_VAProfileNone;

pub const PROFILES: [ffi::VAProfile; 13] = [
    ffi::VAProfile_VAProfileHEVCMain10,
    ffi::VAProfile_VAProfileHEVCMain,
    ffi::VAProfile_VAProfileVP9Profile0,
    ffi::VAProfile_VAProfileVP9Profile2,
    PROCESSING,
    ffi::VAProfile_VAProfileH264ConstrainedBaseline,
    ffi::VAProfile_VAProfileH264Main,
    ffi::VAProfile_VAProfileH264High,
    ffi::VAProfile_VAProfileAV1Profile0,
    ffi::VAProfile_VAProfileJPEGBaseline,
    ffi::VAProfile_VAProfileVP8Version0_3,
    ffi::VAProfile_VAProfileMPEG2Simple,
    ffi::VAProfile_VAProfileMPEG2Main,
];
pub const MAX_SIZE: u32 = 4096;
/// Bounds on what an application can make us hold.
const MAX_OBJECTS: usize = 4096;
const MAX_BUFFER_BYTES: usize = 64 << 20;
const MAX_SLICES: usize = 4096;

/// Position in raster order of each coefficient in zigzag order.
const ZIGZAG_4X4: [usize; 16] = [0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15];
const ZIGZAG_8X8: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21,
    28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61,
    54, 47, 55, 62, 63,
];

fn log(what: &str, detail: &dyn std::fmt::Display) {
    if std::env::var_os("VDEC_DEBUG").is_some() {
        eprintln!("i915-rs VA driver: {what}: {detail}");
    }
}

pub struct Buffer {
    pub kind: ffi::VABufferType,
    pub element_size: usize,
    pub elements: usize,
    pub memory: Shared,
    /// Whether the application currently holds a pointer to the memory (`vaMapBuffer`).
    pub mapped: bool,
    /// Whether the application has ever mapped this buffer (used to skip tiling
    /// derived images that were only probed and never written).
    pub was_mapped: bool,
}

enum Encoded {
    H264(i915_rs::h264enc::Pending),
    Hevc(i915_rs::hevcenc::Pending),
    Vp9(i915_rs::vp9enc::Pending),
    Jpeg(i915_rs::legacy::PendingJpeg),
}

impl Encoded {
    fn waiter(&self) -> Option<Waiter> {
        match self {
            Encoded::H264(p) => p.waiter(),
            Encoded::Hevc(p) => p.waiter(),
            Encoded::Vp9(p) => p.waiter(),
            Encoded::Jpeg(p) => p.waiter(),
        }
    }
}

struct PendingEncode {
    source: u32,
    reconstructed: u32,
    coded_buffer: u32,
    job: Encoded,
}

struct Target {
    /// Storage for H.264 pictures, made when first needed.
    h264: Option<Surface>,
    /// The AV1 frame this surface shows, with the film grain to add when it
    /// is read (the decoded frame itself stays free of grain: later frames
    /// predict from it).
    av1: Option<(Decoded, Option<FilmGrain>)>,
    /// The VP9 frame this surface shows.
    vp9: Option<i915_rs::vp9dec::Decoded>,
    /// The HEVC picture this surface shows.
    hevc: Option<i915_rs::hevcdec::Decoded>,
    /// A picture the application uploaded (Y-tiled NV12 or P010 in a GPU buffer, with bit depth 8 or 10), ready to encode.
    upload: Option<(Bo, Nv12Layout, u8)>,
    /// A YUV picture produced by video processing (Y-tiled NV12 or P010, with bit depth 8 or 10).
    processed: Option<(Bo, Nv12Layout, u8)>,
    /// The reconstruction of the frame encoded into this surface.
    reconstruction: Option<Rc<i915_rs::h264enc::Reconstruction>>,
    /// The same for an HEVC frame, with whether it was an intra frame.
    hevc_reconstruction: Option<Rc<(i915_rs::hevcenc::Reconstruction, bool)>>,
    /// The same for a VP9 frame.
    vp9_reconstruction: Option<Rc<i915_rs::vp9enc::Reconstruction>>,
    /// A linear copy of the picture for other devices to import, kept up to
    /// date after every decode once the surface has been exported. (The
    /// hardware decodes into a tiled layout only this GPU's own drivers read.)
    export: Option<Export>,
    /// Set when the picture changed since the export copy was written.
    stale: bool,
    /// Created as an RGB surface: the output of video processing.
    rgb: bool,
    /// Created as a 10-bit (P010) surface.
    ten_bit: bool,
    /// The RGB picture, as plain rows of blue, green, red, alpha, with its
    /// row pitch. The converter writes it in this layout, so it is exported
    /// as it is.
    converted: Option<(Bo, u32)>,
    /// A small number naming this surface to the hardware, which records it
    /// in motion vector buffers: stable for the surface's life and unique
    /// among live surfaces.
    picture_id: u16,
    width: u32,
    height: u32,
}

struct Export {
    buffer: Bo,
    fourcc: u32,
    pitch: usize,
}

/// DRM format modifiers: rows one after another, and Intel's Y tiling.
const LINEAR: u64 = 0;
const Y_TILED: u64 = 1 << 56 | 2;

/// What `vaExportSurfaceHandle` hands out.
pub struct Exported {
    pub fd: std::os::fd::OwnedFd,
    pub fourcc: u32,
    pub width: u32,
    pub height: u32,
    pub pitch: u32,
    /// Byte offset of the chroma plane.
    pub chroma: u32,
    pub size: u32,
    /// The DRM format modifier: how the pixels are arranged in the buffer.
    pub modifier: u64,
}

pub struct Image {
    pub buffer: u32,
    /// The surface the image was derived from, if it was: what the
    /// application writes into it is that surface's picture.
    pub derived: Option<u32>,
    /// NV12, or P010 for 10-bit pictures.
    pub fourcc: u32,
    pub width: u32,
    pub height: u32,
}

/// One slice parameter buffer with its associated slice data buffer.
struct SliceBatch {
    parameters: Vec<u8>,
    data: Option<Rc<[u8]>>,
}

/// A video processing job: which surface to read, how much of it, and any
/// VEBOX / SFC post-processing filters to apply.
#[derive(Clone, Copy)]
pub struct Pipeline {
    pub source: u32,
    /// Width and height of the part to use, from the top-left corner;
    /// the whole picture if not given.
    pub region: Option<(u32, u32)>,
    pub filters: i915_rs::sfc::Filters,
}

#[derive(Clone, Copy)]
struct RcState {
    mode: u32,
    bits_per_second: u32,
    target_percentage: u32,
    buffer_size: u32,
    initial_fullness: u32,
    min_qp: u8,
    max_qp: u8,
    frame_rate: (u32, u32),
    intra_period: u32,
    ip_period: u32,
}

impl Default for RcState {
    fn default() -> Self {
        Self {
            mode: ffi::VA_RC_CQP,
            bits_per_second: 0,
            target_percentage: 100,
            buffer_size: 0,
            initial_fullness: 0,
            min_qp: 0,
            max_qp: 0,
            frame_rate: (30, 1),
            intra_period: 30,
            ip_period: 1,
        }
    }
}

impl RcState {
    fn apply_seq(&mut self, seq: crate::enc::SequenceRc) {
        if seq.intra_period > 0 {
            self.intra_period = seq.intra_period;
        }
        if seq.ip_period > 0 {
            self.ip_period = seq.ip_period;
        }
        if seq.bits_per_second > 0 && self.bits_per_second == 0 {
            self.bits_per_second = seq.bits_per_second;
        }
    }

    fn apply_misc(&mut self, misc: crate::enc::MiscParam) {
        use crate::enc::MiscParam;
        match misc {
            MiscParam::FrameRate { num, den } => self.frame_rate = (num, den),
            MiscParam::RateControl { bits_per_second, target_percentage, min_qp, max_qp } => {
                if bits_per_second > 0 {
                    self.bits_per_second = bits_per_second;
                }
                if target_percentage > 0 {
                    self.target_percentage = target_percentage.min(100);
                }
                self.min_qp = min_qp;
                self.max_qp = max_qp;
            }
            MiscParam::Hrd { initial_fullness, buffer_size } => {
                self.initial_fullness = initial_fullness;
                self.buffer_size = buffer_size;
            }
            MiscParam::Other => {}
        }
    }

    fn rate_control(&self, qp: u32) -> (i915_rs::brc::RateControl, (u32, u32), u32) {
        use i915_rs::brc::RateControl;
        let rc = if self.mode & ffi::VA_RC_CBR != 0 && self.bits_per_second > 0 {
            RateControl::Cbr {
                bitrate: self.bits_per_second,
                buf_size: self.buffer_size,
                init_fullness: self.initial_fullness,
                min_qp: self.min_qp,
                max_qp: self.max_qp,
            }
        } else if self.mode & ffi::VA_RC_VBR != 0 && self.bits_per_second > 0 {
            let target = ((self.bits_per_second as u64) * (self.target_percentage.clamp(1, 100) as u64) / 100) as u32;
            RateControl::Vbr {
                bitrate: target.max(10_000),
                max_bitrate: self.bits_per_second,
                buf_size: self.buffer_size,
                init_fullness: self.initial_fullness,
                min_qp: self.min_qp,
                max_qp: self.max_qp,
            }
        } else {
            RateControl::Cqp(qp)
        };
        (rc, self.frame_rate, self.intra_period.max(1))
    }
}

#[derive(Default)]
struct Picture {
    pipeline: Option<Pipeline>,
    profile: ffi::VAProfile,
    target: Option<u32>,
    parameters: Option<Vec<u8>>,
    matrices: Option<Vec<u8>>,
    huffman: Option<Vec<u8>>,
    probability: Option<Vec<u8>>,
    slices: Vec<SliceBatch>,
    /// Slice data submitted ahead of one or more `VASliceParameterBufferType`
    /// buffers (as Chromium's AV1 `VaapiVideoDecoder` does).
    pending_slice_data: Option<Rc<[u8]>>,
    /// For encoding: the buffers of the picture in the order given, by kind.
    encode: bool,
    /// Coded picture dimensions announced by `vaCreateContext` or the sequence
    /// parameter buffer (may be smaller than a decoded input surface's padded size).
    encode_size: Option<(u32, u32)>,
    /// Rate-control state persisted across frames of an encode context.
    rc: RcState,
    given: Vec<(ffi::VABufferType, Vec<u8>)>,
}

pub struct Driver {
    dev: Device,
    ctx: Context,
    /// Made when the first AV1 picture arrives.
    av1: Option<Av1Decoder>,
    /// Made when the first VP9 picture arrives.
    vp9: Option<i915_rs::vp9dec::Vp9Decoder>,
    /// Made when the first HEVC picture arrives.
    hevc: Option<i915_rs::hevcdec::HevcDecoder>,
    /// Persistent VP8 segmentation buffer state.
    vp8_state: i915_rs::legacy::Vp8State,
    /// Working buffers of the scaler, kept between frames of one size.
    scratch: Option<Scratch>,
    next_id: u32,
    configs: HashMap<u32, ffi::VAProfile>,
    /// The configurations that are for encoding, mapped to their rate-control mode.
    encode_configs: HashMap<u32, u32>,
    /// Made when the first picture to encode arrives, for its size.
    encoder: Option<i915_rs::h264enc::H264Encoder>,
    hevc_encoder: Option<i915_rs::hevcenc::HevcEncoder>,
    vp9_encoder: Option<i915_rs::vp9enc::Vp9Encoder>,
    contexts: HashMap<u32, Picture>,
    surfaces: HashMap<u32, Target>,
    buffers: HashMap<u32, Buffer>,
    /// Set (by `VDEC_VA_LINEAR_EXPORT`) to always export copies in a plain
    /// layout, for consumers that cannot read the tiled one.
    linear_exports: bool,
    /// Working memory for reading pictures back.
    detile: Detile,
    /// Reusable 32-row band buffer for tiling uploaded images into GPU buffers.
    tile_scratch: Vec<u8>,
    /// Large (`>= 64 KiB`) shared buffers kept for reuse so `vaDeriveImage` and
    /// coded buffers avoid per-frame `mmap`/`munmap` and page faults.
    spare_shared: Vec<Shared>,
    /// Asynchronous encode jobs currently in flight on the GPU.
    pending_encodes: Vec<PendingEncode>,
    /// Memory of buffers that were destroyed while mapped (see `bury`).
    graveyard: Vec<Shared>,
    images: HashMap<u32, Image>,
    /// The surface a lone top field was last decoded into, awaiting its
    /// bottom field, with the top field's order count.
    open_top_field: Option<(u32, i32)>,
}

impl Driver {
    pub fn new(device: &str) -> Result<Self, String> {
        let dev = Device::open(device).map_err(|e| format!("cannot open {device}: {e}"))?;
        let ctx = dev.create_context().map_err(|e| format!("cannot create a context on {device}: {e}"))?;
        Ok(Self {
            dev,
            ctx,
            av1: None,
            vp9: None,
            hevc: None,
            vp8_state: i915_rs::legacy::Vp8State::default(),
            scratch: None,
            next_id: 1,
            configs: HashMap::new(),
            encode_configs: HashMap::new(),
            encoder: None,
            hevc_encoder: None,
            vp9_encoder: None,
            contexts: HashMap::new(),
            surfaces: HashMap::new(),
            buffers: HashMap::new(),
            linear_exports: std::env::var_os("VDEC_VA_LINEAR_EXPORT").is_some(),
            detile: Detile::default(),
            tile_scratch: Vec::new(),
            spare_shared: Vec::new(),
            pending_encodes: Vec::new(),
            graveyard: Vec::new(),
            images: HashMap::new(),
            open_top_field: None,
        })
    }

    fn id(&mut self) -> u32 {
        let id = self.next_id;
        // Never zero and never VA_INVALID_ID.
        self.next_id = if id >= 0x7fff_ffff { 1 } else { id + 1 };
        id
    }

    fn full(&self) -> bool {
        self.configs.len() + self.contexts.len() + self.surfaces.len() + self.buffers.len() + self.images.len()
            >= MAX_OBJECTS
    }

    /// True when the kernel driver reports authenticated HuC firmware (enabling CBR/VBR).
    pub fn huc_ready(&self) -> bool {
        self.dev.huc_status()
    }

    pub fn create_config(&mut self, profile: ffi::VAProfile, entrypoint: ffi::VAEntrypoint, rc_mode: u32) -> Outcome<u32> {
        if !PROFILES.contains(&profile) {
            return Err(ffi::VA_STATUS_ERROR_UNSUPPORTED_PROFILE);
        }
        let encode = encode_entrypoint_of(profile) == Some(entrypoint);
        if entrypoint != entrypoint_of(profile) && !encode {
            return Err(ffi::VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT);
        }
        if self.full() {
            return Err(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        }
        let id = self.id();
        self.configs.insert(id, profile);
        if encode {
            self.encode_configs.insert(id, rc_mode);
        }
        Ok(id)
    }

    pub fn config(&self, id: u32) -> Outcome<ffi::VAProfile> {
        self.configs.get(&id).copied().ok_or(ffi::VA_STATUS_ERROR_INVALID_CONFIG)
    }

    pub fn destroy_config(&mut self, id: u32) -> Outcome<()> {
        self.encode_configs.remove(&id);
        self.configs.remove(&id).map(|_| ()).ok_or(ffi::VA_STATUS_ERROR_INVALID_CONFIG)
    }

    pub fn create_surface(&mut self, width: u32, height: u32, rgb: bool, ten_bit: bool) -> Outcome<u32> {
        if width == 0 || height == 0 || width > MAX_SIZE || height > MAX_SIZE {
            return Err(ffi::VA_STATUS_ERROR_INVALID_PARAMETER);
        }
        if self.full() {
            return Err(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        }
        let taken: Vec<u16> = self.surfaces.values().map(|t| t.picture_id).collect();
        let picture_id = (0..0xffffu16).find(|n| !taken.contains(n)).ok_or(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED)?;
        let id = self.id();
        self.surfaces.insert(id, Target { h264: None, av1: None, vp9: None, hevc: None, upload: None, processed: None, reconstruction: None, hevc_reconstruction: None, vp9_reconstruction: None, export: None, stale: false, rgb, ten_bit, converted: None, picture_id, width, height });
        Ok(id)
    }

    pub fn destroy_surface(&mut self, id: u32) -> Outcome<()> {
        self.surfaces.remove(&id).map(|_| ()).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)
    }

    pub fn has_surface(&self, id: u32) -> bool {
        self.surfaces.contains_key(&id)
    }

    /// True if `surface` holds a decoded or processed picture (so `vaDeriveImage`
    /// should populate the image from it; otherwise it is an empty or upload surface).
    pub fn has_picture(&self, id: u32) -> Outcome<bool> {
        let t = self.surfaces.get(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        Ok(t.h264.is_some() || t.av1.is_some() || t.vp9.is_some() || t.hevc.is_some() || t.processed.is_some() || t.converted.is_some())
    }

    pub fn create_context(&mut self, config: u32, width: u32, height: u32) -> Outcome<u32> {
        let profile = self.config(config)?;
        if self.full() {
            return Err(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        }
        let id = self.id();
        let rc_mode = self.encode_configs.get(&config).copied();
        let encode = rc_mode.is_some();
        let encode_size = (encode && width > 0 && height > 0).then_some((width, height));
        let rc = RcState { mode: rc_mode.unwrap_or(ffi::VA_RC_CQP), ..RcState::default() };
        self.contexts.insert(id, Picture { profile, encode, encode_size, rc, ..Picture::default() });
        Ok(id)
    }

    pub fn destroy_context(&mut self, id: u32) -> Outcome<()> {
        self.contexts.remove(&id).map(|_| ()).ok_or(ffi::VA_STATUS_ERROR_INVALID_CONTEXT)
    }

    /// Creates a buffer of `elements` elements of `element_size` bytes,
    /// holding `initial` (cut to fit) or zeros.
    pub fn create_buffer(
        &mut self,
        kind: ffi::VABufferType,
        element_size: usize,
        elements: usize,
        initial: Option<&[u8]>,
    ) -> Outcome<u32> {
        let size = element_size.checked_mul(elements).filter(|&s| s > 0 && s <= MAX_BUFFER_BYTES);
        let size = size.ok_or(ffi::VA_STATUS_ERROR_INVALID_PARAMETER)?;
        if self.full() {
            return Err(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        }
        let memory = match self.spare_shared.iter().position(|s| s.len() == size) {
            Some(i) => {
                let s = self.spare_shared.swap_remove(i);
                if initial.is_none()
                    && kind != ffi::VABufferType_VAImageBufferType
                    && kind != ffi::VABufferType_VAEncCodedBufferType
                {
                    s.zero();
                }
                s
            }
            None => Shared::new(size),
        };
        if let Some(initial) = initial {
            memory.fill(initial);
        }
        let id = self.id();
        self.buffers.insert(id, Buffer { kind, element_size, elements, memory, mapped: false, was_mapped: false });
        Ok(id)
    }

    pub fn buffer(&self, id: u32) -> Outcome<&Buffer> {
        self.buffers.get(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)
    }

    /// Lowers the number of elements in use; the allocation stays as it is.
    pub fn set_elements(&mut self, id: u32, elements: usize) -> Outcome<()> {
        let buffer = self.buffers.get_mut(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
        if elements.checked_mul(buffer.element_size).is_none_or(|bytes| bytes > buffer.memory.len()) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_PARAMETER);
        }
        buffer.elements = elements;
        Ok(())
    }

    pub fn destroy_buffer(&mut self, id: u32) -> Outcome<()> {
        if self.images.values().any(|image| image.buffer == id) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_BUFFER); // goes with its image
        }
        self.pending_encodes.retain(|p| p.coded_buffer != id);
        let buffer = self.buffers.remove(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
        self.bury(buffer);
        Ok(())
    }

    /// Disposes of a buffer. If the application still holds a pointer to its
    /// memory (it destroyed the buffer while it was mapped), the memory is
    /// kept until the driver goes, so that the pointer never dangles.
    fn bury(&mut self, buffer: Buffer) {
        if buffer.mapped {
            self.graveyard.push(buffer.memory);
        } else if buffer.memory.len() >= 65536 && self.spare_shared.len() < 16 {
            self.spare_shared.push(buffer.memory);
        }
    }

    /// Hands out the pointer to a buffer's memory.
    pub fn map_buffer(&mut self, id: u32) -> Outcome<*mut u8> {
        let buffer = self.buffers.get_mut(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
        buffer.mapped = true;
        buffer.was_mapped = true;
        Ok(buffer.memory.as_ptr())
    }

    pub fn unmap_buffer(&mut self, id: u32) -> Outcome<()> {
        self.buffers.get_mut(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?.mapped = false;
        Ok(())
    }

    pub fn begin_picture(&mut self, context: u32, target: u32) -> Outcome<()> {
        if !self.surfaces.contains_key(&target) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_SURFACE);
        }
        let picture = self.contexts.get_mut(&context).ok_or(ffi::VA_STATUS_ERROR_INVALID_CONTEXT)?;
        *picture = Picture { profile: picture.profile, encode: picture.encode, encode_size: picture.encode_size, rc: picture.rc, target: Some(target), ..Picture::default() };
        Ok(())
    }

    /// Takes a copy of each buffer's contents as part of the picture begun.
    pub fn render_picture(&mut self, context: u32, buffers: &[u32]) -> Outcome<()> {
        for &id in buffers {
            let buffer = self.buffers.get(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
            let mut bytes = buffer.memory.snapshot();
            bytes.truncate(buffer.element_size * buffer.elements);
            let kind = buffer.kind;
            let picture = self.contexts.get_mut(&context).ok_or(ffi::VA_STATUS_ERROR_INVALID_CONTEXT)?;
            if picture.target.is_none() {
                return Err(ffi::VA_STATUS_ERROR_OPERATION_FAILED);
            }
            if picture.encode {
                // Kept in order: a packed header's data follows its parameters.
                if picture.given.len() >= MAX_SLICES {
                    return Err(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
                }
                picture.given.push((kind, bytes));
                continue;
            }
            match kind {
                ffi::VABufferType_VAPictureParameterBufferType => picture.parameters = Some(bytes),
                ffi::VABufferType_VAIQMatrixBufferType => picture.matrices = Some(bytes),
                ffi::VABufferType_VAHuffmanTableBufferType => picture.huffman = Some(bytes),
                ffi::VABufferType_VAProbabilityBufferType => picture.probability = Some(bytes),
                ffi::VABufferType_VASliceParameterBufferType => {
                    if picture.slices.len() >= MAX_SLICES {
                        return Err(ffi::VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
                    }
                    let data = picture.pending_slice_data.clone();
                    picture.slices.push(SliceBatch { parameters: bytes, data });
                }
                ffi::VABufferType_VASliceDataBufferType => {
                    let shared: Rc<[u8]> = Rc::from(bytes);
                    // Classic VA-API order: `SliceData` follows `SliceParameter`.
                    // Chromium AV1 order: `SliceData` precedes one or more `SliceParameter`s.
                    if let Some(batch) = picture.slices.last_mut().filter(|b| b.data.is_none()) {
                        batch.data = Some(shared);
                        picture.pending_slice_data = None;
                    } else {
                        picture.pending_slice_data = Some(shared);
                    }
                }
                _ => return Err(ffi::VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE),
            }
        }
        Ok(())
    }

    /// Decodes the picture collected since `begin_picture`.
    pub fn end_picture(&mut self, context: u32) -> Outcome<()> {
        let slot = self.contexts.get_mut(&context).ok_or(ffi::VA_STATUS_ERROR_INVALID_CONTEXT)?;
        let mut picture = std::mem::replace(
            slot,
            Picture { profile: slot.profile, encode: slot.encode, encode_size: slot.encode_size, rc: slot.rc, ..Picture::default() },
        );
        let target = picture.target.ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
        let decoded = if picture.encode
            && (picture.profile == ffi::VAProfile_VAProfileHEVCMain || picture.profile == ffi::VAProfile_VAProfileHEVCMain10)
        {
            let r = self.encode_hevc(target, &mut picture);
            if let Some(slot) = self.contexts.get_mut(&context) {
                slot.encode_size = picture.encode_size;
                slot.rc = picture.rc;
            }
            r
        } else if picture.encode && picture.profile == ffi::VAProfile_VAProfileVP9Profile0 {
            let r = self.encode_vp9(target, &mut picture);
            if let Some(slot) = self.contexts.get_mut(&context) {
                slot.encode_size = picture.encode_size;
                slot.rc = picture.rc;
            }
            r
        } else if picture.encode && picture.profile == ffi::VAProfile_VAProfileJPEGBaseline {
            self.encode_jpeg(target, &picture)
        } else if picture.encode {
            let r = self.encode_h264(target, &mut picture);
            if let Some(slot) = self.contexts.get_mut(&context) {
                slot.rc = picture.rc;
            }
            r
        } else if picture.profile == PROCESSING {
            self.process(target, &picture)
        } else if picture.profile == ffi::VAProfile_VAProfileAV1Profile0 {
            self.decode_av1(target, &picture)
        } else if picture.profile == ffi::VAProfile_VAProfileVP9Profile0
            || picture.profile == ffi::VAProfile_VAProfileVP9Profile2
        {
            self.decode_vp9(target, &picture)
        } else if picture.profile == ffi::VAProfile_VAProfileHEVCMain || picture.profile == ffi::VAProfile_VAProfileHEVCMain10 {
            self.decode_hevc(target, &picture)
        } else if picture.profile == ffi::VAProfile_VAProfileJPEGBaseline {
            self.decode_jpeg(target, &picture)
        } else if picture.profile == ffi::VAProfile_VAProfileVP8Version0_3 {
            self.decode_vp8(target, &picture)
        } else if picture.profile == ffi::VAProfile_VAProfileMPEG2Simple || picture.profile == ffi::VAProfile_VAProfileMPEG2Main {
            self.decode_mpeg2(target, &picture)
        } else {
            let decoded = self.prepare_h264(target, &picture).and_then(|()| self.decode_h264(target, &picture));
            if let Ok(open) = &decoded {
                self.open_top_field = *open;
            }
            if let (Ok(_), Some(t)) = (&decoded, self.surfaces.get_mut(&target)) {
                t.upload = None;
                t.stale = true;
            }
            decoded.map(|_| ())
        };
        // Surfaces already handed to another device show the new picture too.
        let stale: Vec<u32> = self.surfaces.iter().filter(|(_, t)| t.stale && t.export.is_some()).map(|(&id, _)| id).collect();
        for id in stale {
            if let Err(status) = self.refresh_export(id) {
                log("export copy", &status);
            }
        }
        decoded.map_err(|e| {
            log("picture not decoded", &e);
            match e {
                i915_rs::Error::Unsupported(_) => ffi::VA_STATUS_ERROR_UNIMPLEMENTED,
                i915_rs::Error::Io(_) => ffi::VA_STATUS_ERROR_OPERATION_FAILED,
                _ => ffi::VA_STATUS_ERROR_DECODING_ERROR,
            }
        })
    }

    /// Records the processing job for the picture begun.
    pub fn set_pipeline(&mut self, context: u32, pipeline: Pipeline) -> Outcome<()> {
        let picture = self.contexts.get_mut(&context).ok_or(ffi::VA_STATUS_ERROR_INVALID_CONTEXT)?;
        if picture.target.is_none() || picture.profile != PROCESSING {
            return Err(ffi::VA_STATUS_ERROR_OPERATION_FAILED);
        }
        picture.pipeline = Some(pipeline);
        Ok(())
    }

    /// Scales and converts a decoded or uploaded picture (8-bit NV12 or 10-bit
    /// P010) into the target surface (BGRA, NV12, or P010) on the video
    /// enhancement engine.
    fn process(&mut self, target_id: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let pipeline = picture.pipeline.ok_or(Invalid("no pipeline parameters"))?;
        if pipeline.source == target_id {
            return Err(Invalid("processing a surface into itself"));
        }
        let (rgb, ten_bit, out_width, out_height) = match self.surfaces.get(&target_id) {
            Some(t) => (t.rgb, t.ten_bit, t.width, t.height),
            None => return Err(Invalid("unknown target surface")),
        };
        // Storage for the result.
        let pitch = (out_width * 4).next_multiple_of(64);
        if rgb {
            if self.surfaces.get(&target_id).is_some_and(|t| t.converted.is_none()) {
                let buffer = self.dev.create_bo((pitch as u64 * out_height as u64).next_multiple_of(4096))?;
                if let Some(t) = self.surfaces.get_mut(&target_id) {
                    t.converted = Some((buffer, pitch));
                }
            }
        } else if ten_bit {
            if self.surfaces.get(&target_id).is_some_and(|t| t.processed.as_ref().is_none_or(|(_, _, bd)| *bd != 10)) {
                let layout = Nv12Layout::new(out_width.next_multiple_of(16) * 2, out_height.next_multiple_of(16));
                let buffer = self.dev.create_bo(layout.size())?;
                if let Some(t) = self.surfaces.get_mut(&target_id) {
                    t.processed = Some((buffer, layout, 10));
                    t.h264 = None;
                }
            }
        } else if self.surfaces.get(&target_id).is_some_and(|t| t.h264.is_none()) {
            let surface = Surface::new(&self.dev, out_width, out_height)?;
            if let Some(t) = self.surfaces.get_mut(&target_id) {
                t.h264 = Some(surface);
                t.processed = None;
            }
        }
        let source = self.surfaces.get(&pipeline.source).ok_or(Invalid("unknown source surface"))?;
        let target = self.surfaces.get(&target_id).ok_or(Invalid("unknown target surface"))?;
        let (buffer, layout, input_format, (width, height)) = match (&source.av1, &source.h264) {
            _ if source.vp9.is_some() => {
                let decoded = source.vp9.as_ref().expect("checked");
                let (buffer, layout) = decoded.surface();
                let fmt = if decoded.bit_depth() > 8 { sfc::InputFormat::P010 } else { sfc::InputFormat::Nv12 };
                (buffer, layout, fmt, decoded.size())
            }
            _ if source.hevc.is_some() => {
                let decoded = source.hevc.as_ref().expect("checked");
                let (buffer, layout) = decoded.surface();
                let fmt = if decoded.bit_depth() > 8 { sfc::InputFormat::P010 } else { sfc::InputFormat::Nv12 };
                (buffer, layout, fmt, decoded.size())
            }
            (Some((decoded, _)), _) => {
                let (buffer, layout) = decoded.surface();
                let fmt = if decoded.bit_depth() > 8 { sfc::InputFormat::P010 } else { sfc::InputFormat::Nv12 };
                (buffer, layout, fmt, decoded.size())
            }
            (None, Some(surface)) => {
                let size = (source.width.min(surface.layout.width), source.height.min(surface.layout.height));
                (surface.picture(), &surface.layout, sfc::InputFormat::Nv12, size)
            }
            (None, None) => match source.processed.as_ref().or(source.upload.as_ref()) {
                Some((bo, layout, bd)) => {
                    let sample = if *bd > 8 { 2u32 } else { 1 };
                    let fmt = if *bd > 8 { sfc::InputFormat::P010 } else { sfc::InputFormat::Nv12 };
                    let size = (source.width.min(layout.width / sample), source.height.min(layout.height));
                    (bo, layout, fmt, size)
                }
                None => return Err(Invalid("source surface holds no picture")),
            },
        };
        let visible = match pipeline.region {
            Some((w, h)) => (w.min(width), h.min(height)),
            None => (width, height),
        };
        if !self.scratch.as_ref().is_some_and(|s| s.fits(layout, out_height)) {
            self.scratch = Some(Scratch::new(&self.dev, layout, out_height)?);
        }
        let scratch = self.scratch.as_ref().ok_or(Invalid("no working buffers"))?;
        let destination = match (&target.converted, &target.processed, &target.h264) {
            (Some((buffer, pitch)), ..) if rgb => {
                sfc::Target { buffer, width: out_width, height: out_height, pitch: *pitch, output: Output::Bgra, tiled: false }
            }
            (_, Some((buffer, out_layout, _)), _) if ten_bit => sfc::Target {
                buffer,
                width: out_width,
                height: out_height,
                pitch: out_layout.pitch,
                output: Output::P010 { chroma_row: out_layout.aligned_height },
                tiled: true,
            },
            (_, _, Some(surface)) => sfc::Target {
                buffer: surface.picture(),
                width: out_width,
                height: out_height,
                pitch: surface.layout.pitch,
                output: Output::Nv12 { chroma_row: surface.layout.aligned_height },
                tiled: true,
            },
            _ => return Err(Invalid("target surface has no storage")),
        };
        sfc::convert_with_filters(
            &self.dev,
            &self.ctx,
            buffer,
            layout,
            input_format,
            visible,
            &destination,
            scratch,
            &pipeline.filters,
        )?;
        if let Some(t) = self.surfaces.get_mut(&target_id) {
            t.stale = true;
        }
        Ok(())
    }

    /// Gives the target and every reference of an H.264 picture its storage.
    fn prepare_h264(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let parameters = picture.parameters.as_deref().ok_or(Invalid("no picture parameters"))?;
        let p: ffi::VAPictureParameterBufferH264 = read(parameters).map_err(|_| Invalid("parameter buffer too small"))?;
        let references = p.ReferenceFrames.iter().filter(|r| r.flags & ffi::VA_PICTURE_H264_INVALID == 0);
        for id in std::iter::once(target).chain(references.map(|r| r.picture_id)) {
            if let Some(t) = self.surfaces.get_mut(&id) {
                if t.h264.is_none() {
                    t.h264 = Some(Surface::new(&self.dev, t.width, t.height)?);
                }
            }
        }
        Ok(())
    }

    /// Returns the GPU buffer and Y-tiled layout of a surface suitable for
    /// encoding at `bit_depth` (8-bit NV12 or 10-bit P010: uploaded directly,
    /// decoded, or video-processed).
    fn encode_source(t: &Target, bit_depth: u8) -> i915_rs::Result<(&Bo, Nv12Layout)> {
        use i915_rs::Error::{Invalid, Unsupported};
        if let Some((bo, layout, bd)) = t.processed.as_ref().or(t.upload.as_ref()) {
            if *bd != bit_depth {
                return Err(Unsupported("encoding source bit depth mismatch"));
            }
            return Ok((bo, *layout));
        }
        if let Some(surface) = &t.h264 {
            if bit_depth != 8 {
                return Err(Unsupported("10-bit encoding from 8-bit H.264 surface"));
            }
            return Ok((surface.picture(), surface.layout));
        }
        if let Some(decoded) = &t.vp9 {
            let bd = if decoded.bit_depth() > 8 { 10 } else { 8 };
            if bd != bit_depth {
                return Err(Unsupported("encoding source bit depth mismatch"));
            }
            let (bo, layout) = decoded.surface();
            return Ok((bo, *layout));
        }
        if let Some(decoded) = &t.hevc {
            let bd = if decoded.bit_depth() > 8 { 10 } else { 8 };
            if bd != bit_depth {
                return Err(Unsupported("encoding source bit depth mismatch"));
            }
            let (bo, layout) = decoded.surface();
            return Ok((bo, *layout));
        }
        if let Some((decoded, grain)) = &t.av1 {
            let bd = if decoded.bit_depth() > 8 { 10 } else { 8 };
            if bd != bit_depth || grain.is_some() {
                return Err(Unsupported("encoding from mismatched bit-depth or film-grain AV1 surface"));
            }
            let (bo, layout) = decoded.surface();
            return Ok((bo, *layout));
        }
        Err(Invalid("source surface without a picture"))
    }

    /// Tiles an NV12 (8-bit) or P010 (10-bit) image buffer straight into a
    /// pooled Y-tiled GPU buffer attached to `surface`.
    fn upload_yuv(&mut self, surface: u32, image_buffer: u32, ten_bit: bool) -> Outcome<()> {
        let (width, height) = self.surfaces.get(&surface).map(|t| (t.width, t.height)).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        if width % 2 != 0 || height % 2 != 0 {
            return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT);
        }
        let sample = if ten_bit { 2u32 } else { 1 };
        let layout = Nv12Layout::new(width.next_multiple_of(16) * sample, height.next_multiple_of(16));
        let bo = self.dev.create_bo(layout.size()).map_err(|e| {
            log("upload surface", &e);
            ffi::VA_STATUS_ERROR_ALLOCATION_FAILED
        })?;
        let mem = &self.buffers.get(&image_buffer).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?.memory;
        let expected = width as usize * sample as usize * height as usize * 3 / 2;
        if mem.len() < expected {
            return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT);
        }
        let mut map = bo.map().map_err(|e| {
            log("upload surface map", &e);
            ffi::VA_STATUS_ERROR_OPERATION_FAILED
        })?;
        let tiled = if ten_bit {
            layout.tile_p010_from(
                width,
                height,
                |off, dst| mem.read_at(off, dst),
                &mut self.tile_scratch,
                None,
                |op| match op {
                    TileWrite::Gather(band, src) => map.gather(band, src),
                    TileWrite::Raw(off, bytes) => map.write(off, bytes),
                },
            )
        } else {
            layout.tile_nv12_from(
                width,
                height,
                |off, dst| mem.read_at(off, dst),
                &mut self.tile_scratch,
                None,
                |op| match op {
                    TileWrite::Gather(band, src) => map.gather(band, src),
                    TileWrite::Raw(off, bytes) => map.write(off, bytes),
                },
            )
        };
        let ok = tiled.map_err(|e| {
            log("upload surface tile", &e);
            ffi::VA_STATUS_ERROR_OPERATION_FAILED
        })?;
        drop(map);
        if !ok {
            return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT);
        }
        if let Some(target) = self.surfaces.get_mut(&surface) {
            target.upload = Some((bo, layout, if ten_bit { 10 } else { 8 }));
        }
        Ok(())
    }

    /// Returns a `Send` waiter if `buffer` has an encode job still running on the GPU.
    pub fn waiter_for_buffer(&self, id: u32) -> Outcome<Option<Waiter>> {
        if !self.buffers.contains_key(&id) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_BUFFER);
        }
        Ok(self.pending_encodes.iter().rfind(|p| p.coded_buffer == id).and_then(|p| p.job.waiter()))
    }

    /// Returns a `Send` waiter if `surface` has an encode or decode job still running on the GPU.
    pub fn waiter_for_surface(&self, id: u32) -> Outcome<Option<Waiter>> {
        let target = self.surfaces.get(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        if let Some(w) = self
            .pending_encodes
            .iter()
            .rfind(|p| p.source == id || p.reconstructed == id)
            .and_then(|p| p.job.waiter())
        {
            return Ok(Some(w));
        }
        let decoded_bo = if let Some(s) = &target.h264 {
            Some(s.picture())
        } else if let Some(d) = &target.vp9 {
            Some(d.surface().0)
        } else if let Some(d) = &target.hevc {
            Some(d.surface().0)
        } else if let Some((d, _)) = &target.av1 {
            Some(d.surface().0)
        } else if let Some((bo, _, _)) = &target.processed {
            Some(bo)
        } else {
            None
        };
        Ok(decoded_bo.and_then(|bo| bo.waiter()))
    }

    /// Completes any pending encode job targeting `coded_buffer`.
    pub fn finish_buffer(&mut self, id: u32) -> Outcome<()> {
        if !self.buffers.contains_key(&id) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_BUFFER);
        }
        while let Some(i) = self.pending_encodes.iter().position(|p| p.coded_buffer == id) {
            let pending = self.pending_encodes.remove(i);
            self.finish_encode(pending).map_err(|e| {
                log("encode finish", &e);
                ffi::VA_STATUS_ERROR_OPERATION_FAILED
            })?;
        }
        Ok(())
    }

    /// Completes any pending encode or decode jobs referencing `surface`.
    pub fn finish_surface(&mut self, id: u32) -> Outcome<()> {
        if !self.surfaces.contains_key(&id) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_SURFACE);
        }
        while let Some(i) = self.pending_encodes.iter().position(|p| p.source == id || p.reconstructed == id) {
            let pending = self.pending_encodes.remove(i);
            self.finish_encode(pending).map_err(|e| {
                log("encode finish", &e);
                ffi::VA_STATUS_ERROR_OPERATION_FAILED
            })?;
        }
        if let Some(target) = self.surfaces.get(&id) {
            let bo = if let Some(s) = &target.h264 {
                Some(s.picture())
            } else if let Some(d) = &target.vp9 {
                Some(d.surface().0)
            } else if let Some(d) = &target.hevc {
                Some(d.surface().0)
            } else if let Some((d, _)) = &target.av1 {
                Some(d.surface().0)
            } else if let Some((bo, _, _)) = &target.processed {
                Some(bo)
            } else {
                None
            };
            if let Some(bo) = bo {
                if bo.waiter().is_some() {
                    let ok = bo.wait(5_000_000_000).map_err(|e| {
                        log("surface wait", &e);
                        ffi::VA_STATUS_ERROR_OPERATION_FAILED
                    })?;
                    if !ok {
                        self.dev.stop_reuse();
                        return Err(ffi::VA_STATUS_ERROR_OPERATION_FAILED);
                    }
                    self.ctx.check().map_err(|e| {
                        log("surface check", &e);
                        ffi::VA_STATUS_ERROR_OPERATION_FAILED
                    })?;
                }
            }
        }
        Ok(())
    }

    /// Waits for a submitted encode job and writes its bitstream straight from
    /// the GPU output buffer into the VA coded buffer.
    fn finish_encode(&self, pending: PendingEncode) -> i915_rs::Result<()> {
        let write = |map: &Map, count: usize| self.fill_coded_buffer_from_map(pending.coded_buffer, map, count);
        match pending.job {
            Encoded::H264(job) => {
                let encoder = self.encoder.as_ref().ok_or(i915_rs::Error::Invalid("no encoder"))?;
                encoder.finish_with(job, write)
            }
            Encoded::Hevc(job) => {
                let encoder = self.hevc_encoder.as_ref().ok_or(i915_rs::Error::Invalid("no encoder"))?;
                encoder.finish_with(job, write)
            }
            Encoded::Vp9(job) => {
                let encoder = self.vp9_encoder.as_ref().ok_or(i915_rs::Error::Invalid("no encoder"))?;
                encoder.finish_with(job, write)
            }
            Encoded::Jpeg(job) => job.finish_with(write),
        }
    }

    /// Encodes the picture in surface `source` as a baseline 4:2:0 JPEG frame
    /// on Gen12 MFX, submitting asynchronously into the coded buffer it names.
    fn encode_jpeg(&mut self, source: u32, picture: &Picture) -> i915_rs::Result<()> {
        use crate::enc;
        use i915_rs::legacy::{
            encode_jpeg_submit, JpegEncodeParams, JpegHuffTable, JPEG_DEFAULT_CHROMA_QUANT_ZZ,
            JPEG_DEFAULT_LUM_QUANT_ZZ,
        };
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("JPEG encode parameter buffer too small");
        let mut pic: Option<crate::legacy::JpegEncPictureParameters> = None;
        let mut slice: Option<crate::legacy::JpegEncSliceParameters> = None;
        let mut qmat: Option<crate::legacy::JpegQMatrix> = None;
        let mut huff: Option<crate::legacy::JpegHuffmanTable> = None;
        let mut packed_param: Option<enc::PackedHeader> = None;
        let mut packed_header = Vec::new();
        for (kind, bytes) in &picture.given {
            match *kind {
                ffi::VABufferType_VAEncPictureParameterBufferType => {
                    pic = Some(read(bytes).map_err(bad)?);
                }
                ffi::VABufferType_VAEncSliceParameterBufferType => {
                    slice = Some(read(bytes).map_err(bad)?);
                }
                ffi::VABufferType_VAQMatrixBufferType => {
                    qmat = Some(read(bytes).map_err(bad)?);
                }
                ffi::VABufferType_VAHuffmanTableBufferType => {
                    huff = Some(read(bytes).map_err(bad)?);
                }
                ffi::VABufferType_VAEncPackedHeaderParameterBufferType => {
                    packed_param = Some(enc::packed_header(bytes)?);
                }
                ffi::VABufferType_VAEncPackedHeaderDataBufferType => {
                    let len = if let Some(pp) = packed_param.take() {
                        pp.bits.div_ceil(8).min(bytes.len())
                    } else {
                        bytes.len()
                    };
                    packed_header.extend_from_slice(&bytes[..len]);
                }
                _ => {}
            }
        }
        let p = pic.ok_or(Invalid("no JPEG encode picture parameters"))?;
        if !self.buffers.get(&p.coded_buf).is_some_and(|b| b.kind == ffi::VABufferType_VAEncCodedBufferType) {
            return Err(Invalid("no JPEG coded buffer"));
        }
        while let Some(i) = self.pending_encodes.iter().position(|j| j.coded_buffer == p.coded_buf) {
            let earlier = self.pending_encodes.remove(i);
            self.finish_encode(earlier)?;
        }
        let (width, height) = if p.picture_width > 0 && p.picture_height > 0 {
            (p.picture_width as u32, p.picture_height as u32)
        } else {
            let t = self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?;
            picture.encode_size.unwrap_or((t.width, t.height))
        };
        let (source_bo, source_layout) =
            Self::encode_source(self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?, 8)?;

        let lum_quant_zz = qmat
            .filter(|q| q.load_lum_quantiser_matrix != 0)
            .map(|q| q.lum_quantiser_matrix)
            .unwrap_or(JPEG_DEFAULT_LUM_QUANT_ZZ);
        let chroma_quant_zz = qmat
            .filter(|q| q.load_chroma_quantiser_matrix != 0)
            .map(|q| q.chroma_quantiser_matrix)
            .unwrap_or(JPEG_DEFAULT_CHROMA_QUANT_ZZ);
        let mut huff_tables = [JpegHuffTable {
            load: false,
            dc_bits: [0; 16],
            dc_values: [0; 12],
            ac_bits: [0; 16],
            ac_values: [0; 162],
        }; 2];
        if let Some(h) = huff {
            for i in 0..2 {
                huff_tables[i] = JpegHuffTable {
                    load: h.load_huffman_table[i] != 0,
                    dc_bits: h.huffman_table[i].num_dc_codes,
                    dc_values: h.huffman_table[i].dc_values,
                    ac_bits: h.huffman_table[i].num_ac_codes,
                    ac_values: h.huffman_table[i].ac_values,
                };
            }
        }
        let (restart_interval, dc_table_sel, ac_table_sel) = if let Some(s) = slice {
            (
                s.restart_interval,
                [
                    s.components[0].dc_table_selector,
                    s.components[1].dc_table_selector,
                    s.components[2].dc_table_selector,
                ],
                [
                    s.components[0].ac_table_selector,
                    s.components[1].ac_table_selector,
                    s.components[2].ac_table_selector,
                ],
            )
        } else {
            (0, [0, 1, 1], [0, 1, 1])
        };
        let params = JpegEncodeParams {
            width,
            height,
            quality: p.quality,
            restart_interval,
            lum_quant_zz,
            chroma_quant_zz,
            quant_sel: [
                p.quantiser_table_selector[0],
                p.quantiser_table_selector[1],
                p.quantiser_table_selector[2],
            ],
            huff_tables,
            dc_table_sel,
            ac_table_sel,
            packed_header: (!packed_header.is_empty()).then_some(packed_header),
        };
        let pending = encode_jpeg_submit(&self.dev, &self.ctx, &params, source_bo, &source_layout)?;
        self.pending_encodes.push(PendingEncode {
            source,
            reconstructed: p.reconstructed_picture,
            coded_buffer: p.coded_buf,
            job: Encoded::Jpeg(pending),
        });
        Ok(())
    }

    /// Encodes the picture in surface `source`, with the headers packed by the
    /// application, submitting asynchronously into the coded buffer it names.
    fn encode_h264(&mut self, source: u32, picture: &mut Picture) -> i915_rs::Result<()> {
        use crate::enc;
        use i915_rs::h264enc::{FrameSettings, H264Encoder, Header};
        use i915_rs::Error::{Invalid, Unsupported};
        let mut parameters = None;
        let mut slice = None;
        let mut headers: Vec<Header> = Vec::new();
        let mut packed: Option<enc::PackedHeader> = None;
        for (kind, bytes) in &picture.given {
            match *kind {
                ffi::VABufferType_VAEncSequenceParameterBufferType => {
                    if let Ok(seq) = enc::sequence_rc(bytes) {
                        picture.rc.apply_seq(seq);
                    }
                }
                ffi::VABufferType_VAEncMiscParameterBufferType => {
                    picture.rc.apply_misc(enc::misc_param(bytes)?);
                }
                ffi::VABufferType_VAEncPictureParameterBufferType => parameters = Some(enc::picture(bytes)?),
                ffi::VABufferType_VAEncSliceParameterBufferType => {
                    if slice.is_some() || bytes.len() > enc::SLICE_SIZE {
                        return Err(Unsupported("H.264 encoding with more than one slice"));
                    }
                    slice = Some(enc::slice(bytes)?);
                }
                ffi::VABufferType_VAEncPackedHeaderParameterBufferType => packed = Some(enc::packed_header(bytes)?),
                ffi::VABufferType_VAEncPackedHeaderDataBufferType => {
                    let p = packed.take().ok_or(Invalid("packed header data without its parameters"))?;
                    if p.bits == 0 || p.bits > bytes.len() * 8 {
                        return Err(Invalid("packed header length"));
                    }
                    let (data, bits) = if p.escaped { (bytes[..p.bits.div_ceil(8)].to_vec(), p.bits) } else { enc::escape(bytes, p.bits) };
                    headers.push(Header { data, bits, slice: p.kind == enc::PACKED_SLICE });
                }
                _ => {}
            }
        }
        let p = parameters.ok_or(Invalid("no picture parameters"))?;
        let s = slice.ok_or(Invalid("no slice parameters"))?;
        // The one configuration the encoder is set up for.
        if !p.entropy_coding || !p.transform_8x8 || p.deblocking_control {
            return Err(Unsupported("H.264 encoding other than High profile with CABAC and 8x8 transforms"));
        }
        let intra = match s.slice_type {
            2 => true,
            0 => false,
            _ => return Err(Unsupported("H.264 encoding of B slices")),
        };
        if !self.buffers.get(&p.coded_buffer).is_some_and(|b| b.kind == ffi::VABufferType_VAEncCodedBufferType) {
            return Err(Invalid("no coded buffer"));
        }
        // If an earlier job is still targeting the same coded buffer, finish it first.
        while let Some(i) = self.pending_encodes.iter().position(|j| j.coded_buffer == p.coded_buffer) {
            let earlier = self.pending_encodes.remove(i);
            self.finish_encode(earlier)?;
        }
        let (width, height) = {
            let t = self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?;
            picture.encode_size.unwrap_or((t.width, t.height))
        };
        if s.first_macroblock != 0 || s.macroblocks != width.div_ceil(16) * height.div_ceil(16) {
            return Err(Unsupported("H.264 encoding with more than one slice"));
        }
        let qp = if picture.rc.mode != ffi::VA_RC_CQP && p.pic_init_qp == 0 {
            26
        } else {
            (p.pic_init_qp + s.qp_delta).clamp(1, 51) as u32
        };

        if self.encoder.as_ref().is_none_or(|e| e.size() != (width, height)) {
            // Drain any pending H.264 encodes before replacing the encoder.
            while let Some(i) = self.pending_encodes.iter().position(|j| matches!(j.job, Encoded::H264(_))) {
                let earlier = self.pending_encodes.remove(i);
                self.finish_encode(earlier)?;
            }
            self.encoder = Some(H264Encoder::with_context(self.dev.clone(), self.ctx.clone(), width, height, qp, 1, (30, 1))?);
        }
        let Some(encoder) = self.encoder.as_mut() else { return Err(Invalid("no encoder")) };
        let (rc, fps, keyint) = picture.rc.rate_control(qp);
        encoder.set_rate_control(rc, fps, keyint)?;
        let (source_bo, source_layout) = Self::encode_source(self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?, 8)?;
        let mut refs: Vec<&i915_rs::h264enc::Reconstruction> = Vec::new();
        if !intra {
            for &id in s.references.iter().take(3) {
                let r = self
                    .surfaces
                    .get(&id)
                    .and_then(|t| t.reconstruction.as_deref())
                    .ok_or(Invalid("reference surface without a picture"))?;
                refs.push(r);
            }
        }
        let current = encoder.reconstruction()?;
        let settings = FrameSettings { intra, qp, headers: &headers };
        let pending = encoder.submit_surface_refs(source_bo, &source_layout, &settings, &current, &refs)?;
        if let Some(t) = self.surfaces.get_mut(&p.reconstructed) {
            t.reconstruction = Some(Rc::new(current));
        }
        self.pending_encodes.push(PendingEncode {
            source,
            reconstructed: p.reconstructed,
            coded_buffer: p.coded_buffer,
            job: Encoded::H264(pending),
        });
        Ok(())
    }

    /// Copies an encoded stream directly from a mapped GPU output buffer into
    /// a VA coded buffer, writing the `VACodedBufferSegment` header in front.
    fn fill_coded_buffer_from_map(&self, id: u32, map: &Map, count: usize) -> i915_rs::Result<()> {
        use crate::enc;
        let coded = self.buffers.get(&id).filter(|b| b.kind == ffi::VABufferType_VAEncCodedBufferType);
        let coded = coded.ok_or(i915_rs::Error::Invalid("no coded buffer"))?;
        let room = coded.memory.len().saturating_sub(enc::SEGMENT_DATA);
        const OVERFLOW: u32 = 0x1000;
        let (kept, status) = if count > room { (room, OVERFLOW) } else { (count, 0) };
        let mut segment = [0u8; enc::SEGMENT_SIZE];
        segment[0..4].copy_from_slice(&(kept as u32).to_ne_bytes());
        segment[8..12].copy_from_slice(&status.to_ne_bytes());
        let data = coded.memory.as_ptr().wrapping_add(enc::SEGMENT_DATA) as usize;
        segment[16..16 + std::mem::size_of::<usize>()].copy_from_slice(&data.to_ne_bytes());
        coded.memory.write_at(0, &segment);
        let mut chunk = [0u8; 32768];
        let mut off = 0;
        while off < kept {
            let n = (kept - off).min(chunk.len());
            map.read(off, &mut chunk[..n])?;
            coded.memory.write_at(enc::SEGMENT_DATA + off, &chunk[..n]);
            off += n;
        }
        Ok(())
    }

    /// Encodes the picture in surface `source` as an HEVC frame, submitting
    /// asynchronously into the coded buffer it names.
    fn encode_hevc(&mut self, source: u32, picture: &mut Picture) -> i915_rs::Result<()> {
        use crate::enc;
        use i915_rs::hevcenc::{FrameSettings, Header, HevcEncoder};
        use i915_rs::Error::{Invalid, Unsupported};
        let mut parameters = None;
        let mut slice = None;
        let mut headers: Vec<Header> = Vec::new();
        let mut packed: Option<enc::PackedHeader> = None;
        for (kind, bytes) in &picture.given {
            match *kind {
                ffi::VABufferType_VAEncSequenceParameterBufferType => {
                    let (w, h, fits) = enc::hevc_sequence(bytes)?;
                    if !fits {
                        return Err(Unsupported("HEVC encoding with these block sizes"));
                    }
                    if w > 0 && h > 0 {
                        picture.encode_size = Some((w, h));
                    }
                    if let Ok(seq) = enc::sequence_rc(bytes) {
                        picture.rc.apply_seq(seq);
                    }
                }
                ffi::VABufferType_VAEncMiscParameterBufferType => {
                    picture.rc.apply_misc(enc::misc_param(bytes)?);
                }
                ffi::VABufferType_VAEncPictureParameterBufferType => parameters = Some(enc::hevc_picture(bytes)?),
                ffi::VABufferType_VAEncSliceParameterBufferType => {
                    if slice.is_some() {
                        return Err(Unsupported("HEVC encoding with more than one slice"));
                    }
                    slice = Some(enc::hevc_slice(bytes)?);
                }
                ffi::VABufferType_VAEncPackedHeaderParameterBufferType => packed = Some(enc::packed_header(bytes)?),
                ffi::VABufferType_VAEncPackedHeaderDataBufferType => {
                    let p = packed.take().ok_or(Invalid("packed header data without its parameters"))?;
                    if p.bits == 0 || p.bits > bytes.len() * 8 {
                        return Err(Invalid("packed header length"));
                    }
                    let (data, bits) = if p.escaped { (bytes[..p.bits.div_ceil(8)].to_vec(), p.bits) } else { enc::escape_hevc(bytes, p.bits) };
                    headers.push(Header { data, bits, slice: p.kind == enc::PACKED_SLICE });
                }
                _ => {}
            }
        }
        let p = parameters.ok_or(Invalid("no picture parameters"))?;
        let s = slice.ok_or(Invalid("no slice parameters"))?;
        if p.tiles {
            return Err(Unsupported("HEVC encoding with tiles"));
        }
        // Predicted frames are B slices with the one reference in both
        // lists, as the hardware has them.
        let intra = match s.slice_type {
            2 => true,
            0 => false,
            _ => return Err(Unsupported("HEVC encoding of P slices")),
        };
        if !self.buffers.get(&p.coded_buffer).is_some_and(|b| b.kind == ffi::VABufferType_VAEncCodedBufferType) {
            return Err(Invalid("no coded buffer"));
        }
        while let Some(i) = self.pending_encodes.iter().position(|j| j.coded_buffer == p.coded_buffer) {
            let earlier = self.pending_encodes.remove(i);
            self.finish_encode(earlier)?;
        }
        let (width, height) = {
            let t = self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?;
            picture.encode_size.unwrap_or((t.width, t.height))
        };
        let blocks = width.next_multiple_of(8).div_ceil(64) * height.next_multiple_of(8).div_ceil(64);
        if s.first_block != 0 || s.blocks != blocks {
            return Err(Unsupported("HEVC encoding with more than one slice"));
        }
        let qp = if picture.rc.mode != ffi::VA_RC_CQP && p.pic_init_qp == 0 {
            26
        } else {
            (p.pic_init_qp + s.qp_delta).clamp(1, 51) as u32
        };
        let bit_depth = if picture.profile == ffi::VAProfile_VAProfileHEVCMain10 { 10 } else { 8 };
        if self.hevc_encoder.as_ref().is_none_or(|e| e.size() != (width, height) || e.bit_depth() != bit_depth) {
            while let Some(i) = self.pending_encodes.iter().position(|j| matches!(j.job, Encoded::Hevc(_))) {
                let earlier = self.pending_encodes.remove(i);
                self.finish_encode(earlier)?;
            }
            self.hevc_encoder = Some(HevcEncoder::with_context_bit_depth(self.dev.clone(), self.ctx.clone(), width, height, bit_depth)?);
        }
        let Some(encoder) = self.hevc_encoder.as_mut() else { return Err(Invalid("no encoder")) };
        encoder.set_ip_period(picture.rc.ip_period);
        let (rc, fps, keyint) = picture.rc.rate_control(qp);
        encoder.set_rate_control(rc, fps, keyint)?;
        let (source_bo, source_layout) = Self::encode_source(self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?, bit_depth)?;
        let mut l0_refs: Vec<i915_rs::hevcenc::Reference> = Vec::new();
        let mut l1_refs: Vec<i915_rs::hevcenc::Reference> = Vec::new();
        if !intra {
            for &(id, poc) in &s.l0 {
                let (rec, ref_intra) = self
                    .surfaces
                    .get(&id)
                    .and_then(|t| t.hevc_reconstruction.as_deref())
                    .ok_or(Invalid("reference surface without a picture"))?;
                l0_refs.push(i915_rs::hevcenc::Reference { reconstruction: rec, poc, intra: *ref_intra });
            }
            for &(id, poc) in &s.l1 {
                let (rec, ref_intra) = self
                    .surfaces
                    .get(&id)
                    .and_then(|t| t.hevc_reconstruction.as_deref())
                    .ok_or(Invalid("reference surface without a picture"))?;
                l1_refs.push(i915_rs::hevcenc::Reference { reconstruction: rec, poc, intra: *ref_intra });
            }
        }
        let current = encoder.reconstruction()?;
        let first_ref = l0_refs.first().copied();
        let settings = FrameSettings {
            intra,
            qp,
            poc: p.poc,
            reference_poc: first_ref.map_or(0, |r| r.poc),
            temporal_mvp: s.temporal_mvp,
            reference_intra: first_ref.is_some_and(|r| r.intra),
            collocated_from_l0: s.collocated_from_l0,
            headers: &headers,
        };
        let pending = encoder.submit_surface_refs(source_bo, &source_layout, &settings, &current, &l0_refs, &l1_refs)?;
        if let Some(t) = self.surfaces.get_mut(&p.reconstructed) {
            t.hevc_reconstruction = Some(Rc::new((current, intra)));
        }
        self.pending_encodes.push(PendingEncode {
            source,
            reconstructed: p.reconstructed,
            coded_buffer: p.coded_buffer,
            job: Encoded::Hevc(pending),
        });
        Ok(())
    }

    /// Encodes the picture in surface `source` as a VP9 Profile 0 frame,
    /// submitting asynchronously into the coded buffer it names.
    fn encode_vp9(&mut self, source: u32, picture: &mut Picture) -> i915_rs::Result<()> {
        use crate::enc;
        use i915_rs::vp9enc::{FrameSettings, Vp9Encoder};
        use i915_rs::Error::Invalid;
        let mut parameters = None;
        for (kind, bytes) in &picture.given {
            match *kind {
                ffi::VABufferType_VAEncSequenceParameterBufferType => {
                    let seq = enc::vp9_sequence(bytes)?;
                    if seq.max_width > 0 && seq.max_height > 0 {
                        picture.encode_size = Some((seq.max_width, seq.max_height));
                    }
                    if seq.intra_period > 0 {
                        picture.rc.intra_period = seq.intra_period;
                    }
                    if seq.bits_per_second > 0 && picture.rc.bits_per_second == 0 {
                        picture.rc.bits_per_second = seq.bits_per_second;
                    }
                }
                ffi::VABufferType_VAEncMiscParameterBufferType => {
                    picture.rc.apply_misc(enc::misc_param(bytes)?);
                }
                ffi::VABufferType_VAEncPictureParameterBufferType => parameters = Some(enc::vp9_picture(bytes)?),
                _ => {}
            }
        }
        let p = parameters.ok_or(Invalid("no VP9 picture parameters"))?;
        if !self.buffers.get(&p.coded_buffer).is_some_and(|b| b.kind == ffi::VABufferType_VAEncCodedBufferType) {
            return Err(Invalid("no coded buffer"));
        }
        while let Some(i) = self.pending_encodes.iter().position(|j| j.coded_buffer == p.coded_buffer) {
            let earlier = self.pending_encodes.remove(i);
            self.finish_encode(earlier)?;
        }
        let (width, height) = if p.width > 0 && p.height > 0 {
            (p.width, p.height)
        } else {
            let t = self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?;
            picture.encode_size.unwrap_or((t.width, t.height))
        };
        if self.vp9_encoder.as_ref().is_none_or(|e| e.size() != (width, height)) {
            while let Some(i) = self.pending_encodes.iter().position(|j| matches!(j.job, Encoded::Vp9(_))) {
                let earlier = self.pending_encodes.remove(i);
                self.finish_encode(earlier)?;
            }
            self.vp9_encoder = Some(Vp9Encoder::with_context(self.dev.clone(), self.ctx.clone(), width, height)?);
        }
        let Some(encoder) = self.vp9_encoder.as_mut() else { return Err(Invalid("no VP9 encoder")) };
        let q = if p.q_index == 0 { 80 } else { p.q_index };
        let (rc, fps, keyint) = picture.rc.rate_control(q as u32);
        encoder.set_rate_control(rc, fps, keyint)?;
        let (source_bo, source_layout) = Self::encode_source(self.surfaces.get(&source).ok_or(Invalid("unknown source surface"))?, 8)?;
        let mut refs: [Option<&i915_rs::vp9enc::Reconstruction>; 3] = [None, None, None];
        if !p.key_frame {
            for (slot, &idx) in p.ref_frame_idx.iter().enumerate() {
                let surf_id = p.reference_frames[idx as usize & 7];
                if surf_id != ffi::VA_INVALID_SURFACE {
                    refs[slot] = self.surfaces.get(&surf_id).and_then(|t| t.vp9_reconstruction.as_deref());
                }
            }
            if refs[0].is_none() {
                return Err(Invalid("VP9 reference surface without a picture"));
            }
        }
        let current = encoder.reconstruction()?;
        let settings = FrameSettings {
            key_frame: p.key_frame,
            q_index: q,
            filter_level: if p.filter_level == 0 { 16 } else { p.filter_level.min(63) },
            sharpness_level: p.sharpness_level.min(7),
            refresh_frame_flags: p.refresh_frame_flags,
            ref_frame_idx: p.ref_frame_idx,
            ref_frame_sign_bias: p.ref_frame_sign_bias,
        };
        let pending = encoder.submit_surface(source_bo, &source_layout, &settings, &current, refs)?;
        if let Some(t) = self.surfaces.get_mut(&p.reconstructed) {
            t.vp9_reconstruction = Some(Rc::new(current));
        }
        self.pending_encodes.push(PendingEncode {
            source,
            reconstructed: p.reconstructed,
            coded_buffer: p.coded_buffer,
            job: Encoded::Vp9(pending),
        });
        Ok(())
    }

    /// Takes the picture in `image` as the picture of `surface` (NV12 or P010
    /// of the surface's size), for encoding.
    pub fn put_image(&mut self, surface: u32, image: u32) -> Outcome<()> {
        let image = self.images.get(&image).ok_or(ffi::VA_STATUS_ERROR_INVALID_IMAGE)?;
        let target = self.surfaces.get(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        let ten_bit = match image.fourcc {
            ffi::VA_FOURCC_NV12 => false,
            ffi::VA_FOURCC_P010 => true,
            _ => return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT),
        };
        if (image.width, image.height) != (target.width, target.height) {
            return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT);
        }
        let image_buf = image.buffer;
        self.upload_yuv(surface, image_buf, ten_bit)
    }

    /// Notes that `image` was derived from `surface`.
    pub fn derived(&mut self, image: u32, surface: u32) {
        if let Some(image) = self.images.get_mut(&image) {
            image.derived = Some(surface);
        }
    }

    /// Decodes an HEVC picture into the target surface.
    fn decode_hevc(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::hevcdec::{HevcDecoder, HevcReference};
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("parameter buffer too small");
        let parameters = picture.parameters.as_deref().ok_or(Invalid("no picture parameters"))?;
        let p: crate::hevc::PictureParameters = read(parameters).map_err(bad)?;
        let matrices: Option<crate::hevc::Matrices> = match picture.matrices.as_deref() {
            Some(bytes) => Some(read(bytes).map_err(bad)?),
            None => None,
        };
        let params = crate::hevc::params(&p, matrices.as_ref())?;
        let places = crate::hevc::references(&p)?;

        // The slice segments, with their data put end to end.
        let mut data = Vec::new();
        let mut slices = Vec::new();
        for batch in &picture.slices {
            let bytes = batch.data.as_deref().ok_or(Invalid("slice parameters without data"))?;
            let base = data.len();
            if base + bytes.len() > MAX_BUFFER_BYTES {
                return Err(Invalid("too much slice data"));
            }
            data.extend_from_slice(bytes);
            let size = std::mem::size_of::<crate::hevc::SliceParameters>();
            for element in batch.parameters.chunks_exact(size) {
                let s: crate::hevc::SliceParameters = read(element).map_err(bad)?;
                if slices.len() >= MAX_SLICES {
                    return Err(Invalid("too many slices"));
                }
                slices.push(crate::hevc::slice(&p, &s, &places, base)?);
            }
        }

        let mut references = Vec::new();
        for &index in &places {
            let r = &p.reference_frames[index];
            let decoded = self.surfaces.get(&r.picture_id).and_then(|t| t.hevc.as_ref()).ok_or(Invalid("HEVC reference surface without a picture"))?;
            references.push(HevcReference { picture: decoded, poc: r.pic_order_cnt, long_term: crate::hevc::long_term(r) });
        }
        if self.hevc.is_none() {
            let mut dec = HevcDecoder::with_context(self.dev.clone(), self.ctx.clone());
            dec.set_pipelined(true);
            self.hevc = Some(dec);
        }
        let Some(decoder) = self.hevc.as_mut() else { return Err(Invalid("no decoder")) };
        let decoded = decoder.decode_stateless(&params, &references, &slices, &data, None)?;
        if let Some(t) = self.surfaces.get_mut(&target) {
            t.hevc = Some(decoded);
            t.av1 = None;
            t.vp9 = None;
            t.upload = None;
            t.processed = None;
            t.stale = true;
        }
        Ok(())
    }

    /// Decodes a VP9 frame into the target surface.
    fn decode_vp9(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("parameter buffer too small");
        let parameters = picture.parameters.as_deref().ok_or(Invalid("no picture parameters"))?;
        let p: crate::vp9::PictureParameters = read(parameters).map_err(bad)?;
        // One "slice": the whole frame, with the segments' parameters.
        let [batch] = picture.slices.as_slice() else { return Err(Invalid("a VP9 frame is one slice")) };
        let s: crate::vp9::SliceParameters = read(&batch.parameters).map_err(bad)?;
        let data = batch.data.as_deref().ok_or(Invalid("slice parameters without data"))?;
        let data = (s.slice_data_offset as usize)
            .checked_add(s.slice_data_size as usize)
            .and_then(|end| data.get(s.slice_data_offset as usize..end))
            .ok_or(Invalid("frame data outside its buffer"))?;
        let bit_depth = if p.bit_depth == 0 {
            if p.profile == 2 { 10 } else { 8 }
        } else {
            p.bit_depth
        };
        if !((p.profile == 0 && bit_depth == 8) || (p.profile == 2 && bit_depth == 10)) {
            return Err(i915_rs::Error::Unsupported("VP9 other than profile 0 (8-bit) or profile 2 (10-bit)"));
        }
        let params = crate::vp9::params(&p, &s);

        // Into the buffer the surface showed its last picture in, if no
        // reference slot still names that surface.
        let kept = p.reference_frames.contains(&target);
        let previous = self.surfaces.get_mut(&target).filter(|_| !kept).and_then(|t| t.vp9.take());
        let reuse = previous.and_then(|decoded| decoded.into_surface());

        let slots = crate::vp9::reference_slots(&p);
        let reference = |i: usize| self.surfaces.get(&p.reference_frames[slots[i]]).and_then(|t| t.vp9.as_ref());
        let references = match (params.key_frame || params.intra_only, reference(0), reference(1), reference(2)) {
            (true, ..) => None,
            (false, Some(last), Some(golden), Some(alternate)) => Some([last, golden, alternate]),
            _ => return Err(Invalid("VP9 reference surface without a picture")),
        };
        if self.vp9.is_none() {
            let mut dec = i915_rs::vp9dec::Vp9Decoder::with_context(self.dev.clone(), self.ctx.clone())?;
            dec.set_pipelined(true);
            self.vp9 = Some(dec);
        }
        let Some(decoder) = self.vp9.as_mut() else { return Err(Invalid("no decoder")) };
        let decoded = decoder.decode_stateless(&params, data, references, reuse)?;
        if let Some(t) = self.surfaces.get_mut(&target) {
            t.vp9 = Some(decoded);
            t.av1 = None;
            t.hevc = None;
            t.upload = None;
            t.processed = None;
            t.stale = true;
        }
        Ok(())
    }

    /// Ensures `surface` has an 8-bit Y-tiled NV12 buffer of at least `width x height`
    /// in `target.processed` and returns `(width, height)`.
    fn ensure_legacy_surface(&mut self, id: u32, width: u32, height: u32) -> i915_rs::Result<()> {
        let target = self
            .surfaces
            .get(&id)
            .ok_or(i915_rs::Error::Invalid("unknown target surface"))?;
        if target.rgb {
            return Err(i915_rs::Error::Unsupported("legacy MFX decode into RGB surface"));
        }
        let layout = Nv12Layout::new(width.next_multiple_of(16), height.next_multiple_of(16));
        let need = target
            .processed
            .as_ref()
            .is_none_or(|(bo, l, bd)| *bd != 8 || *l != layout || bo.size() < layout.size());
        if need {
            let bo = self.dev.create_bo(layout.size())?;
            if let Some(t) = self.surfaces.get_mut(&id) {
                t.processed = Some((bo, layout, 8));
                t.h264 = None;
                t.av1 = None;
                t.vp9 = None;
                t.hevc = None;
                t.upload = None;
            }
        }
        Ok(())
    }

    /// Decodes a baseline JPEG picture into `target`.
    fn decode_jpeg(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("JPEG parameter buffer too small");
        let p: crate::legacy::JpegPictureParameters =
            read(picture.parameters.as_deref().ok_or(Invalid("no JPEG picture parameters"))?).map_err(bad)?;
        let iq: Option<crate::legacy::JpegIqMatrix> = match picture.matrices.as_deref() {
            Some(b) => Some(read(b).map_err(bad)?),
            None => None,
        };
        let huff: Option<crate::legacy::JpegHuffmanTable> = match picture.huffman.as_deref() {
            Some(b) => Some(read(b).map_err(bad)?),
            None => None,
        };
        let params = crate::legacy::jpeg_params(&p, iq.as_ref(), huff.as_ref());
        let mut data = Vec::new();
        let mut slices = Vec::new();
        for batch in &picture.slices {
            let bytes = batch.data.as_deref().ok_or(Invalid("JPEG scan without data"))?;
            let base = data.len();
            if base + bytes.len() > MAX_BUFFER_BYTES {
                return Err(Invalid("too much JPEG scan data"));
            }
            data.extend_from_slice(bytes);
            let sz = std::mem::size_of::<crate::legacy::JpegSliceParameters>();
            for elem in batch.parameters.chunks_exact(sz) {
                let s: crate::legacy::JpegSliceParameters = read(elem).map_err(bad)?;
                if slices.len() >= MAX_SLICES {
                    return Err(Invalid("too many JPEG slices"));
                }
                slices.push(crate::legacy::jpeg_slice(&s, base)?);
            }
        }
        self.ensure_legacy_surface(target, params.width, params.height)?;
        let (dest, layout) = self
            .surfaces
            .get(&target)
            .and_then(|t| t.processed.as_ref())
            .map(|(bo, l, _)| (bo, *l))
            .ok_or(Invalid("no JPEG target buffer"))?;
        i915_rs::legacy::decode_jpeg(&self.dev, &self.ctx, &params, &slices, &data, dest, &layout)?;
        if let Some(t) = self.surfaces.get_mut(&target) {
            t.stale = true;
        }
        Ok(())
    }

    /// Decodes a VP8 frame into `target`.
    fn decode_vp8(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("VP8 parameter buffer too small");
        let p: crate::legacy::Vp8PictureParameters =
            read(picture.parameters.as_deref().ok_or(Invalid("no VP8 picture parameters"))?).map_err(bad)?;
        let iq: crate::legacy::Vp8IqMatrix =
            read(picture.matrices.as_deref().ok_or(Invalid("no VP8 IQ matrix"))?).map_err(bad)?;
        let prob: crate::legacy::Vp8ProbabilityData =
            read(picture.probability.as_deref().ok_or(Invalid("no VP8 probability buffer"))?).map_err(bad)?;
        let [batch] = picture.slices.as_slice() else {
            return Err(Invalid("a VP8 frame is one slice"));
        };
        let s: crate::legacy::Vp8SliceParameters = read(&batch.parameters).map_err(bad)?;
        let data = batch.data.as_deref().ok_or(Invalid("VP8 slice without data"))?;
        let params = crate::legacy::vp8_params(&p, &s, &iq, &prob);

        self.ensure_legacy_surface(target, params.width, params.height)?;
        let ref_bo = |id: ffi::VASurfaceID| -> Option<&Bo> {
            if id == ffi::VA_INVALID_SURFACE {
                return None;
            }
            self.surfaces.get(&id).and_then(|t| t.processed.as_ref()).map(|(bo, _, _)| bo)
        };
        let refs = [ref_bo(p.last_ref_frame), ref_bo(p.golden_ref_frame), ref_bo(p.alt_ref_frame)];
        let (dest, layout) = self
            .surfaces
            .get(&target)
            .and_then(|t| t.processed.as_ref())
            .map(|(bo, l, _)| (bo, *l))
            .ok_or(Invalid("no VP8 target buffer"))?;
        i915_rs::legacy::decode_vp8(&self.dev, &self.ctx, &mut self.vp8_state, &params, data, dest, &layout, refs)?;
        if let Some(t) = self.surfaces.get_mut(&target) {
            t.stale = true;
        }
        Ok(())
    }

    /// Decodes an MPEG-2 picture into `target`.
    fn decode_mpeg2(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("MPEG-2 parameter buffer too small");
        let p: crate::legacy::Mpeg2PictureParameters =
            read(picture.parameters.as_deref().ok_or(Invalid("no MPEG-2 picture parameters"))?).map_err(bad)?;
        let iq: Option<crate::legacy::Mpeg2IqMatrix> = match picture.matrices.as_deref() {
            Some(b) => Some(read(b).map_err(bad)?),
            None => None,
        };
        let params = crate::legacy::mpeg2_params(&p, iq.as_ref());
        let mut data = Vec::new();
        let mut slices = Vec::new();
        for batch in &picture.slices {
            let bytes = batch.data.as_deref().ok_or(Invalid("MPEG-2 slice without data"))?;
            let base = data.len();
            if base + bytes.len() > MAX_BUFFER_BYTES {
                return Err(Invalid("too much MPEG-2 slice data"));
            }
            data.extend_from_slice(bytes);
            let sz = std::mem::size_of::<crate::legacy::Mpeg2SliceParameters>();
            for elem in batch.parameters.chunks_exact(sz) {
                let s: crate::legacy::Mpeg2SliceParameters = read(elem).map_err(bad)?;
                if slices.len() >= MAX_SLICES {
                    return Err(Invalid("too many MPEG-2 slices"));
                }
                slices.push(crate::legacy::mpeg2_slice(&s, base)?);
            }
        }
        self.ensure_legacy_surface(target, params.width, params.height)?;
        let ref_bo = |id: ffi::VASurfaceID| -> Option<&Bo> {
            if id == ffi::VA_INVALID_SURFACE {
                return None;
            }
            self.surfaces.get(&id).and_then(|t| t.processed.as_ref()).map(|(bo, _, _)| bo)
        };
        let fwd = ref_bo(p.forward_reference_picture);
        let bwd = ref_bo(p.backward_reference_picture);
        let (dest, layout) = self
            .surfaces
            .get(&target)
            .and_then(|t| t.processed.as_ref())
            .map(|(bo, l, _)| (bo, *l))
            .ok_or(Invalid("no MPEG-2 target buffer"))?;
        i915_rs::legacy::decode_mpeg2(&self.dev, &self.ctx, &params, &slices, &data, dest, &layout, fwd, bwd)?;
        if let Some(t) = self.surfaces.get_mut(&target) {
            t.stale = true;
        }
        Ok(())
    }

    /// Decodes an AV1 frame and attaches it to the surfaces that show it.
    fn decode_av1(&mut self, target: u32, picture: &Picture) -> i915_rs::Result<()> {
        use i915_rs::Error::Invalid;
        let bad = |_| Invalid("parameter buffer too small");
        let parameters = picture.parameters.as_deref().ok_or(Invalid("no picture parameters"))?;
        let p: ffi::VADecPictureParameterBufferAV1 = read(parameters).map_err(bad)?;
        let (sequence, header) = crate::av1::headers(&p)?;

        let columns = header.tiles.cols() as u32;
        let mut tiles = Vec::new();
        let mut group = 0u32;
        let mut group_start = None;
        for batch in &picture.slices {
            let data = batch.data.as_deref().ok_or(Invalid("tile parameters without data"))?;
            let size = std::mem::size_of::<ffi::VASliceParameterBufferAV1>();
            for element in batch.parameters.chunks_exact(size) {
                let t: ffi::VASliceParameterBufferAV1 = read(element).map_err(bad)?;
                let bytes = (t.slice_data_offset as usize)
                    .checked_add(t.slice_data_size as usize)
                    .and_then(|end| data.get(t.slice_data_offset as usize..end))
                    .ok_or(Invalid("tile data outside its buffer"))?;
                let number = t.tile_row as u32 * columns + t.tile_column as u32;
                let (start, end) = (t.tg_start as u32, t.tg_end as u32);
                if number < start || number > end {
                    return Err(Invalid("tile outside its tile group"));
                }
                if group_start.is_some_and(|previous| previous != start) {
                    group += 1;
                }
                group_start = Some(start);
                if tiles.len() >= MAX_SLICES {
                    return Err(Invalid("too many tiles"));
                }
                tiles.push(StatelessTile {
                    number,
                    group,
                    index_in_group: number - start,
                    last_in_group: number == end,
                    data: bytes.to_vec(),
                });
            }
        }

        // The picture goes into the buffer the surface showed its last
        // picture in, if nothing else needs that picture: whoever was
        // handed the buffer then sees the new picture in it.
        let kept = p.ref_frame_map.contains(&p.current_frame);
        let previous = self.surfaces.get_mut(&p.current_frame).filter(|_| !kept).and_then(|t| t.av1.take());
        let reuse = previous.and_then(|(decoded, _)| decoded.into_surface());

        let slot = |i: usize| self.surfaces.get(&p.ref_frame_map[i]).and_then(|t| t.av1.as_ref()).map(|(d, _)| d);
        let slots: [Option<&Decoded>; 8] = std::array::from_fn(slot);
        if self.av1.is_none() {
            let mut dec = Av1Decoder::with_context(self.dev.clone(), self.ctx.clone())?;
            dec.set_pipelined(true);
            self.av1 = Some(dec);
        }
        let Some(decoder) = self.av1.as_mut() else { return Err(Invalid("no decoder")) };
        let decoded = decoder.decode_stateless(&sequence, &header, tiles, slots, reuse)?;

        // With film grain the application names two surfaces: one to keep
        // for reference, and one to show, which gets the grain when read.
        let grain = header.film_grain;
        let mut attach = |id: u32, grain: Option<FilmGrain>| {
            if let Some(t) = self.surfaces.get_mut(&id) {
                t.av1 = Some((decoded.clone(), grain));
                t.vp9 = None;
                t.hevc = None;
                t.upload = None;
                t.processed = None;
                t.stale = true;
            }
        };
        if grain.is_some() && p.current_display_picture != p.current_frame && p.current_display_picture != ffi::VA_INVALID_SURFACE {
            attach(p.current_frame, None);
            attach(p.current_display_picture, grain.clone());
            if target != p.current_frame && target != p.current_display_picture {
                attach(target, grain);
            }
        } else {
            attach(p.current_frame, grain.clone());
            if target != p.current_frame {
                attach(target, grain);
            }
        }
        Ok(())
    }

    /// Decodes the picture; returns the top field it leaves open, if any.
    fn decode_h264(&self, target_id: u32, picture: &Picture) -> i915_rs::Result<Option<(u32, i32)>> {
        use i915_rs::Error::{Invalid, Unsupported};
        let bad = |_| Invalid("parameter buffer too small");
        let parameters = picture.parameters.as_deref().ok_or(Invalid("no picture parameters"))?;
        let p: ffi::VAPictureParameterBufferH264 = read(parameters).map_err(bad)?;
        // SAFETY (both): the unions pair a bit field struct with an integer
        // of the same size; every bit pattern is valid for either view.
        let seq = unsafe { p.seq_fields.bits };
        let pic = unsafe { p.pic_fields.bits };

        if seq.chroma_format_idc() != 1 || p.bit_depth_luma_minus8 != 0 || p.bit_depth_chroma_minus8 != 0 {
            return Err(Unsupported("only 8-bit 4:2:0"));
        }
        if p.num_slice_groups_minus1 != 0 {
            return Err(Unsupported("slice groups (FMO)"));
        }
        let frame_mbs_only = seq.frame_mbs_only_flag() != 0;
        let height_mbs = p.picture_height_in_mbs_minus1 as u32 + 1;
        if !frame_mbs_only && !height_mbs.is_multiple_of(2) {
            return Err(Invalid("interlaced picture of odd height"));
        }
        let matrices = match picture.matrices.as_deref() {
            Some(bytes) => {
                let m: ffi::VAIQMatrixBufferH264 = read(bytes).map_err(bad)?;
                // VA carries the lists in raster order; ours are in the
                // zigzag order of the bitstream.
                let zigzag = |raster: &[u8], scan: &[usize]| -> Vec<u8> { scan.iter().map(|&at| raster[at]).collect() };
                let mut lists = ScalingLists::FLAT;
                for (ours, theirs) in lists.l4.iter_mut().zip(&m.ScalingList4x4) {
                    ours.copy_from_slice(&zigzag(theirs, &ZIGZAG_4X4));
                }
                for (ours, theirs) in lists.l8.iter_mut().zip(&m.ScalingList8x8) {
                    ours.copy_from_slice(&zigzag(theirs, &ZIGZAG_8X8));
                }
                Some(lists)
            }
            None => None,
        };
        let sps = Sps {
            id: 0,
            profile_idc: 100,
            level_idc: 0,
            chroma_format_idc: 1,
            log2_max_frame_num: seq.log2_max_frame_num_minus4().min(12) as u8 + 4,
            poc_type: seq.pic_order_cnt_type().min(2) as u8,
            log2_max_poc_lsb: seq.log2_max_pic_order_cnt_lsb_minus4().min(12) as u8 + 4,
            delta_pic_order_always_zero: seq.delta_pic_order_always_zero_flag() != 0,
            offset_for_non_ref_pic: 0,
            offset_for_top_to_bottom_field: 0,
            offsets_for_ref_frame: Vec::new(),
            max_num_ref_frames: p.num_ref_frames.min(16),
            gaps_in_frame_num_allowed: seq.gaps_in_frame_num_value_allowed_flag() != 0,
            width_mbs: p.picture_width_in_mbs_minus1 as u32 + 1,
            height_map_units: height_mbs / if frame_mbs_only { 1 } else { 2 },
            frame_mbs_only,
            mbaff: seq.mb_adaptive_frame_field_flag() != 0,
            direct_8x8_inference: seq.direct_8x8_inference_flag() != 0,
            crop: [0; 4],
            scaling: matrices,
            max_num_reorder_frames: None,
        };
        if sps.width_mbs > MAX_SIZE / 16 || height_mbs > MAX_SIZE / 16 {
            return Err(Unsupported("picture size"));
        }
        let mut pps = Pps::blank();
        pps.cabac = pic.entropy_coding_mode_flag() != 0;
        pps.bottom_field_pic_order_present = pic.pic_order_present_flag() != 0;
        pps.weighted_pred = pic.weighted_pred_flag() != 0;
        pps.weighted_bipred_idc = pic.weighted_bipred_idc().min(2) as u8;
        pps.pic_init_qp = p.pic_init_qp_minus26.clamp(-26, 25) + 26;
        pps.chroma_qp_index_offset =
            [p.chroma_qp_index_offset.clamp(-12, 12), p.second_chroma_qp_index_offset.clamp(-12, 12)];
        pps.deblocking_filter_control_present = pic.deblocking_filter_control_present_flag() != 0;
        pps.constrained_intra_pred = pic.constrained_intra_pred_flag() != 0;
        pps.redundant_pic_cnt_present = pic.redundant_pic_cnt_present_flag() != 0;
        pps.transform_8x8 = pic.transform_8x8_mode_flag() != 0;

        let surface = |id: u32| self.surfaces.get(&id).and_then(|t| t.h264.as_ref());
        let target = surface(target_id).ok_or(Invalid("unknown target surface"))?;
        let picture_id = |id: u32| self.surfaces.get(&id).map_or(0xfffe, |t| t.picture_id);

        // The frames the application holds for reference, in its order.
        let usable = |r: &ffi::VAPictureH264| {
            r.flags & ffi::VA_PICTURE_H264_INVALID == 0 && r.picture_id != ffi::VA_INVALID_SURFACE
        };
        let mut references = Vec::new();
        let mut reference_ids = Vec::new();
        for r in p.ReferenceFrames.iter().filter(|r| usable(r)) {
            if reference_ids.contains(&r.picture_id) {
                continue; // one frame store per frame
            }
            let fields = r.flags & (ffi::VA_PICTURE_H264_TOP_FIELD | ffi::VA_PICTURE_H264_BOTTOM_FIELD);
            let (top, bottom) = match fields {
                ffi::VA_PICTURE_H264_TOP_FIELD => (true, false),
                ffi::VA_PICTURE_H264_BOTTOM_FIELD => (false, true),
                _ => (true, true),
            };
            let mut poc = [if top { r.TopFieldOrderCnt } else { 0 }, if bottom { r.BottomFieldOrderCnt } else { 0 }];
            // While the second field of a reference frame is decoded, the
            // frame's entry (so far holding the first field) shows the count
            // of the field in progress too.
            if r.picture_id == p.CurrPic.picture_id && pic.reference_pic_flag() != 0 {
                match p.CurrPic.flags & (ffi::VA_PICTURE_H264_TOP_FIELD | ffi::VA_PICTURE_H264_BOTTOM_FIELD) {
                    ffi::VA_PICTURE_H264_TOP_FIELD => poc[0] = p.CurrPic.TopFieldOrderCnt,
                    ffi::VA_PICTURE_H264_BOTTOM_FIELD => poc[1] = p.CurrPic.BottomFieldOrderCnt,
                    _ => {}
                }
            }
            references.push(H264Reference {
                surface: surface(r.picture_id).ok_or(Invalid("unknown reference surface"))?,
                poc,
                id: picture_id(r.picture_id),
            });
            reference_ids.push(r.picture_id);
        }

        let mut slices = Vec::new();
        for batch in &picture.slices {
            let data = batch.data.as_deref().ok_or(Invalid("slice parameters without data"))?;
            let size = std::mem::size_of::<ffi::VASliceParameterBufferH264>();
            for element in batch.parameters.chunks_exact(size) {
                let s: ffi::VASliceParameterBufferH264 = read(element).map_err(bad)?;
                let nal = (s.slice_data_offset as usize)
                    .checked_add(s.slice_data_size as usize)
                    .and_then(|end| data.get(s.slice_data_offset as usize..end))
                    .ok_or(Invalid("slice data outside its buffer"))?;
                let list = |entries: &[ffi::VAPictureH264; 32], active_minus1: u8, used: bool| {
                    let count = if used { (active_minus1 as usize + 1).min(32) } else { 0 };
                    entries[..count]
                        .iter()
                        .map(|e| {
                            // A list may name a frame that is missing; a
                            // conforming stream never predicts from it, so
                            // any frame that is there will do.
                            let reference = reference_ids.iter().position(|&id| usable(e) && id == e.picture_id);
                            H264ListEntry {
                                reference: reference.unwrap_or(0) as u8,
                                structure: if e.flags & ffi::VA_PICTURE_H264_TOP_FIELD != 0 {
                                    Structure::Top
                                } else if e.flags & ffi::VA_PICTURE_H264_BOTTOM_FIELD != 0 {
                                    Structure::Bottom
                                } else {
                                    Structure::Frame
                                },
                                long_term: e.flags & ffi::VA_PICTURE_H264_LONG_TERM_REFERENCE != 0,
                            }
                        })
                        .collect::<Vec<_>>()
                };
                // Slice types: P, B, I, SP, SI, each also plus five.
                let kind = s.slice_type % 5;
                let lists = [
                    list(&s.RefPicList0, s.num_ref_idx_l0_active_minus1, kind == 0 || kind == 1 || kind == 3),
                    list(&s.RefPicList1, s.num_ref_idx_l1_active_minus1, kind == 1),
                ];
                if slices.len() >= MAX_SLICES {
                    return Err(Invalid("too many slices"));
                }
                slices.push(H264Slice { nal, lists });
            }
        }

        // The hardware is given the counts of the fields decoded so far: for
        // a bottom field that comes first, not yet the top field's, though
        // the application already knows it.
        let field = p.CurrPic.flags & (ffi::VA_PICTURE_H264_TOP_FIELD | ffi::VA_PICTURE_H264_BOTTOM_FIELD);
        let (top, bottom) = (p.CurrPic.TopFieldOrderCnt, p.CurrPic.BottomFieldOrderCnt);
        let (poc, open) = match field {
            ffi::VA_PICTURE_H264_TOP_FIELD => ([top, 0], Some((target_id, top))),
            ffi::VA_PICTURE_H264_BOTTOM_FIELD => match self.open_top_field {
                Some((surface, first)) if surface == target_id => ([first, bottom], None),
                _ => ([0, bottom], None),
            },
            _ => ([top, bottom], None),
        };
        stateless::decode_h264_async(&self.dev, &self.ctx, &sps, &pps, target, poc, &references, &slices)?;
        Ok(open)
    }

    /// Creates an image of the given format and size with its buffer.
    /// Returns its id, its buffer's id and the buffer's size.
    pub fn create_image(&mut self, fourcc: u32, width: u32, height: u32) -> Outcome<(u32, u32, usize)> {
        if width == 0 || height == 0 || width > MAX_SIZE || height > MAX_SIZE {
            return Err(ffi::VA_STATUS_ERROR_INVALID_PARAMETER);
        }
        let (w, h) = (width as usize, height as usize);
        let size = match fourcc {
            ffi::VA_FOURCC_NV12 => w * h + 2 * w.div_ceil(2) * h.div_ceil(2),
            ffi::VA_FOURCC_P010 => 2 * (w * h + 2 * w.div_ceil(2) * h.div_ceil(2)),
            ffi::VA_FOURCC_BGRA | ffi::VA_FOURCC_BGRX => 4 * w * h,
            _ => return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT),
        };
        let buffer = self.create_buffer(ffi::VABufferType_VAImageBufferType, size, 1, None)?;
        let id = self.id();
        self.images.insert(id, Image { buffer, derived: None, fourcc, width, height });
        Ok((id, buffer, size))
    }

    /// The image format a surface's picture is read as.
    pub fn surface_fourcc(&self, id: u32) -> Outcome<u32> {
        let target = self.surfaces.get(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        Ok(match &target.av1 {
            _ if target.rgb => ffi::VA_FOURCC_BGRA,
            _ if target.vp9.as_ref().is_some_and(|d| d.bit_depth() > 8) => ffi::VA_FOURCC_P010,
            _ if target.hevc.as_ref().is_some_and(|d| d.bit_depth() > 8) => ffi::VA_FOURCC_P010,
            Some((decoded, _)) if decoded.bit_depth() > 8 => ffi::VA_FOURCC_P010,
            _ if target.processed.as_ref().is_some_and(|(_, _, bd)| *bd > 8)
                || target.upload.as_ref().is_some_and(|(_, _, bd)| *bd > 8)
                || target.ten_bit =>
            {
                ffi::VA_FOURCC_P010
            }
            _ => ffi::VA_FOURCC_NV12,
        })
    }

    pub fn destroy_image(&mut self, id: u32) -> Outcome<()> {
        let image = self.images.remove(&id).ok_or(ffi::VA_STATUS_ERROR_INVALID_IMAGE)?;
        // An image derived from a surface that holds no decoded picture is
        // how an application fills the surface: tile what it wrote straight
        // into the surface's GPU buffer. Skip probes that never mapped it.
        if let (Some(surface), fourcc @ (ffi::VA_FOURCC_NV12 | ffi::VA_FOURCC_P010)) = (image.derived, image.fourcc) {
            let ten_bit = fourcc == ffi::VA_FOURCC_P010;
            let was_mapped = self.buffers.get(&image.buffer).is_some_and(|b| b.was_mapped);
            let should_upload = was_mapped
                && self.surfaces.get(&surface).is_some_and(|target| {
                    target.h264.is_none()
                        && target.av1.is_none()
                        && target.vp9.is_none()
                        && target.hevc.is_none()
                        && target.processed.is_none()
                        && !target.rgb
                        && (image.width, image.height) == (target.width, target.height)
                });
            if should_upload {
                let res = self.upload_yuv(surface, image.buffer, ten_bit);
                if let Some(buffer) = self.buffers.remove(&image.buffer) {
                    self.bury(buffer);
                }
                return res;
            }
        }
        if let Some(buffer) = self.buffers.remove(&image.buffer) {
            self.bury(buffer);
        }
        Ok(())
    }

    pub fn surface_size(&self, id: u32) -> Outcome<(u32, u32)> {
        self.surfaces.get(&id).map(|t| (t.width, t.height)).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)
    }

    /// A surface's picture as rows of samples (luma, then interleaved
    /// chroma) with its width, height and bytes per sample. A surface never
    /// decoded into gives an empty picture.
    fn picture(&mut self, surface: u32) -> Outcome<(Vec<u8>, usize, usize, usize)> {
        let failed = |e: i915_rs::Error| {
            log("surface read", &e);
            ffi::VA_STATUS_ERROR_OPERATION_FAILED
        };
        let target = self.surfaces.get(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        Ok(match (&target.av1, &target.h264) {
            _ if target.vp9.is_some() => {
                let decoded = target.vp9.as_ref().expect("checked");
                let decoder = self.vp9.as_mut().ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
                let frame = decoder.read(decoded).map_err(failed)?;
                let sample = if frame.bit_depth > 8 { 2 } else { 1 };
                (frame.nv12, frame.width as usize, frame.height as usize, sample)
            }
            _ if target.hevc.is_some() => {
                let decoded = target.hevc.as_ref().expect("checked");
                let decoder = self.hevc.as_mut().ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
                let frame = decoder.read(decoded, [0; 4]).map_err(failed)?;
                let sample = if frame.bit_depth > 8 { 2 } else { 1 };
                (frame.nv12, frame.width as usize, frame.height as usize, sample)
            }
            (Some((decoded, grain)), _) => {
                let decoder = self.av1.as_mut().ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
                let frame = decoder.read(decoded, grain.as_ref()).map_err(failed)?;
                let sample = if frame.bit_depth > 8 { 2 } else { 1 };
                (frame.nv12, frame.width as usize, frame.height as usize, sample)
            }
            (None, Some(picture)) => {
                let (w, h) = (target.width.min(picture.layout.width), target.height.min(picture.layout.height));
                let pixels = picture.read_nv12(w, h).map_err(failed)?.ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
                (pixels, w as usize, h as usize, 1)
            }
            (None, None) => match target.processed.as_ref().or(target.upload.as_ref()) {
                Some((bo, layout, bd)) => {
                    let sample = if *bd > 8 { 2u32 } else { 1 };
                    let (w, h) = (target.width.min(layout.width / sample), target.height.min(layout.height));
                    let map = bo.map().map_err(|e| failed(e.into()))?;
                    let crop = [0, layout.width - w * sample, 0, layout.height - h];
                    let mut pixels = Vec::new();
                    let read = |at: usize, into: &mut [u8]| map.read(at, into);
                    let done = layout.detile(bo.size(), read, crop, sample, &mut self.detile, &mut pixels).map_err(|e| failed(e.into()))?;
                    if !done {
                        return Err(ffi::VA_STATUS_ERROR_OPERATION_FAILED);
                    }
                    (pixels, w as usize, h as usize, sample as usize)
                }
                None => (Vec::new(), 0, 0, 1),
            },
        })
    }

    /// Copies a surface's picture into an image: the top-left part of it if
    /// the image is smaller, with the rest left black if it is larger.
    pub fn get_image(&mut self, surface: u32, image: u32) -> Outcome<()> {
        let image = self.images.get(&image).ok_or(ffi::VA_STATUS_ERROR_INVALID_IMAGE)?;
        let (fourcc, width, height, buffer) = (image.fourcc, image.width as usize, image.height as usize, image.buffer);
        let rgb_image = fourcc == ffi::VA_FOURCC_BGRA || fourcc == ffi::VA_FOURCC_BGRX;
        let target = self.surfaces.get(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        if target.rgb != rgb_image {
            return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT);
        }
        if rgb_image {
            // Rows of four bytes per pixel; a surface never written is black.
            let mut out = vec![0u8; 4 * width * height];
            if let Some((picture, pitch)) = &target.converted {
                let mut rows = vec![0u8; picture.size() as usize];
                let read = picture.map().and_then(|map| map.read(0, &mut rows));
                read.map_err(|e| {
                    log("surface read", &e);
                    ffi::VA_STATUS_ERROR_OPERATION_FAILED
                })?;
                let bytes = 4 * width.min(target.width as usize);
                for (from, to) in rows.chunks(*pitch as usize).zip(out.chunks_mut(4 * width)).take(target.height as usize) {
                    to[..bytes].copy_from_slice(&from[..bytes]);
                }
            }
            let buffer = self.buffers.get(&buffer).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
            buffer.memory.fill(&out);
            return Ok(());
        }
        let wanted = if fourcc == ffi::VA_FOURCC_P010 { 2 } else { 1 };
        // The usual case, every frame of a video that is being copied out:
        // the image has the picture's size, and the picture goes straight
        // from the buffer the hardware decoded into to the image.
        let decoded = match (&target.av1, &target.h264) {
            _ if target.vp9.is_some() => {
                let decoded = target.vp9.as_ref().expect("checked");
                let (picture, layout) = decoded.surface();
                let (w, h) = decoded.size();
                Some((picture, layout, w, h, if decoded.bit_depth() > 8 { 2 } else { 1 }))
            }
            _ if target.hevc.is_some() => {
                let decoded = target.hevc.as_ref().expect("checked");
                let (picture, layout) = decoded.surface();
                let (w, h) = decoded.size();
                Some((picture, layout, w, h, if decoded.bit_depth() > 8 { 2 } else { 1 }))
            }
            (Some((decoded, None)), _) => {
                let (picture, layout) = decoded.surface();
                let (w, h) = decoded.size();
                Some((picture, layout, w, h, if decoded.bit_depth() > 8 { 2 } else { 1 }))
            }
            (None, Some(picture)) => {
                let (w, h) = (target.width.min(picture.layout.width), target.height.min(picture.layout.height));
                Some((picture.picture(), &picture.layout, w, h, 1))
            }
            (None, None) => target.processed.as_ref().or(target.upload.as_ref()).map(|(bo, layout, bd)| {
                let sample = if *bd > 8 { 2usize } else { 1 };
                let (w, h) = (target.width.min(layout.width / sample as u32), target.height.min(layout.height));
                (bo, layout, w, h, sample)
            }),
            _ => None,
        };
        if let Some((picture, layout, w, h, sample)) = decoded {
            if (w as usize, h as usize, sample) == (width, height, wanted) && width % 2 == 0 {
                let image = self.buffers.get(&buffer).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
                let failed = |e: std::io::Error| {
                    log("surface read", &e);
                    ffi::VA_STATUS_ERROR_OPERATION_FAILED
                };
                let map = picture.map().map_err(failed)?;
                let crop = [0, layout.width.saturating_sub(w * sample as u32), 0, layout.height.saturating_sub(h)];
                let mut at = 0;
                let read = |from: usize, into: &mut [u8]| map.read(from, into);
                let done = layout.detile_rows(picture.size(), read, crop, sample as u32, &mut self.detile, |row| {
                    image.memory.write_at(at, row);
                    at += row.len();
                    Ok(())
                });
                return match done.map_err(failed)? {
                    true => Ok(()),
                    false => Err(ffi::VA_STATUS_ERROR_OPERATION_FAILED),
                };
            }
        }
        let (pixels, have_width, have_height, sample) = self.picture(surface)?;
        if have_width > 0 && sample != wanted {
            return Err(ffi::VA_STATUS_ERROR_INVALID_IMAGE_FORMAT);
        }
        let buffer = self.buffers.get(&buffer).ok_or(ffi::VA_STATUS_ERROR_INVALID_BUFFER)?;
        let out = lay_out(pixels, have_width, have_height, wanted, width, height, width * wanted);
        buffer.memory.fill(&out);
        Ok(())
    }

    /// Writes the surface's current picture into its export copy.
    fn refresh_export(&mut self, surface: u32) -> Outcome<()> {
        let (pixels, have_width, have_height, sample) = self.picture(surface)?;
        let target = self.surfaces.get_mut(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        let Some(export) = &target.export else { return Ok(()) };
        let wanted = if export.fourcc == ffi::VA_FOURCC_P010 { 2 } else { 1 };
        if have_width > 0 && sample != wanted {
            return Err(ffi::VA_STATUS_ERROR_OPERATION_FAILED);
        }
        let (width, height) = (target.width as usize, target.height as usize);
        let out = lay_out(pixels, have_width, have_height, wanted, width, height, export.pitch);
        let written = export.buffer.map().and_then(|mut map| map.write(0, &out));
        written.map_err(|e| {
            log("export copy", &e);
            ffi::VA_STATUS_ERROR_OPERATION_FAILED
        })?;
        target.stale = false;
        Ok(())
    }

    /// Exports a surface's picture as a dma-buf: the buffer the hardware
    /// decoded into where possible, else a copy in a plain (linear) layout
    /// that any device can import, which follows what is decoded into the
    /// surface afterwards.
    pub fn export_surface(&mut self, surface: u32) -> Outcome<Exported> {
        let fourcc = self.surface_fourcc(surface)?;
        if fourcc == ffi::VA_FOURCC_BGRA {
            // The converter wrote this buffer in a plain layout: no copy.
            let target = self.surfaces.get(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
            let (buffer, pitch) = target.converted.as_ref().ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
            let fd = buffer.export_dmabuf().map_err(|e| {
                log("export", &e);
                ffi::VA_STATUS_ERROR_OPERATION_FAILED
            })?;
            return Ok(Exported {
                fd,
                fourcc,
                width: target.width,
                height: target.height,
                pitch: *pitch,
                chroma: 0,
                size: buffer.size() as u32,
                modifier: LINEAR,
            });
        }
        let sample = if fourcc == ffi::VA_FOURCC_P010 { 2 } else { 1 };
        let target = self.surfaces.get(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        // The buffer the hardware decoded into, handed out as it is: no
        // copy, in the tiled layout Intel's own drivers read. Not possible
        // while there is no picture yet, nor for a picture that gets film
        // grain (which is added on the CPU when the picture is read).
        let decoded = match (&target.av1, &target.h264) {
            _ if self.linear_exports => None,
            _ if target.vp9.is_some() => {
                let decoded = target.vp9.as_ref().expect("checked");
                let (buffer, layout) = decoded.surface();
                let (w, h) = decoded.size();
                Some((buffer, layout, w.min(target.width), h.min(target.height)))
            }
            _ if target.hevc.is_some() => {
                let decoded = target.hevc.as_ref().expect("checked");
                let (buffer, layout) = decoded.surface();
                let (w, h) = decoded.size();
                Some((buffer, layout, w.min(target.width), h.min(target.height)))
            }
            (Some((decoded, None)), _) => {
                let (buffer, layout) = decoded.surface();
                let (w, h) = decoded.size();
                Some((buffer, layout, w.min(target.width), h.min(target.height)))
            }
            (Some(_), _) => None,
            (None, Some(picture)) => Some((picture.picture(), &picture.layout, target.width, target.height)),
            (None, None) => target.processed.as_ref().or(target.upload.as_ref()).map(|(bo, layout, _)| (bo, layout, target.width, target.height)),
        };
        if let Some((buffer, layout, width, height)) = decoded {
            let fd = buffer.export_dmabuf().map_err(|e| {
                log("export", &e);
                if e.kind() == std::io::ErrorKind::Unsupported {
                    ffi::VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE
                } else {
                    ffi::VA_STATUS_ERROR_OPERATION_FAILED
                }
            })?;
            return Ok(Exported {
                fd,
                fourcc,
                width,
                height,
                pitch: layout.pitch,
                chroma: layout.pitch * layout.aligned_height,
                size: buffer.size() as u32,
                modifier: Y_TILED,
            });
        }
        let (width, height) = (target.width as usize, target.height as usize);
        let pitch = (width * sample).next_multiple_of(64);
        let size = pitch * (height + height.div_ceil(2));
        if target.export.as_ref().is_none_or(|e| e.fourcc != fourcc || e.pitch != pitch) {
            let buffer = self.dev.create_bo(size as u64).map_err(|e| {
                log("export buffer", &e);
                ffi::VA_STATUS_ERROR_ALLOCATION_FAILED
            })?;
            let target = self.surfaces.get_mut(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
            target.export = Some(Export { buffer, fourcc, pitch });
            target.stale = true;
        }
        if self.surfaces.get(&surface).is_some_and(|t| t.stale) {
            self.refresh_export(surface)?;
        }
        let target = self.surfaces.get(&surface).ok_or(ffi::VA_STATUS_ERROR_INVALID_SURFACE)?;
        let export = target.export.as_ref().ok_or(ffi::VA_STATUS_ERROR_OPERATION_FAILED)?;
        let fd = export.buffer.export_dmabuf().map_err(|e| {
            log("export", &e);
            if e.kind() == std::io::ErrorKind::Unsupported {
                ffi::VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE
            } else {
                ffi::VA_STATUS_ERROR_OPERATION_FAILED
            }
        })?;
        Ok(Exported {
            fd,
            fourcc,
            width: target.width,
            height: target.height,
            pitch: pitch as u32,
            chroma: (pitch * height) as u32,
            size: export.buffer.size() as u32,
            modifier: LINEAR,
        })
    }
}

/// Lays a picture (rows of luma, then rows of interleaved chroma, `sample`
/// bytes per sample) out at another size and row pitch: cut where the target
/// is smaller, black where it is larger.
fn lay_out(
    pixels: Vec<u8>,
    have_width: usize,
    have_height: usize,
    sample: usize,
    width: usize,
    height: usize,
    pitch: usize,
) -> Vec<u8> {
    let chroma_width = |w: usize| 2 * w.div_ceil(2);
    let chroma_rows = height.div_ceil(2);
    // The usual case, every frame of a playing video: the picture already
    // has the wanted shape, and there is nothing to do.
    if have_width == width && have_height == height && pitch == width * sample && chroma_width(width) == width {
        return pixels;
    }
    let mut out = vec![0u8; pitch * (height + chroma_rows)];
    // Chroma starts out neutral, so that whatever the picture does not cover is black, not green.
    if sample == 2 {
        for pair in out[pitch * height..].as_chunks_mut::<2>().0 {
            pair[1] = 0x80;
        }
    } else {
        out[pitch * height..].fill(0x80);
    }
    let planes = [
        (0, 0, have_width, width, have_height.min(height)),
        (have_width * have_height * sample, pitch * height, chroma_width(have_width), chroma_width(width), have_height.div_ceil(2).min(chroma_rows)),
    ];
    for (from, to, from_width, to_width, rows) in planes {
        let bytes = from_width.min(to_width) * sample;
        for row in 0..rows {
            let source = pixels.get(from + row * from_width * sample..).and_then(|s| s.get(..bytes));
            let dest = out.get_mut(to + row * pitch..).and_then(|d| d.get_mut(..bytes));
            if let (Some(source), Some(dest)) = (source, dest) {
                dest.copy_from_slice(source);
            }
        }
    }
    out
}

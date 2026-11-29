//! A VA-API driver on top of i915-rs: lets applications that decode through
//! libva (ffmpeg, mpv, ...) use this project's decode stack.
//!
//! This file is the C boundary and nothing else: each function checks the
//! pointers libva passes, copies values in and out, and calls into
//! [`driver::Driver`], which is safe Rust. Decoded pictures are read back as
//! NV12 images (`vaGetImage` / `vaDeriveImage`) or handed out as dma-bufs
//! (`vaExportSurfaceHandle`), the hardware's own buffer where possible.

#![allow(non_upper_case_globals)]
#![deny(unsafe_op_in_unsafe_fn)]

#[allow(non_upper_case_globals, non_camel_case_types, non_snake_case, dead_code, clippy::all)]
mod ffi;

mod av1;
mod enc;
mod hevc;
mod legacy;
mod vp9;
mod driver;
mod mem;

use driver::{encode_entrypoint_of, entrypoint_of, Driver, Outcome, Pipeline, MAX_SIZE, PROCESSING, PROFILES};
use ffi::*;
use std::ffi::{c_int, c_uint, c_void};
use std::sync::Mutex;

/// The driver's state as libva holds it. The device types inside are not
/// `Send` (reference counts, raw mappings), but they never leave this box and
/// are only touched with the mutex held.
struct State(Mutex<Driver>);
// SAFETY: see above; every access goes through the mutex, so the state is
// used by one thread at a time, and nothing inside is tied to a thread.
unsafe impl Send for State {}
// SAFETY: as for `Send`.
unsafe impl Sync for State {}

// Prefix with "Intel iHD driver" so Chromium/Brave's VaapiWrapper accepts this
// driver while still identifying i915-rs (Rust) in diagnostics.
const VENDOR: &std::ffi::CStr = c"Intel iHD driver - i915-rs VA driver (Rust)";

/// Runs `f` with the driver locked and turns its result into a VA status.
/// A panic becomes an error: it must not unwind into C.
///
/// # Safety
/// `ctx` must be the driver context libva passes to a driver function.
unsafe fn with(ctx: VADriverContextP, f: impl FnOnce(&mut Driver) -> Outcome<()>) -> VAStatus {
    // SAFETY: per the contract, `ctx` is libva's live context, whose driver
    // data we set in `init` to a leaked `Box<State>` (or left null).
    let state = unsafe { ctx.as_ref().and_then(|c| c.pDriverData.cast::<State>().as_ref()) };
    let Some(state) = state else { return VA_STATUS_ERROR_INVALID_DISPLAY as VAStatus };
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let mut driver = state.0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        f(&mut driver)
    }));
    match outcome {
        Ok(Ok(())) => VA_STATUS_SUCCESS as VAStatus,
        Ok(Err(status)) => status as VAStatus,
        Err(_) => VA_STATUS_ERROR_OPERATION_FAILED as VAStatus,
    }
}

/// Runs `waiter` under the driver lock; if GPU work is pending, releases the
/// lock while blocking on the GPU so other threads (such as `hwupload`) keep
/// running, then re-acquires the lock to run `finish`.
///
/// # Safety
/// `ctx` must be the driver context libva passes to a driver function.
unsafe fn with_wait(
    ctx: VADriverContextP,
    timeout_ns: i64,
    waiter: impl FnOnce(&Driver) -> Outcome<Option<i915_rs::drm::Waiter>>,
    finish: impl FnOnce(&mut Driver) -> Outcome<()>,
) -> VAStatus {
    // SAFETY: per the contract, `ctx` is libva's live context, whose driver
    // data we set in `init` to a leaked `Box<State>` (or left null).
    let state = unsafe { ctx.as_ref().and_then(|c| c.pDriverData.cast::<State>().as_ref()) };
    let Some(state) = state else { return VA_STATUS_ERROR_INVALID_DISPLAY as VAStatus };
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let pending = {
            let driver = state.0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
            waiter(&driver)?
        };
        if let Some(w) = pending {
            match w.wait(timeout_ns) {
                Ok(true) => {}
                Ok(false) => return Err(VA_STATUS_ERROR_TIMEDOUT),
                Err(_) => return Err(VA_STATUS_ERROR_OPERATION_FAILED),
            }
        }
        let mut driver = state.0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        finish(&mut driver)
    }));
    match outcome {
        Ok(Ok(())) => VA_STATUS_SUCCESS as VAStatus,
        Ok(Err(status)) => status as VAStatus,
        Err(_) => VA_STATUS_ERROR_OPERATION_FAILED as VAStatus,
    }
}

/// Default GPU wait timeout (5 seconds) for blocking VA sync/map calls.
const WAIT_TIMEOUT_NS: i64 = 5_000_000_000;

fn clamp_timeout(timeout_ns: u64) -> i64 {
    if timeout_ns == VA_TIMEOUT_INFINITE as u64 || timeout_ns > WAIT_TIMEOUT_NS as u64 {
        WAIT_TIMEOUT_NS
    } else {
        timeout_ns as i64
    }
}

/// Stores `value` through a pointer from libva, if there is one.
///
/// # Safety
/// `to`, if not null, must be valid for writing a `T`.
unsafe fn put<T>(to: *mut T, value: T) -> Outcome<()> {
    if to.is_null() {
        return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
    }
    // SAFETY: not null, and valid for a write per the contract.
    unsafe { to.write(value) };
    Ok(())
}

/// The `count` values at `list` as a vector (empty for a null list).
///
/// # Safety
/// `list`, if not null, must be valid for reading `count` values.
unsafe fn take<T: Copy>(list: *const T, count: usize) -> Vec<T> {
    if list.is_null() || count > 1 << 16 {
        return Vec::new();
    }
    // SAFETY: not null, and readable for `count` values per the contract.
    (0..count).map(|i| unsafe { list.add(i).read() }).collect()
}

unsafe extern "C" fn terminate(ctx: VADriverContextP) -> VAStatus {
    // SAFETY: libva's live context; the driver data is our leaked box, taken
    // back exactly once (the pointer is cleared).
    unsafe {
        if let Some(c) = ctx.as_mut() {
            let state = std::mem::replace(&mut c.pDriverData, std::ptr::null_mut()).cast::<State>();
            if !state.is_null() {
                let state = Box::from_raw(state);
                // A panic while tearing down must not cross into C.
                let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || drop(state)));
            }
        }
    }
    VA_STATUS_SUCCESS as VAStatus
}

unsafe extern "C" fn query_config_profiles(ctx: VADriverContextP, list: *mut VAProfile, count: *mut c_int) -> VAStatus {
    // SAFETY: libva provides room for `max_profiles` entries, which `init` set to our count.
    unsafe {
        with(ctx, |_| {
            if list.is_null() {
                return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
            }
            for (i, profile) in PROFILES.into_iter().enumerate() {
                list.add(i).write(profile);
            }
            put(count, PROFILES.len() as c_int)
        })
    }
}

unsafe extern "C" fn query_config_entrypoints(
    ctx: VADriverContextP,
    profile: VAProfile,
    list: *mut VAEntrypoint,
    count: *mut c_int,
) -> VAStatus {
    // SAFETY: libva provides room for `max_entrypoints` (at least one) entries.
    unsafe {
        with(ctx, |driver| {
            if !PROFILES.contains(&profile) {
                return Err(VA_STATUS_ERROR_UNSUPPORTED_PROFILE);
            }
            put(list, entrypoint_of(profile))?;
            let encode_ep = encode_entrypoint_of(profile)
                .filter(|_| profile != VAProfile_VAProfileVP9Profile0 || driver.huc_ready());
            if let Some(ep) = encode_ep {
                put(list.add(1), ep)?;
                return put(count, 2);
            }
            put(count, 1)
        })
    }
}

/// The value of a configuration attribute for encoding, or "not supported":
/// 8-bit 4:2:0 (and 10-bit 4:2:0 for HEVC Main 10), CQP (plus CBR and VBR when
/// HuC firmware is authenticated), headers packed by the application, one slice.
fn encode_attribute(profile: VAProfile, kind: VAConfigAttribType, huc: bool) -> u32 {
    const PACKED_HEADERS: u32 = 0x1f;
    let hevc = profile == VAProfile_VAProfileHEVCMain || profile == VAProfile_VAProfileHEVCMain10;
    let hevc10 = profile == VAProfile_VAProfileHEVCMain10;
    let vp9 = profile == VAProfile_VAProfileVP9Profile0;
    let jpeg = profile == VAProfile_VAProfileJPEGBaseline;
    if jpeg {
        return match kind {
            VAConfigAttribType_VAConfigAttribRTFormat => VA_RT_FORMAT_YUV420,
            // Baseline interleaved: max 3 components, 1 scan, 2 Huffman tables, 3 quant tables.
            VAConfigAttribType_VAConfigAttribEncJPEG => (3 << 4) | (1 << 7) | (2 << 11) | (3 << 14),
            VAConfigAttribType_VAConfigAttribEncPackedHeaders => VA_ENC_PACKED_HEADER_RAW_DATA,
            VAConfigAttribType_VAConfigAttribEncQualityRange => 100,
            VAConfigAttribType_VAConfigAttribRateControl => VA_RC_NONE | VA_RC_CQP,
            _ => VA_ATTRIB_NOT_SUPPORTED,
        };
    }
    match kind {
        // HEVC VDEnc supports up to 3 L0 + 3 L1 references (true bi-directional
        // B-frames and GPB), and is coded with the tools and block sizes iHD
        // announces for this hardware. H.264/VP9 VDEnc LP support up to 3 L0 refs.
        VAConfigAttribType_VAConfigAttribEncMaxRefFrames if hevc => 3 | (3 << 16),
        VAConfigAttribType_VAConfigAttribPredictionDirection if hevc => {
            VA_PREDICTION_DIRECTION_PREVIOUS | VA_PREDICTION_DIRECTION_FUTURE | VA_PREDICTION_DIRECTION_BI_NOT_EMPTY
        }
        VAConfigAttribType_VAConfigAttribEncHEVCFeatures if hevc => 0x0190_0464,
        VAConfigAttribType_VAConfigAttribEncHEVCBlockSizes if hevc => 0x88cf,
        VAConfigAttribType_VAConfigAttribRTFormat if hevc10 => VA_RT_FORMAT_YUV420_10,
        VAConfigAttribType_VAConfigAttribRTFormat => VA_RT_FORMAT_YUV420,
        VAConfigAttribType_VAConfigAttribRateControl => {
            if huc {
                VA_RC_CQP | VA_RC_CBR | VA_RC_VBR
            } else {
                VA_RC_CQP
            }
        }
        VAConfigAttribType_VAConfigAttribEncPackedHeaders if vp9 => 0,
        VAConfigAttribType_VAConfigAttribEncPackedHeaders => PACKED_HEADERS,
        VAConfigAttribType_VAConfigAttribEncMaxRefFrames => 3,
        VAConfigAttribType_VAConfigAttribEncMaxSlices => 1,
        _ => VA_ATTRIB_NOT_SUPPORTED,
    }
}

/// The value of a configuration attribute for a profile, or "not supported".
fn attribute(profile: VAProfile, kind: VAConfigAttribType) -> u32 {
    match kind {
        VAConfigAttribType_VAConfigAttribRTFormat if profile == VAProfile_VAProfileHEVCMain10 => VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_YUV420_10,
        VAConfigAttribType_VAConfigAttribRTFormat if profile == VAProfile_VAProfileVP9Profile2 => VA_RT_FORMAT_YUV420_10,
        VAConfigAttribType_VAConfigAttribRTFormat if profile == VAProfile_VAProfileAV1Profile0 => {
            VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_YUV420_10
        }
        VAConfigAttribType_VAConfigAttribRTFormat if profile == PROCESSING => {
            VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_YUV420_10 | VA_RT_FORMAT_RGB32
        }
        VAConfigAttribType_VAConfigAttribRTFormat => VA_RT_FORMAT_YUV420,
        VAConfigAttribType_VAConfigAttribDecJPEG if profile == VAProfile_VAProfileJPEGBaseline => 0,
        VAConfigAttribType_VAConfigAttribDecSliceMode => VA_DEC_SLICE_MODE_NORMAL,
        _ => VA_ATTRIB_NOT_SUPPORTED,
    }
}

unsafe extern "C" fn get_config_attributes(
    ctx: VADriverContextP,
    profile: VAProfile,
    entrypoint: VAEntrypoint,
    list: *mut VAConfigAttrib,
    count: c_int,
) -> VAStatus {
    // SAFETY: `list` holds `count` attributes that the caller owns.
    unsafe {
        with(ctx, |driver| {
            if !PROFILES.contains(&profile) {
                return Err(VA_STATUS_ERROR_UNSUPPORTED_PROFILE);
            }
            if list.is_null() {
                return Ok(());
            }
            let huc = driver.huc_ready();
            let is_encode = encode_entrypoint_of(profile) == Some(entrypoint);
            for i in 0..count.clamp(0, 1 << 10) as usize {
                let entry = list.add(i);
                (*entry).value = if is_encode {
                    encode_attribute(profile, (*entry).type_, huc)
                } else {
                    attribute(profile, (*entry).type_)
                };
            }
            Ok(())
        })
    }
}

unsafe extern "C" fn create_config(
    ctx: VADriverContextP,
    profile: VAProfile,
    entrypoint: VAEntrypoint,
    attributes: *mut VAConfigAttrib,
    count: c_int,
    config: *mut VAConfigID,
) -> VAStatus {
    // SAFETY: `attributes` holds `count` entries; `config` is an out pointer.
    unsafe {
        let wanted = take(attributes.cast_const(), count.max(0) as usize);
        with(ctx, |driver| {
            let encode = encode_entrypoint_of(profile) == Some(entrypoint);
            let supported_rc = encode_attribute(profile, VAConfigAttribType_VAConfigAttribRateControl, driver.huc_ready());
            let mut rc_mode = VA_RC_CQP;
            for a in &wanted {
                if a.type_ == VAConfigAttribType_VAConfigAttribRateControl && encode {
                    if a.value & supported_rc == 0 {
                        return Err(VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
                    }
                    rc_mode = a.value & supported_rc;
                }
                if a.type_ == VAConfigAttribType_VAConfigAttribRTFormat {
                    let allowed = if encode {
                        encode_attribute(profile, a.type_, driver.huc_ready())
                    } else {
                        attribute(profile, a.type_)
                    };
                    if a.value & allowed == 0 {
                        return Err(VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
                    }
                }
            }
            put(config, driver.create_config(profile, entrypoint, rc_mode)?)
        })
    }
}

unsafe extern "C" fn destroy_config(ctx: VADriverContextP, config: VAConfigID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.destroy_config(config)) }
}

unsafe extern "C" fn query_config_attributes(
    ctx: VADriverContextP,
    config: VAConfigID,
    profile: *mut VAProfile,
    entrypoint: *mut VAEntrypoint,
    list: *mut VAConfigAttrib,
    count: *mut c_int,
) -> VAStatus {
    // SAFETY: out pointers from libva; `list` has room for `max_attributes` (at least one).
    unsafe {
        with(ctx, |driver| {
            let configured = driver.config(config)?;
            put(profile, configured)?;
            put(entrypoint, entrypoint_of(configured))?;
            let kind = VAConfigAttribType_VAConfigAttribRTFormat;
            put(list, VAConfigAttrib { type_: kind, value: attribute(configured, kind) })?;
            put(count, 1)
        })
    }
}

/// Creates `count` surfaces and writes their ids to `out`.
///
/// # Safety
/// `out` must have room for `count` ids.
unsafe fn make_surfaces(
    ctx: VADriverContextP,
    width: u32,
    height: u32,
    rgb: bool,
    ten_bit: bool,
    out: *mut VASurfaceID,
    count: u32,
) -> VAStatus {
    // SAFETY: `out` has room for `count` ids, per the contract.
    unsafe {
        with(ctx, |driver| {
            if out.is_null() || count > 1024 {
                return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
            }
            let mut made = Vec::new();
            for _ in 0..count {
                match driver.create_surface(width, height, rgb, ten_bit) {
                    Ok(id) => made.push(id),
                    Err(status) => {
                        for id in made {
                            let _ = driver.destroy_surface(id);
                        }
                        return Err(status);
                    }
                }
            }
            for (i, id) in made.into_iter().enumerate() {
                out.add(i).write(id);
            }
            Ok(())
        })
    }
}

unsafe extern "C" fn create_surfaces(
    ctx: VADriverContextP,
    width: c_int,
    height: c_int,
    format: c_int,
    count: c_int,
    surfaces: *mut VASurfaceID,
) -> VAStatus {
    if format as u32 & FORMATS == 0 {
        return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT as VAStatus;
    }
    // SAFETY: `surfaces` has room for `count` ids.
    unsafe {
        let fmt = format as u32;
        let rgb = fmt & VA_RT_FORMAT_RGB32 != 0;
        let ten_bit = !rgb && fmt & VA_RT_FORMAT_YUV420_10 != 0 && fmt & VA_RT_FORMAT_YUV420 == 0;
        make_surfaces(ctx, width.max(0) as u32, height.max(0) as u32, rgb, ten_bit, surfaces, count.max(0) as u32)
    }
}

unsafe extern "C" fn create_surfaces2(
    ctx: VADriverContextP,
    format: c_uint,
    width: c_uint,
    height: c_uint,
    surfaces: *mut VASurfaceID,
    count: c_uint,
    attributes: *mut VASurfaceAttrib,
    attribute_count: c_uint,
) -> VAStatus {
    if format & FORMATS == 0 {
        return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT as VAStatus;
    }
    // SAFETY: `attributes` holds `attribute_count` entries; `surfaces` has room for `count` ids.
    unsafe {
        let mut rgb = format & VA_RT_FORMAT_RGB32 != 0;
        let mut ten_bit = !rgb && format & VA_RT_FORMAT_YUV420_10 != 0 && format & VA_RT_FORMAT_YUV420 == 0;
        for a in take(attributes.cast_const(), attribute_count as usize) {
            let settable = a.flags & VA_SURFACE_ATTRIB_SETTABLE != 0;
            // Only a value that says it is an integer is read as one.
            let integer = a.value.type_ == VAGenericValueType_VAGenericValueTypeInteger;
            let value = if integer { a.value.value.i as u32 } else { u32::MAX };
            let acceptable = match a.type_ {
                VASurfaceAttribType_VASurfaceAttribPixelFormat if settable && RGB_FORMATS.contains(&value) => {
                    rgb = true;
                    ten_bit = false;
                    true
                }
                VASurfaceAttribType_VASurfaceAttribPixelFormat if settable && value == VA_FOURCC_P010 => {
                    ten_bit = true;
                    true
                }
                VASurfaceAttribType_VASurfaceAttribPixelFormat if settable && value == VA_FOURCC_NV12 => {
                    ten_bit = false;
                    true
                }
                VASurfaceAttribType_VASurfaceAttribPixelFormat => value == VA_FOURCC_NV12 || value == VA_FOURCC_P010,
                VASurfaceAttribType_VASurfaceAttribMemoryType => value == VA_SURFACE_ATTRIB_MEM_TYPE_VA,
                // Surfaces backed by someone else's buffers: the hardware
                // cannot decode into those.
                VASurfaceAttribType_VASurfaceAttribExternalBufferDescriptor => false,
                _ => true,
            };
            if settable && !acceptable {
                return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE as VAStatus;
            }
        }
        make_surfaces(ctx, width, height, rgb, ten_bit, surfaces, count)
    }
}

unsafe extern "C" fn destroy_surfaces(ctx: VADriverContextP, list: *mut VASurfaceID, count: c_int) -> VAStatus {
    // SAFETY: `list` holds `count` ids.
    unsafe {
        let ids = take(list.cast_const(), count.max(0) as usize);
        with(ctx, |driver| {
            for id in ids {
                let _ = driver.destroy_surface(id);
            }
            Ok(())
        })
    }
}

unsafe extern "C" fn create_context(
    ctx: VADriverContextP,
    config: VAConfigID,
    width: c_int,
    height: c_int,
    _flag: c_int,
    _targets: *mut VASurfaceID,
    _target_count: c_int,
    context: *mut VAContextID,
) -> VAStatus {
    // SAFETY: `context` is an out pointer.
    unsafe { with(ctx, |driver| put(context, driver.create_context(config, width.max(0) as u32, height.max(0) as u32)?)) }
}

unsafe extern "C" fn destroy_context(ctx: VADriverContextP, context: VAContextID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.destroy_context(context)) }
}

unsafe extern "C" fn create_buffer(
    ctx: VADriverContextP,
    _context: VAContextID,
    kind: VABufferType,
    size: c_uint,
    elements: c_uint,
    data: *mut c_void,
    buffer: *mut VABufferID,
) -> VAStatus {
    // SAFETY: `data`, if given, holds `size * elements` bytes; `buffer` is an out pointer.
    unsafe {
        let bytes = (size as usize).checked_mul(elements as usize).filter(|&n| n <= 64 << 20);
        let initial = match (data.is_null(), bytes) {
            (false, Some(n)) => Some(std::slice::from_raw_parts(data.cast::<u8>().cast_const(), n).to_vec()),
            _ => None,
        };
        with(ctx, |driver| {
            put(buffer, driver.create_buffer(kind, size as usize, elements as usize, initial.as_deref())?)
        })
    }
}

unsafe extern "C" fn buffer_set_num_elements(ctx: VADriverContextP, buffer: VABufferID, elements: c_uint) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.set_elements(buffer, elements as usize)) }
}

unsafe extern "C" fn map_buffer(ctx: VADriverContextP, buffer: VABufferID, out: *mut *mut c_void) -> VAStatus {
    // SAFETY: `out` is an out pointer. The memory handed out stays allocated
    // for as long as the application may use the pointer (see `Driver::bury`).
    // If this is a coded buffer with an async encode in flight, wait unlocked
    // and populate it before returning the pointer.
    unsafe {
        with_wait(
            ctx,
            WAIT_TIMEOUT_NS,
            |driver| driver.waiter_for_buffer(buffer),
            |driver| {
                driver.finish_buffer(buffer)?;
                put(out, driver.map_buffer(buffer)?.cast::<c_void>())
            },
        )
    }
}

unsafe extern "C" fn map_buffer2(ctx: VADriverContextP, buffer: VABufferID, out: *mut *mut c_void, _flags: u32) -> VAStatus {
    // SAFETY: as for `map_buffer`.
    unsafe { map_buffer(ctx, buffer, out) }
}

unsafe extern "C" fn unmap_buffer(ctx: VADriverContextP, buffer: VABufferID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.unmap_buffer(buffer)) }
}

unsafe extern "C" fn destroy_buffer(ctx: VADriverContextP, buffer: VABufferID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.destroy_buffer(buffer)) }
}

unsafe extern "C" fn buffer_info(
    ctx: VADriverContextP,
    buffer: VABufferID,
    kind: *mut VABufferType,
    size: *mut c_uint,
    elements: *mut c_uint,
) -> VAStatus {
    // SAFETY: out pointers from libva.
    unsafe {
        with(ctx, |driver| {
            let b = driver.buffer(buffer)?;
            put(kind, b.kind)?;
            put(size, b.element_size as c_uint)?;
            put(elements, b.elements as c_uint)
        })
    }
}

unsafe extern "C" fn begin_picture(ctx: VADriverContextP, context: VAContextID, target: VASurfaceID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.begin_picture(context, target)) }
}

unsafe extern "C" fn render_picture(
    ctx: VADriverContextP,
    context: VAContextID,
    buffers: *mut VABufferID,
    count: c_int,
) -> VAStatus {
    // SAFETY: `buffers` holds `count` ids. A pipeline parameter buffer may
    // point at a rectangle in the application's memory, which the interface
    // requires to be valid during this call; it is read here and now.
    unsafe {
        let ids = take(buffers.cast_const(), count.max(0) as usize);
        with(ctx, |driver| {
            for id in ids {
                if driver.buffer(id)?.kind != VABufferType_VAProcPipelineParameterBufferType {
                    driver.render_picture(context, &[id])?;
                    continue;
                }
                let parameters: VAProcPipelineParameterBuffer = mem::read(&driver.buffer(id)?.memory.snapshot())?;
                // The rectangles are behind pointers the application put
                // into the buffer; nothing says they are aligned.
                let rectangle = |p: *const VARectangle| (!p.is_null()).then(|| p.read_unaligned());
                let region = match rectangle(parameters.surface_region) {
                    Some(r) if r.x != 0 || r.y != 0 => return Err(VA_STATUS_ERROR_UNIMPLEMENTED),
                    Some(r) => Some((r.width as u32, r.height as u32)),
                    None => None,
                };
                // Only filling the whole output surface is offered.
                if rectangle(parameters.output_region).is_some_and(|r| r.x != 0 || r.y != 0) {
                    return Err(VA_STATUS_ERROR_UNIMPLEMENTED);
                }
                let mut filters = i915_rs::sfc::Filters {
                    color_standard: match parameters.surface_color_standard {
                        _VAProcColorStandardType_VAProcColorStandardBT709
                        | _VAProcColorStandardType_VAProcColorStandardXVYCC709 => i915_rs::sfc::ColorStandard::Bt709,
                        _VAProcColorStandardType_VAProcColorStandardBT2020 => i915_rs::sfc::ColorStandard::Bt2020,
                        _ => i915_rs::sfc::ColorStandard::Bt601,
                    },
                    ..i915_rs::sfc::Filters::default()
                };
                if !parameters.filters.is_null() && parameters.num_filters > 0 {
                    let filter_ids = take(parameters.filters.cast_const(), (parameters.num_filters as usize).min(16));
                    let mut cb = i915_rs::sfc::ColorBalance::default();
                    let mut cb_active = false;
                    for fid in filter_ids {
                        let fbuf = driver.buffer(fid)?;
                        if fbuf.kind != VABufferType_VAProcFilterParameterBufferType {
                            return Err(VA_STATUS_ERROR_INVALID_BUFFER);
                        }
                        let raw = fbuf.memory.snapshot();
                        if raw.len() < 4 {
                            return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
                        }
                        let ftype = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
                        match ftype {
                            _VAProcFilterType_VAProcFilterNoiseReduction => {
                                let p: VppFilterParam = mem::read(&raw)?;
                                filters.denoise = p.value.clamp(0.0, 64.0);
                            }
                            _VAProcFilterType_VAProcFilterSharpening => {
                                let p: VppFilterParam = mem::read(&raw)?;
                                filters.sharpness = p.value.clamp(0.0, 64.0);
                            }
                            _VAProcFilterType_VAProcFilterDeinterlacing => {
                                let p: VppFilterDeinterlace = mem::read(&raw)?;
                                if p.algorithm != 0 {
                                    filters.deinterlace = Some(i915_rs::sfc::Deinterlace {
                                        bottom_field_first: p.flags & VA_DEINTERLACING_BOTTOM_FIELD_FIRST != 0,
                                        bottom_field: p.flags & VA_DEINTERLACING_BOTTOM_FIELD != 0,
                                    });
                                }
                            }
                            _VAProcFilterType_VAProcFilterColorBalance => {
                                let elem_sz = std::mem::size_of::<VppFilterColorBalance>();
                                let count = fbuf.elements.min(raw.len() / elem_sz);
                                for chunk in raw[..count * elem_sz].chunks_exact(elem_sz) {
                                    let p: VppFilterColorBalance = mem::read(chunk)?;
                                    cb_active = true;
                                    match p.attrib {
                                        1 => cb.hue = p.value,
                                        2 => cb.saturation = p.value,
                                        3 => cb.brightness = p.value,
                                        4 => cb.contrast = p.value,
                                        _ => {}
                                    }
                                }
                            }
                            _VAProcFilterType_VAProcFilterNone => {}
                            _ => return Err(VA_STATUS_ERROR_UNSUPPORTED_FILTER),
                        }
                    }
                    if cb_active {
                        filters.color_balance = Some(cb);
                    }
                }
                driver.set_pipeline(context, Pipeline { source: parameters.surface, region, filters })?;
            }
            Ok(())
        })
    }
}

unsafe extern "C" fn end_picture(ctx: VADriverContextP, context: VAContextID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.end_picture(context)) }
}

unsafe extern "C" fn sync_surface(ctx: VADriverContextP, surface: VASurfaceID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe {
        with_wait(
            ctx,
            WAIT_TIMEOUT_NS,
            |driver| driver.waiter_for_surface(surface),
            |driver| driver.finish_surface(surface),
        )
    }
}

unsafe extern "C" fn sync_surface2(ctx: VADriverContextP, surface: VASurfaceID, timeout_ns: u64) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe {
        with_wait(
            ctx,
            clamp_timeout(timeout_ns),
            |driver| driver.waiter_for_surface(surface),
            |driver| driver.finish_surface(surface),
        )
    }
}

unsafe extern "C" fn sync_buffer(ctx: VADriverContextP, buffer: VABufferID, timeout_ns: u64) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe {
        with_wait(
            ctx,
            clamp_timeout(timeout_ns),
            |driver| driver.waiter_for_buffer(buffer),
            |driver| driver.finish_buffer(buffer),
        )
    }
}

unsafe extern "C" fn query_surface_status(ctx: VADriverContextP, surface: VASurfaceID, status: *mut VASurfaceStatus) -> VAStatus {
    // SAFETY: `status` is an out pointer.
    unsafe {
        with(ctx, |driver| {
            if !driver.has_surface(surface) {
                return Err(VA_STATUS_ERROR_INVALID_SURFACE);
            }
            put(status, VASurfaceStatus_VASurfaceReady)
        })
    }
}

/// Surface formats on offer: 8-bit 4:2:0, 10-bit for AV1, and RGB as the
/// output of video processing.
const FORMATS: u32 = VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_YUV420_10 | VA_RT_FORMAT_RGB32;
/// Blue, green, red and alpha (or padding) in memory order.
const RGB_FORMATS: [u32; 2] = [VA_FOURCC_BGRA, VA_FOURCC_BGRX];
const IMAGE_FORMATS: [u32; 4] = [VA_FOURCC_NV12, VA_FOURCC_P010, VA_FOURCC_BGRA, VA_FOURCC_BGRX];

fn image_format(fourcc: u32) -> VAImageFormat {
    if RGB_FORMATS.contains(&fourcc) {
        return VAImageFormat {
            fourcc,
            byte_order: VA_LSB_FIRST,
            bits_per_pixel: 32,
            depth: if fourcc == VA_FOURCC_BGRA { 32 } else { 24 },
            red_mask: 0x00ff_0000,
            green_mask: 0x0000_ff00,
            blue_mask: 0x0000_00ff,
            alpha_mask: if fourcc == VA_FOURCC_BGRA { 0xff00_0000 } else { 0 },
            ..Default::default()
        };
    }
    let bits_per_pixel = if fourcc == VA_FOURCC_P010 { 24 } else { 12 };
    VAImageFormat { fourcc, byte_order: VA_LSB_FIRST, bits_per_pixel, ..Default::default() }
}

unsafe extern "C" fn query_image_formats(ctx: VADriverContextP, list: *mut VAImageFormat, count: *mut c_int) -> VAStatus {
    // SAFETY: `list` has room for `max_image_formats` (four) entries.
    unsafe {
        with(ctx, |_| {
            if list.is_null() {
                return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
            }
            for (i, fourcc) in IMAGE_FORMATS.into_iter().enumerate() {
                list.add(i).write(image_format(fourcc));
            }
            put(count, IMAGE_FORMATS.len() as c_int)
        })
    }
}

/// Describes a new image of `width` x `height` to the application.
fn describe(fourcc: u32, id: u32, buffer: u32, size: usize, width: u32, height: u32) -> VAImage {
    if RGB_FORMATS.contains(&fourcc) {
        return VAImage {
            image_id: id,
            format: image_format(fourcc),
            buf: buffer,
            width: width as u16,
            height: height as u16,
            data_size: size as u32,
            num_planes: 1,
            pitches: [4 * width, 0, 0],
            ..Default::default()
        };
    }
    let sample = if fourcc == VA_FOURCC_P010 { 2 } else { 1 };
    VAImage {
        image_id: id,
        format: image_format(fourcc),
        buf: buffer,
        width: width as u16,
        height: height as u16,
        data_size: size as u32,
        num_planes: 2,
        pitches: [sample * width, sample * 2 * width.div_ceil(2), 0],
        offsets: [0, sample * width * height, 0],
        ..Default::default()
    }
}

unsafe extern "C" fn create_image(
    ctx: VADriverContextP,
    format: *mut VAImageFormat,
    width: c_int,
    height: c_int,
    image: *mut VAImage,
) -> VAStatus {
    // SAFETY: `format` points at a format, `image` is an out pointer.
    unsafe {
        let fourcc = format.as_ref().map(|f| f.fourcc);
        with(ctx, |driver| {
            let fourcc = fourcc.ok_or(VA_STATUS_ERROR_INVALID_IMAGE_FORMAT)?;
            let (width, height) = (width.max(0) as u32, height.max(0) as u32);
            let (id, buffer, size) = driver.create_image(fourcc, width, height)?;
            put(image, describe(fourcc, id, buffer, size, width, height))
        })
    }
}

// A derived image is a copy taken now, not a window onto the surface: the
// surface is tiled in GPU memory and has no linear layout to expose.
unsafe extern "C" fn derive_image(ctx: VADriverContextP, surface: VASurfaceID, image: *mut VAImage) -> VAStatus {
    // SAFETY: `image` is an out pointer.
    unsafe {
        with(ctx, |driver| {
            let (width, height) = driver.surface_size(surface)?;
            let fourcc = driver.surface_fourcc(surface)?;
            let has_picture = driver.has_picture(surface)?;
            let (id, buffer, size) = driver.create_image(fourcc, width, height)?;
            if has_picture {
                if let Err(status) = driver.get_image(surface, id) {
                    let _ = driver.destroy_image(id);
                    return Err(status);
                }
            }
            driver.derived(id, surface);
            put(image, describe(fourcc, id, buffer, size, width, height))
        })
    }
}

unsafe extern "C" fn destroy_image(ctx: VADriverContextP, image: VAImageID) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe { with(ctx, |driver| driver.destroy_image(image)) }
}

unsafe extern "C" fn get_image(
    ctx: VADriverContextP,
    surface: VASurfaceID,
    x: c_int,
    y: c_int,
    _width: c_uint,
    _height: c_uint,
    image: VAImageID,
) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe {
        with(ctx, |driver| {
            if x != 0 || y != 0 {
                return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
            }
            driver.get_image(surface, image)
        })
    }
}

const fn fourcc(code: &[u8; 4]) -> u32 {
    code[0] as u32 | (code[1] as u32) << 8 | (code[2] as u32) << 16 | (code[3] as u32) << 24
}

unsafe extern "C" fn export_surface_handle(
    ctx: VADriverContextP,
    surface: VASurfaceID,
    memory_type: u32,
    flags: u32,
    descriptor: *mut c_void,
) -> VAStatus {
    // SAFETY: for this memory type `descriptor` points at a
    // VADRMPRIMESurfaceDescriptor for us to fill in.
    unsafe {
        with(ctx, |driver| {
            if memory_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 {
                return Err(VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE);
            }
            if descriptor.is_null() {
                return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
            }
            let exported = driver.export_surface(surface)?;
            let wide = exported.fourcc == VA_FOURCC_P010;
            let rgb = exported.fourcc == VA_FOURCC_BGRA;
            let mut d = VADRMPRIMESurfaceDescriptor {
                fourcc: exported.fourcc,
                width: exported.width,
                height: exported.height,
                num_objects: 1,
                ..Default::default()
            };
            // The descriptor passes to the application, which closes it.
            d.objects[0].fd = std::os::fd::IntoRawFd::into_raw_fd(exported.fd);
            d.objects[0].size = exported.size;
            d.objects[0].drm_format_modifier = exported.modifier;
            if rgb {
                d.num_layers = 1;
                d.layers[0].drm_format = fourcc(b"AR24");
                d.layers[0].num_planes = 1;
                d.layers[0].pitch[0] = exported.pitch;
            } else if flags & VA_EXPORT_SURFACE_SEPARATE_LAYERS != 0 {
                // One layer per plane: luma, then the two chroma samples together.
                let formats = if wide { [fourcc(b"R16 "), fourcc(b"GR32")] } else { [fourcc(b"R8  "), fourcc(b"GR88")] };
                d.num_layers = 2;
                for (layer, (format, offset)) in formats.into_iter().zip([0, exported.chroma]).enumerate() {
                    d.layers[layer].drm_format = format;
                    d.layers[layer].num_planes = 1;
                    d.layers[layer].offset[0] = offset;
                    d.layers[layer].pitch[0] = exported.pitch;
                }
            } else {
                d.num_layers = 1;
                d.layers[0].drm_format = if wide { fourcc(b"P010") } else { fourcc(b"NV12") };
                d.layers[0].num_planes = 2;
                d.layers[0].offset = [0, exported.chroma, 0, 0];
                d.layers[0].pitch = [exported.pitch, exported.pitch, 0, 0];
            }
            descriptor.cast::<VADRMPRIMESurfaceDescriptor>().write(d);
            Ok(())
        })
    }
}

unsafe extern "C" fn query_surface_error(
    _: VADriverContextP,
    _: VASurfaceID,
    _: VAStatus,
    _: *mut *mut c_void,
) -> VAStatus {
    UNIMPLEMENTED
}

/// Writes the surface attributes we offer to `list` (if any) and their number to `count`.
unsafe extern "C" fn query_surface_attributes(
    ctx: VADriverContextP,
    config: VAConfigID,
    list: *mut VASurfaceAttrib,
    count: *mut c_uint,
) -> VAStatus {
    let integer = |kind, flags, value: u32| VASurfaceAttrib {
        type_: kind,
        flags,
        value: VAGenericValue {
            type_: VAGenericValueType_VAGenericValueTypeInteger,
            value: _VAGenericValue__bindgen_ty_1 { i: value as i32 },
        },
    };
    let both = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
    let offered = [
        integer(VASurfaceAttribType_VASurfaceAttribPixelFormat, both, VA_FOURCC_NV12),
        integer(VASurfaceAttribType_VASurfaceAttribPixelFormat, both, VA_FOURCC_P010),
        integer(VASurfaceAttribType_VASurfaceAttribPixelFormat, both, VA_FOURCC_BGRA),
        integer(VASurfaceAttribType_VASurfaceAttribPixelFormat, both, VA_FOURCC_BGRX),
        integer(VASurfaceAttribType_VASurfaceAttribMinWidth, VA_SURFACE_ATTRIB_GETTABLE, 16),
        integer(VASurfaceAttribType_VASurfaceAttribMaxWidth, VA_SURFACE_ATTRIB_GETTABLE, MAX_SIZE),
        integer(VASurfaceAttribType_VASurfaceAttribMinHeight, VA_SURFACE_ATTRIB_GETTABLE, 16),
        integer(VASurfaceAttribType_VASurfaceAttribMaxHeight, VA_SURFACE_ATTRIB_GETTABLE, MAX_SIZE),
        integer(VASurfaceAttribType_VASurfaceAttribMemoryType, both, VA_SURFACE_ATTRIB_MEM_TYPE_VA),
    ];
    // SAFETY: `count` says how many entries `list` has room for, and receives how many there are.
    unsafe {
        with(ctx, |driver| {
            driver.config(config)?;
            let Some(room) = count.as_ref().copied() else { return Err(VA_STATUS_ERROR_INVALID_PARAMETER) };
            count.write(offered.len() as c_uint);
            if list.is_null() {
                return Ok(());
            }
            if (room as usize) < offered.len() {
                return Err(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
            }
            for (i, attribute) in offered.into_iter().enumerate() {
                list.add(i).write(attribute);
            }
            Ok(())
        })
    }
}

// ============================================================================
// Video Processing (VEBOX + SFC) Filter Capabilities & ABI Structs
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
struct VppValueRange {
    min_value: f32,
    max_value: f32,
    default_value: f32,
    step: f32,
    va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VppFilterCap {
    range: VppValueRange,
    va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VppFilterCapDeinterlacing {
    type_: u32,
    va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VppFilterCapColorBalance {
    type_: u32,
    range: VppValueRange,
    va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VppFilterParam {
    type_: u32,
    value: f32,
    va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VppFilterDeinterlace {
    type_: u32,
    algorithm: u32,
    flags: u32,
    va_reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VppFilterColorBalance {
    type_: u32,
    attrib: u32,
    value: f32,
    va_reserved: [u32; 4],
}

// SAFETY: plain integer/float repr(C) structs matching libva `va/va_vpp.h` ABI.
unsafe impl mem::Plain for VppFilterParam {}
// SAFETY: as above.
unsafe impl mem::Plain for VppFilterDeinterlace {}
// SAFETY: as above.
unsafe impl mem::Plain for VppFilterColorBalance {}

const _: () = assert!(std::mem::size_of::<VppValueRange>() == 32);
const _: () = assert!(std::mem::size_of::<VppFilterCap>() == 48);
const _: () = assert!(std::mem::size_of::<VppFilterCapDeinterlacing>() == 20);
const _: () = assert!(std::mem::size_of::<VppFilterCapColorBalance>() == 52);
const _: () = assert!(std::mem::size_of::<VppFilterParam>() == 24);
const _: () = assert!(std::mem::size_of::<VppFilterDeinterlace>() == 28);
const _: () = assert!(std::mem::size_of::<VppFilterColorBalance>() == 28);

const VPP_FILTERS: [VAProcFilterType; 4] = [
    _VAProcFilterType_VAProcFilterNoiseReduction,
    _VAProcFilterType_VAProcFilterDeinterlacing,
    _VAProcFilterType_VAProcFilterSharpening,
    _VAProcFilterType_VAProcFilterColorBalance,
];

unsafe extern "C" fn query_video_proc_filters(
    _: VADriverContextP,
    _: VAContextID,
    filters: *mut VAProcFilterType,
    count: *mut c_uint,
) -> VAStatus {
    // SAFETY: `count` is an in/out pointer; `filters` (if non-null) holds `*count` entries.
    unsafe {
        if count.is_null() {
            return VA_STATUS_ERROR_INVALID_PARAMETER as VAStatus;
        }
        let room = count.read() as usize;
        count.write(VPP_FILTERS.len() as c_uint);
        if filters.is_null() {
            return VA_STATUS_SUCCESS as VAStatus;
        }
        if room < VPP_FILTERS.len() {
            return VA_STATUS_ERROR_MAX_NUM_EXCEEDED as VAStatus;
        }
        for (i, f) in VPP_FILTERS.into_iter().enumerate() {
            filters.add(i).write(f);
        }
    }
    VA_STATUS_SUCCESS as VAStatus
}

unsafe extern "C" fn query_video_proc_filter_caps(
    _: VADriverContextP,
    _: VAContextID,
    kind: VAProcFilterType,
    caps: *mut c_void,
    count: *mut c_uint,
) -> VAStatus {
    // SAFETY: `count` is an in/out pointer; `caps` (if non-null) has room for `*count` structs of the queried filter type.
    unsafe {
        if count.is_null() {
            return VA_STATUS_ERROR_INVALID_PARAMETER as VAStatus;
        }
        let room = count.read() as usize;
        let range = |min_value, max_value, default_value, step| VppValueRange {
            min_value,
            max_value,
            default_value,
            step,
            va_reserved: [0; 4],
        };
        match kind {
            _VAProcFilterType_VAProcFilterNoiseReduction | _VAProcFilterType_VAProcFilterSharpening => {
                count.write(1);
                if !caps.is_null() {
                    if room < 1 {
                        return VA_STATUS_ERROR_MAX_NUM_EXCEEDED as VAStatus;
                    }
                    caps.cast::<VppFilterCap>().write(VppFilterCap {
                        range: range(0.0, 64.0, 0.0, 1.0),
                        va_reserved: [0; 4],
                    });
                }
                VA_STATUS_SUCCESS as VAStatus
            }
            _VAProcFilterType_VAProcFilterDeinterlacing => {
                // Bob (1) and MotionAdaptive/Edge-directed (3) on VEBOX.
                let modes = [1u32, 3u32];
                count.write(modes.len() as c_uint);
                if !caps.is_null() {
                    if room < modes.len() {
                        return VA_STATUS_ERROR_MAX_NUM_EXCEEDED as VAStatus;
                    }
                    let out = caps.cast::<VppFilterCapDeinterlacing>();
                    for (i, m) in modes.into_iter().enumerate() {
                        out.add(i).write(VppFilterCapDeinterlacing { type_: m, va_reserved: [0; 4] });
                    }
                }
                VA_STATUS_SUCCESS as VAStatus
            }
            _VAProcFilterType_VAProcFilterColorBalance => {
                let entries = [
                    VppFilterCapColorBalance { type_: 1, range: range(-180.0, 180.0, 0.0, 1.0), va_reserved: [0; 4] },
                    VppFilterCapColorBalance { type_: 2, range: range(0.0, 10.0, 1.0, 0.01), va_reserved: [0; 4] },
                    VppFilterCapColorBalance { type_: 3, range: range(-100.0, 100.0, 0.0, 0.1), va_reserved: [0; 4] },
                    VppFilterCapColorBalance { type_: 4, range: range(0.0, 10.0, 1.0, 0.01), va_reserved: [0; 4] },
                ];
                count.write(entries.len() as c_uint);
                if !caps.is_null() {
                    if room < entries.len() {
                        return VA_STATUS_ERROR_MAX_NUM_EXCEEDED as VAStatus;
                    }
                    let out = caps.cast::<VppFilterCapColorBalance>();
                    for (i, e) in entries.into_iter().enumerate() {
                        out.add(i).write(e);
                    }
                }
                VA_STATUS_SUCCESS as VAStatus
            }
            _ => {
                count.write(0);
                VA_STATUS_ERROR_UNSUPPORTED_FILTER as VAStatus
            }
        }
    }
}

unsafe extern "C" fn query_video_proc_pipeline_caps(
    ctx: VADriverContextP,
    _: VAContextID,
    filter_bufs: *mut VABufferID,
    filters: c_uint,
    caps: *mut VAProcPipelineCaps,
) -> VAStatus {
    // SAFETY: `filter_bufs` holds `filters` buffer IDs; `caps`, if given, points at a structure for us to fill in.
    unsafe {
        let fids = take(filter_bufs.cast_const(), (filters as usize).min(16));
        with(ctx, |driver| {
            for fid in fids {
                let b = driver.buffer(fid)?;
                if b.kind != VABufferType_VAProcFilterParameterBufferType {
                    return Err(VA_STATUS_ERROR_INVALID_BUFFER);
                }
                let raw = b.memory.snapshot();
                if raw.len() < 4 {
                    return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
                }
                let ftype = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
                if ftype != _VAProcFilterType_VAProcFilterNone && !VPP_FILTERS.contains(&ftype) {
                    return Err(VA_STATUS_ERROR_UNSUPPORTED_FILTER);
                }
            }
            if let Some(caps) = caps.as_mut() {
                // Callers like FFmpeg's `vf_deinterlace_vaapi` may pass an uninitialized
                // `VAProcPipelineCaps`; never write through its list pointers.
                caps.pipeline_flags = 0;
                caps.filter_flags = 0;
                caps.num_forward_references = 0;
                caps.num_backward_references = 0;
                caps.num_input_color_standards = 0;
                caps.num_output_color_standards = 0;
                caps.rotation_flags = 0;
                caps.blend_flags = 0;
                caps.mirror_flags = 0;
                caps.num_additional_outputs = 0;
                caps.num_input_pixel_formats = 0;
                caps.num_output_pixel_formats = 0;
                caps.min_input_width = 16;
                caps.min_input_height = 16;
                caps.max_input_width = MAX_SIZE;
                caps.max_input_height = MAX_SIZE;
                caps.min_output_width = 16;
                caps.min_output_height = 16;
                caps.max_output_width = MAX_SIZE;
                caps.max_output_height = MAX_SIZE;
            }
            Ok(())
        })
    }
}

// What follows is required to exist by libva but has no meaning for a
// decode-only driver without display output.
const UNIMPLEMENTED: VAStatus = VA_STATUS_ERROR_UNIMPLEMENTED as VAStatus;

unsafe extern "C" fn put_surface(
    _: VADriverContextP, _: VASurfaceID, _: *mut c_void, _: i16, _: i16, _: u16, _: u16, _: i16, _: i16, _: u16,
    _: u16, _: *mut VARectangle, _: c_uint, _: c_uint,
) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn set_image_palette(_: VADriverContextP, _: VAImageID, _: *mut u8) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn put_image(
    ctx: VADriverContextP, surface: VASurfaceID, image: VAImageID, source_x: c_int, source_y: c_int, _: c_uint, _: c_uint, x: c_int,
    y: c_int, _: c_uint, _: c_uint,
) -> VAStatus {
    // SAFETY: `ctx` is libva's context.
    unsafe {
        with(ctx, |driver| {
            // The whole image onto the whole surface, or nothing.
            if (source_x, source_y, x, y) != (0, 0, 0, 0) {
                return Err(VA_STATUS_ERROR_INVALID_PARAMETER);
            }
            driver.put_image(surface, image)
        })
    }
}
unsafe extern "C" fn query_subpicture_formats(
    _: VADriverContextP, _: *mut VAImageFormat, _: *mut c_uint, count: *mut c_uint,
) -> VAStatus {
    // SAFETY: `count`, if given, is an out pointer.
    unsafe {
        if !count.is_null() {
            count.write(0);
        }
    }
    VA_STATUS_SUCCESS as VAStatus
}
unsafe extern "C" fn create_subpicture(_: VADriverContextP, _: VAImageID, _: *mut VASubpictureID) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn destroy_subpicture(_: VADriverContextP, _: VASubpictureID) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn set_subpicture_image(_: VADriverContextP, _: VASubpictureID, _: VAImageID) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn set_subpicture_chromakey(_: VADriverContextP, _: VASubpictureID, _: c_uint, _: c_uint, _: c_uint) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn set_subpicture_global_alpha(_: VADriverContextP, _: VASubpictureID, _: f32) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn associate_subpicture(
    _: VADriverContextP, _: VASubpictureID, _: *mut VASurfaceID, _: c_int, _: i16, _: i16, _: u16, _: u16, _: i16,
    _: i16, _: u16, _: u16, _: c_uint,
) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn deassociate_subpicture(_: VADriverContextP, _: VASubpictureID, _: *mut VASurfaceID, _: c_int) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn query_display_attributes(_: VADriverContextP, _: *mut VADisplayAttribute, count: *mut c_int) -> VAStatus {
    // SAFETY: `count`, if given, is an out pointer.
    unsafe {
        if !count.is_null() {
            count.write(0);
        }
    }
    VA_STATUS_SUCCESS as VAStatus
}
unsafe extern "C" fn get_display_attributes(_: VADriverContextP, _: *mut VADisplayAttribute, _: c_int) -> VAStatus {
    UNIMPLEMENTED
}
unsafe extern "C" fn set_display_attributes(_: VADriverContextP, _: *mut VADisplayAttribute, _: c_int) -> VAStatus {
    UNIMPLEMENTED
}

/// The device to drive: `VDEC_DEVICE` if set, else the DRM device libva was
/// opened on.
///
/// # Safety
/// `ctx` must be libva's live driver context.
unsafe fn device_path(ctx: &VADriverContext) -> Option<String> {
    if let Ok(path) = std::env::var("VDEC_DEVICE") {
        return Some(path);
    }
    // SAFETY: for DRM displays libva points `drm_state` at a `drm_state`; the
    // descriptor in it is only used to name a path, never trusted as ours.
    let fd = unsafe { ctx.drm_state.cast::<drm_state>().as_ref() }?.fd;
    let path = std::fs::read_link(format!("/proc/self/fd/{fd}")).ok()?;
    path.to_str().filter(|p| p.starts_with("/dev/dri/")).map(str::to_owned)
}

/// Driver entry point: fills in libva's context and function table.
///
/// # Safety
/// Called by libva with its driver context.
unsafe fn init(ctx: VADriverContextP) -> VAStatus {
    // SAFETY: libva passes a live context whose `vtable` it allocated.
    let Some(c) = (unsafe { ctx.as_mut() }) else { return VA_STATUS_ERROR_INVALID_DISPLAY as VAStatus };
    let Some(table) = (unsafe { c.vtable.as_mut() }) else { return VA_STATUS_ERROR_INVALID_DISPLAY as VAStatus };
    // SAFETY: `c` is libva's live context.
    let Some(path) = (unsafe { device_path(c) }) else {
        eprintln!("i915-rs VA driver: no device; set VDEC_DEVICE");
        return VA_STATUS_ERROR_INVALID_DISPLAY as VAStatus;
    };
    let driver = match std::panic::catch_unwind(|| Driver::new(&path)) {
        Ok(Ok(driver)) => driver,
        Ok(Err(why)) => {
            eprintln!("i915-rs VA driver: {why}");
            return VA_STATUS_ERROR_OPERATION_FAILED as VAStatus;
        }
        Err(_) => return VA_STATUS_ERROR_OPERATION_FAILED as VAStatus,
    };
    c.pDriverData = Box::into_raw(Box::new(State(Mutex::new(driver)))).cast::<c_void>();
    c.version_major = VA_MAJOR_VERSION as c_int;
    c.version_minor = VA_MINOR_VERSION as c_int;
    c.max_profiles = PROFILES.len() as c_int;
    c.max_entrypoints = 2;
    c.max_attributes = 2;
    c.max_image_formats = IMAGE_FORMATS.len() as c_int;
    c.max_subpic_formats = 1;
    c.max_display_attributes = 1;
    c.str_vendor = VENDOR.as_ptr();

    table.vaTerminate = Some(terminate);
    table.vaQueryConfigProfiles = Some(query_config_profiles);
    table.vaQueryConfigEntrypoints = Some(query_config_entrypoints);
    table.vaGetConfigAttributes = Some(get_config_attributes);
    table.vaCreateConfig = Some(create_config);
    table.vaDestroyConfig = Some(destroy_config);
    table.vaQueryConfigAttributes = Some(query_config_attributes);
    table.vaCreateSurfaces = Some(create_surfaces);
    table.vaCreateSurfaces2 = Some(create_surfaces2);
    table.vaDestroySurfaces = Some(destroy_surfaces);
    table.vaCreateContext = Some(create_context);
    table.vaDestroyContext = Some(destroy_context);
    table.vaCreateBuffer = Some(create_buffer);
    table.vaBufferSetNumElements = Some(buffer_set_num_elements);
    table.vaMapBuffer = Some(map_buffer);
    table.vaMapBuffer2 = Some(map_buffer2);
    table.vaUnmapBuffer = Some(unmap_buffer);
    table.vaDestroyBuffer = Some(destroy_buffer);
    table.vaBufferInfo = Some(buffer_info);
    table.vaBeginPicture = Some(begin_picture);
    table.vaRenderPicture = Some(render_picture);
    table.vaEndPicture = Some(end_picture);
    table.vaSyncSurface = Some(sync_surface);
    table.vaSyncSurface2 = Some(sync_surface2);
    table.vaSyncBuffer = Some(sync_buffer);
    table.vaQuerySurfaceStatus = Some(query_surface_status);
    table.vaQuerySurfaceAttributes = Some(query_surface_attributes);
    table.vaQueryImageFormats = Some(query_image_formats);
    table.vaCreateImage = Some(create_image);
    table.vaDeriveImage = Some(derive_image);
    table.vaDestroyImage = Some(destroy_image);
    table.vaGetImage = Some(get_image);
    table.vaExportSurfaceHandle = Some(export_surface_handle);
    table.vaQuerySurfaceError = Some(query_surface_error);
    table.vaPutSurface = Some(put_surface);
    table.vaSetImagePalette = Some(set_image_palette);
    table.vaPutImage = Some(put_image);
    table.vaQuerySubpictureFormats = Some(query_subpicture_formats);
    table.vaCreateSubpicture = Some(create_subpicture);
    table.vaDestroySubpicture = Some(destroy_subpicture);
    table.vaSetSubpictureImage = Some(set_subpicture_image);
    table.vaSetSubpictureChromakey = Some(set_subpicture_chromakey);
    table.vaSetSubpictureGlobalAlpha = Some(set_subpicture_global_alpha);
    table.vaAssociateSubpicture = Some(associate_subpicture);
    table.vaDeassociateSubpicture = Some(deassociate_subpicture);
    table.vaQueryDisplayAttributes = Some(query_display_attributes);
    table.vaGetDisplayAttributes = Some(get_display_attributes);
    table.vaSetDisplayAttributes = Some(set_display_attributes);
    // SAFETY: libva allocates this table too, when it supports video processing.
    if let Some(vpp) = unsafe { c.vtable_vpp.as_mut() } {
        vpp.vaQueryVideoProcFilters = Some(query_video_proc_filters);
        vpp.vaQueryVideoProcFilterCaps = Some(query_video_proc_filter_caps);
        vpp.vaQueryVideoProcPipelineCaps = Some(query_video_proc_pipeline_caps);
    }
    VA_STATUS_SUCCESS as VAStatus
}

// libva looks the entry point up by the interface version it was built for.
macro_rules! entry_points {
    ($($name:ident),*) => {$(
        /// # Safety
        /// Called by libva with its driver context.
        #[no_mangle]
        pub unsafe extern "C" fn $name(ctx: VADriverContextP) -> VAStatus {
            // SAFETY: passed straight on.
            unsafe { init(ctx) }
        }
    )*};
}
entry_points!(
    __vaDriverInit_1_0, __vaDriverInit_1_16, __vaDriverInit_1_17, __vaDriverInit_1_18, __vaDriverInit_1_19,
    __vaDriverInit_1_20, __vaDriverInit_1_21, __vaDriverInit_1_22, __vaDriverInit_1_23, __vaDriverInit_1_24,
    __vaDriverInit_1_25
);

// SPDX-License-Identifier: GPL-2.0 OR MIT

//! Atomic DRM KMS abstraction for a multi-pipe Gen12 display driver:
//! - Pipe 0: `eDP-1` (primary plane, CRTC 0 with hardware vblank, encoder 0, backlight)
//! - Pipe 1: `HDMI-A-1` (primary plane, CRTC 1 with hardware vblank, encoder 1, hotplug)
//! - Pipe 2: `DP-1` (USB-C / Type-C DP Alt-Mode, CRTC 2 with hardware vblank, encoder 2, hotplug)
//! Plus fbdev client setup and driver-managed dumb buffer allocation.

use crate::{
    bindings,
    container_of,
    device::Device as CoreDevice,
    drm::{
        gem::IntoGEMObject,
        Device,
        Driver, //
    },
    error::{
        from_result,
        to_result, //
    },
    prelude::*,
    sync::{
        aref::{
            ARef,
            AlwaysRefCounted, //
        },
        Arc, //
    },
    types::Opaque, //
};
use core::{
    ffi::{
        c_int,
        c_void, //
    },
    ptr,
    sync::atomic::{
        AtomicBool,
        AtomicPtr,
        Ordering, //
    }, //
};

/// Active `DualPipeKms<H>` instance registered with Linux's `I915_COMPONENT_AUDIO`
/// component framework (there is one integrated Intel GPU on the platform).
static AUDIO_OWNER: AtomicPtr<c_void> = AtomicPtr::new(ptr::null_mut());

/// Number of hardware display pipes exposed:
/// `0` = Pipe A (`eDP-1`), `1` = Pipe B (`HDMI-A-1`),
/// `2` = Pipe C (`DP-1` USB-C TC1), `3` = Pipe D (`DP-2` USB-C TC2).
pub const NUM_PIPES: usize = 4;

/// `DRM_FORMAT_XRGB8888` fourcc.
pub const FORMAT_XRGB8888: u32 = u32::from_le_bytes(*b"XR24");
/// `DRM_FORMAT_ARGB8888` fourcc.
pub const FORMAT_ARGB8888: u32 = u32::from_le_bytes(*b"AR24");
/// `DRM_FORMAT_XRGB2101010` fourcc (10-bit per channel scanout).
pub const FORMAT_XRGB2101010: u32 = u32::from_le_bytes(*b"XR30");
/// `DRM_FORMAT_NV12` fourcc (8-bit 4:2:0 semi-planar YUV).
pub const FORMAT_NV12: u32 = u32::from_le_bytes(*b"NV12");
/// `DRM_FORMAT_P010` fourcc (10-bit 4:2:0 semi-planar YUV).
pub const FORMAT_P010: u32 = u32::from_le_bytes(*b"P010");
/// `DRM_FORMAT_YUYV` fourcc (8-bit 4:2:2 packed YUV).
pub const FORMAT_YUYV: u32 = u32::from_le_bytes(*b"YUYV");

/// `DRM_FORMAT_MOD_LINEAR`.
pub const MOD_LINEAR: u64 = 0;
/// `I915_FORMAT_MOD_X_TILED`.
pub const MOD_INTEL_X_TILED: u64 = 0x0100_0000_0000_0001;
/// `I915_FORMAT_MOD_Y_TILED`.
pub const MOD_INTEL_Y_TILED: u64 = 0x0100_0000_0000_0002;
/// `I915_FORMAT_MOD_Y_TILED_GEN12_RC_CCS`.
pub const MOD_INTEL_Y_TILED_GEN12_RC_CCS: u64 = 0x0100_0000_0000_0006;
const MOD_INVALID: u64 = 0x00ff_ffff_ffff_ffff;

/// `DRM_MODE_FLAG_PHSYNC` (positive horizontal sync polarity).
pub const MODE_FLAG_PHSYNC: u32 = 1 << 0;
/// `DRM_MODE_FLAG_PVSYNC` (positive vertical sync polarity).
pub const MODE_FLAG_PVSYNC: u32 = 1 << 2;

/// Display timing parameters for a panel or external monitor mode.
#[derive(Clone, Copy)]
pub struct ModeTiming {
    /// Pixel clock in kHz.
    pub clock_khz: u32,
    /// Active horizontal pixels.
    pub hdisplay: u16,
    /// Horizontal sync start.
    pub hsync_start: u16,
    /// Horizontal sync end.
    pub hsync_end: u16,
    /// Total horizontal pixels.
    pub htotal: u16,
    /// Active vertical lines.
    pub vdisplay: u16,
    /// Vertical sync start.
    pub vsync_start: u16,
    /// Vertical sync end.
    pub vsync_end: u16,
    /// Total vertical lines.
    pub vtotal: u16,
    /// Physical panel width in millimetres.
    pub width_mm: u16,
    /// Physical panel height in millimetres.
    pub height_mm: u16,
    /// `DRM_MODE_FLAG_*` sync polarity flags.
    pub flags: u32,
}

/// Active primary or overlay scanout state passed to [`DisplayCallbacks::update_plane`]
/// and [`DisplayCallbacks::update_overlay`].
pub struct ScanoutPlane<'a, O: IntoGEMObject> {
    /// Backing GEM object of plane 0 (RGB or Y plane).
    pub obj: &'a O,
    /// Optional backing GEM object of plane 1 (UV plane for NV12/P010 or AUX CCS plane).
    pub aux_obj: Option<&'a O>,
    /// Byte offset of plane 0 within `obj`.
    pub offset: u32,
    /// Byte offset of plane 1 (UV or CCS AUX) within `aux_obj` (or `obj`).
    pub aux_offset: u32,
    /// Stride in bytes of plane 1 (UV or CCS AUX).
    pub aux_pitch: u32,
    /// Framebuffer width in pixels.
    pub width: u32,
    /// Framebuffer height in pixels.
    pub height: u32,
    /// Framebuffer stride in bytes (plane 0).
    pub pitch: u32,
    /// Fourcc pixel format.
    pub format: u32,
    /// Format modifier (linear / X-tiled / Y-tiled / Gen12 RC_CCS).
    pub modifier: u64,
    /// Source X crop offset in pixels.
    pub src_x: u32,
    /// Source Y crop offset in pixels.
    pub src_y: u32,
    /// Source crop width in pixels.
    pub src_w: u32,
    /// Source crop height in pixels.
    pub src_h: u32,
    /// Destination X offset on the CRTC.
    pub dst_x: i32,
    /// Destination Y offset on the CRTC.
    pub dst_y: i32,
    /// Visible destination width on the CRTC.
    pub dst_w: u32,
    /// Visible destination height on the CRTC.
    pub dst_h: u32,
    /// DRM color encoding (`0`=BT.601, `1`=BT.709, `2`=BT.2020).
    pub color_encoding: u32,
    /// DRM color range (`0`=limited, `1`=full).
    pub color_range: u32,
    /// DRM pixel blend mode (`0`=premultiplied, `1`=coverage, `2`=none).
    pub blend_mode: u16,
    /// True when `DRM_MODE_PAGE_FLIP_ASYNC` is requested for this primary plane flip.
    pub async_flip: bool,
}

/// Active hardware cursor plane state passed to [`DisplayCallbacks::update_cursor`].
pub struct CursorPlane<'a, O: IntoGEMObject> {
    /// Backing linear ARGB8888 GEM object (`64x64`, `128x128`, or `256x256`).
    pub obj: &'a O,
    /// Cursor width in pixels (`64`, `128`, or `256`).
    pub width: u32,
    /// Cursor height in pixels (matches `width`).
    pub height: u32,
    /// Signed horizontal position on the CRTC (negative when partially off left edge).
    pub x: i32,
    /// Signed vertical position on the CRTC (negative when partially off top edge).
    pub y: i32,
}

/// Hardware callbacks implemented by a multi-pipe Rust display driver.
pub trait DisplayCallbacks: Send + Sync + 'static {
    /// Driver GEM object type stored in framebuffers.
    type Object: IntoGEMObject;

    /// Returns `true` if the connector on `pipe` (`0` = eDP-1, `1` = HDMI-A-1, `2` = DP-1) is connected.
    fn is_connected(&self, pipe: usize) -> bool;

    /// Reads 128 or 256 bytes of EDID for `pipe` into `out`. Returns byte count (`0`, `128`, or `256`).
    fn read_edid(&self, pipe: usize, out: &mut [u8; 256]) -> usize;

    /// Fallback timing if EDID cannot be read for `pipe`.
    fn fallback_mode(&self, pipe: usize) -> Option<ModeTiming>;

    /// Enables the display pipe, encoder, PLL, and output for `mode`.
    fn enable_pipe(&self, pipe: usize, mode: &ModeTiming);

    /// Disables the display pipe and output.
    fn disable_pipe(&self, pipe: usize);

    /// Programs the primary scanout plane for `pipe`, or disables it when `None`.
    fn update_plane(&self, pipe: usize, plane: Option<ScanoutPlane<'_, Self::Object>>);

    /// Programs the hardware overlay/sprite plane for `pipe`, or disables it when `None`.
    fn update_overlay(&self, _pipe: usize, _plane: Option<ScanoutPlane<'_, Self::Object>>) {}

    /// Programs the hardware cursor plane for `pipe`, or hides it when `None`.
    fn update_cursor(&self, pipe: usize, cursor: Option<CursorPlane<'_, Self::Object>>);

    /// Programs the 33-entry 16-bit pre-CSC degamma LUT for `pipe`, or disables it when `None`.
    fn set_degamma_lut(&self, _pipe: usize, _lut: Option<&[u16; 33]>) {}

    /// Programs the 3x3 S31.32 Color Transformation Matrix (CTM) for `pipe`, or bypasses it when `None`.
    fn set_ctm(&self, _pipe: usize, _ctm: Option<&[u64; 9]>) {}

    /// Programs the 256-entry 8-bit RGB hardware gamma LUT (`0x00RRGGBB`) for `pipe`,
    /// or disables gamma LUT bypass when `None`.
    fn set_gamma_lut(&self, pipe: usize, lut: Option<&[u32; 256]>);

    /// Programs CTA-861.3 HDR static metadata InfoFrame payload (`26` bytes) for `pipe`,
    /// or disables HDR InfoFrame emission when `None`.
    fn set_hdr_metadata(&self, _pipe: usize, _payload: Option<&[u8; 26]>) {}

    /// Enables or disables Variable Refresh Rate (VRR / Adaptive Sync) on `pipe`.
    fn set_vrr(&self, _pipe: usize, _enabled: bool) {}

    /// Returns `(min_hz, max_hz)` if the sink connected to `pipe` advertises a VRR range.
    fn vrr_range(&self, _pipe: usize) -> Option<(u16, u16)> {
        None
    }

    /// Arms hardware vblank interrupts on `pipe`.
    fn enable_vblank(&self, pipe: usize) -> Result;

    /// Masks hardware vblank interrupts on `pipe`.
    fn disable_vblank(&self, pipe: usize);

    /// Returns the hardware vblank frame counter for `pipe`.
    fn vblank_counter(&self, pipe: usize) -> u32;

    /// Returns `(current, max)` hardware backlight PWM duty/frequency (Pipe 0 / eDP-1).
    fn get_backlight(&self) -> (u32, u32);

    /// Sets hardware backlight PWM duty (`0..=max`).
    fn set_backlight(&self, value: u32);

    /// Powers on the display audio domain (`PG2`/`PG3`, `AUD_FREQ_CNTRL`, `AUD_PIN_BUF_CTL`).
    fn audio_get_power(&self) {}

    /// Releases a reference to the display audio power domain.
    fn audio_put_power(&self) {}

    /// Toggles the HDA codec wake override signal (`HSW_AUD_CHICKENBIT`).
    fn audio_codec_wake_override(&self, _enable: bool) {}

    /// Returns the active display Core Display Clock (CDCLK) in kHz.
    fn audio_get_cdclk_khz(&self) -> i32 {
        307_200
    }

    /// Programs HDMI/DP audio N/CTS for `port`/`pipe` at PCM `rate` Hz.
    fn audio_sync_rate(&self, _port: i32, _pipe: i32, _rate: i32) -> i32 {
        0
    }

    /// Returns the Intel `enum port` index (`PORT_B = 1`, `PORT_TC1 = 3`, `PORT_TC2 = 4`)
    /// currently driven by `pipe`, or `-1` if `pipe` has no active audio-capable output.
    fn audio_port_for_pipe(&self, _pipe: usize) -> i32 {
        -1
    }
}

#[repr(C)]
#[pin_data]
struct PipeSlot {
    #[pin]
    plane: Opaque<bindings::drm_plane>,
    #[pin]
    overlay: Opaque<bindings::drm_plane>,
    #[pin]
    cursor: Opaque<bindings::drm_plane>,
    #[pin]
    crtc: Opaque<bindings::drm_crtc>,
    #[pin]
    encoder: Opaque<bindings::drm_encoder>,
    #[pin]
    connector: Opaque<bindings::drm_connector>,
    index: usize,
    owner: AtomicPtr<c_void>,
    last_hdr_blob: AtomicPtr<bindings::drm_property_blob>,
    last_vrr: AtomicBool,
}

/// Dual-pipe atomic KMS pipeline (`Pipe 0` = eDP-1, `Pipe 1` = HDMI-A-1) owned
/// by the DRM device (`Arc`-managed via `drmm` so `drm_mode_config_cleanup`
/// always sees valid embedded DRM objects).
#[repr(C)]
#[pin_data]
pub struct DualPipeKms<H: DisplayCallbacks> {
    #[pin]
    pipes: [PipeSlot; NUM_PIPES],
    dev: *mut bindings::drm_device,
    backlight: AtomicPtr<bindings::backlight_device>,
    audio_dev: AtomicPtr<bindings::device>,
    audio_acomp: AtomicPtr<bindings::i915_audio_component>,
    vblank_ready: AtomicBool,
    callbacks: H,
}

// SAFETY: DRM KMS callbacks synchronize through DRM modeset locks / event_lock,
// and `H: Send + Sync` synchronizes hardware access internally.
unsafe impl<H: DisplayCallbacks> Send for DualPipeKms<H> {}
// SAFETY: see above.
unsafe impl<H: DisplayCallbacks> Sync for DualPipeKms<H> {}

impl<H: DisplayCallbacks> DualPipeKms<H> {
    const FORMATS: [u32; 3] = [FORMAT_XRGB8888, FORMAT_ARGB8888, FORMAT_XRGB2101010];
    const OVERLAY_FORMATS: [u32; 6] = [
        FORMAT_XRGB8888,
        FORMAT_ARGB8888,
        FORMAT_XRGB2101010,
        FORMAT_NV12,
        FORMAT_P010,
        FORMAT_YUYV,
    ];
    const MODIFIERS: [u64; 5] = [
        MOD_INTEL_Y_TILED_GEN12_RC_CCS,
        MOD_INTEL_Y_TILED,
        MOD_INTEL_X_TILED,
        MOD_LINEAR,
        MOD_INVALID,
    ];
    const CURSOR_FORMATS: [u32; 1] = [FORMAT_ARGB8888];
    const CURSOR_MODIFIERS: [u64; 2] = [MOD_LINEAR, MOD_INVALID];

    const MODE_CONFIG_FUNCS: bindings::drm_mode_config_funcs = {
        // SAFETY: all-zero `drm_mode_config_funcs` has every optional callback set to `None`.
        let mut f: bindings::drm_mode_config_funcs = unsafe { core::mem::zeroed() };
        f.fb_create = Some(Self::mode_config_fb_create);
        f.get_format_info = Some(Self::mode_config_get_format_info);
        f.atomic_check = Some(bindings::drm_atomic_helper_check);
        f.atomic_commit = Some(bindings::drm_atomic_helper_commit);
        f
    };

    const PLANE_FUNCS: bindings::drm_plane_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_plane_funcs = unsafe { core::mem::zeroed() };
        f.update_plane = Some(bindings::drm_atomic_helper_update_plane);
        f.disable_plane = Some(bindings::drm_atomic_helper_disable_plane);
        f.destroy = Some(bindings::drm_plane_cleanup);
        f.reset = Some(bindings::drm_atomic_helper_plane_reset);
        f.atomic_duplicate_state = Some(bindings::drm_atomic_helper_plane_duplicate_state);
        f.atomic_destroy_state = Some(bindings::drm_atomic_helper_plane_destroy_state);
        f.format_mod_supported = Some(Self::plane_format_mod_supported);
        f.format_mod_supported_async = Some(Self::plane_format_mod_supported_async);
        f
    };

    const PLANE_HELPER_FUNCS: bindings::drm_plane_helper_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_plane_helper_funcs = unsafe { core::mem::zeroed() };
        f.atomic_check = Some(Self::plane_atomic_check);
        f.atomic_update = Some(Self::plane_atomic_update);
        f.atomic_disable = Some(Self::plane_atomic_disable);
        f
    };

    const OVERLAY_HELPER_FUNCS: bindings::drm_plane_helper_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_plane_helper_funcs = unsafe { core::mem::zeroed() };
        f.atomic_check = Some(Self::overlay_atomic_check);
        f.atomic_update = Some(Self::overlay_atomic_update);
        f.atomic_disable = Some(Self::overlay_atomic_disable);
        f
    };

    const CURSOR_HELPER_FUNCS: bindings::drm_plane_helper_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_plane_helper_funcs = unsafe { core::mem::zeroed() };
        f.atomic_check = Some(Self::cursor_atomic_check);
        f.atomic_update = Some(Self::cursor_atomic_update);
        f.atomic_disable = Some(Self::cursor_atomic_disable);
        f
    };

    const CRTC_FUNCS: bindings::drm_crtc_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_crtc_funcs = unsafe { core::mem::zeroed() };
        f.reset = Some(bindings::drm_atomic_helper_crtc_reset);
        f.destroy = Some(bindings::drm_crtc_cleanup);
        f.set_config = Some(bindings::drm_atomic_helper_set_config);
        f.page_flip = Some(bindings::drm_atomic_helper_page_flip);
        f.atomic_duplicate_state = Some(bindings::drm_atomic_helper_crtc_duplicate_state);
        f.atomic_destroy_state = Some(bindings::drm_atomic_helper_crtc_destroy_state);
        f.enable_vblank = Some(Self::crtc_enable_vblank);
        f.disable_vblank = Some(Self::crtc_disable_vblank);
        f.get_vblank_counter = Some(Self::crtc_vblank_counter);
        f
    };

    const CRTC_HELPER_FUNCS: bindings::drm_crtc_helper_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_crtc_helper_funcs = unsafe { core::mem::zeroed() };
        f.atomic_flush = Some(Self::crtc_atomic_flush);
        f.atomic_enable = Some(Self::crtc_atomic_enable);
        f.atomic_disable = Some(Self::crtc_atomic_disable);
        f
    };

    const ENCODER_FUNCS: bindings::drm_encoder_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_encoder_funcs = unsafe { core::mem::zeroed() };
        f.destroy = Some(bindings::drm_encoder_cleanup);
        f
    };

    const CONNECTOR_FUNCS: bindings::drm_connector_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_connector_funcs = unsafe { core::mem::zeroed() };
        f.detect = Some(Self::connector_detect);
        f.fill_modes = Some(bindings::drm_helper_probe_single_connector_modes);
        f.destroy = Some(bindings::drm_connector_cleanup);
        f.reset = Some(bindings::drm_atomic_helper_connector_reset);
        f.atomic_duplicate_state = Some(bindings::drm_atomic_helper_connector_duplicate_state);
        f.atomic_destroy_state = Some(bindings::drm_atomic_helper_connector_destroy_state);
        f
    };

    const CONNECTOR_HELPER_FUNCS: bindings::drm_connector_helper_funcs = {
        // SAFETY: zero-initialized vtable with explicit callbacks below.
        let mut f: bindings::drm_connector_helper_funcs = unsafe { core::mem::zeroed() };
        f.get_modes = Some(Self::connector_get_modes);
        f
    };

    const BACKLIGHT_OPS: bindings::backlight_ops = {
        // SAFETY: zero-initialized ops struct with `update_status` and `get_brightness`.
        let mut ops: bindings::backlight_ops = unsafe { core::mem::zeroed() };
        ops.update_status = Some(Self::backlight_update_status);
        ops.get_brightness = Some(Self::backlight_get_brightness);
        ops
    };

    const AUDIO_COMP_OPS: bindings::component_ops = {
        // SAFETY: zero-initialized component_ops with bind and unbind callbacks.
        let mut ops: bindings::component_ops = unsafe { core::mem::zeroed() };
        ops.bind = Some(Self::audio_component_bind);
        ops.unbind = Some(Self::audio_component_unbind);
        ops
    };

    const AUDIO_OPS: bindings::drm_audio_component_ops = {
        // SAFETY: zero-initialized drm_audio_component_ops with explicit callbacks below.
        let mut ops: bindings::drm_audio_component_ops = unsafe { core::mem::zeroed() };
        ops.owner = ptr::null_mut();
        ops.get_power = Some(Self::audio_op_get_power);
        ops.put_power = Some(Self::audio_op_put_power);
        ops.codec_wake_override = Some(Self::audio_op_codec_wake_override);
        ops.get_cdclk_freq = Some(Self::audio_op_get_cdclk_freq);
        ops.sync_audio_rate = Some(Self::audio_op_sync_audio_rate);
        ops.get_eld = Some(Self::audio_op_get_eld);
        ops
    };

    /// Initializes the dual-pipe atomic KMS pipeline (`eDP-1` + `HDMI-A-1`) on
    /// an unregistered DRM device.
    pub fn init<T: Driver>(dev: &Device<T>, callbacks: H) -> Result<Arc<Self>> {
        let raw_dev = dev.as_raw();
        let kms: Arc<Self> = Arc::pin_init(
            pin_init!(Self {
                pipes <- pin_init::pin_init_array_from_fn(|i| pin_init!(PipeSlot {
                    plane <- Opaque::init_zeroed(),
                    overlay <- Opaque::init_zeroed(),
                    cursor <- Opaque::init_zeroed(),
                    crtc <- Opaque::init_zeroed(),
                    encoder <- Opaque::init_zeroed(),
                    connector <- Opaque::init_zeroed(),
                    index: i,
                    owner: AtomicPtr::new(ptr::null_mut()),
                    last_hdr_blob: AtomicPtr::new(ptr::null_mut()),
                    last_vrr: AtomicBool::new(false),
                })),
                dev: raw_dev,
                backlight: AtomicPtr::new(ptr::null_mut()),
                audio_dev: AtomicPtr::new(ptr::null_mut()),
                audio_acomp: AtomicPtr::new(ptr::null_mut()),
                vblank_ready: AtomicBool::new(false),
                callbacks,
            }),
            GFP_KERNEL,
        )?;

        // Record stable `owner` back-pointer in each pinned PipeSlot before exposing to DRM.
        let owner_ptr = (&*kms as *const Self).cast_mut().cast::<c_void>();
        for i in 0..NUM_PIPES {
            kms.pipes[i].owner.store(owner_ptr, Ordering::Release);
        }

        // Pin an Arc ref onto `drmm` BEFORE `drmm_mode_config_init`, so LIFO
        // managed cleanup destroys plane/crtc/encoder/connector before dropping `kms`.
        let held = Arc::into_raw(kms.clone()) as *mut c_void;
        // SAFETY: `raw_dev` is a valid `drm_device`; `drmm_release_kms` drops `held`
        // exactly once during `drm_managed_release` (or immediately on failure).
        to_result(unsafe {
            bindings::drmm_add_action_or_reset(raw_dev, Some(Self::drmm_release_kms), held)
        })?;

        // SAFETY: `raw_dev` is an unregistered DRM device with exclusive setup access.
        to_result(unsafe { bindings::drmm_mode_config_init(raw_dev) })?;
        // SAFETY: `raw_dev` is valid and unregistered.
        unsafe {
            (*raw_dev).mode_config.min_width = 64;
            (*raw_dev).mode_config.max_width = 8192;
            (*raw_dev).mode_config.min_height = 64;
            (*raw_dev).mode_config.max_height = 8192;
            (*raw_dev).mode_config.cursor_width = 256;
            (*raw_dev).mode_config.cursor_height = 256;
            (*raw_dev).mode_config.preferred_depth = 24;
            (*raw_dev).mode_config.async_page_flip = true;
            (*raw_dev).mode_config.funcs = &Self::MODE_CONFIG_FUNCS;
        }

        let conn_types = [
            bindings::DRM_MODE_CONNECTOR_eDP as c_int,
            bindings::DRM_MODE_CONNECTOR_HDMIA as c_int,
            bindings::DRM_MODE_CONNECTOR_DisplayPort as c_int,
            bindings::DRM_MODE_CONNECTOR_DisplayPort as c_int,
        ];
        let blend_modes = (1u32 << bindings::DRM_MODE_BLEND_PIXEL_NONE)
            | (1u32 << bindings::DRM_MODE_BLEND_PREMULTI);

        for i in 0..NUM_PIPES {
            let slot = &kms.pipes[i];
            // Primary plane for pipe `i`.
            // SAFETY: `slot.plane` lives inside `Arc<Self>` kept alive past `drm_mode_config_cleanup`.
            to_result(unsafe {
                bindings::drm_universal_plane_init(
                    raw_dev,
                    slot.plane.get(),
                    0,
                    &Self::PLANE_FUNCS,
                    Self::FORMATS.as_ptr(),
                    Self::FORMATS.len() as u32,
                    Self::MODIFIERS.as_ptr(),
                    bindings::drm_plane_type_DRM_PLANE_TYPE_PRIMARY,
                    ptr::null(),
                )
            })?;
            // SAFETY: `slot.plane` was just initialized; helper vtable is `'static`.
            unsafe {
                bindings::drm_plane_helper_add(slot.plane.get(), &Self::PLANE_HELPER_FUNCS);
                let _ = bindings::drm_plane_create_blend_mode_property(slot.plane.get(), blend_modes);
            }

            // Hardware overlay/sprite plane for pipe `i` (RGB + NV12/P010/YUYV + HW scaling).
            // SAFETY: `slot.overlay` lives inside `Arc<Self>` kept alive past `drm_mode_config_cleanup`.
            to_result(unsafe {
                bindings::drm_universal_plane_init(
                    raw_dev,
                    slot.overlay.get(),
                    1u32 << i,
                    &Self::PLANE_FUNCS,
                    Self::OVERLAY_FORMATS.as_ptr(),
                    Self::OVERLAY_FORMATS.len() as u32,
                    Self::MODIFIERS.as_ptr(),
                    bindings::drm_plane_type_DRM_PLANE_TYPE_OVERLAY,
                    ptr::null(),
                )
            })?;
            // SAFETY: `slot.overlay` was just initialized; helper vtable is `'static`.
            unsafe {
                bindings::drm_plane_helper_add(slot.overlay.get(), &Self::OVERLAY_HELPER_FUNCS);
                let _ = bindings::drm_plane_create_blend_mode_property(slot.overlay.get(), blend_modes);
                let enc_mask = (1u32 << bindings::drm_color_encoding_DRM_COLOR_YCBCR_BT601)
                    | (1u32 << bindings::drm_color_encoding_DRM_COLOR_YCBCR_BT709)
                    | (1u32 << bindings::drm_color_encoding_DRM_COLOR_YCBCR_BT2020);
                let range_mask = (1u32 << bindings::drm_color_range_DRM_COLOR_YCBCR_LIMITED_RANGE)
                    | (1u32 << bindings::drm_color_range_DRM_COLOR_YCBCR_FULL_RANGE);
                let _ = bindings::drm_plane_create_color_properties(
                    slot.overlay.get(),
                    enc_mask,
                    range_mask,
                    bindings::drm_color_encoding_DRM_COLOR_YCBCR_BT709,
                    bindings::drm_color_range_DRM_COLOR_YCBCR_LIMITED_RANGE,
                );
            }

            // Hardware cursor plane for pipe `i` (64x64 / 128x128 / 256x256 linear ARGB8888).
            // SAFETY: `slot.cursor` lives inside `Arc<Self>` kept alive past `drm_mode_config_cleanup`.
            to_result(unsafe {
                bindings::drm_universal_plane_init(
                    raw_dev,
                    slot.cursor.get(),
                    0,
                    &Self::PLANE_FUNCS,
                    Self::CURSOR_FORMATS.as_ptr(),
                    Self::CURSOR_FORMATS.len() as u32,
                    Self::CURSOR_MODIFIERS.as_ptr(),
                    bindings::drm_plane_type_DRM_PLANE_TYPE_CURSOR,
                    ptr::null(),
                )
            })?;
            // SAFETY: `slot.cursor` was just initialized; helper vtable is `'static`.
            unsafe {
                bindings::drm_plane_helper_add(slot.cursor.get(), &Self::CURSOR_HELPER_FUNCS);
                let _ = bindings::drm_plane_create_blend_mode_property(slot.cursor.get(), blend_modes);
            }

            // CRTC for pipe `i` with primary + hardware cursor plane and 256-entry Gamma LUT.
            // SAFETY: `slot.crtc`, `slot.plane`, and `slot.cursor` live in `Arc<Self>`.
            to_result(unsafe {
                bindings::drm_crtc_init_with_planes(
                    raw_dev,
                    slot.crtc.get(),
                    slot.plane.get(),
                    slot.cursor.get(),
                    &Self::CRTC_FUNCS,
                    ptr::null(),
                )
            })?;
            // SAFETY: `slot.crtc` was just initialized; helper vtable is `'static`.
            unsafe {
                bindings::drm_crtc_helper_add(slot.crtc.get(), &Self::CRTC_HELPER_FUNCS);
                let _ = bindings::drm_mode_crtc_set_gamma_size(slot.crtc.get(), 256);
                // 33-entry pre-CSC degamma LUT + 3x3 CTM + 256-entry post-CSC gamma LUT.
                bindings::drm_crtc_enable_color_mgmt(slot.crtc.get(), 33, true, 256);
            }

            // Encoder for pipe `i` (bound exclusively to CRTC `i`).
            // SAFETY: `slot.encoder` lives in `Arc<Self>`.
            to_result(unsafe {
                bindings::drm_encoder_init(
                    raw_dev,
                    slot.encoder.get(),
                    &Self::ENCODER_FUNCS,
                    bindings::DRM_MODE_ENCODER_TMDS as c_int,
                    ptr::null(),
                )
            })?;
            // SAFETY: `slot.encoder` and `slot.crtc` are initialized.
            unsafe { (*slot.encoder.get()).possible_crtcs = bindings::drm_crtc_mask(slot.crtc.get()) };

            // Connector (`eDP-1` for Pipe 0, `HDMI-A-1` for Pipe 1).
            // SAFETY: `slot.connector` lives in `Arc<Self>`.
            to_result(unsafe {
                bindings::drm_connector_init(
                    raw_dev,
                    slot.connector.get(),
                    &Self::CONNECTOR_FUNCS,
                    conn_types[i],
                )
            })?;
            // SAFETY: `slot.connector` was just initialized; helper vtable is `'static`.
            unsafe {
                bindings::drm_connector_helper_add(slot.connector.get(), &Self::CONNECTOR_HELPER_FUNCS);
                if i >= 1 {
                    (*slot.connector.get()).polled = bindings::DRM_CONNECTOR_POLL_HPD as u8;
                    bindings::drm_connector_attach_hdr_output_metadata_property(slot.connector.get());
                }
                if i == 0 || i >= 2 {
                    let _ = bindings::drm_connector_attach_vrr_capable_property(slot.connector.get());
                }
            }
            // SAFETY: `slot.connector` and `slot.encoder` are initialized.
            to_result(unsafe {
                bindings::drm_connector_attach_encoder(slot.connector.get(), slot.encoder.get())
            })?;
        }

        // Hardware vblank support for all pipes (32-bit `PIPE_FRMCOUNT` hardware counter).
        // SAFETY: `raw_dev` is valid, unregistered, and has `NUM_PIPES` initialized CRTCs.
        unsafe { (*raw_dev).max_vblank_count = 0xffff_ffff };
        // SAFETY: `raw_dev` has `NUM_PIPES` initialized CRTCs.
        to_result(unsafe { bindings::drm_vblank_init(raw_dev, NUM_PIPES as u32) })?;
        kms.vblank_ready.store(true, Ordering::Release);

        // Reset atomic states before device registration.
        // SAFETY: all KMS objects are initialized and device is unregistered.
        unsafe { bindings::drm_mode_config_reset(raw_dev) };

        Ok(kms)
    }

    /// Evicts any firmware framebuffer driver (such as `simpledrm` / `efifb`)
    /// occupying the PCI device's apertures before KMS initialization.
    pub fn remove_conflicting_pci_framebuffers(dev: &CoreDevice) -> Result {
        // SAFETY: `dev` is the embedded `struct device` of a `struct pci_dev`
        // passed from `pci::Driver::probe`.
        let pdev = unsafe { container_of!(dev.as_raw(), bindings::pci_dev, dev) };
        // SAFETY: `pdev` is a valid `pci_dev` pointer and the driver name is NUL-terminated.
        to_result(unsafe {
            bindings::aperture_remove_conflicting_pci_devices(
                pdev,
                c"i915_rs".as_ptr().cast(),
            )
        })
    }

    /// Registers `/sys/class/backlight/intel_backlight` wired to `callbacks`.
    pub fn register_backlight(&self, parent: &CoreDevice) {
        let (cur, max) = self.callbacks.get_backlight();
        if max == 0 {
            return;
        }
        // SAFETY: zero-initialized `backlight_properties` with explicit fields.
        let mut props: bindings::backlight_properties = unsafe { core::mem::zeroed() };
        props.type_ = bindings::backlight_type_BACKLIGHT_RAW;
        props.max_brightness = max as c_int;
        props.brightness = cur.min(max) as c_int;
        // SAFETY: `self` is kept alive in `Arc` until after `unregister_backlight` in unbind.
        let bd = unsafe {
            bindings::backlight_device_register(
                c"intel_backlight".as_ptr().cast(),
                parent.as_raw(),
                (self as *const Self).cast_mut().cast(),
                &Self::BACKLIGHT_OPS,
                &props,
            )
        };
        if !bd.is_null() && !(bd as isize >= -4095 && (bd as isize) < 0) {
            self.backlight.store(bd, Ordering::Release);
        }
    }

    /// Unregisters the backlight device if registered.
    pub fn unregister_backlight(&self) {
        let bd = self.backlight.swap(ptr::null_mut(), Ordering::AcqRel);
        if !bd.is_null() {
            // SAFETY: `bd` was returned by `backlight_device_register`.
            unsafe { bindings::backlight_device_unregister(bd) };
        }
    }

    /// Sets up DRM fbdev/console client after `drm::Registration::new`.
    pub fn setup_fbdev(&self) {
        // SAFETY: `self.dev` is a registered DRM device with KMS initialized.
        unsafe { bindings::drm_client_setup(self.dev, ptr::null()) };
    }

    /// Notifies DRM / userspace compositors of an external connector hotplug event.
    /// Must be called from process / threaded-IRQ context (not hard-IRQ).
    pub fn notify_hotplug(&self) {
        if self.vblank_ready.load(Ordering::Acquire) {
            // SAFETY: `self.dev` is registered and alive while `vblank_ready` is true.
            unsafe { bindings::drm_kms_helper_hotplug_event(self.dev) };
        }
    }

    /// Registers the Intel HD-Audio / SOF `I915_COMPONENT_AUDIO` component on `parent`.
    pub fn register_audio(&self, parent: &CoreDevice) {
        let dev = parent.as_raw();
        AUDIO_OWNER.store((self as *const Self).cast_mut().cast(), Ordering::Release);
        // SAFETY: `dev` is the bound PCI device and `AUDIO_COMP_OPS` is `'static`.
        let ret = unsafe {
            bindings::component_add_typed(
                dev,
                &Self::AUDIO_COMP_OPS,
                bindings::i915_component_type_I915_COMPONENT_AUDIO as c_int,
            )
        };
        if ret == 0 {
            self.audio_dev.store(dev, Ordering::Release);
        } else {
            AUDIO_OWNER.store(ptr::null_mut(), Ordering::Release);
        }
    }

    /// Unregisters the `I915_COMPONENT_AUDIO` component if registered.
    pub fn unregister_audio(&self) {
        let dev = self.audio_dev.swap(ptr::null_mut(), Ordering::AcqRel);
        if !dev.is_null() {
            // SAFETY: `dev` was registered with `component_add_typed(..., &Self::AUDIO_COMP_OPS, ...)`.
            unsafe { bindings::component_del(dev, &Self::AUDIO_COMP_OPS) };
        }
        self.audio_acomp.store(ptr::null_mut(), Ordering::Release);
        AUDIO_OWNER.store(ptr::null_mut(), Ordering::Release);
    }

    /// Notifies the bound HDA/SOF audio driver that pin/ELD state changed on `port`.
    fn notify_audio_port(&self, port: i32) {
        if port < 0 {
            return;
        }
        let acomp = self.audio_acomp.load(Ordering::Acquire);
        if acomp.is_null() {
            return;
        }
        // SAFETY: `acomp` is valid while bound (cleared in `audio_component_unbind`).
        unsafe {
            let aops = (*acomp).base.audio_ops;
            if !aops.is_null() {
                if let Some(notify) = (*aops).pin_eld_notify {
                    notify((*aops).audio_ptr, port as c_int, -1);
                }
            }
        }
    }

    /// Shuts down active display pipelines cleanly on driver unbind.
    pub fn shutdown(&self) {
        self.unregister_audio();
        self.unregister_backlight();
        self.vblank_ready.store(false, Ordering::Release);
        // Tear down in-kernel DRM clients (e.g. fbdev) while `self.dev->dev` is
        // still valid, before `device_unbind_cleanup` clears `drm_device->dev`
        // and frees the fbdev GEM shmem SGTable.
        // SAFETY: `self.dev` is still alive and bound during `unbind`.
        unsafe {
            bindings::drm_client_dev_unregister(self.dev);
            bindings::drm_atomic_helper_shutdown(self.dev);
        }
    }

    /// Signals a hardware vblank interrupt on `pipe`. Safe to call in hard-IRQ context.
    pub fn handle_vblank(&self, pipe: usize) {
        if pipe < NUM_PIPES && self.vblank_ready.load(Ordering::Acquire) {
            // SAFETY: `self.pipes[pipe].crtc` is initialized and `drm_vblank_init` succeeded.
            unsafe {
                bindings::drm_crtc_handle_vblank(self.pipes[pipe].crtc.get());
            }
        }
    }

    /// Gives direct access to the inner callbacks struct.
    pub fn callbacks(&self) -> &H {
        &self.callbacks
    }

    unsafe extern "C" fn drmm_release_kms(_dev: *mut bindings::drm_device, res: *mut c_void) {
        // SAFETY: `res` came from `Arc::into_raw` in `DualPipeKms::init`.
        unsafe { drop(Arc::from_raw(res.cast::<Self>())) };
    }

    unsafe fn from_plane<'a>(plane: *mut bindings::drm_plane) -> (&'a Self, usize) {
        // SAFETY: `plane` is embedded in `PipeSlot` whose `owner` points to `DualPipeKms<H>`.
        unsafe {
            let slot = &*container_of!(plane.cast::<Opaque<bindings::drm_plane>>(), PipeSlot, plane);
            (&*slot.owner.load(Ordering::Acquire).cast::<Self>(), slot.index)
        }
    }

    unsafe fn from_overlay<'a>(plane: *mut bindings::drm_plane) -> (&'a Self, usize) {
        // SAFETY: `plane` is embedded in `PipeSlot::overlay` whose `owner` points to `DualPipeKms<H>`.
        unsafe {
            let slot = &*container_of!(plane.cast::<Opaque<bindings::drm_plane>>(), PipeSlot, overlay);
            (&*slot.owner.load(Ordering::Acquire).cast::<Self>(), slot.index)
        }
    }

    unsafe fn from_cursor<'a>(plane: *mut bindings::drm_plane) -> (&'a Self, usize) {
        // SAFETY: `plane` is embedded in `PipeSlot::cursor` whose `owner` points to `DualPipeKms<H>`.
        unsafe {
            let slot = &*container_of!(plane.cast::<Opaque<bindings::drm_plane>>(), PipeSlot, cursor);
            (&*slot.owner.load(Ordering::Acquire).cast::<Self>(), slot.index)
        }
    }

    unsafe fn from_crtc<'a>(crtc: *mut bindings::drm_crtc) -> (&'a Self, usize) {
        // SAFETY: `crtc` is embedded in `PipeSlot` whose `owner` points to `DualPipeKms<H>`.
        unsafe {
            let slot = &*container_of!(crtc.cast::<Opaque<bindings::drm_crtc>>(), PipeSlot, crtc);
            (&*slot.owner.load(Ordering::Acquire).cast::<Self>(), slot.index)
        }
    }

    unsafe fn from_connector<'a>(conn: *mut bindings::drm_connector) -> (&'a Self, usize) {
        // SAFETY: `conn` is embedded in `PipeSlot` whose `owner` points to `DualPipeKms<H>`.
        unsafe {
            let slot = &*container_of!(conn.cast::<Opaque<bindings::drm_connector>>(), PipeSlot, connector);
            (&*slot.owner.load(Ordering::Acquire).cast::<Self>(), slot.index)
        }
    }

    unsafe extern "C" fn mode_config_fb_create(
        dev: *mut bindings::drm_device,
        file: *mut bindings::drm_file,
        info: *const bindings::drm_format_info,
        mode_cmd: *const bindings::drm_mode_fb_cmd2,
    ) -> *mut bindings::drm_framebuffer {
        // SAFETY: pointers are supplied by the DRM core framebuffer creation path.
        unsafe { bindings::drm_intel_fb_create(dev, file, info, mode_cmd) }
    }

    unsafe extern "C" fn mode_config_get_format_info(
        pixel_format: u32,
        modifier: u64,
    ) -> *const bindings::drm_format_info {
        // SAFETY: pure static table lookup returning a `'static` descriptor or NULL.
        unsafe { bindings::drm_intel_get_format_info(pixel_format, modifier) }
    }

    unsafe extern "C" fn plane_format_mod_supported(
        plane: *mut bindings::drm_plane,
        format: u32,
        modifier: u64,
    ) -> bool {
        if plane.is_null() {
            return false;
        }
        // SAFETY: `plane` is initialized by `drm_universal_plane_init`.
        let ptype = unsafe { (*plane).type_ };
        if ptype == bindings::drm_plane_type_DRM_PLANE_TYPE_CURSOR {
            return format == FORMAT_ARGB8888 && modifier == MOD_LINEAR;
        }
        match modifier {
            MOD_LINEAR | MOD_INTEL_X_TILED | MOD_INTEL_Y_TILED => {
                if ptype == bindings::drm_plane_type_DRM_PLANE_TYPE_OVERLAY {
                    Self::OVERLAY_FORMATS.contains(&format)
                } else {
                    Self::FORMATS.contains(&format)
                }
            }
            MOD_INTEL_Y_TILED_GEN12_RC_CCS => Self::FORMATS.contains(&format),
            _ => false,
        }
    }

    unsafe extern "C" fn plane_format_mod_supported_async(
        plane: *mut bindings::drm_plane,
        format: u32,
        modifier: u64,
    ) -> bool {
        if plane.is_null() {
            return false;
        }
        // SAFETY: `plane` is initialized by `drm_universal_plane_init`.
        let ptype = unsafe { (*plane).type_ };
        if ptype != bindings::drm_plane_type_DRM_PLANE_TYPE_PRIMARY {
            return false;
        }
        matches!(
            modifier,
            MOD_LINEAR | MOD_INTEL_X_TILED | MOD_INTEL_Y_TILED | MOD_INTEL_Y_TILED_GEN12_RC_CCS
        ) && Self::FORMATS.contains(&format)
    }

    unsafe extern "C" fn plane_atomic_check(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) -> c_int {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic check.
        unsafe {
            let new_plane_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_plane_state.is_null() || (*new_plane_state).crtc.is_null() {
                return 0;
            }
            let new_crtc_state = bindings::drm_atomic_get_new_crtc_state(state, (*new_plane_state).crtc);
            if new_crtc_state.is_null() {
                return 0;
            }
            let ret = bindings::drm_atomic_helper_check_plane_state(
                new_plane_state,
                new_crtc_state,
                bindings::DRM_PLANE_NO_SCALING as c_int,
                bindings::DRM_PLANE_NO_SCALING as c_int,
                false,
                true,
            );
            if ret != 0 {
                return ret;
            }
            if (*new_crtc_state).async_flip {
                if !(*new_crtc_state).active
                    || (*new_crtc_state).mode_changed()
                    || (*new_crtc_state).active_changed()
                    || (*new_crtc_state).connectors_changed()
                {
                    return -(bindings::EINVAL as c_int);
                }
                let old_plane_state = bindings::drm_atomic_get_old_plane_state(state, plane);
                if old_plane_state.is_null()
                    || (*old_plane_state).fb.is_null()
                    || (*new_plane_state).fb.is_null()
                    || !(*new_plane_state).visible
                {
                    return -(bindings::EINVAL as c_int);
                }
                let old_fb = (*old_plane_state).fb;
                let new_fb = (*new_plane_state).fb;
                let same_fmt = bindings::drm_fb_fourcc(old_fb) == bindings::drm_fb_fourcc(new_fb);
                let same_geom = (*old_fb).modifier == (*new_fb).modifier
                    && (*old_fb).width == (*new_fb).width
                    && (*old_fb).height == (*new_fb).height
                    && (*old_fb).pitches[0] == (*new_fb).pitches[0]
                    && ((*old_fb).modifier != MOD_INTEL_Y_TILED_GEN12_RC_CCS
                        || (*old_fb).pitches[1] == (*new_fb).pitches[1])
                    && (*old_plane_state).src.x1 == (*new_plane_state).src.x1
                    && (*old_plane_state).src.y1 == (*new_plane_state).src.y1
                    && (*old_plane_state).src.x2 == (*new_plane_state).src.x2
                    && (*old_plane_state).src.y2 == (*new_plane_state).src.y2
                    && (*old_plane_state).dst.x1 == (*new_plane_state).dst.x1
                    && (*old_plane_state).dst.y1 == (*new_plane_state).dst.y1
                    && (*old_plane_state).dst.x2 == (*new_plane_state).dst.x2
                    && (*old_plane_state).dst.y2 == (*new_plane_state).dst.y2;
                if !same_fmt || !same_geom {
                    return -(bindings::EINVAL as c_int);
                }
            }
            0
        }
    }

    unsafe fn build_scanout_plane<'a>(
        new_state: *mut bindings::drm_plane_state,
        async_flip: bool,
    ) -> Option<ScanoutPlane<'a, H::Object>> {
        // SAFETY: caller guarantees `new_state` is valid and non-null with a live `fb`.
        unsafe {
            let fb = (*new_state).fb;
            let raw_obj = bindings::drm_gem_fb_get_obj(fb, 0);
            if raw_obj.is_null() {
                return None;
            }
            let obj = H::Object::from_raw(raw_obj);
            let num_planes = if !(*fb).format.is_null() { (*(*fb).format).num_planes } else { 1 };
            let aux_obj = if num_planes > 1 {
                let raw_aux = bindings::drm_gem_fb_get_obj(fb, 1);
                if raw_aux.is_null() {
                    None
                } else {
                    Some(H::Object::from_raw(raw_aux))
                }
            } else {
                None
            };
            let dst_w = ((*new_state).dst.x2 - (*new_state).dst.x1).max(0) as u32;
            let dst_h = ((*new_state).dst.y2 - (*new_state).dst.y1).max(0) as u32;
            let src_w = (((*new_state).src.x2 - (*new_state).src.x1).max(0) as u32) >> 16;
            let src_h = (((*new_state).src.y2 - (*new_state).src.y1).max(0) as u32) >> 16;
            Some(ScanoutPlane {
                obj,
                aux_obj,
                offset: (*fb).offsets[0],
                aux_offset: (*fb).offsets[1],
                aux_pitch: (*fb).pitches[1],
                width: (*fb).width,
                height: (*fb).height,
                pitch: (*fb).pitches[0],
                format: bindings::drm_fb_fourcc(fb),
                modifier: (*fb).modifier,
                src_x: ((*new_state).src.x1.max(0) as u32) >> 16,
                src_y: ((*new_state).src.y1.max(0) as u32) >> 16,
                src_w: if src_w > 0 { src_w } else { (*fb).width },
                src_h: if src_h > 0 { src_h } else { (*fb).height },
                dst_x: (*new_state).dst.x1,
                dst_y: (*new_state).dst.y1,
                dst_w: if dst_w > 0 { dst_w } else { (*fb).width },
                dst_h: if dst_h > 0 { dst_h } else { (*fb).height },
                color_encoding: (*new_state).color_encoding,
                color_range: (*new_state).color_range,
                blend_mode: (*new_state).pixel_blend_mode,
                async_flip,
            })
        }
    }

    unsafe extern "C" fn plane_atomic_update(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic commit.
        unsafe {
            let (kms, pipe) = Self::from_plane(plane);
            let new_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_state.is_null() || !(*new_state).visible || (*new_state).fb.is_null() {
                kms.callbacks.update_plane(pipe, None);
                return;
            }
            let async_flip = if !(*new_state).crtc.is_null() {
                let crtc_state = bindings::drm_atomic_get_new_crtc_state(state, (*new_state).crtc);
                !crtc_state.is_null() && (*crtc_state).async_flip
            } else {
                false
            };
            let scanout = Self::build_scanout_plane(new_state, async_flip);
            kms.callbacks.update_plane(pipe, scanout);
        }
    }

    unsafe extern "C" fn plane_atomic_disable(
        plane: *mut bindings::drm_plane,
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` is embedded in `PipeSlot`.
        let (kms, pipe) = unsafe { Self::from_plane(plane) };
        kms.callbacks.update_plane(pipe, None);
    }

    unsafe extern "C" fn overlay_atomic_check(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) -> c_int {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic check.
        unsafe {
            let new_plane_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_plane_state.is_null() || (*new_plane_state).crtc.is_null() {
                return 0;
            }
            let new_crtc_state = bindings::drm_atomic_get_new_crtc_state(state, (*new_plane_state).crtc);
            if new_crtc_state.is_null() {
                return 0;
            }
            // Gen12 pipe scaler supports 0.25x..3.0x scaling on overlay planes.
            bindings::drm_atomic_helper_check_plane_state(
                new_plane_state,
                new_crtc_state,
                1 << 14, // min_scale = 0.25x (16.16 fixed point)
                3 << 16, // max_scale = 3.0x
                true,
                true,
            )
        }
    }

    unsafe extern "C" fn overlay_atomic_update(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic commit.
        unsafe {
            let (kms, pipe) = Self::from_overlay(plane);
            let new_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_state.is_null() || !(*new_state).visible || (*new_state).fb.is_null() {
                kms.callbacks.update_overlay(pipe, None);
                return;
            }
            let scanout = Self::build_scanout_plane(new_state, false);
            kms.callbacks.update_overlay(pipe, scanout);
        }
    }

    unsafe extern "C" fn overlay_atomic_disable(
        plane: *mut bindings::drm_plane,
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` is embedded in `PipeSlot::overlay`.
        let (kms, pipe) = unsafe { Self::from_overlay(plane) };
        kms.callbacks.update_overlay(pipe, None);
    }

    unsafe extern "C" fn cursor_atomic_check(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) -> c_int {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic check.
        unsafe {
            let new_plane_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_plane_state.is_null() || (*new_plane_state).crtc.is_null() {
                return 0;
            }
            let new_crtc_state = bindings::drm_atomic_get_new_crtc_state(state, (*new_plane_state).crtc);
            if new_crtc_state.is_null() {
                return 0;
            }
            let ret = bindings::drm_atomic_helper_check_plane_state(
                new_plane_state,
                new_crtc_state,
                bindings::DRM_PLANE_NO_SCALING as c_int,
                bindings::DRM_PLANE_NO_SCALING as c_int,
                true,
                true,
            );
            if ret != 0 || !(*new_plane_state).visible || (*new_plane_state).fb.is_null() {
                return ret;
            }
            let fb = (*new_plane_state).fb;
            let w = (*fb).width;
            let h = (*fb).height;
            let valid_size = matches!((w, h), (64, 64) | (128, 128) | (256, 256));
            if !valid_size || (*fb).modifier != MOD_LINEAR || (*fb).pitches[0] != w * 4 {
                return -(bindings::EINVAL as c_int);
            }
            0
        }
    }

    unsafe extern "C" fn cursor_atomic_update(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic commit.
        unsafe {
            let (kms, pipe) = Self::from_cursor(plane);
            let new_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_state.is_null() || !(*new_state).visible || (*new_state).fb.is_null() {
                kms.callbacks.update_cursor(pipe, None);
                return;
            }
            let fb = (*new_state).fb;
            let raw_obj = bindings::drm_gem_fb_get_obj(fb, 0);
            if raw_obj.is_null() {
                kms.callbacks.update_cursor(pipe, None);
                return;
            }
            let obj = H::Object::from_raw(raw_obj);
            let cursor = CursorPlane {
                obj,
                width: (*fb).width,
                height: (*fb).height,
                x: (*new_state).crtc_x,
                y: (*new_state).crtc_y,
            };
            kms.callbacks.update_cursor(pipe, Some(cursor));
        }
    }

    unsafe extern "C" fn cursor_atomic_disable(
        plane: *mut bindings::drm_plane,
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` is embedded in `PipeSlot::cursor`.
        let (kms, pipe) = unsafe { Self::from_cursor(plane) };
        kms.callbacks.update_cursor(pipe, None);
    }

    /// Reads the CRTC's degamma LUT, 3x3 CTM, and 256-entry gamma LUT blobs and forwards them.
    unsafe fn apply_crtc_gamma(kms: &Self, pipe: usize, crtc_state: *mut bindings::drm_crtc_state) {
        if crtc_state.is_null() {
            return;
        }
        // SAFETY: `crtc_state` is valid during atomic enable/flush.
        unsafe {
            // 1. Pre-CSC Degamma LUT (33 entries, 16-bit).
            let degamma = (*crtc_state).degamma_lut;
            if degamma.is_null() || (*degamma).data.is_null() {
                kms.callbacks.set_degamma_lut(pipe, None);
            } else {
                let elem_sz = core::mem::size_of::<bindings::drm_color_lut>();
                let count = (*degamma).length / elem_sz;
                if count == 0 {
                    kms.callbacks.set_degamma_lut(pipe, None);
                } else {
                    let entries =
                        core::slice::from_raw_parts((*degamma).data.cast::<bindings::drm_color_lut>(), count);
                    let mut lut = [0u16; 33];
                    for i in 0..33 {
                        let idx = (i * (count - 1)) / 32;
                        lut[i] = entries[idx].green;
                    }
                    kms.callbacks.set_degamma_lut(pipe, Some(&lut));
                }
            }

            // 2. 3x3 Color Transformation Matrix (S31.32 signed-magnitude).
            let ctm_blob = (*crtc_state).ctm;
            if ctm_blob.is_null()
                || (*ctm_blob).data.is_null()
                || (*ctm_blob).length < core::mem::size_of::<bindings::drm_color_ctm>()
            {
                kms.callbacks.set_ctm(pipe, None);
            } else {
                let ctm = &*(*ctm_blob).data.cast::<bindings::drm_color_ctm>();
                kms.callbacks.set_ctm(pipe, Some(&ctm.matrix));
            }

            // 3. Post-CSC Gamma LUT (256 entries, 8-bit RGB).
            let blob = (*crtc_state).gamma_lut;
            if blob.is_null() || (*blob).data.is_null() {
                kms.callbacks.set_gamma_lut(pipe, None);
                return;
            }
            let elem_sz = core::mem::size_of::<bindings::drm_color_lut>();
            let count = (*blob).length / elem_sz;
            if count == 0 {
                kms.callbacks.set_gamma_lut(pipe, None);
                return;
            }
            let entries = core::slice::from_raw_parts((*blob).data.cast::<bindings::drm_color_lut>(), count);
            let mut lut = [0u32; 256];
            for i in 0..256 {
                let idx = (i * (count - 1)) / 255;
                let e = &entries[idx];
                lut[i] = (((e.red >> 8) as u32) << 16)
                    | (((e.green >> 8) as u32) << 8)
                    | ((e.blue >> 8) as u32);
            }
            kms.callbacks.set_gamma_lut(pipe, Some(&lut));
        }
    }

    /// Reads the connector's `HDR_OUTPUT_METADATA` blob (if attached) and builds a
    /// 26-byte CTA-861.3 static HDR10 DRM InfoFrame payload for `pipe`.
    /// When `force` is `false`, skips hardware updates if the blob pointer is unchanged.
    unsafe fn apply_connector_hdr(
        kms: &Self,
        pipe: usize,
        state: *mut bindings::drm_atomic_commit,
        force: bool,
    ) {
        if pipe == 0 || pipe >= NUM_PIPES || state.is_null() {
            return;
        }
        // SAFETY: `kms.pipes[pipe].connector` and `state` are valid during atomic commit.
        unsafe {
            let conn = kms.pipes[pipe].connector.get();
            // `drm_atomic_helper_swap_state` has already swapped the new state into `conn->state`.
            let conn_state = (*conn).state;
            if conn_state.is_null() {
                return;
            }
            let blob = (*conn_state).hdr_output_metadata;
            let prev = kms.pipes[pipe].last_hdr_blob.swap(blob, Ordering::AcqRel);
            if !force && prev == blob {
                return;
            }
            if blob.is_null()
                || (*blob).data.is_null()
                || (*blob).length < core::mem::size_of::<bindings::hdr_output_metadata>()
            {
                kms.callbacks.set_hdr_metadata(pipe, None);
                return;
            }
            let meta = &*(*blob).data.cast::<bindings::hdr_output_metadata>();
            if meta.metadata_type != 0 {
                kms.callbacks.set_hdr_metadata(pipe, None);
                return;
            }
            let s = meta.__bindgen_anon_1.hdmi_metadata_type1;
            let mut payload = [0u8; 26];
            payload[0] = s.eotf;
            payload[1] = s.metadata_type;
            for i in 0..3 {
                let x = s.display_primaries[i].x.to_le_bytes();
                let y = s.display_primaries[i].y.to_le_bytes();
                payload[2 + i * 4] = x[0];
                payload[3 + i * 4] = x[1];
                payload[4 + i * 4] = y[0];
                payload[5 + i * 4] = y[1];
            }
            let wx = s.white_point.x.to_le_bytes();
            let wy = s.white_point.y.to_le_bytes();
            payload[14] = wx[0];
            payload[15] = wx[1];
            payload[16] = wy[0];
            payload[17] = wy[1];
            let max_d = s.max_display_mastering_luminance.to_le_bytes();
            let min_d = s.min_display_mastering_luminance.to_le_bytes();
            let max_c = s.max_cll.to_le_bytes();
            let max_f = s.max_fall.to_le_bytes();
            payload[18..20].copy_from_slice(&max_d);
            payload[20..22].copy_from_slice(&min_d);
            payload[22..24].copy_from_slice(&max_c);
            payload[24..26].copy_from_slice(&max_f);
            kms.callbacks.set_hdr_metadata(pipe, Some(&payload));
        }
    }

    unsafe extern "C" fn crtc_atomic_enable(
        crtc: *mut bindings::drm_crtc,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `crtc` and `state` are valid pointers provided by DRM atomic commit.
        unsafe {
            let (kms, pipe) = Self::from_crtc(crtc);
            let new_state = bindings::drm_atomic_get_new_crtc_state(state, crtc);
            let mode = if !new_state.is_null() && (*new_state).adjusted_mode.hdisplay > 0 {
                let m = &(*new_state).adjusted_mode;
                Some(ModeTiming {
                    clock_khz: m.clock as u32,
                    hdisplay: m.hdisplay,
                    hsync_start: m.hsync_start,
                    hsync_end: m.hsync_end,
                    htotal: m.htotal,
                    vdisplay: m.vdisplay,
                    vsync_start: m.vsync_start,
                    vsync_end: m.vsync_end,
                    vtotal: m.vtotal,
                    width_mm: m.width_mm,
                    height_mm: m.height_mm,
                    flags: m.flags,
                })
            } else {
                kms.callbacks.fallback_mode(pipe)
            };
            if let Some(mode) = mode {
                kms.callbacks.enable_pipe(pipe, &mode);
            }
            Self::apply_crtc_gamma(kms, pipe, new_state);
            Self::apply_connector_hdr(kms, pipe, state, true);
            if !new_state.is_null() {
                let vrr = (*new_state).vrr_enabled;
                kms.pipes[pipe].last_vrr.store(vrr, Ordering::Release);
                kms.callbacks.set_vrr(pipe, vrr);
            }
            bindings::drm_crtc_vblank_on(crtc);
            let port = kms.callbacks.audio_port_for_pipe(pipe);
            kms.notify_audio_port(port);
        }
    }

    unsafe extern "C" fn crtc_atomic_disable(
        crtc: *mut bindings::drm_crtc,
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `crtc` is valid during DRM atomic disable.
        unsafe {
            let (kms, pipe) = Self::from_crtc(crtc);
            let port = kms.callbacks.audio_port_for_pipe(pipe);
            kms.pipes[pipe].last_hdr_blob.store(ptr::null_mut(), Ordering::Release);
            kms.pipes[pipe].last_vrr.store(false, Ordering::Release);
            bindings::drm_crtc_vblank_off(crtc);
            kms.callbacks.disable_pipe(pipe);
            kms.notify_audio_port(port);
            if !(*crtc).state.is_null() {
                let event = (*(*crtc).state).event;
                if !event.is_null() {
                    (*(*crtc).state).event = ptr::null_mut();
                    bindings::drm_crtc_send_vblank_event_locked(crtc, event);
                }
            }
        }
    }

    unsafe extern "C" fn crtc_atomic_flush(
        crtc: *mut bindings::drm_crtc,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `crtc` and `(*crtc).state` are valid during DRM atomic flush.
        unsafe {
            let (kms, pipe) = Self::from_crtc(crtc);
            let new_state = bindings::drm_atomic_get_new_crtc_state(state, crtc);
            if !new_state.is_null() && (*new_state).color_mgmt_changed() {
                Self::apply_crtc_gamma(kms, pipe, new_state);
            }
            Self::apply_connector_hdr(kms, pipe, state, false);
            if !new_state.is_null() {
                let vrr = (*new_state).vrr_enabled;
                if kms.pipes[pipe].last_vrr.swap(vrr, Ordering::AcqRel) != vrr {
                    kms.callbacks.set_vrr(pipe, vrr);
                }
            }
            if !(*crtc).state.is_null() {
                let event = (*(*crtc).state).event;
                if !event.is_null() {
                    (*(*crtc).state).event = ptr::null_mut();
                    if !new_state.is_null() && (*new_state).async_flip {
                        bindings::drm_crtc_send_vblank_event_locked(crtc, event);
                    } else {
                        bindings::drm_crtc_commit_vblank_event(crtc, event);
                    }
                }
            }
        }
    }

    unsafe extern "C" fn crtc_enable_vblank(crtc: *mut bindings::drm_crtc) -> c_int {
        // SAFETY: `crtc` is embedded in `PipeSlot`.
        let (kms, pipe) = unsafe { Self::from_crtc(crtc) };
        from_result(|| {
            kms.callbacks.enable_vblank(pipe)?;
            Ok(0)
        })
    }

    unsafe extern "C" fn crtc_disable_vblank(crtc: *mut bindings::drm_crtc) {
        // SAFETY: `crtc` is embedded in `PipeSlot`.
        let (kms, pipe) = unsafe { Self::from_crtc(crtc) };
        kms.callbacks.disable_vblank(pipe);
    }

    unsafe extern "C" fn crtc_vblank_counter(crtc: *mut bindings::drm_crtc) -> u32 {
        // SAFETY: `crtc` is embedded in `PipeSlot`.
        let (kms, pipe) = unsafe { Self::from_crtc(crtc) };
        kms.callbacks.vblank_counter(pipe)
    }

    unsafe extern "C" fn connector_detect(
        connector: *mut bindings::drm_connector,
        _force: bool,
    ) -> bindings::drm_connector_status {
        // SAFETY: `connector` is embedded in `PipeSlot`.
        let (kms, pipe) = unsafe { Self::from_connector(connector) };
        if kms.callbacks.is_connected(pipe) {
            bindings::drm_connector_status_connector_status_connected
        } else {
            bindings::drm_connector_status_connector_status_disconnected
        }
    }

    unsafe extern "C" fn connector_get_modes(connector: *mut bindings::drm_connector) -> c_int {
        // SAFETY: `connector` is embedded in `PipeSlot` and holds a valid `dev`.
        unsafe {
            let (kms, pipe) = Self::from_connector(connector);
            let mut raw_edid = [0u8; 256];
            let len = kms.callbacks.read_edid(pipe, &mut raw_edid);
            if len >= 128 {
                let edid = bindings::drm_edid_alloc(raw_edid.as_ptr().cast(), len);
                if !edid.is_null() {
                    let _ = bindings::drm_edid_connector_update(connector, edid);
                    let count = bindings::drm_edid_connector_add_modes(connector);
                    bindings::drm_edid_free(edid);
                    if pipe == 0 || pipe >= 2 {
                        let vrr_ok = kms.callbacks.vrr_range(pipe).is_some();
                        bindings::drm_connector_set_vrr_capable_property(connector, vrr_ok);
                    }
                    if count > 0 {
                        return count;
                    }
                }
            }
            let Some(t) = kms.callbacks.fallback_mode(pipe) else {
                return 0;
            };
            let mode = bindings::drm_mode_create((*connector).dev);
            if mode.is_null() {
                return 0;
            }
            (*mode).clock = t.clock_khz as c_int;
            (*mode).hdisplay = t.hdisplay;
            (*mode).hsync_start = t.hsync_start;
            (*mode).hsync_end = t.hsync_end;
            (*mode).htotal = t.htotal;
            (*mode).vdisplay = t.vdisplay;
            (*mode).vsync_start = t.vsync_start;
            (*mode).vsync_end = t.vsync_end;
            (*mode).vtotal = t.vtotal;
            (*mode).width_mm = t.width_mm;
            (*mode).height_mm = t.height_mm;
            (*mode).flags = t.flags;
            (*mode).type_ = (bindings::DRM_MODE_TYPE_DRIVER | bindings::DRM_MODE_TYPE_PREFERRED) as u8;
            bindings::drm_mode_set_name(mode);
            bindings::drm_mode_probed_add(connector, mode);
            (*connector).display_info.width_mm = t.width_mm as u32;
            (*connector).display_info.height_mm = t.height_mm as u32;
            1
        }
    }

    unsafe extern "C" fn backlight_update_status(bd: *mut bindings::backlight_device) -> c_int {
        // SAFETY: `bd` was registered with `devdata = &Self`.
        unsafe {
            let kms = &*((*bd).dev.driver_data as *const Self);
            let val = bindings::backlight_get_brightness(bd).max(0) as u32;
            kms.callbacks.set_backlight(val);
            0
        }
    }

    unsafe extern "C" fn backlight_get_brightness(bd: *mut bindings::backlight_device) -> c_int {
        // SAFETY: `bd` was registered with `devdata = &Self`.
        unsafe {
            let kms = &*((*bd).dev.driver_data as *const Self);
            kms.callbacks.get_backlight().0 as c_int
        }
    }

    unsafe fn audio_owner<'a>() -> Option<&'a Self> {
        let ptr = AUDIO_OWNER.load(Ordering::Acquire).cast::<Self>();
        if ptr.is_null() {
            None
        } else {
            // SAFETY: `AUDIO_OWNER` points to a live pinned `DualPipeKms<H>` until `unregister_audio`.
            Some(unsafe { &*ptr })
        }
    }

    unsafe extern "C" fn audio_component_bind(
        drv_kdev: *mut bindings::device,
        hda_kdev: *mut bindings::device,
        data: *mut c_void,
    ) -> c_int {
        // SAFETY: called by Linux component framework with valid device and `i915_audio_component` pointers.
        unsafe {
            let Some(kms) = Self::audio_owner() else {
                return -(bindings::ENODEV as c_int);
            };
            let acomp = data.cast::<bindings::i915_audio_component>();
            if acomp.is_null() || !(*acomp).base.ops.is_null() || !(*acomp).base.dev.is_null() {
                return -(bindings::EEXIST as c_int);
            }
            const DL_FLAG_STATELESS: u32 = 1;
            if bindings::device_link_add(hda_kdev, drv_kdev, DL_FLAG_STATELESS).is_null() {
                return -(bindings::ENOMEM as c_int);
            }
            (*acomp).base.ops = &Self::AUDIO_OPS;
            (*acomp).base.dev = drv_kdev;
            (*acomp).aud_sample_rate = [0; 9];
            kms.audio_acomp.store(acomp, Ordering::Release);
            0
        }
    }

    unsafe extern "C" fn audio_component_unbind(
        drv_kdev: *mut bindings::device,
        hda_kdev: *mut bindings::device,
        data: *mut c_void,
    ) {
        // SAFETY: mirrors `audio_component_bind`.
        unsafe {
            if let Some(kms) = Self::audio_owner() {
                kms.audio_acomp.store(ptr::null_mut(), Ordering::Release);
            }
            let acomp = data.cast::<bindings::i915_audio_component>();
            if !acomp.is_null() {
                (*acomp).base.ops = ptr::null();
                (*acomp).base.dev = ptr::null_mut();
            }
            bindings::device_link_remove(hda_kdev.cast(), drv_kdev);
        }
    }

    unsafe extern "C" fn audio_op_get_power(_kdev: *mut bindings::device) -> usize {
        // SAFETY: `AUDIO_OWNER` is live while audio component is bound.
        if let Some(kms) = unsafe { Self::audio_owner() } {
            kms.callbacks.audio_get_power();
        }
        1
    }

    unsafe extern "C" fn audio_op_put_power(_kdev: *mut bindings::device, _cookie: usize) {
        // SAFETY: `AUDIO_OWNER` is live while audio component is bound.
        if let Some(kms) = unsafe { Self::audio_owner() } {
            kms.callbacks.audio_put_power();
        }
    }

    unsafe extern "C" fn audio_op_codec_wake_override(_kdev: *mut bindings::device, enable: bool) {
        // SAFETY: `AUDIO_OWNER` is live while audio component is bound.
        if let Some(kms) = unsafe { Self::audio_owner() } {
            kms.callbacks.audio_codec_wake_override(enable);
        }
    }

    unsafe extern "C" fn audio_op_get_cdclk_freq(_kdev: *mut bindings::device) -> c_int {
        // SAFETY: `AUDIO_OWNER` is live while audio component is bound.
        match unsafe { Self::audio_owner() } {
            Some(kms) => kms.callbacks.audio_get_cdclk_khz() as c_int,
            None => -(bindings::ENODEV as c_int),
        }
    }

    unsafe extern "C" fn audio_op_sync_audio_rate(
        _kdev: *mut bindings::device,
        port: c_int,
        pipe: c_int,
        rate: c_int,
    ) -> c_int {
        // SAFETY: `AUDIO_OWNER` is live while audio component is bound.
        let Some(kms) = (unsafe { Self::audio_owner() }) else {
            return -(bindings::ENODEV as c_int);
        };
        let acomp = kms.audio_acomp.load(Ordering::Acquire);
        if !acomp.is_null() && port >= 0 && (port as usize) < 9 {
            // SAFETY: `acomp` is valid while bound and `port` is in bounds `0..9`.
            unsafe { (*acomp).aud_sample_rate[port as usize] = rate };
        }
        kms.callbacks.audio_sync_rate(port as i32, pipe as i32, rate as i32) as c_int
    }

    unsafe extern "C" fn audio_op_get_eld(
        _kdev: *mut bindings::device,
        port: c_int,
        pipe: c_int,
        enabled: *mut bool,
        buf: *mut u8,
        max_bytes: c_int,
    ) -> c_int {
        // SAFETY: `enabled` and `buf` (up to `max_bytes`) are valid caller buffers from `snd-hda-core`.
        unsafe {
            if !enabled.is_null() {
                *enabled = false;
            }
            let Some(kms) = Self::audio_owner() else {
                return -(bindings::ENODEV as c_int);
            };
            // Legacy SST passes `pipe <= 0` and addresses by `port`; reject `pipe > 0`
            // so SST ports are not duplicated across MST device entries (`dev_id = 1..3`).
            if pipe > 0 {
                return -(bindings::EINVAL as c_int);
            }
            for p in 0..NUM_PIPES {
                if kms.callbacks.audio_port_for_pipe(p) == port as i32 {
                    let conn = kms.pipes[p].connector.get();
                    let eld = &(*conn).eld;
                    if eld[0] == 0 {
                        return 0;
                    }
                    let eld_len = (4 + (eld[2] as usize) * 4).min(eld.len());
                    if !enabled.is_null() {
                        *enabled = true;
                    }
                    if !buf.is_null() && max_bytes > 0 {
                        let copy_len = eld_len.min(max_bytes as usize);
                        ptr::copy_nonoverlapping(eld.as_ptr(), buf, copy_len);
                    }
                    return eld_len as c_int;
                }
            }
            -(bindings::EINVAL as c_int)
        }
    }
}

/// Helper for `drm::Driver::DUMB_CREATE`: computes pitch & size via
/// `drm_mode_size_dumb`, invokes `create` to allocate a driver GEM object,
/// and installs its handle into `file_priv`.
///
/// # Safety
/// Must be called from DRM's `drm_driver::dumb_create` callback with valid
/// `file_priv`, `dev`, and `args` pointers for driver `T`.
pub unsafe fn dumb_create_with<T, F>(
    file_priv: *mut bindings::drm_file,
    dev: *mut bindings::drm_device,
    args: *mut bindings::drm_mode_create_dumb,
    create: F,
) -> c_int
where
    T: Driver,
    T::Object: AlwaysRefCounted,
    F: FnOnce(&Device<T>, usize) -> Result<ARef<T::Object>>,
{
    from_result(|| {
        // SAFETY: `dev` and `args` are valid pointers from DRM core.
        to_result(unsafe { bindings::drm_mode_size_dumb(dev, args, 0, 0) })?;
        // SAFETY: `args` is valid.
        let size = unsafe { (*args).size as usize };
        // SAFETY: `dev` is a valid `Device<T>` created by this driver.
        let drm_dev = unsafe { Device::<T>::from_raw(dev) };
        let obj = create(drm_dev, size)?;
        let mut handle: u32 = 0;
        // SAFETY: `file_priv` and `obj.as_raw()` are valid.
        to_result(unsafe { bindings::drm_gem_handle_create(file_priv, (*obj).as_raw(), &mut handle) })?;
        // SAFETY: `args` is valid.
        unsafe { (*args).handle = handle };
        Ok(0)
    })
}

/// Prints a single `drm-engine-<name>:\t<ns> ns\n` line into `printer` during `show_fdinfo`.
///
/// # Safety
/// `printer` must be a valid `struct drm_printer *` passed to `drm_driver::show_fdinfo`.
pub unsafe fn fdinfo_print_engine(printer: *mut bindings::drm_printer, name: &CStr, ns: u64) {
    // SAFETY: `printer` is valid per caller contract; `name` is a NUL-terminated C string.
    unsafe { bindings::drm_fdinfo_print_engine(printer, name.as_char_ptr(), ns) };
}

/// Prints standard DRM GEM shmem memory usage statistics into `printer` during `show_fdinfo`.
///
/// # Safety
/// `printer` and `file` must be valid pointers passed to `drm_driver::show_fdinfo`.
pub unsafe fn show_memory_stats(printer: *mut bindings::drm_printer, file: *mut bindings::drm_file) {
    // SAFETY: `printer` and `file` are valid per caller contract.
    unsafe { bindings::drm_show_memory_stats(printer, file) };
}

/// Returns the raw `struct drm_device *` backing `dev` for DRM registration helpers.
pub fn raw_device<T: Driver>(dev: &Device<T>) -> *mut bindings::drm_device {
    dev.as_raw()
}

/// RAII handle for standard Intel `gt_*_freq_mhz` / `rc6_residency_ms` / `gt_busy_*_ns`
/// sysfs telemetry attributes attached to `/sys/class/drm/cardN/`.
pub struct TelemetrySysfs {
    handle: *mut c_void,
}

// SAFETY: the sysfs attribute group handle is only unregistered once on drop,
// and `sysfs_remove_group` synchronously drains all active sysfs callbacks.
unsafe impl Send for TelemetrySysfs {}
// SAFETY: as above.
unsafe impl Sync for TelemetrySysfs {}

impl TelemetrySysfs {
    /// Registers the telemetry sysfs attribute group on `drm->primary->kdev`.
    ///
    /// # Safety
    /// - `drm` must be a registered `struct drm_device *` that outlives the returned `TelemetrySysfs`.
    /// - `ctx` must remain valid for all calls to `read_fn` and `write_fn` until this `TelemetrySysfs` is dropped.
    pub unsafe fn register(
        drm: *mut bindings::drm_device,
        ctx: *mut c_void,
        read_fn: unsafe extern "C" fn(*mut c_void, u32) -> u64,
        write_fn: Option<unsafe extern "C" fn(*mut c_void, u32, u64) -> c_int>,
    ) -> Option<Self> {
        // SAFETY: caller upholds lifetime invariants for `drm` and `ctx`.
        let handle = unsafe { bindings::drm_telemetry_register(drm, ctx, Some(read_fn), write_fn) };
        (!handle.is_null()).then_some(Self { handle })
    }
}

impl Drop for TelemetrySysfs {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: `self.handle` was allocated by `drm_telemetry_register` and is freed once.
            unsafe { bindings::drm_telemetry_unregister(self.handle) };
            self.handle = ptr::null_mut();
        }
    }
}

/// RAII handle for a kernel MM shrinker registered by a DRM driver.
pub struct Shrinker {
    handle: *mut c_void,
}

// SAFETY: `shrinker_free` synchronously waits for all active reclaim callbacks
// before returning on drop.
unsafe impl Send for Shrinker {}
// SAFETY: as above.
unsafe impl Sync for Shrinker {}

impl Shrinker {
    /// Registers a kernel memory-pressure shrinker.
    ///
    /// # Safety
    /// `ctx` must remain valid for all calls to `count_fn` and `scan_fn` until
    /// this `Shrinker` is dropped.
    pub unsafe fn register(
        ctx: *mut c_void,
        count_fn: unsafe extern "C" fn(*mut c_void) -> usize,
        scan_fn: unsafe extern "C" fn(*mut c_void, usize) -> usize,
    ) -> Option<Self> {
        // SAFETY: caller upholds `ctx` lifetime invariant.
        let handle = unsafe { bindings::drm_shrinker_register(ctx, Some(count_fn), Some(scan_fn)) };
        (!handle.is_null()).then_some(Self { handle })
    }
}

impl Drop for Shrinker {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: `self.handle` was created by `drm_shrinker_register` and freed once.
            unsafe { bindings::drm_shrinker_unregister(self.handle) };
            self.handle = ptr::null_mut();
        }
    }
}

/// Non-blocking attempt to purge an idle, unpinned, non-exported `drm_gem_shmem_object`.
/// Returns the number of pages freed (0 if busy, pinned, exported, or already purged).
///
/// # Safety
/// `obj` must point to a valid `struct drm_gem_object` backed by `drm_gem_shmem_object`
/// that has no GPU page table mappings pointing to its pages.
pub unsafe fn shmem_try_purge(obj: *mut bindings::drm_gem_object) -> usize {
    // SAFETY: caller upholds validity and GPU-unmapped invariants.
    unsafe { bindings::drm_gem_shmem_try_purge(obj) as usize }
}

// SPDX-License-Identifier: GPL-2.0 OR MIT

//! Minimal atomic DRM KMS abstraction for a single-pipe display driver
//! (1 primary plane, 1 CRTC with hardware vblank, 1 encoder, 1 eDP connector,
//! fbdev client setup, and optional backlight class device).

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

/// `DRM_FORMAT_XRGB8888` fourcc.
pub const FORMAT_XRGB8888: u32 = u32::from_le_bytes(*b"XR24");
/// `DRM_FORMAT_ARGB8888` fourcc.
pub const FORMAT_ARGB8888: u32 = u32::from_le_bytes(*b"AR24");

/// `DRM_FORMAT_MOD_LINEAR`.
pub const MOD_LINEAR: u64 = 0;
/// `I915_FORMAT_MOD_X_TILED`.
pub const MOD_INTEL_X_TILED: u64 = 0x0100_0000_0000_0001;
/// `I915_FORMAT_MOD_Y_TILED`.
pub const MOD_INTEL_Y_TILED: u64 = 0x0100_0000_0000_0002;
const MOD_INVALID: u64 = 0x00ff_ffff_ffff_ffff;

/// Display timing parameters for a panel mode.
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
}

/// Active primary-plane scanout state passed to [`DisplayCallbacks::update_plane`].
pub struct ScanoutPlane<'a, O: IntoGEMObject> {
    /// Backing GEM object of the framebuffer.
    pub obj: &'a O,
    /// Framebuffer width in pixels.
    pub width: u32,
    /// Framebuffer height in pixels.
    pub height: u32,
    /// Framebuffer stride in bytes.
    pub pitch: u32,
    /// Fourcc pixel format.
    pub format: u32,
    /// Format modifier (linear / X-tiled / Y-tiled).
    pub modifier: u64,
    /// Source X crop offset in pixels.
    pub src_x: u32,
    /// Source Y crop offset in pixels.
    pub src_y: u32,
}

/// Hardware callbacks implemented by a single-pipe Rust display driver.
pub trait DisplayCallbacks: Send + Sync + 'static {
    /// Driver GEM object type stored in framebuffers.
    type Object: IntoGEMObject;

    /// Reads the 128-byte base EDID block from the panel (e.g. over DP AUX).
    /// Returns `true` if `out` holds a valid EDID.
    fn read_edid(&self, out: &mut [u8; 128]) -> bool;

    /// Fallback timing if EDID cannot be read.
    fn fallback_mode(&self) -> ModeTiming;

    /// Enables the display pipe, encoder, and panel for `mode`.
    fn enable_pipe(&self, mode: &ModeTiming);

    /// Disables the display pipe and panel.
    fn disable_pipe(&self);

    /// Programs the primary scanout plane, or disables it when `None`.
    fn update_plane(&self, plane: Option<ScanoutPlane<'_, Self::Object>>);

    /// Arms hardware vblank interrupts on Pipe 0.
    fn enable_vblank(&self) -> Result;

    /// Masks hardware vblank interrupts on Pipe 0.
    fn disable_vblank(&self);

    /// Returns the hardware vblank frame counter for Pipe 0.
    fn vblank_counter(&self) -> u32;

    /// Returns `(current, max)` hardware backlight PWM duty/frequency.
    fn get_backlight(&self) -> (u32, u32);

    /// Sets hardware backlight PWM duty (`0..=max`).
    fn set_backlight(&self, value: u32);
}

/// Single-pipe atomic KMS pipeline owned by the DRM device (`Arc`-managed so
/// `drm_mode_config_cleanup` always sees valid embedded DRM objects).
#[repr(C)]
#[pin_data]
pub struct SinglePipeKms<H: DisplayCallbacks> {
    #[pin]
    plane: Opaque<bindings::drm_plane>,
    #[pin]
    crtc: Opaque<bindings::drm_crtc>,
    #[pin]
    encoder: Opaque<bindings::drm_encoder>,
    #[pin]
    connector: Opaque<bindings::drm_connector>,
    dev: *mut bindings::drm_device,
    backlight: AtomicPtr<bindings::backlight_device>,
    vblank_ready: AtomicBool,
    callbacks: H,
}

// SAFETY: DRM KMS callbacks synchronize through DRM modeset locks / event_lock,
// and `H: Send + Sync` synchronizes hardware access internally.
unsafe impl<H: DisplayCallbacks> Send for SinglePipeKms<H> {}
// SAFETY: see above.
unsafe impl<H: DisplayCallbacks> Sync for SinglePipeKms<H> {}

impl<H: DisplayCallbacks> SinglePipeKms<H> {
    const FORMATS: [u32; 2] = [FORMAT_XRGB8888, FORMAT_ARGB8888];
    const MODIFIERS: [u64; 4] = [MOD_LINEAR, MOD_INTEL_X_TILED, MOD_INTEL_Y_TILED, MOD_INVALID];

    const MODE_CONFIG_FUNCS: bindings::drm_mode_config_funcs = {
        // SAFETY: all-zero `drm_mode_config_funcs` has every optional callback set to `None`.
        let mut f: bindings::drm_mode_config_funcs = unsafe { core::mem::zeroed() };
        f.fb_create = Some(bindings::drm_gem_fb_create);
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

    /// Initializes the single-pipe atomic KMS pipeline on an unregistered DRM device.
    ///
    /// Registers a `drmm` release action BEFORE `drmm_mode_config_init` so LIFO
    /// teardown runs `drm_mode_config_cleanup` while `Arc<SinglePipeKms<H>>` is
    /// still alive, then drops the `Arc` cleanly afterward.
    pub fn init<T: Driver>(dev: &Device<T>, callbacks: H) -> Result<Arc<Self>> {
        let raw_dev = dev.as_raw();
        let kms: Arc<Self> = Arc::pin_init(
            pin_init!(Self {
                plane <- Opaque::init_zeroed(),
                crtc <- Opaque::init_zeroed(),
                encoder <- Opaque::init_zeroed(),
                connector <- Opaque::init_zeroed(),
                dev: raw_dev,
                backlight: AtomicPtr::new(ptr::null_mut()),
                vblank_ready: AtomicBool::new(false),
                callbacks,
            }),
            GFP_KERNEL,
        )?;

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
            (*raw_dev).mode_config.max_width = 4096;
            (*raw_dev).mode_config.min_height = 64;
            (*raw_dev).mode_config.max_height = 4096;
            (*raw_dev).mode_config.preferred_depth = 24;
            (*raw_dev).mode_config.funcs = &Self::MODE_CONFIG_FUNCS;
        }

        // Primary plane.
        // SAFETY: `kms.plane` lives inside the `Arc` kept alive past `drm_mode_config_cleanup`.
        to_result(unsafe {
            bindings::drm_universal_plane_init(
                raw_dev,
                kms.plane.get(),
                0,
                &Self::PLANE_FUNCS,
                Self::FORMATS.as_ptr(),
                Self::FORMATS.len() as u32,
                Self::MODIFIERS.as_ptr(),
                bindings::drm_plane_type_DRM_PLANE_TYPE_PRIMARY,
                ptr::null(),
            )
        })?;
        // SAFETY: `kms.plane` was just initialized; helper vtable is `'static`.
        unsafe { bindings::drm_plane_helper_add(kms.plane.get(), &Self::PLANE_HELPER_FUNCS) };

        // CRTC (Pipe A).
        // SAFETY: `kms.crtc` and `kms.plane` live in the `Arc`.
        to_result(unsafe {
            bindings::drm_crtc_init_with_planes(
                raw_dev,
                kms.crtc.get(),
                kms.plane.get(),
                ptr::null_mut(),
                &Self::CRTC_FUNCS,
                ptr::null(),
            )
        })?;
        // SAFETY: `kms.crtc` was just initialized; helper vtable is `'static`.
        unsafe { bindings::drm_crtc_helper_add(kms.crtc.get(), &Self::CRTC_HELPER_FUNCS) };

        // Encoder (DDI A -> eDP).
        // SAFETY: `kms.encoder` lives in the `Arc`.
        to_result(unsafe {
            bindings::drm_encoder_init(
                raw_dev,
                kms.encoder.get(),
                &Self::ENCODER_FUNCS,
                bindings::DRM_MODE_ENCODER_TMDS as c_int,
                ptr::null(),
            )
        })?;
        // SAFETY: `kms.encoder` and `kms.crtc` are initialized.
        unsafe { (*kms.encoder.get()).possible_crtcs = bindings::drm_crtc_mask(kms.crtc.get()) };

        // Connector (eDP-1).
        // SAFETY: `kms.connector` lives in the `Arc`.
        to_result(unsafe {
            bindings::drm_connector_init(
                raw_dev,
                kms.connector.get(),
                &Self::CONNECTOR_FUNCS,
                bindings::DRM_MODE_CONNECTOR_eDP as c_int,
            )
        })?;
        // SAFETY: `kms.connector` was just initialized; helper vtable is `'static`.
        unsafe { bindings::drm_connector_helper_add(kms.connector.get(), &Self::CONNECTOR_HELPER_FUNCS) };
        // SAFETY: `kms.connector` and `kms.encoder` are initialized.
        to_result(unsafe { bindings::drm_connector_attach_encoder(kms.connector.get(), kms.encoder.get()) })?;

        // Hardware vblank support for 1 CRTC (Pipe A).
        // SAFETY: `raw_dev` has 1 initialized CRTC.
        to_result(unsafe { bindings::drm_vblank_init(raw_dev, 1) })?;
        kms.vblank_ready.store(true, Ordering::Release);

        // Reset atomic states before device registration.
        // SAFETY: all KMS objects are initialized and device is unregistered.
        unsafe { bindings::drm_mode_config_reset(raw_dev) };

        Ok(kms)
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

    /// Shuts down active display pipelines cleanly on driver unbind.
    pub fn shutdown(&self) {
        self.unregister_backlight();
        self.vblank_ready.store(false, Ordering::Release);
        // SAFETY: `self.dev` is still alive during `unbind`.
        unsafe { bindings::drm_atomic_helper_shutdown(self.dev) };
    }

    /// Signals a hardware vblank interrupt on Pipe 0. Safe to call in hard-IRQ context.
    pub fn handle_vblank(&self) {
        if self.vblank_ready.load(Ordering::Acquire) {
            // SAFETY: `self.crtc` is initialized and `drm_vblank_init` succeeded.
            unsafe {
                bindings::drm_crtc_handle_vblank(self.crtc.get());
            }
        }
    }

    /// Gives direct access to the inner callbacks struct.
    pub fn callbacks(&self) -> &H {
        &self.callbacks
    }

    unsafe extern "C" fn drmm_release_kms(_dev: *mut bindings::drm_device, res: *mut c_void) {
        // SAFETY: `res` came from `Arc::into_raw` in `SinglePipeKms::init`.
        unsafe { drop(Arc::from_raw(res.cast::<Self>())) };
    }

    unsafe fn from_plane<'a>(plane: *mut bindings::drm_plane) -> &'a Self {
        // SAFETY: `plane` is the `plane` field embedded in `SinglePipeKms<H>`.
        unsafe { &*container_of!(plane.cast::<Opaque<bindings::drm_plane>>(), Self, plane) }
    }

    unsafe fn from_crtc<'a>(crtc: *mut bindings::drm_crtc) -> &'a Self {
        // SAFETY: `crtc` is the `crtc` field embedded in `SinglePipeKms<H>`.
        unsafe { &*container_of!(crtc.cast::<Opaque<bindings::drm_crtc>>(), Self, crtc) }
    }

    unsafe fn from_connector<'a>(conn: *mut bindings::drm_connector) -> &'a Self {
        // SAFETY: `conn` is the `connector` field embedded in `SinglePipeKms<H>`.
        unsafe { &*container_of!(conn.cast::<Opaque<bindings::drm_connector>>(), Self, connector) }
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
            bindings::drm_atomic_helper_check_plane_state(
                new_plane_state,
                new_crtc_state,
                bindings::DRM_PLANE_NO_SCALING as c_int,
                bindings::DRM_PLANE_NO_SCALING as c_int,
                false,
                true,
            )
        }
    }

    unsafe extern "C" fn plane_atomic_update(
        plane: *mut bindings::drm_plane,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` and `state` are valid pointers provided by DRM atomic commit.
        unsafe {
            let kms = Self::from_plane(plane);
            let new_state = bindings::drm_atomic_get_new_plane_state(state, plane);
            if new_state.is_null() || !(*new_state).visible || (*new_state).fb.is_null() {
                kms.callbacks.update_plane(None);
                return;
            }
            let fb = (*new_state).fb;
            let raw_obj = bindings::drm_gem_fb_get_obj(fb, 0);
            if raw_obj.is_null() {
                kms.callbacks.update_plane(None);
                return;
            }
            let obj = H::Object::from_raw(raw_obj);
            let scanout = ScanoutPlane {
                obj,
                width: (*fb).width,
                height: (*fb).height,
                pitch: (*fb).pitches[0],
                format: bindings::drm_fb_fourcc(fb),
                modifier: (*fb).modifier,
                src_x: (*new_state).src_x >> 16,
                src_y: (*new_state).src_y >> 16,
            };
            kms.callbacks.update_plane(Some(scanout));
        }
    }

    unsafe extern "C" fn plane_atomic_disable(
        plane: *mut bindings::drm_plane,
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `plane` is embedded in `SinglePipeKms<H>`.
        let kms = unsafe { Self::from_plane(plane) };
        kms.callbacks.update_plane(None);
    }

    unsafe extern "C" fn crtc_atomic_enable(
        crtc: *mut bindings::drm_crtc,
        state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `crtc` and `state` are valid pointers provided by DRM atomic commit.
        unsafe {
            let kms = Self::from_crtc(crtc);
            let new_state = bindings::drm_atomic_get_new_crtc_state(state, crtc);
            let mode = if !new_state.is_null() && (*new_state).adjusted_mode.hdisplay > 0 {
                let m = &(*new_state).adjusted_mode;
                ModeTiming {
                    clock_khz: m.clock as u32,
                    hdisplay: m.hdisplay,
                    hsync_start: m.hsync_start,
                    hsync_end: m.hsync_end,
                    htotal: m.htotal,
                    vdisplay: m.vdisplay,
                    vsync_start: m.vsync_start,
                    vsync_end: m.vsync_end,
                    vtotal: m.vtotal,
                    width_mm: m.width_mm as u16,
                    height_mm: m.height_mm as u16,
                }
            } else {
                kms.callbacks.fallback_mode()
            };
            kms.callbacks.enable_pipe(&mode);
            bindings::drm_crtc_vblank_on(crtc);
        }
    }

    unsafe extern "C" fn crtc_atomic_disable(
        crtc: *mut bindings::drm_crtc,
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `crtc` is valid during DRM atomic disable.
        unsafe {
            let kms = Self::from_crtc(crtc);
            bindings::drm_crtc_vblank_off(crtc);
            kms.callbacks.disable_pipe();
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
        _state: *mut bindings::drm_atomic_commit,
    ) {
        // SAFETY: `crtc` and `(*crtc).state` are valid during DRM atomic flush.
        unsafe {
            if !(*crtc).state.is_null() {
                let event = (*(*crtc).state).event;
                if !event.is_null() {
                    (*(*crtc).state).event = ptr::null_mut();
                    bindings::drm_crtc_commit_vblank_event(crtc, event);
                }
            }
        }
    }

    unsafe extern "C" fn crtc_enable_vblank(crtc: *mut bindings::drm_crtc) -> c_int {
        // SAFETY: `crtc` is embedded in `SinglePipeKms<H>`.
        let kms = unsafe { Self::from_crtc(crtc) };
        from_result(|| {
            kms.callbacks.enable_vblank()?;
            Ok(0)
        })
    }

    unsafe extern "C" fn crtc_disable_vblank(crtc: *mut bindings::drm_crtc) {
        // SAFETY: `crtc` is embedded in `SinglePipeKms<H>`.
        let kms = unsafe { Self::from_crtc(crtc) };
        kms.callbacks.disable_vblank();
    }

    unsafe extern "C" fn crtc_vblank_counter(crtc: *mut bindings::drm_crtc) -> u32 {
        // SAFETY: `crtc` is embedded in `SinglePipeKms<H>`.
        let kms = unsafe { Self::from_crtc(crtc) };
        kms.callbacks.vblank_counter()
    }

    unsafe extern "C" fn connector_get_modes(connector: *mut bindings::drm_connector) -> c_int {
        // SAFETY: `connector` is embedded in `SinglePipeKms<H>` and holds a valid `dev`.
        unsafe {
            let kms = Self::from_connector(connector);
            let mut raw_edid = [0u8; 128];
            if kms.callbacks.read_edid(&mut raw_edid) {
                let edid = bindings::drm_edid_alloc(raw_edid.as_ptr().cast(), raw_edid.len());
                if !edid.is_null() {
                    let _ = bindings::drm_edid_connector_update(connector, edid);
                    let count = bindings::drm_edid_connector_add_modes(connector);
                    bindings::drm_edid_free(edid);
                    if count > 0 {
                        return count;
                    }
                }
            }
            let t = kms.callbacks.fallback_mode();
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

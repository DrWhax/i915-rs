// SPDX-License-Identifier: MIT

//! Binding to the PCI device and registration with DRM.

use kernel::{
    bindings,
    device::{
        Bound,
        Core,
        DeviceContext, //
    },
    dma::{
        Device as DmaDevice,
        DmaMask, //
    },
    drm::{
        self,
        gem::shmem,
        ioctl,
        kms::{
            self,
            DualPipeKms, //
        }, //
    },
    irq,
    new_mutex,
    pci,
    prelude::*,
    sync::{
        Arc,
        Mutex, //
    }, //
};

use crate::{
    display::DisplayBridge,
    engine::Engine,
    file::File,
    gem::{
        Bo,
        PurgePool, //
    },
    regs::BAR_SIZE, //
};

pub(crate) struct I915RsPciDriver;
pub(crate) struct I915RsDrmDriver;
pub(crate) type I915RsDevice<Ctx = drm::Normal> = drm::Device<I915RsDrmDriver, Ctx>;

/// What ioctls can reach while the device is registered.
#[pin_data]
pub(crate) struct RegData<'drm> {
    pub(crate) pdev: &'drm pci::Device<Bound>,
    pub(crate) engine: Arc<Mutex<Engine<'drm>>>,
    /// Pool of `MADV_DONTNEED` buffers eligible for memory-pressure reclaim.
    pub(crate) purge_pool: Arc<Mutex<PurgePool>>,
    /// The GPU's subslices and the execution units in each, as bit masks.
    pub(crate) topology: (u8, u16),
}

/// Called when the GPU interrupts: hard-IRQ acknowledges the interrupt and
/// signals completed fences immediately, waking the thread only when the last
/// in-flight job finishes (to drop forcewake), queued work awaits, or an error
/// occurred.
pub(crate) struct Interrupt<'bound> {
    engine: Arc<Mutex<Engine<'bound>>>,
    signals: Arc<crate::engine::Signals<'bound>>,
    kms: Option<Arc<DualPipeKms<DisplayBridge>>>,
}

impl irq::ThreadedHandler for Interrupt<'_> {
    fn handle(&self) -> irq::ThreadedIrqReturn {
        let (wake, vblank_mask) = self.signals.on_irq();
        if vblank_mask != 0 {
            if let Some(kms) = &self.kms {
                for pipe in 0..kms::NUM_PIPES {
                    if (vblank_mask & (1u8 << pipe)) != 0 {
                        kms.handle_vblank(pipe);
                    }
                }
            }
        }
        if wake {
            irq::ThreadedIrqReturn::WakeThread
        } else {
            irq::ThreadedIrqReturn::Handled
        }
    }

    fn handle_threaded(&self) -> irq::IrqReturn {
        let (hotplug, underrun_mask, tc_hpd_ctl) = self.signals.take_display_events();
        if underrun_mask != 0 {
            if let Some(kms) = &self.kms {
                kms.callbacks().log_underrun(underrun_mask);
            }
        }
        if tc_hpd_ctl != 0 {
            if let Some(kms) = &self.kms {
                kms.callbacks().log_tc_hpd(tc_hpd_ctl);
            }
        }
        if hotplug {
            if let Some(kms) = &self.kms {
                kms.notify_hotplug();
            }
        }
        crate::engine::with_engine(&self.engine, |engine| {
            engine.interrupt(false);
            // With nothing left to do, the engines are let go at once. (Keeping
            // them awake for the next job was tried: it saves the wake-up, but
            // the GPU then runs slower, as it does whenever more of it is held
            // awake than is at work.)
            if engine.lingering() {
                engine.settle();
            }
        });
        irq::IrqReturn::Handled
    }
}

pub(crate) struct I915RsData<'bound> {
    // Dropped first: unregisters shrinker & sysfs and drains active callbacks
    // before unregistering DRM or dropping `purge_pool` / `engine`.
    _shrinker: Option<kms::Shrinker>,
    _telemetry: Option<kms::TelemetrySysfs>,
    // Next: unregisters the DRM device and waits for running ioctls.
    _reg: drm::Registration<'bound, I915RsDrmDriver>,
    // Then the interrupt handler, before the vectors it was registered on.
    _irq: Pin<KBox<irq::ThreadedRegistration<'bound, Interrupt<'bound>>>>,
    _vectors: KBox<pci::IrqVectorRegistration<'bound>>,
    kms: Option<Arc<DualPipeKms<DisplayBridge>>>,
    purge_pool: Arc<Mutex<PurgePool>>,
    engine: Arc<Mutex<Engine<'bound>>>,
}

kernel::pci_device_table!(
    PCI_TABLE,
    <I915RsPciDriver as pci::Driver>::IdInfo,
    // Alder Lake-N (N95, N97, N100, N200, N305) and Tiger Lake (Gen12 Iris Xe / UHD).
    [
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d0), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d1), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d2), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a40), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a49), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a59), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a60), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a68), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a70), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9a78), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9ac0), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9ac9), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9ad9), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x9af8), ())
    ]
);

impl pci::Driver for I915RsPciDriver {
    type IdInfo = ();
    type Data<'bound> = I915RsData<'bound>;

    const ID_TABLE: pci::IdTable<Self::IdInfo> = &PCI_TABLE;

    fn probe<'bound>(
        pdev: &'bound pci::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pdev.enable_device_mem()?;
        // Evict any firmware framebuffer (e.g. `simpledrm`) holding our PCI
        // aperture so `i915_rs` owns `/dev/dri/card0` and `/dev/fb0` cleanly.
        let _ = DualPipeKms::<DisplayBridge>::remove_conflicting_pci_framebuffers(pdev.as_ref());
        // SAFETY: the setter must not race with DMA allocation or mapping for
        // this device. This binding has done none yet and nothing can reach
        // it before probe returns. Files left open from an earlier binding
        // can at most still be freeing memory, which does not consult the mask.
        unsafe { pdev.dma_set_mask_and_coherent(DmaMask::new::<39>())? };

        let bar = pdev.iomap_region_sized::<BAR_SIZE>(0, c"i915_rs")?;
        // Only a GPU that has been stopped gets to access memory.
        crate::engine::halt(&bar)?;
        pdev.set_master();
        let engine = Arc::pin_init(new_mutex!(Engine::new(pdev, bar)?), GFP_KERNEL)?;

        let drm = drm::UnregisteredDevice::<I915RsDrmDriver>::new(pdev, Ok(()))?;
        // Large buffers get huge pages where the system has them to give;
        // the GPU's page tables then map them 2 MiB at a time. Without,
        // everything still works, in small pages.
        let _ = drm::huge::use_huge_pages(&drm, c"within_size");
        let (topology, is_tgl, disp_bar) = {
            let eng = engine.lock();
            (eng.topology(), eng.is_tigerlake(), eng.bar())
        };
        let kms = if is_tgl {
            // SAFETY: `I915RsPciDriver::unbind` calls `kms.callbacks().detach()`
            // before `'bound` ends (and on probe failure `detach` runs below).
            let bridge = unsafe { DisplayBridge::new(pdev, disp_bar)? };
            match DualPipeKms::init(&drm, bridge) {
                Ok(kms) => Some(kms),
                Err(e) => {
                    dev_warn!(pdev, "KMS init failed ({:?}); continuing headless\n", e);
                    None
                }
            }
        } else {
            None
        };
        let drm_raw = drm.as_raw();
        let purge_pool = Arc::pin_init(new_mutex!(PurgePool::new()), GFP_KERNEL)?;
        let for_ioctls = engine.clone();
        let pool_for_ioctls = purge_pool.clone();
        let reg_data = pin_init!(RegData { pdev, engine: for_ioctls, purge_pool: pool_for_ioctls, topology });
        // SAFETY: the registration is stored in the driver's device data,
        // which the driver core drops when the device is unbound; it is
        // never leaked, so the registration data cannot outlive `'bound`.
        let reg = match unsafe { drm::Registration::new(pdev.as_ref(), drm, reg_data, 0) } {
            Ok(reg) => reg,
            Err(e) => {
                if let Some(kms) = &kms {
                    kms.callbacks().detach();
                }
                return Err(e);
            }
        };
        // SAFETY: `drm_raw` is registered via `reg`, and `engine` is heap-allocated
        // in `Arc` and declared after `_telemetry` (and `_reg`) in `I915RsData`, so
        // `_telemetry` is dropped and drains all sysfs readers before either goes away.
        let telemetry = unsafe {
            kms::TelemetrySysfs::register(
                drm_raw,
                core::ptr::from_ref(&*engine).cast_mut().cast(),
                I915RsDrmDriver::telemetry_read,
                Some(I915RsDrmDriver::telemetry_write),
            )
        };
        // SAFETY: `purge_pool` is heap-allocated in `Arc` and declared after `_shrinker`
        // in `I915RsData`, so `shrinker_free` drains all reclaim callbacks before drop.
        let shrinker = unsafe {
            kms::Shrinker::register(
                core::ptr::from_ref(&*purge_pool).cast_mut().cast(),
                I915RsDrmDriver::shrinker_count,
                I915RsDrmDriver::shrinker_scan,
            )
        };

        let vectors = match pdev.alloc_irq_vectors(1, 1, pci::IrqTypes::default().with(pci::IrqType::Msi)) {
            Ok(v) => KBox::new(v, GFP_KERNEL)?,
            Err(e) => {
                if let Some(kms) = &kms {
                    kms.shutdown();
                    kms.callbacks().detach();
                }
                return Err(e);
            }
        };
        // SAFETY: the reference is to the heap allocation of `vectors`, which
        // does not move when the box does. The box goes into the driver's
        // device data in a field declared after the interrupt registration,
        // the only user of the reference, and is therefore dropped after it;
        // the device data itself is dropped while the device is still bound.
        let stable: &'bound pci::IrqVectorRegistration<'bound> = unsafe { &*core::ptr::from_ref(&*vectors) };
        let request: irq::IrqRequest<'bound> = stable.index(0)?.into();
        let signals = engine.lock().signals();
        let handler = Interrupt { engine: engine.clone(), signals, kms: kms.clone() };
        // SAFETY: the registration is stored in the driver's device data,
        // which the driver core drops when the device is unbound; it is
        // never leaked, so the handler cannot run after `'bound` ends.
        let irq = match KBox::pin_init(
            unsafe { irq::ThreadedRegistration::new(request, irq::Flags::TRIGGER_NONE, c"i915_rs", Ok(handler)) },
            GFP_KERNEL,
        ) {
            Ok(irq) => irq,
            Err(e) => {
                if let Some(kms) = &kms {
                    kms.shutdown();
                    kms.callbacks().detach();
                }
                return Err(e);
            }
        };
        engine.lock().enable_interrupts()?;
        if let Some(kms) = &kms {
            kms.register_backlight(pdev.as_ref());
            kms.setup_fbdev();
            kms.register_audio(pdev.as_ref());
            dev_info!(pdev, "eDP-1 + HDMI-A-1 + DP-1/DP-2 (USB-C) KMS display, audio, and backlight ready\n");
        }
        dev_info!(pdev, "render, video and enhancement engines ready\n");
        Ok(I915RsData {
            _shrinker: shrinker,
            _telemetry: telemetry,
            _reg: reg,
            _irq: irq,
            _vectors: vectors,
            kms,
            purge_pool,
            engine,
        })
    }

    fn unbind<'bound>(_pdev: &'bound pci::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        this.purge_pool.lock().clear();
        if let Some(kms) = &this.kms {
            kms.shutdown();
            kms.callbacks().detach();
        }
        // Waits for a running batch, then stops the GPU for good, before any
        // memory it could reach is unmapped or freed.
        this.engine.lock().shutdown();
    }

    fn suspend<'bound>(_pdev: &'bound pci::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) -> Result {
        if let Some(kms) = &this.kms {
            kms.callbacks().suspend();
        }
        this.engine.lock().suspend()
    }

    fn resume<'bound>(_pdev: &'bound pci::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) -> Result {
        this.engine.lock().resume()?;
        if let Some(kms) = &this.kms {
            kms.callbacks().resume();
        }
        Ok(())
    }
}

const INFO: drm::DriverInfo = drm::DriverInfo {
    // Mesa picks its Intel drivers by this name, and i915's interface is
    // what this driver speaks.
    major: 1,
    minor: 6,
    patchlevel: 0,
    name: c"i915",
    desc: c"Intel Graphics (i915-rs, Rust)",
};

impl I915RsDrmDriver {
    /// Allocates a write-combined shmem dumb scanout buffer as a genuine `Bo`
    /// (marked `dumb` so `execbuffer2` rejects it per DRM spec).
    unsafe extern "C" fn dumb_create(
        file_priv: *mut bindings::drm_file,
        dev: *mut bindings::drm_device,
        args: *mut bindings::drm_mode_create_dumb,
    ) -> core::ffi::c_int {
        // SAFETY: called from DRM's `dumb_create` hook for `I915RsDrmDriver`.
        unsafe {
            kms::dumb_create_with::<Self, _>(file_priv, dev, args, |drm_dev, size| {
                let config = shmem::ObjectConfig { map_wc: true, parent_resv_obj: None };
                let bo = Bo::new(drm_dev, size, config, ())?;
                bo.mark_dumb();
                Ok(bo)
            })
        }
    }

    /// DRM `fdinfo` hook exposing per-client memory usage and per-engine busy time
    /// (`drm-engine-render`, `drm-engine-video`, `drm-engine-video-enhance`) for `nvtop`/`btop`.
    unsafe extern "C" fn show_fdinfo(
        printer: *mut bindings::drm_printer,
        raw_file: *mut bindings::drm_file,
    ) {
        // SAFETY: DRM guarantees `printer` and `raw_file` are valid for an open `File`.
        unsafe {
            kms::show_memory_stats(printer, raw_file);
            let file = drm::File::<File>::from_raw(raw_file);
            let [render, video, enhance] = file.inner().busy_ns();
            kms::fdinfo_print_engine(printer, c"render", render);
            kms::fdinfo_print_engine(printer, c"video", video);
            kms::fdinfo_print_engine(printer, c"video-enhance", enhance);
        }
    }

    unsafe extern "C" fn telemetry_read(ctx: *mut core::ffi::c_void, attr_id: u32) -> u64 {
        // SAFETY: `ctx` is `&Mutex<Engine>` whose `Arc` outlives `TelemetrySysfs`.
        let mutex = unsafe { &*ctx.cast::<Mutex<Engine<'static>>>() };
        mutex.lock().telemetry_read(attr_id)
    }

    unsafe extern "C" fn telemetry_write(ctx: *mut core::ffi::c_void, attr_id: u32, value: u64) -> core::ffi::c_int {
        // SAFETY: `ctx` is `&Mutex<Engine>` whose `Arc` outlives `TelemetrySysfs`.
        let mutex = unsafe { &*ctx.cast::<Mutex<Engine<'static>>>() };
        match mutex.lock().telemetry_write(attr_id, value) {
            Ok(()) => 0,
            Err(e) => e.to_errno(),
        }
    }

    unsafe extern "C" fn shrinker_count(ctx: *mut core::ffi::c_void) -> core::ffi::c_ulong {
        // SAFETY: `ctx` is `&Mutex<PurgePool>` whose `Arc` outlives `Shrinker`.
        let pool = unsafe { &*ctx.cast::<Mutex<PurgePool>>() };
        PurgePool::count(pool)
    }

    unsafe extern "C" fn shrinker_scan(
        ctx: *mut core::ffi::c_void,
        nr_to_scan: core::ffi::c_ulong,
    ) -> core::ffi::c_ulong {
        // SAFETY: `ctx` is `&Mutex<PurgePool>` whose `Arc` outlives `Shrinker`.
        let pool = unsafe { &*ctx.cast::<Mutex<PurgePool>>() };
        PurgePool::scan(pool, nr_to_scan)
    }
}

#[vtable]
impl drm::Driver for I915RsDrmDriver {
    type Data = ();
    type RegistrationData<'drm> = RegData<'drm>;
    type File = File;
    type Object = Bo;
    type ParentDevice<Ctx: DeviceContext> = pci::Device<Ctx>;

    const INFO: drm::DriverInfo = INFO;
    const FEAT_RENDER: bool = true;
    const FEAT_SYNCOBJ: bool = true;
    const FEAT_SYNCOBJ_TIMELINE: bool = true;
    const FEAT_MODESET: bool = true;
    const FEAT_ATOMIC: bool = true;
    const FEAT_FBDEV: bool = true;
    const DUMB_CREATE: Option<
        unsafe extern "C" fn(
            *mut bindings::drm_file,
            *mut bindings::drm_device,
            *mut bindings::drm_mode_create_dumb,
        ) -> core::ffi::c_int,
    > = Some(Self::dumb_create);
    const SHOW_FDINFO: Option<
        unsafe extern "C" fn(*mut bindings::drm_printer, *mut bindings::drm_file),
    > = Some(Self::show_fdinfo);

    // One entry per i915 ioctl number (see i915_rs_drm.h).
    kernel::declare_drm_ioctls! {
        (I915_RS_00, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_01, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_02, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_03, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_04, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_05, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_06, drm_i915_getparam, ioctl::RENDER_ALLOW, File::getparam),
        (I915_RS_07, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_08, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_09, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_0A, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_0B, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_0C, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_0D, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_0E, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_0F, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_10, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_11, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_12, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_13, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_14, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_15, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_16, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_17, drm_i915_gem_busy, ioctl::RENDER_ALLOW, File::gem_busy),
        (I915_RS_18, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_19, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_1A, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_1B, drm_i915_gem_create, ioctl::RENDER_ALLOW, File::gem_create),
        (I915_RS_1C, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_1D, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_1E, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_1F, drm_i915_gem_set_domain, ioctl::RENDER_ALLOW, File::set_domain),
        (I915_RS_20, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_21, drm_i915_gem_set_tiling, ioctl::RENDER_ALLOW, File::set_tiling),
        (I915_RS_22, drm_i915_gem_get_tiling, ioctl::RENDER_ALLOW, File::get_tiling),
        (I915_RS_23, drm_i915_gem_get_aperture, ioctl::RENDER_ALLOW, File::get_aperture),
        (I915_RS_24, drm_i915_gem_mmap_offset, ioctl::RENDER_ALLOW, File::mmap_offset),
        (I915_RS_25, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_26, drm_i915_gem_madvise, ioctl::RENDER_ALLOW, File::madvise),
        (I915_RS_27, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_28, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_29, drm_i915_gem_execbuffer2, ioctl::RENDER_ALLOW, File::execbuffer2),
        (I915_RS_2A, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_2B, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_2C, drm_i915_gem_wait, ioctl::RENDER_ALLOW, File::gem_wait),
        (I915_RS_2D, drm_i915_gem_context_create_ext, ioctl::RENDER_ALLOW, File::context_create_ext),
        (I915_RS_2E, drm_i915_gem_context_destroy, ioctl::RENDER_ALLOW, File::context_destroy),
        (I915_RS_2F, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_30, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_31, drm_i915_reg_read, ioctl::RENDER_ALLOW, File::reg_read),
        (I915_RS_32, drm_i915_reset_stats, ioctl::RENDER_ALLOW, File::reset_stats),
        (I915_RS_33, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_34, drm_i915_gem_context_param, ioctl::RENDER_ALLOW, File::context_getparam),
        (I915_RS_35, drm_i915_gem_context_param, ioctl::RENDER_ALLOW, File::context_setparam),
        (I915_RS_36, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_37, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_38, drm_i915_rs_unused, ioctl::RENDER_ALLOW, File::unused),
        (I915_RS_39, drm_i915_query, ioctl::RENDER_ALLOW, File::query),
        (I915_RS_3A, drm_i915_gem_vm_control, ioctl::RENDER_ALLOW, File::vm_create),
        (I915_RS_3B, drm_i915_gem_vm_control, ioctl::RENDER_ALLOW, File::vm_destroy),
        (I915_RS_3C, drm_i915_gem_create_ext, ioctl::RENDER_ALLOW, File::gem_create_ext),
    }
}

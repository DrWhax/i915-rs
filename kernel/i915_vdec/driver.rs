// SPDX-License-Identifier: MIT

//! Binding to the PCI device and registration with DRM.

use kernel::{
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
        ioctl, //
    },
    new_mutex,
    pci,
    prelude::*,
    sync::{
        Arc,
        Mutex, //
    }, //
};

use crate::{
    engine::Engine,
    file::File,
    gem::Bo,
    regs::BAR_SIZE, //
};

pub(crate) struct VdecPciDriver;
pub(crate) struct VdecDrmDriver;
pub(crate) type VdecDevice<Ctx = drm::Normal> = drm::Device<VdecDrmDriver, Ctx>;

/// What ioctls can reach while the device is registered.
#[pin_data]
pub(crate) struct RegData<'drm> {
    pub(crate) pdev: &'drm pci::Device<Bound>,
    pub(crate) engine: Arc<Mutex<Engine<'drm>>>,
}

pub(crate) struct VdecData<'bound> {
    // Dropped first: unregisters the DRM device and waits for running ioctls.
    _reg: drm::Registration<'bound, VdecDrmDriver>,
    engine: Arc<Mutex<Engine<'bound>>>,
}

kernel::pci_device_table!(
    PCI_TABLE,
    <VdecPciDriver as pci::Driver>::IdInfo,
    // Alder Lake-N (N95, N97, N100, N200, N305).
    [
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d0), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d1), ()),
        (pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d2), ())
    ]
);

impl pci::Driver for VdecPciDriver {
    type IdInfo = ();
    type Data<'bound> = VdecData<'bound>;

    const ID_TABLE: pci::IdTable<Self::IdInfo> = &PCI_TABLE;

    fn probe<'bound>(
        pdev: &'bound pci::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pdev.enable_device_mem()?;
        pdev.set_master();
        // SAFETY: the setter must not race with DMA allocation or mapping for
        // this device. This binding has done none yet and nothing can reach
        // it before probe returns. Files left open from an earlier binding
        // can at most still be freeing memory, which does not consult the mask.
        unsafe { pdev.dma_set_mask_and_coherent(DmaMask::new::<39>())? };

        let bar = pdev.iomap_region_sized::<BAR_SIZE>(0, c"i915_vdec")?;
        let engine = Arc::pin_init(new_mutex!(Engine::new(pdev, bar)?), GFP_KERNEL)?;

        let drm = drm::UnregisteredDevice::<VdecDrmDriver>::new(pdev, Ok(()))?;
        let for_ioctls = engine.clone();
        let reg_data = pin_init!(RegData { pdev, engine: for_ioctls });
        // SAFETY: the registration is stored in the driver's device data,
        // which the driver core drops when the device is unbound; it is
        // never leaked, so the registration data cannot outlive `'bound`.
        let reg = unsafe { drm::Registration::new(pdev.as_ref(), drm, reg_data, 0)? };
        dev_info!(pdev, "video engine ready\n");
        Ok(VdecData { _reg: reg, engine })
    }

    fn unbind<'bound>(_pdev: &'bound pci::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        // Waits for a running batch, then stops the GPU for good, before any
        // memory it could reach is unmapped or freed.
        this.engine.lock().shutdown();
    }
}

const INFO: drm::DriverInfo = drm::DriverInfo {
    major: 0,
    minor: 1,
    patchlevel: 0,
    name: c"i915-vdec",
    desc: c"Video decode on Intel Gen12 graphics",
};

#[vtable]
impl drm::Driver for VdecDrmDriver {
    type Data = ();
    type RegistrationData<'drm> = RegData<'drm>;
    type File = File;
    type Object = Bo;
    type ParentDevice<Ctx: DeviceContext> = pci::Device<Ctx>;

    const INFO: drm::DriverInfo = INFO;
    const FEAT_RENDER: bool = true;

    kernel::declare_drm_ioctls! {
        (I915_VDEC_GETPARAM, drm_i915_vdec_getparam, ioctl::RENDER_ALLOW, File::getparam),
        (I915_VDEC_GEM_CREATE, drm_i915_vdec_gem_create, ioctl::RENDER_ALLOW, File::gem_create),
        (I915_VDEC_EXEC, drm_i915_vdec_exec, ioctl::RENDER_ALLOW, File::exec),
    }
}

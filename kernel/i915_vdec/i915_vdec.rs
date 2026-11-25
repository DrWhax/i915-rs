// SPDX-License-Identifier: MIT

//! Video decode driver for Intel Gen12 integrated graphics.

use kernel::{
    device::Core,
    pci,
    prelude::*, //
};

struct VdecPciDriver;

struct VdecData<'bound> {
    pdev: &'bound pci::Device,
}

kernel::pci_device_table!(
    PCI_TABLE,
    <VdecPciDriver as pci::Driver>::IdInfo,
    [(pci::DeviceId::from_id(pci::Vendor::INTEL, 0x46d1), ())]
);

impl pci::Driver for VdecPciDriver {
    type IdInfo = ();
    type Data<'bound> = VdecData<'bound>;

    const ID_TABLE: pci::IdTable<Self::IdInfo> = &PCI_TABLE;

    fn probe<'bound>(
        pdev: &'bound pci::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        dev_info!(pdev, "i915-vdec: bound\n");
        Ok(VdecData { pdev })
    }
}

impl Drop for VdecData<'_> {
    fn drop(&mut self) {
        dev_info!(self.pdev, "i915-vdec: unbound\n");
    }
}

kernel::module_pci_driver! {
    type: VdecPciDriver,
    name: "i915_vdec",
    authors: ["The i915-vdec authors"],
    description: "Video decode driver for Intel Gen12 graphics",
    license: "Dual MIT/GPL",
}

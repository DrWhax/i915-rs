#!/bin/sh
# Adds the i915-vdec driver to a Linux source tree (7.3 or later).
# Usage: install.sh /path/to/linux
# Then enable CONFIG_DRM=y, CONFIG_RUST=y and CONFIG_DRM_I915_VDEC=m and build.
# Run it again after changing the driver's sources: it only copies files then.
set -eu
tree=$1
here=$(cd "$(dirname "$0")" && pwd)
drm=$tree/drivers/gpu/drm
[ -f "$drm/Kconfig" ] || { echo "not a kernel tree: $tree" >&2; exit 1; }
mkdir -p "$drm/i915_vdec"
cp "$here"/i915_vdec/* "$drm/i915_vdec/"
cmp -s "$here/i915_vdec_drm.h" "$tree/include/uapi/drm/i915_vdec_drm.h" 2>/dev/null ||
  cp "$here/i915_vdec_drm.h" "$tree/include/uapi/drm/"
grep -q i915_vdec "$drm/Kconfig" ||
  sed -i 's|^source "drivers/gpu/drm/tyr/Kconfig"|&\n\nsource "drivers/gpu/drm/i915_vdec/Kconfig"|' "$drm/Kconfig"
grep -q i915_vdec "$drm/Makefile" ||
  echo 'obj-$(CONFIG_DRM_I915_VDEC) += i915_vdec/' >> "$drm/Makefile"
grep -q i915_vdec "$tree/rust/uapi/uapi_helper.h" ||
  sed -i 's|^#include <uapi/drm/drm.h>|&\n#include <uapi/drm/i915_vdec_drm.h>|' "$tree/rust/uapi/uapi_helper.h"
# Additions to the kernel's Rust DRM support that the driver needs: sync
# objects (for a driver that completes work before reporting on it), and the
# i915 interface definitions for the ioctls.
cp "$here/tree/rust/kernel/drm/syncobj.rs" "$tree/rust/kernel/drm/"
cp "$here/tree/rust/kernel/drm/fence.rs" "$tree/rust/kernel/drm/"
cp "$here/tree/rust/kernel/drm/huge.rs" "$tree/rust/kernel/drm/"
grep -q "pub mod huge" "$tree/rust/kernel/drm/mod.rs" ||
  sed -i 's|^pub mod ioctl;|pub mod huge;\n&|' "$tree/rust/kernel/drm/mod.rs"
cp "$here/tree/rust/kernel/meminfo.rs" "$tree/rust/kernel/"
cp "$here/tree/rust/kernel/capability.rs" "$tree/rust/kernel/"
grep -q "pub mod capability" "$tree/rust/kernel/lib.rs" ||
  sed -i 's|^pub mod clk;|pub mod capability;\n&|' "$tree/rust/kernel/lib.rs"
grep -q "pub mod capability" "$tree/rust/kernel/lib.rs" || { echo "could not add capability to the kernel crate" >&2; exit 1; }
grep -q "pub mod meminfo" "$tree/rust/kernel/lib.rs" ||
  sed -i 's|^pub mod miscdevice;|pub mod meminfo;\n&|' "$tree/rust/kernel/lib.rs"
grep -q "pub mod meminfo" "$tree/rust/kernel/lib.rs" || { echo "could not add meminfo to the kernel crate" >&2; exit 1; }
grep -q "pub mod fence" "$tree/rust/kernel/drm/mod.rs" ||
  sed -i 's|^pub mod file;|pub mod fence;\n&|' "$tree/rust/kernel/drm/mod.rs"
grep -q "linux/dma-resv.h" "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_ioctl.h>|&\n#include <linux/dma-resv.h>|' "$tree/rust/bindings/bindings_helper.h"
cp "$here/tree/rust/helpers/drm_syncobj.c" "$tree/rust/helpers/"
grep -q drm_syncobj "$tree/rust/helpers/helpers.c" ||
  sed -i 's|^#include "drm.c"|&\n#include "drm_syncobj.c"|' "$tree/rust/helpers/helpers.c"
grep -q drm_syncobj "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_ioctl.h>|&\n#include <drm/drm_syncobj.h>\n#include <linux/dma-fence.h>|' "$tree/rust/bindings/bindings_helper.h"
grep -q "pub mod syncobj" "$tree/rust/kernel/drm/mod.rs" ||
  sed -i 's|^pub mod ioctl;|&\npub mod syncobj;|' "$tree/rust/kernel/drm/mod.rs"
grep -q FEAT_SYNCOBJ "$tree/rust/kernel/drm/driver.rs" || {
  sed -i 's|^pub(crate) const FEAT_RENDER: u32 = .*|&\npub(crate) const FEAT_SYNCOBJ: u32 = bindings::drm_driver_feature_DRIVER_SYNCOBJ;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^    const FEAT_RENDER: bool = false;|&\n\n    /// Sets the `DRIVER_SYNCOBJ` feature: user space can create sync objects\n    /// on this device and pass them to the driver.\n    const FEAT_SYNCOBJ: bool = false;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^        if T::FEAT_RENDER {|        if T::FEAT_SYNCOBJ {\n            features \|= drm::driver::FEAT_SYNCOBJ;\n        }\n\n&|' "$tree/rust/kernel/drm/device.rs"
}
grep -q FEAT_SYNCOBJ_TIMELINE "$tree/rust/kernel/drm/driver.rs" || {
  sed -i 's|^pub(crate) const FEAT_SYNCOBJ: u32 = .*|&\npub(crate) const FEAT_SYNCOBJ_TIMELINE: u32 = bindings::drm_driver_feature_DRIVER_SYNCOBJ_TIMELINE;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^    const FEAT_SYNCOBJ: bool = false;|&\n\n    /// Sets the `DRIVER_SYNCOBJ_TIMELINE` feature: timeline sync objects.\n    const FEAT_SYNCOBJ_TIMELINE: bool = false;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^        if T::FEAT_SYNCOBJ {|        if T::FEAT_SYNCOBJ_TIMELINE {\n            features \|= drm::driver::FEAT_SYNCOBJ_TIMELINE;\n        }\n\n&|' "$tree/rust/kernel/drm/device.rs"
}
# The DRM core must not put objects into handle tables that the Rust side
# did not make: handle lookup assumes the driver's own object type. Dumb
# buffers and imports of other devices' buffers are made by C helpers as
# plain shmem objects, so a shmem-based Rust driver must not offer them.
sed -i 's|^        gem_prime_import_sg_table: Some(bindings::drm_gem_shmem_prime_import_sg_table),|        gem_prime_import_sg_table: None,|; s|^        dumb_create: Some(bindings::drm_gem_shmem_dumb_create),|        dumb_create: None,|' "$tree/rust/kernel/drm/gem/shmem.rs"
grep -q "dumb_create: Some\|import_sg_table: Some" "$tree/rust/kernel/drm/gem/shmem.rs" &&
  { echo "could not patch the kernel's Rust GEM support" >&2; exit 1; }
# Mappings of buffers get addresses at which huge pages can be mapped as
# such, as every C driver's do (DEFINE_DRM_GEM_FOPS): without it each 4 KiB
# of a buffer costs a page fault when it is first touched.
grep -q drm_gem_get_unmapped_area "$tree/rust/kernel/drm/gem/mod.rs" ||
  sed -i 's|^    fops.mmap = Some(bindings::drm_gem_mmap);|&\n    #[cfg(CONFIG_MMU)]\n    {\n        fops.get_unmapped_area = Some(bindings::drm_gem_get_unmapped_area);\n    }|' "$tree/rust/kernel/drm/gem/mod.rs"
grep -q drm_gem_get_unmapped_area "$tree/rust/kernel/drm/gem/mod.rs" ||
  { echo "could not patch the kernel's Rust GEM file operations" >&2; exit 1; }
# PCI drivers get to hear of system sleep (suspend and resume callbacks).
grep -q suspend_callback "$tree/rust/kernel/pci.rs" ||
  patch -s -p1 -d "$tree" < "$here/tree/pci-sleep.patch" ||
  { echo "could not patch the kernel's Rust PCI support" >&2; exit 1; }
grep -q i915_drm "$tree/rust/uapi/uapi_helper.h" ||
  sed -i 's|^#include <uapi/drm/drm.h>|&\n#include <uapi/drm/i915_drm.h>|' "$tree/rust/uapi/uapi_helper.h"
grep -q FEAT_SYNCOBJ "$tree/rust/kernel/drm/device.rs" && grep -q "pub mod syncobj" "$tree/rust/kernel/drm/mod.rs" ||
  { echo "could not patch the kernel's Rust DRM support" >&2; exit 1; }
grep -q i915_vdec "$drm/Kconfig" && grep -q i915_vdec "$tree/rust/uapi/uapi_helper.h" ||
  { echo "could not patch the tree" >&2; exit 1; }
echo "installed into $tree"

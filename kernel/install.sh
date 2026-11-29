#!/bin/sh
# Adds the i915-rs driver to a Linux source tree (7.3 or later).
# Usage: install.sh /path/to/linux
# Then enable CONFIG_DRM=y, CONFIG_RUST=y and CONFIG_DRM_I915_RS=m and build.
# Run it again after changing the driver's sources: it only copies files then.
set -eu
tree=$1
here=$(cd "$(dirname "$0")" && pwd)
drm=$tree/drivers/gpu/drm
[ -f "$drm/Kconfig" ] || { echo "not a kernel tree: $tree" >&2; exit 1; }
copy_if_changed() {
  cmp -s "$1" "$2" 2>/dev/null || cp "$1" "$2"
}
# Remove legacy `i915_vdec` entries if upgrading an existing kernel tree to `i915_rs`.
sed -i '/drivers\/gpu\/drm\/i915_vdec\/Kconfig/d' "$drm/Kconfig"
sed -i '/i915_vdec/d' "$drm/Makefile"
sed -i '/i915_vdec_drm\.h/d' "$tree/rust/uapi/uapi_helper.h"
rm -rf "$drm/i915_vdec" "$tree/include/uapi/drm/i915_vdec_drm.h"

mkdir -p "$drm/i915_rs"
for f in "$here"/i915_rs/*; do
  copy_if_changed "$f" "$drm/i915_rs/$(basename "$f")"
done
copy_if_changed "$here/i915_rs_drm.h" "$tree/include/uapi/drm/i915_rs_drm.h"
grep -q i915_rs "$drm/Kconfig" ||
  sed -i 's|^source "drivers/gpu/drm/tyr/Kconfig"|&\n\nsource "drivers/gpu/drm/i915_rs/Kconfig"|' "$drm/Kconfig"
grep -q i915_rs "$drm/Makefile" ||
  echo 'obj-$(CONFIG_DRM_I915_RS) += i915_rs/' >> "$drm/Makefile"
grep -q i915_rs "$tree/rust/uapi/uapi_helper.h" ||
  sed -i 's|^#include <uapi/drm/drm.h>|&\n#include <uapi/drm/i915_rs_drm.h>|' "$tree/rust/uapi/uapi_helper.h"
# Additions to the kernel's Rust DRM support that the driver needs: sync
# objects (for a driver that completes work before reporting on it), and the
# i915 interface definitions for the ioctls.
copy_if_changed "$here/tree/rust/kernel/drm/syncobj.rs" "$tree/rust/kernel/drm/syncobj.rs"
copy_if_changed "$here/tree/rust/kernel/drm/fence.rs" "$tree/rust/kernel/drm/fence.rs"
copy_if_changed "$here/tree/rust/kernel/drm/huge.rs" "$tree/rust/kernel/drm/huge.rs"
copy_if_changed "$here/tree/rust/kernel/drm/kms.rs" "$tree/rust/kernel/drm/kms.rs"
grep -q "pub mod huge" "$tree/rust/kernel/drm/mod.rs" ||
  sed -i 's|^pub mod ioctl;|pub mod huge;\n&|' "$tree/rust/kernel/drm/mod.rs"
grep -q "pub mod kms" "$tree/rust/kernel/drm/mod.rs" ||
  sed -i 's|^pub mod ioctl;|pub mod kms;\n&|' "$tree/rust/kernel/drm/mod.rs"
copy_if_changed "$here/tree/rust/kernel/meminfo.rs" "$tree/rust/kernel/meminfo.rs"
copy_if_changed "$here/tree/rust/kernel/capability.rs" "$tree/rust/kernel/capability.rs"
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
copy_if_changed "$here/tree/rust/helpers/drm_syncobj.c" "$tree/rust/helpers/drm_syncobj.c"
copy_if_changed "$here/tree/rust/helpers/drm_kms.c" "$tree/rust/helpers/drm_kms.c"
grep -q drm_syncobj "$tree/rust/helpers/helpers.c" ||
  sed -i 's|^#include "drm.c"|&\n#include "drm_syncobj.c"|' "$tree/rust/helpers/helpers.c"
grep -q drm_kms "$tree/rust/helpers/helpers.c" ||
  sed -i 's|^#include "drm_syncobj.c"|&\n#include "drm_kms.c"|' "$tree/rust/helpers/helpers.c"
grep -q drm_syncobj "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_ioctl.h>|&\n#include <drm/drm_syncobj.h>\n#include <linux/dma-fence.h>|' "$tree/rust/bindings/bindings_helper.h"
grep -q drm_atomic_helper "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_syncobj.h>|&\n#include <drm/drm_atomic.h>\n#include <drm/drm_atomic_helper.h>\n#include <drm/drm_atomic_state_helper.h>\n#include <drm/drm_blend.h>\n#include <drm/drm_connector.h>\n#include <drm/drm_crtc.h>\n#include <drm/drm_dumb_buffers.h>\n#include <drm/drm_edid.h>\n#include <drm/drm_encoder.h>\n#include <drm/drm_fbdev_shmem.h>\n#include <drm/drm_fourcc.h>\n#include <drm/drm_framebuffer.h>\n#include <drm/drm_gem_framebuffer_helper.h>\n#include <drm/drm_modes.h>\n#include <drm/drm_modeset_helper_vtables.h>\n#include <drm/drm_plane.h>\n#include <drm/drm_probe_helper.h>\n#include <drm/drm_vblank.h>\n#include <drm/clients/drm_client_setup.h>\n#include <linux/backlight.h>|' "$tree/rust/bindings/bindings_helper.h"
grep -q drm_blend "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_connector.h>|#include <drm/drm_blend.h>\n&|' "$tree/rust/bindings/bindings_helper.h"
grep -q drm_client_event "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_connector.h>|#include <drm/drm_client_event.h>\n&|' "$tree/rust/bindings/bindings_helper.h"
grep -q linux/aperture.h "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <linux/backlight.h>|#include <linux/aperture.h>\n&|' "$tree/rust/bindings/bindings_helper.h"
grep -q drm/intel/i915_component.h "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <linux/backlight.h>|#include <linux/component.h>\n#include <drm/intel/i915_component.h>\n&|' "$tree/rust/bindings/bindings_helper.h"
grep -q drm/drm_print.h "$tree/rust/bindings/bindings_helper.h" ||
  sed -i 's|^#include <drm/drm_plane.h>|#include <drm/drm_print.h>\n#include <linux/shrinker.h>\n&|' "$tree/rust/bindings/bindings_helper.h"
# Allow Intel HD-Audio / SOF (`snd-hda-core`) to bind our pure-Rust `i915_rs`
# driver's `I915_COMPONENT_AUDIO` component alongside `i915` and `xe`.
if [ -f "$tree/sound/hda/core/i915.c" ] && ! grep -q '"i915_rs"' "$tree/sound/hda/core/i915.c"; then
  if grep -q '"i915_vdec"' "$tree/sound/hda/core/i915.c"; then
    sed -i 's|"i915_vdec"|"i915_rs"|g' "$tree/sound/hda/core/i915.c"
  else
    sed -i 's|!strcmp(dev->driver->name, "i915")|!strcmp(dev->driver->name, "i915") \|\| !strcmp(dev->driver->name, "i915_rs")|' "$tree/sound/hda/core/i915.c"
  fi
fi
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
grep -q FEAT_MODESET "$tree/rust/kernel/drm/driver.rs" || {
  sed -i 's|^pub(crate) const FEAT_SYNCOBJ_TIMELINE: u32 = .*|&\npub(crate) const FEAT_MODESET: u32 = bindings::drm_driver_feature_DRIVER_MODESET;\npub(crate) const FEAT_ATOMIC: u32 = bindings::drm_driver_feature_DRIVER_ATOMIC;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^    const FEAT_SYNCOBJ_TIMELINE: bool = false;|&\n\n    /// Sets the `DRIVER_MODESET` feature: KMS display support.\n    const FEAT_MODESET: bool = false;\n\n    /// Sets the `DRIVER_ATOMIC` feature: atomic modesetting.\n    const FEAT_ATOMIC: bool = false;\n\n    /// Enables shmem fbdev emulation via `drm_fbdev_shmem_driver_fbdev_probe`.\n    const FEAT_FBDEV: bool = false;\n\n    /// Optional driver-provided dumb buffer allocator.\n    const DUMB_CREATE: Option<unsafe extern "C" fn(*mut bindings::drm_file, *mut bindings::drm_device, *mut bindings::drm_mode_create_dumb) -> core::ffi::c_int> = None;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^        if T::FEAT_SYNCOBJ_TIMELINE {|        if T::FEAT_MODESET {\n            features \|= drm::driver::FEAT_MODESET;\n        }\n        if T::FEAT_ATOMIC {\n            features \|= drm::driver::FEAT_ATOMIC;\n        }\n\n&|' "$tree/rust/kernel/drm/device.rs"
  sed -i 's|^        dumb_create: T::Object::ALLOC_OPS.dumb_create,|        dumb_create: if T::DUMB_CREATE.is_some() { T::DUMB_CREATE } else { T::Object::ALLOC_OPS.dumb_create },|' "$tree/rust/kernel/drm/device.rs"
  sed -i 's|^        dumb_map_offset: T::Object::ALLOC_OPS.dumb_map_offset,|        dumb_map_offset: if T::DUMB_CREATE.is_some() { Some(bindings::drm_gem_dumb_map_offset) } else { T::Object::ALLOC_OPS.dumb_map_offset },|' "$tree/rust/kernel/drm/device.rs"
  sed -i 's|^        fbdev_probe: None,|        fbdev_probe: if T::FEAT_FBDEV { Some(bindings::drm_fbdev_shmem_driver_fbdev_probe) } else { None },|' "$tree/rust/kernel/drm/device.rs"
}
grep -q SHOW_FDINFO "$tree/rust/kernel/drm/driver.rs" || {
  sed -i 's|^    const DUMB_CREATE:.*|&\n\n    /// Optional DRM fdinfo callback for per-client engine and memory telemetry.\n    const SHOW_FDINFO: Option<unsafe extern "C" fn(*mut bindings::drm_printer, *mut bindings::drm_file)> = None;|' "$tree/rust/kernel/drm/driver.rs"
  sed -i 's|^        show_fdinfo: None,|        show_fdinfo: T::SHOW_FDINFO,|' "$tree/rust/kernel/drm/device.rs"
}
grep -q drm_show_fdinfo "$tree/rust/kernel/drm/gem/mod.rs" ||
  sed -i 's|^    fops.mmap = Some(bindings::drm_gem_mmap);|&\n    #[cfg(CONFIG_PROC_FS)]\n    {\n        fops.show_fdinfo = Some(bindings::drm_show_fdinfo);\n    }|' "$tree/rust/kernel/drm/gem/mod.rs"
# The DRM core must not put objects into handle tables that the Rust side
# did not make: handle lookup assumes the driver's own object type. Dumb
# buffers and imports of other devices' buffers are made by C helpers as
# plain shmem objects, so a shmem-based Rust driver must not offer them.
sed -i 's|^        gem_prime_import_sg_table: Some(bindings::drm_gem_shmem_prime_import_sg_table),|        gem_prime_import_sg_table: None,|; s|^        dumb_create: Some(bindings::drm_gem_shmem_dumb_create),|        dumb_create: None,|' "$tree/rust/kernel/drm/gem/shmem.rs"
grep -q "dumb_create: Some\|import_sg_table: Some" "$tree/rust/kernel/drm/gem/shmem.rs" &&
  { echo "could not patch the kernel's Rust GEM support" >&2; exit 1; }
# Make SGTableMap::drop() safe if the shrinker already purged and freed `shmem->sgt`.
grep -q "sgt.is_null()" "$tree/rust/kernel/drm/gem/shmem.rs" ||
  sed -i 's|unsafe { bindings::__drm_gem_shmem_free_sgt_locked(obj.as_raw_shmem()) };|unsafe { let s = obj.as_raw_shmem(); if !(*s).sgt.is_null() { bindings::__drm_gem_shmem_free_sgt_locked(s); } };|' "$tree/rust/kernel/drm/gem/shmem.rs"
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
grep -q i915_rs "$drm/Kconfig" && grep -q i915_rs "$tree/rust/uapi/uapi_helper.h" ||
  { echo "could not patch the tree" >&2; exit 1; }
echo "installed into $tree"

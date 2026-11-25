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
grep -q i915_vdec "$drm/Kconfig" && grep -q i915_vdec "$tree/rust/uapi/uapi_helper.h" ||
  { echo "could not patch the tree" >&2; exit 1; }
echo "installed into $tree"

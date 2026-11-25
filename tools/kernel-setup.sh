#!/bin/sh
# Puts an Intel GPU under the i915-vdec kernel driver (the Rust one), or back
# under i915. Run as root. The kernel must have been built with the driver
# (see kernel/install.sh).
# Usage: kernel-setup.sh PCI_ADDRESS            bind i915-vdec
#        kernel-setup.sh PCI_ADDRESS --release  unbind it and give the GPU back to i915
#        kernel-setup.sh PCI_ADDRESS --node     print the render node of the device
set -eu
dev=$1; what=${2:-bind}
case $dev in
  [0-9a-f][0-9a-f][0-9a-f][0-9a-f]:[0-9a-f][0-9a-f]:[0-9a-f][0-9a-f].[0-7]) ;;
  *) echo "not a PCI address (expected the form 0000:01:00.0): $dev" >&2; exit 1 ;;
esac
sys=/sys/bus/pci/devices/$dev
[ -d "$sys" ] || { echo "no such PCI device: $dev" >&2; exit 1; }
# Only ever an Intel display device: rebinding anything else by mistake
# (a disk controller, a network card) would be a bad day.
[ "$(cat "$sys/vendor")" = 0x8086 ] || { echo "not an Intel device: $dev" >&2; exit 1; }
case $(cat "$sys/class") in 0x03*) ;; *) echo "not a display device: $dev" >&2; exit 1 ;; esac
unbind() { [ ! -e "$sys/driver" ] || echo "$dev" > "$sys/driver/unbind"; }
node() { for n in "$sys"/drm/renderD*; do [ -e "$n" ] && echo "/dev/dri/$(basename "$n")" && return; done; return 1; }
case $what in
  --node) node ;;
  --release)
    unbind; echo > "$sys/driver_override"
    modprobe -r i915_vdec 2>/dev/null || true
    modprobe i915; echo "$dev" > /sys/bus/pci/drivers_probe
    udevadm settle 2>/dev/null || sleep 1
    echo "released; driver now: $(basename "$(readlink "$sys/driver" 2>/dev/null)" 2>/dev/null)" ;;
  bind)
    modprobe i915_vdec
    unbind
    echo i915_vdec > "$sys/driver_override"
    echo "$dev" > /sys/bus/pci/drivers_probe
    [ "$(basename "$(readlink "$sys/driver" 2>/dev/null)" 2>/dev/null)" = i915_vdec ] ||
      { echo "i915_vdec did not bind; see dmesg" >&2; exit 1; }
    # Let udev finish creating the device node and setting its permissions.
    udevadm settle 2>/dev/null || sleep 1
    echo "ready: VDEC_DEVICE=$(node)" ;;
  *) echo "unknown option: $what" >&2; exit 1 ;;
esac

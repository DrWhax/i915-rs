#!/bin/sh
# Hands an Intel GPU to the native driver through VFIO, so that it can be
# used without root and confined by the IOMMU. Run as root, once per boot.
# Usage: native-setup.sh PCI_ADDRESS USER      e.g. native-setup.sh 0000:01:00.0 jurre
# To give the GPU back to i915: native-setup.sh PCI_ADDRESS --release
set -eu
dev=$1; who=$2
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
[ -e "$sys/iommu_group" ] || { echo "no IOMMU: boot with intel_iommu=on (and a virtual IOMMU, in a VM)" >&2; exit 1; }
unbind() { [ ! -e "$sys/driver" ] || echo "$dev" > "$sys/driver/unbind"; }
if [ "$who" = "--release" ]; then
  group=$(basename "$(readlink "$sys/iommu_group")")
  [ ! -e "/dev/vfio/$group" ] || chown root "/dev/vfio/$group"
  rm -f /etc/security/limits.d/90-vdec-*.conf
  unbind; echo > "$sys/driver_override"; echo "$dev" > /sys/bus/pci/drivers_probe
  echo "released; driver now: $(basename "$(readlink "$sys/driver" 2>/dev/null)" 2>/dev/null)"; exit 0
fi
id -u -- "$who" >/dev/null 2>&1 || { echo "no such user: $who" >&2; exit 1; }
case $who in *[!A-Za-z0-9_.-]*|-*) echo "unusable user name: $who" >&2; exit 1 ;; esac
others=$(ls "$sys/iommu_group/devices" | grep -Fvx "$dev" || true)
[ -z "$others" ] || { echo "the GPU shares its IOMMU group with: $others" >&2; exit 1; }
modprobe vfio-pci
unbind
echo vfio-pci > "$sys/driver_override"
echo "$dev" > /sys/bus/pci/drivers_probe
group=$(basename "$(readlink "$sys/iommu_group")")
chown -- "$who" "/dev/vfio/$group"
# The driver pins the memory the GPU can reach, up to its arena (512 MiB by
# default): let this user lock twice that, in kilobytes, and no more.
printf '%s - memlock 1048576\n' "$who" > "/etc/security/limits.d/90-vdec-$who.conf"
echo "ready: VDEC_DEVICE=$sys (as $who, in a new login session)"

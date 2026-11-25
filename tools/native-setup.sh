#!/bin/sh
# Hands an Intel GPU to the native driver through VFIO, so that it can be
# used without root and confined by the IOMMU. Run as root, once per boot.
# Usage: native-setup.sh PCI_ADDRESS USER      e.g. native-setup.sh 0000:01:00.0 jurre
# To give the GPU back to i915: native-setup.sh PCI_ADDRESS --release
set -eu
dev=$1; who=$2
sys=/sys/bus/pci/devices/$dev
[ -d "$sys" ] || { echo "no such PCI device: $dev" >&2; exit 1; }
[ -e "$sys/iommu_group" ] || { echo "no IOMMU: boot with intel_iommu=on (and a virtual IOMMU, in a VM)" >&2; exit 1; }
unbind() { [ ! -e "$sys/driver" ] || echo "$dev" > "$sys/driver/unbind"; }
if [ "$who" = "--release" ]; then
  unbind; echo > "$sys/driver_override"; echo "$dev" > /sys/bus/pci/drivers_probe
  echo "released; driver now: $(basename "$(readlink "$sys/driver" 2>/dev/null)" 2>/dev/null)"; exit 0
fi
others=$(ls "$sys/iommu_group/devices" | grep -vx "$dev" || true)
[ -z "$others" ] || { echo "the GPU shares its IOMMU group with: $others" >&2; exit 1; }
modprobe vfio-pci
unbind
echo vfio-pci > "$sys/driver_override"
echo "$dev" > /sys/bus/pci/drivers_probe
group=$(basename "$(readlink "$sys/iommu_group")")
chown "$who" "/dev/vfio/$group"
# The driver pins its whole memory arena; let this user lock that much.
printf '%s - memlock unlimited\n' "$who" > /etc/security/limits.d/90-vdec.conf
echo "ready: VDEC_DEVICE=$sys (as $who, in a new login session)"

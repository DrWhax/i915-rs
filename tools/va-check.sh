#!/bin/sh
# Decodes each given H.264 or AV1 file twice with ffmpeg, through the Rust VA-API
# driver and in software, and compares the pictures.
# Usage: va-check.sh RENDER_NODE_OR_DEVICE FILE...
# Pictures are compared in the layout the driver delivers, so that no colour
# conversion sits between the two: NV12, or P010 for 10-bit streams.
# Needs the driver built: cargo build --release -p i915-vdec-va
set -u
dev=$1; shift
here=$(cd "$(dirname "$0")/.." && pwd)
lib=$here/target/release
[ -e "$lib/i915_vdec_drv_video.so" ] || ln -sf libi915_vdec_drv_video.so "$lib/i915_vdec_drv_video.so"
export LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$lib VDEC_DEVICE=$dev
# libva needs some DRM node to open; the driver itself uses VDEC_DEVICE.
node=$dev; case $dev in /dev/dri/*) ;; *) node=$(ls /dev/dri/renderD* /dev/dri/card* 2>/dev/null | head -1) ;; esac
T=$(mktemp -d); ok=0; bad=0; soft=0
for f in "$@"; do
  case $(ffprobe -v error -select_streams v:0 -show_entries stream=pix_fmt -of csv=p=0 "$f" 2>/dev/null) in
    *10*) pix=p010le ;; *) pix=nv12 ;;
  esac
  log=$(ffmpeg -nostdin -v verbose -y -hwaccel vaapi -hwaccel_device "$node" -i "$f" -f rawvideo -pix_fmt "$pix" "$T/va.yuv" 2>&1)
  ffmpeg -nostdin -loglevel error -y -i "$f" -f rawvideo -pix_fmt "$pix" "$T/sw.yuv" 2>/dev/null
  if ! echo "$log" | grep -q "Using.*vaapi\|hwaccel.*vaapi\|vaapi.*initialised\|Format vaapi chosen"; then
    soft=$((soft + 1)); echo "SOFTWARE $(basename "$f")"
  elif cmp -s "$T/va.yuv" "$T/sw.yuv" && [ -s "$T/sw.yuv" ]; then
    ok=$((ok + 1))
  else
    bad=$((bad + 1)); echo "DIFFERS  $(basename "$f")"
  fi
done
rm -rf "$T"
echo "bit-exact $ok, different $bad, not hardware-decoded $soft"

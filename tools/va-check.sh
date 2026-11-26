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
  # Hashes through pipes: the raw pictures of a long clip do not fit in /tmp.
  va=$(ffmpeg -nostdin -v verbose -hwaccel vaapi -hwaccel_device "$node" -i "$f" -f rawvideo -pix_fmt "$pix" - 2>"$T/log" | sha256sum)
  sw=$(ffmpeg -nostdin -loglevel error -i "$f" -f rawvideo -pix_fmt "$pix" - 2>/dev/null | sha256sum)
  empty=$(sha256sum < /dev/null)
  if ! grep -q "Using.*vaapi\|hwaccel.*vaapi\|vaapi.*initialised\|Format vaapi chosen" "$T/log"; then
    soft=$((soft + 1)); echo "SOFTWARE $(basename "$f")"
  elif [ "$va" = "$sw" ] && [ "$sw" != "$empty" ]; then
    ok=$((ok + 1))
  else
    bad=$((bad + 1)); echo "DIFFERS  $(basename "$f")"
  fi
done
rm -rf "$T"
echo "bit-exact $ok, different $bad, not hardware-decoded $soft"

#!/bin/sh
# Decodes every stream in a directory through ffmpeg and the VA driver and
# compares with ffmpeg's software decoder. Streams that ffmpeg does not give
# to the hardware (profiles the driver does not offer) are counted apart.
# Usage: va-vectors.sh RENDER_NODE STREAM_DIR [PATTERN [FORMAT]]   (run from the project directory)
# FORMAT is the pixel format compared in: nv12 by default, p010le for 10-bit streams.
node=$1; dir=$2; pattern=${3:-*}; fmt=${4:-nv12}
export LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$PWD/target/release VDEC_DEVICE=$node
ok=0; bad=0; sw=0; tmp=$(mktemp -d)
for f in "$dir"/$pattern; do
  case $f in *.md5|*.txt|*.yuv) continue;; esac
  [ -f "$f" ] || continue
  ffmpeg -v error -y -i "$f" -noautoscale -fps_mode passthrough -pix_fmt $fmt -f rawvideo "$tmp/sw.yuv" 2>/dev/null
  ffmpeg -v warning -y -hwaccel vaapi -hwaccel_device "$node" -hwaccel_output_format vaapi -i "$f" -noautoscale \
    -vf hwdownload,format=$fmt -fps_mode passthrough -f rawvideo "$tmp/va.yuv" 2>"$tmp/err"
  if grep -q "Failed setup for format vaapi\|No support for codec\|Impossible to convert" "$tmp/err"; then sw=$((sw+1)); continue; fi
  if cmp -s "$tmp/va.yuv" "$tmp/sw.yuv"; then ok=$((ok+1)); else bad=$((bad+1)); echo "DIFFERS $(basename "$f")"; fi
done
rm -rf "$tmp"
echo "bit-exact $ok, differing $bad, not hardware-decoded $sw"

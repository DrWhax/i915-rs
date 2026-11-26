#!/bin/sh
# Runs our decoder over a directory of VP9 streams (.webm or .ivf, such as
# the libvpx test vectors) and compares each with ffmpeg's software decoder,
# frame by frame at each frame's own size. Run on the machine with the GPU.
# Usage: vp9-vectors.sh PATH_TO_decode_BINARY STREAM_DIR
DECODE=$1; DIR=$2
tmp=$(mktemp -d); ok=0; unsupported=0; failed=0
for f in "$DIR"/*.webm "$DIR"/*.ivf; do
  [ -f "$f" ] || continue
  name=$(basename "$f")
  ffmpeg -v error -y -i "$f" -c copy -f ivf "$tmp/in.ivf" 2>/dev/null || { echo "skip $name (not readable)"; continue; }
  # Software decode without rescaling frames to the first one's size.
  ffmpeg -v error -y -i "$tmp/in.ivf" -noautoscale -fps_mode passthrough -pix_fmt nv12 -f rawvideo "$tmp/sw.yuv" 2>/dev/null
  if "$DECODE" "$tmp/in.ivf" "$tmp/hw.yuv" 2>"$tmp/err"; then
    if cmp -s "$tmp/hw.yuv" "$tmp/sw.yuv"; then ok=$((ok+1)); else failed=$((failed+1)); echo "DIFFERS $name"; fi
  elif grep -q unsupported "$tmp/err"; then
    unsupported=$((unsupported+1)); echo "unsupported $name: $(tail -1 "$tmp/err")"
  else
    failed=$((failed+1)); echo "FAILED $name: $(tail -1 "$tmp/err")"
  fi
done
rm -rf "$tmp"
echo "ok $ok, unsupported $unsupported, failed $failed"

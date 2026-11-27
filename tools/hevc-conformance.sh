#!/bin/sh
# Runs our decoder over a directory of HEVC elementary streams (such as the
# conformance suite) and compares each with ffmpeg's software decoder, in
# NV12 for 8-bit streams and P010 for 10-bit ones. Run on the machine with
# the GPU. Usage: hevc-conformance.sh PATH_TO_decode_BINARY STREAM_DIR [PATTERN]
DECODE=$1; DIR=$2; PATTERN=${3:-*}
T=$(mktemp -d); ok=0; unsup=0; fail=0
for f in "$DIR"/$PATTERN; do
  case "$f" in *.md5|*.txt|*.yuv) continue;; esac
  [ -f "$f" ] || continue
  name=$(basename "$f")
  fmt=nv12
  case "$(ffprobe -v error -f hevc -select_streams v:0 -show_entries stream=pix_fmt -of csv=p=0 "$f" 2>/dev/null | head -1)" in *p10*) fmt=p010le;; esac
  ffmpeg -v error -y -f hevc -i "$f" -noautoscale -fps_mode passthrough -pix_fmt $fmt -f rawvideo "$T/sw.yuv" 2>/dev/null || { echo "skip  $name (ffmpeg cannot decode)"; continue; }
  if msg=$(timeout 300 "$DECODE" "$f" "$T/hw.yuv" 2>&1); then
    if cmp -s "$T/sw.yuv" "$T/hw.yuv"; then ok=$((ok+1))
    else fail=$((fail+1)); echo "FAIL  $name: output differs ($(stat -c %s "$T/sw.yuv") vs $(stat -c %s "$T/hw.yuv") bytes)"; fi
  else
    case "$msg" in
      *unsupported*) unsup=$((unsup+1)); echo "unsup $name: ${msg#*unsupported: }";;
      *) fail=$((fail+1)); echo "FAIL  $name: $(echo "$msg" | tail -1)";;
    esac
  fi
done
echo "ok $ok, unsupported $unsup, failed $fail"
rm -rf "$T"

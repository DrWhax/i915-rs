#!/bin/sh
# Runs our decoder over a directory of H.264 conformance streams and compares
# each with ffmpeg's software decoder. Run on the machine with the GPU.
# Usage: conformance.sh PATH_TO_decode_BINARY STREAM_DIR
set -u
DECODE=$1; DIR=$2
T=$(mktemp -d)
ok=0; unsup=0; fail=0
for f in "$DIR"/*; do
  case "$f" in *.md5|*.txt|*.yuv) continue;; esac
  name=$(basename "$f")
  # Elementary stream via the h264 demuxer, whatever the file extension.
  ffmpeg -v error -y -f h264 -i "$f" -fps_mode passthrough -pix_fmt nv12 -f rawvideo "$T/sw.yuv" 2>/dev/null || { echo "skip  $name (ffmpeg cannot decode)"; continue; }
  if msg=$(timeout 120 "$DECODE" "$f" "$T/hw.yuv" 2>&1); then
    if cmp -s "$T/sw.yuv" "$T/hw.yuv"; then ok=$((ok+1)); echo "ok    $name"
    else fail=$((fail+1)); echo "FAIL  $name: output differs ($(stat -c %s "$T/sw.yuv") vs $(stat -c %s "$T/hw.yuv") bytes)"; fi
  else
    case "$msg" in
      *unsupported*) unsup=$((unsup+1)); echo "unsup $name: ${msg#*unsupported: }";;
      *) fail=$((fail+1)); echo "FAIL  $name: $msg";;
    esac
  fi
done
echo "ok $ok, unsupported $unsup, failed $fail"
rm -rf "$T"

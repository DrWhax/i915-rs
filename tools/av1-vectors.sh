#!/bin/sh
# Runs our decoder over a directory of AV1 test vectors (.ivf/.obu/.mkv) and
# compares each with dav1d. Run on the machine with the GPU.
# Usage: av1-vectors.sh PATH_TO_decode_BINARY DIR
set -u
DECODE=$1; DIR=$2
T=$(mktemp -d)
ok=0; unsup=0; fail=0
for f in "$DIR"/*.ivf "$DIR"/*.obu; do
  [ -f "$f" ] || continue
  name=$(basename "$f")
  # dav1d's own tool writes every frame at its native size (ffmpeg would
  # rescale frames of a stream that changes size); its output is planar.
  dav1d -q --alllayers 0 -i "$f" -o "$T/sw.yuv" 2>/dev/null || { echo "skip  $name (dav1d cannot decode)"; continue; }
  if msg=$(timeout 120 "$DECODE" --i420 "$f" "$T/hw.yuv" 2>&1); then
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

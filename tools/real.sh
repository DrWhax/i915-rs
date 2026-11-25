#!/bin/sh
# Decodes real-world files (any container ffmpeg reads) with the sandboxed
# vdec binary and compares with ffmpeg's software decoders, by hash.
# ffmpeg only demuxes here: vdec gets the elementary stream on stdin.
# Usage: real.sh PATH_TO_vdec FILE...
set -u
VDEC=$1; shift
ok=0; fail=0
for f in "$@"; do
  name=$(basename "$f")
  codec=$(ffprobe -v error -select_streams v:0 -show_entries stream=codec_name -of csv=p=0 "$f" | head -1)
  pix=$(ffprobe -v error -select_streams v:0 -show_entries stream=pix_fmt -of csv=p=0 "$f" | head -1)
  case "$pix" in *10le*|*10be*) out=p010le;; *) out=nv12;; esac
  case "$codec" in
    h264) demux="-c:v copy -bsf:v h264_mp4toannexb -f h264"; sw="";;
    av1)  demux="-c:v copy -f ivf"; sw="-c:v libdav1d";;
    *) echo "skip  $name ($codec)"; continue;;
  esac
  ref=$(ffmpeg -v error $sw -i "$f" -map 0:v:0 -fps_mode passthrough -pix_fmt $out -f rawvideo - 2>/dev/null | sha256sum | cut -c1-16)
  err=$(mktemp)
  es=$(mktemp)
  ffmpeg -v error -y -i "$f" -map 0:v:0 $demux "$es" 2>/dev/null
  # Some containers already hold Annex B data, which the bitstream filter rejects.
  [ -s "$es" ] || ffmpeg -v error -y -i "$f" -map 0:v:0 -c:v copy -f h264 "$es" 2>/dev/null
  got=$("$VDEC" < "$es" 2>"$err" | sha256sum | cut -c1-16); rm -f "$es"
  msg=$(tail -1 "$err"); rm -f "$err"
  if [ "$ref" = "$got" ]; then ok=$((ok+1)); echo "ok    $name ($codec $pix, $msg)"
  else fail=$((fail+1)); echo "FAIL  $name ($codec $pix): $msg"; fi
done
echo "ok $ok, failed $fail"

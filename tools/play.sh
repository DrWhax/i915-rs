#!/bin/sh
# Plays a video file with our decoder: ffmpeg only demuxes, the sandboxed
# vdec decodes on the GPU, and ffplay shows the raw frames it is handed.
# Usage: play.sh FILE [PATH_TO_vdec]
set -eu
f=$1; VDEC=${2:-$(dirname "$0")/../target/release/vdec}
codec=$(ffprobe -v error -select_streams v:0 -show_entries stream=codec_name -of csv=p=0 "$f" | head -1)
fps=$(ffprobe -v error -select_streams v:0 -show_entries stream=avg_frame_rate -of csv=p=0 "$f" | head -1)
case "$fps" in ""|0/0|*/0) fps=30;; esac
case "$codec" in
  h264) demux="-c:v copy -bsf:v h264_mp4toannexb -f h264";;
  av1)  demux="-c:v copy -f ivf";;
  *) echo "unsupported codec: $codec" >&2; exit 1;;
esac
ffmpeg -v error -i "$f" -map 0:v:0 $demux - | "$VDEC" --y4m --fps "$fps" | ffplay -v error -autoexit -window_title "i915-vdec: $(basename "$f")" -

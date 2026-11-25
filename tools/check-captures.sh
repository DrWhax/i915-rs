#!/bin/sh
# Runs the capture comparison (batches vs iHD, frames vs ffmpeg) for every
# capture directory given, or for all of captures/. Run on the GPU machine.
cd "$(dirname "$0")/.." || exit 1
[ $# -gt 0 ] || set -- $(ls captures)
for n in "$@"; do
  r=$(CLIP=$n cargo test --release --test h264_clips -- --ignored env_clip 2>&1 | grep -E "picture [0-9]+|differs|test result: ok|Err\(|count" | grep -v "^thread" | head -2 | cut -c1-420)
  echo "$n: $r"
done

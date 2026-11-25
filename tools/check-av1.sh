#!/bin/sh
# Runs the AV1 capture comparison (batches vs iHD, frames vs dav1d) for the
# capture directories given. Run on the GPU machine.
cd "$(dirname "$0")/.." || exit 1
for n in "$@"; do
  r=$(CLIP=$n cargo test --release --test av1_clips -- --ignored env_clip 2>&1 | grep -E "frame [0-9]+|differs|test result: ok|Err\(|count|^ours|^iHD |output size" | grep -v "^thread" | head -3 | cut -c1-700)
  echo "$n: $r"
done

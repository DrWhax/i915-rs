#!/bin/sh
# Compares decode speed between configurations fairly on a noisy machine:
# runs them in turn, several rounds, and reports each one's median.
# Usage: bench.sh CLIP FRAMES ROUNDS NAME=COMMAND...
#   e.g. bench.sh p1080.h264 900 5 "vfio=env VDEC_DEVICE=/sys/... ./vdec" "i915=./vdec"
set -eu
clip=$1; frames=$2; rounds=$3; shift 3
T=$(mktemp -d)
for r in $(seq "$rounds"); do
  for spec in "$@"; do
    name=${spec%%=*}; cmd=${spec#*=}
    s=$(date +%s.%N); sh -c "$cmd" < "$clip" > /dev/null 2>&1; e=$(date +%s.%N)
    echo "scale=2; $frames / ($e - $s)" | bc >> "$T/$name"
  done
done
for spec in "$@"; do
  name=${spec%%=*}
  sorted=$(sort -n "$T/$name" | tr '\n' ' ')
  median=$(sort -n "$T/$name" | sed -n "$(( (rounds + 1) / 2 ))p")
  echo "$name: median $median fps  (runs: $sorted)"
done
rm -rf "$T"

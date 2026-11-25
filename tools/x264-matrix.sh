#!/bin/sh
# Encodes a test pattern with many x264 settings and checks that our decoder
# matches ffmpeg's software decoder bit for bit. Run on the machine with the GPU.
# Usage: x264-matrix.sh PATH_TO_decode_BINARY
set -u
DECODE=$1
T=$(mktemp -d)
pass=0; fail=0
run() { # name size frames x264-args...
  name=$1; size=$2; frames=$3; shift 3
  ffmpeg -v error -y -f lavfi -i "testsrc2=size=$size:rate=30" -frames:v "$frames" -c:v libx264 -pix_fmt yuv420p "$@" "$T/c.h264" || { echo "ENCODE-FAIL $name"; return; }
  ffmpeg -v error -y -i "$T/c.h264" -pix_fmt nv12 -f rawvideo "$T/sw.yuv"
  if msg=$("$DECODE" "$T/c.h264" "$T/hw.yuv" 2>&1) && cmp -s "$T/sw.yuv" "$T/hw.yuv"; then
    pass=$((pass+1)); echo "ok    $name"
  else
    fail=$((fail+1)); echo "FAIL  $name: $msg"
  fi
}
run defaults-720p      1280x720  60
run 1080p-cropped      1920x1080 20
run odd-size           322x242   20
run tiny               16x16     10
run baseline           640x360   30 -profile:v baseline
run main-cabac         640x360   30 -profile:v main
run refs16             320x240   40 -x264-params ref=16:bframes=0
run bpyramid           640x360   40 -x264-params bframes=5:b-pyramid=normal:ref=4
run bpyramid-strict    640x360   40 -x264-params bframes=3:b-pyramid=strict
run bframes16          320x240   60 -x264-params bframes=16:b-adapt=0
run weightp1           640x360   30 -x264-params weightp=1
run no-weightb         640x360   30 -x264-params weightb=0
run direct-temporal    640x360   30 -x264-params direct=temporal:bframes=3
run direct-spatial     640x360   30 -x264-params direct=spatial:bframes=3
run no-8x8dct          640x360   30 -x264-params 8x8dct=0
run no-deblock         640x360   30 -x264-params no-deblock=1
run deblock-offsets    640x360   30 -x264-params deblock=-3,3
run cqm-jvt            640x360   30 -x264-params cqm=jvt
run slices4            640x360   30 -x264-params slices=4
run slice-max-size     640x360   30 -x264-params slice-max-size=600
run intra-refresh      640x360   60 -x264-params intra-refresh=1:keyint=30
run keyint5            320x240   40 -g 5
run open-gop           640x360   60 -x264-params open-gop=1:keyint=12:bframes=3
run constrained-intra  640x360   30 -x264-params constrained-intra=1
run qp0-lossy-high     320x240   10 -qp 1
run qp51               320x240   20 -qp 51
run cavlc-b            640x360   30 -x264-params cabac=0:bframes=3
run long-300           320x240   300
run poc-type2          320x240   30 -bf 0
echo "passed $pass, failed $fail"
rm -rf "$T"

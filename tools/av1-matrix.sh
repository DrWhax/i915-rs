#!/bin/sh
# Encodes a test pattern with many AV1 encoder settings and checks that our
# decoder matches dav1d bit for bit. Run on the machine with the GPU.
# Usage: av1-matrix.sh PATH_TO_decode_BINARY
set -u
DECODE=$1
T=$(mktemp -d)
pass=0; fail=0; unsup=0
SRC=yuv420p; OUT=nv12   # pixel formats: encoder input, reference output
check() { # name
  ffmpeg -v error -y -c:v libdav1d -i "$T/c.ivf" -fps_mode passthrough -pix_fmt $OUT -f rawvideo "$T/sw.yuv" || { echo "SWFAIL $1"; return; }
  if msg=$("$DECODE" "$T/c.ivf" "$T/hw.yuv" 2>&1); then
    if cmp -s "$T/sw.yuv" "$T/hw.yuv"; then pass=$((pass+1)); echo "ok    $1"
    else fail=$((fail+1)); echo "FAIL  $1: output differs ($(stat -c %s "$T/sw.yuv") vs $(stat -c %s "$T/hw.yuv") bytes)"; fi
  else
    case "$msg" in
      *unsupported*) unsup=$((unsup+1)); echo "unsup $1: ${msg#*unsupported: }";;
      *) fail=$((fail+1)); echo "FAIL  $1: $msg";;
    esac
  fi
}
aom() { # name size frames [ffmpeg args...]
  name=$1; size=$2; frames=$3; shift 3
  ffmpeg -v error -y -f lavfi -i "testsrc2=size=$size:rate=30" -frames:v "$frames" -c:v libaom-av1 -cpu-used 6 -pix_fmt $SRC "$@" "$T/c.ivf" 2>/dev/null || { echo "ENCODE-FAIL $name"; return; }
  check "$name"
}
svt() {
  name=$1; size=$2; frames=$3; shift 3
  ffmpeg -v error -y -f lavfi -i "testsrc2=size=$size:rate=30" -frames:v "$frames" -c:v libsvtav1 -pix_fmt $SRC "$@" "$T/c.ivf" >/dev/null 2>&1 || { echo "ENCODE-FAIL $name"; return; }
  check "$name"
}
svt svt-720p            1280x720 30 -preset 8
svt svt-1080p           1920x1080 10 -preset 10
svt svt-odd-size        322x242  12 -preset 8
svt svt-preset4         640x360  20 -preset 4
svt svt-crf10           640x360  12 -preset 8 -crf 10
svt svt-crf60           640x360  12 -preset 8 -crf 60
svt svt-tiles           1280x720 8  -preset 8 -svtav1-params tile-columns=2:tile-rows=2
svt svt-keyint5         320x240  30 -preset 8 -g 5
svt svt-lowdelay        640x360  20 -preset 8 -svtav1-params pred-struct=1
svt svt-scc             640x360  10 -preset 8 -svtav1-params scm=1
svt svt-long            320x240  150 -preset 10
aom aom-defaults        640x360  20
aom aom-1080p           1920x1080 6
aom aom-tiny            64x64    10
aom aom-odd             200x130  10
aom aom-sb128           1280x720 8  -aom-params sb-size=128
aom aom-sb64            1280x720 8  -aom-params sb-size=64
aom aom-tiles           1280x720 8  -tile-columns 2 -tile-rows 1
aom aom-no-cdef         640x360  12 -aom-params enable-cdef=0
aom aom-no-restoration  640x360  12 -aom-params enable-restoration=0
aom aom-restoration     640x360  12 -cpu-used 3 -aom-params enable-restoration=1
aom aom-lossless        320x240  6  -aom-params lossless=1
aom aom-qp0             320x240  8  -crf 1
aom aom-qp63            320x240  12 -crf 63
aom aom-aq1             640x360  12 -aq-mode 1
aom aom-aq2             640x360  12 -aq-mode 2
aom aom-aq3             640x360  12 -aq-mode 3
aom aom-deltaq          640x360  12 -aom-params deltaq-mode=1
aom aom-deltalf         640x360  12 -aom-params deltaq-mode=1:delta-lf-mode=1
aom aom-qm              640x360  12 -aom-params enable-qm=1
aom aom-screen          640x360  10 -aom-params tune-content=screen
aom aom-intrabc         640x360  4  -aom-params tune-content=screen:enable-intrabc=1 -g 1
aom aom-palette         640x360  8  -aom-params tune-content=screen:enable-palette=1
aom aom-global-motion   640x360  12 -cpu-used 2 -aom-params enable-global-motion=1
aom aom-no-order-hint   640x360  12 -aom-params enable-order-hint=0
aom aom-no-ref-mvs      640x360  12 -aom-params enable-ref-frame-mvs=0
aom aom-reduced-tx      640x360  12 -aom-params reduced-tx-type-set=1
aom aom-allintra        320x240  8  -g 1
aom aom-lag0            640x360  16 -lag-in-frames 0
aom aom-realtime        640x360  16 -usage realtime -cpu-used 8
aom aom-long            320x240  90
SRC=yuv420p10le; OUT=p010le
svt svt-10bit           640x360  20 -preset 8
svt svt-10bit-tiles     1280x720 6  -preset 8 -svtav1-params tile-columns=1:tile-rows=1
aom aom-10bit           640x360  12
aom aom-10bit-sb128     1280x720 6  -aom-params sb-size=128
aom aom-10bit-restore   640x360  10 -cpu-used 3 -aom-params enable-restoration=1
aom aom-10bit-lossless  320x240  4  -aom-params lossless=1
aom aom-10bit-screen    640x360  6  -aom-params tune-content=screen
aom aom-10bit-odd       322x242  8
echo "passed $pass, unsupported $unsup, failed $fail"
rm -rf "$T"

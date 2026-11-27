#!/bin/sh
# Encodes a raw NV12 clip with our encoder, decodes the result with ffmpeg
# and reports size and PSNR against the input; with a reference stream
# (from ffmpeg's h264_vaapi on iHD, same settings) reports that one too.
# Usage: enc-check.sh WIDTH HEIGHT QP INPUT.nv12 [KEYINT [REFERENCE.h264]]
w=$1; h=$2; qp=$3; in=$4; keyint=${5:-30}; ref=$6
tmp=$(mktemp -d)
psnr() { ffmpeg -hide_banner -f rawvideo -pix_fmt nv12 -s ${w}x$h -i "$1" -f rawvideo -pix_fmt nv12 -s ${w}x$h -i "$in" -lavfi psnr -f null - 2>&1 | grep -o "average:[0-9.a-z]*"; }
target/release/examples/encode $w $h $qp "$in" $tmp/out.h264 $keyint 2>&1 | tail -1
ffmpeg -v error -y -i $tmp/out.h264 -pix_fmt nv12 -f rawvideo $tmp/out.yuv 2>&1 | head -3
echo "ours: $(stat -c %s $tmp/out.h264) bytes, $(( $(stat -c %s $tmp/out.yuv) / (w * h * 3 / 2) )) frames decoded, PSNR $(psnr $tmp/out.yuv)"
if [ -n "$ref" ]; then
  ffmpeg -v error -y -i "$ref" -pix_fmt nv12 -f rawvideo $tmp/ref.yuv
  echo "reference: $(stat -c %s "$ref") bytes, PSNR $(psnr $tmp/ref.yuv)"
fi
rm -rf $tmp

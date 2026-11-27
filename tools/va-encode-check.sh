#!/bin/sh
# Encodes a clip with ffmpeg's h264_vaapi through the VA driver at a few
# quantisers, decodes the result in software and reports size and PSNR
# against the source. Usage: va-encode-check.sh RENDER_NODE CLIP [FRAMES]
node=$1; clip=$2; frames=${3:-60}
export LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$PWD/target/release VDEC_DEVICE=$node
tmp=$(mktemp -d)
for qp in 20 28 36; do
  ffmpeg -v error -y -i "$clip" -frames:v $frames -vaapi_device "$node" -vf format=nv12,hwupload -c:v h264_vaapi -rc_mode CQP -qp $qp -g 30 -bf 0 $tmp/out.h264 || { echo "qp $qp: encode failed"; continue; }
  psnr=$(ffmpeg -hide_banner -i $tmp/out.h264 -i "$clip" -frames:v $frames -lavfi "[0:v][1:v]psnr" -f null - 2>&1 | grep -o "average:[0-9.a-z]*")
  echo "qp $qp: $(stat -c %s $tmp/out.h264) bytes, PSNR $psnr"
done
rm -rf $tmp

#!/bin/sh
# Encodes a clip with ffmpeg's h264_vaapi and hevc_vaapi through the VA
# driver at a few quantisers, decodes the result in software and reports size and PSNR
# against the source. Usage: va-encode-check.sh RENDER_NODE CLIP [FRAMES]
node=$1; clip=$2; frames=${3:-60}
export LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$PWD/target/release VDEC_DEVICE=$node
tmp=$(mktemp -d)
for codec in h264_vaapi hevc_vaapi; do
  # (An elementary stream: a container's time stamps would shift the
  # comparison by a frame.)
  out=$tmp/out.${codec%%_*}
  [ $codec = hevc_vaapi ] && out=$tmp/out.h265
  for qp in 20 28 36; do
    ffmpeg -v error -y -i "$clip" -frames:v $frames -vaapi_device "$node" -vf format=nv12,hwupload -c:v $codec -rc_mode CQP -qp $qp -g 30 -bf 0 $out || { echo "$codec qp $qp: encode failed"; continue; }
    psnr=$(ffmpeg -hide_banner -i $out -i "$clip" -frames:v $frames -lavfi "[0:v][1:v]psnr" -f null - 2>&1 | grep -o "average:[0-9.a-z]*")
    echo "$codec qp $qp: $(stat -c %s $out) bytes, PSNR $psnr"
  done
done
rm -rf $tmp

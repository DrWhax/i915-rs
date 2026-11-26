#!/bin/sh
# Benchmarks whatever kernel driver has the GPU, for comparing the Rust
# driver with i915: decode speed (this project's decoder and ffmpeg through
# the Rust VA driver), OpenGL (glmark2 under a headless Weston), the video
# player's CPU use, and how much the GPU sleeps.
# Usage: compare.sh PCI_ADDRESS CLIPS_DIR    (run from the project directory)
dev=$1; clips=$2
sys=/sys/bus/pci/devices/$dev
node=/dev/dri/$(basename "$(ls -d "$sys"/drm/renderD* | head -1)")
driver=$(basename "$(readlink "$sys/driver")")
export XDG_RUNTIME_DIR=/run/user/$(id -u)
echo "driver: $driver ($node)"
for c in p1080.h264:900 p2160.h264:300 p1080.ivf:900 p2160.ivf:300; do
  f=${c%%:*}; n=${c##*:}
  echo "decode $f: $(./tools/bench.sh "$clips/$f" "$n" 3 "x=target/release/vdec --device $node" | sed 's/x: median //; s/  (runs.*//')"
done
for f in p1080.mp4 p1080av1.mkv; do
  fps=$(LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$PWD/target/release VDEC_DEVICE=$node \
    ffmpeg -nostdin -hwaccel vaapi -hwaccel_device "$node" -hwaccel_output_format vaapi -i "$clips/$f" -f null - 2>&1 | tr '\r' '\n' | grep -o "fps=[ 0-9.]*" | tail -1)
  echo "ffmpeg through VA, $f: $fps"
done
pkill -x weston; sleep 1
(weston --backend=headless --renderer=gl --socket=wl-cmp --width=1280 --height=720 > /dev/null 2>&1 &)
sleep 4
# One short run to warm up (shader caches, frequency), then three full runs.
WAYLAND_DISPLAY=wl-cmp glmark2-es2-wayland -s 800x600 -b terrain:duration=3 -b build:duration=2 > /dev/null 2>&1
for run in 1 2 3; do
  WAYLAND_DISPLAY=wl-cmp glmark2-es2-wayland -s 800x600 -b :duration=3 > /tmp/glmark.cmp.$run 2>&1
done
echo "glmark2 scores: $(grep -h Score /tmp/glmark.cmp.? | sed 's/.*Score: //' | tr -d ' ' | sort -n | tr '\n' ' ') (median $(grep -h Score /tmp/glmark.cmp.? | sed 's/.*Score: //' | tr -d ' ' | sort -n | sed -n 2p))"
for s in "build] use-vbo=true" "texture] texture-filter=mipmap" "shading] shading=phong" "desktop] effect=shadow" "jellyfish" "terrain" "refract" "shadow]"; do
  echo "  [$s: $(grep -hF "[$s" /tmp/glmark.cmp.? | sed 's/.*FPS: //; s/ FrameTime.*//' | sort -n | sed -n 2p) fps (median of 3)"
done
for f in p1080.mp4 p1080av1.mkv; do
  (env WAYLAND_DISPLAY=wl-cmp LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$PWD/target/release VDEC_DEVICE=$node \
    timeout 16 "$HOME/players/fastiplayer/target/release/fastiplayer" "$clips/$f" > /dev/null 2>&1 &)
  sleep 6
  p=$(pgrep -x fastiplayer)
  cpu=$(top -b -d 6 -n 2 -p "$p" -p "$(pgrep -x weston)" | awk -v p="$p" '$1==p {c=$9} $12=="weston" {w=$9} END {print "player " c "%, compositor " w "%"}')
  echo "playing $f (1080p30): $cpu"
  sleep 6
done
pkill -x weston; sleep 2
if [ -e "$sys"/drm/card*/power/rc6_residency_ms ]; then
  r=$(ls "$sys"/drm/card*/power/rc6_residency_ms); a=$(cat $r); sleep 5; b=$(cat $r); echo "idle: C6 $(( (b - a) / 50 ))%"
else
  echo "idle: $(python3 tools/c6.py "$node" 5)"
fi

#!/bin/sh
# Finer measurements for comparing kernel drivers: 4K decode over seven runs,
# and the CPU time the video player and the driver's interrupt thread use
# over ten seconds of 1080p30 playback.
# Usage: precise.sh PCI_ADDRESS CLIPS_DIR    (run from the project directory)
dev=$1; clips=$2
sys=/sys/bus/pci/devices/$dev
node=/dev/dri/$(basename "$(ls -d "$sys"/drm/renderD* | head -1)")
echo "driver: $(basename "$(readlink "$sys/driver")") ($node)"
for c in p2160.h264:300 p2160.ivf:300 p1080.h264:900; do
  f=${c%%:*}; n=${c##*:}
  echo "decode $f: $(./tools/bench.sh "$clips/$f" "$n" 7 "x=target/release/vdec --device $node" | sed 's/x: median //')"
done
export XDG_RUNTIME_DIR=/run/user/$(id -u)
pkill -x weston; sleep 1
(weston --backend=headless --renderer=gl --socket=wl-prec --width=1280 --height=720 > /dev/null 2>&1 &)
sleep 4
ticks() { awk '{print $14 + $15}' "/proc/$1/stat" 2>/dev/null || echo 0; }
for f in p1080.mp4 p1080av1.mkv; do
  (env WAYLAND_DISPLAY=wl-prec LIBVA_DRIVER_NAME=i915_vdec LIBVA_DRIVERS_PATH=$PWD/target/release VDEC_DEVICE=$node \
    timeout 20 "$HOME/players/fastiplayer/target/release/fastiplayer" "$clips/$f" > /dev/null 2>&1 &)
  sleep 6
  p=$(pgrep -x fastiplayer); w=$(pgrep -x weston); i=$(pgrep -f "irq/.*i915_vdec" | head -1)
  a=$(ticks "$p"); b=$(ticks "$w"); c=$(ticks "${i:-0}")
  sleep 10
  a2=$(ticks "$p"); b2=$(ticks "$w"); c2=$(ticks "${i:-0}")
  # Ticks are hundredths of a second: over ten seconds they are tenths of a percent.
  echo "playing $f: player $(( a2 - a )) ms/s of CPU, compositor $(( b2 - b )) ms/s, driver thread $(( c2 - c )) ms/s"
  sleep 5
done
pkill -x weston

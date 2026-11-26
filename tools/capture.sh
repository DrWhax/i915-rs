#!/bin/sh
# Captures what iHD submits while ffmpeg decodes CLIP and stores the trimmed
# result (batches, buffer lists, clip, software decode) in OUTDIR, in the
# layout the capture tests read. Run on the machine with the GPU.
# Usage: capture.sh CLIP OUTDIR
# H.264 elementary streams (any extension) are the default; .ivf/.obu/.mkv/.mp4
# files are probed by ffmpeg, so AV1 and VP9 work too.
set -eu
clip=$1; out=$2; name=$(basename "$out")
here=$(cd "$(dirname "$0")" && pwd)
[ -f "$here/ihd-dump/ihd-dump.so" ] || gcc -O1 -Wall -shared -fPIC $(pkg-config --cflags libdrm) -o "$here/ihd-dump/ihd-dump.so" "$here/ihd-dump/dump.c" -ldl
case "$clip" in
  *.ivf|*.obu|*.mkv|*.mp4|*.webm)
    fmt=""; ext=${clip##*.}; swdec=""
    # AV1 by dav1d; other codecs (VP9, HEVC) by ffmpeg's own decoders.
    [ "$(ffprobe -v error -select_streams v:0 -show_entries stream=codec_name -of csv=p=0 "$clip")" = av1 ] && swdec="-c:v libdav1d";;
  *) fmt="-f h264"; ext=h264; swdec="";;
esac
raw=$(mktemp -d); mkdir -p "$out"
cp "$clip" "$out/$name.$ext"
ffmpeg -v error -y $swdec $fmt -i "$clip" -fps_mode passthrough -pix_fmt nv12 -f rawvideo "$out/$name.sw.yuv"
IHD_DUMP_DIR=$raw LD_PRELOAD=$here/ihd-dump/ihd-dump.so ffmpeg -v error -y -hwaccel vaapi -hwaccel_device /dev/dri/renderD128 \
  -hwaccel_output_format vaapi $fmt -i "$clip" -vf hwdownload,format=nv12 -fps_mode passthrough -f rawvideo "$raw/hw.yuv"
cmp "$out/$name.sw.yuv" "$raw/hw.yuv" || echo "note: iHD itself differs from software decode"
for t in "$raw"/0*.txt; do
  b=$(basename "$t" .txt); last=$(($(grep -c '^obj' "$t") - 1))
  cp "$t" "$out/"; head -c 16384 "$raw/$b.pre.$last" > "$out/$b.batch"
  # A second-level batch, if the first-level one jumps to it (AV1).
  python3 - "$raw" "$b" "$last" "$out" <<'PY'
import struct, sys, os
raw, b, last, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
objs = {}
for l in open(os.path.join(raw, b + '.txt')):
    if l.startswith('obj'):
        f = dict(x.split('=') for x in l.split()[2:]); objs[int(f['addr'], 16)] = int(l.split()[1])
d = open(os.path.join(raw, '%s.pre.%d' % (b, last)), 'rb').read()
w = struct.unpack('<%dI' % (len(d) // 4), d)
i = 0
while i < len(w):
    x = w[i]; t = x >> 29
    n = (1 if ((x >> 23) & 0x3f) < 0x10 else (x & 0x3f) + 2) if t == 0 else (1 if (x >> 24) == 0x68 else (x & 0xfff) + 2)
    if t == 0 and (x >> 23) & 0x3f == 0x31:
        addr = w[i + 1] | (w[i + 2] << 32)
        if addr in objs:
            data = open(os.path.join(raw, '%s.pre.%d' % (b, objs[addr])), 'rb').read()
            open(os.path.join(out, b + '.batch2'), 'wb').write(data[:8192])
    if x == 0x05000000: break
    i += n
PY
done
rm -rf "$raw"

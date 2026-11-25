#!/usr/bin/env python3
"""Pulls the default CDF table iHD handed to the hardware out of a full
ihd-dump capture directory. Usage: extract-cdf.py CAPTURE_DIR OUT_FILE"""
import struct, sys, glob, os
d, out = sys.argv[1], sys.argv[2]
meta = [l.split() for l in open(os.path.join(d, '0001.txt')) if l.startswith('obj')]
objs = {int(dict(x.split('=') for x in l[2:])['addr'], 16): int(l[1]) for l in meta}
batch = int(meta[-1][1])  # the first-level batch holds the dummy frame's commands
src = None
for idx in objs.values():
    if idx == batch:
        continue
    b = open(os.path.join(d, '0001.pre.%d' % idx), 'rb').read()
    w = struct.unpack('<%dI' % (len(b) // 4), b)
    for i, x in enumerate(w):
        if x == 0x718200ba:
            src = objs[w[i + 27] | (w[i + 28] << 32)]
data = open(os.path.join(d, '0001.pre.%d' % src), 'rb').read()
open(out, 'wb').write(data)
print(out, len(data), sum(1 for x in data if x))

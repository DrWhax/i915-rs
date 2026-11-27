#!/usr/bin/env python3
"""Feeds damaged HEVC streams to the decoder: it must end (with frames or an
error) and never panic or hang. Usage: hevc-fuzz.py DECODE_BINARY ROUNDS STREAM..."""
import os, random, subprocess, sys, tempfile
decode, rounds, streams = sys.argv[1], int(sys.argv[2]), sys.argv[3:]
rng = random.Random(1)
bad = 0
with tempfile.TemporaryDirectory() as tmp:
    path = os.path.join(tmp, "in.h265")
    for i in range(rounds):
        data = bytearray(open(rng.choice(streams), "rb").read()[:400000])
        for _ in range(rng.choice([1, 1, 2, 5, 20])):
            at = rng.randrange(len(data))
            kind = rng.randrange(4)
            if kind == 0: data[at] ^= 1 << rng.randrange(8)
            elif kind == 1: data[at] = rng.randrange(256)
            elif kind == 2: del data[at:at + rng.randrange(1, 64)]
            else: data[at:at] = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 16)))
        open(path, "wb").write(data)
        try:
            r = subprocess.run([decode, path, os.path.join(tmp, "out.yuv")], capture_output=True, timeout=120)
            if r.returncode < 0 or b"panicked" in r.stderr:
                bad += 1; print("round %d: %s" % (i, r.stderr.decode(errors="replace").strip().split("\n")[-1][:200])); open("/tmp/hevc-fuzz-%d.h265" % i, "wb").write(data)
        except subprocess.TimeoutExpired:
            bad += 1; print("round %d: hung" % i); open("/tmp/hevc-fuzz-%d.h265" % i, "wb").write(data)
print("%d rounds, %d bad" % (rounds, bad))

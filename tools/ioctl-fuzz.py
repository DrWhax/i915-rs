#!/usr/bin/env python3
# Hammers the kernel driver's ioctls with valid, odd and random requests from
# several threads and file descriptors. Usage: ioctl-fuzz.py NODE SECONDS [SEED]
# The driver must survive: afterwards the test suite has to pass and the
# kernel log has to be clean.
import ctypes, fcntl, mmap, os, random, struct, sys, threading, time

node, seconds = sys.argv[1], float(sys.argv[2])
seed = int(sys.argv[3]) if len(sys.argv) > 3 else 1
BASE = 0x40
stop = time.time() + seconds
counts = {}

def ioctl(fd, direction, nr, payload, base=BASE):
    buf = bytearray(payload)
    request = (direction << 30) | (len(buf) << 16) | (0x64 << 8) | (base + nr)
    try:
        fcntl.ioctl(fd, request, buf)
        counts[nr, 0] = counts.get((nr, 0), 0) + 1
        return buf
    except OSError as e:
        counts[nr, e.errno] = counts.get((nr, e.errno), 0) + 1
        return None

def worker(index):
    rng = random.Random(seed * 1000 + index)
    fds = [os.open(node, os.O_RDWR) for _ in range(2)]
    handles = {fd: [] for fd in fds}
    contexts = {fd: [0] for fd in fds}
    syncs = {fd: [] for fd in fds}
    keep = []   # ctypes buffers that must outlive the calls
    def addr():
        return rng.choice([0x100000000, 0x100001000, 0x200000000, 0xfffffffff000, 0xffff800000000000, 0x7ffffffff000,
                           rng.randrange(1 << 36) << 12, rng.getrandbits(64), 0, 0x1000]) & ~(0 if rng.random() < 0.05 else 0xfff)
    while time.time() < stop:
        fd = rng.choice(fds)
        op = rng.randrange(24)
        if op == 0:      # create
            size = rng.choice([4096, 8192, 65536, 1 << 20, 0, 1, 4097, 1 << 26, 1 << 40, (1 << 64) - 1])
            r = ioctl(fd, 3, 0x1b, struct.pack("QII", size, 0, 0))
            if r: handles[fd].append(struct.unpack("QII", r)[1])
        elif op == 1 and handles[fd]:    # close, sometimes twice
            h = handles[fd].pop(rng.randrange(len(handles[fd])))
            for _ in range(rng.choice([1, 1, 2])):
                ioctl(fd, 1, 0x09, struct.pack("II", h, 0), base=0)
        elif op in (2, 3, 4, 5, 6) and handles[fd]:   # exec
            n = rng.randrange(1, 6)
            hs = [rng.choice(handles[fd] + [rng.getrandbits(32)] * (rng.random() < 0.02)) for _ in range(n)]
            objs = (ctypes.c_char * (56 * n))()
            base_addr = addr()
            for i, h in enumerate(hs):
                a = base_addr + i * (1 << 21) if rng.random() < 0.8 else addr()
                flags = (1 << 4 if rng.random() < 0.97 else 0) | (1 << 3) | (4 if rng.random() < 0.5 else 0) | (rng.getrandbits(8) << 8 if rng.random() < 0.05 else 0)
                struct.pack_into("IIQQQQQQ", objs, 56 * i, h, 1 if rng.random() < 0.01 else 0, 0, 0, a & (1 << 64) - 1, flags, 0, 0)
            # the batch is the last object: make it end at once, usually
            r = ioctl(fd, 3, 0x24, struct.pack("IIQQQ", hs[-1], 0, 0, 0, 0))
            if r:
                off = struct.unpack("IIQQQ", r)[2]
                try:
                    m = mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=off)
                    kind = rng.random()
                    if kind < 0.9: m[0:8] = struct.pack("<II", 0x0a << 23, 0)
                    elif kind < 0.995: m[0:64] = bytes(rng.getrandbits(8) for _ in range(56)) + struct.pack("<II", 0x0a << 23, 0)
                    else: m[0:16] = struct.pack("<IIII", 0x31 << 23 | 1 << 8 | 1, 0, 1, 0)   # jump elsewhere: may hang
                    m.close()
                except (OSError, ValueError):
                    pass
            fences, nf = 0, 0
            if syncs[fd] and rng.random() < 0.5:
                nf = rng.randrange(1, 4)
                fb = (ctypes.c_char * (8 * nf))()
                for i in range(nf): struct.pack_into("II", fb, 8 * i, rng.choice(syncs[fd]), rng.randrange(4))
                keep.append(fb); fences = ctypes.addressof(fb)
            keep.append(objs)
            flags = rng.choice([1, 2, 4, 0, 3, 63]) | (1 << 19 if nf else 0) | (1 << 18 if rng.random() < 0.3 else 0) | (rng.getrandbits(20) << 11 if rng.random() < 0.03 else 0)
            start = rng.choice([0, 0, 0, 8, 64, 4096, 4, 1 << 31])
            length = rng.choice([8, 16, 0, 64, 4096, 1 << 31, 12])
            ioctl(fd, rng.choice([1, 3]), 0x29, struct.pack("QIIIIIIQQQQ", ctypes.addressof(objs), n if rng.random() < 0.98 else rng.getrandbits(20), start, length, 0, 0, nf, fences, flags, rng.choice(contexts[fd] + [99999]), 0))
            if len(keep) > 64: del keep[:32]
        elif op == 7:    # context create (plain, or with an engine map)
            if rng.random() < 0.5:
                r = ioctl(fd, 3, 0x2d, struct.pack("IIQ", 0, 0, 0))
            else:
                k = rng.randrange(1, 5)
                eng = (ctypes.c_char * (8 + 4 * k))()
                for i in range(k): struct.pack_into("HH", eng, 8 + 4 * i, rng.choice([0, 2, 3, 1, 7]), rng.choice([0, 0, 0, 1]))
                ext = (ctypes.c_char * 56)()
                struct.pack_into("QIIIIIIIIQQ", ext, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8 + 4 * k if rng.random() < 0.9 else rng.getrandbits(16), 10, ctypes.addressof(eng))
                keep += [eng, ext]
                r = ioctl(fd, 3, 0x2d, struct.pack("IIQ", 0, 1, ctypes.addressof(ext)))
            if r: contexts[fd].append(struct.unpack("IIQ", r)[0])
        elif op == 8 and len(contexts[fd]) > 1:
            ioctl(fd, 1, 0x2e, struct.pack("II", contexts[fd].pop(rng.randrange(1, len(contexts[fd]))), 0))
        elif op == 9:
            ioctl(fd, 3, rng.choice([0x34, 0x35]), struct.pack("IIQQ", rng.choice(contexts[fd]), rng.choice([0, 12, 4, 1 << 20]), rng.randrange(16), rng.getrandbits(rng.choice([1, 12, 64]))))
        elif op == 10 and handles[fd]:   # wait / busy / set_domain / madvise / tilings
            h = rng.choice(handles[fd])
            which = rng.randrange(6)
            if which == 0: ioctl(fd, 3, 0x2c, struct.pack("IIq", h, 0, rng.choice([0, 1000, 5_000_000, -1 if rng.random() < 0.2 else 0])))
            elif which == 1: ioctl(fd, 3, 0x17, struct.pack("II", h, 0))
            elif which == 2: ioctl(fd, 1, 0x1f, struct.pack("III", h, 1, rng.randrange(2)))
            elif which == 3: ioctl(fd, 3, 0x26, struct.pack("III", h, rng.randrange(3), 0))
            elif which == 4: ioctl(fd, 3, 0x22, struct.pack("IIII", h, 0, 0, 0))
            else: ioctl(fd, 3, 0x21, struct.pack("IIII", h, rng.randrange(3), rng.getrandbits(16), 0))
        elif op == 11:   # query, with honest and dishonest lengths and pointers
            data = (ctypes.c_char * 4096)()
            # (Room for the most items asked about below: the driver writes a
            # length back into every item it is told is there.)
            item = (ctypes.c_char * (24 * 65))()
            struct.pack_into("QiIQ", item, 0, rng.randrange(9), rng.choice([0, 4096, 1, 16, -1, 30, 184]), 0, rng.choice([ctypes.addressof(data), 0, 1, 0xffff800000000000]))
            keep += [data, item]
            ioctl(fd, 3, 0x39, struct.pack("IIQ", rng.choice([1, 1, 2, 65, 0]), 0, rng.choice([ctypes.addressof(item), 0, 8])))
        elif op == 12:
            v = ctypes.c_int(0); keep.append(v)
            ioctl(fd, 3, 0x06, struct.pack("iiQ", rng.choice([rng.randrange(64), 0x76640001, 0x76640002, 0x76640003, -1]), 0, rng.choice([ctypes.addressof(v), 0, 3])))
        elif op == 13:   # sync objects
            if rng.random() < 0.6 or not syncs[fd]:
                r = ioctl(fd, 3, 0xbf, struct.pack("II", 0, rng.randrange(2)), base=0)
                if r: syncs[fd].append(struct.unpack("II", r)[0])
            else:
                ioctl(fd, 3, 0xc0, struct.pack("II", syncs[fd].pop(rng.randrange(len(syncs[fd]))), 0), base=0)
        elif op == 14 and handles[fd]:   # export, and import into the other descriptor
            r = ioctl(fd, 3, 0x2d, struct.pack("IIi", rng.choice(handles[fd]), 0x80002, -1), base=0)
            if r:
                dmabuf = struct.unpack("IIi", r)[2]
                other = fds[1 - fds.index(fd)]
                r = ioctl(other, 3, 0x2e, struct.pack("IIi", 0, 0, dmabuf), base=0)
                if r: handles[other].append(struct.unpack("IIi", r)[0])
                os.close(dmabuf)
        elif op == 15:
            ioctl(fd, rng.choice([1, 3]), rng.choice([0x3a, 0x3b]), struct.pack("QII", 0, 0, rng.randrange(3)))
        elif op == 16:
            ioctl(fd, 3, 0x31, struct.pack("QQ", rng.choice([0x2358, 0x2359, 0, 0xa188, rng.getrandbits(22)]), 0))
        elif op == 17:
            ioctl(fd, 3, 0x32, struct.pack("IIIIII", rng.choice(contexts[fd] + [77]), 0, 0, 0, 0, 0))
        elif op == 18 and handles[fd]:   # create_ext, mmap_offset with odd flags
            ioctl(fd, 3, 0x24, struct.pack("IIQQQ", rng.choice(handles[fd]), 0, 0, rng.getrandbits(3), rng.choice([0, 1, 0xffff800000000000])))
            r = ioctl(fd, 3, 0x3c, struct.pack("QIIQ", rng.choice([4096, 0, 1 << 50]), 0, rng.choice([0, 0, 1]), rng.choice([0, 0, 1, 0xffff800000000000])))
            if r: handles[fd].append(struct.unpack("QIIQ", r)[1])
        elif op == 19:   # any number, any direction, any bytes
            ioctl(fd, rng.randrange(4), rng.randrange(0x40), bytes(rng.getrandbits(8) for _ in range(rng.choice([0, 8, 16, 24, 32, 64, 128]))))
        elif op == 20 and rng.random() < 0.02:   # reopen a descriptor with everything pending
            os.close(fd)
            new = os.open(node, os.O_RDWR)
            i = fds.index(fd); fds[i] = new
            handles[new], contexts[new], syncs[new] = [], [0], []
            del handles[fd], contexts[fd], syncs[fd]
        if len(handles.get(fd, [])) > 200:
            for h in handles[fd][:100]: ioctl(fd, 1, 0x09, struct.pack("II", h, 0), base=0)
            del handles[fd][:100]

threads = [threading.Thread(target=worker, args=(i,)) for i in range(6)]
for t in threads: t.start()
for t in threads: t.join()
total = sum(counts.values())
ok = sum(v for (nr, err), v in counts.items() if err == 0)
print("%d calls, %d succeeded; errors seen: %s" % (total, ok, sorted({err for (nr, err) in counts if err})))

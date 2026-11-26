# hang.py NODE -> submits a batch that never ends and does NOT wait for it;
# then watches (without touching the driver) whether the syncobj ever signals.
import fcntl, struct, ctypes, sys, os, time, mmap
fd = os.open(sys.argv[1], os.O_RDWR)
def io(d, nr, fmt, *a, base=0x40):
    buf = bytearray(struct.pack(fmt, *a))
    fcntl.ioctl(fd, (d << 30) | (len(buf) << 16) | (0x64 << 8) | (base + nr), buf)
    return struct.unpack(fmt, buf)
size, handle, _ = io(3, 0x1b, "QII", 4096, 0, 0)
_, _, off, _, _ = io(3, 0x24, "IIQQQ", handle, 0, 0, 0, 0)
m = mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=off)
addr = 0x100000000
# MI_BATCH_BUFFER_START (ppGTT) jumping to itself
m[0:16] = struct.pack("<IIII", 0x31 << 23 | 1 << 8 | 1, addr & 0xffffffff, addr >> 32, 0)
sync, _, = io(3, 0xbf, "II", 0, 0, base=0)           # DRM_IOCTL_SYNCOBJ_CREATE
obj = (ctypes.c_char * 56)(); struct.pack_into("IIQQQQQQ", obj, 0, handle, 0, 0, 0, addr, 1 << 4 | 1 << 3, 0, 0)
fen = (ctypes.c_char * 8)(); struct.pack_into("II", fen, 0, sync, 2)   # I915_EXEC_FENCE_SIGNAL
io(1, 0x29, "QIIIIIIQQQQ", ctypes.addressof(obj), 1, 0, 16, 0, 0, 1, ctypes.addressof(fen), 1 | 1 << 19, 0, 0)
t0 = time.time()
h = (ctypes.c_uint * 1)(sync)
for i in range(12):
    try:
        # DRM_IOCTL_SYNCOBJ_WAIT with 1 s timeout (absolute, CLOCK_MONOTONIC)
        io(3, 0xc3, "QqIIII", ctypes.addressof(h), int((time.clock_gettime(time.CLOCK_MONOTONIC) + 1) * 1e9), 1, 0, 0, 0, base=0)
        print("fence signalled after %.1f s" % (time.time() - t0)); break
    except OSError as e:
        pass
else:
    print("fence never signalled in 12 s")

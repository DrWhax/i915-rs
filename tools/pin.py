#!/usr/bin/env python3
# Pins buffers of the given size, one more per batch, until the driver
# refuses; reports how much it allowed and whether any batch hung.
# Usage: pin.py NODE MIB_PER_BUFFER
import fcntl, struct, ctypes, sys, os, mmap
fd = os.open(sys.argv[1], os.O_RDWR); mib = int(sys.argv[2])
def io(d, nr, fmt, *a):
    buf = bytearray(struct.pack(fmt, *a)); fcntl.ioctl(fd, (d << 30) | (len(buf) << 16) | (0x64 << 8) | (0x40 + nr), buf); return struct.unpack(fmt, buf)
_, batch, _ = io(3, 0x1b, "QII", 4096, 0, 0)
off = io(3, 0x24, "IIQQQ", batch, 0, 0, 0, 0)[2]
m = mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=off); m[0:8] = struct.pack("<II", 0x0a << 23, 0)
for i in range(400):
    _, h, _ = io(3, 0x1b, "QII", mib << 20, 0, 0)
    obj = (ctypes.c_char * 112)()
    struct.pack_into("IIQQQQQQ", obj, 0, h, 0, 0, 0, 0x100000000 + (i << 32), 1 << 4 | 1 << 3, 0, 0)
    struct.pack_into("IIQQQQQQ", obj, 56, batch, 0, 0, 0, 0x1000000, 1 << 4 | 1 << 3, 0, 0)
    try: io(1, 0x29, "QIIIIIIQQQQ", ctypes.addressof(obj), 2, 0, 8, 0, 0, 0, 0, 2, 0, 0)
    except OSError as e:
        print("refused with errno %d after pinning %d MiB" % (e.errno, i * mib)); break
    io(3, 0x2c, "IIq", batch, 0, -1)
print("hung batches:", io(3, 0x32, "IIIIII", 0, 0, 0, 0, 0, 0)[3])

# c6.py NODE SECONDS -> share of time the GPU spent powered down
import fcntl, struct, ctypes, sys, os, time
fd = os.open(sys.argv[1], os.O_RDWR)
def ms():
    v = ctypes.c_int(-1)
    fcntl.ioctl(fd, (3 << 30) | (16 << 16) | (0x64 << 8) | 0x46, bytearray(struct.pack("iiP", 0x76640003, 0, ctypes.addressof(v))))
    return v.value
a, t0 = ms(), time.time(); time.sleep(float(sys.argv[2])); b, t1 = ms(), time.time()
print("C6 %.0f%% (%d ms of %d)" % (100 * (b - a) / ((t1 - t0) * 1000), b - a, (t1 - t0) * 1000))

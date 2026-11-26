import fcntl, struct, ctypes, sys, os, time
fd = os.open(sys.argv[1], os.O_RDWR); v = ctypes.c_int(-1); out = []
for _ in range(int(sys.argv[2])):
    fcntl.ioctl(fd, (3 << 30) | (16 << 16) | (0x64 << 8) | 0x46, bytearray(struct.pack("iiP", 0x76640002, 0, ctypes.addressof(v)))); out.append(v.value); time.sleep(0.25)
print("MHz min %d avg %d" % (min(out), sum(out) / len(out)))

# priority.py NODE -> checks that jobs of a context with a higher priority go
# ahead of waiting jobs of a lower one. Client A (priority -100) queues ten
# slow batches, alternating between two contexts so that each waits for the
# one before; client B (priority 0) then submits one. Prints where B's batch
# came in among the eleven: near the front with a scheduler that honours
# priorities, last without. Also checks who may raise a priority.
import fcntl, struct, ctypes, sys, os, time, mmap, threading

SIZE = 8 << 20
ADDR = 0x100000000

class Client:
    def __init__(self, node):
        self.fd = os.open(node, os.O_RDWR)
        _, self.handle, _ = self.io(3, 0x1b, "QII", SIZE, 0, 0)
        _, _, off, _, _ = self.io(3, 0x24, "IIQQQ", self.handle, 0, 0, 0, 0)
        m = mmap.mmap(self.fd, SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=off)
        # No-ops (already zero) up to a batch end in the last two words.
        m[SIZE - 8:SIZE] = struct.pack("<II", 0x0a << 23, 0)
        self.keep = []

    def io(self, d, nr, fmt, *a, base=0x40):
        buf = bytearray(struct.pack(fmt, *a))
        fcntl.ioctl(self.fd, (d << 30) | (len(buf) << 16) | (0x64 << 8) | (base + nr), buf)
        return struct.unpack(fmt, buf)

    def context(self, priority=None):
        ctx, _, _ = self.io(3, 0x2d, "IIQ", 0, 0, 0)
        if priority is not None:
            self.io(1, 0x35, "IIQq", ctx, 0, 6, priority)   # I915_CONTEXT_PARAM_PRIORITY
        return ctx

    def submit(self, ctx):
        sync, _ = self.io(3, 0xbf, "II", 0, 0, base=0)
        obj = (ctypes.c_char * 56)(); struct.pack_into("IIQQQQQQ", obj, 0, self.handle, 0, 0, 0, ADDR, 1 << 4 | 1 << 3, 0, 0)
        fen = (ctypes.c_char * 8)(); struct.pack_into("II", fen, 0, sync, 2)
        self.keep += [obj, fen]
        # On the video engine (I915_EXEC_BSD), with a fence array.
        self.io(1, 0x29, "QIIIIIIQQQQ", ctypes.addressof(obj), 1, 0, SIZE, 0, 0, 1, ctypes.addressof(fen), 2 | 1 << 19, ctx, 0)
        return sync

    def wait(self, sync):
        h = (ctypes.c_uint * 1)(sync)
        self.io(3, 0xc3, "QqIIII", ctypes.addressof(h), int((time.clock_gettime(time.CLOCK_MONOTONIC) + 20) * 1e9), 1, 0, 0, 0, base=0)

a, b = Client(sys.argv[1]), Client(sys.argv[1])
low = [a.context(-100), a.context(-100)]
normal = b.context()
assert b.io(3, 0x34, "IIQq", normal, 0, 6, 0)[3] == 0      # reads back as the default
assert a.io(3, 0x34, "IIQq", low[0], 0, 6, 0)[3] == -100
try:
    b.context(5)
    raised = "allowed"
except PermissionError:
    raised = "refused"
print("raising a priority above the default as uid %d: %s" % (os.getuid(), raised))
for bad in (1024, -1024):
    try:
        b.context(bad); print("FAILED: priority %d accepted" % bad)
    except OSError:
        pass

done, lock = [], threading.Lock()
def watch(client, sync, name):
    client.wait(sync)
    with lock:
        done.append((time.monotonic(), name))
t0 = time.monotonic()
jobs = [(a, a.submit(low[i % 2]), "A%d" % i) for i in range(10)]
jobs.append((b, b.submit(normal), "B"))
threads = [threading.Thread(target=watch, args=j) for j in jobs]
for t in threads: t.start()
for t in threads: t.join()
done.sort()
order = [name for _, name in done]
print("order of completion:", " ".join(order), "(%.0f ms in all)" % ((done[-1][0] - t0) * 1000))
print("B came in at place %d of %d" % (order.index("B") + 1, len(order)))

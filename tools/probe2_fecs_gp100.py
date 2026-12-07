#!/usr/bin/env python3
# probe2: PR#645 GM107 non-secure FECS/GPCCS boot sequence ported to GP100.
# Deltas over grboot3c: GRFIFO enable before falcon boot (always), ELCG 0x20200
# &= ~0xf, IMEM capacity check + pad-to-(img&~0xff)+0x200, method 0x0c
# (init ctxsw) between 0x21 and 0x10, PR#645 watchdog data 0x3fffffff.
# PHASE 1 = warm (no PMC cycle). PHASE 2 = PGRAPH PMC bit-12 off/on first
# (cuts GR power -> cold DMEM/IMEM), then the same sequence.
import mmap, os, struct, sys, time, glob, subprocess

def find_img(n):
    cands = ["/home/quack/nvdriver-build/nvdriver-old-20261204/src/nvidia/kernel/ucode/gp100_gr",
             "/home/quack/nvdriver-build/nvdriver/src/nvidia/kernel/ucode/gp100_gr",
             "/tmp/gp100fw"]
    for d in cands:
        p = os.path.join(d, n)
        if os.path.exists(p):
            return open(p, "rb").read(), p
    g = glob.glob("/usr/lib/firmware/nvidia/gp100/gr/" + n + ".zst")
    if g:
        out = "/tmp/" + n
        subprocess.run(["zstd", "-d", "-f", "-o", out, g[0]], check=True)
        return open(out, "rb").read(), out
    raise SystemExit("image %s not found" % n)

fi, pi = find_img("fecs_inst.bin")
fd_, pd = find_img("fecs_data.bin")
gi, pg = find_img("gpccs_inst.bin")
gd, pd2 = find_img("gpccs_data.bin")
print("images: fecs_inst=%d(%s) fecs_data=%d(%s) gpccs_inst=%d(%s) gpccs_data=%d(%s)" %
      (len(fi), pi, len(fd_), pd, len(gi), pg, len(gd), pd2), flush=True)

fdh = os.open("/sys/bus/pci/devices/0000:17:00.0/resource0", os.O_RDWR)
m = mmap.mmap(fdh, 16 << 20, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
def r(a): m.seek(a); return struct.unpack("<I", m.read(4))[0]
def w(a, v): m.seek(a); m.write(struct.pack("<I", v & 0xFFFFFFFF))
def mask(a, msk, val): w(a, (r(a) & ~msk) & 0xFFFFFFFF | val)
def P(s): print(s, flush=True)

PHASE = int(sys.argv[1]) if len(sys.argv) > 1 else 1
P("=== probe2 phase %d ===" % PHASE)
P("pre 200=%08x 409614=%08x 409100=%08x MB0=%08x 400500=%08x 20200=%08x 409044=%08x 2640=%08x" %
  (r(0x200), r(0x409614), r(0x409100), r(0x409800), r(0x400500), r(0x20200), r(0x409044), r(0x2640)))

if PHASE == 2:
    # PGRAPH PMC cycle: GR power domain off/on -> DMEM+IMEM lose contents.
    w(0x200, r(0x200) & ~0x1000); time.sleep(0.02)
    w(0x200, r(0x200) | 0x1000); time.sleep(0.02)
    P("PMC cycle done: 200=%08x (bit12=%d)" % (r(0x200), (r(0x200) >> 12) & 1))

# GR power ladder: floorsweep must answer.
w(0x200, r(0x200) | 0x1000)
for _t in range(6):
    w(0x404170, 0x12); time.sleep(0.01); w(0x404170, 0x10); time.sleep(0.01)
    fs = r(0x409604)
    if fs and fs != 0xbadf1200:
        break
P("floorsweep 409604=%08x 40060c=%08x" % (r(0x409604), r(0x40060c)))

# PR#645: ELCG/BLCG gate + clean ctxsw release.
w(0x20200, r(0x20200) & ~0xf)
w(0x409614, 0x770); time.sleep(0.005)
P("20200=%08x 409614=%08x" % (r(0x20200), r(0x409614)))

# Halt dance (grboot3c, empirically tuned on this card).
for b in (0x409000, 0x41a000):
    mask(b + 0x048, 3, 0)
    w(b + 0x014, 0xffffffff)
t0 = time.time()
while time.time() - t0 < 2:
    if r(0x40910c) & 6 == 0 and r(0x41a10c) & 6 == 0: break
    time.sleep(0.001)
mask(0x409000 + 0x048, 3, 1)
mask(0x41a000 + 0x048, 3, 1)
t0 = time.time()
while time.time() - t0 < 2:
    if r(0x409100) & 0x10 and r(0x41a100) & 0x10: break
    time.sleep(0.001)
P("halted: 409100=%08x 41a100=%08x (t=%.3f)" % (r(0x409100), r(0x41a100), time.time() - t0))
boot0 = r(0)
w(0x409084, boot0); w(0x41a084, boot0)
t0 = time.time()
while time.time() - t0 < 2:
    if r(0x40910c) & 6 == 0 and r(0x41a10c) & 6 == 0: break
    time.sleep(0.001)

# PR#645: GRFIFO enable BEFORE falcon boot.
w(0x400500, 0x00010001)
P("400500=%08x (GRFIFO on)" % r(0x400500))

# PR#645: IMEM capacity check.
def cap_bytes(a):
    c = r(a)
    if c == 0xffffffff or (c & 0xffe00000) == 0xba000000:
        raise SystemExit("cap reg %08x reads %08x - falcon gated?" % (a, c))
    return (c & 0xff) << 8
cf, cg = cap_bytes(0x409620), cap_bytes(0x41a620)
P("imem caps: fecs %08x -> %d B (need %d), gpccs %08x -> %d B (need %d)" %
  (r(0x409620), cf, len(fi), r(0x41a620), cg, len(gi)))
if len(fi) > cf or len(gi) > cg:
    raise SystemExit("image larger than IMEM capacity")

def dmem(base, data, nm):
    words = len(data) // 4
    caps108 = r(base + 0x108)
    dbytes = (caps108 & 0x3FE00) >> 1
    lim_w = dbytes // 4
    w(base + 0x1C0, 1 << 24)
    for i in range(words): w(base + 0x1C4, struct.unpack_from("<I", data, i * 4)[0])
    z = words
    if lim_w > words:
        while z < lim_w: w(base + 0x1C4, 0); z += 1
    else:
        while z < words + 256: w(base + 0x1C4, 0); z += 1
    P("dmem %s image=%dB/%dw 0x108=%08x limit=%dB zeroed_to=%dw" % (nm, len(data), words, caps108, dbytes, z))

def imem(base, data, nm, cap):
    # PR#645: pad to (len & ~0xff) + 0x200, clamped to capacity; 64-word tags.
    padded = min((len(data) & ~0xff) + 0x200, cap)
    pwords = padded // 4
    w(base + 0x180, 1 << 24)
    tag = 0
    for i in range(pwords):
        if i & 0x3F == 0: w(base + 0x188, tag); tag += 1
        w(base + 0x184, struct.unpack_from("<I", data, i * 4)[0] if i * 4 + 4 <= len(data) else 0)
    P("imem %s image=%dB padded=%dB words=%d tags=%d" % (nm, len(data), padded, pwords, tag))

w(0x260, 0)
dmem(0x41a000, gd, "GPCCS"); imem(0x41a000, gi, "GPCCS", cg)
dmem(0x409000, fd_, "FECS"); imem(0x409000, fi, "FECS", cf)
w(0x260, 1)

# PR#645: zero boot vectors/mailbox registers, clear engctl bit31.
for a in (0x409800, 0x41a800, 0x409104, 0x41a104, 0x40910c, 0x41a10c):
    w(a, 0)
w(0x409044, r(0x409044) & ~0x80000000)

# GPCCS doorbell first, then FECS (PR#645); CHSW released via 0x048=3,
# BLOCK_ON_FIFO on via 0x10c=1 (grboot3c corrections).
w(0x41a10c, 1); w(0x41a040, 0xcafebeef); w(0x41a104, 0); w(0x41a100, 2); w(0x41a048, 3)
t0 = time.time()
while time.time() - t0 < 3:
    if r(0x41a100) & 0x10: break
    time.sleep(0.002)
P("gpccs triggered: 41a100=%08x (t=%.2f)" % (r(0x41a100), time.time() - t0))
w(0x40910c, 1); w(0x409040, 0xcafebeef); w(0x409104, 0); w(0x409100, 2); w(0x409048, 3)
t0 = time.time()
while time.time() - t0 < 3:
    if r(0x409100) & 0x10: break
    time.sleep(0.002)
P("fecs triggered: 409100=%08x (t=%.2f)" % (r(0x409100), time.time() - t0))
w(0x41a004, 0xffffffff); w(0x409004, 0xffffffff)
t0 = time.time(); mb = 0
while time.time() - t0 < 4:
    mb = r(0x409800)
    if mb & 1: break
    time.sleep(0.005)
P("MB0=%08x ready=%s 2640=%08x" % (mb, bool(mb & 1), r(0x2640)))

if not (mb & 1):
    P("diag FECS  004=%08x 00c=%08x 010=%08x 040=%08x 048=%08x 084=%08x 100=%08x 104=%08x 108=%08x 10c=%08x 130=%08x 800=%08x 804=%08x 808=%08x" %
      tuple(r(0x409000 + o) for o in (0x004,0x00c,0x010,0x040,0x048,0x084,0x100,0x104,0x108,0x10c,0x130,0x800,0x804,0x808)))
    P("diag GPCCS 100=%08x 104=%08x 108=%08x 10c=%08x 800=%08x" %
      (r(0x41a100), r(0x41a104), r(0x41a108), r(0x41a10c), r(0x41a800)))
    gpc = [r(0x409604), r(0x40060c), r(0x418060), r(0x405000), r(0x405004), r(0x200), r(0x260)]
    P("diag GPC  409604=%08x 40060c=%08x tpc=%08x psc=%08x,%08x PMC200=%08x PMC260=%08x" % tuple(gpc))
    pmu = [r(0x10a000 + o) for o in (0x000, 0x004, 0x048, 0x084, 0x100, 0x10c, 0x12c)] + \
          [r(0x113000 + o) for o in (0x004, 0x084, 0x100, 0x10c, 0x12c)]
    P("diag PMU  000=%08x 004=%08x 048=%08x 084=%08x 100=%08x 10c=%08x 12c=%08x | SEC2 004=%08x 084=%08x 100=%08x 10c=%08x 12c=%08x" % tuple(pmu))
    fb = [r(0x409000 + o) for o in (0x028, 0x02c, 0x030, 0x034, 0x038, 0x108, 0x110, 0x114, 0x118)]
    P("diag ERR   028=%08x 02c=%08x 030=%08x 034=%08x 038=%08x 108=%08x 110=%08x 114=%08x 118=%08x" % tuple(fb))
    sys.exit(1)

# PR#645 method sequence: 0x21 watchdog, 0x0c init ctxsw, 0x10 discover image.
w(0x409800, 0); w(0x409500, 0x3fffffff); w(0x409504, 0x21)
t0 = time.time(); ok = 0
while time.time() - t0 < 2:
    ok = r(0x409800)
    if ok & 1: break
    time.sleep(0.002)
P("method 0x21 (watchdog): MB0=%08x" % ok)
w(0x409800, 0); w(0x409500, 0); w(0x409504, 0x0c)
t0 = time.time(); ok = 0
while time.time() - t0 < 2:
    ok = r(0x409800)
    if ok & 1: break
    time.sleep(0.002)
P("method 0x0c (init ctxsw): MB0=%08x" % ok)
w(0x409800, 0); w(0x409500, 0); w(0x409504, 0x10)
t0 = time.time(); sz = 0
while time.time() - t0 < 4:
    sz = r(0x409800)
    if sz: break
    time.sleep(0.005)
P("method 0x10 (discover image size): MB0=%08x MAIN CTX SIZE = %08x" % (sz, sz))
P("=== probe2 phase %d done ===" % PHASE)
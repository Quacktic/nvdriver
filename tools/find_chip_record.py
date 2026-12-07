#!/usr/bin/env python3
"""Locate the GP100 (or any chip) GR netlist record by content-matching the
linux-firmware images against every region of every netlist payload found in
an NVIDIA kernel object.

Reuses the descriptor grammar of scan_netlist_generic.py (payload pointer at
desc+8 resolved through RELA tables; raw or raw-DEFLATE per flags bit 0).

Usage:
    python3 tools/find_chip_record.py <elf> --fw-dir /lib/firmware/nvidia/gp100/gr
"""
from __future__ import annotations

import argparse
import struct
import subprocess
import sys
import zlib
from pathlib import Path

SHT_PROGBITS = 1
RTYPES = (1, 2, 11)  # R_X86_64_64/32/32S


def sections(raw: bytes):
    e_shoff, = struct.unpack_from("<Q", raw, 40)
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", raw, 58)
    if e_shnum == 0 or e_shstrndx == 0xFFFF:
        e_shnum, e_shstrndx = struct.unpack_from("<HH", raw, e_shoff + (e_shnum - 1) * e_shentsize)
    hdrs = [struct.unpack_from("<IIQQQQIIQQ", raw, e_shoff + i * e_shentsize)
            for i in range(e_shnum)]
    str_off = hdrs[e_shstrndx][4]
    out = []
    for h in hdrs:
        end = raw.index(b"\0", str_off + h[0])
        out.append((raw[str_off + h[0]:end].decode(), h))
    return out


def netlist_regions(decoded: bytes):
    if len(decoded) < 8:
        return None
    count, = struct.unpack_from("<I", decoded, 4)
    if count < 8 or count > 512 or 8 + count * 12 > len(decoded):
        return None
    regs = []
    for index in range(count):
        rid, rsize, roff = struct.unpack_from("<III", decoded, 8 + index * 12)
        if offset_ok(roff, rsize, len(decoded)):
            regs.append((rid, rsize, roff))
        else:
            regs.append((rid, rsize, roff))
    return regs


def offset_ok(roff, rsize, n):
    return roff + rsize <= n


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("elf")
    ap.add_argument("--fw-dir", default="/lib/firmware/nvidia/gp100/gr")
    ap.add_argument("--min", type=lambda x: int(x, 0), default=0x800)
    ap.add_argument("--max", type=lambda x: int(x, 0), default=0x400000)
    args = ap.parse_args()

    raw = open(args.elf, "rb").read()
    secs = sections(raw)
    symtab = None
    for n, h in secs:
        if n == ".symtab":
            symtab = (h[4], h[9])
    symtab_count = 0
    for n, h in secs:
        if n == ".symtab":
            symtab_count = h[5] // h[9] if h[9] else 0

    def sym_info(idx):
        off = symtab[0] + idx * symtab[1]
        _, _, _, st_shndx, st_value, _ = struct.unpack_from("<IBBHQQ", raw, off)
        return st_shndx, st_value

    pmap: dict[tuple[int, int], tuple[int, int]] = {}
    for i, (n, h) in enumerate(secs):
        if not n.startswith(".rela"):
            continue
        tgt = n[5:]
        tidx = next((j for j, (n2, _h) in enumerate(secs) if n2 == tgt), None)
        if tidx is None or symtab is None:
            continue
        for off in range(h[4], h[4] + h[5], h[9]):
            if off + 24 > len(raw):
                break
            r_off, r_info, r_add = struct.unpack_from("<QQq", raw, off)
            if (r_info & 0xffffffff) not in RTYPES:
                continue
            rsym = r_info >> 32
            if rsym >= symtab_count:
                pmap[(tidx, r_off)] = (rsym, r_add)
                continue
            st_shndx, st_value = sym_info(rsym)
            pmap[(tidx, r_off)] = (st_shndx, st_value + r_add)

    # targets: decompressed firmware images
    targets = {}
    fdir = Path(args.fw_dir)
    for f in sorted(fdir.glob("*.bin.zst")):
        try:
            data = subprocess.run(["zstd", "-dc", str(f)], capture_output=True, timeout=30).stdout
        except Exception:
            continue
        if data:
            targets[f.name[:-8]] = data
    print("targets:", {k: len(v) for k, v in targets.items()})

    # probes: first 48 bytes of each target image (and last 48 for signed blobs)
    probes = {}
    for name, data in targets.items():
        probes[name] = data[:48]
        if len(data) > 96:
            probes[name + "@end"] = data[-48:]

    hits = []
    sites: dict[int, list[int]] = {}
    for (sidx, soff) in pmap:
        sites.setdefault(sidx, []).append(soff)
    rec_no = 0
    for i, (n, h) in enumerate(secs):
        if h[1] != SHT_PROGBITS or h[5] == 0 or n.startswith((".rela", ".symtab", ".strtab", ".shstrtab", ".debug")):
            continue
        data = raw[h[4]:h[4] + h[5]]
        for soff in sorted(sites.get(i, [])):
            off = soff - 8
            if off < 0 or off + 0x14 > len(data):
                continue
            decoded_size, stored_bytes = struct.unpack_from("<II", data, off)
            if not (args.min <= stored_bytes <= args.max) or decoded_size < stored_bytes:
                continue
            flags, = struct.unpack_from("<I", data, off + 0x10)
            ptr = pmap.get((i, off + 8))
            if ptr is None:
                continue
            tidx, taddr = ptr
            if tidx not in range(len(secs)):
                continue
            _tn, th = secs[tidx]
            if th[1] != SHT_PROGBITS or taddr < 0 or taddr + stored_bytes > th[5]:
                continue
            tdata = raw[th[4] + taddr: th[4] + taddr + stored_bytes]
            if len(tdata) != stored_bytes:
                continue
            if flags & 1:
                try:
                    inflater = zlib.decompressobj(-15)
                    payload = inflater.decompress(tdata)
                except zlib.error:
                    continue
            else:
                payload = tdata
            regs = netlist_regions(payload)
            if regs is None:
                continue
            rec_no += 1
            for r, (rid, rsize, roff) in enumerate(regs):
                region = payload[roff:roff + rsize]
                if not region:
                    continue
                blobs = [region]
                try:
                    inf = zlib.decompressobj(-15)
                    blobs.append(inf.decompress(region))
                except zlib.error:
                    pass
                for b in blobs:
                    for pname, probe in probes.items():
                        pos = b.find(probe)
                        if pos >= 0:
                            hits.append((rec_no, n, off, rid, rsize, roff, pname, pos))
    for h in hits:
        print("REC %d (%s+0x%x): region id=0x%04x size=0x%x off=0x%x  CONTAINS %s @ %d"
              % (h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]))
    print("records scanned: %d, content hits: %d" % (rec_no, len(hits)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
#!/usr/bin/env python3
"""Address-free netlist-record scan for any NVIDIA kernel ELF (object or .ko).

The repo's scan_netlist_records.py hardcodes the 580.178.04 object's section
bases (.data @ 0xf7e890, .rodata @ 0x111d660).  Other builds (580.196.07,
the linked .ko) have different layouts, so pointer resolution silently fails
and the scan reports zero records.

This scanner is fully generic:
  * every SHT_PROGBITS section is a scan target and a payload region;
  * payload pointers are resolved from the RELA relocation tables only,
    keyed by (section index, section offset) -> (target section, target
    value + addend);
  * a descriptor is {decoded_size@+0, stored_bytes@+4, ?, ?, flags@+0x10}
    with the payload pointer at +8 (extract_gv100_firmware grammar);
  * raw descriptors (flags bit0 clear, stored == decoded) and packed
    descriptors (flags bit0 set, raw-DEFLATE) are both tried;
  * a payload is a hit when it parses as a gr_netlist blob: 8-byte header
    with word1 = region count (8..512), then count * {id, size, offset}
    12-byte entries whose extents all lie inside the blob.

Usage:
    python3 tools/scan_netlist_generic.py <elf-file> [--min 0x800] [--max 0x400000]
"""
from __future__ import annotations

import argparse
import hashlib
import struct
import sys
import zlib
from pathlib import Path

SHT_PROGBITS = 1
R_X86_64_64 = 1
R_X86_64_32 = 2
R_X86_64_32S = 11


def sections(raw: bytes):
    e_shoff, = struct.unpack_from("<Q", raw, 40)
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", raw, 58)
    if e_shnum == 0 or e_shstrndx == 0xFFFF:
        e_shnum, e_shstrndx = struct.unpack_from("<HH", raw, e_shoff + (e_shnum - 1) * e_shentsize)
    hdrs = [struct.unpack_from("<IIQQQQIIQQ", raw, e_shoff + i * e_shentsize)
            for i in range(e_shnum)]
    str_off = hdrs[e_shstrndx][4]

    def name(h):
        end = raw.index(b"\0", str_off + h[0])
        return raw[str_off + h[0]:end].decode()

    return [(name(h), h) for h in hdrs]


def netlist_regions(decoded: bytes):
    if len(decoded) < 8:
        return None
    count, = struct.unpack_from("<I", decoded, 4)
    if count < 8 or count > 512 or 8 + count * 12 > len(decoded):
        return None
    for index in range(count):
        _id, size, offset = struct.unpack_from("<III", decoded, 8 + index * 12)
        if offset + size > len(decoded):
            return None
    return count


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("elf")
    ap.add_argument("--min", type=lambda x: int(x, 0), default=0x800)
    ap.add_argument("--max", type=lambda x: int(x, 0), default=0x400000)
    ap.add_argument("--dump-regions", metavar="DIR",
                    help="write every region's decoded bytes to DIR/<desc_off:08x>/")
    ap.add_argument("--only-off", metavar="OFF", type=lambda x: int(x, 0),
                    help="dump only the hit whose desc_off matches (hex, e.g. 0x2abc0)")
    ap.add_argument("--packed", action="store_true", default=True,
                    help="also try zlib-packed payloads (default on)")
    args = ap.parse_args()

    raw = open(args.elf, "rb").read()
    secs = sections(raw)
    by_idx = {i: (n, h) for i, (n, h) in enumerate(secs)}

    symtab = None
    for i, (n, h) in enumerate(secs):
        if n == ".symtab":
            symtab = (h[4], h[9])  # offset, entsize

    def sym_info(idx):
        nsyms = raw.count(b"\0", 0, 0)  # placeholder
        off = symtab[0] + idx * symtab[1]
        _, _, _, st_shndx, st_value, _ = struct.unpack_from("<IBBHQQ", raw, off)
        return st_shndx, st_value

    symtab_count = 0
    for _n, h in secs:
        if _n == ".symtab":
            symtab_count = h[5] // h[9] if h[9] else 0

    # pointer map: (section_idx, off) -> (target_sec_idx, target_addr)
    pmap: dict[tuple[int, int], tuple[int, int]] = {}
    for i, (n, h) in enumerate(secs):
        if not n.startswith(".rela"):
            continue
        # target section of the rela group: .rela<X> -> <X>
        tgt = n[5:]
        tidx = None
        for j, (n2, _h2) in enumerate(secs):
            if n2 == tgt:
                tidx = j
                break
        if tidx is None or symtab is None:
            continue
        for off in range(h[4], h[4] + h[5], h[9]):
            if off + 24 > len(raw):
                break
            r_off, r_info, r_add = struct.unpack_from("<QQq", raw, off)
            rtype = r_info & 0xffffffff
            if rtype not in (R_X86_64_64, R_X86_64_32, R_X86_64_32S):
                continue
            rsym = r_info >> 32
            if rsym >= symtab_count:
                # linked-module style: r_sym is the target SECTION index
                pmap[(tidx, r_off)] = (rsym, r_add)
                continue
            st_shndx, st_value = sym_info(rsym)
            pmap[(tidx, r_off)] = (st_shndx, st_value + r_add)

    hits = 0
    scanned = 0
    # A descriptor's payload pointer at desc+8 must be a relocation site, so
    # iterate pointer-map keys: candidate descriptor offset = site - 8.
    sites: dict[int, list[int]] = {}
    for (sidx, soff) in pmap:
        sites.setdefault(sidx, []).append(soff)
    for i, (n, h) in enumerate(secs):
        if h[1] != SHT_PROGBITS or h[5] == 0 or h[5] > 0x8000000:
            continue
        data = raw[h[4]:h[4] + h[5]]
        if n.startswith((".rela", ".symtab", ".strtab", ".shstrtab", ".debug")):
            continue
        for soff in sorted(sites.get(i, [])):
            off = soff - 8
            if off < 0 or off + 0x14 > len(data):
                continue
            decoded_size, stored_bytes = struct.unpack_from("<II", data, off)
            if not (args.min <= stored_bytes <= args.max):
                continue
            if decoded_size < stored_bytes:
                continue
            flags, = struct.unpack_from("<I", data, off + 0x10)
            ptr = pmap.get((i, off + 8))
            if ptr is None:
                continue
            tidx, taddr = ptr
            if tidx not in by_idx:
                continue
            _tn, th = by_idx[tidx]
            if th[1] != SHT_PROGBITS or taddr < 0 or taddr + stored_bytes > th[5]:
                continue
            tdata = raw[th[4] + taddr: th[4] + taddr + stored_bytes]
            if len(tdata) != stored_bytes:
                continue
            scanned += 1
            payload, kind = tdata, "raw"
            if flags & 1:
                if not args.packed:
                    continue
                try:
                    inflater = zlib.decompressobj(-15)
                    payload = inflater.decompress(tdata)
                    kind = "packed"
                except zlib.error:
                    continue
            count = netlist_regions(payload)
            if count is None:
                continue
            hits += 1
            digest = hashlib.sha256(payload).hexdigest()[:16]
            print("HIT section=%s desc_off=0x%x (%s) decoded=0x%x stored=0x%x flags=0x%x "
                  "payload=sec%d+0x%x regions=%d sha=%s"
                  % (n, off, kind, decoded_size, stored_bytes, flags, tidx, taddr, count, digest))
            # region table
            for r in range(count):
                rid, rsize, roff = struct.unpack_from("<III", payload, 8 + r * 12)
                print("    region %2d: id=0x%04x size=0x%-8x off=0x%x" % (r, rid, rsize, roff))
            if args.dump_regions and (
                    args.only_off is None or off == args.only_off):
                ddir = Path(args.dump_regions) / ("%08x" % off)
                ddir.mkdir(parents=True, exist_ok=True)
                (ddir / "payload.bin").write_bytes(payload)
                for r in range(count):
                    rid, rsize, roff = struct.unpack_from("<III", payload, 8 + r * 12)
                    blob = payload[roff:roff + rsize]
                    h = hashlib.sha256(blob).hexdigest()[:16]
                    (ddir / ("r%02d_id%04x_s%x_%s.bin" % (r, rid, rsize, h))).write_bytes(blob)
                print("    dumped %d regions to %s" % (count, ddir))
    print("descriptor-shaped candidates tried: %d, netlist hits: %d" % (scanned, hits))
    return 0


if __name__ == "__main__":
    sys.exit(main())
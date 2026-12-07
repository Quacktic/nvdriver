#!/usr/bin/env python3
"""Find every raw netlist record in an nv-kernel.o_binary.

The legacy (pre-GSP) families boot FECS/GPCCS from a *netlist* record: a raw
(`flags & 1 == 0`, `decoded_size == stored_bytes`) firmware descriptor whose payload
parses as a `gr_netlist` blob (8-byte header, word 1 = region count, 12-byte
`{id, size, offset}` entries per region, every extent inside the blob). PR #645
recovered the GM107 one at descriptor `0x1147e08` (71,624 bytes, 32 regions); the
GP100 equivalent is somewhere else in the same object and has to be found.

Payload pointers are relocation sites: the literal word at `descriptor+8` is not the
payload address, `pointers[descriptor+8]` is (same resolution the pack builder uses).
This script rebuilds `read`/`word`/`descriptor` from the extractor module's
`_parse_elf_regions` and scans a whole section (or a window) for netlist-shaped
descriptors.

Usage:
    python3 tools/scan_netlist_records.py \
        --rm-object /tmp/nv178/usr/src/nvidia-srv-580.178.04/nvidia/nv-kernel.o_binary \
        --extractor tools/extract_gv100_firmware.py [--window 0x40000] [--anchor 0x1147e08]
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import struct


def load_extractor(path):
    spec = importlib.util.spec_from_file_location("ex", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def netlist_regions(decoded: bytes) -> int | None:
    """Region count when `decoded` parses as a gr_netlist blob, else None."""
    if len(decoded) < 8:
        return None
    count, = struct.unpack_from("<I", decoded, 4)
    if count < 8 or count > 512 or 8 + count * 12 > len(decoded):
        return None
    for index in range(count):
        size, offset = struct.unpack_from("<II", decoded, 8 + index * 12)
        if offset + size > len(decoded):
            return None
    return count


def dump_regions(blob: bytes) -> list[tuple[int, int, int]]:
    count, = struct.unpack_from("<I", blob, 4)
    return [struct.unpack_from("<III", blob, 8 + i * 12) for i in range(count)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rm-object", required=True)
    ap.add_argument("--extractor", required=True)
    ap.add_argument("--anchor", type=lambda s: int(s, 0), default=0x1147E08,
                    help="known netlist descriptor (GM107) to validate against")
    ap.add_argument("--window", type=lambda s: int(s, 0), default=0x80000,
                    help="scan this many bytes around the anchor")
    ap.add_argument("--whole", action="store_true",
                    help="scan every loaded section instead of the anchor window")
    args = ap.parse_args()

    ex = load_extractor(args.extractor)
    source = open(args.rm_object, "rb").read()
    regions, pointers = ex._parse_elf_regions(source)

    def read(address, length):
        for base, data in regions.values():
            if base <= address and address + length <= base + len(data):
                return bytes(data[address - base:address - base + length])
        return None

    def word(address):
        raw = read(address, 4)
        return struct.unpack("<I", raw)[0] if raw else None

    def descriptor(offset):
        decoded_size, stored_bytes = word(offset), word(offset + 4)
        if decoded_size is None or stored_bytes is None:
            return None
        flags = word(offset + 0x10)
        ptr = pointers.get(offset + 8)
        if ptr is None:
            return None
        stored = read(ptr, stored_bytes)
        if stored is None or len(stored) != stored_bytes:
            return None
        if flags & 1:
            return None  # packed records are not netlists here
        if stored_bytes != decoded_size:
            return None
        return {"descriptor": offset, "decoded_size": decoded_size,
                "stored_bytes": stored_bytes, "flags": flags, "stored": stored,
                "payload": ptr}

    lo = args.anchor - args.window
    hi = args.anchor + args.window
    print(f"anchor {args.anchor:#x}:")
    rec = descriptor(args.anchor)
    if rec is None:
        print("  NOT a raw descriptor at the anchor "
              "(word/pointer resolution differs in this object)")
    else:
        n = netlist_regions(rec["stored"])
        print(f"  decoded={rec['decoded_size']} stored={rec['stored_bytes']} "
              f"flags={rec['flags']:#x} payload={rec['payload']:#x} "
              f"sha={hashlib.sha256(rec['stored']).hexdigest()[:16]} regions={n}")
        if n:
            for rid, size, off in dump_regions(rec["stored"]):
                print(f"    region id={rid:#x} size={size} off={off:#x}")

    found = []
    for base, data in regions.values():
        for off in range(0, len(data) - 32, 8):
            addr = base + off
            if not args.whole and not (lo <= addr <= hi):
                continue
            decoded_size, stored_bytes = struct.unpack_from("<II", data, off)
            if not (0x1000 <= decoded_size <= 0x200000):
                continue
            if stored_bytes != decoded_size:
                continue
            if (addr + 8) not in pointers:
                continue
            flags = struct.unpack_from("<I", data, off + 16)[0]
            if flags & 1:
                continue
            rec = descriptor(addr)
            if rec is None:
                continue
            n = netlist_regions(rec["stored"])
            if n is None:
                continue
            found.append((addr, decoded_size, n,
                          hashlib.sha256(rec["stored"]).hexdigest()[:16],
                          rec["payload"]))
    print(f"\nnetlist-shaped raw descriptors "
          f"{'(whole object)' if args.whole else f'[{lo:#x}, {hi:#x}]'}: {len(found)}")
    for addr, size, n, sha, payload in sorted(found):
        print(f"  {addr:#x}: decoded={size} regions={n} payload={payload:#x} sha={sha}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
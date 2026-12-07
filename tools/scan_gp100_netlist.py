#!/usr/bin/env python3
"""Locate the FECS/GPCCS non-secure netlist image of a Pascal kernel object.

The GM107 path (PR #645) boots FECS and GPCCS from the netlist image the stock
driver carries at `.rodata` address `0x1147e08` in its `nv-kernel.o_binary`: 71,624
decoded bytes that `nv_rs_core::gpu::gr_netlist` splits into 32 regions, of which the
first four are FECS DMEM/IMEM and GPCCS DMEM/IMEM. Pascal is a different netlist
space, so the equivalent record has to be found, not assumed.

Two facts are used:

* `extract_gv100_firmware.py`'s descriptor layout (`{decoded_size, stored_bytes,
  flags@+0x10, payload pointer@+8}`, payload zlib-raw-deflated when `flags & 1`) is
  applied to every 8-byte aligned word of the loaded `.data` and `.rodata` sections.
  A word whose two 32-bit halves look like `{size, size}` or `{size, smaller}` with a
  plausible payload pointer is a candidate.
* Every candidate is then decoded and parsed with the real `gr_netlist` grammar
  (8-byte header, word 1 = region count, 12-byte `{id, size, offset}` per region,
  every `offset + size` inside the blob), so a hit is a record that genuinely decodes
  into >= 8 regions rather than a plausible-looking size field.

Nothing is written unless `--out` names a path.

Usage:
    python3 tools/scan_gp100_netlist.py --rm-object /path/to/nv-kernel.o_binary
    python3 tools/scan_gp100_netlist.py --rm-object ... --near 71624 --slack 65536
"""

from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
import zlib
from pathlib import Path

# The GM107 netlist record address recovered by PR #645 for gm20x.fw.
GM107_NETLIST = 0x1147E08
GM107_NETLIST_BYTES = 71624
MIN_REGIONS = 8
MAX_REGIONS = 512


def _loaded_sections(source: bytes):
    """The `.data` and `.rodata` sections that hold the driver's static tables."""
    e_shoff, = struct.unpack_from("<Q", source, 40)
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", source, 58)
    # Extended section numbering escape: the real counts live in the last two halves
    # of the section-header entry when the header reports 0 / 0xFFFF.
    if e_shnum == 0 or e_shstrndx == 0xFFFF:
        e_shnum, e_shstrndx = struct.unpack_from(
            "<HH", source, e_shoff + (e_shnum - 1) * e_shentsize)

    def sh(index):
        return struct.unpack_from("<IIQQQQIIQQ", source, e_shoff + index * e_shentsize)

    strtab = sh(e_shstrndx)[4]
    sections = {}
    for index in range(e_shnum):
        entry = sh(index)
        end = source.index(b"\0", strtab + entry[0])
        sections[source[strtab + entry[0]:end].decode()] = entry
    out = {}
    for name in (".data", ".rodata"):
        entry = sections.get(name)
        if entry is None:
            continue
        start, size = entry[4], entry[5]
        out[name] = (entry[3], start, source[start:start + size])
    return out


def _address_of(section, data, offset: int) -> int:
    return section[0] + offset


def _read(data: bytes, section, address: int, length: int) -> bytes | None:
    if length <= 0 or address < section[0] or address + length > section[0] + len(data):
        return None
    start = address - section[0]
    return data[start:start + length]


def _netlist_regions(decoded: bytes) -> int | None:
    """Region count of a `gr_netlist` blob, or None when it does not parse."""
    if len(decoded) < 8:
        return None
    count, = struct.unpack_from("<I", decoded, 4)
    if count < MIN_REGIONS or count > MAX_REGIONS or 8 + count * 12 > len(decoded):
        return None
    for index in range(count):
        entry = 8 + index * 12
        size, offset = struct.unpack_from("<II", decoded, entry + 4)
        if offset + size > len(decoded):
            return None
    return count


def _candidates(sections, near: int, slack: int):
    """Every `{size, ...}` word pair in the loaded sections that decodes a netlist."""
    low = max(0x1000, near - slack)
    high = near + slack
    found = {}
    for name, section in sections.items():
        data = section[2]
        base = section[0]
        for offset in range(0, len(data) - 32, 4):
            decoded_size, stored_bytes = struct.unpack_from("<II", data, offset)
            if not (low <= decoded_size <= high):
                continue
            if stored_bytes == 0 or stored_bytes > decoded_size:
                continue
            if decoded_size != stored_bytes and stored_bytes > decoded_size // 2:
                # A packed record compresses; one that only shrinks a little is noise.
                if decoded_size - stored_bytes < decoded_size // 8:
                    continue
            header = _address_of(section, data, offset)
            payload_address, = struct.unpack_from("<I", data, offset + 8)
            flags, = struct.unpack_from("<I", data, offset + 16)
            raw = flags & 1 == 0
            payload = _read(data, section, payload_address, stored_bytes)
            if payload is None or len(payload) != stored_bytes:
                continue
            try:
                decoded = payload if raw else zlib.decompressobj(-15).decompress(payload)
            except zlib.error:
                continue
            if len(decoded) > decoded_size:
                continue
            count = _netlist_regions(decoded)
            if count is None:
                continue
            key = (header, stored_bytes)
            found[key] = {"section": name, "descriptor": header, "decoded_size": decoded_size,
                          "stored_bytes": stored_bytes, "flags": flags, "raw": raw,
                          "payload": payload_address, "regions": count,
                          "near_delta": abs(decoded_size - near),
                          "decoded_sha256": hashlib.sha256(decoded).hexdigest()}
    return sorted(found.values(), key=lambda item: (item["near_delta"], item["descriptor"]))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--rm-object", type=Path, required=True,
                        help="nv-kernel.o_binary of the stock driver the offsets came from")
    parser.add_argument("--near", type=int, default=GM107_NETLIST_BYTES,
                        help=f"netlist payload size to look for (default {GM107_NETLIST_BYTES})")
    parser.add_argument("--slack", type=int, default=65536,
                        help="allowed difference between the found and expected size")
    parser.add_argument("--limit", type=int, default=24)
    parser.add_argument("--out", type=Path, default=None, help="write the candidates as JSON")
    arguments = parser.parse_args(argv)

    source = arguments.rm_object.read_bytes()
    sections = _loaded_sections(source)
    if not sections:
        print("no .data/.rodata section found", file=sys.stderr)
        return 1
    for name, section in sections.items():
        print(f"{name}: vaddr {section[0]:#x}, {len(section[2]):#x} bytes")
    candidates = _candidates(sections, arguments.near, arguments.slack)
    print(f"{len(candidates)} netlist-shaped records within "
          f"{arguments.near - arguments.slack}..{arguments.near + arguments.slack} bytes")
    for item in candidates[:arguments.limit]:
        print(f"  {item['descriptor']:#x} ({item['section']}): decoded={item['decoded_size']} "
              f"stored={item['stored_bytes']} flags={item['flags']:#x} raw={item['raw']} "
              f"regions={item['regions']} payload={item['payload']:#x} "
              f"sha={item['decoded_sha256'][:16]}")
    if arguments.out is not None:
        arguments.out.write_text(json.dumps({"near": arguments.near, "slack": arguments.slack,
                                             "candidates": candidates}, indent=2) + "\n")
        print(f"wrote {arguments.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
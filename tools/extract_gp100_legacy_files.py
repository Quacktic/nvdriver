#!/usr/bin/env python3
"""Extract the GP100 SEC2 and ACR-unload bootloader records from the 580.178.04
kernel object into plain linux-firmware layout files.

The stock GP100 driver embeds these records (the pascal-validation diagnostic's
GP100_WPR_DIRECT list: 0x1153898, 0x11538b0, 0x11538f8 for SEC2) instead of
shipping them under /lib/firmware — the 580-series GP100 WPR builder reads them
from the kernel object, which is why nvidia/gp100 has gr/ and acr/ directories
but no sec2/ and no acr/unload_bl.  nvidia_rs reads firmware through
request_firmware like every other legacy chip, so the records are materialised
here as the files gp107_firmware.rs requests:

    nvidia/gp100/sec2/desc-1.bin
    nvidia/gp100/sec2/image-1.bin
    nvidia/gp100/sec2/sig-1.bin
    nvidia/gp100/acr/unload_bl.bin   (24-byte header + decoded code image)

Roles are proven from the record contents, not assumed:

  desc-1    self-describing: word(0) == file length and word(80) == 0
  image-1   length == app_start(desc,96) + app_size(desc,100)  (gp107_wpr::sec2)
  sig-1     the remaining candidate record (FALCON_SEC2 signed blob)
  unload_bl header word(8) == code offset and word(8)+word(12) <= code length
            (gp107_acr::parse_bootloader: container(data, 24))

Only data is copied: no CPU code from the object is executed, payloads stay
decoded exactly as stored (raw DEFLATE, the same decoder the packed-record
inventory used).
"""
import argparse
import hashlib
import struct
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from extract_gv100_firmware import DIGEST, _parse_elf_regions  # noqa: E402

# GP100_WPR_DIRECT tail: the three SEC2 records the stock GP100 mode-0 WPR
# builder reads.  Which of the three is desc/image/sig is decided by the
# structural checks below.
SEC2_CANDIDATES = (0x1153898, 0x11538b0, 0x11538f8)
# The PMU boot loader pair the ACR unload path uses (bundle 0x11432e0, tags
# 0x12/0x23 on GV100; the same records are in the gp100.fw legacy pack):
UNLOAD_HEADER = 0x114FB00  # 24 bytes, flags 2 (stored == decoded)
UNLOAD_CODE = 0x114FB18  # 768 bytes decoded, flags 0xb (packed)


def u32(data: bytes, off: int) -> int:
    return struct.unpack_from("<I", data, off)[0]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--rm-object", type=Path, required=True,
                        help="580.178.04 nv-kernel.o_binary")
    parser.add_argument("--out-dir", type=Path,
                        default=Path("/lib/firmware/nvidia/gp100"))
    args = parser.parse_args()

    source = args.rm_object.read_bytes()
    if hashlib.sha256(source).hexdigest() != DIGEST:
        raise SystemExit("kernel object digest mismatch — not the 580.178.04 build")
    regions, pointers = _parse_elf_regions(source)

    def read(address, length):
        for base, data in regions.values():
            if base <= address and address + length <= base + len(data):
                return bytes(data[address - base:address - base + length])
        raise SystemExit(f"{address:#x}+{length:#x} is outside the object's data sections")

    def descriptor(offset):
        decoded_size, stored_bytes = u32_source(offset, 0), u32_source(offset, 4)
        flags = u32_source(offset, 0x10)
        stored = read(pointers[offset + 8], stored_bytes)
        if flags & 1:
            inflater = zlib.decompressobj(-15)
            decoded = inflater.decompress(stored)
        else:
            decoded = stored
        if len(decoded) > decoded_size:
            raise SystemExit(f"descriptor {offset:#x} decodes past its declared size")
        return decoded, {"decoded_size": decoded_size, "stored_bytes": stored_bytes,
                         "flags": flags}

    def u32_source(offset, delta):
        return u32(read(offset, delta + 4), delta)

    # ---- SEC2 ----------------------------------------------------------------
    records = {}
    for off in SEC2_CANDIDATES:
        if off + 8 not in pointers:
            raise SystemExit(f"descriptor {off:#x} has no payload pointer")
        data, meta = descriptor(off)
        records[off] = data
        print(f"record {off:#x}: decoded={len(data)} stored={meta['stored_bytes']} "
              f"flags={meta['flags']:#x} sha256={hashlib.sha256(data).hexdigest()[:16]}")

    descs = [off for off, d in records.items()
             if len(d) >= 132 and u32(d, 0) == len(d) and u32(d, 80) == 0]
    if len(descs) != 1:
        raise SystemExit(f"desc-1 mapping ambiguous: {[hex(d) for d in descs]}")
    desc_off = descs[0]
    desc = records[desc_off]
    app_start, app_size = u32(desc, 96), u32(desc, 100)
    print(f"desc {desc_off:#x}: word0={u32(desc, 0)} bootloader={u32(desc, 84)} "
          f"app_start={app_start} app_size={app_size} entry={u32(desc, 108)}")
    images = [off for off, d in records.items()
              if off != desc_off and len(d) == app_start + app_size]
    if len(images) != 1:
        raise SystemExit(f"image-1 mapping ambiguous: {[hex(i) for i in images]}")
    image_off = images[0]
    sig_off = next(off for off in records if off != desc_off and off != image_off)
    print(f"mapped: desc-1={desc_off:#x} image-1={image_off:#x} sig-1={sig_off:#x}")

    # ---- ACR unload bootloader ----------------------------------------------
    header, header_meta = descriptor(UNLOAD_HEADER)
    code, code_meta = descriptor(UNLOAD_CODE)
    if len(header) != 24:
        raise SystemExit(f"unload header {UNLOAD_HEADER:#x} is {len(header)} bytes, want 24")
    code_offset, code_size = u32(header, 8), u32(header, 12)
    if code_offset + code_size > len(code):
        raise SystemExit(f"unload header code slice {code_offset}+{code_size} "
                         f"exceeds the {len(code)}-byte code record")
    unload = header + code
    print(f"unload_bl: header {UNLOAD_HEADER:#x} ({header_meta['decoded_size']} B) + "
          f"code {UNLOAD_CODE:#x} ({code_meta['decoded_size']} B) = {len(unload)} B; "
          f"entry={u32(header, 0) * 256:#x} code[{code_offset}:{code_offset + code_size}]")

    # ---- write ---------------------------------------------------------------
    out = args.out_dir
    (out / "sec2").mkdir(parents=True, exist_ok=True)
    (out / "acr").mkdir(parents=True, exist_ok=True)
    targets = {
        out / "sec2" / "desc-1.bin": records[desc_off],
        out / "sec2" / "image-1.bin": records[image_off],
        out / "sec2" / "sig-1.bin": records[sig_off],
        out / "acr" / "unload_bl.bin": unload,
    }
    for path, data in targets.items():
        tmp = path.with_suffix(path.suffix + ".tmp")
        tmp.write_bytes(data)
        tmp.replace(path)
        print(f"wrote {path} ({len(data)} B)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
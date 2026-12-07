#!/usr/bin/env python3
"""GP100 PMGR HW-I2C inventory + INA3221 (board power monitor) discovery.

Read-only register traffic plus standard HW-I2C read transactions on the PMGR I2C
ports. Protocol is the one already implemented for GV100 in
src/nvidia/src/gpu/pmgr_i2c.rs (recovered from 580.178.04 _nv036810rm/_nv036630rm):
  port base 0x0000_d000 + port * 0x20
  +0x00 CNTL  +0x04 ADDR  +0x08 TIMING  +0x0c DATA  +0x10 POLL  +0x14 OVERRIDE
INA3221: MFG_ID reg 0xfe = 0x5449 ("TI"), DIE_ID reg 0xff = 0x322x.
"""
import mmap
import os
import struct
import sys
import time

BDF = sys.argv[1] if len(sys.argv) > 1 else "0000:17:00.0"
RES = f"/sys/bus/pci/devices/{BDF}/resource0"

BASE = 0x0000_D000
STRIDE = 0x20
CNTL, ADDR, TIMING, DATA, POLL, OVERRIDE = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14
CNTL_CYCLE_BUSY = 0x6000_0000
CNTL_STATUS_MASK = 0x07 << 24
STATUS_NAMES = {0: "OKAY", 1: "NO_ACK", 2: "TIMEOUT", 3: "BUS_BUSY"}
GEN_START, GEN_STOP, CMD_READ, GEN_RAB = 1 << 0, 1 << 1, 1 << 2, 1 << 4
BURST_SHIFT = 6
OVR_SIG_EN, OVR_SCL_IN, OVR_SDA_IN = 1 << 2, 1 << 4, 1 << 5


def open_bar0():
    fd = os.open(RES, os.O_RDWR | os.O_SYNC)
    mm = mmap.mmap(fd, 0, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
    return mm


def rd(mm, off):
    mm.seek(off)
    return struct.unpack("<I", mm.read(4))[0]


def wr(mm, off, val):
    mm.seek(off)
    mm.write(struct.pack("<I", val & 0xFFFF_FFFF))


def is_bad(v):
    return v == 0xFFFF_FFFF or (v & 0xFFF0_0000) == 0xBAD0_0000


def wait_idle(mm, cntl_reg, limit=2000):
    for _ in range(limit):
        v = rd(mm, cntl_reg)
        if is_bad(v):
            return None
        if (v & CNTL_CYCLE_BUSY) == 0:
            return v
        time.sleep(0.00001)
    return "TIMEOUT"


def i2c_read_reg16_be(mm, port, addr7, reg):
    """Mirror of pmgr_i2c::i2c_read_reg16_be (HW state machine, no bit-bang)."""
    cntl_reg = BASE + port * STRIDE + CNTL
    addr_reg = BASE + port * STRIDE + ADDR
    data_reg = BASE + port * STRIDE + DATA
    ovr_reg = BASE + port * STRIDE + OVERRIDE

    if wait_idle(mm, cntl_reg) in (None, "TIMEOUT"):
        return ("busy/reset", None)
    ovr = rd(mm, ovr_reg)
    if is_bad(ovr):
        return ("bad-override", None)
    if ovr & OVR_SIG_EN:
        wr(mm, ovr_reg, ovr & ~OVR_SIG_EN)
    wr(mm, addr_reg, (addr7 & 0x3FF) | (reg << 11))
    wr(mm, cntl_reg, GEN_START | GEN_STOP | CMD_READ | GEN_RAB | (2 << BURST_SHIFT))
    st = wait_idle(mm, cntl_reg)
    if st in (None, "TIMEOUT"):
        return ("timeout", None)
    status = (st & CNTL_STATUS_MASK) >> 24
    if status != 0:
        return (STATUS_NAMES.get(status, f"status{status}"), None)
    raw = rd(mm, data_reg)
    if is_bad(raw):
        return ("bad-data", None)
    return (None, ((raw & 0xFF) << 8) | ((raw >> 8) & 0xFF))


def main():
    mm = open_bar0()

    print("=== context ===")
    print(f"PMC_ENABLE(0x200)      = {rd(mm, 0x200):#010x}")
    print(f"PMC_ID(0x400/0x404)    = {rd(mm, 0x400):#010x} {rd(mm, 0x404):#010x}")
    out = rd(mm, 0x10CC)
    print(f"PMC_OUTPUT_0(0x10cc)   = {out:#010x}  pmgr_i2c_port_nr(bit27:24)={(out >> 24) & 0xF}")

    print("\n=== PMGR I2C port inventory (0..9) ===")
    live_ports = []
    for port in range(10):
        b = BASE + port * STRIDE
        cntl, addr, timing, poll, ovr = (rd(mm, b + o) for o in (CNTL, ADDR, TIMING, POLL, OVERRIDE))
        idle = (ovr & (OVR_SCL_IN | OVR_SDA_IN)) == (OVR_SCL_IN | OVR_SDA_IN)
        bad = any(is_bad(v) for v in (cntl, ovr))
        print(f"port {port}: CNTL={cntl:#010x} ADDR={addr:#010x} TIMING={timing:#010x} "
              f"POLL={poll:#010x} OVR={ovr:#010x} idle_high={idle} gated={bad}")
        if not bad:
            live_ports.append((port, idle))

    print("\n=== INA3221 MFG/DIE probe on non-gated ports ===")
    hits = []
    for port, idle in live_ports:
        if not idle:
            print(f"port {port}: skip (bus lines not idle-high, would NACK anyway)")
            continue
        for addr7 in range(0x40, 0x44):
            err_m, mfg = i2c_read_reg16_be(mm, port, addr7, 0xFE)
            err_d, die = i2c_read_reg16_be(mm, port, addr7, 0xFF)
            if err_m is None:
                tag = "MFG" if mfg == 0x5449 else "    "
                print(f"port {port} addr 0x{addr7:02x}: MFG={mfg:#06x} {tag} DIE={die if err_d is None else err_d}")
                if mfg == 0x5449:
                    hits.append((port, addr7))
            elif err_m not in ("NO_ACK", "TIMEOUT"):
                print(f"port {port} addr 0x{addr7:02x}: {err_m}")
    if not hits:
        print("no TI device answered on any idle-high port")

    print("\n=== if an INA3221 answered, its live channels ===")
    for port, addr7 in hits:
        names = ["CH1(shunt/bus)", "CH2", "CH3"]
        regs = [(0x01, 0x02), (0x03, 0x04), (0x05, 0x06)]
        cfg_err, cfg = i2c_read_reg16_be(mm, port, addr7, 0x00)
        print(f"port {port} addr 0x{addr7:02x} CONFIG={cfg if cfg_err is None else cfg_err}")
        for nm, (sh, bu) in zip(names, regs):
            e1, sh_v = i2c_read_reg16_be(mm, port, addr7, sh)
            e2, bu_v = i2c_read_reg16_be(mm, port, addr7, bu)
            print(f"  {nm}: shunt={sh_v if e1 is None else e1} bus={bu_v if e2 is None else e2}")


if __name__ == "__main__":
    main()

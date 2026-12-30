#!/usr/bin/env python3
"""Offline C-compile unit test for nv_rs_gp100_check_stopped(): which GPU it refuses, and why."""

from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests/kernel-module-gate"))
from c_fixture import CSource, compiled_c_harness


FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
enum system_states {
    SYSTEM_BOOTING, SYSTEM_SCHEDULING, SYSTEM_FREEING_INITMEM, SYSTEM_RUNNING,
    SYSTEM_HALT, SYSTEM_POWER_OFF, SYSTEM_RESTART, SYSTEM_SUSPEND,
};
struct device { int unused; };
struct pci_dev { struct device dev; unsigned short device; };
struct nv_rs_pci { struct pci_dev *pdev; };

static enum system_states system_state = SYSTEM_RUNNING;
static bool gp100_signed_gr;
static u32 reason, asked;
static char line[256];
static struct device *nv_rs_pci_device(struct nv_rs_pci *pci) { return &pci->pdev->dev; }
static u32 nv_rs_gp100_stop_reason(struct nv_rs_pci *pci) { (void)pci; asked++; return reason; }
#define to_pci_dev(d) ((struct pci_dev *)(d))
#define dev_err_ratelimited(dev, ...) ((void)(dev), snprintf(line, sizeof(line), __VA_ARGS__))
"""

CHECKS = r"""
int main(void)
{
    static const char *const why[] = {
        NULL, "register of a P100 changed", "did not work as expected", "of this card did not read",
        "did not put this card's registers back",
    };
    struct pci_dev pdev = { .device = 0x15f8 };
    struct nv_rs_pci pci = { &pdev };

    assert(!nv_rs_gp100_check_stopped(NULL));
    assert(!nv_rs_gp100_check_stopped(&pci) && asked == 1);
    for (reason = 1; reason <= 4; reason++) {
        assert(nv_rs_gp100_check_stopped(&pci) == -EIO);
        assert(strstr(line, "open REFUSED") && strstr(line, why[reason]));
    }
    /* With the signed firmware none opens once the machine goes down. A sleep is not that. */
    for (reason = 0, system_state = SYSTEM_RUNNING; system_state <= SYSTEM_SUSPEND; system_state++) {
        gp100_signed_gr = false;
        assert(!nv_rs_gp100_check_stopped(&pci));
        gp100_signed_gr = true;
        if (system_state == SYSTEM_RUNNING || system_state == SYSTEM_SUSPEND) {
            assert(!nv_rs_gp100_check_stopped(&pci));
            continue;
        }
        assert(nv_rs_gp100_check_stopped(&pci) == -ESHUTDOWN);
        assert(strstr(line, "open REFUSED") && strstr(line, "the machine goes down"));
    }
    /* Every other GPU opens, and nobody asks. */
    asked = 0;
    system_state = SYSTEM_RESTART;
    pdev.device = 0x1db1;
    assert(!nv_rs_gp100_check_stopped(&pci) && !asked);
    return 0;
}
"""


class Gp100StoppedTests(unittest.TestCase):
    def test_only_a_stopped_gp100_is_refused_with_its_reason(self) -> None:
        owner = CSource(ROOT / "kernel-open/nvidia/gpu_owner.c")
        src_text = "\n".join((
            FIXTURE,
            owner.function("static bool nv_rs_going_down("),
            owner.function("int nv_rs_gp100_check_stopped("),
            CHECKS,
        ))
        with compiled_c_harness("gp100_stopped", src_text, ("-std=c11",)) as binary:
            subprocess.run([str(binary)], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()

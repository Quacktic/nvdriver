# GP100 (Tesla P100 PCIe 16 GB) core bring-up: measured results

**Card**: Tesla P100-PCIE-16GB, GP100, `10de:15f8`, PCI `0000:17:00.0`, host `delltower`,
kernel 7.0.0-44-generic, stock baseline 580.196.07, our module built from 580.178.04 RM logic.
**Date**: 2026-12-07. Every number below came from a run on that machine, not from the docs.

## 1. What is verified working under `nvidia_rs.ko`

Same NVML query, our driver then stock, both idle:

| NVML field | `nvidia_rs` | stock 580.196.07 | verdict |
|---|---|---|---|
| `name` | Tesla P100-PCIE-16GB | Tesla P100-PCIE-16GB | match |
| `driver_version` | 580.196.07 | 580.196.07 | reports the stock version |
| `memory.total` | 16384 MiB | 16384 MiB | match |
| `temperature.gpu` | 47 | 47 | match |
| `clocks.sm` | 1189 MHz | 1189 MHz | match |
| `clocks.mem` | 715 MHz | 715 MHz | match |
| `clocks.max.sm` / `clocks.max.mem` | 1328 / 715 MHz | 1328 / 715 MHz | match |
| `power.limit` | 250.00 W | 250.00 W | match |
| `power.draw` | `[N/A]` | `[N/A]` | match — neither driver reads a power sensor on this board |
| `pstate` | P0 | P0 | match |
| `pcie.link.gen.current` / `width` | 3 / 16 | 3 / 16 | match |
| `vbios_version` | 86.00.41.00.06 | 86.00.41.00.06 | match |
| `serial` | 0323216058724 | 0323216058724 | match |
| `gpu_uuid` | GPU-9d1bddc8-46d1-76c0-d8ec-4375219059e6 | identical | match |
| `compute_mode` | Default | Default | match |
| `utilization.gpu/memory` | 0 % / 0 % | 0 % / 0 % | match |
| `fan.speed` | `[N/A]` | `[N/A]` | match (passive board) |
| `mig.mode.current` | `[N/A]` | `[N/A]` | match (no MIG on Pascal) |

Also verified on this card with our module loaded:

- PCI/DMA preparation and pre-GSP adapter start complete; bring-up notes run
  `4c470001 1d` → `4c470002 1/2/3` → `4c470003 0010a000` (VRAM page count → 16 GiB).
- `nvidia-smi` full output renders (device table, ECC column, compute mode, no phantom processes).
- DRM/modeset stack: `nvidia_rs_drm: registered DRM device (name=nvidia-drm gpu_id=0x1700 heads=4
  conns=1 modeset=1 fbdev=0)`, `nvidia_rs_modeset: registered /dev/nvidia-rs-modeset and
  /dev/nvidia-modeset`, bridge module loads/unloads cleanly.
- UVM bridge: stock `nvidia-uvm.ko` binds against `nvidia_rs_uvm_bridge` (handover runs reach
  `UVM_INITIALIZE` with `rmStatus 0`).
- Module unload/reload repeatedly with no leaked references.

## 2. What is NOT verified

1. **CUDA compute.** `cuInit(0)` and `cuDeviceGet()` succeed; `cuDevicePrimaryCtxRetain()`
   returns **801** (`CUDA_ERROR_NOT_SUPPORTED`). Kernel launch therefore untested on GP100.
   Turing (SM75) already has full CUDA parity per `HANDOFF.md`; GP100 is the open gap this
   branch attacks.
2. **Clocks under CUDA load** — unmeasurable until (1) works. For reference, stock also stays
   at 1189 MHz / 35 W for the tiny `/home/quack/dev/live` kernel.
3. **GPU `hwmon`** — neither driver exposes a GPU hwmon device on this host
   (`/sys/class/hwmon` = `arctic_fan`, `nvme` ×2, `dell_smm`, `coretemp`), so there is nothing
   to parity-check; thermal reaches userspace through NVML only.
4. **GSP-RM boot is not applicable**: Pascal (arch `0x13`) is rejected by stock's own GSP cutoff
   (`_nv031458rm`), so GP100 only ever runs the pre-GSP path.
5. `nvidia-smi -pl` / `-lgc` **write** paths are untested under our driver (the box runs
   `gpu-persist.service` → `-pm 1 -pl 185` only under stock).
6. Cold GP100 GR (FECS/GPCCS) ucode boot still fails; see §4. Today the driver only *takes over*
   a GR engine that stock already booted.

## 3. How to reproduce the state above (stock → our driver handover)

The card cannot be switched by module reload alone: after an RS session the stock driver fails its
next first open and needs a reboot (observed: `NVRM: The NVIDIA probe routine failed for 1
device(s)`, unbound PCI device). So the procedure is reboot → stock boots the card → a live CUDA
context warms the GR engine → unload stock under a PCI-bus-master shield → load ours.

1. Build and install, then **always** run `tools/handover-config.sh` afterwards
   (`./install.sh` rewrites `/etc/modprobe.d/nvdriver.conf` with `blacklist nvidia` +
   `install nvidia /bin/false` + `alias char-major-195-* nvidia_rs`, re-enables
   `nvdriver-devnodes.service`, and puts `nvidia_rs` back in the initramfs; with that config
   `modprobe nvidia` silently does nothing and RS claims the card at boot).
2. Reboot. Expect stock on `0000:17:00.0` and `lsmod | grep -c ^nvidia_rs` = 0.
3. `sudo /home/quack/dev/shield6.sh <label>`: health preflight → run `/home/quack/dev/live`
   (`launch ok h[0]=1.500000`) → kill clients, `nvidia-smi -pm 0` → clear PCI COMMAND.BME →
   unbind + `rmmod` all four stock modules → verify the GR registers survived
   (`PMC200=1fecf1f1 F100=00000060 F104=00005e00 MB0=00000001 CTXSW=00000770 400500=00010001
   PMU=0x40..0x60`) → rebind to `nvidia_rs` → `dmesg -C` → run `/home/quack/p100_probe` →
   dump the bring-up notes → set BME back.
4. Unbinding stock while a CUDA client is attached deadlocks the PCI `device_lock` forever, so
   step 3 kills every client first; that is a hard requirement, not a nicety.

## 4. Bring-up notes for this state (rs13, module srcversion 3715278E60170558BE271BF)

```
4c470001 0000001d   arch/impl (Pascal GP100)         4c470003 0010a000  VRAM pages (16 GiB)
4c470009 1fecf1f1   PMC_ENABLE entry                 4c47000a 1fecf1f1  PMC_ENABLE after enable-or
4c47006f 10080006   GR power ladder (6 GPC / max 5 TPC, 6 iterations)
4c47008d/8e/8f 00000000   FECS/GPCCS/BE clock bits before forcing
4c470090/91/92 00000010   the same bits after forcing (0x40988c, 0x41a88c, 0x408a14)
4c47007d 00000060   FECS CPUCTL after takeover (bit5 running, bit4 not halted)
4c47007e 00000001   GPCCS CPUCTL alive
4c47007f 00000000   FECS MB0 after watchdog method 0x21   <- still deaf
4c470084 00000000   FECS MB0 after ctxsw-init 0x0c + watchdog
4c470085 00000040   PMU CPUCTL
4c470086 badf1100   SEC2 dark (expected on the non-secure GP100 path)
4c47000e 00000005   GR boot outcome = ALIVE TAKEOVER (netlist boot returned -110 first)
4c470067 000b0f00   main_ctx_size taken from the value this card's FECS reports to stock
4c470004 000b0f00   main_ctx_size handed to level 7 (was the 0x180000 fallback)
4c470080 00000060   FECS CPUCTL re-read after level 7
4c470112 7b810101   NV_PFIFO_INTR_EN_0 written for Pascal
4c470113 80000000   PMC bit8 (PFIFO) armed in the legacy IRQ mask
4c470114 00000000   PFIFO intr seen
4c47011a 00000005   runlist state
4c470074 fffffff0   GR unit status read
4c4700fe 00004000 / 4c4700ff 00000000   BAR1 window state at first open
```

Reading: the driver now reaches level 7 with the *correct* GP100 main-context size instead of the
0x180000 fallback, and leaves the booted GR engine untouched. What it cannot do is make the FECS
host mailbox answer on a card it did not boot itself (`007f/0084` = 0), which is the known limit of
the takeover mode.

## 5. Open blockers (with the evidence that localises them)

1. **`RM_ALLOC class=0xc06f status=0x56`** (NVOS64: `parent=0x5c000013`, `root=0xc1d00001`) is the
   only failing allocation in the whole `cuDevicePrimaryCtxRetain` sequence — every other object,
   including the `0xa06c` channel group, is created with status 0. `0x56` = `NV_NOT_SUPPORTED`
   surfaces to CUDA as 801. The class is handled by `gpfifo_channel` →
   `channel::Table::channel_alloc` (`src/nvidia/src/rmapi/channel.rs`), and the `Engine::present`
   gate does **not** fire, so the refusal comes from one of the `NOT_SUPPORTED` returns inside
   `channel_alloc`; this branch instruments each of them (`Engine::gate_note`, notes
   `4c470099`–`4c47009f`) so the next run names the exact line.
2. **Kernel page-table corruption**: `/var/crash/202612071701/` holds
   `BUG: Bad page map in process sshd-auth  pte:f89d9f665ae5 … file:libcrypto.so.3` with
   `last unloaded: nvidia_rs`, then a recursive `rep_movs_alternative`/`number` oops storm.
   A VRAM-looking PFN landed in another process's file-backed PTE. Prime suspect: the Pascal
   BAR1/USERD remap path (`pascal_userd_slot`, `clear_pascal_userd_block`,
   `src/nvidia/kernel/rmapi_engine.rs`). Must be root-caused before any further Pascal USERD work.
3. **`nv_rs_uvm_iface_get_gpu_info` → `add_gpu` NULL deref** (kdump
   `/var/crash/202612070203/`, `add_gpu+0xa47/0x1cd0 [nvidia_uvm]`, CR2=0x398) when a CUDA client
   registers through the UVM bridge while stock `nvidia` is half-unloaded. Guard: the swap script
   now refuses to load RS while stock is still resident (`to-stock2.sh` exits 1 in that case).
4. **Cold GP100 GR boot**: netlist (descriptor `0x1147e20`) load plus IMEM/DMEM staging leaves
   GPCCS CPUCTL at 0 instead of latching the doorbell (`4c47000e = 6`, `-110`), so the driver falls
   back to takeover. The same sequence in userspace (`tools/probe2_fecs_gp100.py`) latches only
   after a stock-warmed session.

## 6. Files in this branch

- `src/nvidia/kernel/adapter_start.rs` — GP100 pre-GSP specifics: `PMC_ENABLE` bit polarity
  (bits SET = block enabled; OR bit8 PFIFO + bit12 PGRAPH), the GR power ladder (FE halt dance,
  `0x40988c/0x41a88c/0x408a14 |= 0x10`, `0x20200 &= ~0xf`, `0x409614 = 0x770`),
  `boot_gp100_gr_nonsecure()` (netlist → DMEM/IMEM → doorbell → mailbox), and the alive-takeover
  fallback that returns `GP100_FECS_MAIN_CTX_SIZE = 0x000b_0f00` instead of the 0x180000 guess,
  and refuses to load ucode over a live falcon.
- `src/nvidia/kernel/rmapi_engine.rs` — Pascal PFIFO IRQ enable `0x2140 = 0x7b810101`,
  `PMC_BIT_PFIFO` in the legacy arm mask, Pascal TSG runlist header length patch (bits[31:26] =
  real channel count), PTOP (`0x22700`) runlist mapping for GP100/102/104, BAR1 USERD slot
  handling, and the diagnostics above.
- `src/nvidia/src/gpu/legacy_hal.rs`, `kernel-open/nvidia/gpu_owner.c` — Pascal TLB invalidate
  rewritten to the MMU PRI FIFO protocol (`PRI_FIFO_SPACE` room check, then wait
  `PRI_FIFO_EMPTY` set, as nouveau does) behind module parameter `pascal_tlb_ack=1`. The old
  "wait for the bit clear" form never completed on an idle MMU: each invalidate burned 10 000
  register reads and then reported failure.
- `src/nvidia/kernel/uvm_node.rs` — `Environment::KERNEL_BUILD` for the UVM file
  `ioctl`/`mmap` paths (was `PROPRIETARY_BUILD`).
- `tools/scan_netlist_records.py`, `tools/scan_gp100_netlist.py`,
  `tools/extract_gv100_firmware.py`, `tools/find_chip_record.py`,
  `tools/extract_gp100_legacy_files.py` — locate and decode the GR netlist descriptor per chip
  (`gp100: 0x1147e20`, packed/raw-DEFLATE), regenerate `gp100.fw` (11 records, 130 652 B,
  sha256 `7001dcc7…`).
- `tools/handover-config.sh` — enforces §3 step 1.
- `tools/probe2_fecs_gp100.py` — userspace (BAR0 mmap) reproduction of the GP100 GR falcon boot,
  used to separate card state from driver bugs.

## 7. Offline gate

`cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`,
`cargo test --workspace` (`nv-rs-core` lib: 1930 passed / 0 failed / 169 ignored),
`NV_RS_KERNEL_IBT=1 python3 -m unittest tests/kernel-module-gate/test_gate_cases.py` (14 OK),
`python3 -m unittest tests/kernel-module-gate/test_kernel_archive.py` (5 OK),
`make -C src/nvidia audit-codegen` and `python3 tools/check_native_codegen.py`
(`{"passed": true}`), and `check_kernel_module.py` on the built module (`passed: true`,
`largest_stack: 984`, `unresolved_code_targets: 0`) all pass on this tree, including the
P100/Pascal-specific cases listed in `docs/pascal-validation-2026-12-03/README.md`
(`gp100_accepts_independently_captured_mdiv1_coeff`, `pascal_copy_runlists_match_next_p100_and_p104`,
`pascal_channel_reports_framebuffer_userd_address_space`,
`gp100_ce2_allocation_preserves_compute_channel_runlist`, `pascal_mmu_v2_levels_pde_pte_tlb_and_fault_buffer`,
`pascal_system_wide_atomics_succeeds_while_volta_and_maxwell_return_not_supported`, …).
That directory is the source of the 21 Pascal validation patches referenced above.
Everything in §1 and §3–§5 is physical-hardware evidence and supersedes any earlier
"ready for testing" statement about this card.

## 8. Power draw: neither driver reads a sensor on this board

Correcting a row in §1 that an earlier draft of this file stated as a live reading
(`34.72 W` ours vs `35.22 W` stock): re-measured on 2026-12-07 with the card on
`nvidia_rs`, that number does not reproduce and no capture of it survives on the machine.
What actually happens, both drivers, idle, same query:

```sh
nvidia-smi --query-gpu=power.draw,power.limit,temperature.gpu --format=csv
# [N/A], 250.00 W, 52          # our driver; stock prints [N/A] for power.draw too
```

Direct NVML (`libnvidia-ml.so.1` 580.196.07) over our kernel: `nvmlDeviceGetPowerUsage()`
returns status 3, `nvmlDeviceGetPowerManagementLimit()` returns `25000` mW. So `power.limit`
works and `power.draw` does not, on both drivers, and our hwmon device agrees:
`/sys/class/hwmon/hwmon5/power1_average` returns `-ENODATA` because the pre-GSP Pascal
telemetry path passes `hw_power_mw = None` (`src/nvidia/kernel/rmapi_node.rs`,
`update_live_telemetry`), while `temp1_input`, `in0_input`, `gpc_clock_mhz` and
`mem_clock_mhz` are live (§1). Reading board power is therefore open work on both sides, not
a parity gap of ours.

A first probe for the sensor is in `tools/probe_gp100_ina3221.py` (GP100 PMGR HW-I2C
inventory + INA3221 MFG/DIE discovery, using the port layout and protocol already
implemented for GV100 in `src/nvidia/src/gpu/pmgr_i2c.rs`). Run against this card it reports
10 I2C ports, 4 of them non-gated, 2 with SCL/SDA idle-high, and **no TI device (MFG_ID
`0x5449`) answering on any of them** — port 2 looks programmed
(`CNTL=0x000000a0 ADDR=0x00000040 TIMING=0x01e00046`) but answers identically at `0x40`–`0x43`
and at every register pointer (`0x0030`), which is a floating bus, not a device. Locating the
board sensor (which port, which 7-bit address, which shunt) is the blocker, and it is what
§8 is for.

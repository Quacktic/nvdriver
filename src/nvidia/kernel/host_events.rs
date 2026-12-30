//! RM events from the engines' non-stall interrupts of a GP100, a GP102 and a GV100. The GA10x part and what the events
//! are for: `ga10x_events.rs`.
//!
//! The interrupts are the PMC non-stall tree (`NV_PMC_INTR(1)` 0x104, enables set 0x164 / clear 0x184), one bit per
//! engine as `NV_PTOP_DEVICE_INFO` gives it (nouveau `gk104_top_parse`). Sources: GR 0x400120 bit 1, each copy engine's
//! `CE_INTR_STATUS` 0x104410 + 0x80 i bit 1 (write 1 to clear), and on a GV100 PFIFO 0x2100 bit 31, a channel's own
//! interrupt method (stock 580.178.04's GV100 code `_nv028247rm`, run offline). The MSI re-arms by `NV_XVE` 0x88704 = 0
//! (nouveau `gp100_pci_msi_rearm`).
//!
//! The GPU has one MSI vector, and its cold IRQ owner (`irq.rs`) holds it. So the callbacks here wrap nvdriver's own
//! (`LIVE_IRQ_OPS`: PFIFO and PGRAPH errors) on that owner when `live_pci_irq` is on, or run alone on it when it is off.
use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, Ordering};

use crate::ga10x_events::{
    fast_post_nonstall, post, rd, wr, wr_rc, MSI_REARM, SLOT_FIFO, SLOT_NVDEC0, SLOT_NVENC0, SLOT_SEC2,
};
use crate::ga10x_gsp::{self, EINVAL, ENODEV};
use crate::irq::{IrqCallbacks, HANDLED, MSI, NONE, WAKE_THREAD};
use crate::rmapi_engine::EngineArchMode;
use nv_rs_core::fifo::load::INTERRUPT as PFIFO_INTR_0;
use nv_rs_core::gpu::bar0_poll::is_pri_fault_word;
use nv_rs_core::gpu::gv100_irq_service::{PFIFO_INTR_0_CHANNEL_INTR, PMC_BIT_PFIFO};
use nv_rs_core::gpu::intr_routing::{pci_present_mask, rate_tick, Routing};
use nv_rs_core::gpu::legacy_hal::chip::ChipId;
use nv_rs_core::gpu::{gp104_nonstall, gv100::nonstall};

unsafe extern "C" {
    fn nv_rs_irq_bind(irq: *mut c_void, ops: *const IrqCallbacks, ctx: *mut c_void) -> i32;
    fn nv_rs_irq_arm(irq: *mut c_void) -> i32;
    fn nv_rs_irq_arm_with(
        irq: *mut c_void,
        bound: unsafe extern "C" fn(*mut c_void) -> i32,
        unmask: unsafe extern "C" fn(*mut c_void) -> i32,
    ) -> i32;
    fn nv_rs_irq_mode(irq: *const c_void) -> u32;
    fn nv_rs_pci_fifo_irq_lock(pci: *mut c_void) -> usize;
    fn nv_rs_pci_fifo_irq_unlock(pci: *mut c_void, flags: usize);
    fn nv_rs_rmapi_engine_events_later();
    fn nv_rs_ga10x_events_enabled() -> bool;
    fn nv_rs_gp100_events() -> u32;
    fn nv_rs_gp102_events() -> u32;
    fn nv_rs_host_events_lock() -> usize;
    fn nv_rs_host_events_unlock(flags: usize);
}

/// Serializes bind, close and reuse of an entry with the deferred retry (`spin_lock_irqsave`). A leaf lock: no
/// `nv_rs_irq_*` call, no sleep and no note under it.
struct EventsLock(usize);

impl EventsLock {
    fn acquire() -> Self {
        // SAFETY: `Drop` gives the returned IRQ flags back.
        Self(unsafe { nv_rs_host_events_lock() })
    }
}

impl Drop for EventsLock {
    fn drop(&mut self) {
        // SAFETY: `self.0` holds the IRQ flags of `nv_rs_host_events_lock`.
        unsafe { nv_rs_host_events_unlock(self.0) };
    }
}

/// One entry per GPU of the live engine.
const MAX_ENTRIES: usize = crate::rmapi_engine::MAX_LIVE_GPUS;

/// What differs between the chips. The rest is the same on all three: the PMC non-stall tree, the copy engines'
/// `CE_INTR_STATUS` (`0x104410 + 0x80 i`, acknowledged with bit 1) and the MSI re-arm (`0x88704 = 0`).
pub(crate) struct Chip {
    /// The module parameter that turns the events on.
    enabled: fn() -> bool,
    /// The copy engines that exist (bit `i` = LCE `i`). PTOP can list more.
    ce_present: fn(*mut c_void) -> u32,
    /// The bits of `NV_PGRAPH_INTR_NONSTALL` (`0x400120`) that count as an event and are acknowledged.
    gr_ack: u32,
    /// PFIFO bit 31 (`0x2100`), a channel's own interrupt method, goes to the non-stall tree.
    fifo: bool,
}

static GP100: Chip = Chip {
    // SAFETY: reads a module parameter.
    enabled: || unsafe { nv_rs_gp100_events() } & 1 != 0,
    ce_present: |pci| pci_present_mask(rd(pci, 0x8_8000)),
    gr_ack: 2,
    fifo: false,
};
static GP102: Chip = Chip {
    // SAFETY: reads a module parameter.
    enabled: || unsafe { nv_rs_gp102_events() } & 1 != 0,
    ce_present: |_| 0x0f,
    gr_ack: 2,
    fifo: false,
};
static GV100: Chip = Chip {
    // SAFETY: reads a module parameter.
    enabled: || unsafe { nv_rs_ga10x_events_enabled() },
    ce_present: |_| u32::MAX,
    // Every pending bit, so that an interrupt without the semaphore bit leaves nothing that masks GR for good.
    gr_ack: u32::MAX,
    fifo: true,
};

/// The record of a chip whose events this file handles; `None` for all others.
pub(crate) fn chip(arch: EngineArchMode) -> Option<&'static Chip> {
    match arch {
        EngineArchMode::Pascal(ChipId::Gp100) => Some(&GP100),
        EngineArchMode::Pascal(ChipId::Gp102) => Some(&GP102),
        EngineArchMode::VoltaGv100 => Some(&GV100),
        _ => None,
    }
}

/// The events of one GPU.
struct HostEvents {
    chip: &'static Chip,
    p4: Option<gp104_nonstall::Sources>,
    p4_mask_attempted: AtomicBool,
    p4_mask_dirty: AtomicBool,
    pci: AtomicPtr<c_void>,
    owner: *mut c_void,
    /// nvdriver's own callbacks and their context (`live_pci_irq` on); `inner_ctx` null = ours alone.
    inner: Option<IrqCallbacks>,
    inner_ctx: *mut c_void,
    /// True when `inner` is `rmapi_engine::LIVE_IRQ_OPS`, so temporary rearm
    /// (`nv_rs_irq_arm_with` with `owner->top_lock` already held) dispatches
    /// directly to `live_irq_unmask_under_top_lock` without function-pointer
    /// address comparisons.
    inner_is_live_irq: bool,
    inner_woke: AtomicBool,
    gpu: AtomicU32,
    mask: AtomicU32,
    /// `0` = PTOP decoded, `1` = BAR0 fault, `2` = unfinished descriptor chain.
    routing_error: u32,
    gr_bit: u32,
    ce_bit: [u32; 9],
    pending: AtomicU32,
    on: AtomicBool,
    /// Incremented whenever the entry is (re)bound or its owner closed, so a deferred snapshot
    /// that swapped `pending` around the change drops the word instead of restoring it.
    generation: AtomicU32,
    stuck: AtomicU32,
    /// Interrupts that left PFIFO pending: start of the window (ns) and their number in it.
    fifo_left_start: AtomicU64,
    fifo_left: AtomicU32,
    irqs: AtomicU64,
    posts: AtomicU64,
    busy: AtomicU64,
}

struct Table([core::cell::UnsafeCell<HostEvents>; MAX_ENTRIES]);
// SAFETY: `EventsLock` serializes bind, close and reuse of an entry; what the interrupt changes is atomic.
unsafe impl Sync for Table {}

#[allow(clippy::declare_interior_mutable_const)]
const EMPTY: core::cell::UnsafeCell<HostEvents> = core::cell::UnsafeCell::new(HostEvents {
    chip: &GV100,
    p4: None,
    p4_mask_attempted: AtomicBool::new(false),
    p4_mask_dirty: AtomicBool::new(false),
    pci: AtomicPtr::new(core::ptr::null_mut()),
    owner: core::ptr::null_mut(),
    inner: None,
    inner_ctx: core::ptr::null_mut(),
    inner_is_live_irq: false,
    inner_woke: AtomicBool::new(false),
    gpu: AtomicU32::new(0),
    mask: AtomicU32::new(0),
    routing_error: 0,
    gr_bit: u32::MAX,
    ce_bit: [u32::MAX; 9],
    pending: AtomicU32::new(0),
    on: AtomicBool::new(false),
    generation: AtomicU32::new(0),
    stuck: AtomicU32::new(0),
    fifo_left_start: AtomicU64::new(0),
    fifo_left: AtomicU32::new(0),
    irqs: AtomicU64::new(0),
    posts: AtomicU64::new(0),
    busy: AtomicU64::new(0),
});
static ENTRIES: Table = Table([EMPTY; MAX_ENTRIES]);

const PMC_INTR_NONSTALL: u32 = 0x104;
const PMC_INTR_EN_SET_NONSTALL: u32 = 0x164;
const PMC_INTR_EN_CLEAR_NONSTALL: u32 = 0x184;
const PMC_INTR_EN_NONSTALL: u32 = 0x144;
const ESTALE: i32 = -116;
/// More interrupts than this in a row, within a second, that leave PFIFO pending mask it until an owner reopen (stock
/// divergence SD-221).
const FIFO_LEFT_LIMIT: u32 = 10_000;

/// The FIFO interrupt lock of a bound IRQ owner. The callbacks hold only the PCI token, not a `GpuLease`.
struct FifoIrqGuard {
    pci: *mut c_void,
    flags: usize,
}

impl FifoIrqGuard {
    fn acquire(pci: *mut c_void) -> Self {
        // SAFETY: `pci` is the live adapter token of this bound IRQ owner.
        let flags = unsafe { nv_rs_pci_fifo_irq_lock(pci) };
        Self { pci, flags }
    }
}

impl Drop for FifoIrqGuard {
    fn drop(&mut self) {
        // SAFETY: matches the lock in `acquire` on the same live token.
        unsafe { nv_rs_pci_fifo_irq_unlock(self.pci, self.flags) };
    }
}

/// Rejects PRI fault words on every register sample taken by `gp104_nonstall`.
struct P4IrqTopIo(*mut c_void);

impl nv_rs_core::gpu::registers::RegisterIo for P4IrqTopIo {
    fn read32(&mut self, offset: u32) -> Result<u32, nv_rs_abi::NvStatus> {
        let value = crate::rmapi_engine::IrqTopIo(self.0).read32(offset)?;
        if is_pri_fault_word(value) {
            return Err(nv_rs_core::rmapi::status::INVALID_STATE);
        }
        Ok(value)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), nv_rs_abi::NvStatus> {
        crate::rmapi_engine::IrqTopIo(self.0).write32(offset, value)
    }
}

/// Maps the slots of `gp104_nonstall` (11 to 15) to the shared slots.
fn translate_p4_events(p4_events: u32) -> u32 {
    let mut out = p4_events & 0x1f;
    for (from, to) in [
        (11, SLOT_FIFO),
        (12, SLOT_NVENC0),
        (13, SLOT_NVENC0 + 1),
        (14, SLOT_SEC2),
        (15, SLOT_NVDEC0),
    ] {
        if p4_events & (1 << from) != 0 {
            out |= 1 << to;
        }
    }
    out
}

/// Masks all GP104 non-stall sources. `Ok(true)` when the readback confirms it, `Ok(false)` when bits stay on.
fn mask_p4_checked(pci: *mut c_void) -> Result<bool, ()> {
    use nv_rs_core::gpu::registers::RegisterIo;
    let _guard = FifoIrqGuard::acquire(pci);
    let mut io = P4IrqTopIo(pci);
    nonstall::set_enabled(&mut io, true, false).map_err(|_| ())?;
    io.read32(PMC_INTR_EN_NONSTALL)
        .map(|enabled| enabled == 0)
        .map_err(|_| ())
}

impl HostEvents {
    fn is_msi(&self) -> bool {
        // SAFETY: `owner` is set before bind and stays live until owner close.
        unsafe { nv_rs_irq_mode(self.owner) == MSI }
    }

    fn rearm(&self) {
        if self.p4.is_none() || self.is_msi() {
            wr(self.pci.load(Ordering::Relaxed), MSI_REARM, 0);
        }
    }

    fn top_p4(&self) -> (bool, bool) {
        let pci = self.pci.load(Ordering::Relaxed);
        let Some(sources) = &self.p4 else {
            return (false, false);
        };
        let mut events = 0;
        let mut io = P4IrqTopIo(pci);
        match gp104_nonstall::pending(&mut io, sources) {
            Ok(true) => {}
            Ok(false) | Err(_) => return (false, false),
        }
        let status = gp104_nonstall::service(&mut io, sources, &mut events);
        let ok = matches!(status, Ok(nv_rs_abi::NvStatus::OK));
        let events = translate_p4_events(events);
        if events != 0 {
            let rem = fast_post_nonstall(self.gpu.load(Ordering::Acquire), events);
            if rem != events {
                self.posts.fetch_add(1, Ordering::Relaxed);
            }
            if rem != 0 {
                self.pending.fetch_or(rem, Ordering::AcqRel);
            }
            return (true, ok);
        }
        (ok, ok || status.is_err())
    }

    fn mask_p4_hw(&self) -> i32 {
        self.on.store(false, Ordering::Release);
        let pci = self.pci.load(Ordering::Relaxed);
        self.p4_mask_attempted.store(true, Ordering::Release);
        self.p4_mask_dirty.store(true, Ordering::Release);
        match mask_p4_checked(pci) {
            // ESTALE makes the adapter fail closed instead of remaining armed with `on` false.
            Err(()) | Ok(false) => ESTALE,
            Ok(true) => {
                self.p4_mask_dirty.store(false, Ordering::Release);
                0
            }
        }
    }

    fn unmask_p4_hw(&self) -> i32 {
        let pci = self.pci.load(Ordering::Relaxed);
        let rc = {
            let _guard = FifoIrqGuard::acquire(pci);
            let mut io = P4IrqTopIo(pci);
            self.on.store(true, Ordering::Release);
            let mut rc = if self.is_msi() {
                wr_rc(pci, MSI_REARM, 0)
            } else {
                0
            };
            if rc == 0 && nonstall::set_enabled(&mut io, true, true).is_err() {
                rc = ENODEV;
            }
            if rc != 0 {
                self.on.store(false, Ordering::Release);
            }
            rc
        };
        core::sync::atomic::fence(Ordering::SeqCst);
        if rc == 0 && self.pending.load(Ordering::Relaxed) != 0 {
            // SAFETY: this only schedules the deferred event worker.
            unsafe { nv_rs_rmapi_engine_events_later() };
        }
        rc
    }

    /// The PMC non-stall bits: GR and the copy engines (LCE) from `NV_PTOP_DEVICE_INFO`, which does not list PFIFO.
    fn ptop(&mut self) {
        let pci = self.pci.load(Ordering::Relaxed);
        let ce_present = (self.chip.ce_present)(pci);
        let (routing, error) = match Routing::from_ptop(
            |i| Some(rd(pci, 0x2_2700 + 4 * i)),
            ce_present,
        ) {
            Ok(routing) => (routing, 0),
            Err(nv_rs_core::gpu::intr_routing::PtopError::Bar0Failed) => (Routing::NONE, 1),
            Err(nv_rs_core::gpu::intr_routing::PtopError::IncompleteChain) => {
                (Routing::NONE, 2)
            }
        };
        self.routing_error = error;
        self.gr_bit = routing.gr_bit;
        self.ce_bit = routing.ce_bit;
        let mut m = routing.nonstall_mask();
        if m != 0 && self.chip.fifo {
            m |= PMC_BIT_PFIFO;
        }
        self.mask
            .store(m & !self.stuck.load(Ordering::Relaxed), Ordering::Release);
    }

    /// Hard IRQ: clears our sources, posts nothing; `got` slots into `pending`. A pending bit whose source we cannot
    /// find would send the MSI again at once: that engine's events stay off.
    fn top(&self) -> bool {
        let pci = self.pci.load(Ordering::Relaxed);
        self.irqs.fetch_add(1, Ordering::Relaxed);
        let raw = rd(pci, PMC_INTR_NONSTALL);
        let mask = self.mask.load(Ordering::Acquire);
        let p = raw & mask;
        if p == 0 || raw == u32::MAX {
            return false;
        }
        let (mut got, mut stuck) = (0u32, 0u32);
        let mut fifo = (0, 0);
        if self.gr_bit < 32 && p & (1 << self.gr_bit) != 0 {
            let s = rd(pci, 0x40_0120);
            let ack = s & self.chip.gr_ack;
            if ack != 0 && s != u32::MAX {
                wr(pci, 0x40_0120, ack);
                got |= 1;
            } else {
                stuck |= 1 << self.gr_bit;
            }
        }
        for (i, &b) in self.ce_bit.iter().enumerate() {
            if b >= 32 || p & (1 << b) == 0 {
                continue;
            }
            let r = 0x10_4410 + 0x80 * i as u32;
            let s = rd(pci, r);
            if s != u32::MAX && s & 2 != 0 {
                wr(pci, r, 2);
                got |= 1 << (1 + i);
            } else {
                stuck |= 1 << b;
            }
        }
        if p & PMC_BIT_PFIFO != 0 {
            // Acknowledged before the post, as stock does: a method that runs after this write sends a new interrupt.
            let shown = |s| !is_pri_fault_word(s) && s & PFIFO_INTR_0_CHANNEL_INTR != 0;
            let s = rd(pci, PFIFO_INTR_0);
            let mut after = s;
            if shown(s) {
                wr(pci, PFIFO_INTR_0, PFIFO_INTR_0_CHANNEL_INTR);
                got |= 1 << SLOT_FIFO;
                after = rd(pci, PFIFO_INTR_0);
            }
            if !shown(after) && !is_pri_fault_word(after) {
                // Bit 31 is clear, before or after the acknowledge: only interrupts in a row that leave it count.
                self.fifo_left.store(0, Ordering::Relaxed);
            } else if self.fifo_left_too_often() {
                stuck |= PMC_BIT_PFIFO;
                fifo = (s, after);
            }
        }
        // A write that fails masks nothing: the bits stay ours, and the next interrupt tries again.
        if stuck != 0 && wr_rc(pci, PMC_INTR_EN_CLEAR_NONSTALL, stuck) == 0 {
            self.mask.fetch_and(!stuck, Ordering::AcqRel);
            self.stuck.fetch_or(stuck, Ordering::AcqRel);
            if stuck & PMC_BIT_PFIFO != 0 {
                ga10x_gsp::error(
                    pci,
                    b"host events: PFIFO non-stall interrupt stays pending, masked (GPU, 0x2100, after the acknowledge, limit)\0",
                    u64::from(self.gpu.load(Ordering::Relaxed)),
                    u64::from(fifo.0),
                    u64::from(fifo.1),
                    u64::from(FIFO_LEFT_LIMIT),
                );
            }
        }
        if got != 0 {
            let rem = fast_post_nonstall(self.gpu.load(Ordering::Acquire), got);
            if rem != got {
                self.posts.fetch_add(1, Ordering::Relaxed);
            }
            if rem != 0 {
                self.pending.fetch_or(rem, Ordering::AcqRel);
            }
        }
        true
    }

    /// Counts an interrupt that left PFIFO pending; true above [`FIFO_LEFT_LIMIT`] in a row, within a second.
    fn fifo_left_too_often(&self) -> bool {
        let (start, count, trip) = rate_tick(
            self.fifo_left_start.load(Ordering::Relaxed),
            self.fifo_left.load(Ordering::Relaxed),
            ga10x_gsp::now_ns(),
            1_000_000_000,
            FIFO_LEFT_LIMIT,
        );
        self.fifo_left_start.store(start, Ordering::Relaxed);
        self.fifo_left.store(count, Ordering::Relaxed);
        trip
    }

    fn mask_hw(&self) {
        self.on.store(false, Ordering::Release);
        let pci = self.pci.load(Ordering::Relaxed);
        wr(
            pci,
            PMC_INTR_EN_CLEAR_NONSTALL,
            self.mask.load(Ordering::Relaxed) | self.stuck.load(Ordering::Relaxed),
        );
    }

    fn unmask_hw(&self, owner_arm: bool) -> i32 {
        let retry = if owner_arm {
            self.stuck.fetch_and(!PMC_BIT_PFIFO, Ordering::AcqRel) & PMC_BIT_PFIFO
        } else {
            0
        };
        let m = self.mask.fetch_or(retry, Ordering::AcqRel) | retry;
        if owner_arm {
            self.fifo_left.store(0, Ordering::Relaxed);
        }
        if m == 0 && owner_arm {
            return ENODEV;
        }
        self.on.store(true, Ordering::Release);
        let pci = self.pci.load(Ordering::Relaxed);
        let mut rc = if m == 0 { 0 } else { wr_rc(pci, MSI_REARM, 0) };
        if rc == 0 && m != 0 {
            rc = wr_rc(pci, PMC_INTR_EN_SET_NONSTALL, m);
        }
        if rc != 0 {
            // Nothing was enabled: a masked PFIFO stays masked for the next arm.
            self.on.store(false, Ordering::Release);
            self.mask.fetch_and(!retry, Ordering::AcqRel);
            self.stuck.fetch_or(retry, Ordering::AcqRel);
        }
        core::sync::atomic::fence(Ordering::SeqCst); // `on` is visible before `pending` is read
        if rc == 0 && self.pending.load(Ordering::Relaxed) != 0 {
            // The interrupt thread gave up on this event because a recovery held the RM API lock and turned the interrupt
            // off. Its bit in the GPU is acknowledged, so it would wait for another interrupt or another run of the work.
            // SAFETY: only schedules a work item.
            unsafe { nv_rs_rmapi_engine_events_later() };
        }
        rc
    }

    /// Enabled stall interrupts still pending (`NV_PMC_INTR(0)` & `NV_PMC_INTR_EN(0)`); 0 if a read fails.
    fn stall_left(&self) -> u32 {
        let pci = self.pci.load(Ordering::Relaxed);
        let raw = rd(pci, 0x100);
        let en = rd(pci, 0x140);
        if is_pri_fault_word(raw) || is_pri_fault_word(en) {
            0
        } else {
            raw & en
        }
    }
}

fn note_ptop_error(pci: *mut c_void, gpu: u32, error: u32) {
    if error != 0 {
        ga10x_gsp::note(
            pci,
            b"host events: PTOP routing rejected (GPU, error)\0",
            u64::from(gpu),
            u64::from(error),
            0,
            0,
        );
    }
}

// nvdriver's callbacks and ours on the one MSI. nvdriver's top half goes first: it masks its pending stall bits
// before ours re-arms the MSI. The GPU sends no MSI until the last one is re-armed (0x88704 = 0), and an MSI for a
// stall interrupt nvdriver's top half leaves alone ended with no re-arm (every later RM event of the GPU then
// waited for libcuda's poll). So the MSI is re-armed after nvdriver's thread, and at the end of each top half that
// does not wake it; an enabled stall interrupt still pending there gets a second look from nvdriver's top half and
// is masked if nvdriver leaves it again (it would send the MSI again at once; nvdriver's storm breaker masks such
// bits too, and its next unmask enables them again). Only what was pending before and after that look is masked, any
// bit already clear after the mask is enabled again, and a last look finds one that came back.

unsafe extern "C" fn mask(ctx: *mut c_void) -> i32 {
    // SAFETY: `ctx` is the static `HostEvents` bound with these callbacks.
    let e = unsafe { &*ctx.cast::<HostEvents>() };
    if e.p4.is_some() {
        return e.mask_p4_hw();
    }
    let rc = match e.inner {
        // SAFETY: the stall context stays live for the binding.
        Some(inner) => unsafe { (inner.mask)(e.inner_ctx) },
        None => 0,
    };
    // The adapter returns this error without a rollback and its callers do not arm again: the healthy
    // non-stall events stay enabled.
    if rc == 0 {
        e.mask_hw();
    }
    rc
}

unsafe extern "C" fn unmask(ctx: *mut c_void) -> i32 {
    // SAFETY: bound with a static `HostEvents`.
    unsafe { unmask_mode(ctx, true) }
}

unsafe extern "C" fn unmask_preserving_pfifo(ctx: *mut c_void) -> i32 {
    // SAFETY: the adapter verified the bound callback.
    unsafe { unmask_mode(ctx, false) }
}

/// Arms the owner again after a recovery. The non-stall enables of an owner bound here come on with the stall enables,
/// and a PFIFO bit masked because it stayed pending stays masked. An owner with other callbacks is only armed.
///
/// # Safety
/// The caller must hold the live IRQ owner through this arm.
pub(crate) unsafe fn rearm_preserving_nonstall(irq: *mut c_void) -> i32 {
    // SAFETY: the caller holds the owner and the adapter verifies its bound callback.
    unsafe { nv_rs_irq_arm_with(irq, unmask, unmask_preserving_pfifo) }
}

unsafe fn unmask_mode(ctx: *mut c_void, owner_arm: bool) -> i32 {
    // SAFETY: the owner is bound with a static `HostEvents`. The chained stall context stays live for the binding.
    unsafe {
        let e = &*ctx.cast::<HostEvents>();
        if e.p4.is_some() {
            return e.unmask_p4_hw();
        }
        let mut rc = match e.inner {
            Some(_) if !owner_arm && e.inner_is_live_irq => {
                crate::rmapi_engine::live_irq_unmask_under_top_lock(e.inner_ctx)
            }
            Some(inner) => (inner.unmask)(e.inner_ctx),
            None => 0,
        };
        // Without a healthy stall source nothing was enabled and nothing has failed: the non-stall
        // sources alone decide, and with none of those the arm fails.
        let no_stall = rc == crate::rmapi_engine::UNMASK_NO_HEALTHY_STALL;
        if no_stall {
            rc = -5;
        }
        let retry_pfifo = owner_arm && e.stuck.load(Ordering::Acquire) & PMC_BIT_PFIFO != 0;
        if e.mask.load(Ordering::Acquire) != 0 || retry_pfifo
            || (owner_arm && e.inner.is_none()) || (!owner_arm && rc == 0)
        {
            // Arm healthy non-stall sources or publish delivery after a successful stall-only arm.
            // An error of theirs is the arm's result, but their success does not hide a failed stall enable.
            let hw = e.unmask_hw(owner_arm);
            if rc == 0 || no_stall || hw != 0 {
                rc = hw;
            }
        }
        rc
    }
}

unsafe extern "C" fn top(ctx: *mut c_void, vector: u32) -> u32 {
    // SAFETY: bound with a static `HostEvents`, whose stall context stays live for the binding.
    unsafe {
        let e = &*ctx.cast::<HostEvents>();
        if e.p4.is_some() {
            let (handled, rearm) = e.top_p4();
            if rearm {
                e.rearm();
            }
            if !handled {
                return NONE;
            }
            return if e.pending.load(Ordering::Acquire) != 0 {
                WAKE_THREAD
            } else {
                HANDLED
            };
        }
        let Some(inner) = e.inner else {
            if !e.top() {
                return NONE;
            }
            wr(e.pci.load(Ordering::Relaxed), MSI_REARM, 0);
            return if e.pending.load(Ordering::Acquire) != 0 { WAKE_THREAD } else { HANDLED };
        };
        let look = || (inner.top)(e.inner_ctx, vector);
        let mut a = look();
        let ours = e.top();
        let pci = e.pci.load(Ordering::Relaxed);
        let mut left = if a == WAKE_THREAD { 0 } else { e.stall_left() };
        if left != 0 {
            a = look();
            left = if a == WAKE_THREAD { 0 } else { left & e.stall_left() };
        }
        if left != 0 {
            wr(pci, 0x180, left);
            let raw = rd(pci, 0x100);
            let clear = if is_pri_fault_word(raw) { 0 } else { left & !raw };
            if clear != 0 {
                wr(pci, 0x160, clear);
            }
            a = look();
        }
        let pending = e.pending.load(Ordering::Acquire) != 0;
        if a == WAKE_THREAD {
            e.inner_woke.store(true, Ordering::Release);
            return WAKE_THREAD; // re-armed after the thread
        }
        wr(pci, MSI_REARM, 0);
        if pending {
            WAKE_THREAD
        } else if a == HANDLED || ours || left != 0 {
            HANDLED
        } else {
            NONE
        }
    }
}

unsafe extern "C" fn thread(ctx: *mut c_void, vector: u32) {
    // SAFETY: as in [`top`].
    unsafe {
        let e = &*ctx.cast::<HostEvents>();
        if e.inner_woke.swap(false, Ordering::AcqRel) {
            if let Some(inner) = e.inner {
                (inner.thread)(e.inner_ctx, vector);
            }
            wr(e.pci.load(Ordering::Relaxed), MSI_REARM, 0);
        }
        if e.on.load(Ordering::Acquire) {
            post(
                e.gpu.load(Ordering::Acquire),
                &e.pending,
                &e.on,
                &e.posts,
                &e.busy,
            );
        }
    }
}

static OPS: IrqCallbacks = IrqCallbacks {
    mask,
    unmask,
    top,
    thread,
};

/// The entry of the GPU at `pci` (made when new), its non-stall bits read again. Caller holds `EventsLock` (slot
/// bind/reuse is serialized with the deferred consumption and restore).
#[inline(never)]
fn entry(chip: &'static Chip, pci: *mut c_void, gpu: u32) -> Option<&'static mut HostEvents> {
    let find = |at: *mut c_void| {
        ENTRIES.0.iter().find(|cell| {
            // SAFETY: the entries are static, and `pci` is atomic.
            unsafe { (*cell.get()).pci.load(Ordering::Acquire) == at }
        })
    };
    let cell = find(pci).or_else(|| find(core::ptr::null_mut()))?;
    // SAFETY: the caller holds `EventsLock`, which serializes bind, close and reuse of the entries.
    let e = unsafe { &mut *cell.get() };
    if e.p4.is_some() {
        return None;
    }
    e.chip = chip;
    e.pci.store(pci, Ordering::Release);
    e.gpu.store(gpu, Ordering::Release);
    e.generation.fetch_add(1, Ordering::AcqRel);
    e.ptop();
    Some(e)
}

/// Reserves a fresh slot for GP104 without probing the V100 PTOP register table.
/// Caller holds `EventsLock`.
fn p4_entry(pci: *mut c_void, gpu: u32) -> Option<&'static mut HostEvents> {
    if ENTRIES.0.iter().any(|cell| {
        // SAFETY: `EventsLock` serializes slot reuse; `pci` is atomic for IRQ readers.
        unsafe { (*cell.get()).pci.load(Ordering::Acquire) == pci }
    }) {
        return None;
    }
    for cell in ENTRIES.0.iter() {
        // SAFETY: caller holds `EventsLock`, which serializes slot reuse.
        let e = unsafe { &mut *cell.get() };
        if e.pci
            .compare_exchange(
                core::ptr::null_mut(),
                pci,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
        {
            e.chip = &GV100;
            e.gpu.store(gpu, Ordering::Release);
            e.generation.fetch_add(1, Ordering::AcqRel);
            e.mask.store(u32::MAX, Ordering::Release);
            return Some(e);
        }
    }
    None
}

/// The IRQ owner `owner` was closed: its handlers are freed, so nothing reaches the entries bound to it any more,
/// and they are free again (a GPU removed and probed again gets a new owner and a new entry). Ordinary deactivation
/// only quiesces the owner and keeps the entry.
pub(crate) fn owner_closed(owner: *mut c_void) {
    if owner.is_null() {
        return;
    }
    // Serialized with the deferred retry's generation/`on` checks and paused-owner restore
    // ([`take_pending_locked`]) and with slot binding ([`entry`]): a restore
    // that began before the close completes under `EventsLock` and the close then clears it,
    // so the freed slot never keeps an old activation's word for a later GPU bind.
    let mut notes = [(0u32, 0u64, 0u64, 0u64); MAX_ENTRIES];
    let mut dirty_p4 = [core::ptr::null_mut::<c_void>(); MAX_ENTRIES];
    let mut noted = 0usize;
    {
        let _lock = EventsLock::acquire();
        for cell in ENTRIES.0.iter() {
            // SAFETY: under `EventsLock`, and no callback of a closed owner runs any more.
            let e = unsafe { &mut *cell.get() };
            let pci = e.pci.load(Ordering::Acquire);
            if e.owner != owner || pci.is_null() {
                continue;
            }
            if e.p4_mask_dirty.swap(false, Ordering::AcqRel) {
                dirty_p4[noted] = pci;
            }
            e.on.store(false, Ordering::Release);
            e.generation.fetch_add(1, Ordering::AcqRel);
            e.pending.store(0, Ordering::Release);
            notes[noted] = (
                e.gpu.load(Ordering::Relaxed),
                e.irqs.load(Ordering::Relaxed),
                e.posts.load(Ordering::Relaxed),
                e.busy.load(Ordering::Relaxed),
            );
            noted += 1;
            e.p4 = None;
            e.p4_mask_attempted.store(false, Ordering::Release);
            e.owner = core::ptr::null_mut();
            e.inner = None;
            e.inner_ctx = core::ptr::null_mut();
            e.inner_is_live_irq = false;
            e.inner_woke.store(false, Ordering::Relaxed);
            e.gpu.store(0, Ordering::Relaxed);
            e.mask.store(0, Ordering::Relaxed);
            e.routing_error = 0;
            e.stuck.store(0, Ordering::Relaxed);
            e.irqs.store(0, Ordering::Relaxed);
            e.posts.store(0, Ordering::Relaxed);
            e.busy.store(0, Ordering::Relaxed);
            e.gr_bit = u32::MAX;
            e.ce_bit = [u32::MAX; 9];
            e.pci.store(core::ptr::null_mut(), Ordering::Release);
        }
    }
    for (i, &(gpu, irqs, posts, busy)) in notes.iter().take(noted).enumerate() {
        // The C adapter drops its PCI reference after this call, so the token is still valid here.
        if !dirty_p4[i].is_null() && mask_p4_checked(dirty_p4[i]) != Ok(true) {
            ga10x_gsp::error(
                core::ptr::null_mut(),
                b"host events: P4 non-stall mask unconfirmed at owner close (GPU, interrupts, posts, busy retries)\0",
                u64::from(gpu),
                irqs,
                posts,
                busy,
            );
        }
        // no device name: the PCI token may be gone with the owner's reference
        ga10x_gsp::note(
            core::ptr::null_mut(),
            b"host events: entry freed, its IRQ owner closed (GPU, interrupts, posts, busy retries)\0",
            u64::from(gpu),
            irqs,
            posts,
            busy,
        );
    }
}

/// Binds our callbacks to the owner, around `inner` when there is one. `None` when nothing was bound: the events of
/// this chip are off, or no entry is free.
#[inline(never)]
unsafe fn bind(
    chip: &'static Chip,
    owner: *mut c_void,
    pci: *mut c_void,
    gpu: u32,
    inner: Option<&'static IrqCallbacks>,
    inner_ctx: *mut c_void,
    inner_is_live_irq: bool,
) -> Option<i32> {
    if !(chip.enabled)() || pci.is_null() || owner.is_null() {
        return None;
    }
    let e = {
        let _lock = EventsLock::acquire();
        let e = entry(chip, pci, gpu)?;
        e.owner = owner;
        e.inner = inner.copied();
        e.inner_ctx = inner_ctx;
        e.inner_is_live_irq = inner_is_live_irq;
        e
    };
    // `nv_rs_irq_bind` and `nv_rs_irq_arm` sleep: the lock is released above.
    note_ptop_error(pci, gpu, e.routing_error);
    let mask = e.mask.load(Ordering::Relaxed);
    // SAFETY: the caller's `owner` is live, and the entry is static.
    let mut rc = unsafe { nv_rs_irq_bind(owner, &OPS, core::ptr::from_mut(e).cast()) };
    if inner.is_none() && (rc == 0 || rc == -16) {
        // SAFETY: the caller's `owner` is live.
        rc = unsafe { nv_rs_irq_arm(owner) };
    }
    ga10x_gsp::note(
        pci,
        b"host events: bound to the interrupt of the GPU (rc, GPU, non-stall mask, with the stall service)\0",
        rc as u64,
        u64::from(gpu),
        u64::from(mask),
        u64::from(inner.is_some()),
    );
    Some(rc)
}

/// `LiveEngine::arm_pgraph_irq` with `live_pci_irq` on, in place of its `nv_rs_irq_bind(owner, inner, inner_ctx)`:
/// binds our callbacks around nvdriver's. Returns what `nv_rs_irq_bind` returns; the caller arms. Without events
/// nvdriver's callbacks are bound alone.
///
/// # Safety
/// The caller holds the RM API lock, `owner` and `pci` are live, and `inner` and `inner_ctx` stay valid until
/// [`owner_closed`] retires `owner`.
pub(crate) unsafe fn chain(
    chip: &'static Chip,
    owner: *mut c_void,
    pci: *mut c_void,
    gpu: u32,
    inner: &'static IrqCallbacks,
    inner_ctx: *mut c_void,
    inner_is_live_irq: bool,
) -> i32 {
    // SAFETY: the caller's contract.
    unsafe {
        bind(chip, owner, pci, gpu, Some(inner), inner_ctx, inner_is_live_irq)
            .unwrap_or_else(|| nv_rs_irq_bind(owner, inner, inner_ctx))
    }
}

/// `LiveEngine::arm_pgraph_irq` with `live_pci_irq` off: our callbacks alone on the GPU's cold IRQ owner, armed.
///
/// # Safety
/// The caller holds the RM API lock, and `owner` and `pci` are live.
pub(crate) unsafe fn alone(chip: &'static Chip, owner: *mut c_void, pci: *mut c_void, gpu: u32) -> i32 {
    // SAFETY: the caller's contract.
    unsafe { bind(chip, owner, pci, gpu, None, core::ptr::null_mut(), false) }.unwrap_or(EINVAL)
}

/// Bind and arm the GP104 PF non-stall IRQ callbacks on the GPU's cold IRQ owner.
#[cfg_attr(not(test), allow(dead_code))]
#[inline(never)]
pub(crate) unsafe fn alone_gp104(
    owner: *mut c_void,
    pci: *mut c_void,
    gpu: u32,
    sources: &gp104_nonstall::Sources,
) -> i32 {
    if pci.is_null() || owner.is_null() {
        return EINVAL;
    }
    let bound = {
        let _lock = EventsLock::acquire();
        let Some(e) = p4_entry(pci, gpu) else {
            return EINVAL;
        };
        e.p4 = Some(*sources);
        e.p4_mask_attempted.store(false, Ordering::Release);
        e.p4_mask_dirty.store(false, Ordering::Release);
        e.owner = owner;
        e.inner = None;
        e.inner_ctx = core::ptr::null_mut();
        e.inner_is_live_irq = false;
        let bound_gen = e.generation.load(Ordering::Acquire);
        let routing_error = e.routing_error;
        (e, bound_gen, routing_error)
    };
    let (e, bound_gen, routing_error) = bound;
    note_ptop_error(pci, gpu, routing_error);
    // SAFETY: caller holds the live owner; the entry is static and callbacks retire at owner close.
    let mut rc = unsafe { nv_rs_irq_bind(owner, &OPS, core::ptr::from_mut(e).cast()) };
    if rc != 0 {
        if e.p4_mask_attempted.load(Ordering::Acquire) && e.p4_mask_dirty.load(Ordering::Acquire) {
            ga10x_gsp::error(
                pci,
                b"host events: P4 bind mask failed after retry; retaining owner for close cleanup\0",
                rc as u64,
                u64::from(gpu),
                0,
                0,
            );
            return rc;
        }
        let _lock = EventsLock::acquire();
        if e.owner == owner && e.generation.load(Ordering::Acquire) == bound_gen {
            e.on.store(false, Ordering::Release);
            e.p4_mask_attempted.store(false, Ordering::Release);
            e.p4_mask_dirty.store(false, Ordering::Release);
            e.generation.fetch_add(1, Ordering::AcqRel);
            e.p4 = None;
            e.owner = core::ptr::null_mut();
            e.mask.store(0, Ordering::Release);
            e.pci.store(core::ptr::null_mut(), Ordering::Release);
        }
        return rc;
    }
    // SAFETY: caller holds the live owner through the bind and arm sequence.
    rc = unsafe { nv_rs_irq_arm(owner) };
    ga10x_gsp::note(
        pci,
        b"host events: GP104 alone (rc, GPU, non-stall mask)\0",
        rc as u64,
        u64::from(gpu),
        u64::from(e.mask.load(Ordering::Relaxed)),
        0,
    );
    rc
}

/// The deferred retry (`ga10x_events::retry`, under the RM API node's lock): what is still pending on a GPU whose
/// events are on is posted through `post_now(gpu, slots)`.
pub(crate) fn retry(post_now: &mut dyn FnMut(u32, u32)) {
    for cell in ENTRIES.0.iter() {
        // SAFETY: the entries are static; only atomics are read.
        let e = unsafe { &*cell.get() };
        if e.pci.load(Ordering::Acquire).is_null() {
            continue;
        }
        if let Some((gpu, p, gen0)) = take_pending_locked(&e.gpu, &e.on, &e.pending, &e.generation) {
            post_now(gpu, p);
            // The post counts only for the activation that the word was taken from: a close or a rebind meanwhile
            // changed `generation` and set the counters to 0.
            let _lock = EventsLock::acquire();
            if !e.pci.load(Ordering::Acquire).is_null()
                && e.generation.load(Ordering::Acquire) == gen0
                && e.on.load(Ordering::Acquire)
            {
                e.posts.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// Takes the pending word of an entry: the GPU and the word, when the same activation is still on. A word taken
/// across a change of `generation` can hold bits of both activations and is dropped. The three hooks let the tests
/// change the entry between the steps.
fn take_pending(
    gpu: &AtomicU32,
    on: &AtomicBool,
    pending: &AtomicU32,
    generation: &AtomicU32,
    between: impl FnOnce(),
    before_restore: impl FnOnce(),
    after_restore: impl FnOnce(),
) -> Option<(u32, u32)> {
    let gen0 = generation.load(Ordering::Acquire);
    if !on.load(Ordering::Acquire) {
        return None;
    }
    between();
    let p = pending.swap(0, Ordering::AcqRel);
    if p == 0 || generation.load(Ordering::Acquire) != gen0 {
        return None;
    }
    if on.load(Ordering::Acquire) {
        return Some((gpu.load(Ordering::Acquire), p));
    }
    before_restore();
    if generation.load(Ordering::Acquire) != gen0 {
        return None;
    }
    if on.load(Ordering::Acquire) {
        return Some((gpu.load(Ordering::Acquire), p));
    }
    // The same activation is masked: the word waits for its next post. `unmask_hw` stores `on` and reads `pending`
    // without the lock and can miss this word. The fence pairs with the one there: either it sees the word, or `on` is
    // seen here.
    pending.fetch_or(p, Ordering::AcqRel);
    after_restore();
    core::sync::atomic::fence(Ordering::SeqCst);
    if on.load(Ordering::Acquire) {
        // SAFETY: only schedules a work item, which is allowed under the spinlock of the caller.
        unsafe { nv_rs_rmapi_engine_events_later() };
    }
    None
}

/// [`take_pending`] as one step for [`entry`] and [`owner_closed`], with the generation that the word belongs to.
fn take_pending_locked(
    gpu: &AtomicU32,
    on: &AtomicBool,
    pending: &AtomicU32,
    generation: &AtomicU32,
) -> Option<(u32, u32, u32)> {
    let _lock = EventsLock::acquire();
    let gen0 = generation.load(Ordering::Acquire);
    take_pending(gpu, on, pending, generation, || {}, || {}, || {}).map(|(gpu, p)| (gpu, p, gen0))
}

/// Entries in use.
#[cfg(test)]
pub(crate) fn entries() -> usize {
    // SAFETY: the entries are static, and `pci` is atomic.
    let used = |cell: &&core::cell::UnsafeCell<HostEvents>| unsafe {
        !(*cell.get()).pci.load(Ordering::Acquire).is_null()
    };
    ENTRIES.0.iter().filter(used).count()
}

#[cfg(test)]
#[path = "host_events_tests.rs"]
mod tests;

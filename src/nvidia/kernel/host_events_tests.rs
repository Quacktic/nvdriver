use super::*;
use crate::irq::INTX;

unsafe extern "C" {
    fn fixture_gp102_engine_events_set(rc: i32);
    fn fixture_gp102_engine_events_counts(posts: *mut u32, last_mask: *mut u32, later: *mut u32);
}

/// The words of an entry that [`take_pending`] uses, with events on.
struct Word {
    gpu: AtomicU32,
    on: AtomicBool,
    pending: AtomicU32,
    generation: AtomicU32,
}

impl Word {
    fn new(gpu: u32, pending: u32) -> Self {
        Self {
            gpu: AtomicU32::new(gpu),
            on: AtomicBool::new(true),
            pending: AtomicU32::new(pending),
            generation: AtomicU32::new(1),
        }
    }
    fn take_hooked(&self, a: impl FnOnce(), b: impl FnOnce(), c: impl FnOnce()) -> Option<(u32, u32)> {
        take_pending(&self.gpu, &self.on, &self.pending, &self.generation, a, b, c)
    }
    fn take_with(&self, between: impl FnOnce()) -> Option<(u32, u32)> {
        self.take_hooked(between, || {}, || {})
    }
    fn take(&self) -> Option<(u32, u32)> {
        take_pending_locked(&self.gpu, &self.on, &self.pending, &self.generation).map(|(gpu, p, _)| (gpu, p))
    }
}

/// A paused-owner restore and an owner close are serialized by `EventsLock`: the close
/// waits for the restore window to end, then clears the slot, so the restored word can
/// never land after the close and survive into a later bind of the same slot.
///
/// Contention is confirmed on the closer's actual acquisition path: the host fixture
/// records a failed `trylock` of `EventsLock` before blocking, and the test waits for that
/// count to rise before checking that close has not completed. The closer cannot be
/// descheduled after "starting" and pass the test without reaching the lock.
#[test]
fn restore_is_serialized_with_owner_close() {
    unsafe extern "C" {
        fn fixture_host_events_lock_waits() -> usize;
    }
    // SAFETY: host kernel-unit fixture counter, read-only and serialized per test process.
    let waits_base = unsafe { fixture_host_events_lock_waits() };
    let owner = 0x3000usize as *mut c_void;
    let pci = 0x2000usize as *mut c_void;
    let idx = ENTRIES
        .0
        .iter()
        .position(|c| {
            // SAFETY: test-only single-threaded fixture setup; no IRQ is bound to a free slot.
            unsafe { (*c.get()).pci.load(Ordering::Acquire).is_null() }
        })
        .expect("free entry");
    // SAFETY: the slot is free and the test owns it until the assertions below.
    let e = unsafe { &*ENTRIES.0[idx].get() };
    {
        let _lock = EventsLock::acquire();
        // SAFETY: test owns the free slot under `EventsLock`; no IRQ callbacks are bound.
        let m = unsafe { &mut *ENTRIES.0[idx].get() };
        m.pci.store(pci, Ordering::Release);
        m.owner = owner;
        m.gpu.store(7, Ordering::Release);
        m.on.store(true, Ordering::Release);
        m.pending.store(0x5, Ordering::Release);
        m.generation.store(1, Ordering::Release);
    }
    let paused = AtomicBool::new(false);
    let proceed = AtomicBool::new(false);
    let close_done = AtomicBool::new(false);
    let owner_addr = owner as usize;
    let got = std::thread::scope(|scope| {
        let consumer = scope.spawn(|| {
            // SAFETY: the slot stays owned by the test until both threads join.
            let e = unsafe { &*ENTRIES.0[idx].get() };
            let _lock = EventsLock::acquire();
            take_pending(
                &e.gpu,
                &e.on,
                &e.pending,
                &e.generation,
                || {
                    // Owner masks between the generation check and the `on` check.
                    e.on.store(false, Ordering::Release);
                },
                || {
                    // Pause between the `on` check and the paused-owner restore.
                    paused.store(true, Ordering::Release);
                    while !proceed.load(Ordering::Acquire) {
                        core::hint::spin_loop();
                    }
                },
                || {},
            )
        });
        while !paused.load(Ordering::Acquire) {
            core::hint::spin_loop();
        }
        let close_done = &close_done;
        let closer = scope.spawn(move || {
            owner_closed(owner_addr as *mut c_void);
            close_done.store(true, Ordering::Release);
        });
        // Wait until the closer's own acquisition path reports contention (its `trylock`
        // failed because the consumer holds `EventsLock`), or it finished without ever
        // contending (a regression: no wait recorded).
        let mut saw_wait = false;
        while !saw_wait && !close_done.load(Ordering::Acquire) {
            // SAFETY: read-only host fixture counter.
            saw_wait = unsafe { fixture_host_events_lock_waits() } > waits_base;
            if !saw_wait {
                core::hint::spin_loop();
            }
        }
        let closed_early = close_done.load(Ordering::Acquire);
        proceed.store(true, Ordering::Release);
        let got = consumer.join().unwrap();
        closer.join().unwrap();
        (saw_wait, closed_early, got)
    });
    let (saw_wait, closed_early, got) = got;
    assert!(
        saw_wait,
        "the closer must reach EventsLock and wait on it before the restore window ends"
    );
    assert!(
        !closed_early,
        "owner close must wait for the paused restore window"
    );
    assert_eq!(got, None);
    assert!(close_done.load(Ordering::Acquire));
    assert!(e.pci.load(Ordering::Acquire).is_null());
    assert_eq!(e.owner, core::ptr::null_mut());
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0,
        "a restore that began before owner close is cleared by it; no stale word survives for slot reuse"
    );
}

/// The deferred retry accounts a post only to the activation the pending word was
/// taken from: an owner close or a slot rebind during `post_now` resets `posts` and releases
/// the slot, and the post made for the old activation must not land on the freed or
/// rebound entry.
#[test]
fn retry_post_counter_is_attributed_to_captured_activation() {
    let owner = 0x3100usize as *mut c_void;
    let pci = 0x2100usize as *mut c_void;
    let idx = ENTRIES
        .0
        .iter()
        .position(|c| {
            // SAFETY: test-only single-threaded fixture setup; no IRQ is bound to a free slot.
            unsafe { (*c.get()).pci.load(Ordering::Acquire).is_null() }
        })
        .expect("free entry");
    let setup = |pending: u32, generation: u32| {
        let _lock = EventsLock::acquire();
        // SAFETY: test owns the free slot under `EventsLock`; no IRQ callbacks are bound.
        let m = unsafe { &mut *ENTRIES.0[idx].get() };
        m.pci.store(pci, Ordering::Release);
        m.owner = owner;
        m.gpu.store(7, Ordering::Release);
        m.on.store(true, Ordering::Release);
        m.pending.store(pending, Ordering::Release);
        m.generation.store(generation, Ordering::Release);
        m.posts.store(0, Ordering::Release);
    };
    // 1. Unchanged activation: the post is counted.
    setup(0x5, 1);
    let mut posted = Vec::new();
    retry(&mut |gpu, p| posted.push((gpu, p)));
    assert!(posted.contains(&(7, 0x5)), "posted: {posted:?}");
    // SAFETY: the slot is owned by this single-threaded test.
    let e = unsafe { &*ENTRIES.0[idx].get() };
    assert_eq!(e.posts.load(Ordering::Acquire), 1);

    // 2. Owner close during `post_now`: the reset entry does not get the old activation's post.
    setup(0x6, 2);
    let mut posted = Vec::new();
    retry(&mut |gpu, p| {
            posted.push((gpu, p));
            owner_closed(owner);
        });
    assert_eq!(posted, [(7, 0x6)]);
    assert_eq!(e.posts.load(Ordering::Acquire), 0);
    assert!(e.pci.load(Ordering::Acquire).is_null());

    // 3. Slot rebound to a new activation during `post_now`: the generation changed, so the
    //    old activation's post is not counted for the new one.
    setup(0x7, 3);
    let mut posted = Vec::new();
    retry(&mut |gpu, p| {
            posted.push((gpu, p));
            owner_closed(owner);
            let _lock = EventsLock::acquire();
            // SAFETY: test owns the free slot under `EventsLock`; no IRQ callbacks are bound.
            let m = unsafe { &mut *ENTRIES.0[idx].get() };
            m.pci.store(pci, Ordering::Release);
            m.owner = owner;
            m.gpu.store(9, Ordering::Release);
            m.on.store(true, Ordering::Release);
            m.pending.store(0x8, Ordering::Release);
            m.generation.store(5, Ordering::Release);
            m.posts.store(0, Ordering::Release);
        });
    assert_eq!(posted, [(7, 0x7)]);
    assert_eq!(
        e.posts.load(Ordering::Acquire),
        0,
        "old post must not be counted into the rebound activation"
    );
    assert_eq!(e.pending.load(Ordering::Acquire), 0x8);
    // Clean up the slot: close the owner.
    owner_closed(owner);
    assert!(e.pci.load(Ordering::Acquire).is_null());
}

/// `chain` and `alone` must call `nv_rs_irq_bind` (which takes the sleepable
/// IRQ transition mutex) with `EventsLock` released: both the normal path and the fallback
/// when the table has no free slot.
#[test]
fn bind_is_called_with_events_lock_released() {
    unsafe extern "C" {
        fn fixture_irq_regs(
            model: Option<unsafe extern "C" fn(*mut c_void, u64, *mut u32, bool) -> i32>,
        );
        fn fixture_host_events_lock_bind_reset();
        fn fixture_host_events_lock_bind_counts(
            free_count: *mut usize,
            held_count: *mut usize,
        );
    }
    unsafe extern "C" fn t_mask(_: *mut c_void) -> i32 {
        0
    }
    unsafe extern "C" fn t_unmask(_: *mut c_void) -> i32 {
        0
    }
    unsafe extern "C" fn t_top(_: *mut c_void, _: u32) -> u32 {
        0
    }
    unsafe extern "C" fn t_thread(_: *mut c_void, _: u32) {}
    static TEST_OPS: IrqCallbacks = IrqCallbacks {
        mask: t_mask,
        unmask: t_unmask,
        top: t_top,
        thread: t_thread,
    };
    unsafe extern "C" fn regs(_: *mut c_void, _: u64, v: *mut u32, write: bool) -> i32 {
        if !write {
            // SAFETY: the fixture passes a valid word.
            unsafe { *v = 1 };
        }
        0
    }
    let counts = || {
        let (mut free, mut held) = (0usize, 0usize);
        // SAFETY: host test fixture counters.
        unsafe {
            fixture_host_events_lock_bind_counts(&mut free, &mut held);
        }
        (free, held)
    };
    /// Clears the register model and the table slots on drop, including on an assertion
    /// failure, so one failing case cannot leave events enabled for the next test.
    struct BindFixtureGuard(*mut c_void);
    impl Drop for BindFixtureGuard {
        fn drop(&mut self) {
            owner_closed(self.0);
            // SAFETY: reverses the `fixture_irq_regs(Some(regs))` of the test.
            unsafe { fixture_irq_regs(None) };
        }
    }
    let owner = 0x4100usize as *mut c_void;
    let pci = 0x2100usize as *mut c_void;
    // SAFETY: test setup; the guard clears the model and the table on return.
    unsafe { fixture_irq_regs(Some(regs)) };
    let _guard = BindFixtureGuard(owner);
    // SAFETY: host test fixture reset.
    unsafe { fixture_host_events_lock_bind_reset() };
    // SAFETY: the fixture stands for the owner, and the callbacks are static.
    let rc = unsafe { chain(&GV100, owner, pci, 7, &TEST_OPS, core::ptr::null_mut(), true) };
    assert_eq!(rc, 0);
    assert_eq!(counts(), (1, 0), "normal chain bind must run outside EventsLock");
    owner_closed(owner);
    // SAFETY: host test fixture reset.
    unsafe { fixture_host_events_lock_bind_reset() };
    // SAFETY: the fixture stands for the owner, and the callbacks are static.
    let _rc = unsafe { alone(&GV100, owner, pci, 7) };
    let (free, held) = counts();
    assert!(free >= 1, "alone bind must run outside EventsLock");
    assert_eq!(held, 0, "alone bind must not run under EventsLock");
    // A second GPU has an entry of its own, and the close of one owner leaves the other.
    let (owner2, pci2) = (0x4200usize as *mut c_void, 0x2200usize as *mut c_void);
    unsafe extern "C" { fn fixture_gp102_events_set(mask: u32); }
    // SAFETY: as above; the parameter turns the events of a GP102 on.
    let rc = unsafe {
        fixture_gp102_events_set(1);
        chain(&GP102, owner2, pci2, 8, &TEST_OPS, core::ptr::null_mut(), true)
    };
    assert_eq!((rc, entries()), (0, 2));
    owner_closed(owner);
    assert_eq!(entries(), 1);
    // SAFETY: the default of the fixture.
    unsafe { fixture_gp102_events_set(0) };
    owner_closed(owner2);
    assert_eq!(entries(), 0);
    // Saturate the table: the fallback bind must also run outside the lock.
    {
        let _lock = EventsLock::acquire();
        for (i, cell) in ENTRIES.0.iter().enumerate() {
            // SAFETY: the test owns the table under EventsLock.
            let e = unsafe { &mut *cell.get() };
            e.pci.store((0x5000 + i) as *mut c_void, Ordering::Release);
            e.owner = owner;
            e.gpu.store(u32::try_from(i).unwrap() + 1, Ordering::Release);
        }
    }
    // SAFETY: host test fixture reset.
    unsafe { fixture_host_events_lock_bind_reset() };
    // SAFETY: the fixture stands for the owner, and the callbacks are static.
    let rc = unsafe { chain(&GV100, owner, pci, 7, &TEST_OPS, core::ptr::null_mut(), true) };
    assert_eq!(rc, 0);
    assert_eq!(
        counts(),
        (1, 0),
        "saturated table fallback bind must run outside EventsLock"
    );
    // SAFETY: host test fixture reset; the saturated slots stay until the guard clears them.
    unsafe { fixture_host_events_lock_bind_reset() };
    // SAFETY: the fixture stands for the owner, and the callbacks are static.
    let rc = unsafe { alone(&GV100, owner, pci, 7) };
    assert_ne!(rc, 0, "saturated table leaves alone bind with EINVAL");
    assert_eq!(
        counts(),
        (0, 0),
        "a saturated table leaves alone bind without nv_rs_irq_bind"
    );
}

/// A generation change between the generation load and the swap
/// (a stop/start or owner close inside the window) discards the combined word instead of
/// restoring it into the new activation; a stable generation still delivers its word.
#[test]
fn take_pending_drops_word_across_generation_change() {
    let e = Word::new(7, 0x3);
    assert_eq!(
        e.take(),
        Some((7, 0x3))
    );
    assert_eq!(e.pending.load(Ordering::Acquire), 0);

    // Events off: no word is handed to post and the paused owner keeps it.
    e.on.store(false, Ordering::Release);
    e.pending.store(0x5, Ordering::Release);
    assert_eq!(
        e.take(),
        None
    );
    assert_eq!(e.pending.load(Ordering::Acquire), 0x5);

    // The same activation resumes: its word is delivered to its GPU.
    e.on.store(true, Ordering::Release);
    assert_eq!(
        e.take(),
        Some((7, 0x5))
    );

    // The generation changes between the generation load and the swap with a combined
    // old/new word in `pending` (old 0x5 | new 0x8): the swap takes it and the snapshot
    // drops it, never restoring it into the new activation.
    e.pending.store(0x5, Ordering::Release);
    let got = e.take_with(|| {
            e.generation.fetch_add(1, Ordering::AcqRel);
            e.gpu.store(11, Ordering::Release);
            e.pending.fetch_or(0x8, Ordering::AcqRel);
            e.on.store(false, Ordering::Release);
            e.generation.fetch_add(1, Ordering::AcqRel);
            e.on.store(true, Ordering::Release);
    });
    assert_eq!(got, None);
    assert_eq!(e.pending.load(Ordering::Acquire), 0);

    // A new activation's own word is posted to the new GPU.
    e.pending.store(0x6, Ordering::Release);
    assert_eq!(
        e.take(),
        Some((11, 0x6))
    );
}

/// A paused-owner restore that lands after a concurrent unmask stored `on` and read `pending`
/// as 0 must schedule the deferred pass itself, so the restored word is not lost until the
/// next interrupt; the generation checks still drop a word whose activation changed.
#[test]
fn restore_schedules_deferred_pass_when_owner_resumes_meanwhile() {
    let e = Word::new(0, 0);
    e.gpu.store(7, Ordering::Release);
    e.on.store(true, Ordering::Release);
    e.generation.store(1, Ordering::Release);
    e.pending.store(0x5, Ordering::Release);
    // SAFETY: host test fixture counters are reset for this test's later-call check.
    unsafe {
        fixture_gp102_engine_events_set(0);
    }
    let got = e.take_hooked(
        || {
            // Owner masks between the generation load and the swap.
            e.on.store(false, Ordering::Release);
        },
        || {},
        || {
            // Unmask resumes after its own `pending` read: it only stores `on`.
            e.on.store(true, Ordering::Release);
        },
    );
    assert_eq!(got, None, "the paused owner keeps the word");
    assert_eq!(e.pending.load(Ordering::Acquire), 0x5);
    let (mut posts, mut last_mask, mut later) = (0u32, 0u32, 0u32);
    // SAFETY: host test fixture query.
    unsafe {
        fixture_gp102_engine_events_counts(&mut posts, &mut last_mask, &mut later);
    }
    assert_eq!(later, 1, "resumed owner must get a deferred pass for the restored word");
    assert_eq!(posts, 0, "the restore itself must not post");
    // The deferred pass takes the restored word for the same activation.
    assert_eq!(
        e.take(),
        Some((7, 0x5))
    );
    // Same activation: the paused-owner restore keeps the new word even when the owner
    // resumed in the restore hook, and schedules one more deferred pass for it.
    e.pending.store(0x9, Ordering::Release);
    // SAFETY: host test fixture configuration.
    unsafe {
        fixture_gp102_engine_events_set(0);
    }
    let got = e.take_hooked(
        || {
            e.on.store(false, Ordering::Release);
        },
        || {},
        || {
            e.on.store(true, Ordering::Release);
        },
    );
    assert_eq!(got, None);
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0x9,
        "same activation keeps the word"
    );
    // SAFETY: host test fixture query.
    unsafe {
        fixture_gp102_engine_events_counts(&mut posts, &mut last_mask, &mut later);
    }
    assert_eq!(later, 1, "one more deferred pass for the resumed owner");
    assert_eq!(posts, 0, "the restore itself still does not post");
    assert_eq!(
        e.take(),
        Some((7, 0x9)),
        "the deferred pass takes the restored word for the same activation"
    );
    // A generation change in the restore window drops the word instead of restoring the
    // old activation's pending bits into the new one, and schedules no deferred pass.
    e.pending.store(0xb, Ordering::Release);
    // SAFETY: host test fixture configuration.
    unsafe {
        fixture_gp102_engine_events_set(0);
    }
    let got = e.take_hooked(
        || {
            e.on.store(false, Ordering::Release);
        },
        || {
            e.generation.fetch_add(1, Ordering::AcqRel);
        },
        || {
            e.on.store(true, Ordering::Release);
        },
    );
    assert_eq!(got, None, "an old activation's word is dropped");
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0,
        "a word swapped before the generation change is not restored"
    );
    // SAFETY: host test fixture query.
    unsafe {
        fixture_gp102_engine_events_counts(&mut posts, &mut last_mask, &mut later);
    }
    assert_eq!(later, 0, "no deferred pass for a dropped word");
    assert_eq!(posts, 0, "no post for a dropped word");
}

#[test]
fn take_pending_rejects_slot_reused_between_load_and_swap() {
    let e = Word::new(0, 0);
    assert_eq!(e.gpu.load(Ordering::Acquire), 0);
    e.on.store(true, Ordering::Release);

    // The deferred snapshot loads the fresh slot's generation; `start` then claims/reuses
    // the slot, stores the GPU, and the IRQ sets a pending word before the swap. The word
    // belongs to the new activation and the old snapshot must neither post it nor restore it.
    let got = e.take_with(|| {
        e.generation.fetch_add(1, Ordering::AcqRel);
        e.gpu.store(9, Ordering::Release);
        e.pending.fetch_or(0x5, Ordering::AcqRel);
    });
    assert_eq!(
        got, None,
        "a reused slot must not pair the new pending word with GPU 0"
    );
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0,
        "the old snapshot drops the mixed word instead of restoring it into the new activation"
    );

    // With the generation stable, the snapshot returns the slot's own GPU and word.
    e.pending.store(0x7, Ordering::Release);
    assert_eq!(
        e.take(),
        Some((9, 0x7))
    );

    // A stop between the generation load and the swap bumps the generation and clears
    // `on`; the swapped word is dropped and never restored.
    e.pending.store(0x9, Ordering::Release);
    let got = e.take_with(|| {
        e.on.store(false, Ordering::Release);
        e.generation.fetch_add(1, Ordering::AcqRel);
        e.gpu.store(0, Ordering::Release);
    });
    assert_eq!(got, None);
    assert_eq!(e.pending.load(Ordering::Acquire), 0);

    // A complete stop/start between the generation load and the swap: a word set by the
    // new activation is taken by the swap and must be discarded, not posted for the old one
    // and not restored into the new activation (a later deferred post would read the new GPU).
    e.gpu.store(9, Ordering::Release);
    e.on.store(true, Ordering::Release);
    e.pending.store(0x3, Ordering::Release);
    let got = e.take_with(|| {
        e.on.store(false, Ordering::Release);
        e.generation.fetch_add(1, Ordering::AcqRel);
        e.gpu.store(11, Ordering::Release);
        e.pending.store(0x5, Ordering::Release);
        e.on.store(true, Ordering::Release);
    });
    assert_eq!(got, None);
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0,
        "no post and no restore for a word whose activation changed"
    );
    // The new activation's own next word is still delivered to its GPU.
    e.pending.store(0x6, Ordering::Release);
    assert_eq!(
        e.take(),
        Some((11, 0x6))
    );

    // A pause (generation stable, `on` false) keeps the word: the same activation resumes
    // and posts it later.
    e.gpu.store(9, Ordering::Release);
    e.on.store(true, Ordering::Release);
    e.pending.store(0x5, Ordering::Release);
    assert_eq!(
        e.take_with(|| {
            e.on.store(false, Ordering::Release);
        }),
        None
    );
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0x5,
        "a paused owner keeps its pending word"
    );
    assert_eq!(
        e.take(),
        None
    );
    assert_eq!(
        e.pending.load(Ordering::Acquire),
        0x5,
        "a paused slot does not consume its word"
    );
    // A new activation (generation changed, `on` true) does not restore the old word.
    e.on.store(true, Ordering::Release);
    e.pending.store(0x5, Ordering::Release);
    assert_eq!(
        e.take_with(|| {
            e.generation.fetch_add(1, Ordering::AcqRel);
        }),
        None
    );
    assert_eq!(e.pending.load(Ordering::Acquire), 0);
}

/// Without a healthy stall source nothing is enabled and nothing has failed: the non-stall sources
/// decide. The success of the non-stall sources does not hide a stall enable that failed.
#[test]
fn a_missing_stall_source_and_a_failed_stall_enable_are_different_arm_results() {
    use crate::rmapi_engine::UNMASK_NO_HEALTHY_STALL;
    use core::sync::atomic::AtomicI32;
    unsafe extern "C" {
        fn fixture_irq_regs(
            model: Option<unsafe extern "C" fn(*mut c_void, u64, *mut u32, bool) -> i32>,
        );
    }
    static STALL: AtomicI32 = AtomicI32::new(0);
    static NONSTALL: AtomicI32 = AtomicI32::new(0);
    static ENABLED: AtomicU32 = AtomicU32::new(0);
    unsafe extern "C" fn unmask_stall(_: *mut c_void) -> i32 {
        STALL.load(Ordering::Acquire)
    }
    unsafe extern "C" fn mask_stall(_: *mut c_void) -> i32 {
        0
    }
    unsafe extern "C" fn top_stall(_: *mut c_void, _: u32) -> u32 {
        NONE
    }
    unsafe extern "C" fn thread_stall(_: *mut c_void, _: u32) {}
    unsafe extern "C" fn regs(_: *mut c_void, off: u64, v: *mut u32, write: bool) -> i32 {
        if write && off == u64::from(PMC_INTR_EN_SET_NONSTALL) {
            let rc = NONSTALL.load(Ordering::Acquire);
            if rc == 0 {
                // SAFETY: the fixture supplies the register value for each write.
                ENABLED.store(unsafe { *v }, Ordering::Release);
            }
            return rc;
        }
        if !write {
            // SAFETY: the fixture passes a valid output word.
            unsafe { *v = 0 };
        }
        0
    }
    let (owner, pci) = (0x6100usize as *mut c_void, 0x6200usize as *mut c_void);
    struct Guard(*mut c_void);
    impl Drop for Guard {
        fn drop(&mut self) {
            owner_closed(self.0);
            // SAFETY: reverses the `fixture_irq_regs(Some(regs))` of the test.
            unsafe { fixture_irq_regs(None) };
        }
    }
    let entry = {
        let _lock = EventsLock::acquire();
        let entry = ENTRIES
            .0
            .iter()
            // SAFETY: the tests run one at a time and no IRQ is bound to a free slot.
            .find(|c| unsafe { (*c.get()).pci.load(Ordering::Acquire).is_null() })
            .expect("free entry");
        // SAFETY: as above, and `EventsLock` is held.
        let e = unsafe { &mut *entry.get() };
        e.owner = owner;
        e.inner = Some(IrqCallbacks {
            mask: mask_stall,
            unmask: unmask_stall,
            top: top_stall,
            thread: thread_stall,
        });
        e.inner_ctx = core::ptr::null_mut();
        e.pending.store(0, Ordering::Release);
        e.stuck.store(0, Ordering::Release);
        e.pci.store(pci, Ordering::Release);
        entry
    };
    let _guard = Guard(owner);
    // SAFETY: a static register model, removed by the guard.
    unsafe { fixture_irq_regs(Some(regs)) };
    // SAFETY: the slot belongs to this test until the guard drops.
    let e = unsafe { &*entry.get() };
    const PGRAPH: u32 = 1 << 12;
    for owner_arm in [false, true] {
        // The stall result, the mask and result of the non-stall sources, the arm's result, what is on.
        for (stall, mask, nonstall, expected, enabled) in [
            (0, PGRAPH, 0, 0, PGRAPH),
            (0, PGRAPH, -19, -19, 0),
            (UNMASK_NO_HEALTHY_STALL, PGRAPH, 0, 0, PGRAPH),
            (UNMASK_NO_HEALTHY_STALL, PGRAPH, -19, -19, 0),
            (UNMASK_NO_HEALTHY_STALL, 0, 0, -5, 0),
            (-5, PGRAPH, 0, -5, PGRAPH),
            (-5, PGRAPH, -19, -19, 0),
            (-5, 0, 0, -5, 0),
        ] {
            STALL.store(stall, Ordering::Release);
            NONSTALL.store(nonstall, Ordering::Release);
            ENABLED.store(0, Ordering::Release);
            e.mask.store(mask, Ordering::Release);
            e.on.store(false, Ordering::Release);
            // SAFETY: the live slot from above.
            let rc = unsafe { unmask_mode(entry.get().cast(), owner_arm) };
            let case = (owner_arm, stall, mask, nonstall);
            assert_eq!((rc, ENABLED.load(Ordering::Acquire)), (expected, enabled), "{case:?}");
            assert_eq!(e.on.load(Ordering::Acquire), enabled != 0, "{case:?}");
        }
    }
}

    #[test]
    fn gp104_p4_top_mask_unmask_and_close() {
        use nv_rs_core::gpu::timeout::GpuId;
        use nv_rs_core::mmu::{
            engine_cache::EngineCache,
            engine_discovery::{Profile, Topology},
        };
        unsafe extern "C" {
            fn fixture_irq_regs(
                model: Option<unsafe extern "C" fn(*mut c_void, u64, *mut u32, bool) -> i32>,
            );
            fn fixture_set_irq_bind_busy_no_mask(enable: i32);
            fn fixture_set_irq_mode(mode: u32);
            fn fixture_irq_top() -> u32;
            fn nv_rs_irq_close_notify(owner: *mut c_void, retire: extern "C" fn(*mut c_void)) -> i32;
            fn nv_rs_test_fast_nonstall_reset();
        }
        static MODE: AtomicU32 = AtomicU32::new(0);
        static PMC_READS: AtomicU32 = AtomicU32::new(0);
        static GR_ACK: AtomicU32 = AtomicU32::new(0);
        static CLEAR_WRITES: AtomicU32 = AtomicU32::new(0);
        static REARM_BEFORE_SET: AtomicU32 = AtomicU32::new(0);
        static SET_WRITES: AtomicU32 = AtomicU32::new(0);
        unsafe extern "C" fn regs(_: *mut c_void, off: u64, v: *mut u32, write: bool) -> i32 {
            let mode = MODE.load(Ordering::Acquire);
            if mode == 2 {
                return -19;
            }
            if write {
                if mode == 6 && off == u64::from(MSI_REARM) {
                    return -19;
                }
                // SAFETY: the fixture supplies the register value for each write.
                let value = unsafe { *v };
                if off == 0x40_0120 {
                    GR_ACK.store(value, Ordering::Release);
                } else if off == u64::from(MSI_REARM) {
                    REARM_BEFORE_SET.store(if value == 0 { 1 } else { 3 }, Ordering::Release);
                } else if off == u64::from(PMC_INTR_EN_SET_NONSTALL) {
                    if REARM_BEFORE_SET.load(Ordering::Acquire) == 1 {
                        REARM_BEFORE_SET.store(2, Ordering::Release);
                    }
                    SET_WRITES.fetch_add(1, Ordering::Relaxed);
                } else if off == 0x184 {
                    CLEAR_WRITES.fetch_add(1, Ordering::Relaxed);
                }
                return 0;
            }
            // SAFETY: fixture passes a valid output word pointer.
            unsafe {
                *v = match (mode, off) {
                    (5, 0x104) => {
                        if PMC_READS.fetch_add(1, Ordering::Relaxed) == 0 {
                            1 << 12
                        } else {
                            u32::MAX
                        }
                    }
                    (4, 0x104 | 0x144) => u32::MAX,
                    (1, 0x144) => 1,
                    (0, 0x104) => 1 << 12,
                    (0, 0x40_0120) => 2,
                    _ => 0,
                };
            }
            0
        }
        let (mut device_words, mut runlist_masks) = ([0u32; 64], [0u32; 16]);
        (device_words[0], device_words[1], device_words[2]) = (
            0x8000_003e | (1 << 21) | (12 << 15),
            0x8000_0003,
            5 | (0x10 << 3),
        );
        runlist_masks[0] = 1 << 1;
        let topo = Topology {
            pbdma_count: 1,
            fault_id_base: 0,
            runlist_masks,
            device_words,
            skip_unknown_devices: false,
        };
        let mut cache = EngineCache::<8>::new(GpuId(42)).unwrap();
        let owner_id = cache.adopt(GpuId(42)).unwrap();
        cache.construct_for(owner_id, &topo, Profile::Gp104).unwrap();
        let sources = gp104_nonstall::Sources::from_fifo(&cache.published(owner_id).unwrap()).unwrap();
        let (owner, pci) = (0x5100usize as *mut c_void, 0x5200usize as *mut c_void);
        struct Guard(*mut c_void);
        impl Drop for Guard {
            fn drop(&mut self) {
                MODE.store(0, Ordering::Release);
                owner_closed(self.0);
                // SAFETY: host test fixture reset.
                unsafe {
                    fixture_set_irq_mode(MSI);
                    fixture_set_irq_bind_busy_no_mask(0);
                    fixture_irq_regs(None);
                    nv_rs_test_fast_nonstall_reset();
                }
            }
        }
        let _guard = Guard(owner);
        MODE.store(0, Ordering::Release);
        // SAFETY: the host fixture owns the shared event-post model for this test.
        unsafe { nv_rs_test_fast_nonstall_reset() };
        // SAFETY: host test fixture registers a valid static register model and owner/pci tokens.
        unsafe {
            fixture_irq_regs(Some(regs));
            assert_eq!(alone_gp104(owner, pci, 42, &sources), 0);
            assert_eq!(alone_gp104(owner, pci, 42, &sources), EINVAL);
            assert_eq!(alone(&GV100, owner, pci, 42), EINVAL);
        }
        let e = ENTRIES
            .0
            .iter()
            // SAFETY: single-threaded test owns the bound slot until `_guard` drops.
            .map(|c| unsafe { &*c.get() })
            .find(|e| e.pci.load(Ordering::Acquire) == pci)
            .expect("bound P4 slot");
        assert!(e.p4.is_some());
        GR_ACK.store(0, Ordering::Release);
        REARM_BEFORE_SET.store(0, Ordering::Release);
        // SAFETY: the fixture holds the registered callback until close.
        unsafe {
            assert_eq!(fixture_irq_top(), WAKE_THREAD);
            assert_eq!(GR_ACK.load(Ordering::Acquire), 2);
            assert_eq!(REARM_BEFORE_SET.load(Ordering::Acquire), 1);
            fixture_set_irq_mode(INTX);
            GR_ACK.store(0, Ordering::Release);
            REARM_BEFORE_SET.store(0, Ordering::Release);
            assert_eq!(fixture_irq_top(), WAKE_THREAD);
            assert_eq!(GR_ACK.load(Ordering::Acquire), 2);
            assert_eq!(REARM_BEFORE_SET.load(Ordering::Acquire), 0);
            fixture_set_irq_mode(MSI);
        }
        assert_ne!(e.pending.load(Ordering::Acquire) & 1, 0);
        assert_eq!(
            translate_p4_events((1 << 0) | (1 << 11) | (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15)),
            (1 << 0)
                | (1 << SLOT_FIFO)
                | (1 << SLOT_NVENC0)
                | (1 << (SLOT_NVENC0 + 1))
                | (1 << SLOT_SEC2)
                | (1 << SLOT_NVDEC0)
        );
        e.pending.store(0, Ordering::Release);
        PMC_READS.store(0, Ordering::Release);
        MODE.store(5, Ordering::Release);
        // SAFETY: the fixture holds the registered callback until close.
        assert_eq!(unsafe { fixture_irq_top() }, NONE);
        assert_eq!(REARM_BEFORE_SET.load(Ordering::Acquire), 1);
        assert_eq!(e.pending.load(Ordering::Acquire), 0);
        MODE.store(3, Ordering::Release);
        assert_eq!(e.top_p4(), (false, false));
        MODE.store(4, Ordering::Release);
        assert_eq!(e.top_p4(), (false, false));
        assert_eq!(e.mask_p4_hw(), ESTALE);
        MODE.store(0, Ordering::Release);
        REARM_BEFORE_SET.store(0, Ordering::Release);
        SET_WRITES.store(0, Ordering::Release);
        assert_eq!(e.unmask_p4_hw(), 0);
        assert_eq!(REARM_BEFORE_SET.load(Ordering::Acquire), 2);
        assert_eq!(SET_WRITES.load(Ordering::Acquire), 1);
        assert!(e.on.load(Ordering::Acquire));
        MODE.store(6, Ordering::Release);
        SET_WRITES.store(0, Ordering::Release);
        assert_eq!(e.unmask_p4_hw(), -19);
        assert_eq!(SET_WRITES.load(Ordering::Acquire), 0);
        assert!(!e.on.load(Ordering::Acquire));
        MODE.store(0, Ordering::Release);
        assert_eq!(e.unmask_p4_hw(), 0);
        assert!(e.on.load(Ordering::Acquire));
        MODE.store(1, Ordering::Release);
        assert_eq!(e.mask_p4_hw(), ESTALE);
        assert!(!e.on.load(Ordering::Acquire));
        MODE.store(2, Ordering::Release);
        assert_eq!((e.top_p4(), e.mask_p4_hw(), e.unmask_p4_hw()), ((false, false), ESTALE, ENODEV));
        assert!(!e.on.load(Ordering::Acquire));
        MODE.store(0, Ordering::Release);
        assert_eq!(e.mask_p4_hw(), 0);
        assert_eq!(e.unmask_p4_hw(), 0);
        assert!(e.on.load(Ordering::Acquire));
        extern "C" fn retire(owner: *mut c_void) {
            owner_closed(owner);
        }
        // SAFETY: the fixture holds the live owner and registered callbacks.
        assert_eq!(unsafe { nv_rs_irq_close_notify(owner, retire) }, 0);
        assert!(e.p4.is_none() && e.pci.load(Ordering::Acquire).is_null());
        // Incumbent-owner -EBUSY (ops->mask not invoked) must not touch hardware or retain slot.
        CLEAR_WRITES.store(0, Ordering::Release);
        // SAFETY: fixture register model is active with live tokens.
        unsafe {
            fixture_set_irq_bind_busy_no_mask(1);
            assert_eq!(alone_gp104(owner, pci, 42, &sources), -16);
        }
        assert_eq!(CLEAR_WRITES.load(Ordering::Acquire), 0);
        assert!(
            e.p4.is_none()
                && !e.p4_mask_dirty.load(Ordering::Acquire)
                && !e.p4_mask_attempted.load(Ordering::Acquire)
                && e.pci.load(Ordering::Acquire).is_null()
                && e.owner.is_null()
        );
        MODE.store(1, Ordering::Release);
        // SAFETY: the fixture owns the callback and tokens through the successful close.
        unsafe {
            assert_eq!(alone_gp104(owner, pci, 42, &sources), ESTALE);
            assert_eq!(CLEAR_WRITES.load(Ordering::Acquire), 2);
            assert_eq!(nv_rs_irq_close_notify(owner, retire), -5);
            assert!(e.p4.is_some() && e.p4_mask_dirty.load(Ordering::Acquire));
            MODE.store(0, Ordering::Release);
            assert_eq!(nv_rs_irq_close_notify(owner, retire), 0);
        }
        assert!(e.p4.is_none() && !e.p4_mask_dirty.load(Ordering::Acquire));
    }

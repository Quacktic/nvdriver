//! Owned immutable Linux OBJOS shared by the actual system and PF graph.
//! The system base retains storage until all GPU graph references drain.
use core::{
    ffi::c_void,
    mem,
    num::NonZeroU64,
    ptr::NonNull,
    sync::atomic::{AtomicU32, Ordering},
};
use nv_rs_core::mmu::system_os::State;
unsafe extern "C" {
    fn nv_rs_clock_store_process_context() -> bool;
    fn nv_rs_clock_store_alloc(bytes: usize) -> *mut c_void;
    fn nv_rs_clock_store_free(pointer: *mut c_void) -> i32;
}
struct Stored {
    references: AtomicU32,
    logical: NonZeroU64,
    state: State,
}
/// Frees the storage of a system owner once only the owner's own reference
/// is left; the OBJOS and OBJPFM owners close the same way.
///
/// Callers must pass the owning container's `slot` under `&mut SystemOs` or
/// `&mut Platform` (where `*slot`, if `Some`, came from `nv_rs_clock_store_alloc`
/// and holds an initialized `T` whose refcount starts at `1`) along with the
/// `references` accessor for that `T`'s reference-count field.
pub(crate) fn release<T>(
    slot: &mut Option<NonNull<T>>,
    references: fn(&T) -> &AtomicU32,
) -> Result<(), i32> {
    let Some(pointer) = *slot else {
        return Ok(());
    };
    // SAFETY: `nv_rs_clock_store_process_context` is a read-only kernel context check
    // with no pointer arguments or preconditions.
    if !unsafe { nv_rs_clock_store_process_context() } {
        return Err(-11);
    }
    // SAFETY: While `*slot` is `Some`, the owner holds a live reference count on the
    // initialized `T` allocation, so `pointer.as_ref()` is valid for reading the
    // refcount field returned by `references`.
    if references(unsafe { pointer.as_ref() }).load(Ordering::Acquire) != 1 {
        return Err(-16);
    }
    // SAFETY: Process context was checked above. The caller's exclusive `&mut SystemOs` /
    // `&mut Platform` owning `slot` prevents new external references via `reference()`,
    // while the Acquire load of 1 from `references` proves no `OsReference` /
    // `PlatformReference` exists to call `try_clone()`. `pointer` came from
    // `nv_rs_clock_store_alloc`, and `*slot` is cleared immediately on status 0.
    let status = unsafe { nv_rs_clock_store_free(pointer.as_ptr().cast()) };
    if status != 0 {
        return Err(status);
    }
    *slot = None;
    Ok(())
}
pub struct SystemOs {
    pointer: Option<NonNull<Stored>>,
}
/// Immutable internal system-child reference. No module pin is added to a GPU
/// driver base (which would prevent module removal from invoking PCI teardown).
/// Enclosing owners keep the module context just as they do for CPU graph data.
pub struct OsReference {
    pointer: NonNull<Stored>,
}
// Shared data is immutable; only the reference count changes atomically.
// Reference Drop never frees storage or invokes a process-context OS service.
unsafe impl Send for OsReference {}
unsafe impl Sync for OsReference {}
impl SystemOs {
    pub fn construct(logical: NonZeroU64) -> Result<Self, i32> {
        // SAFETY: `nv_rs_clock_store_process_context` is a read-only kernel context check
        // with no pointer arguments or preconditions.
        if !unsafe { nv_rs_clock_store_process_context() } {
            return Err(-11);
        }
        let pointer = NonNull::new(
            // SAFETY: Process context was checked above; returns null or a zeroed
            // `size_of::<Stored>()` kernel allocation suitable for `Stored`.
            unsafe { nv_rs_clock_store_alloc(mem::size_of::<Stored>()) }.cast::<Stored>(),
        )
        .ok_or(-12)?;
        // SAFETY: `pointer` is a freshly allocated, exclusively owned `Stored` buffer from
        // `nv_rs_clock_store_alloc`, initialized once before sharing.
        unsafe {
            pointer.as_ptr().write(Stored {
                references: AtomicU32::new(1),
                logical,
                state: State::construct_linux(),
            });
        }
        Ok(Self {
            pointer: Some(pointer),
        })
    }
    pub fn reference(&self) -> Result<OsReference, i32> {
        let pointer = self.pointer.ok_or(-19)?;
        // SAFETY: While `self.pointer` is `Some`, `self` holds a live reference on the
        // initialized immutable `Stored` allocation, keeping `pointer` valid.
        unsafe {
            pointer
                .as_ref()
                .references
                .try_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                    if n > 0 && n < u32::MAX {
                        Some(n + 1)
                    } else {
                        None
                    }
                })
        }
        .map_err(|_| -75)?;
        Ok(OsReference { pointer })
    }
    pub fn close(&mut self) -> Result<(), i32> {
        release(&mut self.pointer, |stored| &stored.references)
    }
}
impl OsReference {
    pub fn logical_base(&self) -> NonZeroU64 {
        // SAFETY: This `OsReference` holds a live refcount > 1 on the initialized immutable
        // `Stored` allocation, which `release` refuses to free while refcount != 1.
        unsafe { self.pointer.as_ref().logical }
    }
    pub fn is_sim_mods(&self) -> bool {
        // SAFETY: This `OsReference` holds a live refcount on the initialized immutable `Stored`.
        unsafe { self.pointer.as_ref().state.is_sim_mods() }
    }
    pub(crate) fn state(&self) -> State {
        // SAFETY: This `OsReference` holds a live refcount on the initialized immutable `Stored`.
        unsafe { self.pointer.as_ref().state }
    }
    pub fn properties(&self) -> [u8; 16] {
        // SAFETY: This `OsReference` holds a live refcount on the initialized immutable `Stored`.
        unsafe { *self.pointer.as_ref().state.properties() }
    }
    pub fn try_clone(&self) -> Result<Self, i32> {
        // SAFETY: This `OsReference` holds a live refcount > 1 on the initialized immutable
        // `Stored` allocation, so `self.pointer` stays live through the atomic increment.
        unsafe {
            self.pointer
                .as_ref()
                .references
                .try_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                    if n > 1 && n < u32::MAX {
                        Some(n + 1)
                    } else {
                        None
                    }
                })
        }
        .map_err(|_| -75)?;
        Ok(Self {
            pointer: self.pointer,
        })
    }
}
impl Drop for OsReference {
    fn drop(&mut self) {
        // SAFETY: This `OsReference` holds a live refcount > 1 on the initialized `Stored`
        // allocation; `Release` synchronizes with `release`'s `Acquire` check before freeing.
        let old = unsafe {
            self.pointer
                .as_ref()
                .references
                .fetch_sub(1, Ordering::Release)
        };
        debug_assert!(old > 1);
    }
}
impl Drop for SystemOs {
    fn drop(&mut self) {
        let _ = self.close();
    }
}

//! CPU timeout configuration at the adapter factory boundary.
use crate::{
    acr_bringup, bar1_bringup, device_software, fifo_bringup,
    firmware_pack::{self, LoadedPack},
    gpu::{GpuLease, LockedGpuRegisters},
    gpu_registry, gr_bringup,
    hypervisor::BuildProduct,
    irq::ColdRegistration,
    nvdec_bringup, pmu_bringup, runtime_threads,
    scheduling::{Diagnostics, ThreadServices},
    thread_state, timeout_runtime,
};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    bringup::ExecutedStatus,
    bus_stage, mc_load, mc_reset,
    stage::{self, Nv033863Record, Sanity},
    thread_timeout::Node,
    timer::init as timer_init,
};
// used only by the codegen audit's PMU wrappers (see `PmuWaitError`)
#[cfg(feature = "codegen_audit")]
use crate::pci::{PmuStartup, PmuStartupOwner};
#[cfg(feature = "codegen_audit")]
use nv_rs_core::gpu::{pmu_sequence, pmu_wait, timeout};
use nv_rs_core::mmu::{bar2_setup, placement, pramin};

unsafe extern "C" {
    fn nv_rs_rm_api_lock();
    fn nv_rs_rm_api_unlock();
    fn nv_rs_hardware_inventory() -> bool;
    fn nv_rs_bringup_level() -> u32;
    fn nv_rs_bringup_bar1() -> bool;
    fn nv_rs_runtime_engines() -> bool;
    fn nv_rs_nvlink_enabled() -> bool;
    fn nv_rs_bringup_note(pci: *mut core::ffi::c_void, code: u32, value: u32);
    fn nv_rs_open_trace_enabled() -> i32;
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_vram_limit_mb() -> u32;
    fn nv_rs_vram_limit_mb_map_copy(out: *mut u8, cap: usize) -> usize;
    fn nv_rs_force_pcie_gen() -> u32;
    fn nv_rs_force_pcie_gen_map_copy(out: *mut u8, cap: usize) -> usize;
    fn nv_rs_p100_hbm_ndiv() -> u32;
    fn nv_rs_p100_hbm_ndiv_map_copy(out: *mut u8, cap: usize) -> usize;
    fn nv_rs_hbm_clock_arch_log(
        arch_id: u32,
        from_khz: u32,
        to_khz: u32,
        from_ndiv: u32,
        to_ndiv: u32,
        lock_us: u32,
    );
    fn nv_rs_gddr5x_timing_profile() -> u32;
    fn nv_rs_gddr5x_timing_map_copy(out: *mut u8, cap: usize) -> usize;
    fn nv_rs_gddr5x_timing_log(profile: u32, from_t0: u32, to_t0: u32, from_t1: u32, to_t1: u32);
    fn nv_rs_pci_bdf(
        pci: *mut core::ffi::c_void,
        domain: *mut u16,
        bus: *mut u8,
        dev: *mut u8,
        func: *mut u8,
    ) -> bool;
    fn nv_rs_pci_upstream_max_gen(pci: *mut core::ffi::c_void) -> u32;
    fn nv_rs_pci_upstream_get_target_gen(pci: *mut core::ffi::c_void) -> u32;
    fn nv_rs_pci_upstream_set_target_gen(pci: *mut core::ffi::c_void, target_gen: u32) -> i32;
    fn nv_rs_pci_bar2_map(pci: *mut core::ffi::c_void, bytes: u64) -> i32;
    fn nv_rs_pci_bar2_unmap(pci: *mut core::ffi::c_void);
    fn nv_rs_pci_bar2_read32(pci: *mut core::ffi::c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_bar2_write32(pci: *mut core::ffi::c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_hardware_inventory_log(pci: *mut core::ffi::c_void, offset: u32, value: u32);
    fn nv_rs_hardware_inventory_firmware(
        pci: *mut core::ffi::c_void,
        error: i32,
        records: u32,
        bytes: u32,
    );
    #[cfg(nv_rs_edu_guest)]
    fn vm_verify_open_irq(pci: *mut core::ffi::c_void, mode: u32) -> i32;
}

struct ApiGuard;

impl ApiGuard {
    unsafe fn acquire() -> Self {
        unsafe {
            nv_rs_rm_api_lock();
            Self
        }
    }
}

impl Drop for ApiGuard {
    fn drop(&mut self) {
        unsafe { nv_rs_rm_api_unlock() };
    }
}

// The ordinary startup path has no diagnostic callbacks. If configuration
// requests one, return the service error rather than claiming it executed.
struct UnavailableDiagnostics;
impl Diagnostics for UnavailableDiagnostics {
    fn print_node(&mut self, _: &Node) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn configured_timeout(&mut self, _: u64) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn assert_timeout(&mut self) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn log_yield(&mut self) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}

fn status_errno(status: NvStatus) -> i32 {
    match status {
        NvStatus(0x51) => -12,
        NvStatus::NOT_SUPPORTED => -95,
        _ => -5,
    }
}

/// Configure the first software graph under its operation lock. The caller
/// supplies the real entry point address for the registry trace.
/// # Safety
/// The caller holds the selected adapter's access policy in process context.
/// Lock order is GPU operation, then software manager. Registration, clock
/// reads, current-entry reset, and release do not reenter the manager.
pub unsafe fn configure_timeout(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    caller: u64,
) -> Result<(), i32> {
    unsafe {
        configure_timeout_with(lease, guard, |registry, view| {
            let mut services = ThreadServices::new(UnavailableDiagnostics);
            let mut current = registry
                .enter(0, caller, &mut services)
                .map_err(status_errno)?
                .ok_or(-95)?;
            initialize_timeout(view, &mut current, &mut services)
        })
    }
}

unsafe fn configure_timeout_with(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    configure: impl FnOnce(&thread_state::Registry, device_software::View<'_>) -> Result<(), i32>,
) -> Result<(), i32> {
    unsafe {
        runtime_threads::with_configuration(|registry| {
            device_software::with(lease, guard, |view| {
                match view.record.phase() {
                    timeout_runtime::Phase::Configured => return Ok(()),
                    timeout_runtime::Phase::Fresh => {}
                    _ => return Err(-5),
                }
                configure(registry, view)
            })
            .map_err(|error| error.kernel)?
        })?
    }
}

fn initialize_timeout(
    mut view: device_software::View<'_>,
    current: &mut thread_state::Entry<'_>,
    services: &mut ThreadServices<UnavailableDiagnostics>,
) -> Result<(), i32> {
    let mut product = BuildProduct::current().map_err(|_| -95)?;
    view.initialize_timeout(current, &mut product, services)
        .map_err(|error| match error {
            timeout_runtime::Error::Parent(errno) => errno,
            timeout_runtime::Error::Service(status) => status_errno(status),
            _ => -5,
        })
}

/// Read-only GV100 registers logged for bring-up when the module parameter
/// asks for it: identity, interrupt and engine enables, PTIMER, the FIFO
/// configuration with its PBDMA runlist masks, the 64 device-info words, the
/// local memory range and the control and security words of the PMU, SEC2,
/// FECS and GPCCS Falcons. Each entry is a first offset and a word count.
static INVENTORY: [(u32, u32); 23] = [
    (0x0000_0000, 2),
    (0x0000_0a00, 1),
    (0x0000_0100, 2),
    (0x0000_0140, 2),
    (0x0000_0200, 1),
    (0x0000_1100, 1),
    (0x0000_1140, 1),
    (0x0000_9080, 1),
    (0x0000_9400, 1),
    (0x0000_9410, 1),
    (0x0008_8000, 4),
    (0x0000_2004, 1),
    (0x0000_2390, 16),
    (0x0002_2700, 64),
    (0x0010_0ce0, 1),
    (0x0010_a100, 1),
    (0x0010_a240, 1),
    (0x0008_7100, 1),
    (0x0008_7240, 1),
    (0x0040_9100, 1),
    (0x0040_9240, 1),
    (0x0041_a100, 1),
    (0x0041_a240, 1),
];

/// Diagnostic only. It performs no writes and is not part of initialization.
fn log_register_inventory(lease: &GpuLease) -> Result<(), i32> {
    let mut guard = unsafe { lease.lock_register_io() }?;
    for &(first, count) in INVENTORY.iter() {
        for index in 0..count {
            let offset = first + index * 4;
            let value = guard.read(offset)?;
            unsafe { nv_rs_hardware_inventory_log(guard.pci_token(), offset, value) };
        }
    }
    Ok(())
}

/// Diagnostic only. It performs no writes and is not part of initialization.
fn log_inventory(lease: &GpuLease) -> Result<(), i32> {
    log_register_inventory(lease)?;
    // Report whether the packed firmware container is installed and well
    // formed. Nothing is decoded or sent to the GPU here.
    let guard = unsafe { lease.lock_register_io() }?;
    let pci = guard.pci_token();
    drop(guard);
    let (error, records, bytes) = match unsafe { LoadedPack::request_gv100(pci) } {
        Ok(loaded) => match loaded.pack() {
            Ok(pack) => (0, pack.len(), loaded.size() as u32),
            Err(_) => (-22, 0, 0),
        },
        Err(firmware_pack::Error::Request(error)) => (error, 0, 0),
        Err(firmware_pack::Error::Format(_)) => (-22, 0, 0),
    };
    unsafe { nv_rs_hardware_inventory_firmware(pci, error, records, bytes) };
    Ok(())
}

struct McRegisters<'a>(&'a mut LockedGpuRegisters);
impl nv_rs_core::gpu::registers::RegisterIo for McRegisters<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.0.read32(offset)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.0.write32(offset, value)
    }
}
impl mc_load::Io for McRegisters<'_> {
    fn delay_us(&mut self, microseconds: u32) -> Result<(), NvStatus> {
        unsafe { nv_rs_os_busy_us(microseconds) };
        Ok(())
    }
}

/// Note codes logged by the first-open hardware bring-up stages.
const NOTE_MC_RESET: u32 = 0x4d43_0003;
const NOTE_MC_RESET_ENABLE: u32 = 0x4d43_0004;
const NOTE_CE_PREBOND: u32 = 0x5343_0002;
const NOTE_RESET_DIAGNOSTIC: u32 = 0x4d43_00d0;
const NOTE_MC_LOAD: u32 = 0x4d43_0001;
/// The PMC enable word or the bus interrupt mask could not be written back
/// at the end of first-open teardown (or the registers could not be locked
/// for it): the value that PMC enable should have.
const NOTE_RESTORE_FAILED: u32 = 0x4d43_00fe;

/// Services of the first-open engine reset _nv043609rm for the unified
/// first-open stage path. The full reset reaches only the register, delay
/// and bus methods; the partial-reset callees have no provider here.
pub(crate) struct McReset<'a>(pub(crate) &'a mut LockedGpuRegisters);
impl McReset<'_> {
    fn note(&mut self, value: u32) {
        unsafe { nv_rs_bringup_note(self.0.pci_token(), NOTE_RESET_DIAGNOSTIC, value) };
    }
}
impl nv_rs_core::gpu::registers::RegisterIo for McReset<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.0.read32(offset)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.0.write32(offset, value)
    }
}
impl bus_stage::Diagnostics for McReset<'_> {
    fn log(&mut self, _module: u32, location: u32) -> Result<(), NvStatus> {
        self.note(location);
        Ok(())
    }
    fn log_status(
        &mut self,
        _module: u32,
        location: u32,
        _status: NvStatus,
    ) -> Result<(), NvStatus> {
        self.note(location);
        Ok(())
    }
    fn log_bus_timeout(
        &mut self,
        _module: u32,
        location: u32,
        address: u32,
        detail: u32,
        _bit0: u32,
    ) -> Result<(), NvStatus> {
        self.note(location);
        self.note(address);
        self.note(detail);
        Ok(())
    }
    fn assert_failed(&mut self, line: u32) -> Result<(), NvStatus> {
        self.note(line);
        Ok(())
    }
    fn nv046747(&mut self, _status: NvStatus, line: u32) -> Result<(), NvStatus> {
        self.note(line);
        Ok(())
    }
    fn nv046752(&mut self, _level: u32, _status: NvStatus, line: u32) -> Result<(), NvStatus> {
        self.note(line);
        Ok(())
    }
}
/// The function at OBJBUS+220 uses none of these; StateLoad proper does, and
/// its providers (BAR2 instance block, system-memory flush, GPU+22c8 object)
/// do not exist yet.
impl bus_stage::LoadServices for McReset<'_> {
    fn nv030976(&mut self, _region: u32) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn gpu_slot_5c8(&mut self, _region: u32) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn gpu_1f80_slot_4e8(&mut self) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn bar2_instance_address(&mut self) -> Result<u64, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn bar2_instance_aperture(&mut self) -> Result<u8, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv039553(&mut self) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv036619(&mut self) -> Result<bool, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn gpu_22c8_11d8_present(&mut self) -> Result<bool, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv019282(&mut self, _id: u32, _byte: u8) -> Result<u8, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv019141(&mut self, _id: u32, _byte: u8) -> Result<u8, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}
impl mc_reset::Services for McReset<'_> {
    fn delay_us(&mut self, microseconds: u32) -> Result<(), NvStatus> {
        unsafe { nv_rs_os_busy_us(microseconds) };
        Ok(())
    }
    /// Needs the FIFO engine table; only the partial reset asks for it.
    fn fifo_engine_reset_bit(
        &mut self,
        _descriptor: u32,
    ) -> Result<Result<u32, NvStatus>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    /// Needs the constructed timer object; only the partial reset calls it.
    fn timer_slot_180(&mut self, _argument: u32) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    /// _nv018640rm on a bus object as its GV100 constructor leaves it: the
    /// function reads only the interrupt mask word at OBJBUS+668.
    fn bus_slot_220(&mut self) -> Result<ExecutedStatus, NvStatus> {
        let state = bus_stage::State {
            bus_460: 0,
            bus_461: 0,
            bus_467: 0,
            bus_469: 0,
            bus_5e4: 0,
            bus_5e8: 0,
            bus_5f0: 0,
            bus_664: 0,
            bus_668: bus_stage::INTERRUPT_MASK_AT_CONSTRUCT,
            gpu_4dd8: 0,
            gpu_1ec0_4384: 0,
        };
        let (_, status) = bus_stage::load_slot_220(self, state)?;
        Ok(ExecutedStatus::completed(status))
    }
    fn log_status(
        &mut self,
        _module: u32,
        location: u32,
        _status: NvStatus,
    ) -> Result<(), NvStatus> {
        self.note(location);
        Ok(())
    }
    fn nv046747(&mut self, _status: NvStatus, line: u32) -> Result<(), NvStatus> {
        self.note(line);
        Ok(())
    }
}
const NOTE_TIMER_INIT: u32 = 0x544d_0001;
const NOTE_TIMER_DIAGNOSTIC: u32 = 0x544d_00d0;

struct TimerInit<'a> {
    registers: &'a mut LockedGpuRegisters,
    clock: crate::clock::LinuxClock,
}
impl nv_rs_core::gpu::registers::RegisterIo for TimerInit<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.registers.read32(offset)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.registers.write32(offset, value)
    }
}
impl timer_init::Io for TimerInit<'_> {
    fn system_time(&mut self) -> Result<timer_init::SystemTime, NvStatus> {
        Ok(self.clock.system_time())
    }
    fn diagnostic(&mut self, event: timer_init::Diagnostic) -> Result<(), NvStatus> {
        let value = match event {
            timer_init::Diagnostic::ControlMessage4e => 0x4e,
            timer_init::Diagnostic::ControlMessage50 => 0x50,
            timer_init::Diagnostic::Assertion50 => 0x1050,
        };
        unsafe { nv_rs_bringup_note(self.registers.pci_token(), NOTE_TIMER_DIAGNOSTIC, value) };
        Ok(())
    }
}

/// GV100 timer StateInitLocked _nv059663rm. The timer object is not
/// constructed here: its byte 24e is the value the GV100 property initializer
/// _nv005844rm selects (clear) and its busy word starts at zero as the
/// original constructor leaves it.
fn timer_init_locked(lease: &GpuLease, guard: &mut LockedGpuRegisters) -> Result<NvStatus, i32> {
    let selection = unsafe {
        device_software::with(lease, guard, |view| {
            view.parent.with_image(|image| timer_init::Selection {
                gpu_90b: image[0x90b] != 0,
                timer_24e: false,
                gpu_998: image[0x998] != 0,
                gpu_69e4: u32::from_le_bytes([
                    image[0x69e4],
                    image[0x69e5],
                    image[0x69e6],
                    image[0x69e7],
                ]),
                gpu_e01: image[0xe01] != 0,
            })
        })
    }
    .map_err(|error| error.kernel)??;
    let mut state = timer_init::InitState::from_owner(0);
    let mut io = TimerInit {
        registers: guard,
        clock: crate::clock::LinuxClock,
    };
    timer_init::initialize_locked(&mut io, &mut state, &selection)
        .map(|executed| executed.status())
        .map_err(status_errno)
}

/// Note codes of the BAR2 bring-up level.
const NOTE_BAR2_STAGE: u32 = 0x4232_0001;
const NOTE_BAR2_BLOCK: u32 = 0x4232_0002;
const NOTE_BAR2_SELF_MAP: u32 = 0x4232_0003;
const NOTE_BAR2_PRAMIN: u32 = 0x4232_0004;
const NOTE_BAR2_VERIFY: u32 = 0x4232_0005;
const NOTE_BAR2_TEARDOWN: u32 = 0x4232_0006;

/// Placement notes. 0x10 to 0x17 carry the register words the placement is
/// computed from, in the order of `placement_register`; the fault-buffer
/// words are the value of the last read.
const NOTE_PLACEMENT_INPUT: u32 = 0x4232_0010;
const NOTE_PLACEMENT_CLASS: u32 = 0x4232_0018;
const NOTE_PLACEMENT_HIDDEN_LIMIT: u32 = 0x4232_0020;
/// Addresses are noted in 4 KiB pages.
const NOTE_PLACEMENT_RESERVED_BASE: u32 = 0x4232_0021;
const NOTE_PLACEMENT_RESERVED_SIZE: u32 = 0x4232_0022;
const NOTE_PLACEMENT_COMPTAG_STORE: u32 = 0x4232_0023;
const NOTE_PLACEMENT_MMU_READ_PAGE: u32 = 0x4232_0024;
const NOTE_PLACEMENT_MMU_WRITE_PAGE: u32 = 0x4232_0025;
const NOTE_PLACEMENT_FLUSH_PAGE: u32 = 0x4232_0026;
const NOTE_PLACEMENT_TEST_PAGE: u32 = 0x4232_0027;
const NOTE_PLACEMENT_WPR_SIZED: u32 = 0x4232_0028;
/// Base of the internal heap region with the cross-object sizes taken as
/// zero, which is the highest base the original can have.
const NOTE_PLACEMENT_INTERNAL_BASE: u32 = 0x4232_0029;
const NOTE_PLACEMENT_REFUSAL: u32 = 0x4232_002f;
/// Refusal reasons of the placement (value of `NOTE_PLACEMENT_REFUSAL`).
const REFUSAL_NOT_3D_CONTROLLER: u32 = 1;
const REFUSAL_REGISTER_WORD: u32 = 2;
/// Detail: `placement_error_code`.
const REFUSAL_PLACEMENT: u32 = 3;
/// The placement registers in note order. A match and not a table: the
/// module must not reference statics through the GOT.
const fn placement_register(index: usize) -> u32 {
    match index {
        0 => placement::FRAMEBUFFER_RANGE,
        1 => placement::ACCESS_COUNTER_ENTRIES,
        2 => FAULT_BUFFER_0_SIZE,
        3 => FAULT_BUFFER_1_SIZE,
        4 => placement::FIFO_CHANNELS,
        5 => placement::COPY_ENGINE_0_CAPABILITIES,
        6 => placement::LTC_GEOMETRY,
        _ => placement::LTC_COUNT,
    }
}
const FAULT_BUFFER_0_SIZE: u32 = 0x10_0e34;
const FAULT_BUFFER_1_SIZE: u32 = 0x10_0e48;
/// PCI configuration word 8 (revision and class code) in the BAR0 mirror.
const PCI_CLASS_REGISTER: u32 = 0x8_8008;
const PRAMIN_WINDOW_REGISTER: u32 = 0x1700;

struct Bar2Io<'a> {
    registers: &'a mut LockedGpuRegisters,
    default_us: u32,
    deadline_ns: u64,
}
impl bar2_setup::Io for Bar2Io<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        nv_rs_core::gpu::registers::RegisterIo::read32(self.registers, offset)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        nv_rs_core::gpu::registers::RegisterIo::write32(self.registers, offset, value)
    }
    fn bar2_read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let mut value = 0;
        match unsafe {
            nv_rs_pci_bar2_read32(self.registers.pci_token(), u64::from(offset), &mut value)
        } {
            0 => Ok(value),
            _ => Err(NvStatus(0xffff)),
        }
    }
    fn bar2_write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        match unsafe {
            nv_rs_pci_bar2_write32(self.registers.pci_token(), u64::from(offset), value)
        } {
            0 => Ok(()),
            _ => Err(NvStatus(0xffff)),
        }
    }
    /// The mapping is uncached, so stores are not buffered.
    fn write_combine_flush(&mut self) {}
    fn timeout_start(&mut self, _wait: bar2_setup::Wait) {
        self.deadline_ns = crate::clock::LinuxClock
            .monotonic_ns()
            .saturating_add(u64::from(self.default_us) * 1000);
    }
    fn timeout_check(&mut self, _wait: bar2_setup::Wait) -> NvStatus {
        if crate::clock::LinuxClock.monotonic_ns() < self.deadline_ns {
            NvStatus::OK
        } else {
            bar2_setup::TIMEOUT
        }
    }
    /// The memory system's level-2 cache service (_nv041683rm) is not
    /// implemented, so the pattern test stops at its first use.
    fn l2_invalidate_evict(&mut self, _flags: u32) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}

/// Register access of the placement chain. It remembers the first and the
/// last value read from each placement register.
struct PlacementIo<'a> {
    registers: &'a mut LockedGpuRegisters,
    first: [Option<u32>; 8],
    last: [u32; 8],
}
impl nv_rs_core::gpu::registers::RegisterIo for PlacementIo<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let value = nv_rs_core::gpu::registers::RegisterIo::read32(self.registers, offset)?;
        let mut index = 0;
        while index < 8 {
            if placement_register(index) == offset {
                self.first[index].get_or_insert(value);
                self.last[index] = value;
            }
            index += 1;
        }
        Ok(value)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        nv_rs_core::gpu::registers::RegisterIo::write32(self.registers, offset, value)
    }
}
impl nv_rs_core::gpu::gmmu_fault_buffer_size::Services for PlacementIo<'_> {
    /// Only the rewrite form of _nv040937rm logs; its predicates are clear here.
    fn log(&mut self, _module: u32, _location: u32) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv046745(&mut self, _line: u32) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}

fn placement_error_code(error: placement::Error) -> u32 {
    match error {
        placement::Error::Asserted(line) => 0x1000_0000 | line,
        placement::Error::Status(status) => 0x2000_0000 | status,
        placement::Error::Levels(error) => 0x3000_0000 | (bar2_error_code(error) & 0xff),
        placement::Error::Regions => 0x4000_0000,
        placement::Error::NoSpace => 0x5000_0000,
        placement::Error::Capacity => 0x6000_0000,
        placement::Error::Foreign => 0x7000_0000,
        placement::Error::Register(status) => 0x8000_0000 | status.0,
    }
}

/// The first-open placement from the registers of this board, read in the
/// original order: LTC count and framebuffer range (region table,
/// _nv043988rm), LTC geometry (_nv045238rm), then the hidden-range chain of
/// _nv039316rm, which also rewrites the two fault-buffer size registers with
/// bit 30 set as _nv040937rm does. Those two registers are written back
/// afterwards if that changed them.
///
/// Refused, with the reason noted: a board that is not a PCI 3D controller
/// (a display engine or a console framebuffer adds reserved memory and
/// regions this path does not compute), a register word with the PRI error
/// signature, and every input for which the original asserts or fails.
/// Assumed and not checked here: no registry override of the original
/// (RMBug1848110War, RMBar2ApertureSizeMB, RMSetMmuDummyPageSize,
/// OverrideFbSize, instance-location overrides), the GV100 defaults of the
/// objects this path does not construct (`HiddenConfig::GV100_FIRST_OPEN`),
/// and no retired page inside the top of the internal heap region.
#[inline(never)]
fn compute_placement(guard: &mut LockedGpuRegisters) -> Result<placement::Placement, i32> {
    let pci = guard.pci_token();
    let note = |code, value| unsafe { nv_rs_bringup_note(pci, code, value) };
    let refuse = |reason, detail| {
        note(NOTE_PLACEMENT_REFUSAL, reason);
        note(NOTE_PLACEMENT_REFUSAL, detail);
        note(NOTE_BAR2_STAGE, 0xffff_0001);
        Err(-95)
    };
    let class = guard.read(PCI_CLASS_REGISTER)?;
    note(NOTE_PLACEMENT_CLASS, class);
    if class >> 8 != 0x03_0200 {
        return refuse(REFUSAL_NOT_3D_CONTROLLER, class);
    }
    let mut io = PlacementIo {
        registers: guard,
        first: [None; 8],
        last: [0; 8],
    };
    let read = |io: &mut PlacementIo, offset| {
        nv_rs_core::gpu::registers::RegisterIo::read32(io, offset).map_err(|_| -5)
    };
    let ltc_count = read(&mut io, placement::LTC_COUNT)?;
    let framebuffer_range = read(&mut io, placement::FRAMEBUFFER_RANGE)?;
    let ltc_geometry = read(&mut io, placement::LTC_GEOMETRY)?;
    let hidden =
        placement::hidden_aperture_bytes(&mut io, placement::HiddenConfig::GV100_FIRST_OPEN);
    let (first, last) = (io.first, io.last);
    // _nv040937rm leaves bit 30 set; this path leaves the registers as found.
    let mut index = 2;
    while index < 4 {
        if let Some(found) = first[index] {
            if found != last[index] {
                guard.write(placement_register(index), found)?;
            }
        }
        index += 1;
    }
    // A read the PRI hub rejected returns 0xbadXXXXX.
    let mut rejected = None;
    let mut index = 0;
    while index < 8 {
        note(NOTE_PLACEMENT_INPUT + index as u32, last[index]);
        if first[index].is_some() && last[index] >> 20 == 0xbad && rejected.is_none() {
            rejected = Some(placement_register(index));
        }
        index += 1;
    }
    if let Some(register) = rejected {
        return refuse(REFUSAL_REGISTER_WORD, register);
    }
    let computed = hidden.and_then(|hidden_bytes| {
        placement::first_open(placement::Inputs {
            framebuffer_range,
            hidden_bytes,
            ltc_geometry,
            ltc_count,
            workaround: false,
            attribute_bytes: 0,
            other_heap_bytes: 0,
        })
    });
    let computed = match computed {
        Ok(computed) => computed,
        Err(error) => return refuse(REFUSAL_PLACEMENT, placement_error_code(error)),
    };
    let pages = |address: u64| (address >> 12) as u32;
    note(
        NOTE_PLACEMENT_HIDDEN_LIMIT,
        computed.ranges.hidden_limit as u32,
    );
    note(NOTE_PLACEMENT_RESERVED_BASE, pages(computed.reserved_base));
    note(NOTE_PLACEMENT_RESERVED_SIZE, computed.reserved_size as u32);
    note(
        NOTE_PLACEMENT_COMPTAG_STORE,
        computed.comptag_store.map_or(0, pages),
    );
    note(NOTE_PLACEMENT_MMU_READ_PAGE, pages(computed.mmu_read_page));
    note(
        NOTE_PLACEMENT_MMU_WRITE_PAGE,
        pages(computed.mmu_write_page),
    );
    note(NOTE_PLACEMENT_FLUSH_PAGE, pages(computed.flush_page));
    note(NOTE_PLACEMENT_TEST_PAGE, pages(computed.test_page));
    note(
        NOTE_PLACEMENT_WPR_SIZED,
        computed.later_wpr_sized_request.map_or(0xffff_ffff, pages),
    );
    note(NOTE_PLACEMENT_INTERNAL_BASE, pages(computed.internal_base));
    Ok(computed)
}

fn bar2_error_code(error: bar2_setup::Error) -> u32 {
    match error {
        bar2_setup::Error::Unsupported => 1,
        bar2_setup::Error::Layout => 2,
        bar2_setup::Error::Address => 3,
        bar2_setup::Error::Window(_) => 4,
        bar2_setup::Error::Verify(_) => 5,
        bar2_setup::Error::Register(status) => 0x1000_0000 | status.0,
        bar2_setup::Error::Timeout(wait) => 0x2000_0000 | wait.line(),
        bar2_setup::Error::Wait(wait, _) => 0x3000_0000 | wait.line(),
        bar2_setup::Error::Cache(status) => 0x5000_0000 | status.0,
    }
}

/// Levels 5 to 9 when they run with BAR2 bound, and their results.
struct Upper<'a> {
    firmware: Option<&'a Result<LoadedPack, crate::firmware_pack::Error>>,
    /// The level asked for: 7, 8 or 9.
    level: u32,
    /// Whether `upper_levels` was reached.
    ran: bool,
    nvdec: Option<Result<(), i32>>,
    fifo: Option<Result<(), i32>>,
    graphics: Option<Result<(), i32>>,
    acr: Option<Result<(), i32>>,
    pmu: Option<Result<(), i32>>,
}

/// Levels 5 and 6 inside the BAR2 step, with level 7, level 8 or level 9.
///
/// Level 7 runs Graphics InitLocked, StateLoad and StateUnload
/// (`gr_bringup`) between the host load and the host unload of level 6, on
/// the heap as level 6 has it alone. No ACR routine is called at level 7.
///
/// Level 8 is the ACR level and does not run the Graphics level: the
/// requests the original makes before the runlist buffers come first on the
/// heap model (`acr_bringup::place_first`); when they cannot be made, level 6
/// runs on the heap as it does alone and level 8 refuses.
///
/// Level 9 places the same requests and then runs the ACR level between the
/// host load and the host unload of level 6, with `pmu_bringup` inside it
/// between the ACR load and the ACR unload: the host stays loaded and the
/// regions stay set while Graphics is loaded and the firmware processors are
/// started, as in the original.
#[inline(never)]
fn upper_levels(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    plan: &bar2_setup::Plan,
    computed: &placement::Placement,
    upper: &mut Upper<'_>,
) {
    let pci = guard.pci_token();
    upper.ran = true;
    let acr = upper.level >= 8;
    let top_not_run = |pci| {
        if acr {
            acr_bringup::not_run(pci);
            if upper.level >= 9 {
                pmu_bringup::not_run(pci);
            }
        } else {
            gr_bringup::not_run(pci);
        }
    };
    let Some(firmware) = upper.firmware else {
        top_not_run(pci);
        return;
    };
    let nvdec = nvdec_bringup::run(lease, guard, firmware);
    upper.nvdec = Some(nvdec);
    if nvdec != Ok(()) {
        unsafe { nv_rs_bringup_note(pci, fifo_bringup::NOTE_STAGE, fifo_bringup::STAGE_NOT_RUN) };
        top_not_run(pci);
        return;
    }
    let mut heap = computed.heap_after_test().ok();
    if !acr {
        let mut graphics = gr_bringup::Level::new(lease, firmware, computed);
        let fifo = fifo_bringup::run(lease, guard, heap, Some(&mut graphics));
        upper.fifo = Some(fifo.map(|_| ()));
        // The host load did not complete, so the level was not called.
        upper.graphics = Some(graphics.result.unwrap_or_else(|| {
            gr_bringup::not_run(pci);
            Err(-95)
        }));
        return;
    }
    let mut placed = None;
    if let Some((after, first)) = heap
        .as_ref()
        .and_then(|model| acr_bringup::place_first(pci, model))
    {
        heap = Some(after);
        placed = Some(first);
    }
    if upper.level >= 9 {
        let mut level = pmu_bringup::Level {
            lease,
            firmware,
            plan,
            computed,
            placed,
            acr: None,
            result: None,
            skip_reset: None,
            falcons_started: false,
        };
        let fifo = fifo_bringup::run(lease, guard, heap, Some(&mut level));
        upper.fifo = Some(fifo.map(|_| ()));
        level.post_unload(guard);
        // Without a completed host load neither level was called.
        upper.acr = Some(level.acr.unwrap_or_else(|| {
            acr_bringup::not_run(pci);
            Err(-95)
        }));
        upper.pmu = Some(level.result.unwrap_or_else(|| {
            pmu_bringup::not_run(pci);
            Err(-95)
        }));
        return;
    }
    let fifo = fifo_bringup::run(lease, guard, heap, None);
    upper.fifo = Some(fifo.map(|_| ()));
    match fifo {
        Ok(after) => {
            upper.acr = Some(acr_bringup::run(
                lease,
                guard,
                firmware,
                plan,
                computed.comptag_store,
                after,
                placed,
                None,
            ));
        }
        Err(_) => acr_bringup::not_run(pci),
    }
}

/// Bring-up level 4: the BAR2 part of the GV100 KernelBus InitLocked body
/// (_nv039592rm) on the placement computed from this board's registers
/// (`compute_placement`), a read of the first page-directory words through
/// the new BAR2 mapping and through PRAMIN, then the unbind tail and the
/// saved window. Framebuffer words it wrote stay written. On success it
/// returns the heap model after the test page was released, from which a
/// later level places its own requests.
///
/// With `upper`, levels 5 to 8 run while the space is bound, between the
/// read-back diagnostics and the unbind tail, as the original has BAR2 bound
/// from KernelBus InitLocked on. The register accesses of each level are the
/// same either way.
///
/// With `bar1` (module parameter `bringup_bar1`), the BAR1 option
/// (`bar1_bringup::run`) follows while the space is still bound, and its
/// result is stored there. Without it no BAR1 access is made and the
/// function is as it was for levels 4 to 9.
#[inline(never)]
fn bar2_diag_verify(
    pci: *mut core::ffi::c_void,
    io: &mut Bar2Io<'_>,
    window: &mut pramin::Window,
    plan: &bar2_setup::Plan,
) {
    let note = |code, value| unsafe { nv_rs_bringup_note(pci, code, value) };
    let offset = plan.page_levels_va() as u32;
    for word in [offset, offset + 4] {
        match bar2_setup::Io::bar2_read32(io, word) {
            Ok(value) => note(NOTE_BAR2_SELF_MAP, value),
            Err(status) => note(NOTE_BAR2_SELF_MAP, 0x8000_0000 | status.0),
        }
    }
    let directory = plan.page_directory();
    let through_pramin =
        bar2_setup::Io::write32(io, PRAMIN_WINDOW_REGISTER, (directory >> 16) as u32).and_then(
            |()| {
                let low = bar2_setup::Io::read32(io, 0x70_0000 + (directory & 0xffff) as u32)?;
                let high = bar2_setup::Io::read32(io, 0x70_0004 + (directory & 0xffff) as u32)?;
                Ok((low, high))
            },
        );
    match through_pramin {
        Ok((low, high)) => {
            note(NOTE_BAR2_PRAMIN, low);
            note(NOTE_BAR2_PRAMIN, high);
        }
        Err(status) => note(NOTE_BAR2_PRAMIN, 0x8000_0000 | status.0),
    }
    *window = pramin::Window::new();
    let verified = bar2_setup::set_default_window(io, window, plan)
        .and_then(|()| bar2_setup::verify(io, window, plan));
    note(
        NOTE_BAR2_VERIFY,
        match verified {
            Ok(()) => 0,
            Err(error) => bar2_error_code(error),
        },
    );
}

#[inline(never)]
fn bar2_setup_run(
    pci: *mut core::ffi::c_void,
    io: &mut Bar2Io<'_>,
    window: &mut pramin::Window,
    plan: &bar2_setup::Plan,
) -> Result<(), bar2_setup::Error> {
    let note = |code, value| unsafe { nv_rs_bringup_note(pci, code, value) };
    let mut outcome = bar2_setup::set_default_window(io, window, plan);
    note(NOTE_BAR2_STAGE, 0x0001_0000 | u32::from(outcome.is_err()));
    if outcome.is_ok() {
        outcome = bar2_setup::setup_gpu_va_space(io, window, plan);
        note(NOTE_BAR2_STAGE, 0x0002_0000 | u32::from(outcome.is_err()));
    }
    if outcome.is_ok() {
        outcome = bar2_setup::commit(io, window, plan);
        note(NOTE_BAR2_STAGE, 0x0003_0000 | u32::from(outcome.is_err()));
    }
    outcome
}

#[inline(never)]
fn bar2_bringup(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    upper: Option<&mut Upper<'_>>,
    bar1: Option<&mut Option<Result<(), i32>>>,
) -> Result<Option<placement::InternalHeap<4>>, i32> {
    let pci = guard.pci_token();
    let note = |code, value| unsafe { nv_rs_bringup_note(pci, code, value) };
    let default_us = unsafe {
        device_software::with(lease, guard, |mut view| {
            view.with_timeout_data(|data| data.default_us)
        })
    }
    .map_err(|error| error.kernel)?
    .map_err(|_| -95)?;
    let computed = compute_placement(guard)?;
    let saved_window = guard.read(PRAMIN_WINDOW_REGISTER)?;
    let inputs = bar2_setup::Inputs {
        visible_limit: computed.ranges.visible_limit,
        hidden_base: computed.ranges.hidden_base,
        hidden_limit: computed.ranges.hidden_limit,
        rm_aperture_limit: placement::DEFAULT_RM_APERTURE_LIMIT,
        reserved_base: computed.reserved_base,
        // _nv039600rm: MemoryManager+830 megabytes less 1 MiB.
        default_window: (computed.megabytes << 20) - 0x10_0000,
        flush_page: computed.flush_page,
        verify_page: computed.test_page,
    };
    let plan = match bar2_setup::Plan::new(inputs) {
        Ok(plan) => plan,
        Err(error) => {
            note(NOTE_BAR2_STAGE, 0xffff_0002);
            note(NOTE_BAR2_STAGE, bar2_error_code(error));
            return Err(-95);
        }
    };
    let mapped = unsafe { nv_rs_pci_bar2_map(pci, plan.bar2_mapping_bytes()) };
    if mapped != 0 {
        note(NOTE_BAR2_STAGE, 0xffff_0003);
        return Err(mapped);
    }
    let mut window = pramin::Window::new();
    let mut io = Bar2Io {
        registers: guard,
        default_us,
        deadline_ns: 0,
    };
    let outcome = bar2_setup_run(pci, &mut io, &mut window, &plan);
    if let Err(error) = outcome {
        note(NOTE_BAR2_STAGE, bar2_error_code(error));
    }
    if let Ok(block) = bar2_setup::Io::read32(&mut io, 0x1714) {
        note(NOTE_BAR2_BLOCK, block);
    }
    if outcome.is_ok() {
        bar2_diag_verify(pci, &mut io, &mut window, &plan);
    }
    if let (Some(upper), Ok(())) = (upper, &outcome) {
        upper_levels(lease, guard, &plan, &computed, upper);
    }
    if let Some(bar1) = bar1 {
        *bar1 = Some(match outcome {
            Ok(()) => bar1_bringup::run(guard, &plan, &computed, default_us),
            Err(_) => {
                bar1_bringup::not_run(pci);
                Err(-95)
            }
        });
    }
    let mut io = Bar2Io {
        registers: guard,
        default_us,
        deadline_ns: 0,
    };
    let torn_down = bar2_setup::teardown(&mut io, &mut window, &plan);
    note(
        NOTE_BAR2_TEARDOWN,
        match torn_down {
            Ok(()) => 0,
            Err(error) => bar2_error_code(error),
        },
    );
    unsafe { nv_rs_pci_bar2_unmap(pci) };
    guard.write(PRAMIN_WINDOW_REGISTER, saved_window)?;
    match (outcome, torn_down) {
        (Ok(()), Ok(())) => Ok(computed.heap_after_test().ok()),
        _ => Err(-5),
    }
}

/// Unified owner of the GPU lock interval and hardware bring-up stages for
/// the unicast first-open stage wrappers (`stage::pre_init` / `_nv031503rm`,
/// `stage::init` / `_nv031501rm`, `stage::load` / `_nv031502rm`) and teardown.
///
/// The original takes every GPU lock for the INIT module. This owner takes
/// the selected GPU's operation mutex while the caller holds the RM API lock.
///
/// `level == 0` keeps the default no-write gate: `stage::pre_init` runs the
/// retained GPU image sanity check and stops at `state_pre_init` with
/// `NvStatus::NOT_SUPPORTED` (`-EOPNOTSUPP`), performing zero register writes.
///
/// `level >= 1` (selected by `bringup=1..=9` or `runtime_engines=1` which sets
/// `level = 9`) executes the real GV100 hardware bring-up stages through the
/// faithful unicast stage pipeline:
/// - `stage::pre_init` (`_nv031503rm`): sanity gate, cold-POST VBIOS PMU
///   Devinit (`_nv031121rm` / `_nv000283rm`) if `0x2240c` bit 1 is clear,
///   PMC/BUS register save, and pre-stage engine reset (`_nv043609rm`,
///   level >= 3).
/// - `stage::init` (`_nv031501rm`): `OBJMC` engine enable (`mc_load::load`)
///   and `OBJTMR` `StateInitLocked` (`timer_init_locked`, level >= 2).
/// - `stage::load` (`_nv031502rm`): `KernelBus` BAR2 setup (`bar2_bringup`,
///   level >= 4), Levels 5–9 (`nvdec_bringup`, `fifo_bringup`, `gr_bringup` +
///   golden GR context, `acr_bringup`, `pmu_bringup` + SEC2/FECS/GPCCS),
///   `bar1_bringup` (when `bringup_bar1=1` or persistent `run_runtime_hold`
///   when `runtime_engines=1`), reverse-order engine unload, and the faithful
///   `stage::load` tail (`gpu_e01`, `nv038618`, `gpu_4de7_and_52f9`,
///   `link_encryption`, `attach_mask`, `set_system_encryption`,
///   `record_init_status`).
/// - `teardown()`: optional post-bring-up inventory pass, unconditional
///   `PMC_ENABLE` / `BUS_INTR_EN_0` restore, and ACR WPR region check.
struct StageOwner<'a> {
    lease: &'a GpuLease,
    guard: Option<LockedGpuRegisters>,
    firmware: Option<Result<LoadedPack, firmware_pack::Error>>,
    level: u32,
    runtime: bool,
    inventory: bool,
    bar1_option: bool,
    pci_token: *mut core::ffi::c_void,
    probed_gpu: stage::ProbedGpu,
    gpu_52fc: bool,
    gpu_6d29: bool,
    gpu_e01: bool,
    gpu_4de7_and_52f9: bool,
    system_encryption: bool,
    saved_regs: Option<(u32, u32)>,
    mc_reset_status: Option<Result<NvStatus, NvStatus>>,
    mc_load_status: Option<Result<NvStatus, NvStatus>>,
    timer_status: Option<Result<NvStatus, i32>>,
    bar2_result: Option<Result<Option<placement::InternalHeap<4>>, i32>>,
    nvdec_result: Option<Result<(), i32>>,
    fifo_result: Option<Result<(), i32>>,
    graphics_result: Option<Result<(), i32>>,
    acr_result: Option<Result<(), i32>>,
    pmu_result: Option<Result<(), i32>>,
    bar1_result: Option<Result<(), i32>>,
    upper_ran: bool,
    stage_errno: Option<i32>,
}

impl<'a> StageOwner<'a> {
    fn new(
        lease: &'a GpuLease,
        firmware: Option<Result<LoadedPack, firmware_pack::Error>>,
        level: u32,
        runtime: bool,
        inventory: bool,
        bar1_option: bool,
    ) -> Self {
        Self {
            lease,
            guard: None,
            firmware,
            level,
            runtime,
            inventory,
            bar1_option,
            pci_token: core::ptr::null_mut(),
            probed_gpu: stage::ProbedGpu {
                gpu_id: 0,
                init_attempted: false,
                init_status: NvStatus::OK,
            },
            gpu_52fc: false,
            gpu_6d29: false,
            gpu_e01: false,
            gpu_4de7_and_52f9: false,
            system_encryption: false,
            saved_regs: None,
            mc_reset_status: None,
            mc_load_status: None,
            timer_status: None,
            bar2_result: None,
            nvdec_result: None,
            fifo_result: None,
            graphics_result: None,
            acr_result: None,
            pmu_result: None,
            bar1_result: None,
            upper_ran: false,
            stage_errno: None,
        }
    }

    fn note_status(pci: *mut core::ffi::c_void, code: u32, status: Result<NvStatus, NvStatus>) {
        let value = match status {
            Ok(status) => status.0,
            Err(status) => 0x8000_0000 | status.0,
        };
        unsafe { nv_rs_bringup_note(pci, code, value) };
    }

    #[inline(never)]
    fn run_pre_init(&mut self) -> Result<ExecutedStatus, NvStatus> {
        let guard = self.guard.as_mut().ok_or(NvStatus::INVALID_LOCK_STATE)?;
        self.pci_token = guard.pci_token();
        // Original _nv000790rm pre-stage order:
        // 1. PTIMER InitLocked (line 649) so PTIMER ticks for Devinit delays.
        // 2. Cold-POST via VBIOS PMU Devinit (_nv000283rm, line 741) if 0x2240c bit 1 is clear.
        // 3. Engine reset (_nv043609rm, step 15 A.4).
        #[cfg(not(nv_rs_edu_guest))]
        {
            if guard
                .read(nv_rs_core::gpu::vbios_devinit::REG_DEVINIT_COMPLETED)
                .unwrap_or(0)
                & nv_rs_core::gpu::vbios_devinit::DEVINIT_COMPLETED_BIT
                == 0
            {
                let _ = timer_init_locked(self.lease, guard);
                crate::devinit_bringup::cold_post_if_needed(guard, self.firmware.as_ref());
            }
        }
        let image_fields = unsafe {
            device_software::with(self.lease, guard, |view| {
                view.parent.with_image(|image| {
                    let word = |at: usize| {
                        u32::from_le_bytes([image[at], image[at + 1], image[at + 2], image[at + 3]])
                    };
                    (
                        image[0x52fc] != 0,
                        image[0x6d29] != 0,
                        image[0xe01] != 0,
                        image[0x4de7] != 0 && image[0x52f9] != 0,
                        word(0xca4),
                        word(0x69e4),
                        word(0xdec),
                    )
                })
            })
        };
        let (gpu_52fc, gpu_6d29, gpu_e01, gpu_4de7_and_52f9, gpu_id, gpu_69e4, gpu_dec) =
            match image_fields {
                Ok(Ok(fields)) => fields,
                Ok(Err(errno)) => {
                    self.stage_errno = Some(errno);
                    return Err(NvStatus(0x40));
                }
                Err(error) => {
                    self.stage_errno = Some(error.kernel);
                    return Err(NvStatus(0x40));
                }
            };
        self.gpu_52fc = gpu_52fc;
        self.gpu_6d29 = gpu_6d29;
        self.gpu_e01 = gpu_e01;
        self.gpu_4de7_and_52f9 = gpu_4de7_and_52f9;
        self.probed_gpu.gpu_id = gpu_id;
        let saved = match guard.read(mc_load::PMC_ENABLE) {
            Ok(v) => v,
            Err(errno) => {
                self.stage_errno = Some(errno);
                return Err(NvStatus(0x40));
            }
        };
        let saved_bus_mask = match guard.read(bus_stage::BUS_INTR_EN_0) {
            Ok(v) => v,
            Err(errno) => {
                self.stage_errno = Some(errno);
                return Err(NvStatus(0x40));
            }
        };
        self.saved_regs = Some((saved, saved_bus_mask));
        if self.level >= 3
            && unsafe { nv_rs_runtime_engines() && nv_rs_nvlink_enabled() }
            && nv_rs_core::gpu::nvlink_gv100::prebond_gv100_ce_pce2lce(guard)
        {
            // CEs were left disabled with another PCE2LCE map (warm handoff from stock, #134).
            unsafe { nv_rs_bringup_note(self.pci_token, NOTE_CE_PREBOND, 1) };
        }
        if self.level >= 3 {
            let mut state = mc_reset::State {
                gpu_96c: 0,
                gpu_de8: 0,
                mc_1c0: 0,
                kernel_bif_2358: 0,
                intr_16d0: 0,
            };
            let reset = mc_reset::reset_engines(
                &mut McReset(guard),
                mc_reset::Inputs {
                    gpu_1f70_190a: None,
                    gpu_52fc,
                    gpu_6d29,
                    gpu_2328_7f9: None,
                    gpu_69e4,
                    gpu_dec,
                },
                &mut state,
                mc_reset::EngineList::all(),
                0,
            );
            Self::note_status(self.pci_token, NOTE_MC_RESET, reset);
            unsafe { nv_rs_bringup_note(self.pci_token, NOTE_MC_RESET_ENABLE, state.gpu_de8) };
            self.mc_reset_status = Some(reset);
        }
        Ok(ExecutedStatus::completed(NvStatus::OK))
    }

    #[inline(never)]
    fn run_init(&mut self) -> Result<ExecutedStatus, NvStatus> {
        let guard = self.guard.as_mut().ok_or(NvStatus::INVALID_LOCK_STATE)?;
        let outcome = match self.mc_reset_status {
            None | Some(Ok(NvStatus::OK)) => mc_load::load(
                &mut McRegisters(guard),
                mc_load::Inputs {
                    gpu_1f70_190a: None,
                    gpu_52fc: self.gpu_52fc,
                    gpu_6d29: self.gpu_6d29,
                },
            ),
            Some(Ok(status)) | Some(Err(status)) => Err(status),
        };
        Self::note_status(self.pci_token, NOTE_MC_LOAD, outcome);
        self.mc_load_status = Some(outcome);
        if self.level >= 2 && outcome == Ok(NvStatus::OK) {
            let timer = timer_init_locked(self.lease, guard);
            Self::note_status(
                self.pci_token,
                NOTE_TIMER_INIT,
                timer.map_err(|_| NvStatus::NOT_SUPPORTED),
            );
            self.timer_status = Some(timer);
        }
        Ok(ExecutedStatus::completed(NvStatus::OK))
    }

    #[inline(never)]
    fn run_load(&mut self) -> Result<ExecutedStatus, NvStatus> {
        let guard = self.guard.as_mut().ok_or(NvStatus::INVALID_LOCK_STATE)?;
        let pci = self.pci_token;
        let outcome = self.mc_load_status.unwrap_or(Err(NvStatus::NOT_SUPPORTED));
        // Levels 7 to 9 keep BAR2 bound until their own end, so levels 5 and
        // up run inside the BAR2 step (`upper_levels`); otherwise they follow it.
        crate::rmapi_engine::RS_LEVEL.store(u64::from(self.level), core::sync::atomic::Ordering::Relaxed);
        let mut upper = Upper {
            firmware: self.firmware.as_ref(),
            level: self.level,
            ran: false,
            nvdec: None,
            fifo: None,
            graphics: None,
            acr: None,
            pmu: None,
        };
        let mut bar1: Option<Result<(), i32>> = None;
        let bar2 = if self.level >= 4 && outcome == Ok(NvStatus::OK) {
            Some(bar2_bringup(
                self.lease,
                guard,
                if self.level >= 7 {
                    Some(&mut upper)
                } else {
                    None
                },
                if self.bar1_option {
                    Some(&mut bar1)
                } else {
                    None
                },
            ))
        } else {
            if self.bar1_option {
                // The option needs the bound BAR2 space of level 4.
                bar1_bringup::not_run(pci);
                bar1 = Some(Err(-95));
            }
            None
        };
        let ran = upper.ran;
        let (upper_nvdec, upper_fifo, graphics, acr, pmu) = (
            upper.nvdec,
            upper.fifo,
            upper.graphics,
            upper.acr,
            upper.pmu,
        );
        let nvdec = match &self.firmware {
            _ if ran => upper_nvdec,
            Some(firmware) if outcome == Ok(NvStatus::OK) => {
                Some(nvdec_bringup::run(self.lease, guard, firmware))
            }
            _ => None,
        };
        // After level 5 completed, on the heap model level 4 computed.
        let fifo = match (&bar2, &nvdec) {
            _ if ran => upper_fifo,
            (Some(Ok(heap)), Some(Ok(()))) if self.level >= 6 => {
                Some(fifo_bringup::run(self.lease, guard, *heap, None).map(|_| ()))
            }
            _ => {
                if self.level >= 6 {
                    unsafe {
                        nv_rs_bringup_note(
                            pci,
                            fifo_bringup::NOTE_STAGE,
                            fifo_bringup::STAGE_NOT_RUN,
                        )
                    };
                }
                None
            }
        };
        if self.level >= 8 && !ran {
            acr_bringup::not_run(pci);
            if self.level >= 9 {
                pmu_bringup::not_run(pci);
            }
        } else if self.level == 7 && !ran {
            gr_bringup::not_run(pci);
        }
        self.upper_ran = ran;
        self.bar2_result = bar2;
        self.nvdec_result = nvdec;
        self.fifo_result = fifo;
        self.graphics_result = graphics;
        self.acr_result = acr;
        self.pmu_result = pmu;
        self.bar1_result = bar1;
        Ok(ExecutedStatus::completed(NvStatus::OK))
    }

    #[inline(never)]
    fn teardown(&mut self) -> Result<(), i32> {
        let Some((saved, saved_bus_mask)) = self.saved_regs.take() else {
            return Ok(());
        };
        // (Review finding F6.) The inventory is logged with the level's state,
        // as before, but its failure no longer skips the restores: both writes
        // are attempted whatever the inventory, the lock or the other write
        // returned, and the first error is reported afterwards.
        let inventory_result = if self.inventory {
            log_inventory(self.lease)
        } else {
            Ok(())
        };
        let mut regions_clear = true;
        let restored = match unsafe { self.lease.lock_register_io() }
            .or_else(|_| unsafe { self.lease.lock_register_io() })
        {
            Ok(mut guard) => {
                let pmc = guard.write(mc_load::PMC_ENABLE, saved);
                unsafe { nv_rs_os_busy_us(2) };
                let bus = if self.mc_reset_status.is_some() {
                    guard.write(bus_stage::BUS_INTR_EN_0, saved_bus_mask)
                } else {
                    Ok(())
                };
                let restored = nv_rs_core::gpu::level_guard::first_error([pmc, bus]);
                // Levels 8 and 9: the protected regions once more, as the last
                // register access of the run.
                if self.level >= 8 && self.upper_ran {
                    regions_clear = acr_bringup::regions_clear_at_end(&mut guard);
                }
                restored
            }
            Err(error) => Err(error),
        };
        if restored.is_err() && !self.pci_token.is_null() {
            unsafe { nv_rs_bringup_note(self.pci_token, NOTE_RESTORE_FAILED, saved) };
        }
        inventory_result?;
        restored?;
        if !regions_clear {
            return Err(-5);
        }
        Ok(())
    }

    #[inline(never)]
    fn finish_result(
        &mut self,
        pre_init_outcome: Result<NvStatus, NvStatus>,
        init_outcome: Option<Result<NvStatus, NvStatus>>,
        load_outcome: Option<Result<NvStatus, NvStatus>>,
    ) -> Result<(), i32> {
        let teardown_result = self.teardown();
        teardown_result?;
        if let Some(errno) = self.stage_errno {
            return Err(errno);
        }
        if let Some(outcome) = self.mc_load_status {
            match outcome {
                Ok(NvStatus::OK) => {}
                Ok(status) | Err(status) => return Err(status_errno(status)),
            }
        }
        match self.timer_status {
            None | Some(Ok(NvStatus::OK)) => {}
            Some(Ok(status)) => return Err(status_errno(status)),
            Some(Err(error)) => return Err(error),
        }
        self.bar2_result
            .map_or(Ok(()), |result| result.map(|_| ()))?;
        self.nvdec_result.unwrap_or(Ok(()))?;
        self.fifo_result.unwrap_or(Ok(()))?;
        self.graphics_result.unwrap_or(Ok(()))?;
        self.acr_result.unwrap_or(Ok(()))?;
        self.pmu_result.unwrap_or(Ok(()))?;
        self.bar1_result.unwrap_or(Ok(()))?;
        let pre_status = pre_init_outcome.map_err(status_errno)?;
        if pre_status != NvStatus::OK {
            return Err(status_errno(pre_status));
        }
        if let Some(outcome) = init_outcome {
            let status = outcome.map_err(status_errno)?;
            if status != NvStatus::OK {
                return Err(status_errno(status));
            }
        }
        if let Some(outcome) = load_outcome {
            let status = outcome.map_err(status_errno)?;
            if status != NvStatus::OK {
                return Err(status_errno(status));
            }
        }
        if self.runtime {
            Ok(())
        } else {
            Err(-95)
        }
    }
}

impl stage::Services for StageOwner<'_> {
    fn acquire_gpu_locks(&mut self) -> Result<ExecutedStatus, NvStatus> {
        if self.guard.is_some() {
            return Err(NvStatus::INVALID_LOCK_STATE);
        }
        // First open runs on one sleepable task, which also drops the guard.
        let guard = unsafe { self.lease.lock_register_io() };
        self.guard = Some(guard.map_err(|_| NvStatus(0x40))?);
        Ok(ExecutedStatus::completed(NvStatus::OK))
    }
    fn release_gpu_locks(&mut self) {
        self.guard = None;
    }
    fn sanity(&mut self) -> Result<Sanity, NvStatus> {
        let guard = self.guard.as_mut().ok_or(NvStatus::INVALID_LOCK_STATE)?;
        unsafe {
            device_software::with(self.lease, guard, |view| {
                view.parent.with_image(|image| Sanity {
                    gpu_908: u32::from_le_bytes([
                        image[0x908],
                        image[0x909],
                        image[0x90a],
                        image[0x90b],
                    ]),
                    connected_915: image[0x915] != 0,
                    gpu_917: image[0x917] != 0,
                    gpu_918: u16::from_le_bytes([image[0x918], image[0x919]]),
                    gpu_91d: image[0x91d] != 0,
                })
            })
        }
        .map_err(|_| NvStatus(0x40))?
        .map_err(|_| NvStatus(0x40))
    }
    fn state_pre_init(&mut self) -> Result<ExecutedStatus, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        self.run_pre_init()
    }
    fn state_init(&mut self) -> Result<ExecutedStatus, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        self.run_init()
    }
    fn state_load(&mut self, _flags: u32) -> Result<ExecutedStatus, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        self.run_load()
    }
    fn record_init_status(&mut self, status: NvStatus) -> Result<(), NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let mut table = [self.probed_gpu];
        let _ = stage::set_init_status(&mut table, self.probed_gpu.gpu_id, status);
        self.probed_gpu = table[0];
        Ok(())
    }
    fn gpu_e01(&mut self) -> Result<bool, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Ok(self.gpu_e01)
    }
    fn nv038618(&mut self) -> Result<bool, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Ok(false)
    }
    fn nv033863(&mut self) -> Result<Option<Nv033863Record>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv026825(&mut self, _: Nv033863Record) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn gpu_4de7_and_52f9(&mut self) -> Result<bool, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Ok(self.gpu_4de7_and_52f9)
    }
    fn instance_3b124(&mut self) -> Result<Option<bool>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn nv060518(&mut self) -> Result<ExecutedStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
    fn link_encryption(&mut self) -> Result<bool, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Ok(false)
    }
    fn attach_mask(&mut self) -> Result<u32, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Ok(1)
    }
    fn system_encryption(&mut self) -> Result<bool, NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Ok(self.system_encryption)
    }
    fn set_system_encryption(&mut self, enabled: bool) -> Result<(), NvStatus> {
        if self.level == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        self.system_encryption = enabled;
        Ok(())
    }
    fn diagnostic(&mut self, _: stage::Diagnostic) {}
}

#[inline(never)]
pub(crate) fn effective_force_pcie_gen(pci: *mut core::ffi::c_void) -> u32 {
    let global = unsafe { nv_rs_force_pcie_gen() };
    let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
    if unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut dev, &mut func) } {
        let mut buf = [core::mem::MaybeUninit::<u8>::uninit(); 256];
        let n = unsafe { nv_rs_force_pcie_gen_map_copy(buf.as_mut_ptr().cast::<u8>(), 256) }
            .min(256);
        if n > 0 {
            let slice = unsafe { core::slice::from_raw_parts(buf.as_ptr().cast::<u8>(), n) };
            return nv_rs_core::gpu::pcie_bif::effective_pcie_gen_for_bdf(
                global, slice, domain, bus, dev, func,
            );
        }
    }
    global
}

/// Applies the opt-in `force_pcie_gen` / `force_pcie_gen_map` override (#168), clamping to both
/// the GPU's `device_max` and the upstream root port / bridge `PCI_EXP_LNKCAP` max speed.
/// Returns `Some((before, target, after))` if a link speed transition was attempted and succeeded.
#[inline(never)]
pub(crate) fn apply_opt_in_pcie_gen_override<R: nv_rs_core::gpu::registers::RegisterIo>(
    pci: *mut core::ffi::c_void,
    io: &mut R,
    device_max: nv_rs_core::gpu::pcie_bif::PcieSpeed,
    delay_us: impl FnMut(u32),
) -> Option<(
    nv_rs_core::gpu::pcie_bif::PcieSpeed,
    nv_rs_core::gpu::pcie_bif::PcieSpeed,
    nv_rs_core::gpu::pcie_bif::PcieSpeed,
)> {
    let req_gen = effective_force_pcie_gen(pci);
    let upstream_raw = unsafe { nv_rs_pci_upstream_max_gen(pci) };
    nv_rs_core::gpu::pcie_bif::apply_pcie_gen_override_with_upstream(
        req_gen,
        device_max,
        upstream_raw,
        || unsafe { nv_rs_pci_upstream_get_target_gen(pci) },
        |target_gen| unsafe { nv_rs_pci_upstream_set_target_gen(pci, target_gen) },
        io,
        delay_us,
    )
}

#[inline(never)]
fn run_first_open_stages(
    lease: &GpuLease,
    inventory: bool,
    runtime: bool,
    level: u32,
) -> Result<(), i32> {
    if inventory {
        log_inventory(lease)?;
    }
    // Opt-in PCIe link-speed override for Volta / CMP 100-210 & legacy hosts (#168).
    #[cfg(not(nv_rs_edu_guest))]
    if level >= 1 {
        let pci = lease.pci_token();
        if effective_force_pcie_gen(pci) >= 2 {
            let mut guard = unsafe { lease.lock_register_io() }?;
            let _ = apply_opt_in_pcie_gen_override(
                pci,
                &mut guard,
                nv_rs_core::gpu::pcie_bif::PcieSpeed::Gen3,
                |us| unsafe { nv_rs_os_busy_us(us) },
            );
        }
    }
    // Level 5+ needs the firmware container. Request it while the register lock
    // is not held (`request_firmware` may sleep).
    let firmware = if level >= 5 {
        let pci = unsafe { lease.lock_register_io() }?.pci_token();
        Some(unsafe { LoadedPack::request_gv100(pci) })
    } else {
        None
    };
    let bar1_option = unsafe { nv_rs_bringup_bar1() };
    let mut stages = StageOwner::new(lease, firmware, level, runtime, inventory, bar1_option);
    let pre_init_outcome = stage::pre_init(&mut stages);
    let mut init_outcome = None;
    let mut load_outcome = None;
    if level >= 1 && pre_init_outcome == Ok(NvStatus::OK) {
        let init = stage::init(&mut stages);
        init_outcome = Some(init);
        if init == Ok(NvStatus::OK) {
            load_outcome = Some(stage::load(&mut stages, 0));
        }
    }
    stages.finish_result(pre_init_outcome, init_outcome, load_outcome)
}

/// Note codes for Maxwell (`GM107`–`GM206`) & Pascal (`GP100`–`GP108`) pre-GSP bring-up.
const NOTE_LEGACY_CHIP: u32 = 0x4c47_0001;
const NOTE_LEGACY_STAGE: u32 = 0x4c47_0002;
const NOTE_LEGACY_ACR: u32 = 0x4c47_0003;
const NOTE_LEGACY_FECS_SZ: u32 = 0x4c47_0004;
const NOTE_LEGACY_FW: u32 = 0x4c47_0005;
const NOTE_LEGACY_ACR_MB0: u32 = 0x4c47_0006;
const NOTE_LEGACY_HBM_RESTORE_FAIL: u32 = 0x4c47_0007;
const NOTE_LEGACY_HBM_LOCK_FAIL: u32 = 0x4c47_0008;
/// GP100 GR non-secure boot phases (`boot_gp100_gr_nonsecure`): 1 = netlist decoded,
/// 2 = PFIFO/CE up, 3 = GR programmed, 4 = FECS booted + golden size discovered;
/// 0x5e = engine halt failed on a boot error, 0x5f = PFIFO/CE reset restore failed.
const NOTE_LEGACY_GR_RELEASE: u32 = 0x4c47_000f;
const NOTE_LEGACY_GR_BOOT: u32 = 0x4c47_000e;

/// GP100 GR netlist image in `gp100.fw` (`_nv033633rm` DMEM/IMEM + non-secure context
/// source; 87,776 B decoded, regions 0..7 = FECS/GPCCS DMEM/IMEM + `sw_*` programs).
const GP100_NETLIST_DESCRIPTOR: u32 = 0x114_7e20;
const GP100_NETLIST_MAX_BYTES: usize = 0x1_8000;

const LEGACY_ACR_MAX_IMAGE: usize = 24_576;

struct LegacyAcrScratch {
    ws: nv_rs_core::gpu::firmware_unpack::Workspace,
    image: [u8; LEGACY_ACR_MAX_IMAGE],
    meta: [u8; 64],
}

/// Loads and runs the REA-verified Maxwell/Pascal ACR HS Falcon binary from the packed
/// `gm20x.fw` / `gp100.fw` / `gp10x.fw` container onto `falcon_base` (`0x10a000` PMU or
/// `0x087000` SEC2), returning `MAILBOX0` after Falcon halt.
#[inline(never)]
fn run_legacy_acr_hs_falcon(
    guard: &mut LockedGpuRegisters,
    pack: &nv_rs_core::gpu::firmware_pack::Pack<'_>,
    chip_id: nv_rs_core::gpu::legacy_hal::chip::ChipId,
    falcon_base: u32,
) -> Result<u32, i32> {
    use nv_rs_core::gpu::firmware_unpack::{self, Limits};

    unsafe extern "C" {
        fn nv_rs_clock_store_alloc(bytes: usize) -> *mut core::ffi::c_void;
    }

    let Some((acr_bundle, sig_bundle)) = chip_id.acr_firmware_bundles() else {
        return Ok(0);
    };

    let img_rec = pack.tagged(acr_bundle, 0x23).ok_or(-2)?;
    let hdr_rec = pack.tagged(acr_bundle, 0x18).ok_or(-2)?;
    let ptr = unsafe { nv_rs_clock_store_alloc(core::mem::size_of::<LegacyAcrScratch>()) };
    if ptr.is_null() {
        return Err(-12);
    }
    struct ScratchGuard(*mut core::ffi::c_void);
    impl Drop for ScratchGuard {
        fn drop(&mut self) {
            unsafe extern "C" {
                fn nv_rs_clock_store_free(pointer: *mut core::ffi::c_void) -> i32;
            }
            let _ = unsafe { nv_rs_clock_store_free(self.0) };
        }
    }
    let _free = ScratchGuard(ptr);
    let scratch = unsafe { &mut *ptr.cast::<LegacyAcrScratch>() };

    let limits = Limits {
        max_output: LEGACY_ACR_MAX_IMAGE,
        max_blocks: 1024,
        max_symbols: 1_000_000,
    };
    let img_len = firmware_unpack::unpack(
        img_rec.header,
        img_rec.stored,
        &mut scratch.image,
        &mut scratch.ws,
        limits,
    )
    .map_err(|_| -22)?
    .bytes();
    let hdr_len = firmware_unpack::unpack(
        hdr_rec.header,
        hdr_rec.stored,
        &mut scratch.meta,
        &mut scratch.ws,
        Limits {
            max_output: 64,
            max_blocks: 64,
            max_symbols: 4096,
        },
    )
    .map_err(|_| -22)?
    .bytes();
    if hdr_len < 36 {
        return Err(-22);
    }

    let rd32 = |buf: &[u8], off: usize| -> u32 {
        u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
    };
    let os_code_off = rd32(&scratch.meta, 0) as usize;
    let os_code_sz = rd32(&scratch.meta, 4) as usize;
    let os_data_off = rd32(&scratch.meta, 8) as usize;
    let os_data_sz = rd32(&scratch.meta, 12) as usize;
    let app_code_off = rd32(&scratch.meta, 20) as usize;
    let app_code_sz = rd32(&scratch.meta, 24) as usize;

    // Patch 16-byte HS signature (prod tag 0x3d when SCP debug-mode bit is clear, else dbg 0x39).
    if let Some(loc_rec) = pack.tagged(sig_bundle, 0x3b) {
        if loc_rec.stored.len() >= 4 {
            let patch_loc = rd32(loc_rec.stored, 0) as usize;
            let scp_ctl = guard.read(falcon_base + 0x1008).unwrap_or(0);
            let is_debug = (scp_ctl & (1 << 20)) != 0;
            let sig_rec = if is_debug {
                pack.tagged(sig_bundle, 0x39)
                    .or_else(|| pack.tagged(sig_bundle, 0x3d))
            } else {
                pack.tagged(sig_bundle, 0x3d)
                    .or_else(|| pack.tagged(sig_bundle, 0x39))
            };
            if let Some(sig) = sig_rec {
                if sig.stored.len() >= 16 && patch_loc + 16 <= img_len {
                    for i in 0..16 {
                        scratch.image[patch_loc + i] = sig.stored[i];
                    }
                }
            }
        }
    }

    // Wait for Falcon IMEM/DMEM scrubbing idle (`DMACTL` bits 2:1).
    for _ in 0..10_000 {
        let dma = guard.read(falcon_base + 0x10c)?;
        if (dma & 0x6) == 0 {
            break;
        }
        unsafe { nv_rs_os_busy_us(1) };
    }

    // Helper: upload a 4-byte aligned IMEM slice (with optional SEC bit for HS app code).
    let mut load_imem =
        |dst_off: usize, src_off: usize, len: usize, sec: bool| -> Result<(), i32> {
            if src_off + len > img_len {
                return Err(-22);
            }
            let sec_bit = if sec { 1u32 << 28 } else { 0 };
            guard.write(
                falcon_base + 0x180,
                (dst_off as u32 & 0xffff) | (1 << 24) | sec_bit,
            )?;
            let mut off = 0usize;
            while off < len {
                if (dst_off + off) % 256 == 0 {
                    guard.write(falcon_base + 0x188, ((dst_off + off) >> 8) as u32)?;
                }
                let w = rd32(&scratch.image, src_off + off);
                guard.write(falcon_base + 0x184, w)?;
                off += 4;
            }
            Ok(())
        };

    load_imem(os_code_off, os_code_off, os_code_sz, false)?;
    load_imem(app_code_off, app_code_off, app_code_sz, true)?;

    // Upload OS/app data into DMEM (`DMEMC` +0x1c0 auto-inc, `DMEMD` +0x1c4).
    if os_data_off + os_data_sz > img_len {
        return Err(-22);
    }
    guard.write(falcon_base + 0x1c0, 1 << 24)?;
    let mut off = 0usize;
    while off < os_data_sz {
        let w = rd32(&scratch.image, os_data_off + off);
        guard.write(falcon_base + 0x1c4, w)?;
        off += 4;
    }

    // Kick Falcon HS execution at BOOTVEC=0 and wait for CPUCTL.HALTED (bit 4).
    guard.write(falcon_base + 0x040, 0)?;
    guard.write(falcon_base + 0x104, 0)?;
    guard.write(falcon_base + 0x100, 0x2)?;
    for _ in 0..200_000 {
        let cpuctl = guard.read(falcon_base + 0x100)?;
        if (cpuctl & 0x10) != 0 {
            break;
        }
        unsafe { nv_rs_os_busy_us(1) };
    }
    guard.read(falcon_base + 0x040)
}

/// PCIe bus-loss / PRI error sentinel test (same rule as `gr_golden::is_pri_error`,
/// which is `pub(crate)` to the core crate).
#[inline]
fn legacy_pri_error(v: u32) -> bool {
    v == u32::MAX || (v & 0xfff0_0000) == 0xbad0_0000
}

struct Gp100NetlistScratch {
    ws: nv_rs_core::gpu::firmware_unpack::Workspace,
    decoded: [u8; GP100_NETLIST_MAX_BYTES],
}

/// Netlist decode scratch plus the probed GP100 floorsweep geometry. The scratch is
/// clock-store allocated (like [`LegacyAcrScratch`]) because the decoded image is
/// ~86 KB and the bring-up thread runs on a 16 KB kernel stack.
struct Gp100NetlistAlloc {
    ptr: *mut Gp100NetlistScratch,
    decoded_len: usize,
    gpc_tpc_counts: [u8; 32],
    gpc_count: u8,
    #[allow(dead_code)] // topology/golden-region plumbing lands with the context save/load path
    max_gpc_count: u8,
    tpc_count: u8,
    #[allow(dead_code)]
    max_tpc_per_gpc_count: u8,
}

impl Gp100NetlistAlloc {
    fn alloc() -> Option<Self> {
        unsafe extern "C" {
            fn nv_rs_clock_store_alloc(bytes: usize) -> *mut core::ffi::c_void;
        }
        let ptr = unsafe { nv_rs_clock_store_alloc(core::mem::size_of::<Gp100NetlistScratch>()) };
        if ptr.is_null() {
            return None;
        }
        Some(Self {
            ptr: ptr.cast::<Gp100NetlistScratch>(),
            decoded_len: 0,
            gpc_tpc_counts: [0; 32],
            gpc_count: 0,
            max_gpc_count: 0,
            tpc_count: 0,
            max_tpc_per_gpc_count: 0,
        })
    }
}

impl Drop for Gp100NetlistAlloc {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            unsafe extern "C" {
                fn nv_rs_clock_store_free(pointer: *mut core::ffi::c_void) -> i32;
            }
            let _ = unsafe { nv_rs_clock_store_free(self.ptr.cast()) };
            self.ptr = core::ptr::null_mut();
        }
    }
}

/// Non-secure DMEM + IMEM load with auto-increment & tag writes (`_nv027341rm` /
/// `_nv029616rm`): `base + 0x1c0/0x1c4` DMEM, `base + 0x180/0x184/0x188` IMEM with the
/// block tag re-written every 64 words; `imem_size_reg` reports the IMEM block count.
#[inline(never)]
fn load_legacy_falcon_dmem_imem(
    guard: &mut LockedGpuRegisters,
    base: u32,
    imem_size_reg: u32,
    dmem: &[u8],
    imem: &[u8],
) -> Result<(), i32> {
    let imem_cap = guard.read(imem_size_reg)?;
    if legacy_pri_error(imem_cap) {
        return Err(-5);
    }
    let imem_blocks = imem_cap & 0xff;
    let imem_limit_bytes = (imem_blocks as usize) << 8;
    if imem_limit_bytes == 0 || imem.len() > imem_limit_bytes {
        return Err(-22);
    }

    guard.write(base + 0x1c0, 0x0100_0000)?;
    let dmem_words = dmem.len() / 4;
    for idx in 0..dmem_words {
        let off = idx * 4;
        let w = u32::from_le_bytes([dmem[off], dmem[off + 1], dmem[off + 2], dmem[off + 3]]);
        guard.write(base + 0x1c4, w)?;
    }
    // probe9 `dmem()`: zero-pad DMEM to the `0x108` capacity field (`(cap & 0x3FE00) >> 1`
    // bytes / 4 = words), or 256 words past the image when the field reads smaller — the
    // Falcon's DMEM shadow otherwise keeps stale words past the image tail.
    let caps108 = guard.read(base + 0x108).unwrap_or(0);
    let dmem_limit_words = if legacy_pri_error(caps108) {
        dmem_words
    } else {
        ((((caps108 & 0x0003_FFE00) >> 1) / 4) as usize).max(dmem_words)
    };
    let pad_end = if dmem_limit_words > dmem_words {
        dmem_limit_words
    } else {
        dmem_words.saturating_add(256)
    };
    for _ in dmem_words..pad_end {
        guard.write(base + 0x1c4, 0)?;
    }

    // `_nv027341rm` counts code words with a shift (`len >> 2`): a partial trailing
    // word is dropped, then zero padding runs to `((code_bytes & !0xff) + 0x200)`
    // capped at the IMEM limit — the code-byte count, not the raw length, is the
    // rounding base.
    let code_words = imem.len() / 4;
    let code_bytes = code_words * 4;
    let padded_bytes = ((code_bytes & !0xff) + 0x200).min(imem_limit_bytes);
    let padded_words = padded_bytes / 4;

    guard.write(base + 0x180, 0x0100_0000)?;
    for idx in 0..padded_words {
        if (idx & 0x3f) == 0 {
            guard.write(base + 0x188, (idx >> 6) as u32)?;
        }
        let w = if idx < code_words {
            let off = idx * 4;
            u32::from_le_bytes([imem[off], imem[off + 1], imem[off + 2], imem[off + 3]])
        } else {
            0
        };
        guard.write(base + 0x184, w)?;
    }
    Ok(())
}

/// Wait until `cpu_ctl` reports the Falcon running (`CPUCTL` bit 5), up to ~3 s.
/// GP100's FECS/GPCCS post a spontaneous MB0 boot message (`0x0014_0900`) instead of
/// the GM107 `MB0 == 1` handshake, and GPCCS transiently reads as clock-gated
/// (`0xbadf_1200`) mid-boot, so read errors and PRI sentinels are tolerated while
/// polling — only bit 5 counts (probe9, P100).
#[inline(never)]
fn wait_legacy_falcon_running(guard: &mut LockedGpuRegisters, cpu_ctl: u32) -> bool {
    for _ in 0..600_000 {
        if let Ok(v) = guard.read(cpu_ctl) {
            if !legacy_pri_error(v) && (v & 0x20) != 0 {
                return true;
            }
        }
        unsafe { nv_rs_os_busy_us(5) };
    }
    false
}

/// Poll the FECS mailbox `0x409800` until `bits` are set (method response), up to ~2 s.
/// PRI sentinels are tolerated while polling (clock-gate transients); a timeout maps
/// to `-110`.
#[inline(never)]
fn poll_legacy_fecs_mb0(guard: &mut LockedGpuRegisters, bits: u32) -> Result<u32, i32> {
    for _ in 0..400_000 {
        if let Ok(mb0) = guard.read(0x40_9800) {
            if !legacy_pri_error(mb0) && (mb0 & bits) != 0 {
                return Ok(mb0);
            }
        }
        unsafe { nv_rs_os_busy_us(5) };
    }
    Err(-110)
}

/// Writes `pmc` to `NV_PMC_ENABLE` and confirms via readback (rejecting `u32::MAX` and
/// `0xbad0_xxxx` PRI sentinels).
#[inline(never)]
fn restore_legacy_pmc_enable(guard: &mut LockedGpuRegisters, pmc: u32) -> bool {
    guard.write(0x200, pmc).is_ok()
        && {
            unsafe { nv_rs_os_busy_us(20) };
            matches!(
                guard.read(0x200),
                Ok(rb) if rb == pmc && !legacy_pri_error(rb)
            )
        }
}

/// Halts FECS/GPCCS, disables GRFIFO, and holds PGRAPH in reset (`NV_PMC_ENABLE` bit 12 = 0)
/// after a boot failure so neither Falcon stays running. Returns `true` only when both
/// Falcons halt and the `NV_PMC_ENABLE` write + readback confirm bit 12 is clear.
#[inline(never)]
fn halt_legacy_gr_engines(guard: &mut LockedGpuRegisters) -> bool {
    let Ok(pmc_cur) = guard.read(0x200) else {
        return false;
    };
    if legacy_pri_error(pmc_cur) {
        return false;
    }
    if (pmc_cur & (1u32 << 12)) != 0 {
        if guard.write(0x40_9614, 0x70).is_err() {
            return false;
        }
        if let Ok(ctl) = guard.read(0x40_0500) {
            if !legacy_pri_error(ctl) {
                let _ = guard.write(0x40_0500, ctl & !0x0001_0001);
            }
        }
        let mut halted = false;
        for _ in 0..20 {
            let fecs_ok = matches!(
                guard.read(0x40_9100),
                Ok(v) if !legacy_pri_error(v) && (v & 0x10) != 0
            );
            let gpccs_ok = matches!(
                guard.read(0x41_a100),
                Ok(v) if !legacy_pri_error(v) && (v & 0x10) != 0
            );
            if fecs_ok && gpccs_ok {
                halted = true;
                break;
            }
            unsafe { nv_rs_os_busy_us(5) };
        }
        if !halted {
            return false;
        }
    }
    if guard.write(0x200, pmc_cur & !(1u32 << 12)).is_err() {
        return false;
    }
    unsafe { nv_rs_os_busy_us(20) };
    let Ok(rb) = guard.read(0x200) else {
        return false;
    };
    !legacy_pri_error(rb) && (rb & (1u32 << 12)) == 0
}

/// Probes whether the GP100 GR ucode is already running, and if so takes it over.
///
/// Measured on the P100 (probe14/probe15, stock 580.196.07 loaded): the Falcon control
/// registers (`CPUCTL 0x100`, `BOOTVEC 0x104`, `DMACTL 0x10c`, `ENGINE 0x3c0`, the
/// `0x180`/`0x1c0` IMEM/DMEM control words, the `0x840` mailbox-clear and the `0x88c`
/// clock-force words) do not latch host BAR0 writes on GP100 — only the data ports
/// (`0x184`/`0x1c4`), `0x188`, the mailbox `0x800`, `METHOD_DATA 0x500`, `0x110`, `0x040`,
/// `0x048`, `0x050`, `0x084`, `0x614`, `0xc24` do. So a host driver cannot start or reset
/// FECS/GPCCS on GP100 through BAR0: the original driver runs that step through SEC2/ACR.
/// When FECS is nevertheless already alive (booted earlier by another agent, e.g. the
/// stock driver, which boots GR lazily on the first graphics context), the mailbox method
/// interface does answer, so the main-context size can be discovered without loading the
/// images. Detection: `CPUCTL` running (bit 6) with `BOOTVEC` at the self-written
/// `0x5e00` (a host write to it never latches, so that value can only come from the
/// running ucode). On a failed takeover `*takeover_failed` is set so the caller does not
/// load the images into, or halt, a Falcon that is executing somebody else's image.
fn probe_gp100_gr_alive(
    guard: &mut LockedGpuRegisters,
    pci: *mut core::ffi::c_void,
    takeover_failed: &mut bool,
) -> Option<(u64, Gp100NetlistAlloc)> {
    let fctl = guard.read(0x40_9100).ok()?;
    let fvec = guard.read(0x40_9104).ok()?;
    let fmb0 = guard.read(0x40_9800).ok()?;
    // CPUCTL bit 6 (ALIAS/running) with BOOTVEC at the self-written `0x5e00`. `0x104`
    // ignores host writes (measured on GP100), so that BOOTVEC can only have been written
    // by executing ucode. CPUCTL drops from `0x60` to `0x40` when the last graphics
    // context goes away, so bit 6 (not the exact value) is the liveness test.
    let alive = !legacy_pri_error(fctl)
        && (fctl & 0x40) != 0
        && fvec == 0x5e00
        && !legacy_pri_error(fmb0);
    unsafe {
        nv_rs_bringup_note(pci, 0x4c47_007d, fctl);
        nv_rs_bringup_note(pci, 0x4c47_007e, fmb0);
        // PMU and SEC2 are the other two falcons on GP100; the GR fuc code can wait on
        // them, so a cold card has to record their state next to FECS (0x113000 reads
        // `badf1100` when SEC2 is clock-gated).
        nv_rs_bringup_note(
            pci,
            0x4c47_0085,
            guard.read(0x10_a100).unwrap_or(0xdead_beef),
        );
        nv_rs_bringup_note(
            pci,
            0x4c47_0086,
            guard.read(0x11_3100).unwrap_or(0xdead_beef),
        );
    };
    if !alive {
        return None;
    }
    *takeover_failed = true;
    // Somebody else's ucode is running. Even if its mailbox interface does not answer, we
    // must NOT load images into or halt it: the GP100 GR context switch that clears the
    // runlist-0 PENDING bit is executed by FECS, so keeping it running still beats
    // destroying it. `GP100_FECS_MAIN_CTX_SIZE` is the value this exact card's FECS reported
    // to the stock driver's discovery method (`0x409500 = 0x3ff_ffff`, `0x409504 = 0x10` ->
    // `MB0 = 0x000b0f00`, measured by `/home/quack/dev/probe9.py` on the live card), so
    // using it when the running ucode is stock's own is sound: FECS sizes the guest context
    // itself during the switch, and a wrong size shows up as a switch fault, not silently.
    macro_rules! alive_fallback {
        () => {{
            *takeover_failed = false;
            unsafe {
                nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 5);
                nv_rs_bringup_note(pci, 0x4c47_0067, GP100_FECS_MAIN_CTX_SIZE);
                nv_rs_bringup_note(
                    pci,
                    0x4c47_0080,
                    guard.read(0x40_9100).unwrap_or(0xdead_beef),
                );
            };
            Gp100NetlistAlloc::alloc().map(|alloc| (GP100_FECS_MAIN_CTX_SIZE as u64, alloc))
        }};
    }
    // `_nv033527rm` watchdog, `_nv033345rm` ctxsw init, then the size discovery. The GP100
    // mailbox is read/write, so it is cleared by writing 0 (`0x840` ignores host writes).
    guard.write(0x40_9800, 0).ok()?;
    // probe11/probe12 measured that a fresh host load of FECS answers methods, while the
    // takeover of stock's running ucode did not. Try the interrupt-enable words the stock
    // live card carries (`HOST_IER 0x409c24 = 0xe0002`, `0x409a20 = 0x80000002`) before the
    // first method, in case the running ucode waits on its own interrupt instead of polling.
    let ier = guard.read(0x40_9c24).unwrap_or(0);
    let _ = guard.write(0x40_9c24, ier | 0x000e_0002);
    let _ = guard.write(0x40_9a20, 0x8000_0002);
    guard.write(0x40_9500, 0x3fff_ffff).ok()?;
    guard.write(0x40_9504, 0x21).ok()?;
    if poll_legacy_fecs_mb0(guard, 1).is_err() {
        let mb = guard.read(0x40_9800).unwrap_or(0xdead_beef);
        unsafe { nv_rs_bringup_note(pci, 0x4c47_007f, mb) };
        // Second attempt with the ctxsw-init method first (`_nv033345rm` order on a cold
        // card is watchdog-then-init, but probe11 saw neither answer a takeover).
        guard.write(0x40_9800, 0).ok()?;
        guard.write(0x40_9500, 0).ok()?;
        guard.write(0x40_9504, 0x0c).ok()?;
        if poll_legacy_fecs_mb0(guard, 1).is_err() {
            unsafe {
                nv_rs_bringup_note(
                    pci,
                    0x4c47_0083,
                    guard.read(0x40_9800).unwrap_or(0xdead_beef),
                )
            };
            return alive_fallback!();
        }
        guard.write(0x40_9800, 0).ok()?;
        guard.write(0x40_9500, 0x3fff_ffff).ok()?;
        guard.write(0x40_9504, 0x21).ok()?;
        if poll_legacy_fecs_mb0(guard, 1).is_err() {
            unsafe {
                nv_rs_bringup_note(
                    pci,
                    0x4c47_0084,
                    guard.read(0x40_9800).unwrap_or(0xdead_beef),
                )
            };
            return alive_fallback!();
        }
    }
    guard.write(0x40_9800, 0).ok()?;
    guard.write(0x40_9500, 0).ok()?;
    guard.write(0x40_9504, 0x0c).ok()?;
    if poll_legacy_fecs_mb0(guard, 1).is_err() {
        unsafe {
            nv_rs_bringup_note(pci, 0x4c47_007f, guard.read(0x40_9800).unwrap_or(0xdead_beef))
        };
        return alive_fallback!();
    }
    guard.write(0x40_9800, 0).ok()?;
    guard.write(0x40_9504, 0x10).ok()?;
    let img_sz = match poll_legacy_fecs_mb0(guard, u32::MAX) {
        Ok(v) if v >= 0x1000 => v,
        _ => {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_007f, guard.read(0x40_9800).unwrap_or(0xdead_beef))
            };
            return None;
        }
    };
    let alloc = Gp100NetlistAlloc::alloc()?;
    *takeover_failed = false;
    unsafe {
        nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 5);
        nv_rs_bringup_note(pci, 0x4c47_0067, img_sz);
        // Did the takeover survive our own PFIFO/PGRAPH bringup that follows?
        nv_rs_bringup_note(pci, 0x4c47_0080, guard.read(0x40_9100).unwrap_or(0xdead_beef));
    };
    Some((u64::from(img_sz), alloc))
}

/// GP100 non-secure FECS + GPCCS GR boot from the netlist image `0x1147e20` in `gp100.fw`
/// (PR #645 GM107 recipe `_nv033664rm` PFIFO/CE StateLoad → `_nv033298rm` GR StateLoad →
/// `_nv033633rm` Falcon DMEM/IMEM load + method `0x10` golden image size). The GP100 GR
/// context switch that clears the runlist-0 `ENG_RUNLIST` PENDING bit is executed by FECS,
/// so without this the primary-context retain hangs. Returns the golden context image size
/// and the netlist allocation (carrying the probed floorsweep topology). On any failure the
/// engines are halted / held in reset and the phase note records where it stopped.
/// Main-context size (`NV_PGRAPH_FECS_MB0_MAIN_CTX_SIZE`) this GP100's own FECS ucode
/// reports to the stock driver's size-discovery method; see `alive_fallback`.
const GP100_FECS_MAIN_CTX_SIZE: u32 = 0x000b_0f00;

#[inline(never)]
fn boot_gp100_gr_nonsecure(
    guard: &mut LockedGpuRegisters,
    pci: *mut core::ffi::c_void,
    pack: &nv_rs_core::gpu::firmware_pack::Pack<'_>,
) -> Result<(u64, Gp100NetlistAlloc), i32> {
    use nv_rs_core::gpu::firmware_unpack::{self, Limits};
    use nv_rs_core::gpu::gr_netlist;

    // A Falcon the host cannot restart (see `probe_gp100_gr_alive`) is worth taking over
    // before anything is loaded: writing IMEM of a running Falcon destroys its image.
    //
    // Warm the GR fabric FIRST (probe9 `gr_power()` ladder, minus the Falcon halt). On the
    // shielded stock->rs handover (shield6 rs8) FECS was alive (`CPUCTL 0x60`, `MB0 1`,
    // `BOOTVEC 0x5e00`) but the takeover still timed out on the watchdog method
    // (`4c47007f = 0`): with the card idle the GR clock-force bits are not held, so the
    // mailbox interface does not answer. The same ladder is what made probe9's mailbox
    // interface answer on a warm stock card, and every register it touches matches the
    // stock-live value (`0x409614 = 0x770`) or is a force bit, so it is safe to run while
    // somebody else's ucode is executing.
    let mut dance_fs = 0u32;
    for _ in 0..6u32 {
        let _ = guard.write(0x40_4170, 0x12);
        unsafe { nv_rs_os_busy_us(10_000) };
        let _ = guard.write(0x40_4170, 0x10);
        unsafe { nv_rs_os_busy_us(10_000) };
        if let Ok(fs) = guard.read(0x40_9604) {
            dance_fs = fs;
            if fs != 0 && fs != 0xbadf_1200 {
                break;
            }
        }
    }
    unsafe { nv_rs_bringup_note(pci, 0x4c47_006f, dance_fs) };
    for (note_pre, reg) in [
        (0x4c47_008du32, 0x40_988cu32),
        (0x4c47_008e, 0x41_a88cu32),
        (0x4c47_008f, 0x40_8a14u32),
    ] {
        let pre = guard.read(reg).unwrap_or(0xdead_beef);
        let _ = guard.write(reg, pre | 0x10);
        let post = guard.read(reg).unwrap_or(0xdead_beef);
        unsafe { nv_rs_bringup_note(pci, note_pre, pre) };
        unsafe { nv_rs_bringup_note(pci, note_pre + 3, post) };
    }
    if let Ok(therm) = guard.read(0x2_0200) {
        if !legacy_pri_error(therm) {
            let _ = guard.write(0x2_0200, therm & !0xf);
        }
    }
    let _ = guard.write(0x40_9614, 0x770);
    unsafe { nv_rs_os_busy_us(10) };

    let mut takeover_failed = false;
    if let Some(taken) = probe_gp100_gr_alive(guard, pci, &mut takeover_failed) {
        return Ok(taken);
    }
    if takeover_failed {
        // Somebody else's ucode is executing and it did not answer the mailbox interface.
        // Loading our images or halting it now would destroy a running Falcon and buy
        // nothing, so stop here and let the caller fall back to the default GR context size.
        unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 6) };
        return Err(-110);
    }

    let rec = pack.descriptor(GP100_NETLIST_DESCRIPTOR).ok_or(-2)?;
    let decoded_len = rec.header.decoded_size as usize;
    if decoded_len == 0 || decoded_len > GP100_NETLIST_MAX_BYTES {
        return Err(-22);
    }
    let mut alloc = Gp100NetlistAlloc::alloc().ok_or(-12)?;
    let scratch = unsafe { &mut *alloc.ptr };
    firmware_unpack::unpack(
        rec.header,
        rec.stored,
        &mut scratch.decoded[..decoded_len],
        &mut scratch.ws,
        Limits {
            max_output: decoded_len,
            max_blocks: 4096,
            max_symbols: 1 << 24,
        },
    )
    .map_err(|_| -22)?;
    alloc.decoded_len = decoded_len;

    let decoded = unsafe { &(&*alloc.ptr).decoded[..decoded_len] };
    let parsed = gr_netlist::Netlist::parse(
        decoded,
        gr_netlist::Limits {
            max_bytes: decoded_len,
            max_regions: 256,
        },
    )
    .map_err(|_| -22)?;
    let fecs_dmem = parsed.get(0).ok_or(-22)?.bytes;
    let fecs_imem = parsed.get(1).ok_or(-22)?.bytes;
    let gpccs_dmem = parsed.get(2).ok_or(-22)?.bytes;
    let gpccs_imem = parsed.get(3).ok_or(-22)?.bytes;
    let bundle_init = parsed.get(4).ok_or(-22)?.bytes;
    let ctx_load = parsed.get(5).ok_or(-22)?.bytes;
    let non_ctx_load = parsed.get(6).ok_or(-22)?.bytes;
    let method_init = parsed.get(7).ok_or(-22)?.bytes;
    // `_nv027341rm`/`_nv029616rm` floor the word counts (`len >> 2`), so the falcon
    // image regions carry no %4 alignment requirement; the `sw_*` programs are
    // word-pair/word-triple/word-indexed replays and keep their checks.
    if fecs_dmem.is_empty()
        || fecs_imem.is_empty()
        || gpccs_dmem.is_empty()
        || gpccs_imem.is_empty()
        || bundle_init.is_empty()
        || bundle_init.len() % 8 != 0
        || ctx_load.is_empty()
        || ctx_load.len() % 12 != 0
        || non_ctx_load.is_empty()
        || non_ctx_load.len() % 8 != 0
        || method_init.is_empty()
        || method_init.len() % 8 != 0
    {
        return Err(-22);
    }
    unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 1) };

    // 1. OBJMC + OBJFIFO::StateLoad (`_nv043609rm`, `_nv028308rm`, `_nv017752rm`,
    //    `_nv027982rm`, `_nv027979rm`, `_nv027753rm`): discover PTOP CE reset bits, reset
    //    and enable PFIFO (bit 8) + copy engines in NV_PMC_ENABLE (0x200), program BIF FIFO
    //    BAR1 shadow (0x12d0), clear/enable PFIFO & PBDMA interrupts, program
    //    context-switch/PBDMA timeouts, and clear NV_PFIFO_SCHED_DISABLE (0x2630).
    let pmc = guard.read(0x200)?;
    if legacy_pri_error(pmc) {
        return Err(-5);
    }
    let mut ce_reset_mask = 0u32;
    let mut cur_reset: Option<u32> = None;
    let mut cur_type: Option<u32> = None;
    for idx in 0..64u32 {
        let w = guard.read(0x2_2700 + idx * 4).unwrap_or(0);
        if w == 0 || w == u32::MAX || (w >> 20) == 0xbad {
            continue;
        }
        match w & 3 {
            2 if (w & 0x08) != 0 => cur_reset = Some((w >> 9) & 0x1f),
            3 => cur_type = Some((w >> 2) & 0x1fff_ffff),
            _ => {}
        }
        if (w >> 31) == 0 {
            if matches!(cur_type, Some(1..=3 | 0x13)) {
                if let Some(bit) = cur_reset {
                    ce_reset_mask |= 1u32 << bit;
                }
            }
            cur_reset = None;
            cur_type = None;
        }
    }
    // Reset PFIFO (bit 8) and the copy engines FIRST (exact `OBJFIFO::StateLoad` order),
    // then initialize PFIFO before PGRAPH (bit 12) comes out of reset so PFIFO is already
    // up when the GRFIFO initializes host credits.
    let fifo_ce_mask = (1u32 << 8) | ce_reset_mask;
    guard.write(0x200, pmc & !fifo_ce_mask)?;
    let _ = guard.read(0x200);
    unsafe { nv_rs_os_busy_us(20) };
    let pfifo_res: Result<(), i32> = (|| {
        guard.write(0x200, pmc | fifo_ce_mask | (1u32 << 16))?;
        let _ = guard.read(0x200);
        unsafe { nv_rs_os_busy_us(20) };

        // `_nv017752rm`: BIF FIFO BAR1 shadow (`0x12d0`) from PCI BAR1 config shadow.
        let bar1_lo = guard.read(0x8_8014)?;
        let bar1_hi = guard.read(0x8_8018)?;
        guard.write(0x12d0, (bar1_lo >> 26) | ((bar1_hi & 0xff) << 6))?;

        // `_nv027982rm` & `_nv027979rm`: PFIFO and per-PBDMA interrupt clear/enable.
        guard.write(0x2528, 0)?;
        guard.write(0x2100, u32::MAX)?;
        guard.write(0x2140, u32::MAX)?;
        let pbdma_raw = guard.read(0x2004)?;
        if legacy_pri_error(pbdma_raw) {
            return Err(-5);
        }
        let pbdma_count = (pbdma_raw & 0xff).min(16);
        if pbdma_count > 0 {
            let pmc_pbdma = guard.read(0x204)?;
            if legacy_pri_error(pmc_pbdma) {
                return Err(-5);
            }
            let pbdma_mask = (1u32 << pbdma_count) - 1;
            guard.write(0x204, pmc_pbdma | pbdma_mask)?;
        }
        for p in 0..pbdma_count {
            let base = 0x4_0000 + p * 0x2000;
            let cfg = guard.read(base + 0x13c)?;
            if legacy_pri_error(cfg) {
                return Err(-5);
            }
            guard.write(base + 0x13c, cfg & 0xffff_f7ff)?;
            guard.write(base + 0x108, u32::MAX)?;
            guard.write(base + 0x10c, 0xffff_f7ff)?;
            guard.write(base + 0x148, u32::MAX)?;
            guard.write(base + 0x14c, u32::MAX)?;
        }

        // `_nv027980rm` (`0x2350 + 4*i = 0x1000_0010`), `_nv027658rm` (`0x2a04 |= 0x3fff_ffff`),
        // `_nv027665rm` (`0x4012c + p*0x2000 = 0x3fff_ffff`).
        guard.write(0x2630, 0)?;
        for p in 0..pbdma_count {
            guard.write(0x2350 + p * 4, 0x1000_0010)?;
        }
        let tmo_base = guard.read(0x2a04)?;
        if legacy_pri_error(tmo_base) {
            return Err(-5);
        }
        guard.write(0x2a04, tmo_base | 0x3fff_ffff)?;
        for p in 0..pbdma_count {
            guard.write(0x4_012c + p * 0x2000, 0x3fff_ffff)?;
        }
        Ok(())
    })();
    if let Err(err) = pfifo_res {
        // Hold PFIFO (bit 8) and the copy engines cleanly in reset on every failure exit
        // after PFIFO/CE enable so PFIFO is never left running with partial programming.
        if !restore_legacy_pmc_enable(guard, pmc & !fifo_ce_mask) {
            unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 0x5f) };
        }
        return Err(err);
    }
    unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 2) };

    // 2. `_nv033664rm` -> `_nv033298rm` (`OBJGR::StateLoad`) -> `_nv033633rm` AFTER PFIFO
    //    is up: reset PGRAPH (bit 12), release FECS/GPCCS ctxsw resets (`0x409614 = 0x770`),
    //    disable GRFIFO, mirror GPC MMU, replay `sw_non_ctx_load`, program floorsweep & LTC,
    //    enable GRFIFO (`0x400500 = 0x10001`), load/boot FECS & GPCCS, then arm GR
    //    interrupts/HWW ESRs and `_nv033426rm` (`0x400054 = 0x2c35_0f63`).
    let boot_res: Result<u64, i32> = (|| {
        let pmc_post_fifo = guard.read(0x200)?;
        if legacy_pri_error(pmc_post_fifo) {
            return Err(-5);
        }
        guard.write(0x200, pmc_post_fifo & !(1u32 << 12))?;
        let _ = guard.read(0x200);
        unsafe { nv_rs_os_busy_us(20) };
        guard.write(0x200, pmc_post_fifo | (1u32 << 12))?;
        let _ = guard.read(0x200);
        unsafe { nv_rs_os_busy_us(20) };

        // probe9 `gr_power()` dance: toggle `0x404170` (GR ctxsw user state: 0x12 halt /
        // 0x10 release) until `0x409604` answers with something other than the clock-gate
        // sentinel — without it the P100 GR fabric absorbs the Falcon doorbell writes.
        let mut dance_fs = 0u32;
        for _ in 0..6u32 {
            let _ = guard.write(0x40_4170, 0x12);
            unsafe { nv_rs_os_busy_us(10_000) };
            let _ = guard.write(0x40_4170, 0x10);
            unsafe { nv_rs_os_busy_us(10_000) };
            if let Ok(fs) = guard.read(0x40_9604) {
                dance_fs = fs;
                if fs != 0 && fs != 0xbadf_1200 {
                    break;
                }
            }
        }
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0060, dance_fs) };

        // probe4 finding: on a cold card the per-Falcon clock-force bits (FECS
        // `0x40988c`, GPCCS `0x41a88c`, BE `0x408a14`, bit 4) must be set before the
        // doorbell or the Falcon absorbs `STARTCPU` — probe9 only saw `CPUCTL = 0x60`
        // because it ran on a warm card whose stock-driver session had forced the clocks.
        // Notes: 0x75/0x76/0x77 = pre-force values, 0x78/0x79/0x7a = readbacks.
        for (note_pre, reg) in [
            (0x4c47_0075u32, 0x40_988cu32),
            (0x4c47_0076, 0x41_a88cu32),
            (0x4c47_0077, 0x40_8a14u32),
        ] {
            let pre = guard.read(reg).unwrap_or(0xdead_beef);
            let _ = guard.write(reg, pre | 0x10);
            let post = guard.read(reg).unwrap_or(0xdead_beef);
            unsafe { nv_rs_bringup_note(pci, note_pre, pre) };
            unsafe { nv_rs_bringup_note(pci, note_pre + 3, post) };
        }

        let therm_gate0 = guard.read(0x2_0200).unwrap_or(0);
        guard.write(0x2_0200, therm_gate0 & !0xf)?;

        // Release FECS/GPCCS/SYS/GPC ctxsw resets cleanly BEFORE writing any PGRAPH state.
        guard.write(0x40_9614, 0x770)?;
        unsafe { nv_rs_os_busy_us(10) };
        let _ = guard.read(0x40_9614);

        // probe9 `halt_dance()`: drive both Falcons to a known HALTED state before any
        // image load — clear `+0x048` bits 1:0, write the `+0x014` halt word, wait for
        // `+0x10c` bits 2:1 to drop, re-enable `+0x048` bit 0, wait for `CPUCTL` bit 4.
        for base in [0x40_9000u32, 0x41_a000] {
            if let Ok(v) = guard.read(base + 0x048) {
                let _ = guard.write(base + 0x048, v & !3);
            }
            let _ = guard.write(base + 0x014, u32::MAX);
        }
        for _ in 0..400_000u32 {
            let f = guard.read(0x40_910c).unwrap_or(0);
            let g = guard.read(0x41_a10c).unwrap_or(0);
            if f & 6 == 0 && g & 6 == 0 {
                break;
            }
            unsafe { nv_rs_os_busy_us(5) };
        }
        for base in [0x40_9000u32, 0x41_a000] {
            if let Ok(v) = guard.read(base + 0x048) {
                let _ = guard.write(base + 0x048, v | 1);
            }
        }
        for _ in 0..400_000u32 {
            let f = guard.read(0x40_9100).unwrap_or(0);
            let g = guard.read(0x41_a100).unwrap_or(0);
            if !legacy_pri_error(f)
                && !legacy_pri_error(g)
                && (f & 0x10) != 0
                && (g & 0x10) != 0
            {
                break;
            }
            unsafe { nv_rs_os_busy_us(5) };
        }
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0061, guard.read(0x40_9100).unwrap_or(0)) };
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0062, guard.read(0x41_a100).unwrap_or(0)) };
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0068, guard.read(0x40_9604).unwrap_or(0)) };

        // probe9 live-exact delta (stock-live state on the P100): FECS `+0x084 = 1`,
        // GPCCS `+0x084 = 0`.
        guard.write(0x40_9084, 1)?;
        guard.write(0x41_a084, 0)?;

        let grfifo_ctl = guard.read(0x40_0500).unwrap_or(0);
        guard.write(0x40_0500, grfifo_ctl & !0x0001_0001)?;

        // `_nv033207rm` + `_nv032955rm` (GPC MMU mirror of HUB MMU control).
        let hub_mmu_ctrl = guard.read(0x10_0c80)?;
        guard.write(0x41_8880, hub_mmu_ctrl & 0xf000_007f)?;
        guard.write(0x41_8890, 0)?;
        guard.write(0x41_8894, 0)?;

        // Apply netlist region 6 (`sw_non_ctx_load`: 8-byte `(addr, data)` pairs).
        for off in (0..non_ctx_load.len()).step_by(8) {
            let addr = u32::from_le_bytes([non_ctx_load[off], non_ctx_load[off + 1], non_ctx_load[off + 2], non_ctx_load[off + 3]]);
            let data = u32::from_le_bytes([non_ctx_load[off + 4], non_ctx_load[off + 5], non_ctx_load[off + 6], non_ctx_load[off + 7]]);
            guard.write(addr, data)?;
        }

        // Read live GPC/TPC floorsweeping geometry (`0x22430`, `0x22434`, `0x21c1c`,
        // `0x21c38`), rejecting transport errors and PRI/bus-loss sentinels instead of
        // substituting guesses.
        let read_fuse = |guard: &mut LockedGpuRegisters, reg: u32| -> Result<u32, i32> {
            let v = guard.read(reg)?;
            if legacy_pri_error(v) {
                return Err(-5);
            }
            Ok(v)
        };
        let num_gpcs_raw = read_fuse(guard, 0x2_2430)? & 0x1f;
        let max_tpc_raw = read_fuse(guard, 0x2_2434)? & 0x1f;
        unsafe {
            nv_rs_bringup_note(pci, 0x4c47_0069, num_gpcs_raw | (max_tpc_raw << 8))
        };
        if num_gpcs_raw == 0 || max_tpc_raw == 0 || max_tpc_raw > 16 {
            return Err(-5);
        }
        let num_gpcs = num_gpcs_raw.min(32);
        let max_tpc_per_gpc = max_tpc_raw;
        let opt_gpc = read_fuse(guard, 0x2_1c1c)?;
        let tpc_mask_all = (1u32 << max_tpc_per_gpc) - 1;
        let mut gpc_count = 0u8;
        let mut tpc_count = 0u8;
        for g in 0..num_gpcs {
            if (opt_gpc & (1u32 << g)) != 0 {
                continue;
            }
            let opt_tpc = read_fuse(guard, 0x2_1c38 + g * 4)?;
            let active_tpcs = ((!opt_tpc) & tpc_mask_all).count_ones() as u8;
            if active_tpcs > 0 {
                alloc.gpc_tpc_counts[usize::from(gpc_count)] = active_tpcs;
                gpc_count += 1;
                tpc_count = tpc_count.saturating_add(active_tpcs);
            }
        }
        if gpc_count == 0 || tpc_count == 0 {
            return Err(-5);
        }
        unsafe {
            nv_rs_bringup_note(
                pci,
                0x4c47_006a,
                u32::from(gpc_count) | (u32::from(tpc_count) << 8),
            )
        };
        alloc.gpc_count = gpc_count;
        alloc.max_gpc_count = num_gpcs as u8;
        alloc.tpc_count = tpc_count;
        alloc.max_tpc_per_gpc_count = max_tpc_per_gpc as u8;

        // Floorsweep (`_nv033278rm`, `_nv033643rm`, `_nv033289rm`, `_nv033291rm`,
        // `_nv033280rm`, `_nv033393rm`).
        if gpc_count > 0 && tpc_count > 0 {
            let ppc0 = guard.read(0x50_3018).unwrap_or(0);
            guard.write(0x50_3018, ppc0 | 1)?;
            let total = u32::from(tpc_count);
            let share = (1u32 << 23).div_ceil(total) & 0xff_ffff;
            let mut tile_word = 0u32;
            let mut tile_idx = 0u32;
            for g in 0..usize::from(gpc_count) {
                let cnt = u32::from(alloc.gpc_tpc_counts[g]);
                let gpc_base = 0x50_0000 + (g as u32) * 0x8000;
                guard.write(gpc_base + 0x914, ((max_tpc_per_gpc & 0xf) << 8) | (cnt & 0xf))?;
                guard.write(gpc_base + 0x910, (total & 0x1ff) | ((cnt & 0xf) << 16))?;
                guard.write(gpc_base + 0x918, share)?;
                for local_tpc in 0..cnt {
                    if tile_idx < 8 {
                        tile_word |= (local_tpc & 7) << (tile_idx * 4);
                    }
                    tile_idx += 1;
                }
            }
            guard.write(0x41_8980, tile_word)?;
            guard.write(0x41_bfd4, share)?;
        }
        let fbhub_ltcs = guard.read(0x10_0800).unwrap_or(0);
        if fbhub_ltcs != 0 {
            guard.write(0x41_88ac, fbhub_ltcs)?;
        }
        let fbhub_ltcs2 = guard.read(0x10_0804).unwrap_or(0);
        guard.write(0x41_833c, fbhub_ltcs2)?;
        let ltc_cnt = if (fbhub_ltcs & 0xf) != 0 {
            fbhub_ltcs & 0xf
        } else {
            guard.read(0x12_006c).unwrap_or(0) & 0xf
        };
        if ltc_cnt != 0 {
            let crop = guard.read(0x40_8850).unwrap_or(0);
            guard.write(0x40_8850, (crop & 0xffff_fff0) | ltc_cnt)?;
            let zrop = guard.read(0x40_8958).unwrap_or(0);
            guard.write(0x40_8958, (zrop & 0xffff_fff0) | ltc_cnt)?;
        }
        if gpc_count > 0 {
            let mut gpc_pes_mask = 0u32;
            for g in 0..usize::from(gpc_count) {
                let gpc_base = 0x50_0000 + (g as u32) * 0x8000;
                let w = guard.read(gpc_base + 0xc50).unwrap_or(0);
                gpc_pes_mask |= (w & 0xf) << ((4 * g) & 31);
            }
            guard.write(0x41_81d0, gpc_pes_mask)?;
        }

        // `_nv033298rm` (`640ed5`): enable PGRAPH GRFIFO BEFORE `_nv033633rm` FECS/GPCCS boot.
        guard.write(0x40_0500, 0x0001_0001)?;
        let fecs_engctl = guard.read(0x40_9044).unwrap_or(0);
        guard.write(0x40_9044, fecs_engctl & 0x7fff_ffff)?;
        unsafe { nv_rs_bringup_note(pci, 0x4c47_006b, guard.read(0x41_a100).unwrap_or(0)) };
        unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 3) };

        // `_nv033633rm`: load & start FECS and GPCCS non-secure DMEM/IMEM (no `0x409614 = 0x70`
        // reset here — that only runs during the `_nv031734rm` ctxsw reset).
        // The PMC `0x260` gate is held off across the DMEM/IMEM loads (probe9 live-exact).
        guard.write(0x260, 0)?;
        load_legacy_falcon_dmem_imem(guard, 0x40_9000, 0x40_9620, fecs_dmem, fecs_imem)?;
        load_legacy_falcon_dmem_imem(guard, 0x41_a000, 0x41_a620, gpccs_dmem, gpccs_imem)?;
        guard.write(0x260, 1)?;
        unsafe { nv_rs_bringup_note(pci, 0x4c47_006c, guard.read(0x41_a100).unwrap_or(0)) };
        unsafe { nv_rs_bringup_note(pci, 0x4c47_006d, guard.read(0x40_9100).unwrap_or(0)) };

        // Start GPCCS then FECS with the probe9 live-exact doorbell: mailboxes/BOOTVEC
        // cleared, `DMACTL = 0`, `+0x040 = 0xcafebeef` hook, `CPUCTL = STARTCPU`, then
        // the `+0x048` delta (GPCCS = 3, FECS = 2). On the P100 both Falcons then sit
        // at `CPUCTL = 0x60` (running).
        guard.write(0x40_9800, 0)?;
        guard.write(0x41_a800, 0)?;
        guard.write(0x40_9104, 0)?;
        guard.write(0x41_a104, 0)?;
        guard.write(0x41_a10c, 0)?;
        guard.write(0x41_a040, 0xcafe_beef)?;
        guard.write(0x41_a100, 2)?;
        guard.write(0x41_a048, 3)?;
        unsafe { nv_rs_bringup_note(pci, 0x4c47_006e, guard.read(0x41_a100).unwrap_or(0)) };
        // GP100's Falcons post a spontaneous MB0 boot message (`0x0014_0900`) instead of
        // the GM107 `MB0 == 1` handshake, so "booted" = `CPUCTL` bit 5 (running).
        if !wait_legacy_falcon_running(guard, 0x41_a100) {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0063, guard.read(0x41_a100).unwrap_or(0xffff_ffff))
            };
            return Err(-110);
        }
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0063, guard.read(0x41_a100).unwrap_or(0)) };
        guard.write(0x40_910c, 0)?;
        guard.write(0x40_9040, 0xcafe_beef)?;
        guard.write(0x40_9100, 2)?;
        guard.write(0x40_9048, 2)?;
        if !wait_legacy_falcon_running(guard, 0x40_9100) {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0064, guard.read(0x40_9100).unwrap_or(0xffff_ffff))
            };
            return Err(-110);
        }
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0064, guard.read(0x40_9100).unwrap_or(0)) };

        // `_nv033527rm`: SET_WATCHDOG_TIMEOUT (method `0x21`, data `0x3fff_ffff`), poll
        // the response bit before the next method push.
        guard.write(0x40_9800, 0)?;
        guard.write(0x40_9500, 0x3fff_ffff)?;
        guard.write(0x40_9504, 0x21)?;
        if poll_legacy_fecs_mb0(guard, 1).is_err() {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0065, guard.read(0x40_9800).unwrap_or(0xdead_beef))
            };
            return Err(-110);
        }

        // `_nv033345rm`: FECS method `0x0c` (init ctxsw state), poll `0x409800 == 1`.
        guard.write(0x40_9800, 0)?;
        guard.write(0x40_9500, 0)?;
        guard.write(0x40_9504, 0x0c)?;
        if poll_legacy_fecs_mb0(guard, 1).is_err() {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0066, guard.read(0x40_9800).unwrap_or(0xdead_beef))
            };
            return Err(-110);
        }

        // FECS method `0x10` (`DISCOVER_IMAGE_SIZE`), poll `0x409800 != 0`
        // (probe9: the P100 answers `0x000b_0f00`).
        guard.write(0x40_9800, 0)?;
        guard.write(0x40_9500, 0)?;
        guard.write(0x40_9504, 0x10)?;
        let img_sz = match poll_legacy_fecs_mb0(guard, u32::MAX) {
            Ok(v) => v,
            Err(_) => {
                unsafe {
                    nv_rs_bringup_note(pci, 0x4c47_0067, guard.read(0x40_9800).unwrap_or(0xdead_beef))
                };
                return Err(-110);
            }
        };
        let main_ctx_size = if img_sz >= 0x1000 {
            u64::from(img_sz)
        } else {
            return Err(-110);
        };
        unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 4) };

        // `_nv033298rm` (`64055f`..`6410ef`): AFTER `_nv033633rm`, clear/route GR interrupts,
        // arm per-unit HWW ESRs, and write `_nv033426rm` (`0x400054 = 0x2c35_0f63`).
        guard.write(0x40_0100, 0xffff_ffff)?;
        guard.write(0x40_013c, 0xffff_ffff)?;
        guard.write(0x40_0124, 2)?;
        guard.write(0x40_9c24, 0x000e_0000)?;
        let ds_esr2 = guard.read(0x40_584c).unwrap_or(0);
        guard.write(0x40_584c, ds_esr2 | 2)?;
        for reg in [
            0x40_4000, 0x40_4600, 0x40_8030, 0x40_6018, 0x40_4490, 0x40_5840,
        ] {
            guard.write(reg, 0xc000_0000)?;
        }
        guard.write(0x40_7020, 0x4000_0000)?;
        guard.write(0x40_5844, 0x00ff_ffff)?;
        for g in 0..usize::from(gpc_count) {
            let gpc_base = 0x50_0000 + (g as u32) * 0x8000;
            guard.write(gpc_base + 0x3038, 0xc000_0000)?;
            guard.write(gpc_base + 0x0420, 0xc000_0000)?;
            guard.write(gpc_base + 0x0900, 0xc000_0000)?;
            guard.write(gpc_base + 0x1028, 0xc000_0000)?;
            guard.write(gpc_base + 0x0824, 0xc000_0000)?;
            for t in 0..u32::from(alloc.gpc_tpc_counts[g]) {
                let tpc_base = gpc_base + 0x4000 + t * 0x800;
                guard.write(tpc_base + 0x508, 0xffff_ffff)?;
                guard.write(tpc_base + 0x50c, 0xffff_ffff)?;
                guard.write(tpc_base + 0x084, 0xc000_0000)?;
                guard.write(tpc_base + 0x430, 0xc000_0000)?;
                guard.write(tpc_base + 0x644, 0x00df_fffe)?;
                guard.write(tpc_base + 0x64c, 5)?;
            }
            guard.write(gpc_base + 0x2c90, 0xffff_ffff)?;
            guard.write(gpc_base + 0x2c94, 0xffff_ffff)?;
        }
        for i in 0..ltc_cnt {
            let be = 0x41_0144 + i * 0x400;
            guard.write(be, 0x4000_0000)?;
            guard.write(be - 0xd4, 0x4000_0000)?;
            guard.write(be + 0xc0, 0xffff_ffff)?;
            guard.write(be + 0xc4, 0xffff_ffff)?;
        }
        for reg in [
            0x40_0108, 0x40_0138, 0x40_0118, 0x40_0130, 0x40_011c, 0x40_0134,
        ] {
            guard.write(reg, 0xffff_ffff)?;
        }
        // `_nv033426rm` (slot `+0x10b0`); slot `+0x1230` (`_nv033718rm`) is a no-op here.
        guard.write(0x40_0054, 0x2c35_0f63)?;
        Ok(main_ctx_size)
    })();
    match boot_res {
        Ok(main_ctx_size) => Ok((main_ctx_size, alloc)),
        Err(err) => {
            // A takeover that failed leaves the foreign image loaded and the Falcon
            // running: neither halting it nor re-loading IMEM is safe there.
            if takeover_failed {
                unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 0x5d) };
                return Err(err);
            }
            // Halt-before-reset order: PGRAPH bit 12 is cleared only when both Falcons
            // confirm halted; on a failed halt the phase note records it for the next REA pass.
            if !halt_legacy_gr_engines(guard) {
                unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, 0x5e) };
            }
            let _ = restore_legacy_pmc_enable(guard, pmc & !fifo_ce_mask);
            Err(err)
        }
    }
}

/// Executes a slice of `legacy_hal::MmioOp` against a locked BAR0 register guard,
/// returning the last read value (if any). A poll that reads a lost BAR0 or never
/// matches reports `-5` (`-EIO`) / `-110` (`-ETIMEDOUT`) instead of continuing
/// silently with a stale readback.
#[inline(never)]
fn exec_legacy_mmio_ops(
    guard: &mut LockedGpuRegisters,
    ops: &[nv_rs_core::gpu::legacy_hal::MmioOp],
) -> Result<u32, i32> {
    use nv_rs_core::gpu::legacy_hal::MmioOp;
    nv_rs_core::gpu::legacy_hal::pre_gsp_boot::exec_mmio_ops(
        |op| match op {
            MmioOp::Write32 { reg, val } => guard.write(reg, val).map(|()| 0),
            MmioOp::Read32 { reg } => guard.read(reg),
            MmioOp::Poll32 { .. } => Err(-22),
        },
        ops,
        || unsafe { nv_rs_os_busy_us(1) },
    )
    .map_err(|error| match error {
        nv_rs_core::gpu::legacy_hal::pre_gsp_boot::ExecError::Register(errno) => errno,
        nv_rs_core::gpu::legacy_hal::pre_gsp_boot::ExecError::BusLost => -5,
        nv_rs_core::gpu::legacy_hal::pre_gsp_boot::ExecError::Timeout => -110,
    })
}

/// Live pre-GSP bring-up for Maxwell (`GM107`–`GM206`) and Pascal (`GP100`–`GP108`),
/// wired directly to `nv_rs_core::gpu::legacy_hal::{chip, mmu_v1, mmu_v2_pascal, pre_gsp_boot, fifo}`.
///
/// GV100 (Volta) never enters this function and remains 100% on the existing faithful
/// `run_first_open_stages` path.
#[inline(never)]
fn boot_maxwell_pascal_pre_gsp(
    lease: &GpuLease,
    profile: &'static nv_rs_core::gpu::legacy_hal::chip::ChipProfile,
    level: u32,
    runtime: bool,
) -> Result<(), i32> {
    use nv_rs_core::gpu::legacy_hal::chip::ChipId;
    if !runtime || level == 0 || profile.id != ChipId::Gp100 {
        return boot_maxwell_pascal_pre_gsp_inner(lease, profile, level, runtime);
    }
    let mut guard = unsafe { lease.lock_register_io()? };
    let owner_slot = crate::gpu_registry::key_for(lease)?.index() as usize;
    PascalFlushOwnerStore::prepare(owner_slot, &mut guard)?;
    let page = match PascalFlushPage::allocate(owner_slot, &mut guard) {
        Ok(page) => page,
        Err(error) => {
            PascalFlushOwnerStore::cancel(owner_slot, guard.pci_token());
            return Err(error);
        }
    };
    let configured = page.program(&mut guard);
    if let Err(error) = configured {
        return retire_pascal_flush_page(page, &mut guard).and(Err(error));
    }
    drop(guard);

    let result = boot_maxwell_pascal_pre_gsp_inner(lease, profile, level, runtime);
    let mut guard = match unsafe { lease.lock_register_io() } {
        Ok(guard) => guard,
        Err(error) => {
            if let Err(page) = PascalFlushOwnerStore::retain_reserved(page) {
                return Err(PascalFlushRetireFailure {
                    error: -16,
                    owner: Some(page),
                }
                .preserve());
            }
            return Err(error);
        }
    };
    let retired = retire_pascal_flush_page(page, &mut guard);
    result.and(retired)
}

fn retire_pascal_flush_page(
    page: PascalFlushPage,
    guard: &mut LockedGpuRegisters,
) -> Result<(), i32> {
    match page.retire(guard) {
        Ok(()) => Ok(()),
        Err(failure) => Err(failure.preserve()),
    }
}

#[allow(dead_code)] // backing/mapping tokens document and retain the force-close ownership set
struct PascalFlushPage {
    owner_slot: usize,
    pci: *mut core::ffi::c_void,
    dma: crate::dma::LinuxDma,
    backing: nv_rs_core::dma::Backing,
    mapping: nv_rs_core::dma::DeviceMapping,
}

enum PascalFlushOwnerState {
    Reserved(*mut core::ffi::c_void),
    Retiring(*mut core::ffi::c_void),
    Retained(PascalFlushPage),
    RetainedConflict(PascalFlushPage, PascalFlushPage),
    MarkerConflict(*mut core::ffi::c_void, PascalFlushPage),
}

struct PascalFlushOwnerStore(
    core::cell::UnsafeCell<[Option<PascalFlushOwnerState>; crate::gpu_registry::MAX_GPUS]>,
);

// Every access is serialized by the same IRQ-saving registry lock that owns
// the stable GPU slot index. DMA cleanup and MMIO happen only after releasing it.
unsafe impl Sync for PascalFlushOwnerStore {}

static PASCAL_FLUSH_OWNERS: PascalFlushOwnerStore = PascalFlushOwnerStore(
    core::cell::UnsafeCell::new([const { None }; crate::gpu_registry::MAX_GPUS]),
);

impl PascalFlushOwnerStore {
    fn lock() -> usize {
        unsafe extern "C" {
            fn nv_rs_gpu_registry_lock() -> usize;
        }
        unsafe { nv_rs_gpu_registry_lock() }
    }

    fn unlock(flags: usize) {
        unsafe extern "C" {
            fn nv_rs_gpu_registry_unlock(flags: usize);
        }
        unsafe { nv_rs_gpu_registry_unlock(flags) }
    }

    fn prepare(slot: usize, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let pci = guard.pci_token();
        let flags = Self::lock();
        let slots = unsafe { &mut *PASCAL_FLUSH_OWNERS.0.get() };
        let target = &mut slots[slot];
        let retained = match target.take() {
            None => {
                *target = Some(PascalFlushOwnerState::Reserved(pci));
                None
            }
            Some(PascalFlushOwnerState::Retained(page)) if page.pci == pci => {
                *target = Some(PascalFlushOwnerState::Retiring(pci));
                Some(page)
            }
            Some(state) => {
                *target = Some(state);
                Self::unlock(flags);
                return Err(-16);
            }
        };
        Self::unlock(flags);
        if let Some(page) = retained {
            match page.retire_unreserved(guard) {
                Ok(()) => Self::transition_marker(slot, pci, true, None)?,
                Err(failure) => {
                    let error = failure.error;
                    Self::transition_marker(slot, pci, false, failure.owner)?;
                    return Err(error);
                }
            }
        }
        Ok(())
    }

    fn cancel(slot: usize, pci: *mut core::ffi::c_void) {
        let flags = Self::lock();
        let target = &mut unsafe { &mut *PASCAL_FLUSH_OWNERS.0.get() }[slot];
        if matches!(target, Some(PascalFlushOwnerState::Reserved(owner)) if *owner == pci) {
            *target = None;
        }
        Self::unlock(flags);
    }

    fn begin_retire(page: &PascalFlushPage) -> Result<(), i32> {
        let slot = page.owner_slot;
        let flags = Self::lock();
        let target = &mut unsafe { &mut *PASCAL_FLUSH_OWNERS.0.get() }[slot];
        let result = match target {
            Some(PascalFlushOwnerState::Reserved(pci)) if *pci == page.pci => {
                *target = Some(PascalFlushOwnerState::Retiring(page.pci));
                Ok(())
            }
            _ => Err(-16),
        };
        Self::unlock(flags);
        result
    }

    fn retain_reserved(page: PascalFlushPage) -> Result<(), PascalFlushPage> {
        let slot = page.owner_slot;
        let pci = page.pci;
        let flags = Self::lock();
        let target = &mut unsafe { &mut *PASCAL_FLUSH_OWNERS.0.get() }[slot];
        if matches!(target, Some(PascalFlushOwnerState::Reserved(owner)) if *owner == pci) {
            *target = Some(PascalFlushOwnerState::Retained(page));
            Self::unlock(flags);
            return Ok(());
        }
        Self::unlock(flags);
        Err(page)
    }

    fn transition_marker(
        slot: usize,
        pci: *mut core::ffi::c_void,
        reserve: bool,
        retained: Option<PascalFlushPage>,
    ) -> Result<(), i32> {
        let flags = Self::lock();
        let target = &mut unsafe { &mut *PASCAL_FLUSH_OWNERS.0.get() }[slot];
        let result = if matches!(target, Some(PascalFlushOwnerState::Retiring(owner)) if *owner == pci)
        {
            *target = retained.map(PascalFlushOwnerState::Retained).or_else(|| {
                reserve.then_some(PascalFlushOwnerState::Reserved(pci))
            });
            Ok(())
        } else {
            Err(-16)
        };
        Self::unlock(flags);
        result
    }

    fn retain_retiring(page: PascalFlushPage) {
        let slot = page.owner_slot;
        let pci = page.pci;
        let flags = Self::lock();
        let target = &mut unsafe { &mut *PASCAL_FLUSH_OWNERS.0.get() }[slot];
        *target = match target.take() {
            Some(PascalFlushOwnerState::Retiring(owner)) if owner == pci => {
                Some(PascalFlushOwnerState::Retained(page))
            }
            Some(PascalFlushOwnerState::Retained(prior)) => {
                Some(PascalFlushOwnerState::RetainedConflict(prior, page))
            }
            Some(PascalFlushOwnerState::Reserved(owner))
            | Some(PascalFlushOwnerState::Retiring(owner)) => {
                Some(PascalFlushOwnerState::MarkerConflict(owner, page))
            }
            Some(PascalFlushOwnerState::RetainedConflict(first, second)) => {
                // A conflict state rejects every new prepare, so a third owner
                // cannot be produced through the serialized runtime path.
                *target = Some(PascalFlushOwnerState::RetainedConflict(first, second));
                Self::unlock(flags);
                return;
            }
            Some(PascalFlushOwnerState::MarkerConflict(owner, prior)) => {
                *target = Some(PascalFlushOwnerState::MarkerConflict(owner, prior));
                Self::unlock(flags);
                return;
            }
            None => Some(PascalFlushOwnerState::Retained(page)),
        };
        Self::unlock(flags);
    }
}

struct PascalFlushRetireFailure {
    error: i32,
    owner: Option<PascalFlushPage>,
}

impl PascalFlushRetireFailure {
    fn preserve(self) -> i32 {
        let error = self.error;
        if let Some(owner) = self.owner {
            PascalFlushOwnerStore::retain_retiring(owner);
        }
        error
    }
}

impl PascalFlushPage {
    fn allocate(owner_slot: usize, guard: &mut LockedGpuRegisters) -> Result<Self, i32> {
        use nv_rs_core::dma::Backend;
        use nv_rs_core::gpu::acr_inputs::FLUSH_BYTES;
        let mut dma = unsafe { crate::dma::LinuxDma::from_owned_pci(guard.pci_token(), 32) }
            .map_err(|error| error.0)?;
        let backing = match dma.allocate(FLUSH_BYTES, FLUSH_BYTES) {
            Ok(backing) => backing,
            Err(error) => return dma.close_in_place().map_err(|e| e.0).and(Err(error.0)),
        };
        let mapping = match dma.map(&backing) {
            Ok(mapping) => mapping,
            Err(error) => {
                dma.release(&backing).map_err(|e| e.0)?;
                dma.close_in_place().map_err(|e| e.0)?;
                return Err(error.0);
            }
        };
        if mapping.address == 0 || mapping.address % FLUSH_BYTES != 0
            || mapping.address.checked_add(FLUSH_BYTES).is_none_or(|end| end > 1u64 << 32)
        {
            dma.unmap(&backing, &mapping).map_err(|e| e.0)?;
            dma.release(&backing).map_err(|e| e.0)?;
            dma.close_in_place().map_err(|e| e.0)?;
            return Err(-22);
        }
        Ok(Self {
            owner_slot,
            pci: guard.pci_token(),
            dma,
            backing,
            mapping,
        })
    }

    fn program(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        use nv_rs_core::gpu::acr_inputs::{FLUSH_ADDRESS_REGISTER, FLUSH_ADDRESS_SHIFT};
        let previous = guard.read(FLUSH_ADDRESS_REGISTER)?;
        let address = (self.mapping.address >> FLUSH_ADDRESS_SHIFT) as u32;
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_00e0, previous) };
        guard.write(FLUSH_ADDRESS_REGISTER, address)?;
        if guard.read(FLUSH_ADDRESS_REGISTER)? != address {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_00e1, address) };
        Ok(())
    }

    fn retire(self, guard: &mut LockedGpuRegisters) -> Result<(), PascalFlushRetireFailure> {
        if let Err(error) = PascalFlushOwnerStore::begin_retire(&self) {
            return Err(PascalFlushRetireFailure { error, owner: Some(self) });
        }
        let slot = self.owner_slot;
        let pci = self.pci;
        match self.retire_unreserved(guard) {
            Ok(()) => PascalFlushOwnerStore::transition_marker(slot, pci, false, None)
                .map_err(|error| PascalFlushRetireFailure { error, owner: None }),
            Err(failure) => Err(failure),
        }
    }

    fn retire_unreserved(
        mut self,
        guard: &mut LockedGpuRegisters,
    ) -> Result<(), PascalFlushRetireFailure> {
        use nv_rs_core::gpu::acr_inputs::FLUSH_ADDRESS_REGISTER;
        unsafe extern "C" {
            fn nv_rs_pci_quiesce_dma(pci: *mut core::ffi::c_void) -> i32;
        }
        let status = unsafe { nv_rs_pci_quiesce_dma(guard.pci_token()) };
        if status != 0 {
            return Err(PascalFlushRetireFailure { error: status, owner: Some(self) });
        }
        // Do not republish the previous driver's retired IOVA. Keep the
        // new mapping alive if clearing the register cannot be verified.
        let idle = match guard.read(0x88004) {
            Ok(idle) => idle,
            Err(error) => return Err(PascalFlushRetireFailure { error, owner: Some(self) }),
        };
        if idle == u32::MAX || (idle & 0xfff0_0000) == 0xbad0_0000 || idle & 4 != 0 {
            return Err(PascalFlushRetireFailure { error: -5, owner: Some(self) });
        }
        if let Err(error) = guard.write(FLUSH_ADDRESS_REGISTER, 0) {
            return Err(PascalFlushRetireFailure { error, owner: Some(self) });
        }
        match guard.read(FLUSH_ADDRESS_REGISTER) {
            Ok(0) => {}
            Ok(_) => return Err(PascalFlushRetireFailure { error: -5, owner: Some(self) }),
            Err(error) => return Err(PascalFlushRetireFailure { error, owner: Some(self) }),
        }
        // All device reachability checks above have succeeded. Let the one
        // owned DMA context retire its mapping, backing and PCI reference as a
        // single cleanup operation; a partial unmap must never be retried.
        if let Err(error) = unsafe { self.dma.force_close() } {
            return Err(PascalFlushRetireFailure {
                error: error.0,
                owner: Some(self),
            });
        }
        Ok(())
    }
}

/// `NV_PMC_ENABLE` (`0x200`): a bit **set** enables that block, a bit clear holds it in reset.
/// A pre-GSP session can do nothing while PFIFO (bit 8) or PGRAPH (bit 12) are clear: every PRI
/// read of the block answers the gated pattern (`NV_PFIFO_INTR` `0x0bad0da00`,
/// `NV_PGRAPH_STATUS` `0x0badf1201`), so `fifo::loadHost` and the BAR1/USERD bind never run and
/// `RS_ALLOC` of a Pascal GPFIFO channel answers `NV_ERR_NOT_SUPPORTED` (CUDA error 801).
/// Measured on Tesla P100 PCIe (10de:15f8) 2026-12-06: our bring-up sees `0x42002020` (PFIFO and
/// PGRAPH clear) while NVIDIA 580.196.07 idles at `0x1fecf1f1` (both set); with the latter value
/// `0x2100` reads `0x00000000` instead of `0xbad0da00`.
const PMC_ENABLE: u32 = 0x0000_0200;
const NOTE_LEGACY_PMC: u32 = 0x4c47_0009;
/// Blocks every pre-GSP session drives: PFIFO (host) and PGRAPH.
const PMC_ENABLE_HOST_GRAPHICS: u32 = (1 << 8) | (1 << 12);
/// Every block NVIDIA 580.196.07 leaves enabled on GP10x (measured idle value, see above).
const PMC_GOLDEN_GP10X: u32 = 0x1fec_f1f1;
const PFIFO_INTR_REG: u32 = 0x0000_2100;
const PGRAPH_STATUS_REG: u32 = 0x0040_0100;
const PRAMIN_WINDOW: u32 = 0x0000_1700;
const PRAMIN_APERTURE: u32 = 0x0070_0000;
/// Framebuffer sizes to try on a GP100 whose geometry registers answer 0. The largest
/// candidate that verifies is the size, so a 12 GiB part is never mistaken for 16 GiB.
const PASCAL_VRAM_CANDIDATE_GIB: [u64; 5] = [16, 12, 8, 6, 4];

/// A PRI read of a block that is powered down or does not answer.
#[inline]
fn pri_gated(value: u32) -> bool {
    value == u32::MAX || value >> 20 == 0xbad
}

/// Enable the blocks a pre-GSP session drives, and prove it by reading a register inside each
/// one. Fail bring-up instead of continuing onto a gated PFIFO.
#[inline(never)]
fn release_pre_gsp_resets(
    pci: *mut core::ffi::c_void,
    guard: &mut LockedGpuRegisters,
    timer: unsafe extern "C" fn(u32),
    golden: bool,
    gp100: bool,
) -> Result<(), i32> {
    crate::rmapi_engine::RS_PATH_FLAGS.fetch_or(16, core::sync::atomic::Ordering::Relaxed);
    let entry = guard.read(PMC_ENABLE).map_err(|_| -5)?;
    let want = entry | PMC_ENABLE_HOST_GRAPHICS | if golden { PMC_GOLDEN_GP10X } else { 0 };
    unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_PMC, entry) };
    let write_failed = if want != entry {
        guard.write(PMC_ENABLE, want).is_err()
    } else {
        false
    };
    unsafe { timer(1000) };
    let after = guard.read(PMC_ENABLE).map_err(|_| -5)?;
    // Measured on the P100 (2026-12-06, cycle grboot2): with PMC already at the stock
    // golden 0x1fecf1f1, `NV_PGRAPH_STATUS` still answers the gated pattern `0xbadf1201`.
    // Bits 8/12 in `NV_PMC_ENABLE` are necessary but not sufficient — a card left with
    // GR dark (earlier RS probes, runtime-suspend leftovers) needs the PGRAPH reset
    // cycle `boot_gp100_gr_nonsecure` performs, plus the FECS/GPCCS/BE force-clock
    // bits (`gr_golden.rs` ctxsw_reset). Same sequence, best effort, with readback
    // notes so a stuck GR is diagnosable instead of an opaque -5.
    let mut gr_reset_done = false;
    if golden && gp100 && pri_gated(guard.read(PGRAPH_STATUS_REG).unwrap_or(0xbadf_1201)) {
        unsafe {
            nv_rs_bringup_note(pci, NOTE_LEGACY_GR_RELEASE, 0);
        }
        // Notes: 1/2/3 = FECS/GPCCS/BE force-clk readbacks, 4 = PMC readback after the
        // PGRAPH reset cycle, 5 = PGRAPH_STATUS after, 0x5f = still gated (bring-up aborts).
        for (reg, note_id) in [
            (0x0040_988cu32, 1u32),
            (0x0041_a88cu32, 2),
            (0x0040_8a14u32, 3),
        ] {
            let v = guard.read(reg).unwrap_or(u32::MAX);
            let back = guard
                .write(reg, v | 0x10)
                .and_then(|()| guard.read(reg))
                .unwrap_or(u32::MAX);
            unsafe {
                nv_rs_bringup_note(pci, NOTE_LEGACY_GR_RELEASE, note_id);
                nv_rs_bringup_note(pci, NOTE_LEGACY_GR_RELEASE + 0x100, back);
            }
        }
        let pmc_now = guard.read(PMC_ENABLE).unwrap_or(entry);
        let _ = guard.write(PMC_ENABLE, pmc_now & !(1 << 12));
        unsafe { timer(20) };
        let _ = guard.write(PMC_ENABLE, pmc_now | (1 << 12));
        unsafe { timer(20) };
        gr_reset_done = true;
        let rb = guard.read(PMC_ENABLE).unwrap_or(0);
        let g = guard.read(PGRAPH_STATUS_REG).unwrap_or(u32::MAX);
        unsafe {
            nv_rs_bringup_note(pci, NOTE_LEGACY_GR_RELEASE + 1, rb);
            nv_rs_bringup_note(pci, NOTE_LEGACY_GR_RELEASE + 2, g);
        }
    }
    let host = guard.read(PFIFO_INTR_REG).map_err(|_| -5)?;
    let graph = guard.read(PGRAPH_STATUS_REG).map_err(|_| -5)?;
    unsafe {
        nv_rs_bringup_note(pci, NOTE_LEGACY_PMC + 1, after);
        nv_rs_bringup_note(pci, NOTE_LEGACY_PMC + 2, host);
        nv_rs_bringup_note(pci, NOTE_LEGACY_PMC + 3, graph);
        nv_rs_bringup_note(pci, NOTE_LEGACY_PMC + 4, write_failed as u32);
    }
    if write_failed
        || after & PMC_ENABLE_HOST_GRAPHICS != PMC_ENABLE_HOST_GRAPHICS
        || pri_gated(host)
        || pri_gated(graph)
    {
        unsafe {
            nv_rs_bringup_note(pci, NOTE_LEGACY_GR_RELEASE, 0x5f);
        }
        return Err(-5);
    }
    let _ = gr_reset_done;
    Ok(())
}

/// Verify one framebuffer physical page through the PRAMIN window: read it, write a marker,
/// read the marker back, restore it, read the restore back. `Err` means it is not framebuffer.
#[inline(never)]
fn pramin_verify_page(guard: &mut LockedGpuRegisters, phys: u64, marker: u32) -> Result<(), i32> {
    let saved = guard.read(PRAMIN_WINDOW).map_err(|_| -5)?;
    let window = (phys >> 16) as u32;
    let word = PRAMIN_APERTURE + (phys as u32 & 0xffff);
    let result = (|| -> Result<(), i32> {
        guard.write(PRAMIN_WINDOW, window).map_err(|_| -5)?;
        if guard.read(PRAMIN_WINDOW).map_err(|_| -5)? != window {
            return Err(-5);
        }
        let original = guard.read(word).map_err(|_| -5)?;
        if pri_gated(original) {
            return Err(-5);
        }
        guard.write(word, marker).map_err(|_| -5)?;
        if guard.read(word).map_err(|_| -5)? != marker {
            return Err(-5);
        }
        guard.write(word, original).map_err(|_| -5)?;
        if guard.read(word).map_err(|_| -5)? != original {
            return Err(-5);
        }
        Ok(())
    })();
    let _ = guard.write(PRAMIN_WINDOW, saved);
    result
}

/// GP100 HBM2 publishes no usable `NV_PFB_FBB_PER` (`0x100ce0` reads `0` on a Tesla P100 even
/// with NVIDIA 580.196.07 fully initialized, measured 2026-12-06) and the FBM block answers the
/// gated pattern, so measure the framebuffer: take the largest candidate whose top window page
/// and a page 4 MiB below it both verify as writable memory.
#[inline(never)]
fn pascal_probe_vram_bytes(
    pci: *mut core::ffi::c_void,
    guard: &mut LockedGpuRegisters,
) -> Option<u64> {
    const MIB: u64 = 1 << 20;
    let mut found = None;
    let mut failure = 0u32;
    for gib in PASCAL_VRAM_CANDIDATE_GIB {
        let top = gib * 1024 * MIB;
        let probe = pramin_verify_page(guard, top - 4096, 0x4e56_5200 + gib as u32).and_then(
            |_| pramin_verify_page(guard, top - 5 * MIB, 0x4e56_5280 + gib as u32),
        );
        match probe {
            Ok(()) => {
                found = Some(top);
                break;
            }
            Err(_) => failure = gib as u32,
        }
    }
    unsafe {
        nv_rs_bringup_note(pci, 0x4c47_00fe, (found.unwrap_or(0) >> 20) as u32);
        nv_rs_bringup_note(pci, 0x4c47_00ff, failure);
    }
    found
}

#[inline(never)]
fn boot_maxwell_pascal_pre_gsp_inner(
    lease: &GpuLease,
    profile: &'static nv_rs_core::gpu::legacy_hal::chip::ChipProfile,
    level: u32,
    runtime: bool,
) -> Result<(), i32> {
    use nv_rs_core::gpu::legacy_hal::{mmu_v2_pascal, pre_gsp_boot, MmioOp};

    let pci = lease.pci_token();
    unsafe {
        unsafe extern "C" {
            fn nv_rs_pci_bus_master(pci: *mut core::ffi::c_void, enable: bool) -> i32;
        }
        let _ = nv_rs_pci_bus_master(pci, true);
        open_trace_note(pci, 0x06);
        nv_rs_bringup_note(pci, NOTE_LEGACY_CHIP, profile.hal_index);
        nv_rs_bringup_note(pci, NOTE_LEGACY_STAGE, 1);
    }
    if level == 0 {
        return Err(-95);
    }
    // Load the Maxwell/Pascal pre-GSP firmware pack (gm20x.fw / gp100.fw / gp10x.fw) in
    // sleepable context before locking BAR0 register I/O.
    let legacy_fw = unsafe { LoadedPack::request_legacy(pci, profile.id) };
    match &legacy_fw {
        Ok(loaded) => {
            let count = loaded.pack().map(|p| p.len()).unwrap_or(0);
            unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_FW, count) };
        }
        Err(_) => {
            unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_FW, 0) };
        }
    }

    let mut guard = unsafe { lease.lock_register_io() }?;
    // 00. Nothing behind PFIFO, PTIMER or PGRAPH answers until those blocks leave reset, and
    //     every step below (BAR1/USERD bind, PRAMIN, the engine pool) depends on them.
    #[cfg(not(nv_rs_edu_guest))]
    if runtime && profile.id.is_pascal() {
        release_pre_gsp_resets(
            pci,
            &mut guard,
            nv_rs_os_busy_us,
            matches!(
                profile.id,
                nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp100
                    | nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp104
            ),
            profile.id == nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp100,
        )?;
    }


    // 0. 3-tier VRAM sizing (Maxwell: per-FBPA CSTATUS sum of `_nv043986rm`/`_nv043987rm`,
    //    Pascal `0x100ce0` bitfield; stock uses `_nv041679rm` from GP102, GP100 takes `_nv043987rm`),
    //    NV_PMC_ENABLE (0x200) & NV_PTOP_DEVICE_INFO (0x22700, _nv028142rm) runlist discovery.
    let family = if profile.id.is_pascal() {
        nv_rs_core::gpu::chip_arch::ArchFamily::Pascal
    } else if profile.id.is_maxwell_gen1() {
        // GM107/GM108 (HAL 0x18/0x19) take `_nv043986rm`; `hal_index <= 1` never matched (#245).
        nv_rs_core::gpu::chip_arch::ArchFamily::Maxwell1
    } else {
        nv_rs_core::gpu::chip_arch::ArchFamily::Maxwell2
    };
    #[cfg(nv_rs_edu_guest)]
    let posted_vram = None;
    #[cfg(not(nv_rs_edu_guest))]
    let posted_vram = if runtime && profile.id == nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp104 {
        crate::devinit_bringup::gp104_runtime_vram(&mut guard, lease.device()?, &legacy_fw)?
    } else {
        None
    };
    // GP100 HBM2 geometry registers answer 0, so measure the framebuffer instead of assuming a
    // size. Without a probed size `init_pascal_userd_bar1` is skipped, `live_pascal_userd()`
    // stays None, and every `RS_ALLOC` of a Pascal GPFIFO channel answers
    // `NV_ERR_NOT_SUPPORTED` (CUDA error 801).
    #[cfg(not(nv_rs_edu_guest))]
    let measured_vram = {
        if runtime && profile.id == nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp100 {
            pascal_probe_vram_bytes(pci, &mut guard)
        } else {
            None
        }
    };
    #[cfg(nv_rs_edu_guest)]
    let measured_vram: Option<u64> = None;
    let probed_vram_bytes = posted_vram.or_else(|| {
        nv_rs_core::mmu::vram::read_vram_bytes_for_family(family, |reg| guard.read(reg).ok())
    })
    // GP100 answers 0 in every geometry register (`0x100ce0`, CSTATUS, `0x22700`), so the
    // register read gives nothing there and the measured size is the only value available.
    .or(measured_vram);
    // Capacity admission precedes every dependent hardware setup (PCIe and HBM
    // restore/tune below): a cold GP100 with no physical probe fails here with
    // -5 before any NEW obligation is created. Pre-existing retained state is
    // not orphaned: a pending HBM/GDDR5X baseline stays owned by the lease and
    // is retried on the next open, and the wrapper-owned flush page is retired
    // or retained by its own path - this early return does not claim complete
    // initial hardware quiescence. The configured vram_limit_mb clamp is
    // applied after admission, so a probed board with a small administrative
    // limit stays admitted and is clamped, never rejected.
    let probed = probed_vram_bytes.is_some();
    let vram_bytes = match nv_rs_core::mmu::vram::legacy_runtime_capacity(
        profile.id,
        probed,
        probed_vram_bytes.unwrap_or(0),
        effective_vram_limit_mb(pci),
    ) {
        Some(bytes) => bytes,
        None => {
            // No NEW obligation exists yet, but a retained HBM baseline from
            // an earlier session still belongs to this board: attempt its
            // restore so repeated failed opens cannot leave it dangling.
            // Tuning and initialization stay refused.
            if profile.id == nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp100 {
                if let Some(pending) = lease.gp100_hbm_baseline() {
                    if restore_gp100_hbm_baseline(pci, &mut guard, pending) {
                        lease.clear_gp100_hbm_baseline();
                    }
                }
            }
            return Err(-5);
        }
    };
    // USERD-BAR1 eligibility keeps the base semantics for every legacy chip
    // (physically probed and clamped to at least 256 MiB); it is deliberately
    // independent of the GP100 admission gate above.
    // USERD eligibility uses the base pre-promotion computation: the
    // probed value (or the absent-probe fallback) clamped by the limit.
    // A small measured probe must NOT be promoted by the RM fallback when
    // deciding whether USERD BAR1 setup may run.
    let eligible_bytes = nv_rs_core::mmu::vram::clamp_vram_bytes(
        probed_vram_bytes.unwrap_or(16 * 1024 * 1024 * 1024),
        effective_vram_limit_mb(pci),
    );
    let userd_eligible =
        nv_rs_core::mmu::vram::legacy_userd_eligible(probed_vram_bytes.is_some(), eligible_bytes);
    // Opt-in PCIe link-speed override (Gen1->Gen2/Gen3 for P104-100/P106-100/CMP 100-100, #168).
    let _ = apply_opt_in_pcie_gen_override(
        pci,
        &mut guard,
        nv_rs_core::gpu::pcie_bif::PcieSpeed::Gen3,
        |us| unsafe { nv_rs_os_busy_us(us) },
    );
    // Opt-in GP100 (Tesla P100 / CMP 100-100) HBM2 clock override (default 0=stock, #1 #170).
    // Any pending baseline from an earlier failed restore or unverified tune lives in `KernelGpu`
    // (outliving this call) and MUST be restored before any new tuning or ACR/FECS bring-up.
    if profile.id == nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp100 {
        if let Some(pending) = lease.gp100_hbm_baseline() {
            if restore_gp100_hbm_baseline(pci, &mut guard, pending) {
                lease.clear_gp100_hbm_baseline();
            } else {
                return Err(-5);
            }
        }
        if !lease.reserve_gp100_hbm_slot() {
            // Retained baseline table full: leave GP100 at stock rather than tuning without recovery storage.
        } else {
            match apply_opt_in_gp100_hbm(pci, &mut guard) {
                Gp100HbmTuneOutcome::Unchanged => {
                    lease.release_unused_gp100_hbm_slot();
                }
                Gp100HbmTuneOutcome::Tuned { baseline } => {
                    lease.record_gp100_hbm_baseline(baseline);
                }
                Gp100HbmTuneOutcome::FailedUnverified { baseline } => {
                    lease.record_gp100_hbm_baseline(baseline);
                    if restore_gp100_hbm_baseline(pci, &mut guard, baseline) {
                        lease.clear_gp100_hbm_baseline();
                    }
                    return Err(-5);
                }
            }
        }
    }
    // Opt-in Pascal GP102/GP104 GDDR5X runtime memory-timing tightening (#171).
    // Any pending baseline from an earlier failed restore or failed rollback lives in
    // `RETAINED_GDDR5X_BASELINES` (outliving this call) and MUST be restored before any
    // new tuning or ACR/FECS bring-up.
    if profile.id.is_pascal() {
        if let Some(pending) = load_retained_gddr5x_baseline(pci) {
            if nv_rs_core::gpu::gddr5x_timings::restore_baseline(&mut guard, &pending).is_ok() {
                clear_retained_gddr5x_baseline(pci);
            } else {
                return Err(-5);
            }
        }
        match apply_opt_in_gddr5x_timings(pci, &mut guard) {
            Gddr5xApplyOutcome::Unchanged => {}
            Gddr5xApplyOutcome::Applied(snap) => {
                retain_gddr5x_baseline(pci, snap);
            }
            Gddr5xApplyOutcome::RollbackFailed(snap) => {
                retain_gddr5x_baseline(pci, snap);
                if nv_rs_core::gpu::gddr5x_timings::restore_baseline(&mut guard, &snap).is_ok() {
                    clear_retained_gddr5x_baseline(pci);
                }
                return Err(-5);
            }
        }
    }

    let init_res: Result<(u64, Option<Gp100NetlistAlloc>), i32> = (|| {
        let _pmc_enable = guard.read(0x0000_0200).unwrap_or(0);
        let _ptop = pre_gsp_boot::parse_ptop_device_info(|reg| guard.read(reg).ok());
        // GP100 GR boot results (set in the ACR arm's `boot_gp100_gr_nonsecure` call).
        let mut gp100_ctx_size: Option<u64> = None;
        let mut gp100_netlist: Option<Gp100NetlistAlloc> = None;
        // 1. ACR bootstrap plan (`_nv016915rm` GM10X unsupported, `_nv016827rm` GM20X PMU,
        //    `_nv016828rm` GP100 PMU, `_nv016888rm` GP102..GP108 SEC2) + WPR1 bounds query
        //    + live HS Falcon ACR execution when the extracted firmware pack is installed.
        match pre_gsp_boot::acr_bootstrap_plan(profile.id) {
            Ok(plan) => {
                unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_ACR, plan.falcon_base) };
                let wpr_ops = pre_gsp_boot::encode_wpr_query_mmio();
                let _ = exec_legacy_mmio_ops(&mut guard, &wpr_ops)?;
                if let Ok(loaded) = &legacy_fw {
                    if let Ok(pack) = loaded.pack() {
                        if let Ok(mb0) = run_legacy_acr_hs_falcon(
                            &mut guard,
                            &pack,
                            profile.id,
                            plan.falcon_base,
                        ) {
                            unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_ACR_MB0, mb0) };
                        }
                    }
                }
                // GP100: non-secure FECS/GPCCS GR boot from the netlist image `0x1147e20`
                // in `gp100.fw` (PR #645 GM107 recipe). The GR context switch that clears
                // the runlist-0 PENDING bit is executed by FECS, so without this the
                // primary-context retain hangs; the boot also discovers the golden context
                // size directly via the method `0x10` mailbox. Non-fatal: on failure step 4
                // falls back to the legacy mailbox probe and the synthetic context size.
                if profile.id == nv_rs_core::gpu::legacy_hal::chip::ChipId::Gp100 {
                    if let Ok(loaded) = &legacy_fw {
                        if let Ok(pack) = loaded.pack() {
                            match boot_gp100_gr_nonsecure(&mut guard, pci, &pack) {
                                Ok((sz, alloc)) => {
                                    gp100_ctx_size = Some(sz);
                                    gp100_netlist = Some(alloc);
                                }
                                Err(err) => unsafe {
                                    nv_rs_bringup_note(pci, NOTE_LEGACY_GR_BOOT, err.unsigned_abs())
                                },
                            }
                        }
                    }
                }
            }
            Err(_) => {
                // GM107/GM108: ACR not supported (`0x56`), proceed cleanly without ACR.
                unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_ACR, 0) };
            }
        }

        // 2. PMU PRI engine reset (`_nv052252rm` on GP102..GP108: `0x10a3c0` + 10 readbacks).
        if profile.pmu_pri_reset {
            let mut pmu_ops = [MmioOp::Read32 { reg: 0 }; 11];
            if let Ok(n) = pre_gsp_boot::pmu_pri_reset_mmio(profile.id, false, &mut pmu_ops) {
                let _ = exec_legacy_mmio_ops(&mut guard, &pmu_ops[..n])?;
            }
        }

        // 3. Pascal `0xb069` single-queue replayable fault interrupt (`_nv040696rm`: `0x160 = 0x200`).
        if profile.id.is_pascal() {
            if let Ok(op) =
                mmu_v2_pascal::fault_intr_mmio(mmu_v2_pascal::PASCAL_FAULT_QUEUE_REPLAYABLE, true)
            {
                let _ = exec_legacy_mmio_ops(&mut guard, &[op])?;
            }
        }

        // 4. FECS golden context size discovery. When the GP100 GR boot above brought
        //    FECS up, `boot_gp100_gr_nonsecure` already discovered the size via the method
        //    `0x10` mailbox; otherwise fall back to the legacy mailbox push (which times
        //    out on a dead FECS) and finally to the synthetic 0x18_0000.
        let main_ctx_size = match gp100_ctx_size {
            Some(sz) => sz,
            None => {
                let fecs_ops = pre_gsp_boot::fecs_method_push_mmio(
                    pre_gsp_boot::FECS_METHOD_DISCOVER_IMAGE_SIZE,
                    0,
                );
                let fecs_size = exec_legacy_mmio_ops(&mut guard, &fecs_ops)?;
                if fecs_size >= 0x1000
                    && fecs_size != u32::MAX
                    && (fecs_size & 0xffff_0000) != 0xbadf_0000
                {
                    // Trigger golden GR context save via FECS when FECS responded.
                    let save_ops = pre_gsp_boot::fecs_method_push_mmio(
                        pre_gsp_boot::FECS_METHOD_GOLDEN_IMAGE_SAVE,
                        0,
                    );
                    let _ = exec_legacy_mmio_ops(&mut guard, &save_ops);
                    u64::from(fecs_size)
                } else {
                    0x18_0000
                }
            }
        };
        unsafe {
            nv_rs_bringup_note(pci, NOTE_LEGACY_FECS_SZ, main_ctx_size as u32);
            nv_rs_bringup_note(pci, NOTE_LEGACY_STAGE, 2);
        }
        Ok((main_ctx_size, gp100_netlist))
    })();
    let (main_ctx_size, gp100_netlist) = match init_res {
        Ok(res) => res,
        Err(err) => {
            if let Some(base) = lease.gp100_hbm_baseline() {
                if restore_gp100_hbm_baseline(pci, &mut guard, base) {
                    lease.clear_gp100_hbm_baseline();
                }
            }
            if let Some(snap) = load_retained_gddr5x_baseline(pci) {
                if nv_rs_core::gpu::gddr5x_timings::restore_baseline(&mut guard, &snap).is_ok() {
                    clear_retained_gddr5x_baseline(pci);
                }
            }
            return Err(err);
        }
    };
    // The GP100 netlist allocation is only needed during boot (topology/golden-region
    // plumbing lands later); release the clock-store scratch right away.
    drop(gp100_netlist);

    drop(guard);

    #[cfg(not(nv_rs_edu_guest))]
    if runtime {
        unsafe extern "C" {
            fn nv_rs_runtime_park_wait(pci: *mut core::ffi::c_void) -> i32;
            fn nv_rs_runtime_gr_reset_complete(pci: *mut core::ffi::c_void, rc: i32);
            fn nv_rs_runtime_hshub_complete(pci: *mut core::ffi::c_void, rc: i32);
        }
        unsafe {
            // `nv_rs_runtime_park_wait` drops the RM API lock while parked and takes it
            // again at stop, so the caller must own it across activate, park and
            // deactivate, as the GV100 path (`ApiGuard`) and `ga10x::open` do. Without
            // it this thread exits holding the lock and the next remove deadlocks.
            let _api = ApiGuard::acquire();
            crate::rmapi_node::activate_legacy_runtime(
                pci,
                profile,
                main_ctx_size,
                vram_bytes,
                userd_eligible,
            )?;
            crate::rmapi_node::update_live_telemetry(pci, 0, None, None, None);
            nv_rs_bringup_note(pci, NOTE_LEGACY_STAGE, 3);
            loop {
                match nv_rs_runtime_park_wait(pci) {
                    0 => break,
                    1 => nv_rs_runtime_gr_reset_complete(pci, -95),
                    2 => crate::rmapi_node::update_live_telemetry(pci, 0, None, None, None),
                    3 => nv_rs_runtime_hshub_complete(pci, -95),
                    _ => break,
                }
            }
            let mut restore_err: Option<i32> = None;
            if profile.id.is_pascal() {
                match lease.lock_register_io() {
                    Ok(mut g) => {
                        if let Some(base) = lease.gp100_hbm_baseline() {
                            if restore_gp100_hbm_baseline(pci, &mut g, base) {
                                lease.clear_gp100_hbm_baseline();
                            } else {
                                restore_err = Some(-5);
                            }
                        }
                        if let Some(snap) = load_retained_gddr5x_baseline(pci) {
                            if nv_rs_core::gpu::gddr5x_timings::restore_baseline(&mut g, &snap)
                                .is_ok()
                            {
                                clear_retained_gddr5x_baseline(pci);
                            } else if restore_err.is_none() {
                                restore_err = Some(-5);
                            }
                        }
                        if let Ok(op) = mmu_v2_pascal::fault_intr_mmio(
                            mmu_v2_pascal::PASCAL_FAULT_QUEUE_REPLAYABLE,
                            false,
                        ) {
                            let _ = exec_legacy_mmio_ops(&mut g, &[op]);
                        }
                    }
                    Err(err) => {
                        if lease.gp100_hbm_baseline().is_some() {
                            nv_rs_bringup_note(pci, NOTE_LEGACY_HBM_LOCK_FAIL, err as u32);
                            restore_err = Some(err);
                        }
                        if load_retained_gddr5x_baseline(pci).is_some() && restore_err.is_none() {
                            restore_err = Some(err);
                        }
                    }
                }
            }
            crate::rmapi_node::deactivate_runtime(pci);
            return match restore_err {
                Some(err) => Err(err),
                None => Ok(()),
            };
        }
    }

    let mut restore_err: Option<i32> = None;
    let has_gp100_hbm = lease.gp100_hbm_baseline().is_some();
    let has_gddr5x = load_retained_gddr5x_baseline(pci).is_some();
    if has_gp100_hbm || has_gddr5x {
        match unsafe { lease.lock_register_io() } {
            Ok(mut g) => {
                if let Some(base) = lease.gp100_hbm_baseline() {
                    if restore_gp100_hbm_baseline(pci, &mut g, base) {
                        lease.clear_gp100_hbm_baseline();
                    } else {
                        restore_err = Some(-5);
                    }
                }
                if let Some(snap) = load_retained_gddr5x_baseline(pci) {
                    if nv_rs_core::gpu::gddr5x_timings::restore_baseline(&mut g, &snap).is_ok() {
                        clear_retained_gddr5x_baseline(pci);
                    } else if restore_err.is_none() {
                        restore_err = Some(-5);
                    }
                }
            }
            Err(err) => {
                if has_gp100_hbm {
                    unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_HBM_LOCK_FAIL, err as u32) };
                }
                restore_err = Some(err);
            }
        }
    }

    if let Some(err) = restore_err {
        Err(err)
    } else if runtime {
        Ok(())
    } else {
        Err(-95)
    }
}

/// Resolves the effective opt-in downward VRAM ceiling (MiB) for `pci`, honoring
/// per-BDF `vram_limit_mb_map` overrides over the global `vram_limit_mb` (#174).
/// Kept `#[inline(never)]` so the 256-byte map buffer stays out of caller frames.
#[inline(never)]
pub(crate) fn effective_vram_limit_mb(pci: *mut core::ffi::c_void) -> u32 {
    let global = unsafe { nv_rs_vram_limit_mb() };
    let mut map_buf = core::mem::MaybeUninit::<[u8; 256]>::uninit();
    let map_len =
        unsafe { nv_rs_vram_limit_mb_map_copy(map_buf.as_mut_ptr().cast::<u8>(), 256) }.min(256);
    if map_len == 0 {
        return global;
    }
    let mut dom = 0u16;
    let mut bus = 0u8;
    let mut dev = 0u8;
    let mut func = 0u8;
    if unsafe { nv_rs_pci_bdf(pci, &mut dom, &mut bus, &mut dev, &mut func) } {
        let slice = unsafe { core::slice::from_raw_parts(map_buf.as_ptr().cast::<u8>(), map_len) };
        nv_rs_core::mmu::vram::effective_vram_limit_mb_for_bdf(global, slice, dom, bus, dev, func)
    } else {
        global
    }
}

enum Gp100HbmTuneOutcome {
    Unchanged,
    Tuned {
        baseline: nv_rs_core::gpu::hbm_clock::HbmCoeff,
    },
    FailedUnverified {
        baseline: nv_rs_core::gpu::hbm_clock::HbmCoeff,
    },
}

#[inline(never)]
fn restore_gp100_hbm_baseline(
    pci: *mut core::ffi::c_void,
    guard: &mut LockedGpuRegisters,
    base: nv_rs_core::gpu::hbm_clock::HbmCoeff,
) -> bool {
    let ok = nv_rs_core::gpu::hbm_clock::restore_hbm_for_profile(
        guard,
        &nv_rs_core::gpu::hbm_clock::PROFILE_GP100,
        base,
        |us| unsafe { nv_rs_os_busy_us(us) },
    );
    if !ok {
        unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_HBM_RESTORE_FAIL, base.0) };
    }
    ok
}

/// Applies opt-in GP100 (Tesla P100 / CMP 100-100) HBM2 clock override (#1, #170).
/// Kept `#[inline(never)]` so the 256-byte BDF map buffer stays out of the caller's frame.
#[inline(never)]
fn apply_opt_in_gp100_hbm(
    pci: *mut core::ffi::c_void,
    guard: &mut LockedGpuRegisters,
) -> Gp100HbmTuneOutcome {
    use nv_rs_core::gpu::hbm_clock::{
        effective_hbm_ndiv_for_bdf, set_hbm_ndiv_for_profile, HbmArch, HbmUnlockStatus,
        PROFILE_GP100,
    };
    let global_ndiv = unsafe { nv_rs_p100_hbm_ndiv() };
    let mut map_buf = core::mem::MaybeUninit::<[u8; 256]>::uninit();
    let map_len =
        unsafe { nv_rs_p100_hbm_ndiv_map_copy(map_buf.as_mut_ptr().cast::<u8>(), 256) }.min(256);
    let mut dom = 0u16;
    let mut bus = 0u8;
    let mut dev = 0u8;
    let mut func = 0u8;
    let target = if map_len > 0
        && unsafe { nv_rs_pci_bdf(pci, &mut dom, &mut bus, &mut dev, &mut func) }
    {
        let slice = unsafe { core::slice::from_raw_parts(map_buf.as_ptr().cast::<u8>(), map_len) };
        effective_hbm_ndiv_for_bdf(global_ndiv, slice, dom, bus, dev, func)
    } else if global_ndiv > u32::from(u8::MAX) {
        u8::MAX
    } else {
        global_ndiv as u8
    };
    if target == 0 {
        return Gp100HbmTuneOutcome::Unchanged;
    }
    match set_hbm_ndiv_for_profile(guard, &PROFILE_GP100, target, |us| unsafe {
        nv_rs_os_busy_us(us);
    }) {
        HbmUnlockStatus::Unlocked { from, to, lock_us } => {
            unsafe {
                nv_rs_hbm_clock_arch_log(
                    HbmArch::Gp100.log_id(),
                    PROFILE_GP100.coeff_khz(from),
                    PROFILE_GP100.coeff_khz(to),
                    u32::from(from.ndiv()),
                    u32::from(to.ndiv()),
                    lock_us,
                );
            }
            Gp100HbmTuneOutcome::Tuned { baseline: from }
        }
        HbmUnlockStatus::FailedUnverified { from } => {
            unsafe { nv_rs_bringup_note(pci, NOTE_LEGACY_HBM_RESTORE_FAIL, from.0) };
            Gp100HbmTuneOutcome::FailedUnverified { baseline: from }
        }
        _ => Gp100HbmTuneOutcome::Unchanged,
    }
}

struct RetainedGddr5xBaseline {
    bdf_key: core::sync::atomic::AtomicU64,
    boot0: core::sync::atomic::AtomicU32,
    config3: core::sync::atomic::AtomicU32,
    config4: core::sync::atomic::AtomicU32,
}

#[allow(clippy::declare_interior_mutable_const)]
const EMPTY_RETAINED_GDDR5X: RetainedGddr5xBaseline = RetainedGddr5xBaseline {
    bdf_key: core::sync::atomic::AtomicU64::new(0),
    boot0: core::sync::atomic::AtomicU32::new(0),
    config3: core::sync::atomic::AtomicU32::new(0),
    config4: core::sync::atomic::AtomicU32::new(0),
};

static RETAINED_GDDR5X_BASELINES: [RetainedGddr5xBaseline; 16] = [EMPTY_RETAINED_GDDR5X; 16];

fn gddr5x_pci_key(pci: *mut core::ffi::c_void) -> u64 {
    let mut dom = 0u16;
    let mut bus = 0u8;
    let mut dev = 0u8;
    let mut func = 0u8;
    if unsafe { nv_rs_pci_bdf(pci, &mut dom, &mut bus, &mut dev, &mut func) } {
        (1u64 << 63)
            | (u64::from(dom) << 16)
            | (u64::from(bus) << 8)
            | (u64::from(dev) << 3)
            | u64::from(func)
    } else {
        (1u64 << 62) | (pci as usize as u64)
    }
}

fn retain_gddr5x_baseline(
    pci: *mut core::ffi::c_void,
    snap: nv_rs_core::gpu::gddr5x_timings::Gddr5xTimingSnapshot,
) {
    use core::sync::atomic::Ordering;
    let key = gddr5x_pci_key(pci);
    for slot in RETAINED_GDDR5X_BASELINES.iter() {
        if slot.bdf_key.load(Ordering::Acquire) == key {
            // Preserve the original factory snapshot if already retained.
            return;
        }
    }
    for slot in RETAINED_GDDR5X_BASELINES.iter() {
        if slot
            .bdf_key
            .compare_exchange(0, key, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            slot.boot0.store(snap.boot0, Ordering::Release);
            slot.config3.store(snap.config3, Ordering::Release);
            slot.config4.store(snap.config4, Ordering::Release);
            return;
        }
    }
}

fn load_retained_gddr5x_baseline(
    pci: *mut core::ffi::c_void,
) -> Option<nv_rs_core::gpu::gddr5x_timings::Gddr5xTimingSnapshot> {
    use core::sync::atomic::Ordering;
    let key = gddr5x_pci_key(pci);
    for slot in RETAINED_GDDR5X_BASELINES.iter() {
        if slot.bdf_key.load(Ordering::Acquire) == key {
            let boot0 = slot.boot0.load(Ordering::Acquire);
            if boot0 == 0 {
                return None;
            }
            return Some(nv_rs_core::gpu::gddr5x_timings::Gddr5xTimingSnapshot {
                boot0,
                fbio_broadcast: 0,
                timing1_refresh: 0,
                config0: 0,
                config1: 0,
                config2: 0,
                config3: slot.config3.load(Ordering::Acquire),
                config4: slot.config4.load(Ordering::Acquire),
            });
        }
    }
    None
}

fn clear_retained_gddr5x_baseline(pci: *mut core::ffi::c_void) {
    use core::sync::atomic::Ordering;
    let key = gddr5x_pci_key(pci);
    for slot in RETAINED_GDDR5X_BASELINES.iter() {
        if slot.bdf_key.load(Ordering::Acquire) == key {
            slot.boot0.store(0, Ordering::Release);
            slot.config3.store(0, Ordering::Release);
            slot.config4.store(0, Ordering::Release);
            slot.bdf_key.store(0, Ordering::Release);
            return;
        }
    }
}

enum Gddr5xApplyOutcome {
    Unchanged,
    Applied(nv_rs_core::gpu::gddr5x_timings::Gddr5xTimingSnapshot),
    RollbackFailed(nv_rs_core::gpu::gddr5x_timings::Gddr5xTimingSnapshot),
}

/// Applies opt-in Pascal GP102/GP104 GDDR5X runtime memory timings (#171).
/// Kept `#[inline(never)]` so the 256-byte BDF map buffer stays out of the caller's frame.
#[inline(never)]
fn apply_opt_in_gddr5x_timings(
    pci: *mut core::ffi::c_void,
    guard: &mut LockedGpuRegisters,
) -> Gddr5xApplyOutcome {
    use nv_rs_core::gpu::gddr5x_timings::{
        Gddr5xTimingError, Gddr5xTimingProfile, apply_profile, effective_profile_for_bdf,
    };
    let global_raw = unsafe { nv_rs_gddr5x_timing_profile() };
    let mut map_buf = core::mem::MaybeUninit::<[u8; 256]>::uninit();
    let map_len = unsafe { nv_rs_gddr5x_timing_map_copy(map_buf.as_mut_ptr().cast::<u8>(), 256) }
        .min(256);
    let mut dom = 0u16;
    let mut bus = 0u8;
    let mut dev = 0u8;
    let mut func = 0u8;
    let target = if map_len > 0
        && unsafe { nv_rs_pci_bdf(pci, &mut dom, &mut bus, &mut dev, &mut func) }
    {
        let map_slice = unsafe { core::slice::from_raw_parts(map_buf.as_ptr().cast::<u8>(), map_len) };
        effective_profile_for_bdf(global_raw, map_slice, dom, bus, dev, func)
    } else {
        Gddr5xTimingProfile::from_raw(global_raw).unwrap_or(Gddr5xTimingProfile::Stock)
    };
    if target == Gddr5xTimingProfile::Stock {
        return Gddr5xApplyOutcome::Unchanged;
    }
    match apply_profile(guard, target) {
        Ok(outcome) => {
            unsafe {
                nv_rs_gddr5x_timing_log(
                    outcome.profile.as_u32(),
                    u32::from(outcome.from_t0),
                    u32::from(outcome.to_t0),
                    u32::from(outcome.from_t1),
                    u32::from(outcome.to_t1),
                );
            }
            Gddr5xApplyOutcome::Applied(outcome.snapshot)
        }
        Err(Gddr5xTimingError::RollbackFailed { baseline }) => {
            Gddr5xApplyOutcome::RollbackFailed(baseline)
        }
        Err(_) => Gddr5xApplyOutcome::Unchanged,
    }
}

/// Resolves `(runtime_engines, bringup_level)` uniformly across GSP-RM, Maxwell/Pascal,
/// and GV100 bring-up: an explicit `bringup=N` (`N > 0`) diagnostic staging request always
/// takes precedence over the default `runtime_engines=1` runtime mode.
#[inline]
unsafe fn resolve_bringup_mode() -> (bool, u32) {
    let bringup_req = unsafe { nv_rs_bringup_level() };
    let runtime = if bringup_req > 0 {
        false
    } else {
        unsafe { nv_rs_runtime_engines() }
    };
    let level = if runtime { 9 } else { bringup_req };
    (runtime, level)
}

/// Emit an open-path trace step (note `0x4c4700f0`) when the `open_trace`
/// module parameter is enabled. Used to time the sequence between the
/// device-node open and the first legacy bring-up note.
fn open_trace_note(pci: *mut core::ffi::c_void, step: u32) {
    if unsafe { nv_rs_open_trace_enabled() } != 0 {
        unsafe { nv_rs_bringup_note(pci, 0x4c47_00f0, step) };
    }
}

/// # Safety
/// A published owner serializes device-node access against destruction of
/// the key storage. This entry runs in sleepable VFS context.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gpu_first_open(key: *const gpu_registry::Key) -> i32 {
    unsafe {
        if key.is_null()
            || !(key as usize).is_multiple_of(core::mem::align_of::<gpu_registry::Key>())
        {
            return -22;
        }
        let result: Result<(), i32> = (|| {
            let lease = gpu_registry::acquire(key.read())?;
            open_trace_note(lease.pci_token(), 0x02);
            lease.with_open_power(|| {
                open_trace_note(lease.pci_token(), 0x03);
                // Detect architecture from (PMC_BOOT_0, PMC_BOOT_42):
                // - Turing / Ampere / Ada / Hopper / Blackwell -> GSP-RM firmware loader & live RPC session.
                // - Maxwell (GM107-GM206) / Pascal (GP100-GP108) -> pre-GSP legacy_hal bring-up & runtime.
                // - Volta (GV100) -> existing pre-GSP faithful first-open path (100% unchanged).
                let boot = lease.boot()?;
                open_trace_note(lease.pci_token(), 0x04);
                let boot_id =
                    nv_rs_core::gpu::chip_arch::BootId::from_pmc_boot(boot.boot0, boot.boot42);
                if crate::gsp_bringup::is_gsp_rm_arch(&boot_id) {
                    // A GSP-RM card has no pre-GSP stage path, and that path's entry
                    // is the only cold-open caller of the inventory, so record the
                    // read-only registers here. The inventory describes the card,
                    // not the level: `boot_gsp_rm` returns at its level-0 gate
                    // before any other read. No write is made and no GSP register
                    // state is touched. The GV100 firmware container probe stays on
                    // the pre-GSP path, where that container is the one consumed.
                    if nv_rs_hardware_inventory() {
                        log_register_inventory(&lease)?;
                    }
                    let (_runtime, level) = resolve_bringup_mode();
                    return crate::gsp_bringup::boot_gsp_rm(&lease, boot_id, level);
                }
                if let Some(legacy_profile) =
                    nv_rs_core::gpu::legacy_hal::chip::profile_for_pmc_boot(boot.boot0, boot.boot42)
                {
                    open_trace_note(lease.pci_token(), 0x05);
                    let (runtime, level) = resolve_bringup_mode();
                    return boot_maxwell_pascal_pre_gsp(&lease, legacy_profile, level, runtime);
                }
                let (pci_token, _irq) = {
                    let mut guard = lease.lock_register_io()?;
                    let pci_token = guard.pci_token();
                    device_software::admit_cold_irq(&lease, &mut guard)?;
                    let irq = ColdRegistration::register(&mut guard)?;
                    #[cfg(nv_rs_edu_guest)]
                    if vm_verify_open_irq(guard.pci_token(), irq.mode()) != 0 {
                        return Err(-5);
                    }
                    (pci_token, irq)
                };
                #[cfg(not(nv_rs_edu_guest))]
                struct ColdIrqPublish(*mut core::ffi::c_void);
                #[cfg(not(nv_rs_edu_guest))]
                impl Drop for ColdIrqPublish {
                    fn drop(&mut self) {
                        crate::rmapi_engine::set_cold_irq_handle(self.0, core::ptr::null_mut());
                    }
                }
                #[cfg(not(nv_rs_edu_guest))]
                crate::rmapi_engine::set_cold_irq_handle(pci_token, _irq.raw_ptr());
                #[cfg(not(nv_rs_edu_guest))]
                let _irq_pub = ColdIrqPublish(pci_token);
                runtime_threads::with(|registry| {
                    let mut services = ThreadServices::new(UnavailableDiagnostics);
                    let mut current = registry
                        .enter(
                            nv_rs_core::gpu::thread_timeout::NODE_DEVICE_INIT,
                            nv_rs_gpu_first_open as *const () as u64,
                            &mut services,
                        )
                        .map_err(status_errno)?
                        .ok_or(-95)?;
                    let _api = ApiGuard::acquire();
                    let mut guard = lease.lock_register_io()?;
                    #[cfg(nv_rs_edu_guest)]
                    let prepared = device_software::prepare_edu(&lease, &mut guard);
                    #[cfg(not(nv_rs_edu_guest))]
                    let prepared = device_software::prepare(&lease, &mut guard);
                    prepared.map_err(|error| error.kernel)?;
                    configure_timeout_with(&lease, &mut guard, |owner, view| {
                        if !core::ptr::eq(owner, current.registry()) {
                            return Err(-19);
                        }
                        initialize_timeout(view, &mut current, &mut services)
                    })?;
                    drop(guard);
                    let inventory = nv_rs_hardware_inventory();
                    let (runtime, level) = resolve_bringup_mode();
                    run_first_open_stages(&lease, inventory, runtime, level)
                })?
            })?
        })();
        result.map_or_else(|error| error, |()| 0)
    }
}

/// The PMU readiness wrappers below are the native-codegen audit's targets (`codegen_audit.rs`,
/// `tools/check_native_codegen.py`): the module itself does not call them.
#[cfg(feature = "codegen_audit")]
#[derive(Debug)]
#[allow(
    dead_code,
    reason = "the payloads are the cause, kept for `Debug`; the audit only compiles the wrappers"
)]
pub(crate) enum PmuWaitError {
    Device(device_software::Error),
    TimeoutAssociation(timeout_runtime::Error),
    Service(NvStatus),
}

/// Drive PMU readiness with the actual timeout record for this locked GPU.
/// # Safety
/// The caller owns the startup phase, same-GPU PMU lifecycle, IRQ dispatcher
/// and any firmware storage. Providers must not reacquire the operation lock.
#[cfg(feature = "codegen_audit")]
pub(crate) unsafe fn wait_pmu_ready(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    services: &mut dyn pmu_wait::Services,
    io: &mut dyn timeout::Io,
    mode: pmu_wait::Mode,
) -> Result<ExecutedStatus, PmuWaitError> {
    unsafe {
        let data = pmu_timeout_data(lease, guard)?;
        pmu_wait::wait(services, io, &data, mode).map_err(PmuWaitError::Service)
    }
}

#[cfg(feature = "codegen_audit")]
unsafe fn pmu_timeout_data(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
) -> Result<timeout::Data, PmuWaitError> {
    unsafe {
        device_software::with(lease, guard, |mut view| {
            view.with_timeout_data(|data| timeout::Data {
                default_us: data.default_us,
                default_flags: data.default_flags,
                gpu: data.gpu,
            })
        })
        .map_err(PmuWaitError::Device)?
        .map_err(PmuWaitError::TimeoutAssociation)
    }
}

/// # Safety
/// The supplied startup owns the serialized services for this GPU for the
/// duration of the wait. Its callbacks must not reacquire the GPU operation lock.
#[cfg(feature = "codegen_audit")]
pub(crate) unsafe fn wait_pmu_startup<O: PmuStartupOwner + ?Sized>(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    startup: &mut PmuStartup<'_, '_, '_, O>,
    io: &mut dyn timeout::Io,
    mode: pmu_wait::Mode,
) -> Result<ExecutedStatus, PmuWaitError> {
    unsafe {
        if !lease.matches_pci(startup.pci_token()) {
            return Err(PmuWaitError::Service(NvStatus(0x40)));
        }
        wait_pmu_ready(lease, guard, startup, io, mode)
    }
}

/// # Safety
/// Same GPU and serialization contract as the startup wait. The completion
/// receiver must remain valid if the command remains in flight after an error.
#[cfg(feature = "codegen_audit")]
pub(crate) unsafe fn submit_pmu_sync<O: PmuStartupOwner + ?Sized>(
    lease: &GpuLease,
    guard: &mut LockedGpuRegisters,
    startup: &mut PmuStartup<'_, '_, '_, O>,
    io: &mut dyn timeout::Io,
    request: pmu_sequence::Request<'_>,
    timeout_us: u32,
    flags: u32,
) -> Result<Result<pmu_sequence::Submitted, pmu_sequence::Error>, PmuWaitError> {
    unsafe {
        if !lease.matches_pci(startup.pci_token()) {
            return Err(PmuWaitError::Service(NvStatus(0x40)));
        }
        let data = pmu_timeout_data(lease, guard)?;
        let mut deadline =
            timeout::Token::start(io, &data, timeout_us, flags).map_err(PmuWaitError::Service)?;
        Ok(startup.submit_sync(io, &data, &mut deadline, request))
    }
}

/// Note codes for PM suspend/resume hardware health checks.
const NOTE_PM_ALIVE: u32 = 0x504d_0001;
const NOTE_PM_LOST: u32 = 0x504d_00ee;

/// Validate `PMC_BOOT_0` readback against the probed GPU identity.
/// Mirrors 580.178.04 `nv_check_gpu_state` (`nv.c:4336-4341`): `0xffff_ffff`
/// or a mismatched `PMC_BOOT_0` reports `-ENODEV` (`NV_ERR_GPU_IS_LOST`).
pub const fn verify_boot0_alive(expected_boot0: u32, observed_boot0: u32) -> Result<(), i32> {
    if observed_boot0 == u32::MAX || observed_boot0 == 0 || observed_boot0 != expected_boot0 {
        Err(-19)
    } else {
        Ok(())
    }
}

/// Verify BAR0 `PMC_BOOT_0` is reachable and matches the probed chip across
/// S3/S4 suspend/resume and RTD3 runtime resume.
/// # Safety
/// `storage` is a live `KernelGpu` owned by the PCI driver.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gpu_pm_verify_alive(storage: *mut crate::gpu::KernelGpu) -> i32 {
    unsafe {
        let lease = match GpuLease::acquire_pinned(storage) {
            Ok(lease) => lease,
            Err(err) => return err,
        };
        let expected = match lease.boot() {
            Ok(boot) => boot.boot0,
            Err(err) => return err,
        };
        let mut guard = match lease.lock_register_io() {
            Ok(guard) => guard,
            Err(err) => return err,
        };
        let observed = match guard.read(0x0000_0000) {
            Ok(val) => val,
            Err(err) => return err,
        };
        match verify_boot0_alive(expected, observed) {
            Ok(()) => {
                // Check NV_PBUS_VBIOS_SCRATCH(4) (0x1410) bit 6 (devinit completed) on resume
                // so cold-POSTed GPUs after D3cold/S3 are flagged for full re-init.
                let vbios_scratch = guard.read(0x0000_1410).unwrap_or(0);
                let devinit_done = (vbios_scratch & (1 << 6)) != 0;
                nv_rs_bringup_note(
                    guard.pci_token(),
                    NOTE_PM_ALIVE,
                    if devinit_done { observed } else { observed | 1 },
                );
                0
            }
            Err(err) => {
                nv_rs_bringup_note(guard.pci_token(), NOTE_PM_LOST, observed);
                err
            }
        }
    }
}

#[cfg(test)]
mod pm_verify_tests {
    use super::verify_boot0_alive;

    #[test]
    fn boot0_alive_accepts_exact_match_and_rejects_lost_gpu() {
        const GV100_BOOT0: u32 = 0x1400_00a1;
        assert_eq!(verify_boot0_alive(GV100_BOOT0, GV100_BOOT0), Ok(()));
        assert_eq!(verify_boot0_alive(GV100_BOOT0, u32::MAX), Err(-19));
        assert_eq!(verify_boot0_alive(GV100_BOOT0, 0), Err(-19));
        assert_eq!(verify_boot0_alive(GV100_BOOT0, 0x1680_00a1), Err(-19));
    }
}

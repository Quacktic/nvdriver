//! Opt-in start of a GP100's graphics engine with signed firmware (module parameter
//! `gp100_signed_gr`, default 0).
//!
//! The pre-GSP path asks FECS for a context size without ever starting it. With the parameter on,
//! [`start`] runs `nv_rs_core::gpu::gp100_secure_boot`: the high-secure ACR on the PMU protects a
//! region of video memory that holds the firmware of FECS, GPCCS and the PMU, and the PMU's loads the
//! other two out of it. [`retire`] releases that region again, without which no other driver can
//! start the card.
//!
//! The firmware is that of driver 580.178.04 in `gp100.fw` ([`Records`]). Two files come from
//! linux-firmware's `nvidia/gp100`: the ACR's bootloader and its unload image, which releases the
//! region again (stock divergence SD-262).
use crate::{
    devinit_bringup::HeapBuf,
    firmware_pack::{FirmwareFile, LoadedPack},
    ga10x_gsp::Heap,
    gpu::{GpuLease, LockedGpuRegisters},
    gpu_registry::MAX_GPUS,
    pmu_bringup::RegsGoldenIo,
};
use core::{
    ffi::{c_void, CStr},
    mem::MaybeUninit,
    sync::atomic::{AtomicU64, Ordering},
};
use nv_rs_core::gpu::{
    firmware_pack::Pack,
    firmware_unpack::{self, Workspace},
    gp100_acr::{AcrFirmware, LoadRecords},
    gp100_gr_init::{self, Topology},
    gp100_inforom,
    gp100_secure_boot::{
        self as secure_boot,
        firmware::{boot_vector, PmuFirmware},
        graphics::ContextSizes,
        memory::{AcrImage, Images, Layout, REGION_BYTES, TABLE_BYTES},
        pmu::debug_mode,
        Error, Host, Session, Stage,
    },
    gr_golden::GoldenRegions,
    gr_netlist::{self, Netlist},
    pmu_fbq::Transport,
    vbios_devinit::{parse_inforom_pbl_entries_with_checksum, PblEntries},
    wpr_blob::{self, Composed, Gp100Inputs, Placed},
};
use nv_rs_core::le::idx;

unsafe extern "C" {
    fn nv_rs_gp100_signed_gr() -> bool;
    fn nv_rs_p100_volt_probe() -> u32;
    fn nv_rs_p100_vid_code() -> u32;
    fn nv_rs_p100_clock_move() -> u32;
    fn nv_rs_gp100_check_stopped(pci: *mut c_void) -> i32;
    fn nv_rs_gp100_signed_gr_log(pci: *mut c_void, main: u32, zcull: u32, pm: u32);
    fn nv_rs_pci_signed_gr_begin(pci: *mut c_void) -> i32;
    fn nv_rs_pci_signed_gr_step(pci: *mut c_void) -> i32;
    fn nv_rs_pci_signed_gr_end(pci: *mut c_void);
    fn nv_rs_pci_bdf(
        pci: *mut c_void,
        domain: *mut u16,
        bus: *mut u8,
        device: *mut u8,
        function: *mut u8,
    ) -> bool;
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_legacy_fw_log(pci: *mut c_void, what: *const u8, err: i32);
    fn nv_rs_boot_input_sha256(buffer: *const c_void, bytes: usize, out: *mut [u8; 32]) -> i32;
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_os_schedule_tick();
}

/// What failed before the signed start wrote a register, a [`Prepare`] value, then the errno.
const NOTE_PREPARE_STEP: u32 = 0x4c47_0301;
const NOTE_VOLT_PROBE_FAILED: u32 = 0x4c47_038b;
const NOTE_VOLT_PARAMS_FAILED: u32 = 0x4c47_038e;
const NOTE_VOLT_STAGE: u32 = 0x4c47_038f;
const NOTE_VOLT_VID_CODE: u32 = 0x4c47_0390;
const NOTE_VOLT_VID_UV: u32 = 0x4c47_0391;
const NOTE_VOLT_DEV_MIN: u32 = 0x4c47_0393;
const NOTE_VOLT_DEV_MAX: u32 = 0x4c47_0394;
const NOTE_VOLT_DEV_BASE: u32 = 0x4c47_0395;
const NOTE_VOLT_DEV_SCALE: u32 = 0x4c47_0396;
const NOTE_VOLT_VID_SET: u32 = 0x4c47_0397;
const NOTE_VOLT_VID_SET_UV: u32 = 0x4c47_0398;
const NOTE_VOLT_VID_SET_FAILED: u32 = 0x4c47_0399;
const NOTE_PREPARE_ERROR: u32 = 0x4c47_0302;

/// The numbers are those of the first code that started a Tesla P100 this way, so that logs stay
/// comparable. The gaps are steps this module does not have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
enum Prepare {
    /// PGRAPH's register list in the netlist is missing, or names other registers.
    NonContextList = 7,
    RegionImage = 8,
    LoadFirmware = 9,
    LoadImage = 10,
    UnloadFirmware = 11,
    PageTables = 12,
    /// The PMU's debug fuse, or its configuration word.
    DebugFuse = 13,
    /// The region has no place in this much video memory.
    VideoMemory = 14,
    /// `gp100.fw` is missing or no container, or an older one without the graphics records.
    Pack = 15,
    AcrRecords = 16,
    Netlist = 17,
    PmuFirmware = 18,
    /// The list of retired pages does not read, or one of them is where the region goes.
    RetiredPages = 19,
    /// A record of `gp100.fw` differs from its SHA-256, or the SHA-256 could not be computed.
    Checksum = 20,
    /// `p100_hbm_ndiv` asks for another memory clock.
    MemoryClock = 21,
    BootloaderFile = 0x100,
    UnloadFile = 0x101,
}

type Failed = (Prepare, i32);

/// The error number of [`Prepare::Checksum`] when a record is damaged.
const DAMAGED: i32 = -22;

const ACR_BOOTLOADER: &CStr = c"nvidia/gp100/acr/bl.bin";
const ACR_UNLOAD: &CStr = c"nvidia/gp100/acr/ucode_unload.bin";

/// The ACR's load image in `gp100.fw`: descriptor and size of the image, its layout, the production
/// and the debug signature, the patch location and the signature index.
const ACR_RECORDS: [(u32, usize); 6] = [
    (0x114_fb60, 0x3000),
    (0x114_fb78, 0x24),
    (0x114_fc50, 0x10),
    (0x114_fc68, 0x10),
    (0x114_fc80, 4),
    (0x114_fc98, 4),
];
const ACR_BYTES: usize = 0x304c;
/// Room for the decoded netlist.
const NETLIST_BYTES: usize = 0x2_0000;
/// Room for a decoded record of the region; the largest is the PMU's image with 0x2d000 bytes.
const REGION_RECORD_BYTES: usize = 0x4_0000;
/// The netlist regions `sw_bundle_init`, `sw_ctx_load`, `sw_non_ctx_load` and `sw_method_init`.
const REGION_BUNDLE_INIT: u32 = 4;
const REGION_CTX: u32 = 5;
const REGION_NONCTX: u32 = 6;
const REGION_METHOD_INIT: u32 = 7;
const PMU_HWCFG: u32 = 0x10_a108;

impl Host for LockedGpuRegisters {
    fn delay_us(&mut self, microseconds: u32) {
        // SAFETY: a bounded busy wait without arguments that could be invalid.
        unsafe { nv_rs_os_busy_us(microseconds) };
    }
    fn monotonic_ns(&mut self) -> u64 {
        crate::clock::LinuxClock.monotonic_ns()
    }
    fn tick(&mut self) {
        // SAFETY: the register lock is a mutex taken in process context, so its holder may sleep.
        unsafe { nv_rs_os_schedule_tick() };
    }
    fn note(&mut self, code: u32, value: u32) {
        // SAFETY: the token of the PCI function whose registers this guard holds locked.
        unsafe { nv_rs_bringup_note(self.pci_token(), code, value) };
    }
    fn before_step(&mut self, _stage: Stage) -> Result<(), Error> {
        step_gate(self.pci_token())
    }
    fn voltage_changed(&mut self) {
        publish_voltage_change(self.pci_token());
    }
    fn vid_lines_host_driven(&self) -> bool {
        // SAFETY: a module-parameter getter without arguments that could be invalid.
        unsafe { return nv_rs_p100_vid_code() != 0; }
    }
}

/// Why this card may not take another firmware step: removed card, its own stop request, or a
/// stop that holds for every P100. `Ok` when it may.
fn step_gate(pci: *mut c_void) -> Result<(), Error> {
    // SAFETY: token of the adapter this guard holds.
    match unsafe { nv_rs_pci_signed_gr_step(pci) } {
        0 if STOPS.reason(card(pci)) == 0 => Ok(()),
        0 => Err(Error::Stopped),
        error => Err(step_error(error)),
    }
}

/// Stops every P100 as soon as one card sees a voltage register change. The stop is
/// published before that card's rollback, so another card refuses its next firmware step.
fn publish_voltage_change(pci: *mut c_void) {
    STOPS.add(card(pci), Stop::Voltage);
}

/// The error of a refused firmware step: removed card, or a stop request.
fn step_error(status: i32) -> Error {
    if status == -19 {
        Error::Absent
    } else {
        Error::Stopped
    }
}

/// Keeps the adapter's signed-start gate held from before any preparation write until
/// the start and its rollback return, so shutdown sees an in-flight start as active.
struct Active(*mut c_void);

impl Active {
    fn enter(pci: *mut c_void) -> Result<Self, i32> {
        // SAFETY: token of the live adapter the caller holds.
        match unsafe { nv_rs_pci_signed_gr_begin(pci) } {
            0 => Ok(Self(pci)),
            error => Err(error),
        }
    }
}

impl Drop for Active {
    fn drop(&mut self) {
        // SAFETY: `enter` succeeded for this token and the gate is released once.
        unsafe { nv_rs_pci_signed_gr_end(self.0) };
    }
}

/// The records of `gp100.fw` that are used decoded.
struct Records {
    /// [`ACR_RECORDS`] one after the other.
    acr: HeapBuf,
    netlist: HeapBuf,
}

impl Records {
    #[inline(never)]
    fn decode(pack: &Pack<'_>) -> Result<Self, Failed> {
        // SAFETY: all-zero is a valid `Workspace`, which says so itself.
        let workspace = unsafe { Heap::<Workspace>::zeroed() };
        let mut workspace = workspace.ok_or((Prepare::AcrRecords, -12))?;
        let mut acr = HeapBuf::alloc(ACR_BYTES).ok_or((Prepare::AcrRecords, -12))?;
        let mut rest = acr.as_mut_slice();
        for &(descriptor, size) in &ACR_RECORDS {
            let (output, tail) = rest
                .split_at_mut_checked(size)
                .ok_or((Prepare::AcrRecords, -22))?;
            decode(pack, descriptor, output, workspace.get())
                .map_err(|error| (Prepare::AcrRecords, error))?;
            rest = tail;
        }
        let record = pack.descriptor(wpr_blob::GP100_NETLIST);
        let size = record.map_or(0, |record| record.header.decoded_size as usize);
        if size == 0 || size > NETLIST_BYTES {
            return Err((Prepare::Netlist, -22));
        }
        let mut netlist = HeapBuf::alloc(size).ok_or((Prepare::Netlist, -12))?;
        let output = netlist.as_mut_slice();
        decode(pack, wpr_blob::GP100_NETLIST, output, workspace.get())
            .map_err(|error| (Prepare::Netlist, error))?;
        Ok(Self { acr, netlist })
    }

    fn acr(&self) -> LoadRecords<'_> {
        let mut rest = self.acr.as_slice();
        let mut next = |index: usize| {
            let (record, tail) = rest.split_at(ACR_RECORDS[index].1);
            rest = tail;
            record
        };
        LoadRecords {
            image: next(0),
            layout: next(1),
            production: next(2),
            debug: next(3),
            patch_location: next(4),
            signature_index: next(5),
        }
    }

    /// One of the netlist's register lists; empty when it is not there.
    fn list(&self, id: u32) -> &[u8] {
        let bytes = self.netlist.as_slice();
        let limits = gr_netlist::Limits {
            max_bytes: bytes.len(),
            max_regions: 4096,
        };
        let netlist = Netlist::parse(bytes, limits).ok();
        let region = netlist.and_then(|netlist| netlist.get(id));
        region.map_or(&[], |region| region.bytes)
    }
}

/// Unpacks the records of the region once; the netlist is unpacked already. A checksum covers the
/// stored bytes, not the header that says how to unpack them.
#[inline(never)]
fn unpack_region_records(pack: &Pack<'_>) -> Result<(), i32> {
    // SAFETY: all-zero is a valid `Workspace`, which says so itself.
    let mut workspace = unsafe { Heap::<Workspace>::zeroed() }.ok_or(-12)?;
    let mut scratch = HeapBuf::alloc(REGION_RECORD_BYTES).ok_or(-12)?;
    let [_netlist, records @ ..] = &wpr_blob::GP100_IMAGE_RECORDS;
    for &descriptor in records {
        let record = pack.descriptor(descriptor).ok_or(-2)?;
        let size = record.header.decoded_size as usize;
        let output = scratch.as_mut_slice().get_mut(..size).ok_or(-22)?;
        decode(pack, descriptor, output, workspace.get())?;
    }
    Ok(())
}

/// Decodes a record of exactly the size of `output`.
#[inline(never)]
fn decode(
    pack: &Pack<'_>,
    descriptor: u32,
    output: &mut [u8],
    workspace: &mut Workspace,
) -> Result<(), i32> {
    let record = pack.descriptor(descriptor).ok_or(-2)?;
    let size = output.len();
    if record.header.decoded_size as usize != size {
        return Err(-22);
    }
    let limits = firmware_unpack::Limits {
        max_output: size,
        max_blocks: 4096,
        max_symbols: 1 << 24,
    };
    match firmware_unpack::unpack(record.header, record.stored, output, workspace, limits) {
        Ok(decoded) if decoded.bytes() == size => Ok(()),
        _ => Err(-22),
    }
}

/// Compares every record a start uses with the SHA-256 the extractor wrote for it. What reads the
/// records later would not notice each damage, a changed value in the netlist for one.
#[inline(never)]
fn compare_checksums(pack: &Pack<'_>) -> Result<(), Failed> {
    let acr = ACR_RECORDS.iter().map(|&(descriptor, _)| descriptor);
    for descriptor in acr.chain(wpr_blob::GP100_IMAGE_RECORDS) {
        // The caller knows that the image's records are there.
        let record = pack.descriptor(descriptor);
        let record = record.ok_or((Prepare::AcrRecords, -2))?;
        let (stored, mut sha256) = (record.stored, [0; 32]);
        // SAFETY: the bytes stay as they are while `pack` is borrowed, `sha256` is a local, and
        // `collect` runs in process context.
        let error = unsafe {
            nv_rs_boot_input_sha256(stored.as_ptr().cast(), stored.len(), &mut sha256)
        };
        if error != 0 {
            return Err((Prepare::Checksum, error));
        }
        if !idx::eq(&sha256, record.stored_sha256) {
            return Err((Prepare::Checksum, DAMAGED));
        }
    }
    Ok(())
}

/// Whether the module parameter `gp100_signed_gr` is on.
pub(super) fn enabled() -> bool {
    // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
    unsafe { nv_rs_gp100_signed_gr() }
}

/// Whether the start may run on the board with PCI device id `device`: only the Tesla P100 PCIe
/// 16 GB has run it. The 12 GB and SXM2 boards have the same chip. On any other board it says so in
/// the log, and the caller takes the path of the parameter's value 0.
pub(super) fn board_tested(pci: *mut c_void, device: u16) -> bool {
    let tested = device == 0x15f8;
    if !tested {
        let what = c"gp100_signed_gr: not tested on this board, starting without it";
        log(pci, what, -95);
    }
    tested
}

/// The firmware of one start. Holding it needs no register access.
pub(super) struct Firmware {
    records: Records,
    bootloader: FirmwareFile,
    unload: FirmwareFile,
}

impl Firmware {
    #[inline(never)]
    fn load_acr(&self) -> Result<AcrFirmware<'_>, Failed> {
        AcrFirmware::from_records(&self.records.acr(), self.bootloader.bytes())
            .map_err(|_| (Prepare::LoadFirmware, -22))
    }

    #[inline(never)]
    fn unload_acr(&self) -> Result<AcrFirmware<'_>, Failed> {
        AcrFirmware::parse(self.unload.bytes(), self.bootloader.bytes())
            .map_err(|_| (Prepare::UnloadFirmware, -22))
    }

    /// PGRAPH's registers outside a context.
    fn sw_nonctx(&self) -> &[u8] {
        self.records.list(REGION_NONCTX)
    }
}

fn log(pci: *mut c_void, what: &CStr, error: i32) {
    // SAFETY: a NUL-terminated string and the token of the adapter the caller holds.
    unsafe { nv_rs_legacy_fw_log(pci, what.as_ptr().cast(), error) };
}

/// The region outlives the driver when its unload fails. Bounds that do not read count as protected.
fn log_protected(pci: *mut c_void) {
    let what = c"gp100_signed_gr: a video memory region is, or may be, STILL PROTECTED; cut the machine's power before NVIDIA's driver is loaded";
    log(pci, what, Error::Protected.errno());
}

/// A line for the log and its error number.
type Line = (&'static CStr, i32);

/// The reset that should have stopped the PMU failed. The lines about the voltage do not say
/// whether the PMU was stopped, because this one does.
const PMU_RUNS: Line = (
    c"gp100_signed_gr: the PMU was NOT STOPPED, its firmware may still change the voltage; end every program and shut the machine down",
    -5,
);

/// Why a card must not be started again before the module is loaded again. `gpu_owner.c` has a
/// text for each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
enum Stop {
    /// A voltage register changed. This stops every GP100: the firmware is the same on all.
    Voltage = 1,
    /// The firmware did not do what was expected of it.
    Firmware = 2,
    /// The voltage registers do not read, so nobody knows whether they changed.
    Unreadable = 3,
    /// A register was not put back, or the region was not released. The next start would take what
    /// is there for the card's own value.
    Restore = 4,
}

impl Stop {
    fn of(session: &Session) -> Option<Self> {
        if session.voltage_changed() {
            Some(Self::Voltage)
        } else if session.distrusted() {
            Some(Self::Firmware)
        } else if session.unreadable() {
            Some(Self::Unreadable)
        } else if session.needs_stop() {
            Some(Self::Restore)
        } else {
            None
        }
    }
}

/// The stops since the module was loaded: 0, or a card and a [`Stop`]. Nothing takes one back.
struct Stops([AtomicU64; MAX_GPUS]);

static STOPS: Stops = Stops::new();

impl Stops {
    /// Stands for every card.
    const EVERY: u32 = u32::MAX;

    const fn new() -> Self {
        Self([const { AtomicU64::new(0) }; MAX_GPUS])
    }

    fn add(&self, card: u32, stop: Stop) {
        let every = stop == Stop::Voltage;
        let card = if every { Self::EVERY } else { card };
        let entry = u64::from(card) << 32 | stop as u64;
        for slot in &self.0 {
            match slot.compare_exchange(0, entry, Ordering::AcqRel, Ordering::Acquire) {
                Err(taken) if (taken >> 32) as u32 != card => {}
                _ => return,
            }
        }
        // No slot is left, so every card stops.
        let entry = u64::from(Self::EVERY) << 32 | stop as u64;
        self.0[0].store(entry, Ordering::Release);
    }

    /// 0, or the first [`Stop`] that holds for `card`.
    fn reason(&self, card: u32) -> u32 {
        self.0
            .iter()
            .map(|slot| slot.load(Ordering::Acquire))
            .find(|&stop| stop != 0 && [card, Self::EVERY].contains(&((stop >> 32) as u32)))
            .map_or(0, |stop| stop as u32)
    }
}

/// The card's place in the machine, which stays the same when it is bound again, or
/// [`Stops::EVERY`] when nobody knows the place.
fn card(pci: *mut c_void) -> u32 {
    let (mut domain, mut bus, mut device, mut function) = (0u16, 0u8, 0u8, 0u8);
    // SAFETY: the token of an adapter the caller holds, and four locals.
    if !unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut device, &mut function) } {
        return Stops::EVERY;
    }
    u32::from(domain) << 16 | u32::from(bus) << 8 | u32::from(device) << 3 | u32::from(function)
}

/// 0, or why this GP100 is not opened before the module is loaded again: a [`Stop`].
///
/// # Safety
/// `pci` is the token of a live adapter.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gp100_stop_reason(pci: *mut c_void) -> u32 {
    STOPS.reason(card(pci))
}

/// The end of a session that failed or was stopped. Only the session knows what the registers were,
/// so what was not put back gets one more try here. A region that is still protected does too: the
/// unload image does not run after a reset of GR that failed, and this call tries that reset again.
#[inline(never)]
fn finish<H: Host>(
    pci: *mut c_void,
    host: &mut H,
    session: &mut Session,
    unload: Option<AcrImage<'_>>,
) {
    if session.needs_stop() {
        // The session says below what is left.
        let _ = secure_boot::stop(host, session, unload);
    }
    if session.still_protected() {
        log_protected(pci);
    } else if session.needs_stop() {
        let what = c"gp100_signed_gr: the card's registers were NOT PUT BACK, see bringup note 4c470360; cut the machine's power before another driver uses the card";
        log(pci, what, -5);
    }
    if session.pmu_runs() {
        log(pci, PMU_RUNS.0, PMU_RUNS.1);
    }
    refuse_if_stopped(pci, session);
}

/// Refuses every later open when the session says that the card must not be started again.
fn refuse_if_stopped(pci: *mut c_void, session: &Session) {
    if let Some(stop) = Stop::of(session) {
        refuse(pci, stop);
    }
}

fn refuse(pci: *mut c_void, stop: Stop) {
    STOPS.add(card(pci), stop);
    let what = if stop == Stop::Voltage {
        c"gp100_signed_gr: STOPPED, every later open of a P100 is refused until the module is loaded again; look at the card first"
    } else {
        c"gp100_signed_gr: STOPPED, every later open of this card is refused until the module is loaded again; look at the card first"
    };
    log(pci, what, -5);
}

/// Notes and logs what failed before the signed start wrote a register.
fn report(pci: *mut c_void, (step, error): Failed) -> i32 {
    // SAFETY: the callers pass the token of the adapter they hold.
    unsafe {
        nv_rs_bringup_note(pci, NOTE_PREPARE_STEP, step as u32);
        nv_rs_bringup_note(pci, NOTE_PREPARE_ERROR, error as u32);
    }
    let what = match step {
        // Its log line is out already.
        Prepare::Pack => return error,
        Prepare::Checksum if error == DAMAGED => {
            c"gp100_signed_gr: nvidia-rs/580.178.04/gp100.fw is damaged, a record does not match its checksum; extract it again (docs/INSTALL.md)"
        }
        Prepare::Checksum => {
            c"gp100_signed_gr: nvidia-rs/580.178.04/gp100.fw was not checked, the kernel computed no SHA-256 (CONFIG_CRYPTO_SHA256)"
        }
        Prepare::AcrRecords | Prepare::Netlist | Prepare::NonContextList => {
            c"gp100_signed_gr: nvidia-rs/580.178.04/gp100.fw lacks a usable record of the signed graphics start; extract it again (docs/INSTALL.md)"
        }
        Prepare::BootloaderFile => {
            c"gp100_signed_gr: nvidia/gp100/acr/bl.bin did not load; install linux-firmware's files for GP100"
        }
        Prepare::UnloadFile => {
            c"gp100_signed_gr: nvidia/gp100/acr/ucode_unload.bin did not load; install linux-firmware's files for GP100"
        }
        Prepare::LoadFirmware => {
            c"gp100_signed_gr: nvidia/gp100/acr/bl.bin or the ACR in gp100.fw is not usable"
        }
        Prepare::UnloadFirmware => {
            c"gp100_signed_gr: nvidia/gp100/acr/ucode_unload.bin is not usable"
        }
        Prepare::MemoryClock => {
            c"gp100_signed_gr: not started, the signed firmware and another memory clock (p100_hbm_ndiv, p100_hbm_ndiv_map) were never tried together; leave one of them out"
        }
        Prepare::VideoMemory => {
            c"gp100_signed_gr: not started, this much video memory has no place for the protected region"
        }
        Prepare::RetiredPages if error == -28 => {
            c"gp100_signed_gr: not started, a retired page of this card is where the protected region goes"
        }
        Prepare::RetiredPages => {
            c"gp100_signed_gr: not started, the list of retired pages does not read from the card's InfoROM"
        }
        Prepare::DebugFuse => c"gp100_signed_gr: not started, the PMU's registers do not read",
        Prepare::RegionImage
        | Prepare::LoadImage
        | Prepare::PageTables
        | Prepare::PmuFirmware => {
            c"gp100_signed_gr: not started, an image for the protected region was not made, see bringup note 4c470301"
        }
    };
    log(pci, what, error);
    error
}

/// Requests every firmware file and checks what a start uses of them, so that a missing or damaged
/// one fails the open before the card is set up. `pack` is the caller's `gp100.fw`, or the errno
/// that kept it from loading, which the caller has logged. `hbm_ndiv` is what `p100_hbm_ndiv` asks
/// for: anything but 0 is refused here, before the caller changes that clock.
/// # Safety
/// `pci` is the live adapter token of the calling owner, which is in sleepable process context
/// without spinlocks held.
pub(super) unsafe fn request(
    pci: *mut c_void,
    pack: Result<&LoadedPack, i32>,
    _hbm_ndiv: u8,
) -> Result<Firmware, i32> {
    // The HBM clock change is applied by the caller after this request, through
    // `apply_opt_in_gp100_hbm` (verified write with rollback), before the signed
    // start. The earlier blanket refusal here was only an untested-combination
    // interlock; the PLL write itself is guarded, so the combination is tried.
    // SAFETY: the caller's contract.
    unsafe { collect(pci, pack) }.map_err(|failed| report(pci, failed))
}

/// # Safety
/// As [`request`].
#[inline(never)]
unsafe fn collect(pci: *mut c_void, pack: Result<&LoadedPack, i32>) -> Result<Firmware, Failed> {
    let pack = pack.map_err(|error| (Prepare::Pack, error))?;
    let damaged = (Prepare::Checksum, DAMAGED);
    let pack = pack.pack().map_err(|_| damaged)?;
    let old = wpr_blob::Error::Unsupported(wpr_blob::Unsupported::Gp100GraphicsRecords);
    match wpr_blob::gp100_scratch_bytes(&pack) {
        Ok(_) => {}
        Err(error) if error == old => {
            // SAFETY: the text is NUL-terminated by its definition; `pci` is the caller's token.
            unsafe { nv_rs_legacy_fw_log(pci, wpr_blob::GP100_OLD_PACK_LOG.as_ptr(), -22) };
            return Err((Prepare::Pack, -22));
        }
        Err(_) => return Err(damaged),
    }
    compare_checksums(&pack)?;
    wpr_blob::check_gp100_stored_records(&pack).map_err(|_| (Prepare::AcrRecords, -22))?;
    let records = Records::decode(&pack)?;
    unpack_region_records(&pack).map_err(|error| (Prepare::AcrRecords, error))?;
    let file = |step, name: &CStr| {
        // SAFETY: the caller's contract; the name is NUL-terminated.
        unsafe { FirmwareFile::request(pci, name.as_ptr().cast()) }
            .map_err(|error| (step, error.errno()))
    };
    let firmware = Firmware {
        records,
        bootloader: file(Prepare::BootloaderFile, ACR_BOOTLOADER)?,
        unload: file(Prepare::UnloadFile, ACR_UNLOAD)?,
    };
    if !gp100_gr_init::sw_nonctx_ok(firmware.sw_nonctx()) {
        return Err((Prepare::NonContextList, -22));
    }
    firmware.load_acr()?;
    firmware.unload_acr()?;
    Ok(firmware)
}

/// FECS and GPCCS run, their context sizes are read, and the region is held until [`retire`].
#[must_use = "the region stays protected until `retire`"]
pub(super) struct SignedGr {
    /// Bytes of FECS's main context image.
    pub ctx_size: u32,
    sizes: ContextSizes,
    topology: Heap<Topology>,
    firmware: Firmware,
    unload_image: HeapBuf,
    session: Heap<Session>,
}

impl SignedGr {
    /// The one line of a start that worked.
    pub(super) fn log_running(&self, pci: *mut c_void) {
        let ContextSizes { main, zcull, pm } = self.sizes;
        // SAFETY: the caller passes the token of the adapter it holds; the rest are numbers.
        unsafe { nv_rs_gp100_signed_gr_log(pci, main, zcull, pm) };
    }

    pub(super) fn topology(&self) -> &Topology {
        self.topology.as_ref()
    }

    /// The input of `gr_golden::gp100`: the geometry with `sw_ctx_load`, `sw_bundle_init` and
    /// `sw_method_init`. A list that the netlist does not have is empty, and the save refuses it.
    pub(super) fn golden_regions(&self) -> GoldenRegions<'_> {
        let records = &self.firmware.records;
        let mut regions = self.topology().regions();
        regions.sw_ctx_load = records.list(REGION_CTX);
        regions.sw_bundle_init = records.list(REGION_BUNDLE_INIT);
        regions.sw_method_init = records.list(REGION_METHOD_INIT);
        regions
    }
}

/// A default value, written in place: it is too large for the kernel's stack.
#[inline(never)]
fn on_heap<T: Default>() -> Option<Heap<T>> {
    // SAFETY: `MaybeUninit` takes any bit pattern, and the storage becomes one of `T` only after
    // the value was written.
    unsafe {
        let mut storage = Heap::<MaybeUninit<T>>::zeroed()?;
        storage.get().as_mut_ptr().write(T::default());
        Heap::from_raw(storage.into_raw().cast())
    }
}

/// The InfoROM's list of retired pages, as stored and as read.
struct PageList {
    object: [u8; 1536],
    entries: PblEntries,
}

/// The region's place in `vram_bytes` of video memory. There is only one, so the start is refused
/// when a page of it is retired, with ECC or without. It is also refused when the list does not
/// read: whether the memory is good would only show after the region is protected (stock divergence
/// SD-262).
#[inline(never)]
fn place(vram_bytes: u64, rom: impl FnMut(u64) -> Option<u32>) -> Result<Layout, Failed> {
    let layout = Layout::new(vram_bytes, &[]).ok_or((Prepare::VideoMemory, -28))?;
    // SAFETY: all-zero is a valid `PageList`: integers only.
    let list = unsafe { Heap::<PageList>::zeroed() };
    let mut list = list.ok_or((Prepare::RetiredPages, -12))?;
    let PageList { object, entries } = list.get();
    let unreadable = (Prepare::RetiredPages, -5);
    let bytes = match gp100_inforom::read_pbl_checked_presence(rom, object) {
        gp100_inforom::BlockFsPblRead::FoundClean(bytes) => bytes,
        gp100_inforom::BlockFsPblRead::FoundFallback(_)
        | gp100_inforom::BlockFsPblRead::NotPresent
        | gp100_inforom::BlockFsPblRead::Failed => return Err(unreadable),
    };
    let object = object.get(..bytes).ok_or(unreadable)?;
    // Each block of the file system has a checksum, so nobody keeps that of the object up to date.
    parse_inforom_pbl_entries_with_checksum(object, false, entries).map_err(|_| unreadable)?;
    let with_ecc = entries.ecc_on.iter().take(entries.count);
    let without = entries.ecc_off.iter().take(entries.count);
    for &page in with_ecc.chain(without) {
        let retired = [u64::from(page) << 12];
        Layout::new(vram_bytes, &retired).ok_or((Prepare::RetiredPages, -28))?;
    }
    Ok(layout)
}

/// The buffers of one start. The WPR image leaves out the host's copies of the files.
struct Buffers {
    region: HeapBuf,
    tables: HeapBuf,
    load: HeapBuf,
    unload: HeapBuf,
}

/// An empty description. A value of its size must not be moved in the kernel.
#[inline(never)]
fn empty_description() -> Option<Heap<Composed>> {
    // SAFETY: only `Composed` is not all-zero valid, and every field of it is written here.
    unsafe {
        let mut storage = Heap::<MaybeUninit<Composed>>::zeroed()?;
        let composed = storage.get().as_mut_ptr();
        (&raw mut (*composed).total_bytes).write(0);
        (&raw mut (*composed).count).write(0);
        (&raw mut (*composed).request.logical_bytes).write(0);
        (&raw mut (*composed).request.allocation_bytes).write(0);
        (&raw mut (*composed).request.alignment).write(0);
        (&raw mut (*composed).request.attributes).write([0, 0]);
        for index in 0..wpr_blob::MAX_CLIENTS {
            // hygiene-allow: without it the compiler may turn the loop into a call of `memset`.
            let client: Option<Placed> = core::hint::black_box(None);
            (&raw mut (*composed).clients[index]).write(client);
        }
        Heap::from_raw(storage.into_raw().cast())
    }
}

/// The region: GPCCS, FECS and the PMU's firmware.
#[inline(never)]
fn region_image(
    pack: &Pack<'_>,
    layout: Layout,
    debug: bool,
    pmu_hwcfg: u32,
) -> Result<HeapBuf, i32> {
    let inputs = Gp100Inputs {
        region_base: layout.wpr(),
        pmu_debug_word: if debug { 1 << 20 } else { 0 },
        pmu_hwcfg,
    };
    let scratch_bytes = wpr_blob::gp100_scratch_bytes(pack).map_err(|_| -22)?;
    let mut scratch = HeapBuf::alloc(scratch_bytes).ok_or(-12)?;
    let mut region = HeapBuf::alloc(REGION_BYTES as usize).ok_or(-12)?;
    // SAFETY: all-zero is a valid `Workspace`, which says so itself.
    let mut workspace = unsafe { Heap::<Workspace>::zeroed() }.ok_or(-12)?;
    let mut composed = empty_description().ok_or(-12)?;
    wpr_blob::compose_gp100_into(
        pack,
        &inputs,
        workspace.get(),
        scratch.as_mut_slice(),
        region.as_mut_slice(),
        composed.get(),
    )
    .map_err(|_| -22)?;
    let composed = composed.as_ref();
    if composed.count != 3 || composed.total_bytes > REGION_BYTES {
        return Err(-27);
    }
    Ok(region)
}

/// The PMU's configuration word, with the size of its memories.
fn pmu_hwcfg(host: &mut impl Host) -> Result<u32, i32> {
    secure_boot::read(host, PMU_HWCFG).map_err(Error::errno)
}

#[inline(never)]
fn prepare(
    region: impl FnOnce() -> Result<HeapBuf, i32>,
    layout: Layout,
    debug: bool,
    load: &AcrFirmware<'_>,
    unload: &AcrFirmware<'_>,
) -> Result<Buffers, Failed> {
    let image = |step, bytes, fill: &dyn Fn(&mut [u8]) -> bool| {
        let mut buffer = HeapBuf::alloc(bytes).ok_or((step, -12))?;
        if fill(buffer.as_mut_slice()) {
            Ok(buffer)
        } else {
            Err((step, -22))
        }
    };
    Ok(Buffers {
        region: region().map_err(|error| (Prepare::RegionImage, error))?,
        tables: image(Prepare::PageTables, TABLE_BYTES, &|buffer| {
            layout.page_tables(buffer).is_ok()
        })?,
        load: image(Prepare::LoadImage, load.image_size(), &|buffer| {
            let (shadow, wpr) = (layout.shadow(), layout.wpr());
            load.load_image_with_shadow(shadow, wpr, REGION_BYTES, debug, buffer)
                .is_ok()
        })?,
        unload: image(Prepare::UnloadFirmware, unload.image_size(), &|buffer| {
            unload.unload_image(debug, buffer).is_ok()
        })?,
    })
}

/// Starts FECS and GPCCS. On an error nothing is held: the falcons are stopped and the region is
/// released again, or the log says that it is not. No channel may exist.
#[inline(never)]
pub(super) fn start(
    guard: &mut LockedGpuRegisters,
    firmware: Firmware,
    pack: Option<&LoadedPack>,
    vram_bytes: u64,
) -> Result<SignedGr, i32> {
    let pci = guard.pci_token();
    // Another card, or an earlier session of this one, may have stopped it since this open began.
    // SAFETY: the token of the adapter this guard holds.
    match unsafe { nv_rs_gp100_check_stopped(pci) } {
        0 => {}
        error => return Err(error),
    }
    let _active = match Active::enter(pci) {
        Ok(active) => active,
        Err(error) => {
            if error == Error::Stopped.errno() {
                log(pci, c"gp100_signed_gr: not started, a stop was requested", error);
            }
            return Err(error);
        }
    };
    #[cfg(test)]
    if tests::start_works() {
        return Ok(tests::running(firmware));
    }
    let failed = |failed: Failed| report(pci, failed);
    let load = firmware.load_acr().map_err(failed)?;
    let unload = firmware.unload_acr().map_err(failed)?;
    let layout = place(vram_bytes, |address| guard.read(address as u32).ok()).map_err(failed)?;
    let debug = debug_mode(guard).map_err(|error| failed((Prepare::DebugFuse, error.errno())))?;
    let hwcfg = pmu_hwcfg(guard).map_err(|error| failed((Prepare::DebugFuse, error)))?;
    let region = || {
        let pack = pack.and_then(|pack| pack.pack().ok()).ok_or(-22)?;
        region_image(&pack, layout, debug, hwcfg)
    };
    let buffers = prepare(region, layout, debug, &load, &unload).map_err(failed)?;
    let boot_vector = boot_vector(buffers.region.as_slice())
        .ok_or_else(|| failed((Prepare::PmuFirmware, -22)))?;
    let no_memory = || failed((Prepare::PmuFirmware, -12));
    let mut transport = on_heap::<Transport>().ok_or_else(no_memory)?;
    let mut session = on_heap::<Session>().ok_or_else(no_memory)?;
    // SAFETY: `Topology` holds only integers, for which all zeros is a value.
    let mut topology = unsafe { Heap::<Topology>::zeroed() }.ok_or_else(no_memory)?;
    let pmu = PmuFirmware {
        boot_vector,
        transport: transport.get(),
    };
    let images = Images {
        region: buffers.region.as_slice(),
        tables: buffers.tables.as_slice(),
        load: AcrImage {
            bytes: buffers.load.as_slice(),
            firmware: &load,
        },
        unload: AcrImage {
            bytes: buffers.unload.as_slice(),
            firmware: &unload,
        },
    };
    let mut started = secure_boot::start(guard, session.get(), layout, &images, pmu, |guard| {
        *topology.get() = gp100_gr_init::init(&mut RegsGoldenIo(guard), firmware.sw_nonctx())?;
        Ok(())
    });
    // A stop posted during the last step must not report a running engine.
    if started.is_ok() {
        if let Err(error) = step_gate(pci) {
            started = Err(error);
        }
    }
    if started.is_ok() && unsafe { nv_rs_p100_volt_probe() } != 0 {
        // Diagnostic only: initialize the PMU's VOLT unit from this card's VBIOS
        // and read the LOGIC rail voltage. A failure is noted and the engine
        // still starts. The transport is the one `start` already ran
        // `receive_init` on; a fresh one would report NOT_READY forever.
        volt_probe(guard, layout, transport.get());
    }
    let unload = images.unload;
    let sizes = started.map_err(|error| start_failed(guard, session.get(), unload, error))?;
    Ok(SignedGr {
        ctx_size: sizes.main,
        sizes,
        topology,
        firmware,
        unload_image: buffers.unload,
        session,
    })
}

/// Decodes the live LOGIC-rail VID code from the DCB GPIO lines (bit `n`
/// of the code rides line VIDn, `log == [0, 1]` so the OUT bit is the
/// logical level, inverted when OUT_NEG is set) and converts it with the
/// device's `base + code * scale`. Read-only.
fn vid_decode(
    guard: &mut LockedGpuRegisters,
    gpio: &nv_rs_core::gpu::gp100_voltage::GpioVoltage,
    tables: &nv_rs_core::gpu::gp100_voltage::VoltageTables,
) -> Option<(u8, i64)> {
    let device = tables.device_for_domain(nv_rs_core::gpu::gp100_voltage::DOMAIN_LOGIC)?;
    let mut code = 0u8;
    for n in 0..gpio.vid_lines() as usize {
        let register = gpio.vid_register(n)?;
        let word = guard.read(register).ok()?;
        let level = ((word >> 12) & 1) ^ ((word >> 15) & 1);
        code |= (level as u8) << n;
    }
    let uv = device.gpio_vid_uv(code)?;
    Some((code, uv))
}

/// Drives the DCB VID lines to `code` (OE set, OUT per bit `n`, other bits
/// preserved), settles for the device's settle time, and re-decodes. On a
/// readback mismatch the original code is restored and `Err` returned.
fn vid_set(
    guard: &mut LockedGpuRegisters,
    gpio: &nv_rs_core::gpu::gp100_voltage::GpioVoltage,
    tables: &nv_rs_core::gpu::gp100_voltage::VoltageTables,
    code: u8,
) -> Result<u8, Error> {
    let device = tables
        .device_for_domain(nv_rs_core::gpu::gp100_voltage::DOMAIN_LOGIC)
        .ok_or(Error::Memory)?;
    let original = vid_decode(guard, gpio, tables).map(|(code, _)| code);
    for n in 0..gpio.vid_lines() as usize {
        let register = gpio.vid_register(n).ok_or(Error::Memory)?;
        let word = guard.read(register).map_err(|_| Error::Fault)?;
        let mut next = word | (1 << 13); // OE
        if (code >> n) & 1 != 0 {
            next |= 1 << 12; // OUT high for logical 1
        } else {
            next &= !(1 << 12);
        }
        guard
            .write(register, next)
            .map_err(|_| Error::Fault)?;
    }
    // SAFETY: a bounded busy wait without arguments that could be invalid.
    unsafe { nv_rs_os_busy_us(u32::from(device.settle_time_us).min(1_000)) };
    let readback = vid_decode(guard, gpio, tables).map(|(code, _)| code);
    if readback == Some(code) {
        return Ok(code);
    }
    if let Some(original) = original {
        for n in 0..gpio.vid_lines() as usize {
            if let Some(register) = gpio.vid_register(n) {
                if let Ok(word) = guard.read(register) {
                    let mut next = word | (1 << 13);
                    if (original >> n) & 1 != 0 {
                        next |= 1 << 12;
                    } else {
                        next &= !(1 << 12);
                    }
                    let _ = guard.write(register, next);
                }
            }
        }
        // SAFETY: a bounded busy wait without arguments that could be invalid.
        unsafe { nv_rs_os_busy_us(u32::from(device.settle_time_us).min(1_000)) };
    }
    Err(Error::Fault)
}

/// Builds the VOLT_LOAD parameters from the card's ROM tables and the live
/// VID PWM registers for the LOGIC domain and first rail. `None` on any
/// parse, domain, or PWM-register problem.
#[inline(never)]
fn volt_params(
    guard: &mut LockedGpuRegisters,
    rom_bytes: &[u8],
) -> Option<secure_boot::firmware::VoltLoadParams> {
    let stage = |guard: &LockedGpuRegisters, at: u32| {
        unsafe { nv_rs_bringup_note(guard.pci_token(), NOTE_VOLT_STAGE, at) };
    };
    let rom = match nv_rs_core::gpu::gp100_vbios_tables::Gp100Rom::new(rom_bytes) {
        Ok(rom) => rom,
        Err(_) => {
            stage(guard, 1);
            return None;
        }
    };
    let mut tables = nv_rs_core::gpu::gp100_voltage::VoltageTables::default();
    if nv_rs_core::gpu::gp100_voltage::VoltageTables::from_rom_into(&rom, &mut tables).is_err() {
        stage(guard, 2);
        return None;
    }
    let Some(device) = tables.device_for_domain(nv_rs_core::gpu::gp100_voltage::DOMAIN_LOGIC)
    else {
        stage(guard, 3);
        return None;
    };
    let (raw_period, boot_uv, gpio) = match device.kind {
        // GPIO-VID rail: decode the live code from the DCB VID lines.
        nv_rs_core::gpu::gp100_voltage::DEVICE_TYPE_1 => {
            let Ok(gpio) = nv_rs_core::gpu::gp100_voltage::gpio_voltage(&rom) else {
                stage(guard, 5);
                return None;
            };
            let Some(pin) = gpio.vids.first().and_then(|vid| vid.as_ref()).map(|vid| vid.line)
            else {
                stage(guard, 5);
                return None;
            };
            // Diagnostic: note each VID entry as stage 0x900 + n, value
            // (row << 8) | line.
            for (n, vid) in gpio.vids.iter().enumerate().take(7) {
                if let Some(vid) = vid {
                    unsafe {
                        nv_rs_bringup_note(
                            guard.pci_token(),
                            NOTE_VOLT_STAGE,
                            0x900 + n as u32 * 0x100 + (u32::from(vid.row) << 8) | u32::from(vid.line),
                        )
                    };
                }
            }
            let Some((_, uv)) = vid_decode(guard, &gpio, &tables) else {
                stage(guard, 6);
                return None;
            };
            if uv < 500_000 || uv > 1_200_000 {
                stage(guard, 7);
                return None;
            }
            let period = guard
                .read(nv_rs_core::gpu::gp100_voltage::VID_PWM_PERIOD_BASE)
                .map(|word| word & 0x0fff)
                .unwrap_or(0);
            // Template 0x900 is indexed by GPIO *line* (sub-entries set
            // `1 << line` for line <= 9), not by VID function as
            // `gpio.vid_mask` is. Lines 0,1,2,6,7 -> 0xc7.
            let line_mask = gpio
                .vids
                .iter()
                .filter_map(|vid| vid.as_ref())
                .filter(|vid| vid.line < 10)
                .fold(0u8, |mask, vid| mask | (1u8 << vid.line));
            let max_code = ((i64::from(device.base_uv) - i64::from(device.min_uv))
                / (-i64::from(device.scale_uv)))
            .clamp(0, 127);
            let code = ((i64::from(device.base_uv) - uv) / (-i64::from(device.scale_uv))).clamp(0, max_code);
            let boot_uv = (i64::from(device.base_uv) + code * i64::from(device.scale_uv)) as u32;
            (period, boot_uv, Some((line_mask, pin)))
        }
        // PWM rail: read the live period/duty registers.
        nv_rs_core::gpu::gp100_voltage::DEVICE_PSV => {
            let Some((period_reg, duty_reg)) = device.pwm_registers() else {
                stage(guard, 5);
                return None;
            };
            let (Ok(period_word), Ok(duty_word)) =
                (guard.read(period_reg), guard.read(duty_reg))
            else {
                stage(guard, 6);
                return None;
            };
            let (period, duty) = (period_word & 0x0fff, duty_word & 0x0fff);
            let Some(boot_uv) = device
                .pwm_uv(duty, period)
                .filter(|uv| (500_000..=1_200_000).contains(uv))
                .map(|uv| uv as u32)
            else {
                stage(guard, 7);
                return None;
            };
            (period, boot_uv, None)
        }
        kind => {
            stage(guard, 0x400 | u32::from(kind));
            return None;
        }
    };
    unsafe { nv_rs_bringup_note(guard.pci_token(), NOTE_VOLT_STAGE, boot_uv) };
    unsafe { nv_rs_bringup_note(guard.pci_token(), NOTE_VOLT_STAGE, (device.settle_time_us as u32) << 16 | u32::from(device.frequency_hz as u8)) };
    // Diagnostic: dump the two u32 words past the 24-byte volt-device
    // record. Stock's kind-1 record build feeds super +0x08 from a
    // header word past the parsed record (rbp - 0x18 << 6); these
    // notes pin which word that is. Note 0x2000|idx, value = word,
    // 0x2fff if the record is not found.
    let mut raw_word7: Option<u32> = None;
    {
        let mut want = [0u8; 24];
        want[0] = device.kind;
        want[1] = device.volt_domain;
        idx::put_u16(&mut want, 2, device.settle_time_us);
        idx::put_u32(&mut want, 4, device.frequency_hz & 0x00ff_ffff);
        want[7] = 0xff;
        idx::put_u32(&mut want, 8, device.min_uv & 0x00ff_ffff);
        idx::put_u32(&mut want, 12, device.max_uv & 0x00ff_ffff);
        idx::put_u32(&mut want, 16, device.base_uv & 0x00ff_ffff);
        want[19] = device.steps;
        idx::put_u32(&mut want, 20, device.scale_uv as u32 & 0x00ff_ffff);
        let mut found = None;
        if rom_bytes.len() >= 32 {
            for off in 0..=rom_bytes.len() - 32 {
                if idx::eq(&rom_bytes[off..off + 24], &want) {
                    found = Some(off);
                    break;
                }
            }
        }
        match found {
            Some(off) => {
                for word_idx in 6..10u32 {
                    let word = idx::u32(&rom_bytes, off + (word_idx as usize * 4));
                    if word_idx == 7 {
                        raw_word7 = Some(word);
                    }
                    unsafe {
                        nv_rs_bringup_note(guard.pci_token(), NOTE_VOLT_STAGE, 0x2000 | word_idx)
                    };
                    unsafe { nv_rs_bringup_note(guard.pci_token(), NOTE_VOLT_STAGE, word) };
                }
            }
            None => unsafe { nv_rs_bringup_note(guard.pci_token(), NOTE_VOLT_STAGE, 0x2fff) },
        }
    }
    let sram_dev = tables.device_for_domain(nv_rs_core::gpu::gp100_voltage::DOMAIN_SRAM);
    let _ = raw_word7;
    // Stock's template 0x874/0x878 are `base + code * scale` by
    // construction (compact-record bytes 7/11 are codes), so the
    // super +0x0c/+0x10 bounds must sit on the voltage ladder: the
    // raw perf-table min_uv (779,964) is not a reachable voltage.
    // Round each bound to the nearest code.
    let ladder = |uv: u32| -> u32 {
        let den = -i64::from(device.scale_uv);
        if den <= 0 {
            return uv;
        }
        let code = (i64::from(device.base_uv) - i64::from(uv) + den / 2) / den;
        (i64::from(device.base_uv) + code * i64::from(device.scale_uv)) as u32
    };
    let bounds = (ladder(device.min_uv), ladder(device.max_uv));
    // Super +0x08 = compact-record byte 13 << 6; byte 13 = 2 gives
    // 128, the same switch delay the PWM entry uses.
    let super_08 = 128;
    let sram = sram_dev.and_then(|sram| {
        sram.pwm_period().map(|raw_period| {
            secure_boot::firmware::SramDeviceParams {
                raw_period,
                base_uv: sram.base_uv as i32,
                scale_uv: sram.scale_uv,
                bounds: (sram.min_uv, sram.max_uv),
            }
        })
    });
    let map_eq = |value: u8| if value == u8::MAX { 0xffff } else { u16::from(value) };
    // The SRAM rail's boot voltage comes from its own PWM duty/period.
    let sram_rail = sram_dev.and_then(|sram| {
        let (period_reg, duty_reg) = sram.pwm_registers()?;
        let Ok(period_word) = guard.read(period_reg) else { return None };
        let Ok(duty_word) = guard.read(duty_reg) else { return None };
        let boot_uv = sram
            .pwm_uv(duty_word & 0x0fff, period_word & 0x0fff)
            .filter(|uv| (500_000..=1_200_000).contains(uv))
            .map(|uv| uv as u32)?;
        let vfe = &tables.rails()[1].vfe_equations;
        Some((
            nv_rs_core::gpu::pmu_volt::VoltRailEquations {
                reliability: map_eq(vfe[0]),
                alt_reliability: map_eq(vfe[1]),
                over_voltage: map_eq(vfe[2]),
                minimum: map_eq(vfe[4]),
                margin: map_eq(vfe[5]),
                leakage: 0,
                dynamic: 0xff,
            },
            boot_uv,
        ))
    });
    let vfe = &tables.rails()[0].vfe_equations;
    Some(secure_boot::firmware::VoltLoadParams {
        raw_period,
        boot_uv,
        base_uv: device.base_uv as i32,
        scale_uv: device.scale_uv,
        bounds,
        sram,
        super_08,
        equations: nv_rs_core::gpu::pmu_volt::VoltRailEquations {
            reliability: map_eq(vfe[0]),
            alt_reliability: map_eq(vfe[1]),
            over_voltage: map_eq(vfe[2]),
            minimum: map_eq(vfe[4]),
            margin: map_eq(vfe[5]),
            leakage: 0,
            dynamic: 0xff,
        },
        domain_hal: tables.domain_hal,
        gpio,
        sram_rail,
    })
}

/// The ROM image, read word by word through the PROM window, with the number
/// of bytes read. `None` on allocation failure.
fn read_rom(guard: &mut LockedGpuRegisters) -> Option<(HeapBuf, usize)> {
    let mut rom = HeapBuf::alloc(0x20000)?;
    let mut read_bytes = 0usize;
    for offset in (0..0x20000).step_by(4) {
        match guard.read(gp100_inforom::PROM_BASE as u32 + offset as u32) {
            Ok(word) => {
                idx::put_u32(rom.as_mut_slice(), offset, word);
                read_bytes = offset + 4;
            }
            Err(_) => break,
        }
    }
    Some((rom, read_bytes))
}

/// Whether the LOGIC rail reads at or above 950 mV, i.e. the host raised it
/// via DCB GPIO lines after the signed start. `false` on any parse or read
/// problem, so the caller keeps the boot-voltage clock cap.
pub fn voltage_raised(guard: &mut LockedGpuRegisters) -> bool {
    let Some((rom, read_bytes)) = read_rom(guard) else {
        return false;
    };
    if read_bytes < 0x10000 {
        return false;
    }
    let Ok(parsed) = nv_rs_core::gpu::gp100_vbios_tables::Gp100Rom::new(&rom.as_slice()[..read_bytes])
    else {
        return false;
    };
    let mut tables = nv_rs_core::gpu::gp100_voltage::VoltageTables::default();
    if nv_rs_core::gpu::gp100_voltage::VoltageTables::from_rom_into(&parsed, &mut tables).is_err() {
        return false;
    }
    let Ok(gpio) = nv_rs_core::gpu::gp100_voltage::gpio_voltage(&parsed) else {
        return false;
    };
    vid_decode(guard, &gpio, &tables).is_some_and(|(_, uv)| uv >= 950_000)
}

/// Diagnostic only: after a signed start, read the GP100 LOGIC rail through
/// the PMU firmware and log it. Any failure is noted and the engine still
/// starts; nothing here moves a clock or a voltage.
#[inline(never)]
fn volt_probe(
    guard: &mut LockedGpuRegisters,
    layout: Layout,
    transport: &mut nv_rs_core::gpu::pmu_fbq::Transport,
) {
    let pci = guard.pci_token();
    let fail = |error: Error| unsafe { nv_rs_bringup_note(pci, NOTE_VOLT_PROBE_FAILED, error.errno() as u32) };
    let Some((rom, read_bytes)) = read_rom(guard) else {
        fail(Error::Memory);
        return;
    };
    if read_bytes < 0x10000 {
        fail(Error::Memory);
        return;
    }
    // GPIO-VID rail (type 1, as on both P100 images): decode the live VID
    // code from the DCB lines instead of staging a PWM VOLT_DEVICE entry.
    if let Ok(parsed) =
        nv_rs_core::gpu::gp100_vbios_tables::Gp100Rom::new(&rom.as_slice()[..read_bytes])
    {
        let mut tables = nv_rs_core::gpu::gp100_voltage::VoltageTables::default();
        if nv_rs_core::gpu::gp100_voltage::VoltageTables::from_rom_into(&parsed, &mut tables)
            .is_ok()
            && tables
                .device_for_domain(nv_rs_core::gpu::gp100_voltage::DOMAIN_LOGIC)
                .is_some_and(|device| {
                    device.kind == nv_rs_core::gpu::gp100_voltage::DEVICE_TYPE_1
                })
            && let Ok(gpio) = nv_rs_core::gpu::gp100_voltage::gpio_voltage(&parsed)
            && let Some((code, uv)) = vid_decode(guard, &gpio, &tables)
        {
            unsafe {
                nv_rs_bringup_note(pci, NOTE_VOLT_VID_CODE, code as u32);
                nv_rs_bringup_note(pci, NOTE_VOLT_VID_UV, uv as u32);
                if let Some(device) = tables
                    .device_for_domain(nv_rs_core::gpu::gp100_voltage::DOMAIN_LOGIC)
                {
                    nv_rs_bringup_note(pci, NOTE_VOLT_DEV_MIN, device.min_uv);
                    nv_rs_bringup_note(pci, NOTE_VOLT_DEV_MAX, device.max_uv);
                    nv_rs_bringup_note(pci, NOTE_VOLT_DEV_BASE, device.base_uv);
                    nv_rs_bringup_note(pci, NOTE_VOLT_DEV_SCALE, device.scale_uv as u32);
                    // Opt-in only: drive a new VID code, then verify by
                    // re-decoding. The voltage only moves when readback
                    // confirms the code; a mismatch restores the boot code.
                    let target = unsafe { nv_rs_p100_vid_code() };
                    if (1..=127).contains(&target) {
                        let target = target as u8;
                        let in_bounds = device
                            .gpio_vid_uv(target)
                            .is_some_and(|uv| uv >= i64::from(device.min_uv) && uv <= i64::from(device.max_uv));
                        if in_bounds {
                            match vid_set(guard, &gpio, &tables, target) {
                                Ok(code) => {
                                    unsafe {
                                        nv_rs_bringup_note(pci, NOTE_VOLT_VID_SET, code as u32);
                                        if let Some(uv) = device.gpio_vid_uv(code) {
                                            nv_rs_bringup_note(pci, NOTE_VOLT_VID_SET_UV, uv as u32);
                                        }
                                    }
                                }
                                Err(error) => unsafe {
                                    nv_rs_bringup_note(pci, NOTE_VOLT_VID_SET_FAILED, error.errno() as u32)
                                },
                            }
                        } else {
                            unsafe {
                                nv_rs_bringup_note(pci, NOTE_VOLT_VID_SET_FAILED, (-22i32) as u32)
                            }
                        }
                    }
                }
            }
            // Fall through: the GPIO VOLT_LOAD below stages the rail the
            // same way, then volt_get reads it back through the PMU.
        }
    }
    let Some(params) = volt_params(guard, &rom.as_slice()[..read_bytes]) else {
        unsafe { nv_rs_bringup_note(pci, NOTE_VOLT_PARAMS_FAILED, read_bytes as u32) };
        return;
    };
    if let Err(error) = secure_boot::firmware::volt_load(guard, layout.surface(), transport, &params)
    {
        fail(error);
        return;
    }
    if let Err(error) = secure_boot::firmware::volt_get(guard, layout.surface(), transport) {
        fail(error);
    }
    let target_khz = unsafe { nv_rs_p100_clock_move() };
    if target_khz != 0 {
        // The clock and P-state tables are too large for the kernel stack:
        // parse them into heap storage and hand the firmware references.
        let clock_result: Result<(), Error> = (|| {
            let parsed = nv_rs_core::gpu::gp100_vbios_tables::Gp100Rom::new(&rom.as_slice()[..read_bytes])
                .map_err(|_| Error::Firmware)?;
            // SAFETY: all-zero is a valid bit pattern for these tables (every
            // field is zero-initialized by `from_rom_into`).
            let mut tables = unsafe { Heap::<nv_rs_core::gpu::gp100_clock_tables::ClockTables>::zeroed() }
                .ok_or(Error::Memory)?;
            nv_rs_core::gpu::gp100_clock_tables::ClockTables::from_rom_into(&parsed, tables.get())
                .map_err(|_| Error::Firmware)?;
            // SAFETY: same all-zero validity argument.
            let mut pstates = unsafe { Heap::<nv_rs_core::gpu::gp100_perf_tables::Pstates>::zeroed() }
                .ok_or(Error::Memory)?;
            nv_rs_core::gpu::gp100_perf_tables::Pstates::from_rom_into(&parsed, pstates.get())
                .map_err(|_| Error::Firmware)?;
            let mut vtables = nv_rs_core::gpu::gp100_voltage::VoltageTables::default();
            nv_rs_core::gpu::gp100_voltage::VoltageTables::from_rom_into(&parsed, &mut vtables)
                .map_err(|_| Error::Firmware)?;
            let mut message = HeapBuf::alloc(
                nv_rs_core::gpu::gp100_operating_point::MESSAGE_BYTES,
            )
            .ok_or(Error::Memory)?;
            idx::zero(message.as_mut_slice());
            let sram_boot_uv = params
                .sram_rail
                .map(|(_, boot_uv)| boot_uv)
                .unwrap_or(800_000);
            secure_boot::firmware::clock_move(
                guard,
                layout.surface(),
                transport,
                tables.as_ref(),
                pstates.as_ref(),
                &vtables,
                target_khz,
                sram_boot_uv,
                message.as_mut_slice(),
            )
        })();
        if let Err(error) = clock_result {
            fail(error);
        }
    }
}

/// Logs why the library's start failed. It has undone by then what it could.
#[inline(never)]
fn start_failed(
    guard: &mut LockedGpuRegisters,
    session: &mut Session,
    unload: AcrImage<'_>,
    error: Error,
) -> i32 {
    let pci = guard.pci_token();
    let what = match error {
        Error::Refused => {
            c"gp100_signed_gr: this board refuses the signed ACR firmware (PMU mailbox 0x10)"
        }
        Error::Busy => {
            c"gp100_signed_gr: not started, an earlier driver left a runlist or BAR1 in use; the card was left as it was, reboot the machine"
        }
        Error::Protected => {
            c"gp100_signed_gr: not started, an earlier driver or start left a video memory region protected; cut the machine's power"
        }
        Error::Voltage => {
            c"gp100_signed_gr: a voltage register CHANGED while the PMU firmware ran; shut the machine down; see bringup notes 4c470367 and 4c47037c"
        }
        Error::Unreadable => {
            c"gp100_signed_gr: a voltage register did not read while the PMU firmware ran, see bringup notes 4c47037d and 4c47033x"
        }
        Error::PmuFirmware => {
            c"gp100_signed_gr: the PMU firmware did not answer as expected, see bringup notes 4c47037x and 4c47038x"
        }
        Error::Stopped => c"gp100_signed_gr: not started, a stop was requested before the next firmware step",
        _ => c"gp100_signed_gr: FECS and GPCCS did not start, see bringup notes 4c47033x",
    };
    log(pci, what, error.errno());
    finish(pci, guard, session, Some(unload));
    error.errno()
}

/// Compares the voltage while the card is in use, with the registers locked for a dozen reads. A
/// change, or a register that does not read, stops the PMU's firmware and refuses every later open.
/// What is open runs on, so that a program can end and the card can be released. A PMU that could
/// not be stopped is tried again at each call, and the log says so once.
/// # Safety
/// Sleepable process context, and the caller holds no register guard.
#[inline(never)]
pub(super) unsafe fn check_in_use(lease: &GpuLease, gr: &mut SignedGr) {
    // SAFETY: the caller's contract.
    let Ok(mut guard) = (unsafe { lease.lock_register_io() }) else {
        // Only for a card that is marked as removed, and a removal waits for this worker first.
        return;
    };
    let session = gr.session.get();
    let again = session.pmu_runs() && (session.distrusted() || session.unreadable());
    let result = secure_boot::check_in_use(&mut guard, session);
    let pci = guard.pci_token();
    for (what, error) in lines_in_use(again, result, session.pmu_runs()).into_iter().flatten() {
        log(pci, what, error);
    }
    if result.is_err() && !again {
        refuse_if_stopped(pci, session);
    }
}

/// What a check while the card is in use tells the log. `again`: an earlier one has found something
/// and could not stop the PMU.
fn lines_in_use(again: bool, result: Result<(), Error>, pmu_runs: bool) -> [Option<Line>; 2] {
    let error = match result {
        Ok(()) if again => return [Some((c"gp100_signed_gr: the PMU is stopped now", 0)), None],
        Err(error) if !again => error,
        _ => return [None, None],
    };
    let what = if error == Error::Voltage {
        c"gp100_signed_gr: a voltage register CHANGED while the card was in use; end every program and shut the machine down"
    } else {
        c"gp100_signed_gr: a voltage register does not read any more; end every program on this card"
    };
    [Some((what, error.errno())), pmu_runs.then_some(PMU_RUNS)]
}

/// Stops the falcons and releases the region. The caller has stopped every channel. No error
/// returns before the falcons are stopped.
#[inline(never)]
pub(super) fn retire(guard: &mut LockedGpuRegisters, gr: SignedGr) -> Result<(), i32> {
    #[cfg(test)]
    tests::retired();
    let pci = guard.pci_token();
    let SignedGr {
        firmware,
        unload_image,
        mut session,
        ..
    } = gr;
    let session = session.get();
    // `start` has parsed the same bytes. Should they have changed, the falcons are stopped anyway.
    let unload = firmware.unload_acr().ok();
    if unload.is_none() {
        let what = c"gp100_signed_gr: the unload firmware in memory is damaged";
        log(pci, what, -22);
    }
    let unload = unload.as_ref().map(|firmware| AcrImage {
        bytes: unload_image.as_slice(),
        firmware,
    });
    release(pci, guard, session, unload)
}

/// The last part of [`retire`]. When the first try fails and the second one of [`finish`] leaves
/// nothing behind, the release worked: the next open is as good as any other.
#[inline(never)]
fn release<H: Host>(
    pci: *mut c_void,
    host: &mut H,
    session: &mut Session,
    unload: Option<AcrImage<'_>>,
) -> Result<(), i32> {
    let result = secure_boot::stop(host, session, unload);
    if let Err(error) = result {
        let what = match error {
            Error::Voltage => {
                c"gp100_signed_gr: a voltage register CHANGED while the card was open; shut the machine down"
            }
            Error::Unreadable => {
                c"gp100_signed_gr: a voltage register did not read when the card was released"
            }
            _ => c"gp100_signed_gr: the graphics engine was not released cleanly",
        };
        log(pci, what, error.errno());
    }
    finish(pci, host, session, unload);
    match (result, Stop::of(session)) {
        (Err(error), Some(_)) => Err(error.errno()),
        (Err(_), None) => {
            log(pci, c"gp100_signed_gr: the second try put everything back", 0);
            Ok(())
        }
        (Ok(()), _) => Ok(()),
    }
}

/// The registers cannot be locked, so [`retire`] cannot run: the region stays protected, and the
/// PMU's firmware runs on with nobody to compare the voltage.
pub(super) fn not_released(pci: *mut c_void, error: i32) {
    let what = c"gp100_signed_gr: no access to the registers, the region was not released";
    log(pci, what, error);
    log_protected(pci);
    log(pci, PMU_RUNS.0, PMU_RUNS.1);
    refuse(pci, Stop::Restore);
}

#[cfg(test)]
#[path = "gp100_signed_gr_tests.rs"]
pub(crate) mod tests;

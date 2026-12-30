use super::*;
use crate::uvm_interface_ffi::sha256;
use core::{
    cell::Cell,
    ptr,
    sync::atomic::{AtomicI32, Ordering},
};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    firmware_pack::{MAGIC, VERSION},
    pascal_sm_order::MAX_GPCS,
    gr_golden::PascalTopology,
    legacy_hal::chip::ChipId,
    registers::RegisterIo,
    stage::GPU_IS_LOST,
};
use std::collections::HashMap;

unsafe extern "C" {
    fn fixture_firmware_file_set(slot: u32, name: *const u8, data: *const u8, size: usize);
    safe fn fixture_firmware_held() -> u32;
    safe fn fixture_gp100_signed_gr_set(on: bool);
    safe fn fixture_gp100_signed_gr_cancel_set(on: bool);
    safe fn fixture_gp100_signed_gr_active() -> bool;
    safe fn fixture_legacy_fw_log_take() -> *const core::ffi::c_char;
}

/// Calls the closure when it is dropped, so also when a test panics.
pub(crate) struct Restore<F: Fn()>(pub(crate) F);

impl<F: Fn()> Drop for Restore<F> {
    fn drop(&mut self) {
        (self.0)()
    }
}

std::thread_local! {
    /// [`start`] gives [`running`] instead of a real start.
    static START_WORKS: Cell<bool> = const { Cell::new(false) };
    /// The calls of [`retire`].
    static RETIRED: Cell<u32> = const { Cell::new(0) };
}

pub(super) fn start_works() -> bool {
    START_WORKS.get()
}

pub(super) fn retired() {
    RETIRED.set(RETIRED.get() + 1);
}

/// `test` with a start that works, and how often the region was released.
pub(crate) fn with_working_start<T>(test: impl FnOnce() -> T) -> (T, u32) {
    RETIRED.set(0);
    START_WORKS.set(true);
    let _restore = Restore(|| START_WORKS.set(false));
    let result = test();
    (result, RETIRED.get())
}

/// Six GPCs of five TPCs, as on a full GP100.
fn test_topology() -> Topology {
    Topology {
        pascal: PascalTopology {
            ppc_tpc_counts: [[3, 2, 0]; 6],
            ppc_tpc_masks: [[0x15, 0x0a, 0]; 6],
            ppc_masks: [3; 6],
            max_tpc_per_ppc: 3,
            min_tpc_per_ppc: 2,
            gpc_max: 6,
            tpc_max: 5,
        },
        tpcs: [5; MAX_GPCS],
        gpc_count: 6,
        tpc_count: 30,
        rop_count: 8,
    }
}

/// What [`start`] returns, without anything behind it on the card.
pub(super) fn running(firmware: Firmware) -> SignedGr {
    let sizes = ContextSizes { main: 0xb_0f00, zcull: 0, pm: 0 };
    // SAFETY: `Topology` holds only integers, for which all zeros is a value.
    let mut topology = unsafe { Heap::<Topology>::zeroed() }.unwrap();
    *topology.get() = test_topology();
    SignedGr {
        ctx_size: sizes.main,
        sizes,
        topology,
        firmware,
        unload_image: HeapBuf::alloc(4).unwrap(),
        session: on_heap().unwrap(),
    }
}

fn forget_stops() {
    for slot in &STOPS.0 {
        slot.store(0, Ordering::Release);
    }
}

/// `run` while the card of `pci` is stopped.
pub(crate) fn with_test_stop<T>(pci: *mut c_void, run: impl FnOnce() -> T) -> T {
    STOPS.add(card(pci), Stop::Firmware);
    let _restore = Restore(forget_stops);
    run()
}

/// Why the card of `pci` is stopped, or 0. It is not any more after this.
pub(crate) fn take_stop(pci: *mut c_void) -> u32 {
    // SAFETY: the stub of the PCI address takes any token.
    let reason = unsafe { nv_rs_gp100_stop_reason(pci) };
    forget_stops();
    reason
}

/// The log lines of this module since the last call.
pub(crate) fn log_lines() -> String {
    // SAFETY: a string that stays as it is until the next call.
    let lines = unsafe { CStr::from_ptr(fixture_legacy_fw_log_take()) };
    lines.to_str().unwrap().into()
}

/// The error of [`nv_rs_boot_input_sha256`], 0 when it works.
static NO_SHA256: AtomicI32 = AtomicI32::new(0);

/// Stands for the function of `gpu_owner.c`, which asks the kernel's crypto API.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_boot_input_sha256(
    buffer: *const c_void,
    bytes: usize,
    out: *mut [u8; 32],
) -> i32 {
    let error = NO_SHA256.load(Ordering::Relaxed);
    if error == 0 {
        // SAFETY: the caller passes `bytes` readable bytes and room for the result.
        unsafe { *out = sha256(core::slice::from_raw_parts(buffer.cast(), bytes)) };
    }
    error
}

/// The firmware files of one test, under the names the driver asks for. The contents are made up;
/// only the structure is that of the real files.
pub(crate) struct Files {
    pack: Vec<u8>,
    bootloader: Vec<u8>,
    unload: Vec<u8>,
}

fn words(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// A container with these records, stored as they are and with their checksums.
fn pack(records: &[(u32, Vec<u8>)]) -> Vec<u8> {
    pack_with(records, |_, stored| sha256(stored))
}

/// The same, with the checksum that `checksum` returns for a record's index and bytes.
fn pack_with(records: &[(u32, Vec<u8>)], checksum: impl Fn(usize, &[u8]) -> [u8; 32]) -> Vec<u8> {
    let count = records.len();
    let mut bytes = MAGIC.to_vec();
    bytes.extend(words(&[VERSION, count as u32]));
    bytes.extend([0; 32]);
    let mut at = (48 + 64 * count) as u32;
    for (index, (descriptor, stored)) in records.iter().enumerate() {
        let size = stored.len() as u32;
        bytes.extend(words(&[*descriptor, 0, 0, size, size, 0, at, 0]));
        bytes.extend(checksum(index, stored));
        at += size;
    }
    records.iter().for_each(|(_, stored)| bytes.extend(stored));
    bytes
}

/// `struct nvfw_hs_load_header`: code, data and one app of an image of 0x600 bytes or more.
const LOAD_HEADER: [u32; 9] = [0, 0x100, 0x200, 0x400, 1, 0x100, 0x100, 0, 0];

/// The records of the region that are not packed: the layouts of FECS and GPCCS, then the
/// signatures of [`FALCONS`].
fn stored_records() -> [u32; 5] {
    let [_, _, fecs, fecs_signature, _, gpccs, gpccs_signature, _, _, pmu_signature] =
        wpr_blob::GP100_IMAGE_RECORDS;
    [fecs, gpccs, fecs_signature, gpccs_signature, pmu_signature]
}

const FALCONS: [u32; 3] = [wpr_blob::FALCON_FECS, wpr_blob::FALCON_GPCCS, wpr_blob::FALCON_PMU];

/// `struct lsf_signature_v1` with nothing in it but the id of its Falcon.
fn signature(falcon: u32) -> Vec<u8> {
    let mut signature = [0; 48];
    signature[18] = falcon;
    words(&signature)
}

/// Every record a start needs. `register` is the only one of PGRAPH's register list.
fn records(register: u32) -> Vec<(u32, Vec<u8>)> {
    // Of the region's packed records only the checksums are looked at here, and that they unpack.
    // What is in them is checked when `wpr_blob` makes the region of them, and its tests do that.
    let region = wpr_blob::GP100_IMAGE_RECORDS.into_iter();
    let mut records: Vec<_> = region
        .map(|descriptor| (descriptor, words(&[descriptor; 48])))
        .collect();
    for (descriptor, size) in ACR_RECORDS {
        records.push((descriptor, vec![0; size]));
    }
    let mut set = |descriptor, bytes| {
        let record = records.iter_mut().find(|record| record.0 == descriptor);
        record.unwrap().1 = bytes;
    };
    let netlist = words(&[0, 1, REGION_NONCTX, 8, 20, register, 0]);
    set(wpr_blob::GP100_NETLIST, netlist);
    let [fecs, gpccs, signatures @ ..] = stored_records();
    set(fecs, vec![0; 24]);
    set(gpccs, vec![0; 24]);
    for (descriptor, falcon) in signatures.into_iter().zip(FALCONS) {
        set(descriptor, signature(falcon));
    }
    set(ACR_RECORDS[1].0, words(&LOAD_HEADER));
    set(ACR_RECORDS[4].0, words(&[0x200]));
    records
}

/// `struct nvfw_bin_hdr`, then the header, then the image.
fn container(header: &[u32], image: usize) -> Vec<u8> {
    let image_at = 24 + 4 * header.len();
    let total = image_at + image;
    let mut bytes = words(&[0x10de, 1, total as u32, 24, image_at as u32, image as u32]);
    bytes.extend(words(header));
    bytes.resize(total, 0);
    bytes
}

const REGISTER: u32 = 0x40_4154;
/// Where a record's header has its size after unpacking and its flags; bit 0 means "packed".
const DECODED_SIZE: usize = 12;
const FLAGS: usize = 20;

impl Files {
    pub(crate) fn good() -> Self {
        // `struct nvfw_hs_header`: the debug and the production signature, the file offsets of the
        // patch location and of the signature index, the load header; then what they name.
        let mut unload = vec![56, 16, 72, 16, 88, 92, 96, 36];
        unload.extend([0; 8]);
        unload.extend([0x200, 0]);
        unload.extend(LOAD_HEADER);
        Self {
            pack: pack(&records(REGISTER)),
            bootloader: container(&[0xfd, 0, 0, 0x100, 0, 0], 0x100),
            unload: container(&unload, 0x600),
        }
    }

    pub(crate) fn without_unload_image() -> Self {
        Self { unload: Vec::new(), ..Self::good() }
    }

    /// Runs `test` with these files installed, an empty one missing, and with the parameter on.
    pub(crate) fn installed<T>(&self, test: impl FnOnce() -> T) -> T {
        let installed = Restore(|| {
            fixture_gp100_signed_gr_set(false);
            for slot in 0..3 {
                // SAFETY: takes the file out.
                unsafe { fixture_firmware_file_set(slot, ptr::null(), ptr::null(), 0) };
            }
        });
        let names = [
            c"nvidia-rs/580.178.04/gp100.fw",
            ACR_BOOTLOADER,
            ACR_UNLOAD,
        ];
        let files = [&self.pack, &self.bootloader, &self.unload];
        for (slot, (name, file)) in (0..).zip(names.into_iter().zip(files)) {
            let data = if file.is_empty() { ptr::null() } else { file.as_ptr() };
            // SAFETY: name and file outlive `installed`, which takes them out again.
            unsafe { fixture_firmware_file_set(slot, name.as_ptr().cast(), data, file.len()) };
        }
        let held = fixture_firmware_held();
        fixture_gp100_signed_gr_set(true);
        let result = test();
        drop(installed);
        assert_eq!(fixture_firmware_held(), held, "a file was not released");
        result
    }

    /// What [`collect`] makes of the installed files.
    fn collected() -> Result<Firmware, Failed> {
        let pci = ptr::null_mut();
        // SAFETY: the stubs of the loader, the notes and the log take any token.
        unsafe {
            let pack = LoadedPack::request_legacy(pci, ChipId::Gp100);
            collect(pci, pack.as_ref().map_err(|error| error.errno()))
        }
    }

    /// [`running`] with these files while `test` runs, which has to release them.
    pub(crate) fn with_running<T>(&self, test: impl FnOnce(SignedGr) -> T) -> T {
        self.installed(|| test(running(Self::collected().ok().unwrap())))
    }

    /// What [`collect`] says about them.
    fn failure(&self) -> Option<(Prepare, i32)> {
        self.installed(|| Self::collected().err())
    }

    /// The same, and `name` has to be in the log line about it.
    fn failure_naming(&self, name: &str) -> Option<(Prepare, i32)> {
        log_lines();
        let failed = self.failure()?;
        report(ptr::null_mut(), failed);
        let lines = log_lines();
        assert!(lines.contains(name), "{failed:?} without {name}: {lines}");
        Some(failed)
    }

    fn with_records(change: impl FnOnce(&mut Vec<(u32, Vec<u8>)>)) -> Self {
        let mut records = records(REGISTER);
        change(&mut records);
        Self { pack: pack(&records), ..Self::good() }
    }

    fn with_record(descriptor: u32, bytes: Vec<u8>) -> Self {
        Self::with_records(|records| {
            let record = records.iter_mut().find(|record| record.0 == descriptor);
            record.unwrap().1 = bytes;
        })
    }

    /// The same files with another word in the header of a record.
    fn with_header(mut self, descriptor: u32, field: usize, value: u32) -> Self {
        let records = records(REGISTER);
        let index = records.iter().position(|record| record.0 == descriptor);
        let at = 48 + 64 * index.unwrap() + field;
        self.pack[at..at + 4].copy_from_slice(&value.to_le_bytes());
        self
    }

    /// The start is refused because of this record.
    fn lacks(&self, descriptor: u32) {
        let failed = self.failure_naming("gp100.fw lacks a usable record");
        assert_eq!(failed, Some((Prepare::AcrRecords, -22)), "{descriptor:#x}");
    }

    fn without_record(descriptor: u32) -> Self {
        Self::with_records(|records| records.retain(|record| record.0 != descriptor))
    }
}

#[test]
fn a_complete_set_of_files_is_accepted() {
    assert_eq!(Files::good().failure(), None);
}

#[test]
fn a_missing_file_is_named() {
    let good = Files::good;
    // The caller has the line about a pack that is missing or no container.
    let files = Files { pack: Vec::new(), ..good() };
    assert_eq!(files.failure(), Some((Prepare::Pack, -2)));
    let files = Files { pack: vec![0; 64], ..good() };
    assert_eq!(files.failure(), Some((Prepare::Pack, -22)));
    let files = Files { bootloader: Vec::new(), ..good() };
    assert_eq!(files.failure_naming("acr/bl.bin"), Some((Prepare::BootloaderFile, -2)));
    let files = Files::without_unload_image();
    assert_eq!(files.failure_naming("acr/ucode_unload.bin"), Some((Prepare::UnloadFile, -2)));
}

#[test]
fn a_file_of_another_version_or_a_damaged_one_is_refused() {
    let good = Files::good;
    let cut = |mut file: Vec<u8>| {
        file.truncate(file.len() - 4);
        file
    };
    let gpccs_image = 0x114_a478;
    let pack_name = "nvidia-rs/580.178.04/gp100.fw";
    for (files, name, failed) in [
        // An older extractor wrote no graphics records.
        (Files::without_record(gpccs_image), pack_name, (Prepare::Pack, -22)),
        (Files::without_record(ACR_RECORDS[0].0), pack_name, (Prepare::AcrRecords, -2)),
        (
            Files::with_record(ACR_RECORDS[0].0, vec![0; 0x2f00]),
            pack_name,
            (Prepare::AcrRecords, -22),
        ),
        // More than one app.
        (
            Files::with_record(ACR_RECORDS[1].0, words(&[0, 0x100, 0x200, 0x400, 2, 0x100, 0x100, 0, 0])),
            "the ACR in gp100.fw",
            (Prepare::LoadFirmware, -22),
        ),
        (
            Files::with_record(wpr_blob::GP100_NETLIST, vec![0; NETLIST_BYTES + 4]),
            pack_name,
            (Prepare::Netlist, -22),
        ),
        // No register list, and one that names a register of the PMU.
        (
            Files::with_record(wpr_blob::GP100_NETLIST, words(&[0, 0])),
            pack_name,
            (Prepare::NonContextList, -22),
        ),
        (
            Files { pack: pack(&records(0x10_a100)), ..good() },
            pack_name,
            (Prepare::NonContextList, -22),
        ),
        (
            Files { bootloader: cut(good().bootloader), ..good() },
            "acr/bl.bin",
            (Prepare::LoadFirmware, -22),
        ),
        (
            Files { unload: cut(good().unload), ..good() },
            "acr/ucode_unload.bin",
            (Prepare::UnloadFirmware, -22),
        ),
    ] {
        assert_eq!(files.failure_naming(name), Some(failed));
    }
}

/// Each record a start uses, the netlist among them, once cut short and once with one flipped bit,
/// both with the checksum of the undamaged one.
#[test]
fn a_damaged_record_is_refused_and_the_log_names_the_file() {
    type Damage = fn(&mut Vec<u8>);
    let damages: [Damage; 2] = [
        |stored| stored.truncate(stored.len() - 1),
        |stored| *stored.last_mut().unwrap() ^= 1,
    ];
    let good = records(REGISTER);
    assert_eq!(good.len(), ACR_RECORDS.len() + wpr_blob::GP100_IMAGE_RECORDS.len());
    for damaged in 0..good.len() {
        for damage in damages {
            let mut records = good.clone();
            damage(&mut records[damaged].1);
            let pack = pack_with(&records, |index, _| sha256(&good[index].1));
            let failed = Files { pack, ..Files::good() }.failure_naming("gp100.fw is damaged");
            assert_eq!(failed, Some((Prepare::Checksum, DAMAGED)), "{:#x}", good[damaged].0);
        }
    }
}

/// The checksums cover neither the header of a record nor whose bytes it holds.
#[test]
fn a_stored_record_the_region_cannot_use_is_refused() {
    for descriptor in stored_records() {
        Files::good().with_header(descriptor, FLAGS, 1).lacks(descriptor);
        Files::with_record(descriptor, vec![0; 28]).lacks(descriptor);
    }
    let [_, _, fecs, ..] = stored_records();
    Files::with_record(fecs, signature(wpr_blob::FALCON_GPCCS)).lacks(fecs);
}

/// The records of the region that are packed, without the netlist: a header that says "packed" over
/// bytes that are not, and a size that no record of the region has.
#[test]
fn a_packed_record_of_the_region_that_does_not_unpack_is_refused() {
    let stored = stored_records();
    let records = wpr_blob::GP100_IMAGE_RECORDS.into_iter().skip(1);
    let packed: Vec<_> = records.filter(|record| !stored.contains(record)).collect();
    assert_eq!(packed.len(), 4);
    for descriptor in packed {
        let packed = || Files::good().with_header(descriptor, FLAGS, 1);
        packed().lacks(descriptor);
        let too_large = REGION_RECORD_BYTES as u32 + 1;
        packed().with_header(descriptor, DECODED_SIZE, too_large).lacks(descriptor);
    }
}

/// The start gate is held while the signed start runs, refuses a new start after a stop request,
/// and is released on every exit.
#[test]
fn a_stop_request_refuses_the_gate_and_every_exit_releases_it() {
    let _restore = Restore(|| fixture_gp100_signed_gr_cancel_set(false));
    fixture_gp100_signed_gr_cancel_set(false);
    {
        let _active = Active::enter(ptr::null_mut()).unwrap();
        assert!(fixture_gp100_signed_gr_active());
        assert!(Active::enter(ptr::null_mut()).is_err());
    }
    assert!(!fixture_gp100_signed_gr_active());
    fixture_gp100_signed_gr_cancel_set(true);
    assert!(matches!(Active::enter(ptr::null_mut()), Err(error) if error == -108));
    assert!(!fixture_gp100_signed_gr_active());
}

#[test]
fn a_kernel_without_sha256_does_not_start_unchecked_firmware() {
    let _restore = Restore(|| NO_SHA256.store(0, Ordering::Relaxed));
    NO_SHA256.store(-95, Ordering::Relaxed);
    let failed = Files::good().failure_naming("gp100.fw was not checked");
    assert_eq!(failed, Some((Prepare::Checksum, -95)));
}

#[test]
fn only_the_board_that_ran_it_starts_with_it() {
    let boards = [0x15f7, 0x15f8, 0x15f9].map(|device| board_tested(ptr::null_mut(), device));
    assert_eq!(boards, [false, true, false]);
}

/// A card's PROM whose InfoROM has these copies of the PBL list: sequence number and the retired
/// page at `with_ecc` and `without`, as addresses.
fn prom_copies(copies: &[(u8, u64, u64)]) -> Vec<u8> {
    const BLOCK: usize = 0x80;
    const CHUNKS: usize = 3;
    let size = BLOCK * (1 + copies.len() * CHUNKS);
    let mut prom = b"JFFS\x02\0\0\0".to_vec();
    prom.extend((size as u32).to_le_bytes());
    prom.resize(BLOCK, 0);
    for &(sequence, with_ecc, without) in copies {
        // `INFOROM_PBL_OBJECT_V2_01`: the header, the page size, the count, the limit, two lists of 20.
        let mut list = b"PBL\x02\x01\x50\x01\x00\x04\x01\x14".to_vec();
        list.resize(0x150, 0);
        list[11..19].copy_from_slice(&(with_ecc >> 12).to_le_bytes());
        list[171..179].copy_from_slice(&(without >> 12).to_le_bytes());
        for (index, payload) in list.chunks(112).enumerate() {
            let mut block =
                vec![6, b'P', b'B', b'L', (index * 112) as u8, 0, payload.len() as u8, sequence];
            block.resize(16, 0);
            block.extend(payload);
            block[8] = block.iter().fold(0u8, |sum, byte| sum.wrapping_sub(*byte));
            prom.extend(block);
        }
    }
    prom
}

/// The same, with one copy of the list.
fn prom(with_ecc: u64, without: u64) -> Vec<u8> {
    prom_copies(&[(0, with_ecc, without)])
}

#[test]
fn a_retired_page_in_the_region_or_an_unreadable_list_refuses_the_start() {
    const GIB: u64 = 1 << 30;
    let place = |vram_bytes, prom: Vec<u8>| {
        let read = |address: u64| {
            let at = address.checked_sub(gp100_inforom::PROM_BASE)? as usize;
            let word = prom.get(at..at + 4)?;
            Some(u32::from_le_bytes(word.try_into().unwrap()))
        };
        super::place(vram_bytes, read).map(Layout::wpr)
    };
    let wpr = Layout::new(16 * GIB, &[]).unwrap().wpr();
    let elsewhere = 5 << 12;
    let refused = |error| Err((Prepare::RetiredPages, error));
    for (with_ecc, without, expected) in [
        (elsewhere, elsewhere, Ok(wpr)),
        (wpr, elsewhere, refused(-28)),
        (elsewhere, wpr + 0x1000, refused(-28)),
    ] {
        assert_eq!(place(16 * GIB, prom(with_ecc, without)), expected);
    }
    // A checksum that does not fit, a read that fails, and no file system at all.
    let mut damaged = prom(elsewhere, elsewhere);
    damaged[0x80 + 100] ^= 1;
    let mut cut = prom(elsewhere, elsewhere);
    cut.truncate(0x180);
    for prom in [damaged, cut, vec![0; 0x10_0000]] {
        assert_eq!(place(16 * GIB, prom), refused(-5));
    }
    // What `vram_limit_mb=512` leaves has no place for it, whatever the list says.
    let small = place(GIB / 2, prom(elsewhere, elsewhere));
    assert_eq!(small, Err((Prepare::VideoMemory, -28)));
}

#[test]
fn a_recovered_older_retired_page_list_is_refused() {
    const GIB: u64 = 1 << 30;
    let place = |prom: Vec<u8>| {
        let read = |address: u64| {
            let at = address.checked_sub(gp100_inforom::PROM_BASE)? as usize;
            let word = prom.get(at..at + 4)?;
            Some(u32::from_le_bytes(word.try_into().unwrap()))
        };
        super::place(16 * GIB, read).map(Layout::wpr)
    };
    let wpr = Layout::new(16 * GIB, &[]).unwrap().wpr();
    assert_eq!(wpr >> 12, 0x3fe100);
    // An older copy lists page 0x5 and a newer copy lists the WPR page: the newer copy wins and
    // the layout is refused.
    let elsewhere = 5 << 12;
    let mut prom = prom_copies(&[(1, elsewhere, 0), (2, wpr, 0)]);
    assert_eq!(place(prom.clone()), Err((Prepare::RetiredPages, -28)));
    // Corrupt the checksum of the newer copy's first block. The reader recovers the older copy,
    // whose page 0x5 would fit, but admission refuses any recovered list.
    prom[4 * 0x80 + 8] ^= 1;
    assert_eq!(place(prom), Err((Prepare::RetiredPages, -5)));
}

#[test]
fn only_a_changed_voltage_stops_the_other_cards() {
    const CARDS: [u32; 3] = [0x0200, 0x0300, 0x1_0200];
    let stops = Stops::new();
    let reasons = || CARDS.map(|card| stops.reason(card));
    assert_eq!(reasons(), [0; 3]);
    stops.add(CARDS[0], Stop::Unreadable);
    // The first reason of a card stays.
    stops.add(CARDS[0], Stop::Firmware);
    assert_eq!(reasons(), [3, 0, 0]);
    stops.add(CARDS[1], Stop::Firmware);
    assert_eq!(reasons(), [3, 2, 0]);
    stops.add(CARDS[1], Stop::Voltage);
    assert_eq!(reasons()[2], 1);
}

/// The firmware-step gate refuses a card's own stop request, and a voltage change makes every
/// card refuse its next step.
#[test]
fn a_voltage_change_refuses_every_card_at_its_next_step() {
    let pci = ptr::null_mut();
    let _restore = Restore(forget_stops);
    let this = card(pci);
    let other = if this == 0x4000 { 0x4001 } else { 0x4000 };
    let _cancel = Restore(|| fixture_gp100_signed_gr_cancel_set(false));

    forget_stops();
    fixture_gp100_signed_gr_cancel_set(true);
    assert!(matches!(step_gate(pci), Err(Error::Stopped)));
    fixture_gp100_signed_gr_cancel_set(false);
    assert_eq!(step_gate(pci), Ok(()));

    // A per-card stop holds only for that card.
    STOPS.add(this, Stop::Firmware);
    assert!(matches!(step_gate(pci), Err(Error::Stopped)));
    assert_eq!(STOPS.reason(other), 0);

    // A changed voltage stops every card, including one that has not started yet.
    forget_stops();
    publish_voltage_change(pci);
    assert_eq!(STOPS.reason(this), Stop::Voltage as u32);
    assert_eq!(STOPS.reason(other), Stop::Voltage as u32);
    assert!(matches!(step_gate(pci), Err(Error::Stopped)));
}

#[test]
fn a_full_list_of_stopped_cards_stops_every_card() {
    let stops = Stops::new();
    for card in 1..=MAX_GPUS as u32 {
        stops.add(card, Stop::Unreadable);
    }
    assert_eq!((stops.reason(1), stops.reason(0x5000)), (3, 0));
    stops.add(0x4000, Stop::Firmware);
    assert_eq!((stops.reason(1), stops.reason(0x5000)), (2, 2));
}

#[test]
fn the_log_says_once_that_the_pmu_was_not_stopped() {
    let lines = |again, result, pmu_runs| {
        lines_in_use(again, result, pmu_runs)
            .map(|line| line.map_or("", |(what, _)| what.to_str().unwrap()))
    };
    for error in [Error::Voltage, Error::Unreadable] {
        let [first, second] = lines(false, Err(error), false);
        assert_eq!(first.contains("CHANGED"), error == Error::Voltage);
        assert!(first.contains("voltage register") && !first.to_lowercase().contains("stopped"));
        assert_eq!(second, "");
        // The reset failed. The next checks try it again, and only the one that worked is a line.
        let [same, second] = lines(false, Err(error), true);
        assert_eq!(same, first);
        assert!(second.contains("NOT STOPPED"));
        assert_eq!(lines(true, Err(error), true), [""; 2]);
    }
    assert!(lines(true, Ok(()), false)[0].contains("stopped now"));
    assert_eq!(lines(false, Ok(()), true), [""; 2]);
}

const PMC_ENABLE: u32 = 0x200;
/// With the PMU off.
const PMC: u32 = 0x4c00_002d;

/// A card that is only memory. Its PMU binds no instance block, so no image runs on it.
struct Plain {
    /// By the base of the PRAMIN window, for registers outside it 0, and the register.
    words: HashMap<(u32, u32), u32>,
    /// The writes of `NV_PMC_ENABLE` that work, and how many fail after them.
    pmc_writes: u32,
    refused: u32,
    /// How often the limit of region 1 was read. From the second read on it is protected, and from
    /// this one on it is free again.
    limit_reads: u32,
    free_at: u32,
    clock: u64,
}

impl Plain {
    fn new(refused: u32, free_at: u32) -> Self {
        // One engine, graphics, with reset bit 12 on runlist 0.
        let words = [(PMC_ENABLE, PMC), (0x2_2700, 0x8000_1816), (0x2_2704, 3)];
        // Three resets of the PMU come before `start` puts the register back.
        let words = words.map(|(at, word)| ((0, at), word)).into();
        Self { words, pmc_writes: 6, refused, limit_reads: 0, free_at, clock: 0 }
    }

    fn key(&self, register: u32) -> (u32, u32) {
        let pramin = (0x70_0000..0x80_0000).contains(&register);
        let base = self.words.get(&(0, 0x1700)).filter(|_| pramin);
        (base.map_or(0, |base| base + 1), register)
    }
}

impl RegisterIo for Plain {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        let word = self.words.get(&self.key(register)).copied().unwrap_or(0);
        if (register, word) != (0x10_0cd4, 3) {
            return Ok(word);
        }
        self.limit_reads += 1;
        let protected = (2..self.free_at).contains(&self.limit_reads);
        Ok(word | u32::from(protected) << 8)
    }
    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if register == PMC_ENABLE {
            if self.pmc_writes == 0 && self.refused > 0 {
                self.refused -= 1;
                return Err(GPU_IS_LOST);
            }
            self.pmc_writes = self.pmc_writes.saturating_sub(1);
        }
        self.words.insert(self.key(register), value);
        Ok(())
    }
}

impl Host for Plain {
    fn delay_us(&mut self, microseconds: u32) {
        self.clock += u64::from(microseconds) * 1000;
    }
    fn monotonic_ns(&mut self) -> u64 {
        self.clock
    }
    fn tick(&mut self) {
        self.clock += 4_000_000;
    }
    fn note(&mut self, _: u32, _: u32) {}
}

/// `start` asks for the word before it writes a register.
#[test]
fn a_privilege_error_is_not_the_configuration_of_the_pmu() {
    for (word, expected) in [(0x8100, Ok(0x8100)), (0xbadf_1100, Err(-5)), (u32::MAX, Err(-5))] {
        let mut card = Plain::new(0, 0);
        card.words.insert((0, PMU_HWCFG), word);
        let before = card.words.clone();
        assert_eq!(pmu_hwcfg(&mut card), expected);
        assert_eq!(card.words, before);
    }
}

/// `end` after a start that failed on a [`Plain`] card, and what the log and the later opens say.
fn end_a_failed_start<T>(
    firmware: &Firmware,
    mut card: Plain,
    reason: u32,
    end: impl FnOnce(*mut c_void, &mut Plain, &mut Session, Option<AcrImage<'_>>) -> T,
) -> (T, String) {
    let (region, tables) = (vec![0; REGION_BYTES as usize], vec![0; TABLE_BYTES]);
    let (load, unload) = (firmware.load_acr().ok().unwrap(), firmware.unload_acr().ok().unwrap());
    let (load_bytes, unload_bytes) = (vec![0; load.image_size()], vec![0; unload.image_size()]);
    let images = Images {
        region: &region,
        tables: &tables,
        load: AcrImage { bytes: &load_bytes, firmware: &load },
        unload: AcrImage { bytes: &unload_bytes, firmware: &unload },
    };
    let layout = Layout::new(16 << 30, &[]).unwrap();
    let (mut session, left) = (Session::default(), card.refused > 0 || card.free_at > 0);
    let pmu = PmuFirmware { boot_vector: 0, transport: &mut Transport::default() };
    let started = secure_boot::start(&mut card, &mut session, layout, &images, pmu, |_| Ok(()));
    assert!(started.is_err());
    assert_eq!(session.still_protected(), card.free_at > 0);
    assert_eq!(session.needs_stop(), left);

    let pci = ptr::null_mut();
    log_lines();
    let result = end(pci, &mut card, &mut session, Some(images.unload));
    assert_eq!(session.needs_stop(), reason != 0);
    assert_eq!(card.words[&(0, PMC_ENABLE)] == PMC, card.refused == 0);
    assert_eq!(take_stop(pci), reason);
    let log = log_lines();
    assert_eq!(log.contains("STOPPED"), reason != 0);
    let protected = session.still_protected();
    assert_eq!(log.contains("STILL PROTECTED"), protected);
    assert_eq!(log.contains("NOT PUT BACK"), reason != 0 && !protected);
    (result, log)
}

#[test]
fn what_was_not_put_back_gets_one_more_try_and_then_stops_the_card() {
    Files::good().installed(|| {
        let firmware = Files::collected().ok().unwrap();
        let stopped = Stop::Restore as u32;
        // The failed start reads the limit five times: before it writes anything, after each of the
        // two tries to release the region, and twice for the notes.
        for (refused, free_at, reason) in
            [(0, 0, 0), (1, 0, 0), (u32::MAX, 0, stopped), (0, 6, 0), (0, u32::MAX, stopped)]
        {
            end_a_failed_start(&firmware, Plain::new(refused, free_at), reason, finish);
        }
    });
}

/// The end of a session returns an error only when something is left on the card. The failed start
/// takes one refusal; the release takes three: two resets of the PMU, and the register itself.
#[test]
fn a_release_that_works_at_the_second_try_is_no_error() {
    Files::good().installed(|| {
        let firmware = Files::collected().ok().unwrap();
        let stopped = Stop::Restore as u32;
        let again = "the second try put everything back";
        for (refused, free_at, reason, expected, line) in [
            (1, 0, 0, Ok(()), ""),
            (4, 0, 0, Ok(()), again),
            (u32::MAX, 0, stopped, Err(-5), "NOT PUT BACK"),
            // The first call of the release reads the limit three times more.
            (0, 9, 0, Ok(()), again),
        ] {
            let card = Plain::new(refused, free_at);
            let (result, log) = end_a_failed_start(&firmware, card, reason, release);
            assert_eq!(result, expected, "{refused} {free_at}");
            assert!(log.contains(line), "{refused} {free_at}: {log}");
            assert_eq!(log.contains(again), line == again);
        }
    });
}

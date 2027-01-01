// SPDX-License-Identifier: MIT
//! The start of the PMU's own firmware, and the requests that load FECS and GPCCS.
//!
//! The ACR of driver 580.178.04 only protects the region. The PMU's firmware, which it
//! authenticated and left ready in the PMU, loads the two falcons out of the region when it is
//! asked to. This module starts it, takes its first message, and sends it exactly the requests of
//! [`REQUESTS`]. It never sends another one, and it writes no clock, voltage, power or fan register
//! (stock divergence SD-262). The firmware could change the voltage by itself, so every step
//! compares it first.
use super::{
    answer,
    memory::{fetch, store_image, store_zeros, Layout, SURFACE_BYTES, SURFACE_VA},
    note,
    pmu::{bind, instance_word, write_transfers, HALTED, INSTANCE_VALID, TRANSFERS},
    read,
    voltage::{self, Voltage},
    Error, Host, Session, ANSWER_NS,
};
use crate::{
    gpu::{
        bar0_poll::is_pri_fault_word,
        ga10x_gsp::UFLUSH_FB_FLUSH as BUS_FLUSH,
        gp100_cold_devinit_pio::{MAILBOX1, SCTL},
        legacy_hal::pre_gsp_boot::{
            start_falcon, FECS_FALCON_BASE, GPCCS_FALCON_BASE, PMU_FALCON_BASE,
        },
        ofa_nvjpg::FALCON_SCTL_OFF as FALCON_SCTL,
        pmu_events::Handler,
        pmu_fbq::{
            self, bootstrap_request, region_request, Transport, COMMAND_ELEMENT, FALCON_FECS,
            FALCON_GPCCS, MESSAGE_ELEMENT, MSGQ_HEAD, MSGQ_OFFSET, MSGQ_TAIL, REQUEST_OFFSET,
        },
        pmu_irq_service::{BIT_EXTERNAL_ERROR, BIT_HALT, BIT_MESSAGE, IRQSTAT},
        pmu_level::{clock_domain_13_classified, ClockDomain13},
        pmu_ls_start::{
            dmem_bytes, Arguments, ARGUMENT_BYTES, BOOTVEC, CPUCTL, DMA_INDEX_VIRTUAL, DMEMC,
            DMEMD, DMEM_BOUNDARY, HWCFG, INSTANCE, IRQSCLR, MAILBOX0, TRANSFER_INDEX,
        },
        pmu_surface_size::GV100_SUPER_SURFACE_BYTES,
        pmu_volt,
        registers::RegisterIo,
    },
    le::{get, idx},
    mmu::placement::DISPLAY_FUSE,
};
use nv_rs_abi::NvStatus;

/// SCTL 1:0 of a falcon in light-secure mode.
const LIGHT_SECURE: u32 = 1;
/// `INSTANCE` without its reserved bits.
const INSTANCE_BITS: u32 = 0x0fff_ffff | INSTANCE_VALID;

/// Everything this driver ever asks of the PMU's firmware, in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Request {
    /// The region the ACR protected: region 1, offset 0.
    Region,
    /// Load a graphics falcon out of the region, after its reset.
    Bootstrap(u32),
}
const REQUESTS: [Request; 3] = [
    Request::Region,
    Request::Bootstrap(FALCON_FECS),
    Request::Bootstrap(FALCON_GPCCS),
];

/// What [`start`](super::start) needs to start the PMU's firmware.
pub struct PmuFirmware<'a> {
    /// The PMU's entry in the region image, see [`boot_vector`].
    pub boot_vector: u32,
    /// A fresh one. It is shut down after the last request.
    pub transport: &'a mut Transport,
}

/// Where the PMU's bootloader starts: `bl_imem_off` of the header that the region image has for
/// falcon 0. `None` when the image holds no PMU firmware.
pub fn boot_vector(image: &[u8]) -> Option<u32> {
    let word = |at: usize| get::u32(image, at);
    for entry in (0..8).map(|index| index * 24) {
        match word(entry)? {
            u32::MAX => return None,
            // Behind the 192-byte signature and four words.
            0 => return word((word(entry + 4)? as usize).checked_add(192 + 16)?),
            _ => {}
        }
    }
    None
}

/// The ACR leaves the PMU halted, in light-secure mode, and still bound to the instance block that
/// maps the surface.
#[inline(never)]
fn check_handover<H: Host>(host: &mut H, layout: Layout) -> Result<(), Error> {
    let mode = read(host, SCTL)?;
    let state = read(host, CPUCTL)?;
    host.note(note::PMU_SCTL, mode);
    host.note(note::PMU_CPUCTL, state);
    if mode & 3 != LIGHT_SECURE || state & HALTED == 0 {
        return Err(Error::PmuFirmware);
    }
    host.note(note::LOAD_STAGE, 6);
    // A register that does not read differs as well, and is written again.
    let mut repaired = 0;
    if host.read32(INSTANCE)? & INSTANCE_BITS != instance_word(layout.instance()) {
        bind(host, layout.instance())?;
        repaired |= 1;
    }
    let mut kept = true;
    for (register, value) in (TRANSFER_INDEX..).step_by(4).zip(TRANSFERS) {
        kept &= host.read32(register)? == value;
    }
    if !kept {
        write_transfers(host)?;
        repaired |= 2;
    }
    host.note(note::PMU_BIND_REPAIRED, repaired);
    host.note(note::LOAD_STAGE, 7);
    Ok(())
}

/// The clock's registers through [`read`], each word in a note.
struct ClockWords<'a, H> {
    host: &'a mut H,
    error: Error,
}

impl<H: Host> RegisterIo for ClockWords<'_, H> {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        let word = read(self.host, register);
        let noted = word.unwrap_or(u32::MAX);
        self.host.note(note::PMU_CLOCK_WORDS, noted);
        word.map_err(|error| {
            self.error = error;
            pmu_fbq::GENERIC
        })
    }

    fn write32(&mut self, _register: u32, _value: u32) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}

/// The PMU's clock in kHz. Nothing runs in the PMU yet, so no error of this distrusts the card.
#[inline(never)]
fn clock<H: Host>(host: &mut H) -> Result<u32, Error> {
    let mut words = ClockWords {
        host,
        error: Error::Clock,
    };
    match clock_domain_13_classified(&mut words, false, false) {
        Ok(ClockDomain13::Khz(khz)) if khz != 0 => {
            host.note(note::PMU_CLOCK, khz);
            Ok(khz)
        }
        _ => Err(words.error),
    }
}

/// The argument block at the end of the PMU's data memory, as `pmu_ls_start` writes GV100's. That
/// one does not read it back. `pmu_dmem` refuses a block across the boundary, where this one uses
/// the protected mode.
#[inline(never)]
fn write_arguments<H: Host>(host: &mut H) -> Result<(), Error> {
    let khz = clock(host)?;
    let fuse = read(host, DISPLAY_FUSE)?;
    let memory = dmem_bytes(read(host, HWCFG)?);
    let Some(offset) = memory.checked_sub(ARGUMENT_BYTES as u32) else {
        return Err(Error::Firmware);
    };
    let bytes = Arguments {
        cpu_frequency_hz: khz.wrapping_mul(1000),
        surface_address: SURFACE_VA,
        surface_params: DMA_INDEX_VIRTUAL << 29 | GV100_SUPER_SURFACE_BYTES as u32,
        // As on GV100.
        flags: if fuse & 1 == 0 { 4 } else { 0 },
        word_cb0: 0,
    }
    .to_bytes();
    let words = bytes.as_chunks::<4>().0;
    // Above this boundary the port needs its protected mode. One that does not read is taken for
    // none: without its arguments the firmware sends no first message.
    let boundary = answer(host, DMEM_BOUNDARY)?;
    let protected = boundary.is_some_and(|boundary| memory > boundary << 8);
    let mode = if protected { 1 << 28 } else { 0 };
    host.write32(DMEMC, offset & 0xffff | 1 << 24 | mode)?;
    for word in words {
        host.write32(DMEMD, idx::u32(word, 0))?;
        if protected {
            host.read32(DMEMC)?;
        }
    }
    host.write32(DMEMC, offset & 0xffff | 1 << 25)?;
    let (mut wrong, mut hidden) = (0, 0);
    for word in words {
        let value = host.read32(DMEMD)?;
        wrong += u32::from(value != idx::u32(word, 0));
        hidden += u32::from(is_pri_fault_word(value));
    }
    // A light-secure PMU may hide its memory; a word that reads as something else is an error.
    let hidden = hidden == words.len() as u32;
    let noted = if hidden { u32::MAX } else { wrong };
    host.note(note::PMU_ARGUMENTS_WRONG, noted);
    if wrong != 0 && !hidden {
        return Err(Error::Fault);
    }
    host.note(note::LOAD_STAGE, 8);
    Ok(())
}

/// Two seconds with the firmware running, however soon its first message comes: long enough to see
/// a voltage that moves only once the firmware has settled.
#[inline(never)]
fn watch<H: Host>(host: &mut H, surface: u64, before: &Voltage) -> Result<(), Error> {
    let start = host.monotonic_ns();
    let (mut arrived, mut checks) = (false, 0);
    loop {
        voltage::check(host, before)?;
        checks += 1;
        let elapsed = host.monotonic_ns().wrapping_sub(start);
        if !arrived {
            let mut first = [0; 4];
            fetch(host, surface + u64::from(MSGQ_OFFSET), &mut first)?;
            let ends = answer(host, MSGQ_HEAD)?.zip(answer(host, MSGQ_TAIL)?);
            arrived = ends.is_some_and(|(head, tail)| head != tail) || first != [0; 4];
            if arrived {
                host.note(note::PMU_ANSWER_MS, (elapsed / 1_000_000) as u32);
            }
        }
        if elapsed >= ANSWER_NS {
            break;
        }
        host.delay_us(1000);
        host.tick();
    }
    host.note(note::VOLTAGE_CHECKS, checks);
    for register in [CPUCTL, MAILBOX0, MAILBOX1, IRQSTAT] {
        let value = host.read32(register)?;
        host.note(note::PMU_RUNNING, value);
    }
    if !arrived {
        return Err(Error::Timeout);
    }
    if read(host, CPUCTL)? & HALTED != 0 {
        return Err(Error::PmuFirmware);
    }
    Ok(())
}

/// Starts the firmware the ACR left in the PMU and takes its first message. The transport is ready
/// only after `Ok`.
#[inline(never)]
pub fn start<H: Host>(
    host: &mut H,
    session: &mut Session,
    layout: Layout,
    before: &Voltage,
    firmware: &mut PmuFirmware<'_>,
) -> Result<(), Error> {
    voltage::check(host, before)?;
    check_handover(host, layout)?;
    write_arguments(host)?;
    host.note(note::PMU_BOOT_VECTOR, firmware.boot_vector);
    host.write32(BOOTVEC, firmware.boot_vector)?;
    session.pmu_runs = true;
    start_falcon(host, PMU_FALCON_BASE)?;
    host.note(note::LOAD_STAGE, 9);
    watch(host, layout.surface(), before)?;
    if answer(host, IRQSTAT)?.is_some_and(|pending| pending & BIT_MESSAGE != 0) {
        host.write32(IRQSCLR, BIT_MESSAGE)?;
    }
    firmware.transport.set_pascal_command_heads();
    let mut queues = Queues::new(host, layout.surface(), before);
    let received = firmware.transport.receive_init(&mut queues);
    let taken = queues.finish(note::PMU_FIRST_MESSAGE, received);
    if taken.is_err() {
        note_queue(host, firmware.transport);
    }
    taken?;
    let value = firmware.transport.falcon_value();
    host.note(note::PMU_FALCON_VALUE, u32::from(value) << 16);
    let checked = voltage::check(host, before);
    if checked.is_err() {
        firmware.transport.shut_down();
    }
    checked?;
    host.note(note::LOAD_STAGE, 10);
    Ok(())
}

/// Sends [`REQUESTS`]. The firmware runs on afterwards, without another request, until the teardown
/// resets the PMU.
#[inline(never)]
pub fn request_graphics<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
) -> Result<(), Error> {
    let mut result = Ok(());
    for (stage, request) in (11..).zip(REQUESTS) {
        result = send(host, surface, before, transport, request);
        if result.is_err() {
            break;
        }
        host.note(note::LOAD_STAGE, stage);
    }
    note_queue(host, transport);
    transport.shut_down();
    result?;
    for base in [FECS_FALCON_BASE, GPCCS_FALCON_BASE] {
        let value = host.read32(base + FALCON_SCTL)?;
        host.note(note::GRAPHICS_SCTL, value);
    }
    Ok(())
}

/// Re-initialises a transport shut down by `request_graphics` after the signed
/// start, so the VOLT exchanges that follow can run. The PMU keeps running;
/// only the host-side queue state was dropped.
#[inline(never)]
pub fn reinit_transport<H: Host>(
    host: &mut H,
    surface: u64,
    transport: &mut Transport,
) -> Result<(), Error> {
    let before = voltage::before(host)?;
    let mut queues = Queues::new(host, surface, &before);
    let received = transport.reinit(&mut queues);
    queues.finish(note::PMU_FIRST_MESSAGE, received)?;
    Ok(())
}

/// Reads the LOGIC rail voltage through the PMU firmware (`RM_PMU_UNIT_VOLT` `0x0e`,
/// `VOLT_RAIL_GET_VOLTAGE` `0x04`), read-only: no clock, voltage or fan register is written.
/// The queues' timeout checks still compare the regulator settings against a fresh capture, so a
/// firmware that moved them stops the PMU as usual. Diagnostic only (module parameter
/// `p100_volt_probe`); the caller keeps the transport, which is still in use for the engine.
#[inline(never)]
pub fn volt_get<H: Host>(
    host: &mut H,
    surface: u64,
    transport: &mut Transport,
) -> Result<u32, Error> {
    volt_get_rail(host, surface, transport, 0)
}

/// Reads one rail's voltage through the PMU firmware.
#[inline(never)]
pub fn volt_get_rail<H: Host>(
    host: &mut H,
    surface: u64,
    transport: &mut Transport,
    rail: u8,
) -> Result<u32, Error> {
    if !transport.is_ready() {
        reinit_transport(host, surface, transport)?;
    }
    let before = voltage::before(host)?;
    let mut rpc = pmu_volt::build_volt_rail_get_voltage_rpc(rail);
    let mut queues = Queues::new(host, surface, &before);
    let outcome = transport.execute_outcome(&mut queues, &mut rpc);
    let answered = queues.finish(note::VOLT_GET_STATUS, outcome.status);
    if answered.is_err() {
        return Err(Error::PmuFirmware);
    }
    if transport.irregular_messages != 0 || transport.rejected_messages != 0 {
        return Err(Error::PmuFirmware);
    }
    let uv = pmu_volt::parse_volt_rail_get_voltage_reply(&rpc);
    if !pmu_volt::is_valid_pmu_live_volt_uv(uv) {
        return Err(Error::PmuFirmware);
    }
    host.note(note::VOLT_GET_UV, uv);
    Ok(uv)
}

/// Moves the card to `target_khz` GPC2CLK through the PMU's operating-point
/// messages, keeping both rails at their current voltages. The VOLT unit must
/// already be loaded (`volt_load`); the firmware's own controllers are stopped
/// by the move itself.
#[inline(never)]
pub fn clock_move<H: Host>(
    host: &mut H,
    surface: u64,
    transport: &mut Transport,
    tables: &crate::gpu::gp100_clock_tables::ClockTables,
    pstates: &crate::gpu::gp100_perf_tables::Pstates,
    vtables: &crate::gpu::gp100_voltage::VoltageTables,
    target_khz: u32,
    sram_boot_uv: u32,
    message: &mut [u8],
) -> Result<(), Error> {
    if !transport.is_ready() {
        reinit_transport(host, surface, transport)?;
    }
    let plan = crate::gpu::gp100_clock_plan::ClockPlan::from_tables(tables, pstates)
        .map_err(|_| Error::Firmware)?;
    host.note(note::CLOCK_MOVE, (1 << 16) | target_khz);
    let rails = crate::gpu::gp100_operating_point::Rails::new(
        vtables,
        [1_200_000; crate::gpu::gp100_operating_point::RAILS],
    )
    .ok_or(Error::Firmware)?;
    // Only the LOGIC rail is readable through VOLT_RAIL_GET_VOLTAGE; the
    // SRAM rail's current voltage is the boot voltage from the VBIOS parse.
    let mut now_uv = [0u32; crate::gpu::gp100_operating_point::RAILS];
    now_uv[0] = volt_get_rail(host, surface, transport, 0)?;
    host.note(note::CLOCK_MOVE, (0x20 << 16) | now_uv[0]);
    now_uv[1] = sram_boot_uv;
    let target_uv = now_uv;
    host.note(note::VOLT_GET_UV, now_uv[0]);
    host.note(note::CLOCK_MOVE, (2 << 16) | now_uv[1]);
    let point = crate::gpu::gp100_operating_point::Point::new(&plan, target_khz, &rails, target_uv)
        .map_err(|_| Error::PmuFirmware)?;
    host.note(note::CLOCK_MOVE, (3 << 16) | 1);
    let mut pmu = ClockPmu {
        host,
        surface,
        transport,
    };

    match crate::gpu::gp100_operating_point::move_to(&mut pmu, message, now_uv, &point, &rails) {
        Ok(()) => {
            host.note(note::CLOCK_MOVE, 4 << 16);
            Ok(())
        }
        Err(stopped) => {
            host.note(
                note::CLOCK_MOVE,
                (5 << 16) | u32::from(stopped.changed),
            );
            Err(Error::PmuFirmware)
        }
    }
}

struct ClockPmu<'a, H: Host> {
    host: &'a mut H,
    surface: u64,
    transport: &'a mut Transport,
}

impl<H: Host> crate::gpu::gp100_operating_point::Firmware for ClockPmu<'_, H> {
    fn call(&mut self, message: &mut [u8]) -> bool {
        let before = match voltage::before(self.host) {
            Ok(before) => before,
            Err(_) => return false,
        };
        let mut queues = Queues::new(self.host, self.surface, &before);
        let outcome = self.transport.execute_outcome(&mut queues, message);
        let finished = queues.finish(note::VOLT_GET_STATUS, outcome.status);
        let ok = finished.is_ok()
            && self.transport.irregular_messages == 0
            && self.transport.rejected_messages == 0;
        if !ok {
            self.host.note(
                note::CLOCK_MOVE,
                (0x40 << 16) | (message[1] as u32) << 8 | message[2] as u32,
            );
        }
        ok
    }

    fn wait(&mut self) {
        self.host.delay_us(100_000);
    }
}

/// The VBIOS-derived inputs of [`volt_load`]: the LOGIC rail's PWM period and boot
/// voltage, the device's VID scale and bounds, and the rail's VFE equations.
#[derive(Clone, Copy, Debug)]
pub struct VoltLoadParams {
    pub raw_period: u32,
    pub boot_uv: u32,
    pub base_uv: i32,
    pub scale_uv: i32,
    pub bounds: (u32, u32),
    pub equations: pmu_volt::VoltRailEquations,
    pub domain_hal: u8,
    /// `(vid_mask, gpio_pin)` when the rail is driven by DCB GPIO VID
    /// lines; the VOLT_DEVICE entry is then the GPIO form, not PWM.
    pub gpio: Option<(u8, u8)>,
    /// Raw super +0x08 for the GPIO VOLT_DEVICE entry (template 0x5c).
    pub super_08: u32,
    /// The SRAM rail's PWM device, staged as a second VOLT_DEVICE entry.
    pub sram: Option<SramDeviceParams>,
    /// The SRAM rail's VOLT_RAIL entry inputs (equations + boot voltage),
    /// staged as the second VOLT_RAIL group.
    pub sram_rail: Option<(pmu_volt::VoltRailEquations, u32)>,
}

/// The SRAM rail's PWM VOLT_DEVICE inputs (channel 1, `0x20348`).
#[derive(Clone, Copy, Debug)]
pub struct SramDeviceParams {
    pub raw_period: u32,
    pub base_uv: i32,
    pub scale_uv: i32,
    pub bounds: (u32, u32),
}

fn stage_group<H: Host>(
    host: &mut H,
    surface: u64,
    off: u32,
    size: u32,
    hdr: &[u8],
    entries: &[&[u8]],
) -> Result<(), Error> {
    stage_group_at(host, surface, off, size, hdr, entries, 0)
}

fn stage_group_at<H: Host>(
    host: &mut H,
    surface: u64,
    off: u32,
    size: u32,
    hdr: &[u8],
    entries: &[&[u8]],
    slot: usize,
) -> Result<(), Error> {
    if slot == 0 {
        store_zeros(host, surface + u64::from(off), u64::from(size))?;
    }
    store_image(host, surface + u64::from(off), hdr)?;
    let entry_len = entries.first().map_or(0, |e| e.len() as u64);
    let mut at = u64::from(off) + hdr.len() as u64 + slot as u64 * entry_len;
    for entry in entries {
        store_image(host, surface + at, entry)?;
        at += entry.len() as u64;
    }
    Ok(())
}

fn exec_boardobj<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
    unit: u8,
    class: u8,
    _scratch: usize,
    step: u32,
) -> Result<(), Error> {
    let mut rpc = pmu_volt::build_unit_boardobjgrp_rpc(unit, class, false);
    host.note(note::VOLT_LOAD_STEP, (0xff << 16) | transport.is_ready() as u32);
    let mut queues = Queues::new(host, surface, before);
    let outcome = transport.execute_outcome(&mut queues, &mut rpc);
    let value = match outcome.status {
        Ok(status) => status.0,
        Err(status) => 1 << 16 | status.0,
    };
    let finished = queues.finish(note::VOLT_LOAD_STEP, outcome.status);
    host.note(note::VOLT_LOAD_STEP, (step << 16) | value);
    finished?;
    if transport.irregular_messages != 0 || transport.rejected_messages != 0 {
        return Err(Error::PmuFirmware);
    }
    Ok(())
}

/// Stages the VOLT_DEVICE set: the LOGIC device (GPIO-VID on GP100, PWM
/// otherwise) plus the SRAM PWM device when one is parsed.
#[inline(never)]
fn stage_volt_devices<H: Host>(
    host: &mut H,
    surface: u64,
    params: &VoltLoadParams,
    bounds: (u32, u32),
    slot: usize,
) -> Result<(), Error> {
    let mut hdr = [0u8; pmu_volt::VOLT_DEVICE_HDR_BYTES];
    let mut ent = [0u8; pmu_volt::VOLT_DEVICE_ENTRY_BYTES];
    if let Some((vid_mask, gpio_pin)) = params.gpio {
        host.note(note::VOLT_LOAD_STEP, (0xfe << 16) | (u32::from(vid_mask) << 8) | u32::from(gpio_pin));
        pmu_volt::write_volt_device_gpio_entry(
            &mut ent,
            vid_mask,
            params.super_08,
            params.base_uv,
            params.scale_uv,
            bounds,
        );
    } else {
        pmu_volt::write_volt_device_pwm_entry(
            &mut ent,
            params.raw_period,
            params.base_uv,
            params.scale_uv,
            bounds,
        );
    }
    pmu_volt::write_volt_device_grp_hdr(&mut hdr, 0x01);
    if slot == 0 {
        stage_group(
            host,
            surface,
            pmu_volt::SS_OFF_VOLT_DEVICE_SET,
            pmu_volt::SS_SIZE_VOLT_DEVICE_SET,
            &hdr,
            &[&ent],
        )
    } else {
        stage_group_at(
            host,
            surface,
            pmu_volt::SS_OFF_VOLT_DEVICE_SET,
            pmu_volt::SS_SIZE_VOLT_DEVICE_SET,
            &hdr,
            &[&ent],
            slot,
        )
    }
}

/// Stages the SRAM PWM VOLT_DEVICE entry as its own single-entry group at slot 0,
/// before the rails (its type-3 create path needs no pre-existing slot).
#[inline(never)]
fn stage_sram_device<H: Host>(
    host: &mut H,
    surface: u64,
    sram: &SramDeviceParams,
) -> Result<(), Error> {
    let mut hdr = [0u8; pmu_volt::VOLT_DEVICE_HDR_BYTES];
    let mut ent = [0u8; pmu_volt::VOLT_DEVICE_ENTRY_BYTES];
    pmu_volt::write_volt_device_grp_hdr(&mut hdr, 0x01);
    pmu_volt::write_volt_device_pwm_entry(
        &mut ent,
        sram.raw_period,
        sram.base_uv,
        sram.scale_uv,
        (
            sram.bounds.0.max(pmu_volt::MIN_SAFE_VOLT_UV),
            sram.bounds.1.min(pmu_volt::MAX_SAFE_VOLT_UV),
        ),
    );
    stage_group(
        host,
        surface,
        pmu_volt::SS_OFF_VOLT_DEVICE_SET,
        pmu_volt::SS_SIZE_VOLT_DEVICE_SET,
        &hdr,
        &[&ent],
    )
}

/// Uploads the THERM and VOLT board-object groups the PMU's VOLT unit needs and
/// sends `VOLT_LOAD`, mirroring the order GV100 uses (`VFE -> PMGR -> VOLT` minus
/// the power groups, which stay unloaded). No clock, voltage or fan register is
/// written: the rail entry names the measured boot voltage, so a loaded VOLT unit
/// still runs at boot voltage. Diagnostic only (`p100_volt_probe`); the caller
/// verifies with [`volt_get`] afterwards.
#[inline(never)]
pub fn volt_load<H: Host>(
    host: &mut H,
    surface: u64,
    transport: &mut Transport,
    params: &VoltLoadParams,
) -> Result<(), Error> {
    // Stock's VOLT_DEVICE super fields +0x0c/+0x10 are the ROM
    // record's min/max (template 0x874/0x878), not the full code
    // range and not the GV100 safe-range intersection.
    let bounds = if params.gpio.is_some() {
        params.bounds
    } else {
        (
            params.bounds.0.max(pmu_volt::MIN_SAFE_VOLT_UV),
            params.bounds.1.min(pmu_volt::MAX_SAFE_VOLT_UV),
        )
    };
    if params.gpio.is_none() && params.raw_period == 0 || bounds.0 >= bounds.1 {
        return Err(Error::PmuFirmware);
    }
    if !transport.is_ready() {
        reinit_transport(host, surface, transport)?;
    }
    let before = voltage::before(host)?;
    let mut hdr = [0u8; pmu_volt::THERM_DEVICE_HDR_BYTES];
    pmu_volt::write_therm_device_grp_hdr(&mut hdr, 0x01);
    let mut ent = [0u8; pmu_volt::THERM_DEVICE_ENTRY_BYTES];
    pmu_volt::write_therm_device_gpu_entry(&mut ent);
    stage_group(
        host,
        surface,
        pmu_volt::SS_OFF_THERM_DEVICE_SET,
        pmu_volt::SS_SIZE_THERM_DEVICE_SET,
        &hdr,
        &[&ent],
    )?;
    exec_boardobj(
        host,
        surface,
        &before,
        transport,
        pmu_volt::UNIT_THERM,
        pmu_volt::CLASS_THERM_DEVICE,
        pmu_volt::THERM_DEVICE_ENTRY_BYTES,
        1,
    )?;
    let mut hdr = [0u8; pmu_volt::THERM_CHANNEL_HDR_BYTES];
    pmu_volt::write_therm_channel_grp_hdr(&mut hdr, (1u32 << pmu_volt::THERM_CHANNEL_SLOTS) - 1);
    let mut row = [0u8; pmu_volt::THERM_CHANNEL_ENTRY_BYTES];
    pmu_volt::write_therm_channel_device_entry(&mut row, 0);
    let entries: [&[u8]; pmu_volt::THERM_CHANNEL_SLOTS] = core::array::from_fn(|_| &row[..]);
    stage_group(
        host,
        surface,
        pmu_volt::SS_OFF_THERM_CHANNEL_SET,
        pmu_volt::SS_SIZE_THERM_CHANNEL_SET,
        &hdr,
        &entries,
    )?;
    exec_boardobj(
        host,
        surface,
        &before,
        transport,
        pmu_volt::UNIT_THERM,
        pmu_volt::CLASS_THERM_CHANNEL,
        pmu_volt::THERM_CHANNEL_ENTRY_BYTES,
        2,
    )?;
    if let Some(sram) = params.sram {
        stage_sram_device(host, surface, &sram)?;
        exec_boardobj(
            host,
            surface,
            &before,
            transport,
            pmu_volt::UNIT_VOLT,
            pmu_volt::CLASS_VOLT_DEVICE,
            pmu_volt::VOLT_DEVICE_ENTRY_BYTES,
            3,
        )?;
    }
    stage_volt_devices(host, surface, params, bounds, 1)?;
    exec_boardobj(
        host,
        surface,
        &before,
        transport,
        pmu_volt::UNIT_VOLT,
        pmu_volt::CLASS_VOLT_DEVICE,
        pmu_volt::VOLT_DEVICE_ENTRY_BYTES,
        3,
    )?;
    let mut hdr = [0u8; pmu_volt::VOLT_RAIL_HDR_BYTES];
    pmu_volt::write_volt_rail_grp_hdr(&mut hdr, 0x01, params.domain_hal);
    let mut ent = [0u8; pmu_volt::VOLT_RAIL_ENTRY_BYTES];
    pmu_volt::write_volt_rail_logic_entry(&mut ent, params.boot_uv, &params.equations);
    stage_group(
        host,
        surface,
        pmu_volt::SS_OFF_VOLT_RAIL_SET,
        pmu_volt::SS_SIZE_VOLT_RAIL_SET,
        &hdr,
        &[&ent],
    )?;
    exec_boardobj(
        host,
        surface,
        &before,
        transport,
        pmu_volt::UNIT_VOLT,
        pmu_volt::CLASS_VOLT_RAIL,
        pmu_volt::VOLT_RAIL_ENTRY_BYTES,
        4,
    )?;
    if let Some((sram_equations, sram_boot_uv)) = params.sram_rail {
        pmu_volt::write_volt_rail_entry(
            &mut ent,
            sram_boot_uv,
            &sram_equations,
            0x0000_0002,
            0x02,
            1,
        );
        stage_group(
            host,
            surface,
            pmu_volt::SS_OFF_VOLT_RAIL_SET,
            pmu_volt::SS_SIZE_VOLT_RAIL_SET,
            &hdr,
            &[&ent],
        )?;
        exec_boardobj(
            host,
            surface,
            &before,
            transport,
            pmu_volt::UNIT_VOLT,
            pmu_volt::CLASS_VOLT_RAIL,
            pmu_volt::VOLT_RAIL_ENTRY_BYTES,
            5,
        )?;
    }
    let mut hdr = [0u8; pmu_volt::VOLT_POLICY_HDR_BYTES];
    pmu_volt::write_volt_policy_grp_hdr(&mut hdr, 0x01, 0x00);
    let mut ent = [0u8; pmu_volt::VOLT_POLICY_ENTRY_BYTES];
    pmu_volt::write_volt_policy_single_rail_entry(&mut ent, 0x00);
    stage_group(
        host,
        surface,
        pmu_volt::SS_OFF_VOLT_POLICY_SET,
        pmu_volt::SS_SIZE_VOLT_POLICY_SET,
        &hdr,
        &[&ent],
    )?;
    exec_boardobj(
        host,
        surface,
        &before,
        transport,
        pmu_volt::UNIT_VOLT,
        pmu_volt::CLASS_VOLT_POLICY,
        pmu_volt::VOLT_POLICY_ENTRY_BYTES,
        6,
    )?;
    let mut rpc = pmu_volt::build_volt_load_rpc();
    let mut queues = Queues::new(host, surface, &before);
    let outcome = transport.execute_outcome(&mut queues, &mut rpc);
    let value = match outcome.status {
        Ok(status) => status.0,
        Err(status) => 1 << 16 | status.0,
    };
    let finished = queues.finish(note::VOLT_LOAD_STEP, outcome.status);
    host.note(note::VOLT_LOAD_STEP, (7 << 16) | value);
    finished?;
    if transport.irregular_messages != 0 || transport.rejected_messages != 0 {
        return Err(Error::PmuFirmware);
    }
    host.note(note::VOLT_LOAD_OK, 1);
    Ok(())
}

/// What the queue has seen: messages with a number or checksum out of order, refused ones, and the
/// PMU's pending interrupts.
fn note_queue<H: Host>(host: &mut H, transport: &Transport) {
    host.note(note::PMU_MESSAGES, transport.irregular_messages);
    host.note(note::PMU_MESSAGES, transport.rejected_messages);
    let pending = host.read32(IRQSTAT).unwrap_or(u32::MAX);
    host.note(note::PMU_INTERRUPTS, pending);
}

#[inline(never)]
fn send<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
    request: Request,
) -> Result<(), Error> {
    let (code, mut bytes) = match request {
        Request::Region => (note::REGION_REQUEST, region_request(1, 0)),
        Request::Bootstrap(falcon) => (note::BOOTSTRAP_REQUEST, bootstrap_request(falcon, true)),
    };
    let mut queues = Queues::new(host, surface, before);
    let outcome = transport.execute_outcome(&mut queues, &mut bytes);
    let answered = queues.finish(code, outcome.status);
    // A short reply has no status and counts as success here. Whether the firmware of a real card
    // sends one is not known, so it is noted and no error. A falcon that was not loaded does not
    // get ready, and the start ends with a timeout then.
    host.note(note::REPLY_COPY, outcome.reply_copy as u32);
    answered?;
    // A damaged or refused message was in the queue, whatever the request's own answer says.
    if transport.irregular_messages != 0 || transport.rejected_messages != 0 {
        return Err(Error::PmuFirmware);
    }
    voltage::check(host, before)
}

/// The queues of the surface. An event message is refused: none is expected.
struct Queues<'a, H> {
    host: &'a mut H,
    surface: u64,
    voltage: &'a Voltage,
    /// The first error of `host`, which an `NvStatus` cannot name.
    error: Option<Error>,
}

impl<'a, H: Host> Queues<'a, H> {
    fn new(host: &'a mut H, surface: u64, voltage: &'a Voltage) -> Self {
        Self {
            host,
            surface,
            voltage,
            error: None,
        }
    }

    fn keep<T>(&mut self, result: Result<T, Error>) -> Result<T, NvStatus> {
        result.map_err(|error| {
            self.error.get_or_insert(error);
            pmu_fbq::GENERIC
        })
    }

    fn at(&self, offset: u32, bytes: usize) -> Result<u64, NvStatus> {
        let fits = u64::from(offset) + bytes as u64 <= SURFACE_BYTES;
        if fits && offset.is_multiple_of(4) && bytes.is_multiple_of(4) {
            Ok(self.surface + u64::from(offset))
        } else {
            Err(NvStatus::INVALID_ARGUMENT)
        }
    }

    /// Notes how an exchange went: its status, with bit 16 for a failure on this side.
    fn finish(self, code: u32, result: Result<NvStatus, NvStatus>) -> Result<(), Error> {
        let value = match result {
            Ok(status) => status.0,
            Err(status) => 1 << 16 | status.0,
        };
        self.host.note(code, value);
        match (self.error, result) {
            (Some(error), _) => Err(error),
            (None, Ok(NvStatus::OK)) => Ok(()),
            (None, Ok(pmu_fbq::TIMEOUT)) => Err(Error::Timeout),
            (None, _) => Err(Error::PmuFirmware),
        }
    }
}

impl<H: Host> pmu_fbq::Io for Queues<'_, H> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let value = read(self.host, offset);
        self.keep(value)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.host.write32(offset, value)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        let address = self.at(offset, out.len())?;
        let result = fetch(self.host, address, out);
        self.keep(result)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        let address = self.at(offset, bytes.len())?;
        let result = store_image(self.host, address, bytes);
        self.keep(result)
    }

    /// In place: an element is too large for the kernel's stack.
    fn surface_write_command(
        &mut self,
        offset: u32,
        header: &[u8; REQUEST_OFFSET as usize],
        request: &[u8],
    ) -> Result<(), NvStatus> {
        let used = header.len() + request.len();
        let Some(rest) = (COMMAND_ELEMENT as usize).checked_sub(used) else {
            return Err(NvStatus::INVALID_ARGUMENT);
        };
        self.surface_write(offset, header)?;
        self.surface_write(offset + REQUEST_OFFSET, request)?;
        let address = self.at(offset + used as u32, rest)?;
        let result = store_zeros(self.host, address, rest as u64);
        self.keep(result)
    }

    /// The command must be in video memory before the queue head tells the PMU of it.
    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        let mut word = [0; 4];
        self.surface_read(0, &mut word)?;
        self.host.write32(BUS_FLUSH, 1)?;
        let result = voltage::wait(self.host, self.voltage, |host| {
            Ok(answer(host, BUS_FLUSH)?.filter(|value| value & 3 == 0))
        });
        self.keep(result).map(|_| ())
    }

    fn timeout_start(&mut self) -> Result<u64, NvStatus> {
        Ok(self.host.monotonic_ns())
    }

    /// Every pass of a wait compares the voltage first.
    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        let checked = voltage::check(self.host, self.voltage);
        self.keep(checked)?;
        self.host.tick();
        let elapsed = self.host.monotonic_ns().wrapping_sub(*started);
        Ok(if elapsed >= ANSWER_NS {
            pmu_fbq::TIMEOUT
        } else {
            NvStatus::OK
        })
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        let answer = answer(self.host, IRQSTAT);
        let pending = self.keep(answer)?.unwrap_or(0);
        if pending & BIT_HALT != 0 {
            return self.keep(Err(Error::PmuFirmware));
        }
        Ok(pending & (BIT_MESSAGE | BIT_EXTERNAL_ERROR) != 0)
    }

    fn init_done(&mut self) -> Result<(), NvStatus> {
        Ok(())
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        Ok(())
    }

    fn falcon_lookup(&mut self, _falcon: u32) -> Result<Option<bool>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn event_time(&mut self) -> Result<u32, NvStatus> {
        Ok(self.host.monotonic_ns() as u32)
    }

    fn event(
        &mut self,
        _handler: Option<&'static Handler>,
        message: &[u8; MESSAGE_ELEMENT as usize],
    ) -> Result<NvStatus, NvStatus> {
        let kind = u32::from(message[5]) << 8 | u32::from(message[6]);
        self.host.note(note::PMU_EVENT, kind);
        self.keep(Err(Error::PmuFirmware))
    }
}

#[cfg(test)]
#[path = "firmware_tests.rs"]
mod tests;

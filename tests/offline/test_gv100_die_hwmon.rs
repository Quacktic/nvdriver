use std::cell::{Cell, RefCell};

use nv_rs_core::gpu::thermal_power::die_temperature_celsius;

const GPU_ID: u32 = 0x0104_00;
const ACQUISITION: u64 = 11;
const ACQUIRED_NS: u64 = 831;

#[derive(Debug, PartialEq, Eq)]
enum Event {
    Begin(u32),
    Clock,
    Read(u32),
    Complete(u32, u64, u64, bool, i32),
}

thread_local! {
    static EVENTS: RefCell<Vec<Event>> = const { RefCell::new(Vec::new()) };
    static ADMISSION: Cell<u64> = const { Cell::new(0) };
}

fn record(event: Event) {
    EVENTS.with_borrow_mut(|events| events.push(event));
}

struct LockedGpuRegisters(Result<u32, i32>);

impl LockedGpuRegisters {
    fn read32(&mut self, register: u32) -> Result<u32, i32> {
        record(Event::Read(register));
        self.0
    }
}

fn nv_rs_hwmon_worker_begin(gpu_id: u32, channel: HwmonChannel) -> u64 {
    match channel {
        HwmonChannel::Die => {
            record(Event::Begin(gpu_id));
            ADMISSION.get()
        }
        _ => unreachable!(),
    }
}

fn nv_rs_hwmon_worker_update(
    gpu_id: u32,
    channel: HwmonChannel,
    id: u64,
    ns: u64,
    valid: bool,
    value: i64,
) {
    assert_ne!(id, 0);
    assert_eq!((gpu_id, ns), (GPU_ID, ACQUIRED_NS));
    let value = i32::try_from(value).unwrap();
    record(match channel {
        HwmonChannel::Die => Event::Complete(gpu_id, id, ns, valid, value),
        _ => unreachable!(),
    });
}

mod clock {
    pub struct LinuxClock;

    impl LinuxClock {
        pub fn monotonic_ns(&mut self) -> u64 {
            super::record(super::Event::Clock);
            super::ACQUIRED_NS
        }
    }
}

fn worker_events(acquisition: u64, raw: Result<u32, i32>) -> Vec<Event> {
    ADMISSION.set(acquisition);
    runtime_hwmon_die_temperature(&mut LockedGpuRegisters(raw), GPU_ID);
    EVENTS.take()
}

fn check_sample(raw: Result<u32, i32>, expected_mc: Option<i32>) {
    assert_eq!(
        worker_events(ACQUISITION, raw),
        [
            Event::Begin(GPU_ID),
            Event::Clock,
            Event::Read(0x20474),
            Event::Complete(
                GPU_ID,
                ACQUISITION,
                ACQUIRED_NS,
                expected_mc.is_some(),
                expected_mc.unwrap_or(0),
            ),
        ],
        "readback {raw:08x?}",
    );
}

#[test]
fn no_admission_does_no_mmio() {
    assert_eq!(worker_events(0, Ok(0x2000_2678)), [Event::Begin(GPU_ID)]);
}

#[test]
fn provider_five_uses_signed_fields_and_rounds_down_to_millidegrees() {
    // Signed 14-bit field from the GV100 indexed reader and the hwmon m°C floor.
    for (raw, expected) in [
        (0x2001_0000, -256_000),
        (0x2001_0008, -255_969),
        (0x2001_ffe0, -125),
        (0x2001_ffe8, -94),
        (0x2001_fff0, -63),
        (0x2001_fff8, -32),
        (0x2000_0000, 0),
        (0x2000_0008, 31),
        (0x2000_0010, 62),
        (0x2000_0018, 93),
        (0x2000_0020, 125),
        (0x2000_267f, 38_468), // Low three bits are outside the field.
        (0x4000_2678, 38_468),
        (0x6000_2678, 38_468),
        (0xa000_2678, 38_468), // Bit 31 does not select validity.
        (0x2000_fff8, 255_968),
    ] {
        check_sample(Ok(raw), Some(expected));
    }
}

#[test]
fn invalid_status_mmio_errors_and_bus_faults_publish_a_gap() {
    for raw in [
        0,
        0x8000_2678,
        0xbad0_5040,
        0xbadf_1100,
        0xbadf_5040,
        u32::MAX,
    ] {
        check_sample(Ok(raw), None);
    }
    check_sample(Err(-5), None);
}

#[test]
fn legacy_whole_degree_reader_keeps_its_register_and_bounds() {
    for (raw, expected) in [
        (0, None),
        (1, Some(1)),
        (38, Some(38)),
        (125, Some(125)),
        (126, None),
        (u32::MAX, None),
    ] {
        assert_eq!(
            die_temperature_celsius(None, |register| {
                assert_eq!(register, 0x20400);
                raw
            }),
            expected,
        );
    }
}

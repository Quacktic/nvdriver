//! GP100 voltage tables: DCB GPIO voltage functions and the BIT `P` v2
//! voltage device (+0x6c), rail (+0x68) and policy (+0x70) tables.
//!
//! Both P100 images are split-rail boards: the rail table's domain HAL is 1
//! (nvgpu `CTRL_VOLT_DOMAIN_HAL_GP10X_SPLIT_RAIL`; nvgpu l4t-r28
//! `volt_rail_vbios_volt_domain_convert_to_internal` maps VBIOS domain 0 to
//! LOGIC and 1 to SRAM), with one device per domain and one split-rail
//! multi-step policy. The DCB has seven GPIO VID lines (nouveau
//! `DCB_GPIO_VID0..6`) and no VID PWM (0x81) entry, unlike the GP107 board
//! `gp107_voltage` was written for.
//!
//! The PWM device is on VBIOS domain 1. Its duty is the one measured to
//! follow the core clock under NVIDIA's driver (0x20348/0x2034c), so the
//! campaign calls it the core rail; by nvgpu's naming it is the SRAM rail.
//! Which name is right is not known from open sources.

use super::gp100_vbios_tables::{
    records, table_v10, u16_at, u24_at, u32_at, Error, Gp100Rom, Result, Table,
};

const RAIL_POINTER: usize = 0x68;
const DEVICE_POINTER: usize = 0x6c;
const POLICY_POINTER: usize = 0x70;
const DEVICE_BYTES: usize = 24;
const RAIL_BYTES: usize = 11;
const POLICY_BYTES: usize = 9;
const MAX_DEVICES: usize = 4;

/// nvgpu (l4t-r28 `ctrlvolt.h`) `CTRL_VOLT_DOMAIN_HAL_GP10X_SPLIT_RAIL`.
pub const DOMAIN_HAL_SPLIT_RAIL: u8 = 1;
pub const DOMAIN_LOGIC: u8 = 0;
pub const DOMAIN_SRAM: u8 = 1;

/// nvgpu `NV_VBIOS_VOLTAGE_DEVICE_1X_ENTRY_TYPE_PSV` (PWM serial VID).
pub const DEVICE_PSV: u8 = 2;
/// Device type 1 is not defined in nvgpu or nouveau. The P100 LOGIC-rail
/// device has it; its fields are kept raw. Its base (1.2 V), a negative
/// 24-bit scale of -6.25 mV and the seven GPIO VID lines would fit a
/// 128-step GPIO VID regulator, but that is an inference only.
pub const DEVICE_TYPE_1: u8 = 1;

/// nvgpu `NV_VBIOS_VOLTAGE_POLICY_1X_ENTRY_TYPE_SR_MULTI_STEP`.
pub const POLICY_SPLIT_RAIL_MULTI_STEP: u8 = 2;

/// THERM VID PWM register pairs. nvgpu (l4t-r28 `volt_dev.c`) gives a
/// default-operation PSV device the source `THERM_VID_PWM_0` on LOGIC and
/// `THERM_VID_PWM_1` on SRAM. PWM 0 is 0x20340/0x20344 (nouveau
/// `gk104_volt`, `gp107_voltage`); the P100 domain-1 duty was measured at
/// 0x20348/0x2034c under NVIDIA's driver. The eight-byte stride per
/// channel is inferred from those two pairs, not documented.
pub const VID_PWM_PERIOD_BASE: u32 = 0x20340;
pub const VID_PWM_CHANNEL_STRIDE: u32 = 8;
/// Measured: the P100 period register reads 160 for the 675 kHz device,
/// so the VID PWM counts at 108 MHz (as `gp107_voltage` source 4). nvgpu
/// divides its crystal clock instead; that would not give 160.
pub const VID_PWM_SOURCE_HZ: u32 = 108_000_000;
const VID_PWM_COUNT_MAX: u32 = 0xfff;

/// Nouveau `dcb_gpio_func_name` VID0..VID7 and VID_PWM.
const GPIO_VID: [u8; 8] = [0x04, 0x05, 0x06, 0x1a, 0x73, 0x74, 0x75, 0x76];
const GPIO_VID_PWM: u8 = 0x81;

/// One DCB 4.1 GPIO entry with a VID function, decoded as nouveau
/// `dcb_gpio_parse` (ver 0x41) and `gf119_gpio_reset` do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpioVid {
    /// DCB function code (nouveau `DCB_GPIO_VIDn`).
    pub func: u8,
    /// GPIO line: bits 5:0 of byte 0. Its control register is
    /// `GPIO_LINE_BASE + 4 * line` (nouveau `gf119_gpio_drive/sense`).
    pub line: u8,
    /// Byte 0 bit 7: the default state nouveau's `gf119_gpio_reset` sets.
    pub default_high: bool,
    /// Byte 2: nouveau `unk0`, written to the line register bits 7:0
    /// (envytools `SPECIAL_IDX`/`MODE`); 0 = plain GPIO.
    pub select: u8,
    /// Byte 4 bits 5:4 and 7:6: nouveau `log[0]`/`log[1]`, the drive for
    /// logical 0 and 1 (bit 1 = input, bit 0 = level).
    pub log: [u8; 2],
}

/// BAR0 GPIO line registers on GF119 and later (nouveau `gf119_gpio`,
/// envytools `PGPIO.GPIO[0x20]` at 0xd610): bit 12 OUT, 13 OE, 14 IN,
/// 15 OUT_NEG, bits 7:0 the special-function select.
pub const GPIO_LINE_BASE: u32 = 0x00d610;
pub const GPIO_LINES: u8 = 32;

/// DCB 4.1 GPIO voltage functions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpioVoltage {
    /// Bit n set when the VIDn function has a GPIO line.
    pub vid_mask: u8,
    /// VIDn entries, indexed by n.
    pub vids: [Option<GpioVid>; 8],
}

impl GpioVoltage {
    pub fn vid_lines(&self) -> u32 {
        self.vid_mask.count_ones()
    }

    /// The BAR0 register of the line carrying VIDn.
    pub fn vid_register(&self, n: usize) -> Option<u32> {
        let vid = self.vids.get(n)?.as_ref()?;
        Some(GPIO_LINE_BASE + 4 * u32::from(vid.line))
    }
}

/// Read the DCB GPIO table: version 0x41, six-byte header, five-byte
/// entries. Accept only boards without a VID PWM entry and with each VID
/// function on at most one line, as on both P100 images. Each VID entry
/// must be what both images have: a plain GPIO (select 0, byte 3 zero)
/// on a distinct line below 32, driven low for 0 and high for 1.
pub fn gpio_voltage(rom: &Gp100Rom<'_>) -> Result<GpioVoltage> {
    let table = rom.gpio_table()?;
    let &[0x41, 6, count, 5, ..] = table else {
        return Err(Error::Header(Table::Gpio));
    };
    let rows = records(Table::Gpio, table, 6, 5, usize::from(count))?;
    let mut vid_mask = 0u8;
    let mut vids = [None; 8];
    let mut lines = 0u32;
    for (index, row) in rows.as_chunks::<5>().0.iter().enumerate() {
        let bad = Error::Record(Table::Gpio, index as u8);
        if row[1] == GPIO_VID_PWM {
            return Err(bad);
        }
        let Some(vid) = GPIO_VID.iter().position(|func| *func == row[1]) else {
            continue;
        };
        let entry = GpioVid {
            func: row[1],
            line: row[0] & 0x3f,
            default_high: row[0] & 0x80 != 0,
            select: row[2],
            log: [(row[4] >> 4) & 3, row[4] >> 6],
        };
        if vid_mask & (1 << vid) != 0
            || row[0] & 0x40 != 0
            || entry.line >= GPIO_LINES
            || lines & (1 << entry.line) != 0
            || entry.select != 0
            || row[3] != 0
            || !crate::le::idx::eq(&entry.log, &[0, 1])
        {
            return Err(bad);
        }
        lines |= 1 << entry.line;
        vid_mask |= 1 << vid;
        vids[vid] = Some(entry);
    }
    Ok(GpioVoltage { vid_mask, vids })
}

/// A voltage device record (nvgpu `vbios_voltage_device_table_1x_entry`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoltageDevice {
    pub index: u8,
    pub kind: u8,
    pub volt_domain: u8,
    pub settle_time_us: u16,
    /// PSV: PWM input frequency (param0 bits 23:0).
    pub frequency_hz: u32,
    /// PSV: minimum, maximum and base voltage (24-bit fields).
    pub min_uv: u32,
    pub max_uv: u32,
    pub base_uv: u32,
    /// PSV: voltage steps (param3 bits 31:24).
    pub steps: u8,
    /// PSV: offset scale, the 24-bit param4 field sign-extended.
    pub scale_uv: i32,
}

impl VoltageDevice {
    /// Type 1: param0 bits 7:0. Equal to the GPIO VID mask (0x7f) on both
    /// images, so read here as the VID mask, by analogy with nouveau's
    /// volt table 0x50 `vidmask`. An inference.
    pub fn vid_mask(&self) -> Option<u8> {
        (self.kind == DEVICE_TYPE_1).then_some(self.frequency_hz as u8)
    }

    /// Type 1: voltage for a VID code, `base + code * scale` as nouveau's
    /// ranged VIDs (`nvkm_volt` ctor: `base += step` per code). Inferred
    /// for this device type; integer microvolts.
    pub fn gpio_vid_uv(&self, code: u8) -> Option<i64> {
        let mask = self.vid_mask()?;
        (code & !mask == 0)
            .then(|| i64::from(self.base_uv) + i64::from(code) * i64::from(self.scale_uv))
    }

    /// PSV: voltage for a PWM duty and period read from the VID PWM
    /// registers, `base + scale * duty / period` (nouveau `gk104_volt_get`,
    /// with nvgpu's base and offset-scale fields). Integer microvolts.
    pub fn pwm_uv(&self, duty: u32, period: u32) -> Option<i64> {
        if self.kind != DEVICE_PSV || period == 0 {
            return None;
        }
        Some(
            i64::from(self.base_uv)
                + i64::from(self.scale_uv) * i64::from(duty) / i64::from(period),
        )
    }

    /// PSV: the largest duty (at most `period`) whose voltage stays at or below `max_uv`.
    pub fn pwm_duty_for(&self, max_uv: u32, period: u32) -> Option<u32> {
        if self.kind != DEVICE_PSV || self.scale_uv <= 0 || max_uv < self.base_uv || period == 0 {
            return None;
        }
        // floor(scale * duty / period) <= max_uv - base_uv
        //   <=> duty <= floor(((max_uv - base_uv + 1) * period - 1) / scale).
        // A PWM duty cannot exceed 100 %, so clamp even when max_uv lies above
        // the device's full-scale voltage.
        let span = u64::from(max_uv - self.base_uv) + 1;
        let duty = ((span.checked_mul(u64::from(period))? - 1) / self.scale_uv as u64)
            .min(u64::from(period));
        u32::try_from(duty).ok()
    }

    /// PWM period in VID PWM counts. Only for PSV devices.
    pub fn pwm_period(&self) -> Option<u32> {
        if self.kind != DEVICE_PSV {
            return None;
        }
        VID_PWM_SOURCE_HZ.checked_div(self.frequency_hz)
    }

    /// The (period, duty) register pair of the THERM VID PWM channel nvgpu
    /// assigns to this device's domain. Only for PSV devices; inferred
    /// register spacing, see [`VID_PWM_CHANNEL_STRIDE`].
    pub fn pwm_registers(&self) -> Option<(u32, u32)> {
        if self.kind != DEVICE_PSV {
            return None;
        }
        let period = VID_PWM_PERIOD_BASE + u32::from(self.volt_domain) * VID_PWM_CHANNEL_STRIDE;
        Some((period, period + 4))
    }
}

fn sign_extend_24(value: u32) -> i32 {
    ((value << 8) as i32) >> 8
}

fn device(index: usize, record: &[u8]) -> Result<Option<VoltageDevice>> {
    let bad = Error::Record(Table::VoltDevice, index as u8);
    let kind = record[0];
    if kind == 0 {
        return Ok(None);
    }
    // Both P100 devices: no external device (param0 31:24 = 0xff), default
    // operation type (param1 31:24 = 0), one voltage step, and zero
    // reserved bytes in param2 and param4.
    if !matches!(kind, DEVICE_TYPE_1 | DEVICE_PSV)
        || !matches!(record[1], DOMAIN_LOGIC | DOMAIN_SRAM)
        || record[7] != 0xff
        || record[11] != 0
        || record[15] != 0
        || record[19] != 1
        || record[23] != 0
    {
        return Err(bad);
    }
    let device = VoltageDevice {
        index: index as u8,
        kind,
        volt_domain: record[1],
        settle_time_us: u16_at(record, 2),
        frequency_hz: u24_at(record, 4),
        min_uv: u24_at(record, 8),
        max_uv: u24_at(record, 12),
        base_uv: u24_at(record, 16),
        steps: record[19],
        scale_uv: sign_extend_24(u24_at(record, 20)),
    };
    if kind == DEVICE_PSV {
        // A positive-slope PWM whose full scale fits the device range and
        // whose period fits the 12-bit VID PWM counter.
        VID_PWM_SOURCE_HZ
            .checked_div(device.frequency_hz)
            .filter(|period| (1..=VID_PWM_COUNT_MAX).contains(period))
            .ok_or(bad)?;
        let scale = u32::try_from(device.scale_uv).map_err(|_| bad)?;
        if device.min_uv == 0
            || device.min_uv > device.base_uv
            || scale == 0
            || device
                .base_uv
                .checked_add(scale)
                .is_none_or(|top| top > device.max_uv)
        {
            return Err(bad);
        }
    } else if device.min_uv == 0 || device.min_uv > device.max_uv {
        return Err(bad);
    }
    Ok(Some(device))
}

/// A voltage rail record: nvgpu `vbios_voltage_rail_table_1x_entry` at the
/// eleven-byte size (`NV_VBIOS_VOLTAGE_RAIL_1X_ENTRY_SIZE_0B`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoltageRail {
    pub index: u8,
    pub boot_uv: u32,
    /// VFE equation indices (0xff = none): reliability limit, alternate
    /// reliability limit, over-voltage limit, boot voltage, Vmin limit and
    /// voltage margin limit (bytes 4, 5, 6, 8, 9, 10).
    pub vfe_equations: [u8; 6],
    /// Byte 7: power equation index (a power-equation table, not VFE).
    pub power_equation: u8,
}

/// A voltage policy record (nvgpu `vbios_voltage_policy_table_1x_entry`,
/// cut to the nine-byte P100 stride: type, param0 and param1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoltagePolicy {
    pub kind: u8,
    pub master_domain: u8,
    pub slave_domain: u8,
    /// VFE equations giving the minimum and maximum slave-minus-master delta.
    pub delta_min_equation: u8,
    pub delta_max_equation: u8,
    pub settle_time_intermediate_us: u16,
}

impl Default for VoltageDevice {
    fn default() -> Self {
        Self {
            index: 0,
            kind: 0,
            volt_domain: 0,
            settle_time_us: 0,
            frequency_hz: 0,
            min_uv: 0,
            max_uv: 0,
            base_uv: 0,
            steps: 0,
            scale_uv: 0,
        }
    }
}

impl Default for VoltageRail {
    fn default() -> Self {
        Self {
            index: 0,
            boot_uv: 0,
            vfe_equations: [0; 6],
            power_equation: 0,
        }
    }
}

impl Default for VoltagePolicy {
    fn default() -> Self {
        Self {
            kind: 0,
            master_domain: 0,
            slave_domain: 0,
            delta_min_equation: 0,
            delta_max_equation: 0,
            settle_time_intermediate_us: 0,
        }
    }
}

/// The P100 voltage device, rail and policy tables.
#[derive(Clone, Copy, Debug, Default)]
pub struct VoltageTables {
    devices: [Option<VoltageDevice>; MAX_DEVICES],
    device_count: u8,
    rails: [VoltageRail; 2],
    pub domain_hal: u8,
    pub policy: VoltagePolicy,
    pub perf_core_policy: u8,
}

impl VoltageTables {
    /// Parses the tables into `out` (the kernel object must not call `memcpy`,
    /// so the large struct is written in place rather than returned by value).
    pub fn from_rom_into(rom: &Gp100Rom<'_>, out: &mut Self) -> Result<()> {
        let devices = Self::devices(rom)?;
        let device_count = devices.iter().flatten().count() as u8;

        let data = rom.perf_table(Table::VoltRail, RAIL_POINTER)?;
        let (header, body, _) = table_v10(Table::VoltRail, data, 5, &[RAIL_BYTES as u8], 2)?;
        // Split rail: exactly LOGIC and SRAM.
        if header[4] != DOMAIN_HAL_SPLIT_RAIL || body.len() != 2 * RAIL_BYTES {
            return Err(Error::Header(Table::VoltRail));
        }
        let mut rails = [VoltageRail {
            index: 0,
            boot_uv: 0,
            vfe_equations: [0; 6],
            power_equation: 0,
        }; 2];
        for (index, (record, rail)) in body
            .as_chunks::<RAIL_BYTES>()
            .0
            .iter()
            .zip(&mut rails)
            .enumerate()
        {
            let boot_uv = u32_at(record, 0);
            // Both images: no alternate reliability limit and no margin
            // limit, every other index present.
            if boot_uv == 0
                || boot_uv > 0xff_ffff
                || record[5] != 0xff
                || record[10] != 0xff
                || [4, 6, 7, 8, 9].iter().any(|&at| record[at] == 0xff)
            {
                return Err(Error::Record(Table::VoltRail, index as u8));
            }
            *rail = VoltageRail {
                index: index as u8,
                boot_uv,
                vfe_equations: [
                    record[4], record[5], record[6], record[8], record[9], record[10],
                ],
                power_equation: record[7],
            };
        }
        // One device per domain, and each rail has its device.
        for domain in [DOMAIN_LOGIC, DOMAIN_SRAM] {
            let mut matching = devices.iter().flatten().filter(|d| d.volt_domain == domain);
            if matching.next().is_none() || matching.next().is_some() {
                return Err(Error::Reference(Table::VoltDevice, domain));
            }
        }

        let data = rom.perf_table(Table::VoltPolicy, POLICY_POINTER)?;
        let (header, body, _) = table_v10(Table::VoltPolicy, data, 5, &[POLICY_BYTES as u8], 1)?;
        let record = body;
        if header[4] != 0 {
            return Err(Error::Header(Table::VoltPolicy));
        }
        if record[0] != POLICY_SPLIT_RAIL_MULTI_STEP
            || record[1] != DOMAIN_LOGIC
            || record[2] != DOMAIN_SRAM
            || !crate::le::idx::eq(&record[7..9], &[0, 0])
        {
            return Err(Error::Record(Table::VoltPolicy, 0));
        }
        *out = Self {
            devices,
            device_count,
            rails,
            domain_hal: DOMAIN_HAL_SPLIT_RAIL,
            policy: VoltagePolicy {
                kind: record[0],
                master_domain: record[1],
                slave_domain: record[2],
                delta_min_equation: record[3],
                delta_max_equation: record[4],
                settle_time_intermediate_us: u16_at(record, 5),
            },
            perf_core_policy: header[4],
        };
        Ok(())
    }

    pub fn from_rom(rom: &Gp100Rom<'_>) -> Result<Self> {
        let mut out = Self::default();
        Self::from_rom_into(rom, &mut out)?;
        Ok(out)
    }

    fn devices(rom: &Gp100Rom<'_>) -> Result<[Option<VoltageDevice>; MAX_DEVICES]> {
        let data = rom.perf_table(Table::VoltDevice, DEVICE_POINTER)?;
        let (_, body, _) = table_v10(
            Table::VoltDevice,
            data,
            4,
            &[DEVICE_BYTES as u8],
            MAX_DEVICES as u8,
        )?;
        let mut devices = [None; MAX_DEVICES];
        for (index, record) in body.as_chunks::<DEVICE_BYTES>().0.iter().enumerate() {
            devices[index] = device(index, record)?;
        }
        Ok(devices)
    }

    pub fn devices_iter(&self) -> impl Iterator<Item = &VoltageDevice> {
        self.devices.iter().flatten()
    }

    pub fn device_count(&self) -> u8 {
        self.device_count
    }

    pub fn device_for_domain(&self, domain: u8) -> Option<&VoltageDevice> {
        self.devices_iter()
            .find(|device| device.volt_domain == domain)
    }

    pub fn rails(&self) -> &[VoltageRail; 2] {
        &self.rails
    }

    /// Every VFE equation index the voltage rails name, for the check
    /// against the VFE table (`0xff` means none and is skipped).
    pub fn rail_vfe_equations(&self) -> impl Iterator<Item = u8> + '_ {
        self.rails
            .iter()
            .flat_map(|rail| rail.vfe_equations)
            .filter(|index| *index != u8::MAX)
    }

    /// Every VFE equation index the voltage policy names, for the check
    /// against the VFE table (`0xff` means none and is skipped).
    pub fn policy_vfe_equations(&self) -> impl Iterator<Item = u8> + '_ {
        [
            self.policy.delta_min_equation,
            self.policy.delta_max_equation,
        ]
        .into_iter()
        .filter(|index| *index != u8::MAX)
    }
}

#[cfg(test)]
pub(super) mod tests {
    extern crate std;
    use super::super::gp100_vbios_tables::fixture::{table, Image};
    use super::*;

    pub fn psv(
        domain: u8,
        frequency_hz: u32,
        min: u32,
        max: u32,
        base: u32,
        scale: u32,
    ) -> [u8; 24] {
        let mut r = [0u8; 24];
        r[0] = DEVICE_PSV;
        r[1] = domain;
        r[2] = 0x80;
        r[4..8].copy_from_slice(&(frequency_hz | 0xff00_0000).to_le_bytes());
        r[8..12].copy_from_slice(&min.to_le_bytes());
        r[12..16].copy_from_slice(&max.to_le_bytes());
        r[16..20].copy_from_slice(&(base | 1 << 24).to_le_bytes());
        r[20..24].copy_from_slice(&scale.to_le_bytes());
        r
    }

    /// The P100 shape: a type-1 LOGIC device, a PSV SRAM device at 675 kHz,
    /// two rails and one split-rail policy.
    pub fn install(image: &mut Image) {
        // A 7-bit VID mask in param0 and a -6.25 mV step, like both images.
        let mut logic = psv(
            DOMAIN_LOGIC,
            0x0a_007f,
            487_500,
            1_200_000,
            1_200_000,
            0xff_e796,
        );
        logic[0] = DEVICE_TYPE_1;
        let sram = psv(DOMAIN_SRAM, 675_000, 300_000, 1_300_000, 300_000, 1_000_000);
        let devices = table(&[0x10, 4, 24, 4], &[&logic, &sram, &[0; 24], &[0; 24]]);
        let at = image.put(&devices);
        image.perf_pointer(DEVICE_POINTER, at);
        let rail = |boot: u32, first: u8| {
            let mut r = [0xffu8; 11];
            r[..4].copy_from_slice(&boot.to_le_bytes());
            r[4] = first;
            r[6] = first + 1;
            r[7] = first / 2;
            r[8] = first;
            r[9] = first + 1;
            r
        };
        let rails = table(
            &[0x10, 5, 11, 2, 1],
            &[&rail(800_000, 0), &rail(800_000, 2)],
        );
        let at = image.put(&rails);
        image.perf_pointer(RAIL_POINTER, at);
        let policy = table(&[0x10, 5, 9, 1, 0], &[&[2, 0, 1, 0, 1, 0x80, 0, 0, 0]]);
        let at = image.put(&policy);
        image.perf_pointer(POLICY_POINTER, at);
        let gpio = table(
            &[0x41, 6, 3, 5, 0, 0],
            &[
                &[0, 0x04, 0, 0, 0x4f],
                &[1, 0x05, 0, 0, 0x4f],
                &[2, 0x09, 0, 0, 0],
            ],
        );
        let at = image.put(&gpio);
        image.gpio(at);
    }

    fn parse(image: &Image) -> Result<VoltageTables> {
        VoltageTables::from_rom(&Gp100Rom::new(&image.rom)?)
    }

    #[test]
    fn gp100_voltage_split_rail_fixture() {
        let mut image = Image::new();
        install(&mut image);
        let tables = parse(&image).unwrap();
        assert_eq!(tables.device_count(), 2);
        let sram = tables.device_for_domain(DOMAIN_SRAM).unwrap();
        assert_eq!((sram.index, sram.kind, sram.steps), (1, DEVICE_PSV, 1));
        assert_eq!(sram.pwm_period(), Some(160));
        assert_eq!(sram.pwm_registers(), Some((0x20348, 0x2034c)));
        assert_eq!(sram.pwm_uv(80, 160), Some(800_000));
        assert_eq!(sram.pwm_duty_for(800_000, 160), Some(80));
        assert_eq!(sram.pwm_duty_for(800_999, 160), Some(80));
        // Largest duty inside the ceiling, not just the next duty: at a
        // 108-count period duty 1 reaches 309_259 uV and duty 2 exceeds it.
        let mut exact = *sram;
        exact.frequency_hz = 0;
        assert_eq!(exact.pwm_period(), None);
        exact.frequency_hz = VID_PWM_SOURCE_HZ / 108;
        assert_eq!(exact.pwm_period(), Some(108));
        assert_eq!(exact.pwm_uv(1, 108), Some(309_259));
        assert_eq!(exact.pwm_duty_for(309_259, 108), Some(1));
        assert_eq!(exact.pwm_duty_for(309_258, 108), Some(0));
        // With a 1 uV step at the base voltage, duties 0..9 all stay at base.
        let mut fine = *sram;
        fine.scale_uv = 1;
        fine.max_uv = fine.base_uv;
        assert_eq!(fine.pwm_uv(9, 10), Some(i64::from(fine.base_uv)));
        assert_eq!(fine.pwm_duty_for(fine.base_uv, 10), Some(9));
        assert_eq!(exact.pwm_duty_for(800_000, 0), None);
        // A ceiling above full scale cannot ask for a duty above 100 %.
        let mut wide = *sram;
        wide.max_uv = 2_000_000;
        assert_eq!(wide.pwm_duty_for(2_000_000, 160), Some(160));
        assert_eq!(sram.gpio_vid_uv(0), None);
        let logic = tables.device_for_domain(DOMAIN_LOGIC).unwrap();
        assert_eq!((logic.kind, logic.pwm_period()), (DEVICE_TYPE_1, None));
        assert_eq!((logic.vid_mask(), logic.scale_uv), (Some(0x7f), -6250));
        assert_eq!(logic.gpio_vid_uv(0), Some(1_200_000));
        assert_eq!(logic.gpio_vid_uv(127), Some(406_250));
        assert_eq!(logic.gpio_vid_uv(128), None);
        assert_eq!(logic.pwm_uv(1, 160), None);
        assert_eq!(tables.rails()[1].boot_uv, 800_000);
        assert_eq!(tables.rails()[1].power_equation, 1);
        assert_eq!(tables.policy.slave_domain, DOMAIN_SRAM);
        assert_eq!(tables.policy.settle_time_intermediate_us, 0x80);
        assert_eq!(
            tables.rail_vfe_equations().collect::<std::vec::Vec<_>>(),
            [0, 1, 0, 1, 2, 3, 2, 3]
        );
        assert_eq!(
            tables.policy_vfe_equations().collect::<std::vec::Vec<_>>(),
            [0, 1]
        );
        let gpio = gpio_voltage(&Gp100Rom::new(&image.rom).unwrap()).unwrap();
        assert_eq!((gpio.vid_mask, gpio.vid_lines()), (0b11, 2));
        assert_eq!(
            (gpio.vid_register(1), gpio.vid_register(2)),
            (Some(0xd614), None)
        );
        assert_eq!(
            gpio.vids[0].map(|v| (v.line, v.default_high)),
            Some((0, false))
        );
    }

    #[test]
    fn gp100_voltage_rejects_other_shapes() {
        let base = {
            let mut image = Image::new();
            install(&mut image);
            image
        };
        let device_at = |image: &Image| {
            u32::from_le_bytes(image.rom[0x140 + 0x6c..0x140 + 0x70].try_into().unwrap()) as usize
        };
        let rail_at = |image: &Image| {
            u32::from_le_bytes(image.rom[0x140 + 0x68..0x140 + 0x6c].try_into().unwrap()) as usize
        };
        type Edit<'a> = &'a dyn Fn(&mut Image);
        let cases: [(Edit, Error); 7] = [
            // GP107-style single-rail HAL.
            (
                &|i| {
                    let p = rail_at(i);
                    i.rom[p + 4] = 0
                },
                Error::Header(Table::VoltRail),
            ),
            // An alternate reliability limit equation.
            (
                &|i| {
                    let p = rail_at(i);
                    i.rom[p + 5 + 5] = 3
                },
                Error::Record(Table::VoltRail, 0),
            ),
            // An operation-type-1 (LPWR) device.
            (
                &|i| {
                    let p = device_at(i);
                    i.rom[p + 4 + 24 + 11] = 1
                },
                Error::Record(Table::VoltDevice, 1),
            ),
            // A PWM frequency whose period overflows the 12-bit counter.
            (
                &|i| {
                    let p = device_at(i);
                    i.rom[p + 4 + 24 + 4..][..3].copy_from_slice(&[0x10, 0x27, 0])
                },
                Error::Record(Table::VoltDevice, 1),
            ),
            // Both devices on LOGIC.
            (
                &|i| {
                    let p = device_at(i);
                    i.rom[p + 4 + 24 + 1] = 0
                },
                Error::Reference(Table::VoltDevice, DOMAIN_LOGIC),
            ),
            // Device stride 20.
            (
                &|i| {
                    let p = device_at(i);
                    i.rom[p + 2] = 20
                },
                Error::Header(Table::VoltDevice),
            ),
            // Unknown device type 3.
            (
                &|i| {
                    let p = device_at(i);
                    i.rom[p + 4] = 3
                },
                Error::Record(Table::VoltDevice, 0),
            ),
        ];
        for (edit, error) in cases {
            let mut image = Image::new();
            image.rom.clone_from(&base.rom);
            edit(&mut image);
            assert_eq!(parse(&image).err(), Some(error));
        }
    }

    #[test]
    fn gp100_gpio_rejects_vid_pwm() {
        let mut image = Image::new();
        install(&mut image);
        let gpio = table(&[0x41, 6, 1, 5, 0, 0], &[&[0, 0x81, 0x5d, 0x80, 0]]);
        let at = image.put(&gpio);
        image.gpio(at);
        assert_eq!(
            gpio_voltage(&Gp100Rom::new(&image.rom).unwrap()).err(),
            Some(Error::Record(Table::Gpio, 0))
        );
    }

    #[test]
    fn gp100_gpio_vid_lines_must_be_plain_outputs() {
        // A special-function select, an input drive, a shared line.
        let rows: [[u8; 5]; 3] = [
            [0, 0x04, 0x5d, 0, 0x4f],
            [0, 0x04, 0, 0, 0x6f],
            [3, 0x05, 0, 0, 0x4f],
        ];
        for (n, row) in rows.iter().enumerate() {
            let mut image = Image::new();
            install(&mut image);
            let first: &[u8] = if n == 2 {
                &[3, 0x04, 0, 0, 0x4f]
            } else {
                &[9, 0x09, 0, 0, 0]
            };
            let gpio = table(&[0x41, 6, 2, 5, 0, 0], &[first, row]);
            let at = image.put(&gpio);
            image.gpio(at);
            assert_eq!(
                gpio_voltage(&Gp100Rom::new(&image.rom).unwrap()).err(),
                Some(Error::Record(Table::Gpio, 1)),
                "case {n}"
            );
        }
    }
}

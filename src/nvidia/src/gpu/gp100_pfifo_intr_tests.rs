extern crate std;

use super::*;
use std::collections::HashMap;

/// Registers with plain write semantics plus W1C on `NV_PFIFO_INTR_0` and the PBDMA status
/// words `0x40108`/`0x40148` (per PBDMA), as the hardware treats them.
struct FifoMock(HashMap<u32, u32>);
impl FifoMock {
    fn rd(&mut self, a: u32) -> u32 {
        *self.0.get(&a).unwrap_or(&0)
    }
}
impl RegisterIo for FifoMock {
    fn read32(&mut self, a: u32) -> Result<u32, NvStatus> {
        Ok(self.rd(a))
    }
    fn write32(&mut self, a: u32, v: u32) -> Result<(), NvStatus> {
        let pbdma = (PBDMA_BASE..PBDMA_BASE + 14 * PBDMA_STRIDE).contains(&a);
        let pbdma_status = pbdma && matches!(a & (PBDMA_STRIDE - 1), 0x108 | 0x148);
        if a == PFIFO_INTR_0 || pbdma_status {
            let cur = self.rd(a);
            self.0.insert(a, cur & !v);
        } else {
            self.0.insert(a, v);
        }
        Ok(())
    }
}

#[test]
fn enable_pfifo_interrupts_writes_the_fifo_load_enables() {
    let mut m = FifoMock(HashMap::new());
    assert_eq!(PFIFO_CFG0, 0x2004);
    // NV_PFIFO_CFG0 (0x2004) carries the PBDMA count; 0x204 is the separate PBDMA
    // enable-mask register and must not drive the count.
    m.0.insert(0x2004, 0x3);
    m.0.insert(0x204, 0x5);
    m.0.insert(PFIFO_INTR_0, 0x0000_0100);
    m.0.insert(PFIFO_INTR_EN_0, 0x1234_5678);
    m.0.insert(PFIFO_SCHEDULER_REG, 0x0000_00ff);
    for pbdma in 0..3u32 {
        let base = 0x40000 + pbdma * 0x2000;
        m.0.insert(base + 0x13c, 0xefff_feff);
        m.0.insert(base + 0x10c, 0x0000_0001);
        m.0.insert(base + 0x14c, 0x0000_0002);
        m.0.insert(base + 0x108, u32::MAX);
        m.0.insert(base + 0x148, u32::MAX);
    }
    let mut saved = PfifoInterrupts::EMPTY;
    enable_pfifo_interrupts(&mut m, &mut saved).unwrap();
    assert_eq!(m.rd(PFIFO_INTR_EN_0), PFIFO_INTR_ENABLE_MASK);
    assert_eq!(m.rd(PFIFO_SCHEDULER_REG), PFIFO_SCHEDULER_MASK);
    for pbdma in 0..3u32 {
        let base = 0x40000 + pbdma * 0x2000;
        assert_eq!(m.rd(base + 0x10c), 0xffff_f7ff);
        assert_eq!(m.rd(base + 0x13c), 0xefff_f6ff);
        assert_eq!(m.rd(base + 0x14c), u32::MAX);
        // Pending status is never written at start.
        assert_eq!(m.rd(base + 0x108), u32::MAX);
        assert_eq!(m.rd(base + 0x148), u32::MAX);
    }
    assert_eq!(m.rd(0x40000 + 3 * 0x2000 + 0x10c), 0, "PBDMA 3 left alone");
    assert_eq!(saved.pbdmas, 3);
    assert_eq!(saved.intr_en, 0x1234_5678);
    assert_eq!(saved.scheduler, 0x0000_00ff);
    assert_eq!(saved.pbdma[0], [0xefff_feff, 0x0000_0001, 0x0000_0002]);
}

#[test]
fn enable_pfifo_interrupts_clamps_the_pbdma_count() {
    let mut m = FifoMock(HashMap::new());
    m.0.insert(0x2004, 0xff);
    m.0.insert(0x204, 0x1);
    let mut saved = PfifoInterrupts::EMPTY;
    enable_pfifo_interrupts(&mut m, &mut saved).unwrap();
    let last = 0x40000 + 13 * 0x2000;
    assert_eq!(saved.pbdmas, PFIFO_MAX_PBDMAS);
    assert_eq!(m.rd(last + 0x10c), 0xffff_f7ff, "PBDMA 13 enabled");
    assert_eq!(m.rd(last + 0x2000 + 0x10c), 0, "PBDMA 14 not touched");
    m.0.insert(0x2004, 0);
    let mut empty = FifoMock(HashMap::new());
    let mut saved0 = PfifoInterrupts::EMPTY;
    enable_pfifo_interrupts(&mut empty, &mut saved0).unwrap();
    assert_eq!(saved0.pbdmas, 0);
    assert_eq!(empty.rd(0x4010c), 0, "a count of 0 enables no PBDMA");
}

#[test]
fn enable_pfifo_interrupts_keeps_pending_fifo_and_pbdma_status() {
    let mut m = FifoMock(HashMap::new());
    m.0.insert(PFIFO_CFG0, 0x2);
    m.0.insert(PFIFO_INTR_0, 0x2000_0001);
    m.0.insert(0x40108, 0x0100_0000);
    m.0.insert(0x42148, 0x0000_0010);
    let mut saved = PfifoInterrupts::EMPTY;
    enable_pfifo_interrupts(&mut m, &mut saved).unwrap();
    assert_eq!(m.rd(PFIFO_INTR_0), 0x2000_0001, "pending PFIFO status kept");
    assert_eq!(m.rd(0x40108), 0x0100_0000, "pending PBDMA INTR_0 kept");
    assert_eq!(m.rd(0x42148), 0x0000_0010, "pending PBDMA INTR_1 kept");
    // The mock clears on any write to those W1C words, so non-zero read-back means no
    // write-1-to-clear status write happened at start.
}

#[test]
fn restore_pfifo_interrupts_returns_the_saved_configuration() {
    let mut m = FifoMock(HashMap::new());
    m.0.insert(PFIFO_CFG0, 0x2);
    m.0.insert(PFIFO_SCHEDULER_REG, 0x1111_2222);
    m.0.insert(PFIFO_INTR_EN_0, 0x3333_4444);
    m.0.insert(0x4013c, 0x5555_6666);
    m.0.insert(0x4010c, 0x7777_8888);
    m.0.insert(0x4014c, 0x9999_aaaa);
    m.0.insert(0x4213c, 0xbbbb_cccc);
    m.0.insert(0x4210c, 0xdddd_eeee);
    m.0.insert(0x4214c, 0x1111_1111);
    let mut saved = PfifoInterrupts::EMPTY;
    enable_pfifo_interrupts(&mut m, &mut saved).unwrap();
    restore_pfifo_interrupts(&mut m, &saved).unwrap();
    assert_eq!(m.rd(PFIFO_SCHEDULER_REG), 0x1111_2222);
    assert_eq!(m.rd(PFIFO_INTR_EN_0), 0x3333_4444);
    assert_eq!(m.rd(0x4013c), 0x5555_6666);
    assert_eq!(m.rd(0x4010c), 0x7777_8888);
    assert_eq!(m.rd(0x4014c), 0x9999_aaaa);
    assert_eq!(m.rd(0x4213c), 0xbbbb_cccc);
    assert_eq!(m.rd(0x4210c), 0xdddd_eeee);
    assert_eq!(m.rd(0x4214c), 0x1111_1111);
    // PBDMA 2 was not visited by a count of 2 and stays untouched.
    assert_eq!(m.rd(0x4413c), 0);
}

#[test]
fn restore_pfifo_interrupts_restores_an_all_zero_saved_configuration() {
    // A zero PBDMA count with zero scheduler and PFIFO enable values is still a valid saved
    // configuration: enable_pfifo_interrupts wrote the scheduler and PFIFO enables, so restore
    // must write the saved zeros back.
    let mut m = FifoMock(HashMap::new());
    m.0.insert(PFIFO_CFG0, 0);
    m.0.insert(PFIFO_SCHEDULER_REG, 0);
    m.0.insert(PFIFO_INTR_EN_0, 0);
    let mut saved = PfifoInterrupts::EMPTY;
    enable_pfifo_interrupts(&mut m, &mut saved).unwrap();
    assert_eq!(m.rd(PFIFO_SCHEDULER_REG), PFIFO_SCHEDULER_MASK);
    assert_eq!(m.rd(PFIFO_INTR_EN_0), PFIFO_INTR_ENABLE_MASK);
    restore_pfifo_interrupts(&mut m, &saved).unwrap();
    assert_eq!(m.rd(PFIFO_SCHEDULER_REG), 0);
    assert_eq!(m.rd(PFIFO_INTR_EN_0), 0);
    assert_eq!(m.rd(0x4010c), 0, "a zero PBDMA count visits no PBDMA");
}

/// A read that gives no value changes nothing, and a write that fails puts back what was written.
#[test]
fn enable_pfifo_interrupts_leaves_nothing_behind_on_an_error() {
    struct Failing(FifoMock, u32);
    impl RegisterIo for Failing {
        fn read32(&mut self, a: u32) -> Result<u32, NvStatus> {
            self.0.read32(a)
        }
        fn write32(&mut self, a: u32, v: u32) -> Result<(), NvStatus> {
            if self.1 == a {
                self.1 = 0;
                return Err(NvStatus(0x40));
            }
            self.0.write32(a, v)
        }
    }
    let regs = HashMap::from([
        (PFIFO_CFG0, 1),
        (PFIFO_INTR_EN_0, 5),
        (0x4010c, 6),
        (0x4014c, 7),
    ]);
    let mut saved = PfifoInterrupts::EMPTY;
    let mut m = FifoMock(regs.clone());
    m.0.insert(0x4014c, 0xbadf_1100);
    let before = m.0.clone();
    assert!(enable_pfifo_interrupts(&mut m, &mut saved).is_err());
    assert_eq!(m.0, before);
    let mut m = Failing(FifoMock(regs), 0x4014c);
    assert!(enable_pfifo_interrupts(&mut m, &mut saved).is_err());
    assert_eq!(
        [PFIFO_INTR_EN_0, 0x4010c, 0x4014c].map(|a| m.0.rd(a)),
        [5, 6, 7]
    );
}

#[test]
fn the_mmu_fault_interrupt_comes_on_again_when_no_fault_is_pending() {
    for (pending, en, result, after) in [
        (0x1000_0000, 0x6fff_ffff, Ok(false), 0x6fff_ffff),
        (0, 0x6fff_ffff, Ok(true), 0x7fff_ffff),
        (0x1000_0000, 0x7fff_ffff, Ok(true), 0x7fff_ffff),
        (0xbadf_1100, 0x6fff_ffff, Err(NvStatus(0x40)), 0x6fff_ffff),
    ] {
        let mut m = FifoMock(HashMap::from([
            (PFIFO_INTR_0, pending),
            (PFIFO_INTR_EN_0, en),
        ]));
        assert_eq!(rearm_mmu_fault(&mut m), result);
        assert_eq!(m.rd(PFIFO_INTR_EN_0), after);
    }
}

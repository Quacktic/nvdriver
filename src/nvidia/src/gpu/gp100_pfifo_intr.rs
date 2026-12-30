//! PFIFO and PBDMA interrupt sources of a GP100. On a GV100 the FIFO load turns them on; the signed Pascal runtime does
//! not run it.
use crate::fifo::load::INTERRUPT as PFIFO_INTR_0;
use crate::gpu::bar0_poll::is_pri_fault_word;
use crate::gpu::gv100_irq_service::{PFIFO_INTR_0_MMU_FAULT, PFIFO_INTR_EN_0};
use crate::gpu::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// The FIFO load's scheduler mask.
const PFIFO_SCHEDULER_REG: u32 = 0x2528;
/// `NV_PFIFO_CFG0`, low byte = `NUM_PBDMA`. Not `0x204`, the PBDMA enable mask.
const PFIFO_CFG0: u32 = 0x2004;
/// PBDMAs of the GP100-class FIFO (`NV_PFIFO_INTR_PBDMA_ID_STATUS__SIZE_1`).
const PFIFO_MAX_PBDMAS: u8 = 14;
/// What the original's FIFO StateLoad writes (`_nv027984rm` -> `fifo::init::initialize_interrupts`): every PFIFO
/// interrupt except the non-stall bit 31, and the scheduler mask.
const PFIFO_INTR_ENABLE_MASK: u32 = 0x7fff_ffff;
const PFIFO_SCHEDULER_MASK: u32 = 0x8000_0000;
const PBDMA_BASE: u32 = 0x4_0000;
const PBDMA_STRIDE: u32 = 0x2000;
/// `NV_PPBDMA_INTR_EN_0(0)` and `NV_PPBDMA_INTR_EN_1(0)`.
const PBDMA_INTR_EN_0_OFF: u32 = 0x10c;
const PBDMA_INTR_EN_1_OFF: u32 = 0x14c;
/// The FIFO load clears bit 11 of this word (`fifo::init::initialize_pbdma_interrupts`).
const PBDMA_INTR_RMW_OFF: u32 = 0x13c;
const PBDMA_INTR_ENABLE_MASK: u32 = 0xffff_f7ff;

/// The words that [`enable_pfifo_interrupts`] replaced, for [`restore_pfifo_interrupts`]. Not `Copy` and passed by
/// reference, so that no `memcpy` of the 180 bytes gets into the kernel object. All words can be 0 in a valid record.
pub struct PfifoInterrupts {
    scheduler: u32,
    intr_en: u32,
    pbdmas: u8,
    /// Per PBDMA `0x4013c`, `0x4010c` and `0x4014c`.
    pbdma: [[u32; 3]; PFIFO_MAX_PBDMAS as usize],
}

impl PfifoInterrupts {
    pub const EMPTY: Self = Self {
        scheduler: 0,
        intr_en: 0,
        pbdmas: 0,
        pbdma: [[0; 3]; PFIFO_MAX_PBDMAS as usize],
    };

    fn pbdmas(&self) -> impl Iterator<Item = (u32, &[u32; 3])> {
        let bases = (0..u32::from(self.pbdmas)).map(|i| PBDMA_BASE + i * PBDMA_STRIDE);
        bases.zip(self.pbdma.iter())
    }
}

/// Turns the sources on, as the FIFO load does (`_nv028308rm`). Without them `NV_PFIFO_INTR_0` never raises its bit in
/// `NV_PMC_INTR(0)`, and a PBDMA `DEVICE` trap stalls its channel until the next poll. The status words that the load
/// also clears (`0x2100`, `0x40108`, `0x40148`) are not written: what is pending stays for the interrupt service.
///
/// Reads all words into `saved` first. On an error nothing stays changed.
pub fn enable_pfifo_interrupts(
    io: &mut impl RegisterIo,
    saved: &mut PfifoInterrupts,
) -> Result<(), NvStatus> {
    saved.scheduler = read(io, PFIFO_SCHEDULER_REG)?;
    saved.intr_en = read(io, PFIFO_INTR_EN_0)?;
    saved.pbdmas = (read(io, PFIFO_CFG0)? & 0xff).min(u32::from(PFIFO_MAX_PBDMAS)) as u8;
    let mut base = PBDMA_BASE;
    for words in saved.pbdma.iter_mut().take(usize::from(saved.pbdmas)) {
        words[0] = read(io, base + PBDMA_INTR_RMW_OFF)?;
        words[1] = read(io, base + PBDMA_INTR_EN_0_OFF)?;
        words[2] = read(io, base + PBDMA_INTR_EN_1_OFF)?;
        base += PBDMA_STRIDE;
    }
    let enabled = write_enables(io, saved);
    if enabled.is_err() {
        let _ = restore_pfifo_interrupts(io, saved);
    }
    enabled
}

fn write_enables(io: &mut impl RegisterIo, saved: &PfifoInterrupts) -> Result<(), NvStatus> {
    io.write32(PFIFO_SCHEDULER_REG, PFIFO_SCHEDULER_MASK)?;
    io.write32(PFIFO_INTR_EN_0, PFIFO_INTR_ENABLE_MASK)?;
    for (base, words) in saved.pbdmas() {
        io.write32(base + PBDMA_INTR_RMW_OFF, words[0] & PBDMA_INTR_ENABLE_MASK)?;
        io.write32(base + PBDMA_INTR_EN_0_OFF, PBDMA_INTR_ENABLE_MASK)?;
        io.write32(base + PBDMA_INTR_EN_1_OFF, u32::MAX)?;
    }
    Ok(())
}

/// Writes the words of `saved` back.
pub fn restore_pfifo_interrupts(
    io: &mut impl RegisterIo,
    saved: &PfifoInterrupts,
) -> Result<(), NvStatus> {
    io.write32(PFIFO_SCHEDULER_REG, saved.scheduler)?;
    io.write32(PFIFO_INTR_EN_0, saved.intr_en)?;
    for (base, words) in saved.pbdmas() {
        io.write32(base + PBDMA_INTR_RMW_OFF, words[0])?;
        io.write32(base + PBDMA_INTR_EN_0_OFF, words[1])?;
        io.write32(base + PBDMA_INTR_EN_1_OFF, words[2])?;
    }
    Ok(())
}

/// Turns the MMU fault interrupt on again that the interrupt service turned off
/// (`gv100_irq_service::ServiceOutcome::mmu_fault_left`). `false`: it stays off, because a fault is still pending.
pub fn rearm_mmu_fault(io: &mut impl RegisterIo) -> Result<bool, NvStatus> {
    let en = read(io, PFIFO_INTR_EN_0)?;
    if en & PFIFO_INTR_0_MMU_FAULT != 0 {
        return Ok(true);
    }
    if read(io, PFIFO_INTR_0)? & PFIFO_INTR_0_MMU_FAULT != 0 {
        return Ok(false);
    }
    io.write32(PFIFO_INTR_EN_0, en | PFIFO_INTR_0_MMU_FAULT)?;
    Ok(true)
}

fn read(io: &mut impl RegisterIo, offset: u32) -> Result<u32, NvStatus> {
    match io.read32(offset)? {
        word if is_pri_fault_word(word) => Err(NvStatus(0x40)),
        word => Ok(word),
    }
}

#[cfg(test)]
#[path = "gp100_pfifo_intr_tests.rs"]
mod tests;

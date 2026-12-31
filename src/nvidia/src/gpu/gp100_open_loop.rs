// SPDX-License-Identifier: MIT
//! The core clock of a Tesla P100 (GP100) in open loop, without a clock request to its PMU.
//!
//! The VBIOS leaves the four clocks of GP100 at their boot multipliers, in the fixed mode of
//! `SW_FREQ_REQ`, and nothing moves them after that while nobody asks the PMU's firmware to: the core
//! stays at 405 MHz. The registers are those of GV100 (see `gv100_p0_boost`), with GP100's step of
//! 405/32 MHz (see `nafll_clock`).
//!
//! This raises the multipliers and leaves both voltage regulators alone. So it stops at a clock that
//! the stock driver runs at the voltage that a P100 boots with, see [`MAX_NDIV`].
//!
//! Moving these clocks without the PMU is stock divergence SD-5140.
use super::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// 1012.5 MHz, the highest core clock without a change of the voltage.
///
/// In the points that driver 580 asked of the PMU of two Tesla P100 PCIe 16 GB (97 points, recorded in
/// #2277 [O]) both rails stay on their lowest voltage up to NDIV 85 (1075.8 MHz), and that is not above
/// the voltage these cards boot with. The five multipliers below that are the margin for a card that
/// needs more.
pub const MAX_NDIV: u16 = 85;
/// 1328 MHz, the stock driver's sustained core clock. Only for a rail raised
/// above boot voltage by the host (`p100_vid_code`): asking for more than
/// [`MAX_NDIV`] clamps here instead of there, and the caller owns the
/// voltage check that makes it safe.
pub const MAX_NDIV_RAISED: u16 = 92;
/// At this temperature of the chip the clocks go back to those of the VBIOS.
pub const HOT_C: i32 = 80;
/// At this one they rise again.
pub const COOL_C: i32 = 70;

const BOOT_0: u32 = 0;
/// Bits 31:20 of `BOOT_0`, and the implementation below them: GP100.
const GP100: u32 = 0x130;
const NDIV: u32 = 0x1ff << 4;
/// The four requests as the VBIOS of a Tesla P100 PCIe 16 GB leaves them [O], in the order of `CLOCKS`.
/// Only these words are taken for the boot clocks. Another card's VBIOS, or a clock that an earlier
/// driver left elevated, is refused: its words would be the ones that stop() restores.
const VBIOS: [u32; 4] = [0x0020_020c, 0x0020_03cc, 0x0020_03cc, 0x0020_041c];
/// How far one move takes the core clock.
const STEP: u16 = 4;
/// Between two moves. A frequency lock loop of GV100 settles within this time (`gv100_p0_boost`).
const SETTLE_US: u32 = 1000;

/// One of the four frequency lock loops.
struct Clock {
    /// `SW_FREQ_REQ` of the loop.
    request: u32,
    /// Its share of the core clock. The VBIOS has these numbers in the clock program of P0
    /// (`gp100_clock_plan`), and the stock driver's points follow them.
    percent: u32,
}

/// The core clock (GPC) first, then LTC, XBAR and SYS.
const CLOCKS: [Clock; 4] = [
    Clock {
        request: 0x0013_2a58,
        percent: 100,
    },
    Clock {
        request: 0x0013_6258,
        percent: 97,
    },
    Clock {
        request: 0x0013_6458,
        percent: 99,
    },
    Clock {
        request: 0x0013_6e58,
        percent: 90,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Register(NvStatus),
    /// Not a GP100, or it does not answer: `BOOT_0`.
    Chip(u32),
    /// A request that this driver did not find or leave like this: its register and its word. Nothing
    /// was written after it was read.
    Request(u32, u32),
}

impl From<NvStatus> for Error {
    fn from(status: NvStatus) -> Self {
        Self::Register(status)
    }
}

/// The clocks of one card that this driver moves.
#[derive(Debug, PartialEq, Eq)]
pub struct OpenLoop {
    /// The requests as the VBIOS left them.
    boot: [u32; CLOCKS.len()],
    /// The multiplier of the core clock before the last move.
    now: u16,
    /// Where that move goes. While it is not `now`, a move has broken off, and each clock is at the
    /// one or at the other.
    target: u16,
    /// The one that was asked for.
    wanted: u16,
    /// While the VBIOS's words are written in one move, the ends of the move before: `now` and `target`.
    restoring: Option<[u16; 2]>,
    /// The chip was hot, or without a temperature, and has not been cool since. The core clock belongs
    /// at the VBIOS's, also when the move there broke off and the chip is no longer hot.
    hot: bool,
}

const fn ndiv(word: u32) -> u16 {
    ((word & NDIV) >> 4) as u16
}

/// Puts one request back to `word` if it is not there, and reads it back. A word that is not one of
/// `ours` is somebody else's and stays. The settle time follows every write, also one that fails, so
/// that a move which comes next starts after it.
fn restore<I: RegisterIo>(
    io: &mut I,
    request: u32,
    word: u32,
    ours: [u32; 2],
    delay_us: &mut impl FnMut(&mut I, u32),
) -> Result<(), Error> {
    let found = io.read32(request)?;
    if found == word {
        return Ok(());
    }
    if !ours.contains(&found) {
        return Err(Error::Request(request, found));
    }
    let written = io.write32(request, word);
    delay_us(io, SETTLE_US);
    written?;
    let kept = io.read32(request)?;
    if kept != word {
        return Err(Error::Request(request, kept));
    }
    Ok(())
}

impl OpenLoop {
    /// Reads what the VBIOS left and refuses any other word. Writes nothing. `wanted` is limited to
    /// [`MAX_NDIV`], or to [`MAX_NDIV_RAISED`] when it asks above that cap: the caller has
    /// raised the rail and owns proving it.
    pub fn find<I: RegisterIo>(io: &mut I, wanted: u16) -> Result<Self, Error> {
        let chip = io.read32(BOOT_0)?;
        if chip >> 20 != GP100 {
            return Err(Error::Chip(chip));
        }
        let mut boot = [0; CLOCKS.len()];
        for (index, word) in boot.iter_mut().enumerate() {
            let request = CLOCKS[index].request;
            *word = io.read32(request)?;
            // The signed GR start programs the loops with its own non-NDIV bits
            // (0xf00204 vs the VBIOS 0x0020020c) and keeps the NDIV a previous
            // settle left, so accept any NDIV from the VBIOS's up to the raised
            // cap as long as the rest of the word is one we know. A clock that
            // something else moves, or a word with foreign bits, is refused:
            // `word` preserves every bit but NDIV on write, and the word found
            // here is the one `stop()` restores.
            let shape_ok = *word & !NDIV == VBIOS[index] & !NDIV
                || (index == 0 && *word & !NDIV == 0x00f0_0004);
            if !shape_ok || !(ndiv(VBIOS[index])..=MAX_NDIV_RAISED).contains(&ndiv(*word)) {
                return Err(Error::Request(request, *word));
            }
        }
        let now = ndiv(boot[0]);
        Ok(Self {
            boot,
            now,
            target: now,
            wanted: wanted
                .min(if wanted > MAX_NDIV {
                    MAX_NDIV_RAISED
                } else {
                    MAX_NDIV
                })
                .max(now),
            restoring: None,
            hot: false,
        })
    }

    /// The multiplier of the core clock now: the higher one while a move has broken off.
    pub fn ndiv(&self) -> u16 {
        self.now.max(self.target)
    }

    /// The request of clock `index` for a core clock: never below what the VBIOS left.
    fn word(&self, index: usize, core: u16) -> u32 {
        let boot = self.boot[index];
        let share = (u32::from(core) * CLOCKS[index].percent / 100) as u16;
        boot & !NDIV | u32::from(share.max(ndiv(boot))) << 4
    }

    /// The words of this driver that clock `index` can hold while a move between these `ends` has broken
    /// off.
    fn words(&self, index: usize, ends: [u16; 2]) -> [u32; 2] {
        ends.map(|core| self.word(index, core))
    }

    /// One move, from `now` to `target`. The clocks that follow rise before the core clock and fall
    /// after it. After an error `target` stays, for [`go`](Self::go) to finish. `finishing` says the move
    /// being made broke off and is finished here: only then may a request already hold the new word.
    fn step<I: RegisterIo>(
        &mut self,
        io: &mut I,
        delay_us: &mut impl FnMut(&mut I, u32),
        finishing: bool,
    ) -> Result<(), Error> {
        let moved = self.write(io, finishing);
        // Also after an error: some of the clocks may have moved, and the next move can come at once.
        delay_us(io, SETTLE_US);
        moved?;
        self.now = self.target;
        Ok(())
    }

    /// The four requests of a [`step`](Self::step).
    fn write<I: RegisterIo>(&self, io: &mut I, finishing: bool) -> Result<(), Error> {
        let up = self.target > self.now;
        for n in 0..CLOCKS.len() {
            let index = if up { CLOCKS.len() - 1 - n } else { n };
            let (request, old) = (CLOCKS[index].request, self.word(index, self.now));
            let found = io.read32(request)?;
            let new = self.word(index, self.target);
            // A move that broke off has left some of the clocks at the new multiplier, so finishing it
            // accepts either end. A fresh move accepts only the old one: a request that already holds
            // the new word was written by somebody else, and taking it for ours would go on moving
            // clocks on top of it.
            if found != old && !(finishing && found == new) {
                return Err(Error::Request(request, found));
            }
            io.write32(request, new)?;
            let kept = io.read32(request)?;
            if kept != new {
                return Err(Error::Request(request, kept));
            }
        }
        Ok(())
    }

    fn go<I: RegisterIo>(
        &mut self,
        io: &mut I,
        core: u16,
        delay_us: &mut impl FnMut(&mut I, u32),
    ) -> Result<(), Error> {
        // Whichever way a move went that broke off, the clocks are its two ends: finish it downwards.
        (self.now, self.target) = (self.now.max(self.target), self.now.min(self.target));
        if self.now != self.target {
            self.step(io, delay_us, true)?;
        } else if self.now == core {
            // No move reads the requests, and the clock may be somebody else's by now.
            return self.check(io);
        }
        while self.now != core {
            self.target = if core > self.now {
                core.min(self.now + STEP)
            } else {
                core.max(self.now.saturating_sub(STEP))
            };
            self.step(io, delay_us, false)?;
        }
        Ok(())
    }

    /// Moves the clocks to where they belong at this temperature of the chip. Without a temperature that
    /// is where the VBIOS had them.
    pub fn settle<I: RegisterIo>(
        &mut self,
        io: &mut I,
        celsius: Option<i32>,
        mut delay_us: impl FnMut(&mut I, u32),
    ) -> Result<(), Error> {
        // Before anything that can fail: the next temperature may be between the two.
        self.hot |= celsius.is_none_or(|celsius| celsius >= HOT_C);
        // A cool sample ends the heat before the ramp down below chooses a target: a hot move that
        // broke off above the VBIOS's clocks must not make a full trip down to them only to climb back
        // to the wanted one. `go` still finishes any interrupted move downwards first.
        let cool = celsius.is_some_and(|celsius| celsius <= COOL_C);
        if cool {
            self.hot = false;
        }
        if self.restoring.is_some() {
            self.check(io)?;
            self.restore_all(io, &mut delay_us)?;
        }
        if self.hot {
            self.go(io, ndiv(self.boot[0]), &mut delay_us)?;
        }
        // After the restore, which sets `now`: between the two temperatures the clock stays where it is.
        let core = if cool {
            self.wanted
        } else {
            self.now.min(self.target)
        };
        self.go(io, core, &mut delay_us)
    }

    /// Puts the requests back as they were found, also after an error of a move. A request that holds
    /// somebody else's word is not written, and is an error. The core clock goes back first: if it does
    /// not take its word, or is somebody else's, the others stay where they are and the error is returned.
    /// Otherwise every other request is tried, and the first error is returned. The next [`settle`](Self::settle)
    /// then finishes the restore before it moves a clock.
    pub fn stop<I: RegisterIo>(
        &mut self,
        io: &mut I,
        mut delay_us: impl FnMut(&mut I, u32),
    ) -> Result<(), Error> {
        // The steps end early where a move broke off, and there is no step to make if that was the first
        // one. Lower is safe in one move, so write every request of ours that is not back yet and look: the
        // restore meets what ended the steps again, and returns it. A restore that broke off is only
        // finished: a step would change what the requests may hold.
        if self.restoring.is_none() {
            let _ = self.go(io, ndiv(self.boot[0]), &mut delay_us);
        }
        self.restore_all(io, &mut delay_us)
    }

    /// Writes the VBIOS's words in one move. Once the core clock is back, `now` and `target` say so, also
    /// when another request then fails.
    fn restore_all<I: RegisterIo>(
        &mut self,
        io: &mut I,
        delay_us: &mut impl FnMut(&mut I, u32),
    ) -> Result<(), Error> {
        let ends = *self.restoring.get_or_insert([self.now, self.target]);
        // The others fall after the core clock, never before it.
        let ours = self.words(0, ends);
        restore(io, CLOCKS[0].request, self.boot[0], ours, delay_us)?;
        let boot = ndiv(self.boot[0]);
        (self.now, self.target) = (boot, boot);
        let mut result: Result<(), Error> = Ok(());
        for (index, clock) in CLOCKS.iter().enumerate().skip(1) {
            let ours = self.words(index, ends);
            result = result.and(restore(io, clock.request, self.boot[index], ours, delay_us));
        }
        result?;
        self.restoring = None;
        Ok(())
    }

    /// Refuses a request that does not hold a word of this driver: one of the two ends of the move
    /// before, or the VBIOS's after a restore that broke off. Writes nothing.
    fn check<I: RegisterIo>(&self, io: &mut I) -> Result<(), Error> {
        let ends = self.restoring.unwrap_or([self.now, self.target]);
        for (index, clock) in CLOCKS.iter().enumerate() {
            let found = io.read32(clock.request)?;
            let back = self.restoring.is_some() && found == self.boot[index];
            if !back && !self.words(index, ends).contains(&found) {
                return Err(Error::Request(clock.request, found));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::{collections::BTreeMap, vec, vec::Vec};

    /// The words of a Tesla P100 PCIe 16 GB after its VBIOS [O].
    const FOUND: [(u32, u32); 4] = [
        (CLOCKS[0].request, VBIOS[0]),
        (CLOCKS[1].request, VBIOS[1]),
        (CLOCKS[2].request, VBIOS[2]),
        (CLOCKS[3].request, VBIOS[3]),
    ];

    struct Card {
        words: BTreeMap<u32, u32>,
        writes: Vec<(u32, u32)>,
        /// This register drops its writes.
        stuck: Option<u32>,
        /// This register's next write fails and does not land.
        write_err: Option<u32>,
        /// The write of this multiplier to this register lands, and the next read of it fails.
        break_after_write: Option<(u32, u16)>,
        /// This register's next read fails.
        unread: Option<u32>,
    }

    impl Card {
        fn new() -> Self {
            let mut words: BTreeMap<u32, u32> = FOUND.into_iter().collect();
            words.insert(0, 0x1300_00a1);
            Self {
                words,
                writes: vec![],
                stuck: None,
                write_err: None,
                break_after_write: None,
                unread: None,
            }
        }

        fn multipliers(&self) -> [u16; 4] {
            CLOCKS.map(|clock| ndiv(self.words[&clock.request]))
        }
    }

    impl RegisterIo for Card {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            if self.unread == Some(offset) {
                self.unread = None;
                return Err(NvStatus(0x51));
            }
            Ok(self.words[&offset])
        }

        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            assert!(
                self.words.contains_key(&offset) && offset != 0,
                "{offset:#x} is not a clock"
            );
            self.writes.push((offset, value));
            if self.write_err == Some(offset) {
                self.write_err = None;
                return Err(NvStatus(0x52));
            }
            if self.stuck != Some(offset) {
                self.words.insert(offset, value);
            }
            if self.break_after_write == Some((offset, ndiv(value))) {
                self.break_after_write = None;
                self.unread = Some(offset);
            }
            Ok(())
        }
    }

    fn nap(_: &mut Card, _: u32) {}

    /// Not cool at the VBIOS's clock, cool at the wanted one, warm at the wanted one: nothing to move.
    #[test]
    fn a_foreign_request_is_refused_when_there_is_no_move_to_make() {
        for (raised, celsius) in [
            (false, None),
            (false, Some(75)),
            (true, Some(40)),
            (true, Some(75)),
        ] {
            for clock in &CLOCKS {
                let mut card = Card::new();
                let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
                if raised {
                    clocks.settle(&mut card, Some(40), nap).unwrap();
                }
                clocks.settle(&mut card, celsius, nap).unwrap();
                card.writes.clear();
                card.words.insert(clock.request, 0x0020_064c);
                assert_eq!(
                    clocks.settle(&mut card, celsius, nap),
                    Err(Error::Request(clock.request, 0x0020_064c))
                );
                assert!(card.writes.is_empty());
                // The VBIOS's word is not ours either while the clocks are raised.
                let index = CLOCKS
                    .iter()
                    .position(|c| c.request == clock.request)
                    .unwrap();
                card.words.insert(clock.request, VBIOS[index]);
                assert_eq!(
                    clocks.settle(&mut card, celsius, nap),
                    if raised {
                        Err(Error::Request(clock.request, VBIOS[index]))
                    } else {
                        Ok(())
                    }
                );
                assert!(card.writes.is_empty());
            }
        }
    }

    #[test]
    fn a_cool_card_gets_the_wanted_clock_and_the_others_follow() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        assert!(card.writes.is_empty());
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (80, [80, 77, 79, 72]));
        // Only the multiplier has changed.
        for (register, found) in FOUND {
            assert_eq!(card.words[&register] & !NDIV, found & !NDIV);
        }
    }

    #[test]
    fn no_move_is_longer_than_a_step_and_the_core_clock_is_last_up_and_first_down() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        let core = |writes: &[(u32, u32)]| {
            writes
                .iter()
                .filter(|w| w.0 == CLOCKS[0].request)
                .map(|w| ndiv(w.1))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            core(&card.writes),
            (9..=20).map(|n| n * 4).collect::<Vec<_>>()
        );
        assert!(card
            .writes
            .chunks(4)
            .all(|step| step[3].0 == CLOCKS[0].request));
        card.writes.clear();
        clocks.stop(&mut card, nap).unwrap();
        assert_eq!(
            core(&card.writes),
            (8..=19).rev().map(|n| n * 4).collect::<Vec<_>>()
        );
        assert!(card
            .writes
            .chunks(4)
            .all(|step| step[0].0 == CLOCKS[0].request));
        assert_eq!(
            FOUND.map(|(register, _)| card.words[&register]),
            FOUND.map(|found| found.1)
        );
    }

    #[test]
    fn a_clock_that_needs_more_voltage_is_not_set() {
        let mut card = Card::new();
        for wanted in [86, 105, u16::MAX] {
            let mut clocks = OpenLoop::find(&mut card, wanted).unwrap();
            clocks.settle(&mut card, Some(40), nap).unwrap();
            assert_eq!(clocks.ndiv(), wanted.min(MAX_NDIV_RAISED));
            clocks.stop(&mut card, nap).unwrap();
        }
        // Nor one below the VBIOS's.
        let mut clocks = OpenLoop::find(&mut card, 0).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!(clocks.ndiv(), 32);
    }

    #[test]
    fn a_hot_card_goes_back_until_it_is_cool() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        let mut at = |celsius| {
            clocks.settle(&mut card, celsius, nap).unwrap();
            clocks.ndiv()
        };
        assert_eq!(at(Some(75)), 32, "not cool yet");
        assert_eq!(at(Some(COOL_C)), 80);
        assert_eq!(at(Some(HOT_C - 1)), 80);
        assert_eq!(at(Some(HOT_C)), 32);
        assert_eq!(at(Some(HOT_C - 1)), 32);
        assert_eq!(at(Some(COOL_C)), 80);
        assert_eq!(at(None), 32, "no temperature");
    }

    #[test]
    fn a_cool_sample_does_not_send_a_hot_card_above_the_vbios_clocks_all_the_way_down() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        // The ramp down when hot breaks off with the core clock stuck: the card stays hot and raised.
        card.stuck = Some(CLOCKS[0].request);
        assert!(clocks.settle(&mut card, Some(HOT_C), nap).is_err());
        assert_eq!((clocks.ndiv(), card.multipliers()[0]), (80, 80));
        card.stuck = None;
        card.writes.clear();
        // Cool again: the card climbs from where it is, without a trip down to the VBIOS's clocks.
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (80, [80, 77, 79, 72]));
        let core = card
            .writes
            .iter()
            .filter(|write| write.0 == CLOCKS[0].request)
            .map(|write| ndiv(write.1))
            .collect::<Vec<_>>();
        assert!(core.iter().all(|&multiplier| multiplier >= 36), "{core:?}");
    }

    #[test]
    fn another_chip_or_a_clock_that_something_else_moves_is_left_alone() {
        for (register, word) in [
            (0, 0x1400_00a1),
            (0, 0x1320_00a1),
            (0, u32::MAX),
            (CLOCKS[0].request, 0x00f0_06a4), // the stock driver's word under load
            (CLOCKS[2].request, 0xbadf_1100),
            (CLOCKS[1].request, 0x0020_000c),
            (CLOCKS[3].request, 0x0020_0c2c), // NDIV 194: beyond any settle
        ] {
            let mut card = Card::new();
            card.words.insert(register, word);
            let error = if register == 0 {
                Error::Chip(word)
            } else {
                Error::Request(register, word)
            };
            assert_eq!(OpenLoop::find(&mut card, 80), Err(error));
            assert!(card.writes.is_empty());
        }
        // Words a previous settle left, in the VBIOS shape, are taken over:
        // the signed start keeps the NDIV it found.
        for (request, word) in [
            (CLOCKS[0].request, 0x0020_050c), // left at NDIV 80
            (CLOCKS[0].request, 0x0020_024c), // left after one step
            (CLOCKS[0].request, 0x00f0_0554), // the firmware's own shape, NDIV 85
            (CLOCKS[3].request, 0x0020_052c), // SYS left at 90% of NDIV 92
        ] {
            let mut card = Card::new();
            card.words.insert(request, word);
            assert!(OpenLoop::find(&mut card, 80).is_ok(), "{word:#010x}");
        }
    }

    #[test]
    fn an_external_write_of_the_next_step_is_refused_on_a_fresh_move() {
        // The core clock left at NDIV 36 right after find(): on the way up it is the last request of
        // the first step, and the three others hold their VBIOS words at both ends of it.
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        let stranger = clocks.word(0, 36);
        card.words.insert(CLOCKS[0].request, stranger);
        let error = Error::Request(CLOCKS[0].request, stranger);
        assert_eq!(clocks.settle(&mut card, Some(40), nap), Err(error));
        // The same on the way down from the wanted clock: the core clock falls first and was not
        // written, so the move did not start on top of the stranger.
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        let stranger = clocks.word(0, 76);
        card.words.insert(CLOCKS[0].request, stranger);
        card.writes.clear();
        let error = Error::Request(CLOCKS[0].request, stranger);
        assert_eq!(clocks.settle(&mut card, Some(HOT_C), nap), Err(error));
        assert!(card.writes.is_empty());
    }

    #[test]
    fn a_request_that_changed_or_did_not_change_ends_the_move() {
        // Somebody else wrote it.
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        card.words.insert(CLOCKS[1].request, 0x0020_064c);
        let error = Error::Request(CLOCKS[1].request, 0x0020_064c);
        assert_eq!(clocks.settle(&mut card, Some(40), nap), Err(error));
        assert!(card.multipliers()[0] == 32);
        assert_eq!(clocks.stop(&mut card, nap), Err(error));
        assert_eq!(card.multipliers(), [32, 100, 60, 65]);

        // The core clock does not take the write: the others go back.
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        card.stuck = Some(CLOCKS[0].request);
        let error = Error::Request(CLOCKS[0].request, FOUND[0].1);
        assert_eq!(clocks.settle(&mut card, Some(40), nap), Err(error));
        clocks.stop(&mut card, nap).unwrap();
        assert_eq!(card.multipliers(), [32, 60, 60, 65]);
    }

    #[test]
    fn a_failed_readback_of_the_core_clock_is_settled_from_the_word_it_holds() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        card.break_after_write = Some((CLOCKS[0].request, 36));
        let error = Error::Register(NvStatus(0x51));
        assert_eq!(clocks.settle(&mut card, Some(40), nap), Err(error));
        assert_eq!((clocks.ndiv(), card.multipliers()[0]), (36, 36));
        // Hot again: down to the VBIOS's clocks from where the core is.
        clocks.settle(&mut card, Some(HOT_C), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (32, [32, 60, 60, 65]));
        // Cool again: up to the wanted clock.
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (80, [80, 77, 79, 72]));
    }

    /// The readback of clock `index` fails at `multiplier` on the way up or, from the top, on the way
    /// down.
    fn broken_off(index: usize, multiplier: u16, down: bool) -> (Card, OpenLoop) {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        if down {
            clocks.settle(&mut card, Some(40), nap).unwrap();
        }
        card.break_after_write = Some((CLOCKS[index].request, multiplier));
        let celsius = if down { HOT_C } else { 40 };
        let error = Err(Error::Register(NvStatus(0x51)));
        assert_eq!(clocks.settle(&mut card, Some(celsius), nap), error);
        (card, clocks)
    }

    #[test]
    fn a_hot_card_goes_back_after_a_readback_failed() {
        let moves = [
            (0, 36, false),
            (0, 80, false),
            (1, 77, false),
            (0, 76, true),
            (3, 68, true),
        ];
        for (index, multiplier, down) in moves {
            for celsius in [Some(HOT_C), None] {
                let (mut card, mut clocks) = broken_off(index, multiplier, down);
                clocks.settle(&mut card, celsius, nap).unwrap();
                assert_eq!((clocks.ndiv(), card.multipliers()), (32, [32, 60, 60, 65]));
            }
            // Neither hot nor cool: not above either end of the move.
            let (mut card, mut clocks) = broken_off(index, multiplier, down);
            let before = card.multipliers()[0];
            clocks.settle(&mut card, Some(HOT_C - 1), nap).unwrap();
            assert!(card.multipliers()[0] <= before);
            assert_eq!(clocks.ndiv(), card.multipliers()[0]);
            clocks.settle(&mut card, Some(40), nap).unwrap();
            assert_eq!(card.multipliers(), [80, 77, 79, 72]);
        }
    }

    #[test]
    fn the_core_clock_falls_first_when_a_move_that_broke_off_is_finished() {
        let (mut card, mut clocks) = broken_off(0, 80, false);
        card.writes.clear();
        clocks.settle(&mut card, None, nap).unwrap();
        assert!(card
            .writes
            .chunks(4)
            .all(|step| step[0].0 == CLOCKS[0].request));
    }

    #[test]
    fn finishing_a_move_does_not_overwrite_a_request_of_something_else() {
        let (mut card, mut clocks) = broken_off(0, 80, false);
        card.words.insert(CLOCKS[0].request, 0x0020_04dc); // between the ends of the move
        card.writes.clear();
        let error = Err(Error::Request(CLOCKS[0].request, 0x0020_04dc));
        assert_eq!(clocks.settle(&mut card, None, nap), error);
        assert_eq!(clocks.settle(&mut card, Some(HOT_C), nap), error);
        assert!(card.writes.is_empty());
    }

    #[test]
    fn a_write_that_did_not_land_is_made_again() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        // The core clock drops one decrease.
        card.stuck = Some(CLOCKS[0].request);
        let error = Error::Request(CLOCKS[0].request, 0x0020_050c);
        assert_eq!(clocks.settle(&mut card, Some(HOT_C), nap), Err(error));
        assert_eq!((clocks.ndiv(), card.multipliers()[0]), (80, 80));
        card.stuck = None;
        clocks.settle(&mut card, Some(HOT_C), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (32, [32, 60, 60, 65]));
        // And one increase.
        card.stuck = Some(CLOCKS[2].request);
        assert!(clocks.settle(&mut card, Some(40), nap).is_err());
        card.stuck = None;
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!(card.multipliers(), [80, 77, 79, 72]);
    }

    #[test]
    fn a_write_error_ends_the_move_after_the_settle_delay() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        card.write_err = Some(CLOCKS[3].request);
        // How many writes came before each delay.
        let mut naps = vec![];
        let mut count = |card: &mut Card, us| {
            assert_eq!(us, SETTLE_US);
            naps.push(card.writes.len());
        };
        assert!(matches!(
            clocks.settle(&mut card, Some(40), &mut count),
            Err(Error::Register(NvStatus(0x52)))
        ));
        // The delay follows the failed write, as it follows every write. The write was the first of
        // the step and did not land, so the card still holds the VBIOS's words.
        assert_eq!(naps, vec![1]);
        assert_eq!((clocks.ndiv(), card.multipliers()), (36, [32, 60, 60, 65]));
        // The move is broken off between its two ends and is finished from there.
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (80, [80, 77, 79, 72]));
    }

    #[test]
    fn the_clocks_settle_after_a_move_that_broke_off_too() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        card.break_after_write = Some((CLOCKS[0].request, 40));
        // How many writes came before each delay.
        let mut naps = vec![];
        let mut count = |card: &mut Card, us| {
            assert_eq!(us, SETTLE_US);
            naps.push(card.writes.len());
        };
        assert!(clocks.settle(&mut card, Some(40), &mut count).is_err());
        clocks.settle(&mut card, Some(HOT_C), &mut count).unwrap();
        // Two moves up, the second of them broken off, and two down.
        assert_eq!(naps, [4, 8, 12, 16]);
    }

    #[test]
    fn a_clock_that_cannot_be_put_back_is_an_error() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        card.stuck = Some(CLOCKS[0].request);
        let error = Error::Request(CLOCKS[0].request, card.words[&CLOCKS[0].request]);
        assert_eq!(clocks.stop(&mut card, nap), Err(error));
        // The others did not fall before the core clock.
        assert_eq!(card.multipliers(), [80, 77, 79, 72]);
        // Once the core clock takes writes again, a hot card goes back to the VBIOS's clocks.
        card.stuck = None;
        clocks.settle(&mut card, Some(HOT_C), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (32, [32, 60, 60, 65]));
    }

    #[test]
    fn the_recorded_core_clock_is_the_vbios_one_after_another_request_fails_to_restore() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        card.stuck = Some(CLOCKS[2].request);
        let error = Error::Request(CLOCKS[2].request, card.words[&CLOCKS[2].request]);
        assert_eq!(clocks.stop(&mut card, nap), Err(error));
        assert_eq!(clocks.ndiv(), 32);
        // The next settle finishes the restore first, and that request still does not move.
        assert!(clocks.settle(&mut card, Some(40), nap).is_err());
        card.stuck = None;
        clocks.stop(&mut card, nap).unwrap();
        assert_eq!(card.multipliers(), [32, 60, 60, 65]);
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!(card.multipliers(), [80, 77, 79, 72]);
    }

    #[test]
    fn a_restore_is_settled_before_the_next_write_after_a_step_broke_off() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        card.break_after_write = Some((CLOCKS[0].request, 36));
        // How many writes came before each delay.
        let mut naps = vec![];
        let mut count = |card: &mut Card, us| {
            assert_eq!(us, SETTLE_US);
            naps.push(card.writes.len());
        };
        assert!(clocks.settle(&mut card, Some(40), &mut count).is_err());
        // The next step fails on its first read, and then the core clock is put back.
        card.unread = Some(CLOCKS[0].request);
        clocks.stop(&mut card, &mut count).unwrap();
        assert_eq!(naps.last(), Some(&card.writes.len()));
        assert_eq!(card.multipliers(), [32, 60, 60, 65]);
    }

    #[test]
    fn a_failed_read_does_not_leave_the_other_requests_moved() {
        let (mut card, mut clocks) = restore_broken_off();
        card.unread = Some(CLOCKS[1].request);
        let error = Error::Register(NvStatus(0x51));
        assert_eq!(clocks.stop(&mut card, nap), Err(error));
        assert_eq!(card.multipliers(), [32, 77, 60, 65]);
        clocks.stop(&mut card, nap).unwrap();
        assert_eq!(card.multipliers(), [32, 60, 60, 65]);
    }

    #[test]
    fn a_stop_does_not_overwrite_a_request_of_something_else() {
        let boot = [32, 60, 60, 65];
        for (index, clock) in CLOCKS.iter().enumerate() {
            let mut card = Card::new();
            let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
            clocks.settle(&mut card, Some(40), nap).unwrap();
            let raised = card.multipliers();
            let strange = 0x0020_064c;
            card.words.insert(clock.request, strange);
            card.writes.clear();
            // The second time there is nothing left to do but the same refusal.
            for _ in 0..2 {
                let error = Error::Request(clock.request, strange);
                assert_eq!(clocks.stop(&mut card, nap), Err(error));
                // Over a core clock of somebody else the others do not fall.
                let mut left = if index == 0 { raised } else { boot };
                left[index] = ndiv(strange);
                assert_eq!(card.multipliers(), left);
            }
            assert!(card.writes.iter().all(|write| write.0 != clock.request));
            assert_eq!(card.writes.is_empty(), index == 0);
        }
    }

    #[test]
    fn a_hot_card_goes_all_the_way_back_when_it_is_less_hot_after_an_error() {
        for celsius in [Some(HOT_C), None] {
            for (index, multiplier) in [(0, 76), (3, 68), (0, 40), (1, 60)] {
                let mut card = Card::new();
                let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
                clocks.settle(&mut card, Some(40), nap).unwrap();
                card.break_after_write = Some((CLOCKS[index].request, multiplier));
                assert!(clocks.settle(&mut card, celsius, nap).is_err());
                for between in [75, HOT_C - 1, COOL_C + 1] {
                    clocks.settle(&mut card, Some(between), nap).unwrap();
                    assert_eq!((clocks.ndiv(), card.multipliers()), (32, [32, 60, 60, 65]));
                }
                clocks.settle(&mut card, Some(COOL_C), nap).unwrap();
                assert_eq!((clocks.ndiv(), card.multipliers()), (80, [80, 77, 79, 72]));
                // The heat is over: between the two temperatures the clock stays.
                clocks.settle(&mut card, Some(75), nap).unwrap();
                assert_eq!(clocks.ndiv(), 80);
            }
        }
    }

    #[test]
    fn a_hot_reading_counts_when_its_move_cannot_start() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        card.unread = Some(CLOCKS[0].request);
        assert!(clocks.settle(&mut card, Some(HOT_C), nap).is_err());
        assert_eq!(card.multipliers()[0], 80);
        clocks.settle(&mut card, Some(75), nap).unwrap();
        assert_eq!(card.multipliers(), [32, 60, 60, 65]);
    }

    /// A card at 80 whose [`OpenLoop::stop`] has put back the core clock and then broken off.
    fn restore_broken_off() -> (Card, OpenLoop) {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        // No step is made, and the core clock's new word does not read back.
        card.unread = Some(CLOCKS[0].request);
        card.break_after_write = Some((CLOCKS[0].request, 32));
        let error = Error::Register(NvStatus(0x51));
        assert_eq!(clocks.stop(&mut card, nap), Err(error));
        assert_eq!(card.multipliers(), [32, 77, 79, 72]);
        (card, clocks)
    }

    #[test]
    fn the_clocks_settle_after_a_restore_that_broke_off() {
        let boot = [32, 60, 60, 65];
        // 75 is between the two temperatures: the restored clocks do not rise again there.
        for (celsius, multipliers) in [(HOT_C, boot), (75, boot), (40, [80, 77, 79, 72])] {
            let (mut card, mut clocks) = restore_broken_off();
            card.writes.clear();
            clocks.settle(&mut card, Some(celsius), nap).unwrap();
            assert_eq!(card.multipliers(), multipliers);
            // The restore is finished first: the core clock does not rise over the others.
            let back = [1, 2, 3].map(|index| (CLOCKS[index].request, VBIOS[index]));
            assert_eq!(card.writes[..3], back);
        }
    }

    #[test]
    fn one_clock_that_did_not_go_back_does_not_stop_the_next_settle() {
        let mut card = Card::new();
        let mut clocks = OpenLoop::find(&mut card, 80).unwrap();
        clocks.settle(&mut card, Some(40), nap).unwrap();
        card.stuck = Some(CLOCKS[1].request);
        assert!(clocks.stop(&mut card, nap).is_err());
        assert_eq!(card.multipliers(), [32, 77, 60, 65]);
        card.stuck = None;
        clocks.settle(&mut card, Some(40), nap).unwrap();
        assert_eq!((clocks.ndiv(), card.multipliers()), (80, [80, 77, 79, 72]));
    }

    #[test]
    fn a_word_of_somebody_else_is_left_alone_after_a_restore_that_broke_off() {
        let (mut card, mut clocks) = restore_broken_off();
        let strange = VBIOS[2] ^ 1 << 4;
        card.words.insert(CLOCKS[2].request, strange);
        card.writes.clear();
        let error = Error::Request(CLOCKS[2].request, strange);
        assert_eq!(clocks.settle(&mut card, Some(40), nap), Err(error));
        assert!(card.writes.is_empty());
    }
}

//! The legacy (ARMC) interrupt controller: the BCM283x-style controller
//! that sits next to the GIC-400 (BCM2711 datasheet 6.4 and 6.5.3).
//!
//! It masks and routes the 64 VideoCore and 16 ARMC peripheral interrupts
//! to eight outputs, IRQ and FIQ of each core, each with its own enable and
//! pending registers (`IRQn_SET_EN_0..2` etc. at ARMC + 0x200 + 0x40 n,
//! FIQ at + 0x300 + 0x40 n). The layout differs from the BCM2835 one in
//! Linux' `irq-bcm2835.c`; this follows the BCM2711 datasheet.
//!
//! Two ways to use it:
//!
//! - **Through the GIC** (the default, nothing to configure): the eight
//!   outputs also appear in the GIC as PPI 31 (`LegacyIrq`, IRQn of core n)
//!   and PPI 28 (`LegacyFiq`). Enable PPI 31 in the GIC, register a handler
//!   that calls [`LegacyIrq::dispatch_with`], and enable the sources here.
//!   Useful to fan one GIC interrupt out to several peripheral sources with
//!   a single pending read.
//! - **Instead of the GIC**: with `enable_gic=0` in config.txt the firmware
//!   routes the legacy outputs straight to the cores' IRQ/FIQ lines. Then
//!   `interrupt::dispatch` (the default IRQ handler) must not be used;
//!   define `IrqHandler` yourself and call [`LegacyIrq::dispatch_with`].
//!
//! The ARM-local sources (core timers, mailboxes, PMU, local timer) are not
//! part of this block; see `arm_local` (`IRQ_SOURCEn`).

use crate::pac::{ARMC, Mmio, Peripheral};

const IRQ_BASE: usize = 0x200;
const FIQ_BASE: usize = 0x300;
const PER_CORE: usize = 0x40;
const PENDING: usize = 0x00;
const SET_EN: usize = 0x10;
const CLR_EN: usize = 0x20;
const IRQ_STATUS0: usize = 0x230;
const SWIRQ_SET: usize = 0x3F0;
const SWIRQ_CLEAR: usize = 0x3F4;

/// Valid source bits of bank 2 (ARMC interrupts 0-15).
const BANK2_SOURCES: u32 = 0xFFFF;

/// ARMC peripheral interrupts (bank 2 bits 0-15, GIC SPI 64-79).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ArmcIrq {
    /// ARM timer (`arm_timer`).
    Timer = 0,
    /// VideoCore mailbox 0.
    Mailbox = 1,
    /// Doorbell 0.
    Doorbell0 = 2,
    /// Doorbell 1.
    Doorbell1 = 3,
    /// VPU core 0 (or 0 and 1) halted.
    Vpu0Halted = 4,
    /// VPU core 1 halted.
    Vpu1Halted = 5,
    /// ARM address range error.
    AddressError = 6,
    /// ARM AXI error.
    AxiError = 7,
    /// Software interrupt 0 (8-15 are 0-7, see [`LegacyIrq::set_software`]).
    Software0 = 8,
    /// Software interrupt 1.
    Software1 = 9,
    /// Software interrupt 2.
    Software2 = 10,
    /// Software interrupt 3.
    Software3 = 11,
    /// Software interrupt 4.
    Software4 = 12,
    /// Software interrupt 5.
    Software5 = 13,
    /// Software interrupt 6.
    Software6 = 14,
    /// Software interrupt 7.
    Software7 = 15,
}

/// An interrupt source of the legacy controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Source {
    /// VideoCore peripheral interrupt 0-63 (table 102; GIC SPI 96 + n).
    VideoCore(u8),
    /// ARMC peripheral interrupt 0-15 (GIC SPI 64 + n).
    Armc(u8),
}

impl Source {
    /// Bit index 0-79 across the three banks.
    pub const fn index(self) -> u8 {
        match self {
            Source::VideoCore(n) => n & 63,
            Source::Armc(n) => 64 + (n & 15),
        }
    }

    /// The source for bit `index` (0-79).
    pub const fn from_index(index: u8) -> Option<Self> {
        match index {
            0..=63 => Some(Source::VideoCore(index)),
            64..=79 => Some(Source::Armc(index - 64)),
            _ => None,
        }
    }

    /// The source behind a GIC interrupt id, if it is one of the VC or ARMC
    /// peripheral interrupts (SPI 64-79, 96-159).
    pub fn from_gic(irq: impl Into<crate::interrupt::IrqId>) -> Option<Self> {
        match irq.into().0 {
            id @ 64..=79 => Some(Source::Armc((id - 64) as u8)),
            id @ 96..=159 => Some(Source::VideoCore((id - 96) as u8)),
            _ => None,
        }
    }

    /// GIC interrupt id of the same source.
    pub const fn gic_id(self) -> u16 {
        match self {
            Source::VideoCore(n) => 96 + (n & 63) as u16,
            Source::Armc(n) => 64 + (n & 15) as u16,
        }
    }

    const fn bank_bit(self) -> (usize, u32) {
        let i = self.index() as usize;
        (i / 32, 1 << (i % 32))
    }
}

impl From<ArmcIrq> for Source {
    fn from(irq: ArmcIrq) -> Self {
        Source::Armc(irq as u8)
    }
}

/// One of the eight outputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Output {
    /// IRQ of core 0-3.
    Irq(u8),
    /// FIQ of core 0-3.
    Fiq(u8),
}

impl Output {
    /// The IRQ output of the calling core.
    pub fn this_core_irq() -> Self {
        Output::Irq(crate::arch::core_id() as u8)
    }

    const fn base(self) -> usize {
        match self {
            Output::Irq(c) => IRQ_BASE + PER_CORE * (c as usize & 3),
            Output::Fiq(c) => FIQ_BASE + PER_CORE * (c as usize & 3),
        }
    }
}

/// Pending (enabled and raised) sources of one output.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pending(pub [u32; 3]);

impl Pending {
    /// Whether nothing is pending.
    pub fn is_empty(&self) -> bool {
        self.0[0] == 0 && self.0[1] == 0 && self.0[2] & BANK2_SOURCES == 0
    }

    /// Whether `source` is pending.
    pub fn contains(&self, source: Source) -> bool {
        let (bank, bit) = source.bank_bit();
        self.0[bank] & bit != 0
    }

    /// The pending sources, VideoCore 0-63 first, then ARMC 0-15.
    pub fn iter(&self) -> impl Iterator<Item = Source> + '_ {
        (0u8..80).filter_map(move |i| {
            let bank = i as usize / 32;
            let mask = if bank == 2 { BANK2_SOURCES } else { u32::MAX };
            (self.0[bank] & mask & (1 << (i % 32)) != 0)
                .then(|| Source::from_index(i))
                .flatten()
        })
    }
}

/// Handle on the legacy interrupt controller (ARMC + 0x200..0x3F8).
#[derive(Debug)]
pub struct LegacyIrq {
    regs: Mmio,
}

impl LegacyIrq {
    /// Creates the handle. Borrows the ARMC token only to prove access;
    /// the registers used here do not overlap the ARM timer's
    /// (`arm_timer`, ARMC + 0x400).
    pub fn new(_armc: &ARMC) -> Self {
        Self { regs: ARMC::regs() }
    }

    /// Creates the handle without the ARMC token (e.g. when `ArmTimer`
    /// owns it).
    ///
    /// # Safety
    /// Only one handle should change the enables, or callers must serialise
    /// (the SET/CLR registers themselves are atomic per write).
    pub const unsafe fn steal() -> Self {
        Self {
            regs: Mmio::new(ARMC::BASE),
        }
    }

    /// Enables `source` on `output`.
    pub fn enable(&mut self, source: impl Into<Source>, output: Output) {
        let (bank, bit) = source.into().bank_bit();
        self.regs.write(output.base() + SET_EN + 4 * bank, bit);
    }

    /// Disables `source` on `output`.
    pub fn disable(&mut self, source: impl Into<Source>, output: Output) {
        let (bank, bit) = source.into().bank_bit();
        self.regs.write(output.base() + CLR_EN + 4 * bank, bit);
    }

    /// Whether `source` is enabled on `output` (SET_EN reads back the
    /// enable bits).
    pub fn is_enabled(&self, source: impl Into<Source>, output: Output) -> bool {
        let (bank, bit) = source.into().bank_bit();
        self.regs.read(output.base() + SET_EN + 4 * bank) & bit != 0
    }

    /// Disables every source on every output.
    pub fn disable_all(&mut self) {
        for core in 0..4 {
            for out in [Output::Irq(core), Output::Fiq(core)] {
                for bank in 0..3 {
                    self.regs.write(out.base() + CLR_EN + 4 * bank, u32::MAX);
                }
            }
        }
    }

    /// Enabled sources that are raised, for `output`.
    pub fn pending(&self, output: Output) -> Pending {
        let b = output.base() + PENDING;
        Pending([
            self.regs.read(b),
            self.regs.read(b + 4),
            self.regs.read(b + 8),
        ])
    }

    /// All raised sources, enabled or not (IRQ_STATUS0..2).
    pub fn raw_status(&self) -> Pending {
        Pending([
            self.regs.read(IRQ_STATUS0),
            self.regs.read(IRQ_STATUS0 + 4),
            self.regs.read(IRQ_STATUS0 + 8),
        ])
    }

    /// Calls `handler` for each pending source of `output`. The handler
    /// must clear the source in its peripheral; this controller has no
    /// acknowledge. Returns how many sources were handled.
    pub fn dispatch_with(&self, output: Output, mut handler: impl FnMut(Source)) -> usize {
        let pending = self.pending(output);
        let mut n = 0;
        for s in pending.iter() {
            handler(s);
            n += 1;
        }
        n
    }

    /// Raises (`true`) or clears software interrupt `n` (0-7), which is
    /// [`ArmcIrq::Software0`] + `n`.
    pub fn set_software(&mut self, n: u8, raised: bool) {
        let bit = 1 << (n & 7);
        self.regs
            .write(if raised { SWIRQ_SET } else { SWIRQ_CLEAR }, bit);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn indices() {
        assert_eq!(Source::VideoCore(1).bank_bit(), (0, 2));
        assert_eq!(Source::VideoCore(57).bank_bit(), (1, 1 << 25));
        assert_eq!(Source::Armc(0).bank_bit(), (2, 1));
        assert_eq!(Source::from_index(70), Some(Source::Armc(6)));
        assert_eq!(Source::from_index(80), None);
        assert_eq!(Source::VideoCore(1).gic_id(), 97);
        assert_eq!(Source::from(ArmcIrq::Timer).gic_id(), 64);
    }

    #[test]
    fn offsets() {
        assert_eq!(Output::Irq(0).base(), 0x200);
        assert_eq!(Output::Irq(3).base() + CLR_EN + 8, 0x2E8);
        assert_eq!(Output::Fiq(1).base() + SET_EN, 0x350);
    }

    #[test]
    fn pending_iteration() {
        // Summary bits 24/25 and the IRQ bit 31 of bank 2 are ignored.
        let p = Pending([1 << 1, 1 << 25, (1 << 0) | (1 << 24) | (1 << 31)]);
        let v: std::vec::Vec<_> = p.iter().collect();
        assert_eq!(
            v,
            [Source::VideoCore(1), Source::VideoCore(57), Source::Armc(0)]
        );
        assert!(Pending([0, 0, 1 << 24]).is_empty());
    }
}

//! Cortex-A72 performance monitors (PMUv3): the 64-bit cycle counter and
//! six event counters of the calling core, through the system registers
//! (`PMCR_EL0`, `PMCNTENSET_EL0`, `PMCCNTR_EL0`, `PMSELR_EL0`,
//! `PMXEVTYPER_EL0`, `PMXEVCNTR_EL0`, ...; ARM ARM D13 and the Cortex-A72
//! TRM chapter 11).
//!
//! ```no_run
//! # use bcm2711_hal::pmu::{Event, Pmu};
//! let mut pmu = Pmu::new();
//! let (sum, m) = pmu.measure(&[Event::InstructionsRetired, Event::L1dCacheRefill], || {
//!     (0..1000u64).sum::<u64>()
//! }).unwrap();
//! // m.cycles, m.counts[0] (instructions), m.counts[1] (L1D refills)
//! # let _ = (sum, m);
//! ```
//!
//! The counters are per core; a [`Pmu`] only sees the core it runs on.
//! Overflow interrupts are the per-core SPIs 48-51
//! (`interrupt::Interrupt::Pmu0..Pmu3`), routed by the ARM-local block.
//!
//! EL1 access: `MDCR_EL2`'s trap bits (TPM, TPMCR) and HPMN field are
//! architecturally UNKNOWN after reset, so the runtime (`rt`, `boot.s`)
//! sets `MDCR_EL2 = 6` (no traps, HPMN = 6) before dropping from EL2 to
//! EL1. Without `rt`, the boot code must do the same.

/// Number of event counters of the Cortex-A72.
pub const MAX_COUNTERS: usize = 6;

/// Common ARMv8 PMU events (the architectural event numbers).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Event {
    /// 0x00: software increment (`PMSWINC_EL0`).
    SoftwareIncrement,
    /// 0x01: L1 instruction cache refill.
    L1iCacheRefill,
    /// 0x02: L1 instruction TLB refill.
    L1iTlbRefill,
    /// 0x03: L1 data cache refill.
    L1dCacheRefill,
    /// 0x04: L1 data cache access.
    L1dCacheAccess,
    /// 0x05: L1 data TLB refill.
    L1dTlbRefill,
    /// 0x08: instructions architecturally executed.
    InstructionsRetired,
    /// 0x09: exceptions taken.
    ExceptionsTaken,
    /// 0x0A: exception returns.
    ExceptionReturns,
    /// 0x10: branches mispredicted or not predicted.
    BranchMispredicted,
    /// 0x11: CPU cycles.
    Cycles,
    /// 0x12: predictable branches speculatively executed.
    BranchPredicted,
    /// 0x13: data memory accesses.
    MemoryAccess,
    /// 0x14: L1 instruction cache accesses.
    L1iCacheAccess,
    /// 0x15: L1 data cache write-backs.
    L1dCacheWriteBack,
    /// 0x16: L2 data cache accesses.
    L2dCacheAccess,
    /// 0x17: L2 data cache refills.
    L2dCacheRefill,
    /// 0x18: L2 data cache write-backs.
    L2dCacheWriteBack,
    /// 0x19: bus accesses.
    BusAccess,
    /// 0x1D: bus cycles.
    BusCycles,
    /// Any other event number (see the Cortex-A72 TRM, table 11-24).
    Raw(u16),
}

impl Event {
    /// The event number for `PMEVTYPERn_EL0.evtCount`.
    pub const fn number(self) -> u16 {
        match self {
            Event::SoftwareIncrement => 0x00,
            Event::L1iCacheRefill => 0x01,
            Event::L1iTlbRefill => 0x02,
            Event::L1dCacheRefill => 0x03,
            Event::L1dCacheAccess => 0x04,
            Event::L1dTlbRefill => 0x05,
            Event::InstructionsRetired => 0x08,
            Event::ExceptionsTaken => 0x09,
            Event::ExceptionReturns => 0x0A,
            Event::BranchMispredicted => 0x10,
            Event::Cycles => 0x11,
            Event::BranchPredicted => 0x12,
            Event::MemoryAccess => 0x13,
            Event::L1iCacheAccess => 0x14,
            Event::L1dCacheWriteBack => 0x15,
            Event::L2dCacheAccess => 0x16,
            Event::L2dCacheRefill => 0x17,
            Event::L2dCacheWriteBack => 0x18,
            Event::BusAccess => 0x19,
            Event::BusCycles => 0x1D,
            Event::Raw(n) => n & 0x3FF,
        }
    }
}

/// Errors of the PMU API.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The counter index is not below [`Pmu::num_counters`].
    NoSuchCounter,
    /// More events than counters.
    TooManyEvents,
}

/// Result of [`Pmu::measure`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Measurement {
    /// CPU cycles spent.
    pub cycles: u64,
    /// Event counts, in the order of the events passed (rest zero). Each
    /// event counter is 32 bits wide; longer runs wrap.
    pub counts: [u32; MAX_COUNTERS],
}

const PMCR_E: u64 = 1 << 0;
const PMCR_P: u64 = 1 << 1;
const PMCR_C: u64 = 1 << 2;
const PMCR_LC: u64 = 1 << 6;
const CYCLE_BIT: u64 = 1 << 31;

/// Raw register access (aarch64 only; host stubs return zero).
#[allow(dead_code)]
mod regs {
    #[cfg(target_arch = "aarch64")]
    macro_rules! sysreg {
        ($read:ident, $write:ident, $name:literal) => {
            #[inline(always)]
            pub fn $read() -> u64 {
                let v: u64;
                unsafe {
                    core::arch::asm!(concat!("mrs {}, ", $name), out(reg) v, options(nomem, nostack))
                };
                v
            }
            #[inline(always)]
            pub fn $write(v: u64) {
                unsafe {
                    core::arch::asm!(concat!("msr ", $name, ", {}"), "isb", in(reg) v, options(nostack))
                };
            }
        };
    }

    #[cfg(not(target_arch = "aarch64"))]
    macro_rules! sysreg {
        ($read:ident, $write:ident, $name:literal) => {
            pub fn $read() -> u64 {
                0
            }
            pub fn $write(_v: u64) {}
        };
    }

    sysreg!(pmcr, set_pmcr, "pmcr_el0");
    sysreg!(pmcntenset, set_pmcntenset, "pmcntenset_el0");
    sysreg!(pmcntenclr, set_pmcntenclr, "pmcntenclr_el0");
    sysreg!(pmccntr, set_pmccntr, "pmccntr_el0");
    sysreg!(pmccfiltr, set_pmccfiltr, "pmccfiltr_el0");
    sysreg!(pmselr, set_pmselr, "pmselr_el0");
    sysreg!(pmxevtyper, set_pmxevtyper, "pmxevtyper_el0");
    sysreg!(pmxevcntr, set_pmxevcntr, "pmxevcntr_el0");
    sysreg!(pmovsclr, set_pmovsclr, "pmovsclr_el0");
    sysreg!(pmintenset, set_pmintenset, "pmintenset_el1");
    sysreg!(pmintenclr, set_pmintenclr, "pmintenclr_el1");
    sysreg!(pmswinc, set_pmswinc, "pmswinc_el0");
}

/// The performance monitors of the calling core.
#[derive(Debug)]
pub struct Pmu {
    counters: u8,
}

impl Pmu {
    /// Enables the PMU of the calling core (64-bit cycle counter, counting
    /// at all exception levels), resets all counters and starts the cycle
    /// counter.
    pub fn new() -> Self {
        let counters = ((regs::pmcr() >> 11) & 0x1F) as u8;
        regs::set_pmcntenclr(u32::MAX as u64);
        regs::set_pmovsclr(u32::MAX as u64);
        regs::set_pmccfiltr(0);
        regs::set_pmcr(PMCR_E | PMCR_P | PMCR_C | PMCR_LC);
        regs::set_pmcntenset(CYCLE_BIT);
        Self {
            counters: counters.min(MAX_COUNTERS as u8),
        }
    }

    /// Number of event counters (PMCR_EL0.N; 6 on the Cortex-A72, fewer if
    /// EL2 reserved some through MDCR_EL2.HPMN).
    pub fn num_counters(&self) -> u8 {
        self.counters
    }

    /// The cycle counter.
    pub fn cycles(&self) -> u64 {
        regs::pmccntr()
    }

    /// Resets the cycle counter to zero.
    pub fn reset_cycles(&mut self) {
        regs::set_pmccntr(0);
    }

    /// Starts or stops the cycle counter.
    pub fn set_cycles_enabled(&mut self, on: bool) {
        if on {
            regs::set_pmcntenset(CYCLE_BIT);
        } else {
            regs::set_pmcntenclr(CYCLE_BIT);
        }
    }

    fn check(&self, n: u8) -> Result<(), Error> {
        if n < self.counters {
            Ok(())
        } else {
            Err(Error::NoSuchCounter)
        }
    }

    /// Makes counter `n` count `event`, resets it to zero and starts it.
    pub fn configure(&mut self, n: u8, event: Event) -> Result<(), Error> {
        self.check(n)?;
        regs::set_pmcntenclr(1 << n);
        regs::set_pmselr(n as u64);
        // Filter bits 31:27 zero: count at EL0 and EL1 (and EL2 events
        // are not counted, NSH = 0).
        regs::set_pmxevtyper(event.number() as u64);
        regs::set_pmxevcntr(0);
        regs::set_pmovsclr(1 << n);
        regs::set_pmcntenset(1 << n);
        Ok(())
    }

    /// Value of counter `n`.
    pub fn read(&self, n: u8) -> Result<u32, Error> {
        self.check(n)?;
        regs::set_pmselr(n as u64);
        Ok(regs::pmxevcntr() as u32)
    }

    /// Sets counter `n` to `value`.
    pub fn write(&mut self, n: u8, value: u32) -> Result<(), Error> {
        self.check(n)?;
        regs::set_pmselr(n as u64);
        regs::set_pmxevcntr(value as u64);
        Ok(())
    }

    /// Stops counter `n`.
    pub fn stop(&mut self, n: u8) -> Result<(), Error> {
        self.check(n)?;
        regs::set_pmcntenclr(1 << n);
        Ok(())
    }

    /// Overflow flags: bit n for counter n, bit 31 for the cycle counter.
    pub fn overflows(&self) -> u32 {
        regs::pmovsclr() as u32
    }

    /// Clears the overflow flags in `mask` (and so the interrupt).
    pub fn clear_overflows(&mut self, mask: u32) {
        regs::set_pmovsclr(mask as u64);
    }

    /// Enables or disables the overflow interrupt for the counters in
    /// `mask` (bit 31 = cycle counter).
    pub fn set_overflow_interrupts(&mut self, mask: u32, on: bool) {
        if on {
            regs::set_pmintenset(mask as u64);
        } else {
            regs::set_pmintenclr(mask as u64);
        }
    }

    /// Increments the counters in `mask` that count
    /// [`Event::SoftwareIncrement`].
    pub fn software_increment(&mut self, mask: u32) {
        regs::set_pmswinc(mask as u64);
    }

    /// Runs `f` and counts cycles and up to six `events` while it runs.
    /// Reconfigures counters 0..events.len().
    pub fn measure<R>(
        &mut self,
        events: &[Event],
        f: impl FnOnce() -> R,
    ) -> Result<(R, Measurement), Error> {
        if events.len() > self.counters as usize {
            return Err(Error::TooManyEvents);
        }
        for (n, e) in events.iter().enumerate() {
            self.configure(n as u8, *e)?;
        }
        crate::arch::isb();
        let c0 = self.cycles();
        let r = f();
        let c1 = self.cycles();
        crate::arch::isb();
        let mut m = Measurement {
            cycles: c1.wrapping_sub(c0),
            ..Default::default()
        };
        for (n, count) in m.counts.iter_mut().take(events.len()).enumerate() {
            *count = self.read(n as u8)?;
        }
        Ok((r, m))
    }
}

impl Default for Pmu {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn event_numbers() {
        assert_eq!(Event::InstructionsRetired.number(), 0x08);
        assert_eq!(Event::L2dCacheRefill.number(), 0x17);
        assert_eq!(Event::Raw(0x4C1).number(), 0xC1);
    }

    #[test]
    fn host_stub_has_no_counters() {
        let mut pmu = Pmu::new();
        assert_eq!(pmu.num_counters(), 0);
        assert_eq!(pmu.configure(0, Event::Cycles), Err(Error::NoSuchCounter));
        assert_eq!(
            pmu.measure(&[Event::Cycles], || ()).err(),
            Some(Error::TooManyEvents)
        );
    }
}

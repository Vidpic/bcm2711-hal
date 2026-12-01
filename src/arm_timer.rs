//! The ARM timer of the ARMC block (0x7E00_B400): an SP804-like
//! down-counter with reload and interrupt, plus a free-running counter.
//!
//! Both count the APB clock, which the VideoCore derives from the core
//! clock, so they only run at a stable rate with `core_freq` fixed in
//! config.txt (and stop while the VPU is in a low-power state). The rate is
//! not documented; [`ArmTimer::measure_clock`] measures it against the
//! system timer. For accurate timing prefer `timer` or `arch_timer`.
//!
//! Counter clock = APB / (PREDIV + 1) / prescale (1, 16 or 256).
//! Free-running clock = APB / (FREEDIV + 1).
//!
//! The interrupt is `interrupt::Interrupt::ArmTimer` (SPI 64).

use crate::pac::{ARMC, Mmio, Peripheral};
use crate::timer::Timer;

const LOAD: usize = 0x400;
const VALUE: usize = 0x404;
const CONTROL: usize = 0x408;
const IRQCNTL: usize = 0x40C;
const RAWIRQ: usize = 0x410;
const MSKIRQ: usize = 0x414;
const RELOAD: usize = 0x418;
const PREDIV: usize = 0x41C;
const FREECNT: usize = 0x420;

const CTRL_32BIT: u32 = 1 << 1;
const CTRL_IE: u32 = 1 << 5;
const CTRL_ENABLE: u32 = 1 << 7;
const CTRL_DBGHALT: u32 = 1 << 8;
const CTRL_ENAFREE: u32 = 1 << 9;

fn regs() -> Mmio {
    ARMC::regs()
}

/// Prescaler after PREDIV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Prescale {
    /// Divide by 1.
    Div1 = 0,
    /// Divide by 16.
    Div16 = 1,
    /// Divide by 256.
    Div256 = 2,
}

/// Counter width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Width {
    /// 16-bit counter.
    Bits16,
    /// 32-bit counter.
    Bits32,
}

/// Countdown configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Pre-divider, APB / (prediv + 1); 10 bits (reset value 0x7D).
    pub prediv: u16,
    /// Prescaler.
    pub prescale: Prescale,
    /// Counter width.
    pub width: Width,
    /// Raise the interrupt on each underflow.
    pub interrupt: bool,
    /// Halt while the ARM is in debug halt.
    pub halt_in_debug: bool,
}

impl Default for Config {
    /// PREDIV 0, no prescaler, 32 bits, no interrupt.
    fn default() -> Self {
        Self {
            prediv: 0,
            prescale: Prescale::Div1,
            width: Width::Bits32,
            interrupt: false,
            halt_in_debug: false,
        }
    }
}

/// Builds CONTROL from a config, keeping the free-running counter bits
/// (`free`: ENAFREE and FREEDIV).
const fn control(c: &Config, free: u32) -> u32 {
    let width = match c.width {
        Width::Bits16 => 0,
        Width::Bits32 => CTRL_32BIT,
    };
    let ie = if c.interrupt { CTRL_IE } else { 0 };
    let dbg = if c.halt_in_debug { CTRL_DBGHALT } else { 0 };
    free | width | (c.prescale as u32) << 2 | ie | dbg | CTRL_ENABLE
}

/// The ARM timer.
#[derive(Debug)]
pub struct ArmTimer {
    _p: ARMC,
}

impl ArmTimer {
    /// Takes the ARMC block (the legacy interrupt controller in the same
    /// block is not used with the GIC). The timer starts stopped.
    pub fn new(p: ARMC) -> Self {
        let t = Self { _p: p };
        critical_section::with(|_| regs().clear_bits(CONTROL, CTRL_ENABLE | CTRL_IE));
        regs().write(IRQCNTL, 1);
        t
    }

    /// Starts counting down from `load`, reloading `load` on each
    /// underflow.
    pub fn start(&mut self, load: u32, config: Config) {
        regs().write(PREDIV, config.prediv as u32 & 0x3FF);
        regs().write(LOAD, load);
        regs().write(IRQCNTL, 1);
        critical_section::with(|_| {
            let free = regs().read(CONTROL) & (CTRL_ENAFREE | 0xFF << 16);
            regs().write(CONTROL, control(&config, free));
        });
    }

    /// Stops the countdown (the free-running counter keeps going).
    pub fn stop(&mut self) {
        critical_section::with(|_| regs().clear_bits(CONTROL, CTRL_ENABLE));
    }

    /// Changes the value loaded on the next underflow, without restarting
    /// the current period.
    pub fn set_reload(&mut self, value: u32) {
        regs().write(RELOAD, value);
    }

    /// Current counter value.
    pub fn value(&self) -> u32 {
        regs().read(VALUE)
    }

    /// Whether an underflow happened (raw, regardless of the interrupt
    /// enable).
    pub fn is_pending(&self) -> bool {
        regs().read(RAWIRQ) & 1 != 0
    }

    /// Whether the interrupt line is asserted.
    pub fn is_interrupting(&self) -> bool {
        regs().read(MSKIRQ) & 1 != 0
    }

    /// Clears the underflow flag and the interrupt.
    pub fn clear_interrupt(&mut self) {
        regs().write(IRQCNTL, 1);
    }

    /// Enables or disables the interrupt.
    pub fn set_interrupt(&mut self, on: bool) {
        critical_section::with(|_| regs().modify(CONTROL, CTRL_IE, if on { CTRL_IE } else { 0 }));
    }

    /// `Ok` once the counter has underflowed (and clears the flag).
    pub fn wait(&mut self) -> nb::Result<(), core::convert::Infallible> {
        if self.is_pending() {
            self.clear_interrupt();
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }

    /// Starts the free-running counter at APB / (`div` + 1).
    pub fn enable_free_running(&mut self, div: u8) {
        critical_section::with(|_| {
            regs().modify(
                CONTROL,
                CTRL_ENAFREE | 0xFF << 16,
                CTRL_ENAFREE | (div as u32) << 16,
            )
        });
    }

    /// Stops the free-running counter.
    pub fn disable_free_running(&mut self) {
        critical_section::with(|_| regs().clear_bits(CONTROL, CTRL_ENAFREE));
    }

    /// The free-running counter.
    pub fn free_running(&self) -> u32 {
        regs().read(FREECNT)
    }

    /// Measures the APB clock by counting the free-running counter (with
    /// FREEDIV 0) for 10 ms of the system timer. Leaves the free-running
    /// counter enabled at FREEDIV 0.
    pub fn measure_clock(&mut self, timer: &Timer) -> u32 {
        self.enable_free_running(0);
        let start = timer.get_counter();
        let c0 = self.free_running();
        while (timer.get_counter() - start).to_micros() < 10_000 {
            core::hint::spin_loop();
        }
        let c1 = self.free_running();
        c1.wrapping_sub(c0).saturating_mul(100)
    }

    /// Returns the ARMC token.
    pub fn free(mut self) -> ARMC {
        self.stop();
        self._p
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_bits() {
        let c = Config {
            prescale: Prescale::Div256,
            interrupt: true,
            ..Config::default()
        };
        assert_eq!(control(&c, 0), CTRL_32BIT | 2 << 2 | CTRL_IE | CTRL_ENABLE);
        let c16 = Config {
            width: Width::Bits16,
            ..Config::default()
        };
        assert_eq!(control(&c16, CTRL_ENAFREE), CTRL_ENAFREE | CTRL_ENABLE);
    }
}

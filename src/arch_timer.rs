//! ARM generic timer: the per-core 54 MHz counter (CNTPCT_EL0), a monotonic
//! [`Instant`], busy-wait [`Delay`] and the EL1 physical timer as a
//! one-shot alarm ([`PhysicalTimer`], PPI 30).
//!
//! The VideoCore firmware sets CNTFRQ_EL0 to 54 MHz (the crystal) and
//! starts the counter before the ARM boots; it runs during WFI/WFE and is
//! the same on all cores.

use crate::arch;

/// Counter frequency in Hz.
pub const FREQUENCY_HZ: u32 = 54_000_000;

/// A point in time on the generic timer.
pub type Instant = fugit::Instant<u64, 1, FREQUENCY_HZ>;
/// A span of generic timer ticks.
pub type Duration = fugit::Duration<u64, 1, FREQUENCY_HZ>;

/// Current time.
pub fn now() -> Instant {
    Instant::from_ticks(arch::cntpct())
}

/// The counter frequency the firmware programmed (should equal
/// [`FREQUENCY_HZ`]).
pub fn programmed_frequency() -> u64 {
    arch::cntfrq()
}

/// Busy-waits until `deadline`.
pub fn wait_until(deadline: Instant) {
    while now() < deadline {
        core::hint::spin_loop();
    }
}

/// Busy-waits for `d`.
pub fn wait(d: Duration) {
    wait_until(now() + d);
}

/// `embedded-hal` delay on the generic timer. Free to copy and use on any
/// core.
#[derive(Clone, Copy, Debug, Default)]
pub struct Delay;

impl Delay {
    /// Creates a delay provider.
    pub const fn new() -> Self {
        Self
    }
}

impl embedded_hal::delay::DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        // Round up: a delay must never be shorter than asked.
        let ticks = (ns as u64 * FREQUENCY_HZ as u64).div_ceil(1_000_000_000);
        wait(Duration::from_ticks(ticks));
    }

    fn delay_us(&mut self, us: u32) {
        wait(Duration::from_ticks(
            us as u64 * (FREQUENCY_HZ / 1_000_000) as u64,
        ));
    }

    fn delay_ms(&mut self, ms: u32) {
        wait(Duration::from_ticks(
            ms as u64 * (FREQUENCY_HZ / 1_000) as u64,
        ));
    }
}

/// The EL1 physical timer of the calling core (CNTP_*_EL0), a one-shot
/// compare against [`now`]. Raises PPI 30 (`interrupt::Interrupt::
/// PhysicalTimer`) when enabled and unmasked in the GIC.
#[derive(Debug)]
pub struct PhysicalTimer {
    _private: (),
}

impl PhysicalTimer {
    /// Takes the calling core's physical timer.
    ///
    /// # Safety
    /// One handle per core: two would reprogram each other's deadline.
    pub const unsafe fn new() -> Self {
        Self { _private: () }
    }

    /// Fires at `deadline`.
    pub fn schedule_at(&mut self, deadline: Instant) {
        arch::set_cntp_cval(deadline.ticks());
        arch::set_cntp_ctl(1);
    }

    /// Fires after `d`.
    pub fn schedule(&mut self, d: Duration) {
        self.schedule_at(now() + d);
    }

    /// Whether the deadline has passed (ISTATUS) while enabled.
    pub fn fired(&self) -> bool {
        arch::cntp_ctl() & 0b101 == 0b101
    }

    /// Stops the timer and so clears its interrupt.
    pub fn cancel(&mut self) {
        arch::set_cntp_ctl(0);
    }

    /// Busy-waits until the deadline (`nb`-style).
    pub fn wait(&mut self) -> nb::Result<(), core::convert::Infallible> {
        if self.fired() {
            self.cancel();
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn delay_rounds_up() {
        let ticks = (1u64 * super::FREQUENCY_HZ as u64).div_ceil(1_000_000_000);
        assert_eq!(ticks, 1);
    }
}

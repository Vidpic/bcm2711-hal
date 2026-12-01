//! System timer: a free-running 64-bit 1 MHz counter with four 32-bit
//! compare channels.
//!
//! The VideoCore firmware uses compare channels 0 and 2, so only
//! [`Alarm1`] and [`Alarm3`] are offered. Their interrupts are VC
//! peripheral IRQs 1 and 3 (`interrupt::Interrupt::SystemTimer1` /
//! `SystemTimer3`).
//!
//! The counter is global (not per core), so [`Timer`] is `Copy` and works
//! from any core. For finer resolution see [`crate::arch_timer`].

use crate::pac::{Mmio, Peripheral, SYSTIMER};

const CS: usize = 0x00;
const CLO: usize = 0x04;
const CHI: usize = 0x08;
const C0: usize = 0x0C;

/// Counter frequency in Hz.
pub const FREQUENCY_HZ: u32 = 1_000_000;

/// A point in time on the system timer (µs since it started).
pub type Instant = fugit::TimerInstantU64<FREQUENCY_HZ>;
/// A span of system timer ticks (µs).
pub type Duration = fugit::TimerDurationU64<FREQUENCY_HZ>;

fn regs() -> Mmio {
    SYSTIMER::regs()
}

/// Handle on the system timer.
#[derive(Clone, Copy, Debug)]
pub struct Timer {
    _private: (),
}

impl Timer {
    /// Takes the system timer. Returns the timer and its two free alarms.
    pub fn new(_timer: SYSTIMER) -> (Self, Alarm1, Alarm3) {
        (
            Self { _private: () },
            Alarm1 { _private: () },
            Alarm3 { _private: () },
        )
    }

    /// The 64-bit counter.
    pub fn get_counter(&self) -> Instant {
        // CHI may tick over between the two reads; retry until stable.
        loop {
            let hi = regs().read(CHI);
            let lo = regs().read(CLO);
            if regs().read(CHI) == hi {
                return Instant::from_ticks(((hi as u64) << 32) | lo as u64);
            }
        }
    }

    /// Low 32 bits of the counter.
    pub fn get_counter_low(&self) -> u32 {
        regs().read(CLO)
    }

    /// A one-shot software countdown on this timer.
    pub fn count_down(&self) -> CountDown {
        CountDown {
            timer: *self,
            deadline: None,
        }
    }
}

impl embedded_hal::delay::DelayNs for Timer {
    fn delay_ns(&mut self, ns: u32) {
        self.delay_us(ns.div_ceil(1000));
    }

    fn delay_us(&mut self, us: u32) {
        let end = self.get_counter() + Duration::micros(us as u64);
        while self.get_counter() < end {
            core::hint::spin_loop();
        }
    }
}

/// A software countdown (`nb`-style) on the system timer.
#[derive(Debug)]
pub struct CountDown {
    timer: Timer,
    deadline: Option<Instant>,
}

impl CountDown {
    /// Starts counting down `d`.
    pub fn start(&mut self, d: Duration) {
        self.deadline = Some(self.timer.get_counter() + d);
    }

    /// `Ok` once the countdown has expired (and stops it).
    pub fn wait(&mut self) -> nb::Result<(), core::convert::Infallible> {
        match self.deadline {
            Some(d) if self.timer.get_counter() >= d => {
                self.deadline = None;
                Ok(())
            }
            _ => Err(nb::Error::WouldBlock),
        }
    }

    /// Stops the countdown. Returns whether it was running.
    pub fn cancel(&mut self) -> bool {
        self.deadline.take().is_some()
    }
}

/// Errors scheduling an alarm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ScheduleError {
    /// The deadline is in the past or more than 2^32 µs (~71 min) ahead:
    /// the compare register only holds the low 32 bits.
    OutOfRange,
}

/// A system timer compare channel.
pub trait Alarm {
    /// Channel number (1 or 3).
    const CHANNEL: usize;

    /// Fires when the counter reaches `deadline`. Clears a pending match.
    fn schedule_at(&mut self, deadline: Instant) -> Result<(), ScheduleError> {
        let now = Timer { _private: () }.get_counter();
        let ahead = deadline
            .checked_duration_since(now)
            .ok_or(ScheduleError::OutOfRange)?;
        if ahead.ticks() == 0 || ahead.ticks() > u32::MAX as u64 {
            return Err(ScheduleError::OutOfRange);
        }
        self.clear_interrupt();
        regs().write(C0 + 4 * Self::CHANNEL, deadline.ticks() as u32);
        Ok(())
    }

    /// Fires `d` from now.
    fn schedule(&mut self, d: Duration) -> Result<(), ScheduleError> {
        let now = Timer { _private: () }.get_counter();
        self.schedule_at(now + d)
    }

    /// Whether the compare matched (the interrupt is pending).
    fn finished(&self) -> bool {
        regs().read(CS) & (1 << Self::CHANNEL) != 0
    }

    /// Clears the match flag and so the interrupt.
    fn clear_interrupt(&mut self) {
        regs().write(CS, 1 << Self::CHANNEL);
    }
}

/// System timer compare channel 1.
#[derive(Debug)]
pub struct Alarm1 {
    _private: (),
}

impl Alarm for Alarm1 {
    const CHANNEL: usize = 1;
}

/// System timer compare channel 3.
#[derive(Debug)]
pub struct Alarm3 {
    _private: (),
}

impl Alarm for Alarm3 {
    const CHANNEL: usize = 3;
}

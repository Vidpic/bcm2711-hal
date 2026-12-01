//! `core::time::Duration` based timing on the ARM generic timer
//! ([`arch_timer`], 54 MHz): an [`Instant`] like `std::time::Instant`, busy
//! waits and an `embedded-hal` [`Delay`], with an optional idle hook.
//!
//! # Idle hook
//!
//! A polled system often has work that must not starve while a driver
//! waits, e.g. a USB device that needs answers within milliseconds. Install
//! it with [`set_idle_hook`]: [`sleep`], [`sleep_until`] and [`Delay`] then
//! call it while more than [`IDLE_MARGIN`] of the wait is left, and spin
//! for the rest, so short waits stay precise. Polling loops of your own can
//! call [`idle`]. The hook runs on whichever core waits; it must cope with
//! being entered from inside a wait it caused (return early, for example).
//!
//! [`arch_timer::Delay`] and [`arch_timer::wait`] never call the hook.

use crate::arch_timer::{self, FREQUENCY_HZ};
use core::sync::atomic::{AtomicUsize, Ordering};
use core::time::Duration;

/// Waits shorter than this spin without calling the idle hook.
pub const IDLE_MARGIN: Duration = Duration::from_micros(100);

/// The idle hook as a function address; 0 = none. Plain loads and stores,
/// so it works before the MMU is on (no exclusives).
static IDLE_HOOK: AtomicUsize = AtomicUsize::new(0);

/// Installs `hook` as the idle hook (see the module docs), or removes it
/// with `None`, e.g. on a fatal error when the hook's state cannot be
/// trusted anymore.
pub fn set_idle_hook(hook: Option<fn()>) {
    IDLE_HOOK.store(hook.map_or(0, |f| f as usize), Ordering::Release);
}

/// Runs the idle hook, if one is installed.
pub fn idle() {
    let hook = IDLE_HOOK.load(Ordering::Acquire);
    if hook != 0 {
        // SAFETY: only `set_idle_hook` stores non-zero values, all `fn()`.
        let hook: fn() = unsafe { core::mem::transmute::<usize, fn()>(hook) };
        hook();
    }
}

fn to_ticks(d: Duration) -> u64 {
    (d.as_nanos() * FREQUENCY_HZ as u128 / 1_000_000_000) as u64
}

fn from_ticks(ticks: u64) -> Duration {
    Duration::from_nanos((ticks as u128 * 1_000_000_000 / FREQUENCY_HZ as u128) as u64)
}

/// A point in time on the generic timer, like `std::time::Instant`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Instant(u64);

impl Instant {
    /// The current time.
    pub fn now() -> Self {
        Self(arch_timer::now().ticks())
    }

    /// Time passed since `self`.
    pub fn elapsed(self) -> Duration {
        Self::now() - self
    }

    /// Time since the counter started. The VideoCore firmware starts it at
    /// power-on, so this includes the time before the ARM booted.
    pub fn since_start(self) -> Duration {
        from_ticks(self.0)
    }
}

impl core::ops::Add<Duration> for Instant {
    type Output = Instant;
    fn add(self, d: Duration) -> Instant {
        Instant(self.0 + to_ticks(d))
    }
}

impl core::ops::AddAssign<Duration> for Instant {
    fn add_assign(&mut self, d: Duration) {
        self.0 += to_ticks(d);
    }
}

impl core::ops::Sub for Instant {
    type Output = Duration;
    /// Saturates to zero if `rhs` is later than `self`.
    fn sub(self, rhs: Instant) -> Duration {
        from_ticks(self.0.saturating_sub(rhs.0))
    }
}

/// Busy-waits until `deadline`, running the idle hook while more than
/// [`IDLE_MARGIN`] is left.
pub fn sleep_until(deadline: Instant) {
    loop {
        let now = Instant::now();
        if now >= deadline {
            return;
        }
        if deadline - now > IDLE_MARGIN {
            idle();
        } else {
            core::hint::spin_loop();
        }
    }
}

/// Busy-waits for `d`, running the idle hook (see [`sleep_until`]).
pub fn sleep(d: Duration) {
    sleep_until(Instant::now() + d);
}

/// `embedded-hal` delay that runs the idle hook while it waits (see
/// [`sleep_until`]).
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
        sleep(Duration::from_nanos(ns as u64));
    }
}

/// Async delay (`async` feature): yields to the executor until the
/// deadline, polled. With the `embassy-time` feature,
/// `embassy_time::Delay` is the better choice: its timers sleep in the
/// executor's timer queue instead of keeping the core busy.
#[cfg(feature = "async")]
impl embedded_hal_async::delay::DelayNs for Delay {
    async fn delay_ns(&mut self, ns: u32) {
        let deadline = Instant::now() + Duration::from_nanos(ns as u64);
        crate::asynch::poll_until(|| (Instant::now() >= deadline).then_some(())).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tick_conversion_round_trips() {
        let d = Duration::from_micros(1234);
        assert_eq!(to_ticks(d), 1234 * 54);
        assert_eq!(from_ticks(to_ticks(d)), d);
    }

    #[test]
    fn instant_arithmetic() {
        let a = Instant(1000);
        let b = a + Duration::from_micros(10);
        assert_eq!(b.0, 1000 + 540);
        assert_eq!(b - a, Duration::from_micros(10));
        assert_eq!(a - b, Duration::ZERO);
    }

    #[test]
    fn idle_hook_runs_and_can_be_removed() {
        static CALLS: AtomicUsize = AtomicUsize::new(0);
        fn hook() {
            CALLS.fetch_add(1, Ordering::Relaxed);
        }
        set_idle_hook(Some(hook));
        idle();
        set_idle_hook(None);
        idle();
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
    }
}

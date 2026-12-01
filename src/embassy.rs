//! [Embassy](https://embassy.dev) support.
//!
//! - `embassy-time` feature: the global `embassy-time` driver on the ARM
//!   generic timer (54 MHz CNTPCT, converted to the `TICK_HZ` chosen with
//!   an `embassy-time` `tick-hz-*` feature, 1 MHz by default). Timers are
//!   kept in embassy's integrated timer queue and fire when [`poll_timers`]
//!   runs; no timer interrupt is used.
//! - `embassy-executor` feature: `Executor`, an executor for any core
//!   (one per core, see `multicore::spawn_executor`). It defines the
//!   executor's `__pender`, so do not enable an `embassy-executor`
//!   `platform-*` feature as well.
//!
//! # How the executor sleeps
//!
//! Between passes the executor waits in `WFE` ([`crate::power`]). A waker
//! (from a task, an interrupt handler or another core) marks the executor
//! pending and sends `SEV`, which ends the wait at once; the generic
//! timer's event stream wakes the core periodically to check the timer
//! queue and run the idle hook of [`crate::time`]. The event period
//! (`Executor::with_tick`, default `DEFAULT_TICK`) is therefore the
//! timer resolution.
//!
//! Drivers that poll (the GENET driver of the `embassy-net` feature, the
//! async drivers without their interrupt mode) wake their task again at
//! once, which keeps the executor running without sleeping while they
//! wait. Interrupt-driven waits (`gpio::async_irq`, `uart::async_irq`,
//! `i2c::async_irq`, `spi::async_irq`, `dma::async_irq`) let it sleep;
//! unmask IRQs on that core (`interrupt::enable_irqs()`), as WFE only
//! wakes for unmasked interrupts.
//!
//! See `examples/net/embassy_net.rs` for a network stack on top.
//!
//! ```ignore
//! static EXECUTOR: StaticCell<Executor> = StaticCell::new();
//!
//! #[embassy_executor::task]
//! async fn blink() {
//!     loop {
//!         embassy_time::Timer::after_millis(500).await;
//!     }
//! }
//!
//! fn main() -> ! {
//!     EXECUTOR
//!         .init(Executor::new())
//!         .run(|spawner| spawner.spawn(blink().unwrap()))
//! }
//! ```

use crate::arch_timer::{self, FREQUENCY_HZ};
use core::cell::{Cell, RefCell};
use core::task::Waker;
use critical_section::Mutex;
use embassy_time_driver::{Driver, TICK_HZ};
use embassy_time_queue_utils::Queue;

/// Generic timer ticks to `embassy-time` ticks.
fn to_embassy(ticks: u64) -> u64 {
    if TICK_HZ == FREQUENCY_HZ as u64 {
        ticks
    } else {
        (ticks as u128 * TICK_HZ as u128 / FREQUENCY_HZ as u128) as u64
    }
}

struct ArchTimerDriver {
    queue: Mutex<RefCell<Queue>>,
    /// Earliest expiration in the queue (embassy ticks), `u64::MAX` if none.
    next: Mutex<Cell<u64>>,
}

impl Driver for ArchTimerDriver {
    fn now(&self) -> u64 {
        to_embassy(arch_timer::now().ticks())
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            if self.queue.borrow_ref_mut(cs).schedule_wake(at, waker) {
                let next = self.next.borrow(cs);
                next.set(next.get().min(at));
            }
        });
    }
}

embassy_time_driver::time_driver_impl!(static DRIVER: ArchTimerDriver = ArchTimerDriver {
    queue: Mutex::new(RefCell::new(Queue::new())),
    next: Mutex::new(Cell::new(u64::MAX)),
});

/// Wakes the tasks whose timers expired. `Executor` calls this on every
/// pass; call it yourself when running another executor.
pub fn poll_timers() {
    let now = DRIVER.now();
    critical_section::with(|cs| {
        let next = DRIVER.next.borrow(cs);
        if now >= next.get() {
            next.set(DRIVER.queue.borrow_ref_mut(cs).next_expiration(now));
        }
    });
}

#[cfg(feature = "embassy-executor")]
pub use executor::{DEFAULT_TICK, Executor};

#[cfg(feature = "embassy-executor")]
mod executor {
    use crate::{arch, power};
    use core::marker::PhantomData;
    use core::mem::MaybeUninit;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::time::Duration;
    use embassy_executor::{Spawner, raw};

    /// Default event stream period of [`Executor`]: 2048 generic timer
    /// ticks, 37.9 µs.
    pub const DEFAULT_TICK: Duration = power::DEFAULT_EVENT_PERIOD;

    /// Called by embassy when a task of the executor whose flag `context`
    /// points to is woken, from any core or an interrupt handler.
    #[unsafe(export_name = "__pender")]
    fn __pender(context: *mut ()) {
        // SAFETY: `Executor::run` passes a pointer to its own `'static`
        // flag as the context.
        let flag = unsafe { &*(context as *const AtomicBool) };
        flag.store(true, Ordering::Release);
        arch::dsb();
        arch::sev();
    }

    /// An executor for the calling core: runs ready tasks, wakes expired
    /// timers ([`super::poll_timers`]) and runs the idle hook of
    /// [`crate::time`], sleeping in `WFE` in between (see the module docs).
    /// Each core that runs tasks needs its own.
    pub struct Executor {
        inner: MaybeUninit<raw::Executor>,
        pending: AtomicBool,
        tick: Option<Duration>,
        not_send: PhantomData<*mut ()>,
    }

    impl Default for Executor {
        fn default() -> Self {
            Self::new()
        }
    }

    impl Executor {
        /// An executor that sleeps between events, with the event stream at
        /// [`DEFAULT_TICK`].
        pub const fn new() -> Self {
            Self::with_tick(Some(DEFAULT_TICK))
        }

        /// An executor with the event stream at about `tick` (a power of
        /// two of timer ticks, see `power::set_event_stream`), or `None`
        /// to never sleep: the executor then polls continuously, the
        /// behaviour of earlier versions, for the lowest latency.
        pub const fn with_tick(tick: Option<Duration>) -> Self {
            Self {
                inner: MaybeUninit::uninit(),
                pending: AtomicBool::new(true),
                tick,
                not_send: PhantomData,
            }
        }

        /// Calls `init` with a [`Spawner`] to spawn the first tasks, then
        /// runs the executor forever on the calling core. Needs
        /// `&'static mut self`, e.g. from a `StaticCell`.
        pub fn run(&'static mut self, init: impl FnOnce(Spawner)) -> ! {
            let context = &self.pending as *const AtomicBool as *mut ();
            let inner: &'static raw::Executor = self.inner.write(raw::Executor::new(context));
            let sleep = match self.tick {
                Some(t) => power::set_event_stream(Some(t)).is_some(),
                None => false,
            };
            init(inner.spawner());
            loop {
                // Cleared before polling: a wake during the pass sets it
                // again and skips the sleep below.
                self.pending.store(false, Ordering::Release);
                // SAFETY: `run` never returns and is the only caller.
                unsafe { inner.poll() };
                super::poll_timers();
                crate::time::idle();
                if sleep && !self.pending.load(Ordering::Acquire) {
                    // A pender after the check above has sent SEV, which
                    // makes this WFE return at once.
                    power::wait_for_event();
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tick_conversion() {
        // Default embassy tick rate in tests: 1 MHz.
        assert_eq!(TICK_HZ, 1_000_000);
        assert_eq!(to_embassy(54), 1);
        assert_eq!(to_embassy(54_000_000), 1_000_000);
    }
}

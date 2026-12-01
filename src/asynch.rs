//! Building blocks of the async drivers (`async` feature).
//!
//! The drivers implement `embedded-hal-async` and `embedded-io-async` and
//! work with any executor. Each waits in one of two ways:
//!
//! - **Polled** (the default): a future whose hardware is not ready wakes
//!   itself again at once, so the executor keeps polling it. No interrupt
//!   set-up is needed; the core stays busy while such a future waits.
//! - **Interrupt-driven** (opt-in per driver: `gpio::async_irq`,
//!   `uart::async_irq`, `i2c::async_irq`, `spi::async_irq`,
//!   `dma::async_irq`): the future stores its waker in a [`WakerSlot`],
//!   enables its interrupt source and the interrupt handler masks the
//!   source again and wakes it. With `embassy::Executor` the core
//!   then sleeps in WFE until the interrupt arrives.
//!
//! I2C and SPI transfers finish within microseconds to milliseconds at bus
//! speed, so polling costs little there; with several tasks, or a core
//! that should sleep, the interrupt paths save that time. GPIO and UART
//! receive waits can last forever, which is where they matter most.

use core::cell::RefCell;
use core::future::poll_fn;
use core::task::{Poll, Waker};
use critical_section::Mutex;

/// Storage for one waker, shared between a future and an interrupt
/// handler (any core).
pub struct WakerSlot(Mutex<RefCell<Option<Waker>>>);

impl Default for WakerSlot {
    fn default() -> Self {
        Self::new()
    }
}

impl WakerSlot {
    /// An empty slot.
    pub const fn new() -> Self {
        Self(Mutex::new(RefCell::new(None)))
    }

    /// Stores `waker`, replacing (without waking) one for another task.
    pub fn register(&self, waker: &Waker) {
        critical_section::with(|cs| {
            let mut slot = self.0.borrow_ref_mut(cs);
            match slot.as_ref() {
                Some(w) if w.will_wake(waker) => {}
                _ => *slot = Some(waker.clone()),
            }
        });
    }

    /// Wakes and removes the stored waker, if any.
    pub fn wake(&self) {
        if let Some(w) = critical_section::with(|cs| self.0.borrow_ref_mut(cs).take()) {
            w.wake();
        }
    }
}

/// Returns `Pending` once, waking itself: lets the executor run other
/// tasks.
pub async fn yield_now() {
    let mut yielded = false;
    poll_fn(|cx| {
        if yielded {
            Poll::Ready(())
        } else {
            yielded = true;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    })
    .await
}

/// Polls `f` until it returns `Some`, waking itself in between (the polled
/// wait of the module docs).
pub async fn poll_until<T>(mut f: impl FnMut() -> Option<T>) -> T {
    poll_fn(|cx| match f() {
        Some(v) => Poll::Ready(v),
        None => {
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    })
    .await
}

/// Waits until `f` returns `Some`. If `irq` is true, `slot` gets the
/// waker before `f` runs and an interrupt handler is expected to wake it;
/// `arm` runs then (each time the future goes to sleep) to enable that
/// interrupt. Otherwise the wait is polled.
pub(crate) async fn wait_irq_or_poll<T>(
    slot: &WakerSlot,
    irq: impl Fn() -> bool,
    mut arm: impl FnMut(),
    mut f: impl FnMut() -> Option<T>,
) -> T {
    poll_fn(|cx| {
        let irq = irq();
        if irq {
            // Register first: an interrupt after the check below still
            // finds the waker.
            slot.register(cx.waker());
        }
        match f() {
            Some(v) => Poll::Ready(v),
            None => {
                if irq {
                    arm();
                } else {
                    cx.waker().wake_by_ref();
                }
                Poll::Pending
            }
        }
    })
    .await
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::pin::pin;
    use core::sync::atomic::{AtomicUsize, Ordering};
    use core::task::{Context, RawWaker, RawWakerVTable};

    static WAKES: AtomicUsize = AtomicUsize::new(0);

    fn counting_waker() -> Waker {
        fn clone(_: *const ()) -> RawWaker {
            RawWaker::new(core::ptr::null(), &VTABLE)
        }
        fn wake(_: *const ()) {
            WAKES.fetch_add(1, Ordering::SeqCst);
        }
        fn drop(_: *const ()) {}
        static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, wake, wake, drop);
        unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
    }

    #[test]
    fn poll_until_self_wakes() {
        let waker = counting_waker();
        let mut cx = Context::from_waker(&waker);
        let mut n = 0;
        let mut fut = pin!(poll_until(|| {
            n += 1;
            (n == 3).then_some(n)
        }));
        let before = WAKES.load(Ordering::SeqCst);
        assert!(fut.as_mut().poll(&mut cx).is_pending());
        assert!(fut.as_mut().poll(&mut cx).is_pending());
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(3));
        assert!(WAKES.load(Ordering::SeqCst) >= before + 2);
    }

    #[test]
    fn slot_wakes_once() {
        let slot = WakerSlot::new();
        let before = WAKES.load(Ordering::SeqCst);
        slot.register(&counting_waker());
        slot.wake();
        slot.wake();
        assert!(WAKES.load(Ordering::SeqCst) >= before + 1);
    }
}

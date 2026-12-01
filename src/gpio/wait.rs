//! `embedded_hal_async::digital::Wait` for pins and the shared waiter state (`async` feature).

use super::*;
use crate::asynch::{WakerSlot, wait_irq_or_poll};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

pub(super) static WAKERS: [WakerSlot; NUM_PINS as usize] =
    [const { WakerSlot::new() }; NUM_PINS as usize];
/// Pins a `Wait` future is waiting on, per 32-pin register bank.
pub(super) static ARMED: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
/// Events the interrupt handler took out of GPEDS (all pins, not only
/// those being waited on, so a latched event survives until
/// `raw::clear_event` or a wait consumes it).
pub(super) static FIRED: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
pub(super) static IRQ_ON: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy)]
enum Kind {
    High,
    Low,
    Rising,
    Falling,
    AnyEdge,
}

/// Disarms the pin when the wait ends or the future is dropped.
struct Armed(u8);

impl Drop for Armed {
    fn drop(&mut self) {
        disarm(self.0);
    }
}

fn disarm(pin: u8) {
    let (bank, bit) = (pin as usize / 32, 1u32 << (pin % 32));
    ARMED[bank].fetch_and(!bit, Ordering::AcqRel);
    for e in Event::ALL {
        raw::set_event(pin, e, false);
    }
    raw::clear_event(pin);
    FIRED[bank].fetch_and(!bit, Ordering::AcqRel);
}

async fn wait_for(pin: u8, kind: Kind) {
    match kind {
        Kind::High if raw::read(pin) => return,
        Kind::Low if !raw::read(pin) => return,
        _ => {}
    }
    let (bank, bit) = (pin as usize / 32, 1u32 << (pin % 32));
    disarm(pin);
    let _guard = Armed(pin);
    let events: &[Event] = match kind {
        Kind::High => &[Event::HighLevel],
        Kind::Low => &[Event::LowLevel],
        Kind::Rising => &[Event::RisingEdge],
        Kind::Falling => &[Event::FallingEdge],
        Kind::AnyEdge => &[Event::RisingEdge, Event::FallingEdge],
    };
    ARMED[bank].fetch_or(bit, Ordering::AcqRel);
    for &e in events {
        raw::set_event(pin, e, true);
    }
    wait_irq_or_poll(
        &WAKERS[pin as usize],
        || IRQ_ON.load(Ordering::Acquire),
        || {},
        || {
            (FIRED[bank].load(Ordering::Acquire) & bit != 0 || raw::event_pending(pin))
                .then_some(())
        },
    )
    .await
}

/// See `raw::wait_event`.
pub(super) async fn wait_latched(pin: u8) {
    let (offset, bit) = bank_bit(GPEDS0, pin);
    let bank = pin as usize / 32;
    wait_irq_or_poll(
        &WAKERS[pin as usize],
        || IRQ_ON.load(Ordering::Acquire),
        || {},
        || {
            let fired = FIRED[bank].fetch_and(!bit, Ordering::AcqRel) & bit != 0;
            let latched = regs().read(offset) & bit != 0;
            if latched {
                regs().write(offset, bit);
            }
            (fired || latched).then_some(())
        },
    )
    .await
}

macro_rules! impl_wait {
    ($pin:expr) => {
        async fn wait_for_high(&mut self) -> Result<(), Self::Error> {
            wait_for($pin(self), Kind::High).await;
            Ok(())
        }
        async fn wait_for_low(&mut self) -> Result<(), Self::Error> {
            wait_for($pin(self), Kind::Low).await;
            Ok(())
        }
        async fn wait_for_rising_edge(&mut self) -> Result<(), Self::Error> {
            wait_for($pin(self), Kind::Rising).await;
            Ok(())
        }
        async fn wait_for_falling_edge(&mut self) -> Result<(), Self::Error> {
            wait_for($pin(self), Kind::Falling).await;
            Ok(())
        }
        async fn wait_for_any_edge(&mut self) -> Result<(), Self::Error> {
            wait_for($pin(self), Kind::AnyEdge).await;
            Ok(())
        }
    };
}

/// Waits use the pin's event detection (GPREN/GPFEN/GPHEN/GPLEN):
/// whatever events were enabled on the pin are switched off for the
/// wait and stay off afterwards. Edges are the synchronous (filtered)
/// detectors.
impl<I: PinId, P: PullType> embedded_hal_async::digital::Wait for Pin<I, FunctionInput, P> {
    impl_wait!(|p: &Self| p.id());
}

/// As for [`Pin`]; works in any function (e.g. to wait on an ALT pin).
impl embedded_hal_async::digital::Wait for DynPin {
    impl_wait!(|p: &Self| p.id());
}

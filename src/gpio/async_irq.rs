use super::wait::{ARMED, FIRED, IRQ_ON, WAKERS};
use super::*;
use crate::interrupt::{self, Interrupt};
use core::sync::atomic::Ordering;

/// Installs [`on_interrupt`] and switches `Wait` futures to
/// interrupt-driven waking.
pub fn enable() {
    for irq in [Interrupt::Gpio0, Interrupt::Gpio1, Interrupt::Gpio2] {
        interrupt::register(irq, on_interrupt);
        interrupt::enable(irq);
    }
    IRQ_ON.store(true, Ordering::Release);
}

/// Back to polled waits; disables the GPIO bank interrupts.
pub fn disable() {
    IRQ_ON.store(false, Ordering::Release);
    for irq in [Interrupt::Gpio0, Interrupt::Gpio1, Interrupt::Gpio2] {
        interrupt::disable(irq);
        interrupt::unregister(irq);
    }
    // Futures sleeping on an interrupt must poll again.
    for w in &WAKERS {
        w.wake();
    }
}

/// GPIO bank interrupt handler: moves every latched event out of the
/// event-detect register into a copy that `raw::event_pending`,
/// `raw::wait_event` and the `Wait` futures read, switches off level
/// detection on the pins that fired (it would fire again at once) and
/// all detection on pins a `Wait` future armed, and wakes the waiting
/// futures. Edge detection set up by the application stays on. Call it
/// from your own handler if you register one instead.
pub fn on_interrupt() {
    for (n, (armed, fired)) in ARMED.iter().zip(FIRED.iter()).enumerate() {
        let events = bank::events(n);
        if events == 0 {
            continue;
        }
        let wait = events & armed.load(Ordering::Acquire);
        critical_section::with(|_| {
            for e in Event::ALL {
                let mask = match e {
                    Event::HighLevel | Event::LowLevel => events,
                    _ => wait,
                };
                if mask != 0 {
                    regs().modify(e.register() + 4 * n, mask, 0);
                }
            }
        });
        fired.fetch_or(events, Ordering::AcqRel);
        bank::clear_events(n, events);
        let mut rest = events;
        while rest != 0 {
            let bit = rest.trailing_zeros();
            rest &= rest - 1;
            if let Some(w) = WAKERS.get(32 * n + bit as usize) {
                w.wake();
            }
        }
    }
}

//! Raw, untyped access to one pin. Used by [`Pin`] and [`DynPin`]; also
//! handy in code that only has a pin number.

use super::*;

/// Selects the function of `pin`.
pub fn set_function(pin: u8, function: Function) {
    let offset = GPFSEL0 + 4 * (pin as usize / 10);
    let shift = 3 * (pin as u32 % 10);
    critical_section::with(|_| regs().modify(offset, 0b111 << shift, function.bits() << shift));
}

/// Current function of `pin`.
pub fn function(pin: u8) -> Function {
    let offset = GPFSEL0 + 4 * (pin as usize / 10);
    Function::from_bits(regs().read(offset) >> (3 * (pin as u32 % 10)))
}

/// Selects the pull resistor of `pin`.
pub fn set_pull(pin: u8, pull: Pull) {
    let offset = PUP_PDN_CNTRL0 + 4 * (pin as usize / 16);
    let shift = 2 * (pin as u32 % 16);
    critical_section::with(|_| regs().modify(offset, 0b11 << shift, pull.bits() << shift));
}

/// Current pull setting of `pin`.
pub fn pull(pin: u8) -> Pull {
    let offset = PUP_PDN_CNTRL0 + 4 * (pin as usize / 16);
    Pull::from_bits(regs().read(offset) >> (2 * (pin as u32 % 16)))
}

/// Drives the output latch of `pin`. The level appears on the pin once
/// (or while) it is an output, so it can be set before switching.
pub fn write(pin: u8, high: bool) {
    let (offset, bit) = bank_bit(if high { GPSET0 } else { GPCLR0 }, pin);
    regs().write(offset, bit);
}

/// Makes `pin` an output driving `high`, without a glitch: the level is
/// latched before the function switches to output.
pub fn set_output(pin: u8, high: bool) {
    write(pin, high);
    set_function(pin, Function::Output);
}

/// Level of `pin`.
pub fn read(pin: u8) -> bool {
    let (offset, bit) = bank_bit(GPLEV0, pin);
    regs().read(offset) & bit != 0
}

/// Enables or disables detection of `event` on `pin`.
pub fn set_event(pin: u8, event: Event, enable: bool) {
    let (offset, bit) = bank_bit(event.register(), pin);
    critical_section::with(|_| regs().modify(offset, bit, if enable { bit } else { 0 }));
}

/// Whether an event is latched for `pin`. With `gpio::async_irq`
/// enabled this includes events its interrupt handler took out of the
/// event-detect register.
pub fn event_pending(pin: u8) -> bool {
    let (offset, bit) = bank_bit(GPEDS0, pin);
    #[cfg(feature = "async")]
    if super::wait::FIRED[pin as usize / 32].load(core::sync::atomic::Ordering::Acquire) & bit != 0
    {
        return true;
    }
    regs().read(offset) & bit != 0
}

/// Clears the latched event of `pin` (also the copy the `async_irq`
/// handler keeps).
pub fn clear_event(pin: u8) {
    let (offset, bit) = bank_bit(GPEDS0, pin);
    #[cfg(feature = "async")]
    super::wait::FIRED[pin as usize / 32].fetch_and(!bit, core::sync::atomic::Ordering::AcqRel);
    regs().write(offset, bit);
}

/// Waits until an event is latched for `pin`, then clears it
/// (`async` feature). Unlike `embedded_hal_async::digital::Wait`, it
/// neither changes the pin's event detection nor clears an event that
/// is already latched: enable detection once, clear the event, start
/// whatever makes the edge (e.g. an ADC conversion), then wait. An edge
/// in between is not lost. Polled, or woken by the GPIO interrupt with
/// `gpio::async_irq`. Combine with `embassy_time::with_timeout` for a
/// timeout. One waiter per pin.
#[cfg(feature = "async")]
pub async fn wait_event(pin: u8) {
    super::wait::wait_latched(pin).await
}

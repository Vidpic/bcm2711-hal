//! GPIO: typestate pins, runtime-configured pins, edge/level events and pad
//! control.
//!
//! The BCM2711 has 58 GPIOs in three banks (0-27, 28-45, 46-57; the CM4
//! brings out 0-45). Each pin has a 3-bit function select (input, output,
//! ALT0-ALT5), a pull resistor (none/up/down) and event detection.
//!
//! ```no_run
//! # use bcm2711_hal::{gpio::Pins, pac::Peripherals};
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let mut led = pins.gpio42.into_push_pull_output();
//! led.set_high();
//! ```
//!
//! Pin types carry their function and pull, so peripheral drivers can
//! demand e.g. `Pin<Gpio14, FunctionAlt0, _>` for UART0 TX at compile time.
//! [`DynPin`] does the same at runtime.
//!
//! With the `async` feature, input pins and [`DynPin`] implement
//! `embedded_hal_async::digital::Wait`, polled or woken by the GPIO
//! interrupts (`async_irq`).
//!
//! Output writes go through the GPSET/GPCLR registers and need no lock.
//! Function, pull and event configuration share registers between pins, so
//! they are read-modify-written inside a critical section.

use crate::pac::{GPIO, Mmio, Peripheral};

mod dyn_pin;
mod pads;
mod pin;
#[cfg(test)]
mod tests;
#[cfg(feature = "async")]
mod wait;

pub use crate::typelevel::NoPin;
pub use dyn_pin::{DynPin, DynPinError};
pub use pads::{DriveStrength, PadConfig, PadGroup, set_pads};
pub use pin::*;

const GPFSEL0: usize = 0x00;
const GPSET0: usize = 0x1C;
const GPCLR0: usize = 0x28;
const GPLEV0: usize = 0x34;
const GPEDS0: usize = 0x40;
const GPREN0: usize = 0x4C;
const GPFEN0: usize = 0x58;
const GPHEN0: usize = 0x64;
const GPLEN0: usize = 0x70;
const GPAREN0: usize = 0x7C;
const GPAFEN0: usize = 0x88;
const PUP_PDN_CNTRL0: usize = 0xE4;

/// Number of GPIOs.
pub const NUM_PINS: u8 = 58;

fn regs() -> Mmio {
    GPIO::regs()
}

/// Register offset and bit for `pin` in a one-bit-per-pin register.
const fn bank_bit(base: usize, pin: u8) -> (usize, u32) {
    (base + 4 * (pin as usize / 32), 1 << (pin % 32))
}

/// Function select of a pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Function {
    /// Input.
    Input,
    /// Push-pull output.
    Output,
    /// Alternate function 0.
    Alt0,
    /// Alternate function 1.
    Alt1,
    /// Alternate function 2.
    Alt2,
    /// Alternate function 3.
    Alt3,
    /// Alternate function 4.
    Alt4,
    /// Alternate function 5.
    Alt5,
}

impl Function {
    /// The GPFSEL field value.
    pub const fn bits(self) -> u32 {
        match self {
            Function::Input => 0b000,
            Function::Output => 0b001,
            Function::Alt0 => 0b100,
            Function::Alt1 => 0b101,
            Function::Alt2 => 0b110,
            Function::Alt3 => 0b111,
            Function::Alt4 => 0b011,
            Function::Alt5 => 0b010,
        }
    }

    /// Decodes a GPFSEL field value.
    pub const fn from_bits(bits: u32) -> Self {
        match bits & 0b111 {
            0b000 => Function::Input,
            0b001 => Function::Output,
            0b100 => Function::Alt0,
            0b101 => Function::Alt1,
            0b110 => Function::Alt2,
            0b111 => Function::Alt3,
            0b011 => Function::Alt4,
            _ => Function::Alt5,
        }
    }
}

/// Pull resistor setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pull {
    /// No pull resistor.
    None,
    /// Pull-up (about 50 kΩ).
    Up,
    /// Pull-down (about 50 kΩ).
    Down,
}

impl Pull {
    const fn bits(self) -> u32 {
        match self {
            Pull::None => 0b00,
            Pull::Up => 0b01,
            Pull::Down => 0b10,
        }
    }

    const fn from_bits(bits: u32) -> Self {
        match bits & 0b11 {
            0b01 => Pull::Up,
            0b10 => Pull::Down,
            _ => Pull::None,
        }
    }
}

/// Event that latches a pin's event-detect status bit (GPEDS) and, if the
/// bank's GPIO interrupt is enabled in the GIC, raises it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Event {
    /// Rising edge, synchronised to the system clock (filters glitches).
    RisingEdge,
    /// Falling edge, synchronised.
    FallingEdge,
    /// High level.
    HighLevel,
    /// Low level.
    LowLevel,
    /// Rising edge, asynchronous (catches short pulses).
    AsyncRisingEdge,
    /// Falling edge, asynchronous.
    AsyncFallingEdge,
}

impl Event {
    const ALL: [Event; 6] = [
        Event::RisingEdge,
        Event::FallingEdge,
        Event::HighLevel,
        Event::LowLevel,
        Event::AsyncRisingEdge,
        Event::AsyncFallingEdge,
    ];

    const fn register(self) -> usize {
        match self {
            Event::RisingEdge => GPREN0,
            Event::FallingEdge => GPFEN0,
            Event::HighLevel => GPHEN0,
            Event::LowLevel => GPLEN0,
            Event::AsyncRisingEdge => GPAREN0,
            Event::AsyncFallingEdge => GPAFEN0,
        }
    }
}

pub mod raw;

pub mod bank;

/// Interrupt-driven GPIO waits (`async` feature).
///
/// Without [`enable`](async_irq::enable), `Wait` futures poll the
/// event-detect status. After it, the GPIO bank interrupts wake them, so an
/// executor that sleeps (`embassy::Executor`) stays asleep until
/// the edge or level arrives.
///
/// [`enable`](async_irq::enable) registers
/// [`on_interrupt`](async_irq::on_interrupt) for [`Interrupt::Gpio0`],
/// [`Interrupt::Gpio1`] and [`Interrupt::Gpio2`] (banks 0-27, 28-45,
/// 46-57) and enables them in the GIC; call `interrupt::init()` first and
/// unmask IRQs (`interrupt::enable_irqs()`) on the cores that run the
/// waiting tasks. The handler takes over every latched GPIO event (see
/// [`on_interrupt`](async_irq::on_interrupt)); read them with
/// `raw::event_pending` / `raw::clear_event` as before, not with
/// `bank::events`.
///
/// [`Interrupt::Gpio0`]: crate::interrupt::Interrupt::Gpio0
/// [`Interrupt::Gpio1`]: crate::interrupt::Interrupt::Gpio1
/// [`Interrupt::Gpio2`]: crate::interrupt::Interrupt::Gpio2
#[cfg(feature = "async")]
pub mod async_irq;

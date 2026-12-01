//! Counts presses of a button between GPIO17 and GND (internal pull-up)
//! with the GPIO bank 0 interrupt, and mirrors the count's lowest bit on
//! the activity LED. Prints the count on UART0 (GPIO14/15, 115200 8N1)
//! whenever it changes.
//!
//! No debouncing: a bouncy button counts several presses.

#![no_std]
#![no_main]

use bcm2711_hal::{
    self as hal, entry,
    fugit::RateExtU32,
    gpio::Event,
    interrupt::Interrupt,
    pac,
    uart::{Uart, UartConfig},
};
use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};
use panic_halt as _;

entry!(main);

const BUTTON: u8 = 17;
const LED: u8 = 42;

static PRESSES: AtomicU32 = AtomicU32::new(0);

/// Bank 0 covers GPIO 0-27: look up which pins latched an event.
fn on_gpio_bank0() {
    let events = hal::gpio::bank::events(0);
    hal::gpio::bank::clear_events(0, events);
    if events & (1 << BUTTON) != 0 {
        let n = PRESSES.fetch_add(1, Ordering::Relaxed) + 1;
        hal::gpio::raw::write(LED, n & 1 != 0);
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let _led = pins.gpio42.into_push_pull_output();
    let mut button = pins.gpio17.into_pull_up_input();
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "press the button on GPIO{BUTTON}").unwrap();

    button.clear_all_events();
    button.set_event(Event::FallingEdge, true);

    hal::interrupt::init();
    hal::interrupt::register(Interrupt::Gpio0, on_gpio_bank0);
    hal::interrupt::enable(Interrupt::Gpio0);
    hal::interrupt::enable_irqs();

    let mut shown = 0;
    loop {
        hal::arch::wfi();
        let n = PRESSES.load(Ordering::Relaxed);
        if n != shown {
            shown = n;
            writeln!(uart, "presses: {n}").unwrap();
        }
    }
}

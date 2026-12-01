//! Outputs 1 MHz on GPCLK0 (GPIO4, header pin 7) and prints the frequency
//! actually made on UART0 (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::clocks::{ClockManager, ClockSource, GpClockOutput, Mash};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let mut cm = ClockManager::new(p.CM);
    let out = GpClockOutput::new(
        &mut cm,
        pins.gpio4.into_alt0(),
        ClockSource::Oscillator,
        1.MHz(),
        Mash::Integer,
    )
    .unwrap();
    writeln!(uart, "GPCLK0 on GPIO4: {} Hz", out.frequency().raw()).unwrap();

    // Read back what the generator was programmed with.
    let (src, divi, divf, mash) = cm.settings(hal::clocks::ClockId::Gp0);
    writeln!(uart, "settings: {src:?} DIVI={divi} DIVF={divf} {mash:?}").unwrap();

    loop {
        hal::arch::wfe();
    }
}

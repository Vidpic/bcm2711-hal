//! Echo on the mini UART (UART1) on GPIO14/15 (ALT5), 115200 8N1.
//!
//! The mini UART's baud rate derives from the core clock, which
//! `boot/config.txt` fixes at 500 MHz.

#![no_std]
#![no_main]

use bcm2711_hal::aux::{Aux, MiniUart, MiniUartConfig};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let aux = Aux::new(p.AUX);
    let core = hal::clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());

    let pins = (pins.gpio14.into_alt5(), pins.gpio15.into_alt5());
    let mut uart =
        MiniUart::new(aux.mini_uart, pins, MiniUartConfig::default(), core.Hz()).unwrap();
    writeln!(
        uart,
        "mini UART echo, core clock {} Hz, actual baud {}",
        core,
        uart.actual_baudrate()
    )
    .ok();

    loop {
        match nb::block!(uart.read_byte()) {
            Ok(b'\r') => uart.write_full_blocking(b"\r\n"),
            Ok(b) => uart.write_full_blocking(&[b]),
            Err(_) => uart.write_full_blocking(b"[overrun]"),
        }
    }
}

//! Echoes everything received on UART0 (GPIO14 TX, GPIO15 RX, 115200 8N1),
//! in upper case.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let pins = (
        pins.gpio14.into_alt0(),
        pins.gpio15.into_pull_up_input().into_alt0(),
    );
    let mut uart = Uart::new(p.UART0, pins, UartConfig::default(), 48.MHz()).unwrap();

    writeln!(uart, "\nbcm2711-hal UART echo, type something").unwrap();
    loop {
        match nb::block!(uart.read_byte()) {
            Ok(b'\r') => uart.write_full_blocking(b"\r\n"),
            Ok(b) => uart.write_full_blocking(&[b.to_ascii_uppercase()]),
            Err(e) => writeln!(uart, "\n[{e:?}]").unwrap(),
        }
    }
}

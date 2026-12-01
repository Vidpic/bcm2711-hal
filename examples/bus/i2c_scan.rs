//! Scans I2C1 (GPIO2 SDA, GPIO3 SCL, the 40-pin header bus) at 100 kHz and
//! prints the addresses that answer, like `i2cdetect`.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::i2c::I2c;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use embedded_hal::i2c::I2c as _;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let core_clock = hal::clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
    writeln!(
        uart,
        "\ncore clock {core_clock} Hz (measured), scanning I2C1"
    )
    .unwrap();

    let sda = pins.gpio2.into_pull_up_input().into_alt0();
    let scl = pins.gpio3.into_pull_up_input().into_alt0();
    let mut i2c = I2c::new(p.I2C1, (sda, scl), 100.kHz(), core_clock.Hz());

    write!(uart, "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f").unwrap();
    for addr in 0u8..0x80 {
        if addr % 16 == 0 {
            write!(uart, "\n{addr:02x}:").unwrap();
        }
        if !(0x08..0x78).contains(&addr) {
            write!(uart, "   ").unwrap();
            continue;
        }
        // A one-byte read: safe for most devices (no register write).
        let mut b = [0u8];
        match i2c.read(addr, &mut b) {
            Ok(()) => write!(uart, " {addr:02x}").unwrap(),
            Err(_) => write!(uart, " --").unwrap(),
        }
    }
    writeln!(uart).unwrap();
    loop {
        hal::arch::wfe();
    }
}

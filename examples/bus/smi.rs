//! Writes a counting pattern on an 8-bit SMI bus: SD0-SD7 on GPIO8-15,
//! SWE (write strobe) on GPIO7, SOE on GPIO6, SA0-SA1 on GPIO5/4 (ALT1).
//! Watch it with a logic analyser.
//!
//! The SMI clock is set to PLLD_PER / 10 = 75 MHz, so the default timing
//! (setup 1, strobe 3, hold 1, pace 1) gives a 6-cycle write, 80 ns.
//! GPIO14/15 (UART0) are SD6/SD7 of the SMI, so the example prints one
//! line on UART0 before it muxes the SMI pins; afterwards the activity LED
//! shows errors (on = a write failed).

#![no_std]
#![no_main]

use bcm2711_hal::clocks::ClockSource;
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::smi::{self, Config, Smi, Timing, Width};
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
    writeln!(
        uart,
        "\nSMI example: 8-bit writes on GPIO8-15, UART goes quiet now"
    )
    .unwrap();
    uart.flush();

    // SAFETY: nothing else uses the SMI clock or GPIO4-15 from here on.
    unsafe {
        smi::set_clock(ClockSource::PlldPer, 10);
        smi::mux_pins(Width::Bits8, 2);
    }
    let config = Config {
        width: Width::Bits8,
        read: Timing::DEFAULT,
        write: Timing::DEFAULT,
        mode68: false,
    };
    let mut bus = Smi::new(p.SMI, config).unwrap();
    bus.set_address(0, 0b01).unwrap();

    let mut pattern = [0u8; 256];
    for (i, b) in pattern.iter_mut().enumerate() {
        *b = i as u8;
    }
    let mut led = pins.gpio42.into_push_pull_output();
    loop {
        match bus.write_bytes(&pattern) {
            Ok(()) => led.set_low(),
            Err(_) => led.set_high(),
        }
        // A direct single-cycle write, too.
        let _ = bus.direct_write(0xA5);
    }
}

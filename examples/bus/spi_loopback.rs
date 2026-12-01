//! SPI0 loopback at 1 MHz: jumper MOSI (GPIO10) to MISO (GPIO9). Sends a
//! pattern, compares what came back and reports over UART0 (GPIO14/15,
//! 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::{self as hal, entry, pac, spi::Spi, uart::Uart, uart::UartConfig};
use core::fmt::Write;
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{MODE_0, SpiBus};
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let core = hal::clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
    let spi_pins = (
        pins.gpio11.into_alt0(),
        pins.gpio10.into_alt0(),
        pins.gpio9.into_alt0(),
    );
    let mut spi = Spi::new(p.SPI0, spi_pins, 1.MHz(), MODE_0, core.Hz());
    writeln!(
        uart,
        "SPI0 loopback, core clock {} Hz, SCLK {}",
        core,
        spi.frequency()
    )
    .ok();

    let mut delay = hal::arch_timer::Delay::new();
    let mut round = 0u8;
    loop {
        // More than the 64-byte FIFO, to exercise the refill path.
        let mut tx = [0u8; 200];
        for (i, b) in tx.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(7).wrapping_add(round);
        }
        let mut rx = [0u8; 200];
        spi.transfer(&mut rx, &tx).unwrap();
        let errors = tx.iter().zip(&rx).filter(|(a, b)| a != b).count();
        if errors == 0 {
            writeln!(uart, "round {round}: 200 bytes ok").ok();
        } else {
            writeln!(
                uart,
                "round {round}: {errors} mismatches (jumper GPIO10-GPIO9?)"
            )
            .ok();
        }
        round = round.wrapping_add(1);
        delay.delay_ms(1000);
    }
}

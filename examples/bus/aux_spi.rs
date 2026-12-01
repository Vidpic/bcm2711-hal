//! SPI1 (auxiliary SPI) loopback at 1 MHz: jumper MOSI (GPIO20) to MISO
//! (GPIO19). Reports over UART0 (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::aux::{Aux, AuxSpi};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::{self as hal, entry, pac, uart::Uart, uart::UartConfig};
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

    let aux = Aux::new(p.AUX);
    let core = hal::clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
    let spi_pins = (
        pins.gpio21.into_alt4(),
        pins.gpio20.into_alt4(),
        pins.gpio19.into_alt4(),
    );
    let mut spi = AuxSpi::new(aux.spi1, spi_pins, 1.MHz(), MODE_0, core.Hz()).unwrap();
    writeln!(uart, "SPI1 loopback, SCLK {}", spi.frequency()).ok();

    let mut delay = hal::arch_timer::Delay::new();
    let mut round = 0u8;
    loop {
        let mut buf = [0u8; 33];
        for (i, b) in buf.iter_mut().enumerate() {
            *b = (i as u8) ^ round;
        }
        let sent = buf;
        spi.transfer_in_place(&mut buf).unwrap();
        let errors = sent.iter().zip(&buf).filter(|(a, b)| a != b).count();
        writeln!(
            uart,
            "round {round}: {} of {} bytes wrong",
            errors,
            buf.len()
        )
        .ok();
        round = round.wrapping_add(1);
        delay.delay_ms(1000);
    }
}

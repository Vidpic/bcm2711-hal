//! Prints random numbers from the RNG200 on UART0 (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::rng::Rng;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use embedded_hal::delay::DelayNs;
use panic_halt as _;
use rand_core::RngCore;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let mut delay = hal::arch_timer::Delay::new();

    let mut rng = Rng::new(p.RNG);
    loop {
        match Rng::next_u32(&mut rng) {
            Ok(x) => {
                let mut bytes = [0u8; 8];
                rng.fill_bytes(&mut bytes);
                writeln!(uart, "{x:08x}  {bytes:02x?}  resets={}", rng.resets()).unwrap();
            }
            Err(e) => writeln!(uart, "RNG error: {e:?}").unwrap(),
        }
        delay.delay_ms(500);
    }
}

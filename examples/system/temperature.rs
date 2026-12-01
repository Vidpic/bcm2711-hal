//! Prints the SoC temperature once a second, read directly from the AVS
//! monitor and through the firmware mailbox, over UART0 (GPIO14/15,
//! 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::avs::Avs;
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, mailbox, pac};
use core::fmt::Write;
use embedded_hal::delay::DelayNs;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let avs = Avs::new(p.AVS);
    let mut delay = hal::arch_timer::Delay::new();

    writeln!(uart, "\nSoC temperature: AVS sensor vs. firmware").unwrap();
    loop {
        match avs.temperature_millicelsius() {
            Some(t) => write!(uart, "AVS {}.{:03} °C", t / 1000, (t % 1000).abs()).unwrap(),
            None => write!(uart, "AVS invalid ({:#010x})", avs.status()).unwrap(),
        }
        match mailbox::temperature() {
            Ok(t) => writeln!(uart, ", mailbox {}.{:03} °C", t / 1000, t % 1000).unwrap(),
            Err(e) => writeln!(uart, ", mailbox error {e:?}").unwrap(),
        }
        delay.delay_ms(1000);
    }
}

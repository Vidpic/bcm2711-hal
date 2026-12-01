//! Blinks the activity LED (GPIO42 on the CM4 and Pi 4) at 1 Hz.

#![no_std]
#![no_main]

use bcm2711_hal::{self as hal, entry, pac};
use embedded_hal::delay::DelayNs;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut led = pins.gpio42.into_push_pull_output();
    let mut delay = hal::arch_timer::Delay::new();

    loop {
        led.toggle();
        delay.delay_ms(500);
    }
}

//! Fades an LED on GPIO18 (PWM0 channel 0, ALT5; header pin 12 on a Pi 4)
//! up and down with 27 kHz mark-space PWM.

#![no_std]
#![no_main]

use bcm2711_hal::clocks::{ClockId, ClockManager, ClockSource, Mash};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::pwm::{ChannelConfig, Pwm};
use bcm2711_hal::{self as hal, entry, pac};
use embedded_hal::delay::DelayNs;
use embedded_hal::pwm::SetDutyCycle;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut delay = hal::arch_timer::Delay::new();

    // PWM clock: 54 MHz oscillator / 2 = 27 MHz; range 1000 -> 27 kHz.
    let mut cm = ClockManager::new(p.CM);
    cm.enable(
        ClockId::Pwm,
        ClockSource::Oscillator,
        27.MHz(),
        Mash::Integer,
    )
    .unwrap();

    let pwm = Pwm::new(p.PWM0);
    let mut led = pwm.channel0;
    led.configure(ChannelConfig::mark_space(1000));
    let _pin = led.output_to(pins.gpio18.into_alt5());
    led.enable();

    loop {
        for duty in (0..=100).chain((0..100).rev()) {
            led.set_duty_cycle_percent(duty).unwrap();
            delay.delay_ms(10);
        }
    }
}

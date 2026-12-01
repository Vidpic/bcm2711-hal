//! Blinks the power LED of a Pi 4B, Pi 400 or CM4 (firmware expander line
//! `PWR_LED_OFF`, active low, looked up for the running board) and prints the configuration and level of
//! all eight expander lines over UART0 (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::firmware_gpio::{EXPANDER_LINES, ExpanderLine, FirmwareGpio};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, arch_timer, entry, mailbox, pac};
use core::fmt::Write;
use embedded_hal::digital::OutputPin;
use panic_halt as _;

entry!(main);

const NAMES: [&str; 8] = [
    "BT_ON",
    "WL_ON",
    "PWR_LED_OFF",
    "GLOBAL_RESET / ANT1",
    "VDD_SD_IO_SEL",
    "CAM_GPIO / GLOBAL_SHUTDOWN",
    "SD_PWR_ON",
    "SD_OC_N / ANT2 / SHUTDOWN_REQUEST",
];

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    for line in 0..EXPANDER_LINES {
        let gpio = FirmwareGpio::expander(line);
        match (gpio.config(), gpio.read()) {
            (Ok(cfg), Ok(level)) => writeln!(
                uart,
                "{:3} {:20} {} level {} {}",
                gpio.number(),
                NAMES[line as usize],
                if cfg.output { "out" } else { "in " },
                level as u8,
                if cfg.active_low { "(active low)" } else { "" }
            ),
            (Err(e), _) | (_, Err(e)) => {
                writeln!(
                    uart,
                    "{:3} {:20} {e:?}",
                    gpio.number(),
                    NAMES[line as usize]
                )
            }
        }
        .ok();
    }

    let board = mailbox::board();
    writeln!(uart, "board: {board:?}").ok();
    let Some(mut led_off) = board
        .ok()
        .and_then(|b| FirmwareGpio::line(b, ExpanderLine::PwrLedOff))
    else {
        writeln!(uart, "no expander power LED on this board").ok();
        loop {
            arch_timer::wait(arch_timer::Duration::millis(1000));
        }
    };
    if let Err(e) = led_off.set_as_output(false) {
        writeln!(uart, "PWR_LED_OFF as output: {e:?}").ok();
    }
    writeln!(uart, "blinking the power LED").ok();
    loop {
        led_off.set_high().ok();
        arch_timer::wait(arch_timer::Duration::millis(300));
        led_off.set_low().ok();
        arch_timer::wait(arch_timer::Duration::millis(300));
    }
}

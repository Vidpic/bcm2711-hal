//! Prints the reason for the last reset, arms a 2 s watchdog, feeds it five
//! times and then stops feeding, so the board resets. Output on UART0
//! (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::fugit::{ExtU32, RateExtU32};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::watchdog::Watchdog;
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use embedded_hal::delay::DelayNs;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let mut delay = hal::arch_timer::Delay::new();

    let mut wd = Watchdog::new(p.PM);
    let reason = wd.reset_reason();
    writeln!(
        uart,
        "last reset: {} (PM_RSTS={:#x}, partition {}), PM_RSTC at boot {:#x}",
        reason.as_str(),
        reason.0,
        reason.partition(),
        hal::rt::boot_pm_rstc()
    )
    .unwrap();
    let boot = hal::rt::boot_reset_config();
    writeln!(
        uart,
        "PM_RSTC at boot: D={:?} W={:?} S={:?} QRCFG={} FRCFG={} HRCFG={}",
        boot.d(),
        boot.watchdog(),
        boot.s(),
        boot.qrcfg(),
        boot.frcfg(),
        boot.hrcfg()
    )
    .unwrap();
    // [D, W, S] x [Q, F, H]; Q and H double as partition bits.
    writeln!(uart, "PM_RSTS flags [D,W,S]x[Q,F,H]: {:?}", reason.flags()).unwrap();

    wd.start(2000.millis()).unwrap();
    for i in 1..=5 {
        delay.delay_ms(1000);
        wd.feed();
        writeln!(uart, "fed {i}, {} ms left", wd.time_left().to_millis()).unwrap();
    }
    writeln!(uart, "not feeding any more, reset in 2 s").unwrap();
    loop {
        delay.delay_ms(250);
        writeln!(uart, "{} ms left", wd.time_left().to_millis()).unwrap();
    }
}

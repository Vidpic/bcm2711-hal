//! Prints the reset reason and the boot state, then offers a menu on UART0
//! (GPIO14/15, 115200 8N1): reboot, reboot into a partition, tryboot,
//! power off.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::watchdog::Watchdog;
use bcm2711_hal::{self as hal, entry, pac, system, update};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let mut wd = Watchdog::new(p.PM);

    let reason = system::reset_reason(&wd);
    writeln!(
        uart,
        "\nreset reason: {} (PM_RSTS {:#x})",
        reason.as_str(),
        reason.0
    )
    .ok();
    match update::boot_state() {
        Some(s) => writeln!(
            uart,
            "booted from partition {:?}, tryboot {:?}, boot mode {:?}",
            s.partition, s.tryboot, s.boot_mode
        )
        .ok(),
        None => writeln!(uart, "no device tree from the firmware").ok(),
    };
    system::on_shutdown(|| {
        // Quiesce DMA, USB, Ethernet, flush storage here.
    })
    .ok();

    writeln!(
        uart,
        "r = reboot, 2/3 = reboot into partition 2/3, t = tryboot, o = power off"
    )
    .ok();
    loop {
        let Ok(c) = nb::block!(uart.read_byte()) else {
            continue;
        };
        writeln!(uart, "{}", c as char).ok();
        uart.flush();
        match c {
            b'r' => system::reboot(&mut wd),
            b'2' => system::reboot_to_partition(&mut wd, 2),
            b'3' => system::reboot_to_partition(&mut wd, 3),
            b't' => system::tryboot(&mut wd, 0),
            b'o' => system::power_off(&mut wd),
            _ => writeln!(uart, "?").ok().unwrap_or(()),
        }
    }
}

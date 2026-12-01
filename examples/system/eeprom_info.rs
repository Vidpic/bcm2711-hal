//! Reads the bootloader SPI EEPROM (SPI0 on GPIO40-43, read-only): JEDEC
//! ID, build info, update timestamp, section list and the bootloader
//! configuration. Output on UART0 (GPIO14/15, 115200 8N1).
//!
//! On a Pi 4B this takes GPIO40/41 from the analog audio output while it
//! runs.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, eeprom, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let core = hal::clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
    let mut ee = eeprom::open(
        p.SPI0,
        pins.gpio40,
        pins.gpio41,
        pins.gpio42,
        pins.gpio43,
        4.MHz(),
        core.Hz(),
    );

    match ee.jedec_id() {
        Ok(id) => writeln!(
            uart,
            "\nJEDEC {:02x} {:02x} {:02x}, {:?} bytes",
            id.manufacturer,
            id.memory_type,
            id.capacity,
            id.size_bytes()
        )
        .ok(),
        Err(e) => writeln!(uart, "\nJEDEC read failed: {e:?}").ok(),
    };
    let mut vbuf = [0u8; 128];
    match ee.version_info(&mut vbuf) {
        Ok(v) => writeln!(uart, "{v}").ok(),
        Err(e) => writeln!(uart, "no versioninfo: {e:?}").ok(),
    };
    writeln!(uart, "update time: {:?}", ee.update_time()).ok();

    writeln!(uart, "sections:").ok();
    let mut list = [(0u32, 0u32, 0u32, [0u8; 12]); 48];
    let mut n = 0;
    let walk = ee.for_each_section(|s| {
        if n < list.len() {
            list[n] = (s.offset, s.magic, s.length, s.name);
            n += 1;
        }
    });
    for (off, magic, len, name) in &list[..n] {
        let end = name.iter().position(|&c| c == 0).unwrap_or(12);
        let name = core::str::from_utf8(&name[..end]).unwrap_or("?");
        writeln!(uart, "  {off:06x} {magic:08x} {len:7} {name}").ok();
    }
    if let Err(e) = walk {
        writeln!(uart, "walk stopped: {e:?}").ok();
    }

    let mut cbuf = [0u8; 4096];
    match ee.config(&mut cbuf) {
        Ok(c) => writeln!(uart, "bootconf.txt:\n{c}").ok(),
        Err(e) => writeln!(uart, "no bootconf.txt: {e:?}").ok(),
    };
    drop(ee);
    eeprom::release_pins();
    loop {
        hal::arch::wfe();
    }
}

//! Lists the root directory of the first FAT partition on the EMMC2 card
//! (the boot partition when booted from SD or eMMC) with `embedded-sdmmc`.
//! Output on UART0 (GPIO14/15, 115200 8N1).
//!
//! Build with `--features embedded-sdmmc`.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::sdhci::{Config, Sdhci, SdhciBlockDevice};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use core::ops::ControlFlow;
use embedded_sdmmc::{TimeSource, Timestamp, VolumeIdx, VolumeManager};
use panic_halt as _;

entry!(main);

/// No RTC: every file gets the same timestamp.
struct FixedTime;

impl TimeSource for FixedTime {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp::from_calendar(2026, 1, 1, 0, 0, 0).unwrap()
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "\nFAT on EMMC2").unwrap();

    let mut sd = Sdhci::new(p.EMMC2, Config::default()).unwrap();
    match sd.init_card() {
        Ok(card) => writeln!(uart, "card: {} blocks", card.num_blocks).unwrap(),
        Err(e) => {
            writeln!(uart, "card init failed: {e:?}").unwrap();
            park()
        }
    }

    let volumes: VolumeManager<_, _, 4, 4, 1> =
        VolumeManager::new(SdhciBlockDevice::new(sd), FixedTime);
    let volume = match volumes.open_volume(VolumeIdx(0)) {
        Ok(v) => v,
        Err(e) => {
            writeln!(uart, "no FAT volume: {e:?}").unwrap();
            park()
        }
    };
    let root = volume.open_root_dir().unwrap();
    writeln!(uart, "root directory:").unwrap();
    let result = root.iterate_dir(|entry| {
        let kind = if entry.attributes.is_directory() {
            "<DIR>"
        } else {
            ""
        };
        let _ = writeln!(uart, "  {:12} {:>10} {}", entry.name, entry.size, kind);
        ControlFlow::Continue(())
    });
    if let Err(e) = result {
        writeln!(uart, "listing failed: {e:?}").unwrap();
    }
    writeln!(uart, "done").unwrap();
    park()
}

fn park() -> ! {
    loop {
        hal::arch::wfe();
    }
}

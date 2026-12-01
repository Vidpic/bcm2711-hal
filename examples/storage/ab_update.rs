//! A/B update state on the SD card / eMMC: reads `autoboot.txt` from the
//! first FAT partition, shows which slot is running and whether this is a
//! trial boot, and confirms a trial boot if `CONFIRM` is set. Never writes
//! OS images. Output on UART0 (GPIO14/15, 115200 8N1).
//!
//! Build with `--features embedded-sdmmc`.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::sdhci::{Config, Sdhci, SdhciBlockDevice};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac, update};
use core::fmt::Write;
use embedded_sdmmc::{TimeSource, Timestamp, VolumeIdx, VolumeManager};
use panic_halt as _;

entry!(main);

/// Commit a trial boot when it is one (rewrites autoboot.txt).
const CONFIRM: bool = false;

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

    let state = update::boot_state().unwrap_or_default();
    writeln!(uart, "\nboot state: {state:?}").ok();

    let mut sd = Sdhci::new(p.EMMC2, Config::default()).unwrap();
    if let Err(e) = sd.init_card() {
        writeln!(uart, "card init failed: {e:?}").ok();
        park();
    }
    let volumes: VolumeManager<_, _, 4, 4, 1> =
        VolumeManager::new(SdhciBlockDevice::new(sd), FixedTime);
    let Ok(volume) = volumes.open_volume(VolumeIdx(0)) else {
        writeln!(uart, "no FAT volume").ok();
        park();
    };
    let mut root = volume.open_root_dir().unwrap();

    match update::read_autoboot(&mut root) {
        Ok(cfg) => {
            writeln!(uart, "autoboot.txt: {cfg:?}").ok();
            if state.is_trial_of(&cfg) {
                writeln!(uart, "trial boot of the new slot").ok();
                if CONFIRM {
                    match update::confirm(&mut root) {
                        Ok(new) => writeln!(uart, "confirmed: {new:?}").ok(),
                        Err(e) => writeln!(uart, "confirm failed: {e:?}").ok(),
                    };
                }
            } else {
                writeln!(uart, "normal boot").ok();
            }
        }
        Err(e) => {
            writeln!(uart, "no autoboot.txt ({e:?}): not an A/B layout").ok();
        }
    }
    park()
}

fn park() -> ! {
    loop {
        hal::arch::wfe();
    }
}

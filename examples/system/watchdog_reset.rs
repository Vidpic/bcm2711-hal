//! Watchdog test with a real reset, over two boots. Output on UART0
//! (GPIO14, 115200 8N1) as `PASS|FAIL|INFO` lines and a `SUMMARY`, so
//! `just hwtest watchdog_reset` judges it.
//!
//! First boot (no watchdog reset recorded): the watchdog runs with a 2 s
//! timeout and is fed for 5 s (no reset may happen), then feeding stops
//! and the chip must reset within the timeout. A marker word goes into the
//! non-cacheable `.dma` section first.
//!
//! Second boot: the reset must have come from the watchdog. The PM_RSTS
//! register is cleared by the firmware, so the evidence is the value the
//! bootloader passes in the device tree (`/chosen/bootloader/rsts`); the
//! register itself and the RAM marker are reported too.
//!
//! Needs a way back after the reset: USB boot with rpiboot running (as
//! `just hwtest` does), or an SD/eMMC with this image.

#![no_std]
#![no_main]
#![allow(clippy::deref_addrof)]

use bcm2711_hal::fugit::{MillisDurationU32, RateExtU32};
use bcm2711_hal::uart::{NoPin, Uart, UartConfig};
use bcm2711_hal::watchdog::{ResetReason, Watchdog};
use bcm2711_hal::{self as hal, arch_timer, entry, pac, update};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

const MARKER: u32 = 0x5744_5431; // "WDT1"

/// Survives the reset only if the RAM keeps its contents.
#[unsafe(link_section = ".dma")]
static mut RAM_MARKER: [u32; 2] = [0; 2];

/// PM_RSTS as the bootloader saw it, from the device tree.
fn dt_rsts() -> Option<u32> {
    update::boot_state()?.rsts
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut u = Uart::new(
        p.UART0,
        (pins.gpio14.into_alt0(), NoPin),
        UartConfig::default(),
        48.MHz(),
    )
    .unwrap();
    let mut wd = Watchdog::new(p.PM);
    let reg = wd.reset_reason();
    let dt = dt_rsts();
    // SAFETY: only this function touches the marker.
    let marker = unsafe { &mut *(&raw mut RAM_MARKER) };
    let ram_kept = marker[0] == MARKER;
    let _ = writeln!(
        u,
        "\nbcm2711-hal watchdog_reset {}",
        env!("CARGO_PKG_VERSION")
    );
    let _ = writeln!(
        u,
        "INFO reset: PM_RSTS register {:#010x} ({}), RAM marker {}",
        reg.0,
        reg.as_str(),
        if ram_kept { "kept" } else { "not kept" }
    );
    match dt {
        Some(v) => {
            let _ = writeln!(
                u,
                "INFO reset: device tree rsts {v:#010x} ({})",
                ResetReason(v).as_str()
            );
        }
        None => {
            let _ = writeln!(u, "INFO reset: no rsts in the device tree");
        }
    }

    let by_watchdog = dt.is_some_and(|v| ResetReason(v).watchdog()) || reg.watchdog();
    if by_watchdog {
        // Second boot.
        let _ = writeln!(
            u,
            "PASS watchdog.reset: the chip was reset by the watchdog (evidence: {})",
            if dt.is_some_and(|v| ResetReason(v).watchdog()) {
                "device tree rsts"
            } else {
                "PM_RSTS register"
            }
        );
        let _ = writeln!(
            u,
            "INFO watchdog.ram: the marker written before the reset was {}",
            if ram_kept { "still in RAM" } else { "gone" }
        );
        marker[0] = 0;
        let _ = writeln!(u, "SUMMARY: 1 passed, 0 failed");
        loop {
            hal::arch::wfe();
        }
    }

    // First boot.
    marker[0] = MARKER;
    marker[1] = 0;
    let timeout = MillisDurationU32::millis(2000);
    if let Err(e) = wd.start(timeout) {
        let _ = writeln!(u, "FAIL watchdog.start: {e:?}\nSUMMARY: 0 passed, 1 failed");
        loop {
            hal::arch::wfe();
        }
    }
    let _ = writeln!(
        u,
        "INFO watchdog: started, 2000 ms timeout; feeding for 5 s"
    );
    let start = arch_timer::now();
    let mut min_left = u32::MAX;
    while arch_timer::now() - start < arch_timer::Duration::millis(5000) {
        min_left = min_left.min(wd.time_left().to_millis());
        wd.feed();
        arch_timer::wait(arch_timer::Duration::millis(500));
    }
    let _ = writeln!(
        u,
        "PASS watchdog.feed: no reset in 5 s of feeding every 500 ms (lowest time left {min_left} ms)"
    );
    let _ = writeln!(
        u,
        "INFO watchdog: feeding stopped, expecting a reset within 2 s"
    );
    u.flush();
    let stop = arch_timer::now();
    while arch_timer::now() - stop < arch_timer::Duration::millis(4000) {
        core::hint::spin_loop();
    }
    wd.stop();
    let _ = writeln!(
        u,
        "FAIL watchdog.reset: still running 4 s after the last feed (time left {} ms)\nSUMMARY: 1 passed, 1 failed",
        wd.time_left().to_millis()
    );
    loop {
        hal::arch::wfe();
    }
}

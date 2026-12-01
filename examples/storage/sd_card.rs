//! Initialises the card on EMMC2 (the SD slot of a Pi 4B / CM4 Lite
//! carrier, or the eMMC of a CM4), prints what it found over UART0
//! (GPIO14/15, 115200 8N1) and the MBR partition table of block 0.
//!
//! Reads only. Set `WRITE_TEST` to write and read back one block near the
//! end of the card — this destroys whatever is stored there.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::sdhci::{BLOCK_LEN, Config, Sdhci};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, arch_timer, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

/// Writes one block at `num_blocks - 2048` and reads it back. Destructive.
const WRITE_TEST: bool = false;

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "\nSD/eMMC on EMMC2").unwrap();

    let mut sd = match Sdhci::new(p.EMMC2, Config::default()) {
        Ok(sd) => sd,
        Err(e) => halt(&mut uart, "host init", e),
    };
    writeln!(
        uart,
        "controller: SDHCI spec {}, base clock {} Hz",
        sd.spec_version(),
        sd.base_clock().raw()
    )
    .unwrap();

    let card = match sd.init_card() {
        Ok(c) => c,
        Err(e) => halt(&mut uart, "card init", e),
    };
    writeln!(uart, "card: {:?}, RCA {:#06x}", card.kind, card.rca).unwrap();
    writeln!(
        uart,
        "  {} (MID {:#04x}, OEM {:?}), rev {:#04x}, serial {:#010x}, made {}-{:02}",
        card.cid.name_str(),
        card.cid.manufacturer,
        core::str::from_utf8(&card.cid.oem).unwrap_or("?"),
        card.cid.revision,
        card.cid.serial,
        card.cid.year,
        card.cid.month
    )
    .unwrap();
    writeln!(
        uart,
        "  {} blocks ({} MiB), {}-bit bus at {} Hz{}",
        card.num_blocks,
        card.capacity_bytes() >> 20,
        card.bus_width.lines(),
        card.frequency.raw(),
        if card.high_speed { ", high speed" } else { "" }
    )
    .unwrap();

    let mut block = [[0u8; BLOCK_LEN]; 1];
    let t = arch_timer::now();
    if let Err(e) = sd.read_blocks(0, &mut block) {
        halt(&mut uart, "read block 0", e);
    }
    writeln!(
        uart,
        "block 0 read in {} us",
        (arch_timer::now() - t).to_micros()
    )
    .unwrap();
    let mbr = &block[0];
    if mbr[510] == 0x55 && mbr[511] == 0xAA {
        writeln!(uart, "MBR partitions:").unwrap();
        for i in 0..4 {
            let e = &mbr[446 + 16 * i..446 + 16 * (i + 1)];
            let kind = e[4];
            if kind == 0 {
                continue;
            }
            let start = u32::from_le_bytes([e[8], e[9], e[10], e[11]]);
            let len = u32::from_le_bytes([e[12], e[13], e[14], e[15]]);
            writeln!(
                uart,
                "  {}: type {:#04x}{}, start {}, {} blocks ({} MiB)",
                i + 1,
                kind,
                if e[0] & 0x80 != 0 { " (active)" } else { "" },
                start,
                len,
                len >> 11
            )
            .unwrap();
        }
    } else {
        writeln!(uart, "no MBR signature in block 0").unwrap();
    }

    // Read speed: 1 MiB in 64-block chunks from the start of the card.
    let mut chunk = [[0u8; BLOCK_LEN]; 64];
    let t = arch_timer::now();
    for n in 0..32u64 {
        if let Err(e) = sd.read_blocks(n * 64, &mut chunk) {
            halt(&mut uart, "read 1 MiB", e);
        }
    }
    let us = (arch_timer::now() - t).to_micros().max(1);
    writeln!(
        uart,
        "read 1 MiB in {} ms ({} KiB/s)",
        us / 1000,
        1024 * 1_000_000 / us
    )
    .unwrap();

    if WRITE_TEST {
        let target = card.num_blocks - 2048;
        let mut pattern = [[0u8; BLOCK_LEN]; 1];
        for (i, b) in pattern[0].iter_mut().enumerate() {
            *b = (i as u8) ^ 0x5A;
        }
        let mut back = [[0u8; BLOCK_LEN]; 1];
        let result = sd
            .write_blocks(target, &pattern)
            .and_then(|_| sd.read_blocks(target, &mut back));
        match result {
            Ok(()) if back == pattern => writeln!(uart, "write test at {target}: OK").unwrap(),
            Ok(()) => writeln!(uart, "write test at {target}: MISMATCH").unwrap(),
            Err(e) => writeln!(uart, "write test at {target}: {e:?}").unwrap(),
        }
    }

    writeln!(uart, "done").unwrap();
    loop {
        hal::arch::wfe();
    }
}

fn halt(uart: &mut impl Write, what: &str, e: hal::sdhci::Error) -> ! {
    writeln!(uart, "{what} failed: {e:?}").unwrap();
    loop {
        hal::arch::wfe();
    }
}

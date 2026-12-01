//! USB 3 host through PCIe (`--features xhci`): brings up PCIe, finds the
//! xHCI controller (the Pi 4B's VL805, or an xHCI card in a CM4 carrier's
//! slot), attaches every device on its root ports and hubs and lists them
//! on UART0 (GPIO14/15, 115200). For the first mass-storage device it also
//! reads the capacity and block 0 (reads only).
//!
//! Also shows the controller's MSI-X/MSI capability and, when it has one,
//! counts interrupts through `pcie::msi` while enumerating.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::interrupt;
use bcm2711_hal::pcie::{self, Config, Pcie};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::xhci::{Xhci, msd::MassStorage};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};
use panic_halt as _;

entry!(main);

static MSIS: AtomicU32 = AtomicU32::new(0);

fn on_msi() {
    MSIS.fetch_add(1, Ordering::Relaxed);
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    writeln!(uart, "\r\nxhci_scan\r").ok();
    let mut pcie = match Pcie::new(p.PCIE, Config::default()) {
        Ok(pcie) => pcie,
        Err(e) => fail(&mut uart, "PCIe", e),
    };
    let mut fns = [None; 16];
    let n = pcie.enumerate(&mut fns).unwrap_or(0);
    let Some(ctl) = fns[..n]
        .iter()
        .flatten()
        .find(|d| d.class == pcie::PCI_CLASS_SERIAL_USB_XHCI)
        .copied()
    else {
        writeln!(uart, "no xHCI controller among {n} PCIe function(s)\r").ok();
        done(&mut uart)
    };
    writeln!(
        uart,
        "xHCI {:04x}:{:04x} at {}\r",
        ctl.vendor, ctl.device, ctl.bdf
    )
    .ok();
    // Loads the VL805 firmware first where needed (Pi 4B, Pi 400).
    let mut xhci = match Xhci::from_pcie(&pcie, &ctl) {
        Ok(x) => x,
        Err(e) => fail(&mut uart, "xHCI", e),
    };
    if ctl.is_vl805()
        && let Ok(Some(rev)) = pcie.vl805_firmware_revision(ctl.bdf)
    {
        writeln!(uart, "VL805 firmware {rev:#x}\r").ok();
    }

    // MSI: count the controller's interrupts while enumerating.
    interrupt::init();
    pcie.enable_msi();
    pcie::msi::enable();
    pcie::msi::register(0, on_msi);
    let msi = match pcie.msix_table_size(&ctl) {
        Ok(Some(entries)) => {
            writeln!(uart, "MSI-X, {entries} entries\r").ok();
            pcie.configure_msix(&ctl, 0, 0)
        }
        _ => pcie.configure_msi(ctl.bdf, 0),
    };
    if let Err(e) = msi {
        writeln!(uart, "MSI not used: {e:?}\r").ok();
    }
    interrupt::enable_irqs();
    xhci.enable_interrupts(msi.is_ok());
    writeln!(
        uart,
        "xHCI {:x}.{:02x}, {} ports, {} slots\r",
        xhci.version() >> 8,
        xhci.version() & 0xFF,
        xhci.num_ports(),
        xhci.num_slots()
    )
    .ok();
    for port in 1..=xhci.num_ports() {
        if let Ok(s) = xhci.port_status(port) {
            writeln!(
                uart,
                "  port {port}: {:#010x} connected {} enabled {} speed {:?}\r",
                s.raw,
                s.connected(),
                s.enabled(),
                s.speed()
            )
            .ok();
        }
    }
    // Let devices finish connecting (debounce) before attaching.
    hal::arch_timer::wait(hal::arch_timer::Duration::millis(200));

    let mut usb = [const { None }; 8];
    let found = match xhci.attach_all(&mut usb) {
        Ok(n) => n,
        Err(e) => fail(&mut uart, "attach", e),
    };
    writeln!(uart, "{found} USB device(s):\r").ok();
    for d in usb[..found].iter().flatten() {
        let dd = d.device_descriptor();
        let t = d.topology();
        let mut name = [0u16; 64];
        let len = xhci
            .string_descriptor(d, dd.product_index, &mut name)
            .unwrap_or(0);
        write!(
            uart,
            "  slot {} port {} route {:#x} {:?} {:04x}:{:04x} class {:02x}{} \"",
            d.slot(),
            t.root_port,
            t.route,
            d.speed(),
            dd.vendor_id,
            dd.product_id,
            dd.class,
            if d.is_hub() { " (hub)" } else { "" }
        )
        .ok();
        for c in char::decode_utf16(name[..len].iter().copied()) {
            uart.write_char(c.unwrap_or('?')).ok();
        }
        writeln!(uart, "\"\r").ok();
    }

    for d in usb[..found].iter().flatten() {
        let Some(mut ms) = MassStorage::find(d) else {
            continue;
        };
        writeln!(uart, "mass storage on slot {}:\r", d.slot()).ok();
        for _ in 0..5 {
            if ms.test_unit_ready(&mut xhci, d).unwrap_or(false) {
                break;
            }
            hal::arch_timer::wait(hal::arch_timer::Duration::millis(200));
        }
        match ms.read_capacity(&mut xhci, d) {
            Ok((last, bs)) => {
                let mib = ((last as u64 + 1) * bs as u64) >> 20;
                writeln!(
                    uart,
                    "  {} blocks of {bs} bytes ({mib} MiB)\r",
                    last as u64 + 1
                )
                .ok();
                let mut block = [0u8; 512];
                if bs == 512 {
                    match ms.read_blocks(&mut xhci, d, 0, bs, &mut block) {
                        Ok(()) => writeln!(
                            uart,
                            "  block 0 signature {:02x}{:02x}\r",
                            block[510], block[511]
                        )
                        .ok(),
                        Err(e) => writeln!(uart, "  read failed: {e:?}\r").ok(),
                    };
                }
            }
            Err(e) => {
                writeln!(uart, "  READ CAPACITY failed: {e:?}\r").ok();
            }
        }
        break;
    }
    writeln!(uart, "MSIs taken: {}\r", MSIS.load(Ordering::Relaxed)).ok();
    done(&mut uart)
}

fn fail(uart: &mut impl Write, what: &str, e: impl core::fmt::Debug) -> ! {
    writeln!(uart, "FAIL {what}: {e:?}\r").ok();
    done(uart)
}

fn done(uart: &mut impl Write) -> ! {
    writeln!(uart, "DONE\r").ok();
    loop {
        hal::arch::wfe();
    }
}

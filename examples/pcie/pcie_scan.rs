//! Brings up PCIe, prints the link, enumerates the bus and lists the
//! devices with their BARs over UART0 (GPIO14/15, 115200 8N1).
//!
//! On a Pi 4B this finds the VL805 USB 3 controller: the example asks the
//! firmware to load its firmware and prints the xHCI capability registers.
//! On a CM4 it shows whatever the carrier board has on the PCIe slot; for
//! an NVMe SSD it also reads the controller's version, capability and
//! status registers through BAR 0 (reads only, the SSD is not touched
//! otherwise).

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::pcie::{self, Config, Pcie};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    writeln!(uart, "\nPCIe bring-up").unwrap();
    let mut pcie = match Pcie::new(p.PCIE, Config::default()) {
        Ok(pcie) => pcie,
        Err(e) => {
            writeln!(uart, "PCIe failed: {e:?}").unwrap();
            park();
        }
    };
    let link = pcie.link();
    writeln!(
        uart,
        "controller rev {:#06x}, link up: {} x{}{}",
        pcie.revision(),
        link.speed.as_str(),
        link.width,
        if link.ssc { " (SSC)" } else { "" }
    )
    .unwrap();

    let mut devices = [None; 16];
    let n = match pcie.enumerate(&mut devices) {
        Ok(n) => n,
        Err(e) => {
            writeln!(uart, "enumeration failed: {e:?}").unwrap();
            park();
        }
    };
    writeln!(uart, "{n} function(s):").unwrap();
    for d in devices[..n].iter().flatten() {
        writeln!(
            uart,
            "  {} {:04x}:{:04x} class {:06x} rev {:02x}{}",
            d.bdf,
            d.vendor,
            d.device,
            d.class,
            d.revision,
            if d.is_bridge() { " (bridge)" } else { "" }
        )
        .unwrap();
        for bar in d.bars.iter().flatten() {
            if bar.io {
                writeln!(
                    uart,
                    "    BAR{} I/O, {} bytes (not assigned)",
                    bar.index, bar.size
                )
                .unwrap();
            } else {
                writeln!(
                    uart,
                    "    BAR{} mem{}{} {:#x} bytes at PCI {:#x} = CPU {:#x}",
                    bar.index,
                    if bar.is_64bit { "64" } else { "32" },
                    if bar.prefetchable { " pref" } else { "" },
                    bar.size,
                    bar.pci_address,
                    bar.cpu_address
                )
                .unwrap();
            }
        }

        if d.is_vl805() {
            match pcie.vl805_init(d) {
                Ok(rev) => writeln!(uart, "    VL805 firmware revision {rev:#x}").unwrap(),
                Err(e) => writeln!(uart, "    VL805 init failed: {e:?}").unwrap(),
            }
        }
        if d.class == pcie::PCI_CLASS_SERIAL_USB_XHCI
            && let Some(bar) = d.bars[0].filter(|b| !b.io && b.cpu_address != 0)
        {
            // SAFETY: BAR 0 was just assigned and is mapped as device
            // memory by Pcie::new.
            let cap = |off: u64| unsafe {
                core::ptr::read_volatile((bar.cpu_address + off) as *const u32)
            };
            let v = cap(0);
            let hcs1 = cap(4);
            writeln!(
                    uart,
                    "    xHCI: CAPLENGTH {:#x}, HCIVERSION {:x}.{:02x}, {} slots, {} ports, HCSPARAMS2 {:#010x}",
                    v & 0xFF,
                    v >> 24,
                    (v >> 16) & 0xFF,
                    hcs1 & 0xFF,
                    hcs1 >> 24,
                    cap(8)
                )
                .unwrap();
        }
        if d.class == PCI_CLASS_STORAGE_NVME
            && let Some(bar) = d.bars[0].filter(|b| !b.io && b.cpu_address != 0)
        {
            // SAFETY: BAR 0 was just assigned and is mapped as device
            // memory by Pcie::new; only registers are read.
            let reg = |off: u64| unsafe {
                core::ptr::read_volatile((bar.cpu_address + off) as *const u32)
            };
            let cap = reg(0) as u64 | (reg(4) as u64) << 32;
            let vs = reg(0x08);
            let csts = reg(0x1C);
            writeln!(
                    uart,
                    "    NVMe {}.{}.{}: max queue entries {}, timeout {} ms, doorbell stride {} B, CSTS {:#x} (ready {})",
                    vs >> 16,
                    (vs >> 8) & 0xFF,
                    vs & 0xFF,
                    (cap & 0xFFFF) + 1,
                    ((cap >> 24) & 0xFF) * 500,
                    4u32 << ((cap >> 32) & 0xF),
                    csts,
                    csts & 1
                )
                .unwrap();
        }
    }
    park()
}

/// PCI class code of NVMe controllers (mass storage, NVM, NVMe).
const PCI_CLASS_STORAGE_NVME: u32 = 0x01_08_02;

fn park() -> ! {
    loop {
        hal::arch::wfe();
    }
}

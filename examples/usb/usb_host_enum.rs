//! USB host on the DWC2 port: waits for a device, enumerates it and prints
//! its descriptors on UART0 (GPIO14 TX, 115200 8N1). A USB flash drive gets
//! a SCSI READ CAPACITY; a boot keyboard is switched to the boot protocol
//! and its key reports are printed.
//!
//! Needs host-mode wiring (see `usb_host` docs: 5 V on the port, `otg_mode`
//! left at 0). Build with `--features usb-host`. Untested on hardware.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::usb_host::{Descriptor, EndpointType, SetupPacket, UsbHost, msd::MassStorage};
use bcm2711_hal::{self as hal, arch_timer, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "\nDWC2 USB host").unwrap();

    let mut host = match UsbHost::new(p.USB) {
        Ok(h) => h,
        Err(e) => {
            writeln!(uart, "init failed: {e:?}").unwrap();
            halt()
        }
    };
    writeln!(
        uart,
        "{} host channels, waiting for a device",
        host.num_channels()
    )
    .unwrap();

    let speed = loop {
        match host.wait_for_device(arch_timer::Duration::secs(5)) {
            Ok(s) => break s,
            Err(e) => writeln!(uart, "  {e:?} (HPRT0 {:#010x})", host.port_status()).unwrap(),
        }
    };
    writeln!(uart, "device connected, {speed:?} speed").unwrap();

    let mut dev = match host.enumerate(speed) {
        Ok(d) => d,
        Err(e) => {
            writeln!(uart, "enumeration failed: {e:?}").unwrap();
            halt()
        }
    };
    let d = *dev.device_descriptor();
    writeln!(
        uart,
        "  USB {:x}.{:02x}  {:04x}:{:04x}  class {:02x}/{:02x}/{:02x}  ep0 {} bytes  {} configuration(s)",
        d.usb_version >> 8,
        d.usb_version & 0xFF,
        d.vendor_id,
        d.product_id,
        d.class,
        d.subclass,
        d.protocol,
        d.max_packet_size0,
        d.num_configurations
    )
    .unwrap();
    for (label, index) in [
        ("manufacturer", d.manufacturer_index),
        ("product", d.product_index),
        ("serial", d.serial_index),
    ] {
        let mut units = [0u16; 64];
        if let Ok(n) = host.string_descriptor(&mut dev, index, &mut units)
            && n > 0
        {
            write!(uart, "  {label}: ").unwrap();
            for c in char::decode_utf16(units[..n].iter().copied()) {
                uart.write_char(c.unwrap_or('?')).unwrap();
            }
            writeln!(uart).unwrap();
        }
    }

    let mut keyboard = None;
    for desc in dev.descriptors() {
        match desc {
            Descriptor::Interface(i) => {
                writeln!(
                    uart,
                    "  interface {} alt {}: class {:02x}/{:02x}/{:02x}, {} endpoint(s)",
                    i.number, i.alternate, i.class, i.subclass, i.protocol, i.num_endpoints
                )
                .unwrap();
                if i.class == 3 && i.subclass == 1 && i.protocol == 1 {
                    keyboard = Some((i.number, None));
                }
            }
            Descriptor::Endpoint(e) => {
                writeln!(
                    uart,
                    "    endpoint {:#04x} {:?}, {} bytes, interval {}",
                    e.address, e.kind, e.max_packet_size, e.interval
                )
                .unwrap();
                if let Some((n, None)) = keyboard
                    && e.kind == EndpointType::Interrupt
                    && e.is_in()
                {
                    keyboard = Some((n, Some(e)));
                }
            }
            Descriptor::Other(t, raw) => {
                writeln!(uart, "    descriptor {t:#04x}, {} bytes", raw.len()).unwrap()
            }
        }
    }

    if let Some(mut storage) = MassStorage::find(&dev) {
        match storage.read_capacity(&mut host, &mut dev) {
            Ok((last, block)) => {
                let mib = (last as u64 + 1) * block as u64 / (1024 * 1024);
                writeln!(
                    uart,
                    "mass storage: {} blocks of {block} bytes ({mib} MiB)",
                    last as u64 + 1
                )
                .unwrap()
            }
            Err(e) => writeln!(uart, "mass storage: READ CAPACITY failed: {e:?}").unwrap(),
        }
    }

    if let Some((iface, Some(ep))) = keyboard {
        // SET_PROTOCOL(boot) on the keyboard interface (HID 1.11, 7.2.6).
        let set_boot = SetupPacket {
            request_type: 0x21,
            request: 0x0B,
            value: 0,
            index: iface as u16,
            length: 0,
        };
        let _ = host.control_out(&mut dev, set_boot, &[]);
        writeln!(uart, "keyboard: printing boot reports").unwrap();
        let mut last = [0u8; 8];
        loop {
            let mut report = [0u8; 8];
            match host.interrupt_in(&mut dev, &ep, &mut report) {
                Ok(n) if n > 0 && report != last => {
                    writeln!(
                        uart,
                        "  modifiers {:02x} keys {:02x?}",
                        report[0],
                        &report[2..n.max(2)]
                    )
                    .unwrap();
                    last = report;
                }
                Ok(_) | Err(hal::usb_host::Error::Nak) => {}
                Err(e) => {
                    writeln!(uart, "  {e:?}").unwrap();
                    halt()
                }
            }
            arch_timer::wait(arch_timer::Duration::millis(ep.interval.max(1) as u64));
        }
    }
    halt()
}

fn halt() -> ! {
    loop {
        hal::arch::wfe();
    }
}

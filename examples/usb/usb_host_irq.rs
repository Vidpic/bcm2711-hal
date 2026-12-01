//! Interrupt-driven USB host: sleeps in `wfi` and reacts to USB
//! interrupts. On connect it enumerates the device; a HID boot keyboard is
//! polled through its interrupt endpoint (reports are printed as the
//! handler completes them), a USB flash drive gets READ CAPACITY.
//! Disconnect and re-plug are handled. Output on UART0 (GPIO14, 115200).
//!
//! Build with `--features usb-host`. Needs `otg_mode=0` and 5 V on the
//! port, see `usb_host`. Untested on hardware.

#![no_std]
#![no_main]

use bcm2711_hal::arch_timer::{self, Duration};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::usb_host::{
    Descriptor, Device, EndpointDescriptor, EndpointType, PortEvent, SetupPacket, TransferHandle,
    UsbHost, msd::MassStorage,
};
use bcm2711_hal::{self as hal, entry, interrupt, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

/// A boot keyboard being polled.
struct Keyboard {
    ep: EndpointDescriptor,
    pending: TransferHandle,
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "\nusb_host_irq: interrupt-driven DWC2 host").unwrap();

    interrupt::init();
    let mut host = match UsbHost::new(p.USB) {
        Ok(h) => h,
        Err(e) => {
            writeln!(uart, "host init failed: {e:?}").unwrap();
            loop {
                hal::arch::wfe();
            }
        }
    };
    host.register_interrupt();
    interrupt::enable_irqs();
    writeln!(
        uart,
        "{} host channels, waiting for a device",
        host.num_channels()
    )
    .unwrap();

    let mut dev: Option<Device> = None;
    let mut kbd: Option<Keyboard> = None;
    // A device plugged in before start produces no connect change.
    let mut attach = host.is_connected();

    loop {
        while let Some(ev) = host.take_event() {
            writeln!(uart, "event: {ev:?}").unwrap();
            match ev {
                PortEvent::Connected => attach = true,
                PortEvent::Disconnected => {
                    dev = None;
                    kbd = None;
                }
                _ => {}
            }
        }

        if attach {
            attach = false;
            // Debounce, then reset: thread context (100 ms + 50 ms).
            arch_timer::wait(Duration::millis(100));
            match host.reset_port().and_then(|speed| host.enumerate(speed)) {
                Ok(mut d) => {
                    let desc = *d.device_descriptor();
                    writeln!(
                        uart,
                        "device {:04x}:{:04x} at {:?} speed",
                        desc.vendor_id,
                        desc.product_id,
                        d.speed()
                    )
                    .unwrap();
                    kbd = start_keyboard(&mut host, &mut d, &mut uart);
                    if kbd.is_none()
                        && let Some(mut m) = MassStorage::find(&d)
                    {
                        match m.read_capacity(&mut host, &mut d) {
                            Ok((last, size)) => writeln!(
                                uart,
                                "mass storage: {} blocks of {} bytes",
                                last as u64 + 1,
                                size
                            )
                            .unwrap(),
                            Err(e) => writeln!(uart, "READ CAPACITY: {e:?}").unwrap(),
                        }
                    }
                    dev = Some(d);
                }
                Err(e) => writeln!(uart, "enumeration failed: {e:?}").unwrap(),
            }
        }

        if let (Some(k), Some(d)) = (kbd.as_mut(), dev.as_mut()) {
            let mut report = [0u8; 8];
            if let Some(r) = host.finish(k.pending, d, &mut report) {
                match r {
                    Ok(n) => writeln!(uart, "keys: {:02x?}", &report[..n]).unwrap(),
                    Err(e) => writeln!(uart, "keyboard: {e:?}").unwrap(),
                }
                match host.submit_interrupt_in(d, &k.ep, 8) {
                    Ok(h) => k.pending = h,
                    Err(_) => kbd = None,
                }
            }
        }

        // Sleep until the next interrupt (USB port, channel, SOF while the
        // keyboard endpoint waits for its frame).
        hal::arch::wfi();
    }
}

/// Puts a HID boot keyboard (class 3, subclass 1, protocol 1) into the boot
/// protocol and starts polling its interrupt IN endpoint.
fn start_keyboard(host: &mut UsbHost, dev: &mut Device, uart: &mut impl Write) -> Option<Keyboard> {
    let mut iface = None;
    let mut ep = None;
    for d in dev.descriptors() {
        match d {
            Descriptor::Interface(i) => {
                if ep.is_some() {
                    break;
                }
                iface = (i.class == 3 && i.subclass == 1 && i.protocol == 1).then_some(i.number);
            }
            Descriptor::Endpoint(e)
                if iface.is_some() && e.kind == EndpointType::Interrupt && e.is_in() =>
            {
                ep = Some(e);
            }
            _ => {}
        }
    }
    let (iface, ep) = (iface?, ep?);
    // SET_PROTOCOL(boot) to the interface.
    let set_protocol = SetupPacket {
        request_type: 0x21,
        request: 0x0B,
        value: 0,
        index: iface as u16,
        length: 0,
    };
    if let Err(e) = host.control_out(dev, set_protocol, &[]) {
        writeln!(uart, "SET_PROTOCOL: {e:?}").ok();
    }
    let pending = host.submit_interrupt_in(dev, &ep, 8).ok()?;
    writeln!(
        uart,
        "boot keyboard on endpoint {:#04x}, interval {}",
        ep.address, ep.interval
    )
    .ok();
    Some(Keyboard { ep, pending })
}

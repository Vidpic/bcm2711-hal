//! Two USB CDC-ACM serial ports in one device (composite, with interface
//! association descriptors): port A echoes in upper case, port B in lower
//! case. Six endpoints besides EP0 would not fit the old four-endpoint
//! limit; this one uses EP0 + 2 x (interrupt IN, bulk IN, bulk OUT).
//!
//! Shows up as two /dev/ttyACM* on Linux. Build with `--features usb`.

#![no_std]
#![no_main]

use bcm2711_hal::usb::{Usb, UsbBus};
use bcm2711_hal::{self as hal, entry, pac};
use panic_halt as _;
use usb_device::UsbError;
use usb_device::bus::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbVidPid};
use usbd_serial::SerialPort;

entry!(main);

static mut EP_MEMORY: [u32; 1024] = [0; 1024];
static mut BUS: Option<UsbBusAllocator<UsbBus>> = None;

type Port = SerialPort<'static, UsbBus>;

/// Echoes what `port` received, converted by `f`. Applies back-pressure:
/// while the IN buffer is full, both ports stay polled.
fn echo(
    device: &mut UsbDevice<'static, UsbBus>,
    port: &mut Port,
    other: &mut Port,
    f: fn(&mut [u8]),
) {
    let mut buf = [0u8; 64];
    if let Ok(n) = port.read(&mut buf) {
        f(&mut buf[..n]);
        let mut rest = &buf[..n];
        while !rest.is_empty() {
            match port.write(rest) {
                Ok(w) => rest = &rest[w..],
                Err(UsbError::WouldBlock) => {
                    device.poll(&mut [port, other]);
                }
                Err(_) => break,
            }
        }
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut led = pins.gpio42.into_push_pull_output();

    let Ok(usb) = Usb::new(p.USB) else {
        // Power domain did not come on: blink fast.
        loop {
            led.toggle();
            hal::arch_timer::wait(hal::arch_timer::Duration::millis(50));
        }
    };
    // SAFETY: main runs once; these statics are only touched here.
    #[allow(clippy::deref_addrof)]
    let bus: &'static UsbBusAllocator<UsbBus> = unsafe {
        let ep_memory = &mut *(&raw mut EP_MEMORY);
        (*(&raw mut BUS)).insert(UsbBus::new(usb, ep_memory))
    };

    let mut a = SerialPort::new(bus);
    let mut b = SerialPort::new(bus);
    // pid.codes test VID/PID, for development only (the same as usb_serial,
    // so udev rules for it apply).
    let mut device = UsbDeviceBuilder::new(bus, UsbVidPid(0x1209, 0x0001))
        .strings(&[StringDescriptors::default()
            .manufacturer("bcm2711-hal")
            .product("USB dual serial example")
            .serial_number("0")])
        .unwrap()
        .composite_with_iads()
        .build();

    loop {
        if !device.poll(&mut [&mut a, &mut b]) {
            continue;
        }
        led.toggle();
        echo(&mut device, &mut a, &mut b, |s| s.make_ascii_uppercase());
        echo(&mut device, &mut b, &mut a, |s| s.make_ascii_lowercase());
    }
}

//! USB CDC-ACM serial port on the USB device port (CM4: the micro-USB /
//! rpiboot port with the jumper off; Pi 4B: the USB-C power port). Echoes
//! input in upper case. Shows up as /dev/ttyACM* on Linux.
//!
//! Build with `--features usb`.

#![no_std]
#![no_main]

use bcm2711_hal::usb::{Usb, UsbBus};
use bcm2711_hal::{self as hal, entry, pac};
use panic_halt as _;
use usb_device::UsbError;
use usb_device::bus::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDeviceBuilder, UsbVidPid};
use usbd_serial::SerialPort;

entry!(main);

static mut EP_MEMORY: [u32; 1024] = [0; 1024];
static mut BUS: Option<UsbBusAllocator<UsbBus>> = None;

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
    // SAFETY: main runs once; these statics are only touched here. (The
    // raw-pointer detour avoids references to `static mut`.)
    #[allow(clippy::deref_addrof)]
    let bus: &'static UsbBusAllocator<UsbBus> = unsafe {
        let ep_memory = &mut *(&raw mut EP_MEMORY);
        (*(&raw mut BUS)).insert(UsbBus::new(usb, ep_memory))
    };

    let mut serial = SerialPort::new(bus);
    // pid.codes test VID/PID, for development only.
    let mut device = UsbDeviceBuilder::new(bus, UsbVidPid(0x1209, 0x0001))
        .strings(&[StringDescriptors::default()
            .manufacturer("bcm2711-hal")
            .product("USB serial example")
            .serial_number("0")])
        .unwrap()
        .device_class(usbd_serial::USB_CLASS_CDC)
        .build();

    loop {
        if !device.poll(&mut [&mut serial]) {
            continue;
        }
        let mut buf = [0u8; 64];
        if let Ok(n) = serial.read(&mut buf) {
            led.toggle();
            buf[..n].make_ascii_uppercase();
            let mut rest = &buf[..n];
            // Back-pressure instead of dropping: while the IN buffer is full
            // (WouldBlock), keep the device polled so the host can drain it.
            // The host's writes stall meanwhile (NAK), nothing is lost.
            while !rest.is_empty() {
                match serial.write(rest) {
                    Ok(w) => rest = &rest[w..],
                    Err(UsbError::WouldBlock) => {
                        device.poll(&mut [&mut serial]);
                    }
                    Err(_) => break,
                }
            }
        }
    }
}

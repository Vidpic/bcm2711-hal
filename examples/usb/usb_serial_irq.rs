//! Interrupt-driven USB CDC-ACM serial port: the USB interrupt polls the
//! device and drains received data into a ring buffer; the main loop
//! sleeps in WFI, echoes what arrived in upper case and toggles the LED
//! every 500 ms, woken by the core's physical timer interrupt (to show it
//! is not busy-polling).
//!
//! Build with `--features usb`. Same port as `usb_serial`.

#![no_std]
#![no_main]

use bcm2711_hal::usb::{self, Usb, UsbBus};
use bcm2711_hal::{self as hal, arch, entry, interrupt, pac};
use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};
use critical_section::Mutex;
use panic_halt as _;
use usb_device::bus::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbVidPid};
use usbd_serial::SerialPort;

entry!(main);

static mut EP_MEMORY: [u32; 1024] = [0; 1024];
static mut BUS: Option<UsbBusAllocator<UsbBus>> = None;

struct Usbd {
    device: UsbDevice<'static, UsbBus>,
    serial: SerialPort<'static, UsbBus>,
}

static USBD: Mutex<RefCell<Option<Usbd>>> = Mutex::new(RefCell::new(None));

/// Received bytes, filled by the interrupt handler.
struct Ring {
    buf: [u8; 1024],
    head: usize,
    len: usize,
}

impl Ring {
    const fn new() -> Self {
        Self {
            buf: [0; 1024],
            head: 0,
            len: 0,
        }
    }

    fn push(&mut self, b: u8) -> bool {
        if self.len == self.buf.len() {
            return false;
        }
        self.buf[(self.head + self.len) % self.buf.len()] = b;
        self.len += 1;
        true
    }

    fn pop(&mut self) -> Option<u8> {
        (self.len > 0).then(|| {
            let b = self.buf[self.head];
            self.head = (self.head + 1) % self.buf.len();
            self.len -= 1;
            b
        })
    }
}

static RX: Mutex<RefCell<Ring>> = Mutex::new(RefCell::new(Ring::new()));
static IRQS: AtomicU32 = AtomicU32::new(0);
static DROPPED: AtomicU32 = AtomicU32::new(0);

/// USB interrupt: poll, then drain the OUT endpoint so RXFLVL clears.
fn usb_irq() {
    IRQS.fetch_add(1, Ordering::Relaxed);
    critical_section::with(|cs| {
        let mut usbd = USBD.borrow_ref_mut(cs);
        let Some(u) = usbd.as_mut() else { return };
        u.device.poll(&mut [&mut u.serial]);
        let mut rx = RX.borrow_ref_mut(cs);
        let mut buf = [0u8; 64];
        while let Ok(n) = u.serial.read(&mut buf) {
            if n == 0 {
                break;
            }
            for &b in &buf[..n] {
                if !rx.push(b) {
                    DROPPED.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
    });
}

/// Physical timer interrupt: re-arm 500 ms ahead; the wake-up is the point.
fn tick_irq() {
    TICKS.fetch_add(1, Ordering::Relaxed);
    // SAFETY: only this handler and main's initial arming use the timer.
    let mut t = unsafe { hal::arch_timer::PhysicalTimer::new() };
    t.schedule(hal::arch_timer::Duration::millis(500));
}

static TICKS: AtomicU32 = AtomicU32::new(0);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut led = pins.gpio42.into_push_pull_output();

    let Ok(usb) = Usb::new(p.USB) else {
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
    let serial = SerialPort::new(bus);
    // pid.codes test VID/PID, for development only.
    let device = UsbDeviceBuilder::new(bus, UsbVidPid(0x1209, 0x0001))
        .strings(&[StringDescriptors::default()
            .manufacturer("bcm2711-hal")
            .product("USB serial (interrupt-driven)")
            .serial_number("0")])
        .unwrap()
        .device_class(usbd_serial::USB_CLASS_CDC)
        .build();
    critical_section::with(|cs| USBD.borrow_ref_mut(cs).replace(Usbd { device, serial }));

    interrupt::init();
    interrupt::register(usb::INTERRUPT, usb_irq);
    usb::enable_interrupt();
    interrupt::register(interrupt::Interrupt::PhysicalTimer, tick_irq);
    interrupt::enable(interrupt::Interrupt::PhysicalTimer);
    tick_irq();
    interrupt::enable_irqs();

    let mut last_tick = 0;
    loop {
        // Echo what the handler collected.
        let mut out = [0u8; 64];
        let n = critical_section::with(|cs| {
            let mut rx = RX.borrow_ref_mut(cs);
            let mut n = 0;
            while n < out.len() {
                match rx.pop() {
                    Some(b) => {
                        out[n] = b.to_ascii_uppercase();
                        n += 1;
                    }
                    None => break,
                }
            }
            n
        });
        if n > 0 {
            critical_section::with(|cs| {
                if let Some(u) = USBD.borrow_ref_mut(cs).as_mut() {
                    // Dropped if the host is not reading; the class sends
                    // on the next IN-complete interrupt.
                    let _ = u.serial.write(&out[..n]);
                }
            });
        }

        let ticks = TICKS.load(Ordering::Relaxed);
        if ticks != last_tick {
            last_tick = ticks;
            led.toggle();
        }
        // Sleep until the next interrupt (USB or the 500 ms tick), without
        // losing one that arrives after the check: mask IRQs, look again,
        // WFI (a pending interrupt ends it even while masked), unmask so
        // the handler runs.
        arch::irq_disable();
        let idle = critical_section::with(|cs| RX.borrow_ref(cs).len == 0)
            && TICKS.load(Ordering::Relaxed) == last_tick;
        if idle {
            arch::wfi();
        }
        arch::irq_enable();
    }
}

//! System timer alarm through the legacy (ARMC) interrupt controller.
//!
//! The GIC stays in charge (the default, no config.txt change): the legacy
//! controller's IRQ0 output reaches core 0 as GIC PPI 31 (`LegacyIrq`).
//! The system timer compare 1 (VC IRQ 1) is enabled in the legacy
//! controller only, not as GIC SPI 97, so it arrives once, through PPI 31,
//! and the handler finds it with `LegacyIrq::dispatch_with`.
//!
//! With `enable_gic=0` in config.txt the legacy outputs go to the cores
//! directly instead; then define `IrqHandler` and call `dispatch_with`
//! from it rather than using the GIC.
//!
//! Toggles the activity LED every 500 ms and prints a count on UART0
//! (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::{
    self as hal, entry,
    fugit::RateExtU32,
    interrupt::Interrupt,
    legacy_irq::{LegacyIrq, Output, Source},
    pac,
    prelude::*,
    timer::{Alarm1, Duration, Timer},
    uart::{Uart, UartConfig},
};
use core::cell::RefCell;
use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};
use critical_section::Mutex;
use panic_halt as _;

entry!(main);

const LED: u8 = 42;

static ALARM: Mutex<RefCell<Option<Alarm1>>> = Mutex::new(RefCell::new(None));
static COUNT: AtomicU32 = AtomicU32::new(0);

/// GIC handler of PPI 31: fans out to the legacy controller's sources.
fn on_legacy_irq() {
    // SAFETY: the handler only reads the pending registers.
    let legacy = unsafe { LegacyIrq::steal() };
    legacy.dispatch_with(Output::Irq(0), |source| {
        if source == Source::VideoCore(1) {
            critical_section::with(|cs| {
                if let Some(alarm) = ALARM.borrow_ref_mut(cs).as_mut() {
                    alarm.clear_interrupt();
                    let _ = alarm.schedule(Duration::millis(500));
                }
            });
            hal::gpio::raw::write(LED, !hal::gpio::raw::read(LED));
            COUNT.fetch_add(1, Ordering::Relaxed);
        }
    });
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let _led = pins.gpio42.into_push_pull_output();
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "legacy interrupt controller example").unwrap();

    let (timer, mut alarm, _alarm3) = Timer::new(p.SYSTIMER);
    let mut legacy = LegacyIrq::new(&p.ARMC);
    legacy.disable_all();
    legacy.enable(Source::VideoCore(1), Output::Irq(0));

    hal::interrupt::init();
    hal::interrupt::register(Interrupt::LegacyIrq, on_legacy_irq);
    hal::interrupt::enable(Interrupt::LegacyIrq);

    alarm.schedule(Duration::millis(500)).unwrap();
    critical_section::with(|cs| {
        ALARM.borrow_ref_mut(cs).replace(alarm);
    });
    hal::interrupt::enable_irqs();

    let mut next = timer.get_counter() + Duration::secs(1);
    loop {
        hal::arch::wfi();
        if timer.get_counter() >= next {
            next += Duration::secs(1);
            writeln!(
                uart,
                "alarms: {}  raw status: {:08x?}",
                COUNT.load(Ordering::Relaxed),
                legacy.raw_status().0
            )
            .unwrap();
        }
    }
}

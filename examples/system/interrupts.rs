//! Interrupts from two timers through the GIC-400:
//!
//! - system timer compare 1 (`Alarm1`, SPI 97) every 500 ms toggles the
//!   activity LED (GPIO42),
//! - the core's EL1 physical timer (`PhysicalTimer`, PPI 30) every 100 ms
//!   counts ticks.
//!
//! The main loop sleeps in WFI and prints both counters on UART0
//! (GPIO14/15, 115200 8N1) once per second.

#![no_std]
#![no_main]

use bcm2711_hal::{
    self as hal,
    arch_timer::PhysicalTimer,
    entry,
    fugit::RateExtU32,
    interrupt::Interrupt,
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
static PTIMER: Mutex<RefCell<Option<PhysicalTimer>>> = Mutex::new(RefCell::new(None));
static ALARM_COUNT: AtomicU32 = AtomicU32::new(0);
static PTIMER_COUNT: AtomicU32 = AtomicU32::new(0);

fn on_alarm() {
    critical_section::with(|cs| {
        if let Some(alarm) = ALARM.borrow_ref_mut(cs).as_mut() {
            alarm.clear_interrupt();
            let _ = alarm.schedule(Duration::millis(500));
        }
    });
    hal::gpio::raw::write(LED, !hal::gpio::raw::read(LED));
    ALARM_COUNT.fetch_add(1, Ordering::Relaxed);
}

fn on_physical_timer() {
    critical_section::with(|cs| {
        if let Some(t) = PTIMER.borrow_ref_mut(cs).as_mut() {
            // Re-arming moves the compare value forward, which clears the
            // (level) interrupt.
            t.schedule(hal::arch_timer::Duration::millis(100));
        }
    });
    PTIMER_COUNT.fetch_add(1, Ordering::Relaxed);
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let _led = pins.gpio42.into_push_pull_output();
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    writeln!(uart, "interrupts example").unwrap();

    let (timer, mut alarm, _alarm3) = Timer::new(p.SYSTIMER);
    // SAFETY: the only physical timer handle on core 0.
    let mut ptimer = unsafe { PhysicalTimer::new() };

    hal::interrupt::init();
    hal::interrupt::register(Interrupt::SystemTimer1, on_alarm);
    hal::interrupt::register(Interrupt::PhysicalTimer, on_physical_timer);
    hal::interrupt::enable(Interrupt::SystemTimer1);
    hal::interrupt::enable(Interrupt::PhysicalTimer);

    alarm.schedule(Duration::millis(500)).unwrap();
    ptimer.schedule(hal::arch_timer::Duration::millis(100));
    critical_section::with(|cs| {
        ALARM.borrow_ref_mut(cs).replace(alarm);
        PTIMER.borrow_ref_mut(cs).replace(ptimer);
    });
    hal::interrupt::enable_irqs();

    let mut next = timer.get_counter() + Duration::secs(1);
    loop {
        hal::arch::wfi();
        if timer.get_counter() >= next {
            next += Duration::secs(1);
            writeln!(
                uart,
                "alarm: {}  physical timer: {}  unhandled: {}",
                ALARM_COUNT.load(Ordering::Relaxed),
                PTIMER_COUNT.load(Ordering::Relaxed),
                hal::interrupt::unhandled_count()
            )
            .unwrap();
        }
    }
}

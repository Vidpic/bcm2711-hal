//! Runs work on core 1 and talks to it through the ARM-local mailboxes:
//!
//! - core 0 writes a number into mailbox 0 of core 1 and sends SGI 1 to
//!   core 1,
//! - core 1's SGI handler squares the number and posts the result into
//!   mailbox 0 of core 0,
//! - core 0 prints it on UART0 (GPIO14/15, 115200 8N1).
//!
//! Core 1 also blinks the activity LED from its own physical timer.

#![no_std]
#![no_main]

use bcm2711_hal::{
    self as hal,
    arm_local::{ArmLocal, Mailboxes},
    entry,
    fugit::RateExtU32,
    interrupt::{IrqId, SgiTarget},
    multicore::Core,
    pac,
    prelude::*,
    uart::{Uart, UartConfig},
};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

const SGI_WORK: u8 = 1;
const LED: u8 = 42;

/// Mailbox values are bit sets, so 0 means "empty": send n + 1.
fn on_work() {
    // SAFETY: mailboxes are shared by design; this handler only takes its own.
    let mb = unsafe { Mailboxes::steal() };
    if let Some(v) = mb.take(0) {
        let n = v - 1;
        mb.send(0, 0, n * n + 1);
    }
}

fn core1_main() {
    hal::interrupt::init_core();
    hal::interrupt::register(IrqId::sgi(SGI_WORK), on_work);
    hal::interrupt::enable(IrqId::sgi(SGI_WORK));
    hal::interrupt::enable_irqs();

    let mut delay = hal::arch_timer::Delay::new();
    loop {
        hal::gpio::raw::write(LED, !hal::gpio::raw::read(LED));
        delay.delay_ms(250);
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let _led = pins.gpio42.into_push_pull_output();
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let (mailboxes, _local_timer) = ArmLocal::new(p.ARM_LOCAL).split();

    hal::interrupt::init();
    match hal::multicore::spawn(Core::Core1, core1_main) {
        Ok(()) => writeln!(uart, "core 1 running").unwrap(),
        Err(e) => {
            writeln!(uart, "core 1 failed to start: {e:?}").unwrap();
            hal::multicore::park();
        }
    }

    let mut delay = hal::arch_timer::Delay::new();
    for n in (0..1000u32).cycle() {
        mailboxes.send(1, 0, n + 1);
        hal::interrupt::send_sgi(SGI_WORK, SgiTarget::Cores(1 << 1));
        let start = hal::arch_timer::now();
        let reply = loop {
            if let Some(v) = mailboxes.take(0) {
                break Some(v - 1);
            }
            if hal::arch_timer::now() - start > hal::arch_timer::Duration::millis(10) {
                break None;
            }
        };
        match reply {
            Some(sq) => writeln!(uart, "core 1: {n}^2 = {sq}").unwrap(),
            None => writeln!(uart, "core 1 did not answer").unwrap(),
        }
        delay.delay_ms(1000);
    }
    unreachable!()
}

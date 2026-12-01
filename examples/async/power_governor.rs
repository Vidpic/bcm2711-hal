//! CPU frequency governor and load measurement.
//!
//! An embassy task alternates 5 s of busy work with 5 s of idle; the
//! governor task samples the load of core 0 every 250 ms, reads the SoC
//! temperature and asks the firmware for a new ARM clock. Each change is
//! logged on UART0 (GPIO14, 115200 8N1) with load, temperature and the
//! thermal cap. Expect the clock to jump to `arm_freq` when the busy phase
//! starts and to fall back step by step to `arm_freq_min` when idle.
//!
//! Build with `--features embassy-executor`.

#![no_std]
#![no_main]

use bcm2711_hal::embassy::Executor;
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::pac::UART0;
use bcm2711_hal::power::{self, Governor, GovernorConfig, LoadMeter};
use bcm2711_hal::typelevel::NoPin;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{entry, mailbox, pac, time};
use core::cell::RefCell;
use core::fmt::Write;
use critical_section::Mutex;
use embassy_time::{Duration, Instant, Timer};
use panic_halt as _;
use static_cell::StaticCell;

entry!(main);

type Log = Uart<UART0, (NoPin, NoPin)>;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();
static LOG: Mutex<RefCell<Option<Log>>> = Mutex::new(RefCell::new(None));

macro_rules! log {
    ($($arg:tt)*) => {
        critical_section::with(|cs| {
            if let Some(uart) = LOG.borrow_ref_mut(cs).as_mut() {
                writeln!(uart, $($arg)*).ok();
            }
        })
    };
}

#[embassy_executor::task]
async fn load() -> ! {
    loop {
        log!("-- busy");
        let end = Instant::now() + Duration::from_secs(5);
        while Instant::now() < end {
            // Busy for 10 ms at a time, then let the governor task run.
            time::sleep(core::time::Duration::from_millis(10));
            yield_now().await;
        }
        log!("-- idle");
        Timer::after_secs(5).await;
    }
}

/// A one-shot yield without pulling in `embassy-futures`.
async fn yield_now() {
    Timer::after_ticks(0).await;
}

#[embassy_executor::task]
async fn governor() -> ! {
    let mut gov = match Governor::new(GovernorConfig::default()) {
        Ok(g) => g,
        Err(e) => {
            log!("governor: {e:?}");
            loop {
                Timer::after_secs(1).await;
            }
        }
    };
    if let Ok((min, max)) = power::arm_rate_limits() {
        log!("ARM limits {} - {} MHz", min.to_MHz(), max.to_MHz());
    }
    let mut meter = LoadMeter::new(0b0001);
    loop {
        Timer::after_millis(250).await;
        match gov.poll(&mut meter) {
            Ok(Some(rate)) => {
                let temp = mailbox::temperature().unwrap_or(0);
                log!(
                    "ARM {} MHz, {}.{} C, cap {:?}",
                    rate.to_MHz(),
                    temp / 1000,
                    temp % 1000 / 100,
                    gov.thermal_cap().map(|c| c.to_MHz())
                );
            }
            Ok(None) => {}
            Err(e) => log!("set rate: {e:?}"),
        }
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = bcm2711_hal::gpio::Pins::new(p.GPIO);
    let _tx = pins.gpio14.into_alt0();
    let uart = Uart::new(p.UART0, (NoPin, NoPin), UartConfig::default(), 48.MHz()).unwrap();
    critical_section::with(|cs| LOG.borrow_ref_mut(cs).replace(uart));
    log!("\npower_governor");

    EXECUTOR.init(Executor::new()).run(|spawner| {
        spawner.spawn(load().unwrap());
        spawner.spawn(governor().unwrap());
    })
}

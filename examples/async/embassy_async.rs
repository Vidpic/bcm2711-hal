//! Async drivers and an executor per core.
//!
//! - Core 0 runs an [`Executor`] with two tasks: an interrupt-driven UART0
//!   echo (GPIO14/15, 115200 8N1; every line comes back with the button
//!   count in front) and a button counter on GPIO17 (to GND, internal
//!   pull-up) that waits for falling edges with `Wait`, woken by the GPIO
//!   interrupt.
//! - Core 1 runs its own executor, started with
//!   `multicore::spawn_executor`, blinking the activity LED with
//!   `embassy_time::Timer`: once per second, plus a short flash per button
//!   press, sent over from core 0 through an atomic and a `SendSpawner`.
//!
//! Between events both cores sleep in WFE. Build with
//! `--features embassy-executor,async`.

#![no_std]
#![no_main]

use bcm2711_hal::embassy::Executor;
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::gpio::{self, Function, raw as gpio_raw};
use bcm2711_hal::multicore::{self, Core};
use bcm2711_hal::pac::UART0;
use bcm2711_hal::uart::{self, Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, interrupt, pac};
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_executor::SendSpawner;
use embassy_time::Timer;
use embedded_hal_async::digital::Wait;
use embedded_io_async::{Read, Write};
use panic_halt as _;
use static_cell::StaticCell;

entry!(main);

const LED: u8 = 42;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();
static PRESSES: AtomicU32 = AtomicU32::new(0);

type Serial = Uart<
    UART0,
    (
        gpio::Pin<gpio::Gpio14, gpio::FunctionAlt0, gpio::PullUnknown>,
        gpio::Pin<gpio::Gpio15, gpio::FunctionAlt0, gpio::PullUnknown>,
    ),
>;

#[embassy_executor::task]
async fn echo(mut uart: Serial) -> ! {
    let mut buf = [0u8; 64];
    let mut line_start = true;
    uart.write_all(b"\r\nasync echo, button count in front of each line\r\n")
        .await
        .ok();
    loop {
        let n = match uart.read(&mut buf).await {
            Ok(n) => n,
            Err(_) => continue,
        };
        for &b in &buf[..n] {
            if line_start {
                let mut num = [0u8; 10];
                let text = format_u32(PRESSES.load(Ordering::Relaxed), &mut num);
                uart.write_all(text).await.ok();
                uart.write_all(b": ").await.ok();
                line_start = false;
            }
            if b == b'\r' || b == b'\n' {
                uart.write_all(b"\r\n").await.ok();
                line_start = true;
            } else {
                uart.write_all(&[b]).await.ok();
            }
        }
    }
}

#[embassy_executor::task]
async fn button(
    mut pin: gpio::Pin<gpio::Gpio17, gpio::FunctionInput, gpio::PullUp>,
    core1: SendSpawner,
) -> ! {
    loop {
        pin.wait_for_falling_edge().await.ok();
        PRESSES.fetch_add(1, Ordering::Relaxed);
        // Runs on core 1's executor.
        core1.spawn(flash().unwrap());
        // Crude debounce.
        Timer::after_millis(50).await;
    }
}

#[embassy_executor::task]
async fn blink() -> ! {
    gpio_raw::set_function(LED, Function::Output);
    loop {
        gpio_raw::write(LED, true);
        Timer::after_millis(100).await;
        gpio_raw::write(LED, false);
        Timer::after_millis(900).await;
    }
}

#[embassy_executor::task(pool_size = 4)]
async fn flash() {
    gpio_raw::write(LED, true);
    Timer::after_millis(30).await;
    gpio_raw::write(LED, false);
}

fn format_u32(mut v: u32, buf: &mut [u8; 10]) -> &[u8] {
    let mut i = buf.len();
    loop {
        i -= 1;
        buf[i] = b'0' + (v % 10) as u8;
        v /= 10;
        if v == 0 {
            return &buf[i..];
        }
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let button_pin = pins.gpio17.into_pull_up_input();

    interrupt::init();
    gpio::async_irq::enable();
    uart::async_irq::enable();
    interrupt::enable_irqs();

    let core1 = multicore::spawn_executor(Core::Core1, Executor::new, |spawner| {
        spawner.spawn(blink().unwrap())
    })
    .unwrap_or_else(|_| hal::multicore::park());

    EXECUTOR.init(Executor::new()).run(|spawner| {
        spawner.spawn(echo(uart).unwrap());
        spawner.spawn(button(button_pin, core1).unwrap());
    })
}

//! Embassy on the polled HAL: `embassy-net` on the GENET with a static
//! address, answering pings and echoing TCP on port 7, while a second task
//! blinks the activity LED with `embassy_time::Timer`. Log on UART0
//! (GPIO14, 115200).
//!
//! Build with `--features embassy-executor,embassy-net`; change `ADDRESS`
//! to suit your network, then `ping 192.168.178.20` and
//! `nc 192.168.178.20 7`.

#![no_std]
#![no_main]

use bcm2711_hal::embassy::Executor;
use bcm2711_hal::ethernet::{DMA_BYTES, Genet, MacAddr};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::gpio::{Function, raw as gpio};
use bcm2711_hal::pac::UART0;
use bcm2711_hal::typelevel::NoPin;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, mailbox, pac, rt};
use core::cell::RefCell;
use core::fmt::Write;
use critical_section::Mutex;
use embassy_net::tcp::TcpSocket;
use embassy_net::{Config, Ipv4Address, Ipv4Cidr, Runner, Stack, StackResources, StaticConfigV4};
use embassy_time::{Duration, Timer};
use panic_halt as _;
use static_cell::StaticCell;

entry!(main);

const ADDRESS: Ipv4Address = Ipv4Address::new(192, 168, 178, 20);
const PREFIX: u8 = 24;
const LED: u8 = 42;

type Log = Uart<UART0, (NoPin, NoPin)>;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();
static RESOURCES: StaticCell<StackResources<2>> = StaticCell::new();
static LOG: Mutex<RefCell<Option<Log>>> = Mutex::new(RefCell::new(None));

/// Writes a line to the UART.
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
async fn net(mut runner: Runner<'static, Genet>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn blink() -> ! {
    gpio::set_function(LED, Function::Output);
    loop {
        gpio::write(LED, true);
        Timer::after(Duration::from_millis(100)).await;
        gpio::write(LED, false);
        Timer::after(Duration::from_millis(900)).await;
    }
}

#[embassy_executor::task]
async fn echo(stack: Stack<'static>) -> ! {
    let mut rx = [0u8; 1024];
    let mut tx = [0u8; 1024];
    stack.wait_link_up().await;
    log!("link up, echo on {ADDRESS}:7");
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        socket.set_timeout(Some(Duration::from_secs(30)));
        if socket.accept(7).await.is_err() {
            continue;
        }
        log!("client {:?}", socket.remote_endpoint());
        let mut buf = [0u8; 512];
        loop {
            let n = match socket.read(&mut buf).await {
                Ok(0) | Err(_) => break,
                Ok(n) => n,
            };
            let mut sent = 0;
            while sent < n {
                match socket
                    .write_with(|out| {
                        let k = out.len().min(n - sent);
                        out[..k].copy_from_slice(&buf[sent..sent + k]);
                        (k, k)
                    })
                    .await
                {
                    Ok(k) => sent += k,
                    Err(_) => break,
                }
            }
        }
        socket.close();
        log!("client gone");
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let _tx = pins.gpio14.into_alt0();
    let uart = Uart::new(p.UART0, (NoPin, NoPin), UartConfig::default(), 48.MHz()).unwrap();
    critical_section::with(|cs| *LOG.borrow_ref_mut(cs) = Some(uart));

    let mac = mailbox::board_mac().unwrap_or(MacAddr([0x02, 0, 0, 0, 0, 1]));
    let (dma, dma_len) = rt::dma_region();
    assert!(dma_len >= DMA_BYTES);
    // SAFETY: the .dma section is non-cacheable and used only by GENET here.
    let eth = match unsafe { Genet::new(p.GENET, mac, dma) } {
        Ok(eth) => eth,
        Err(e) => {
            log!("ethernet init failed: {e:?}");
            loop {
                hal::arch::wfe();
            }
        }
    };
    log!("MAC {mac}");

    let config = Config::ipv4_static(StaticConfigV4 {
        address: Ipv4Cidr::new(ADDRESS, PREFIX),
        gateway: None,
        dns_servers: Default::default(),
    });
    let seed = hal::arch_timer::now().ticks();
    let resources = RESOURCES.init(StackResources::new());
    let (stack, runner) = embassy_net::new(eth, config, resources, seed);

    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| {
        spawner.spawn(net(runner).unwrap());
        spawner.spawn(blink().unwrap());
        spawner.spawn(echo(stack).unwrap());
    })
}

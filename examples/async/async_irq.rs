//! Interrupt-driven async I2C, SPI and DMA (`i2c::async_irq`,
//! `spi::async_irq`, `dma::async_irq`).
//!
//! One embassy task runs each driver through its interrupt path and prints
//! `PASS|FAIL|INFO` lines on UART0 (GPIO14/15, 115200), then `SUMMARY`, as
//! `just hwtest` expects. Every await has a timeout, so a wake-up that never
//! comes shows up as a FAIL instead of a hang. The handlers are wrapped to
//! count their interrupts: a test only passes if its interrupt fired, which
//! rules out the polled fallback.
//!
//! - I2C0 on GPIO44/45 (ALT1), the CM4 IO board's bus with the PCF85063A
//!   RTC (0x51): reads the RTC's control registers. A NACK (no RTC) also
//!   ends with DONE, so the interrupt path is tested either way.
//! - SPI0 on GPIO9-11 (ALT0): 300 bytes, more than the 64-byte FIFO, so
//!   the future sleeps several times. Nothing needs to be connected; with
//!   a GPIO10 ↔ GPIO9 jumper the data is checked as well. Drives GPIO10/11:
//!   meant for the IO board (other carriers may use those pins).
//! - DMA: 64 KiB memcpy on the first free legacy channel, awaited with
//!   `Transfer::wait_async`.
//!
//! Build with `--features embassy-executor,async`.

#![no_std]
#![no_main]

use bcm2711_hal::dma::{Dma, DmaChannel};
use bcm2711_hal::embassy::Executor;
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::i2c::I2c;
use bcm2711_hal::interrupt::{self, Interrupt};
use bcm2711_hal::spi::Spi;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{clocks, dma, entry, gpio, i2c, pac, spi};
use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_time::{Duration, with_timeout};
use embedded_hal::spi::MODE_0;
use panic_halt as _;
use static_cell::StaticCell;

entry!(main);

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

static I2C_IRQS: AtomicU32 = AtomicU32::new(0);
static SPI_IRQS: AtomicU32 = AtomicU32::new(0);
static DMA_IRQS: AtomicU32 = AtomicU32::new(0);

fn count_i2c() {
    I2C_IRQS.fetch_add(1, Ordering::Relaxed);
    i2c::async_irq::on_interrupt();
}

fn count_spi() {
    SPI_IRQS.fetch_add(1, Ordering::Relaxed);
    spi::async_irq::on_interrupt();
}

fn count_dma() {
    DMA_IRQS.fetch_add(1, Ordering::Relaxed);
    dma::async_irq::on_interrupt();
}

const DMA_WORDS: usize = 16 * 1024;
#[repr(C, align(64))]
struct Buf([u32; DMA_WORDS]);
#[unsafe(link_section = ".dma")]
static mut SRC: Buf = Buf([0; DMA_WORDS]);
#[unsafe(link_section = ".dma")]
static mut DST: Buf = Buf([0; DMA_WORDS]);

const TIMEOUT: Duration = Duration::from_millis(500);
const PCF85063_ADDR: u8 = 0x51;

struct Report<W> {
    out: W,
    passed: u32,
    failed: u32,
    info: u32,
}

impl<W: Write> Report<W> {
    fn check(&mut self, name: &str, ok: bool, detail: core::fmt::Arguments) {
        let tag = if ok { "PASS" } else { "FAIL" };
        if ok {
            self.passed += 1;
        } else {
            self.failed += 1;
        }
        let _ = writeln!(self.out, "{tag} {name}: {detail}\r");
    }

    fn info(&mut self, name: &str, detail: core::fmt::Arguments) {
        self.info += 1;
        let _ = writeln!(self.out, "INFO {name}: {detail}\r");
    }
}

#[embassy_executor::task]
async fn run() {
    let p = pac::Peripherals::take().unwrap();
    let pins = gpio::Pins::new(p.GPIO);
    let uart = Uart::new(
        p.UART0,
        (pins.gpio14.into_alt0(), pins.gpio15.into_alt0()),
        UartConfig::default(),
        48.MHz(),
    )
    .unwrap();
    let mut r = Report {
        out: uart,
        passed: 0,
        failed: 0,
        info: 0,
    };
    let _ = writeln!(r.out, "\r\nasync_irq: interrupt-driven I2C, SPI, DMA\r");
    let core = clocks::measured_core_clock().unwrap_or(500.MHz());

    // --- I2C ---
    let mut bus = I2c::new(
        p.I2C0,
        (pins.gpio44.into_alt1(), pins.gpio45.into_alt1()),
        100.kHz(),
        core,
    );
    let mut regs = [0u8; 2];
    let before = I2C_IRQS.load(Ordering::Relaxed);
    let res = with_timeout(
        TIMEOUT,
        embedded_hal_async::i2c::I2c::write_read(&mut bus, PCF85063_ADDR, &[0x00], &mut regs),
    )
    .await;
    let irqs = I2C_IRQS.load(Ordering::Relaxed) - before;
    match res {
        Ok(Ok(())) => r.check(
            "i2c",
            irqs > 0,
            format_args!(
                "RTC ctrl1/2 = {:#04x} {:#04x}, {irqs} interrupts",
                regs[0], regs[1]
            ),
        ),
        Ok(Err(e)) => r.check(
            "i2c",
            irqs > 0,
            format_args!("no RTC at {PCF85063_ADDR:#x} ({e:?}), {irqs} interrupts"),
        ),
        Err(_) => r.check("i2c", false, format_args!("timed out, {irqs} interrupts")),
    }
    // A scan exercises many short NACKed transfers in a row.
    let before = I2C_IRQS.load(Ordering::Relaxed);
    let mut found = 0u32;
    let mut scan_ok = true;
    for addr in 0x08u8..0x78 {
        match with_timeout(
            TIMEOUT,
            embedded_hal_async::i2c::I2c::write(&mut bus, addr, &[]),
        )
        .await
        {
            Ok(Ok(())) => found += 1,
            Ok(Err(_)) => {}
            Err(_) => {
                scan_ok = false;
                break;
            }
        }
    }
    let irqs = I2C_IRQS.load(Ordering::Relaxed) - before;
    r.check(
        "i2c_scan",
        scan_ok && irqs >= 0x70,
        format_args!("{found} devices answered, {irqs} interrupts for 112 addresses"),
    );

    // --- SPI ---
    let mut spi = Spi::new(
        p.SPI0,
        (
            pins.gpio11.into_alt0(),
            pins.gpio10.into_alt0(),
            pins.gpio9.into_alt0(),
        ),
        2.MHz(),
        MODE_0,
        core,
    );
    let mut buf = [0u8; 300];
    for (i, b) in buf.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(7).wrapping_add(1);
    }
    let sent = buf;
    let before = SPI_IRQS.load(Ordering::Relaxed);
    let res = with_timeout(
        TIMEOUT,
        embedded_hal_async::spi::SpiBus::transfer_in_place(&mut spi, &mut buf),
    )
    .await;
    let irqs = SPI_IRQS.load(Ordering::Relaxed) - before;
    match res {
        Ok(_) => {
            r.check(
                "spi",
                irqs > 0,
                format_args!("300 bytes, {irqs} interrupts"),
            );
            if buf == sent {
                r.info(
                    "spi_loopback",
                    format_args!("data matches (GPIO10-9 jumper)"),
                );
            } else {
                r.info(
                    "spi_loopback",
                    format_args!("no loopback (first byte {:#04x})", buf[0]),
                );
            }
        }
        Err(_) => r.check("spi", false, format_args!("timed out, {irqs} interrupts")),
    }

    // --- DMA ---
    let chans = Dma::new(p.DMA);
    let free = chans.firmware_free_mask().unwrap_or(0);
    // Channel 6 reads busy on the CM4 (see `dma` docs); 5 is free on all
    // firmwares seen so far.
    if free & (1 << 5) == 0 {
        r.info(
            "dma",
            format_args!("channel 5 not free (mask {free:#x}), skipped"),
        );
    } else {
        // SAFETY: the only references to the buffers, used by this task
        // alone. `&mut *&raw mut STATIC` is the 2024-edition way to borrow
        // a `static mut`.
        #[allow(clippy::deref_addrof)]
        let (src, dst) = unsafe { (&mut *(&raw mut SRC.0), &mut *(&raw mut DST.0)) };
        for (i, w) in src.iter_mut().enumerate() {
            *w = (i as u32).wrapping_mul(0x9E37_79B9);
        }
        dst.fill(0);
        let ch = chans.ch5;
        let irq = dma::async_irq::irq_of(<dma::Channel<5> as DmaChannel>::ID);
        dma::async_irq::enable(1 << 5);
        interrupt::register(irq, count_dma);
        let before = DMA_IRQS.load(Ordering::Relaxed);
        match ch.memcpy(&*src, &mut *dst) {
            Ok(t) => match with_timeout(TIMEOUT, t.wait_async()).await {
                Ok((res, (_ch, _src, dst))) => {
                    let irqs = DMA_IRQS.load(Ordering::Relaxed) - before;
                    let same = dst.iter().zip(src.iter()).all(|(a, b)| a == b);
                    r.check(
                        "dma",
                        res.is_ok() && same && irqs > 0,
                        format_args!("64 KiB, result {res:?}, data ok {same}, {irqs} interrupts"),
                    );
                }
                Err(_) => r.check("dma", false, format_args!("timed out")),
            },
            Err((e, _)) => r.check("dma", false, format_args!("start failed: {e:?}")),
        }
    }

    let (passed, failed, info) = (r.passed, r.failed, r.info);
    let _ = writeln!(
        r.out,
        "SUMMARY: {passed} passed, {failed} failed, {info} info\r"
    );
}

fn main() -> ! {
    interrupt::init();
    i2c::async_irq::enable();
    interrupt::register(Interrupt::I2c, count_i2c);
    spi::async_irq::enable();
    interrupt::register(Interrupt::Spi, count_spi);
    interrupt::enable_irqs();

    EXECUTOR
        .init(Executor::new())
        .run(|spawner| spawner.spawn(run().unwrap()));
}

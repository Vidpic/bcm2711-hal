//! Copies a buffer with a normal DMA channel (5) and a DMA4 channel (12),
//! checks the result and reports on UART0 (GPIO14 TX, 115200 8N1). The
//! activity LED (GPIO42) blinks slowly on success, fast on failure.

#![no_std]
#![no_main]

use bcm2711_hal::{
    self as hal,
    dma::{Channels, Dma},
    entry,
    fugit::RateExtU32,
    pac,
    uart::{NoPin, Uart, UartConfig},
};
use core::fmt::Write;
use embedded_hal::delay::DelayNs;
use panic_halt as _;

const LEN: usize = 4096;

/// 64-byte aligned, so no cache line is shared with other data.
#[repr(C, align(64))]
struct Buf([u32; LEN]);

static mut SRC: Buf = Buf([0; LEN]);
static mut DST_NORMAL: Buf = Buf([0; LEN]);
static mut DST_DMA4: Buf = Buf([0; LEN]);

entry!(main);

// `&mut *&raw mut STATIC` is the 2024-edition way to borrow a `static mut`.
#[allow(clippy::deref_addrof)]
fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut led = pins.gpio42.into_push_pull_output();
    let tx = pins.gpio14.into_alt0();
    let mut uart = Uart::new(p.UART0, (tx, NoPin), UartConfig::default(), 48.MHz()).unwrap();
    let mut delay = hal::arch_timer::Delay::new();

    let channels = Dma::new(p.DMA);
    let mask = channels.firmware_free_mask().unwrap_or(0x37F5);
    writeln!(uart, "DMA channels free for the ARM: {mask:#06x}").ok();

    // SAFETY: the buffers are only used here, before and after the DMA.
    let (src, dst_n, dst_4): (&'static [u32; LEN], _, _) = unsafe {
        let src = &mut *(&raw mut SRC.0);
        for (i, w) in src.iter_mut().enumerate() {
            *w = (i as u32).wrapping_mul(0x9E37_79B9) ^ 0xA5A5_5A5A;
        }
        (
            src,
            &mut *(&raw mut DST_NORMAL.0),
            &mut *(&raw mut DST_DMA4.0),
        )
    };

    let mut ok = true;

    if Channels::is_free(mask, 5) {
        let t0 = hal::arch_timer::now();
        let result = match channels.ch5.memcpy(src, dst_n) {
            Ok(t) => {
                let (r, (_ch, _src, dst)) = t.wait();
                r.map(|()| dst[..] == src[..])
            }
            Err((e, _)) => Err(e),
        };
        let us = (hal::arch_timer::now() - t0).to_micros();
        writeln!(uart, "channel 5 (normal): {result:?} in {us} us").ok();
        ok &= result == Ok(true);
    } else {
        writeln!(uart, "channel 5 is reserved by the firmware, skipped").ok();
    }

    if Channels::is_free(mask, 12) {
        let t0 = hal::arch_timer::now();
        let result = match channels.ch12.memcpy(src, dst_4) {
            Ok(t) => {
                let (r, (_ch, _src, dst)) = t.wait();
                r.map(|()| dst[..] == src[..])
            }
            Err((e, _)) => Err(e),
        };
        let us = (hal::arch_timer::now() - t0).to_micros();
        writeln!(uart, "channel 12 (DMA4): {result:?} in {us} us").ok();
        ok &= result == Ok(true);
    } else {
        writeln!(uart, "channel 12 is reserved by the firmware, skipped").ok();
    }

    writeln!(uart, "{}", if ok { "PASS" } else { "FAIL" }).ok();
    let period = if ok { 500 } else { 50 };
    loop {
        led.toggle();
        delay.delay_ms(period);
    }
}

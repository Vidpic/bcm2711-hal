//! Allocates a 1280x720 32-bit framebuffer on HDMI, draws color bars and
//! prints text with the built-in console. Progress goes to UART0
//! (GPIO14/15, 115200 8N1).
//!
//! Needs a display attached at boot (or `hdmi_force_hotplug=1` in
//! config.txt). With `--features embedded-graphics` it also draws a frame
//! through the `DrawTarget` implementation.

#![no_std]
#![no_main]

use bcm2711_hal::framebuffer::{Console, Depth, Framebuffer, FramebufferConfig};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, arch_timer, entry, mailbox, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    writeln!(uart, "display size: {:?}", hal::framebuffer::display_size()).ok();
    let mut fb = match Framebuffer::new(FramebufferConfig::new(1280, 720, Depth::Bpp32)) {
        Ok(fb) => fb,
        Err(e) => {
            writeln!(uart, "framebuffer allocation failed: {e:?}").ok();
            loop {
                hal::arch::wfe();
            }
        }
    };
    writeln!(
        uart,
        "framebuffer {}x{} {:?}, pitch {}, at {:#x} ({} KiB)",
        fb.width(),
        fb.height(),
        fb.depth(),
        fb.pitch(),
        fb.address(),
        fb.size() / 1024
    )
    .ok();

    // Color bars in the top half.
    let bars = [
        (255, 255, 255),
        (255, 255, 0),
        (0, 255, 255),
        (0, 255, 0),
        (255, 0, 255),
        (255, 0, 0),
        (0, 0, 255),
        (0, 0, 0),
    ];
    let (w, h) = (fb.width(), fb.height());
    let bar = w / bars.len() as u32;
    for (i, &(r, g, b)) in bars.iter().enumerate() {
        let c = fb.color(r, g, b);
        fb.fill_rect(i as u32 * bar, 0, bar, h / 2, c);
    }
    // Gray ramp below.
    for x in 0..w {
        let v = (x * 255 / w.max(1)) as u8;
        let c = fb.color(v, v, v);
        fb.fill_rect(x, h / 2, 1, h / 8, c);
    }
    fb.flush();

    #[cfg(feature = "embedded-graphics")]
    {
        use embedded_graphics_core::draw_target::DrawTarget;
        use embedded_graphics_core::geometry::{Point, Size};
        use embedded_graphics_core::pixelcolor::Rgb888;
        use embedded_graphics_core::primitives::Rectangle;
        let frame = Rectangle::new(Point::new(20, 20), Size::new(w - 40, 8));
        fb.fill_solid(&frame, Rgb888::new(255, 128, 0)).ok();
        fb.flush();
    }

    // Text below the ramp (rows are cells of 8 * scale pixels).
    let mut con = Console::new(&mut fb, 2);
    let (cols, rows) = con.size();
    con.set_cursor(0, rows * 5 / 8 + 1);
    writeln!(con, "bcm2711-hal framebuffer console, {cols}x{rows} cells").ok();
    writeln!(
        con,
        "board: {:?}",
        mailbox::board_revision().map(|r| r.board_name())
    )
    .ok();
    let mut n = 0u32;
    loop {
        let t = mailbox::temperature().unwrap_or(0);
        write!(
            con,
            "\rtick {n:5}  SoC {}.{} C ",
            t / 1000,
            (t % 1000) / 100
        )
        .ok();
        n += 1;
        arch_timer::wait(arch_timer::Duration::millis(500));
    }
}

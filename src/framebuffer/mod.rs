//! HDMI framebuffer allocated by the VideoCore firmware, a text
//! [`Console`] and (feature `embedded-graphics`) `DrawTarget`s.
//!
//! The firmware scans out a buffer in its own memory through the HVS; the
//! ARM asks for one with a single batched property message (as U-Boot's
//! `bcm2835_set_video_params` and Linux' `bcm2708_fb` do): physical and
//! virtual size, depth, pixel order, alpha mode, virtual offset, overscan,
//! then *allocate* and *get pitch*.
//!
//! ```no_run
//! # use bcm2711_hal::framebuffer::{Console, Depth, Framebuffer, FramebufferConfig};
//! # use core::fmt::Write;
//! let mut fb = Framebuffer::new(FramebufferConfig::new(1280, 720, Depth::Bpp32)).unwrap();
//! let white = fb.color(255, 255, 255);
//! fb.fill_rect(10, 10, 100, 50, white);
//! fb.flush();
//! let mut con = Console::new(&mut fb, 2);
//! writeln!(con, "hello, HDMI").unwrap();
//! ```
//!
//! # Caches
//!
//! The buffer lies in the VideoCore's part of the first GiB, which the `rt`
//! MMU setup maps normal write-back cacheable. Drawing therefore lands in
//! the data cache first: call [`Framebuffer::flush`] or
//! [`Framebuffer::flush_rect`] when a frame is done (the [`Console`]
//! flushes what it draws itself). Reads of pixels are fine without
//! maintenance as nothing but the ARM writes the buffer.
//!
//! # Pixel formats
//!
//! | Depth | Memory layout (BGR order, the default) |
//! |---|---|
//! | 32 | `u32` little endian `0xAARRGGBB` (`B` at the lowest address) |
//! | 24 | bytes `B, G, R` |
//! | 16 | `u16` RGB565 (`R` in bits 15-11) |
//! | 8 | palette index ([`Framebuffer::set_palette`]) |
//!
//! With [`PixelOrder::Rgb`], red and blue swap places for 24 and 32 bit
//! (Linux `bcm2708_fb`: `fbswap`).
//!
//! The firmware needs an HDMI display attached at boot (or
//! `hdmi_force_hotplug=1` in config.txt) to enable the output.

mod console;
#[cfg(feature = "embedded-graphics")]
mod eg;
mod fb;
mod font;
mod pixel;

#[cfg(test)]
mod tests;

pub use console::Console;
#[cfg(feature = "embedded-graphics")]
pub use eg::Rgb565Target;
pub use fb::{Framebuffer, FramebufferConfig, display_id, display_size, num_displays};
pub use font::*;
pub use pixel::{AlphaMode, Depth, PixelOrder, pack};

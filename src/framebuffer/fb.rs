//! Framebuffer allocation request, display queries and the allocated framebuffer.

use super::pixel::{pack, read_pixel, write_pixel};
use super::{AlphaMode, Depth, PixelOrder};
use crate::cache;
use crate::mailbox::{self, Error, PropertyMessage, tag};

/// What to ask the firmware for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FramebufferConfig {
    /// Visible width in pixels.
    pub width: u32,
    /// Visible height in pixels.
    pub height: u32,
    /// Height of the virtual buffer (a multiple of `height` for double or
    /// triple buffering, see [`Framebuffer::swap`]).
    pub virtual_height: u32,
    /// Bits per pixel.
    pub depth: Depth,
    /// Component order.
    pub pixel_order: PixelOrder,
    /// Alpha byte meaning.
    pub alpha_mode: AlphaMode,
    /// Display to allocate on (an id from [`display_id`]); `None` for the
    /// firmware's default.
    pub display: Option<u32>,
}

impl FramebufferConfig {
    /// A single-buffered framebuffer of `width` x `height` at `depth`, BGR,
    /// alpha ignored.
    pub const fn new(width: u32, height: u32, depth: Depth) -> Self {
        Self {
            width,
            height,
            virtual_height: height,
            depth,
            pixel_order: PixelOrder::Bgr,
            alpha_mode: AlphaMode::Ignored,
            display: None,
        }
    }

    /// The same with a virtual buffer twice as high, for [`Framebuffer::swap`].
    pub const fn double_buffered(mut self) -> Self {
        self.virtual_height = 2 * self.height;
        self
    }

    /// The same on display `id`.
    pub const fn on_display(mut self, id: u32) -> Self {
        self.display = Some(id);
        self
    }

    /// The same with `order`.
    pub const fn with_pixel_order(mut self, order: PixelOrder) -> Self {
        self.pixel_order = order;
        self
    }

    /// The same with `mode`.
    pub const fn with_alpha_mode(mut self, mode: AlphaMode) -> Self {
        self.alpha_mode = mode;
        self
    }
}

/// Resolution the firmware set up for the attached display (from EDID or
/// config.txt), as (width, height).
pub fn display_size() -> Result<(u32, u32), Error> {
    let mut r = [0u32; 2];
    mailbox::call(tag::FRAMEBUFFER_GET_PHYSICAL_WIDTH_HEIGHT, &[], &mut r)?;
    Ok((r[0], r[1]))
}

/// Number of displays the firmware drives.
pub fn num_displays() -> Result<u32, Error> {
    let mut r = [0u32; 1];
    mailbox::call(tag::FRAMEBUFFER_GET_NUM_DISPLAYS, &[], &mut r)?;
    Ok(r[0])
}

/// Id of display number `index` (0..[`num_displays`]); 2 = HDMI0,
/// 7 = HDMI1 on the Pi 4 (firmware display ids).
pub fn display_id(index: u32) -> Result<u32, Error> {
    let mut r = [0u32; 1];
    mailbox::call(tag::FRAMEBUFFER_GET_DISPLAY_ID, &[index], &mut r)?;
    Ok(r[0])
}

/// A framebuffer allocated by the firmware.
#[derive(Debug)]
pub struct Framebuffer {
    pub(super) base: *mut u8,
    pub(super) size: usize,
    pub(super) width: u32,
    pub(super) height: u32,
    pub(super) virtual_width: u32,
    pub(super) virtual_height: u32,
    pub(super) pitch: u32,
    pub(super) depth: Depth,
    pub(super) pixel_order: PixelOrder,
    pub(super) display: Option<u32>,
    /// First row of the buffer that drawing goes to.
    pub(super) draw_row: u32,
    /// First row currently scanned out.
    pub(super) shown_row: u32,
}

// SAFETY: owns the buffer; the firmware only reads it.
unsafe impl Send for Framebuffer {}

impl Framebuffer {
    /// Allocates a framebuffer. The firmware may round sizes or refuse
    /// depths; the actual values are in the accessors.
    pub fn new(config: FramebufferConfig) -> Result<Self, Error> {
        let FramebufferConfig {
            width,
            height,
            virtual_height,
            depth,
            pixel_order,
            alpha_mode,
            display,
        } = config;
        let mut msg = PropertyMessage::<64>::new();
        if let Some(id) = display {
            msg.add(tag::FRAMEBUFFER_SET_DISPLAY_NUM, &[id], 1)?;
        }
        let phys = msg.add(
            tag::FRAMEBUFFER_SET_PHYSICAL_WIDTH_HEIGHT,
            &[width, height],
            2,
        )?;
        let virt = msg.add(
            tag::FRAMEBUFFER_SET_VIRTUAL_WIDTH_HEIGHT,
            &[width, virtual_height.max(height)],
            2,
        )?;
        let dep = msg.add(tag::FRAMEBUFFER_SET_DEPTH, &[depth as u32], 1)?;
        let order = msg.add(tag::FRAMEBUFFER_SET_PIXEL_ORDER, &[pixel_order as u32], 1)?;
        msg.add(tag::FRAMEBUFFER_SET_ALPHA_MODE, &[alpha_mode as u32], 1)?;
        msg.add(tag::FRAMEBUFFER_SET_VIRTUAL_OFFSET, &[0, 0], 2)?;
        msg.add(tag::FRAMEBUFFER_SET_OVERSCAN, &[0, 0, 0, 0], 4)?;
        let alloc = msg.add(tag::FRAMEBUFFER_ALLOCATE, &[4096], 2)?;
        let pitch = msg.add(tag::FRAMEBUFFER_GET_PITCH, &[], 1)?;
        msg.send()?;

        let a = msg.response(alloc)?;
        if a.len() < 2 || a[0] == 0 || a[1] == 0 {
            return Err(Error::Failed(tag::FRAMEBUFFER_ALLOCATE));
        }
        let p = msg.response(phys)?;
        let v = msg.response(virt)?;
        let d = msg.response(dep)?;
        let o = msg.response(order)?;
        let pitch = msg.response(pitch)?[0];
        let depth = Depth::from_bits(d[0]).ok_or(Error::Failed(d[0]))?;
        let fb = Self {
            base: mailbox::bus_to_phys(a[0]) as *mut u8,
            size: a[1] as usize,
            width: p[0],
            height: p[1],
            virtual_width: v[0],
            virtual_height: v[1],
            pitch,
            depth,
            pixel_order: if o[0] == 1 {
                PixelOrder::Rgb
            } else {
                PixelOrder::Bgr
            },
            display,
            draw_row: 0,
            shown_row: 0,
        };
        if fb.pitch == 0 || (fb.pitch as usize) * (fb.virtual_height as usize) > fb.size {
            return Err(Error::Failed(tag::FRAMEBUFFER_GET_PITCH));
        }
        Ok(fb)
    }

    /// Visible width in pixels.
    pub fn width(&self) -> u32 {
        self.width
    }

    /// Visible height in pixels.
    pub fn height(&self) -> u32 {
        self.height
    }

    /// Virtual buffer size as (width, height).
    pub fn virtual_size(&self) -> (u32, u32) {
        (self.virtual_width, self.virtual_height)
    }

    /// Bytes per row.
    pub fn pitch(&self) -> u32 {
        self.pitch
    }

    /// Bits per pixel.
    pub fn depth(&self) -> Depth {
        self.depth
    }

    /// Component order.
    pub fn pixel_order(&self) -> PixelOrder {
        self.pixel_order
    }

    /// ARM physical address of the buffer.
    pub fn address(&self) -> usize {
        self.base as usize
    }

    /// Buffer size in bytes.
    pub fn size(&self) -> usize {
        self.size
    }

    /// The whole (virtual) buffer.
    pub fn buffer(&mut self) -> &mut [u8] {
        // SAFETY: the firmware gave us `size` bytes at `base`.
        unsafe { core::slice::from_raw_parts_mut(self.base, self.size) }
    }

    /// Number of screens the virtual buffer holds.
    pub fn buffer_count(&self) -> u32 {
        (self.virtual_height / self.height.max(1)).max(1)
    }

    /// Native color value for `r, g, b` in this framebuffer's format (for
    /// 8 bit: the palette index nearest to a 3-3-2 palette, see
    /// [`Self::set_palette_332`]).
    pub fn color(&self, r: u8, g: u8, b: u8) -> u32 {
        pack(self.depth, self.pixel_order, r, g, b)
    }

    fn offset(&self, x: u32, y: u32) -> usize {
        (self.draw_row + y) as usize * self.pitch as usize + x as usize * self.depth.bytes()
    }

    /// Writes the native color `color` at (`x`, `y`) of the draw buffer.
    /// Out-of-range coordinates are ignored.
    #[inline]
    pub fn set_pixel(&mut self, x: u32, y: u32, color: u32) {
        if x >= self.width || y >= self.height {
            return;
        }
        let off = self.offset(x, y);
        // SAFETY: inside the buffer: x < width, y < height, rows checked in
        // `new` against the allocation size.
        unsafe { write_pixel(self.base.add(off), self.depth, color) };
    }

    /// Reads the native color at (`x`, `y`) of the draw buffer.
    pub fn pixel(&self, x: u32, y: u32) -> Option<u32> {
        if x >= self.width || y >= self.height {
            return None;
        }
        let off = self.offset(x, y);
        // SAFETY: as in `set_pixel`.
        Some(unsafe { read_pixel(self.base.add(off), self.depth) })
    }

    /// Fills a rectangle of the draw buffer with `color` (clipped).
    pub fn fill_rect(&mut self, x: u32, y: u32, w: u32, h: u32, color: u32) {
        let x_end = x.saturating_add(w).min(self.width);
        let y_end = y.saturating_add(h).min(self.height);
        if x >= x_end || y >= y_end {
            return;
        }
        for row in y..y_end {
            let start = self.offset(x, row);
            // SAFETY: clipped to the visible draw buffer.
            unsafe {
                let p = self.base.add(start);
                match self.depth {
                    Depth::Bpp32 => {
                        let p = p as *mut u32;
                        for i in 0..(x_end - x) as usize {
                            p.add(i).write_volatile(color);
                        }
                    }
                    Depth::Bpp16 => {
                        let p = p as *mut u16;
                        for i in 0..(x_end - x) as usize {
                            p.add(i).write_volatile(color as u16);
                        }
                    }
                    d => {
                        for i in 0..(x_end - x) as usize {
                            write_pixel(p.add(i * d.bytes()), d, color);
                        }
                    }
                }
            }
        }
    }

    /// Fills the visible draw buffer with `color`.
    pub fn fill(&mut self, color: u32) {
        self.fill_rect(0, 0, self.width, self.height, color);
    }

    /// Fills the visible draw buffer with black.
    pub fn clear(&mut self) {
        self.fill(0);
    }

    /// Moves rows `src..src + rows` of the draw buffer to `dst` (for
    /// scrolling).
    pub fn copy_rows(&mut self, src: u32, dst: u32, rows: u32) {
        let pitch = self.pitch as usize;
        let rows = rows
            .min(self.height.saturating_sub(src))
            .min(self.height.saturating_sub(dst));
        let s = (self.draw_row + src) as usize * pitch;
        let d = (self.draw_row + dst) as usize * pitch;
        let n = rows as usize * pitch;
        self.buffer().copy_within(s..s + n, d);
    }

    /// Writes the whole draw buffer back from the data cache, so the
    /// display shows it.
    pub fn flush(&self) {
        let start = self.draw_row as usize * self.pitch as usize;
        let len = self.height as usize * self.pitch as usize;
        cache::clean(self.base.wrapping_add(start), len);
    }

    /// Writes the rows covering a rectangle back from the data cache.
    pub fn flush_rect(&self, x: u32, y: u32, w: u32, h: u32) {
        let y_end = y.saturating_add(h).min(self.height);
        let x_end = x.saturating_add(w).min(self.width);
        if x >= x_end || y >= y_end {
            return;
        }
        for row in y..y_end {
            let off = self.offset(x, row);
            cache::clean(
                self.base.wrapping_add(off),
                (x_end - x) as usize * self.depth.bytes(),
            );
        }
    }

    /// Shows the screen starting at virtual row `y` (panning, or page
    /// flipping with a double-height virtual buffer).
    pub fn pan(&mut self, y: u32) -> Result<(), Error> {
        let mut msg = PropertyMessage::<16>::new();
        if let Some(id) = self.display {
            msg.add(tag::FRAMEBUFFER_SET_DISPLAY_NUM, &[id], 1)?;
        }
        let h = msg.add(tag::FRAMEBUFFER_SET_VIRTUAL_OFFSET, &[0, y], 2)?;
        msg.send()?;
        self.shown_row = msg.response(h)?.get(1).copied().unwrap_or(y);
        Ok(())
    }

    /// Double buffering: flushes the draw buffer, shows it and makes the
    /// next screen of the virtual buffer the draw buffer. With a
    /// single-height buffer this just flushes.
    pub fn swap(&mut self) -> Result<(), Error> {
        self.flush();
        let count = self.buffer_count();
        if count < 2 {
            return Ok(());
        }
        let shown = self.draw_row;
        self.pan(shown)?;
        self.draw_row = (shown + self.height) % (self.height * count);
        Ok(())
    }

    /// First virtual row that drawing goes to.
    pub fn draw_row(&self) -> u32 {
        self.draw_row
    }

    /// First virtual row on screen.
    pub fn shown_row(&self) -> u32 {
        self.shown_row
    }

    /// Waits for the next vertical sync (FRAMEBUFFER_SET_VSYNC, as Linux'
    /// `FBIO_WAITFORVSYNC`). Firmware without support returns an error.
    pub fn wait_vsync(&self) -> Result<(), Error> {
        let mut r = [0u32; 1];
        mailbox::call(tag::FRAMEBUFFER_SET_VSYNC, &[0], &mut r)?;
        Ok(())
    }

    /// Blanks (true) or unblanks the display.
    pub fn blank(&self, on: bool) -> Result<(), Error> {
        let mut r = [0u32; 1];
        mailbox::call(tag::FRAMEBUFFER_BLANK, &[on as u32], &mut r)?;
        Ok(())
    }

    /// Sets palette entries `start..start + colors.len()` (8-bit depth;
    /// `0x00RRGGBB` per entry, at most 256).
    pub fn set_palette(&mut self, start: u32, colors: &[u32]) -> Result<(), Error> {
        if start as usize + colors.len() > 256 || colors.is_empty() {
            return Err(Error::TooLong);
        }
        let mut msg = PropertyMessage::<{ 256 + 8 }>::new();
        let mut req = [0u32; 258];
        req[0] = start;
        req[1] = colors.len() as u32;
        // Firmware palette entries are 0xAABBGGRR.
        for (i, &c) in colors.iter().enumerate() {
            let (r, g, b) = ((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
            req[2 + i] = 0xFF00_0000 | b << 16 | g << 8 | r;
        }
        let h = msg.add(
            tag::FRAMEBUFFER_SET_PALETTE,
            &req[..2 + colors.len()],
            2 + colors.len(),
        )?;
        msg.send()?;
        match msg.response(h)?.first() {
            Some(0) | None => Ok(()),
            Some(&e) => Err(Error::Failed(e)),
        }
    }

    /// Loads a 3-3-2 RGB palette, matching [`Self::color`] at 8 bit.
    pub fn set_palette_332(&mut self) -> Result<(), Error> {
        let mut pal = [0u32; 256];
        for (i, p) in pal.iter_mut().enumerate() {
            let r = ((i >> 5) & 7) as u32 * 255 / 7;
            let g = ((i >> 2) & 7) as u32 * 255 / 7;
            let b = (i & 3) as u32 * 255 / 3;
            *p = r << 16 | g << 8 | b;
        }
        self.set_palette(0, &pal)
    }

    /// Gives the buffer back to the firmware.
    pub fn release(self) -> Result<(), Error> {
        mailbox::call(tag::FRAMEBUFFER_RELEASE, &[], &mut [])?;
        Ok(())
    }
}

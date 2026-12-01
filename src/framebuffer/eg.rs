//! embedded-graphics `DrawTarget` implementations.

use super::*;
use embedded_graphics_core::Pixel;
use embedded_graphics_core::draw_target::DrawTarget;
use embedded_graphics_core::geometry::{Dimensions, OriginDimensions, Size};
use embedded_graphics_core::pixelcolor::{Rgb565, Rgb888, RgbColor};
use embedded_graphics_core::primitives::Rectangle;

impl OriginDimensions for Framebuffer {
    fn size(&self) -> Size {
        Size::new(self.width, self.height)
    }
}

/// Draws `Rgb888` colors, converted to the native depth. Call
/// [`Framebuffer::flush`] (or `swap`) when the frame is complete.
impl DrawTarget for Framebuffer {
    type Color = Rgb888;
    type Error = core::convert::Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Rgb888>>,
    {
        for Pixel(p, c) in pixels {
            if p.x >= 0 && p.y >= 0 {
                let color = self.color(c.r(), c.g(), c.b());
                self.set_pixel(p.x as u32, p.y as u32, color);
            }
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Rgb888) -> Result<(), Self::Error> {
        let area = area.intersection(&self.bounding_box());
        if area.size.width > 0 && area.size.height > 0 {
            let native = self.color(color.r(), color.g(), color.b());
            self.fill_rect(
                area.top_left.x as u32,
                area.top_left.y as u32,
                area.size.width,
                area.size.height,
                native,
            );
        }
        Ok(())
    }

    fn clear(&mut self, color: Rgb888) -> Result<(), Self::Error> {
        let native = self.color(color.r(), color.g(), color.b());
        self.fill(native);
        Ok(())
    }
}

/// A 16-bit framebuffer as an `Rgb565` draw target (no color
/// conversion). Create with [`Framebuffer::as_rgb565`].
#[derive(Debug)]
pub struct Rgb565Target<'a>(pub(super) &'a mut Framebuffer);

impl Framebuffer {
    /// The framebuffer as an `Rgb565` draw target; `None` unless the
    /// depth is 16 bit.
    pub fn as_rgb565(&mut self) -> Option<Rgb565Target<'_>> {
        (self.depth == Depth::Bpp16).then_some(Rgb565Target(self))
    }
}

impl OriginDimensions for Rgb565Target<'_> {
    fn size(&self) -> Size {
        Size::new(self.0.width, self.0.height)
    }
}

impl DrawTarget for Rgb565Target<'_> {
    type Color = Rgb565;
    type Error = core::convert::Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Rgb565>>,
    {
        use embedded_graphics_core::pixelcolor::raw::{RawData, RawU16};
        for Pixel(p, c) in pixels {
            if p.x >= 0 && p.y >= 0 {
                self.0
                    .set_pixel(p.x as u32, p.y as u32, RawU16::from(c).into_inner() as u32);
            }
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Self::Error> {
        use embedded_graphics_core::pixelcolor::raw::{RawData, RawU16};
        let area = area.intersection(&self.bounding_box());
        if area.size.width > 0 && area.size.height > 0 {
            self.0.fill_rect(
                area.top_left.x as u32,
                area.top_left.y as u32,
                area.size.width,
                area.size.height,
                RawU16::from(color).into_inner() as u32,
            );
        }
        Ok(())
    }
}

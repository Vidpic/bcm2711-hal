//! Pixel formats, color packing and raw pixel access.

/// Bits per pixel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Depth {
    /// 8-bit palette indices.
    Bpp8 = 8,
    /// RGB565.
    Bpp16 = 16,
    /// 24-bit packed.
    Bpp24 = 24,
    /// 32-bit with alpha byte.
    Bpp32 = 32,
}

impl Depth {
    /// Bytes per pixel.
    pub const fn bytes(self) -> usize {
        self as usize / 8
    }

    pub(super) fn from_bits(bits: u32) -> Option<Self> {
        Some(match bits {
            8 => Depth::Bpp8,
            16 => Depth::Bpp16,
            24 => Depth::Bpp24,
            32 => Depth::Bpp32,
            _ => return None,
        })
    }
}

/// Order of the color components (`BCM2835_MBOX_PIXEL_ORDER_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PixelOrder {
    /// Blue in the lowest byte (`0xAARRGGBB` words at 32 bit).
    Bgr = 0,
    /// Red in the lowest byte.
    Rgb = 1,
}

/// Meaning of the alpha byte at 32 bit (`BCM2835_MBOX_ALPHA_MODE_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AlphaMode {
    /// Alpha 0 is opaque.
    ZeroOpaque = 0,
    /// Alpha 0 is transparent.
    ZeroTransparent = 1,
    /// The alpha byte is ignored.
    Ignored = 2,
}

/// Packs `r, g, b` into the native format of `depth` / `order`.
pub const fn pack(depth: Depth, order: PixelOrder, r: u8, g: u8, b: u8) -> u32 {
    let (lo, hi) = match order {
        PixelOrder::Bgr => (b as u32, r as u32),
        PixelOrder::Rgb => (r as u32, b as u32),
    };
    match depth {
        Depth::Bpp32 => 0xFF00_0000 | hi << 16 | (g as u32) << 8 | lo,
        Depth::Bpp24 => hi << 16 | (g as u32) << 8 | lo,
        Depth::Bpp16 => ((r as u32 >> 3) << 11) | ((g as u32 >> 2) << 5) | (b as u32 >> 3),
        Depth::Bpp8 => ((r as u32 >> 5) << 5) | ((g as u32 >> 5) << 2) | (b as u32 >> 6),
    }
}

/// # Safety
/// `p` must point to `depth.bytes()` writable bytes.
#[inline]
pub(super) unsafe fn write_pixel(p: *mut u8, depth: Depth, color: u32) {
    unsafe {
        match depth {
            Depth::Bpp32 => (p as *mut u32).write_volatile(color),
            Depth::Bpp16 => (p as *mut u16).write_volatile(color as u16),
            Depth::Bpp24 => {
                p.write_volatile(color as u8);
                p.add(1).write_volatile((color >> 8) as u8);
                p.add(2).write_volatile((color >> 16) as u8);
            }
            Depth::Bpp8 => p.write_volatile(color as u8),
        }
    }
}

/// # Safety
/// `p` must point to `depth.bytes()` readable bytes.
#[inline]
pub(super) unsafe fn read_pixel(p: *const u8, depth: Depth) -> u32 {
    unsafe {
        match depth {
            Depth::Bpp32 => (p as *const u32).read_volatile(),
            Depth::Bpp16 => (p as *const u16).read_volatile() as u32,
            Depth::Bpp24 => {
                p.read_volatile() as u32
                    | (p.add(1).read_volatile() as u32) << 8
                    | (p.add(2).read_volatile() as u32) << 16
            }
            Depth::Bpp8 => p.read_volatile() as u32,
        }
    }
}

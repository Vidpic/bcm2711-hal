//! Unit tests for pixel packing, pixel access and the font.

use super::*;

#[test]
fn packing() {
    assert_eq!(
        pack(Depth::Bpp32, PixelOrder::Bgr, 0x12, 0x34, 0x56),
        0xFF12_3456
    );
    assert_eq!(
        pack(Depth::Bpp32, PixelOrder::Rgb, 0x12, 0x34, 0x56),
        0xFF56_3412
    );
    assert_eq!(
        pack(Depth::Bpp24, PixelOrder::Bgr, 0x12, 0x34, 0x56),
        0x12_3456
    );
    assert_eq!(
        pack(Depth::Bpp16, PixelOrder::Bgr, 0xFF, 0x00, 0x00),
        0xF800
    );
    assert_eq!(
        pack(Depth::Bpp16, PixelOrder::Bgr, 0x00, 0xFF, 0x00),
        0x07E0
    );
    assert_eq!(pack(Depth::Bpp8, PixelOrder::Bgr, 0xFF, 0xFF, 0xFF), 0xFF);
}

#[test]
fn pixel_access_and_rect() {
    let mut mem = std::vec![0u8; 16 * 4 * 4];
    let mut fb = Framebuffer {
        base: mem.as_mut_ptr(),
        size: mem.len(),
        width: 10,
        height: 4,
        virtual_width: 10,
        virtual_height: 4,
        pitch: 64,
        depth: Depth::Bpp32,
        pixel_order: PixelOrder::Bgr,
        display: None,
        draw_row: 0,
        shown_row: 0,
    };
    fb.set_pixel(1, 2, 0xAABBCCDD);
    assert_eq!(fb.pixel(1, 2), Some(0xAABBCCDD));
    assert_eq!(&mem[2 * 64 + 4..2 * 64 + 8], &[0xDD, 0xCC, 0xBB, 0xAA]);
    fb.set_pixel(10, 0, 1); // clipped
    fb.fill_rect(8, 3, 5, 5, 7);
    assert_eq!(fb.pixel(9, 3), Some(7));
    assert_eq!(fb.pixel(7, 3), Some(0));
    fb.copy_rows(3, 0, 1);
    assert_eq!(fb.pixel(9, 0), Some(7));
}

#[test]
fn font_shapes() {
    assert_eq!(FONT_5X7.len(), 126 - 32 + 1);
    assert_eq!(glyph('A'), &[0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11]);
    assert_eq!(glyph('\u{e9}'), glyph('?'));
    // No glyph uses bits beyond the 5-pixel width.
    assert!(FONT_5X7.iter().flatten().all(|&row| row < 0x20));
}

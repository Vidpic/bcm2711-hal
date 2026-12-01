//! Scrolling text console on a framebuffer.

use super::{CELL_HEIGHT, CELL_WIDTH, Framebuffer, GLYPH_WIDTH, glyph};

/// A scrolling text console on a [`Framebuffer`], implementing
/// `core::fmt::Write`. Handles `\n`, `\r`, `\t` and backspace; text wraps at
/// the right edge, the screen scrolls at the bottom. Each `write_str`
/// flushes the rows it touched.
#[derive(Debug)]
pub struct Console<'a> {
    fb: &'a mut Framebuffer,
    scale: u32,
    col: u32,
    row: u32,
    fg: u32,
    bg: u32,
}

impl<'a> Console<'a> {
    /// A console with glyphs scaled by `scale` (1 = 6x8 pixel cells; 2 or 3
    /// read well on 1080p), white on black, starting at the top left.
    pub fn new(fb: &'a mut Framebuffer, scale: u32) -> Self {
        let fg = fb.color(0xFF, 0xFF, 0xFF);
        Self {
            fb,
            scale: scale.max(1),
            col: 0,
            row: 0,
            fg,
            bg: 0,
        }
    }

    /// Sets the text colors (native values, see [`Framebuffer::color`]).
    pub fn set_colors(&mut self, fg: u32, bg: u32) {
        self.fg = fg;
        self.bg = bg;
    }

    /// Columns and rows.
    pub fn size(&self) -> (u32, u32) {
        (
            self.fb.width() / (CELL_WIDTH * self.scale),
            self.fb.height() / (CELL_HEIGHT * self.scale),
        )
    }

    /// Moves the cursor.
    pub fn set_cursor(&mut self, col: u32, row: u32) {
        let (cols, rows) = self.size();
        self.col = col.min(cols.saturating_sub(1));
        self.row = row.min(rows.saturating_sub(1));
    }

    /// Clears the screen and homes the cursor.
    pub fn clear(&mut self) {
        self.fb.fill(self.bg);
        self.fb.flush();
        self.col = 0;
        self.row = 0;
    }

    /// The framebuffer underneath.
    pub fn framebuffer(&mut self) -> &mut Framebuffer {
        self.fb
    }

    fn draw_char(&mut self, c: char) {
        let s = self.scale;
        let x0 = self.col * CELL_WIDTH * s;
        let y0 = self.row * CELL_HEIGHT * s;
        let g = glyph(c);
        self.fb
            .fill_rect(x0, y0, CELL_WIDTH * s, CELL_HEIGHT * s, self.bg);
        for (gy, bits) in g.iter().enumerate() {
            for gx in 0..GLYPH_WIDTH {
                if bits & (0x10 >> gx) != 0 {
                    self.fb
                        .fill_rect(x0 + gx * s, y0 + gy as u32 * s, s, s, self.fg);
                }
            }
        }
    }

    fn newline(&mut self) {
        self.col = 0;
        let (_, rows) = self.size();
        if self.row + 1 < rows {
            self.row += 1;
            return;
        }
        // Scroll one text row up.
        let line = CELL_HEIGHT * self.scale;
        let used = rows * line;
        self.fb.copy_rows(line, 0, used - line);
        self.fb
            .fill_rect(0, used - line, self.fb.width(), line, self.bg);
        self.fb.flush();
    }
}

impl core::fmt::Write for Console<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let (cols, rows) = self.size();
        if cols == 0 || rows == 0 {
            return Ok(());
        }
        let first_row = self.row;
        let mut scrolled = false;
        for c in s.chars() {
            match c {
                '\n' => {
                    scrolled |= self.row + 1 >= rows;
                    self.newline();
                }
                '\r' => self.col = 0,
                '\t' => {
                    self.col = (self.col + 8) & !7;
                    if self.col >= cols {
                        scrolled |= self.row + 1 >= rows;
                        self.newline();
                    }
                }
                '\u{8}' => self.col = self.col.saturating_sub(1),
                c => {
                    if self.col >= cols {
                        scrolled |= self.row + 1 >= rows;
                        self.newline();
                    }
                    self.draw_char(c);
                    self.col += 1;
                }
            }
        }
        if !scrolled {
            let line = CELL_HEIGHT * self.scale;
            let y = first_row * line;
            let h = (self.row + 1 - first_row.min(self.row)) * line;
            self.fb.flush_rect(0, y, self.fb.width(), h);
        } else {
            self.fb.flush();
        }
        Ok(())
    }
}

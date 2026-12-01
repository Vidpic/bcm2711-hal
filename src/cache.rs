//! Data cache maintenance for sharing memory with DMA engines and the
//! VideoCore.
//!
//! The `rt` MMU setup maps RAM write-back cacheable, except the `.dma`
//! section, which is non-cacheable and needs none of this. For buffers
//! elsewhere:
//!
//! - before a device reads memory the CPU wrote: [`clean`]
//! - before the CPU reads memory a device wrote: [`invalidate`] (after the
//!   transfer, and also before it if the lines may be dirty)

use crate::arch;

/// Cortex-A72 data cache line size.
pub const LINE: usize = 64;

fn lines(start: usize, len: usize) -> impl Iterator<Item = usize> {
    let first = start & !(LINE - 1);
    let end = start + len;
    (first..end).step_by(LINE)
}

/// Writes dirty lines covering `[start, start + len)` back to RAM.
pub fn clean(start: *const u8, len: usize) {
    arch::dsb();
    for line in lines(start as usize, len) {
        arch::dc_cvac(line);
    }
    arch::dsb();
}

/// Discards the lines covering `[start, start + len)`.
///
/// Lines only partly covered are cleaned and invalidated instead, so data
/// next to the buffer survives. Buffers for device writes should still be
/// cache-line aligned, or the neighbours can overwrite what the device
/// wrote.
pub fn invalidate(start: *mut u8, len: usize) {
    let start = start as usize;
    let end = start + len;
    arch::dsb();
    for line in lines(start, len) {
        if line < start || line + LINE > end {
            arch::dc_civac(line);
        } else {
            arch::dc_ivac(line);
        }
    }
    arch::dsb();
}

/// Cleans and invalidates the lines covering `[start, start + len)`.
pub fn clean_invalidate(start: *const u8, len: usize) {
    arch::dsb();
    for line in lines(start as usize, len) {
        arch::dc_civac(line);
    }
    arch::dsb();
}

/// [`clean`] for a value.
pub fn clean_obj<T: ?Sized>(obj: &T) {
    clean(obj as *const T as *const u8, core::mem::size_of_val(obj));
}

/// [`clean_invalidate`] for a value.
pub fn clean_invalidate_obj<T: ?Sized>(obj: &T) {
    clean_invalidate(obj as *const T as *const u8, core::mem::size_of_val(obj));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_iteration() {
        let v: std::vec::Vec<_> = lines(0x1010, 0x80).collect();
        assert_eq!(v, [0x1000, 0x1040, 0x1080]);
        assert_eq!(lines(0x1000, 0x40).count(), 1);
    }
}

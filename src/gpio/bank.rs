//! Whole-bank access for fast parallel I/O.

use super::*;

/// Sets the pins whose bits are set in `set` and clears those in
/// `clear`, in bank `n` (0: GPIO 0-31, 1: GPIO 32-57). Two register
/// writes, set first.
pub fn write(n: usize, set: u32, clear: u32) {
    if set != 0 {
        regs().write(GPSET0 + 4 * n, set);
    }
    if clear != 0 {
        regs().write(GPCLR0 + 4 * n, clear);
    }
}

/// Levels of the pins of bank `n`.
pub fn read(n: usize) -> u32 {
    regs().read(GPLEV0 + 4 * n)
}

/// Latched events of bank `n`.
pub fn events(n: usize) -> u32 {
    regs().read(GPEDS0 + 4 * n)
}

/// Clears the events in `mask` of bank `n`.
pub fn clear_events(n: usize, mask: u32) {
    regs().write(GPEDS0 + 4 * n, mask);
}

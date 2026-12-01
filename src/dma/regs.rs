//! Register offsets and bits, length limits and register block accessors.

use crate::pac::{DMA, Mmio, Peripheral};

// --- Global registers (offsets from DMA0_BASE) ---
pub(super) const INT_STATUS: usize = 0xFE0;
pub(super) const ENABLE: usize = 0xFF0;

// --- Normal / Lite channel registers ---
pub(super) const CS: usize = 0x00;
pub(super) const CONBLK_AD: usize = 0x04;
pub(super) const TXFR_LEN: usize = 0x14;
pub(super) const DEBUG: usize = 0x20;

pub(super) const CS_ACTIVE: u32 = 1 << 0;
pub(super) const CS_END: u32 = 1 << 1;
pub(super) const CS_INT: u32 = 1 << 2;
pub(super) const CS_WAITING_FOR_WRITES: u32 = 1 << 6;
pub(super) const CS_ERROR: u32 = 1 << 8;
pub(super) const CS_WAIT_FOR_OUTSTANDING_WRITES: u32 = 1 << 28;
pub(super) const CS_DISDEBUG: u32 = 1 << 29;
pub(super) const CS_RESET: u32 = 1 << 31;
/// AXI priority 8, panic priority 15 (as Linux' bcm2835-dma).
pub(super) const CS_PRIORITIES: u32 = (8 << 16) | (15 << 20);
/// RW fields of CS that an acknowledge must write back unchanged.
pub(super) const CS_KEEP: u32 =
    CS_ACTIVE | 0x00FF_0000 | CS_WAIT_FOR_OUTSTANDING_WRITES | CS_DISDEBUG;

pub(super) const DEBUG_ERRORS: u32 = 0b111;

// --- DMA4 channel registers ---
pub(super) const D4_CS: usize = 0x00;
pub(super) const D4_CB: usize = 0x04;
pub(super) const D4_DEBUG: usize = 0x0C;
pub(super) const D4_LEN: usize = 0x24;

pub(super) const D4_CS_ERROR: u32 = 1 << 10;
/// Outstanding AXI transactions (datasheet DMA4 CS bit 25).
pub(super) const D4_CS_OUTSTANDING: u32 = 1 << 25;
/// QOS 8, panic QOS 15.
pub(super) const D4_CS_QOS: u32 = (8 << 16) | (15 << 20);
pub(super) const D4_DEBUG_RESET: u32 = 1 << 23;
pub(super) const D4_DEBUG_ERRORS: u32 = 0b1111;

/// PACTL_CS (bus 0x7E20_4E00): DREQ multiplexers and the peripheral IRQ
/// summary.
pub(super) const PACTL_CS: usize = 0xFE20_4E00;

/// Largest TXFR_LEN of a normal channel in linear mode (30 bits).
pub const MAX_LEN: usize = (1 << 30) - 1;
/// Largest TXFR_LEN of a Lite channel (16 bits).
pub const MAX_LEN_LITE: usize = 0xFFFF;
/// Largest LEN of a DMA4 channel in linear mode (30 bits).
pub const MAX_LEN_DMA4: usize = (1 << 30) - 1;

/// Bounded number of polls when waiting for a channel to stop.
pub(super) const STOP_POLLS: u32 = 1_000_000;

pub(super) fn regs() -> Mmio {
    DMA::regs()
}

pub(super) fn channel_regs(n: u8) -> Mmio {
    Mmio::new(DMA::BASE + 0x100 * n as usize)
}

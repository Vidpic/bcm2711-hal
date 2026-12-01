//! The channel types, their common trait and shared start helpers.

use super::regs::*;
use super::{BusErrors, Error};
use crate::cache;
use crate::pac::Mmio;
use crate::typelevel::Sealed;

/// Operations common to all channel types.
pub trait DmaChannel: Sealed {
    /// Channel number (0-14).
    const ID: u8;
    /// VideoCore peripheral IRQ of the channel (GIC SPI id = 96 + this).
    const VC_IRQ: u8;

    /// Register block of the channel.
    fn regs(&self) -> Mmio {
        channel_regs(Self::ID)
    }

    /// Whether the channel is running a transfer.
    fn is_active(&self) -> bool {
        self.regs().read(CS) & CS_ACTIVE != 0
    }

    /// Whether the channel has its interrupt flag set.
    fn interrupt_pending(&self) -> bool {
        self.regs().read(CS) & CS_INT != 0
    }

    /// Clears the interrupt flag, leaving a running transfer running.
    fn ack_interrupt(&mut self) {
        let r = self.regs();
        critical_section::with(|_| {
            let cs = r.read(CS);
            r.write(CS, (cs & CS_KEEP) | CS_INT);
        });
    }

    /// Stops the current transfer and resets the channel.
    fn abort(&mut self);

    /// Error flags latched since the last call, cleared by reading.
    fn take_errors(&mut self) -> Option<BusErrors>;
}

pub(super) fn enable_engine(n: u8) {
    critical_section::with(|_| regs().set_bits(ENABLE, 1 << n));
}

/// Bitmask of channels with a pending interrupt (INT_STATUS, bit n =
/// channel n).
pub fn pending_interrupts() -> u16 {
    regs().read(INT_STATUS) as u16
}

/// A normal (0-6) or Lite (7-10) channel.
#[derive(Debug)]
pub struct Channel<const N: u8> {
    pub(super) _private: (),
}

/// A DMA4 channel (11-14).
#[derive(Debug)]
pub struct Dma4Channel<const N: u8> {
    pub(super) _private: (),
}

pub(super) const fn legacy_vc_irq(n: u8) -> u8 {
    match n {
        0..=6 => 16 + n,
        7 | 8 => 23,
        _ => 24,
    }
}

impl<const N: u8> Sealed for Channel<N> {}
impl<const N: u8> Sealed for Dma4Channel<N> {}

impl<const N: u8> DmaChannel for Channel<N> {
    const ID: u8 = N;
    const VC_IRQ: u8 = legacy_vc_irq(N);

    fn abort(&mut self) {
        let r = self.regs();
        // Pause, let outstanding writes drain, then reset.
        r.write(CS, 0);
        for _ in 0..STOP_POLLS {
            if r.read(CS) & CS_WAITING_FOR_WRITES == 0 {
                break;
            }
        }
        r.write(CONBLK_AD, 0);
        r.write(CS, CS_RESET);
    }

    fn take_errors(&mut self) -> Option<BusErrors> {
        let r = self.regs();
        if r.read(CS) & CS_ERROR == 0 {
            return None;
        }
        let e = r.read(DEBUG) & DEBUG_ERRORS;
        r.write(DEBUG, e);
        Some(BusErrors(e))
    }
}

impl<const N: u8> DmaChannel for Dma4Channel<N> {
    const ID: u8 = N;
    const VC_IRQ: u8 = 14 + N;

    fn abort(&mut self) {
        let r = self.regs();
        // Sequence of Linux' bcm2835_dma_abort for 40-bit channels: a zero
        // CB address means idle (ACTIVE is not a reliable indicator); pause
        // by clearing ACTIVE, wait until no AXI transactions are
        // outstanding (CS bit 25), restore CS, reset through DEBUG.
        if r.read(D4_CB) == 0 {
            return;
        }
        r.write(D4_CS, r.read(D4_CS) & !CS_ACTIVE);
        for _ in 0..STOP_POLLS {
            if r.read(D4_CS) & D4_CS_OUTSTANDING == 0 {
                break;
            }
        }
        r.write(D4_CS, 0);
        critical_section::with(|_| r.set_bits(D4_DEBUG, D4_DEBUG_RESET));
    }

    fn take_errors(&mut self) -> Option<BusErrors> {
        let r = self.regs();
        if r.read(D4_CS) & D4_CS_ERROR == 0 {
            return None;
        }
        // The error flags clear on read.
        Some(BusErrors(r.read(D4_DEBUG) & D4_DEBUG_ERRORS))
    }
}

pub(super) fn check_peripheral_len(addr: usize, len: usize) -> Result<(), Error> {
    if len == 0 {
        return Err(Error::Empty);
    }
    if !len.is_multiple_of(4) || !addr.is_multiple_of(4) {
        return Err(Error::Misaligned);
    }
    Ok(())
}

/// Cache maintenance before a transfer: clean the source, clean and
/// invalidate the destination (so no dirty line is written over the DMA
/// data later).
pub(super) fn prepare(src: *const u8, src_len: usize, dst: *mut u8, dst_len: usize) {
    if src_len != 0 {
        cache::clean(src, src_len);
    }
    if dst_len != 0 {
        cache::clean_invalidate(dst, dst_len);
    }
}

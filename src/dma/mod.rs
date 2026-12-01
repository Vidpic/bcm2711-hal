//! DMA controller: normal channels 0-6, DMA Lite channels 7-10 and DMA4
//! channels 11-14 (channel 15 belongs to the VPU).
//!
//! Channel 15 is not reachable from the ARM: its datasheet address
//! 0x7EE0_5000 (0xFEE0_5000) mirrors 0x7E20_5000, the BSC (I2C) blocks.
//! Use only the channels the firmware hands out (`mailbox::dma_channels()`)
//! and treat channel 6 as busy as well: firmware 0x6a0eea79 leaves it
//! ACTIVE without a control block although the mask lists it as free.
//!
//! ```no_run
//! # use bcm2711_hal::{dma::Dma, pac::Peripherals};
//! static mut SRC: [u32; 256] = [0; 256];
//! static mut DST: [u32; 256] = [0; 256];
//! let p = Peripherals::take().unwrap();
//! let ch = Dma::new(p.DMA).ch5;
//! let (src, dst) = unsafe { (&*(&raw const SRC), &mut *(&raw mut DST)) };
//! let transfer = ch.memcpy(src, dst).map_err(|e| e.0).unwrap();
//! let (result, (ch, src, dst)) = transfer.wait();
//! result.unwrap();
//! ```
//!
//! # Which channels are free
//!
//! The VideoCore firmware keeps some channels for itself. Ask it with
//! [`Channels::firmware_free_mask`] (`mailbox::dma_channels()`, bit n =
//! channel n usable by the ARM). Linux' `bcm2711.dtsi` gives the ARM
//! channels 0, 2 and 4-10 of the legacy ones (`brcm,dma-channel-mask =
//! <0x07f5>`); which DMA4 channels (11-14) are free depends on the
//! firmware, so ask it rather than hard-coding. Using a reserved channel
//! corrupts firmware transfers (e.g. the SD card or display).
//!
//! # Addresses
//!
//! Normal and Lite channels use 32-bit legacy bus addresses
//! ([`pac::bus_address`]): RAM through the uncached alias at 0xC000_0000
//! (first GiB only, unless the page registers are moved), peripherals at
//! 0x7Exx_xxxx. DMA4 channels use the full 35-bit address map
//! ([`dma4_address`]): RAM at its ARM physical address (all of it),
//! peripherals at 0x4_7Cxx_xxxx-0x4_7Fxx_xxxx.
//!
//! # Caches
//!
//! The safe transfer functions do the cache maintenance themselves: they
//! clean the source, clean and invalidate the destination before the start
//! and invalidate it again on completion. Buffers in the non-cacheable
//! `.dma` section (`rt::dma_region()`, `#[unsafe(link_section = ".dma")]`)
//! need none, and the maintenance on them is harmless. With the `unsafe`
//! raw functions the caller is responsible for it, including for its own
//! control blocks (clean them with [`crate::cache::clean_obj`] or put them
//! in `.dma`).
//!
//! Destination buffers should be cache-line (64-byte) aligned and padded:
//! data sharing a line with them is written back by the final invalidate.
//!
//! # Interrupts
//!
//! Each channel raises a VideoCore peripheral IRQ when a control block with
//! [`TransferInfo::interrupt`] (or [`Dma4TransferInfo::interrupt`]) set
//! completes ([`DmaChannel::VC_IRQ`]; GIC SPI id = 96 + VC IRQ):
//!
//! | Channels | VC IRQ |
//! |---|---|
//! | 0-6 | 16-22 |
//! | 7 and 8 | 23 (shared) |
//! | 9 and 10 | 24 (shared) |
//! | 11-14 | 25-28 |
//!
//! Acknowledge with [`DmaChannel::ack_interrupt`]; [`pending_interrupts`]
//! reads the summary of all channels (INT_STATUS).

mod channel;
mod control_block;
mod dma4;
mod dma4_control_block;
mod normal;
mod regs;
mod transfer;
mod types;

/// Interrupt-driven [`Transfer::wait_async`] (`async` feature).
///
/// The safe transfer functions set INTEN in their control block, so a
/// channel latches CS.INT when its transfer ends.
/// [`enable`](async_irq::enable) takes a mask of channels (bit n = channel
/// n) and installs [`on_interrupt`](async_irq::on_interrupt) for their
/// GIC lines; the handler acknowledges CS.INT of those channels and wakes
/// the future waiting on each. Call `interrupt::init()` first and unmask IRQs
/// on the cores that run the tasks.
///
/// The covered channels' interrupt flags belong to the handler: do not
/// acknowledge them yourself, and do not register another handler for
/// their lines. Channels 7/8 and 9/10 share a line; enabling one of a pair
/// installs the handler for both, but it only touches the channels in the
/// mask.
#[cfg(feature = "async")]
pub mod async_irq;
#[cfg(test)]
mod tests;

pub use channel::{Channel, Dma4Channel, DmaChannel, pending_interrupts};
pub use control_block::{ControlBlock, TransferInfo};
pub use dma4_control_block::{Dma4ControlBlock, Dma4Side, Dma4TransferInfo, Dma4Width};
pub use regs::{MAX_LEN, MAX_LEN_DMA4, MAX_LEN_LITE};
pub use transfer::{StartResult, Transfer, TransferChannel};
pub use types::{
    BusErrors, Dreq, DreqSource, Error, PeripheralPort, ReadBuffer, Word, WriteBuffer,
    dma4_address, select_dreq_source,
};

#[cfg(doc)]
use crate::pac;
use crate::pac::DMA;

/// The DMA controller, split into channels.
#[derive(Debug)]
pub struct Dma;

macro_rules! channels {
    ($($field:ident: $T:ident<$n:literal>,)*) => {
        /// All ARM-side DMA channels. Check [`Channels::firmware_free_mask`]
        /// before using one.
        #[derive(Debug)]
        #[allow(missing_docs)]
        pub struct Channels {
            $(pub $field: $T<$n>,)*
        }

        impl Dma {
            /// Splits the controller into its channels.
            #[allow(clippy::new_ret_no_self)]
            pub fn new(_dma: DMA) -> Channels {
                Channels {
                    $($field: $T { _private: () },)*
                }
            }
        }
    };
}

channels! {
    ch0: Channel<0>, ch1: Channel<1>, ch2: Channel<2>, ch3: Channel<3>,
    ch4: Channel<4>, ch5: Channel<5>, ch6: Channel<6>,
    ch7: Channel<7>, ch8: Channel<8>, ch9: Channel<9>, ch10: Channel<10>,
    ch11: Dma4Channel<11>, ch12: Dma4Channel<12>, ch13: Dma4Channel<13>, ch14: Dma4Channel<14>,
}

impl Channels {
    /// Channels the firmware leaves to the ARM (bit n = channel n), from
    /// the mailbox. Typically 0x37F5 on a Pi 4 / CM4.
    pub fn firmware_free_mask(&self) -> Result<u32, crate::mailbox::Error> {
        crate::mailbox::dma_channels()
    }

    /// Whether channel `n` is free according to `mask`.
    pub const fn is_free(mask: u32, n: u8) -> bool {
        mask & (1 << n) != 0
    }
}

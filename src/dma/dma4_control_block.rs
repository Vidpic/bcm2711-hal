//! Control blocks and transfer information of DMA4 channels.

#[cfg(doc)]
use super::ControlBlock;
use super::{Dreq, Error, dma4_address};

/// Access width of a DMA4 engine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Dma4Width {
    /// 32 bits.
    #[default]
    Bits32 = 0,
    /// 64 bits.
    Bits64 = 1,
    /// 128 bits.
    Bits128 = 2,
    /// 256 bits.
    Bits256 = 3,
}

/// One side (SRCI or DESTI) of a DMA4 transfer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Dma4Side {
    /// Increment the address.
    pub inc: bool,
    /// Access width.
    pub width: Dma4Width,
    /// Burst length - 1 (0-15).
    pub burst: u8,
    /// Ignore reads (source) / writes (destination).
    pub ignore: bool,
    /// 2D stride (signed).
    pub stride: i16,
}

impl Dma4Side {
    /// The SRCI/DESTI register value for an address whose bits 39:32 are
    /// `high`.
    pub const fn bits(&self, high: u8) -> u32 {
        (high as u32)
            | ((self.burst & 0xF) as u32) << 8
            | (self.inc as u32) << 12
            | (self.width as u32) << 13
            | (self.ignore as u32) << 15
            | (self.stride as u16 as u32) << 16
    }
}

/// Transfer information (TI) of a DMA4 control block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Dma4TransferInfo {
    /// Raise the channel interrupt when this control block completes.
    pub interrupt: bool,
    /// 2D mode.
    pub two_d: bool,
    /// Wait for each write response.
    pub wait_resp: bool,
    /// Wait for each read response.
    pub wait_rd_resp: bool,
    /// Request line for pacing.
    pub permap: u8,
    /// Pace source reads with the DREQ.
    pub src_dreq: bool,
    /// Pace destination writes with the DREQ.
    pub dest_dreq: bool,
    /// Read wait cycles.
    pub src_waits: u8,
    /// Write wait cycles.
    pub dest_waits: u8,
}

impl Dma4TransferInfo {
    /// The TI register value.
    pub const fn bits(&self) -> u32 {
        (self.interrupt as u32)
            | (self.two_d as u32) << 1
            | (self.wait_resp as u32) << 2
            | (self.wait_rd_resp as u32) << 3
            | ((self.permap & 0x1F) as u32) << 9
            | (self.src_dreq as u32) << 14
            | (self.dest_dreq as u32) << 15
            | (self.src_waits as u32) << 16
            | (self.dest_waits as u32) << 24
    }
}

/// A DMA4 control block (40-bit addresses), 32-byte aligned.
#[repr(C, align(32))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Dma4ControlBlock {
    /// Transfer information.
    pub ti: u32,
    /// Source address bits 31:0.
    pub src: u32,
    /// Source information, incl. address bits 39:32.
    pub srci: u32,
    /// Destination address bits 31:0.
    pub dest: u32,
    /// Destination information, incl. address bits 39:32.
    pub desti: u32,
    /// Length in bytes, or `YLENGTH << 16 | XLENGTH` in 2D mode.
    pub len: u32,
    /// Address of the next control block >> 5, 0 to stop.
    pub next_cb: u32,
    pub(super) reserved: u32,
}

impl Dma4ControlBlock {
    /// A control block from its parts; `src` and `dest` are 35/40-bit
    /// DMA4 addresses ([`dma4_address`]).
    pub const fn new(
        ti: Dma4TransferInfo,
        src: u64,
        src_side: Dma4Side,
        dest: u64,
        dest_side: Dma4Side,
        len: u32,
    ) -> Self {
        Self {
            ti: ti.bits(),
            src: src as u32,
            srci: src_side.bits((src >> 32) as u8),
            dest: dest as u32,
            desti: dest_side.bits((dest >> 32) as u8),
            len,
            next_cb: 0,
            reserved: 0,
        }
    }

    /// Memory to memory: 128-bit accesses if addresses and length are
    /// 16-byte multiples, else 32-bit (which needs 4-byte multiples).
    pub const fn memcpy(src: u64, dest: u64, len: u32) -> Self {
        let width = if (src | dest | len as u64) & 0xF == 0 {
            Dma4Width::Bits128
        } else {
            Dma4Width::Bits32
        };
        let side = Dma4Side {
            inc: true,
            width,
            burst: 0,
            ignore: false,
            stride: 0,
        };
        Self::new(
            Dma4TransferInfo {
                wait_resp: true,
                ..Dma4TransferInfo::const_default()
            },
            src,
            side,
            dest,
            side,
            len,
        )
    }

    /// Memory to a peripheral FIFO, 32-bit, paced by `dreq`.
    pub const fn to_peripheral(src: u64, fifo: u64, len: u32, dreq: Dreq) -> Self {
        Self::new(
            Dma4TransferInfo {
                // Wait for read and write responses so the DREQ is
                // re-sampled after every access, as Circle does for DMA4
                // peripheral transfers on the Pi 4.
                wait_resp: true,
                wait_rd_resp: true,
                dest_dreq: true,
                permap: dreq as u8,
                ..Dma4TransferInfo::const_default()
            },
            src,
            Dma4Side::inc32(),
            fifo,
            Dma4Side::fixed32(),
            len,
        )
    }

    /// A peripheral FIFO to memory, 32-bit, paced by `dreq`.
    pub const fn from_peripheral(fifo: u64, dest: u64, len: u32, dreq: Dreq) -> Self {
        Self::new(
            Dma4TransferInfo {
                wait_resp: true,
                wait_rd_resp: true,
                src_dreq: true,
                permap: dreq as u8,
                ..Dma4TransferInfo::const_default()
            },
            fifo,
            Dma4Side::fixed32(),
            dest,
            Dma4Side::inc32(),
            len,
        )
    }

    /// Switches to 2D mode: `rows` rows of `row_len` bytes (writes
    /// `rows - 1`, see [`ControlBlock::with_2d`]), strides added after each
    /// row.
    pub const fn with_2d(
        mut self,
        row_len: u16,
        rows: u16,
        src_stride: i16,
        dest_stride: i16,
    ) -> Self {
        self.ti |= 1 << 1;
        self.len = ((rows.saturating_sub(1) & 0x3FFF) as u32) << 16 | row_len as u32;
        self.srci = (self.srci & 0xFFFF) | (src_stride as u16 as u32) << 16;
        self.desti = (self.desti & 0xFFFF) | (dest_stride as u16 as u32) << 16;
        self
    }

    /// Raises the channel interrupt when this block completes.
    ///
    /// Only the last block of a chain (next = 0) raises it: an INTEN block
    /// in the middle of a chain does not (BCM2835 datasheet errata, p52).
    pub const fn with_interrupt(mut self) -> Self {
        self.ti |= 1;
        self
    }

    /// Chains the block at DMA4 address `next` (32-byte aligned).
    pub const fn with_next_address(mut self, next: u64) -> Self {
        self.next_cb = (next >> 5) as u32;
        self
    }

    /// Chains `next` after this block.
    pub fn with_next(self, next: &Dma4ControlBlock) -> Result<Self, Error> {
        Ok(self.with_next_address(next.address()?))
    }

    /// DMA4 address of this block.
    pub fn address(&self) -> Result<u64, Error> {
        dma4_address(self as *const Self as u64).ok_or(Error::AddressNotReachable)
    }
}

impl Dma4Side {
    const fn inc32() -> Self {
        Self {
            inc: true,
            width: Dma4Width::Bits32,
            burst: 0,
            ignore: false,
            stride: 0,
        }
    }

    const fn fixed32() -> Self {
        Self {
            inc: false,
            width: Dma4Width::Bits32,
            burst: 0,
            ignore: false,
            stride: 0,
        }
    }
}

impl Dma4TransferInfo {
    /// All flags off (a `const` `Default`).
    pub const fn const_default() -> Self {
        Self {
            interrupt: false,
            two_d: false,
            wait_resp: false,
            wait_rd_resp: false,
            permap: 0,
            src_dreq: false,
            dest_dreq: false,
            src_waits: 0,
            dest_waits: 0,
        }
    }
}

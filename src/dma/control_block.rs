//! Control blocks and transfer information of normal and Lite channels.

use super::types::legacy_address;
use super::{Dreq, Error};

/// Transfer information (TI) of a normal or Lite control block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TransferInfo {
    /// Raise the channel interrupt when this control block completes.
    pub interrupt: bool,
    /// 2D mode (normal channels only).
    pub two_d: bool,
    /// Wait for the AXI write response before the next write.
    pub wait_resp: bool,
    /// Increment the destination address.
    pub dest_inc: bool,
    /// 128-bit destination writes (else 32-bit).
    pub dest_wide: bool,
    /// Pace destination writes with the DREQ in `permap`.
    pub dest_dreq: bool,
    /// Do not write (normal channels only).
    pub dest_ignore: bool,
    /// Increment the source address.
    pub src_inc: bool,
    /// 128-bit source reads (else 32-bit).
    pub src_wide: bool,
    /// Pace source reads with the DREQ in `permap`.
    pub src_dreq: bool,
    /// Do not read, write zeros (normal channels only).
    pub src_ignore: bool,
    /// Burst length - 1 (0-15).
    pub burst: u8,
    /// Request line for pacing.
    pub permap: u8,
    /// Extra wait cycles after each read/write (0-31).
    pub waits: u8,
    /// Do not do wide writes as 2-beat bursts.
    pub no_wide_bursts: bool,
}

impl TransferInfo {
    /// The TI register value.
    pub const fn bits(&self) -> u32 {
        (self.interrupt as u32)
            | (self.two_d as u32) << 1
            | (self.wait_resp as u32) << 3
            | (self.dest_inc as u32) << 4
            | (self.dest_wide as u32) << 5
            | (self.dest_dreq as u32) << 6
            | (self.dest_ignore as u32) << 7
            | (self.src_inc as u32) << 8
            | (self.src_wide as u32) << 9
            | (self.src_dreq as u32) << 10
            | (self.src_ignore as u32) << 11
            | ((self.burst & 0xF) as u32) << 12
            | ((self.permap & 0x1F) as u32) << 16
            | ((self.waits & 0x1F) as u32) << 21
            | (self.no_wide_bursts as u32) << 26
    }
}

/// A control block of a normal or Lite channel, 32-byte aligned as the
/// engine requires.
#[repr(C, align(32))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ControlBlock {
    /// Transfer information.
    pub ti: u32,
    /// Source bus address.
    pub source: u32,
    /// Destination bus address.
    pub dest: u32,
    /// Length in bytes, or `YLENGTH << 16 | XLENGTH` in 2D mode.
    pub length: u32,
    /// 2D strides: `D_STRIDE << 16 | S_STRIDE` (signed 16-bit each).
    pub stride: u32,
    /// Bus address of the next control block, 0 to stop.
    pub next: u32,
    reserved: [u32; 2],
}

impl ControlBlock {
    /// A control block from its fields; `source` and `dest` are bus
    /// addresses.
    pub const fn new(ti: TransferInfo, source: u32, dest: u32, length: u32) -> Self {
        Self {
            ti: ti.bits(),
            source,
            dest,
            length,
            stride: 0,
            next: 0,
            reserved: [0; 2],
        }
    }

    /// Memory to memory, incrementing both addresses; 128-bit wide when
    /// both addresses and the length are 16-byte multiples.
    pub const fn memcpy(source: u32, dest: u32, length: u32) -> Self {
        let wide = (source | dest | length) & 0xF == 0;
        Self::new(
            TransferInfo {
                src_inc: true,
                dest_inc: true,
                src_wide: wide,
                dest_wide: wide,
                wait_resp: true,
                ..TransferInfo::const_default()
            },
            source,
            dest,
            length,
        )
    }

    /// Memory to a peripheral FIFO at bus address `fifo`, paced by `dreq`.
    pub const fn to_peripheral(source: u32, fifo: u32, length: u32, dreq: Dreq) -> Self {
        Self::new(
            TransferInfo {
                src_inc: true,
                dest_dreq: true,
                wait_resp: true,
                permap: dreq as u8,
                ..TransferInfo::const_default()
            },
            source,
            fifo,
            length,
        )
    }

    /// A peripheral FIFO at bus address `fifo` to memory, paced by `dreq`.
    pub const fn from_peripheral(fifo: u32, dest: u32, length: u32, dreq: Dreq) -> Self {
        Self::new(
            TransferInfo {
                dest_inc: true,
                src_dreq: true,
                wait_resp: true,
                permap: dreq as u8,
                ..TransferInfo::const_default()
            },
            fifo,
            dest,
            length,
        )
    }

    /// Switches to 2D mode: `rows` rows of `row_len` bytes, adding the
    /// signed strides after each row. The datasheet calls YLENGTH the
    /// number of rows, but the engine does YLENGTH + 1 rows, so this writes
    /// `rows - 1` (as Circle's hardware-tested 2D copy on the Pi 4 does,
    /// for both normal and DMA4 channels).
    pub const fn with_2d(
        mut self,
        row_len: u16,
        rows: u16,
        src_stride: i16,
        dest_stride: i16,
    ) -> Self {
        self.ti |= 1 << 1;
        let y = (rows.saturating_sub(1) & 0x3FFF) as u32;
        self.length = y << 16 | row_len as u32;
        self.stride = (dest_stride as u16 as u32) << 16 | src_stride as u16 as u32;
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

    /// Sets the burst length (1-16 beats).
    pub const fn with_burst(mut self, beats: u8) -> Self {
        let b = if beats == 0 { 0 } else { (beats - 1) & 0xF };
        self.ti = (self.ti & !(0xF << 12)) | (b as u32) << 12;
        self
    }

    /// Sets the extra wait cycles per access (0-31).
    pub const fn with_waits(mut self, waits: u8) -> Self {
        self.ti = (self.ti & !(0x1F << 21)) | ((waits & 0x1F) as u32) << 21;
        self
    }

    /// Chains `next` (by bus address) after this block.
    pub const fn with_next_bus(mut self, next: u32) -> Self {
        self.next = next;
        self
    }

    /// Chains `next` after this block. `Err` if it is not reachable.
    pub fn with_next(self, next: &ControlBlock) -> Result<Self, Error> {
        Ok(self.with_next_bus(next.bus_address()?))
    }

    /// Bus address of this block, for CONBLK_AD / `next`.
    pub fn bus_address(&self) -> Result<u32, Error> {
        legacy_address(self as *const Self as usize)
    }
}

impl TransferInfo {
    /// All flags off (a `const` `Default`).
    pub const fn const_default() -> Self {
        Self {
            interrupt: false,
            two_d: false,
            wait_resp: false,
            dest_inc: false,
            dest_wide: false,
            dest_dreq: false,
            dest_ignore: false,
            src_inc: false,
            src_wide: false,
            src_dreq: false,
            src_ignore: false,
            burst: 0,
            permap: 0,
            waits: 0,
            no_wide_bursts: false,
        }
    }
}

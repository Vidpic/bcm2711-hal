//! DREQ lines, errors, buffer traits, peripheral ports and address conversion.

#[cfg(doc)]
use super::Transfer;
use super::regs::PACTL_CS;
use crate::pac::{self, Mmio};
use crate::typelevel::Sealed;

/// Peripheral DMA request lines (PERMAP values).
///
/// Lines 1, 19-22 are multiplexed; select the source with
/// [`select_dreq_source`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum Dreq {
    /// Permanently asserted: no pacing.
    None = 0,
    /// DSI0 or PWM1 (see [`DreqSource::Pwm1`]).
    Dsi0OrPwm1 = 1,
    PcmTx = 2,
    PcmRx = 3,
    Smi = 4,
    Pwm0 = 5,
    Spi0Tx = 6,
    Spi0Rx = 7,
    BscSpiSlaveTx = 8,
    BscSpiSlaveRx = 9,
    Hdmi0 = 10,
    Emmc = 11,
    Uart0Tx = 12,
    SdHost = 13,
    Uart0Rx = 14,
    Dsi1 = 15,
    Spi1Tx = 16,
    Hdmi1 = 17,
    Spi1Rx = 18,
    /// UART3 TX or SPI4 TX (see [`DreqSource::Spi4`]).
    Uart3TxOrSpi4Tx = 19,
    /// UART3 RX or SPI4 RX.
    Uart3RxOrSpi4Rx = 20,
    /// UART5 TX or SPI5 TX (see [`DreqSource::Spi5`]).
    Uart5TxOrSpi5Tx = 21,
    /// UART5 RX or SPI5 RX.
    Uart5RxOrSpi5Rx = 22,
    Spi6Tx = 23,
    /// Scaler FIFO 0 and SMI.
    ScalerFifo0 = 24,
    /// Scaler FIFO 1 and SMI.
    ScalerFifo1 = 25,
    /// Scaler FIFO 2 and SMI.
    ScalerFifo2 = 26,
    Spi6Rx = 27,
    Uart2Tx = 28,
    Uart2Rx = 29,
    Uart4Tx = 30,
    Uart4Rx = 31,
}

impl Dreq {
    /// The DREQ with PERMAP value `n` (0-31).
    pub const fn from_number(n: u8) -> Option<Self> {
        if n > 31 {
            None
        } else {
            // SAFETY: the enum covers 0..=31 without gaps.
            Some(unsafe { core::mem::transmute::<u8, Dreq>(n) })
        }
    }
}

/// Sources of the multiplexed DREQ lines (PACTL_CS bits 23-25).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DreqSource {
    /// DREQ 1 from DSI0.
    Dsi0,
    /// DREQ 1 from PWM1 (reset default).
    Pwm1,
    /// DREQ 19/20 from UART3 (reset default).
    Uart3,
    /// DREQ 19/20 from SPI4.
    Spi4,
    /// DREQ 21/22 from UART5 (reset default).
    Uart5,
    /// DREQ 21/22 from SPI5.
    Spi5,
}

/// Selects the source of a multiplexed DREQ line. Read-modify-write of
/// PACTL_CS inside a critical section; the other bits are kept.
pub fn select_dreq_source(source: DreqSource) {
    let (bit, set) = match source {
        DreqSource::Dsi0 => (23, false),
        DreqSource::Pwm1 => (23, true),
        DreqSource::Uart3 => (24, false),
        DreqSource::Spi4 => (24, true),
        DreqSource::Uart5 => (25, false),
        DreqSource::Spi5 => (25, true),
    };
    let r = Mmio::new(PACTL_CS);
    critical_section::with(|_| r.modify(0, 1 << bit, (set as u32) << bit));
}

/// Errors of a DMA transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// A buffer lies where this channel type cannot reach it (legacy
    /// channels: RAM above 1 GiB).
    AddressNotReachable,
    /// Buffer address or length not aligned as the transfer width needs.
    Misaligned,
    /// The transfer is longer than the channel's length register allows.
    TooLong,
    /// Zero-length transfer.
    Empty,
    /// The channel type cannot do this (e.g. 2D mode on a Lite channel).
    NotSupported,
    /// The engine flagged a bus error; the raw DEBUG error bits.
    Bus(BusErrors),
}

/// Error flags from a channel's DEBUG register.
///
/// Normal/Lite: bit 0 read-last-not-set, 1 FIFO, 2 slave read response.
/// DMA4: bit 0 slave write response, 1 FIFO, 2 slave read response, 3 read
/// response during control block fetch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BusErrors(pub u32);

impl BusErrors {
    /// AXI read with the last signal missing (DEBUG bit 0,
    /// `DMA0_DEBUG_READ_LAST_NOT_SET_ERROR` in Broadcom's `axi_dma0.h`).
    pub fn read_last_not_set(self) -> bool {
        self.0 & 0b1 != 0
    }

    /// FIFO error.
    pub fn fifo(self) -> bool {
        self.0 & 0b10 != 0
    }

    /// Slave read response error.
    pub fn read(self) -> bool {
        self.0 & 0b100 != 0
    }
}

/// Element types a DMA buffer may hold.
pub trait Word: Copy + Sealed {}
impl Sealed for u8 {}
impl Sealed for u16 {}
impl Sealed for u32 {}
impl Sealed for u64 {}
impl Word for u8 {}
impl Word for u16 {}
impl Word for u32 {}
impl Word for u64 {}

/// A buffer the DMA engine may read for the duration of a transfer.
///
/// # Safety
/// The pointer and length must stay valid, and the memory must not be
/// written by anything else, for as long as the implementor is owned by a
/// [`Transfer`] (hence `'static` in all implementations here).
pub unsafe trait ReadBuffer {
    /// Element type.
    type Word: Word;
    /// Start and length in elements.
    fn read_buffer(&self) -> (*const Self::Word, usize);
}

/// A buffer the DMA engine may write for the duration of a transfer.
///
/// # Safety
/// As for [`ReadBuffer`], and nothing else may access the memory at all
/// during the transfer.
pub unsafe trait WriteBuffer {
    /// Element type.
    type Word: Word;
    /// Start and length in elements.
    fn write_buffer(&mut self) -> (*mut Self::Word, usize);
}

unsafe impl<W: Word> ReadBuffer for &'static [W] {
    type Word = W;
    fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), self.len())
    }
}

unsafe impl<W: Word> ReadBuffer for &'static mut [W] {
    type Word = W;
    fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), self.len())
    }
}

unsafe impl<W: Word, const L: usize> ReadBuffer for &'static [W; L] {
    type Word = W;
    fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), L)
    }
}

unsafe impl<W: Word, const L: usize> ReadBuffer for &'static mut [W; L] {
    type Word = W;
    fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), L)
    }
}

unsafe impl<W: Word> WriteBuffer for &'static mut [W] {
    type Word = W;
    fn write_buffer(&mut self) -> (*mut W, usize) {
        (self.as_mut_ptr(), self.len())
    }
}

unsafe impl<W: Word, const L: usize> WriteBuffer for &'static mut [W; L] {
    type Word = W;
    fn write_buffer(&mut self) -> (*mut W, usize) {
        (self.as_mut_ptr(), L)
    }
}

/// A peripheral FIFO as one end of a transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PeripheralPort {
    /// ARM physical address of the FIFO / data register (e.g.
    /// `pac::UART0::BASE`); converted per channel type.
    pub address: usize,
    /// The request line that paces the transfer.
    pub dreq: Dreq,
}

/// Converts an ARM physical address to the 35-bit address DMA4 engines
/// use: RAM unchanged (all of it), main peripherals (0xFC00_0000 to
/// 0xFF7F_FFFF) to 0x4_7C00_0000 upwards. `None` for the ARM-local block.
pub const fn dma4_address(phys: u64) -> Option<u64> {
    const PERI: u64 = pac::PERIPHERAL_BASE as u64;
    if phys >= PERI && phys < 0xFF80_0000 {
        Some(phys - PERI + 0x4_7C00_0000)
    } else if phys < PERI {
        // RAM below the peripheral window.
        Some(phys)
    } else if phys >= 0x1_0000_0000 && phys < 0x4_0000_0000 {
        // RAM above 4 GiB, which the ARM sees at the same address.
        Some(phys)
    } else {
        None
    }
}

pub(super) fn legacy_address(phys: usize) -> Result<u32, Error> {
    pac::bus_address(phys).ok_or(Error::AddressNotReachable)
}

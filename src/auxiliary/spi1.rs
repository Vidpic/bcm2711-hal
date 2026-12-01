//! SPI1, the universal SPI master of the auxiliary block.

use super::*;
use crate::typelevel::{NoPin, Sealed};
use crate::valid_pins;
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{Mode, Operation, Phase, Polarity, SpiBus, SpiDevice};
use fugit::HertzU32;

const SPI1_CNTL0: usize = 0x80;
const SPI1_CNTL1: usize = 0x84;
const SPI1_STAT: usize = 0x88;
const SPI1_IO: usize = 0xA0;
const SPI1_TXHOLD: usize = 0xB0;

const CNTL0_MSB_OUT: u32 = 1 << 6;
const CNTL0_INVERT_CLK: u32 = 1 << 7;
const CNTL0_OUT_RISING: u32 = 1 << 8;
const CNTL0_CLEAR_FIFOS: u32 = 1 << 9;
const CNTL0_IN_RISING: u32 = 1 << 10;
const CNTL0_ENABLE: u32 = 1 << 11;
const CNTL0_VAR_WIDTH: u32 = 1 << 14;
const CNTL0_CS_SHIFT: u32 = 17;
const CNTL0_SPEED_SHIFT: u32 = 20;
const CNTL1_MSB_IN: u32 = 1 << 1;

const STAT_BUSY: u32 = 1 << 6;
const STAT_RX_EMPTY: u32 = 1 << 7;
const STAT_TX_FULL: u32 = 1 << 10;

/// Entries in the SPI1 TX and RX FIFOs.
const SPI_FIFO_ENTRIES: usize = 4;
/// Bytes per FIFO entry. The datasheet documents only 16 data bits in the
/// receive register, but variable-width entries of up to 24 bits work:
/// Linux `spi-bcm2835aux.c` and Circle `spimasteraux.cpp` both move 3
/// bytes per entry (TX data MSB-aligned at bit 23, RX right-aligned).
const BYTES_PER_ENTRY: usize = 3;

/// Marker type for SPI1 in the pin traits.
#[derive(Debug)]
pub struct Spi1;

/// A pin that can be SCLK of an auxiliary SPI.
pub trait AuxSclkPin<S>: Sealed {}
/// A pin that can be MOSI of an auxiliary SPI.
pub trait AuxMosiPin<S>: Sealed {}
/// A pin that can be MISO of an auxiliary SPI.
pub trait AuxMisoPin<S>: Sealed {}
/// A pin that can be a chip-select line of an auxiliary SPI.
pub trait AuxCsPin<S>: Sealed {
    /// The chip-select line.
    const CS: AuxChipSelect;
}

impl<S> AuxMosiPin<S> for NoPin {}
impl<S> AuxMisoPin<S> for NoPin {}

valid_pins!(AuxSclkPin<Spi1>: Gpio21 => FunctionAlt4);
valid_pins!(AuxMosiPin<Spi1>: Gpio20 => FunctionAlt4);
valid_pins!(AuxMisoPin<Spi1>: Gpio19 => FunctionAlt4);

macro_rules! aux_cs_pins {
    ($($Id:ident: $cs:ident),+) => {$(
        impl<P: crate::gpio::PullType> AuxCsPin<Spi1>
            for crate::gpio::Pin<crate::gpio::$Id, crate::gpio::FunctionAlt4, P>
        {
            const CS: AuxChipSelect = AuxChipSelect::$cs;
        }
    )+};
}

aux_cs_pins!(Gpio18: Cs0, Gpio17: Cs1, Gpio16: Cs2);

/// Pins of SPI1: `(sclk, mosi, miso)`; MOSI or MISO may be [`NoPin`].
pub trait AuxSpiPinout: Sealed {}

impl<SCLK: AuxSclkPin<Spi1>, MOSI: AuxMosiPin<Spi1>, MISO: AuxMisoPin<Spi1>> AuxSpiPinout
    for (SCLK, MOSI, MISO)
{
}

/// A chip-select line of SPI1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AuxChipSelect {
    /// CE0 (GPIO18).
    Cs0 = 0,
    /// CE1 (GPIO17).
    Cs1 = 1,
    /// CE2 (GPIO16).
    Cs2 = 2,
}

/// SPI1 errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AuxSpiError {
    /// CPHA = 1 (modes 1 and 3): the universal SPI drives the first bit a
    /// bit-time before the first clock edge and cannot do it. Linux'
    /// `spi-bcm2835aux` does not offer it either.
    UnsupportedMode,
}

impl embedded_hal::spi::Error for AuxSpiError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

/// SPEED field for `freq` from `core_clock`: spi_clk = core_clock /
/// (2 * (speed + 1)), the fastest not above `freq`, clamped to 0..=4095.
pub const fn spi_speed(core_clock: u32, freq: u32) -> u32 {
    let freq = if freq == 0 { 1 } else { freq };
    let div = core_clock.div_ceil(2 * freq);
    if div == 0 {
        0
    } else if div > 4096 {
        4095
    } else {
        div - 1
    }
}

/// CNTL0 clock edge bits for `mode`, `None` if unsupported.
pub const fn aux_mode_bits(mode: Mode) -> Option<u32> {
    match (mode.polarity, mode.phase) {
        (Polarity::IdleLow, Phase::CaptureOnFirstTransition) => Some(CNTL0_IN_RISING),
        (Polarity::IdleHigh, Phase::CaptureOnFirstTransition) => {
            Some(CNTL0_INVERT_CLK | CNTL0_OUT_RISING)
        }
        _ => None,
    }
}

/// Packs up to [`BYTES_PER_ENTRY`] bytes into a variable-width TX FIFO
/// entry: shift length in bits 28:24, data MSB-aligned at bit 23.
const fn pack(bytes: &[u8]) -> u32 {
    let mut data = ((bytes.len() * 8) as u32) << 24;
    let mut i = 0;
    while i < bytes.len() {
        data |= (bytes[i] as u32) << (16 - 8 * i);
        i += 1;
    }
    data
}

/// Byte `i` of an `n`-byte RX FIFO entry (right-aligned, MSB first).
const fn unpack(data: u32, n: usize, i: usize) -> u8 {
    (data >> (8 * (n - 1 - i))) as u8
}

/// SPI1, a universal SPI master: 4-entry FIFOs, no DMA. Modes 0 and 2.
#[derive(Debug)]
pub struct AuxSpi<P: AuxSpiPinout> {
    token: Spi1Peripheral,
    pins: P,
    core_clock: HertzU32,
    frequency: HertzU32,
    /// Frequency asked for in the last `set_frequency`.
    requested: HertzU32,
    /// CNTL0 without the CS pattern.
    cntl0: u32,
    /// CS pattern (bits 19:17, active low): 0b111 = none asserted.
    cs_pattern: u32,
}

impl<P: AuxSpiPinout> AuxSpi<P> {
    /// Enables SPI1 for `frequency` (rounded down) and `mode`.
    pub fn new(
        token: Spi1Peripheral,
        pins: P,
        frequency: HertzU32,
        mode: Mode,
        core_clock: HertzU32,
    ) -> Result<Self, AuxSpiError> {
        let edges = aux_mode_bits(mode).ok_or(AuxSpiError::UnsupportedMode)?;
        set_enabled(1 << 1, true);
        let mut spi = Self {
            token,
            pins,
            core_clock,
            frequency,
            requested: frequency,
            cntl0: CNTL0_ENABLE | CNTL0_VAR_WIDTH | CNTL0_MSB_OUT | edges,
            cs_pattern: 0b111,
        };
        regs().write(SPI1_CNTL1, CNTL1_MSB_IN);
        regs().write(SPI1_CNTL0, CNTL0_CLEAR_FIFOS);
        spi.set_frequency(frequency);
        Ok(spi)
    }

    fn write_cntl0(&self) {
        regs().write(SPI1_CNTL0, self.cntl0 | self.cs_pattern << CNTL0_CS_SHIFT);
    }

    /// Sets SCLK; returns the frequency actually used.
    pub fn set_frequency(&mut self, frequency: HertzU32) -> HertzU32 {
        let speed = spi_speed(self.core_clock.raw(), frequency.raw());
        self.cntl0 = (self.cntl0 & !(0xFFF << CNTL0_SPEED_SHIFT)) | speed << CNTL0_SPEED_SHIFT;
        self.write_cntl0();
        self.requested = frequency;
        self.frequency = HertzU32::from_raw(self.core_clock.raw() / (2 * (speed + 1)));
        self.frequency
    }

    /// Tells the driver the core clock changed and re-derives SCLK for the
    /// frequency last asked for. Returns the new SCLK. Only call between
    /// transfers.
    pub fn set_core_clock(&mut self, core_clock: HertzU32) -> HertzU32 {
        self.core_clock = core_clock;
        self.set_frequency(self.requested)
    }

    /// The SCLK frequency in use.
    pub fn frequency(&self) -> HertzU32 {
        self.frequency
    }

    /// Sets the clock mode (0 or 2).
    pub fn set_mode(&mut self, mode: Mode) -> Result<(), AuxSpiError> {
        let edges = aux_mode_bits(mode).ok_or(AuxSpiError::UnsupportedMode)?;
        self.cntl0 &= !(CNTL0_INVERT_CLK | CNTL0_OUT_RISING | CNTL0_IN_RISING);
        self.cntl0 |= edges;
        self.write_cntl0();
        Ok(())
    }

    /// Extra SPI clock cycles (0-7) chip select stays high between words.
    pub fn set_cs_high_time(&mut self, cycles: u8) {
        regs().modify(SPI1_CNTL1, 0b111 << 8, ((cycles & 0b111) as u32) << 8);
    }

    /// Enables the "TX FIFO empty" and "idle" interrupts.
    pub fn set_interrupts(&mut self, tx_empty: bool, idle: bool) {
        regs().modify(
            SPI1_CNTL1,
            0b11 << 6,
            (tx_empty as u32) << 7 | (idle as u32) << 6,
        );
    }

    /// Disables SPI1 and returns the token and pins.
    pub fn free(self) -> (Spi1Peripheral, P) {
        regs().write(SPI1_CNTL0, CNTL0_CLEAR_FIFOS);
        set_enabled(1 << 1, false);
        (self.token, self.pins)
    }

    /// Wraps the bus in a [`SpiDevice`] using hardware chip select `cs`.
    pub fn into_device<CS: AuxCsPin<Spi1>>(mut self, cs: CS) -> AuxHwCsDevice<P, CS> {
        self.cs_pattern = 0b111 & !(1 << CS::CS as u32);
        self.write_cntl0();
        AuxHwCsDevice { spi: self, cs }
    }

    fn wait_idle(&self) {
        while regs().read(SPI1_STAT) & STAT_BUSY != 0 {
            core::hint::spin_loop();
        }
    }

    /// Shifts `max(tx_len, rx_len)` bytes (see `spi::Spi::shift`). With
    /// `release`, chip select is released after the last entry; otherwise
    /// all entries go through TXHOLD and it stays asserted.
    ///
    /// # Safety
    /// `tx` valid for `tx_len` reads, `rx` for `rx_len` writes.
    unsafe fn shift(
        &mut self,
        tx: *const u8,
        tx_len: usize,
        rx: *mut u8,
        rx_len: usize,
        release: bool,
    ) {
        let len = tx_len.max(rx_len);
        let mut sizes = [0usize; SPI_FIFO_ENTRIES];
        let (mut head, mut tail, mut inflight) = (0, 0, 0);
        let (mut sent, mut received) = (0, 0);
        while received < len {
            while sent < len
                && inflight < SPI_FIFO_ENTRIES
                && regs().read(SPI1_STAT) & STAT_TX_FULL == 0
            {
                let n = BYTES_PER_ENTRY.min(len - sent);
                let mut chunk = [0u8; BYTES_PER_ENTRY];
                for (i, b) in chunk[..n].iter_mut().enumerate() {
                    if sent + i < tx_len {
                        *b = unsafe { *tx.add(sent + i) };
                    }
                }
                let reg = if release && sent + n == len {
                    SPI1_IO
                } else {
                    SPI1_TXHOLD
                };
                regs().write(reg, pack(&chunk[..n]));
                sizes[head] = n;
                head = (head + 1) % SPI_FIFO_ENTRIES;
                inflight += 1;
                sent += n;
            }
            while inflight > 0 && regs().read(SPI1_STAT) & STAT_RX_EMPTY == 0 {
                let data = regs().read(SPI1_IO);
                let n = sizes[tail];
                tail = (tail + 1) % SPI_FIFO_ENTRIES;
                inflight -= 1;
                for i in 0..n {
                    if received + i < rx_len {
                        unsafe { *rx.add(received + i) = unpack(data, n, i) };
                    }
                }
                received += n;
            }
        }
        self.wait_idle();
    }
}

impl<P: AuxSpiPinout> embedded_hal::spi::ErrorType for AuxSpi<P> {
    type Error = AuxSpiError;
}

impl<P: AuxSpiPinout> SpiBus<u8> for AuxSpi<P> {
    fn read(&mut self, words: &mut [u8]) -> Result<(), AuxSpiError> {
        unsafe { self.shift(core::ptr::null(), 0, words.as_mut_ptr(), words.len(), true) };
        Ok(())
    }

    fn write(&mut self, words: &[u8]) -> Result<(), AuxSpiError> {
        unsafe { self.shift(words.as_ptr(), words.len(), core::ptr::null_mut(), 0, true) };
        Ok(())
    }

    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), AuxSpiError> {
        unsafe {
            self.shift(
                write.as_ptr(),
                write.len(),
                read.as_mut_ptr(),
                read.len(),
                true,
            )
        };
        Ok(())
    }

    fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), AuxSpiError> {
        let p = words.as_mut_ptr();
        unsafe { self.shift(p, words.len(), p, words.len(), true) };
        Ok(())
    }

    /// Transfers complete before the methods return.
    fn flush(&mut self) -> Result<(), AuxSpiError> {
        Ok(())
    }
}

/// An [`SpiDevice`] on an SPI1 chip-select line, asserted for the whole
/// transaction (entries go through TXHOLD until the last one).
#[derive(Debug)]
pub struct AuxHwCsDevice<P: AuxSpiPinout, CS: AuxCsPin<Spi1>> {
    spi: AuxSpi<P>,
    cs: CS,
}

impl<P: AuxSpiPinout, CS: AuxCsPin<Spi1>> AuxHwCsDevice<P, CS> {
    /// The underlying bus.
    pub fn bus(&mut self) -> &mut AuxSpi<P> {
        &mut self.spi
    }

    /// Returns the bus (with no chip select active) and the pin.
    pub fn free(mut self) -> (AuxSpi<P>, CS) {
        self.spi.cs_pattern = 0b111;
        self.spi.write_cntl0();
        (self.spi, self.cs)
    }
}

impl<P: AuxSpiPinout, CS: AuxCsPin<Spi1>> embedded_hal::spi::ErrorType for AuxHwCsDevice<P, CS> {
    type Error = AuxSpiError;
}

impl<P: AuxSpiPinout, CS: AuxCsPin<Spi1>> SpiDevice<u8> for AuxHwCsDevice<P, CS> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), AuxSpiError> {
        let len = |op: &Operation<'_, u8>| match op {
            Operation::Read(b) => b.len(),
            Operation::Write(b) => b.len(),
            Operation::Transfer(r, w) => r.len().max(w.len()),
            Operation::TransferInPlace(b) => b.len(),
            Operation::DelayNs(_) => 0,
        };
        // Chip select is released with the last entry of the last
        // operation that moves data.
        let last = operations.iter().rposition(|op| len(op) > 0);
        let spi = &mut self.spi;
        for (i, op) in operations.iter_mut().enumerate() {
            let release = Some(i) == last;
            match op {
                Operation::Read(buf) => unsafe {
                    spi.shift(core::ptr::null(), 0, buf.as_mut_ptr(), buf.len(), release)
                },
                Operation::Write(buf) => unsafe {
                    spi.shift(buf.as_ptr(), buf.len(), core::ptr::null_mut(), 0, release)
                },
                Operation::Transfer(read, write) => unsafe {
                    spi.shift(
                        write.as_ptr(),
                        write.len(),
                        read.as_mut_ptr(),
                        read.len(),
                        release,
                    )
                },
                Operation::TransferInPlace(buf) => unsafe {
                    let p = buf.as_mut_ptr();
                    spi.shift(p, buf.len(), p, buf.len(), release)
                },
                Operation::DelayNs(ns) => crate::arch_timer::Delay::new().delay_ns(*ns),
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::spi::{MODE_0, MODE_1, MODE_2, MODE_3};

    #[test]
    fn spi_speeds() {
        // 500 MHz / (2 * 250) = 1 MHz -> speed 249.
        assert_eq!(spi_speed(500_000_000, 1_000_000), 249);
        // 3 MHz: 83.3 -> 84 -> speed 83 (2.976 MHz).
        assert_eq!(spi_speed(500_000_000, 3_000_000), 83);
        assert_eq!(spi_speed(500_000_000, 500_000_000), 0);
        assert_eq!(spi_speed(500_000_000, 1), 4095);
    }

    #[test]
    fn modes() {
        assert_eq!(aux_mode_bits(MODE_0), Some(CNTL0_IN_RISING));
        assert_eq!(
            aux_mode_bits(MODE_2),
            Some(CNTL0_INVERT_CLK | CNTL0_OUT_RISING)
        );
        assert_eq!(aux_mode_bits(MODE_1), None);
        assert_eq!(aux_mode_bits(MODE_3), None);
    }

    #[test]
    fn packing() {
        assert_eq!(pack(&[0xAB]), 8 << 24 | 0xAB << 16);
        assert_eq!(pack(&[0x12, 0x34]), 16 << 24 | 0x12 << 16 | 0x34 << 8);
        assert_eq!(unpack(0x1234, 2, 0), 0x12);
        assert_eq!(unpack(0x1234, 2, 1), 0x34);
        assert_eq!(unpack(0x00AB, 1, 0), 0xAB);
        assert_eq!(
            pack(&[0x12, 0x34, 0x56]),
            24 << 24 | 0x12 << 16 | 0x34 << 8 | 0x56
        );
        assert_eq!(unpack(0x12_3456, 3, 0), 0x12);
        assert_eq!(unpack(0x12_3456, 3, 2), 0x56);
    }
}

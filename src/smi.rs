//! Secondary Memory Interface (SMI): an asynchronous parallel bus with up to
//! 18 data lines, 6 address lines and OE/WE strobes, for displays, FPGAs,
//! ADCs and similar. Polled; DMA through [`Smi::fifo_bus_address`] and
//! [`DREQ`].
//!
//! **Source.** SMI is not in the BCM2711 (or BCM2835) datasheet;
//! the registers, bit fields and the transfer sequences here follow the
//! Raspberry Pi Linux driver (`drivers/misc/bcm2835_smi.c`,
//! `include/linux/broadcom/bcm2835_smi.h`), the SMI clock registers
//! (CM_SMICTL/DIV at CM + 0xB0/0xB4) Linux' `clk-bcm2835.c`.
//!
//! Direct transfers take any width, programmed (FIFO) transfers 8 or 16
//! bits only. After a direct write the value stays on the data lines.
//!
//! Timings (setup, strobe, hold, pace) count cycles of the SMI clock, which
//! the clock manager makes (see [`set_clock`]); the firmware's default rate
//! is not documented.
//!
//! Pins, ALT1 (alternate-function table): SA5..SA0 on GPIO0..5 (GPIO0 is
//! SA5), SOE_N/SE on GPIO6, SWE_N/SRW_N on GPIO7, SD0..SD17 on GPIO8..25.
//! A second set (SA on 28-33, SOE 34, SWE 35, SD0-7 on 36-43) exists, also
//! ALT1. [`mux_pins`] sets up the first set.
//!
//! Interrupt: VC 48 (`interrupt::Interrupt::Smi`, GIC 144). DMA DREQ 4
//! (shared with the scaler FIFOs, see the DMA chapter).

use crate::arch_timer;
use crate::pac::{self, Mmio, Peripheral};

const CS: usize = 0x00;
const L: usize = 0x04;
const A: usize = 0x08;
const D: usize = 0x0C;
const DSR0: usize = 0x10;
const DSW0: usize = 0x14;
const DC: usize = 0x30;
const DCS: usize = 0x34;
const DA: usize = 0x38;
const DD: usize = 0x3C;
const FD: usize = 0x40;

const CS_TXE: u32 = 1 << 30;
const CS_RXD: u32 = 1 << 29;
const CS_TXD: u32 = 1 << 28;
const CS_AFERR: u32 = 1 << 25;
const CS_PXLDAT: u32 = 1 << 14;
const CS_SETERR: u32 = 1 << 13;
const CS_WRITE: u32 = 1 << 5;
const CS_CLEAR: u32 = 1 << 4;
const CS_START: u32 = 1 << 3;
const CS_ACTIVE: u32 = 1 << 2;
const CS_DONE: u32 = 1 << 1;
const CS_ENABLE: u32 = 1 << 0;

const DCS_WRITE: u32 = 1 << 3;
const DCS_DONE: u32 = 1 << 2;
const DCS_START: u32 = 1 << 1;
const DCS_ENABLE: u32 = 1 << 0;

const DC_DMAEN: u32 = 1 << 28;
const DSW_WSWAP: u32 = 1 << 22;

/// DMA request line of the SMI FIFO.
pub const DREQ: u8 = 4;

const TIMEOUT: arch_timer::Duration = arch_timer::Duration::millis(100);

/// Bus width.
///
/// Field values (DSR/DSW bits 31:30): 0 = 8-bit, 1 = 16-bit, 2 = 18-bit,
/// 3 = 9-bit, as the register description in Linux' `bcm2835_smi.h` and
/// Circle's `TSMIDataWidth` (`include/circle/smimaster.h`) give them. The
/// `SMI_WIDTH_9BIT`/`18BIT` constants in the same Linux header have 9 and
/// 18 the other way round, but the driver only ever uses 8 and 16 bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Width {
    /// 8 data lines (SD0-SD7).
    Bits8 = 0,
    /// 16 data lines (SD0-SD15).
    Bits16 = 1,
    /// 18 data lines.
    Bits18 = 2,
    /// 9 data lines.
    Bits9 = 3,
}

impl Width {
    /// Data lines used.
    pub const fn lines(self) -> u8 {
        match self {
            Width::Bits8 => 8,
            Width::Bits16 => 16,
            Width::Bits9 => 9,
            Width::Bits18 => 18,
        }
    }
}

/// Timing of one direction, in SMI clock cycles.
///
/// ```text
/// OE/WE ------+          +--------------------
///             |          |
///             +----------+
/// SA    -<==========================================>-
///         <-setup->  <-strobe->  <-hold->  <-pace->
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// Address/CS to strobe, 1-64.
    pub setup: u8,
    /// Strobe active, 1-128.
    pub strobe: u8,
    /// Strobe inactive to address/CS change, 1-64.
    pub hold: u8,
    /// Gap before the next transfer, 1-128.
    pub pace: u8,
}

impl Timing {
    /// Linux' defaults: setup 1, strobe 3, hold 1, pace 1.
    pub const DEFAULT: Self = Self {
        setup: 1,
        strobe: 3,
        hold: 1,
        pace: 1,
    };

    fn valid(&self) -> bool {
        (1..=64).contains(&self.setup)
            && (1..=128).contains(&self.strobe)
            && (1..=64).contains(&self.hold)
            && (1..=128).contains(&self.pace)
    }
}

/// SMI configuration of one device slot (0-3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Bus width.
    pub width: Width,
    /// Read timing.
    pub read: Timing,
    /// Write timing.
    pub write: Timing,
    /// Motorola 68 style strobes (enable + R/W instead of OE + WE).
    pub mode68: bool,
}

impl Default for Config {
    /// 16 bit, Linux default timings, Intel 80 style strobes.
    fn default() -> Self {
        Self {
            width: Width::Bits16,
            read: Timing::DEFAULT,
            write: Timing::DEFAULT,
            mode68: false,
        }
    }
}

/// SMI errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// A timing value is out of range.
    BadTiming,
    /// Device slot above 3 or address above 63.
    BadAddress,
    /// The transfer did not finish (is the SMI clock running?).
    Timeout,
    /// Writing the settings while a transfer was active (SETERR).
    SettingsError,
    /// FIFO accessed while empty / full (AFERR).
    FifoError,
    /// Programmed (FIFO) transfers support 8- and 16-bit widths only.
    UnsupportedWidth,
    /// More than 2^32 - 1 transfers.
    TooLong,
}

/// Encodes a timing register (DSRn or DSWn, same layout).
pub fn timing_bits(width: Width, t: &Timing, mode68: bool) -> u32 {
    (width as u32) << 30
        | ((t.setup as u32) & 0x3F) << 24
        | (mode68 as u32) << 23
        | ((t.hold as u32) & 0x3F) << 16
        | ((t.pace as u32) & 0x7F) << 8
        | ((t.strobe as u32) & 0x7F)
}

/// The SMI block.
#[derive(Debug)]
pub struct Smi {
    dev: pac::SMI,
    regs: Mmio,
    width: [Width; 4],
    device: u8,
}

impl Smi {
    /// Sets up device slot 0 with `config` and enables the SMI. Mux the
    /// pins first ([`mux_pins`]) and make sure the SMI clock runs
    /// ([`set_clock`]).
    pub fn new(dev: pac::SMI, config: Config) -> Result<Self, Error> {
        let regs = pac::SMI::regs();
        regs.write(CS, 0);
        regs.write(DCS, 0);
        let mut smi = Self {
            dev,
            regs,
            width: [config.width; 4],
            device: 0,
        };
        smi.configure_device(0, config)?;
        // Pack several transfers into each 32-bit FIFO word, as Linux.
        regs.write(CS, CS_PXLDAT | CS_ENABLE);
        regs.write(DCS, DCS_ENABLE);
        Ok(smi)
    }

    /// Programs the timing and width of device slot `device` (0-3).
    pub fn configure_device(&mut self, device: u8, config: Config) -> Result<(), Error> {
        if device > 3 {
            return Err(Error::BadAddress);
        }
        if !config.read.valid() || !config.write.valid() {
            return Err(Error::BadTiming);
        }
        let mut dsw = timing_bits(config.width, &config.write, config.mode68);
        // Linux sets WSWAP for 8-bit buses.
        if config.width == Width::Bits8 {
            dsw |= DSW_WSWAP;
        }
        let off = 8 * device as usize;
        self.regs.write(
            DSR0 + off,
            timing_bits(config.width, &config.read, config.mode68),
        );
        self.regs.write(DSW0 + off, dsw);
        self.width[device as usize] = config.width;
        if self.regs.read(CS) & CS_SETERR != 0 {
            self.regs.write(CS, self.regs.read(CS) | CS_SETERR);
            return Err(Error::SettingsError);
        }
        Ok(())
    }

    /// Selects the device slot and the address put on SA0-5 for
    /// programmed and direct transfers.
    pub fn set_address(&mut self, device: u8, address: u8) -> Result<(), Error> {
        if device > 3 || address > 63 {
            return Err(Error::BadAddress);
        }
        let a = (device as u32) << 8 | address as u32;
        self.regs.write(A, a);
        self.regs.write(DA, a);
        self.device = device;
        Ok(())
    }

    fn wait(&self, reg: usize, bit: u32) -> Result<(), Error> {
        let start = arch_timer::now();
        while self.regs.read(reg) & bit == 0 {
            if arch_timer::now() - start > TIMEOUT {
                return Err(Error::Timeout);
            }
        }
        Ok(())
    }

    fn wait_clear(&self, reg: usize, bit: u32) -> Result<(), Error> {
        let start = arch_timer::now();
        while self.regs.read(reg) & bit != 0 {
            if arch_timer::now() - start > TIMEOUT {
                return Err(Error::Timeout);
            }
        }
        Ok(())
    }

    /// One direct (programmed I/O) write of `value` at the current address.
    pub fn direct_write(&mut self, value: u32) -> Result<(), Error> {
        self.regs.write(DCS, DCS_ENABLE | DCS_WRITE);
        self.regs.write(DD, value);
        self.regs.write(DCS, DCS_ENABLE | DCS_WRITE | DCS_START);
        self.wait(DCS, DCS_DONE)
    }

    /// One direct read at the current address.
    pub fn direct_read(&mut self) -> Result<u32, Error> {
        self.regs.write(DCS, DCS_ENABLE);
        self.regs.write(DCS, DCS_ENABLE | DCS_START);
        self.wait(DCS, DCS_DONE)?;
        Ok(self.regs.read(DD))
    }

    /// Transfers per FIFO word for the current device's width.
    fn per_word(&self) -> Result<u32, Error> {
        match self.width[self.device as usize] {
            Width::Bits8 => Ok(4),
            Width::Bits16 => Ok(2),
            _ => Err(Error::UnsupportedWidth),
        }
    }

    fn disable_programmed(&self, extra_clear: u32) -> Result<u32, Error> {
        let cs = self.regs.read(CS) & !(CS_ENABLE | extra_clear);
        self.regs.write(CS, cs);
        self.wait_clear(CS, CS_ENABLE)?;
        Ok(cs)
    }

    /// Programmed write of `transfers` bus cycles from packed FIFO words
    /// (4 bytes or 2 halfwords per word, little-endian, first transfer in
    /// the low bits). `words` must hold at least `transfers` cycles.
    pub fn write_words(&mut self, words: &[u32], transfers: u32) -> Result<(), Error> {
        let per_word = self.per_word()?;
        let needed = transfers.div_ceil(per_word) as usize;
        if needed > words.len() {
            return Err(Error::TooLong);
        }
        if self.regs.read(CS) & CS_TXE == 0 {
            self.regs.write(CS, self.regs.read(CS) | CS_CLEAR);
        }
        let mut cs = self.disable_programmed(0)?;
        self.regs.write(L, transfers);
        cs |= CS_WRITE | CS_ENABLE;
        self.regs.write(CS, cs);
        self.regs.write(CS, cs | CS_START);
        for &w in &words[..needed] {
            self.wait(CS, CS_TXD)?;
            self.regs.write(D, w);
        }
        self.wait(CS, CS_DONE)?;
        self.check_fifo()
    }

    /// Programmed read of `transfers` bus cycles into packed FIFO words.
    /// Returns the number of words written to `words`.
    pub fn read_words(&mut self, words: &mut [u32], transfers: u32) -> Result<usize, Error> {
        let per_word = self.per_word()?;
        let needed = transfers.div_ceil(per_word) as usize;
        if needed > words.len() {
            return Err(Error::TooLong);
        }
        let mut cs = self.disable_programmed(CS_WRITE)?;
        self.regs.write(L, transfers);
        cs |= CS_ENABLE;
        self.regs.write(CS, cs);
        self.wait_clear(CS, CS_ACTIVE)?;
        self.regs.write(CS, cs | CS_CLEAR);
        self.regs.write(CS, cs | CS_START);
        let mut n = 0;
        let start = arch_timer::now();
        while self.regs.read(CS) & CS_DONE == 0 {
            if self.regs.read(CS) & CS_RXD != 0 && n < needed {
                words[n] = self.regs.read(D);
                n += 1;
            }
            if arch_timer::now() - start > TIMEOUT {
                return Err(Error::Timeout);
            }
        }
        // Whatever is left in the FIFO (FD.FCNT words).
        let mut left = self.regs.read(FD) & 0x3F;
        while left > 0 && n < needed {
            words[n] = self.regs.read(D);
            n += 1;
            left -= 1;
        }
        self.check_fifo()?;
        Ok(n)
    }

    /// Writes `data` on an 8-bit bus (one byte per cycle).
    pub fn write_bytes(&mut self, data: &[u8]) -> Result<(), Error> {
        if self.width[self.device as usize] != Width::Bits8 {
            return Err(Error::UnsupportedWidth);
        }
        // Pack in chunks to keep the stack small; each chunk is one
        // programmed transfer.
        for chunk in data.chunks(256) {
            let mut words = [0u32; 64];
            for (i, w) in chunk.chunks(4).enumerate() {
                let mut b = [0u8; 4];
                b[..w.len()].copy_from_slice(w);
                words[i] = u32::from_le_bytes(b);
            }
            self.write_words(&words, chunk.len() as u32)?;
        }
        Ok(())
    }

    /// Writes `data` on a 16-bit bus (one halfword per cycle).
    pub fn write_halfwords(&mut self, data: &[u16]) -> Result<(), Error> {
        if self.width[self.device as usize] != Width::Bits16 {
            return Err(Error::UnsupportedWidth);
        }
        for chunk in data.chunks(128) {
            let mut words = [0u32; 64];
            for (i, h) in chunk.chunks(2).enumerate() {
                words[i] = h[0] as u32 | (*h.get(1).unwrap_or(&0) as u32) << 16;
            }
            self.write_words(&words, chunk.len() as u32)?;
        }
        Ok(())
    }

    /// Reads `buf.len()` bytes from an 8-bit bus.
    pub fn read_bytes(&mut self, buf: &mut [u8]) -> Result<(), Error> {
        if self.width[self.device as usize] != Width::Bits8 {
            return Err(Error::UnsupportedWidth);
        }
        for chunk in buf.chunks_mut(256) {
            let mut words = [0u32; 64];
            self.read_words(&mut words, chunk.len() as u32)?;
            for (i, b) in chunk.iter_mut().enumerate() {
                *b = words[i / 4].to_le_bytes()[i % 4];
            }
        }
        Ok(())
    }

    fn check_fifo(&mut self) -> Result<(), Error> {
        let cs = self.regs.read(CS);
        if cs & CS_AFERR != 0 {
            self.regs.write(CS, cs | CS_AFERR);
            return Err(Error::FifoError);
        }
        Ok(())
    }

    /// Enables DMA requests with the read/write request thresholds (FIFO
    /// words, 0-63), as Linux: read 1, write 63, panic 32.
    pub fn set_dma(&mut self, enable: bool, read_thresh: u8, write_thresh: u8) {
        let dc = if enable { DC_DMAEN } else { 0 }
            | 0x20 << 18
            | 0x20 << 12
            | ((read_thresh as u32) & 0x3F) << 6
            | ((write_thresh as u32) & 0x3F);
        self.regs.write(DC, dc);
    }

    /// Bus address of the data FIFO, for DMA.
    pub fn fifo_bus_address(&self) -> u32 {
        pac::bus_address(pac::SMI::BASE + D).unwrap()
    }

    /// Disables the SMI and returns the peripheral.
    pub fn free(self) -> pac::SMI {
        self.regs.write(CS, 0);
        self.regs.write(DCS, 0);
        self.dev
    }
}

/// Muxes the first SMI pin set to ALT1: `address_lines` SA lines (from
/// SA0 = GPIO5 down to SA5 = GPIO0), SOE (GPIO6), SWE (GPIO7) and the data
/// lines SD0.. from GPIO8 for `width`.
///
/// # Safety
/// Reconfigures GPIOs without owning them; nothing else may use those pins.
pub unsafe fn mux_pins(width: Width, address_lines: u8) {
    use crate::gpio::{Function, raw};
    for i in 0..address_lines.min(6) {
        raw::set_function(5 - i, Function::Alt1);
    }
    raw::set_function(6, Function::Alt1);
    raw::set_function(7, Function::Alt1);
    for i in 0..width.lines() {
        raw::set_function(8 + i, Function::Alt1);
    }
}

/// Starts the SMI clock from `source` with integer divisor `divi` (1-15):
/// SMI clock = source / divi, written straight to CM_SMICTL/DIV
/// (CM + 0xB0/0xB4, per Linux' clk-bcm2835). `clocks::ClockManager` also
/// drives this generator, as `clocks::ClockId::Smi`.
///
/// # Safety
/// Writes the clock manager without owning it; nothing else may use the
/// SMI clock generator.
pub unsafe fn set_clock(source: crate::clocks::ClockSource, divi: u8) {
    const PASSWORD: u32 = 0x5A << 24;
    const CTL: usize = 0xB0;
    const DIV: usize = 0xB4;
    const ENAB: u32 = 1 << 4;
    const KILL: u32 = 1 << 5;
    const BUSY: u32 = 1 << 7;
    let cm = pac::CM::regs();
    cm.write(CTL, PASSWORD | (cm.read(CTL) & 0xF));
    let start = arch_timer::now();
    while cm.read(CTL) & BUSY != 0 {
        if arch_timer::now() - start > arch_timer::Duration::millis(10) {
            cm.write(CTL, PASSWORD | KILL);
            break;
        }
    }
    cm.write(DIV, PASSWORD | ((divi.clamp(1, 15) as u32) << 12));
    cm.write(CTL, PASSWORD | source.bits());
    cm.write(CTL, PASSWORD | source.bits() | ENAB);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timing_encoding() {
        let t = Timing {
            setup: 64,
            strobe: 128,
            hold: 2,
            pace: 3,
        };
        // 64 and 128 wrap to 0 in their fields (the hardware's max).
        assert_eq!(
            timing_bits(Width::Bits16, &t, false),
            1 << 30 | 2 << 16 | 3 << 8
        );
        assert_eq!(
            timing_bits(Width::Bits8, &Timing::DEFAULT, true),
            1 << 24 | 1 << 23 | 1 << 16 | 1 << 8 | 3
        );
        assert!(
            !Timing {
                setup: 0,
                ..Timing::DEFAULT
            }
            .valid()
        );
        assert!(Timing::DEFAULT.valid());
    }
}

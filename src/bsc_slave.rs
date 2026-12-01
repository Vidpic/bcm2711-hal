//! The BSC/SPI slave: one controller that works as an I2C slave
//! ([`I2cSlave`]) or an SPI slave ([`SpiSlave`]), polled.
//!
//! **Source and status.** The BCM2711 datasheet lists the block only in its
//! DMA and interrupt tables and in the pin table (BSCSL on GPIO 8-11,
//! ALT3); the registers are documented in the *BCM2835* ARM Peripherals
//! datasheet, chapter 11 (base 0x7E21_4000, the same on the BCM2711).
//! Linux has no upstream driver for it; pigpio's `bscXfer` and Circle's
//! `CI2CSlave` (`lib/i2cslave.cpp`) use it on the Pi 4, at the same base
//! and with the same register bits, on GPIO10/11 ALT3. Circle's FR
//! decoding adds the FIFO levels: TX level in bits 10:6, RX level in bits
//! 15:11. `examples/diagnostics/jumper_test.rs` drives the I2C slave
//! from I2C1 over jumpers.
//!
//! **SPI slave mode only half works:**
//!
//! - Pins: MOSI is **GPIO9** and MISO **GPIO10** ([`MosiPin`],
//!   [`MisoPin`]), the other way round than pigpio/Circle state for the
//!   BCM2835 layout.
//! - The first byte of each transfer is lost on the way in, and a dummy
//!   0x00 goes out in its place.
//! - Transfers alternate: in one the slave receives and sends nothing, in
//!   the next it sends (bytes queued for the previous one) and receives
//!   nothing.
//! - CR.BRK does not empty the TX FIFO: neither a pulse, nor BRK held for
//!   10 us, nor BRK with the block disabled. Bytes queued earlier stay and
//!   are sent first, also after [`SpiSlave::new`] (which relies on BRK).
//!
//! Treat the SPI slave as unusable until these are resolved.
//!
//! Limits (BCM2835 datasheet): I2C slave only, 7-bit addresses, up to
//! 400 kHz, **no clock stretching** — the master never waits, so data for a
//! read must already be in the TX FIFO when the master asks; an empty FIFO
//! makes the slave send garbage and sets the underrun flag. The FIFOs hold
//! 16 bytes each. DMA is "not supported" per the datasheet, although DREQs
//! 8/9 are listed for it; Broadcom's generated register header
//! (`i2c_spi_slv.h`, BSD-3) does list a DMACR register (+0x28: RXDMAE,
//! TXDMAE, DMAONERR), exposed as `set_dma`.
//!
//! Pins (ALT3): GPIO8 CE (SPI), GPIO9 MOSI (SPI), GPIO10 SDA (I2C) / MISO (SPI),
//! GPIO11 SCL / SCLK. Interrupt: VC 43 (`interrupt::Interrupt::SpiBscSlave`,
//! GIC 139).

use crate::pac::{self, Mmio, Peripheral};
use crate::typelevel::Sealed;

const DR: usize = 0x00;
const RSR: usize = 0x04;
const SLV: usize = 0x08;
const CR: usize = 0x0C;
const FR: usize = 0x10;
const IFLS: usize = 0x14;
const IMSC: usize = 0x18;
const RIS: usize = 0x1C;
const MIS: usize = 0x20;
const ICR: usize = 0x24;
/// DMA control (`I2C_SPI_SLV_DMACR` in Broadcom's `i2c_spi_slv.h`).
const DMACR: usize = 0x28;

/// DMA request line for transmit (BCM2711 DREQ table).
pub const DREQ_TX: u8 = 8;
/// DMA request line for receive.
pub const DREQ_RX: u8 = 9;

const CR_EN: u32 = 1 << 0;
const CR_SPI: u32 = 1 << 1;
const CR_I2C: u32 = 1 << 2;
const CR_CPHA: u32 = 1 << 3;
const CR_CPOL: u32 = 1 << 4;
const CR_BRK: u32 = 1 << 7;
const CR_TXE: u32 = 1 << 8;
const CR_RXE: u32 = 1 << 9;

const FR_TXBUSY: u32 = 1 << 0;
const FR_RXFE: u32 = 1 << 1;
const FR_TXFF: u32 = 1 << 2;
const FR_RXFF: u32 = 1 << 3;
const FR_TXFE: u32 = 1 << 4;
const FR_RXBUSY: u32 = 1 << 5;

const RSR_OE: u32 = 1 << 0;
const RSR_UE: u32 = 1 << 1;

/// FIFO depth in bytes.
pub const FIFO_SIZE: usize = 16;

/// A pin that can be SDA of the I2C slave (GPIO10).
pub trait SdaMosiPin: Sealed {}
/// A pin that can be SCL (I2C) / SCLK (SPI) of the slave.
pub trait SclSclkPin: Sealed {}
/// A pin that can be MOSI (input) of the SPI slave: GPIO9 on the BCM2711
/// (not GPIO10, the SDA pin, as for the BCM2835).
pub trait MosiPin: Sealed {}
/// A pin that can be MISO (output) of the SPI slave: GPIO10 on the
/// BCM2711.
pub trait MisoPin: Sealed {}
/// A pin that can be the chip enable of the SPI slave.
pub trait CePin: Sealed {}

// `crate::valid_pins!` needs a peripheral parameter, which this
// single-instance block does not have, hence a local macro.
macro_rules! slave_pins {
    ($Trait:ident: $Id:ident) => {
        impl<P: crate::gpio::PullType> $Trait
            for crate::gpio::Pin<crate::gpio::$Id, crate::gpio::FunctionAlt3, P>
        {
        }
    };
}
slave_pins!(CePin: Gpio8);
slave_pins!(MosiPin: Gpio9);
slave_pins!(MisoPin: Gpio10);
slave_pins!(SdaMosiPin: Gpio10);
slave_pins!(SclSclkPin: Gpio11);

/// FIFO and line state (FR register).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status(pub u32);

impl Status {
    /// A master is reading from us (I2C) / a transfer is clocking out.
    pub fn tx_busy(self) -> bool {
        self.0 & FR_TXBUSY != 0
    }
    /// A master is writing to us / a transfer is clocking in.
    pub fn rx_busy(self) -> bool {
        self.0 & FR_RXBUSY != 0
    }
    /// RX FIFO empty.
    pub fn rx_empty(self) -> bool {
        self.0 & FR_RXFE != 0
    }
    /// RX FIFO full.
    pub fn rx_full(self) -> bool {
        self.0 & FR_RXFF != 0
    }
    /// TX FIFO empty.
    pub fn tx_empty(self) -> bool {
        self.0 & FR_TXFE != 0
    }
    /// TX FIFO full.
    pub fn tx_full(self) -> bool {
        self.0 & FR_TXFF != 0
    }
    /// Bytes in the TX FIFO.
    pub fn tx_level(self) -> u8 {
        ((self.0 >> 6) & 0x1F) as u8
    }
    /// Bytes in the RX FIFO.
    pub fn rx_level(self) -> u8 {
        ((self.0 >> 11) & 0x1F) as u8
    }
}

/// Error flags (RSR).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Errors {
    /// A byte arrived while the RX FIFO was full and was lost.
    pub overrun: bool,
    /// The master read while the TX FIFO was empty.
    pub underrun: bool,
}

/// Interrupt sources (IMSC/RIS/MIS/ICR bits).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Interrupts(pub u32);

impl Interrupts {
    /// RX FIFO reached its level.
    pub const RX: Self = Self(1 << 0);
    /// TX FIFO fell to its level.
    pub const TX: Self = Self(1 << 1);
    /// Break.
    pub const BREAK: Self = Self(1 << 2);
    /// RX overrun.
    pub const OVERRUN: Self = Self(1 << 3);

    /// Union.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

/// FIFO interrupt level (1/8 .. 7/8).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FifoLevel {
    /// 1/8.
    Eighth = 0,
    /// 1/4.
    Quarter = 1,
    /// 1/2.
    Half = 2,
    /// 3/4.
    ThreeQuarters = 3,
    /// 7/8.
    SevenEighths = 4,
}

/// What [`I2cSlave::poll`] saw happen since the last call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Event {
    /// The master is writing: data waits in the RX FIFO.
    DataReceived,
    /// The master started reading (TX busy rose).
    ReadStarted,
    /// The bus went idle after a transfer (both busy flags fell). The
    /// controller has no STOP flag; this is the closest it reports.
    Idle,
}

/// Register-level core shared by both modes.
#[derive(Debug)]
struct Core {
    regs: Mmio,
    was_busy: bool,
    was_tx_busy: bool,
}

impl Core {
    fn new(cr: u32) -> Self {
        let regs = pac::BSC_SLAVE::regs();
        regs.write(CR, 0);
        regs.write(IMSC, 0);
        regs.write(ICR, 0xF);
        regs.write(RSR, 0);
        // BRK stops the current operation and clears the FIFOs.
        regs.write(CR, CR_BRK);
        regs.write(CR, cr | CR_EN | CR_TXE | CR_RXE);
        Self {
            regs,
            was_busy: false,
            was_tx_busy: false,
        }
    }

    fn status(&self) -> Status {
        Status(self.regs.read(FR))
    }

    fn read(&mut self, buf: &mut [u8]) -> usize {
        let mut n = 0;
        while n < buf.len() && self.regs.read(FR) & FR_RXFE == 0 {
            buf[n] = self.regs.read(DR) as u8;
            n += 1;
        }
        n
    }

    fn write(&mut self, data: &[u8]) -> usize {
        let mut n = 0;
        while n < data.len() && self.regs.read(FR) & FR_TXFF == 0 {
            self.regs.write(DR, data[n] as u32);
            n += 1;
        }
        n
    }

    fn errors(&self) -> Errors {
        let rsr = self.regs.read(RSR);
        Errors {
            overrun: rsr & RSR_OE != 0,
            underrun: rsr & RSR_UE != 0,
        }
    }

    fn clear_errors(&mut self) {
        // "Cleared by writing 0".
        self.regs.write(RSR, 0);
    }

    fn clear_fifos(&mut self) {
        let cr = self.regs.read(CR);
        self.regs.write(CR, cr | CR_BRK);
        self.regs.write(CR, cr & !CR_BRK);
    }

    fn poll(&mut self) -> Option<Event> {
        let s = self.status();
        let busy = s.rx_busy() || s.tx_busy();
        let event = if s.tx_busy() && !self.was_tx_busy {
            Some(Event::ReadStarted)
        } else if !s.rx_empty() {
            Some(Event::DataReceived)
        } else if self.was_busy && !busy {
            Some(Event::Idle)
        } else {
            None
        };
        self.was_busy = busy;
        self.was_tx_busy = s.tx_busy();
        event
    }

    fn disable(&mut self) {
        self.regs.write(CR, 0);
    }
}

macro_rules! common_api {
    () => {
        /// FIFO and busy flags.
        pub fn status(&self) -> Status {
            self.core.status()
        }

        /// Drains received bytes into `buf`; returns the count.
        pub fn read(&mut self, buf: &mut [u8]) -> usize {
            self.core.read(buf)
        }

        /// Queues bytes for the master to read; returns how many fit
        /// (the TX FIFO holds [`FIFO_SIZE`]).
        pub fn write(&mut self, data: &[u8]) -> usize {
            self.core.write(data)
        }

        /// Overrun / underrun flags.
        pub fn errors(&self) -> Errors {
            self.core.errors()
        }

        /// Clears the error flags.
        pub fn clear_errors(&mut self) {
            self.core.clear_errors();
        }

        /// Empties both FIFOs (BRK).
        pub fn clear_fifos(&mut self) {
            self.core.clear_fifos();
        }

        /// Reports one event since the last call (see [`Event`]).
        pub fn poll(&mut self) -> Option<Event> {
            self.core.poll()
        }

        /// Enables the interrupt sources in `irqs` (the rest off).
        pub fn set_interrupts(&mut self, irqs: Interrupts) {
            self.core.regs.write(IMSC, irqs.0 & 0xF);
        }

        /// Raw (unmasked) interrupt status.
        pub fn raw_interrupts(&self) -> Interrupts {
            Interrupts(self.core.regs.read(RIS) & 0xF)
        }

        /// Enabled pending interrupts.
        pub fn pending_interrupts(&self) -> Interrupts {
            Interrupts(self.core.regs.read(MIS) & 0xF)
        }

        /// Clears interrupt sources.
        pub fn clear_interrupts(&mut self, irqs: Interrupts) {
            self.core.regs.write(ICR, irqs.0 & 0xF);
        }

        /// FIFO levels for the RX and TX interrupts.
        pub fn set_fifo_levels(&mut self, rx: FifoLevel, tx: FifoLevel) {
            self.core.regs.write(IFLS, (rx as u32) << 3 | tx as u32);
        }

        /// Enables DMA requests (DMACR RXDMAE/TXDMAE; `stop_on_error` sets
        /// DMAONERR). Use with [`DREQ_RX`]/[`DREQ_TX`] and
        /// [`Self::fifo_bus_address`]. The BCM2835 datasheet calls DMA
        /// unsupported.
        pub fn set_dma(&mut self, rx: bool, tx: bool, stop_on_error: bool) {
            self.core.regs.write(
                DMACR,
                rx as u32 | (tx as u32) << 1 | (stop_on_error as u32) << 2,
            );
        }

        /// Bus address of the data register (DR), for DMA.
        pub fn fifo_bus_address(&self) -> u32 {
            pac::bus_address(pac::BSC_SLAVE::BASE + DR).unwrap()
        }
    };
}

/// The I2C slave.
#[derive(Debug)]
pub struct I2cSlave<SDA, SCL> {
    dev: pac::BSC_SLAVE,
    pins: (SDA, SCL),
    core: Core,
}

impl<SDA: SdaMosiPin, SCL: SclSclkPin> I2cSlave<SDA, SCL> {
    /// Enables the I2C slave at the 7-bit `address`, with RX and TX on.
    /// Pull-ups on SDA/SCL are the bus's business (external, or the pins'
    /// internal pull-ups for short buses).
    pub fn new(dev: pac::BSC_SLAVE, pins: (SDA, SCL), address: u8) -> Self {
        let regs = pac::BSC_SLAVE::regs();
        regs.write(CR, 0);
        regs.write(SLV, (address & 0x7F) as u32);
        Self {
            dev,
            pins,
            core: Core::new(CR_I2C),
        }
    }

    /// The configured address.
    pub fn address(&self) -> u8 {
        (self.core.regs.read(SLV) & 0x7F) as u8
    }

    common_api!();

    /// Disables the slave and returns the peripheral and pins.
    pub fn free(mut self) -> (pac::BSC_SLAVE, (SDA, SCL)) {
        self.core.disable();
        (self.dev, self.pins)
    }
}

/// SPI mode of the slave.
pub use embedded_hal::spi::Mode;

/// The SPI slave.
#[derive(Debug)]
pub struct SpiSlave<MOSI, SCLK, MISO, CE> {
    dev: pac::BSC_SLAVE,
    pins: (MOSI, SCLK, MISO, CE),
    core: Core,
}

impl<MOSI: MosiPin, SCLK: SclSclkPin, MISO: MisoPin, CE: CePin> SpiSlave<MOSI, SCLK, MISO, CE> {
    /// Enables the SPI slave in `mode`. Bytes clocked in land in the RX
    /// FIFO; the TX FIFO is clocked out on MISO (pre-fill it).
    pub fn new(dev: pac::BSC_SLAVE, pins: (MOSI, SCLK, MISO, CE), mode: Mode) -> Self {
        Self {
            dev,
            pins,
            core: Core::new(CR_SPI | cr_mode(mode)),
        }
    }

    common_api!();

    /// Disables the slave and returns the peripheral and pins.
    pub fn free(mut self) -> (pac::BSC_SLAVE, (MOSI, SCLK, MISO, CE)) {
        self.core.disable();
        (self.dev, self.pins)
    }
}

/// CR bits for an SPI mode.
pub fn cr_mode(mode: Mode) -> u32 {
    use embedded_hal::spi::{Phase, Polarity};
    let mut cr = 0;
    if mode.polarity == Polarity::IdleHigh {
        cr |= CR_CPOL;
    }
    if mode.phase == Phase::CaptureOnSecondTransition {
        cr |= CR_CPHA;
    }
    cr
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_fields() {
        let s = Status((5 << 11) | (3 << 6) | FR_TXFE | FR_RXBUSY);
        assert_eq!(s.rx_level(), 5);
        assert_eq!(s.tx_level(), 3);
        assert!(s.tx_empty() && s.rx_busy() && !s.tx_busy());
    }

    #[test]
    fn modes() {
        assert_eq!(cr_mode(embedded_hal::spi::MODE_0), 0);
        assert_eq!(cr_mode(embedded_hal::spi::MODE_3), CR_CPOL | CR_CPHA);
    }
}

//! Auxiliary peripherals: the mini UART (UART1) and the universal SPI
//! master SPI1.
//!
//! ```no_run
//! # use bcm2711_hal::{aux::{Aux, MiniUart, MiniUartConfig}, gpio::Pins, pac::Peripherals, mailbox};
//! # use bcm2711_hal::fugit::RateExtU32;
//! # use core::fmt::Write;
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let aux = Aux::new(p.AUX);
//! let core = bcm2711_hal::clocks::measured_core_clock().unwrap();
//! let pins = (pins.gpio14.into_alt5(), pins.gpio15.into_alt5());
//! let mut uart = MiniUart::new(aux.mini_uart, pins, MiniUartConfig::default(), core).unwrap();
//! writeln!(uart, "hello").unwrap();
//! ```
//!
//! Both run from the VPU core clock, so their baud rate / SCLK changes if
//! the firmware scales the core clock. `boot/config.txt` fixes it
//! (`core_freq=500`, `core_freq_min=500`), but under-voltage throttling
//! still lowers it; pass the value from
//! [`clocks::measured_core_clock`](crate::clocks::measured_core_clock),
//! not `mailbox::clock_rate(Clock::Core)` (the configured rate).
//!
//! The three auxiliaries share one enable register (AUX_ENABLES), updated
//! inside a critical section, and one interrupt: VC IRQ 29 (GIC SPI 125).
//! [`interrupt_status`] tells which of them raised it.
//!
//! SPI2 exists in the register map but is not user-accessible on the
//! BCM2711 (no GPIO alternate function, datasheet table 95), so no driver
//! is offered for it.

use crate::pac::{AUX, Mmio, Peripheral};

mod mini_uart;
mod spi1;

pub use mini_uart::{
    DataBits, MiniUart, MiniUartConfig, MiniUartCtsPin, MiniUartError, MiniUartInterrupts,
    MiniUartPinout, MiniUartRtsPin, MiniUartRxPin, MiniUartTxPin, baud_register,
};
pub use spi1::{
    AuxChipSelect, AuxCsPin, AuxHwCsDevice, AuxMisoPin, AuxMosiPin, AuxSclkPin, AuxSpi,
    AuxSpiError, AuxSpiPinout, Spi1, aux_mode_bits, spi_speed,
};

const AUX_IRQ: usize = 0x00;
const AUX_ENABLES: usize = 0x04;

fn regs() -> Mmio {
    AUX::regs()
}

fn set_enabled(bit: u32, on: bool) {
    critical_section::with(|_| regs().modify(AUX_ENABLES, bit, if on { bit } else { 0 }));
}

/// Pending auxiliary interrupts (AUX_IRQ): bit 0 mini UART, bit 1 SPI1,
/// bit 2 SPI2.
pub fn interrupt_status() -> u32 {
    regs().read(AUX_IRQ) & 0b111
}

/// The auxiliary block split into its peripherals.
#[derive(Debug)]
pub struct Aux {
    /// The mini UART.
    pub mini_uart: MiniUartPeripheral,
    /// SPI1.
    pub spi1: Spi1Peripheral,
}

impl Aux {
    /// Splits the block. Does not touch the hardware.
    pub fn new(_aux: AUX) -> Self {
        Self {
            mini_uart: MiniUartPeripheral { _private: () },
            spi1: Spi1Peripheral { _private: () },
        }
    }
}

/// Ownership token of the mini UART.
#[derive(Debug)]
pub struct MiniUartPeripheral {
    _private: (),
}

/// Ownership token of SPI1.
#[derive(Debug)]
pub struct Spi1Peripheral {
    _private: (),
}

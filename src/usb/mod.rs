//! USB 2.0 device mode on the Synopsys DWC2 OTG controller (`usb` feature):
//! a [`usb-device`](https://docs.rs/usb-device) bus driver.
//!
//! On the CM4 this is the micro-USB / `rpiboot` port (with the rpiboot
//! jumper off); on the Pi 4B the USB-C power port. The link runs at full
//! speed (12 Mbit/s) over the core's UTMI+ PHY.
//!
//! ```ignore
//! let usb = bcm2711_hal::usb::Usb::new(p.USB).unwrap();
//! let bus = UsbBus::new(usb, EP_MEMORY);   // EP_MEMORY: &'static mut [u32; 1024]
//! let mut serial = usbd_serial::SerialPort::new(&bus);
//! let mut dev = UsbDeviceBuilder::new(&bus, UsbVidPid(0x1209, 0x0001)).build();
//! loop { dev.poll(&mut [&mut serial]); }
//! ```
//!
//! USB needs answers within milliseconds: call `poll` often, or run it
//! from the controller's interrupt.
//!
//! The driver is a BCM2711-only rewrite of `synopsys-usb-otg` 0.5.0
//! (MIT, Copyright (c) 2018-2020 Matti Virkkunen, Vadim Kaushan). It issues
//! the same register sequences as that crate's STM32F429 path (DWC2 v2.8x,
//! like the BCM2711's v2.80a), with the STM32 `GCCFG` handling replaced by
//! the UTMI+ setup Linux' `dwc2` uses, and every busy-wait bounded.
//! Register offsets and bits are from Linux' `drivers/usb/dwc2/hw.h`.
//!
//! # Interrupt-driven operation
//!
//! [`UsbBus`] unmasks its core interrupts (reset, enumeration done,
//! suspend, wake-up, RX FIFO level, IN endpoints) and the global interrupt
//! (`GAHBCFG.GINT`) when the device is enabled. The line is VC IRQ 9, GIC
//! id 105 ([`INTERRUPT`]), level-triggered: it stays asserted while any
//! unmasked GINTSTS bit is set. So:
//!
//! 1. keep `UsbDevice` and the classes in a `critical_section::Mutex`
//!    shared with the handler,
//! 2. `interrupt::init()`, `interrupt::register(usb::INTERRUPT, handler)`,
//!    [`enable_interrupt`], `interrupt::enable_irqs()`,
//! 3. in the handler: `device.poll(&mut [..])`, then **drain every OUT
//!    endpoint** (e.g. `serial.read()` until `WouldBlock`) into a software
//!    buffer. The driver leaves received OUT data in the FIFO until a class
//!    reads it, and RXFLVL stays set until then: a handler that does not
//!    read fires again immediately and starves the main program. When the
//!    software buffer is full, read and drop (count the loss).
//! 4. Writes from thread context (e.g. `serial.write`) go through the same
//!    mutex; the class flushes on the next IN-complete interrupt.
//!
//! [`pending_sources`] shows which enabled sources are set, to find a
//! handler that does not clear one. See `examples/usb/usb_serial_irq.rs`.

#[cfg(feature = "embassy-usb")]
pub mod embassy;

mod bus;
mod fifo;
mod hw;
mod reg;
#[cfg(test)]
mod tests;

pub use bus::UsbBus;

use crate::mailbox;
use crate::pac::{self, Mmio};

/// Endpoints (each with an IN and an OUT half), EP0 included: all the core
/// has (GHWCFG2 gives 8, see [`Usb::hardware_endpoints`]). A device with
/// two CDC-ACM functions (EP0 + 6, `examples/usb/usb_serial_dual.rs`) fits
/// in them.
pub const ENDPOINT_COUNT: usize = 8;

/// FIFO RAM the driver hands out, in 32-bit words: well below the core's
/// 4080 (see [`Usb::fifo_depth_words`]), enough for all endpoints at
/// 64-byte packets.
pub const FIFO_DEPTH_WORDS: usize = 1024;

/// Words of RX FIFO reserved on top of the OUT packet sizes (for SETUP
/// packets and status entries). Empirical value from `synopsys-usb-otg`.
const RX_FIFO_EXTRA_WORDS: usize = 30;

/// Smallest TX FIFO per IN endpoint, in words.
const TX_FIFO_MIN_WORDS: usize = 16;

/// UTMI+ turnaround time for an 8-bit interface (Linux' `dwc2_hs_phy_init`).
const TRDT_UTMI_8BIT: u32 = 9;

/// The BCM2711 USB OTG controller, powered and ready for [`UsbBus::new`].
#[derive(Debug)]
pub struct Usb {
    _usb: pac::USB,
}

/// Errors bringing up the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The mailbox call to power the controller failed.
    Mailbox(mailbox::Error),
    /// The firmware reports the power domain still off.
    PowerDomainOff,
}

impl Usb {
    /// Switches on the USB power domain through the firmware and returns
    /// the controller.
    pub fn new(usb: pac::USB) -> Result<Self, Error> {
        match mailbox::set_power_state(mailbox::Device::Usb, true) {
            Ok(true) => Ok(Self { _usb: usb }),
            Ok(false) => Err(Error::PowerDomainOff),
            Err(e) => Err(Error::Mailbox(e)),
        }
    }

    /// Wraps a controller whose power domain is already on (e.g. switched
    /// on through another mailbox implementation).
    ///
    /// # Safety
    /// The USB power domain must be on: an unpowered core reads as zeros,
    /// and the driver then runs into its timeouts.
    pub unsafe fn new_powered(usb: pac::USB) -> Self {
        Self { _usb: usb }
    }

    /// Device endpoints the core was synthesised with, EP0 included:
    /// GHWCFG2 bits 13:10 (NumDevEps, endpoints besides EP0) + 1, as in
    /// Linux' `dwc2/hw.h`. Read it on the board before raising
    /// [`ENDPOINT_COUNT`].
    pub fn hardware_endpoints(&self) -> usize {
        ((regs().read(reg::GHWCFG2) >> 10) & 0xF) as usize + 1
    }

    /// Device FIFO RAM in 32-bit words: GHWCFG3 bits 31:16 (Linux'
    /// `dwc2/hw.h`). [`FIFO_DEPTH_WORDS`] must not exceed it.
    pub fn fifo_depth_words(&self) -> usize {
        (regs().read(reg::GHWCFG3) >> 16) as usize
    }
}

fn regs() -> Mmio {
    Mmio::new(pac::USB::BASE)
}

/// The controller's interrupt (VC IRQ 9, GIC id 105).
pub const INTERRUPT: crate::interrupt::Interrupt = crate::interrupt::Interrupt::Usb;

/// Enables the controller's interrupt in the GIC. The core-side sources are
/// unmasked by the driver; call `interrupt::init()` first and
/// `interrupt::enable_irqs()` afterwards.
pub fn enable_interrupt() {
    crate::interrupt::enable(INTERRUPT);
}

/// Disables the controller's interrupt in the GIC (e.g. to go back to
/// polling).
pub fn disable_interrupt() {
    crate::interrupt::disable(INTERRUPT);
}

/// Enabled core interrupt sources that are pending: GINTSTS & GINTMSK.
/// Nonzero right after the handler ran means it left a source uncleared;
/// bit 4 (RXFLVL) means OUT data was not read.
pub fn pending_sources() -> u32 {
    let r = regs();
    r.read(reg::GINTSTS) & r.read(reg::GINTMSK)
}

/// Busy-waits until `done` returns true, for a bounded number of polls, so
/// a core that is unpowered or unclocked cannot hang the caller. Returns
/// whether the condition was met.
fn spin_until(mut done: impl FnMut() -> bool) -> bool {
    for _ in 0..1_000_000 {
        if done() {
            return true;
        }
    }
    false
}

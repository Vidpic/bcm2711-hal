//! USB 2.0 host mode on the Synopsys DWC2 OTG controller (`usb-host`
//! feature): one device attached directly to the root port, control, bulk
//! and interrupt transfers, enumeration; interrupt-driven or polled.
//!
//! **Status: untested on hardware.** The register sequences follow the EDK2
//! Raspberry Pi `DwUsbHostDxe` driver (BSD-2-Clause-Patent, a working DWC2
//! host driver for the Pi), cross-checked with Linux' `dwc2` register
//! definitions and Circle's interrupt-driven `dwhci` (facts only). The PHY
//! setup is the one the device-mode driver (`usb` feature) uses.
//!
//! # Hardware set-up
//!
//! The DWC2 port is the CM4's micro-USB / `rpiboot` port and the Pi 4B's
//! USB-C power port (the Pi 4B's USB-A ports belong to the VL805 on PCIe,
//! see `pcie`). For host mode:
//!
//! - Keep `otg_mode=0` (the default) in config.txt: on the CM4,
//!   `otg_mode=1` hands the port to an xHCI controller instead of the DWC2.
//! - The driver forces host mode (GUSBCFG.FHMOD), so the ID pin need not
//!   be grounded; on the CM4 grounding `USB_OTG_ID` (pin 101) selects host
//!   mode in hardware as well (CM4 datasheet).
//! - VBUS for the device must come from the board: the DWC2 cannot drive
//!   it here, the port power bit only signals the request. On the CM4 IO
//!   board the micro-USB port is device-only; use a carrier that supplies
//!   5 V to the port (or an OTG adapter with external power).
//!
//! # Design
//!
//! - One device directly on the root port, no hubs: devices behind a hub
//!   need split transactions (HCSPLT) for low/full speed and hub-class
//!   handling, neither of which is implemented. No isochronous transfers.
//! - Buffer DMA (GAHBCFG.DMAEN). Every host channel (GHWCFG2, usually 8)
//!   has its own 4 KiB bounce buffer with cache maintenance, so several
//!   transfers run at once, e.g. a keyboard's interrupt endpoint next to
//!   bulk transfers to a flash drive. One transfer per endpoint at a time
//!   (the data toggle is tracked per endpoint in [`Device`]).
//! - Each channel interrupts only on CHHLTD (HCINTMSK), the single
//!   completion signal in buffer-DMA mode (Linux, EDK2, Circle). In DMA
//!   mode the core retries NAKed control/bulk transactions by itself; an
//!   interrupt IN endpoint that NAKs halts the channel, which is restarted
//!   `bInterval` (micro)frames later from the SOF interrupt. SOF is only
//!   unmasked while such a channel waits. Control transfers run their
//!   SETUP, DATA and STATUS stages from the handler. Transaction errors
//!   are retried three times; a halt without a reason bit is restarted
//!   (as Circle does).
//! - All work happens in [`on_interrupt`], which never blocks. It is the
//!   GIC handler after [`UsbHost::register_interrupt`]; without that,
//!   [`UsbHost::poll`] (called by the blocking functions) runs it, so the
//!   polled mode keeps working. Port resets (50 ms) and the 100 ms connect
//!   debounce stay in thread context: [`UsbHost::wait_for_device`],
//!   [`UsbHost::reset_port`].
//! - Channel state is shared between thread and handler through a
//!   `critical_section::Mutex`; critical sections mask IRQs on the calling
//!   core (and, with the crate's implementation, take a spinlock), so the
//!   handler cannot interrupt a thread holding the state. Route the USB
//!   interrupt to the core that drives the host (`interrupt::set_targets`)
//!   so other cores only contend for the lock briefly.
//!
//! # Non-blocking use
//!
//! ```ignore
//! interrupt::init();
//! let mut host = UsbHost::new(p.USB)?;
//! host.register_interrupt();
//! interrupt::enable_irqs();
//! // ... on PortEvent::Connected: debounce, reset_port, enumerate ...
//! let h = host.submit_interrupt_in(&dev, &ep, 8)?;
//! loop {
//!     if let Some(Ok(n)) = host.finish(h, &mut dev, &mut report) { /* ... */ }
//!     bcm2711_hal::arch::wfi();
//! }
//! ```
//!
//! The blocking functions ([`UsbHost::control_in`], [`UsbHost::bulk_in`],
//! ...) submit and then [`UsbHost::wait`]. With interrupts on, `wait` only
//! watches the completion flag (busy, not `wfi`: without a timer
//! interrupt a `wfi` could sleep past the timeout); to sleep, use the
//! non-blocking API with your own `wfi` loop as above.

mod channel;
mod descriptor;
mod device;
mod host;
mod hw;
mod irq;
pub mod msd;
#[cfg(test)]
mod tests;
mod types;

pub use descriptor::{
    Descriptor, DeviceDescriptor, EndpointDescriptor, InterfaceDescriptor, MAX_CONFIG_LEN,
    parse_configuration,
};
pub use device::Device;
pub use host::UsbHost;
pub use irq::on_interrupt;
pub use types::{EndpointType, Error, Pid, PortEvent, SetupPacket, Speed, TransferHandle};

use crate::arch_timer::Duration;
use crate::pac::{self, Mmio, Peripheral};

/// Standard descriptor types.
#[allow(missing_docs)]
pub mod descriptor_type {
    pub const DEVICE: u8 = 1;
    pub const CONFIGURATION: u8 = 2;
    pub const STRING: u8 = 3;
    pub const INTERFACE: u8 = 4;
    pub const ENDPOINT: u8 = 5;
    pub const HID: u8 = 0x21;
}

fn regs() -> Mmio {
    pac::USB::regs()
}

/// Longest control data stage (one bounce buffer minus the SETUP area).
pub const CONTROL_MAX: usize = SETUP_OFF;
/// Bounce buffer per channel; the longest single bulk/interrupt transfer.
pub const BUF_LEN: usize = 4096;
const SETUP_OFF: usize = BUF_LEN - 64;
const CONTROL_TIMEOUT: Duration = Duration::millis(1500);
const MAX_PACKETS: u32 = 511;
/// Most host channels a DWC2 can have (GHWCFG2.NUMHSTCHNL is 4 bits).
const MAX_CHANNELS: usize = 16;

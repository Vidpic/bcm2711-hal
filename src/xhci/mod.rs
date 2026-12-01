//! USB 3 host on an xHCI controller behind PCIe (`xhci` feature): the
//! VL805 of the Pi 4B, or an xHCI card in a CM4 carrier's PCIe slot.
//!
//! **Status: untested on hardware.** Register layout, TRB and context
//! formats follow the xHCI specification 1.2; the bring-up order and the
//! quirk-free paths follow Linux' `xhci.c` / `xhci-ring.c` / `xhci-hub.c`
//! and U-Boot's `drivers/usb/host/xhci*.c` (facts only).
//!
//! ```ignore
//! let mut pcie = Pcie::new(p.PCIE, pcie::Config::default())?;
//! let mut devs = [None; 8];
//! let n = pcie.enumerate(&mut devs)?;
//! let ctl = devs[..n].iter().flatten().find(|d| d.class == pcie::PCI_CLASS_SERIAL_USB_XHCI).unwrap();
//! let mut xhci = Xhci::from_pcie(&pcie, ctl)?;        // loads VL805 firmware if needed
//! let mut usb = [const { None }; 8];
//! let found = xhci.attach_all(&mut usb)?;             // root ports and hubs
//! for d in usb[..found].iter().flatten() { /* d.device_descriptor() ... */ }
//! ```
//!
//! # Design
//!
//! - All controller memory (device context array, contexts, command,
//!   event and transfer rings, scratchpad pages, a 64 KiB bounce buffer)
//!   is one static in the non-cacheable `.dma` section (`link.x` with the
//!   `rt` feature), so no cache maintenance is needed for anything the
//!   controller reads or writes. There is one such block: one [`Xhci`] at
//!   a time. Its PCI addresses are the physical ones (`pcie::dma_address`,
//!   the `.dma` section lies in the first GiB).
//! - Blocking, one transfer at a time. Data goes through the bounce
//!   buffer, so caller buffers can be anywhere (stack, cacheable RAM);
//!   bulk transfers longer than 64 KiB are split into 64 KiB pieces (a
//!   short packet ends the transfer early, as usual for bulk).
//! - Polled: [`Xhci::poll`] drains the event ring, the blocking calls run
//!   it while they wait. [`Xhci::enable_interrupts`] turns on interrupter 0
//!   for programs that want to sleep until an event (PCIe INTx, or MSI/
//!   MSI-X through [`crate::pcie::msi`]); acknowledge with
//!   [`Xhci::ack_interrupt`] and then call `poll`.
//! - Root-port devices and hubs (USB 2 and USB 3, five levels): the xHCI
//!   does split transactions itself, so devices behind a hub only need
//!   their route string and TT fields. The Pi 4B's USB 2 devices sit
//!   behind the VL805's integrated VIA hub, so [`Xhci::attach_all`]
//!   configures hubs it finds.
//! - Control, bulk and interrupt endpoints of alternate setting 0 of the
//!   first configuration; no isochronous transfers, no streams (so no
//!   UAS; USB 3 drives fall back to bulk-only, see [`msd`]).
//! - A timed-out transfer is removed with Stop Endpoint + Set TR Dequeue
//!   Pointer; a halted endpoint (STALL, babble, transaction errors) is
//!   recovered with Reset Endpoint + Set TR Dequeue Pointer, after which
//!   bulk/interrupt endpoints need [`Xhci::clear_halt`] on the device side.
//! - TDs never span the ring's link TRB (the rest of the segment is filled
//!   with no-ops first): sidesteps the "dequeue on a link TRB" problems
//!   some controllers, the VL805 among them, have.

mod context;
mod controller;
mod device;
mod enumerate;
mod error;
mod hub;
mod mem;
mod regs;
mod ring;
#[cfg(test)]
mod tests;
mod transfer;
mod trb;

/// USB mass storage (bulk-only transport) over xHCI: SCSI INQUIRY-free
/// minimum for block access. Untested on hardware.
pub mod msd;

pub use context::{
    Speed, Topology, endpoint_context, endpoint_type, interrupt_interval, slot_context,
};
pub use controller::Xhci;
pub use device::{Device, PortStatus};
pub use error::Error;
pub use trb::{Trb, cc, dci, trb_type};

// ---------------------------------------------------------------------------
// Limits

/// Device slots this driver uses (the controller may have more).
pub const MAX_SLOTS: usize = 16;
/// TRBs per transfer / command ring segment (1 KiB, never crosses 64 KiB).
pub const RING_TRBS: usize = 64;
/// Transfer rings shared by all devices (one per endpoint in use).
pub const NUM_RINGS: usize = 64;
/// TRBs in the event ring segment.
pub const EVENT_TRBS: usize = 256;
/// Scratchpad pages provided (an error if the controller wants more).
pub const MAX_SCRATCHPADS: usize = 32;
/// Size of the bounce buffer, and so the largest single TD.
pub const BOUNCE_LEN: usize = 64 * 1024;
/// Hub nesting depth of the USB specification (route string: 5 nibbles).
pub const MAX_HUB_DEPTH: u8 = 5;

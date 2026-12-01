//! Driver errors.

use super::trb::cc;
#[cfg(doc)]
use super::{MAX_SCRATCHPADS, MAX_SLOTS, NUM_RINGS, Xhci};

// ---------------------------------------------------------------------------
// Public types

/// Errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The PCI function is not an xHCI controller or BAR 0 is unassigned.
    NotXhci,
    /// Loading the firmware of the on-board VL805 failed
    /// ([`Pcie::vl805_init`](crate::pcie::Pcie::vl805_init)).
    Vl805(crate::pcie::Error),
    /// The controller memory block is already used by another [`Xhci`].
    InUse,
    /// The controller did not become ready, halt or reset in time.
    ControllerTimeout,
    /// Host system error or host controller error (USBSTS.HSE / HCE).
    HostError,
    /// The controller does not support 4 KiB pages.
    PageSize,
    /// The controller wants more scratchpad pages than [`MAX_SCRATCHPADS`].
    TooManyScratchpads(u16),
    /// The `.dma` memory is not reachable by PCIe DMA.
    DmaAddress,
    /// A command did not complete in time.
    CommandTimeout,
    /// A command completed with this completion code.
    Command(u8),
    /// No free device slot (controller or [`MAX_SLOTS`]).
    NoSlots,
    /// No free transfer ring ([`NUM_RINGS`]).
    NoRings,
    /// Port number out of range.
    InvalidPort,
    /// Nothing connected.
    NoDevice,
    /// The port did not enable after reset.
    PortNotEnabled,
    /// The transfer did not complete in time (interrupt IN: no data).
    Timeout,
    /// The endpoint stalled (halted; recovered on the host side).
    Stall,
    /// Babble (device sent too much).
    Babble,
    /// USB transaction error (CRC, timeout, ...) after retries.
    Transaction,
    /// A transfer completed with another completion code.
    Completion(u8),
    /// The endpoint is not configured on the device.
    NoEndpoint,
    /// A descriptor was malformed or shorter than required.
    BadDescriptor,
    /// Request longer than the bounce buffer, or buffer too small.
    BufferTooSmall,
    /// Unsupported (isochronous endpoints, hubs too deep, ...).
    Unsupported,
}

pub(super) fn transfer_error(code: u8) -> Error {
    match code {
        cc::STALL => Error::Stall,
        cc::BABBLE => Error::Babble,
        cc::TRANSACTION => Error::Transaction,
        c => Error::Completion(c),
    }
}

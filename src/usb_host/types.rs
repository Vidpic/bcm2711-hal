//! Public value types: PIDs, speeds, endpoint types, errors, SETUP
//! packets, transfer handles and port events.

#[cfg(doc)]
use super::UsbHost;
use crate::mailbox;

/// Data PIDs (HCTSIZ.PID).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pid {
    /// DATA0.
    Data0 = 0,
    /// DATA2 (high-bandwidth isochronous only).
    Data2 = 1,
    /// DATA1.
    Data1 = 2,
    /// SETUP (or MDATA).
    Setup = 3,
}

impl Pid {
    pub(super) fn from_bits(b: u32) -> Self {
        match b & 3 {
            0 => Pid::Data0,
            1 => Pid::Data2,
            2 => Pid::Data1,
            _ => Pid::Setup,
        }
    }
}

/// Speed of the attached device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Speed {
    /// 480 Mbit/s.
    High,
    /// 12 Mbit/s.
    Full,
    /// 1.5 Mbit/s.
    Low,
}

/// Endpoint transfer type (HCCHAR.EPTYPE).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EndpointType {
    /// Control.
    Control = 0,
    /// Isochronous (not supported by the transfer functions).
    Isochronous = 1,
    /// Bulk.
    Bulk = 2,
    /// Interrupt.
    Interrupt = 3,
}

/// Errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The mailbox call to power the controller failed.
    Mailbox(mailbox::Error),
    /// The USB power domain stayed off.
    PowerDomainOff,
    /// The core did not finish a reset or FIFO flush.
    CoreTimeout,
    /// The core did not switch to host mode.
    NotHostMode,
    /// No device connected within the timeout.
    NoDevice,
    /// The port did not enable after reset (device gone or over-current).
    PortNotEnabled,
    /// Over-current on the port.
    OverCurrent,
    /// The transfer did not complete in time (e.g. the device kept NAKing).
    Timeout,
    /// The endpoint answered NAK (interrupt IN: no new data).
    Nak,
    /// The endpoint is halted (STALL).
    Stall,
    /// Babble: the device sent more than expected.
    Babble,
    /// Transaction error (CRC, bit stuffing, timeout on the bus).
    Transaction,
    /// Data toggle mismatch.
    DataToggle,
    /// AHB (DMA) error.
    Ahb,
    /// The channel did not halt after being disabled.
    ChannelStuck,
    /// A descriptor was malformed or shorter than required.
    BadDescriptor,
    /// The caller's buffer is too small or the request too long.
    BufferTooSmall,
    /// Unsupported request (e.g. isochronous transfers).
    Unsupported,
    /// All host channels are busy.
    NoChannel,
    /// The transfer handle is stale (already finished or cancelled).
    Cancelled,
}

/// A USB SETUP packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SetupPacket {
    /// bmRequestType.
    pub request_type: u8,
    /// bRequest.
    pub request: u8,
    /// wValue.
    pub value: u16,
    /// wIndex.
    pub index: u16,
    /// wLength.
    pub length: u16,
}

impl SetupPacket {
    /// Standard GET_DESCRIPTOR from the device.
    pub const fn get_descriptor(kind: u8, index: u8, length: u16) -> Self {
        Self {
            request_type: 0x80,
            request: 6,
            value: (kind as u16) << 8 | index as u16,
            index: 0,
            length,
        }
    }

    /// The 8 bytes on the wire (little endian).
    pub fn to_bytes(self) -> [u8; 8] {
        let v = self.value.to_le_bytes();
        let i = self.index.to_le_bytes();
        let l = self.length.to_le_bytes();
        [
            self.request_type,
            self.request,
            v[0],
            v[1],
            i[0],
            i[1],
            l[0],
            l[1],
        ]
    }

    /// Whether the data stage is device-to-host.
    pub const fn is_in(self) -> bool {
        self.request_type & 0x80 != 0
    }
}

/// A submitted transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TransferHandle {
    pub(super) channel: u8,
    pub(super) generation: u16,
}

impl TransferHandle {
    /// The host channel carrying the transfer.
    pub fn channel(&self) -> u8 {
        self.channel
    }
}

/// Root port events recorded by the interrupt handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PortEvent {
    /// A device was attached. Debounce (100 ms), then
    /// [`UsbHost::reset_port`] from thread context.
    Connected,
    /// The device was detached; running transfers fail with `NoDevice`.
    Disconnected,
    /// The port was enabled at this speed (after a reset).
    Enabled(Speed),
    /// Over-current detected; the port was disabled by the core.
    OverCurrent,
}

//! Addresses, configuration, errors, link status and enumerated devices.

#[cfg(doc)]
use super::{Pcie, msi};
use crate::arch_timer::Duration;
use crate::mailbox;

/// A PCI bus/device/function address.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Bdf {
    /// Bus number (0 = the root port itself).
    pub bus: u8,
    /// Device number (0-31).
    pub dev: u8,
    /// Function number (0-7).
    pub func: u8,
}

impl Bdf {
    /// `bus:dev.func`.
    pub const fn new(bus: u8, dev: u8, func: u8) -> Self {
        Self { bus, dev, func }
    }

    /// The root port (00:00.0).
    pub const ROOT: Self = Self::new(0, 0, 0);

    /// ECAM-style encoding: `bus << 20 | dev << 15 | func << 12`, as used
    /// by `PCIE_EXT_CFG_INDEX` and the firmware's xHCI reset call.
    pub const fn encode(self) -> u32 {
        (self.bus as u32) << 20 | ((self.dev & 0x1F) as u32) << 15 | ((self.func & 7) as u32) << 12
    }
}

impl core::fmt::Display for Bdf {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus, self.dev, self.func)
    }
}

/// Controller configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Limit the link to this generation (1 = 2.5 GT/s, 2 = 5 GT/s);
    /// `None` keeps the controller's default (Gen 2). Like the
    /// `max-link-speed` device-tree property.
    pub max_gen: Option<u8>,
    /// Spread-spectrum clocking (`brcm,enable-ssc`, set for the BCM2711).
    pub ssc: bool,
    /// How long to wait for the link after releasing PERST# (on top of the
    /// 100 ms the CEM specification demands). U-Boot uses 100 ms; EDK2
    /// and FreeBSD poll up to about 100 ms as well.
    pub link_timeout: Duration,
    /// Set HARD_DEBUG.CLKREQ_DEBUG_ENABLE after link-up (see the module
    /// docs). Off by default, as in U-Boot.
    pub clkreq_gating: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            max_gen: None,
            ssc: true,
            link_timeout: Duration::millis(100),
            clkreq_gating: false,
        }
    }
}

/// Errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// No link within the timeout (nothing connected, no reference clock).
    LinkDown,
    /// The controller strapped as an endpoint, not a root complex.
    EndpointMode,
    /// The BARs do not fit in the 64 MiB outbound window.
    WindowExhausted,
    /// More devices than the output slice holds.
    TooManyDevices,
    /// Config access to a non-existent bus/device (no link, or dev > 0 on
    /// buses 0 and 1).
    InvalidAddress,
    /// The firmware call failed.
    Mailbox(mailbox::Error),
    /// Not a VL805.
    NotVl805,
    /// A VL805 that is not the Pi 4B's on-board one at 01:00.0 (e.g. an
    /// add-in card behind a CM4 carrier's switch): the firmware must not be
    /// asked to load the Pi 4 firmware into it (FreeBSD, NetBSD check the
    /// same address).
    NotOnboardVl805,
    /// The VL805 reports no firmware after the firmware call (config
    /// register 0x50 reads 0 or all ones).
    Vl805NoFirmware,
    /// The function has no MSI (or MSI-X) capability.
    NoMsi,
    /// The function's MSI capability has only 32-bit addresses; the
    /// BCM2711's MSI target lies above 4 GiB (see [`msi`]).
    Msi32BitOnly,
    /// MSI vector the controller does not have (32, or 8 before rev 3.3,
    /// see [`Pcie::msi_vectors`]), an MSI-X entry beyond the table, or an
    /// MSI-X table in an unassigned BAR.
    InvalidVector,
    /// [`Pcie::enable_msi`] has not been called.
    MsiNotEnabled,
}

/// Link generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LinkSpeed {
    /// 2.5 GT/s.
    Gen1,
    /// 5 GT/s.
    Gen2,
    /// 8 GT/s (not supported by the BCM2711, listed for completeness).
    Gen3,
    /// Unknown code.
    Unknown(u8),
}

impl LinkSpeed {
    /// GT/s as text.
    pub const fn as_str(self) -> &'static str {
        match self {
            LinkSpeed::Gen1 => "2.5 GT/s",
            LinkSpeed::Gen2 => "5.0 GT/s",
            LinkSpeed::Gen3 => "8.0 GT/s",
            LinkSpeed::Unknown(_) => "?",
        }
    }
}

/// Negotiated link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LinkStatus {
    /// Speed.
    pub speed: LinkSpeed,
    /// Lane count (1).
    pub width: u8,
    /// Spread-spectrum clocking active.
    pub ssc: bool,
}

/// A memory or I/O BAR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Bar {
    /// BAR index (0-5; a 64-bit BAR occupies two).
    pub index: u8,
    /// Size in bytes.
    pub size: u64,
    /// PCI address assigned (0 for unassigned I/O BARs).
    pub pci_address: u64,
    /// CPU address the BAR is reached at (0 if unassigned).
    pub cpu_address: u64,
    /// 64-bit memory BAR.
    pub is_64bit: bool,
    /// Prefetchable memory.
    pub prefetchable: bool,
    /// I/O space BAR (not assigned: no I/O window).
    pub io: bool,
}

/// An enumerated function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Device {
    /// Address.
    pub bdf: Bdf,
    /// Vendor ID.
    pub vendor: u16,
    /// Device ID.
    pub device: u16,
    /// Class code (base << 16 | sub << 8 | prog-if).
    pub class: u32,
    /// Revision ID.
    pub revision: u8,
    /// Header type (bit 7 = multi-function stripped): 0 normal, 1 bridge.
    pub header_type: u8,
    /// BARs (`None` for unimplemented ones).
    pub bars: [Option<Bar>; 6],
}

impl Device {
    /// Whether this is the VL805 USB 3 controller of the Pi 4B.
    pub fn is_vl805(&self) -> bool {
        self.vendor == 0x1106 && self.device == 0x3483
    }

    /// Whether this is a PCI-to-PCI bridge (e.g. a switch port).
    pub fn is_bridge(&self) -> bool {
        self.header_type == 1
    }
}

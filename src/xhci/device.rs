//! Root port status and attached USB devices.

#[cfg(doc)]
use super::Xhci;
use super::context::{Speed, Topology};
use super::regs::{PORT_CCS, PORT_OCA, PORT_PED, PORT_PP, PORT_PR};
use crate::usb_host::{Descriptor, DeviceDescriptor, MAX_CONFIG_LEN, parse_configuration};

/// State of a root port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PortStatus {
    /// Raw PORTSC.
    pub raw: u32,
}

impl PortStatus {
    /// A device is connected.
    pub fn connected(self) -> bool {
        self.raw & PORT_CCS != 0
    }
    /// The port is enabled (reset done, or USB 3 link trained).
    pub fn enabled(self) -> bool {
        self.raw & PORT_PED != 0
    }
    /// Port power is on.
    pub fn powered(self) -> bool {
        self.raw & PORT_PP != 0
    }
    /// Over-current active.
    pub fn over_current(self) -> bool {
        self.raw & PORT_OCA != 0
    }
    /// Reset in progress.
    pub fn resetting(self) -> bool {
        self.raw & PORT_PR != 0
    }
    /// Link state (PLS: 0 = U0, 5 = RxDetect, 7 = Polling, ...).
    pub fn link_state(self) -> u8 {
        ((self.raw >> 5) & 0xF) as u8
    }
    /// Speed of the attached device.
    pub fn speed(self) -> Option<Speed> {
        Speed::from_id((self.raw >> 10) & 0xF)
    }
}

/// An addressed and configured USB device.
#[derive(Clone, Debug)]
pub struct Device {
    pub(super) slot: u8,
    pub(super) speed: Speed,
    pub(super) topology: Topology,
    pub(super) descriptor: DeviceDescriptor,
    pub(super) config: [u8; MAX_CONFIG_LEN],
    pub(super) config_len: usize,
    pub(super) configuration_value: u8,
    pub(super) hub_ports: u8,
}

impl Device {
    /// xHCI slot id. The USB address the controller assigned may differ.
    pub fn slot(&self) -> u8 {
        self.slot
    }
    /// Bus speed.
    pub fn speed(&self) -> Speed {
        self.speed
    }
    /// Root port, route string and TT.
    pub fn topology(&self) -> Topology {
        self.topology
    }
    /// The device descriptor.
    pub fn device_descriptor(&self) -> &DeviceDescriptor {
        &self.descriptor
    }
    /// The raw configuration descriptor set of the active configuration.
    pub fn configuration_bytes(&self) -> &[u8] {
        &self.config[..self.config_len]
    }
    /// The descriptors of the active configuration.
    pub fn descriptors(&self) -> impl Iterator<Item = Descriptor<'_>> {
        parse_configuration(self.configuration_bytes())
    }
    /// bConfigurationValue set during attach.
    pub fn configuration_value(&self) -> u8 {
        self.configuration_value
    }
    /// Whether this is a hub (device class 9).
    pub fn is_hub(&self) -> bool {
        self.descriptor.class == 9
    }
    /// Downstream ports after [`Xhci::configure_hub`] (0 before).
    pub fn hub_ports(&self) -> u8 {
        self.hub_ports
    }
}

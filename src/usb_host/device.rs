//! An enumerated device and its per-endpoint data toggles.

#[cfg(doc)]
use super::UsbHost;
use super::channel::toggle_index;
use super::{Descriptor, DeviceDescriptor, MAX_CONFIG_LEN, Pid, Speed, parse_configuration};

/// An enumerated device.
#[derive(Clone, Debug)]
pub struct Device {
    pub(super) address: u8,
    pub(super) speed: Speed,
    pub(super) max_packet0: u16,
    pub(super) descriptor: DeviceDescriptor,
    pub(super) config: [u8; MAX_CONFIG_LEN],
    pub(super) config_len: usize,
    pub(super) configuration_value: u8,
    /// Next data PID per endpoint: [OUT 0-15, IN 0-15].
    pub(super) toggles: [Pid; 32],
}

impl Device {
    /// Device address (1).
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Bus speed.
    pub fn speed(&self) -> Speed {
        self.speed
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

    /// bConfigurationValue set by [`UsbHost::enumerate`].
    pub fn configuration_value(&self) -> u8 {
        self.configuration_value
    }

    fn toggle(&mut self, ep: u8, is_in: bool) -> &mut Pid {
        &mut self.toggles[toggle_index(ep, is_in)]
    }

    /// Resets the data toggle of an endpoint to DATA0 (after
    /// SET_CONFIGURATION, SET_INTERFACE or CLEAR_FEATURE(ENDPOINT_HALT)).
    pub fn reset_toggle(&mut self, endpoint_address: u8) {
        *self.toggle(endpoint_address & 0xF, endpoint_address & 0x80 != 0) = Pid::Data0;
    }
}

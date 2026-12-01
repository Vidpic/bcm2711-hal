//! Standard descriptors and the configuration descriptor parser.

#[cfg(doc)]
use super::Device;
use super::{EndpointType, Error, descriptor_type};

/// The 18-byte device descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceDescriptor {
    /// bcdUSB.
    pub usb_version: u16,
    /// bDeviceClass.
    pub class: u8,
    /// bDeviceSubClass.
    pub subclass: u8,
    /// bDeviceProtocol.
    pub protocol: u8,
    /// bMaxPacketSize0.
    pub max_packet_size0: u8,
    /// idVendor.
    pub vendor_id: u16,
    /// idProduct.
    pub product_id: u16,
    /// bcdDevice.
    pub device_version: u16,
    /// iManufacturer.
    pub manufacturer_index: u8,
    /// iProduct.
    pub product_index: u8,
    /// iSerialNumber.
    pub serial_index: u8,
    /// bNumConfigurations.
    pub num_configurations: u8,
}

impl DeviceDescriptor {
    /// Parses the raw descriptor.
    pub fn parse(b: &[u8]) -> Result<Self, Error> {
        if b.len() < 18 || b[0] < 18 || b[1] != descriptor_type::DEVICE {
            return Err(Error::BadDescriptor);
        }
        let w = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
        Ok(Self {
            usb_version: w(2),
            class: b[4],
            subclass: b[5],
            protocol: b[6],
            max_packet_size0: b[7],
            vendor_id: w(8),
            product_id: w(10),
            device_version: w(12),
            manufacturer_index: b[14],
            product_index: b[15],
            serial_index: b[16],
            num_configurations: b[17],
        })
    }
}

/// An interface descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct InterfaceDescriptor {
    /// bInterfaceNumber.
    pub number: u8,
    /// bAlternateSetting.
    pub alternate: u8,
    /// bNumEndpoints.
    pub num_endpoints: u8,
    /// bInterfaceClass.
    pub class: u8,
    /// bInterfaceSubClass.
    pub subclass: u8,
    /// bInterfaceProtocol.
    pub protocol: u8,
}

/// An endpoint descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EndpointDescriptor {
    /// bEndpointAddress (bit 7 = IN).
    pub address: u8,
    /// Transfer type from bmAttributes.
    pub kind: EndpointType,
    /// wMaxPacketSize (bits 10:0).
    pub max_packet_size: u16,
    /// bInterval.
    pub interval: u8,
}

impl EndpointDescriptor {
    /// Endpoint number (0-15).
    pub fn number(&self) -> u8 {
        self.address & 0x0F
    }

    /// Whether this is an IN endpoint.
    pub fn is_in(&self) -> bool {
        self.address & 0x80 != 0
    }
}

/// One descriptor inside a configuration descriptor set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Descriptor<'a> {
    /// Interface.
    Interface(InterfaceDescriptor),
    /// Endpoint.
    Endpoint(EndpointDescriptor),
    /// Anything else: (type, raw bytes incl. the header).
    Other(u8, &'a [u8]),
}

/// Walks the descriptors of a configuration descriptor set.
pub fn parse_configuration(bytes: &[u8]) -> impl Iterator<Item = Descriptor<'_>> {
    let mut rest = bytes;
    core::iter::from_fn(move || {
        loop {
            if rest.len() < 2 {
                return None;
            }
            let len = rest[0] as usize;
            if len < 2 || len > rest.len() {
                return None;
            }
            let (d, tail) = rest.split_at(len);
            rest = tail;
            return Some(match d[1] {
                descriptor_type::INTERFACE if len >= 9 => {
                    Descriptor::Interface(InterfaceDescriptor {
                        number: d[2],
                        alternate: d[3],
                        num_endpoints: d[4],
                        class: d[5],
                        subclass: d[6],
                        protocol: d[7],
                    })
                }
                descriptor_type::ENDPOINT if len >= 7 => Descriptor::Endpoint(EndpointDescriptor {
                    address: d[2],
                    kind: match d[3] & 3 {
                        0 => EndpointType::Control,
                        1 => EndpointType::Isochronous,
                        2 => EndpointType::Bulk,
                        _ => EndpointType::Interrupt,
                    },
                    max_packet_size: u16::from_le_bytes([d[4], d[5]]) & 0x7FF,
                    interval: d[6],
                }),
                descriptor_type::CONFIGURATION => continue,
                t => Descriptor::Other(t, d),
            });
        }
    })
}

/// Longest configuration descriptor set kept by [`Device`].
pub const MAX_CONFIG_LEN: usize = 512;

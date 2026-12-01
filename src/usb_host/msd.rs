//! USB mass storage (bulk-only transport) helpers: just enough to issue
//! SCSI commands such as READ CAPACITY(10). Untested on hardware.

use super::*;

/// A bulk-only mass storage interface found on a device.
#[derive(Clone, Copy, Debug)]
pub struct MassStorage {
    /// Interface number.
    pub interface: u8,
    /// Bulk IN endpoint.
    pub bulk_in: EndpointDescriptor,
    /// Bulk OUT endpoint.
    pub bulk_out: EndpointDescriptor,
    tag: u32,
}

impl MassStorage {
    /// Finds the first interface with class 8, subclass 6 (SCSI),
    /// protocol 0x50 (bulk-only) and its bulk endpoints.
    pub fn find(dev: &Device) -> Option<Self> {
        let mut iface = None;
        let (mut bin, mut bout) = (None, None);
        for d in dev.descriptors() {
            match d {
                Descriptor::Interface(i) => {
                    if iface.is_some() && bin.is_some() && bout.is_some() {
                        break;
                    }
                    iface =
                        (i.class == 8 && i.subclass == 6 && i.protocol == 0x50).then_some(i.number);
                }
                Descriptor::Endpoint(e) if iface.is_some() && e.kind == EndpointType::Bulk => {
                    if e.is_in() {
                        bin = Some(e);
                    } else {
                        bout = Some(e);
                    }
                }
                _ => {}
            }
        }
        Some(Self {
            interface: iface?,
            bulk_in: bin?,
            bulk_out: bout?,
            tag: 1,
        })
    }

    /// Sends a SCSI command `cdb` with an IN data stage into `data` and
    /// returns the CSW status (0 = passed).
    pub fn command_in(
        &mut self,
        host: &mut UsbHost,
        dev: &mut Device,
        lun: u8,
        cdb: &[u8],
        data: &mut [u8],
    ) -> Result<u8, Error> {
        if cdb.is_empty() || cdb.len() > 16 {
            return Err(Error::BufferTooSmall);
        }
        let mut cbw = [0u8; 31];
        cbw[..4].copy_from_slice(b"USBC");
        cbw[4..8].copy_from_slice(&self.tag.to_le_bytes());
        cbw[8..12].copy_from_slice(&(data.len() as u32).to_le_bytes());
        cbw[12] = 0x80;
        cbw[13] = lun;
        cbw[14] = cdb.len() as u8;
        cbw[15..15 + cdb.len()].copy_from_slice(cdb);
        let t = Duration::millis(2000);
        let (bin, bout) = (self.bulk_in, self.bulk_out);
        host.bulk_out(dev, &bout, &cbw, t)?;
        if !data.is_empty() {
            host.bulk_in(dev, &bin, data, t)?;
        }
        let mut csw = [0u8; 13];
        let n = host.bulk_in(dev, &bin, &mut csw, t)?;
        if n != 13 || &csw[..4] != b"USBS" || csw[4..8] != self.tag.to_le_bytes() {
            return Err(Error::BadDescriptor);
        }
        self.tag = self.tag.wrapping_add(1);
        Ok(csw[12])
    }

    /// SCSI READ CAPACITY(10): (last LBA, block size).
    pub fn read_capacity(
        &mut self,
        host: &mut UsbHost,
        dev: &mut Device,
    ) -> Result<(u32, u32), Error> {
        let mut d = [0u8; 8];
        match self.command_in(host, dev, 0, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], &mut d)? {
            0 => Ok((
                u32::from_be_bytes([d[0], d[1], d[2], d[3]]),
                u32::from_be_bytes([d[4], d[5], d[6], d[7]]),
            )),
            _ => Err(Error::Stall),
        }
    }
}

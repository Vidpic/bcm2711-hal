use super::{Device, Error, Xhci};
use crate::arch_timer::Duration;
use crate::usb_host::{Descriptor, EndpointDescriptor, EndpointType};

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

const TIMEOUT: Duration = Duration::millis(5000);

impl MassStorage {
    /// Finds the first interface (alternate setting 0) with class 8,
    /// subclass 6 (SCSI), protocol 0x50 (bulk-only) and its bulk
    /// endpoints.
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
                        (i.alternate == 0 && i.class == 8 && i.subclass == 6 && i.protocol == 0x50)
                            .then_some(i.number);
                    bin = None;
                    bout = None;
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

    fn cbw(&mut self, lun: u8, cdb: &[u8], len: u32, data_in: bool) -> [u8; 31] {
        let mut cbw = [0u8; 31];
        cbw[..4].copy_from_slice(b"USBC");
        cbw[4..8].copy_from_slice(&self.tag.to_le_bytes());
        cbw[8..12].copy_from_slice(&len.to_le_bytes());
        cbw[12] = if data_in { 0x80 } else { 0 };
        cbw[13] = lun;
        cbw[14] = cdb.len() as u8;
        cbw[15..15 + cdb.len()].copy_from_slice(cdb);
        cbw
    }

    /// Reads the CSW; on a STALL clears the halt and tries once more
    /// (bulk-only transport error recovery).
    fn csw(&mut self, host: &mut Xhci, dev: &Device) -> Result<u8, Error> {
        let mut csw = [0u8; 13];
        let n = match host.bulk_in(dev, &self.bulk_in, &mut csw, TIMEOUT) {
            Err(Error::Stall) => {
                host.clear_halt(dev, self.bulk_in.address)?;
                host.bulk_in(dev, &self.bulk_in, &mut csw, TIMEOUT)?
            }
            r => r?,
        };
        if n != 13 || &csw[..4] != b"USBS" || csw[4..8] != self.tag.to_le_bytes() {
            return Err(Error::BadDescriptor);
        }
        self.tag = self.tag.wrapping_add(1);
        Ok(csw[12])
    }

    /// SCSI command `cdb` with an IN data stage into `data`; returns
    /// the CSW status (0 = passed).
    pub fn command_in(
        &mut self,
        host: &mut Xhci,
        dev: &Device,
        lun: u8,
        cdb: &[u8],
        data: &mut [u8],
    ) -> Result<u8, Error> {
        if cdb.is_empty() || cdb.len() > 16 {
            return Err(Error::BufferTooSmall);
        }
        let cbw = self.cbw(lun, cdb, data.len() as u32, true);
        host.bulk_out(dev, &self.bulk_out, &cbw, TIMEOUT)?;
        if !data.is_empty() {
            match host.bulk_in(dev, &self.bulk_in, data, TIMEOUT) {
                Err(Error::Stall) => host.clear_halt(dev, self.bulk_in.address)?,
                r => {
                    r?;
                }
            }
        }
        self.csw(host, dev)
    }

    /// SCSI command `cdb` with an OUT data stage from `data`.
    pub fn command_out(
        &mut self,
        host: &mut Xhci,
        dev: &Device,
        lun: u8,
        cdb: &[u8],
        data: &[u8],
    ) -> Result<u8, Error> {
        if cdb.is_empty() || cdb.len() > 16 {
            return Err(Error::BufferTooSmall);
        }
        let cbw = self.cbw(lun, cdb, data.len() as u32, false);
        host.bulk_out(dev, &self.bulk_out, &cbw, TIMEOUT)?;
        if !data.is_empty() {
            match host.bulk_out(dev, &self.bulk_out, data, TIMEOUT) {
                Err(Error::Stall) => host.clear_halt(dev, self.bulk_out.address)?,
                r => {
                    r?;
                }
            }
        }
        self.csw(host, dev)
    }

    /// SCSI TEST UNIT READY: whether the medium is ready.
    pub fn test_unit_ready(&mut self, host: &mut Xhci, dev: &Device) -> Result<bool, Error> {
        Ok(self.command_in(host, dev, 0, &[0; 6], &mut [])? == 0)
    }

    /// SCSI READ CAPACITY(10): (last LBA, block size).
    pub fn read_capacity(&mut self, host: &mut Xhci, dev: &Device) -> Result<(u32, u32), Error> {
        let mut d = [0u8; 8];
        match self.command_in(host, dev, 0, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], &mut d)? {
            0 => Ok((
                u32::from_be_bytes([d[0], d[1], d[2], d[3]]),
                u32::from_be_bytes([d[4], d[5], d[6], d[7]]),
            )),
            _ => Err(Error::Stall),
        }
    }

    /// SCSI READ(10) of `buf.len() / block_size` blocks from `lba`.
    pub fn read_blocks(
        &mut self,
        host: &mut Xhci,
        dev: &Device,
        lba: u32,
        block_size: u32,
        buf: &mut [u8],
    ) -> Result<(), Error> {
        let blocks = rw_blocks(buf.len(), block_size)?;
        let cdb = rw10(0x28, lba, blocks);
        match self.command_in(host, dev, 0, &cdb, buf)? {
            0 => Ok(()),
            _ => Err(Error::Stall),
        }
    }

    /// SCSI WRITE(10) of `data.len() / block_size` blocks at `lba`.
    pub fn write_blocks(
        &mut self,
        host: &mut Xhci,
        dev: &Device,
        lba: u32,
        block_size: u32,
        data: &[u8],
    ) -> Result<(), Error> {
        let blocks = rw_blocks(data.len(), block_size)?;
        let cdb = rw10(0x2A, lba, blocks);
        match self.command_out(host, dev, 0, &cdb, data)? {
            0 => Ok(()),
            _ => Err(Error::Stall),
        }
    }
}

fn rw_blocks(len: usize, block_size: u32) -> Result<u16, Error> {
    if block_size == 0 || !len.is_multiple_of(block_size as usize) {
        return Err(Error::BufferTooSmall);
    }
    u16::try_from(len / block_size as usize).map_err(|_| Error::BufferTooSmall)
}

/// READ(10) / WRITE(10) CDB.
pub fn rw10(opcode: u8, lba: u32, blocks: u16) -> [u8; 10] {
    let l = lba.to_be_bytes();
    let b = blocks.to_be_bytes();
    [opcode, 0, l[0], l[1], l[2], l[3], 0, b[0], b[1], 0]
}

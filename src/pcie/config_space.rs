//! Configuration space access and capability lookup.

use super::controller::{link_up, read16, write16};
use super::regs::*;
use super::{Bdf, Error, Pcie};

impl Pcie {
    /// Address of the configuration register `offset` of `bdf`, or `None`
    /// for addresses that would make the controller abort
    /// (`brcm_pcie_config_address`): buses 0 and 1 have only device 0, and
    /// downstream access needs the link.
    fn config_address(&self, bdf: Bdf, offset: u16) -> Option<usize> {
        if bdf.bus < 2 && bdf.dev > 0 {
            return None;
        }
        let offset = offset as usize & 0xFFF;
        if bdf.bus == 0 {
            return Some(self.regs.base() + offset);
        }
        if !link_up(self.regs) {
            return None;
        }
        self.regs.write(PCIE_EXT_CFG_INDEX, Bdf { ..bdf }.encode());
        Some(self.regs.base() + PCIE_EXT_CFG_DATA + offset)
    }

    /// Reads a 32-bit configuration register (`offset` 4-byte aligned).
    /// Absent devices read as all ones.
    pub fn read_config32(&self, bdf: Bdf, offset: u16) -> Result<u32, Error> {
        let a = self
            .config_address(bdf, offset & !3)
            .ok_or(Error::InvalidAddress)?;
        Ok(unsafe { core::ptr::read_volatile(a as *const u32) })
    }

    /// Reads a 16-bit configuration register (`offset` 2-byte aligned).
    pub fn read_config16(&self, bdf: Bdf, offset: u16) -> Result<u16, Error> {
        let a = self
            .config_address(bdf, offset & !1)
            .ok_or(Error::InvalidAddress)?;
        Ok(read16(a))
    }

    /// Reads an 8-bit configuration register.
    pub fn read_config8(&self, bdf: Bdf, offset: u16) -> Result<u8, Error> {
        let a = self
            .config_address(bdf, offset)
            .ok_or(Error::InvalidAddress)?;
        Ok(unsafe { core::ptr::read_volatile(a as *const u8) })
    }

    /// Writes a 32-bit configuration register.
    pub fn write_config32(&self, bdf: Bdf, offset: u16, value: u32) -> Result<(), Error> {
        let a = self
            .config_address(bdf, offset & !3)
            .ok_or(Error::InvalidAddress)?;
        unsafe { core::ptr::write_volatile(a as *mut u32, value) };
        Ok(())
    }

    /// Writes a 16-bit configuration register.
    pub fn write_config16(&self, bdf: Bdf, offset: u16, value: u16) -> Result<(), Error> {
        let a = self
            .config_address(bdf, offset & !1)
            .ok_or(Error::InvalidAddress)?;
        write16(a, value);
        Ok(())
    }

    /// Writes an 8-bit configuration register.
    pub fn write_config8(&self, bdf: Bdf, offset: u16, value: u8) -> Result<(), Error> {
        let a = self
            .config_address(bdf, offset)
            .ok_or(Error::InvalidAddress)?;
        unsafe { core::ptr::write_volatile(a as *mut u8, value) };
        Ok(())
    }

    /// Reads the identity of `bdf`, `None` if nothing answers.
    pub fn probe(&self, bdf: Bdf) -> Option<(u16, u16)> {
        let id = self.read_config32(bdf, PCI_VENDOR_ID).ok()?;
        let vendor = id as u16;
        if vendor == 0xFFFF || vendor == 0 {
            None
        } else {
            Some((vendor, (id >> 16) as u16))
        }
    }

    /// Offset of the first capability with id `id` in the config space of
    /// `bdf` (standard list only, not the extended one at 0x100).
    pub fn find_capability(&self, bdf: Bdf, id: u8) -> Result<Option<u16>, Error> {
        if self.read_config16(bdf, PCI_STATUS)? & PCI_STATUS_CAP_LIST == 0 {
            return Ok(None);
        }
        let mut ptr = self.read_config8(bdf, PCI_CAPABILITY_LIST)? as u16 & 0xFC;
        // At most 48 capabilities fit in 192 bytes: guards against loops.
        for _ in 0..48 {
            if ptr < 0x40 {
                return Ok(None);
            }
            let hdr = self.read_config16(bdf, ptr)?;
            if hdr as u8 == id {
                return Ok(Some(ptr));
            }
            ptr = (hdr >> 8) & 0xFC;
        }
        Ok(None)
    }
}

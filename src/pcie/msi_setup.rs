//! MSI receiver setup and MSI / MSI-X capability programming.

use super::regs::*;
use super::{Bdf, Device, Error, Pcie, msi};

impl Pcie {
    /// Turns on the controller's MSI receiver (Linux `brcm_msi_set_regs`):
    /// MSI writes to [`msi::TARGET_ADDRESS`] with data 0x6540 + vector are
    /// caught by the root complex and raise GIC SPI 180
    /// ([`Interrupt::PcieMsi`](crate::interrupt::Interrupt::PcieMsi)).
    /// Unmasks all vectors; [`msi::enable`] installs the dispatcher.
    pub fn enable_msi(&mut self) {
        let (intr, mask, data) = self.msi_block();
        self.regs.write(intr + INTR2_MASK_CLR, mask);
        self.regs.write(intr + INTR2_CLR, mask);
        // Bit 0 of the BAR address is repurposed as MSI enable.
        self.regs
            .write(PCIE_MISC_MSI_BAR_CONFIG_LO, msi::TARGET_ADDRESS as u32 | 1);
        self.regs.write(
            PCIE_MISC_MSI_BAR_CONFIG_HI,
            (msi::TARGET_ADDRESS >> 32) as u32,
        );
        self.regs.write(PCIE_MISC_MSI_DATA_CONFIG, data);
        msi::set_block(self.regs.base() + intr, self.revision < HW_REV_33);
        self.msi = true;
    }

    /// Masks all MSI vectors and turns the receiver off.
    pub fn disable_msi(&mut self) {
        let (intr, mask, _) = self.msi_block();
        self.regs.write(intr + INTR2_MASK_SET, mask);
        self.regs.write(PCIE_MISC_MSI_BAR_CONFIG_LO, 0);
        self.regs.write(PCIE_MISC_MSI_BAR_CONFIG_HI, 0);
        self.msi = false;
    }

    /// INTR2 block offset, MSI bit mask in it and DATA_CONFIG value.
    fn msi_block(&self) -> (usize, u32, u32) {
        if self.revision < HW_REV_33 {
            (PCIE_INTR2_CPU_BASE, 0xFF00_0000, MSI_DATA_CONFIG_VAL_8)
        } else {
            (PCIE_MSI_INTR2_BASE, 0xFFFF_FFFF, MSI_DATA_CONFIG_VAL_32)
        }
    }

    /// Number of MSI vectors the controller has (32, or 8 before rev 3.3).
    pub fn msi_vectors(&self) -> u8 {
        if self.revision < HW_REV_33 { 8 } else { 32 }
    }

    /// Points the MSI capability of `bdf` at the controller, single
    /// message, delivering `vector`; disables INTx and enables MSI and bus
    /// mastering. Needs [`Self::enable_msi`] and a function whose MSI
    /// capability has 64-bit addresses.
    pub fn configure_msi(&self, bdf: Bdf, vector: u8) -> Result<(), Error> {
        if !self.msi {
            return Err(Error::MsiNotEnabled);
        }
        if vector >= self.msi_vectors() {
            return Err(Error::InvalidVector);
        }
        let cap = self
            .find_capability(bdf, PCI_CAP_ID_MSI)?
            .ok_or(Error::NoMsi)?;
        let ctrl = self.read_config16(bdf, cap + 2)?;
        if ctrl & MSI_CTRL_64BIT == 0 {
            return Err(Error::Msi32BitOnly);
        }
        // Disabled while it is reprogrammed; single message (MME = 0).
        self.write_config16(bdf, cap + 2, ctrl & !(MSI_CTRL_ENABLE | MSI_CTRL_MME))?;
        self.write_config32(bdf, cap + 4, msi::TARGET_ADDRESS as u32)?;
        self.write_config32(bdf, cap + 8, (msi::TARGET_ADDRESS >> 32) as u32)?;
        self.write_config16(bdf, cap + 12, msi::message_data(vector))?;
        if ctrl & MSI_CTRL_PVM != 0 {
            // Per-vector mask bits (64-bit layout: at +0x10): unmask 0.
            let m = self.read_config32(bdf, cap + 0x10)?;
            self.write_config32(bdf, cap + 0x10, m & !1)?;
        }
        self.intx_off_master_on(bdf)?;
        self.write_config16(bdf, cap + 2, (ctrl & !MSI_CTRL_MME) | MSI_CTRL_ENABLE)
    }

    /// Number of MSI-X table entries of `dev`, `None` without MSI-X.
    pub fn msix_table_size(&self, dev: &Device) -> Result<Option<u16>, Error> {
        Ok(match self.find_capability(dev.bdf, PCI_CAP_ID_MSIX)? {
            Some(cap) => Some((self.read_config16(dev.bdf, cap + 2)? & 0x7FF) + 1),
            None => None,
        })
    }

    /// Points MSI-X table entry `entry` of `dev` at `vector` and unmasks it;
    /// enables MSI-X (function mask off), disables INTx and enables bus
    /// mastering. Call once per entry the device uses; entries not
    /// configured stay masked as the device reset them. The table must lie
    /// in an assigned memory BAR (after [`Self::enumerate`]).
    pub fn configure_msix(&self, dev: &Device, entry: u16, vector: u8) -> Result<(), Error> {
        if !self.msi {
            return Err(Error::MsiNotEnabled);
        }
        if vector >= self.msi_vectors() {
            return Err(Error::InvalidVector);
        }
        let bdf = dev.bdf;
        let cap = self
            .find_capability(bdf, PCI_CAP_ID_MSIX)?
            .ok_or(Error::NoMsi)?;
        let ctrl = self.read_config16(bdf, cap + 2)?;
        if entry > ctrl & 0x7FF {
            return Err(Error::InvalidVector);
        }
        let table = self.read_config32(bdf, cap + 4)?;
        let bar = dev
            .bars
            .get((table & 7) as usize)
            .copied()
            .flatten()
            .filter(|b| !b.io && b.cpu_address != 0)
            .ok_or(Error::InvalidVector)?;
        let e = bar.cpu_address as usize + (table & !7) as usize + 16 * entry as usize;
        // Enable with the whole function masked while the entry changes.
        self.write_config16(bdf, cap + 2, ctrl | MSIX_CTRL_ENABLE | MSIX_CTRL_MASKALL)?;
        // SAFETY: the entry lies in the device's BAR, mapped as device
        // memory by `Pcie::new`; MSI-X entries take 32-bit accesses.
        unsafe {
            let w = |off: usize, v: u32| core::ptr::write_volatile((e + off) as *mut u32, v);
            w(0x0, msi::TARGET_ADDRESS as u32);
            w(0x4, (msi::TARGET_ADDRESS >> 32) as u32);
            w(0x8, msi::message_data(vector) as u32);
            w(0xC, 0); // vector control: unmasked
        }
        self.intx_off_master_on(bdf)?;
        self.write_config16(bdf, cap + 2, (ctrl | MSIX_CTRL_ENABLE) & !MSIX_CTRL_MASKALL)
    }

    fn intx_off_master_on(&self, bdf: Bdf) -> Result<(), Error> {
        let cmd = self.read_config16(bdf, PCI_COMMAND)?;
        self.write_config16(
            bdf,
            PCI_COMMAND,
            cmd | PCI_COMMAND_INTX_DISABLE | PCI_COMMAND_MASTER,
        )
    }
}

//! VL805 USB 3 controller bring-up through the VideoCore firmware.

#[cfg(doc)]
use super::DMA_CONSERVATIVE_LIMIT;
use super::controller::wait;
use super::{Bdf, Device, Error, Pcie};
use crate::arch_timer::Duration;
use crate::mailbox;

/// Firmware tag `RPI_FIRMWARE_NOTIFY_XHCI_RESET`.
const TAG_NOTIFY_XHCI_RESET: u32 = 0x0003_0058;

/// Config-space register of the VL805 holding its firmware revision; 0 or
/// all ones while no firmware is loaded (FreeBSD `bcm2838_xhci.c`,
/// `VL805_FIRMWARE_REG`).
pub const VL805_FIRMWARE_REG: u16 = 0x50;

/// Has the VideoCore (re)load the VL805's firmware after a PCIe reset, as
/// Linux `reset-raspberrypi.c` does before the xHCI driver probes. Boards
/// with a VL805 EEPROM (Pi 4B rev 1.4+) load it themselves; the call is
/// harmless there. Call after [`Pcie::enumerate`]; waits 1 ms for the
/// controller to start (Linux: 200-1000 µs).
///
/// Prefer [`Pcie::vl805_init`], which also checks the address and the
/// firmware revision.
pub fn vl805_init(dev: &Device) -> Result<(), Error> {
    if !dev.is_vl805() {
        return Err(Error::NotVl805);
    }
    notify_xhci_reset(dev.bdf)
}

impl Pcie {
    /// Firmware revision of the VL805 at `bdf` ([`VL805_FIRMWARE_REG`]),
    /// `None` while it has none.
    pub fn vl805_firmware_revision(&self, bdf: Bdf) -> Result<Option<u32>, Error> {
        let rev = self.read_config32(bdf, VL805_FIRMWARE_REG)?;
        Ok(if rev == 0 || rev == 0xFFFF_FFFF {
            None
        } else {
            Some(rev)
        })
    }

    /// Gets the on-board VL805 of a Pi 4B running, as FreeBSD's
    /// `bcm2838_xhci.c` does: only for the device at 01:00.0; if it already
    /// reports a firmware revision nothing is done (FreeBSD: with boot
    /// firmware before June 2020 a loaded firmware cannot be reloaded);
    /// otherwise the VideoCore is asked to load it, then after 1 ms the
    /// revision is checked. Returns the revision.
    ///
    /// The xHCI controller can then be used through BAR 0. Its DMA must stay
    /// within the inbound window: FreeBSD restricts the VL805 to 32-bit DMA
    /// ("a limitation of the PCI-e controller, not the VL805"), see also
    /// [`DMA_CONSERVATIVE_LIMIT`].
    pub fn vl805_init(&self, dev: &Device) -> Result<u32, Error> {
        if !dev.is_vl805() {
            return Err(Error::NotVl805);
        }
        if dev.bdf != Bdf::new(1, 0, 0) {
            return Err(Error::NotOnboardVl805);
        }
        if let Some(rev) = self.vl805_firmware_revision(dev.bdf)? {
            return Ok(rev);
        }
        notify_xhci_reset(dev.bdf)?;
        self.vl805_firmware_revision(dev.bdf)?
            .ok_or(Error::Vl805NoFirmware)
    }
}

/// Sends `NOTIFY_XHCI_RESET` for `bdf` (encoded `bus << 20 | dev << 15 |
/// func << 12`), then waits 1 ms.
pub fn notify_xhci_reset(bdf: Bdf) -> Result<(), Error> {
    let mut resp = [0u32; 1];
    mailbox::call(TAG_NOTIFY_XHCI_RESET, &[bdf.encode()], &mut resp).map_err(Error::Mailbox)?;
    wait(Duration::millis(1));
    Ok(())
}

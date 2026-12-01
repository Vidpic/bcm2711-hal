//! Power domains, xHCI reset notification and reboot flags.

use super::{Error, call, get_second, get1, tag};

/// Power devices of the legacy power-state tags ([`set_power_state`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum Device {
    SdCard = 0,
    Uart0 = 1,
    Uart1 = 2,
    /// The USB OTG controller.
    Usb = 3,
    I2c0 = 4,
    I2c1 = 5,
    I2c2 = 6,
    Spi = 7,
    Ccp2tx = 8,
}

/// Power domains of the domain-state tags ([`set_domain_state`]), as in
/// Linux' `include/dt-bindings/power/raspberrypi-power.h`. Linux' power
/// driver uses the domain tags for the ids from 3 on and the legacy power
/// state tags for I2C0-2 and USB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum PowerDomain {
    I2c0 = 0,
    I2c1 = 1,
    I2c2 = 2,
    VideoScaler = 3,
    Vpu1 = 4,
    Hdmi = 5,
    Usb = 6,
    Vec = 7,
    Jpeg = 8,
    H264 = 9,
    V3d = 10,
    Isp = 11,
    Unicam0 = 12,
    Unicam1 = 13,
    Ccp2rx = 14,
    Csi2 = 15,
    Cpi = 16,
    Dsi0 = 17,
    Dsi1 = 18,
    Transposer = 19,
    Ccp2tx = 20,
    Cdp = 21,
    Arm = 22,
}

/// Whether the power domain `device` is on. `Err(TagNotHandled)` if the
/// firmware does not know the device.
pub fn power_state(device: Device) -> Result<bool, Error> {
    let s = get_second(tag::GET_POWER_STATE, device as u32)?;
    if s & 2 != 0 {
        return Err(Error::TagNotHandled(tag::GET_POWER_STATE));
    }
    Ok(s & 1 != 0)
}

/// Switches the power domain `device`, waiting until it is stable. Returns
/// the new state.
pub fn set_power_state(device: Device, on: bool) -> Result<bool, Error> {
    let mut r = [0u32; 2];
    call(
        tag::SET_POWER_STATE,
        &[device as u32, on as u32 | 0b10],
        &mut r,
    )?;
    if r[1] & 2 != 0 {
        return Err(Error::TagNotHandled(tag::SET_POWER_STATE));
    }
    Ok(r[1] & 1 != 0)
}

/// Time `device` needs to become stable after power-on, in µs (0 if it
/// does not exist).
pub fn power_timing(device: Device) -> Result<u32, Error> {
    get_second(tag::GET_TIMING, device as u32)
}

/// Whether the power domain `domain` is on (Linux `raspberrypi-power`).
pub fn domain_state(domain: PowerDomain) -> Result<bool, Error> {
    get_second(tag::GET_DOMAIN_STATE, domain as u32).map(|s| s != 0)
}

/// Switches the power domain `domain`. Returns the new state.
pub fn set_domain_state(domain: PowerDomain, on: bool) -> Result<bool, Error> {
    let mut r = [0u32; 2];
    call(tag::SET_DOMAIN_STATE, &[domain as u32, on as u32], &mut r)?;
    Ok(r[1] != 0)
}

/// Tells the firmware that the VL805 xHCI controller at the PCI address
/// `bus:dev.func` was reset, so it loads the VL805 firmware (Pi 4B without
/// VL805 EEPROM; harmless otherwise). The address is encoded
/// `bus << 20 | dev << 15 | func << 12` (Linux `reset-raspberrypi.c`,
/// U-Boot `bcm2711_notify_vl805_reset`); on the Pi 4B it is 1:0.0. Wait
/// ~1 ms afterwards before touching the controller.
pub fn notify_xhci_reset(bus: u8, dev: u8, func: u8) -> Result<(), Error> {
    let mut r = [0u32; 1];
    call(
        tag::NOTIFY_XHCI_RESET,
        &[xhci_address(bus, dev, func)],
        &mut r,
    )?;
    Ok(())
}

/// PCI address encoding of [`notify_xhci_reset`].
pub const fn xhci_address(bus: u8, dev: u8, func: u8) -> u32 {
    (bus as u32) << 20 | ((dev as u32) & 0x1F) << 15 | ((func as u32) & 0x7) << 12
}

/// Tells the firmware a reboot is coming (Linux sends this before
/// restarting through the watchdog), so it can e.g. stop the display.
pub fn notify_reboot() -> Result<(), Error> {
    call(tag::NOTIFY_REBOOT, &[], &mut [])?;
    Ok(())
}

/// Reboot flags for the next boot (bit 0: `tryboot`, a one-shot flag
/// that makes the bootloader and firmware load `tryboot.txt` instead of
/// `config.txt`; Linux `rpi_firmware_notify_reboot`).
pub fn reboot_flags() -> Result<u32, Error> {
    get1(tag::GET_REBOOT_FLAGS, &[])
}

/// Sets the reboot flags for the next boot (see [`reboot_flags`]).
pub fn set_reboot_flags(flags: u32) -> Result<(), Error> {
    let mut r = [0u32; 1];
    call(tag::SET_REBOOT_FLAGS, &[flags], &mut r)?;
    Ok(())
}

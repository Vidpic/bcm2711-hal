//! Firmware-mediated peripherals: OTP, EDID, firmware GPIOs and the PoE HAT.

use super::{Error, call, tag};

// ---------------------------------------------------------------------------
// OTP

/// Reads the eight customer OTP rows (36-43; all zero unless programmed).
pub fn customer_otp() -> Result<[u32; 8], Error> {
    let mut r = [0u32; 10];
    call(tag::GET_CUSTOMER_OTP, &[0, 8], &mut r)?;
    let mut out = [0u32; 8];
    out.copy_from_slice(&r[2..10]);
    Ok(out)
}

/// Programs customer OTP rows `start..start + values.len()` (0-7).
///
/// **Irreversible**: OTP bits can only be set, never cleared, and the
/// firmware only accepts this while OTP programming is enabled in
/// config.txt (`program_usb_boot_mode`-style options). Writing 0xFFFFFFFF
/// to row 7 locks the customer rows for good.
pub fn write_customer_otp_irreversible(start: u32, values: &[u32]) -> Result<(), Error> {
    if values.is_empty() || start as usize + values.len() > 8 {
        return Err(Error::TooLong);
    }
    let mut req = [0u32; 10];
    req[0] = start;
    req[1] = values.len() as u32;
    req[2..2 + values.len()].copy_from_slice(values);
    let mut r = [0u32; 10];
    call(tag::SET_CUSTOMER_OTP, &req[..2 + values.len()], &mut r)?;
    Ok(())
}

/// Reads the 256-bit device private key from OTP (zero unless
/// programmed; tag 0x00030081 as used by the `rpi-otp-private-key` tool,
/// not in the Linux header; needs a recent firmware).
pub fn private_key() -> Result<[u32; 8], Error> {
    let mut r = [0u32; 10];
    call(tag::GET_PRIVATE_KEY, &[0, 8], &mut r)?;
    if r[0] != 0 {
        return Err(Error::Failed(r[0]));
    }
    let mut out = [0u32; 8];
    out.copy_from_slice(&r[2..10]);
    Ok(out)
}

// ---------------------------------------------------------------------------
// Display

/// Reads EDID block `block` (128 bytes) of the display attached to the
/// default HDMI output. `Err(Failed)` if there is no display or no such
/// block.
pub fn edid_block(block: u32) -> Result<[u8; 128], Error> {
    let mut r = [0u32; 34];
    call(tag::GET_EDID_BLOCK, &[block], &mut r)?;
    if r[1] != 0 {
        return Err(Error::Failed(r[1]));
    }
    let mut out = [0u8; 128];
    for (i, w) in r[2..34].iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// Firmware GPIOs

/// Configuration of a firmware GPIO (expander line 128+, or a SoC GPIO the
/// firmware owns), as in Linux `gpio-raspberrypi-exp.c`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GpioConfig {
    /// Output (true) or input.
    pub output: bool,
    /// Active-low polarity.
    pub active_low: bool,
    /// Termination (pull) enabled.
    pub termination: bool,
    /// Pull-up (true) or pull-down when terminated.
    pub pull_up: bool,
}

/// Configuration of firmware GPIO `gpio`.
pub fn gpio_config(gpio: u32) -> Result<GpioConfig, Error> {
    let mut r = [0u32; 5];
    call(tag::GET_GPIO_CONFIG, &[gpio], &mut r)?;
    if r[0] != 0 {
        return Err(Error::Failed(r[0]));
    }
    Ok(GpioConfig {
        output: r[1] != 0,
        active_low: r[2] != 0,
        termination: r[3] != 0,
        pull_up: r[4] != 0,
    })
}

/// Configures firmware GPIO `gpio`; `state` is the initial output level.
pub fn set_gpio_config(gpio: u32, config: GpioConfig, state: bool) -> Result<(), Error> {
    let req = [
        gpio,
        config.output as u32,
        config.active_low as u32,
        config.termination as u32,
        config.pull_up as u32,
        state as u32,
    ];
    let mut r = [0u32; 6];
    call(tag::SET_GPIO_CONFIG, &req, &mut r)?;
    if r[0] != 0 {
        return Err(Error::Failed(r[0]));
    }
    Ok(())
}

/// Level of a firmware-controlled GPIO. Expander GPIOs start at 128; see
/// [`crate::firmware_gpio`] for the line names.
pub fn firmware_gpio(gpio: u32) -> Result<bool, Error> {
    let mut r = [0u32; 2];
    call(tag::GET_GPIO_STATE, &[gpio, 0], &mut r)?;
    if r[0] != 0 {
        return Err(Error::Failed(r[0]));
    }
    Ok(r[1] != 0)
}

/// Drives a firmware-controlled GPIO.
pub fn set_firmware_gpio(gpio: u32, high: bool) -> Result<(), Error> {
    let mut r = [0u32; 2];
    call(tag::SET_GPIO_STATE, &[gpio, high as u32], &mut r)?;
    if r[0] != 0 {
        return Err(Error::Failed(r[0]));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// PoE HAT

/// Reads register `reg` of the official PoE HAT through the firmware
/// (Linux `rpi-poe-fan`: 0 = fan PWM, 1 = fan PWM default ...).
pub fn poe_hat(reg: u32) -> Result<u32, Error> {
    let mut r = [0u32; 3];
    call(tag::GET_POE_HAT_VAL, &[reg, 0, 0], &mut r)?;
    if r[2] != 0 {
        return Err(Error::Failed(r[2]));
    }
    Ok(r[1])
}

/// Writes register `reg` of the official PoE HAT.
pub fn set_poe_hat(reg: u32, value: u32) -> Result<(), Error> {
    let mut r = [0u32; 3];
    call(tag::SET_POE_HAT_VAL, &[reg, value, 0], &mut r)?;
    if r[2] != 0 {
        return Err(Error::Failed(r[2]));
    }
    Ok(())
}

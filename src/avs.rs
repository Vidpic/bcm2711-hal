//! SoC temperature straight from the AVS monitor, without a mailbox call.
//!
//! The AVS ("adaptive voltage scaling") monitor block at 0x7D5D_2000 holds
//! the on-die temperature sensor's result in `AVS_RO_TEMP_STATUS` (+0x200).
//! Register layout and conversion follow Linux `bcm2711_thermal.c` and the
//! `cpu_thermal` coefficients in `bcm2711.dtsi`:
//!
//! ```text
//! status = AVS_RO_TEMP_STATUS
//! valid  = status & (BIT(16) | BIT(10)) != 0
//! raw    = status & GENMASK(9, 0)
//! temp   = -487 * raw + 410040        (millidegrees Celsius)
//! ```
//!
//! The firmware reads the same sensor for
//! [`mailbox::temperature`](crate::mailbox::temperature); this module
//! avoids the VideoCore round trip and works from any core, also from
//! interrupt handlers.

use crate::pac::{self, Mmio, Peripheral};

/// Offset of `AVS_RO_TEMP_STATUS` in the AVS monitor block.
const AVS_RO_TEMP_STATUS: usize = 0x200;
/// Valid flags (Linux: `AVS_RO_TEMP_STATUS_VALID_MSK`).
const VALID_MASK: u32 = (1 << 16) | (1 << 10);
/// Sensor code (Linux: `AVS_RO_TEMP_STATUS_DATA_MSK`).
const DATA_MASK: u32 = 0x3FF;

/// Conversion slope in millidegrees per code (`bcm2711.dtsi`).
pub const SLOPE: i32 = -487;
/// Conversion offset in millidegrees (`bcm2711.dtsi`).
pub const OFFSET: i32 = 410_040;

/// Converts a raw `AVS_RO_TEMP_STATUS` value to millidegrees Celsius, or
/// `None` if the valid bits are clear.
pub const fn convert(status: u32) -> Option<i32> {
    if status & VALID_MASK == 0 {
        return None;
    }
    Some(SLOPE * (status & DATA_MASK) as i32 + OFFSET)
}

/// The AVS monitor's temperature sensor.
#[derive(Debug)]
pub struct Avs {
    _avs: pac::AVS,
    regs: Mmio,
}

impl Avs {
    /// Takes the AVS monitor. The sensor runs on its own (the firmware
    /// starts it); nothing is configured.
    pub fn new(avs: pac::AVS) -> Self {
        Self {
            _avs: avs,
            regs: pac::AVS::regs(),
        }
    }

    /// Raw `AVS_RO_TEMP_STATUS`.
    pub fn status(&self) -> u32 {
        self.regs.read(AVS_RO_TEMP_STATUS)
    }

    /// SoC temperature in millidegrees Celsius, `None` while the sensor
    /// reports no valid reading.
    pub fn temperature_millicelsius(&self) -> Option<i32> {
        convert(self.status())
    }

    /// Returns the peripheral.
    pub fn free(self) -> pac::AVS {
        self._avs
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversion() {
        // Invalid without the valid bits.
        assert_eq!(convert(0x0000_02A0), None);
        // Code 0x2A0 = 672: -487 * 672 + 410040 = 82776 (about 82.8 °C).
        assert_eq!(convert((1 << 16) | 0x2A0), Some(82_776));
        assert_eq!(convert((1 << 10) | 0x2A0), Some(82_776));
        // Data mask: upper bits ignored.
        assert_eq!(
            convert((1 << 16) | (0x7 << 11) | 0x300),
            Some(-487 * 0x300 + 410_040)
        );
    }
}

//! Pad control: drive strength, slew limiting and hysteresis per pad group.

use crate::pac::{PM, Peripheral};

/// Pad drive strength.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DriveStrength {
    /// 2 mA.
    Ma2 = 0,
    /// 4 mA.
    Ma4 = 1,
    /// 6 mA.
    Ma6 = 2,
    /// 8 mA (reset default).
    Ma8 = 3,
    /// 10 mA.
    Ma10 = 4,
    /// 12 mA.
    Ma12 = 5,
    /// 14 mA.
    Ma14 = 6,
    /// 16 mA.
    Ma16 = 7,
}

/// Pad groups: each shares drive strength, slew limiting and hysteresis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PadGroup {
    /// GPIO 0-27.
    Gpio0To27,
    /// GPIO 28-45.
    Gpio28To45,
    /// GPIO 46-57.
    Gpio46To57,
}

/// Pad configuration of a [`PadGroup`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PadConfig {
    /// Output drive strength.
    pub drive: DriveStrength,
    /// Slew rate limited. Reset default: off (SLEW bit set in the reset
    /// value 0x1B, with the polarity of the BCM2835 pads application note:
    /// 1 = not limited).
    pub slew_limited: bool,
    /// Input hysteresis (reset default: on).
    pub hysteresis: bool,
}

impl PadConfig {
    /// The register reset value 0x1B (Broadcom `PM_PADS*_RESET`): 8 mA,
    /// hysteresis on, slew rate not limited. Not necessarily what a program
    /// finds: the firmware changes some groups (see [`set_pads`]).
    pub const RESET: Self = Self {
        drive: DriveStrength::Ma8,
        slew_limited: false,
        hysteresis: true,
    };
}

/// Sets the pad configuration of `group`.
///
/// The pad control registers sit in the PM block (0x7E10_002C..0x34, as on
/// the BCM2835; not in the BCM2711 datasheet) and need the 0x5A password.
/// Fields per Broadcom's `cpr_powman.h`: DRIVE (2:0), HYST (3), SLEW (4),
/// POWOK (5, not written here). The header calls these registers PM_PADS2,
/// PM_PADS3 and PM_PADS4 and also has PM_PADS0 (0x28), PM_PADS5 (0x38) and
/// PM_PADS6 (0x3C), whose pad groups are not documented. Which pad register
/// covers GPIO 54-57 on the BCM2711 is not known.
///
/// After boot a CM4 (firmware 0x6a0eea79) read 0x1F at 0x2C (GPIO 0-27:
/// 16 mA, hysteresis, slew not limited), 0x19 at 0x30 (GPIO 28-45: 4 mA),
/// 0x1B at 0x28, 0x34 and 0x38, and 0 at 0x3C: the firmware does not leave
/// all groups at the reset value 0x1B, so set the groups a program relies
/// on explicitly.
pub fn set_pads(_pm: &PM, group: PadGroup, config: PadConfig) {
    const PASSWORD: u32 = 0x5A << 24;
    let offset = 0x2C
        + 4 * match group {
            PadGroup::Gpio0To27 => 0,
            PadGroup::Gpio28To45 => 1,
            PadGroup::Gpio46To57 => 2,
        };
    let value = PASSWORD
        | (config.drive as u32)
        | (config.hysteresis as u32) << 3
        | (!config.slew_limited as u32) << 4;
    PM::regs().write(offset, value);
}

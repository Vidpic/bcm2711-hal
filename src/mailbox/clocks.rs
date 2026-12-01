//! Clock ids and rates, turbo, temperature, voltage rails and throttling.

use super::{Error, call, get_second, tag};

/// Clocks known to the firmware (`enum rpi_firmware_clk_id`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum Clock {
    Emmc = 1,
    Uart = 2,
    Arm = 3,
    /// VPU core clock; feeds I2C, SPI, mini UART and the AUX block.
    Core = 4,
    V3d = 5,
    H264 = 6,
    Isp = 7,
    Sdram = 8,
    Pixel = 9,
    Pwm = 10,
    Hevc = 11,
    Emmc2 = 12,
    M2mc = 13,
    PixelBvb = 14,
    Vec = 15,
    Disp = 16,
}

impl Clock {
    /// The clock with firmware id `id`.
    pub const fn from_id(id: u32) -> Option<Self> {
        Some(match id {
            1 => Clock::Emmc,
            2 => Clock::Uart,
            3 => Clock::Arm,
            4 => Clock::Core,
            5 => Clock::V3d,
            6 => Clock::H264,
            7 => Clock::Isp,
            8 => Clock::Sdram,
            9 => Clock::Pixel,
            10 => Clock::Pwm,
            11 => Clock::Hevc,
            12 => Clock::Emmc2,
            13 => Clock::M2mc,
            14 => Clock::PixelBvb,
            15 => Clock::Vec,
            16 => Clock::Disp,
            _ => return None,
        })
    }
}

/// Voltage rails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum Voltage {
    Core = 1,
    SdramC = 2,
    SdramP = 3,
    SdramI = 4,
}

/// Throttling state from [`throttled`] (as `vcgencmd get_throttled`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Throttled(pub u32);

impl Throttled {
    /// Under-voltage now.
    pub fn under_voltage(self) -> bool {
        self.0 & (1 << 0) != 0
    }
    /// ARM frequency capped now.
    pub fn frequency_capped(self) -> bool {
        self.0 & (1 << 1) != 0
    }
    /// Throttled now.
    pub fn throttled(self) -> bool {
        self.0 & (1 << 2) != 0
    }
    /// Soft temperature limit active now.
    pub fn soft_temp_limit(self) -> bool {
        self.0 & (1 << 3) != 0
    }
    /// Under-voltage has occurred since boot.
    pub fn under_voltage_occurred(self) -> bool {
        self.0 & (1 << 16) != 0
    }
    /// ARM frequency capping has occurred since boot.
    pub fn frequency_capping_occurred(self) -> bool {
        self.0 & (1 << 17) != 0
    }
    /// Throttling has occurred since boot.
    pub fn throttling_occurred(self) -> bool {
        self.0 & (1 << 18) != 0
    }
    /// Soft temperature limit has occurred since boot.
    pub fn soft_temp_limit_occurred(self) -> bool {
        self.0 & (1 << 19) != 0
    }
}

/// Rate of `clock` in Hz.
pub fn clock_rate(clock: Clock) -> Result<u32, Error> {
    get_second(tag::GET_CLOCK_RATE, clock as u32)
}

/// Measured rate of `clock` in Hz.
pub fn clock_rate_measured(clock: Clock) -> Result<u32, Error> {
    get_second(tag::GET_CLOCK_RATE_MEASURED, clock as u32)
}

/// Maximum rate of `clock` in Hz.
pub fn max_clock_rate(clock: Clock) -> Result<u32, Error> {
    get_second(tag::GET_MAX_CLOCK_RATE, clock as u32)
}

/// Minimum rate of `clock` in Hz.
pub fn min_clock_rate(clock: Clock) -> Result<u32, Error> {
    get_second(tag::GET_MIN_CLOCK_RATE, clock as u32)
}

/// Sets `clock` to `hz` and returns the rate actually set. With
/// `skip_turbo`, the firmware does not raise voltages for turbo.
pub fn set_clock_rate(clock: Clock, hz: u32, skip_turbo: bool) -> Result<u32, Error> {
    let mut r = [0u32; 3];
    call(
        tag::SET_CLOCK_RATE,
        &[clock as u32, hz, skip_turbo as u32],
        &mut r,
    )?;
    Ok(r[1])
}

/// Whether `clock` is on.
pub fn clock_enabled(clock: Clock) -> Result<bool, Error> {
    get_second(tag::GET_CLOCK_STATE, clock as u32).map(|s| s & 1 != 0)
}

/// Switches `clock` on or off.
pub fn set_clock_enabled(clock: Clock, on: bool) -> Result<(), Error> {
    let mut r = [0u32; 2];
    call(tag::SET_CLOCK_STATE, &[clock as u32, on as u32], &mut r)?;
    Ok(())
}

/// A clock the firmware exposes, from [`clocks`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ClockEntry {
    /// Parent clock id (0 = none).
    pub parent: u32,
    /// Clock id (see [`Clock::from_id`]).
    pub id: u32,
}

/// The clocks the firmware exposes (as used by Linux' `clk-raspberrypi`),
/// written into `out`. Returns the number of entries.
pub fn clocks(out: &mut [ClockEntry]) -> Result<usize, Error> {
    let mut r = [0u32; 2 * 24];
    let len = call(tag::GET_CLOCKS, &[], &mut r)?;
    let entries = (len / 8).min(24);
    let n = entries.min(out.len());
    for (i, e) in out[..n].iter_mut().enumerate() {
        *e = ClockEntry {
            parent: r[2 * i],
            id: r[2 * i + 1],
        };
    }
    Ok(n)
}

/// Whether turbo (the maximum ARM/core frequencies) is on.
pub fn turbo() -> Result<bool, Error> {
    get_second(tag::GET_TURBO, 0).map(|v| v != 0)
}

/// Switches turbo on or off; returns the new state.
pub fn set_turbo(on: bool) -> Result<bool, Error> {
    let mut r = [0u32; 2];
    call(tag::SET_TURBO, &[0, on as u32], &mut r)?;
    Ok(r[1] != 0)
}

/// SoC temperature in millidegrees Celsius.
pub fn temperature() -> Result<u32, Error> {
    get_second(tag::GET_TEMPERATURE, 0)
}

/// Temperature at which the firmware throttles, in millidegrees Celsius.
pub fn max_temperature() -> Result<u32, Error> {
    get_second(tag::GET_MAX_TEMPERATURE, 0)
}

/// Raw value of a voltage rail. Per the firmware wiki ("Get voltage") this
/// is the absolute voltage in microvolts, `0x8000_0000` for an unknown
/// rail; very old firmware reported an offset from 1.2 V in 25 mV steps.
pub fn voltage_raw(rail: Voltage) -> Result<u32, Error> {
    get_second(tag::GET_VOLTAGE, rail as u32)
}

/// Voltage of a rail in microvolts (firmware wiki, "Get voltage").
/// `Err(TagNotHandled)` if the firmware reports the rail as invalid.
pub fn voltage_microvolts(rail: Voltage) -> Result<u32, Error> {
    match voltage_raw(rail)? {
        0x8000_0000 => Err(Error::TagNotHandled(tag::GET_VOLTAGE)),
        uv => Ok(uv),
    }
}

/// Maximum raw value of a voltage rail (see [`voltage_raw`]).
pub fn max_voltage_raw(rail: Voltage) -> Result<u32, Error> {
    get_second(tag::GET_MAX_VOLTAGE, rail as u32)
}

/// Minimum raw value of a voltage rail (see [`voltage_raw`]).
pub fn min_voltage_raw(rail: Voltage) -> Result<u32, Error> {
    get_second(tag::GET_MIN_VOLTAGE, rail as u32)
}

/// Throttling flags.
pub fn throttled() -> Result<Throttled, Error> {
    let mut r = [0u32; 1];
    call(tag::GET_THROTTLED, &[0xFFFF], &mut r)?;
    Ok(Throttled(r[0]))
}

/// Asks the firmware to set the SDHOST clock to `hz` (as Linux'
/// `bcm2835-sdhost` does when the firmware manages its divider). Returns
/// the rates the firmware reports (two words); `!0` in both means the
/// firmware does not manage the SDHOST divider.
pub fn set_sdhost_clock(hz: u32) -> Result<(u32, u32), Error> {
    let mut r = [0u32; 3];
    call(tag::SET_SDHOST_CLOCK, &[hz, !0, !0], &mut r)?;
    Ok((r[1], r[2]))
}

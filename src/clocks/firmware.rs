use crate::mailbox::{self, Clock, Error};
use fugit::HertzU32;

fn rate(c: Clock) -> Result<HertzU32, Error> {
    mailbox::clock_rate(c).map(HertzU32::from_raw)
}

/// The configured VPU core clock; too high while the firmware throttles.
#[deprecated(
    since = "0.2.0",
    note = "use `clocks::core_clock` for bus dividers, or `mailbox::clock_rate(Clock::Core)`"
)]
pub fn core_clock() -> Result<HertzU32, Error> {
    rate(Clock::Core)
}

/// ARM CPU clock.
#[deprecated(
    since = "0.2.0",
    note = "use `mailbox::clock_rate(Clock::Arm)` or `power`"
)]
pub fn arm_clock() -> Result<HertzU32, Error> {
    rate(Clock::Arm)
}

/// PL011 reference clock (48 MHz with `init_uart_clock=48000000`).
#[deprecated(since = "0.2.0", note = "use `mailbox::clock_rate(Clock::Uart)`")]
pub fn uart_clock() -> Result<HertzU32, Error> {
    rate(Clock::Uart)
}

/// EMMC2 (SD card) clock.
#[deprecated(since = "0.2.0", note = "use `mailbox::clock_rate(Clock::Emmc2)`")]
pub fn emmc2_clock() -> Result<HertzU32, Error> {
    rate(Clock::Emmc2)
}

/// Rate of `clock` as configured (`rate`), as measured, and the
/// firmware's limits for it.
pub fn info(clock: Clock) -> Result<ClockInfo, Error> {
    Ok(ClockInfo {
        rate: rate(clock)?,
        measured: mailbox::clock_rate_measured(clock).map(HertzU32::from_raw)?,
        min: mailbox::min_clock_rate(clock).map(HertzU32::from_raw)?,
        max: mailbox::max_clock_rate(clock).map(HertzU32::from_raw)?,
    })
}

/// Facts about a firmware clock, see [`info`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockInfo {
    /// Configured rate.
    pub rate: HertzU32,
    /// Measured rate.
    pub measured: HertzU32,
    /// Lowest rate the firmware allows.
    pub min: HertzU32,
    /// Highest rate the firmware allows.
    pub max: HertzU32,
}

/// Asks the firmware to run `clock` at `rate` (it clamps to its limits
/// and may round). Returns the rate it set. With `skip_turbo` the
/// firmware does not raise voltages and dependent clocks along with
/// an ARM clock change, as Linux' cpufreq driver does.
pub fn set_rate(clock: Clock, rate: HertzU32, skip_turbo: bool) -> Result<HertzU32, Error> {
    mailbox::set_clock_rate(clock, rate.raw(), skip_turbo).map(HertzU32::from_raw)
}

/// Sets the VPU core clock; see the module docs for the bus drivers.
/// Returns the rate the firmware set.
pub fn set_core_clock(rate: HertzU32) -> Result<HertzU32, Error> {
    set_rate(Clock::Core, rate, false)
}

/// Switches a firmware clock on or off (e.g. V3D, H264, ISP when
/// unused, to save power).
pub fn set_enabled(clock: Clock, on: bool) -> Result<(), Error> {
    mailbox::set_clock_enabled(clock, on)
}

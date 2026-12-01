//! Power management: low-power waiting, CPU load, CPU frequency and a
//! frequency governor.
//!
//! # Sleeping between events
//!
//! A core that waits in `WFE` instead of spinning draws noticeably less
//! power and leaves memory bandwidth to the others. What wakes it:
//!
//! - an `SEV` from any core (the embassy executor's pender sends one),
//! - an unmasked interrupt,
//! - the generic timer's **event stream** ([`set_event_stream`]): a
//!   periodic event per core, every 2^(n+1) ticks of the 54 MHz counter.
//!   It bounds how late a polled deadline can be noticed without any
//!   interrupt set-up, which is what [`sleep_until`] and
//!   `embassy::Executor` rely on.
//!
//! [`wait_for_event`] counts the time spent asleep per core, and
//! [`LoadMeter`] turns that into a CPU load.
//!
//! # CPU frequency
//!
//! The VideoCore firmware owns PLLB (the ARM clock) and the core voltage,
//! so frequency changes go through the mailbox, as Linux'
//! `raspberrypi-cpufreq` does: [`set_arm_rate`] asks for a rate and the
//! firmware picks the voltage. Limits come from `arm_freq` / `arm_freq_min`
//! in config.txt ([`arm_rate_limits`]); under-voltage or over-temperature
//! throttling by the firmware still applies on top
//! (`mailbox::throttled()`).
//!
//! [`Governor`] is an on-demand policy with a thermal cap: full speed when
//! busy, step down when idle, step down further while the SoC is too hot.
//! Call [`Governor::poll`] periodically (every 50-500 ms).
//!
//! # Other power controls
//!
//! - Peripheral power: `mailbox::set_power_state` (SD, UART, USB HCD, ...)
//!   and `mailbox::set_domain_state` (power domains).
//! - Unused clocks: `clocks::ClockManager::disable`.
//! - Cores: `multicore` cores that have nothing to do park in `WFE`.
//! - Whole system: `system::power_off`.

use crate::arch;
use crate::arch_timer::FREQUENCY_HZ;
use crate::mailbox::{self, Clock};
use crate::time::Instant;
use core::sync::atomic::{AtomicU64, Ordering};
use core::time::Duration;
use fugit::HertzU32;

/// Per-core time asleep in [`wait_for_event`] / [`wait_for_interrupt`], in
/// generic timer ticks.
static IDLE_TICKS: [AtomicU64; 4] = [const { AtomicU64::new(0) }; 4];

const CNTKCTL_EVNTEN: u64 = 1 << 2;
const CNTKCTL_EVNTDIR: u64 = 1 << 3;
const CNTKCTL_EVNTI_SHIFT: u64 = 4;
const CNTKCTL_EVNTI_MASK: u64 = 0xF << CNTKCTL_EVNTI_SHIFT;

/// Event stream period [`sleep_until`] switches on if the core has none:
/// 2048 ticks, 37.9 µs.
pub const DEFAULT_EVENT_PERIOD: Duration = Duration::from_nanos(37_926);

/// EVNTI for a period of about `ticks`: the event fires on each 0 -> 1
/// transition of counter bit n, so every 2^(n+1) ticks. Rounds to the
/// nearest power of two, n in 0..=15 (37 ns .. 1.2 ms at 54 MHz).
pub const fn event_stream_bit(ticks: u64) -> u8 {
    if ticks <= 2 {
        return 0;
    }
    // floor(log2(ticks)), then round up if closer to the next power.
    let lg = 63 - ticks.leading_zeros() as u64;
    let lg = if ticks - (1 << lg) > (1 << lg) / 2 {
        lg + 1
    } else {
        lg
    };
    let n = lg - 1;
    if n > 15 { 15 } else { n as u8 }
}

/// Period of event stream bit `n`.
pub const fn event_stream_period(n: u8) -> Duration {
    let ticks = 2u64 << n;
    Duration::from_nanos(ticks * 1_000_000_000 / FREQUENCY_HZ as u64)
}

/// Switches the calling core's event stream on with about `period`
/// (rounded to a power of two ticks, see [`event_stream_bit`]) or off with
/// `None`. Returns the period in effect.
pub fn set_event_stream(period: Option<Duration>) -> Option<Duration> {
    let ctl = arch::cntkctl() & !(CNTKCTL_EVNTEN | CNTKCTL_EVNTDIR | CNTKCTL_EVNTI_MASK);
    match period {
        None => {
            arch::set_cntkctl(ctl);
            None
        }
        Some(p) => {
            let ticks = (p.as_nanos() * FREQUENCY_HZ as u128 / 1_000_000_000) as u64;
            let n = event_stream_bit(ticks);
            arch::set_cntkctl(ctl | (n as u64) << CNTKCTL_EVNTI_SHIFT | CNTKCTL_EVNTEN);
            Some(event_stream_period(n))
        }
    }
}

/// The calling core's event stream period, if it is on.
pub fn event_stream() -> Option<Duration> {
    let ctl = arch::cntkctl();
    (ctl & CNTKCTL_EVNTEN != 0)
        .then(|| event_stream_period(((ctl & CNTKCTL_EVNTI_MASK) >> CNTKCTL_EVNTI_SHIFT) as u8))
}

/// `WFE`, with the time asleep added to the core's idle time. Returns at
/// the next event (see the module docs); spurious returns are possible, so
/// call it in a loop that checks its condition.
pub fn wait_for_event() {
    let t0 = arch::cntpct();
    arch::wfe();
    IDLE_TICKS[arch::core_id() & 3].fetch_add(arch::cntpct().wrapping_sub(t0), Ordering::Relaxed);
}

/// `WFI`, with the time asleep added to the core's idle time. Returns when
/// an interrupt is pending, even with IRQs masked.
pub fn wait_for_interrupt() {
    let t0 = arch::cntpct();
    arch::dsb();
    arch::wfi();
    IDLE_TICKS[arch::core_id() & 3].fetch_add(arch::cntpct().wrapping_sub(t0), Ordering::Relaxed);
}

/// Sleeps in `WFE` until `deadline`. Turns the event stream on
/// ([`DEFAULT_EVENT_PERIOD`]) if the core has none, so the deadline is
/// noticed at most one period late.
pub fn sleep_until(deadline: Instant) {
    if event_stream().is_none() {
        set_event_stream(Some(DEFAULT_EVENT_PERIOD));
    }
    while Instant::now() < deadline {
        wait_for_event();
    }
}

/// Sleeps in `WFE` for `d` (see [`sleep_until`]).
pub fn sleep(d: Duration) {
    sleep_until(Instant::now() + d);
}

/// Total time `core` spent in [`wait_for_event`] / [`wait_for_interrupt`].
pub fn idle_time(core: usize) -> Duration {
    let ticks = IDLE_TICKS[core & 3].load(Ordering::Relaxed);
    Duration::from_nanos((ticks as u128 * 1_000_000_000 / FREQUENCY_HZ as u128) as u64)
}

/// CPU load from the idle time between two samples.
#[derive(Debug)]
pub struct LoadMeter {
    cores: u8,
    last_now: u64,
    last_idle: [u64; 4],
}

impl LoadMeter {
    /// Measures the cores in the bit mask `cores` (bit n = core n). Only
    /// time in [`wait_for_event`] / [`wait_for_interrupt`] counts as idle:
    /// a core that spins, or does not run, reads as 100 % busy, so include
    /// only cores that run an `embassy::Executor` or sleep through
    /// this module.
    pub fn new(cores: u8) -> Self {
        let mut m = Self {
            cores: cores & 0xF,
            last_now: 0,
            last_idle: [0; 4],
        };
        m.restart();
        m
    }

    fn restart(&mut self) {
        self.last_now = arch::cntpct();
        for (i, slot) in self.last_idle.iter_mut().enumerate() {
            *slot = IDLE_TICKS[i].load(Ordering::Relaxed);
        }
    }

    /// Load of the busiest measured core since the last sample, in percent.
    pub fn sample(&mut self) -> u8 {
        let now = arch::cntpct();
        let elapsed = now.wrapping_sub(self.last_now);
        let mut load = 0;
        for (core, (idle, last)) in IDLE_TICKS.iter().zip(self.last_idle).enumerate() {
            if self.cores & (1 << core) == 0 {
                continue;
            }
            let idle = idle.load(Ordering::Relaxed);
            load = load.max(load_percent(elapsed, idle.wrapping_sub(last)));
        }
        self.restart();
        load
    }
}

/// Busy percentage from elapsed and idle ticks.
pub const fn load_percent(elapsed: u64, idle: u64) -> u8 {
    if elapsed == 0 {
        return 0;
    }
    let idle = if idle > elapsed { elapsed } else { idle };
    (((elapsed - idle) as u128 * 100 + elapsed as u128 / 2) / elapsed as u128) as u8
}

/// The ARM clock as the firmware measures it.
pub fn arm_rate() -> Result<HertzU32, mailbox::Error> {
    mailbox::clock_rate_measured(Clock::Arm).map(HertzU32::from_raw)
}

/// Lowest and highest ARM clock the firmware allows (`arm_freq_min`,
/// `arm_freq`).
pub fn arm_rate_limits() -> Result<(HertzU32, HertzU32), mailbox::Error> {
    Ok((
        HertzU32::from_raw(mailbox::min_clock_rate(Clock::Arm)?),
        HertzU32::from_raw(mailbox::max_clock_rate(Clock::Arm)?),
    ))
}

/// Asks the firmware for an ARM clock of `rate` (clamped to the limits by
/// the firmware, which also sets the voltage). Returns the rate it set.
/// Affects all four cores.
pub fn set_arm_rate(rate: HertzU32) -> Result<HertzU32, mailbox::Error> {
    mailbox::set_clock_rate(Clock::Arm, rate.raw(), false).map(HertzU32::from_raw)
}

/// Fixed operating points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Profile {
    /// Lowest ARM clock (`arm_freq_min`, 600 MHz by default).
    PowerSave,
    /// Highest ARM clock (`arm_freq`).
    Performance,
}

/// Sets the ARM clock to the limit of `profile`. Returns the rate set.
pub fn set_profile(profile: Profile) -> Result<HertzU32, mailbox::Error> {
    let (min, max) = arm_rate_limits()?;
    set_arm_rate(match profile {
        Profile::PowerSave => min,
        Profile::Performance => max,
    })
}

/// Settings of [`Governor`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GovernorConfig {
    /// At or above this load (percent), go to the highest allowed rate.
    pub up_load: u8,
    /// At or below this load, step down.
    pub down_load: u8,
    /// Frequency step, Hz.
    pub step_hz: u32,
    /// At or above this SoC temperature (m°C), lower the ceiling by one
    /// step per poll. The firmware's own soft limit is 80 °C (60 °C ...
    /// `temp_soft_limit`) and its hard limit 85 °C.
    pub temp_limit_mc: i32,
    /// Raise the ceiling again, one step per poll, once the temperature is
    /// this far below `temp_limit_mc`.
    pub temp_hysteresis_mc: i32,
}

impl Default for GovernorConfig {
    fn default() -> Self {
        Self {
            up_load: 80,
            down_load: 30,
            step_hz: 100_000_000,
            temp_limit_mc: 75_000,
            temp_hysteresis_mc: 5_000,
        }
    }
}

/// On-demand CPU frequency governor with a thermal ceiling (see the module
/// docs).
#[derive(Clone, Debug)]
pub struct Governor {
    config: GovernorConfig,
    min_hz: u32,
    max_hz: u32,
    current_hz: u32,
    /// Ceiling below `max_hz` while too hot.
    cap_hz: Option<u32>,
}

impl Governor {
    /// A governor for the firmware's limits, starting at the current rate.
    pub fn new(config: GovernorConfig) -> Result<Self, mailbox::Error> {
        let (min, max) = arm_rate_limits()?;
        let current = mailbox::clock_rate(Clock::Arm)?;
        Ok(Self::with_limits(config, min.raw(), max.raw(), current))
    }

    /// A governor with explicit limits and starting rate (no mailbox).
    pub fn with_limits(config: GovernorConfig, min_hz: u32, max_hz: u32, current_hz: u32) -> Self {
        let max_hz = max_hz.max(min_hz);
        Self {
            config,
            min_hz,
            max_hz,
            current_hz: current_hz.clamp(min_hz, max_hz),
            cap_hz: None,
        }
    }

    /// The rate the governor last chose.
    pub fn current(&self) -> HertzU32 {
        HertzU32::from_raw(self.current_hz)
    }

    /// The thermal ceiling, if one is in force.
    pub fn thermal_cap(&self) -> Option<HertzU32> {
        self.cap_hz.map(HertzU32::from_raw)
    }

    /// The policy: given the load (percent) and the temperature (m°C), the
    /// new rate, or `None` to stay. Updates the state as if the rate was
    /// set.
    pub fn decide(&mut self, load: u8, temp_mc: Option<i32>) -> Option<u32> {
        let c = self.config;
        let mut ceiling = self.cap_hz.unwrap_or(self.max_hz);
        if let Some(t) = temp_mc {
            if t >= c.temp_limit_mc {
                ceiling = ceiling
                    .min(self.current_hz)
                    .saturating_sub(c.step_hz)
                    .max(self.min_hz);
                self.cap_hz = Some(ceiling);
            } else if t < c.temp_limit_mc - c.temp_hysteresis_mc && self.cap_hz.is_some() {
                ceiling = ceiling.saturating_add(c.step_hz).min(self.max_hz);
                self.cap_hz = (ceiling < self.max_hz).then_some(ceiling);
            }
        }
        let target = if load >= c.up_load {
            ceiling
        } else if load <= c.down_load {
            self.current_hz.saturating_sub(c.step_hz)
        } else {
            self.current_hz
        }
        .clamp(self.min_hz, ceiling);
        if target == self.current_hz {
            None
        } else {
            self.current_hz = target;
            Some(target)
        }
    }

    /// Samples `meter` and the SoC temperature, decides, and sets the new
    /// rate through the firmware. Returns the rate set, if it changed.
    pub fn poll(&mut self, meter: &mut LoadMeter) -> Result<Option<HertzU32>, mailbox::Error> {
        let load = meter.sample();
        let temp = mailbox::temperature().ok().map(|t| t as i32);
        match self.decide(load, temp) {
            None => Ok(None),
            Some(hz) => {
                let set = mailbox::set_clock_rate(Clock::Arm, hz, false)?;
                // Track what the firmware actually set (it quantises).
                self.current_hz = set.clamp(self.min_hz, self.max_hz);
                Ok(Some(HertzU32::from_raw(set)))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn event_stream_bits() {
        // 2048 ticks = 2^(10+1).
        assert_eq!(event_stream_bit(2048), 10);
        assert_eq!(event_stream_bit(2500), 10);
        assert_eq!(event_stream_bit(3500), 11);
        assert_eq!(event_stream_bit(1), 0);
        assert_eq!(event_stream_bit(u64::MAX), 15);
        assert_eq!(event_stream_period(10), Duration::from_nanos(37_925));
        // 1 ms = 54000 ticks -> 2^16 = 65536 ticks (n = 15).
        assert_eq!(event_stream_bit(54_000), 15);
    }

    #[test]
    fn load() {
        assert_eq!(load_percent(1000, 250), 75);
        assert_eq!(load_percent(1000, 2000), 0);
        assert_eq!(load_percent(0, 0), 0);
        assert_eq!(load_percent(1000, 0), 100);
    }

    const MHZ: u32 = 1_000_000;

    #[test]
    fn governor_load() {
        let mut g =
            Governor::with_limits(GovernorConfig::default(), 600 * MHZ, 1500 * MHZ, 1500 * MHZ);
        assert_eq!(g.decide(50, None), None);
        assert_eq!(g.decide(10, None), Some(1400 * MHZ));
        assert_eq!(g.decide(10, None), Some(1300 * MHZ));
        assert_eq!(g.decide(90, None), Some(1500 * MHZ));
        for _ in 0..20 {
            g.decide(0, None);
        }
        assert_eq!(g.current().raw(), 600 * MHZ);
    }

    #[test]
    fn governor_thermal() {
        let mut g =
            Governor::with_limits(GovernorConfig::default(), 600 * MHZ, 1500 * MHZ, 1500 * MHZ);
        // Hot and busy: the ceiling drops one step per poll.
        assert_eq!(g.decide(100, Some(80_000)), Some(1400 * MHZ));
        assert_eq!(g.decide(100, Some(80_000)), Some(1300 * MHZ));
        // In the hysteresis band: hold.
        assert_eq!(g.decide(100, Some(72_000)), None);
        assert_eq!(g.thermal_cap().unwrap().raw(), 1300 * MHZ);
        // Cool: back up one step per poll, cap lifted at the top.
        assert_eq!(g.decide(100, Some(60_000)), Some(1400 * MHZ));
        assert_eq!(g.decide(100, Some(60_000)), Some(1500 * MHZ));
        assert_eq!(g.thermal_cap(), None);
    }

    #[test]
    fn governor_floor() {
        let mut g =
            Governor::with_limits(GovernorConfig::default(), 600 * MHZ, 1500 * MHZ, 650 * MHZ);
        assert_eq!(g.decide(0, Some(90_000)), Some(600 * MHZ));
        assert_eq!(g.decide(100, Some(90_000)), None);
    }
}

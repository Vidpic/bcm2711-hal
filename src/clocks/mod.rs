//! Clock manager (CPRMAN): the general purpose clocks GPCLK0-2 and the PCM
//! and PWM clocks, plus the clocks the VideoCore firmware owns.
//!
//! Each clock generator takes one of a few sources, divides it by
//! `DIVI + DIVF / 4096` and, with a MASH filter, dithers between the
//! neighbouring integer divisors to make the fractional average:
//!
//! ```no_run
//! # use bcm2711_hal::{clocks::*, pac::Peripherals};
//! # use bcm2711_hal::fugit::RateExtU32;
//! let p = Peripherals::take().unwrap();
//! let mut cm = ClockManager::new(p.CM);
//! let actual = cm.enable(ClockId::Pwm, ClockSource::Oscillator, 27.MHz(), Mash::Integer).unwrap();
//! ```
//!
//! # Sources
//!
//! | Source | SRC | Rate on the BCM2711 |
//! |---|---|---|
//! | [`ClockSource::Oscillator`] | 1 | 54 MHz crystal |
//! | [`ClockSource::PllaPer`] | 4 | firmware-dependent |
//! | [`ClockSource::PllcPer`] | 5 | firmware-dependent (follows the core clock) |
//! | [`ClockSource::PlldPer`] | 6 | 750 MHz with current firmware |
//! | [`ClockSource::HdmiAux`] | 7 | firmware-dependent |
//!
//! The 54 MHz oscillator and 750 MHz PLLD_PER come from Linux'
//! `clk-bcm2835` and the Raspberry Pi device trees, not the datasheet; PLLD
//! is set by the firmware and could change with it.
//!
//! # Register notes
//!
//! The datasheet documents only CM_GP0-2 (CM + 0x70..0x84). CM_PCMCTL/DIV
//! (CM + 0x98/0x9C) and CM_PWMCTL/DIV (CM + 0xA0/0xA4) have the same layout;
//! their offsets are from Linux' `clk-bcm2835`. The datasheet's MASH table
//! uses DIVF / 1024, but DIVF is a 12-bit field and Linux uses DIVF / 4096,
//! which this module follows.
//!
//! With a MASH filter the instantaneous frequency spreads around the
//! average; the datasheet requires the maximum to stay at or below 25 MHz.
//! GP2 and SMI have no MASH filter (see the clock table section).
//!
//! # PLLs and firmware-owned clocks (read only)
//!
//! The firmware programs the PLLs (A, B, C, D on the BCM2711; PLLH exists
//! only on the BCM2835) and most clock generators. [`pll_rate`],
//! [`pll_channel_rate`] and [`measured_rate`] compute
//! their rates from the A2W and CM registers, as Linux' `clk-bcm2835` does
//! (`bcm2835_pll_get_rate`, `bcm2835_clock_rate_from_divisor`); nothing is
//! written. The PLL sources of [`ClockManager::enable`] use these readings,
//! so PLLC_PER and PLLA_PER work as sources too. Register offsets from
//! Linux and Broadcom's BCM2708 `cpr_apb2wtap.h` / `cpr_clkman.h`.
//!
//! # Clock generator table
//!
//! [`CmClock`] lists every CM clock generator of the BCM2711 with its
//! register offset, divider format and frequency limits ([`CmClock::info`]).
//! The table was recovered from the clock table of the firmware's debug
//! build (`start4db.elf`; facts only): per clock a CTL/DIV address pair,
//! two limits in MHz (taken here as maximum source and maximum output),
//! a DIV mask and flags. Cross-checks:
//!
//! - The DIV masks give the divider format the same way Linux' `int_bits`
//!   / `frac_bits` do (`clk-bcm2835.c`): mask `0x00ffffff` = 12 integer +
//!   12 fractional bits (GP0-2, PCM, PWM, SLIM), `0x0000fff0` = 4 + 8 (SMI,
//!   EMMC, EMMC2, DPI, CAM, DSI, HSM), `0x003fffff` = 10 + 12 (UART),
//!   `0x00fffff0` = 12 + 8 (VPU). Linux agrees for every clock it knows,
//!   including the BCM2711-only EMMC2 (CM + 0x1D0, 4 + 8 bits).
//! - The flags of GP2 differ from those of GP0/GP1/PCM/PWM in the same
//!   place where Linux sets `is_mash_clock` for the latter but not for GP2:
//!   GP2 (and SMI) are not MASH clocks. [`ClockManager::enable`] therefore
//!   only accepts [`Mash::Integer`] and [`Mash::Stage1`] (the datasheet:
//!   "1-stage MASH, equivalent to non-MASH dividers") for them.
//! - Offsets of the BCM2835-era clocks match Broadcom's BCM2708
//!   `cpr_clkman.h` (e.g. TD0 0xD0, TD1 0xD8, TSENS 0xE0, ARM 0x1B0,
//!   EMMC 0x1C0). The BCM2711-only generators (HEVC 0x1C8, EMMC2 0x1D0,
//!   GENET250 0x1E8, STB27 0x1F0, STB108 0x200, PIXEL_BVB 0x208, GENET125
//!   0x210, M2MC 0x22C, USB xHCI 0x23C) are known from the firmware table
//!   only. The firmware also lists GENET125 once at 0x1E0 in a separate,
//!   smaller table; the main table has 0x210, which [`CmClock`] uses.
//! - The firmware names the generator at 0xE0 both TSENS and PVTMON
//!   (process/voltage/temperature monitor on the BCM2711).
//! - Parent multiplexers: Linux' layouts for the clocks it knows; for the
//!   BCM2711-only ones the layout is inferred from the source limit (750
//!   MHz = the peripheral PLL channels, 1500 MHz = the VPU layout). The ARM
//!   generator's parents are unknown (only the oscillator is decoded).
//!
//! The user-programmable generators are [`ClockId`] (GPCLK0-2, PCM, PWM,
//! SMI, the PL011 reference clock, the Arasan EMMC clock);
//! [`ClockManager::enable`] checks their divider width and maximum output
//! frequency from this table. All others are read-only:
//! [`measured_rate`].
//!
//! The firmware binaries only write power-down and channel-disable
//! constants to these registers; the dividers are computed at run time, so
//! the 750 MHz of PLLD_PER does not appear in them.
//! `pll_channel_rate(PllChannel::DPer)` reads the actual rate.

use fugit::HertzU32;

mod cm_clock;
mod divisor;
mod gpclk;
mod manager;
mod pll;
#[cfg(test)]
mod tests;

#[allow(deprecated)]
pub use cm_clock::measured_core_clock;
pub use cm_clock::{CmClock, CmClockInfo, cm_clock_rate, core_clock, measured_rate};
pub use divisor::{compute_divisor, compute_divisor_for, output_hz};
pub use gpclk::{GpClock, GpClockOutput, GpClockPin, Gpclk0, Gpclk1, Gpclk2};
pub use manager::ClockManager;
pub use pll::{
    Pll, PllChannel, XOSC_HZ, pll_channel_rate, pll_channel_rate_from_reg, pll_rate,
    pll_rate_from_regs, source_rate,
};

const PASSWORD: u32 = 0x5A << 24;

const CTL_SRC_MASK: u32 = 0xF;
const CTL_ENAB: u32 = 1 << 4;
const CTL_KILL: u32 = 1 << 5;
const CTL_BUSY: u32 = 1 << 7;
const CTL_FLIP: u32 = 1 << 8;
const CTL_MASH_SHIFT: u32 = 9;

const DIVI_SHIFT: u32 = 12;
const DIVI_MAX: u32 = 0xFFF;
const DIVF_MAX: u32 = 0xFFF;
/// Fractional resolution of the divider.
pub const DIVF_SCALE: u32 = 4096;

/// Highest output frequency allowed with a MASH filter (datasheet 5.4).
pub const MASH_MAX_HZ: u32 = 25_000_000;

/// Polls of BUSY before giving up on a clean stop.
const BUSY_POLLS: u32 = 100_000;

/// Clock generator input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSource {
    /// Ground (clock stopped).
    Gnd,
    /// 54 MHz crystal oscillator.
    Oscillator,
    /// PLLA peripheral output.
    PllaPer,
    /// PLLC peripheral output.
    PllcPer,
    /// PLLD peripheral output (750 MHz with current firmware).
    PlldPer,
    /// HDMI auxiliary clock.
    HdmiAux,
}

impl ClockSource {
    /// The CTL SRC field value.
    pub const fn bits(self) -> u32 {
        match self {
            ClockSource::Gnd => 0,
            ClockSource::Oscillator => 1,
            ClockSource::PllaPer => 4,
            ClockSource::PllcPer => 5,
            ClockSource::PlldPer => 6,
            ClockSource::HdmiAux => 7,
        }
    }

    /// Decodes a SRC field value (test/debug sources map to `None`).
    pub const fn from_bits(bits: u32) -> Option<Self> {
        match bits & CTL_SRC_MASK {
            1 => Some(ClockSource::Oscillator),
            4 => Some(ClockSource::PllaPer),
            5 => Some(ClockSource::PllcPer),
            6 => Some(ClockSource::PlldPer),
            7 => Some(ClockSource::HdmiAux),
            0 | 8..=15 => Some(ClockSource::Gnd),
            _ => None,
        }
    }

    /// Rate where it is fixed on the BCM2711: 54 MHz for the oscillator,
    /// 750 MHz for PLLD_PER (as set by current firmware). `None` for the
    /// sources whose rate the firmware decides at runtime.
    pub const fn nominal_hz(self) -> Option<HertzU32> {
        match self {
            ClockSource::Oscillator => Some(HertzU32::from_raw(54_000_000)),
            ClockSource::PlldPer => Some(HertzU32::from_raw(750_000_000)),
            _ => None,
        }
    }
}

/// MASH noise-shaping filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mash {
    /// Integer division only (DIVF ignored), no jitter.
    Integer,
    /// 1-stage MASH (plain fractional divider).
    Stage1,
    /// 2-stage MASH.
    Stage2,
    /// 3-stage MASH.
    Stage3,
}

impl Mash {
    const fn bits(self) -> u32 {
        match self {
            Mash::Integer => 0,
            Mash::Stage1 => 1,
            Mash::Stage2 => 2,
            Mash::Stage3 => 3,
        }
    }

    const fn from_bits(bits: u32) -> Self {
        match bits & 3 {
            0 => Mash::Integer,
            1 => Mash::Stage1,
            2 => Mash::Stage2,
            _ => Mash::Stage3,
        }
    }

    /// Smallest DIVI the filter allows (datasheet table 96).
    pub const fn min_divi(self) -> u32 {
        match self {
            Mash::Integer => 1,
            Mash::Stage1 => 2,
            Mash::Stage2 => 3,
            Mash::Stage3 => 5,
        }
    }

    /// How far below DIVI the instantaneous divisor can drop.
    const fn max_spread_down(self) -> u32 {
        match self {
            Mash::Integer | Mash::Stage1 => 0,
            Mash::Stage2 => 1,
            Mash::Stage3 => 3,
        }
    }
}

/// A clock generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockId {
    /// GPCLK0 (GPIO4, 20, 32, 34).
    Gp0,
    /// GPCLK1 (GPIO5, 21, 42, 44).
    Gp1,
    /// GPCLK2 (GPIO6, 43).
    Gp2,
    /// PCM / I2S bit clock.
    Pcm,
    /// PWM0 and PWM1 clock.
    Pwm,
    /// SMI clock (4 + 8 bit divider, no MASH). `smi::Smi` derives its
    /// timing from it.
    Smi,
    /// PL011 reference clock of UART0 and UART2-5 (10 + 12 bit divider,
    /// no MASH, at most 100 MHz). The firmware sets it from
    /// `init_uart_clock`; a higher rate allows baud rates above 3 Mbaud
    /// (the PL011 needs 16 reference clocks per bit). Stop the UARTs and
    /// pass the new rate to `uart::Uart::new`.
    Uart,
    /// Arasan EMMC controller clock (4 + 8 bit divider, no MASH), the
    /// controller of the SDIO WiFi chip; the firmware sets it at boot.
    Emmc,
}

impl ClockId {
    /// Offset of the CTL register in the CM block (DIV follows at +4).
    pub const fn ctl_offset(self) -> usize {
        self.cm_clock().info().ctl
    }

    /// The generator in the full table.
    pub const fn cm_clock(self) -> CmClock {
        match self {
            ClockId::Gp0 => CmClock::Gp0,
            ClockId::Gp1 => CmClock::Gp1,
            ClockId::Gp2 => CmClock::Gp2,
            ClockId::Pcm => CmClock::Pcm,
            ClockId::Pwm => CmClock::Pwm,
            ClockId::Smi => CmClock::Smi,
            ClockId::Uart => CmClock::Uart,
            ClockId::Emmc => CmClock::Emmc,
        }
    }

    /// Whether the generator has a MASH filter (see the module docs).
    pub const fn supports_mash(self) -> bool {
        self.cm_clock().info().mash
    }

    const fn div_offset(self) -> usize {
        self.ctl_offset() + 4
    }
}

/// Clock configuration errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Target or source frequency is zero, or the source rate is unknown
    /// (use [`ClockManager::enable_from`] with the rate).
    BadFrequency,
    /// The divisor is below the MASH minimum or above 4095.
    DivisorOutOfRange,
    /// With this MASH setting the output would exceed 25 MHz at times.
    MashFrequencyTooHigh,
    /// The output would exceed the generator's maximum (firmware clock
    /// table, e.g. 125 MHz for GPCLK0-2, 100 MHz for PCM and PWM).
    FrequencyTooHigh,
    /// The generator has no MASH filter: use [`Mash::Integer`] or
    /// [`Mash::Stage1`].
    MashNotSupported,
    /// The generator did not stop (BUSY stayed set) and had to be killed;
    /// not returned by `enable`, which kills it, but by `disable` when even
    /// KILL did not help.
    Busy,
}

/// Former name of [`CmClock`] (read-only readout of firmware clocks).
#[deprecated(since = "0.2.0", note = "use `CmClock`")]
pub type FirmwareClock = CmClock;

/// Clocks owned by the VideoCore firmware, through the mailbox.
///
/// # Changing the core clock
///
/// The I2C, SPI, mini UART and SPI1 dividers divide the VPU core clock.
/// After [`set_core_clock`](firmware::set_core_clock), pass the new rate
/// ([`core_clock`]) to their `set_core_clock` methods
/// (`i2c::I2c`, `spi::Spi`, `aux::MiniUart`, `aux::AuxSpi`), between
/// transfers. `core_freq` in config.txt pins the clock at boot; the
/// firmware may still lower it when throttling.
///
/// The ARM clock is in [`crate::power`] (`set_arm_rate`, `Governor`).
///
/// The PLLs stay with the firmware: it re-programs them for its own clock
/// changes (core, V3D, HEVC, ISP all hang off PLLC/PLLA) and would undo or
/// collide with writes from the ARM.
pub mod firmware;

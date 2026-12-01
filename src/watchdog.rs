//! PM watchdog: timeout reset, software reset and power-off, and the reason
//! for the last reset.
//!
//! The watchdog counts down in ticks of 1/65536 s (20-bit counter, at most
//! about 16 s) and resets the chip when it reaches zero. Register layout
//! and sequences follow Linux' `bcm2835_wdt.c`; the PM block is not in the
//! BCM2711 datasheet. Field names are from Broadcom's generated BCM2708
//! register header `cpr_powman.h` (BSD-3-Clause, published with
//! rpi-open-firmware).
//!
//! The `rt` runtime stops the watchdog in `_start` (PM_RSTC =
//! 0x5A000102, the register's reset value); the PM_RSTC value found at
//! entry is in `rt::boot_pm_rstc()` / `rt::boot_reset_config()`.
//!
//! # Reset control and status registers
//!
//! PM_RSTC holds six 2-bit fields ([`ResetConfig`]): DRCFG (1:0), WRCFG
//! (5:4), SRCFG (9:8), QRCFG (13:12), FRCFG (17:16), HRCFG (21:20). PM_RSTS
//! has a "had reset" flag for each combination of the sources D, W, S and
//! the types Q, F, H (HADDRQ .. HADSRH, bits 0-10) plus HADPOR (12).
//!
//! Documented by Linux are only WRCFG (W = watchdog; 2 = full reset, used
//! to arm it) and the value 0x102 (written to disarm it). The rest is
//! *inferred* from the naming and from what the firmware writes: DRCFG,
//! WRCFG and SRCFG select what a reset from source D, W or S does
//! ([`ResetAction`]: 1 = quick, 2 = full, 3 = hard, matching the Q/F/H
//! suffixes of the PM_RSTS flags), QRCFG, FRCFG and HRCFG configure the
//! three reset types. What sources D and S are is not known.
//!
//! The partition number of [`Watchdog::reset`] is stored in the even
//! PM_RSTS bits 0-10, i.e. in the Q and H flags. Only the F flags (bits 1,
//! 5, 9) and HADPOR are reliable reset reasons, which is what
//! [`ResetReason`] uses; the firmware's own watchdog driver tests HADWRF
//! as well.
//!
//! # What the VideoCore firmware does with it
//!
//! Observed in `start4.elf` and the EEPROM bootloader (firmware of
//! 2026-11; register-level facts only):
//!
//! - The bootloader's boot watchdog (`BOOT_WATCHDOG_TIMEOUT`) loads
//!   PM_WDOG from a deadline in 16 µs steps and writes PM_RSTC =
//!   0x5A000020 (WRCFG = full, all other fields 0).
//! - `start4.elf`'s watchdog driver ("resetctrl") initialises PM_RSTC to
//!   WRCFG = 0, SRCFG = 2, DRCFG = 2 and, if HADWRF is set, clears the
//!   PM_RSTS flags (keeping or clearing the partition). The program
//!   therefore usually does not see a watchdog reset reason;
//!   `vcgencmd get_rsts` (Linux) reports the value from boot.
//! - Its voltage-regulator ("power") setup sets QRCFG = 3. Together this
//!   gives PM_RSTC = 0x3202 at the hand-over to the ARM.
//! - Around some operations it pauses the watchdog (saves PM_RSTC without
//!   WRCFG and PM_RSTS, writes PM_RSTC = 0x102, PM_RSTS = 0x1000, PM_WDOG =
//!   0) and restores it afterwards; `kernel_watchdog_timeout` arms it with
//!   PM_WDOG = timeout and WRCFG = full, as Linux does.
//!
//! Left at 0x3202, PM_RSTC can let the chip reset about a second after the
//! ARM starts; `_start` writes 0x102 to prevent that. That write changes
//! only SRCFG (2 → 1) and QRCFG (3 → 0), and WRCFG is 0 already, so such a
//! reset comes from source S or depends on the QRCFG setting, not from the
//! watchdog countdown. Which of the two is not known.
//!
//! # Interaction with the boot firmware
//!
//! From the official Raspberry Pi documentation (`eeprom-bootloader.adoc`,
//! `config_txt/boot.adoc`, `bootflow-eeprom.adoc`):
//!
//! - `BOOT_WATCHDOG_TIMEOUT` (EEPROM config, seconds) arms this watchdog
//!   while the bootloader runs; it is cancelled when the ARM starts, so it
//!   never reaches the program. `BOOT_WATCHDOG_PARTITION` selects the
//!   partition booted after it fires.
//! - `kernel_watchdog_timeout` (config.txt, seconds) arms it and *hands it
//!   over* to the program (for Linux: systemd's `watchdog.open_timeout`),
//!   with `kernel_watchdog_partition` as the partition booted if it fires.
//!   The `rt` runtime stops it in `_start`; to keep that protection, call
//!   [`Watchdog::start`] early in `main`.
//! - The partition written by [`Watchdog::reset`] (6 bits in PM_RSTS) is
//!   what the bootloader boots next. Numbers above 31 need not exist: the
//!   bootloader config can match them with a `[partition=N]` filter and
//!   remap them (`PARTITION=`), e.g. "the watchdog fired, boot the rescue
//!   partition".
//! - Partition 63 means halt ([`Watchdog::halt`]): the bootloader checks
//!   PM_RSTS first and, depending on `POWER_OFF_ON_HALT` and
//!   `WAKE_ON_GPIO`, powers the board off through the PMIC or waits for
//!   GPIO3 to go low.
//! - `tryboot` (load `tryboot.txt` instead of `config.txt` once) is not a
//!   PM_RSTS bit but a firmware reboot flag: `mailbox::set_reboot_flags`,
//!   then [`Watchdog::reset`].
//!
//! ```no_run
//! # use bcm2711_hal::{pac::Peripherals, watchdog::Watchdog};
//! # use bcm2711_hal::fugit::ExtU32;
//! let p = Peripherals::take().unwrap();
//! let mut wd = Watchdog::new(p.PM);
//! wd.start(2000.millis()).unwrap();
//! loop {
//!     // ... work ...
//!     wd.feed();
//! }
//! ```

use crate::pac::{Mmio, PM, Peripheral};
use fugit::MillisDurationU32;

const PM_RSTC: usize = 0x1C;
const PM_RSTS: usize = 0x20;
const PM_WDOG: usize = 0x24;

const PASSWORD: u32 = 0x5A00_0000;
const WDOG_TIME_SET: u32 = 0x000F_FFFF;
const RSTC_WRCFG_CLR: u32 = 0xFFFF_FFCF;
const RSTC_WRCFG_FULL_RESET: u32 = 0x0000_0020;
const RSTC_RESET: u32 = 0x0000_0102;
const RSTS_PARTITION_CLR: u32 = 0xFFFF_FAAA;

const RSTS_HADDRQ: u32 = 1 << 0;
const RSTS_HADDRF: u32 = 1 << 1;
const RSTS_HADDRH: u32 = 1 << 2;
const RSTS_HADWRQ: u32 = 1 << 4;
const RSTS_HADWRF: u32 = 1 << 5;
const RSTS_HADWRH: u32 = 1 << 6;
const RSTS_HADSRQ: u32 = 1 << 8;
const RSTS_HADSRF: u32 = 1 << 9;
const RSTS_HADSRH: u32 = 1 << 10;
const RSTS_HADPOR: u32 = 1 << 12;

/// Watchdog ticks per second.
pub const TICKS_PER_SECOND: u32 = 65_536;

/// Longest timeout: 0xFFFFF ticks, about 15.99 s.
pub const MAX_TIMEOUT_MS: u32 = (WDOG_TIME_SET as u64 * 1000 / TICKS_PER_SECOND as u64) as u32;

/// The partition number Linux and the firmware use to mean "halt" (power
/// off rather than reboot).
pub const HALT_PARTITION: u8 = 63;

/// Errors of [`Watchdog::start`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The timeout is zero or longer than [`MAX_TIMEOUT_MS`].
    TimeoutOutOfRange,
}

/// Converts milliseconds to watchdog ticks (rounded down, at least 1).
pub const fn ms_to_ticks(ms: u32) -> u32 {
    let t = (ms as u64 * TICKS_PER_SECOND as u64 / 1000) as u32;
    if t == 0 { 1 } else { t }
}

/// Converts watchdog ticks to milliseconds (rounded down).
pub const fn ticks_to_ms(ticks: u32) -> u32 {
    (ticks as u64 * 1000 / TICKS_PER_SECOND as u64) as u32
}

/// Spreads a 6-bit partition number over the even PM_RSTS bits (0, 2, .. 10),
/// as Linux' `bcm2835_restart` does.
pub const fn partition_bits(partition: u8) -> u32 {
    let p = partition as u32 & 0x3F;
    (p & 1) | (p & 2) << 1 | (p & 4) << 2 | (p & 8) << 3 | (p & 16) << 4 | (p & 32) << 5
}

/// What a reset from one source does (DRCFG / WRCFG / SRCFG values).
///
/// Only `Full` (2, for WRCFG) is documented by Linux; the other meanings
/// are inferred from the Q/F/H suffixes of the PM_RSTS flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ResetAction {
    /// The source does not reset the chip.
    None = 0,
    /// Quick reset (inferred).
    Quick = 1,
    /// Full reset.
    Full = 2,
    /// Hard reset (inferred).
    Hard = 3,
}

impl ResetAction {
    const fn from_bits(v: u32) -> Self {
        match v & 3 {
            0 => ResetAction::None,
            1 => ResetAction::Quick,
            2 => ResetAction::Full,
            _ => ResetAction::Hard,
        }
    }
}

/// Decoded PM_RSTC (see the [module docs](self#reset-control-and-status-registers)).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetConfig(pub u32);

impl ResetConfig {
    /// The register's reset value, written by `rt` and [`Watchdog::stop`]:
    /// D → full, S → quick, watchdog off.
    pub const RESET_VALUE: Self = Self(RSTC_RESET);

    /// Valid bits (Broadcom `PM_RSTC_MASK`).
    pub const MASK: u32 = 0x0033_3333;

    /// Builds a value from the three source actions and the three 2-bit
    /// type fields.
    pub const fn new(d: ResetAction, w: ResetAction, s: ResetAction, q: u8, f: u8, h: u8) -> Self {
        Self(
            (d as u32)
                | (w as u32) << 4
                | (s as u32) << 8
                | (q as u32 & 3) << 12
                | (f as u32 & 3) << 16
                | (h as u32 & 3) << 20,
        )
    }

    /// DRCFG: what a reset from source D does.
    pub const fn d(self) -> ResetAction {
        ResetAction::from_bits(self.0)
    }

    /// WRCFG: what the watchdog does when it expires.
    pub const fn watchdog(self) -> ResetAction {
        ResetAction::from_bits(self.0 >> 4)
    }

    /// SRCFG: what a reset from source S does.
    pub const fn s(self) -> ResetAction {
        ResetAction::from_bits(self.0 >> 8)
    }

    /// QRCFG (meaning unknown; the firmware sets 3).
    pub const fn qrcfg(self) -> u8 {
        ((self.0 >> 12) & 3) as u8
    }

    /// FRCFG (meaning unknown).
    pub const fn frcfg(self) -> u8 {
        ((self.0 >> 16) & 3) as u8
    }

    /// HRCFG (meaning unknown).
    pub const fn hrcfg(self) -> u8 {
        ((self.0 >> 20) & 3) as u8
    }

    /// Whether the watchdog would reset the chip when it expires.
    pub const fn watchdog_armed(self) -> bool {
        !matches!(self.watchdog(), ResetAction::None)
    }
}

/// What caused the last reset, decoded from PM_RSTS.
///
/// The Q and H flags share their bits with the partition number (see the
/// [module docs](self#reset-control-and-status-registers)), so the
/// accessors below use only the F flags and HADPOR. Note that the firmware
/// clears the watchdog flags before the ARM starts (see the module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetReason(pub u32);

impl ResetReason {
    /// Power-on reset (HADPOR).
    pub fn power_on(self) -> bool {
        self.0 & RSTS_HADPOR != 0
    }

    /// Full reset by the watchdog (HADWRF): an expired watchdog or
    /// [`Watchdog::reset`].
    pub fn watchdog(self) -> bool {
        self.0 & RSTS_HADWRF != 0
    }

    /// Full reset from source D (HADDRF; source not documented, Linux-era
    /// code calls it the debugger).
    pub fn debugger(self) -> bool {
        self.0 & RSTS_HADDRF != 0
    }

    /// Full reset from source S (HADSRF; source not documented).
    pub fn software(self) -> bool {
        self.0 & RSTS_HADSRF != 0
    }

    /// All eleven "had reset" flags as `[D, W, S]` × `[Q, F, H]`. The Q and
    /// H entries are also partition bits.
    pub fn flags(self) -> [[bool; 3]; 3] {
        let f = |b: u32| self.0 & b != 0;
        [
            [f(RSTS_HADDRQ), f(RSTS_HADDRF), f(RSTS_HADDRH)],
            [f(RSTS_HADWRQ), f(RSTS_HADWRF), f(RSTS_HADWRH)],
            [f(RSTS_HADSRQ), f(RSTS_HADSRF), f(RSTS_HADSRH)],
        ]
    }

    /// The partition number left by the last reset (63 = halt).
    pub fn partition(self) -> u8 {
        let v = self.0;
        ((v & 1) | (v >> 1) & 2 | (v >> 2) & 4 | (v >> 3) & 8 | (v >> 4) & 16 | (v >> 5) & 32) as u8
    }

    /// Short description.
    pub fn as_str(self) -> &'static str {
        if self.watchdog() {
            "watchdog"
        } else if self.software() {
            "software"
        } else if self.debugger() {
            "debugger"
        } else if self.power_on() {
            "power-on"
        } else {
            "unknown"
        }
    }
}

/// The PM watchdog.
#[derive(Debug)]
pub struct Watchdog {
    pm: PM,
    regs: Mmio,
    reload: u32,
}

impl Watchdog {
    /// Takes the PM block. Does not change the watchdog state.
    pub fn new(pm: PM) -> Self {
        Self {
            pm,
            regs: PM::regs(),
            reload: 0,
        }
    }

    /// The PM block, e.g. for `gpio::set_pads`.
    pub fn pm(&self) -> &PM {
        &self.pm
    }

    /// Arms the watchdog: the chip resets unless [`Self::feed`] is called
    /// within `timeout`.
    pub fn start(&mut self, timeout: MillisDurationU32) -> Result<(), Error> {
        let ms = timeout.to_millis();
        if ms == 0 || ms > MAX_TIMEOUT_MS {
            return Err(Error::TimeoutOutOfRange);
        }
        self.reload = ms_to_ticks(ms);
        self.arm(self.reload);
        Ok(())
    }

    fn arm(&mut self, ticks: u32) {
        let r = self.regs;
        critical_section::with(|_| {
            r.write(PM_WDOG, PASSWORD | (ticks & WDOG_TIME_SET));
            let rstc = r.read(PM_RSTC) & RSTC_WRCFG_CLR;
            r.write(PM_RSTC, PASSWORD | rstc | RSTC_WRCFG_FULL_RESET);
        });
    }

    /// Reloads the countdown with the timeout given to [`Self::start`].
    pub fn feed(&mut self) {
        if self.reload != 0 {
            self.regs
                .write(PM_WDOG, PASSWORD | (self.reload & WDOG_TIME_SET));
        }
    }

    /// Disarms the watchdog.
    pub fn stop(&mut self) {
        self.regs.write(PM_RSTC, PASSWORD | RSTC_RESET);
        self.reload = 0;
    }

    /// Whether a reset is armed (WRCFG not 0).
    pub fn is_running(&self) -> bool {
        self.reset_config().watchdog_armed()
    }

    /// Current PM_RSTC.
    pub fn reset_config(&self) -> ResetConfig {
        ResetConfig(self.regs.read(PM_RSTC) & ResetConfig::MASK)
    }

    /// Time until the reset.
    pub fn time_left(&self) -> MillisDurationU32 {
        MillisDurationU32::millis(ticks_to_ms(self.regs.read(PM_WDOG) & WDOG_TIME_SET))
    }

    /// The PM_RSTS register now. The firmware clears it before the ARM
    /// starts, so for the reason of the last reset use
    /// `update::boot_state()` and
    /// [`BootState::reset_reason`](crate::update::BootState::reset_reason),
    /// which hold the value the bootloader saw.
    pub fn reset_reason(&self) -> ResetReason {
        ResetReason(self.regs.read(PM_RSTS))
    }

    /// Resets the chip now (full reset after ~150 µs). With `partition`,
    /// the firmware boots from that partition (as `reboot N` on Linux).
    pub fn reset(&mut self, partition: Option<u8>) -> ! {
        let r = self.regs;
        if let Some(p) = partition {
            let rsts = r.read(PM_RSTS) & RSTS_PARTITION_CLR;
            r.write(PM_RSTS, PASSWORD | rsts | partition_bits(p));
        }
        self.arm(10);
        loop {
            crate::arch::wfe();
        }
    }

    /// "Powers off": resets into partition 63, which the firmware treats as
    /// halt and stays in a low-power state (as Linux' `bcm2835_power_off`).
    pub fn halt(&mut self) -> ! {
        self.reset(Some(HALT_PARTITION))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks() {
        assert_eq!(ms_to_ticks(1000), 65_536);
        assert_eq!(ms_to_ticks(0), 1);
        assert_eq!(ticks_to_ms(65_536), 1000);
        assert_eq!(MAX_TIMEOUT_MS, 15_999);
        assert!(ms_to_ticks(MAX_TIMEOUT_MS) <= WDOG_TIME_SET);
    }

    #[test]
    fn reset_config() {
        let c = ResetConfig(0x3202);
        assert_eq!(c.d(), ResetAction::Full);
        assert_eq!(c.s(), ResetAction::Full);
        assert_eq!(c.watchdog(), ResetAction::None);
        assert_eq!(c.qrcfg(), 3);
        assert!(!c.watchdog_armed());
        assert_eq!(ResetConfig::RESET_VALUE.s(), ResetAction::Quick);
        assert_eq!(
            ResetConfig::new(
                ResetAction::Full,
                ResetAction::None,
                ResetAction::Full,
                3,
                0,
                0
            ),
            c
        );
        assert_eq!(
            ResetConfig(RSTC_WRCFG_FULL_RESET).watchdog(),
            ResetAction::Full
        );
        assert_eq!(c.0 & !ResetConfig::MASK, 0);
    }

    #[test]
    fn reason_ignores_partition_bits() {
        let r = ResetReason(partition_bits(HALT_PARTITION));
        assert!(!r.watchdog() && !r.software() && !r.debugger());
        assert_eq!(r.partition(), 63);
        assert!(ResetReason(RSTS_HADWRF).watchdog());
    }

    #[test]
    fn partitions() {
        assert_eq!(partition_bits(63), 0x555);
        assert_eq!(partition_bits(1), 1);
        assert_eq!(partition_bits(2), 4);
        for p in 0..64 {
            assert_eq!(ResetReason(partition_bits(p)).partition(), p);
            assert_eq!(partition_bits(p) & !RSTS_PARTITION_CLR, partition_bits(p));
        }
    }
}

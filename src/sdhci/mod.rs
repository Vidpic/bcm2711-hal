//! SD card and eMMC on the SDHCI host controllers EMMC2 and EMMC.
//!
//! | Instance | Controller | Connected to |
//! |---|---|---|
//! | [`pac::EMMC2`] | SDHCI 3.0 ("brcm,bcm2711-emmc2", Linux `sdhci-iproc`) | Pi 4B / Pi 400: the SD card slot; CM4: the on-module eMMC (8-bit); CM4 Lite: the carrier's SD slot. Dedicated pins, no GPIO muxing. |
//! | [`pac::EMMC`] | Arasan SDHCI ("emmc1", "brcm,bcm2835-sdhci") | Pi 4B: the SDIO WiFi chip on GPIO34-39 (ALT3). Can be routed to GPIO22-27 (ALT3) for an external card. |
//!
//! ```no_run
//! # use bcm2711_hal::{pac::Peripherals, sdhci::{Sdhci, Config}};
//! let p = Peripherals::take().unwrap();
//! let mut sd = Sdhci::new(p.EMMC2, Config::default()).unwrap();
//! let card = sd.init_card().unwrap();
//! let mut block = [[0u8; 512]; 1];
//! sd.read_blocks(0, &mut block).unwrap();
//! ```
//!
//! # What is supported
//!
//! - SD v1.x/v2+ cards: SDSC, SDHC, SDXC (CMD8, ACMD41 with HCS), 4-bit
//!   bus (ACMD6) and high speed (CMD6, 50 MHz) when the card supports them.
//! - MMC / eMMC: CMD1 with sector mode, EXT_CSD sector count, 4- or 8-bit
//!   bus and high speed (26/52 MHz) through CMD6 SWITCH.
//! - Single- and multi-block read and write by PIO through the buffer data
//!   port, with auto-CMD12 (Linux sets `SDHCI_QUIRK_MULTIBLOCK_READ_ACMD12`
//!   for the BCM2711).
//! - `embedded-sdmmc` feature: `SdhciBlockDevice` implements
//!   `embedded_sdmmc::BlockDevice`, so FAT file systems can be read and
//!   written.
//!
//! Not supported: UHS-I (1.8 V signalling, SDR50/SDR104/DDR50, tuning),
//! HS200/HS400, SDIO cards (the WiFi chip), SDMA/ADMA2 (the controllers can
//! DMA; this driver uses PIO, which tops out at a few MB/s), card detect
//! interrupts.
//!
//! # Quirks handled
//!
//! Both controllers only accept 32-bit register accesses (Linux
//! `sdhci_iproc_32only_ops` for both `bcm2835_data` and `bcm2711_data`;
//! BCM2835 datasheet, EMMC chapter), so 8/16-bit registers are written by
//! read-modify-write of the containing word, and block size/count and
//! transfer mode/command are composed and written as whole words, the way
//! Linux shadows them. The Arasan loses writes that come within two SD
//! clocks of each other (U-Boot `bcm2835_sdhci.c`, Linux `sdhci-iproc.c`),
//! so every register write except to the data port waits since the last
//! one: 6 µs (two ticks at 400 kHz, as U-Boot) while the clock is at or
//! below 400 kHz, otherwise two SD clocks, at least 1 µs.
//!
//! The BCM2711 EMMC2 hangs when the bus clock is far below the core clock,
//! so its minimum clock is 200 kHz (Linux
//! `sdhci_iproc_bcm2711_get_min_clock`); card identification runs at
//! 400 kHz. The Arasan must not get the high-speed bit in HOST_CONTROL
//! (`SDHCI_QUIRK_NO_HISPD_BIT`); it still clocks at 50 MHz. (The bit does
//! exist in the hardware, `EMMC_CONTROL0_HCTL_HS_EN` in Broadcom's
//! `emmc.h`; Linux and U-Boot leave it clear, and so does this driver.)
//! R1b busy waits accept either TRANSFER_COMPLETE or DAT0 released (U-Boot
//! `SDHCI_QUIRK_BROKEN_R1B`). On the Arasan, a 1 ms pause follows every
//! command (U-Boot `SDHCI_QUIRK_WAIT_SEND_CMD`).
//!
//! The power control register is never written with 0 (power off) during
//! a reset, and the BCM2711's EMMC2 is driven without 1.8 V/UHS modes:
//! NetBSD's `bcm2838_emmc2_acpi.c` sets the same constraints
//! (`SDHC_FLAG_32BIT_ACCESS | SDHC_FLAG_NO_PWR0 | SDHC_FLAG_NO_1_8_V`, "the
//! controller doesn't honour standard SDHCI voltage registers"). The data
//! timeout counter is set to its maximum (0xE), as FreeBSD's
//! `SDHCI_QUIRK_BROKEN_TIMEOUT_VAL` for the Arasan.
//!
//! The base clock comes from the firmware (`mailbox::Clock::Emmc2` /
//! `Clock::Emmc`, as U-Boot's `bcm2835_get_mmc_clock`); the capabilities
//! register of the Arasan reports none.
//!
//! # Power and card detect
//!
//! On the Pi 4B and CM4, VDD of the card comes from a regulator enabled by
//! firmware expander GPIO 6 (`sd_vcc_reg`) and the I/O voltage is selected
//! by expander GPIO 4 (`sd_io_1v8_reg`, low = 3.3 V) — see the Linux device
//! trees. The firmware leaves the card powered at 3.3 V after booting, which
//! is all default and high speed need. VDD is never touched; the I/O line
//! is forced to 3.3 V before identification unless
//! [`Config::select_3v3_io`] is off (in case an earlier UHS-I session left
//! 1.8 V, as Circle guards against too).
//! Both device trees mark card detect as broken (`broken-cd`), so
//! [`Config::check_card_detect`] is off by default and the presence of a
//! card is only found out by CMD8/ACMD41/CMD1.
//!
//! EMMC and EMMC2 share VC IRQ 62 (GIC SPI 158); this driver polls.

use crate::mailbox::{self, Clock};
use crate::pac::{self, Peripheral};
use crate::typelevel::Sealed;
use fugit::HertzU32;

#[cfg(feature = "embedded-sdmmc")]
mod block_device;
mod block_io;
mod card;
mod host;
mod init;
mod regs;

#[cfg(test)]
mod tests;

#[cfg(feature = "embedded-sdmmc")]
pub use block_device::SdhciBlockDevice;
pub use card::{CardInfo, CardKind, Cid, csd_capacity_blocks, r2_to_u128};
pub use host::Sdhci;
pub use regs::{BLOCK_LEN, clock_divider};

/// An SDHCI controller instance.
pub trait SdhciInstance: Peripheral + Sealed {
    /// Arasan core of the BCM2835 lineage (EMMC): no high-speed bit, extra
    /// pause after commands.
    const ARASAN: bool;
    /// Firmware clock feeding the controller.
    const CLOCK: Clock;
    /// Lowest SD clock the controller tolerates.
    const MIN_CLOCK_HZ: u32;
    /// Widest bus the instance can drive.
    const MAX_BUS_WIDTH: BusWidth;
    /// Firmware expander line that switches the slot's I/O voltage, if
    /// any (line 4, `vdd-sd-io` in the Pi 4B / CM4 device trees).
    const IO_VOLTAGE_EXPANDER_LINE: Option<u32>;
}

impl Sealed for pac::EMMC2 {}
impl SdhciInstance for pac::EMMC2 {
    const ARASAN: bool = false;
    const CLOCK: Clock = Clock::Emmc2;
    const MIN_CLOCK_HZ: u32 = 200_000;
    const MAX_BUS_WIDTH: BusWidth = BusWidth::Eight;
    const IO_VOLTAGE_EXPANDER_LINE: Option<u32> = Some(4);
}

impl Sealed for pac::EMMC {}
impl SdhciInstance for pac::EMMC {
    const ARASAN: bool = true;
    const CLOCK: Clock = Clock::Emmc;
    const MIN_CLOCK_HZ: u32 = 100_000;
    const MAX_BUS_WIDTH: BusWidth = BusWidth::Four;
    const IO_VOLTAGE_EXPANDER_LINE: Option<u32> = None;
}

/// Data bus width.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusWidth {
    /// DAT0 only.
    One,
    /// DAT0-3.
    Four,
    /// DAT0-7 (eMMC only).
    Eight,
}

impl BusWidth {
    /// Number of data lines.
    pub const fn lines(self) -> u8 {
        match self {
            BusWidth::One => 1,
            BusWidth::Four => 4,
            BusWidth::Eight => 8,
        }
    }
}

/// Host configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Upper limit of the bus clock after identification.
    pub max_frequency: HertzU32,
    /// Widest bus to use (also limited by the card and the instance; the
    /// CM4 eMMC is wired 8-bit, SD cards at most 4-bit).
    pub max_bus_width: BusWidth,
    /// Switch to high speed (SD 50 MHz, MMC 52 MHz) if the card can.
    pub high_speed: bool,
    /// Base clock of the controller; `None` asks the firmware.
    pub base_clock: Option<HertzU32>,
    /// Fail [`Sdhci::init_card`] early if the card-detect bit says no
    /// card. Off by default: the Pi 4B / CM4 device trees mark card detect
    /// as broken.
    pub check_card_detect: bool,
    /// Before identification, select 3.3 V card I/O through the firmware
    /// expander line that drives the SD I/O regulator (`vdd-sd-io`, line
    /// 4 on the Pi 4B and CM4; 1 = 1.8 V in the Linux device trees) and
    /// wait 5 ms. Only used on EMMC2. Protects against a 1.8 V setting left
    /// by an earlier UHS-I session (e.g. a warm reboot from Linux); Circle
    /// does the same unconditionally on the Pi 4. Default: on.
    pub select_3v3_io: bool,
}

impl Default for Config {
    /// 50 MHz, 8-bit (as far as possible), high speed, firmware base
    /// clock, no card-detect check, 3.3 V I/O selected.
    fn default() -> Self {
        Self {
            max_frequency: HertzU32::from_raw(50_000_000),
            max_bus_width: BusWidth::Eight,
            high_speed: true,
            base_clock: None,
            check_card_detect: false,
            select_3v3_io: true,
        }
    }
}

/// Errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// No usable base clock (firmware query failed and capabilities show
    /// none).
    NoBaseClock,
    /// The software reset did not complete.
    ResetTimeout,
    /// The internal clock did not become stable.
    ClockTimeout,
    /// The command or data lines stayed busy before a command.
    Busy,
    /// The card-detect bit reports no card (only with
    /// [`Config::check_card_detect`]).
    NoCard,
    /// No card answered (command timeout during identification).
    NoResponse,
    /// The card does not accept 2.7-3.6 V.
    VoltageMismatch,
    /// The card did not finish power-up (OCR busy) within 1 s.
    InitTimeout,
    /// Command timeout (CMD line).
    CommandTimeout(u8),
    /// Command CRC error.
    CommandCrc(u8),
    /// Command end bit error.
    CommandEndBit(u8),
    /// Command index mismatch in the response.
    CommandIndex(u8),
    /// Data timeout.
    DataTimeout,
    /// Data CRC error.
    DataCrc,
    /// Data end bit error.
    DataEndBit,
    /// Current limit error.
    CurrentLimit,
    /// Auto-CMD12 failed.
    AutoCmd12,
    /// Another error interrupt (raw INT_STATUS).
    Controller(u32),
    /// The controller did not signal completion in time (software timeout).
    Timeout,
    /// The card reported an error in its status (R1).
    CardStatus(u32),
    /// The card rejected a SWITCH (bus width / timing).
    SwitchFailed,
    /// [`Sdhci::init_card`] has not succeeded yet.
    NoCardInitialized,
    /// The block range lies beyond the card or does not fit its addressing.
    OutOfRange,
    /// The card's write-protect switch is set.
    WriteProtected,
    /// Setting the I/O voltage through the firmware failed.
    Mailbox(mailbox::Error),
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
    }
}

impl core::error::Error for Error {}

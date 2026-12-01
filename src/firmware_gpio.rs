//! GPIO lines owned by the VideoCore firmware, driven through the mailbox.
//!
//! The Pi 4B, Pi 400 and CM4 have an I2C GPIO expander behind the
//! firmware; its eight lines appear as firmware GPIOs 128-135 (Linux
//! `gpio-raspberrypi-exp.c`, `RPI_EXP_GPIO_BASE`). Their use is fixed by
//! the board ([`pi4b`], [`pi400`], [`cm4`]; names from the device trees'
//! `gpio-line-names`).
//!
//! [`FirmwareGpio::line`] looks a line up by name for the board the
//! program runs on, so the same code works on every board that has it:
//!
//! ```no_run
//! # use bcm2711_hal::firmware_gpio::{ExpanderLine, FirmwareGpio};
//! # use bcm2711_hal::mailbox;
//! # use embedded_hal::digital::OutputPin;
//! let board = mailbox::board().unwrap();
//! // The power LED is active low ("PWR_LED_OFF") on all three boards.
//! if let Some(mut led_off) = FirmwareGpio::line(board, ExpanderLine::PwrLedOff) {
//!     led_off.set_high().unwrap(); // LED off
//! }
//! ```
//!
//! Each access is a mailbox round trip (tens of microseconds), so these
//! are for slow control lines, not bit-banging.

use crate::mailbox::{self, Board, GpioConfig};

/// Firmware GPIO number of expander line 0.
pub const EXPANDER_BASE: u32 = 128;
/// Number of expander lines.
pub const EXPANDER_LINES: u32 = 8;

/// Expander lines of the Raspberry Pi 4 Model B (`bcm2711-rpi-4-b.dts`).
pub mod pi4b {
    /// Bluetooth enable.
    pub const BT_ON: u32 = 0;
    /// WiFi enable.
    pub const WL_ON: u32 = 1;
    /// Power LED, active low: high = LED off.
    pub const PWR_LED_OFF: u32 = 2;
    /// Global reset.
    pub const GLOBAL_RESET: u32 = 3;
    /// SD card I/O voltage select (high = 1.8 V).
    pub const VDD_SD_IO_SEL: u32 = 4;
    /// Camera power / enable.
    pub const CAM_GPIO: u32 = 5;
    /// SD card power enable.
    pub const SD_PWR_ON: u32 = 6;
    /// SD card over-current, active low (input).
    pub const SD_OC_N: u32 = 7;
}

/// Expander lines of the Raspberry Pi 400 (`bcm2711-rpi-400.dts`).
pub mod pi400 {
    /// Bluetooth enable.
    pub const BT_ON: u32 = 0;
    /// WiFi enable.
    pub const WL_ON: u32 = 1;
    /// Power LED, active low: high = LED off.
    pub const PWR_LED_OFF: u32 = 2;
    /// Global reset.
    pub const GLOBAL_RESET: u32 = 3;
    /// SD card I/O voltage select (high = 1.8 V).
    pub const VDD_SD_IO_SEL: u32 = 4;
    /// Global shutdown.
    pub const GLOBAL_SHUTDOWN: u32 = 5;
    /// SD card power enable.
    pub const SD_PWR_ON: u32 = 6;
    /// Shutdown request.
    pub const SHUTDOWN_REQUEST: u32 = 7;
}

/// Expander lines of the Compute Module 4 (`bcm2711-rpi-cm4.dts`).
pub mod cm4 {
    /// Bluetooth enable.
    pub const BT_ON: u32 = 0;
    /// WiFi enable.
    pub const WL_ON: u32 = 1;
    /// Power LED, active low: high = LED off.
    pub const PWR_LED_OFF: u32 = 2;
    /// Antenna select 1 (high = internal antenna, as the device tree hogs it).
    pub const ANT1: u32 = 3;
    /// SD card I/O voltage select (high = 1.8 V).
    pub const VDD_SD_IO_SEL: u32 = 4;
    /// Camera power / enable.
    pub const CAM_GPIO: u32 = 5;
    /// SD card power enable (CM4 Lite).
    pub const SD_PWR_ON: u32 = 6;
    /// Antenna select 2.
    pub const ANT2: u32 = 7;
}

/// An expander line by function, for [`FirmwareGpio::line`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ExpanderLine {
    /// Bluetooth enable (Pi 4B, Pi 400, CM4).
    BtOn,
    /// WiFi enable (Pi 4B, Pi 400, CM4).
    WlOn,
    /// Power LED, active low (Pi 4B, Pi 400, CM4).
    PwrLedOff,
    /// SD card I/O voltage select, high = 1.8 V (Pi 4B, Pi 400, CM4).
    VddSdIoSel,
    /// SD card power enable (Pi 4B, Pi 400, CM4 Lite).
    SdPwrOn,
    /// Global reset (Pi 4B, Pi 400).
    GlobalReset,
    /// Camera power / enable (Pi 4B, CM4).
    CamGpio,
    /// SD card over-current, active low (Pi 4B).
    SdOcN,
    /// Global shutdown (Pi 400).
    GlobalShutdown,
    /// Shutdown request (Pi 400).
    ShutdownRequest,
    /// Antenna select 1 (CM4).
    Ant1,
    /// Antenna select 2 (CM4).
    Ant2,
}

impl ExpanderLine {
    /// Expander line number (0-7) of this function on `board`, `None`
    /// where the board does not have it. The CM4S has no expander.
    pub const fn number(self, board: Board) -> Option<u32> {
        use ExpanderLine::*;
        Some(match (board, self) {
            (Board::Pi4B | Board::Pi400 | Board::Cm4, BtOn) => 0,
            (Board::Pi4B | Board::Pi400 | Board::Cm4, WlOn) => 1,
            (Board::Pi4B | Board::Pi400 | Board::Cm4, PwrLedOff) => 2,
            (Board::Pi4B | Board::Pi400 | Board::Cm4, VddSdIoSel) => 4,
            (Board::Pi4B | Board::Pi400 | Board::Cm4, SdPwrOn) => 6,
            (Board::Pi4B | Board::Pi400, GlobalReset) => 3,
            (Board::Pi4B | Board::Cm4, CamGpio) => 5,
            (Board::Pi4B, SdOcN) => 7,
            (Board::Pi400, GlobalShutdown) => 5,
            (Board::Pi400, ShutdownRequest) => 7,
            (Board::Cm4, Ant1) => 3,
            (Board::Cm4, Ant2) => 7,
            _ => return None,
        })
    }
}

/// Errors of a firmware GPIO, wrapping the mailbox error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Error(pub mailbox::Error);

impl From<mailbox::Error> for Error {
    fn from(e: mailbox::Error) -> Self {
        Self(e)
    }
}

impl embedded_hal::digital::Error for Error {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

/// Pull resistor of a firmware GPIO input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pull {
    /// No termination.
    None,
    /// Pull-up.
    Up,
    /// Pull-down.
    Down,
}

/// A firmware GPIO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FirmwareGpio {
    gpio: u32,
}

impl FirmwareGpio {
    /// Expander line `line` (0-7, see [`pi4b`] / [`pi400`] / [`cm4`]).
    ///
    /// Several handles for one line are allowed but interfere like any two
    /// users of one pin.
    pub fn expander(line: u32) -> Self {
        assert!(line < EXPANDER_LINES, "expander line {line} out of range");
        Self {
            gpio: EXPANDER_BASE + line,
        }
    }

    /// The expander line with function `line` on `board` (see
    /// [`mailbox::board`]), `None` where the board does not have it.
    pub fn line(board: Board, line: ExpanderLine) -> Option<Self> {
        line.number(board).map(Self::expander)
    }

    /// Firmware GPIO number `gpio` (128+ for the expander).
    pub const fn from_number(gpio: u32) -> Self {
        Self { gpio }
    }

    /// Firmware GPIO number.
    pub const fn number(&self) -> u32 {
        self.gpio
    }

    /// Current configuration.
    pub fn config(&self) -> Result<GpioConfig, Error> {
        Ok(mailbox::gpio_config(self.gpio)?)
    }

    /// Makes the line an output at `high`, keeping its polarity setting
    /// (as Linux `rpi_exp_gpio_dir_out`).
    pub fn set_as_output(&mut self, high: bool) -> Result<(), Error> {
        let active_low = self.config()?.active_low;
        let cfg = GpioConfig {
            output: true,
            active_low,
            termination: false,
            pull_up: false,
        };
        Ok(mailbox::set_gpio_config(self.gpio, cfg, high)?)
    }

    /// Makes the line an input with `pull`, keeping its polarity setting.
    pub fn set_as_input(&mut self, pull: Pull) -> Result<(), Error> {
        let active_low = self.config()?.active_low;
        let cfg = GpioConfig {
            output: false,
            active_low,
            termination: pull != Pull::None,
            pull_up: pull == Pull::Up,
        };
        Ok(mailbox::set_gpio_config(self.gpio, cfg, false)?)
    }

    /// Whether the line is an output.
    pub fn is_output(&self) -> Result<bool, Error> {
        Ok(self.config()?.output)
    }

    /// Drives the line (it must be an output).
    pub fn write(&mut self, high: bool) -> Result<(), Error> {
        Ok(mailbox::set_firmware_gpio(self.gpio, high)?)
    }

    /// Reads the line.
    pub fn read(&self) -> Result<bool, Error> {
        Ok(mailbox::firmware_gpio(self.gpio)?)
    }
}

impl embedded_hal::digital::ErrorType for FirmwareGpio {
    type Error = Error;
}

impl embedded_hal::digital::OutputPin for FirmwareGpio {
    fn set_high(&mut self) -> Result<(), Error> {
        self.write(true)
    }

    fn set_low(&mut self) -> Result<(), Error> {
        self.write(false)
    }
}

/// Reads the state back from the firmware.
impl embedded_hal::digital::StatefulOutputPin for FirmwareGpio {
    fn is_set_high(&mut self) -> Result<bool, Error> {
        self.read()
    }

    fn is_set_low(&mut self) -> Result<bool, Error> {
        self.read().map(|v| !v)
    }
}

impl embedded_hal::digital::InputPin for FirmwareGpio {
    fn is_high(&mut self) -> Result<bool, Error> {
        self.read()
    }

    fn is_low(&mut self) -> Result<bool, Error> {
        self.read().map(|v| !v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers() {
        assert_eq!(FirmwareGpio::expander(pi4b::PWR_LED_OFF).number(), 130);
        assert_eq!(FirmwareGpio::expander(cm4::ANT2).number(), 135);
    }

    #[test]
    fn lines_by_board() {
        use ExpanderLine::*;
        let tables: [(Board, &[(ExpanderLine, u32)]); 3] = [
            (
                Board::Pi4B,
                &[
                    (BtOn, pi4b::BT_ON),
                    (WlOn, pi4b::WL_ON),
                    (PwrLedOff, pi4b::PWR_LED_OFF),
                    (GlobalReset, pi4b::GLOBAL_RESET),
                    (VddSdIoSel, pi4b::VDD_SD_IO_SEL),
                    (CamGpio, pi4b::CAM_GPIO),
                    (SdPwrOn, pi4b::SD_PWR_ON),
                    (SdOcN, pi4b::SD_OC_N),
                ],
            ),
            (
                Board::Pi400,
                &[
                    (BtOn, pi400::BT_ON),
                    (WlOn, pi400::WL_ON),
                    (PwrLedOff, pi400::PWR_LED_OFF),
                    (GlobalReset, pi400::GLOBAL_RESET),
                    (VddSdIoSel, pi400::VDD_SD_IO_SEL),
                    (GlobalShutdown, pi400::GLOBAL_SHUTDOWN),
                    (SdPwrOn, pi400::SD_PWR_ON),
                    (ShutdownRequest, pi400::SHUTDOWN_REQUEST),
                ],
            ),
            (
                Board::Cm4,
                &[
                    (BtOn, cm4::BT_ON),
                    (WlOn, cm4::WL_ON),
                    (PwrLedOff, cm4::PWR_LED_OFF),
                    (Ant1, cm4::ANT1),
                    (VddSdIoSel, cm4::VDD_SD_IO_SEL),
                    (CamGpio, cm4::CAM_GPIO),
                    (SdPwrOn, cm4::SD_PWR_ON),
                    (Ant2, cm4::ANT2),
                ],
            ),
        ];
        for (board, table) in tables {
            // Each board's eight lines, and nothing else.
            assert_eq!(table.len(), 8);
            for &(line, n) in table {
                assert_eq!(line.number(board), Some(n), "{board:?} {line:?}");
            }
            for line in [
                BtOn,
                WlOn,
                PwrLedOff,
                VddSdIoSel,
                SdPwrOn,
                GlobalReset,
                CamGpio,
                SdOcN,
                GlobalShutdown,
                ShutdownRequest,
                Ant1,
                Ant2,
            ] {
                if !table.iter().any(|&(l, _)| l == line) {
                    assert_eq!(line.number(board), None, "{board:?} {line:?}");
                }
            }
        }
        assert_eq!(BtOn.number(Board::Cm4S), None);
        assert_eq!(
            FirmwareGpio::line(Board::Cm4, PwrLedOff).map(|g| g.number()),
            Some(130)
        );
    }

    #[test]
    #[should_panic]
    fn out_of_range() {
        let _ = FirmwareGpio::expander(8);
    }
}

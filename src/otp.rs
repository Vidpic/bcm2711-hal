//! One-time programmable memory (OTP), read-only and directly through the
//! OTP controller, without the firmware.
//!
//! The BCM2711 has 67 OTP rows of 32 bits (0-66; `vcgencmd otp_dump`
//! prints rows 8-66). A few hold factory data, see [`row`] and
//! [`OtpInfo`]. The firmware offers some of them through the mailbox too
//! (`mailbox::board_serial`, `mailbox::board_revision`,
//! `mailbox::customer_otp`), which is the safer route when the firmware is
//! available.
//!
//! **Read only.** OTP bits can be set but never cleared again; this module
//! has no programming support on purpose. To program the customer rows use
//! the firmware (`mailbox::write_customer_otp_irreversible`).
//!
//! # Sources and status
//!
//! - Register names and offsets: Broadcom's generated `otp.h` for the
//!   BCM2708 (BCM2835), BSD-3-Clause, as shipped with rpi-open-firmware.
//!   The header has no bit fields.
//! - The open/read/close sequence and its timing: derived from the
//!   Raspberry Pi 4 EEPROM bootloader (pieeprom-2026-11-17), whose OTP read
//!   routine does exactly the steps below; `start4.elf` uses the same
//!   register protocol. Only the register-level facts were taken.
//! - Row meanings: official Raspberry Pi documentation, "OTP register and
//!   bit definitions" (`otp-bits.adoc`).
//!
//! Not yet run on hardware.
//!
//! # Sequence
//!
//! 1. open: `CONFIG = 3`, 10 µs, `CTRL_HI = CTRL_LO = 0`, 10 µs,
//!    `CONFIG = 2`, 10 µs
//! 2. per row: `ADDR = row`, 10 µs, `CTRL_HI = CTRL_LO = 0`, 10 µs, then
//!    `CTRL_LO |= 1` (start), poll `STATUS` bit 1 (done) every 10 µs for up
//!    to 10 ms, `CTRL_HI = CTRL_LO = 0`, 10 µs, read `DATA`
//! 3. close: `CTRL_HI = CTRL_LO = 0`, 10 µs, `CONFIG` back to its value
//!    before open (the bootloader writes 0; `start4.elf` keeps the
//!    controller open across nested users, so restoring is the safe choice
//!    while the firmware runs)
//!
//! The VideoCore firmware keeps running next to the ARM and may use the
//! controller itself (e.g. for a mailbox OTP request), so do not call the
//! mailbox OTP functions while an [`Otp`] read is in progress.

use crate::arch_timer;
use crate::pac::{self, Mmio, Peripheral};

const CONFIG: usize = 0x04;
const CTRL_LO: usize = 0x08;
const CTRL_HI: usize = 0x0C;
const STATUS: usize = 0x10;
const DATA: usize = 0x18;
const ADDR: usize = 0x1C;

/// `CTRL_LO` bit that starts the command.
const CTRL_START: u32 = 1 << 0;
/// `STATUS` bit set when the command has finished.
const STATUS_DONE: u32 = 1 << 1;

/// Settling time between register writes (the bootloader's value).
const STEP_US: u64 = 10;
/// Polls of `STATUS` (every [`STEP_US`]) before giving up.
const POLLS: u32 = 1000;

/// Number of rows (0-66).
pub const ROWS: usize = 67;

/// Well-known rows (`otp-bits.adoc`).
pub mod row {
    /// OTP control register (bits 26, 27 disable VC JTAG on the BCM2711).
    pub const CONTROL: u8 = 16;
    /// Boot mode register (on the BCM2711 the EEPROM config decides the
    /// boot mode instead).
    pub const BOOTMODE: u8 = 17;
    /// Copy of the boot mode register.
    pub const BOOTMODE_COPY: u8 = 18;
    /// Serial number (low 32 bits).
    pub const SERIAL: u8 = 28;
    /// Bitwise inverse of [`SERIAL`], as a check.
    pub const SERIAL_INV: u8 = 29;
    /// Board revision code (see `mailbox::BoardRevision`).
    pub const REVISION: u8 = 30;
    /// Extended board revision (CM4: Wi-Fi / eMMC fitted).
    pub const REVISION_EXT: u8 = 33;
    /// High 32 bits of the 64-bit serial number.
    pub const SERIAL_HI: u8 = 35;
    /// First of the eight customer rows (36-43).
    pub const CUSTOMER: u8 = 36;
    /// SHA-256 of the secure-boot public key (rows 47-54).
    pub const SECURE_BOOT_KEY_HASH: u8 = 47;
    /// Secure-boot flags (bootloader).
    pub const SECURE_BOOT_FLAGS: u8 = 55;
    /// First row of the 256-bit device private key (56-63).
    pub const PRIVATE_KEY: u8 = 56;
    /// MAC address override, two rows (64-65); 0 if not set.
    pub const MAC: u8 = 64;
}

/// Errors of an OTP read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Row number above 66.
    InvalidRow(u8),
    /// The controller did not report the read as done within 10 ms.
    Timeout,
}

/// Direct read access to the OTP controller.
#[derive(Debug)]
pub struct Otp {
    _otp: pac::OTP,
    regs: Mmio,
}

impl Otp {
    /// Takes the OTP controller.
    pub fn new(otp: pac::OTP) -> Self {
        Self {
            _otp: otp,
            regs: pac::OTP::regs(),
        }
    }

    fn settle() {
        arch_timer::wait(arch_timer::Duration::micros(STEP_US));
    }

    /// Opens the controller, runs `f`, closes it again (restoring CONFIG).
    fn session<R>(&mut self, f: impl FnOnce(&mut Self) -> R) -> R {
        critical_section::with(|_| {
            let r = self.regs;
            let config = r.read(CONFIG);
            r.write(CONFIG, 3);
            Self::settle();
            r.write(CTRL_HI, 0);
            r.write(CTRL_LO, 0);
            Self::settle();
            r.write(CONFIG, 2);
            Self::settle();
            let out = f(self);
            r.write(CTRL_HI, 0);
            r.write(CTRL_LO, 0);
            Self::settle();
            r.write(CONFIG, config);
            out
        })
    }

    /// Reads one row from an open controller.
    fn read_open(&mut self, row: u8) -> Result<u32, Error> {
        let r = self.regs;
        r.write(ADDR, row as u32);
        Self::settle();
        r.write(CTRL_HI, 0);
        r.write(CTRL_LO, 0);
        Self::settle();
        r.write(CTRL_LO, r.read(CTRL_LO) | CTRL_START);
        let mut done = false;
        for _ in 0..POLLS {
            Self::settle();
            if r.read(STATUS) & STATUS_DONE != 0 {
                done = true;
                break;
            }
        }
        r.write(CTRL_HI, 0);
        r.write(CTRL_LO, 0);
        Self::settle();
        if done {
            Ok(r.read(DATA))
        } else {
            Err(Error::Timeout)
        }
    }

    /// Reads row `row` (0-66).
    pub fn read_row(&mut self, row: u8) -> Result<u32, Error> {
        if row as usize >= ROWS {
            return Err(Error::InvalidRow(row));
        }
        self.session(|otp| otp.read_open(row))
    }

    /// Reads rows `first..first + out.len()` in one session.
    pub fn read_rows(&mut self, first: u8, out: &mut [u32]) -> Result<(), Error> {
        let last = first as usize + out.len();
        if last > ROWS {
            return Err(Error::InvalidRow(last.saturating_sub(1).min(255) as u8));
        }
        self.session(|otp| {
            for (i, slot) in out.iter_mut().enumerate() {
                *slot = otp.read_open(first + i as u8)?;
            }
            Ok(())
        })
    }

    /// Reads all 67 rows.
    pub fn dump(&mut self, out: &mut [u32; ROWS]) -> Result<(), Error> {
        self.read_rows(0, out)
    }

    /// Reads and decodes the documented rows.
    pub fn info(&mut self) -> Result<OtpInfo, Error> {
        let mut rows = [0u32; ROWS];
        self.dump(&mut rows)?;
        Ok(OtpInfo::from_rows(&rows))
    }
}

/// The documented OTP rows, decoded (`otp-bits.adoc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OtpInfo {
    /// 64-bit serial number (row 35 high, row 28 low).
    pub serial: u64,
    /// Whether row 29 is the inverse of row 28.
    pub serial_valid: bool,
    /// Board revision code (row 30).
    pub revision: u32,
    /// Extended board revision (row 33).
    pub revision_ext: u32,
    /// Boot mode register (row 17).
    pub bootmode: u32,
    /// Customer rows 36-43.
    pub customer: [u32; 8],
    /// MAC override rows 64 and 65, raw (0 when not programmed; the
    /// documentation does not give the byte order).
    pub mac_rows: [u32; 2],
}

impl OtpInfo {
    /// Decodes a full dump.
    pub fn from_rows(rows: &[u32; ROWS]) -> Self {
        let mut customer = [0; 8];
        customer.copy_from_slice(&rows[row::CUSTOMER as usize..row::CUSTOMER as usize + 8]);
        Self {
            serial: (rows[row::SERIAL_HI as usize] as u64) << 32
                | rows[row::SERIAL as usize] as u64,
            serial_valid: rows[row::SERIAL as usize] == !rows[row::SERIAL_INV as usize],
            revision: rows[row::REVISION as usize],
            revision_ext: rows[row::REVISION_EXT as usize],
            bootmode: rows[row::BOOTMODE as usize],
            customer,
            mac_rows: [rows[row::MAC as usize], rows[row::MAC as usize + 1]],
        }
    }

    /// CM4: whether a Wi-Fi module is fitted (row 33 bit 30 clear).
    pub fn cm4_has_wifi(&self) -> bool {
        self.revision_ext & (1 << 30) == 0
    }

    /// CM4: whether eMMC is fitted (row 33 bit 31 clear; set on a CM4
    /// Lite).
    pub fn cm4_has_emmc(&self) -> bool {
        self.revision_ext & (1 << 31) == 0
    }

    /// Whether a MAC override is programmed.
    pub fn has_mac_override(&self) -> bool {
        self.mac_rows != [0, 0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode() {
        let mut rows = [0u32; ROWS];
        rows[28] = 0x1234_5678;
        rows[29] = !0x1234_5678;
        rows[35] = 0xAB;
        rows[30] = 0x00c0_3141;
        rows[33] = 1 << 31;
        rows[36] = 7;
        rows[43] = 9;
        let i = OtpInfo::from_rows(&rows);
        assert_eq!(i.serial, 0xAB_1234_5678);
        assert!(i.serial_valid);
        assert_eq!(i.revision, 0x00c0_3141);
        assert!(i.cm4_has_wifi());
        assert!(!i.cm4_has_emmc());
        assert_eq!(i.customer[0], 7);
        assert_eq!(i.customer[7], 9);
        assert!(!i.has_mac_override());
    }
}

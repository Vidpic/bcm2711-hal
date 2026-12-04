//! Firmware and board information: revision, model, serial, MAC, memory,
//! command line.

use super::{Error, PropertyMessage, call, get1, tag};

/// Firmware revision (build time, Unix seconds).
pub fn firmware_revision() -> Result<u32, Error> {
    get1(tag::FIRMWARE_REVISION, &[])
}

/// Firmware variant (which `start4*.elf` was booted).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FirmwareVariant {
    /// Not reported.
    Unknown,
    /// `start4.elf`.
    Start,
    /// `start4x.elf` (extended codecs, camera).
    StartX,
    /// `start4db.elf` (debug).
    StartDb,
    /// `start4cd.elf` (cut down).
    StartCd,
}

impl FirmwareVariant {
    /// File name stem.
    pub fn name(self) -> &'static str {
        match self {
            FirmwareVariant::Unknown => "unknown",
            FirmwareVariant::Start => "start",
            FirmwareVariant::StartX => "start_x",
            FirmwareVariant::StartDb => "start_db",
            FirmwareVariant::StartCd => "start_cd",
        }
    }
}

/// Firmware variant (Linux `rpi_firmware_print_firmware_revision`).
pub fn firmware_variant() -> Result<FirmwareVariant, Error> {
    Ok(match get1(tag::FIRMWARE_VARIANT, &[])? {
        1 => FirmwareVariant::Start,
        2 => FirmwareVariant::StartX,
        3 => FirmwareVariant::StartDb,
        4 => FirmwareVariant::StartCd,
        _ => FirmwareVariant::Unknown,
    })
}

/// Git hash of the firmware build (20 bytes; print the five words as
/// `{:08x}` in order, as Linux does).
pub fn firmware_hash() -> Result<[u32; 5], Error> {
    let mut r = [0u32; 5];
    call(tag::FIRMWARE_HASH, &[], &mut r)?;
    Ok(r)
}

/// Board model.
pub fn board_model() -> Result<u32, Error> {
    get1(tag::BOARD_MODEL, &[])
}

/// Board revision code (e.g. 0xa03140 for a CM4 with 1 GiB); decode with
/// [`BoardRevision`].
pub fn board_revision() -> Result<BoardRevision, Error> {
    get1(tag::BOARD_REVISION, &[]).map(BoardRevision)
}

/// [`board_revision`] for the runtime before `main`, without the critical
/// section (whose implementation may not be usable yet).
#[cfg(feature = "rt")]
pub(crate) fn board_revision_early() -> Result<BoardRevision, Error> {
    let mut msg = PropertyMessage::<8>::new();
    let h = msg.add(tag::BOARD_REVISION, &[], 1)?;
    msg.send_unlocked()?;
    Ok(BoardRevision(msg.response(h)?[0]))
}

/// Board serial number.
pub fn board_serial() -> Result<u64, Error> {
    let mut r = [0u32; 2];
    call(tag::BOARD_SERIAL, &[], &mut r)?;
    Ok(((r[1] as u64) << 32) | r[0] as u64)
}

/// A MAC address, shown as `aa:bb:cc:dd:ee:ff`.
///
/// ```
/// use bcm2711_hal::mailbox::MacAddr;
///
/// let mac = MacAddr([0xdc, 0xa6, 0x32, 0x01, 0x02, 0x03]);
/// assert_eq!(mac.to_string(), "dc:a6:32:01:02:03");
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MacAddr(pub [u8; 6]);

impl core::fmt::Display for MacAddr {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let [a, b, c, d, e, g] = self.0;
        write!(f, "{a:02x}:{b:02x}:{c:02x}:{d:02x}:{e:02x}:{g:02x}")
    }
}

impl From<[u8; 6]> for MacAddr {
    fn from(bytes: [u8; 6]) -> Self {
        Self(bytes)
    }
}

impl From<MacAddr> for [u8; 6] {
    fn from(mac: MacAddr) -> Self {
        mac.0
    }
}

/// The board's Ethernet MAC address, from OTP.
pub fn board_mac() -> Result<MacAddr, Error> {
    let mut r = [0u32; 2];
    call(tag::BOARD_MAC, &[], &mut r)?;
    let a = r[0].to_le_bytes();
    let b = r[1].to_le_bytes();
    Ok(MacAddr([a[0], a[1], a[2], a[3], b[0], b[1]]))
}

/// ARM memory below the VideoCore carve-out, as (base, size).
pub fn arm_memory() -> Result<(u32, u32), Error> {
    let mut r = [0u32; 2];
    call(tag::ARM_MEMORY, &[], &mut r)?;
    Ok((r[0], r[1]))
}

/// VideoCore memory, as (base, size).
pub fn vc_memory() -> Result<(u32, u32), Error> {
    let mut r = [0u32; 2];
    call(tag::VC_MEMORY, &[], &mut r)?;
    Ok((r[0], r[1]))
}

/// The kernel command line the firmware built (`cmdline.txt` plus its own
/// additions), copied into `buf`. Returns the part that fit, as UTF-8 up to
/// the first invalid byte. Lines longer than 1 KiB are cut.
pub fn command_line(buf: &mut [u8]) -> Result<&str, Error> {
    let mut msg = PropertyMessage::<{ 256 + 6 }>::new();
    let h = msg.add(tag::GET_COMMAND_LINE, &[], 256)?;
    msg.send()?;
    let bytes = msg.response_bytes(h)?;
    let bytes = match bytes.iter().position(|&b| b == 0) {
        Some(end) => &bytes[..end],
        None => bytes,
    };
    let n = bytes.len().min(buf.len());
    buf[..n].copy_from_slice(&bytes[..n]);
    Ok(match core::str::from_utf8(&buf[..n]) {
        Ok(s) => s,
        Err(e) => {
            let valid = e.valid_up_to();
            // SAFETY: `valid_up_to` bytes are valid UTF-8.
            unsafe { core::str::from_utf8_unchecked(&buf[..valid]) }
        }
    })
}

/// DMA channels the firmware leaves to the ARM (bit n = channel n). Usually
/// 0x37F5 on a Pi 4 / CM4.
pub fn dma_channels() -> Result<u32, Error> {
    get1(tag::GET_DMA_CHANNELS, &[])
}

/// The board this program runs on, from [`board_revision`]. A shortcut for
/// `board_revision()?.board()`.
pub fn board() -> Result<Board, Error> {
    board_revision().map(BoardRevision::board)
}

/// The BCM2711 boards, by the type field of the revision code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Board {
    /// Raspberry Pi 4 Model B (type 0x11).
    Pi4B,
    /// Raspberry Pi 400 (type 0x13).
    Pi400,
    /// Compute Module 4 (type 0x14).
    Cm4,
    /// Compute Module 4S (type 0x15).
    Cm4S,
    /// Any other type code.
    Other(u32),
}

impl Board {
    /// Board for a revision-code type field ([`BoardRevision::board_type`]).
    pub const fn from_type(board_type: u32) -> Self {
        match board_type {
            0x11 => Self::Pi4B,
            0x13 => Self::Pi400,
            0x14 => Self::Cm4,
            0x15 => Self::Cm4S,
            t => Self::Other(t),
        }
    }

    /// Product name, "unknown" for [`Board::Other`].
    pub const fn name(self) -> &'static str {
        match self {
            Self::Pi4B => "Raspberry Pi 4 Model B",
            Self::Pi400 => "Raspberry Pi 400",
            Self::Cm4 => "Compute Module 4",
            Self::Cm4S => "Compute Module 4S",
            Self::Other(_) => "unknown",
        }
    }

    /// Whether this is a compute module (CM4 or CM4S).
    pub const fn is_compute_module(self) -> bool {
        matches!(self, Self::Cm4 | Self::Cm4S)
    }

    /// Whether the board has the VL805 USB 3 controller on PCIe 01:00.0
    /// (Pi 4B and Pi 400). On a CM4 the PCIe slot is on the carrier.
    pub const fn has_onboard_vl805(self) -> bool {
        matches!(self, Self::Pi4B | Self::Pi400)
    }
}

/// Decoded new-style board revision code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BoardRevision(pub u32);

impl BoardRevision {
    /// Board type (0x11 = Pi 4B, 0x13 = Pi 400, 0x14 = CM4, 0x15 = CM4S).
    pub fn board_type(self) -> u32 {
        (self.0 >> 4) & 0xFF
    }

    /// Board type name for the BCM2711 boards.
    pub fn board_name(self) -> &'static str {
        self.board().name()
    }

    /// The board this revision code belongs to.
    pub fn board(self) -> Board {
        Board::from_type(self.board_type())
    }

    /// PCB revision.
    pub fn pcb_revision(self) -> u32 {
        self.0 & 0xF
    }

    /// RAM size in MiB, `None` for code 7 ("Other" in the official
    /// revision-code table; codes 0-6 are 256 MB to 16 GB).
    pub fn memory_mib(self) -> Option<u32> {
        match (self.0 >> 20) & 0x7 {
            7 => None,
            n => Some(256 << n),
        }
    }

    /// Manufacturer (0 Sony UK, 1 Egoman, 2 Embest, 3 Sony Japan, 4 Embest,
    /// 5 Stadium).
    pub fn manufacturer(self) -> u32 {
        (self.0 >> 16) & 0xF
    }

    /// Processor (3 = BCM2711).
    pub fn processor(self) -> u32 {
        (self.0 >> 12) & 0xF
    }
}

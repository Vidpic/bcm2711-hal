//! Read-only access to the bootloader SPI EEPROM (Pi 4B / CM4): JEDEC ID,
//! raw reads, and the embedded files of the bootloader image (the
//! configuration `bootconf.txt`, the build `versioninfo`, …).
//!
//! # Where the EEPROM is
//!
//! The 512 KiB SPI flash hangs off **SPI0 chip select 0 on GPIO40-43
//! (ALT4: 40 MISO, 41 MOSI, 42 SCLK, 43 CE0)**. Evidence: Raspberry Pi's
//! `rpi-eeprom-update` flashes it from Linux with `dtoverlay=spi-gpio40-45`
//! and `/dev/spidev0.0` on the BCM2711 (`EEPROM_SIZE=524288`), and the EEPROM
//! bootloader releases SPI0 and GPIO 40-43 before it starts the firmware. The
//! datasheets do not show it. On the Pi 4B, GPIO40/41 also carry the analog
//! audio (PWM1); `rpi-eeprom-update` remaps audio (`dtoverlay=audremap`)
//! while it uses the flash, and so should a program using PWM1 there.
//!
//! # Safety of reading
//!
//! After boot the VideoCore firmware no longer accesses the flash, so the
//! ARM may read it. This module only issues READ (0x03) and READ JEDEC ID
//! (0x9F); there is deliberately no write or erase: a broken bootloader
//! image leaves the board unbootable until `rpiboot` recovery. Update the
//! bootloader through the official files instead (`update` module).
//! `EEPROM_nWP` (CM4 pin 20) write-protects the chip in hardware.
//!
//! # Image format
//!
//! As parsed by Raspberry Pi's `rpi-eeprom-config` (BSD-3-Clause): a chain
//! of sections, each starting with a big-endian magic (`0x55aaf00f` masked
//! with `0xfffff00f`) and length; the next section starts at
//! `offset + 8 + length`, rounded up to 8. File sections (magic
//! `0x55aaf11f`) carry a 12-byte name at +8 and their data at +24
//! (`length - 16` bytes). The last 4 KiB are reserved for the bootloader.

use embedded_hal::spi::{Operation, SpiDevice};

/// Size of the BCM2711 bootloader EEPROM image.
pub const IMAGE_SIZE: u32 = 512 * 1024;

const MAGIC: u32 = 0x55aa_f00f;
const MAGIC_MASK: u32 = 0xffff_f00f;
/// Magic of a modifiable file section.
pub const FILE_MAGIC: u32 = 0x55aa_f11f;
/// Magic of a padding section.
pub const PAD_MAGIC: u32 = 0x55aa_feef;
const FILE_HDR_LEN: u32 = 20;
const FILENAME_LEN: usize = 12;

const CMD_READ: u8 = 0x03;
const CMD_JEDEC_ID: u8 = 0x9F;

/// Errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// SPI transfer failed.
    Spi(E),
    /// Read beyond the image.
    OutOfRange,
    /// A section header does not carry the image magic (corrupt image, or
    /// not a bootloader EEPROM).
    Corrupt {
        /// Offset of the bad header.
        offset: u32,
        /// The value found.
        magic: u32,
    },
    /// The file is not in the image.
    NotFound,
    /// The buffer is too small for the file.
    BufferTooSmall,
}

/// JEDEC identification: manufacturer, memory type, capacity code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct JedecId {
    /// Manufacturer (0xEF Winbond, 0xC2 Macronix, 0x20 Micron/XMC, …).
    pub manufacturer: u8,
    /// Memory type.
    pub memory_type: u8,
    /// Capacity code (size = 2^code bytes for most parts; 0x13 = 512 KiB).
    pub capacity: u8,
}

impl JedecId {
    /// Size in bytes as encoded by most SPI NOR flashes (2^capacity).
    pub fn size_bytes(&self) -> Option<u32> {
        (10..=31)
            .contains(&self.capacity)
            .then(|| 1u32 << self.capacity)
    }
}

/// A section header of the image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Section {
    /// Offset of the header in the image.
    pub offset: u32,
    /// Magic.
    pub magic: u32,
    /// Length field (bytes after the 8-byte header).
    pub length: u32,
    /// File name for file sections (NUL-padded).
    pub name: [u8; FILENAME_LEN],
}

impl Section {
    /// Whether this is a modifiable file section.
    pub fn is_file(&self) -> bool {
        self.magic == FILE_MAGIC
    }

    /// The file name (empty for other sections).
    pub fn name(&self) -> &str {
        let n = self
            .name
            .iter()
            .position(|&c| c == 0)
            .unwrap_or(FILENAME_LEN);
        core::str::from_utf8(&self.name[..n]).unwrap_or("")
    }

    /// Offset and length of a file section's data.
    pub fn file_data(&self) -> (u32, u32) {
        (
            self.offset + 4 + FILE_HDR_LEN,
            self.length.saturating_sub(FILENAME_LEN as u32 + 4),
        )
    }

    fn next(&self) -> u32 {
        (self.offset + 8 + self.length + 7) & !7
    }
}

/// Parses the section header at `offset` from its first 24 bytes. `None` at
/// the end of the chain (erased or zero).
pub fn parse_header(offset: u32, hdr: &[u8; 24]) -> Result<Option<Section>, (u32, u32)> {
    let magic = u32::from_be_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
    let length = u32::from_be_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
    if magic == 0 || magic == 0xffff_ffff {
        return Ok(None);
    }
    if magic & MAGIC_MASK != MAGIC {
        return Err((offset, magic));
    }
    let mut name = [0u8; FILENAME_LEN];
    if magic == FILE_MAGIC {
        name.copy_from_slice(&hdr[8..8 + FILENAME_LEN]);
    }
    Ok(Some(Section {
        offset,
        magic,
        length,
        name,
    }))
}

/// The bootloader EEPROM on an SPI device (SPI0 CE0, GPIO40-43).
#[derive(Debug)]
pub struct Eeprom<D> {
    spi: D,
}

impl<D: SpiDevice> Eeprom<D> {
    /// Wraps an SPI device that selects the EEPROM, in mode 0 at a few MHz
    /// (`rpi-eeprom-update` starts flashrom at 16 MHz and retries slower).
    pub fn new(spi: D) -> Self {
        Self { spi }
    }

    /// Returns the SPI device.
    pub fn free(self) -> D {
        self.spi
    }

    /// Reads the JEDEC ID.
    pub fn jedec_id(&mut self) -> Result<JedecId, Error<D::Error>> {
        let mut id = [0u8; 3];
        self.spi
            .transaction(&mut [Operation::Write(&[CMD_JEDEC_ID]), Operation::Read(&mut id)])
            .map_err(Error::Spi)?;
        Ok(JedecId {
            manufacturer: id[0],
            memory_type: id[1],
            capacity: id[2],
        })
    }

    /// Reads `buf.len()` bytes from `offset` of the image.
    pub fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error<D::Error>> {
        if offset as u64 + buf.len() as u64 > IMAGE_SIZE as u64 {
            return Err(Error::OutOfRange);
        }
        let cmd = [
            CMD_READ,
            (offset >> 16) as u8,
            (offset >> 8) as u8,
            offset as u8,
        ];
        self.spi
            .transaction(&mut [Operation::Write(&cmd), Operation::Read(buf)])
            .map_err(Error::Spi)
    }

    /// Walks the section chain, calling `f` for each section.
    pub fn for_each_section(&mut self, mut f: impl FnMut(&Section)) -> Result<(), Error<D::Error>> {
        let mut off = 0;
        while off + 24 <= IMAGE_SIZE {
            let mut hdr = [0u8; 24];
            self.read(off, &mut hdr)?;
            match parse_header(off, &hdr) {
                Ok(Some(s)) => {
                    f(&s);
                    if s.next() <= off {
                        break;
                    }
                    off = s.next();
                }
                Ok(None) => break,
                Err((offset, magic)) => return Err(Error::Corrupt { offset, magic }),
            }
        }
        Ok(())
    }

    /// Finds the file section `name` (e.g. "bootconf.txt").
    pub fn find_file(&mut self, name: &str) -> Result<Section, Error<D::Error>> {
        let mut found = None;
        self.for_each_section(|s| {
            if s.is_file() && s.name() == name {
                found = Some(*s);
            }
        })?;
        found.ok_or(Error::NotFound)
    }

    /// Reads file `name` into `buf`; returns its contents.
    pub fn read_file<'b>(
        &mut self,
        name: &str,
        buf: &'b mut [u8],
    ) -> Result<&'b [u8], Error<D::Error>> {
        let s = self.find_file(name)?;
        let (off, len) = s.file_data();
        let len = len as usize;
        if len > buf.len() {
            return Err(Error::BufferTooSmall);
        }
        self.read(off, &mut buf[..len])?;
        Ok(&buf[..len])
    }

    /// The bootloader configuration (`bootconf.txt`, what
    /// `rpi-eeprom-config` shows), at most 4 KiB.
    pub fn config<'b>(&mut self, buf: &'b mut [u8; 4096]) -> Result<&'b str, Error<D::Error>> {
        let b = self.read_file("bootconf.txt", buf)?;
        Ok(core::str::from_utf8(b).unwrap_or(""))
    }

    /// The build information (`versioninfo`, e.g.
    /// `VERSIONINFO 2026/11/17 20:39:59 fed420a1 R 2711 MFG02`), if present.
    pub fn version_info<'b>(&mut self, buf: &'b mut [u8; 128]) -> Result<&'b str, Error<D::Error>> {
        let b = self.read_file("versioninfo", buf)?;
        let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
        Ok(core::str::from_utf8(&b[..end]).unwrap_or(""))
    }

    /// The self-update timestamp (`updatetime`: !ts, ts, little endian) if
    /// set; `None` when the file is missing or unset.
    pub fn update_time(&mut self) -> Result<Option<u32>, Error<D::Error>> {
        let mut b = [0u8; 8];
        let s = self.find_file("updatetime")?;
        let (off, len) = s.file_data();
        if len < 8 {
            return Ok(None);
        }
        self.read(off, &mut b)?;
        let inv = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let ts = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        Ok((ts != 0 && inv == !ts).then_some(ts))
    }
}

/// Opens the EEPROM on SPI0 (GPIO40-43, ALT4) at `frequency`. The pins are
/// left in ALT4; switch them back to inputs (as the bootloader leaves them)
/// with [`release_pins`] when done.
#[allow(clippy::too_many_arguments)]
pub fn open<F40, F41, F42, F43, P40, P41, P42, P43>(
    spi0: crate::pac::SPI0,
    miso: crate::gpio::Pin<crate::gpio::Gpio40, F40, P40>,
    mosi: crate::gpio::Pin<crate::gpio::Gpio41, F41, P41>,
    sclk: crate::gpio::Pin<crate::gpio::Gpio42, F42, P42>,
    ce0: crate::gpio::Pin<crate::gpio::Gpio43, F43, P43>,
    frequency: fugit::HertzU32,
    core_clock: fugit::HertzU32,
) -> Eeprom<impl SpiDevice<Error = core::convert::Infallible>>
where
    F40: crate::gpio::FunctionType,
    F41: crate::gpio::FunctionType,
    F42: crate::gpio::FunctionType,
    F43: crate::gpio::FunctionType,
    P40: crate::gpio::PullType,
    P41: crate::gpio::PullType,
    P42: crate::gpio::PullType,
    P43: crate::gpio::PullType,
{
    let pins = (sclk.into_alt4(), mosi.into_alt4(), miso.into_alt4());
    let spi = crate::spi::Spi::new(spi0, pins, frequency, embedded_hal::spi::MODE_0, core_clock);
    Eeprom::new(spi.into_device(ce0.into_alt4()))
}

/// Returns GPIO40-43 to inputs, as the bootloader leaves them.
pub fn release_pins() {
    for pin in 40..=43 {
        crate::gpio::raw::set_function(pin, crate::gpio::Function::Input);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headers() {
        let mut h = [0u8; 24];
        h[..4].copy_from_slice(&FILE_MAGIC.to_be_bytes());
        h[4..8].copy_from_slice(&95u32.to_be_bytes());
        h[8..20].copy_from_slice(b"bootconf.txt");
        let s = parse_header(0x6dd00, &h).unwrap().unwrap();
        assert!(s.is_file());
        assert_eq!(s.name(), "bootconf.txt");
        assert_eq!(s.file_data(), (0x6dd18, 79));
        assert_eq!(s.next(), (0x6dd00 + 8 + 95 + 7) & !7);

        let mut h = [0u8; 24];
        h[..4].copy_from_slice(&0x55aa_f44fu32.to_be_bytes());
        h[4..8].copy_from_slice(&12706u32.to_be_bytes());
        let s = parse_header(0x40980, &h).unwrap().unwrap();
        assert!(!s.is_file());
        assert_eq!(s.next(), 0x43b30);

        assert_eq!(parse_header(0, &[0xff; 24]), Ok(None));
        let mut h = [0u8; 24];
        h[..4].copy_from_slice(&0x1234_5678u32.to_be_bytes());
        assert_eq!(parse_header(8, &h), Err((8, 0x1234_5678)));
    }

    #[test]
    fn jedec() {
        let id = JedecId {
            manufacturer: 0xEF,
            memory_type: 0x40,
            capacity: 0x13,
        };
        assert_eq!(id.size_bytes(), Some(512 * 1024));
    }
}

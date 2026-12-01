//! Card types and CID/CSD decoding.

use super::BusWidth;
use super::regs::BLOCK_LEN;
use fugit::HertzU32;

/// Bits `hi..=lo` of `v`.
pub(super) const fn bits(v: u128, hi: u32, lo: u32) -> u128 {
    (v >> lo) & ((1u128 << (hi - lo + 1)) - 1)
}

/// Rebuilds the 128-bit CID/CSD from the four response registers: the
/// controller strips the CRC byte, so RESP0-3 hold bits 127..8.
pub const fn r2_to_u128(resp: [u32; 4]) -> u128 {
    let v = (resp[3] as u128) << 96
        | (resp[2] as u128) << 64
        | (resp[1] as u128) << 32
        | resp[0] as u128;
    (v << 8) | 1
}

/// Capacity in 512-byte blocks from an SD or MMC CSD (for MMC above 2 GB the
/// EXT_CSD sector count is authoritative).
pub const fn csd_capacity_blocks(csd: u128) -> u64 {
    let structure = bits(csd, 127, 126);
    if structure == 1 {
        // SD CSD 2.0: C_SIZE 69:48, units of 512 KiB.
        (bits(csd, 69, 48) as u64 + 1) * 1024
    } else {
        let read_bl_len = bits(csd, 83, 80) as u32;
        let c_size = bits(csd, 73, 62) as u64;
        let mult = bits(csd, 49, 47) as u32;
        let bytes = ((c_size + 1) << (mult + 2)) << read_bl_len;
        bytes / BLOCK_LEN as u64
    }
}

/// Card family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CardKind {
    /// SD v1.x (no CMD8), always standard capacity.
    SdV1,
    /// SD v2 or later, standard capacity (≤ 2 GB).
    SdSc,
    /// SDHC / SDXC (block addressed).
    SdHc,
    /// MMC / eMMC, byte addressed (≤ 2 GB).
    Mmc,
    /// MMC / eMMC, sector addressed (> 2 GB).
    MmcHc,
}

impl CardKind {
    /// Whether commands take block numbers rather than byte addresses.
    pub const fn block_addressed(self) -> bool {
        matches!(self, CardKind::SdHc | CardKind::MmcHc)
    }

    /// Whether it is an SD card (as opposed to MMC / eMMC).
    pub const fn is_sd(self) -> bool {
        matches!(self, CardKind::SdV1 | CardKind::SdSc | CardKind::SdHc)
    }
}

/// Decoded card identification register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Cid {
    /// Raw 128-bit CID (bit 0 is the always-1 end bit, CRC zeroed).
    pub raw: u128,
    /// Manufacturer ID.
    pub manufacturer: u8,
    /// OEM / application ID (SD: two ASCII chars; MMC: one byte, the second
    /// byte is 0).
    pub oem: [u8; 2],
    /// Product name (SD: 5 chars, MMC: 6), ASCII, zero padded.
    pub name: [u8; 6],
    /// Product revision (BCD n.m).
    pub revision: u8,
    /// Serial number.
    pub serial: u32,
    /// Manufacturing year (MMC: 1997-2012 counting; cards built after 2012
    /// with EXT_CSD rev > 4 add 16, which this does not apply).
    pub year: u16,
    /// Manufacturing month, 1-12.
    pub month: u8,
}

impl Cid {
    /// Product name as text.
    pub fn name_str(&self) -> &str {
        let len = self.name.iter().position(|&b| b == 0).unwrap_or(6);
        core::str::from_utf8(&self.name[..len]).unwrap_or("?")
    }

    pub(super) fn decode(raw: u128, sd: bool) -> Self {
        let mut name = [0u8; 6];
        if sd {
            for (i, slot) in name.iter_mut().take(5).enumerate() {
                *slot = bits(raw, 103 - 8 * i as u32, 96 - 8 * i as u32) as u8;
            }
            Cid {
                raw,
                manufacturer: bits(raw, 127, 120) as u8,
                oem: [bits(raw, 119, 112) as u8, bits(raw, 111, 104) as u8],
                name,
                revision: bits(raw, 63, 56) as u8,
                serial: bits(raw, 55, 24) as u32,
                year: 2000 + bits(raw, 19, 12) as u16,
                month: bits(raw, 11, 8) as u8,
            }
        } else {
            for (i, slot) in name.iter_mut().enumerate() {
                *slot = bits(raw, 103 - 8 * i as u32, 96 - 8 * i as u32) as u8;
            }
            Cid {
                raw,
                manufacturer: bits(raw, 127, 120) as u8,
                oem: [bits(raw, 111, 104) as u8, 0],
                name,
                revision: bits(raw, 55, 48) as u8,
                serial: bits(raw, 47, 16) as u32,
                year: 1997 + bits(raw, 11, 8) as u16,
                month: bits(raw, 15, 12) as u8,
            }
        }
    }
}

/// An initialised card.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CardInfo {
    /// Card family / addressing.
    pub kind: CardKind,
    /// Relative card address.
    pub rca: u16,
    /// Identification.
    pub cid: Cid,
    /// Raw CSD (bit 0 end bit, CRC zeroed).
    pub csd: u128,
    /// Capacity in 512-byte blocks.
    pub num_blocks: u64,
    /// Bus width in use.
    pub bus_width: BusWidth,
    /// Bus clock in use.
    pub frequency: HertzU32,
    /// High speed timing in use.
    pub high_speed: bool,
}

impl CardInfo {
    /// Capacity in bytes.
    pub fn capacity_bytes(&self) -> u64 {
        self.num_blocks * BLOCK_LEN as u64
    }
}

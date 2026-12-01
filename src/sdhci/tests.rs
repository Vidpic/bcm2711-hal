//! Unit tests for the pure helpers and CID decoding.

use super::regs::*;
use super::*;

#[test]
fn dividers() {
    // v3: 100 MHz base -> 400 kHz needs N = 125 -> 400 kHz exactly.
    assert_eq!(
        clock_divider(100_000_000, 400_000, true),
        (125 << 8, 400_000)
    );
    // Never faster than asked: N = ceil(100 / (2 * 25)) = 2 -> 25 MHz,
    // and 30 MHz also gives N = 2 -> 25 MHz.
    assert_eq!(clock_divider(100_000_000, 25_000_000, true).1, 25_000_000);
    assert_eq!(clock_divider(100_000_000, 30_000_000, true).1, 25_000_000);
    // Base at or below target: divider 0.
    assert_eq!(clock_divider(50_000_000, 50_000_000, true), (0, 50_000_000));
    // Upper divider bits: N = 0x1F4 = 500 -> 100 kHz from 100 MHz.
    assert_eq!(
        clock_divider(100_000_000, 100_000, true),
        ((0xF4 << 8) | (1 << 6), 100_000)
    );
    // v2: power of two.
    assert_eq!(
        clock_divider(100_000_000, 400_000, false),
        (128 << 8, 390_625)
    );
}

#[test]
fn r2_reconstruction() {
    let v = r2_to_u128([0x0403_0201, 0x0807_0605, 0x0C0B_0A09, 0x000F_0E0D]);
    assert_eq!(v >> 120, 0x0F);
    assert_eq!(v & 0xFF, 0x01);
    assert_eq!((v >> 8) & 0xFF, 0x01);
}

#[test]
fn csd_v2_capacity() {
    // C_SIZE = 0x3B37 (an "8 GB" card): (0x3B37 + 1) * 1024 blocks.
    let csd: u128 = (1u128 << 126) | (0x3B37u128 << 48);
    assert_eq!(csd_capacity_blocks(csd), (0x3B37 + 1) * 1024);
}

#[test]
fn csd_v1_capacity() {
    // 1 GB SDSC: READ_BL_LEN 10, C_SIZE 0xF15, MULT 7.
    let csd: u128 = (10u128 << 80) | (0xF15u128 << 62) | (7u128 << 47);
    let bytes = ((0xF15u64 + 1) << 9) << 10;
    assert_eq!(csd_capacity_blocks(csd), bytes / 512);
}

#[test]
fn cid_sd() {
    // MID 0x03, OID "SD", name "SU08G", rev 0x80, serial 0x12345678,
    // date 2015-03.
    let mut raw: u128 = 0x03u128 << 120 | (b'S' as u128) << 112 | (b'D' as u128) << 104;
    for (i, c) in b"SU08G".iter().enumerate() {
        raw |= (*c as u128) << (96 - 8 * i as u32);
    }
    raw |= 0x80u128 << 56 | 0x1234_5678u128 << 24 | 15u128 << 12 | 3u128 << 8 | 1;
    let cid = Cid::decode(raw, true);
    assert_eq!(cid.manufacturer, 3);
    assert_eq!(&cid.oem, b"SD");
    assert_eq!(cid.name_str(), "SU08G");
    assert_eq!(cid.serial, 0x1234_5678);
    assert_eq!((cid.year, cid.month), (2015, 3));
}

#[test]
fn sub_word_registers() {
    assert_eq!(word_of(CLOCK_WORD + 3), (CLOCK_WORD, 24));
    assert_eq!(word_of(HOST_CTRL_WORD + 1), (HOST_CTRL_WORD, 8));
}

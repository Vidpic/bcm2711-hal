//! Unit tests for revision decoding, clock ids and address helpers.

use super::*;

#[test]
fn xhci() {
    assert_eq!(xhci_address(1, 0, 0), 0x10_0000);
    assert_eq!(xhci_address(2, 3, 1), (2 << 20) | (3 << 15) | (1 << 12));
}

#[test]
fn revision() {
    let r = BoardRevision(0x00c0_3141);
    assert_eq!(r.board_type(), 0x14);
    assert_eq!(r.board(), Board::Cm4);
    assert_eq!(r.board_name(), "Compute Module 4");
    assert_eq!(BoardRevision(0x00d0_3114).board(), Board::Pi4B);
    assert_eq!(BoardRevision(0x00c0_3130).board(), Board::Pi400);
    assert_eq!(Board::from_type(0x12), Board::Other(0x12));
    assert!(Board::Pi400.has_onboard_vl805());
    assert!(!Board::Cm4.has_onboard_vl805());
    assert_eq!(r.memory_mib(), Some(4096));
    assert_eq!(BoardRevision(0x00F0_0000).memory_mib(), None);
    assert_eq!(r.pcb_revision(), 1);
    assert_eq!(r.processor(), 3);
    assert_eq!(r.manufacturer(), 0);
}

#[test]
fn clock_ids() {
    assert_eq!(Clock::from_id(12), Some(Clock::Emmc2));
    assert_eq!(Clock::from_id(99), None);
}

#[test]
fn bus_conversion() {
    assert_eq!(bus_to_phys(0xFE40_0000), 0x3E40_0000);
    assert_eq!(bus_to_phys(0x3E40_0000), 0x3E40_0000);
}

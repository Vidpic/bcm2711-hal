//! Unit tests for the pure parts: TRBs, rings, contexts, CDBs, memory layout.

use super::mem::{Mem, RingMem};
use super::ring::{EventRing, Ring};
use super::trb::{TRB_CYCLE, TRB_DIR_IN, TRB_IDT, TRB_TC, with_type};
use super::*;
use crate::usb_host::SetupPacket;
use std::vec;

#[test]
fn dcis() {
    assert_eq!(dci(0x00), 1);
    assert_eq!(dci(0x80), 1);
    assert_eq!(dci(0x01), 2);
    assert_eq!(dci(0x81), 3);
    assert_eq!(dci(0x8F), 31);
}

#[test]
fn setup_trbs() {
    let get = SetupPacket::get_descriptor(1, 0, 18);
    let t = Trb::setup(get);
    assert_eq!(t.kind(), trb_type::SETUP);
    assert_eq!(t.status, 8);
    assert_eq!((t.control >> 16) & 3, 3); // IN data stage
    assert_ne!(t.control & TRB_IDT, 0);
    assert_eq!(t.param.to_le_bytes(), get.to_bytes());
    let set = SetupPacket {
        request_type: 0,
        request: 9,
        value: 1,
        index: 0,
        length: 0,
    };
    assert_eq!((Trb::setup(set).control >> 16) & 3, 0);
    // Status: IN after OUT/no data, OUT after IN data.
    assert_ne!(Trb::status(false, false).control & TRB_DIR_IN, 0);
    assert_eq!(Trb::status(true, true).control & TRB_DIR_IN, 0);
    assert_ne!(Trb::status(false, true).control & TRB_DIR_IN, 0);
}

#[test]
fn ring_wraps_with_cycle_toggle() {
    let mut mem = vec![Trb::default(); 8];
    let mut r = Ring::empty();
    unsafe { r.init(mem.as_mut_ptr(), 8) };
    let base = mem.as_ptr() as u64;
    assert_eq!(r.enqueue_pointer(), base | 1);
    for i in 0..7 {
        let a = r.push(Trb::normal(0x1000, 8));
        assert_eq!(a, base + 16 * i);
    }
    // Wrapped past the link TRB: cycle now 0, link handed over with 1.
    assert_eq!(r.enqueue_pointer(), base);
    assert_eq!(mem[7].kind(), trb_type::LINK);
    assert_eq!(mem[7].control & TRB_CYCLE, 1);
    assert_eq!(mem[7].control & TRB_TC, TRB_TC);
    assert_eq!(mem[7].param, base);
    let a = r.push(Trb::normal(0, 0));
    assert_eq!(a, base);
    assert_eq!(mem[0].control & TRB_CYCLE, 0);
}

#[test]
fn reserve_pads_with_noops() {
    let mut mem = vec![Trb::default(); 8];
    let mut r = Ring::empty();
    unsafe { r.init(mem.as_mut_ptr(), 8) };
    for _ in 0..5 {
        r.push(Trb::normal(0, 0));
    }
    // 2 slots left before the link: a 3-TRB TD must start after it.
    r.reserve(3, trb_type::NOOP);
    assert_eq!(r.idx, 0);
    assert!(!r.cycle);
    assert_eq!(mem[5].kind(), trb_type::NOOP);
    assert_eq!(mem[6].kind(), trb_type::NOOP);
    // Fits: no padding.
    r.reserve(3, trb_type::NOOP);
    assert_eq!(r.idx, 0);
}

#[test]
fn event_ring_consumer() {
    let mut mem = vec![Trb::default(); 4];
    let mut e = EventRing {
        base: mem.as_mut_ptr(),
        len: 4,
        idx: 0,
        cycle: true,
    };
    assert!(e.peek().is_none());
    mem[0].control = with_type(trb_type::COMMAND_COMPLETION) | 1;
    assert_eq!(e.peek().unwrap().kind(), trb_type::COMMAND_COMPLETION);
    for _ in 0..4 {
        e.advance();
    }
    assert!(!e.cycle);
    // Old cycle-1 TRB at index 0 is not valid in the second lap.
    assert!(e.peek().is_none());
}

#[test]
fn intervals() {
    // HS/SS: bInterval - 1.
    assert_eq!(interrupt_interval(Speed::High, 4), 3);
    assert_eq!(interrupt_interval(Speed::Super, 1), 0);
    assert_eq!(interrupt_interval(Speed::High, 20), 15);
    // FS/LS: ms -> log2(ms * 8).
    assert_eq!(interrupt_interval(Speed::Full, 1), 3);
    assert_eq!(interrupt_interval(Speed::Low, 10), 6); // 80 -> 6
    assert_eq!(interrupt_interval(Speed::Full, 255), 10);
}

#[test]
fn contexts() {
    let ep = endpoint_context(6, 512, 3, 0, 0x1234_5000 | 1);
    assert_eq!(ep[1], 3 << 1 | 6 << 3 | 3 << 8 | 512 << 16);
    assert_eq!(ep[2], 0x1234_5001);
    assert_eq!(ep[4] & 0xFFFF, 3072);
    let int = endpoint_context(7, 8, 0, 6, 0);
    assert_eq!(int[0] >> 16 & 0xFF, 6);
    assert_eq!(int[4], 8 | 8 << 16);

    let root = Topology::root(2);
    let s = slot_context(root, Speed::High, 1);
    assert_eq!(s[0], 3 << 20 | 1 << 27);
    assert_eq!(s[1], 2 << 16);
    // FS keyboard on port 3 of a HS hub (slot 5) on root port 2.
    let child = root.child(5, Speed::High, 3, Speed::Full).unwrap();
    assert_eq!(child.route, 3);
    assert_eq!(child.tt, Some((5, 3)));
    let s = slot_context(child, Speed::Full, 1);
    assert_eq!(s[0] & 0xF_FFFF, 3);
    assert_eq!(s[2], 5 | 3 << 8);
    // Second tier: port 1 of a hub on port 3.
    let grand = child.child(6, Speed::Full, 1, Speed::Low).unwrap();
    assert_eq!(grand.route, 0x13);
    assert_eq!(grand.tt, Some((5, 3)));
}

#[test]
fn speeds() {
    assert_eq!(Speed::from_id(3), Some(Speed::High));
    assert_eq!(Speed::from_id(0), None);
    for s in [
        Speed::Low,
        Speed::Full,
        Speed::High,
        Speed::Super,
        Speed::SuperPlus,
    ] {
        assert_eq!(Speed::from_id(s.id()), Some(s));
    }
}

#[test]
fn scsi_cdb() {
    assert_eq!(
        msd::rw10(0x28, 0x0102_0304, 8),
        [0x28, 0, 1, 2, 3, 4, 0, 0, 8, 0]
    );
}

#[test]
fn memory_layout() {
    // Rings never cross 64 KiB; the bounce buffer is one TRB's worth.
    assert_eq!(core::mem::align_of::<RingMem>(), 1024);
    assert_eq!(size_of::<RingMem>(), 1024);
    assert_eq!(core::mem::offset_of!(Mem, bounce), 0);
    assert_eq!(core::mem::offset_of!(Mem, event) % 4096, 0);
}

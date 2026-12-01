//! Host-side unit tests of descriptor parsing and the channel state machine.

use super::channel::Outcome::{Fail, Retry};
use super::channel::*;
use super::hw::*;
use super::irq::*;
use super::*;

#[test]
fn setup_packet_bytes() {
    let s = SetupPacket::get_descriptor(descriptor_type::CONFIGURATION, 0, 0x0109);
    assert_eq!(s.to_bytes(), [0x80, 6, 0, 2, 0, 0, 0x09, 0x01]);
    assert!(s.is_in());
}

#[test]
fn parse_descriptors() {
    // Configuration (9) + interface (9) + 2 endpoints (7 each), a
    // typical bulk-only mass storage device.
    let cfg = [
        9, 2, 32, 0, 1, 1, 0, 0x80, 50, //
        9, 4, 0, 0, 2, 8, 6, 0x50, 0, //
        7, 5, 0x81, 2, 0x00, 0x02, 0, //
        7, 5, 0x02, 2, 0x00, 0x02, 0,
    ];
    let v: std::vec::Vec<_> = parse_configuration(&cfg).collect();
    assert_eq!(v.len(), 3);
    match v[0] {
        Descriptor::Interface(i) => assert_eq!((i.class, i.subclass, i.protocol), (8, 6, 0x50)),
        _ => panic!(),
    }
    match v[1] {
        Descriptor::Endpoint(e) => {
            assert!(e.is_in());
            assert_eq!(
                (e.number(), e.kind, e.max_packet_size),
                (1, EndpointType::Bulk, 512)
            );
        }
        _ => panic!(),
    }
    // Truncated input stops cleanly.
    assert_eq!(parse_configuration(&cfg[..20]).count(), 1);
}

#[test]
fn device_descriptor() {
    let d = [
        18, 1, 0, 2, 0, 0, 0, 64, 0x09, 0x12, 0x01, 0x00, 0x00, 0x01, 1, 2, 3, 1,
    ];
    let p = DeviceDescriptor::parse(&d).unwrap();
    assert_eq!(
        (p.vendor_id, p.product_id, p.max_packet_size0),
        (0x1209, 1, 64)
    );
    assert_eq!(DeviceDescriptor::parse(&d[..10]), Err(Error::BadDescriptor));
}

#[test]
fn halt_classification() {
    assert!(classify(HCINT_XFERCOMP | HCINT_CHHLTD).is_ok());
    assert!(matches!(
        classify(HCINT_STALL | HCINT_CHHLTD),
        Err(Fail(Error::Stall))
    ));
    assert!(matches!(
        classify(HCINT_NAK | HCINT_CHHLTD),
        Err(Fail(Error::Nak))
    ));
    assert!(matches!(classify(HCINT_XACTERR | HCINT_CHHLTD), Err(Retry)));
    // Halted without a reason: restart (Circle).
    assert!(matches!(classify(HCINT_CHHLTD), Err(Retry)));
    assert_eq!(HPRT0_W1C & HPRT0_PWR, 0);
}

#[test]
fn hprt_ack_never_disables_the_port() {
    let p = HPRT0_CONNSTS | HPRT0_ENA | HPRT0_CONNDET | HPRT0_PWR | 1 << HPRT0_SPD_SHIFT;
    let w = hprt_ack(p);
    assert_eq!(w & HPRT0_ENA, 0);
    let changes = HPRT0_CONNDET | HPRT0_ENCHNG | HPRT0_OVRCURRCHNG;
    assert_eq!(w & changes, changes);
    assert_ne!(w & HPRT0_PWR, 0);
    assert_eq!(port_speed(p), Speed::Full);
}

#[test]
fn channel_allocation() {
    let mut c = [Chan::FREE; 4];
    assert_eq!(alloc(&c), Some(0));
    c[0].state = ChanState::Active;
    c[1].state = ChanState::Stuck;
    assert_eq!(alloc(&c), Some(2));
    c[2].state = ChanState::Done(Ok(0), Pid::Data0);
    c[3].state = ChanState::WaitFrame(5);
    assert_eq!(alloc(&c), None);
}

fn dev(speed: Speed) -> Device {
    Device {
        address: 1,
        speed,
        max_packet0: 64,
        descriptor: DeviceDescriptor::default(),
        config: [0; MAX_CONFIG_LEN],
        config_len: 0,
        configuration_value: 1,
        toggles: [Pid::Data0; 32],
    }
}

#[test]
fn control_stages() {
    let d = dev(Speed::High);
    let mut c = Chan::FREE;
    c.req = Req::new(&d, 0, EndpointType::Control, 64, true, 18);
    c.req.stage = Stage::Setup;
    let p = stage_params(&c.req);
    assert_eq!(
        (p.dir_in, p.pid, p.len, p.offset),
        (false, Pid::Setup, 8, SETUP_OFF)
    );
    assert_eq!(
        on_halt(&mut c, HCINT_XFERCOMP | HCINT_CHHLTD, 0),
        Next::Restart
    );
    assert_eq!(c.req.stage, Stage::Data);
    let p = stage_params(&c.req);
    // IN data in whole packets, DATA1.
    assert_eq!(
        (p.dir_in, p.pid, p.len, p.packets),
        (true, Pid::Data1, 64, 1)
    );
    // 18 of 64 bytes received: 46 left in XFERSIZE.
    assert_eq!(
        on_halt(&mut c, HCINT_XFERCOMP | HCINT_CHHLTD, 46),
        Next::Restart
    );
    assert_eq!((c.req.stage, c.req.bytes), (Stage::Status, 18));
    let p = stage_params(&c.req);
    assert_eq!((p.dir_in, p.pid, p.len), (false, Pid::Data1, 0));
    assert!(matches!(
        on_halt(&mut c, HCINT_XFERCOMP | HCINT_CHHLTD, 0),
        Next::Done(Ok(18), _)
    ));
    // No data stage: SETUP, then an IN status stage.
    let mut c = Chan::FREE;
    c.req = Req::new(&d, 0, EndpointType::Control, 64, false, 0);
    c.req.stage = Stage::Setup;
    assert_eq!(
        on_halt(&mut c, HCINT_XFERCOMP | HCINT_CHHLTD, 0),
        Next::Restart
    );
    assert_eq!(c.req.stage, Stage::Status);
    assert!(stage_params(&c.req).dir_in);
}

#[test]
fn bulk_toggle_and_errors() {
    let d = dev(Speed::High);
    let mut c = Chan::FREE;
    c.req = Req::new(&d, 1, EndpointType::Bulk, 512, false, 1000);
    // The core reports the next PID in HCTSIZ; the driver takes it over.
    let tsiz = (Pid::Data1 as u32) << HCTSIZ_PID_SHIFT;
    assert_eq!(
        on_halt(&mut c, HCINT_XFERCOMP | HCINT_CHHLTD, tsiz),
        Next::Done(Ok(1000), Pid::Data1)
    );
    // Transaction errors: three restarts, then an error.
    for _ in 0..3 {
        assert_eq!(
            on_halt(&mut c, HCINT_XACTERR | HCINT_CHHLTD, 0),
            Next::Restart
        );
    }
    assert_eq!(
        on_halt(&mut c, HCINT_XACTERR | HCINT_CHHLTD, 0),
        Next::Done(Err(Error::Transaction), Pid::Data0)
    );
    c.cancel = true;
    assert!(matches!(
        on_halt(&mut c, HCINT_XFERCOMP, 0),
        Next::Done(Err(Error::Timeout), _)
    ));
}

#[test]
fn interrupt_in_nak() {
    let d = dev(Speed::Low);
    let ep = EndpointDescriptor {
        address: 0x81,
        kind: EndpointType::Interrupt,
        max_packet_size: 8,
        interval: 10,
    };
    let mut c = Chan::FREE;
    c.req = Req::periodic_in(&d, &ep, 8, true);
    assert_eq!(c.req.interval, 10);
    assert_eq!(on_halt(&mut c, HCINT_NAK | HCINT_CHHLTD, 0), Next::Later);
    c.req.periodic = false;
    assert_eq!(
        on_halt(&mut c, HCINT_NAK | HCINT_CHHLTD, 0),
        Next::Done(Err(Error::Nak), Pid::Data0)
    );
    assert_eq!(interval_frames(Speed::High, 4), 8);
    assert_eq!(interval_frames(Speed::Full, 0), 1);
}

#[test]
fn event_queue() {
    let mut e = Events::new();
    assert_eq!(e.pop(), None);
    for _ in 0..9 {
        e.push(PortEvent::Connected);
    }
    e.push(PortEvent::Disconnected);
    let mut n = 0;
    let mut last = None;
    while let Some(x) = e.pop() {
        n += 1;
        last = Some(x);
    }
    assert_eq!((n, last), (8, Some(PortEvent::Disconnected)));
}

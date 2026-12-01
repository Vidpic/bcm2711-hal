//! Host-side unit tests of the pure bookkeeping.

use super::bus::ep_type_bits;
use super::fifo::*;
use super::hw::ep0_mps_code;
use super::*;
use usb_device::UsbError;
use usb_device::endpoint::EndpointType;

#[test]
fn cdc_acm_layout() {
    // usb-device's EP0 (64 bytes) plus usbd-serial's endpoints.
    let mut f = FifoAllocator::new(1024);
    assert_eq!(f.alloc_rx(64).unwrap(), (0, 16));
    f.alloc_tx(0, 64).unwrap();
    f.alloc_tx(1, 8).unwrap(); // notification: 8 bytes -> 16 words minimum
    assert_eq!(f.alloc_rx(64).unwrap(), (16, 16));
    f.alloc_tx(2, 64).unwrap();

    let (rx, tx) = f.layout();
    assert_eq!(rx, 32 + RX_FIFO_EXTRA_WORDS);
    assert_eq!(tx[0], (62, 16));
    assert_eq!(tx[1], (78, 16));
    assert_eq!(tx[2], (94, 16));
    assert_eq!(tx[3], (110, 0));
}

#[test]
fn tx_fifo_twice_or_too_big_fails() {
    let mut f = FifoAllocator::new(1024);
    f.alloc_tx(1, 64).unwrap();
    assert_eq!(f.alloc_tx(1, 64), Err(UsbError::InvalidEndpoint));
    assert_eq!(
        f.alloc_tx(2, (FIFO_DEPTH_WORDS * 4) as u16),
        Err(UsbError::EndpointMemoryOverflow)
    );
}

#[test]
fn rx_buffer_limited_by_memory() {
    let mut f = FifoAllocator::new(20);
    f.alloc_rx(64).unwrap();
    assert_eq!(f.alloc_rx(64), Err(UsbError::EndpointMemoryOverflow));
}

#[test]
fn endpoint_numbers() {
    let mut bitmap = 0u8;
    assert_eq!(alloc_number(&mut bitmap, Some(0)), Ok(0));
    assert_eq!(alloc_number(&mut bitmap, None), Ok(1));
    assert_eq!(
        alloc_number(&mut bitmap, Some(1)),
        Err(UsbError::InvalidEndpoint)
    );
    for n in 2..ENDPOINT_COUNT {
        assert_eq!(alloc_number(&mut bitmap, None), Ok(n));
    }
    assert_eq!(
        alloc_number(&mut bitmap, None),
        Err(UsbError::EndpointOverflow)
    );
    assert_eq!(
        alloc_number(&mut 0, Some(ENDPOINT_COUNT)),
        Err(UsbError::InvalidEndpoint)
    );
}

#[test]
fn out_buffer_read() {
    let mut mem = [0u32; 4];
    let mut b = OutBuffer {
        ptr: mem.as_mut_ptr(),
        words: 4,
        size: 0,
        state: BufferState::Empty,
    };
    let mut out = [0u8; 16];
    assert_eq!(b.read_packet(&mut out), Err(UsbError::WouldBlock));
    b.words_mut()[0] = u32::from_ne_bytes(*b"abcd");
    b.words_mut()[1] = u32::from_ne_bytes(*b"ef\0\0");
    b.size = 6;
    b.state = BufferState::DataOut;
    assert_eq!(b.read_packet(&mut out[..5]), Err(UsbError::BufferOverflow));
    assert_eq!(b.read_packet(&mut out), Ok(6));
    assert_eq!(&out[..6], b"abcdef");
    assert_eq!(b.state, BufferState::Empty);
}

#[test]
fn field_codes() {
    assert_eq!(ep0_mps_code(64), 0);
    assert_eq!(ep0_mps_code(8), 3);
    assert_eq!(ep_type_bits(EndpointType::Bulk), 2);
    assert_eq!(ep_type_bits(EndpointType::Interrupt), 3);
}

#[test]
fn register_offsets() {
    assert_eq!(reg::diepctl(1), 0x920);
    assert_eq!(reg::dtxfsts(0), 0x918);
    assert_eq!(reg::doeptsiz(2), 0xB50);
    assert_eq!(reg::dieptxf(1), 0x104);
    assert_eq!(reg::fifo(0), 0x1000);
    assert_eq!(reg::fifo(3), 0x4000);
}

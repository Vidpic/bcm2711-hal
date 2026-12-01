//! Unit tests of the DMA module.

use super::channel::check_peripheral_len;
use super::normal::two_d_extent;
use super::*;

#[test]
fn layouts() {
    assert_eq!(core::mem::size_of::<ControlBlock>(), 32);
    assert_eq!(core::mem::align_of::<ControlBlock>(), 32);
    assert_eq!(core::mem::size_of::<Dma4ControlBlock>(), 32);
    assert_eq!(core::mem::align_of::<Dma4ControlBlock>(), 32);
}

#[test]
fn ti_bits() {
    let cb = ControlBlock::to_peripheral(0xC000_1000, 0x7E20_1000, 64, Dreq::Uart0Tx);
    // SRC_INC | DEST_DREQ | WAIT_RESP | PERMAP 12
    assert_eq!(cb.ti, (1 << 8) | (1 << 6) | (1 << 3) | (12 << 16));
    let cb = ControlBlock::memcpy(0xC000_0000, 0xC000_1000, 256).with_interrupt();
    assert_eq!(
        cb.ti,
        1 | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 8) | (1 << 9)
    );
    let cb = ControlBlock::memcpy(0xC000_0004, 0xC000_1000, 256);
    assert_eq!(cb.ti & ((1 << 5) | (1 << 9)), 0);
    let cb = cb.with_burst(4).with_waits(3);
    assert_eq!((cb.ti >> 12) & 0xF, 3);
    assert_eq!((cb.ti >> 21) & 0x1F, 3);
}

#[test]
fn two_d() {
    let cb = ControlBlock::memcpy(0, 0, 0).with_2d(16, 4, 16, -8);
    assert_eq!(cb.length, (3 << 16) | 16);
    assert_eq!(cb.stride, (0xFFF8 << 16) | 16);
    assert_eq!(cb.ti & 2, 2);
    assert_eq!(two_d_extent(16, 4, 32, 16), Ok((3 * 32 + 16, 64)));
    assert_eq!(two_d_extent(16, 0, 32, 16), Err(Error::Empty));
    assert_eq!(two_d_extent(16, 2, 8, 16), Err(Error::NotSupported));
}

#[test]
fn dma4_cb() {
    let cb = Dma4ControlBlock::memcpy(0x1_2345_6780, 0x100, 0x40).with_next_address(0x2000);
    assert_eq!(cb.src, 0x2345_6780);
    assert_eq!(cb.srci & 0xFF, 0x01);
    // INC | 128-bit
    assert_eq!(cb.srci >> 8, (1 << 4) | (2 << 5));
    assert_eq!(cb.next_cb, 0x2000 >> 5);
    assert_eq!(cb.ti, 1 << 2);
    let cb = Dma4ControlBlock::to_peripheral(0x1000, 0x4_7E20_1000, 8, Dreq::Uart0Tx);
    assert_eq!(cb.ti, (1 << 2) | (1 << 3) | (12 << 9) | (1 << 15));
    // Address bits 39:32 = 4, no increment, 32-bit.
    assert_eq!(cb.desti, 0x04);
    assert_eq!(cb.dest, 0x7E20_1000);
}

#[test]
fn addresses() {
    assert_eq!(dma4_address(0xFE20_1000), Some(0x4_7E20_1000));
    assert_eq!(dma4_address(0x1000), Some(0x1000));
    assert_eq!(dma4_address(0x1_0000_0000), Some(0x1_0000_0000));
    assert_eq!(dma4_address(0xFF80_0000), None);
}

#[test]
fn irqs_and_dreqs() {
    assert_eq!(<Channel<0> as DmaChannel>::VC_IRQ, 16);
    assert_eq!(<Channel<6> as DmaChannel>::VC_IRQ, 22);
    assert_eq!(<Channel<8> as DmaChannel>::VC_IRQ, 23);
    assert_eq!(<Channel<10> as DmaChannel>::VC_IRQ, 24);
    assert_eq!(<Dma4Channel<11> as DmaChannel>::VC_IRQ, 25);
    assert_eq!(<Dma4Channel<14> as DmaChannel>::VC_IRQ, 28);
    assert_eq!(Dreq::from_number(31), Some(Dreq::Uart4Rx));
    assert_eq!(Dreq::from_number(12), Some(Dreq::Uart0Tx));
    assert_eq!(Dreq::from_number(32), None);
    assert!(Channels::is_free(0x37F5, 5));
    assert!(!Channels::is_free(0x37F5, 1));
}

#[cfg(feature = "async")]
#[test]
fn async_irq_lines() {
    use crate::interrupt::IrqId;
    assert_eq!(async_irq::irq_of(0), IrqId(96 + 16));
    assert_eq!(async_irq::irq_of(7), async_irq::irq_of(8));
    assert_eq!(async_irq::irq_of(9), IrqId(96 + 24));
    assert_eq!(async_irq::irq_of(11), IrqId(96 + 25));
    assert_eq!(async_irq::irq_of(14), IrqId(96 + 28));
}

#[test]
fn lite_limits() {
    let ch = Channel::<7> { _private: () };
    let cb = ControlBlock::memcpy(0, 0, 0x1_0000);
    assert_eq!(ch.check(&cb), Err(Error::TooLong));
    assert_eq!(
        ch.check(&ControlBlock::memcpy(0, 0, 16).with_2d(4, 4, 0, 0)),
        Err(Error::NotSupported)
    );
    assert_eq!(ch.check(&ControlBlock::memcpy(0, 0, 0xFFFF)), Ok(()));
    let ch = Channel::<0> { _private: () };
    assert_eq!(ch.check(&cb), Ok(()));
    assert_eq!(check_peripheral_len(0, 6), Err(Error::Misaligned));
}

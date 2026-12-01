//! Unit tests of the PCIe module.

use super::enumerate::align_up;
use super::mdio::mdio_packet;
use super::regs::{MDIO_CMD_READ, MDIO_CMD_WRITE, MSI_DATA_CONFIG_VAL_8, MSI_DATA_CONFIG_VAL_32};
use super::window::round_pow2;
use super::*;

#[test]
fn ibar_size_encoding() {
    assert_eq!(encode_ibar_size(4 << 10), 0x1C);
    assert_eq!(encode_ibar_size(32 << 10), 0x1F);
    assert_eq!(encode_ibar_size(64 << 10), 1);
    // 4 GiB (3 GiB rounded up): log2 32 - 15 = 17.
    assert_eq!(encode_ibar_size(round_pow2(INBOUND_SIZE)), 17);
    assert_eq!(encode_ibar_size(1 << 37), 0);
    assert_eq!(encode_ibar_size(0), 0);
}

#[test]
fn rounding() {
    assert_eq!(round_pow2(INBOUND_SIZE), 1 << 32);
    assert_eq!(round_pow2(1 << 20), 1 << 20);
    assert_eq!(align_up(0xF800_0010, 0x1000), 0xF800_1000);
}

#[test]
fn bdf_encoding() {
    // The VL805 address Linux hard-codes.
    assert_eq!(Bdf::new(1, 0, 0).encode(), 0x10_0000);
    assert_eq!(Bdf::new(2, 3, 1).encode(), 2 << 20 | 3 << 15 | 1 << 12);
}

#[test]
fn windows() {
    assert_eq!(cpu_address(OUTBOUND_PCI), Some(OUTBOUND_CPU));
    assert_eq!(cpu_address(OUTBOUND_PCI + OUTBOUND_SIZE), None);
    assert_eq!(dma_address(0x1000), Some(0x1000));
    assert_eq!(dma_address(INBOUND_SIZE), None);
    assert_eq!(OUTBOUND_CPU >> 30, 24);
}

#[test]
fn msi_data() {
    assert_eq!(msi::message_data(0), 0x6540);
    assert_eq!(msi::message_data(31), 0x655F);
    // DATA_CONFIG: the upper 16 bits mask data[15:5] for 32 vectors and
    // the lower 16 match the base.
    assert_eq!(MSI_DATA_CONFIG_VAL_32 & 0xFFFF, msi::DATA_BASE as u32);
    assert_eq!(!(MSI_DATA_CONFIG_VAL_32 >> 16) & 0xFFFF, 0x1F);
    assert_eq!(!(MSI_DATA_CONFIG_VAL_8 >> 16) & 0xFFFF, 0x7);
}

#[test]
fn mdio_packets() {
    assert_eq!(mdio_packet(0, 0x1F, MDIO_CMD_WRITE), 0x1F);
    assert_eq!(mdio_packet(0, 0x2, MDIO_CMD_READ), 0x0010_0002);
}

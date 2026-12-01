//! Outbound and inbound address windows and their address conversions.

// --- Windows (Linux bcm2711.dtsi, pcie0) ----------------------------------

/// CPU address of the outbound memory window.
pub const OUTBOUND_CPU: u64 = 0x6_0000_0000;
/// PCI address the outbound window starts at.
pub const OUTBOUND_PCI: u64 = 0xF800_0000;
/// Size of the outbound window (64 MiB).
pub const OUTBOUND_SIZE: u64 = 0x0400_0000;
/// RAM reachable by inbound (device) DMA, from address 0 (3 GiB).
pub const INBOUND_SIZE: u64 = 0xC000_0000;
/// Conservative upper bound for PCIe DMA buffers (960 MiB), from FreeBSD's
/// `bcm2838_pci.c` (`DMA_HIGH_LIMIT`), see the module docs.
pub const DMA_CONSERVATIVE_LIMIT: u64 = 0x3C00_0000;

/// Converts a CPU physical RAM address to the PCI address a device must
/// use for DMA (identity in the first 3 GiB). `None` above that.
pub const fn dma_address(phys: u64) -> Option<u64> {
    if phys < INBOUND_SIZE {
        Some(phys)
    } else {
        None
    }
}

/// Converts a PCI memory address inside the outbound window to the CPU
/// address it is reached at.
pub const fn cpu_address(pci: u64) -> Option<u64> {
    if pci >= OUTBOUND_PCI && pci < OUTBOUND_PCI + OUTBOUND_SIZE {
        Some(pci - OUTBOUND_PCI + OUTBOUND_CPU)
    } else {
        None
    }
}

/// Size code of an inbound BAR (`brcm_pcie_encode_ibar_size` in U-Boot):
/// 4-32 KiB → 0x1C-0x1F, 64 KiB-64 GiB → log2 - 15, else 0 (disabled).
pub const fn encode_ibar_size(size: u64) -> u32 {
    if size == 0 {
        return 0;
    }
    let log2 = 63 - size.leading_zeros();
    if log2 >= 12 && log2 <= 15 {
        log2 - 12 + 0x1C
    } else if log2 >= 16 && log2 <= 36 {
        log2 - 15
    } else {
        0
    }
}

/// Rounds up to a power of two (`brcm_ibar_round_size`).
pub(super) const fn round_pow2(size: u64) -> u64 {
    if size <= 1 {
        1
    } else {
        1 << (64 - (size - 1).leading_zeros())
    }
}

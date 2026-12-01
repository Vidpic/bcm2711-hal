//! Register sequences shared by both drivers: core bring-up, endpoint
//! (de)activation and FIFO sizing.

use super::{ENDPOINT_COUNT, TRDT_UTMI_8BIT, reg, spin_until};
use crate::pac::Mmio;

/// MPS code of EP0 (D{I,O}EPCTL0 bits 1:0).
pub(super) fn ep0_mps_code(max_packet_size: u16) -> u32 {
    match max_packet_size {
        8 => 0b11,
        16 => 0b10,
        32 => 0b01,
        64 => 0b00,
        other => panic!("unsupported EP0 size: {}", other),
    }
}

/// Activates IN endpoint `n` (EPTYPE `type_bits`, NAK until data is
/// queued) with its own TX FIFO.
pub(super) fn configure_in_raw(r: Mmio, n: usize, type_bits: u32, max_packet_size: u16) {
    if n == 0 {
        r.write(
            reg::diepctl(0),
            ep0_mps_code(max_packet_size) | reg::EPCTL_SNAK,
        );
        r.write(reg::dieptsiz(0), max_packet_size as u32);
    } else {
        r.write(
            reg::diepctl(n),
            reg::EPCTL_SNAK
                | reg::EPCTL_USBACTEP
                | (type_bits << reg::EPCTL_EPTYPE_SHIFT)
                | reg::EPCTL_SETD0PID
                | ((n as u32) << reg::EPCTL_TXFNUM_SHIFT)
                | (max_packet_size as u32 & reg::EPCTL_MPS_MASK),
        );
    }
}

/// Activates and arms OUT endpoint `n` (EP0: one SETUP plus one data
/// packet).
pub(super) fn configure_out_raw(r: Mmio, n: usize, type_bits: u32, max_packet_size: u16) {
    let ep = EndpointRaw {
        type_bits,
        max_packet_size,
    };
    if n == 0 {
        // One SETUP packet, one data packet.
        r.write(
            reg::doeptsiz(0),
            (1 << reg::EPTSIZ_MC_SHIFT)
                | (1 << reg::EPTSIZ_PKTCNT_SHIFT)
                | ep.max_packet_size as u32,
        );
        r.modify(
            reg::doepctl(0),
            reg::EPCTL0_MPS_MASK | reg::EPCTL_EPENA | reg::EPCTL_CNAK,
            ep0_mps_code(ep.max_packet_size) | reg::EPCTL_EPENA | reg::EPCTL_CNAK,
        );
    } else {
        r.write(
            reg::doepctl(n),
            reg::EPCTL_SETD0PID
                | reg::EPCTL_CNAK
                | reg::EPCTL_EPENA
                | reg::EPCTL_USBACTEP
                | (ep.type_bits << reg::EPCTL_EPTYPE_SHIFT)
                | (ep.max_packet_size as u32 & reg::EPCTL_MPS_MASK),
        );
    }
}

struct EndpointRaw {
    type_bits: u32,
    max_packet_size: u16,
}

/// Deactivates one endpoint half: clears USBACTEP, disables a pending
/// transfer (not on EP0) and clears its interrupt flags.
pub(super) fn deactivate(r: Mmio, ctl: usize, int: usize, n: usize) {
    r.clear_bits(ctl, reg::EPCTL_USBACTEP);
    if n != 0 && r.read(ctl) & reg::EPCTL_EPENA != 0 {
        r.set_bits(ctl, reg::EPCTL_EPDIS);
    }
    r.write(int, 0xFF);
}

/// Sizes the FIFOs from `layout` and flushes them all.
pub(super) fn apply_fifo_layout(r: Mmio, layout: (usize, [(usize, usize); ENDPOINT_COUNT])) {
    let (rx_words, tx) = layout;
    r.write(reg::GRXFSIZ, rx_words as u32);
    r.write(reg::GNPTXFSIZ, ((tx[0].1 as u32) << 16) | tx[0].0 as u32);
    for (i, &(start, words)) in tx.iter().enumerate().skip(1) {
        r.write(reg::dieptxf(i), ((words as u32) << 16) | start as u32);
    }
    r.modify(
        reg::GRSTCTL,
        reg::GRSTCTL_RXFFLSH | reg::GRSTCTL_TXFFLSH | reg::GRSTCTL_TXFNUM_MASK,
        reg::GRSTCTL_RXFFLSH
            | reg::GRSTCTL_TXFFLSH
            | (reg::GRSTCTL_TXFNUM_ALL << reg::GRSTCTL_TXFNUM_SHIFT),
    );
    spin_until(|| r.read(reg::GRSTCTL) & (reg::GRSTCTL_RXFFLSH | reg::GRSTCTL_TXFFLSH) == 0);
}

/// Brings the core up in device mode at full speed over the UTMI+ PHY,
/// unmasks the device interrupts and connects (D+ pull-up). Call inside a
/// critical section.
pub(super) fn core_init(r: Mmio) {
    spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_AHBIDLE != 0);

    // Device mode, no SRP, timeout calibration 1.
    r.modify(
        reg::GUSBCFG,
        reg::GUSBCFG_SRPCAP | reg::GUSBCFG_TOUTCAL_MASK | reg::GUSBCFG_FORCEDEVMODE,
        1 | reg::GUSBCFG_FORCEDEVMODE,
    );
    // 8-bit UTMI+ (not ULPI, not the FS serial PHY).
    r.modify(
        reg::GUSBCFG,
        reg::GUSBCFG_TERMSEL_DP_PULSE
            | reg::GUSBCFG_ULPI_FS_LS
            | reg::GUSBCFG_PHYSEL
            | reg::GUSBCFG_ULPI_UTMI_SEL
            | reg::GUSBCFG_PHYIF16
            | reg::GUSBCFG_TRDT_MASK,
        TRDT_UTMI_8BIT << reg::GUSBCFG_TRDT_SHIFT,
    );

    // Core soft reset.
    spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_AHBIDLE != 0);
    r.set_bits(reg::GRSTCTL, reg::GRSTCTL_CSFTRST);
    spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_CSFTRST == 0);

    // No VBUS sensing: force VBUS valid and B-session valid, as Linux'
    // dwc2 does for forced peripheral mode.
    r.set_bits(
        reg::GOTGCTL,
        reg::GOTGCTL_VBVALOEN
            | reg::GOTGCTL_VBVALOVAL
            | reg::GOTGCTL_BVALOEN
            | reg::GOTGCTL_BVALOVAL,
    );

    // PHY clock on.
    r.write(reg::PCGCTL, 0);

    r.set_bits(reg::DCTL, reg::DCTL_SFTDISCON);

    // Full speed, periodic frame interval 80%.
    r.modify(
        reg::DCFG,
        reg::DCFG_PERFRINT_MASK | reg::DCFG_DEVSPD_MASK,
        reg::DCFG_DEVSPD_FS,
    );

    r.write(reg::DIEPMSK, reg::DIEPMSK_XFERCOMPL);
    r.write(
        reg::GINTMSK,
        reg::GINT_USBRST
            | reg::GINT_ENUMDONE
            | reg::GINT_USBSUSP
            | reg::GINT_WKUPINT
            | reg::GINT_IEPINT
            | reg::GINT_RXFLVL,
    );
    r.write(reg::GINTSTS, 0xFFFF_FFFF);
    r.set_bits(reg::GAHBCFG, reg::GAHBCFG_GINT);

    // Connect.
    r.clear_bits(reg::DCTL, reg::DCTL_SFTDISCON);
}

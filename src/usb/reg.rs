//! Register offsets and bits (Linux' `drivers/usb/dwc2/hw.h`).

pub const GOTGCTL: usize = 0x000;
/// VBUS valid override enable / value, B-session valid override
/// enable / value.
pub const GOTGCTL_VBVALOEN: u32 = 1 << 2;
pub const GOTGCTL_VBVALOVAL: u32 = 1 << 3;
pub const GOTGCTL_BVALOEN: u32 = 1 << 6;
pub const GOTGCTL_BVALOVAL: u32 = 1 << 7;

pub const GAHBCFG: usize = 0x008;
pub const GAHBCFG_GINT: u32 = 1 << 0;

pub const GUSBCFG: usize = 0x00C;
pub const GUSBCFG_TOUTCAL_MASK: u32 = 0b111;
pub const GUSBCFG_PHYIF16: u32 = 1 << 3;
pub const GUSBCFG_ULPI_UTMI_SEL: u32 = 1 << 4;
pub const GUSBCFG_PHYSEL: u32 = 1 << 6;
pub const GUSBCFG_SRPCAP: u32 = 1 << 8;
pub const GUSBCFG_TRDT_SHIFT: u32 = 10;
pub const GUSBCFG_TRDT_MASK: u32 = 0xF << GUSBCFG_TRDT_SHIFT;
pub const GUSBCFG_ULPI_FS_LS: u32 = 1 << 17;
pub const GUSBCFG_TERMSEL_DP_PULSE: u32 = 1 << 22;
pub const GUSBCFG_FORCEDEVMODE: u32 = 1 << 30;

pub const GRSTCTL: usize = 0x010;
pub const GRSTCTL_CSFTRST: u32 = 1 << 0;
pub const GRSTCTL_RXFFLSH: u32 = 1 << 4;
pub const GRSTCTL_TXFFLSH: u32 = 1 << 5;
pub const GRSTCTL_TXFNUM_SHIFT: u32 = 6;
pub const GRSTCTL_TXFNUM_MASK: u32 = 0x1F << GRSTCTL_TXFNUM_SHIFT;
/// TXFNUM value selecting all TX FIFOs.
pub const GRSTCTL_TXFNUM_ALL: u32 = 0x10;
pub const GRSTCTL_AHBIDLE: u32 = 1 << 31;

pub const GINTSTS: usize = 0x014;
pub const GINTMSK: usize = 0x018;
pub const GINT_RXFLVL: u32 = 1 << 4;
pub const GINT_USBSUSP: u32 = 1 << 11;
pub const GINT_USBRST: u32 = 1 << 12;
pub const GINT_ENUMDONE: u32 = 1 << 13;
pub const GINT_IEPINT: u32 = 1 << 18;
pub const GINT_WKUPINT: u32 = 1 << 31;

pub const GRXSTSR: usize = 0x01C;
pub const GRXSTSP: usize = 0x020;
/// GRXSTS packet status values.
pub const PKTSTS_OUT_DATA: u32 = 0x2;
pub const PKTSTS_OUT_DONE: u32 = 0x3;
pub const PKTSTS_SETUP_DONE: u32 = 0x4;
pub const PKTSTS_SETUP_DATA: u32 = 0x6;

pub const GRXFSIZ: usize = 0x024;
pub const GNPTXFSIZ: usize = 0x028;
pub const GHWCFG2: usize = 0x048;
pub const GHWCFG3: usize = 0x04C;
/// TX FIFO size of IN endpoint `n` (n >= 1).
pub const fn dieptxf(n: usize) -> usize {
    0x100 + 4 * n
}

pub const DCFG: usize = 0x800;
pub const DCFG_DEVSPD_MASK: u32 = 0b11;
/// Full speed on a high-speed (UTMI+) PHY.
pub const DCFG_DEVSPD_FS: u32 = 0b01;
pub const DCFG_DEVADDR_SHIFT: u32 = 4;
pub const DCFG_DEVADDR_MASK: u32 = 0x7F << DCFG_DEVADDR_SHIFT;
pub const DCFG_PERFRINT_MASK: u32 = 0b11 << 11;

pub const DCTL: usize = 0x804;
pub const DCTL_SFTDISCON: u32 = 1 << 1;

pub const DIEPMSK: usize = 0x810;
pub const DIEPMSK_XFERCOMPL: u32 = 1 << 0;
pub const DAINTMSK: usize = 0x81C;

/// IN endpoint `n` registers.
pub const fn diepctl(n: usize) -> usize {
    0x900 + 0x20 * n
}
pub const fn diepint(n: usize) -> usize {
    0x908 + 0x20 * n
}
pub const fn dieptsiz(n: usize) -> usize {
    0x910 + 0x20 * n
}
pub const fn dtxfsts(n: usize) -> usize {
    0x918 + 0x20 * n
}
/// OUT endpoint `n` registers.
pub const fn doepctl(n: usize) -> usize {
    0xB00 + 0x20 * n
}
pub const fn doepint(n: usize) -> usize {
    0xB08 + 0x20 * n
}
pub const fn doeptsiz(n: usize) -> usize {
    0xB10 + 0x20 * n
}

/// D{I,O}EPCTL bits.
pub const EPCTL_MPS_MASK: u32 = 0x7FF;
/// MPS code field of EP0.
pub const EPCTL0_MPS_MASK: u32 = 0b11;
pub const EPCTL_USBACTEP: u32 = 1 << 15;
pub const EPCTL_EPTYPE_SHIFT: u32 = 18;
pub const EPCTL_STALL: u32 = 1 << 21;
pub const EPCTL_TXFNUM_SHIFT: u32 = 22;
pub const EPCTL_CNAK: u32 = 1 << 26;
pub const EPCTL_SNAK: u32 = 1 << 27;
pub const EPCTL_SETD0PID: u32 = 1 << 28;
pub const EPCTL_EPDIS: u32 = 1 << 30;
pub const EPCTL_EPENA: u32 = 1 << 31;

/// D{I,O}EPTSIZ fields.
pub const EPTSIZ_PKTCNT_SHIFT: u32 = 19;
pub const EPTSIZ_PKTCNT_MASK: u32 = 0x3FF << EPTSIZ_PKTCNT_SHIFT;
/// MC (IN) / SUPCNT (OUT EP0).
pub const EPTSIZ_MC_SHIFT: u32 = 29;

pub const EPINT_XFERCOMPL: u32 = 1 << 0;

pub const PCGCTL: usize = 0xE00;

/// Data FIFO of endpoint `n` (all OUT data is read through FIFO 0).
pub const fn fifo(n: usize) -> usize {
    0x1000 * (n + 1)
}

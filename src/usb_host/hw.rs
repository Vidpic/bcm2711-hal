//! DWC2 host-mode register offsets and bits.

// --- Core global registers (Linux dwc2 hw.h, EDK2 DwcHw.h) ---
pub(super) const GOTGCTL: usize = 0x000;
pub(super) const GAHBCFG: usize = 0x008;
pub(super) const GUSBCFG: usize = 0x00C;
pub(super) const GRSTCTL: usize = 0x010;
pub(super) const GINTSTS: usize = 0x014;
pub(super) const GRXFSIZ: usize = 0x024;
pub(super) const GNPTXFSIZ: usize = 0x028;
pub(super) const GHWCFG2: usize = 0x048;
pub(super) const HPTXFSIZ: usize = 0x100;
// --- Host registers ---
pub(super) const HCFG: usize = 0x400;
pub(super) const HFNUM: usize = 0x408;
pub(super) const HPRT0: usize = 0x440;
pub(super) const PCGCCTL: usize = 0xE00;
pub(super) const fn hcchar(ch: usize) -> usize {
    0x500 + 0x20 * ch
}
pub(super) const fn hcsplt(ch: usize) -> usize {
    0x504 + 0x20 * ch
}
pub(super) const fn hcint(ch: usize) -> usize {
    0x508 + 0x20 * ch
}
pub(super) const fn hcintmsk(ch: usize) -> usize {
    0x50C + 0x20 * ch
}
pub(super) const fn hctsiz(ch: usize) -> usize {
    0x510 + 0x20 * ch
}
pub(super) const fn hcdma(ch: usize) -> usize {
    0x514 + 0x20 * ch
}

pub(super) const GOTGCTL_HSTSETHNPEN: u32 = 1 << 10;
pub(super) const GAHBCFG_WAIT_AXI_WRITES: u32 = 1 << 4;
pub(super) const GAHBCFG_DMAEN: u32 = 1 << 5;
pub(super) const GUSBCFG_PHYIF16: u32 = 1 << 3;
pub(super) const GUSBCFG_ULPI_UTMI_SEL: u32 = 1 << 4;
pub(super) const GUSBCFG_PHYSEL: u32 = 1 << 6;
pub(super) const GUSBCFG_DDRSEL: u32 = 1 << 7;
pub(super) const GUSBCFG_SRPCAP: u32 = 1 << 8;
pub(super) const GUSBCFG_HNPCAP: u32 = 1 << 9;
pub(super) const GUSBCFG_TRDT_MASK: u32 = 0xF << 10;
pub(super) const GUSBCFG_ULPI_FSLS: u32 = 1 << 17;
pub(super) const GUSBCFG_ULPI_CLK_SUS_M: u32 = 1 << 19;
pub(super) const GUSBCFG_TERM_SEL_DL_PULSE: u32 = 1 << 22;
pub(super) const GUSBCFG_FORCEHOSTMODE: u32 = 1 << 29;
pub(super) const GUSBCFG_FORCEDEVMODE: u32 = 1 << 30;
pub(super) const GRSTCTL_CSFTRST: u32 = 1 << 0;
pub(super) const GRSTCTL_RXFFLSH: u32 = 1 << 4;
pub(super) const GRSTCTL_TXFFLSH: u32 = 1 << 5;
pub(super) const GRSTCTL_AHBIDLE: u32 = 1 << 31;
pub(super) const GINTSTS_CURMODE_HOST: u32 = 1 << 0;
pub(super) const HCFG_FSLSPCLKSEL_MASK: u32 = 0x3;

pub(super) const HPRT0_CONNSTS: u32 = 1 << 0;
pub(super) const HPRT0_CONNDET: u32 = 1 << 1;
pub(super) const HPRT0_ENA: u32 = 1 << 2;
pub(super) const HPRT0_ENCHNG: u32 = 1 << 3;
pub(super) const HPRT0_OVRCURRACT: u32 = 1 << 4;
pub(super) const HPRT0_OVRCURRCHNG: u32 = 1 << 5;
pub(super) const HPRT0_RST: u32 = 1 << 8;
pub(super) const HPRT0_PWR: u32 = 1 << 12;
pub(super) const HPRT0_SPD_SHIFT: u32 = 17;
/// Bits that clear (or, for ENA, disable the port) when written as 1.
pub(super) const HPRT0_W1C: u32 = HPRT0_CONNDET | HPRT0_ENA | HPRT0_ENCHNG | HPRT0_OVRCURRCHNG;

pub(super) const HCCHAR_EPNUM_SHIFT: u32 = 11;
pub(super) const HCCHAR_EPDIR_IN: u32 = 1 << 15;
pub(super) const HCCHAR_LSPDDEV: u32 = 1 << 17;
pub(super) const HCCHAR_EPTYPE_SHIFT: u32 = 18;
pub(super) const HCCHAR_MULTICNT_1: u32 = 1 << 20;
pub(super) const HCCHAR_DEVADDR_SHIFT: u32 = 22;
pub(super) const HCCHAR_ODDFRM: u32 = 1 << 29;
pub(super) const HCCHAR_CHDIS: u32 = 1 << 30;
pub(super) const HCCHAR_CHEN: u32 = 1 << 31;

pub(super) const HCINT_XFERCOMP: u32 = 1 << 0;
pub(super) const HCINT_CHHLTD: u32 = 1 << 1;
pub(super) const HCINT_AHBERR: u32 = 1 << 2;
pub(super) const HCINT_STALL: u32 = 1 << 3;
pub(super) const HCINT_NAK: u32 = 1 << 4;
pub(super) const HCINT_XACTERR: u32 = 1 << 7;
pub(super) const HCINT_BBLERR: u32 = 1 << 8;
pub(super) const HCINT_FRMOVRUN: u32 = 1 << 9;
pub(super) const HCINT_DATATGLERR: u32 = 1 << 10;

pub(super) const HCTSIZ_XFERSIZE_MASK: u32 = 0x7FFFF;
pub(super) const HCTSIZ_PKTCNT_SHIFT: u32 = 19;
pub(super) const HCTSIZ_PID_SHIFT: u32 = 29;

/// FIFO sizes in words, as EDK2 (`DWC2_HOST_*_FIFO_SIZE`).
pub(super) const RX_FIFO_WORDS: u32 = 516 + 16;
pub(super) const NPTX_FIFO_WORDS: u32 = 0x100;
pub(super) const PTX_FIFO_WORDS: u32 = 0x200;

pub(super) const GINTMSK: usize = 0x018;
pub(super) const HAINT: usize = 0x414;
pub(super) const HAINTMSK: usize = 0x418;

pub(super) const GAHBCFG_GLBL_INTR_EN: u32 = 1 << 0;
pub(super) const GINTSTS_SOF: u32 = 1 << 3;
pub(super) const GINTSTS_PRTINT: u32 = 1 << 24;
pub(super) const GINTSTS_HCHINT: u32 = 1 << 25;
pub(super) const GINTSTS_DISCONNINT: u32 = 1 << 29;

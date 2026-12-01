//! PLL and PLL channel rates read from the A2W registers.

use super::*;
use crate::pac::{self, Mmio, Peripheral};

/// Crystal oscillator, the reference of all PLLs.
pub const XOSC_HZ: u32 = 54_000_000;

const A2W_PLL_CTRL_NDIV_MASK: u32 = 0x3FF;
pub(super) const A2W_PLL_CTRL_PDIV_SHIFT: u32 = 12;
const A2W_PLL_CTRL_PDIV_MASK: u32 = 0x7;
pub(super) const A2W_PLL_CTRL_PRST_DISABLE: u32 = 1 << 17;
pub(super) const A2W_PLL_CTRL_PWRDN: u32 = 1 << 16;
const A2W_PLL_FRAC_BITS: u32 = 20;
const A2W_PLL_CHANNEL_DISABLE: u32 = 1 << 8;

/// A PLL of the BCM2711.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pll {
    /// PLLA (display/camera, PLLA_PER).
    A,
    /// PLLB (ARM cores).
    B,
    /// PLLC (VPU core clock, PLLC_PER).
    C,
    /// PLLD (PLLD_PER for peripherals, DSI).
    D,
}

impl Pll {
    /// A2W_PLLx_CTRL offset from the CM base.
    const fn ctrl(self) -> usize {
        match self {
            Pll::A => 0x1100,
            Pll::C => 0x1120,
            Pll::D => 0x1140,
            Pll::B => 0x11E0,
        }
    }

    /// A2W_PLLx_FRAC offset from the CM base.
    const fn frac(self) -> usize {
        self.ctrl() + 0x100
    }
}

/// An output channel of a PLL (8-bit divider in A2W, 0 = 256).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum PllChannel {
    ADsi0,
    ACore,
    APer,
    ACcp2,
    BArm,
    CCore0,
    CCore1,
    CCore2,
    CPer,
    DDsi0,
    DCore,
    DPer,
    DDsi1,
}

impl PllChannel {
    /// PLL and A2W register offset from the CM base.
    const fn reg(self) -> (Pll, usize) {
        match self {
            PllChannel::ADsi0 => (Pll::A, 0x1300),
            PllChannel::ACore => (Pll::A, 0x1400),
            PllChannel::APer => (Pll::A, 0x1500),
            PllChannel::ACcp2 => (Pll::A, 0x1600),
            PllChannel::BArm => (Pll::B, 0x13E0),
            PllChannel::CCore2 => (Pll::C, 0x1320),
            PllChannel::CCore1 => (Pll::C, 0x1420),
            PllChannel::CPer => (Pll::C, 0x1520),
            PllChannel::CCore0 => (Pll::C, 0x1620),
            PllChannel::DDsi0 => (Pll::D, 0x1340),
            PllChannel::DCore => (Pll::D, 0x1440),
            PllChannel::DPer => (Pll::D, 0x1540),
            PllChannel::DDsi1 => (Pll::D, 0x1640),
        }
    }

    /// The PLL this channel divides.
    pub const fn pll(self) -> Pll {
        self.reg().0
    }
}

/// PLL output rate from its A2W CTRL and FRAC values (BCM2711: no
/// feedback pre-divider, see Linux `bcm2835_pll_get_prediv_mask`). `None`
/// if powered down, not out of reset, or PDIV = 0.
pub const fn pll_rate_from_regs(ctrl: u32, frac: u32) -> Option<u32> {
    if ctrl & A2W_PLL_CTRL_PWRDN != 0 || ctrl & A2W_PLL_CTRL_PRST_DISABLE == 0 {
        return None;
    }
    let ndiv = (ctrl & A2W_PLL_CTRL_NDIV_MASK) as u64;
    let pdiv = ((ctrl >> A2W_PLL_CTRL_PDIV_SHIFT) & A2W_PLL_CTRL_PDIV_MASK) as u64;
    if pdiv == 0 {
        return None;
    }
    let fdiv = (frac & ((1 << A2W_PLL_FRAC_BITS) - 1)) as u64;
    let rate = XOSC_HZ as u64 * ((ndiv << A2W_PLL_FRAC_BITS) + fdiv) / pdiv;
    let hz = rate >> A2W_PLL_FRAC_BITS;
    Some(if hz > u32::MAX as u64 {
        u32::MAX
    } else {
        hz as u32
    })
}

/// Channel rate from the PLL rate and the channel's A2W register. `None`
/// if the channel is disabled.
pub const fn pll_channel_rate_from_reg(pll_hz: u32, reg: u32) -> Option<u32> {
    if reg & A2W_PLL_CHANNEL_DISABLE != 0 {
        return None;
    }
    let div = match reg & 0xFF {
        0 => 256,
        d => d,
    };
    Some(pll_hz / div)
}

/// Clock manager register handle for read-only readouts (no ownership:
/// nothing is written).
fn cm_regs() -> Mmio {
    pac::CM::regs()
}

/// Current rate of `pll`, read from its registers.
pub fn pll_rate(pll: Pll) -> Option<HertzU32> {
    let r = cm_regs();
    pll_rate_from_regs(r.read(pll.ctrl()), r.read(pll.frac())).map(HertzU32::from_raw)
}

/// Current rate of a PLL output channel.
pub fn pll_channel_rate(ch: PllChannel) -> Option<HertzU32> {
    let (pll, off) = ch.reg();
    let pll_hz = pll_rate(pll)?.raw();
    pll_channel_rate_from_reg(pll_hz, cm_regs().read(off)).map(HertzU32::from_raw)
}

/// Rate of a clock generator source: 54 MHz for the oscillator, the PLL
/// channels from their registers, `None` for HDMI aux and ground.
pub fn source_rate(source: ClockSource) -> Option<HertzU32> {
    match source {
        ClockSource::Oscillator => Some(HertzU32::from_raw(XOSC_HZ)),
        ClockSource::PllaPer => pll_channel_rate(PllChannel::APer),
        ClockSource::PllcPer => pll_channel_rate(PllChannel::CPer),
        ClockSource::PlldPer => pll_channel_rate(PllChannel::DPer),
        ClockSource::HdmiAux | ClockSource::Gnd => None,
    }
}

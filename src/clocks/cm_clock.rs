//! The clock generator table (`CmClock`) and the read-only rate readout of any generator.

use super::*;
use crate::pac::{self, Peripheral};

macro_rules! cm_clocks {
    ($($(#[$m:meta])* $V:ident: $name:literal, $ctl:literal, $src:literal, $out:literal,
       $int:literal, $frac:literal, $mash:literal, $par:ident;)*) => {
        /// A clock generator of the clock manager (see the module docs).
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub enum CmClock {
            $($(#[$m])* $V,)*
        }

        impl CmClock {
            /// All generators.
            pub const ALL: &'static [CmClock] = &[$(CmClock::$V,)*];

            /// Offset, divider format and limits.
            pub const fn info(self) -> CmClockInfo {
                match self {
                    $(CmClock::$V => CmClockInfo {
                        name: $name,
                        ctl: $ctl,
                        max_source_hz: $src * 1_000_000,
                        max_output_hz: $out * 100_000,
                        int_bits: $int,
                        frac_bits: $frac,
                        mash: $mash,
                        parents: Parents::$par,
                    },)*
                }
            }
        }
    };
}

/// Facts about a clock generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CmClockInfo {
    /// Name in the firmware's table (without `CLK_`).
    pub name: &'static str,
    /// CTL offset in the CM block; DIV follows at +4.
    pub ctl: usize,
    /// Highest source frequency (firmware table).
    pub max_source_hz: u32,
    /// Highest output frequency (firmware table).
    pub max_output_hz: u32,
    /// Integer divider bits (DIV bits 12 and up).
    pub int_bits: u32,
    /// Fractional divider bits (DIV bits 11 and down).
    pub frac_bits: u32,
    /// Has a MASH filter.
    pub mash: bool,
    pub(super) parents: Parents,
}

// name, CTL, max source MHz, max output in 0.1 MHz, int bits, frac bits,
// MASH, parent layout. From the firmware clock table; formats from its DIV
// masks (= Linux int_bits/frac_bits where Linux has the clock). Exceptions:
// H264/ISP/V3D have mask 0xf000 (no fraction) in the firmware table but 8
// fractional bits in Linux; the readout uses 8, which reads the same when
// the fraction is 0. OTP is not in the firmware table (Linux: 4 + 0 bits,
// oscillator parents; 54 MHz limit assumed).
cm_clocks! {
    /// VPU core clock (I2C, SPI, mini UART derive from it).
    Vpu: "VPU", 0x008, 1500, 7500, 12, 8, false, Vpu;
    /// H.264 block.
    H264: "H264", 0x028, 1500, 7500, 4, 8, false, Vpu;
    /// ISP.
    Isp: "ISP", 0x030, 1500, 7500, 4, 8, false, Vpu;
    /// V3D 3D engine.
    V3d: "V3D", 0x038, 1500, 7500, 4, 8, false, Vpu;
    /// Camera 0 low-power clock.
    Cam0Lp: "CAM0_LP", 0x040, 750, 1250, 4, 8, false, Per;
    /// Camera 1 low-power clock.
    Cam1Lp: "CAM1_LP", 0x048, 750, 1250, 4, 8, false, Per;
    /// DSI0 escape clock.
    Dsi0Esc: "DSI0_ESC", 0x058, 750, 1250, 4, 8, false, Per;
    /// DPI pixel clock.
    Dpi: "DPI", 0x068, 750, 1250, 4, 8, false, Per;
    /// GPCLK0.
    Gp0: "GP0", 0x070, 750, 1250, 12, 12, true, Per;
    /// GPCLK1.
    Gp1: "GP1", 0x078, 750, 1250, 12, 12, true, Per;
    /// GPCLK2 (no MASH).
    Gp2: "GP2", 0x080, 750, 1250, 12, 12, false, Per;
    /// HDMI state machine.
    Hsm: "HSM", 0x088, 750, 2500, 4, 8, false, Per;
    /// OTP controller (Linux; not in the firmware table).
    Otp: "OTP", 0x090, 54, 540, 4, 0, false, Osc;
    /// PCM / I2S.
    Pcm: "PCM", 0x098, 750, 1000, 12, 12, true, Per;
    /// PWM.
    Pwm: "PWM", 0x0A0, 750, 1000, 12, 12, true, Per;
    /// SLIMbus.
    Slim: "SLIM", 0x0A8, 750, 1000, 12, 12, true, Per;
    /// Secondary memory interface (no MASH).
    Smi: "SMI", 0x0B0, 750, 2500, 4, 8, false, Per;
    /// Test/debug clock 0.
    Td0: "TD0", 0x0D0, 500, 2500, 12, 12, false, Per;
    /// Test/debug clock 1 (named TD0 in the firmware table too).
    Td1: "TD1", 0x0D8, 500, 2500, 12, 12, false, Per;
    /// Temperature sensor / PVT monitor.
    Tsens: "TSENS", 0x0E0, 50, 50, 5, 0, false, Osc;
    /// System timer (1 MHz).
    Timer: "TIMER", 0x0E8, 250, 100, 6, 12, false, Osc;
    /// PL011 reference clock.
    Uart: "UART", 0x0F0, 750, 1000, 10, 12, false, Per;
    /// Composite video encoder.
    Vec: "VEC", 0x0F8, 750, 1250, 4, 0, false, Per;
    /// DSI1 escape clock.
    Dsi1Esc: "DSI1_ESC", 0x158, 750, 1250, 4, 8, false, Per;
    /// ARM clock generator (parents unknown; the ARM clock itself is set
    /// through the firmware).
    Arm: "ARM", 0x1B0, 1000, 5000, 1, 0, false, Unknown;
    /// Arasan EMMC.
    Emmc: "EMMC", 0x1C0, 750, 1000, 4, 8, false, Per;
    /// HEVC decoder (BCM2711).
    Hevc: "HEVC", 0x1C8, 1500, 7500, 4, 8, false, Vpu;
    /// EMMC2: SD slot / CM4 eMMC (BCM2711).
    Emmc2: "EMMC2", 0x1D0, 750, 1000, 4, 8, false, Per;
    /// GENET 250 MHz clock (BCM2711).
    Genet250: "GENET250", 0x1E8, 750, 2500, 4, 8, false, Per;
    /// STB 27 MHz clock (BCM2711).
    Stb27: "STB27", 0x1F0, 750, 1250, 4, 8, false, Per;
    /// STB 108 MHz clock (BCM2711).
    Stb108: "STB108", 0x200, 750, 1250, 4, 8, false, Per;
    /// Pixel clock of the BVB display path (BCM2711).
    PixelBvb: "PIXEL_BVB", 0x208, 750, 1250, 4, 8, false, Per;
    /// GENET 125 MHz clock (BCM2711; main firmware table, see the module
    /// docs about 0x1E0).
    Genet125: "GENET125", 0x210, 750, 1250, 4, 8, false, Per;
    /// M2MC (BCM2711).
    M2mc: "M2MC", 0x22C, 750, 1250, 4, 8, false, Per;
    /// USB xHCI controller clock (BCM2711).
    UsbXhci: "USBXHCI", 0x23C, 750, 400, 4, 8, false, Per;
}

/// Parent multiplexer layout of a clock generator (Linux `clk-bcm2835`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Parents {
    /// gnd, xosc, testdebug0, testdebug1.
    Osc,
    /// gnd, xosc, test0, test1, plla_per, pllc_per, plld_per, pllh_aux.
    Per,
    /// gnd, xosc, test0, test1, plla_core, pllc_core0, plld_core,
    /// pllh_aux, pllc_core1, pllc_core2.
    Vpu,
    /// Not known: only the oscillator (SRC 1) is decoded.
    Unknown,
}

pub(super) fn parent_rate(parents: Parents, src: u32) -> Option<u32> {
    let r = match (parents, src) {
        (_, 1) => Some(HertzU32::from_raw(XOSC_HZ)),
        (Parents::Per, 4) => pll_channel_rate(PllChannel::APer),
        (Parents::Per, 5) => pll_channel_rate(PllChannel::CPer),
        (Parents::Per, 6) => pll_channel_rate(PllChannel::DPer),
        (Parents::Vpu, 4) => pll_channel_rate(PllChannel::ACore),
        (Parents::Vpu, 5) => pll_channel_rate(PllChannel::CCore0),
        (Parents::Vpu, 6) => pll_channel_rate(PllChannel::DCore),
        (Parents::Vpu, 8) => pll_channel_rate(PllChannel::CCore1),
        (Parents::Vpu, 9) => pll_channel_rate(PllChannel::CCore2),
        _ => None,
    };
    r.map(|h| h.raw())
}

/// Divider of a CM clock: the DIV register is 12.12 fixed point with only
/// `int_bits` integer and `frac_bits` fractional bits populated (Linux
/// `bcm2835_clock_rate_from_divisor`).
pub const fn cm_clock_rate(parent_hz: u32, div: u32, int_bits: u32, frac_bits: u32) -> Option<u32> {
    if int_bits == 0 && frac_bits == 0 {
        return Some(parent_hz);
    }
    let d = (div >> (12 - frac_bits)) & ((1 << (int_bits + frac_bits)) - 1);
    if d == 0 {
        return None;
    }
    Some((((parent_hz as u64) << frac_bits) / d as u64) as u32)
}

/// The VPU core clock as it runs now: the clock the I2C (BSC), SPI, mini
/// UART and AUX SPI dividers divide. Pass it to their constructors.
///
/// Read from the clock manager (CM_VPU and the PLL registers,
/// [`measured_rate`]). If that cannot tell, the firmware's measurement
/// (`mailbox::clock_rate_measured`), and as a last resort the rate the
/// firmware was configured for (`mailbox::clock_rate`). The configured
/// rate stays the same while the firmware throttles the core: during an
/// under-voltage boot it can say 500 MHz while the core runs at 200 MHz,
/// and a bus set up with it runs 2.5 times too slow.
///
/// Any rate is valid only until the next throttling event; check
/// `mailbox::throttled()` if timing matters. Fails only if the clock
/// manager cannot tell and the mailbox fails too.
///
/// ```no_run
/// let core = bcm2711_hal::clocks::core_clock().unwrap();
/// ```
pub fn core_clock() -> Result<HertzU32, crate::mailbox::Error> {
    use crate::mailbox::{self, Clock};
    if let Some(hz) = measured_rate(CmClock::Vpu) {
        return Ok(hz);
    }
    // The firmware answers 0 for a clock it does not measure.
    match mailbox::clock_rate_measured(Clock::Core) {
        Ok(hz) if hz != 0 => Ok(HertzU32::from_raw(hz)),
        _ => mailbox::clock_rate(Clock::Core).map(HertzU32::from_raw),
    }
}

/// The VPU core clock from the clock manager only, `None` if it cannot
/// tell.
#[deprecated(
    since = "0.2.0",
    note = "use `core_clock`, or `measured_rate(CmClock::Vpu)`"
)]
pub fn measured_core_clock() -> Option<HertzU32> {
    measured_rate(CmClock::Vpu)
}

/// Rate of any clock generator from its CTL/DIV registers and the PLL
/// readings. `None` if it is off or its source unknown. Read only, needs
/// no [`ClockManager`].
pub fn measured_rate(clock: CmClock) -> Option<HertzU32> {
    let regs = pac::CM::regs();
    let info = clock.info();
    let ctl = regs.read(info.ctl);
    if ctl & CTL_ENAB == 0 {
        return None;
    }
    let parent = parent_rate(info.parents, ctl & CTL_SRC_MASK)?;
    let div = regs.read(info.ctl + 4);
    cm_clock_rate(parent, div, info.int_bits, info.frac_bits).map(HertzU32::from_raw)
}

//! Unit tests.

use super::pll::{A2W_PLL_CTRL_PDIV_SHIFT, A2W_PLL_CTRL_PRST_DISABLE, A2W_PLL_CTRL_PWRDN};
use super::*;

#[test]
fn table_formats() {
    // Offsets agree with ClockId and Broadcom's cpr_clkman.h.
    assert_eq!(ClockId::Gp0.ctl_offset(), 0x70);
    assert_eq!(ClockId::Pwm.ctl_offset(), 0xA0);
    assert_eq!(ClockId::Smi.ctl_offset(), 0xB0);
    assert_eq!(CmClock::Emmc2.info().ctl, 0x1D0);
    // Unique CTL offsets.
    for (i, a) in CmClock::ALL.iter().enumerate() {
        for b in &CmClock::ALL[i + 1..] {
            assert_ne!(a.info().ctl, b.info().ctl, "{a:?} {b:?}");
        }
    }
    assert!(!ClockId::Gp2.supports_mash() && ClockId::Gp0.supports_mash());
}

#[test]
fn per_clock_checks() {
    // GP2: no MASH beyond stage 1.
    assert_eq!(
        compute_divisor_for(ClockId::Gp2, 750_000_000, 3_072_000, Mash::Stage2),
        Err(Error::MashNotSupported)
    );
    assert!(compute_divisor_for(ClockId::Gp2, 54_000_000, 1_000_000, Mash::Integer).is_ok());
    // SMI: 4 integer bits (max 15).
    assert_eq!(
        compute_divisor_for(ClockId::Smi, 750_000_000, 10_000_000, Mash::Integer),
        Err(Error::DivisorOutOfRange)
    );
    // SMI: fraction rounded to 8 bits (multiples of 16/4096).
    let (divi, divf) =
        compute_divisor_for(ClockId::Smi, 54_000_000, 4_100_000, Mash::Stage1).unwrap();
    assert_eq!((divi, divf % 16), (13, 0));
    assert_ne!(divf, 0);
    // Output limits: PWM at most 100 MHz, GP0 125 MHz.
    assert_eq!(
        compute_divisor_for(ClockId::Pwm, 750_000_000, 125_000_000, Mash::Integer),
        Err(Error::FrequencyTooHigh)
    );
    assert!(compute_divisor_for(ClockId::Gp0, 750_000_000, 125_000_000, Mash::Integer).is_ok());
}

#[test]
fn integer_divisor() {
    assert_eq!(
        compute_divisor(54_000_000, 1_000_000, Mash::Integer),
        Ok((54, 0))
    );
    assert_eq!(
        compute_divisor(54_000_000, 54_000_000, Mash::Integer),
        Ok((1, 0))
    );
    // Rounds to nearest.
    assert_eq!(
        compute_divisor(54_000_000, 1_100_000, Mash::Integer),
        Ok((49, 0))
    );
    assert_eq!(
        compute_divisor(54_000_000, 10_000, Mash::Integer),
        Err(Error::DivisorOutOfRange)
    );
}

#[test]
fn fractional_divisor() {
    // 750 MHz / 3.072 MHz = 244.140625 = 244 + 576/4096
    assert_eq!(
        compute_divisor(750_000_000, 3_072_000, Mash::Stage1),
        Ok((244, 576))
    );
    assert_eq!(output_hz(750_000_000, 244, 576, Mash::Stage1), 3_072_000);
    // Integer MASH ignores DIVF.
    assert_eq!(output_hz(54_000_000, 54, 2048, Mash::Integer), 1_000_000);
}

#[test]
fn mash_limits() {
    // DIVI below the 3-stage minimum of 5.
    assert_eq!(
        compute_divisor(54_000_000, 13_000_000, Mash::Stage3),
        Err(Error::DivisorOutOfRange)
    );
    // 750 MHz / 29.3: with MASH 1 the max is 750/29 = 25.86 MHz > 25 MHz.
    assert_eq!(
        compute_divisor(750_000_000, 25_600_000, Mash::Stage1),
        Err(Error::MashFrequencyTooHigh)
    );
    // Integer divide may exceed 25 MHz.
    assert_eq!(
        compute_divisor(54_000_000, 27_000_000, Mash::Integer),
        Ok((2, 0))
    );
}

#[test]
fn pll_formula() {
    // 54 MHz * (55 + 0.5555...) / 1 = 3.0 GHz: NDIV 55, FRAC 0x8E38E.
    let ctrl = A2W_PLL_CTRL_PRST_DISABLE | 1 << A2W_PLL_CTRL_PDIV_SHIFT | 55;
    let r = pll_rate_from_regs(ctrl, 0x8E38E).unwrap();
    assert!((r as i64 - 3_000_000_000).abs() < 100);
    // Powered down / in reset.
    assert_eq!(pll_rate_from_regs(ctrl | A2W_PLL_CTRL_PWRDN, 0), None);
    assert_eq!(pll_rate_from_regs(55 | 1 << 12, 0), None);
    // Channel: /4, disabled, 0 = /256.
    assert_eq!(
        pll_channel_rate_from_reg(3_000_000_000, 4),
        Some(750_000_000)
    );
    assert_eq!(pll_channel_rate_from_reg(3_000_000_000, 0x104), None);
    assert_eq!(
        pll_channel_rate_from_reg(2_560_000_000, 0),
        Some(10_000_000)
    );
}

#[test]
fn cm_divider() {
    // VPU: 12 integer, 8 fractional bits; DIV = 3.5 << 12.
    assert_eq!(
        cm_clock_rate(1_750_000_000, 0x3800, 12, 8),
        Some(500_000_000)
    );
    // Timer: osc / 54 with 6.12 bits -> 1 MHz.
    assert_eq!(cm_clock_rate(54_000_000, 54 << 12, 6, 12), Some(1_000_000));
    assert_eq!(cm_clock_rate(54_000_000, 0, 6, 12), None);
    assert_eq!(cm_clock_rate(7, 0, 0, 0), Some(7));
}

#[test]
fn sources() {
    for s in [
        ClockSource::Gnd,
        ClockSource::Oscillator,
        ClockSource::PllaPer,
        ClockSource::PllcPer,
        ClockSource::PlldPer,
        ClockSource::HdmiAux,
    ] {
        assert_eq!(ClockSource::from_bits(s.bits()), Some(s));
    }
}

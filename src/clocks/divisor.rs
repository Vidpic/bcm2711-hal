//! Divisor arithmetic: `DIVI + DIVF / 4096`, MASH limits and per-generator checks.

use super::*;

/// Divisor for `target_hz` from `source_hz`: `(DIVI, DIVF)` with the
/// divisor `DIVI + DIVF / 4096`. With [`Mash::Integer`] the divisor is
/// rounded to the nearest integer and DIVF is 0.
///
/// Checks the MASH minimum DIVI and, for fractional divisors with MASH, the
/// 25 MHz limit on the highest instantaneous frequency.
pub const fn compute_divisor(
    source_hz: u32,
    target_hz: u32,
    mash: Mash,
) -> Result<(u32, u32), Error> {
    if source_hz == 0 || target_hz == 0 {
        return Err(Error::BadFrequency);
    }
    // Divisor in 1/4096ths, rounded to nearest.
    let scaled = (source_hz as u64 * DIVF_SCALE as u64 + target_hz as u64 / 2) / target_hz as u64;
    let (divi, divf) = match mash {
        Mash::Integer => {
            let d = (source_hz as u64 + target_hz as u64 / 2) / target_hz as u64;
            (d, 0)
        }
        _ => (scaled / DIVF_SCALE as u64, scaled % DIVF_SCALE as u64),
    };
    if divi < mash.min_divi() as u64 || divi > DIVI_MAX as u64 {
        return Err(Error::DivisorOutOfRange);
    }
    let (divi, divf) = (divi as u32, divf as u32);
    if divf != 0 {
        let fastest = source_hz / (divi - mash.max_spread_down());
        if fastest > MASH_MAX_HZ {
            return Err(Error::MashFrequencyTooHigh);
        }
    }
    Ok((divi, divf))
}

/// Checks a divisor against the generator's DIV format and MASH support.
pub(super) fn check_format(id: ClockId, divi: u32, divf: u32, mash: Mash) -> Result<(), Error> {
    let info = id.cm_clock().info();
    if !info.mash && !matches!(mash, Mash::Integer | Mash::Stage1) {
        return Err(Error::MashNotSupported);
    }
    let divi_max = (1 << info.int_bits) - 1;
    let frac_step = 1 << (12 - info.frac_bits);
    if divi < mash.min_divi().max(1)
        || divi > divi_max
        || divf > DIVF_MAX
        || !divf.is_multiple_of(frac_step)
    {
        return Err(Error::DivisorOutOfRange);
    }
    Ok(())
}

/// [`compute_divisor`] for a specific generator: the fractional part is
/// rounded to the bits the generator has, and the divider width, MASH
/// support and maximum output frequency ([`CmClockInfo::max_output_hz`])
/// are checked.
pub fn compute_divisor_for(
    id: ClockId,
    source_hz: u32,
    target_hz: u32,
    mash: Mash,
) -> Result<(u32, u32), Error> {
    let info = id.cm_clock().info();
    if !info.mash && !matches!(mash, Mash::Integer | Mash::Stage1) {
        return Err(Error::MashNotSupported);
    }
    let (mut divi, mut divf) = compute_divisor(source_hz, target_hz, mash)?;
    let step = 1u32 << (12 - info.frac_bits);
    if step > 1 {
        let rounded = (divf + step / 2) / step * step;
        if rounded >= DIVF_SCALE {
            divi += 1;
            divf = 0;
        } else {
            divf = rounded;
        }
    }
    check_format(id, divi, divf, mash)?;
    if output_hz(source_hz, divi, divf, mash) > info.max_output_hz {
        return Err(Error::FrequencyTooHigh);
    }
    Ok((divi, divf))
}

/// Average output frequency for a divisor.
pub const fn output_hz(source_hz: u32, divi: u32, divf: u32, mash: Mash) -> u32 {
    let divf = if matches!(mash, Mash::Integer) {
        0
    } else {
        divf
    };
    let div = divi as u64 * DIVF_SCALE as u64 + divf as u64;
    if div == 0 {
        return 0;
    }
    ((source_hz as u64 * DIVF_SCALE as u64 + div / 2) / div) as u32
}

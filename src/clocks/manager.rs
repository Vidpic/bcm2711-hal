//! `ClockManager`: owner of the CM registers, starts and stops the user-programmable generators.

use super::cm_clock::parent_rate;
use super::divisor::check_format;
use super::*;
use crate::pac::{self, Mmio, Peripheral};

/// Owner of the clock manager registers.
#[derive(Debug)]
pub struct ClockManager {
    _cm: pac::CM,
    regs: Mmio,
}

impl ClockManager {
    /// Takes the clock manager.
    pub fn new(cm: pac::CM) -> Self {
        Self {
            _cm: cm,
            regs: pac::CM::regs(),
        }
    }

    /// Starts `id` at `freq` from `source`. The source rate is read from
    /// the PLL registers ([`source_rate`]), falling back to
    /// [`ClockSource::nominal_hz`]. Returns the average frequency actually
    /// made.
    pub fn enable(
        &mut self,
        id: ClockId,
        source: ClockSource,
        freq: HertzU32,
        mash: Mash,
    ) -> Result<HertzU32, Error> {
        let src = source_rate(source)
            .or(source.nominal_hz())
            .ok_or(Error::BadFrequency)?;
        self.enable_from(id, source, src, freq, mash)
    }

    /// Like [`Self::enable`] for a source whose rate the caller knows (e.g.
    /// PLLC_PER).
    pub fn enable_from(
        &mut self,
        id: ClockId,
        source: ClockSource,
        source_rate: HertzU32,
        freq: HertzU32,
        mash: Mash,
    ) -> Result<HertzU32, Error> {
        let (divi, divf) = compute_divisor_for(id, source_rate.raw(), freq.raw(), mash)?;
        self.enable_with_divisor(id, source, divi, divf, mash)?;
        Ok(HertzU32::from_raw(output_hz(
            source_rate.raw(),
            divi,
            divf,
            mash,
        )))
    }

    /// Starts `id` with an explicit divisor `divi + divf / 4096`. Checks the
    /// MASH minimum DIVI, the generator's divider width and MASH support,
    /// not the output frequency.
    pub fn enable_with_divisor(
        &mut self,
        id: ClockId,
        source: ClockSource,
        divi: u32,
        divf: u32,
        mash: Mash,
    ) -> Result<(), Error> {
        check_format(id, divi, divf, mash)?;
        self.stop(id);
        let r = self.regs;
        r.write(id.div_offset(), PASSWORD | divi << DIVI_SHIFT | divf);
        // Source and MASH may only change while the generator is off; set
        // them first, then enable.
        let ctl = mash.bits() << CTL_MASH_SHIFT | source.bits();
        r.write(id.ctl_offset(), PASSWORD | ctl);
        r.write(id.ctl_offset(), PASSWORD | ctl | CTL_ENAB);
        Ok(())
    }

    /// Stops `id`: clears ENAB, waits for BUSY to drop and kills the
    /// generator if it does not.
    pub fn disable(&mut self, id: ClockId) -> Result<(), Error> {
        if self.stop(id) {
            Ok(())
        } else {
            Err(Error::Busy)
        }
    }

    /// Returns whether the generator stopped without a lingering BUSY.
    fn stop(&mut self, id: ClockId) -> bool {
        let r = self.regs;
        let off = id.ctl_offset();
        let ctl = r.read(off) & !(CTL_ENAB | CTL_KILL | CTL_BUSY);
        r.write(off, PASSWORD | ctl);
        if self.wait_idle(id) {
            return true;
        }
        // As Linux does: kill it, then release KILL.
        r.write(off, PASSWORD | ctl | CTL_KILL);
        let ok = self.wait_idle(id);
        r.write(off, PASSWORD | ctl);
        ok
    }

    fn wait_idle(&self, id: ClockId) -> bool {
        for _ in 0..BUSY_POLLS {
            if self.regs.read(id.ctl_offset()) & CTL_BUSY == 0 {
                return true;
            }
        }
        false
    }

    /// Whether the generator runs (BUSY).
    pub fn is_running(&self, id: ClockId) -> bool {
        self.regs.read(id.ctl_offset()) & CTL_BUSY != 0
    }

    /// Inverts the output of `id` (FLIP). Only change while stopped.
    pub fn set_inverted(&mut self, id: ClockId, inverted: bool) {
        let off = id.ctl_offset();
        let ctl = self.regs.read(off) & !(CTL_FLIP | CTL_KILL | CTL_BUSY);
        self.regs
            .write(off, PASSWORD | ctl | if inverted { CTL_FLIP } else { 0 });
    }

    /// Current source, divisor and MASH setting of `id`.
    pub fn settings(&self, id: ClockId) -> (Option<ClockSource>, u32, u32, Mash) {
        let ctl = self.regs.read(id.ctl_offset());
        let div = self.regs.read(id.div_offset());
        (
            ClockSource::from_bits(ctl),
            (div >> DIVI_SHIFT) & DIVI_MAX,
            div & DIVF_MAX,
            Mash::from_bits(ctl >> CTL_MASH_SHIFT),
        )
    }

    /// Average frequency of `id` from its registers, if it is enabled and
    /// its source rate is known.
    pub fn frequency(&self, id: ClockId) -> Option<HertzU32> {
        if self.regs.read(id.ctl_offset()) & CTL_ENAB == 0 {
            return None;
        }
        let (source, divi, divf, mash) = self.settings(id);
        let source = source?;
        let src = source_rate(source).or(source.nominal_hz())?;
        Some(HertzU32::from_raw(output_hz(src.raw(), divi, divf, mash)))
    }

    /// Rate of any clock generator from its CTL/DIV registers and the PLL
    /// readings. `None` if it is off or its source is unknown. Read only.
    pub fn cm_clock_rate(&self, clock: CmClock) -> Option<HertzU32> {
        let info = clock.info();
        let ctl = self.regs.read(info.ctl);
        if ctl & CTL_ENAB == 0 {
            return None;
        }
        let parent = parent_rate(info.parents, ctl & CTL_SRC_MASK)?;
        let div = self.regs.read(info.ctl + 4);
        cm_clock_rate(parent, div, info.int_bits, info.frac_bits).map(HertzU32::from_raw)
    }

    /// Same as [`Self::cm_clock_rate`] (former name).
    pub fn firmware_clock_rate(&self, clock: FirmwareClock) -> Option<HertzU32> {
        self.cm_clock_rate(clock)
    }
}

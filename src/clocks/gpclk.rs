//! General purpose clocks GPCLK0-2 as type-level generators driving a pin.

use super::*;
use crate::typelevel::Sealed;
use crate::valid_pins;
use core::marker::PhantomData;

/// General purpose clock generator 0 (type-level).
#[derive(Debug)]
pub struct Gpclk0;
/// General purpose clock generator 1 (type-level).
#[derive(Debug)]
pub struct Gpclk1;
/// General purpose clock generator 2 (type-level).
#[derive(Debug)]
pub struct Gpclk2;

/// A general purpose clock generator.
pub trait GpClock: Sealed {
    /// Its clock id.
    const ID: ClockId;
}

impl Sealed for Gpclk0 {}
impl Sealed for Gpclk1 {}
impl Sealed for Gpclk2 {}
impl GpClock for Gpclk0 {
    const ID: ClockId = ClockId::Gp0;
}
impl GpClock for Gpclk1 {
    const ID: ClockId = ClockId::Gp1;
}
impl GpClock for Gpclk2 {
    const ID: ClockId = ClockId::Gp2;
}

/// A pin that can output general purpose clock `G`.
pub trait GpClockPin<G>: Sealed {}

valid_pins!(GpClockPin<Gpclk0>: Gpio4 => FunctionAlt0, Gpio20 => FunctionAlt5, Gpio32 => FunctionAlt0, Gpio34 => FunctionAlt0);
valid_pins!(GpClockPin<Gpclk1>: Gpio5 => FunctionAlt0, Gpio21 => FunctionAlt5, Gpio42 => FunctionAlt0, Gpio44 => FunctionAlt0);
valid_pins!(GpClockPin<Gpclk2>: Gpio6 => FunctionAlt0, Gpio43 => FunctionAlt0);

/// A general purpose clock driving a pin.
#[derive(Debug)]
pub struct GpClockOutput<G: GpClock, P: GpClockPin<G>> {
    pin: P,
    freq: HertzU32,
    _gen: PhantomData<G>,
}

impl<G: GpClock, P: GpClockPin<G>> GpClockOutput<G, P> {
    /// Starts the generator that `pin` carries at `freq` from `source`.
    pub fn new(
        cm: &mut ClockManager,
        pin: P,
        source: ClockSource,
        freq: HertzU32,
        mash: Mash,
    ) -> Result<Self, Error> {
        let freq = cm.enable(G::ID, source, freq, mash)?;
        Ok(Self {
            pin,
            freq,
            _gen: PhantomData,
        })
    }

    /// Average output frequency.
    pub fn frequency(&self) -> HertzU32 {
        self.freq
    }

    /// Stops the generator and returns the pin.
    pub fn free(self, cm: &mut ClockManager) -> P {
        let _ = cm.disable(G::ID);
        self.pin
    }
}

//! PWM0 and PWM1, two channels each.
//!
//! ```no_run
//! # use bcm2711_hal::{clocks::*, gpio::Pins, pac::Peripherals, pwm::*};
//! # use bcm2711_hal::fugit::RateExtU32;
//! # use embedded_hal::pwm::SetDutyCycle;
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let mut cm = ClockManager::new(p.CM);
//! // PWM clock: 54 MHz / 2 = 27 MHz.
//! cm.enable(ClockId::Pwm, ClockSource::Oscillator, 27.MHz(), Mash::Integer).unwrap();
//! let pwm = Pwm::new(p.PWM0);
//! let mut ch = pwm.channel0;
//! ch.configure(ChannelConfig::mark_space(1000)); // 27 kHz
//! let _pin = ch.output_to(pins.gpio18.into_alt5());
//! ch.enable();
//! ch.set_duty_cycle_percent(25).unwrap();
//! ```
//!
//! # Modes
//!
//! - [`Mode::MarkSpace`]: classic PWM; the output is high for `data` of
//!   every `range` clocks. Frequency = PWM clock / range.
//! - [`Mode::Balanced`]: the "PWM algorithm" spreads the `data` high clocks
//!   evenly over the `range` (best for low-pass filtered audio/DAC use).
//! - [`Mode::Serializer`]: shifts out the 32-bit data word (or FIFO words)
//!   MSB first, `range` bits per word.
//!
//! Both PWM blocks share one clock, [`ClockId::Pwm`](crate::clocks::ClockId::Pwm)
//! of the clock manager, which must run before the outputs do.
//!
//! # Register writes and the PWM clock
//!
//! Writes to CTL, STA, RNG, DAT and DMAC reach the PWM logic through a
//! synchroniser clocked by the PWM clock. A write that follows another one
//! too soon is lost and sets STA.BERR, while reading the register back
//! still shows the new value. At fast PWM clocks the CPU is slow enough;
//! at 13.2 kHz (54 MHz / 4091) the configuration writes get lost and the
//! serializer never starts. Every such write here is therefore followed
//! by a wait of [`SYNC_CLOCKS`] PWM clock periods (from the clock manager's
//! current setting): a few microseconds at MHz rates, ~230 us at 13.2 kHz.
//! FIFO data writes are not affected (DMA fills it at full speed).
//!
//! # FIFO and DMA
//!
//! Each block has one 16-word FIFO; with `use_fifo` set, the channels take
//! their data from it (interleaved when both use it). [`Fifo`] writes it and
//! sets up DMA (DREQ 5 for PWM0, 1 for PWM1; PWM1 shares DREQ 1 with DSI0
//! and needs PACTL_CS bit 23 set, which is the reset value).

use crate::pac::{self, Mmio, Peripheral};
use crate::typelevel::Sealed;
use crate::valid_pins;
use core::convert::Infallible;
use core::marker::PhantomData;

const CTL: usize = 0x00;
const STA: usize = 0x04;
const DMAC: usize = 0x08;
const FIF1: usize = 0x18;

const fn rng(ch: u8) -> usize {
    0x10 + 0x10 * ch as usize
}

const fn dat(ch: u8) -> usize {
    0x14 + 0x10 * ch as usize
}

const CTL_PWEN: u32 = 1 << 0;
const CTL_MODE: u32 = 1 << 1;
const CTL_RPTL: u32 = 1 << 2;
const CTL_SBIT: u32 = 1 << 3;
const CTL_POLA: u32 = 1 << 4;
const CTL_USEF: u32 = 1 << 5;
const CTL_CLRF: u32 = 1 << 6;
const CTL_MSEN: u32 = 1 << 7;
/// Per-channel CTL bits (channel 0; shifted by 8 for channel 1). CLRF
/// (bit 6) is global.
const CTL_CHANNEL_MASK: u32 =
    CTL_PWEN | CTL_MODE | CTL_RPTL | CTL_SBIT | CTL_POLA | CTL_USEF | CTL_MSEN;

const STA_FULL1: u32 = 1 << 0;
const STA_EMPT1: u32 = 1 << 1;
const STA_WERR1: u32 = 1 << 2;
const STA_RERR1: u32 = 1 << 3;
const STA_GAPO1: u32 = 1 << 4;
const STA_BERR: u32 = 1 << 8;
const STA_STA1: u32 = 1 << 9;

const DMAC_ENAB: u32 = 1 << 31;

/// A PWM block.
pub trait PwmDevice: Peripheral + Sealed {
    /// DMA request line.
    const DREQ: u8;
}

impl Sealed for pac::PWM0 {}
impl Sealed for pac::PWM1 {}
impl PwmDevice for pac::PWM0 {
    const DREQ: u8 = 5;
}
impl PwmDevice for pac::PWM1 {
    const DREQ: u8 = 1;
}

/// A pin that can carry channel `N` of PWM block `D`.
pub trait PwmPin<D, const N: u8>: Sealed {}

/// Marker for valid pins of channel 0 (PWMx_0).
pub trait Channel0Pin<D>: Sealed {}
/// Marker for valid pins of channel 1 (PWMx_1).
pub trait Channel1Pin<D>: Sealed {}

impl<D, T: Channel0Pin<D>> PwmPin<D, 0> for T {}
impl<D, T: Channel1Pin<D>> PwmPin<D, 1> for T {}

valid_pins!(Channel0Pin<pac::PWM0>: Gpio12 => FunctionAlt0, Gpio18 => FunctionAlt5);
valid_pins!(Channel1Pin<pac::PWM0>: Gpio13 => FunctionAlt0, Gpio19 => FunctionAlt5, Gpio45 => FunctionAlt0);
valid_pins!(Channel0Pin<pac::PWM1>: Gpio40 => FunctionAlt0);
valid_pins!(Channel1Pin<pac::PWM1>: Gpio41 => FunctionAlt0);

/// Output generation mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// High for `data` of every `range` clocks.
    MarkSpace,
    /// `data` high clocks spread evenly over `range` ("PWM algorithm").
    Balanced,
    /// Shift out `range` bits of each data word, MSB first.
    Serializer,
}

/// Channel configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChannelConfig {
    /// Output mode.
    pub mode: Mode,
    /// Period in PWM clocks (bits per word in serializer mode).
    pub range: u32,
    /// Invert the output.
    pub inverted: bool,
    /// Output level between transmissions / when stopped (SBIT).
    pub idle_high: bool,
    /// Take data from the FIFO instead of the data register.
    pub use_fifo: bool,
    /// With the FIFO empty, repeat the last word instead of idling.
    /// In serializer mode the last word repeats with this off as well, so
    /// do not rely on the output idling.
    pub repeat_last: bool,
}

impl ChannelConfig {
    /// Mark-space PWM with period `range` clocks.
    pub const fn mark_space(range: u32) -> Self {
        Self {
            mode: Mode::MarkSpace,
            range,
            inverted: false,
            idle_high: false,
            use_fifo: false,
            repeat_last: false,
        }
    }

    /// Balanced PWM over `range` clocks.
    pub const fn balanced(range: u32) -> Self {
        Self {
            mode: Mode::Balanced,
            ..Self::mark_space(range)
        }
    }

    /// Serializer, `bits` per word (1-32), fed from the FIFO.
    pub const fn serializer(bits: u32) -> Self {
        Self {
            mode: Mode::Serializer,
            use_fifo: true,
            ..Self::mark_space(bits)
        }
    }

    /// CTL bits for channel 0 position.
    const fn ctl_bits(&self) -> u32 {
        let mut v = 0;
        match self.mode {
            Mode::MarkSpace => v |= CTL_MSEN,
            Mode::Balanced => {}
            Mode::Serializer => v |= CTL_MODE,
        }
        if self.inverted {
            v |= CTL_POLA;
        }
        if self.idle_high {
            v |= CTL_SBIT;
        }
        if self.use_fifo {
            v |= CTL_USEF;
        }
        if self.repeat_last {
            v |= CTL_RPTL;
        }
        v
    }
}

/// Status flags of a PWM block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status(pub u32);

impl Status {
    /// FIFO full.
    pub fn fifo_full(self) -> bool {
        self.0 & STA_FULL1 != 0
    }
    /// FIFO empty.
    pub fn fifo_empty(self) -> bool {
        self.0 & STA_EMPT1 != 0
    }
    /// A write to the full FIFO was dropped.
    pub fn fifo_write_error(self) -> bool {
        self.0 & STA_WERR1 != 0
    }
    /// A read from the empty FIFO happened.
    pub fn fifo_read_error(self) -> bool {
        self.0 & STA_RERR1 != 0
    }
    /// Channel `n` ran out of data (gap in the output).
    pub fn gap(self, n: u8) -> bool {
        self.0 & (STA_GAPO1 << n) != 0
    }
    /// A bus error occurred.
    pub fn bus_error(self) -> bool {
        self.0 & STA_BERR != 0
    }
    /// Channel `n` is transmitting.
    pub fn channel_active(self, n: u8) -> bool {
        self.0 & (STA_STA1 << n) != 0
    }
}

/// A PWM block split into its two channels and FIFO.
#[derive(Debug)]
pub struct Pwm<D: PwmDevice> {
    /// Channel 0 (PWMx_0, datasheet "channel 1").
    pub channel0: Channel<D, 0>,
    /// Channel 1 (PWMx_1, datasheet "channel 2").
    pub channel1: Channel<D, 1>,
    /// The shared FIFO, status and DMA control.
    pub fifo: Fifo<D>,
}

/// PWM clock periods to wait after a register write (see the module docs).
pub const SYNC_CLOCKS: u64 = 3;

/// Writes a synchronised PWM register and waits until the PWM clock domain
/// has taken it.
fn sync_write(r: &Mmio, offset: usize, value: u32) {
    r.write(offset, value);
    sync_wait();
}

/// Waits [`SYNC_CLOCKS`] periods of the current PWM clock (nothing if the
/// clock is off: then no write can be lost to it either).
fn sync_wait() {
    if let Some(hz) = crate::clocks::measured_rate(crate::clocks::CmClock::Pwm) {
        let hz = hz.raw().max(1) as u64;
        let us = (SYNC_CLOCKS * 1_000_000).div_ceil(hz);
        crate::arch_timer::wait(crate::arch_timer::Duration::micros(us));
    }
}

impl<D: PwmDevice> Pwm<D> {
    /// Takes the block, stops both channels and clears the FIFO and status.
    pub fn new(_dev: D) -> Self {
        let r = D::regs();
        sync_write(&r, CTL, CTL_CLRF);
        sync_write(&r, STA, 0x1FC);
        sync_write(&r, DMAC, 0x0707);
        Self {
            channel0: Channel { _d: PhantomData },
            channel1: Channel { _d: PhantomData },
            fifo: Fifo { _d: PhantomData },
        }
    }
}

/// Channel `N` of PWM block `D`.
#[derive(Debug)]
pub struct Channel<D: PwmDevice, const N: u8> {
    _d: PhantomData<D>,
}

impl<D: PwmDevice, const N: u8> Channel<D, N> {
    fn regs(&self) -> Mmio {
        D::regs()
    }

    const SHIFT: u32 = 8 * N as u32;

    fn modify_ctl(&mut self, mask: u32, value: u32) {
        let r = self.regs();
        // CTL is shared with the other channel; never write CLRF back.
        critical_section::with(|_| {
            let old = r.read(CTL) & !CTL_CLRF;
            r.write(
                CTL,
                (old & !(mask << Self::SHIFT)) | ((value & mask) << Self::SHIFT),
            );
        });
        sync_wait();
    }

    /// Applies `config` (keeps the enable state; data is kept).
    pub fn configure(&mut self, config: ChannelConfig) {
        sync_write(&self.regs(), rng(N), config.range);
        self.modify_ctl(CTL_CHANNEL_MASK & !CTL_PWEN, config.ctl_bits());
    }

    /// Starts the output.
    pub fn enable(&mut self) {
        self.modify_ctl(CTL_PWEN, CTL_PWEN);
    }

    /// Stops the output (it goes to the idle level).
    pub fn disable(&mut self) {
        self.modify_ctl(CTL_PWEN, 0);
    }

    /// Whether the channel is enabled.
    pub fn is_enabled(&self) -> bool {
        self.regs().read(CTL) & (CTL_PWEN << Self::SHIFT) != 0
    }

    /// Sets the period (bits per word in serializer mode). In the PWM modes
    /// use at least 2: Linux `pwm-bcm2835.c` rejects shorter periods
    /// (`PERIOD_MIN`).
    pub fn set_range(&mut self, range: u32) {
        sync_write(&self.regs(), rng(N), range);
    }

    /// Current range.
    pub fn range(&self) -> u32 {
        self.regs().read(rng(N))
    }

    /// Sets the high time in clocks (the word to shift in serializer mode).
    pub fn set_data(&mut self, data: u32) {
        sync_write(&self.regs(), dat(N), data);
    }

    /// Current data register.
    pub fn data(&self) -> u32 {
        self.regs().read(dat(N))
    }

    /// Sets the output polarity.
    pub fn set_inverted(&mut self, inverted: bool) {
        self.modify_ctl(CTL_POLA, if inverted { CTL_POLA } else { 0 });
    }

    /// Ties a pin to this channel, proving it is routed. Returns the pin.
    pub fn output_to<P: PwmPin<D, N>>(&mut self, pin: P) -> P {
        pin
    }
}

/// Maps an `embedded-hal` duty (0..=max) to the data register, with max
/// the range capped to `u16::MAX`.
pub const fn duty_to_data(duty: u16, max: u16, range: u32) -> u32 {
    if max == 0 {
        return 0;
    }
    ((duty as u64 * range as u64) / max as u64) as u32
}

/// `max_duty_cycle` for a range.
pub const fn max_duty(range: u32) -> u16 {
    if range > u16::MAX as u32 {
        u16::MAX
    } else {
        range as u16
    }
}

impl<D: PwmDevice, const N: u8> embedded_hal::pwm::ErrorType for Channel<D, N> {
    type Error = Infallible;
}

/// Duty cycles map onto the data register; `max_duty_cycle` is the range
/// (capped at 65535, then scaled).
impl<D: PwmDevice, const N: u8> embedded_hal::pwm::SetDutyCycle for Channel<D, N> {
    fn max_duty_cycle(&self) -> u16 {
        max_duty(self.range())
    }

    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Infallible> {
        let range = self.range();
        let max = max_duty(range);
        self.set_data(duty_to_data(duty.min(max), max, range));
        Ok(())
    }
}

/// The FIFO, status and DMA control of PWM block `D`.
#[derive(Debug)]
pub struct Fifo<D: PwmDevice> {
    _d: PhantomData<D>,
}

impl<D: PwmDevice> Fifo<D> {
    /// DMA request line of this block.
    pub const DREQ: u8 = D::DREQ;

    /// Writes one word if the FIFO has room.
    pub fn write(&mut self, word: u32) -> nb::Result<(), Infallible> {
        let r = D::regs();
        if r.read(STA) & STA_FULL1 != 0 {
            Err(nb::Error::WouldBlock)
        } else {
            r.write(FIF1, word);
            Ok(())
        }
    }

    /// Writes all `words`, waiting for room.
    pub fn write_blocking(&mut self, words: &[u32]) {
        for &w in words {
            nb::block!(self.write(w)).ok();
        }
    }

    /// Empties the FIFO.
    pub fn clear(&mut self) {
        let r = D::regs();
        critical_section::with(|_| r.write(CTL, (r.read(CTL) & !CTL_CLRF) | CTL_CLRF));
        sync_wait();
    }

    /// Status flags.
    pub fn status(&self) -> Status {
        Status(D::regs().read(STA))
    }

    /// Clears the latched error and gap flags.
    pub fn clear_errors(&mut self) {
        sync_write(
            &D::regs(),
            STA,
            STA_WERR1 | STA_RERR1 | STA_GAPO1 | STA_GAPO1 << 1 | STA_BERR,
        );
    }

    /// Enables DMA requests: DREQ while fewer than `dreq` words are queued,
    /// PANIC below `panic` (both default 7).
    pub fn enable_dma(&mut self, dreq: u8, panic: u8) {
        sync_write(
            &D::regs(),
            DMAC,
            DMAC_ENAB | (panic as u32) << 8 | dreq as u32,
        );
    }

    /// Disables DMA requests.
    pub fn disable_dma(&mut self) {
        let r = D::regs();
        sync_write(&r, DMAC, r.read(DMAC) & !DMAC_ENAB);
    }

    /// Bus address of the FIFO register, as DMA destination.
    pub fn fifo_bus_address(&self) -> u32 {
        pac::bus_address(D::BASE + FIF1).unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn duty_mapping() {
        assert_eq!(max_duty(1000), 1000);
        assert_eq!(max_duty(100_000), u16::MAX);
        assert_eq!(duty_to_data(500, 1000, 1000), 500);
        assert_eq!(duty_to_data(u16::MAX, u16::MAX, 100_000), 100_000);
        assert_eq!(duty_to_data(u16::MAX / 2, u16::MAX, 100_000), 49_999);
        assert_eq!(duty_to_data(1, 0, 10), 0);
    }

    #[test]
    fn ctl_bits() {
        assert_eq!(ChannelConfig::mark_space(10).ctl_bits(), CTL_MSEN);
        assert_eq!(ChannelConfig::balanced(10).ctl_bits(), 0);
        assert_eq!(
            ChannelConfig::serializer(32).ctl_bits(),
            CTL_MODE | CTL_USEF
        );
        let c = ChannelConfig {
            inverted: true,
            idle_high: true,
            repeat_last: true,
            ..ChannelConfig::mark_space(1)
        };
        assert_eq!(c.ctl_bits(), CTL_MSEN | CTL_POLA | CTL_SBIT | CTL_RPTL);
        assert_eq!(CTL_CHANNEL_MASK & CTL_CLRF, 0);
    }
}

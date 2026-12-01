//! SPI masters SPI0, SPI3, SPI4, SPI5 and SPI6.
//!
//! ```no_run
//! # use bcm2711_hal::{gpio::Pins, pac::Peripherals, spi::Spi, mailbox};
//! # use bcm2711_hal::fugit::RateExtU32;
//! # use embedded_hal::spi::{SpiBus, MODE_0};
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let core = bcm2711_hal::clocks::measured_core_clock().unwrap();
//! let pins = (pins.gpio11.into_alt0(), pins.gpio10.into_alt0(), pins.gpio9.into_alt0());
//! let mut spi = Spi::new(p.SPI0, pins, 1.MHz(), MODE_0, core);
//! let mut buf = [0x9F, 0, 0, 0];
//! spi.transfer_in_place(&mut buf).unwrap();
//! ```
//!
//! # Clock
//!
//! SCLK is the VPU core clock divided by an even divider (2 to 65536).
//! The core clock can change with the firmware's frequency scaling unless
//! config.txt fixes it (`core_freq` / `core_freq_min`, as `boot/config.txt`
//! does), and under-voltage throttling lowers it anyway; pass the value
//! from [`clocks::measured_core_clock`](crate::clocks::measured_core_clock),
//! not `mailbox::clock_rate(Clock::Core)`, which reports the configured
//! rate.
//!
//! # Chip select
//!
//! [`Spi`] implements [`SpiBus`]: chip select is the caller's business,
//! e.g. a GPIO output with `embedded_hal_bus::spi::ExclusiveDevice` (or
//! `RefCellDevice` for several devices on one bus). To use the
//! controller's own CE lines instead, wrap the bus in a [`HwCsDevice`]
//! ([`Spi::into_device`]), which implements [`SpiDevice`] and keeps the
//! line asserted for a whole transaction.
//!
//! # Interrupts and DMA
//!
//! All SPI masters share VC IRQ 54 (GIC SPI 150); the PACTL_CS register
//! (0x7E20_4E00) tells which one fired. [`Spi::set_interrupts`] enables the
//! RX-threshold and done interrupts.
//!
//! For DMA, [`SpiInstance::DREQ_TX`]/[`SpiInstance::DREQ_RX`] are the DREQ
//! lines, [`Spi::fifo_bus_address`] the FIFO register, and
//! [`Spi::set_dma_thresholds`] / [`Spi::set_dma`] prepare the controller.
//! SPI4 and SPI5 share their DREQs with UART3 and UART5;
//! [`Spi::route_dreq`] switches the PACTL_CS multiplexer to the SPI.
//! LoSSI mode is not supported.
//!
//! With the `async` feature, [`Spi`] implements `embedded_hal_async`'s
//! `SpiBus` and [`HwCsDevice`] its `SpiDevice`; they yield to the executor
//! while the FIFOs are busy, polled or interrupt-driven
//! (`async_irq`, `async` feature).

use crate::arch_timer;
use crate::pac::{self, Mmio, Peripheral};
use crate::typelevel::{NoPin, Sealed};
use crate::valid_pins;
use core::convert::Infallible;
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{Mode, Operation, Phase, Polarity, SpiBus, SpiDevice};
use fugit::HertzU32;

const CS: usize = 0x00;
const FIFO: usize = 0x04;
const CLK: usize = 0x08;
const DLEN: usize = 0x0C;
const DC: usize = 0x14;

const CS_CS_MASK: u32 = 0b11;
const CS_CPHA: u32 = 1 << 2;
const CS_CPOL: u32 = 1 << 3;
const CS_CLEAR_TX: u32 = 1 << 4;
const CS_CLEAR_RX: u32 = 1 << 5;
const CS_CSPOL: u32 = 1 << 6;
const CS_TA: u32 = 1 << 7;
const CS_DMAEN: u32 = 1 << 8;
const CS_INTD: u32 = 1 << 9;
const CS_INTR: u32 = 1 << 10;
const CS_ADCS: u32 = 1 << 11;
const CS_DONE: u32 = 1 << 16;
const CS_RXD: u32 = 1 << 17;
const CS_TXD: u32 = 1 << 18;
const CS_CSPOL0: u32 = 1 << 21;

/// Depth of the TX and RX FIFOs in bytes.
pub const FIFO_DEPTH: usize = 64;

/// PACTL_CS: peripheral interrupt summary and DREQ multiplexer.
const PACTL_CS: usize = 0xFE20_4E00;

/// An SPI master instance.
pub trait SpiInstance: Peripheral + Sealed {
    /// DREQ line for transmit, if the instance has one.
    const DREQ_TX: Option<u8>;
    /// DREQ line for receive, if the instance has one.
    const DREQ_RX: Option<u8>;
    /// PACTL_CS bit that routes the shared DREQs to this SPI (SPI4, SPI5).
    const DREQ_MUX_BIT: Option<u32>;
    /// Bit of this SPI in the PACTL_CS interrupt summary.
    const IRQ_BIT: u32;
}

macro_rules! instances {
    ($($D:ident: $tx:expr, $rx:expr, $mux:expr, $bit:expr;)*) => {$(
        impl Sealed for pac::$D {}
        impl SpiInstance for pac::$D {
            const DREQ_TX: Option<u8> = $tx;
            const DREQ_RX: Option<u8> = $rx;
            const DREQ_MUX_BIT: Option<u32> = $mux;
            const IRQ_BIT: u32 = $bit;
        }
    )*};
}

instances! {
    SPI0: Some(6), Some(7), None, 0;
    SPI3: None, None, None, 3;
    SPI4: Some(19), Some(20), Some(24), 4;
    SPI5: Some(21), Some(22), Some(25), 5;
    SPI6: Some(23), Some(27), None, 6;
}

/// A pin that can be SCLK of `S`.
pub trait SclkPin<S>: Sealed {}
/// A pin that can be MOSI of `S`.
pub trait MosiPin<S>: Sealed {}
/// A pin that can be MISO of `S`.
pub trait MisoPin<S>: Sealed {}
/// A pin that can be chip-select line `CS` (CE0, CE1, CE2) of `S`.
pub trait CsPin<S>: Sealed {
    /// The chip-select line.
    const CS: ChipSelect;
}

impl<S> MosiPin<S> for NoPin {}
impl<S> MisoPin<S> for NoPin {}

valid_pins!(SclkPin<pac::SPI0>: Gpio11 => FunctionAlt0, Gpio39 => FunctionAlt0, Gpio42 => FunctionAlt4);
valid_pins!(MosiPin<pac::SPI0>: Gpio10 => FunctionAlt0, Gpio38 => FunctionAlt0, Gpio41 => FunctionAlt4);
valid_pins!(MisoPin<pac::SPI0>: Gpio9 => FunctionAlt0, Gpio37 => FunctionAlt0, Gpio40 => FunctionAlt4);
valid_pins!(SclkPin<pac::SPI3>: Gpio3 => FunctionAlt3);
valid_pins!(MosiPin<pac::SPI3>: Gpio2 => FunctionAlt3);
valid_pins!(MisoPin<pac::SPI3>: Gpio1 => FunctionAlt3);
valid_pins!(SclkPin<pac::SPI4>: Gpio7 => FunctionAlt3);
valid_pins!(MosiPin<pac::SPI4>: Gpio6 => FunctionAlt3);
valid_pins!(MisoPin<pac::SPI4>: Gpio5 => FunctionAlt3);
valid_pins!(SclkPin<pac::SPI5>: Gpio15 => FunctionAlt3);
valid_pins!(MosiPin<pac::SPI5>: Gpio14 => FunctionAlt3);
valid_pins!(MisoPin<pac::SPI5>: Gpio13 => FunctionAlt3);
valid_pins!(SclkPin<pac::SPI6>: Gpio21 => FunctionAlt3);
valid_pins!(MosiPin<pac::SPI6>: Gpio20 => FunctionAlt3);
valid_pins!(MisoPin<pac::SPI6>: Gpio19 => FunctionAlt3);

macro_rules! cs_pins {
    ($S:ty: $($Id:ident => $F:ident: $cs:ident),+ $(,)?) => {$(
        impl<P: crate::gpio::PullType> CsPin<$S>
            for crate::gpio::Pin<crate::gpio::$Id, crate::gpio::$F, P>
        {
            const CS: ChipSelect = ChipSelect::$cs;
        }
    )+};
}

cs_pins!(pac::SPI0:
    Gpio8 => FunctionAlt0: Cs0, Gpio7 => FunctionAlt0: Cs1,
    Gpio36 => FunctionAlt0: Cs0, Gpio35 => FunctionAlt0: Cs1,
    Gpio43 => FunctionAlt4: Cs0, Gpio44 => FunctionAlt4: Cs1, Gpio45 => FunctionAlt4: Cs2,
);
cs_pins!(pac::SPI3: Gpio0 => FunctionAlt3: Cs0, Gpio24 => FunctionAlt5: Cs1);
cs_pins!(pac::SPI4: Gpio4 => FunctionAlt3: Cs0, Gpio25 => FunctionAlt5: Cs1);
cs_pins!(pac::SPI5: Gpio12 => FunctionAlt3: Cs0, Gpio26 => FunctionAlt5: Cs1);
cs_pins!(pac::SPI6: Gpio18 => FunctionAlt3: Cs0, Gpio27 => FunctionAlt5: Cs1);

/// Pins of a bus: `(sclk, mosi, miso)`; MOSI or MISO may be [`NoPin`].
pub trait ValidPinout<S>: Sealed {}

impl<S, SCLK: SclkPin<S>, MOSI: MosiPin<S>, MISO: MisoPin<S>> ValidPinout<S>
    for (SCLK, MOSI, MISO)
{
}

/// A hardware chip-select line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ChipSelect {
    /// CE0.
    Cs0 = 0,
    /// CE1.
    Cs1 = 1,
    /// CE2 (SPI0 on GPIO45 only).
    Cs2 = 2,
}

/// Computes the CDIV value for `freq` from `core_clock`: the smallest even
/// divider whose SCLK does not exceed `freq`, clamped to 2..=65536 (65536
/// is written as 0). Returns (register value, resulting divider).
pub const fn clock_divider(core_clock: u32, freq: u32) -> (u32, u32) {
    let freq = if freq == 0 { 1 } else { freq };
    let mut div = core_clock.div_ceil(freq);
    if div & 1 != 0 {
        div += 1;
    }
    if div < 2 {
        div = 2;
    }
    if div >= 65536 { (0, 65536) } else { (div, div) }
}

/// CS register mode bits for `mode`.
pub const fn mode_bits(mode: Mode) -> u32 {
    let cpol = match mode.polarity {
        Polarity::IdleLow => 0,
        Polarity::IdleHigh => CS_CPOL,
    };
    let cpha = match mode.phase {
        Phase::CaptureOnFirstTransition => 0,
        Phase::CaptureOnSecondTransition => CS_CPHA,
    };
    cpol | cpha
}

/// A configured SPI master.
#[derive(Debug)]
pub struct Spi<S: SpiInstance, P: ValidPinout<S>> {
    instance: S,
    pins: P,
    regs: Mmio,
    core_clock: HertzU32,
    frequency: HertzU32,
    /// Frequency asked for in the last `set_frequency`.
    requested: HertzU32,
    /// CS register bits kept across transfers (mode, CS line, polarity).
    base: u32,
}

impl<S: SpiInstance, P: ValidPinout<S>> Spi<S, P> {
    /// Configures `instance` for `frequency` (rounded down to what the
    /// divider can make) and `mode`. `core_clock` is the VPU core clock.
    pub fn new(
        instance: S,
        pins: P,
        frequency: HertzU32,
        mode: Mode,
        core_clock: HertzU32,
    ) -> Self {
        let regs = S::regs();
        regs.write(CS, CS_CLEAR_TX | CS_CLEAR_RX);
        let mut spi = Self {
            instance,
            pins,
            regs,
            core_clock,
            frequency,
            requested: frequency,
            base: 0,
        };
        spi.set_frequency(frequency);
        spi.set_mode(mode);
        spi
    }

    /// Sets the SCLK frequency; returns the frequency actually used.
    pub fn set_frequency(&mut self, frequency: HertzU32) -> HertzU32 {
        let (cdiv, div) = clock_divider(self.core_clock.raw(), frequency.raw());
        self.regs.write(CLK, cdiv);
        self.requested = frequency;
        self.frequency = HertzU32::from_raw(self.core_clock.raw() / div);
        self.frequency
    }

    /// Tells the driver the core clock changed (e.g. after
    /// `clocks::firmware::set_core_clock`) and re-derives the divider for
    /// the frequency last asked for. Returns the new SCLK. Only call
    /// between transfers.
    pub fn set_core_clock(&mut self, core_clock: HertzU32) -> HertzU32 {
        self.core_clock = core_clock;
        self.set_frequency(self.requested)
    }

    /// The SCLK frequency in use.
    pub fn frequency(&self) -> HertzU32 {
        self.frequency
    }

    /// Sets clock polarity and phase.
    pub fn set_mode(&mut self, mode: Mode) {
        self.base = (self.base & !(CS_CPOL | CS_CPHA)) | mode_bits(mode);
        self.regs.write(CS, self.base);
    }

    /// Selects the CE line asserted while a transfer runs, and whether it
    /// is active high. Only matters if that pin is muxed to the SPI.
    pub fn set_chip_select(&mut self, cs: ChipSelect, active_high: bool) {
        let n = cs as u32;
        let pol_bits = CS_CSPOL | (CS_CSPOL0 << n);
        self.base &= !(CS_CS_MASK | CS_CSPOL | (0b111 * CS_CSPOL0));
        self.base |= n;
        if active_high {
            self.base |= pol_bits;
        }
        self.regs.write(CS, self.base);
    }

    /// Enables the "RX FIFO needs reading" and "done" interrupts.
    pub fn set_interrupts(&mut self, rx_threshold: bool, done: bool) {
        self.base &= !(CS_INTR | CS_INTD);
        if rx_threshold {
            self.base |= CS_INTR;
        }
        if done {
            self.base |= CS_INTD;
        }
        self.regs.write(CS, self.base);
    }

    /// Enables DMA mode (DMAEN) and, with `auto_cs`, automatic de-assertion
    /// of chip select at the end of each DMA transfer (ADCS). The first
    /// word the TX DMA channel writes then carries the length and CS bits
    /// (see datasheet 9.6.3).
    ///
    /// BCM2835 datasheet errata (p158, elinux): in that DMA flow ADCS is
    /// required, or SCLK never runs; the length/CS word also overwrites the
    /// CSPOL bits; leftover FIFO bytes from an earlier transfer go out
    /// first (clear the FIFOs before); use `WAIT_RESP` on the DMA channels
    /// and don't clear the FIFOs in the same write that sets TA.
    pub fn set_dma(&mut self, enable: bool, auto_cs: bool) {
        self.base &= !(CS_DMAEN | CS_ADCS);
        if enable {
            self.base |= CS_DMAEN;
            if auto_cs {
                self.base |= CS_ADCS;
            }
        }
        self.regs.write(CS, self.base);
    }

    /// Sets the DMA request and panic thresholds (DC register).
    pub fn set_dma_thresholds(&mut self, tx_dreq: u8, tx_panic: u8, rx_dreq: u8, rx_panic: u8) {
        self.regs.write(
            DC,
            (rx_panic as u32) << 24
                | (rx_dreq as u32) << 16
                | (tx_panic as u32) << 8
                | tx_dreq as u32,
        );
    }

    /// Sets DLEN, the byte count of a DMA transfer.
    pub fn set_dma_length(&mut self, len: u16) {
        self.regs.write(DLEN, len as u32);
    }

    /// Routes the DREQ lines this SPI shares with a UART (SPI4: UART3,
    /// SPI5: UART5) to the SPI. No effect on the other instances.
    pub fn route_dreq(&mut self) {
        if let Some(bit) = S::DREQ_MUX_BIT {
            let pactl = Mmio::new(PACTL_CS);
            critical_section::with(|_| pactl.set_bits(0, 1 << bit));
        }
    }

    /// Bus address of the FIFO register, for DMA.
    pub fn fifo_bus_address(&self) -> u32 {
        pac::bus_address(S::BASE + FIFO).unwrap()
    }

    /// Disables the controller and returns the instance and pins.
    pub fn free(self) -> (S, P) {
        self.regs.write(CS, CS_CLEAR_TX | CS_CLEAR_RX);
        (self.instance, self.pins)
    }

    /// Wraps the bus in a [`SpiDevice`] using hardware chip select `cs`.
    pub fn into_device<CS: CsPin<S>>(self, cs: CS) -> HwCsDevice<S, P, CS> {
        self.into_device_with_polarity(cs, false)
    }

    /// Like [`Self::into_device`] for an active-high chip select.
    pub fn into_device_with_polarity<CS: CsPin<S>>(
        mut self,
        cs: CS,
        active_high: bool,
    ) -> HwCsDevice<S, P, CS> {
        self.set_chip_select(CS::CS, active_high);
        HwCsDevice { spi: self, cs }
    }

    /// Starts a transfer (TA = 1, CS asserted). The FIFOs were cleared when
    /// the previous transfer ended ([`Self::end`]) or in `new`: clearing them
    /// in the same write as setting TA can lose clocks, and clearing TX can
    /// glitch an asserted CS (BCM2835 datasheet errata p155/p158, elinux);
    /// Linux `spi-bcm2835.c` also starts with plain `cs | TA`.
    fn begin(&mut self) {
        self.regs.write(CS, self.base | CS_TA);
    }

    /// Waits for DONE and ends the transfer (TA = 0, CS released), then
    /// clears the FIFOs with TA off and writes DONE, as Linux'
    /// `bcm2835_spi_reset_hw` does ("transmission sometimes breaks unless
    /// the DONE bit is written at the end of every transfer").
    fn end(&mut self) {
        while self.regs.read(CS) & CS_DONE == 0 {
            core::hint::spin_loop();
        }
        self.regs.write(CS, self.base);
        self.regs
            .write(CS, self.base | CS_DONE | CS_CLEAR_TX | CS_CLEAR_RX);
    }

    /// Shifts `len = max(tx_len, rx_len)` bytes with TA already set. TX bytes
    /// past `tx_len` are 0, RX bytes past `rx_len` are dropped. Byte `i` is
    /// read from `tx` before byte `i` is stored to `rx`, so both may point
    /// to the same buffer.
    ///
    /// # Safety
    /// `tx` must be valid for `tx_len` reads, `rx` for `rx_len` writes.
    unsafe fn shift(&mut self, tx: *const u8, tx_len: usize, rx: *mut u8, rx_len: usize) {
        let mut xfer = Shift::new(tx, tx_len, rx, rx_len);
        while !unsafe { self.shift_step(&mut xfer) } {}
    }

    /// Moves what the FIFOs allow now. Returns whether all bytes are done.
    ///
    /// # Safety
    /// As [`Self::shift`] for the pointers in `x`.
    unsafe fn shift_step(&mut self, x: &mut Shift) -> bool {
        // Keep at most a FIFO's worth in flight so RX never overflows.
        while x.sent < x.len && x.sent - x.received < FIFO_DEPTH && self.regs.read(CS) & CS_TXD != 0
        {
            let b = if x.sent < x.tx_len {
                unsafe { *x.tx.add(x.sent) }
            } else {
                0
            };
            self.regs.write(FIFO, b as u32);
            x.sent += 1;
        }
        while x.received < x.sent && self.regs.read(CS) & CS_RXD != 0 {
            let b = self.regs.read(FIFO) as u8;
            if x.received < x.rx_len {
                unsafe { *x.rx.add(x.received) = b };
            }
            x.received += 1;
        }
        x.received >= x.len
    }

    fn transfer_raw(&mut self, tx: *const u8, tx_len: usize, rx: *mut u8, rx_len: usize) {
        self.begin();
        unsafe { self.shift(tx, tx_len, rx, rx_len) };
        self.end();
    }
}

/// Progress of one [`Spi::shift`].
struct Shift {
    tx: *const u8,
    tx_len: usize,
    rx: *mut u8,
    rx_len: usize,
    len: usize,
    sent: usize,
    received: usize,
}

impl Shift {
    fn new(tx: *const u8, tx_len: usize, rx: *mut u8, rx_len: usize) -> Self {
        Self {
            tx,
            tx_len,
            rx,
            rx_len,
            len: tx_len.max(rx_len),
            sent: 0,
            received: 0,
        }
    }
}

impl<S: SpiInstance, P: ValidPinout<S>> embedded_hal::spi::ErrorType for Spi<S, P> {
    /// Transfers cannot fail: the master clocks every byte.
    type Error = Infallible;
}

impl<S: SpiInstance, P: ValidPinout<S>> SpiBus<u8> for Spi<S, P> {
    fn read(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        self.transfer_raw(core::ptr::null(), 0, words.as_mut_ptr(), words.len());
        Ok(())
    }

    fn write(&mut self, words: &[u8]) -> Result<(), Infallible> {
        self.transfer_raw(words.as_ptr(), words.len(), core::ptr::null_mut(), 0);
        Ok(())
    }

    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Infallible> {
        self.transfer_raw(write.as_ptr(), write.len(), read.as_mut_ptr(), read.len());
        Ok(())
    }

    fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        let p = words.as_mut_ptr();
        self.transfer_raw(p, words.len(), p, words.len());
        Ok(())
    }

    /// Transfers complete before the methods return; nothing to flush.
    fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

/// An [`SpiDevice`] on the controller's own chip-select line. The line is
/// asserted for the whole transaction: the transfer stays active (TA = 1)
/// between operations, during which SCLK simply pauses.
#[derive(Debug)]
pub struct HwCsDevice<S: SpiInstance, P: ValidPinout<S>, CS: CsPin<S>> {
    spi: Spi<S, P>,
    cs: CS,
}

impl<S: SpiInstance, P: ValidPinout<S>, CS: CsPin<S>> HwCsDevice<S, P, CS> {
    /// The underlying bus, e.g. to change frequency or mode.
    pub fn bus(&mut self) -> &mut Spi<S, P> {
        &mut self.spi
    }

    /// Returns the bus and the chip-select pin.
    pub fn free(self) -> (Spi<S, P>, CS) {
        (self.spi, self.cs)
    }
}

impl<S: SpiInstance, P: ValidPinout<S>, CS: CsPin<S>> embedded_hal::spi::ErrorType
    for HwCsDevice<S, P, CS>
{
    /// Transfers cannot fail: the master clocks every byte.
    type Error = Infallible;
}

impl<S: SpiInstance, P: ValidPinout<S>, CS: CsPin<S>> SpiDevice<u8> for HwCsDevice<S, P, CS> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Infallible> {
        let spi = &mut self.spi;
        spi.begin();
        for op in operations {
            match op {
                Operation::Read(buf) => unsafe {
                    spi.shift(core::ptr::null(), 0, buf.as_mut_ptr(), buf.len())
                },
                Operation::Write(buf) => unsafe {
                    spi.shift(buf.as_ptr(), buf.len(), core::ptr::null_mut(), 0)
                },
                Operation::Transfer(read, write) => unsafe {
                    spi.shift(write.as_ptr(), write.len(), read.as_mut_ptr(), read.len())
                },
                Operation::TransferInPlace(buf) => unsafe {
                    let p = buf.as_mut_ptr();
                    spi.shift(p, buf.len(), p, buf.len())
                },
                Operation::DelayNs(ns) => {
                    // Let the last byte finish clocking before the pause.
                    while spi.regs.read(CS) & CS_DONE == 0 {
                        core::hint::spin_loop();
                    }
                    arch_timer::Delay::new().delay_ns(*ns);
                }
            }
        }
        spi.end();
        Ok(())
    }
}

/// Async transfers (`async` feature): the blocking register sequences,
/// yielding to the executor whenever the FIFOs make no progress. Polled,
/// or woken by the SPI interrupt after [`async_irq::enable`].
#[cfg(feature = "async")]
mod asynch_impl {
    use super::*;
    use crate::asynch::wait_irq_or_poll;
    use core::sync::atomic::Ordering;

    fn irq_on() -> bool {
        async_irq::IRQ_ON.load(Ordering::Acquire)
    }

    impl<S: SpiInstance, P: ValidPinout<S>> Spi<S, P> {
        /// # Safety
        /// As [`Spi::shift`].
        async unsafe fn shift_async(
            &mut self,
            tx: *const u8,
            tx_len: usize,
            rx: *mut u8,
            rx_len: usize,
        ) {
            let mut xfer = Shift::new(tx, tx_len, rx, rx_len);
            let regs = self.regs;
            // DONE fires once the TX FIFO has drained (so all bytes in
            // flight are in the RX FIFO), RXR when the RX FIFO is 3/4
            // full: either means progress is possible.
            wait_irq_or_poll(
                &async_irq::WAKERS[S::IRQ_BIT as usize],
                irq_on,
                || async_irq::arm(regs),
                || unsafe { self.shift_step(&mut xfer) }.then_some(()),
            )
            .await
        }

        async fn wait_done(&mut self) {
            let regs = self.regs;
            wait_irq_or_poll(
                &async_irq::WAKERS[S::IRQ_BIT as usize],
                irq_on,
                || async_irq::arm(regs),
                || (self.regs.read(CS) & CS_DONE != 0).then_some(()),
            )
            .await
        }

        async fn transfer_raw_async(
            &mut self,
            tx: *const u8,
            tx_len: usize,
            rx: *mut u8,
            rx_len: usize,
        ) {
            self.begin();
            unsafe { self.shift_async(tx, tx_len, rx, rx_len).await };
            self.wait_done().await;
            self.end();
        }
    }

    impl<S: SpiInstance, P: ValidPinout<S>> embedded_hal_async::spi::SpiBus<u8> for Spi<S, P> {
        async fn read(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
            self.transfer_raw_async(core::ptr::null(), 0, words.as_mut_ptr(), words.len())
                .await;
            Ok(())
        }

        async fn write(&mut self, words: &[u8]) -> Result<(), Infallible> {
            self.transfer_raw_async(words.as_ptr(), words.len(), core::ptr::null_mut(), 0)
                .await;
            Ok(())
        }

        async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Infallible> {
            self.transfer_raw_async(write.as_ptr(), write.len(), read.as_mut_ptr(), read.len())
                .await;
            Ok(())
        }

        async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
            let p = words.as_mut_ptr();
            self.transfer_raw_async(p, words.len(), p, words.len())
                .await;
            Ok(())
        }

        async fn flush(&mut self) -> Result<(), Infallible> {
            Ok(())
        }
    }

    impl<S: SpiInstance, P: ValidPinout<S>, CS: CsPin<S>> embedded_hal_async::spi::SpiDevice<u8>
        for HwCsDevice<S, P, CS>
    {
        async fn transaction(
            &mut self,
            operations: &mut [Operation<'_, u8>],
        ) -> Result<(), Infallible> {
            let spi = &mut self.spi;
            spi.begin();
            for op in operations {
                match op {
                    Operation::Read(buf) => unsafe {
                        spi.shift_async(core::ptr::null(), 0, buf.as_mut_ptr(), buf.len())
                            .await
                    },
                    Operation::Write(buf) => unsafe {
                        spi.shift_async(buf.as_ptr(), buf.len(), core::ptr::null_mut(), 0)
                            .await
                    },
                    Operation::Transfer(read, write) => unsafe {
                        spi.shift_async(write.as_ptr(), write.len(), read.as_mut_ptr(), read.len())
                            .await
                    },
                    Operation::TransferInPlace(buf) => unsafe {
                        let p = buf.as_mut_ptr();
                        spi.shift_async(p, buf.len(), p, buf.len()).await
                    },
                    Operation::DelayNs(ns) => {
                        spi.wait_done().await;
                        embedded_hal_async::delay::DelayNs::delay_ns(
                            &mut crate::time::Delay::new(),
                            *ns,
                        )
                        .await;
                    }
                }
            }
            spi.wait_done().await;
            spi.end();
            Ok(())
        }
    }
}

/// Interrupt-driven async SPI (`async` feature).
///
/// Without [`enable`](async_irq::enable), the `embedded-hal-async` futures
/// of [`Spi`] and [`HwCsDevice`] poll the FIFO flags. After it, a waiting
/// future enables the DONE and RX-threshold interrupts (INTD, INTR) of its
/// controller, and [`on_interrupt`](async_irq::on_interrupt), installed for
/// [`Interrupt::Spi`] (shared by SPI0 and SPI3-6), masks them again and
/// wakes it. Call `interrupt::init()` first and unmask IRQs on the cores
/// that run the tasks.
///
/// While enabled, the handler owns INTD and INTR of every SPI master; do
/// not use [`Spi::set_interrupts`] at the same time.
///
/// [`Interrupt::Spi`]: crate::interrupt::Interrupt::Spi
#[cfg(feature = "async")]
pub mod async_irq {
    use super::*;
    use crate::asynch::WakerSlot;
    use crate::interrupt::{self, Interrupt};
    use core::sync::atomic::{AtomicBool, Ordering};

    pub(super) static IRQ_ON: AtomicBool = AtomicBool::new(false);
    /// Indexed by SPI number (PACTL_CS bit); 1 and 2 are the AUX SPIs.
    pub(super) static WAKERS: [WakerSlot; 7] = [const { WakerSlot::new() }; 7];

    const BASES: [Option<usize>; 7] = [
        Some(pac::SPI0::BASE),
        None,
        None,
        Some(pac::SPI3::BASE),
        Some(pac::SPI4::BASE),
        Some(pac::SPI5::BASE),
        Some(pac::SPI6::BASE),
    ];

    /// CS bits a read-modify-write must not write back: the FIFO clears
    /// (act on 1) and the read-only status bits 16-20.
    const CS_NO_WRITEBACK: u32 = CS_CLEAR_TX | CS_CLEAR_RX | (0x1F << 16);

    fn set_ints(regs: Mmio, on: bool) {
        critical_section::with(|_| {
            let cs = regs.read(CS) & !CS_NO_WRITEBACK & !(CS_INTD | CS_INTR);
            regs.write(CS, if on { cs | CS_INTD | CS_INTR } else { cs });
        });
    }

    /// Enables INTD and INTR of the controller at `regs`.
    pub(super) fn arm(regs: Mmio) {
        set_ints(regs, true);
    }

    /// Installs [`on_interrupt`] and switches the async SPI futures to
    /// interrupt-driven waking.
    pub fn enable() {
        interrupt::register(Interrupt::Spi, on_interrupt);
        interrupt::enable(Interrupt::Spi);
        IRQ_ON.store(true, Ordering::Release);
    }

    /// Back to polled waits; disables the SPI interrupt and wakes every
    /// waiting future so it re-polls.
    pub fn disable() {
        IRQ_ON.store(false, Ordering::Release);
        interrupt::disable(Interrupt::Spi);
        interrupt::unregister(Interrupt::Spi);
        for w in WAKERS.iter() {
            w.wake();
        }
    }

    /// Shared SPI interrupt handler: masks INTD/INTR of every controller
    /// flagged in PACTL_CS and wakes its future.
    pub fn on_interrupt() {
        let summary = interrupt::pactl_status();
        for (i, base) in BASES.iter().enumerate() {
            let Some(base) = *base else { continue };
            if summary.spi(i as u8) {
                set_ints(Mmio::new(base), false);
                WAKERS[i].wake();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::spi::{MODE_0, MODE_1, MODE_2, MODE_3};

    #[test]
    fn dividers() {
        // 500 MHz core: 1 MHz needs exactly 500.
        assert_eq!(clock_divider(500_000_000, 1_000_000), (500, 500));
        // 3 MHz: 166.67 -> 167 -> even 168 (2.976 MHz, not faster).
        assert_eq!(clock_divider(500_000_000, 3_000_000), (168, 168));
        // Faster than core / 2 clamps to 2.
        assert_eq!(clock_divider(500_000_000, 400_000_000), (2, 2));
        // Too slow: 65536 written as 0.
        assert_eq!(clock_divider(500_000_000, 1_000), (0, 65536));
        assert_eq!(clock_divider(500_000_000, 0), (0, 65536));
    }

    #[test]
    fn modes() {
        assert_eq!(mode_bits(MODE_0), 0);
        assert_eq!(mode_bits(MODE_1), CS_CPHA);
        assert_eq!(mode_bits(MODE_2), CS_CPOL);
        assert_eq!(mode_bits(MODE_3), CS_CPOL | CS_CPHA);
    }
}

//! PL011 UARTs: UART0, UART2, UART3, UART4, UART5.
//!
//! ```no_run
//! # use bcm2711_hal::{gpio::Pins, pac::Peripherals, uart::{Uart, UartConfig}};
//! # use bcm2711_hal::fugit::RateExtU32;
//! # use core::fmt::Write;
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
//! let mut uart = Uart::new(p.UART0, pins, UartConfig::default(), 48.MHz()).unwrap();
//! writeln!(uart, "hello").unwrap();
//! ```
//!
//! The reference clock of all PL011s is the firmware's UART clock, fixed to
//! 48 MHz by `init_uart_clock=48000000` in config.txt (query it with
//! `mailbox::clock_rate(Clock::Uart)`).
//!
//! The BCM2711 instantiates the ARM PL011 (DDI 0183) without the IrDA
//! encoder (ILPR) and with only TXD, RXD, nCTS and nRTS wired: no DSR,
//! DTR, DCD or RI, and no modem status deltas (BCM2711 datasheet 11.2,
//! 11.3). The integration test registers (ITCR/ITIP/ITOP/TDR) are left
//! alone.
//!
//! Interrupts: all PL011s share VC IRQ 57 (`interrupt::Interrupt::Uart`);
//! [`Uart::pending_interrupts`] tells which events fired.
//!
//! With the `async` feature, [`Uart`] implements `embedded-io-async`
//! `Read` and `Write`, polled or interrupt-driven (`async_irq`).

use crate::pac::{self, Mmio, Peripheral};
use crate::typelevel::Sealed;
use crate::valid_pins;
use fugit::HertzU32;

const DR: usize = 0x00;
const RSRECR: usize = 0x04;
const FR: usize = 0x18;
const IBRD: usize = 0x24;
const FBRD: usize = 0x28;
const LCRH: usize = 0x2C;
const CR: usize = 0x30;
const IFLS: usize = 0x34;
const IMSC: usize = 0x38;
const MIS: usize = 0x40;
const ICR: usize = 0x44;
const DMACR: usize = 0x48;

const FR_BUSY: u32 = 1 << 3;
const FR_RXFE: u32 = 1 << 4;
const FR_TXFF: u32 = 1 << 5;
const FR_TXFE: u32 = 1 << 7;

const LCRH_BRK: u32 = 1 << 0;
const LCRH_PEN: u32 = 1 << 1;
const LCRH_EPS: u32 = 1 << 2;
const LCRH_STP2: u32 = 1 << 3;
const LCRH_FEN: u32 = 1 << 4;
const LCRH_SPS: u32 = 1 << 7;

const CR_UARTEN: u32 = 1 << 0;
const CR_LBE: u32 = 1 << 7;
const CR_TXE: u32 = 1 << 8;
const CR_RXE: u32 = 1 << 9;
const CR_RTSEN: u32 = 1 << 14;
const CR_CTSEN: u32 = 1 << 15;

const DR_FE: u32 = 1 << 8;
const DR_PE: u32 = 1 << 9;
const DR_BE: u32 = 1 << 10;
const DR_OE: u32 = 1 << 11;

/// A PL011 instance.
pub trait UartDevice: Peripheral + Sealed {
    /// DMA request line for transmit (see `dma::Dreq`).
    const DREQ_TX: u8;
    /// DMA request line for receive.
    const DREQ_RX: u8;
    /// Bit in the PACTL_CS interrupt summary (VC IRQ 57).
    const IRQ_BIT: u32;
    /// Index of the instance (0: UART0, 1: UART2, ... 4: UART5).
    const INDEX: usize;
}

macro_rules! devices {
    ($($D:ident: $tx:expr, $rx:expr, $bit:expr, $index:expr;)*) => {$(
        impl Sealed for pac::$D {}
        impl UartDevice for pac::$D {
            const DREQ_TX: u8 = $tx;
            const DREQ_RX: u8 = $rx;
            const IRQ_BIT: u32 = $bit;
            const INDEX: usize = $index;
        }
    )*};
}

devices! {
    UART0: 12, 14, 20, 0;
    UART2: 28, 29, 19, 1;
    UART3: 19, 20, 18, 2;
    UART4: 30, 31, 17, 3;
    UART5: 21, 22, 16, 4;
}

/// A pin that can be the TX line of `U`.
pub trait TxPin<U>: Sealed {}
/// A pin that can be the RX line of `U`.
pub trait RxPin<U>: Sealed {}
/// A pin that can be the CTS line of `U`.
pub trait CtsPin<U>: Sealed {}
/// A pin that can be the RTS line of `U`.
pub trait RtsPin<U>: Sealed {}

pub use crate::typelevel::NoPin;
impl<U> RxPin<U> for NoPin {}
impl<U> TxPin<U> for NoPin {}

valid_pins!(TxPin<pac::UART0>: Gpio14 => FunctionAlt0, Gpio32 => FunctionAlt3, Gpio36 => FunctionAlt2);
valid_pins!(RxPin<pac::UART0>: Gpio15 => FunctionAlt0, Gpio33 => FunctionAlt3, Gpio37 => FunctionAlt2);
valid_pins!(CtsPin<pac::UART0>: Gpio16 => FunctionAlt3, Gpio30 => FunctionAlt3, Gpio39 => FunctionAlt2);
valid_pins!(RtsPin<pac::UART0>: Gpio17 => FunctionAlt3, Gpio31 => FunctionAlt3, Gpio38 => FunctionAlt2);
valid_pins!(TxPin<pac::UART2>: Gpio0 => FunctionAlt4);
valid_pins!(RxPin<pac::UART2>: Gpio1 => FunctionAlt4);
valid_pins!(CtsPin<pac::UART2>: Gpio2 => FunctionAlt4);
valid_pins!(RtsPin<pac::UART2>: Gpio3 => FunctionAlt4);
valid_pins!(TxPin<pac::UART3>: Gpio4 => FunctionAlt4);
valid_pins!(RxPin<pac::UART3>: Gpio5 => FunctionAlt4);
valid_pins!(CtsPin<pac::UART3>: Gpio6 => FunctionAlt4);
valid_pins!(RtsPin<pac::UART3>: Gpio7 => FunctionAlt4);
valid_pins!(TxPin<pac::UART4>: Gpio8 => FunctionAlt4);
valid_pins!(RxPin<pac::UART4>: Gpio9 => FunctionAlt4);
valid_pins!(CtsPin<pac::UART4>: Gpio10 => FunctionAlt4);
valid_pins!(RtsPin<pac::UART4>: Gpio11 => FunctionAlt4);
valid_pins!(TxPin<pac::UART5>: Gpio12 => FunctionAlt4);
valid_pins!(RxPin<pac::UART5>: Gpio13 => FunctionAlt4);
valid_pins!(CtsPin<pac::UART5>: Gpio14 => FunctionAlt4);
valid_pins!(RtsPin<pac::UART5>: Gpio15 => FunctionAlt4);

/// A set of pins usable with `U`: `(tx, rx)` or `(tx, rx, cts, rts)`, the
/// latter with hardware flow control.
pub trait ValidPinout<U>: Sealed {
    /// Whether CTS/RTS flow control is wired.
    const FLOW_CONTROL: bool;
}

impl<U, TX: TxPin<U>, RX: RxPin<U>> ValidPinout<U> for (TX, RX) {
    const FLOW_CONTROL: bool = false;
}

impl<U, TX: TxPin<U>, RX: RxPin<U>, CTS: CtsPin<U>, RTS: RtsPin<U>> ValidPinout<U>
    for (TX, RX, CTS, RTS)
{
    const FLOW_CONTROL: bool = true;
}

/// Word length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataBits {
    /// 5 bits.
    Five,
    /// 6 bits.
    Six,
    /// 7 bits.
    Seven,
    /// 8 bits.
    Eight,
}

/// Stop bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StopBits {
    /// One stop bit.
    One,
    /// Two stop bits.
    Two,
}

/// Parity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Parity {
    /// Odd parity.
    Odd,
    /// Even parity.
    Even,
    /// Parity bit always 1.
    Mark,
    /// Parity bit always 0.
    Space,
}

/// UART configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UartConfig {
    /// Baud rate.
    pub baudrate: HertzU32,
    /// Word length.
    pub data_bits: DataBits,
    /// Stop bits.
    pub stop_bits: StopBits,
    /// Parity, `None` for no parity bit.
    pub parity: Option<Parity>,
}

impl UartConfig {
    /// `baudrate`, 8N1.
    pub const fn new(baudrate: HertzU32) -> Self {
        Self {
            baudrate,
            data_bits: DataBits::Eight,
            stop_bits: StopBits::One,
            parity: None,
        }
    }
}

impl Default for UartConfig {
    /// 115200 8N1.
    fn default() -> Self {
        Self::new(HertzU32::from_raw(115_200))
    }
}

/// Configuration errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The baud rate cannot be made from the reference clock (divisor out
    /// of 1..=65535).
    BadBaudrate,
}

/// Receive errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ReadError {
    /// A byte was lost because the FIFO was full.
    Overrun,
    /// A break condition was received.
    Break,
    /// Parity error.
    Parity,
    /// Missing stop bit.
    Framing,
}

impl embedded_hal_nb::serial::Error for ReadError {
    fn kind(&self) -> embedded_hal_nb::serial::ErrorKind {
        use embedded_hal_nb::serial::ErrorKind;
        match self {
            ReadError::Overrun => ErrorKind::Overrun,
            ReadError::Break => ErrorKind::Other,
            ReadError::Parity => ErrorKind::Parity,
            ReadError::Framing => ErrorKind::FrameFormat,
        }
    }
}

impl core::fmt::Display for ReadError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            ReadError::Overrun => "receive overrun",
            ReadError::Break => "break received",
            ReadError::Parity => "parity error",
            ReadError::Framing => "framing error",
        })
    }
}

impl core::error::Error for ReadError {}

impl embedded_io::Error for ReadError {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::InvalidData
    }
}

/// TX FIFO depth assumed for [`Uart::max_drain_time`] (the BCM2711's
/// PL011 has 32 entries; the ARM PL011 r1p5 has 16).
const TX_FIFO_DEPTH: u64 = 32;

/// See [`Uart::max_drain_time`]: (FIFO + 1) characters of at most 12 bits
/// (start, 8 data, parity, 2 stop), doubled, plus 1 ms.
const fn drain_time(baud: u32) -> core::time::Duration {
    let baud = if baud == 0 { 1 } else { baud as u64 };
    let bits = (TX_FIFO_DEPTH + 1) * 12 * 2;
    core::time::Duration::from_micros(bits * 1_000_000 / baud + 1_000)
}

/// Interrupt sources (IMSC/MIS bits).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Interrupts(pub u32);

impl Interrupts {
    /// RX FIFO reached its trigger level.
    pub const RX: Self = Self(1 << 4);
    /// TX FIFO fell to its trigger level.
    pub const TX: Self = Self(1 << 5);
    /// Data waits in the RX FIFO and no more arrived for 32 bit periods.
    pub const RX_TIMEOUT: Self = Self(1 << 6);
    /// Framing, parity, break or overrun error.
    pub const ERRORS: Self = Self(0xF << 7);

    /// Union.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Whether all of `other` are set.
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }
}

/// FIFO trigger level for interrupts and DMA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FifoLevel {
    /// 1/8 full.
    Eighth = 0,
    /// 1/4 full.
    Quarter = 1,
    /// 1/2 full.
    Half = 2,
    /// 3/4 full.
    ThreeQuarters = 3,
    /// 7/8 full.
    SevenEighths = 4,
}

/// Computes the integer and fractional (1/64) baud divisors.
pub const fn divisors(clock_hz: u32, baud: u32) -> Option<(u32, u32)> {
    if baud == 0 {
        return None;
    }
    // clock / (16 * baud) in 1/64ths, rounded.
    let div64 = (clock_hz as u64 * 4 + baud as u64 / 2) / baud as u64;
    let ibrd = (div64 >> 6) as u32;
    let fbrd = (div64 & 0x3F) as u32;
    if ibrd == 0 || ibrd > 0xFFFF {
        None
    } else {
        Some((ibrd, fbrd))
    }
}

/// A configured PL011 UART.
#[derive(Debug)]
pub struct Uart<D: UartDevice, P: ValidPinout<D>> {
    device: D,
    pins: P,
    regs: Mmio,
    clock: HertzU32,
    config: UartConfig,
}

impl<D: UartDevice, P: ValidPinout<D>> Uart<D, P> {
    /// Configures `device` with `config`, given its reference clock (48 MHz
    /// with the provided config.txt). The pins must already be in the right
    /// alternate function, which their types guarantee.
    pub fn new(device: D, pins: P, config: UartConfig, clock: HertzU32) -> Result<Self, Error> {
        let mut uart = Self {
            device,
            pins,
            regs: D::regs(),
            clock,
            config,
        };
        uart.configure(config)?;
        Ok(uart)
    }

    /// Reconfigures the line settings (waits for pending output first).
    pub fn configure(&mut self, config: UartConfig) -> Result<(), Error> {
        let (ibrd, fbrd) =
            divisors(self.clock.raw(), config.baudrate.raw()).ok_or(Error::BadBaudrate)?;
        let r = self.regs;
        self.flush_bounded();
        r.write(CR, 0);
        // Flush the FIFOs (FEN = 0), step 3 of the PL011 TRM's control
        // register programming sequence (DDI 0183G, 3.3.8 UARTCR note).
        r.write(LCRH, 0);
        r.write(ICR, 0x7FF);
        r.write(IMSC, 0);
        r.write(IBRD, ibrd);
        r.write(FBRD, fbrd);
        let wlen = match config.data_bits {
            DataBits::Five => 0,
            DataBits::Six => 1,
            DataBits::Seven => 2,
            DataBits::Eight => 3,
        } << 5;
        let stop = if config.stop_bits == StopBits::Two {
            LCRH_STP2
        } else {
            0
        };
        let parity = match config.parity {
            None => 0,
            Some(Parity::Odd) => LCRH_PEN,
            Some(Parity::Even) => LCRH_PEN | LCRH_EPS,
            Some(Parity::Mark) => LCRH_PEN | LCRH_SPS,
            Some(Parity::Space) => LCRH_PEN | LCRH_EPS | LCRH_SPS,
        };
        // LCRH must be written after the baud registers to latch them.
        r.write(LCRH, wlen | stop | parity | LCRH_FEN);
        let flow = if P::FLOW_CONTROL {
            CR_RTSEN | CR_CTSEN
        } else {
            0
        };
        r.write(CR, CR_UARTEN | CR_TXE | CR_RXE | flow);
        self.config = config;
        Ok(())
    }

    /// Current configuration.
    pub fn config(&self) -> UartConfig {
        self.config
    }

    /// Disables the UART and returns the device and pins.
    pub fn free(self) -> (D, P) {
        self.regs.write(CR, 0);
        (self.device, self.pins)
    }

    /// Whether the TX FIFO has room.
    pub fn uart_is_writable(&self) -> bool {
        self.regs.read(FR) & FR_TXFF == 0
    }

    /// Whether the RX FIFO holds data.
    pub fn uart_is_readable(&self) -> bool {
        self.regs.read(FR) & FR_RXFE == 0
    }

    /// Whether the transmitter is idle and the TX FIFO empty.
    pub fn uart_is_idle(&self) -> bool {
        self.regs.read(FR) & (FR_BUSY | FR_TXFE) == FR_TXFE
    }

    /// Queues as many bytes of `data` as fit in the TX FIFO; returns the
    /// rest.
    pub fn write_raw<'d>(&mut self, data: &'d [u8]) -> &'d [u8] {
        let mut rest = data;
        while let [b, tail @ ..] = rest {
            if !self.uart_is_writable() {
                break;
            }
            self.regs.write(DR, *b as u32);
            rest = tail;
        }
        rest
    }

    /// Writes all of `data`, waiting for room.
    pub fn write_full_blocking(&mut self, data: &[u8]) {
        let mut rest = data;
        while !rest.is_empty() {
            rest = self.write_raw(rest);
        }
    }

    /// Reads one byte if available.
    pub fn read_byte(&mut self) -> nb::Result<u8, ReadError> {
        if !self.uart_is_readable() {
            return Err(nb::Error::WouldBlock);
        }
        let dr = self.regs.read(DR);
        if dr & (DR_OE | DR_BE | DR_PE | DR_FE) != 0 {
            self.regs.write(RSRECR, 0);
            return Err(nb::Error::Other(if dr & DR_OE != 0 {
                ReadError::Overrun
            } else if dr & DR_BE != 0 {
                ReadError::Break
            } else if dr & DR_PE != 0 {
                ReadError::Parity
            } else {
                ReadError::Framing
            }));
        }
        Ok(dr as u8)
    }

    /// Reads available bytes into `buf` without waiting; returns the count.
    pub fn read_raw(&mut self, buf: &mut [u8]) -> Result<usize, ReadError> {
        let mut n = 0;
        while n < buf.len() {
            match self.read_byte() {
                Ok(b) => {
                    buf[n] = b;
                    n += 1;
                }
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => return Err(e),
            }
        }
        Ok(n)
    }

    /// Fills `buf`, waiting for each byte.
    pub fn read_full_blocking(&mut self, buf: &mut [u8]) -> Result<(), ReadError> {
        for slot in buf {
            *slot = nb::block!(self.read_byte())?;
        }
        Ok(())
    }

    /// Waits until everything queued has been sent.
    ///
    /// Bounded: gives up after the time a full TX FIFO takes at the
    /// configured rate, twice over plus 1 ms ([`Self::max_drain_time`]), so
    /// a stopped UART clock cannot hang the caller. Use
    /// [`Self::flush_timeout`] to know whether it drained.
    pub fn flush(&mut self) {
        self.flush_timeout(self.max_drain_time());
    }

    /// Waits at most `timeout` until everything queued has been sent.
    /// Returns whether the transmitter went idle.
    pub fn flush_timeout(&mut self, timeout: core::time::Duration) -> bool {
        let start = crate::time::Instant::now();
        while !self.uart_is_idle() {
            if start.elapsed() > timeout {
                return false;
            }
            core::hint::spin_loop();
        }
        true
    }

    /// Longest time a full TX FIFO plus the shift register should take to
    /// drain at the configured rate, doubled, plus 1 ms.
    pub fn max_drain_time(&self) -> core::time::Duration {
        drain_time(self.config.baudrate.raw())
    }

    /// Waits until the UART is idle, giving up after 4 million polls (UART
    /// clock off).
    fn flush_bounded(&mut self) {
        for _ in 0..4_000_000 {
            if self.regs.read(FR) & FR_BUSY == 0 {
                return;
            }
        }
    }

    /// Sends a break while `on`.
    pub fn set_break(&mut self, on: bool) {
        self.regs
            .modify(LCRH, LCRH_BRK, if on { LCRH_BRK } else { 0 });
    }

    /// Internal loopback (TX to RX) for testing.
    pub fn set_loopback(&mut self, on: bool) {
        self.regs.modify(CR, CR_LBE, if on { CR_LBE } else { 0 });
    }

    /// Enables the interrupt sources in `irqs` (and keeps the others).
    pub fn enable_interrupts(&mut self, irqs: Interrupts) {
        self.regs.set_bits(IMSC, irqs.0);
    }

    /// Disables the interrupt sources in `irqs`.
    pub fn disable_interrupts(&mut self, irqs: Interrupts) {
        self.regs.clear_bits(IMSC, irqs.0);
    }

    /// Enabled sources that are pending.
    pub fn pending_interrupts(&self) -> Interrupts {
        Interrupts(self.regs.read(MIS))
    }

    /// Clears pending sources (TX and RX also clear by writing / reading
    /// the FIFO).
    pub fn clear_interrupts(&mut self, irqs: Interrupts) {
        self.regs.write(ICR, irqs.0);
    }

    /// Sets the FIFO levels that trigger the RX and TX interrupts and DMA
    /// requests.
    ///
    /// UARTLCR_IFLS has 12 read/write bits on the BCM2711, not the PL011's
    /// 6: bits 11:9 and 8:6 (the datasheet's RXIFPSEL / TXIFPSEL, marked
    /// unsupported) hold a second copy of the level fields, reset value
    /// 0x492 = all four at 1/2. This writes them as 0, as the datasheet
    /// asks.
    pub fn set_fifo_levels(&mut self, rx: FifoLevel, tx: FifoLevel) {
        self.regs.write(IFLS, (rx as u32) << 3 | tx as u32);
    }

    /// Enables DMA requests for receive and/or transmit. Use with
    /// [`Self::data_register_bus_address`] and the device's DREQ lines.
    pub fn set_dma(&mut self, rx: bool, tx: bool) {
        self.regs.write(DMACR, (rx as u32) | (tx as u32) << 1);
    }

    /// Bus address of the data register, for DMA.
    pub fn data_register_bus_address(&self) -> u32 {
        pac::bus_address(D::BASE + DR).unwrap()
    }
}

impl<D: UartDevice, P: ValidPinout<D>> core::fmt::Write for Uart<D, P> {
    /// Writes `s`, translating `\n` to `\r\n`.
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for b in s.bytes() {
            if b == b'\n' {
                self.write_full_blocking(b"\r");
            }
            self.write_full_blocking(&[b]);
        }
        Ok(())
    }
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_hal_nb::serial::ErrorType for Uart<D, P> {
    type Error = ReadError;
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_hal_nb::serial::Read<u8> for Uart<D, P> {
    fn read(&mut self) -> nb::Result<u8, ReadError> {
        self.read_byte()
    }
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_hal_nb::serial::Write<u8> for Uart<D, P> {
    fn write(&mut self, word: u8) -> nb::Result<(), ReadError> {
        if self.write_raw(&[word]).is_empty() {
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }

    fn flush(&mut self) -> nb::Result<(), ReadError> {
        if self.uart_is_idle() {
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_io::ErrorType for Uart<D, P> {
    type Error = ReadError;
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_io::Read for Uart<D, P> {
    /// Waits for at least one byte, then returns what is available.
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, ReadError> {
        if buf.is_empty() {
            return Ok(0);
        }
        buf[0] = nb::block!(self.read_byte())?;
        Ok(1 + self.read_raw(&mut buf[1..])?)
    }
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_io::ReadReady for Uart<D, P> {
    fn read_ready(&mut self) -> Result<bool, ReadError> {
        Ok(self.uart_is_readable())
    }
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_io::Write for Uart<D, P> {
    /// Waits for room for at least one byte, then queues what fits.
    fn write(&mut self, buf: &[u8]) -> Result<usize, ReadError> {
        if buf.is_empty() {
            return Ok(0);
        }
        while !self.uart_is_writable() {
            core::hint::spin_loop();
        }
        Ok(buf.len() - self.write_raw(buf).len())
    }

    fn flush(&mut self) -> Result<(), ReadError> {
        Uart::flush(self);
        Ok(())
    }
}

impl<D: UartDevice, P: ValidPinout<D>> embedded_io::WriteReady for Uart<D, P> {
    fn write_ready(&mut self) -> Result<bool, ReadError> {
        Ok(self.uart_is_writable())
    }
}

#[cfg(feature = "async")]
mod asynch_impl {
    use super::*;
    use crate::asynch::wait_irq_or_poll;
    use async_irq::{IRQ_ON, RX_WAKERS, TX_WAKERS};
    use core::sync::atomic::Ordering;

    fn irq_on() -> bool {
        IRQ_ON.load(Ordering::Acquire)
    }

    fn arm(regs: Mmio, bits: u32) {
        critical_section::with(|_| regs.set_bits(IMSC, bits));
    }

    impl<D: UartDevice, P: ValidPinout<D>> embedded_io_async::Read for Uart<D, P> {
        /// Waits for at least one byte, then returns what is available.
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, ReadError> {
            if buf.is_empty() {
                return Ok(0);
            }
            let regs = self.regs;
            wait_irq_or_poll(
                &RX_WAKERS[D::INDEX],
                irq_on,
                || arm(regs, (Interrupts::RX.0) | Interrupts::RX_TIMEOUT.0),
                || self.uart_is_readable().then_some(()),
            )
            .await;
            self.read_raw(buf)
        }
    }

    impl<D: UartDevice, P: ValidPinout<D>> embedded_io_async::Write for Uart<D, P> {
        /// Waits for room for at least one byte, then queues what fits.
        async fn write(&mut self, buf: &[u8]) -> Result<usize, ReadError> {
            if buf.is_empty() {
                return Ok(0);
            }
            let regs = self.regs;
            wait_irq_or_poll(
                &TX_WAKERS[D::INDEX],
                irq_on,
                || arm(regs, Interrupts::TX.0),
                || self.uart_is_writable().then_some(()),
            )
            .await;
            Ok(buf.len() - self.write_raw(buf).len())
        }

        /// Waits (polled) until the transmitter is idle: the PL011 has no
        /// "transmission complete" interrupt.
        async fn flush(&mut self) -> Result<(), ReadError> {
            crate::asynch::poll_until(|| self.uart_is_idle().then_some(())).await;
            Ok(())
        }
    }
}

/// Interrupt-driven async UART (`async` feature).
///
/// Without [`enable`](async_irq::enable), the `embedded-io-async` futures
/// of [`Uart`] poll the FIFO flags. After it, they enable the RX /
/// RX-timeout or TX interrupt of their UART while they wait, and
/// [`on_interrupt`](async_irq::on_interrupt) (installed for
/// [`Interrupt::Uart`], shared by all PL011s) wakes them and masks the
/// source again. Call `interrupt::init()` first and unmask IRQs on the cores
/// that run the tasks.
///
/// While enabled, the handler owns the RX, RX-timeout and TX bits of every
/// PL011's interrupt mask; do not use [`Uart::enable_interrupts`] for them.
///
/// [`Interrupt::Uart`]: crate::interrupt::Interrupt::Uart
#[cfg(feature = "async")]
pub mod async_irq {
    use super::*;
    use crate::asynch::WakerSlot;
    use crate::interrupt::{self, Interrupt};
    use core::sync::atomic::{AtomicBool, Ordering};

    pub(super) static IRQ_ON: AtomicBool = AtomicBool::new(false);
    pub(super) static RX_WAKERS: [WakerSlot; 5] = [const { WakerSlot::new() }; 5];
    pub(super) static TX_WAKERS: [WakerSlot; 5] = [const { WakerSlot::new() }; 5];

    const BASES: [usize; 5] = [
        pac::UART0::BASE,
        pac::UART2::BASE,
        pac::UART3::BASE,
        pac::UART4::BASE,
        pac::UART5::BASE,
    ];

    /// Installs [`on_interrupt`] and switches the async UART futures to
    /// interrupt-driven waking.
    pub fn enable() {
        interrupt::register(Interrupt::Uart, on_interrupt);
        interrupt::enable(Interrupt::Uart);
        IRQ_ON.store(true, Ordering::Release);
    }

    /// Back to polled waits; disables the UART interrupt.
    pub fn disable() {
        IRQ_ON.store(false, Ordering::Release);
        interrupt::disable(Interrupt::Uart);
        interrupt::unregister(Interrupt::Uart);
        for w in RX_WAKERS.iter().chain(TX_WAKERS.iter()) {
            w.wake();
        }
    }

    /// Shared PL011 interrupt handler: masks the sources that fired and
    /// wakes the futures waiting for them. Reads only the UARTs whose
    /// summary bit is set in PACTL_CS.
    pub fn on_interrupt() {
        let rx = Interrupts::RX.0 | Interrupts::RX_TIMEOUT.0 | Interrupts::ERRORS.0;
        let tx = Interrupts::TX.0;
        let summary = interrupt::pactl_status().0;
        let bits = [
            pac::UART0::IRQ_BIT,
            pac::UART2::IRQ_BIT,
            pac::UART3::IRQ_BIT,
            pac::UART4::IRQ_BIT,
            pac::UART5::IRQ_BIT,
        ];
        for (i, base) in BASES.iter().enumerate() {
            if summary & (1 << bits[i]) == 0 {
                continue;
            }
            let regs = Mmio::new(*base);
            let mis = regs.read(MIS);
            if mis == 0 {
                continue;
            }
            critical_section::with(|_| regs.clear_bits(IMSC, mis & (rx | tx)));
            regs.write(ICR, mis & !(rx | tx));
            if mis & rx != 0 {
                RX_WAKERS[i].wake();
            }
            if mis & tx != 0 {
                TX_WAKERS[i].wake();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drain_bound() {
        // 115200: 33 * 24 bits = 792 bits = 6875 us, plus 1 ms.
        assert_eq!(drain_time(115_200).as_micros(), 7_875);
        assert_eq!(drain_time(0).as_micros(), 792_001_000);
    }

    #[test]
    fn baud_divisors() {
        // 48 MHz / (16 * 115200) = 26.0417 -> 26 + 3/64
        assert_eq!(divisors(48_000_000, 115_200), Some((26, 3)));
        assert_eq!(divisors(48_000_000, 3_000_000), Some((1, 0)));
        assert_eq!(divisors(48_000_000, 10), None);
        assert_eq!(divisors(48_000_000, 0), None);
    }
}

//! The mini UART (UART1).

use super::*;
use crate::typelevel::{NoPin, Sealed};
use core::convert::Infallible;
use fugit::HertzU32;

const MU_IO: usize = 0x40;
const MU_IER: usize = 0x44;
const MU_IIR: usize = 0x48;
const MU_LCR: usize = 0x4C;
const MU_MCR: usize = 0x50;
const MU_LSR: usize = 0x54;
const MU_CNTL: usize = 0x60;
const MU_BAUD: usize = 0x68;

const LSR_DATA_READY: u32 = 1 << 0;
const LSR_RX_OVERRUN: u32 = 1 << 1;
const LSR_TX_EMPTY: u32 = 1 << 5;
const LSR_TX_IDLE: u32 = 1 << 6;

const CNTL_RX_ENABLE: u32 = 1 << 0;
const CNTL_TX_ENABLE: u32 = 1 << 1;
const CNTL_RTS_AUTO: u32 = 1 << 2;
const CNTL_CTS_AUTO: u32 = 1 << 3;

/// A pin that can be TXD1.
pub trait MiniUartTxPin: Sealed {}
/// A pin that can be RXD1.
pub trait MiniUartRxPin: Sealed {}
/// A pin that can be CTS1.
pub trait MiniUartCtsPin: Sealed {}
/// A pin that can be RTS1.
pub trait MiniUartRtsPin: Sealed {}

/// `valid_pins!` wants a generic trait; the mini UART has one instance.
macro_rules! mu_pins {
    ($Trait:ident: $($Id:ident),+) => {$(
        impl<P: crate::gpio::PullType> $Trait
            for crate::gpio::Pin<crate::gpio::$Id, crate::gpio::FunctionAlt5, P> {}
    )+};
}

mu_pins!(MiniUartTxPin: Gpio14, Gpio32, Gpio40);
mu_pins!(MiniUartRxPin: Gpio15, Gpio33, Gpio41);
mu_pins!(MiniUartCtsPin: Gpio16, Gpio30, Gpio43);
mu_pins!(MiniUartRtsPin: Gpio17, Gpio31, Gpio42);
impl MiniUartTxPin for NoPin {}
impl MiniUartRxPin for NoPin {}

/// Pins of the mini UART: `(tx, rx)` or `(tx, rx, cts, rts)`, the latter
/// with automatic flow control.
pub trait MiniUartPinout: Sealed {
    /// Whether CTS/RTS flow control is wired.
    const FLOW_CONTROL: bool;
}

impl<TX: MiniUartTxPin, RX: MiniUartRxPin> MiniUartPinout for (TX, RX) {
    const FLOW_CONTROL: bool = false;
}

impl<TX: MiniUartTxPin, RX: MiniUartRxPin, CTS: MiniUartCtsPin, RTS: MiniUartRtsPin> MiniUartPinout
    for (TX, RX, CTS, RTS)
{
    const FLOW_CONTROL: bool = true;
}

/// Word length of the mini UART (it has no parity and one stop bit).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataBits {
    /// 7 bits.
    Seven,
    /// 8 bits.
    Eight,
}

/// Mini UART configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MiniUartConfig {
    /// Baud rate.
    pub baudrate: HertzU32,
    /// Word length.
    pub data_bits: DataBits,
}

impl Default for MiniUartConfig {
    /// 115200 8N1.
    fn default() -> Self {
        Self {
            baudrate: HertzU32::from_raw(115_200),
            data_bits: DataBits::Eight,
        }
    }
}

/// Errors of the mini UART.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MiniUartError {
    /// The baud rate cannot be made from the core clock.
    BadBaudrate,
    /// Received bytes were lost because the 8-byte FIFO was full.
    Overrun,
}

impl embedded_hal_nb::serial::Error for MiniUartError {
    fn kind(&self) -> embedded_hal_nb::serial::ErrorKind {
        match self {
            MiniUartError::Overrun => embedded_hal_nb::serial::ErrorKind::Overrun,
            MiniUartError::BadBaudrate => embedded_hal_nb::serial::ErrorKind::Other,
        }
    }
}

impl core::fmt::Display for MiniUartError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            MiniUartError::BadBaudrate => "baud rate out of range",
            MiniUartError::Overrun => "receive overrun",
        })
    }
}

impl core::error::Error for MiniUartError {}

impl embedded_io::Error for MiniUartError {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

/// See [`MiniUart::max_drain_time`]: 9 characters (8-byte FIFO plus the
/// shift register) of 10 bits (start, 8 data, stop), doubled, plus 1 ms.
const fn mini_uart_drain_time(baud: u32) -> core::time::Duration {
    let baud = if baud == 0 { 1 } else { baud as u64 };
    core::time::Duration::from_micros(9 * 10 * 2 * 1_000_000 / baud + 1_000)
}

/// Baud register value for `baud` from `core_clock`:
/// baud = core_clock / (8 * (reg + 1)), rounded to the nearest divider.
pub const fn baud_register(core_clock: u32, baud: u32) -> Option<u32> {
    if baud == 0 {
        return None;
    }
    let div = (core_clock as u64 + 4 * baud as u64) / (8 * baud as u64);
    if div == 0 || div > 0x1_0000 {
        None
    } else {
        Some(div as u32 - 1)
    }
}

/// Mini UART interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MiniUartInterrupts {
    /// The receive FIFO holds data.
    pub rx: bool,
    /// The transmit FIFO is empty.
    pub tx: bool,
}

/// The mini UART (UART1): 16550-like, 8-byte FIFOs, 7 or 8 data bits, no
/// parity.
#[derive(Debug)]
pub struct MiniUart<P: MiniUartPinout> {
    token: MiniUartPeripheral,
    pins: P,
    core_clock: HertzU32,
    config: MiniUartConfig,
}

impl<P: MiniUartPinout> MiniUart<P> {
    /// Enables and configures the mini UART. The pins must be in ALT5,
    /// which their types guarantee.
    pub fn new(
        token: MiniUartPeripheral,
        pins: P,
        config: MiniUartConfig,
        core_clock: HertzU32,
    ) -> Result<Self, MiniUartError> {
        let mut uart = Self {
            token,
            pins,
            core_clock,
            config,
        };
        set_enabled(1 << 0, true);
        uart.configure(config)?;
        Ok(uart)
    }

    /// Tells the driver the core clock changed (e.g. after
    /// `clocks::firmware::set_core_clock`) and reprograms the baud rate.
    /// Only call while idle.
    pub fn set_core_clock(&mut self, core_clock: HertzU32) -> Result<(), MiniUartError> {
        self.core_clock = core_clock;
        self.configure(self.config)
    }

    /// Reconfigures baud rate and word length.
    pub fn configure(&mut self, config: MiniUartConfig) -> Result<(), MiniUartError> {
        let baud = baud_register(self.core_clock.raw(), config.baudrate.raw())
            .ok_or(MiniUartError::BadBaudrate)?;
        let r = regs();
        r.write(MU_CNTL, 0);
        r.write(MU_IER, 0);
        // Bit 1 must be set along with bit 0 for 8 bits (datasheet erratum;
        // Linux writes the 16550 value 3).
        r.write(
            MU_LCR,
            if config.data_bits == DataBits::Eight {
                0b11
            } else {
                0
            },
        );
        r.write(MU_MCR, 0);
        // Clear both FIFOs.
        r.write(MU_IIR, 0xC6);
        r.write(MU_BAUD, baud);
        let flow = if P::FLOW_CONTROL {
            CNTL_RTS_AUTO | CNTL_CTS_AUTO
        } else {
            0
        };
        r.write(MU_CNTL, CNTL_RX_ENABLE | CNTL_TX_ENABLE | flow);
        self.config = config;
        Ok(())
    }

    /// The configuration in use.
    pub fn config(&self) -> MiniUartConfig {
        self.config
    }

    /// The baud rate actually generated.
    pub fn actual_baudrate(&self) -> HertzU32 {
        let reg = regs().read(MU_BAUD) & 0xFFFF;
        HertzU32::from_raw(self.core_clock.raw() / (8 * (reg + 1)))
    }

    /// Disables the mini UART and returns the token and pins.
    pub fn free(self) -> (MiniUartPeripheral, P) {
        regs().write(MU_CNTL, 0);
        set_enabled(1 << 0, false);
        (self.token, self.pins)
    }

    /// Whether the TX FIFO can take a byte.
    pub fn is_writable(&self) -> bool {
        regs().read(MU_LSR) & LSR_TX_EMPTY != 0
    }

    /// Whether the RX FIFO holds a byte.
    pub fn is_readable(&self) -> bool {
        regs().read(MU_LSR) & LSR_DATA_READY != 0
    }

    /// Whether everything has been sent.
    pub fn is_idle(&self) -> bool {
        regs().read(MU_LSR) & LSR_TX_IDLE != 0
    }

    /// Reads one byte if available. An overrun is reported once (reading
    /// LSR clears it); the data received before it can still be read.
    pub fn read_byte(&mut self) -> nb::Result<u8, MiniUartError> {
        let lsr = regs().read(MU_LSR);
        if lsr & LSR_RX_OVERRUN != 0 {
            return Err(nb::Error::Other(MiniUartError::Overrun));
        }
        if lsr & LSR_DATA_READY == 0 {
            return Err(nb::Error::WouldBlock);
        }
        Ok(regs().read(MU_IO) as u8)
    }

    /// Queues one byte if there is room.
    pub fn write_byte(&mut self, byte: u8) -> nb::Result<(), Infallible> {
        if !self.is_writable() {
            return Err(nb::Error::WouldBlock);
        }
        regs().write(MU_IO, byte as u32);
        Ok(())
    }

    /// Writes all of `data`, waiting for room.
    pub fn write_full_blocking(&mut self, data: &[u8]) {
        for &b in data {
            let _ = nb::block!(self.write_byte(b));
        }
    }

    /// Waits until everything has been sent.
    ///
    /// Bounded: gives up after the time a full TX FIFO takes at the
    /// configured rate, twice over plus 1 ms ([`Self::max_drain_time`]), so
    /// a stopped core clock or a disabled transmitter cannot hang the
    /// caller. Use [`Self::flush_timeout`] to know whether it drained.
    pub fn flush(&mut self) {
        self.flush_timeout(self.max_drain_time());
    }

    /// Waits at most `timeout` until everything queued has been sent.
    /// Returns whether the transmitter went idle.
    pub fn flush_timeout(&mut self, timeout: core::time::Duration) -> bool {
        let start = crate::time::Instant::now();
        while !self.is_idle() {
            if start.elapsed() > timeout {
                return false;
            }
            core::hint::spin_loop();
        }
        true
    }

    /// Longest time the 8-byte TX FIFO plus the shift register should take
    /// to drain at the configured rate, doubled, plus 1 ms.
    pub fn max_drain_time(&self) -> core::time::Duration {
        mini_uart_drain_time(self.config.baudrate.raw())
    }

    /// Enables or disables the interrupt sources.
    ///
    /// The datasheet lists the IER bits the other way round; this follows
    /// the 16550 layout Linux' 8250 driver uses (bit 0 receive, bit 1
    /// transmit) and sets bits 2-3, which are needed for interrupts to be
    /// raised (BCM2835 erratum).
    pub fn set_interrupts(&mut self, irqs: MiniUartInterrupts) {
        let mut ier = 0;
        if irqs.rx {
            ier |= 1 << 0;
        }
        if irqs.tx {
            ier |= 1 << 1;
        }
        if ier != 0 {
            ier |= 0b1100;
        }
        regs().write(MU_IER, ier);
    }

    /// Pending interrupt sources (IIR).
    pub fn pending_interrupts(&self) -> MiniUartInterrupts {
        let iir = regs().read(MU_IIR);
        let pending = iir & 1 == 0;
        MiniUartInterrupts {
            tx: pending && (iir >> 1) & 0b11 == 0b01,
            rx: pending && (iir >> 1) & 0b11 == 0b10,
        }
    }
}

impl<P: MiniUartPinout> core::fmt::Write for MiniUart<P> {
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

impl<P: MiniUartPinout> embedded_hal_nb::serial::ErrorType for MiniUart<P> {
    type Error = MiniUartError;
}

impl<P: MiniUartPinout> embedded_hal_nb::serial::Read<u8> for MiniUart<P> {
    fn read(&mut self) -> nb::Result<u8, MiniUartError> {
        self.read_byte()
    }
}

impl<P: MiniUartPinout> embedded_hal_nb::serial::Write<u8> for MiniUart<P> {
    fn write(&mut self, word: u8) -> nb::Result<(), MiniUartError> {
        self.write_byte(word)
            .map_err(|e| e.map(|never| match never {}))
    }

    fn flush(&mut self) -> nb::Result<(), MiniUartError> {
        if self.is_idle() {
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
}

impl<P: MiniUartPinout> embedded_io::ErrorType for MiniUart<P> {
    type Error = MiniUartError;
}

impl<P: MiniUartPinout> embedded_io::Read for MiniUart<P> {
    /// Waits for at least one byte, then returns what is available.
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, MiniUartError> {
        if buf.is_empty() {
            return Ok(0);
        }
        buf[0] = nb::block!(self.read_byte())?;
        let mut n = 1;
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
}

/// Polled: the futures wake themselves until the FIFO is ready.
#[cfg(feature = "async")]
impl<P: MiniUartPinout> embedded_io_async::Read for MiniUart<P> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, MiniUartError> {
        if buf.is_empty() {
            return Ok(0);
        }
        crate::asynch::poll_until(|| self.is_readable().then_some(())).await;
        embedded_io::Read::read(self, buf)
    }
}

/// Polled, as the `Read` implementation.
#[cfg(feature = "async")]
impl<P: MiniUartPinout> embedded_io_async::Write for MiniUart<P> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, MiniUartError> {
        if buf.is_empty() {
            return Ok(0);
        }
        crate::asynch::poll_until(|| self.is_writable().then_some(())).await;
        embedded_io::Write::write(self, buf)
    }

    async fn flush(&mut self) -> Result<(), MiniUartError> {
        crate::asynch::poll_until(|| self.is_idle().then_some(())).await;
        Ok(())
    }
}

impl<P: MiniUartPinout> embedded_io::ReadReady for MiniUart<P> {
    fn read_ready(&mut self) -> Result<bool, MiniUartError> {
        Ok(self.is_readable())
    }
}

impl<P: MiniUartPinout> embedded_io::Write for MiniUart<P> {
    /// Waits for room for one byte, then queues what fits.
    fn write(&mut self, buf: &[u8]) -> Result<usize, MiniUartError> {
        if buf.is_empty() {
            return Ok(0);
        }
        while !self.is_writable() {
            core::hint::spin_loop();
        }
        let mut n = 0;
        while n < buf.len() && self.write_byte(buf[n]).is_ok() {
            n += 1;
        }
        Ok(n)
    }

    fn flush(&mut self) -> Result<(), MiniUartError> {
        MiniUart::flush(self);
        Ok(())
    }
}

impl<P: MiniUartPinout> embedded_io::WriteReady for MiniUart<P> {
    fn write_ready(&mut self) -> Result<bool, MiniUartError> {
        Ok(self.is_writable())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mini_uart_drain_bound() {
        // 115200: 180 bits = 1562 us, plus 1 ms.
        assert_eq!(mini_uart_drain_time(115_200).as_micros(), 2_562);
    }

    #[test]
    fn mini_uart_baud() {
        // 500 MHz / (8 * 115200) = 542.5 -> 543 -> reg 542 (115101 baud).
        assert_eq!(baud_register(500_000_000, 115_200), Some(542));
        assert_eq!(baud_register(250_000_000, 115_200), Some(270));
        assert_eq!(baud_register(500_000_000, 0), None);
        assert_eq!(baud_register(500_000_000, 100), None);
    }
}

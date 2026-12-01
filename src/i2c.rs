//! BSC (Broadcom Serial Controller) I2C masters 0, 1, 3, 4, 5 and 6,
//! polled, implementing the `embedded-hal` 1.0 [`I2c`](embedded_hal::i2c::I2c)
//! trait for 7-bit addresses.
//!
//! ```no_run
//! # use bcm2711_hal::{gpio::Pins, i2c::I2c, pac::Peripherals};
//! # use bcm2711_hal::fugit::RateExtU32;
//! # use embedded_hal::i2c::I2c as _;
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let sda = pins.gpio2.into_pull_up_input().into_alt0();
//! let scl = pins.gpio3.into_pull_up_input().into_alt0();
//! let mut i2c = I2c::new(p.I2C1, (sda, scl), 400.kHz(), 500.MHz());
//! let mut id = [0u8; 2];
//! i2c.write_read(0x40u8, &[0xFE], &mut id).unwrap();
//! ```
//!
//! The BSC has no repeated-start control, and on the BCM2711 it cannot
//! chain a read onto an active write either: programming DLEN/C for the
//! read while the write runs (the usual trick, also in Linux'
//! i2c-bcm2835) leaves the write stalled waiting for data. So every segment
//! of a transaction is a transfer of its own, separated by STOP/START. Most
//! register-based devices accept that; devices that insist on a repeated
//! start (some SMBus block reads) do not work.
//!
//! Circle (`lib/i2cmaster.cpp`, `WriteReadRepeatedStart`, hardware-tested
//! on the Pi 4) does get a repeated start out of the controller: it puts
//! the whole write (at most the 16-byte FIFO) into the FIFO before setting
//! ST, waits for TA, then programs DLEN and `ST | READ`. The stall
//! described above happens with the write still waiting for FIFO data,
//! which a fully pre-filled write avoids. This driver keeps the STOP/START
//! scheme; a repeated-start write-read for writes of up to 16 bytes could
//! follow Circle's sequence.
//!
//! Clock stretching: the BSC master only handles stretching right after an
//! ACK in reads, and only if it lasts at least half a clock period
//! (BCM2835 datasheet errata, p35, elinux). Slaves that stretch elsewhere
//! (some sensors, other microcontrollers) can see corrupted transfers;
//! lowering the bus rate helps.
//!
//! The SCL divider derives from the core clock, so `core_freq` must be
//! fixed in config.txt (the provided one does).
//!
//! # 10-bit addresses
//!
//! [`I2c`] also implements `I2c<TenBitAddress>`, following section 3.3 of
//! the BCM2711 datasheet. Writes are one transfer (`11110XX` as the
//! address, the low address byte as the first data byte). Reads need the
//! controller's repeated start: the low address byte is written, and while
//! that write is active the read is programmed, so the controller issues
//! `Sr 11110XX R`. This is the chained-transfer pattern the 7-bit path
//! avoids (see above); with only one byte queued (so the write is fully
//! pre-filled, as in Circle's repeated-start sequence) it is the sequence
//! the datasheet prescribes. A write-then-read transaction (register read)
//! becomes: write segment, STOP, then the 10-bit read sequence, which
//! re-addresses the device.
//!
//! All BSC masters share VC IRQ 53 (`interrupt::Interrupt::I2c`); the
//! blocking driver polls. With the `async` feature it also implements
//! `embedded_hal_async::i2c::I2c` (7- and 10-bit), which yields to the
//! executor while the controller works instead of spinning: polled by
//! default, interrupt-driven after `async_irq::enable`.

use crate::arch_timer;
use crate::pac::{self, Mmio, Peripheral};
use crate::typelevel::Sealed;
use crate::valid_pins;
use embedded_hal::i2c::{
    ErrorKind, ErrorType, NoAcknowledgeSource, Operation, SevenBitAddress, TenBitAddress,
};
use fugit::HertzU32;

/// A BSC master instance.
pub trait I2cDevice: Peripheral + Sealed {
    /// Bit in the PACTL_CS interrupt summary (VC IRQ 53).
    const IRQ_BIT: u32;
}

macro_rules! devices {
    ($($D:ident: $bit:expr;)*) => {$(
        impl Sealed for pac::$D {}
        impl I2cDevice for pac::$D {
            const IRQ_BIT: u32 = $bit;
        }
    )*};
}

devices! {
    I2C0: 8;
    I2C1: 9;
    I2C3: 11;
    I2C4: 12;
    I2C5: 13;
    I2C6: 14;
}

/// A pin that can be the SDA line of `D`.
pub trait SdaPin<D>: Sealed {}
/// A pin that can be the SCL line of `D`.
pub trait SclPin<D>: Sealed {}

valid_pins!(SdaPin<pac::I2C0>: Gpio0 => FunctionAlt0, Gpio28 => FunctionAlt0, Gpio44 => FunctionAlt1);
valid_pins!(SclPin<pac::I2C0>: Gpio1 => FunctionAlt0, Gpio29 => FunctionAlt0, Gpio45 => FunctionAlt1);
valid_pins!(SdaPin<pac::I2C1>: Gpio2 => FunctionAlt0, Gpio44 => FunctionAlt2);
valid_pins!(SclPin<pac::I2C1>: Gpio3 => FunctionAlt0, Gpio45 => FunctionAlt2);
valid_pins!(SdaPin<pac::I2C3>: Gpio2 => FunctionAlt5, Gpio4 => FunctionAlt5);
valid_pins!(SclPin<pac::I2C3>: Gpio3 => FunctionAlt5, Gpio5 => FunctionAlt5);
valid_pins!(SdaPin<pac::I2C4>: Gpio6 => FunctionAlt5, Gpio8 => FunctionAlt5);
valid_pins!(SclPin<pac::I2C4>: Gpio7 => FunctionAlt5, Gpio9 => FunctionAlt5);
valid_pins!(SdaPin<pac::I2C5>: Gpio10 => FunctionAlt5, Gpio12 => FunctionAlt5);
valid_pins!(SclPin<pac::I2C5>: Gpio11 => FunctionAlt5, Gpio13 => FunctionAlt5);
valid_pins!(SdaPin<pac::I2C6>: Gpio0 => FunctionAlt5, Gpio22 => FunctionAlt5);
valid_pins!(SclPin<pac::I2C6>: Gpio1 => FunctionAlt5, Gpio23 => FunctionAlt5);

const C: usize = 0x00;
const S: usize = 0x04;
const DLEN: usize = 0x08;
const A: usize = 0x0C;
const FIFO: usize = 0x10;
const DIV: usize = 0x14;
const DEL: usize = 0x18;
const CLKT: usize = 0x1C;

const C_I2CEN: u32 = 1 << 15;
#[cfg(feature = "async")]
const C_INTR: u32 = 1 << 10;
#[cfg(feature = "async")]
const C_INTT: u32 = 1 << 9;
#[cfg(feature = "async")]
const C_INTD: u32 = 1 << 8;
const C_ST: u32 = 1 << 7;
const C_CLEAR: u32 = 1 << 4;
const C_READ: u32 = 1 << 0;

const S_CLKT: u32 = 1 << 9;
const S_ERR: u32 = 1 << 8;
const S_RXD: u32 = 1 << 5;
const S_TXD: u32 = 1 << 4;
const S_DONE: u32 = 1 << 1;
const S_TA: u32 = 1 << 0;

const FIFO_SIZE: usize = 16;

/// Upper bound for one transfer, far above typical register transfers (a
/// few bytes at 400 kHz) but short enough to recover from a stuck bus.
const TRANSFER_TIMEOUT: arch_timer::Duration = arch_timer::Duration::millis(50);

/// I2C bus errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The slave did not acknowledge the address or a data byte.
    Nack,
    /// The slave stretched the clock longer than the CLKT timeout.
    ClockStretchTimeout,
    /// The transfer did not complete in time; carries the BSC status (S)
    /// and remaining length (DLEN) registers at that moment.
    Timeout {
        /// BSC S register.
        status: u32,
        /// Bytes left in DLEN.
        dlen: u32,
    },
    /// A single segment exceeds the 16-bit DLEN register.
    TooLong,
    /// A 10-bit address above 0x3FF.
    InvalidAddress,
}

impl embedded_hal::i2c::Error for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::Nack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown),
            Error::ClockStretchTimeout | Error::Timeout { .. } => ErrorKind::Bus,
            Error::TooLong => ErrorKind::Overrun,
            Error::InvalidAddress => ErrorKind::Other,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Nack => write!(f, "no acknowledge"),
            Error::ClockStretchTimeout => write!(f, "clock stretch timeout"),
            Error::Timeout { status, dlen } => {
                write!(
                    f,
                    "transfer timeout (BSC S={:#05x}, DLEN={dlen})",
                    status & 0x3FF
                )
            }
            Error::TooLong => write!(f, "transfer too long"),
            Error::InvalidAddress => write!(f, "invalid 10-bit address"),
        }
    }
}

/// A BSC I2C master.
#[derive(Debug)]
pub struct I2c<D: I2cDevice, P> {
    device: D,
    pins: P,
    regs: Mmio,
    core_clock_hz: u32,
    /// Rate set up in [`I2c::new`]; [`I2c::restore_default_rate`] returns
    /// to it.
    default_hz: u32,
    /// Rate currently programmed.
    rate_hz: u32,
    /// Clock-stretch timeout in ms, 0 = disabled.
    clkt_ms: u32,
}

impl<D: I2cDevice, SDA: SdaPin<D>, SCL: SclPin<D>> I2c<D, (SDA, SCL)> {
    /// Configures `device` for `frequency` (standard 100 kHz, fast 400 kHz,
    /// fast-mode plus 1 MHz), given the core clock that feeds it
    /// ([`clocks::measured_core_clock`](crate::clocks::measured_core_clock),
    /// 500 MHz with the provided config.txt unless the firmware throttles).
    /// Uses the same SCL divider and data delays as Linux' `i2c-bcm2835`.
    pub fn new(device: D, pins: (SDA, SCL), frequency: HertzU32, core_clock: HertzU32) -> Self {
        let regs = D::regs();
        regs.write(C, 0);
        let mut bsc = Self {
            device,
            pins,
            regs,
            core_clock_hz: core_clock.raw(),
            default_hz: frequency.raw(),
            rate_hz: 0,
            clkt_ms: DEFAULT_CLKT_MS,
        };
        bsc.set_rate(frequency.raw());
        regs.write(S, S_CLKT | S_ERR | S_DONE);
        regs.write(C, C_I2CEN | C_CLEAR);
        bsc
    }
}

impl<D: I2cDevice, P> I2c<D, P> {
    /// Disables the controller and returns the device and pins.
    pub fn free(self) -> (D, P) {
        self.regs.write(C, 0);
        (self.device, self.pins)
    }

    /// SCL rate currently programmed, in Hz.
    pub fn rate(&self) -> u32 {
        self.rate_hz
    }

    /// Stops a hung transfer: captures S and DLEN, then disables the
    /// controller with the FIFO cleared (as Linux does on timeout) and
    /// enables it again.
    fn abort(&mut self) -> Error {
        let status = self.regs.read(S);
        let dlen = self.regs.read(DLEN);
        self.regs.write(C, C_CLEAR);
        self.regs.write(S, S_CLKT | S_ERR | S_DONE);
        let wait = arch_timer::now();
        while self.regs.read(S) & S_TA != 0
            && arch_timer::now() - wait < arch_timer::Duration::millis(5)
        {}
        self.regs.write(C, C_I2CEN);
        Error::Timeout { status, dlen }
    }

    /// Tells the driver the core clock changed (e.g. after
    /// `clocks::firmware::set_core_clock`) and reprograms the divider and
    /// data delays for the current SCL rate. Only call between transfers.
    pub fn set_core_clock(&mut self, core_clock: HertzU32) {
        self.core_clock_hz = core_clock.raw();
        let rate = core::mem::replace(&mut self.rate_hz, 0);
        self.set_rate(rate);
    }

    /// Restores the rate set up in [`I2c::new`].
    pub fn restore_default_rate(&mut self) {
        self.set_rate(self.default_hz);
    }

    /// Programs the SCL rate (divider, data delays, clock-stretch timeout)
    /// if it differs from the current one. Only call between transfers.
    pub fn set_rate(&mut self, bus_hz: u32) {
        if bus_hz == self.rate_hz {
            return;
        }
        let (divider, fedl, redl) = timing(self.core_clock_hz, bus_hz);
        self.regs.write(DIV, divider);
        self.regs.write(DEL, (fedl << 16) | redl);
        self.regs.write(CLKT, clkt_cycles(bus_hz, self.clkt_ms));
        self.rate_hz = bus_hz;
    }

    /// Sets how long a slave may stretch SCL before the transfer fails with
    /// [`Error::ClockStretchTimeout`] (default 35 ms, as SMBus; capped at
    /// 65535 SCL cycles). `0` disables the timeout. Only call between
    /// transfers.
    pub fn set_clock_stretch_timeout(&mut self, timeout: fugit::MillisDurationU32) {
        self.clkt_ms = timeout.ticks();
        if self.rate_hz != 0 {
            self.regs
                .write(CLKT, clkt_cycles(self.rate_hz, self.clkt_ms));
        }
    }

    /// Clears the FIFO and the latched status flags, and sets the address.
    fn prepare(&mut self, address: u8) {
        self.regs.write(C, C_I2CEN | C_CLEAR);
        self.regs.write(S, S_CLKT | S_ERR | S_DONE);
        self.regs.write(A, address as u32);
    }

    /// After ERR or CLKT the controller still finishes the transfer (sends
    /// STOP) and only then clears TA and sets DONE. Wait for that before
    /// clearing the flags: otherwise the late DONE lands in the next
    /// transfer, which then reports success: an I2C scan then shows every
    /// address after a NACK as answering.
    fn end_after_error(&mut self) {
        let start = arch_timer::now();
        while self.regs.read(S) & S_TA != 0 && arch_timer::now() - start < TRANSFER_TIMEOUT {}
        self.regs.write(C, C_I2CEN | C_CLEAR);
        self.regs.write(S, S_CLKT | S_ERR | S_DONE);
    }

    /// Maps the latched error flags to an error.
    fn check(&self, status: u32) -> Result<(), Error> {
        if status & S_ERR != 0 {
            Err(Error::Nack)
        } else if status & S_CLKT != 0 {
            Err(Error::ClockStretchTimeout)
        } else {
            Ok(())
        }
    }

    /// Waits for DONE, feeding the remaining write bytes or draining read
    /// bytes on the way, then checks the error flags.
    fn finish(
        &mut self,
        start: arch_timer::Instant,
        mut tx: Option<&mut dyn Iterator<Item = u8>>,
        mut rx: Option<&mut dyn Iterator<Item = &mut u8>>,
    ) -> Result<(), Error> {
        loop {
            if let Some(r) = self.finish_step(start, &mut tx, &mut rx) {
                return r;
            }
        }
    }

    /// One pass of [`Self::finish`]: `Some` once the transfer ended.
    fn finish_step(
        &mut self,
        start: arch_timer::Instant,
        tx: &mut Option<&mut dyn Iterator<Item = u8>>,
        rx: &mut Option<&mut dyn Iterator<Item = &mut u8>>,
    ) -> Option<Result<(), Error>> {
        let status = self.regs.read(S);
        if status & (S_ERR | S_CLKT) != 0 {
            self.end_after_error();
            return Some(self.check(status));
        }
        if let Some(it) = tx.as_mut() {
            while self.regs.read(S) & S_TXD != 0 {
                match it.next() {
                    Some(b) => self.regs.write(FIFO, b as u32),
                    None => {
                        // Nothing left to feed: lets the interrupt-driven
                        // wait stop arming the TX-FIFO interrupt.
                        *tx = None;
                        break;
                    }
                }
            }
        }
        if let Some(rx) = rx.as_mut() {
            self.drain(rx);
        }
        if status & S_DONE != 0 {
            if let Some(rx) = rx.as_mut() {
                self.drain(rx);
            }
            self.regs.write(S, S_DONE);
            return Some(Ok(()));
        }
        if arch_timer::now() - start > TRANSFER_TIMEOUT {
            return Some(Err(self.abort()));
        }
        None
    }

    /// Moves the received bytes from the FIFO into `rx`.
    fn drain(&mut self, rx: &mut dyn Iterator<Item = &mut u8>) {
        while self.regs.read(S) & S_RXD != 0 {
            let byte = self.regs.read(FIFO) as u8;
            if let Some(slot) = rx.next() {
                *slot = byte;
            }
        }
    }

    /// Starts a write of `len` bytes to `address`, the first FIFO's worth
    /// from `bytes`. Returns the start time for the timeout.
    fn start_write(
        &mut self,
        address: u8,
        len: u32,
        bytes: &mut dyn Iterator<Item = u8>,
    ) -> arch_timer::Instant {
        self.prepare(address);
        self.regs.write(DLEN, len);
        for b in bytes.take(FIFO_SIZE) {
            self.regs.write(FIFO, b as u32);
        }
        let start = arch_timer::now();
        self.regs.write(C, C_I2CEN | C_ST);
        start
    }

    /// Starts a read of `len` bytes from `address`.
    fn start_read(&mut self, address: u8, len: u32) -> arch_timer::Instant {
        self.prepare(address);
        self.regs.write(DLEN, len);
        let start = arch_timer::now();
        self.regs.write(C, C_I2CEN | C_ST | C_READ);
        start
    }

    /// One poll of the first phase of a 10-bit read: `Some(Ok)` once the
    /// address write is active (TA) or done.
    fn ten_bit_address_step(&mut self, start: arch_timer::Instant) -> Option<Result<(), Error>> {
        let status = self.regs.read(S);
        if status & (S_ERR | S_CLKT) != 0 {
            self.end_after_error();
            return Some(Err(self.check(status).err().unwrap_or(Error::Nack)));
        }
        if status & (S_TA | S_DONE) != 0 {
            return Some(Ok(()));
        }
        if arch_timer::now() - start > TRANSFER_TIMEOUT {
            return Some(Err(self.abort()));
        }
        None
    }

    /// Writes all bytes of `ops` (all `Operation::Write`) as one transfer.
    fn write_segment(&mut self, address: u8, ops: &[Operation<'_>]) -> Result<(), Error> {
        let len = checked_len(segment_len(ops))?;
        let mut bytes = write_bytes(ops);
        let start = self.start_write(address, len, &mut bytes);
        self.finish(start, Some(&mut bytes), None)
    }

    /// 10-bit write: `11110XX` + W, low address byte, then the data.
    fn write_segment_10bit(&mut self, address: u16, ops: &[Operation<'_>]) -> Result<(), Error> {
        let len = checked_len(segment_len(ops) + 1)?;
        let (high, low) = ten_bit_parts(address)?;
        let mut bytes = core::iter::once(low).chain(write_bytes(ops));
        let start = self.start_write(high, len, &mut bytes);
        self.finish(start, Some(&mut bytes), None)
    }

    /// 10-bit read (datasheet 3.3.2): write the low address byte, wait for
    /// TA, then program the read so it follows with a repeated start.
    fn read_segment_10bit(&mut self, address: u16, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        let len = checked_len(segment_len(ops))?;
        let (high, low) = ten_bit_parts(address)?;
        let start = self.start_write(high, 1, &mut core::iter::once(low));
        loop {
            if let Some(r) = self.ten_bit_address_step(start) {
                r?;
                break;
            }
        }
        self.regs.write(DLEN, len);
        self.regs.write(C, C_I2CEN | C_ST | C_READ);
        let mut slots = read_slots(ops);
        self.finish(start, None, Some(&mut slots))
    }

    /// Reads into all buffers of `ops` (all `Operation::Read`) as one
    /// transfer.
    fn read_segment(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        let len = checked_len(segment_len(ops))?;
        let start = self.start_read(address, len);
        let mut slots = read_slots(ops);
        self.finish(start, None, Some(&mut slots))
    }
}

/// A segment length as DLEN (at most 65535).
fn checked_len(len: usize) -> Result<u32, Error> {
    u32::try_from(len)
        .ok()
        .filter(|&l| l <= 0xFFFF)
        .ok_or(Error::TooLong)
}

/// Splits the leading run of operations of one kind (all reads or all
/// writes) off `ops`: `(is_read, segment, rest)`.
fn next_segment<'a, 'b>(
    ops: &'a mut [Operation<'b>],
) -> (bool, &'a mut [Operation<'b>], &'a mut [Operation<'b>]) {
    let is_read = |op: &Operation<'_>| matches!(op, Operation::Read(_));
    let read = is_read(&ops[0]);
    let end = ops
        .iter()
        .position(|op| is_read(op) != read)
        .unwrap_or(ops.len());
    let (segment, rest) = ops.split_at_mut(end);
    (read, segment, rest)
}

/// Total number of bytes in a run of operations.
fn segment_len(ops: &[Operation<'_>]) -> usize {
    ops.iter()
        .map(|op| match op {
            Operation::Write(b) => b.len(),
            Operation::Read(b) => b.len(),
        })
        .sum()
}

/// All bytes of a run of write operations, in order.
fn write_bytes<'a>(ops: &'a [Operation<'_>]) -> impl Iterator<Item = u8> + 'a {
    ops.iter().flat_map(|op| match op {
        Operation::Write(b) => b.iter().copied(),
        Operation::Read(_) => [].iter().copied(),
    })
}

/// All byte slots of a run of read operations, in order.
fn read_slots<'a, 'b>(ops: &'a mut [Operation<'b>]) -> impl Iterator<Item = &'a mut u8> + 'a
where
    'b: 'a,
{
    ops.iter_mut().flat_map(|op| match op {
        Operation::Read(b) => b.iter_mut(),
        Operation::Write(_) => [].iter_mut(),
    })
}

impl<D: I2cDevice, P> ErrorType for I2c<D, P> {
    type Error = Error;
}

impl<D: I2cDevice, P> embedded_hal::i2c::I2c<SevenBitAddress> for I2c<D, P> {
    /// Runs `operations`: adjacent operations of the same kind form one
    /// segment. `embedded_hal` asks for a repeated start between segments;
    /// this controller cannot make one (see the module docs), so each
    /// segment ends with STOP and the next starts anew.
    fn transaction(
        &mut self,
        address: SevenBitAddress,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        let mut rest = operations;
        while !rest.is_empty() {
            let (read, segment, tail) = next_segment(rest);
            if read {
                self.read_segment(address, segment)?;
            } else {
                self.write_segment(address, segment)?;
            }
            rest = tail;
        }
        Ok(())
    }
}

impl<D: I2cDevice, P> embedded_hal::i2c::I2c<TenBitAddress> for I2c<D, P> {
    /// Runs `operations` with a 10-bit address; segments as for 7-bit
    /// addresses, see the module docs for how reads are done.
    fn transaction(
        &mut self,
        address: TenBitAddress,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        ten_bit_parts(address)?;
        let mut rest = operations;
        while !rest.is_empty() {
            let (read, segment, tail) = next_segment(rest);
            if read {
                self.read_segment_10bit(address, segment)?;
            } else {
                self.write_segment_10bit(address, segment)?;
            }
            rest = tail;
        }
        Ok(())
    }
}

/// Async transfers (`async` feature): the same register sequences as the
/// blocking ones; while the controller works, the future yields to the
/// executor instead of spinning. Polled, or woken by the BSC interrupt
/// after [`async_irq::enable`].
#[cfg(feature = "async")]
mod asynch_impl {
    use super::*;
    use crate::asynch::wait_irq_or_poll;
    use core::cell::Cell;
    use core::sync::atomic::Ordering;

    impl<D: I2cDevice, P> I2c<D, P> {
        async fn finish_async(
            &mut self,
            start: arch_timer::Instant,
            mut tx: Option<&mut dyn Iterator<Item = u8>>,
            mut rx: Option<&mut dyn Iterator<Item = &mut u8>>,
        ) -> Result<(), Error> {
            let regs = self.regs;
            // Interrupts the next sleep waits for: DONE always (it also
            // ends a transfer after NACK or clock-stretch timeout), the
            // FIFO thresholds only while bytes remain to feed or drain.
            let want = Cell::new(C_INTD);
            wait_irq_or_poll(
                &async_irq::WAKERS[(D::IRQ_BIT - 8) as usize],
                || async_irq::IRQ_ON.load(Ordering::Acquire),
                || async_irq::arm(regs, want.get()),
                || {
                    let r = self.finish_step(start, &mut tx, &mut rx);
                    let mut bits = C_INTD;
                    if tx.is_some() {
                        bits |= C_INTT;
                    }
                    if rx.is_some() {
                        bits |= C_INTR;
                    }
                    want.set(bits);
                    r
                },
            )
            .await
        }

        async fn write_segment_async(
            &mut self,
            address: u8,
            ops: &[Operation<'_>],
        ) -> Result<(), Error> {
            let len = checked_len(segment_len(ops))?;
            let mut bytes = write_bytes(ops);
            let start = self.start_write(address, len, &mut bytes);
            self.finish_async(start, Some(&mut bytes), None).await
        }

        async fn read_segment_async(
            &mut self,
            address: u8,
            ops: &mut [Operation<'_>],
        ) -> Result<(), Error> {
            let len = checked_len(segment_len(ops))?;
            let start = self.start_read(address, len);
            let mut slots = read_slots(ops);
            self.finish_async(start, None, Some(&mut slots)).await
        }

        async fn write_segment_10bit_async(
            &mut self,
            address: u16,
            ops: &[Operation<'_>],
        ) -> Result<(), Error> {
            let len = checked_len(segment_len(ops) + 1)?;
            let (high, low) = ten_bit_parts(address)?;
            let mut bytes = core::iter::once(low).chain(write_bytes(ops));
            let start = self.start_write(high, len, &mut bytes);
            self.finish_async(start, Some(&mut bytes), None).await
        }

        async fn read_segment_10bit_async(
            &mut self,
            address: u16,
            ops: &mut [Operation<'_>],
        ) -> Result<(), Error> {
            let len = checked_len(segment_len(ops))?;
            let (high, low) = ten_bit_parts(address)?;
            let start = self.start_write(high, 1, &mut core::iter::once(low));
            // The repeated start must be programmed while the address byte
            // is on the bus: do not yield in this phase.
            loop {
                if let Some(r) = self.ten_bit_address_step(start) {
                    r?;
                    break;
                }
            }
            self.regs.write(DLEN, len);
            self.regs.write(C, C_I2CEN | C_ST | C_READ);
            let mut slots = read_slots(ops);
            self.finish_async(start, None, Some(&mut slots)).await
        }
    }

    impl<D: I2cDevice, P> embedded_hal_async::i2c::I2c<SevenBitAddress> for I2c<D, P> {
        /// As the blocking `transaction`: one STOP-terminated transfer per
        /// run of reads or writes.
        async fn transaction(
            &mut self,
            address: SevenBitAddress,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Error> {
            let mut rest = operations;
            while !rest.is_empty() {
                let (read, segment, tail) = next_segment(rest);
                if read {
                    self.read_segment_async(address, segment).await?;
                } else {
                    self.write_segment_async(address, segment).await?;
                }
                rest = tail;
            }
            Ok(())
        }
    }

    impl<D: I2cDevice, P> embedded_hal_async::i2c::I2c<TenBitAddress> for I2c<D, P> {
        async fn transaction(
            &mut self,
            address: TenBitAddress,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Error> {
            ten_bit_parts(address)?;
            let mut rest = operations;
            while !rest.is_empty() {
                let (read, segment, tail) = next_segment(rest);
                if read {
                    self.read_segment_10bit_async(address, segment).await?;
                } else {
                    self.write_segment_10bit_async(address, segment).await?;
                }
                rest = tail;
            }
            Ok(())
        }
    }
}

/// Interrupt-driven async I2C (`async` feature).
///
/// Without [`enable`](async_irq::enable), the `embedded-hal-async` futures
/// of [`I2c`] poll the BSC status. After it, a waiting future enables the
/// DONE interrupt of its controller (and the FIFO-threshold interrupts
/// while bytes remain to feed or drain), and
/// [`on_interrupt`](async_irq::on_interrupt), installed for
/// [`Interrupt::I2c`] (shared by all BSC masters), masks them again and
/// wakes it. Call `interrupt::init()` first and unmask IRQs on the cores
/// that run the tasks.
///
/// The 50 ms transfer timeout is only checked when the future wakes. DONE
/// also ends a transfer after a NACK or a clock-stretch timeout, so a
/// stuck bus still wakes it as long as the clock-stretch timeout is not
/// disabled (`set_clock_stretch_timeout(0.millis())`); otherwise wrap the call in a
/// timeout of your executor. The first phase of a 10-bit read stays a
/// short busy wait (the repeated start must be programmed in time).
///
/// [`Interrupt::I2c`]: crate::interrupt::Interrupt::I2c
#[cfg(feature = "async")]
pub mod async_irq {
    use super::*;
    use crate::asynch::WakerSlot;
    use crate::interrupt::{self, Interrupt};
    use core::sync::atomic::{AtomicBool, Ordering};

    pub(super) static IRQ_ON: AtomicBool = AtomicBool::new(false);
    /// Indexed by BSC number (PACTL_CS bit - 8); 2 and 7 belong to HDMI.
    pub(super) static WAKERS: [WakerSlot; 7] = [const { WakerSlot::new() }; 7];

    const BASES: [Option<usize>; 7] = [
        Some(pac::I2C0::BASE),
        Some(pac::I2C1::BASE),
        None,
        Some(pac::I2C3::BASE),
        Some(pac::I2C4::BASE),
        Some(pac::I2C5::BASE),
        Some(pac::I2C6::BASE),
    ];

    const INT_BITS: u32 = C_INTR | C_INTT | C_INTD;
    /// C bits that act when written as 1 (start, FIFO clear): never written
    /// back by a read-modify-write.
    const C_ACTIONS: u32 = C_ST | (0b11 << 4);

    /// Enables `bits` (C_INTx) of the controller at `regs`.
    pub(super) fn arm(regs: Mmio, bits: u32) {
        critical_section::with(|_| {
            let c = regs.read(C) & !C_ACTIONS;
            regs.write(C, c | bits);
        });
    }

    /// Installs [`on_interrupt`] and switches the async I2C futures to
    /// interrupt-driven waking.
    pub fn enable() {
        interrupt::register(Interrupt::I2c, on_interrupt);
        interrupt::enable(Interrupt::I2c);
        IRQ_ON.store(true, Ordering::Release);
    }

    /// Back to polled waits; disables the I2C interrupt and wakes every
    /// waiting future so it re-polls.
    pub fn disable() {
        IRQ_ON.store(false, Ordering::Release);
        interrupt::disable(Interrupt::I2c);
        interrupt::unregister(Interrupt::I2c);
        for w in WAKERS.iter() {
            w.wake();
        }
    }

    /// Shared BSC interrupt handler: masks the interrupts of every
    /// controller flagged in PACTL_CS and wakes its future. The status
    /// itself (DONE, FIFO levels) is left for the future to handle.
    pub fn on_interrupt() {
        let summary = interrupt::pactl_status();
        for (i, base) in BASES.iter().enumerate() {
            let Some(base) = *base else { continue };
            if !summary.i2c(i as u8) {
                continue;
            }
            let regs = Mmio::new(base);
            critical_section::with(|_| {
                let c = regs.read(C) & !C_ACTIONS;
                regs.write(C, c & !INT_BITS);
            });
            WAKERS[i].wake();
        }
    }
}

/// Default clock-stretch timeout in ms.
const DEFAULT_CLKT_MS: u32 = 35;

/// CLKT value: `ms` milliseconds in SCL cycles, capped at 0xFFFF; 0 stays 0
/// (timeout disabled).
pub fn clkt_cycles(bus_hz: u32, ms: u32) -> u32 {
    ((bus_hz as u64 / 1000) * ms as u64).min(0xFFFF) as u32
}

/// Splits a 10-bit address into the `11110XX` 7-bit address and the low
/// byte.
pub fn ten_bit_parts(address: u16) -> Result<(u8, u8), Error> {
    if address > 0x3FF {
        return Err(Error::InvalidAddress);
    }
    Ok((0x78 | (address >> 8) as u8, address as u8))
}

/// SCL divider and data delays for `bus_hz` from `core_hz`, as
/// `(DIV, FEDL, REDL)`.
pub fn timing(core_hz: u32, bus_hz: u32) -> (u32, u32, u32) {
    // Rounded up to the next even value (bit 0 is ignored).
    let mut divider = core_hz.div_ceil(bus_hz.max(1));
    if divider & 1 != 0 {
        divider += 1;
    }
    let divider = divider.clamp(2, 0xFFFE);
    (divider, (divider / 16).max(1), (divider / 4).max(1))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dividers() {
        assert_eq!(timing(500_000_000, 400_000), (1250, 78, 312));
        assert_eq!(timing(500_000_000, 100_000), (5000, 312, 1250));
        // 333.33 -> 334 (never faster than asked)
        assert_eq!(timing(500_000_000, 1_500_000).0, 334);
    }

    #[test]
    fn ten_bit() {
        assert_eq!(ten_bit_parts(0x3A5), Ok((0x7B, 0xA5)));
        assert_eq!(ten_bit_parts(0x050), Ok((0x78, 0x50)));
        assert_eq!(ten_bit_parts(0x400), Err(Error::InvalidAddress));
    }

    #[test]
    fn stretch_timeout() {
        // The old fixed formula: 400 kHz * 35 ms = 14000 cycles.
        assert_eq!(clkt_cycles(400_000, 35), 14_000);
        assert_eq!(clkt_cycles(1_000_000, 100), 0xFFFF);
        assert_eq!(clkt_cycles(100_000, 0), 0);
    }
}
